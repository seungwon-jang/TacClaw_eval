import multiprocessing
import socket
import struct
import sys
import threading
import time
import types
import unittest
from unittest.mock import patch

from tacclaw_eval.contracts import Action, GripperState
from tacclaw_eval.devices import (
    DMGripper, DeviceHub, FrankaUDP, HOME_Q, MockArm, MockGripper,
    MotionLimits, ProcessDMGripper, WidthCalibration, _ArmEpochError, _CMD, _STATE,
)


def after(seconds):
    return time.monotonic_ns() + round(seconds * 1e9)


def wait_for(condition, timeout=1.0):
    deadline = after(timeout)
    while time.monotonic_ns() < deadline:
        if condition():
            return True
        time.sleep(.002)
    return condition()


def state_packet(server_time, reflex=0, mode=1):
    identity = (1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., .4, 0., .35, 1.)
    return _STATE.pack(0x46525453, 0, server_time, *HOME_Q, *([0.] * 14), *identity,
                       1., reflex, mode, *([0.] * 36), 0, 0, 0)


class FakeProcessGrip:
    def __init__(self, block_operation, _calibration):
        self._blocked = block_operation
        self._raw = 500
        self._block('startup')

    def _block(self, operation):
        if self._blocked == operation:
            time.sleep(30)

    def read(self):
        self._block('read')
        return GripperState(time.monotonic_ns(), self._raw / 10000, self._raw)

    def target(self, raw):
        self._block('target')
        self._raw = raw

    def home_gripper(self):
        self._block('home_gripper')
        self._raw = 100

    def close(self):
        self._block('close')


class FakeUDP:
    def __init__(self, packets):
        self.packets = list(packets)
        self.packets_sent = []

    def setblocking(self, value):
        assert not value

    def connect(self, addr):
        assert addr == ('nuc.invalid', 50100)

    def send(self, packet):
        self.packets_sent.append(packet)
        return len(packet)

    def recv(self, _size):
        if not self.packets:
            raise BlockingIOError
        return self.packets.pop(0)

    def close(self):
        pass


class DeviceTests(unittest.TestCase):
    def setUp(self):
        self.arm, self.grip = MockArm(), MockGripper()
        self.limits = MotionLimits((.2, -.2, .1), (.7, .2, .8), .2, .5, 0., .08, .15, HOME_Q)
        self.hub = DeviceHub(self.arm, self.grip, self.limits, arm_poll_s=.003, gripper_poll_s=.003)
        self.addCleanup(self.hub.close)

    def ready(self):
        return all(status.state == 'ready' for status in self.hub.status().values())

    def start_hub(self):
        self.hub.start()
        self.assertTrue(wait_for(self.ready))

    def send_small_target(self):
        self.assertTrue(self.hub.allow_motion())
        self.assertTrue(self.hub.submit(Action((.402, 0., .35, 0., 0., 0.), .041), after(.1)))

    def test_start_uses_reads_only_and_stop_holds_only_active_arm(self):
        with patch.object(socket, 'socket', side_effect=AssertionError('unexpected network')):
            self.start_hub()
            self.hub.stop_motion()
            self.assertFalse(self.arm.commands)
            self.assertFalse(self.grip.commands)
            self.send_small_target()
            self.assertTrue(wait_for(lambda: self.arm.commands and self.grip.commands))
            self.hub.stop_motion()
            self.assertTrue(wait_for(lambda: self.arm.commands[-1][0] == 'hold'))
            self.assertFalse(self.hub.submit(Action((.402, 0., .35, 0., 0., 0.), .041), after(.1)))
            self.assertEqual([op[0] for op in self.arm.commands], ['target', 'hold'])

    def test_home_requires_fresh_motion_and_convergence(self):
        self.start_hub()
        self.assertEqual(self.hub.home_outcome(), 'idle')
        self.assertTrue(self.hub.request_home(after(.8)))
        self.assertEqual(self.hub.home_outcome(), 'pending')
        self.assertEqual(self.hub.status()['arm'].state, 'homing')
        self.assertFalse(self.hub.allow_motion())
        self.assertFalse(self.hub.request_home(after(.8)))
        self.assertTrue(wait_for(self.ready))
        self.assertEqual(self.hub.home_outcome(), 'succeeded')
        self.assertEqual(self.arm.commands, [('home',)])
        self.assertFalse(self.grip.commands)
        self.arm.home = lambda: self.arm.commands.append(('lost-home',))
        self.assertFalse(self.hub.home(after(.05)))
        self.assertTrue(wait_for(lambda: self.hub.status()['arm'].state == 'fault'))
        self.assertEqual(self.hub.home_outcome(), 'failed')
        self.assertFalse(self.hub.allow_motion())

    def test_home_cancellation_waits_for_native_motion_to_settle(self):
        self.start_hub()
        def home():
            self.arm.commands.append(('home',))
            self.arm._home_until = after(.2)
        self.arm.home = home
        self.assertTrue(self.hub.request_home(after(.8)))
        self.assertTrue(wait_for(lambda: self.hub.states()[0].mode == 2))
        self.hub.stop_motion()
        self.assertEqual(self.hub.home_outcome(), 'pending')
        self.assertFalse(self.hub.allow_motion())
        self.assertTrue(wait_for(lambda: self.hub.home_outcome() == 'cancelled'))
        self.assertEqual(self.arm.commands, [('home',)])

    def reference_driver(self, *, fail=False, limits=True):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        calls = []

        class ReferenceGrip(MockGripper):
            referenced = False

            def read(self):
                if self.referenced:
                    return GripperState(time.monotonic_ns(), None, 100, 'sdk_position')
                return GripperState(time.monotonic_ns(), None, -123456, 'encoder_counts')

            def home_gripper(self):
                calls.append('home_gripper')
                entered.set()
                if not release.wait(1) or fail:
                    raise RuntimeError('test reference failed')
                self.referenced = True

        self.hub.close()
        self.hub = DeviceHub(self.arm, ReferenceGrip, self.limits if limits else None,
                             arm_poll_s=.003, gripper_poll_s=.003)
        self.addCleanup(self.hub.close)
        self.start_hub()
        return entered, release, calls

    def test_explicit_reference_is_exclusive_and_bound_to_gripper_generation(self):
        entered, release, calls = self.reference_driver()
        generation = self.hub.status()['gripper'].generation
        self.assertTrue(self.hub.can_home_gripper())
        self.assertFalse(self.hub.home_gripper(generation - 1))
        self.assertTrue(self.hub.home_gripper(generation))
        self.assertTrue(entered.wait(.5))
        self.assertEqual(self.hub.status()['gripper'].state, 'referencing')
        self.assertFalse(self.hub.home_gripper())
        self.assertFalse(self.hub.allow_motion())
        self.assertFalse(self.hub.request_home(after(.3)))
        self.arm.fail()
        self.assertTrue(wait_for(lambda: self.hub.status()['arm'].retries > 0))
        self.assertEqual(self.hub.status()['gripper'].state, 'referencing')
        release.set()
        self.assertTrue(wait_for(lambda: self.hub.status()['gripper'].state == 'ready'))
        self.arm.restore()
        self.assertEqual(self.hub.states()[1].position_unit, 'sdk_position')
        self.assertFalse(self.hub.can_home_gripper())
        self.assertFalse(self.hub.allow_motion())  # No measured width.
        self.assertTrue(self.hub.recover('gripper'))
        self.assertTrue(wait_for(self.hub.can_home_gripper))
        self.assertEqual(self.hub.states()[1].position_unit, 'encoder_counts')
        self.assertFalse(self.hub.home_gripper(generation))
        self.assertEqual(calls, ['home_gripper'])

    def test_stop_invalidates_in_flight_reference_without_replay(self):
        entered, release, calls = self.reference_driver()
        generation = self.hub.status()['gripper'].generation
        self.assertTrue(self.hub.home_gripper(generation))
        self.assertTrue(entered.wait(.5))
        self.hub.stop_motion()
        self.assertFalse(self.hub.home_gripper())
        self.assertFalse(self.hub.request_home(after(.3)))
        release.set()
        self.assertTrue(wait_for(self.hub.can_home_gripper))
        self.assertGreater(self.hub.status()['gripper'].generation, generation)
        self.assertEqual(self.hub.states()[1].position_unit, 'encoder_counts')
        self.assertEqual(calls, ['home_gripper'])
        self.assertFalse(self.arm.commands)

    def test_failed_reference_requires_manual_recovery_and_observe_cannot_reference(self):
        entered, release, calls = self.reference_driver(fail=True)
        release.set()
        self.assertTrue(self.hub.home_gripper())
        self.assertTrue(entered.wait(.5))
        self.assertTrue(wait_for(lambda: self.hub.status()['gripper'].state == 'fault'))
        self.assertFalse(self.hub.home_gripper())
        self.assertTrue(self.hub.recover('gripper'))
        self.assertTrue(wait_for(self.hub.can_home_gripper))
        self.assertEqual(calls, ['home_gripper'])
        _, _, observed_calls = self.reference_driver(limits=False)
        self.assertFalse(self.hub.can_home_gripper())
        self.assertFalse(self.hub.home_gripper())
        self.assertFalse(observed_calls)

    def test_command_metrics_report_admission_send_and_expiry(self):
        self.start_hub()
        self.assertFalse(self.hub.submit(Action((.4, 0., .35, 0., 0., 0.), .04), after(-.1)))
        self.send_small_target()
        self.assertTrue(wait_for(lambda: all(m['sent'] for m in self.hub.metrics().values())))
        for metrics in self.hub.metrics().values():
            self.assertEqual(metrics['expired'], 1)
            self.assertEqual(metrics['rejected'], 0)
            self.assertGreaterEqual(metrics['queue_p95_ms'], metrics['queue_p50_ms'])
            self.assertGreaterEqual(metrics['send_p95_ms'], metrics['send_p50_ms'])

    def test_expired_arm_action_does_not_move_gripper(self):
        entered, release = threading.Event(), threading.Event()
        self.start_hub()
        original = self.arm.read

        def stalled_read():
            entered.set()
            release.wait(.5)
            return original()

        self.arm.read = stalled_read
        self.addCleanup(release.set)
        self.assertTrue(entered.wait(.5))
        self.assertTrue(self.hub.allow_motion())
        self.assertTrue(self.hub.submit(Action((.402, 0., .35, 0., 0., 0.), .041), after(.025)))
        self.assertTrue(wait_for(lambda: self.hub.metrics()['gripper']['expired'] > 0))
        release.set()
        self.assertTrue(wait_for(lambda: self.hub.metrics()['arm']['expired'] > 0))
        self.assertFalse(self.arm.commands)
        self.assertFalse(self.grip.commands)

    def test_recovery_never_resumes_motion(self):
        self.start_hub()
        self.send_small_target()
        self.assertTrue(wait_for(lambda: self.arm.commands and self.grip.commands))
        earlier_generation = self.hub.status()['gripper'].generation
        self.grip.fail()
        self.assertTrue(wait_for(lambda: self.hub.status()['gripper'].state != 'ready'))
        self.assertTrue(wait_for(lambda: self.arm.commands[-1][0] == 'hold'))
        arm_commands, grip_commands = list(self.arm.commands), list(self.grip.commands)
        self.grip.restore()
        self.hub.recover('gripper')
        self.assertTrue(wait_for(self.ready))
        self.assertGreater(self.hub.status()['gripper'].generation, earlier_generation)
        self.assertEqual(self.arm.commands, arm_commands)
        self.assertEqual(self.grip.commands, grip_commands)

    def test_send_time_validation_rejects_bad_targets(self):
        self.start_hub()
        self.assertTrue(self.hub.allow_motion())
        self.assertFalse(self.hub.submit(Action((.4, 0., .35, 0., 0., 0.), .04), after(-.1)))
        self.assertTrue(self.hub.submit(Action((.5, 0., .35, 0., 0., 0.), .04), after(.2)))
        self.assertTrue(wait_for(lambda: self.hub.status()['arm'].state == 'fault'))
        self.assertFalse(self.arm.commands)
        self.assertIn('speed', self.hub.status()['arm'].detail)

    def test_blocked_sdk_send_does_not_block_stop_or_arm(self):
        entered, release = threading.Event(), threading.Event()
        original_target = self.grip.target
        def blocking_target(width):
            entered.set()
            release.wait(1)
            original_target(width)
        self.grip.target = blocking_target
        self.addCleanup(release.set)
        self.start_hub()
        self.send_small_target()
        self.assertTrue(entered.wait(.5))
        self.assertTrue(wait_for(lambda: bool(self.arm.commands)))
        self.assertTrue(self.hub.submit(Action((.402, 0., .35, 0., 0., 0.), .042), after(.2)))
        self.hub.stop_motion()
        self.assertTrue(wait_for(lambda: self.arm.commands[-1][0] == 'hold'))
        release.set()
        self.assertTrue(wait_for(lambda: bool(self.grip.commands)))
        self.assertEqual(self.grip.commands, [('target', .041)])

    def test_udp_noop_duplicate_and_reflex(self):
        transport = FakeUDP([state_packet(10.)])
        with patch.object(socket, 'socket', return_value=transport):
            driver = FrankaUDP('nuc.invalid')
        self.assertIsNone(driver.read())
        self.assertEqual(len(transport.packets_sent), 1)
        self.assertEqual(struct.unpack_from('<IIB', transport.packets_sent[0]), (0x46525447, 0, 0))
        transport.packets.extend([state_packet(10.01), state_packet(10.)])
        state = driver.read()
        self.assertAlmostEqual(state.pose6[0], .4)
        self.assertEqual(state.source_timestamp_ns, 10_010_000_000)
        transport.packets.append(state_packet(10.01))
        self.assertIsNone(driver.read())
        transport.packets.append(state_packet(10.02, reflex=1))
        with self.assertRaises(_ArmEpochError):
            driver.read()
        driver.target(state.pose6)
        driver.hold()
        driver.home()
        self.assertEqual([_CMD.unpack(p)[2] for p in transport.packets_sent[1:]], [0, 1, 2])

    def test_udp_initial_drain_and_increasing_backlog_are_not_fresh(self):
        transport = FakeUDP([state_packet(10.), state_packet(10.01)])
        with patch.object(socket, 'socket', return_value=transport):
            driver = FrankaUDP('nuc.invalid')
        with patch('tacclaw_eval.devices.time.monotonic_ns', return_value=20_000_000_000):
            self.assertIsNone(driver.read())
        transport.packets.append(state_packet(10.02))
        with patch('tacclaw_eval.devices.time.monotonic_ns', return_value=22_000_000_000):
            self.assertIsNone(driver.read())
        transport.packets.append(state_packet(12.02))
        with patch('tacclaw_eval.devices.time.monotonic_ns', return_value=22_010_000_000):
            self.assertEqual(driver.read().received_ns, 22_010_000_000)

    def test_sdk_read_only_without_calibration_and_piecewise_calibration(self):
        calls = []
        class FakeGrip:
            def __init__(self, *, server_address):
                calls.append(('connect', server_address))

            def read_pos(self):
                calls.append(('read',))
                return 600

            def move_to_pos(self, position):
                calls.append(('target', position))

            def close(self):
                calls.append(('close',))

        sdk = types.SimpleNamespace(LingkongGrip=FakeGrip)
        with patch.dict(sys.modules, {'dm_lingkong_grip_sdk': sdk}):
            uncalibrated = DMGripper('mock:1')
            self.assertIsNone(uncalibrated.read().width_m)
            with self.assertRaises(ValueError):
                uncalibrated.quantize(.04)
            uncalibrated.close()
            calibration = WidthCalibration(((100, .003), (500, .02), (900, .07)))
            driver = DMGripper('mock:1', calibration)
            self.assertAlmostEqual(driver.read().width_m, .0325)
            width, position = driver.quantize(.045)
            self.assertAlmostEqual(width, .045)
            driver.target(position)
            driver.close()
        self.assertEqual(calls, [('connect', 'mock:1'), ('read',), ('close',),
                                 ('connect', 'mock:1'), ('read',), ('target', 700), ('close',)])

    def test_process_sdk_bounds_start_read_and_target_and_reaps_children(self):
        def driver(blocked, startup=2.):
            wrapper = ProcessDMGripper(blocked, timeout_s=.1, startup_timeout_s=startup, home_timeout_s=.15,
                                       driver_factory=FakeProcessGrip)
            self.addCleanup(wrapper.close)
            return wrapper

        with self.assertRaisesRegex(TimeoutError, 'startup'):
            driver('startup', startup=.4).read()
        with self.assertRaisesRegex(TimeoutError, 'read'):
            driver('read').read()
        blocked_target = driver('target')
        self.assertEqual(blocked_target.read().raw_position, 500)
        with self.assertRaisesRegex(TimeoutError, 'target'):
            blocked_target.target(700)
        blocked_home = driver('home_gripper')
        with self.assertRaisesRegex(ConnectionError, 'connected gripper'):
            blocked_home.home_gripper()
        self.assertEqual(blocked_home.read().raw_position, 500)
        with self.assertRaisesRegex(TimeoutError, 'home_gripper'):
            blocked_home.home_gripper()
        replacement = driver('close')
        self.assertEqual(replacement.read().raw_position, 500)
        replacement.home_gripper()
        self.assertEqual(replacement.read().raw_position, 100)
        replacement.target(600)
        self.assertEqual(replacement.read().raw_position, 600)
        replacement.close()
        self.assertFalse([c for c in multiprocessing.active_children() if c.name == 'tacclaw-dm-sdk'])

    def test_hub_close_interrupts_gripper_startup_and_reaps_child(self):
        self.hub.close()
        self.hub = DeviceHub(self.arm, lambda: ProcessDMGripper(
            'startup', startup_timeout_s=5., driver_factory=FakeProcessGrip), self.limits)
        self.addCleanup(self.hub.close)
        self.hub.start()
        self.assertTrue(wait_for(lambda: any(c.name == 'tacclaw-dm-sdk'
                                              for c in multiprocessing.active_children())))
        self.hub.close()
        self.assertFalse([c for c in multiprocessing.active_children() if c.name == 'tacclaw-dm-sdk'])


if __name__ == '__main__':
    unittest.main()
