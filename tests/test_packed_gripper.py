"""Transport and reference guards without requiring the redistributable SDK or hardware."""

import time
import unittest
from unittest.mock import Mock, patch

from tacclaw_eval.devices import WidthCalibration
from tacclaw_eval.packed_gripper import PackedGripper


class FakeClient:
    def __init__(self):
        self.channel = Mock()
        self.counts = -9021
        self.stamp = 1
        self.sent = []
        self.reject = None
        self.drop_positions = False
        self.subscriptions = 0

    def recv_can_async(self, callback, timeout, can_id):
        self.callback = callback
        self.subscriptions += 1
        return Mock()

    def send_can(self, can_id, data):
        opcode = data[0]
        self.sent.append(opcode)
        if self.reject == opcode:
            return False
        if opcode in (0x92, 0x9A) and not (opcode == 0x92 and self.drop_positions):
            self.stamp += 1
            value = self.counts if opcode == 0x92 else 0
            self.callback({'can_id': can_id, 'timestamp': self.stamp,
                           'data': bytes([opcode]) + value.to_bytes(7, 'little', signed=True)})
        return True


class FakeSDK:
    def __init__(self, *, server_address):
        self.client = FakeClient()
        self.init_status = True
        self._init_flag = False
        self._can_id = 0x141
        self._cur_pos = None
        self._error_status = 0
        self.position = 100
        self._max_itinerary = 25_000
        self.stuck = False

    def _send_read_pos_cmd(self):
        self.client.send_can(self._can_id, [0x92] + [0]*7)

    def _send_read_status_cmd(self):
        self.client.send_can(self._can_id, [0x9A] + [0]*7)

    def _on_message_received(self, msg):
        data = msg['data']
        if data[0] == 0x92:
            self._cur_pos = int.from_bytes(data[1:], 'little', signed=True)
        else:
            self._error_status = data[-1]

    def _send_request(self):
        raise AssertionError('duplicate SDK polling loop')

    def grip_init(self):
        self.client.recv_can_async(self._on_message_received, 1000)
        self._send_request()
        self.client.send_can(self._can_id, [0xC1] + [0]*7)
        self.move_to_pos(0)
        if not self.stuck:
            self.client.counts += self._max_itinerary
        self._send_read_pos_cmd()
        self.move_to_pos(1000)
        if not self.stuck:
            self.client.counts -= self._max_itinerary
        self._send_read_pos_cmd()
        self._init_flag = True
        self.client.send_can(self._can_id, [0xC1] + [0]*7)
        self.move_to_pos(100)
        return True

    def read_pos(self):
        return self.position if self._init_flag else -1

    def move_to_pos(self, value):
        self.client.send_can(self._can_id, [0xA4] + [0]*7)
        self.position = value
        return True

    def close(self):
        if self._init_flag:
            self.client.send_can(self._can_id, [0xC1] + [0]*7)


class PackedGripperTests(unittest.TestCase):
    def connect(self, *, allow_home=True, calibrated=True):
        sdk = FakeSDK(server_address='test')
        with patch('tacclaw_eval.packed_gripper._sdk_class', return_value=lambda **kw: sdk):
            driver = PackedGripper('test', WidthCalibration(((0, 0), (1000, .1))) if calibrated else None,
                                   sdk_path='/unused', allow_home=allow_home)
        self.addCleanup(driver.close)
        return driver, sdk

    def test_observe_reads_signed_counts_and_never_homes(self):
        driver, sdk = self.connect(allow_home=False)
        initial = driver.read()
        self.assertEqual((initial.width_m, initial.raw_position, initial.position_unit),
                         (None, -9021, 'encoder_counts'))
        with self.assertRaises(RuntimeError):
            driver.home_gripper()
        with self.assertRaises(RuntimeError):
            driver.target(500)
        driver.close()
        self.assertEqual(set(sdk.client.sent), {0x92, 0x9A})

    def test_reference_is_instance_local_width_uses_sdk_position_and_close_is_passive(self):
        driver, sdk = self.connect()
        with self.assertRaises(RuntimeError):
            driver.target(200)
        driver.home_gripper()
        self.assertEqual(sdk.client.subscriptions, 1)
        self.assertAlmostEqual(driver.read().width_m, .01)
        driver.target(400)
        self.assertEqual(driver.read().raw_position, 400)
        self.assertAlmostEqual(driver.read().width_m, .04)
        with self.assertRaises(RuntimeError):
            driver.home_gripper()
        driver.close()
        self.assertEqual([op for op in sdk.client.sent if op not in (0x92, 0x9A)],
                         [0xC1, 0xA4, 0xA4, 0xC1, 0xA4, 0xA4])
        fresh, _ = self.connect(calibrated=False)
        self.assertEqual(fresh.read().position_unit, 'encoder_counts')
        fresh.home_gripper()
        self.assertIsNone(fresh.read().width_m)
        with self.assertRaises(RuntimeError):
            fresh.target(400)

    def test_failed_send_is_terminal_even_when_sdk_ignores_its_return_value(self):
        driver, sdk = self.connect()
        driver.home_gripper()
        sdk.client.reject = 0xA4
        with self.assertRaisesRegex(OSError, 'send failed'):
            driver.target(250)
        with self.assertRaisesRegex(RuntimeError, 'send failed'):
            driver.read()
        with self.assertRaises(RuntimeError):
            driver.target(250)
        driver.close()
        self.assertEqual(sdk.client.sent.count(0xA4), 4)

    def test_status_cannot_refresh_stale_encoder_and_failed_home_cannot_send_again(self):
        driver, sdk = self.connect()
        driver.read()
        with driver._condition:
            sdk.client.drop_positions = True
            driver._position_ns = time.monotonic_ns() - 500_000_000
        with self.assertRaisesRegex(RuntimeError, 'fresh encoder'):
            driver.home_gripper()
        with self.assertRaises(RuntimeError):
            driver.read()
        self.assertCountEqual(set(sdk.client.sent), {0x92, 0x9A})

    def test_fault_during_authorized_home_latches_and_close_never_writes(self):
        driver, sdk = self.connect()
        sdk.client.reject = 0xC1
        with self.assertRaises(OSError):
            driver.home_gripper()
        with self.assertRaises(RuntimeError):
            driver.home_gripper()
        driver.close()
        self.assertEqual([op for op in sdk.client.sent if op not in (0x92, 0x9A)], [0xC1])

    def test_fresh_but_stationary_encoder_cannot_establish_a_reference(self):
        driver, sdk = self.connect()
        sdk.stuck = True
        with self.assertRaisesRegex(RuntimeError, 'insufficient measured opening travel'):
            driver.home_gripper()
        with self.assertRaises(RuntimeError):
            driver.target(250)
        driver.close()
        self.assertEqual([op for op in sdk.client.sent if op not in (0x92, 0x9A)], [0xC1, 0xA4, 0xA4])

    def test_homing_feedback_outside_measured_curve_preserves_raw_only(self):
        driver, _ = self.connect()
        driver._calibration = WidthCalibration(((200, .02), (900, .09)))
        driver.home_gripper()
        self.assertEqual((driver.read().raw_position, driver.read().width_m), (100, None))
        with self.assertRaisesRegex(ValueError, 'outside measured'):
            driver.target(100)

    def test_home_waits_for_two_distinct_in_tolerance_measurements(self):
        driver, sdk = self.connect()
        sdk.read_pos = Mock(side_effect=[1000, 105, 200, 135, 95, 104])
        driver.home_gripper()
        self.assertEqual(sdk.read_pos.call_count, 6)

    def test_home_times_out_with_fresh_in_range_but_unreached_position(self):
        driver, sdk = self.connect()
        sdk.read_pos = Mock(return_value=999)
        with patch('tacclaw_eval.packed_gripper.HOME_ARRIVAL_TIMEOUT_S', .075):
            with self.assertRaisesRegex(TimeoutError, 'final home target'):
                driver.home_gripper()
        self.assertFalse(driver._homed)
        with self.assertRaisesRegex(RuntimeError, 'final home target'):
            driver.read()
        with self.assertRaises(RuntimeError):
            driver.target(500)
