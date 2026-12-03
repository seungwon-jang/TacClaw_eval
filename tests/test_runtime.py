import socket
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import Mock, patch

from tacclaw_eval.__main__ import _build
from tacclaw_eval.contracts import GripperState, WorkerStatus
from tacclaw_eval.devices import DeviceHub, HOME_Q, MockArm, MockGripper, MotionLimits
from tacclaw_eval.policy import MockPolicy
from tacclaw_eval.runtime import EvalRuntime, Timing
from tacclaw_eval.sensors import MockSensors


def until(predicate, timeout=1.8):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        result = predicate()
        if result:
            return result
        time.sleep(0.005)
    raise AssertionError("Timed out waiting for runtime")


class RuntimeTest(unittest.TestCase):
    def test_gripper_home_is_explicit_live_and_generation_bound(self):
        devices = Mock()
        devices.status.return_value = {"gripper": WorkerStatus("ready", generation=3)}
        devices.states.return_value = (None, GripperState(1, None, -700, "encoder_counts"))
        devices.can_home_gripper.return_value = True
        runtime = EvalRuntime(MockSensors(), devices, None, mode="live", motion_allowed=True)

        def process_one():
            command, prompt, generation = runtime._commands.get_nowait()
            runtime._operator(command, prompt, 0, None, "", devices.status(), generation)

        for mode, motion, phase in (("mock", True, "idle"), ("observe", True, "idle"),
                                    ("live", False, "idle"), ("live", True, "homing"),
                                    ("live", True, "running"), ("live", True, "selecting")):
            runtime.mode, runtime.motion_allowed, runtime._phase = mode, motion, phase
            self.assertFalse(runtime.request("home-gripper"))
        runtime._phase = "idle"
        self.assertFalse(runtime.request("home-gripper", expected_generation=2))
        devices.home_gripper.assert_not_called()
        self.assertTrue(runtime.request("home-gripper", expected_generation=3))
        # A reconnect after UI confirmation but before worker admission fences the old request.
        devices.status.return_value = {"gripper": WorkerStatus("ready", generation=4)}
        devices.home_gripper.side_effect = lambda gen: gen == devices.status()["gripper"].generation
        process_one()
        self.assertEqual(runtime._phase, "idle")
        self.assertTrue(runtime.request("home-gripper", expected_generation=4))
        process_one()
        devices.status.return_value = {"gripper": WorkerStatus("referencing", generation=4)}
        runtime._gripper_home_status()
        self.assertEqual(runtime._phase, "homing-gripper")
        for command in ("home-gripper", "start", "home", "select-checkpoint", "recover-gripper"):
            self.assertFalse(runtime.request(command))
        devices.status.return_value = {"gripper": WorkerStatus("ready", generation=4)}
        devices.states.return_value = (None, GripperState(2, None, 250, "sdk_position"))
        runtime._gripper_home_status()
        self.assertEqual(runtime._phase, "idle")
        self.assertIn("referenced", runtime._message)
        devices.allow_motion.assert_not_called()

    def test_stop_fences_queued_or_accepted_gripper_home_without_retry(self):
        devices = Mock()
        devices.status.return_value = {"gripper": WorkerStatus("ready", generation=3)}
        devices.states.return_value = (None, GripperState(1, None, -700, "encoder_counts"))
        devices.can_home_gripper.return_value = True
        runtime = EvalRuntime(MockSensors(), devices, None, mode="live", motion_allowed=True)
        self.assertTrue(runtime.request("home-gripper"))
        runtime.request("stop")
        runtime._stop()
        self.assertTrue(runtime._commands.empty())
        devices.home_gripper.assert_not_called()
        self.assertTrue(runtime.request("home-gripper"))
        cmd, prompt, generation = runtime._commands.get_nowait()
        runtime._operator(cmd, prompt, 0, None, "", devices.status(), generation)
        runtime.request("stop")
        runtime._stop()
        self.assertEqual(runtime._phase, "homing-gripper")
        self.assertIn("may continue", runtime._message)
        devices.status.return_value = {"gripper": WorkerStatus("backoff", "SDK Home failed", 3)}
        runtime._gripper_home_status()
        self.assertEqual(runtime._phase, "fault")
        self.assertIn("SDK Home failed", runtime._message)
        devices.home_gripper.assert_called_once_with(3)

    def start_runtime(self, *, policy=None, sensors=None, timing=None, **options):
        self.arm, self.gripper = MockArm(), MockGripper()
        limits = MotionLimits((.1, -.4, .02), (.75, .4, .6), .25, .8, 0., .08, .08, HOME_Q)
        self.sensors = sensors or MockSensors()
        devices = DeviceHub(self.arm, self.gripper, limits, arm_stale_s=.10,
                            gripper_stale_s=.10, gripper_poll_s=.015)
        self.runtime = EvalRuntime(self.sensors, devices, policy or MockPolicy(), timing=timing,
                                   motion_allowed=True, home_joints=HOME_Q, **options)
        self.addCleanup(self.runtime.close)
        self.runtime.start()

    def view(self):
        return self.runtime.snapshot(include_frames=False)

    def deploy_start(self):
        self.runtime.request("deploy", "pick up cup")
        until(lambda: self.view().can_start)
        self.assertEqual(self.view().stats["submitted"], 0)
        self.runtime.request("start", "pick up cup")

    def test_mock_deploy_stop_and_home_without_sockets(self):
        with patch.object(socket, "socket", side_effect=AssertionError("mock opened a socket")):
            self.start_runtime()
            self.deploy_start()
            until(lambda: self.view().stats["submitted"] >= 4)
            self.runtime.request("stop")
            until(lambda: self.view().phase == "ready")
            gripper_commands = list(self.gripper.commands)
            self.runtime.request("home")
            until(lambda: self.view().message == "Home reached")
            self.assertEqual(gripper_commands, list(self.gripper.commands))
            self.runtime.close()
        self.assertFalse(any(x.name.startswith(("TacClaw ", "device-", "mock-sensors"))
                             for x in threading.enumerate()))

    def test_mock_profile_never_builds_real_policy(self):
        profile = {"policy": {"manifest": "/does/not/exist.json"}}
        runtime = _build("mock", False, profile, Path.cwd())
        self.assertIsInstance(runtime.policy, MockPolicy)

    def test_checkpoint_selection_requires_explicit_deploy_and_idle(self):
        selected = []

        def build(path):
            selected.append(path)
            if path.name != "policy-A":
                raise ValueError("invalid checkpoint directory")
            return MockPolicy(60)

        self.start_runtime(checkpoint_factory=build, checkpoint="original")
        self.runtime.request("deploy")
        until(lambda: self.view().can_start)
        self.assertTrue(self.view().can_choose_checkpoint)
        self.runtime.request_checkpoint("./policy-A")
        until(lambda: self.view().checkpoint.endswith("/policy-A"))
        self.assertEqual(selected, [Path.cwd() / "policy-A"])
        self.assertFalse(self.view().policy_ready)
        self.assertEqual(self.runtime.devices._limits.command_period_s, 1 / 60)
        self.runtime.request("start", "pick up cup")
        self.runtime.request("deploy", "pick up cup")
        until(lambda: self.view().can_start)
        self.assertEqual(self.view().stats["submitted"], 0)
        self.runtime.request("start", "pick up cup")
        until(lambda: self.view().stats["submitted"] >= 2)
        self.assertFalse(self.view().can_choose_checkpoint)
        self.runtime.request_checkpoint("./policy-B")
        self.runtime.request("stop")
        until(lambda: self.view().can_choose_checkpoint)
        self.assertEqual(len(selected), 1)
        self.runtime.request_checkpoint("./policy-B")
        until(lambda: "invalid checkpoint directory" in self.view().message)
        self.assertFalse(self.view().can_start)

    def test_watchdog_uses_dispatch_progress_not_queue_admission(self):
        self.start_runtime(timing=Timing(command_watchdog_s=.15))
        with patch.object(self.runtime.devices, "submit", return_value=True):
            self.deploy_start()
            until(lambda: self.view().phase == "fault")
        view = self.view()
        self.assertIn("Franka did not dispatch", view.message)
        self.assertGreater(view.stats["submitted"], 1)
        self.assertEqual(view.stats["devices"]["arm"]["sent"], 0)

    def test_deploy_runs_warmup_without_sending_targets(self):
        warmed = threading.Event()

        class Warm(MockPolicy):
            def warmup(self, observation):
                self.infer(observation)
                warmed.set()

        self.start_runtime(policy=Warm())
        until(lambda: self.view().statuses["gripper"].state == "ready")
        self.runtime.request("deploy", "pick up cup")
        until(lambda: self.view().can_start)
        self.assertTrue(warmed.is_set())
        self.assertEqual(self.view().stats["submitted"], 0)

    def test_arm_gripper_and_sensor_reconnect_require_new_start(self):
        self.start_runtime()
        self.deploy_start()
        cases = (
            (self.arm.fail, self.arm.restore, "arm"),
            (self.gripper.fail, self.gripper.restore, "gripper"),
            (lambda: self.sensors.fail("left"), lambda: self.sensors.restore("left"), None),
        )
        for fail, restore, role in cases:
            until(lambda: self.view().phase == "running")
            until(lambda: self.view().stats["submitted"] > 0)
            fail()
            until(lambda: self.view().phase == "fault")
            if role:
                self.runtime.request(f"recover-{role}")
            restore()
            until(lambda: self.view().can_start)
            submitted = self.view().stats["submitted"]
            time.sleep(.11)
            self.assertEqual(self.view().stats["submitted"], submitted)
            self.runtime.request("start", "pick up cup")
            until(lambda: self.view().stats["submitted"] > submitted)

    def test_delayed_inference_cannot_replay_old_action_zero(self):
        class Slow(MockPolicy):
            def infer(self, observation):
                time.sleep(.12)
                return super().infer(observation)

        self.start_runtime(policy=Slow(), timing=Timing(command_watchdog_s=.40))
        self.deploy_start()
        until(lambda: self.view().phase == "fault")
        self.assertEqual(self.view().stats["submitted"], 0)
        self.assertGreater(self.view().stats["expired"], 0)

    def test_preserved_observation_check_on_late_sensor_start(self):
        checked = []

        class Checked(MockPolicy):
            def check_observation(self, observation):
                checked.append(observation)

        sensors = MockSensors()
        sensors.fail("right")
        self.start_runtime(policy=Checked(), sensors=sensors)
        self.runtime.request("deploy", "pick up cup")
        until(lambda: self.view().message.startswith("Policy loaded"))
        self.assertFalse(self.view().can_start)
        self.assertFalse(checked)
        sensors.restore("right")
        until(lambda: self.view().can_start)
        self.assertEqual(len(checked), 1)

    def test_stop_fences_motion_even_if_scheduler_is_delayed(self):
        entered, release = threading.Event(), threading.Event()

        class DelayedSensors(MockSensors):
            blocked = False

            def snapshot(self, now_ns):
                if self.blocked and threading.current_thread().name == "TacClaw scheduler":
                    entered.set()
                    release.wait(.5)
                return super().snapshot(now_ns)

        sensors = DelayedSensors()
        self.start_runtime(sensors=sensors)
        self.addCleanup(release.set)
        self.deploy_start()
        until(lambda: self.view().stats["submitted"] >= 3)
        sensors.blocked = True
        self.assertTrue(entered.wait(.5))
        self.runtime.request("stop")
        submitted = self.view().stats["submitted"]
        sensors.blocked = False
        release.set()
        until(lambda: self.view().phase == "ready")
        self.assertEqual(self.view().stats["submitted"], submitted)
