import contextlib
import io
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import tkinter as tk
import unittest
from unittest.mock import Mock, patch

import numpy as np

from tacclaw_eval.contracts import ArmState, Frame, GripperState, WorkerStatus
from tacclaw_eval.desktop import (
    _Desktop, _Preview, _can_choose_checkpoint, _checkpoint_display, _checkpoint_initial_dir,
    _controls, _diagnostic_text, _force_text, _frame_key, _lane_text,
    _measurements, _preview_rgb, _sensor_text, run_desktop,
)
from tacclaw_eval.runtime import RuntimeView


def view(mode="mock", **kwargs):
    base = RuntimeView(mode, "ready", "Ready", True, mode != "observe",
                       mode != "observe", mode != "observe", {}, {}, None, None, {})
    return replace(base, **kwargs)


class DesktopTest(unittest.TestCase):
    def test_missing_display_never_starts_runtime(self):
        runtime = Mock()
        with patch("tacclaw_eval.desktop.tk.Tk", side_effect=tk.TclError("No display")):
            output = io.StringIO()
            with contextlib.redirect_stderr(output):
                self.assertEqual(run_desktop(runtime, prompt="test"), 2)
        self.assertIn("--headless", output.getvalue())
        runtime.start.assert_not_called()

    def test_display_and_workers_start_before_ui_affinity(self):
        calls = []
        root = Mock()
        root.mainloop.side_effect = lambda: calls.append("mainloop")
        runtime = Mock()
        runtime.start.side_effect = lambda: calls.append("runtime start")
        desktop = Mock()
        desktop.tick.side_effect = lambda: calls.append("refresh")
        with (
            patch("tacclaw_eval.desktop.tk.Tk", return_value=root),
            patch("tacclaw_eval.desktop._Desktop",
                  side_effect=lambda *args: calls.append("build UI") or desktop),
            patch("tacclaw_eval.desktop.pin_current_thread",
                  side_effect=lambda cpus: calls.append(("affinity", cpus))),
        ):
            self.assertEqual(run_desktop(runtime, prompt="test", ui_cpus=(3,)), 0)
        self.assertEqual(calls, ["build UI", "runtime start", ("affinity", (3,)), "refresh", "mainloop"])

    def test_control_availability_uses_runtime_interlocks_and_prompt(self):
        working = view(phase="running", can_start=False, can_home=False)
        self.assertEqual(_controls(working, "test"),
                         {"deploy": False, "start": False, "stop": True, "home": False,
                          "home-gripper": False, "recover-arm": True, "recover-gripper": True})
        self.assertTrue(_controls(view(), "test")["start"])
        self.assertFalse(_controls(view(), "  ")["start"])
        self.assertFalse(_controls(view("observe"), "test")["home"])
        self.assertTrue(_controls(view(phase="loading"), "")["stop"])

    def test_checkpoint_visibility_and_availability_follow_runtime_view(self):
        empty = view(can_choose_checkpoint=True)
        self.assertEqual(_checkpoint_display(empty)[0], "No checkpoint selected")
        self.assertIn("Deploy", _checkpoint_display(empty)[1])
        configured = view(checkpoint="Configured model", checkpoint_note="Server checkpoint")
        self.assertEqual(_checkpoint_display(configured), ("Configured model", "Server checkpoint"))
        self.assertFalse(_can_choose_checkpoint(configured))
        for phase in ("loading", "selecting", "running", "homing"):
            self.assertFalse(_can_choose_checkpoint(replace(empty, phase=phase)), phase)
        self.assertFalse(_controls(view(phase="selecting"), "test")["deploy"])
        self.assertIsNone(_checkpoint_initial_dir("Configured model"))
        self.assertIsNone(_checkpoint_initial_dir("/directory\0does-not-exist"))

    def test_checkpoint_picker_queues_selection_without_deploy_or_start(self):
        desktop = self.checkpoint_desktop()
        with TemporaryDirectory() as directory:
            desktop.view = replace(desktop.view, checkpoint=directory)
            with patch("tacclaw_eval.desktop.filedialog.askdirectory", return_value="/picked") as picker:
                desktop.choose_checkpoint()
            picker.assert_called_once_with(parent=desktop.root, title="Choose an OpenPI checkpoint directory",
                                           mustexist=True, initialdir=directory)
            self.assertEqual(desktop.view.checkpoint, directory)
        desktop.runtime.request_checkpoint.assert_called_once_with("/picked")
        desktop.runtime.request.assert_not_called()

    def test_checkpoint_picker_defaults_to_repository_storage(self):
        desktop = self.checkpoint_desktop()
        with TemporaryDirectory() as directory:
            root = Path(directory)
            checkpoint_root = root / "checkpoints"
            checkpoint_root.mkdir()
            module_path = root / "tacclaw_eval" / "desktop.py"
            with patch("tacclaw_eval.desktop.__file__", str(module_path)), patch(
                "tacclaw_eval.desktop.filedialog.askdirectory", return_value=""
            ) as picker:
                desktop.choose_checkpoint()
            self.assertEqual(picker.call_args.kwargs["initialdir"], str(checkpoint_root))

    def test_checkpoint_picker_cancellation_and_changed_state_do_not_enqueue(self):
        desktop = self.checkpoint_desktop()
        with patch("tacclaw_eval.desktop.filedialog.askdirectory", return_value=""):
            desktop.choose_checkpoint()
        desktop.runtime.request_checkpoint.assert_not_called()

        def change_state(**kwargs):
            desktop.view = replace(desktop.view, phase="running")
            return "/picked"

        with patch("tacclaw_eval.desktop.filedialog.askdirectory", side_effect=change_state) as picker:
            desktop.choose_checkpoint()
            desktop.choose_checkpoint()
            picker.assert_called_once()
        desktop.runtime.request_checkpoint.assert_not_called()

    @staticmethod
    def checkpoint_desktop():
        desktop = _Desktop.__new__(_Desktop)
        desktop.runtime = Mock()
        desktop.root = Mock()
        desktop.feedback = Mock()
        desktop.view = view(can_choose_checkpoint=True)
        desktop.closed = False
        desktop.dialog = None
        desktop._choosing_checkpoint = False
        desktop._refresh_buttons = Mock()
        return desktop

    def test_only_live_start_and_home_require_explicit_confirmation(self):
        desktop = _Desktop.__new__(_Desktop)
        desktop.prompt = Mock(get=lambda: "  lift cup ")
        desktop._confirm = Mock()
        desktop._dismiss = Mock()
        desktop._submit = Mock()
        desktop.view = view("live")
        desktop.act("start")
        desktop.act("home")
        self.assertEqual([call.args for call in desktop._confirm.call_args_list],
                         [("start", "lift cup"), ("home", "lift cup")])
        desktop._submit.assert_not_called()
        desktop.act("stop")
        desktop._dismiss.assert_called_once()
        desktop._submit.assert_called_once_with("stop", "lift cup")
        desktop.view = view()
        desktop.act("start")
        desktop._submit.assert_called_with("start", "lift cup")
        desktop.act("recover-arm")
        desktop._submit.assert_called_with("recover-arm", "lift cup")

    def test_confirm_rechecks_action_and_prompt_before_queueing(self):
        desktop = _Desktop.__new__(_Desktop)
        desktop.root = Mock()
        desktop.dialog = None
        desktop.prompt = Mock(get=lambda: "lift cup")
        desktop.view = view("live")
        desktop._submit = Mock()
        desktop.feedback = Mock()
        callbacks = {}
        dialog = Mock()

        def button(_parent, label, command, **kwargs):
            callbacks[label] = command
            return Mock()

        with (
            patch("tacclaw_eval.desktop.tk.Toplevel", return_value=dialog),
            patch("tacclaw_eval.desktop.tk.Frame"),
            patch("tacclaw_eval.desktop._label"),
            patch("tacclaw_eval.desktop._button", side_effect=button),
        ):
            desktop.act("start")
            desktop.prompt.get = lambda: "different prompt"
            callbacks["Start live policy"]()
            desktop._submit.assert_not_called()
            desktop.feedback.configure.assert_called_with(text="Action changed. Review the current state.")
            desktop.prompt.get = lambda: "lift cup"
            desktop.act("start")
            callbacks["Start live policy"]()
            desktop._submit.assert_called_once_with("start", "lift cup")
        dialog.grab_set.assert_not_called()

    def test_close_requests_stop_and_cancels_refresh(self):
        desktop = _Desktop.__new__(_Desktop)
        desktop.root = Mock()
        desktop.runtime = Mock()
        desktop.closed = False
        desktop.timer = "timer"
        desktop.close()
        desktop.close()
        desktop.runtime.request.assert_called_once_with("stop")
        desktop.root.after_cancel.assert_called_once_with("timer")
        desktop.root.destroy.assert_called_once()

    def test_confirm_gripper_home_binds_generation_and_f8_stays_available(self):
        desktop = self.checkpoint_desktop()
        desktop.prompt = Mock(get=lambda: "")
        desktop._submit = Mock()
        desktop.view = view("live", statuses={"gripper": WorkerStatus("ready", generation=7)},
                            can_home_gripper=True)
        callbacks = {}

        def button(_parent, name, callback, **kwargs):
            callbacks[name] = callback
            return Mock()

        with (patch("tacclaw_eval.desktop.tk.Toplevel"), patch("tacclaw_eval.desktop.tk.Frame"),
              patch("tacclaw_eval.desktop._label") as label, patch("tacclaw_eval.desktop._button", side_effect=button)):
            desktop.act("home-gripper")
            detail = label.call_args.args[1]
            self.assertIn("torque", detail)
            self.assertIn("closed and open", detail)
            self.assertIn("software Stop", detail)
            desktop.view = replace(desktop.view, statuses={"gripper": WorkerStatus("ready", generation=8)})
            callbacks["Home gripper"]()
            desktop._submit.assert_not_called()
            desktop.act("home-gripper")
            callbacks["Home gripper"]()
            desktop._submit.assert_called_once_with("home-gripper", "", expected_generation=8)
        allowed = _controls(replace(desktop.view, phase="homing-gripper", can_home_gripper=False,
                                    can_start=False, can_home=False), "")
        self.assertEqual([cmd for cmd, enabled in allowed.items() if enabled], ["stop"])

    def test_preview_rgb_color_and_fixed_flow_magnitude(self):
        camera = np.zeros((4, 8, 3), dtype=np.uint8)
        camera[..., 0] = 230
        frame = Frame("camera", camera, 1, 1, "board")
        preview = _preview_rgb(frame, (4, 4))
        self.assertEqual(preview.shape, (2, 4, 3))
        self.assertTrue(np.all(preview[..., 0] == 230))
        self.assertFalse(preview[..., 2].any())
        flow = np.zeros((2, 2, 2), dtype=np.float32)
        flow[0, 0] = (0.3, 0.4)
        flow[0, 1] = (0.0, 0.5)
        flow[1, 0] = (1.0, 0.0)
        flow[1, 1] = (2.0, 0.0)
        image = _preview_rgb(Frame("left", flow, 1, 1, "board"), (2, 2))
        np.testing.assert_array_equal(image[0, 0], image[0, 1])
        np.testing.assert_array_equal(image[1, 0], image[1, 1])
        self.assertFalse(np.array_equal(image[0, 0], image[1, 0]))
        self.assertEqual(flow[1, 1, 0], 2.0)

    def test_preview_converts_only_on_frame_or_size_change(self):
        preview = _Preview.__new__(_Preview)
        preview.canvas = Mock(winfo_width=lambda: 120, winfo_height=lambda: 80)
        preview.age = Mock()
        preview.force = None
        preview.image = "image canvas item"
        preview.placeholder = "placeholder canvas item"
        preview.size = preview.key = preview.photo = None
        frame = Frame("camera", np.zeros((4, 8, 3), dtype=np.uint8), 1, 1, "board")
        with patch("tacclaw_eval.desktop.ImageTk.PhotoImage", return_value="image") as build:
            preview.update(frame, 1)
            preview.update(frame, 2)
            build.assert_called_once()
            preview.canvas.winfo_height = lambda: 90
            preview.update(frame, 3)
            self.assertEqual(build.call_count, 2)
            preview.update(None, 4)
            self.assertIsNone(preview.photo)
        self.assertNotEqual(_frame_key(frame, (12, 8)),
                            _frame_key(replace(frame, boot_id="new"), (12, 8)))

    def test_measured_values_errors_and_timing_use_runtime_snapshot(self):
        arm = ArmState(1_000_000, (0.1, 0.2, 0.3, 0, 0, 0), (0.0,) * 7, 0.997, 2, 2)
        gripper = GripperState(2_000_000, 0.01234, 35)
        measured, opening = _measurements(view(arm=arm, gripper=gripper), 12_000_000)
        self.assertIn("+0.100", measured)
        self.assertIn("99.7%", measured)
        self.assertIn("Mode 2", measured)
        self.assertIn("12.3 mm", opening)
        self.assertIn("SDK position (0–1000) 35", opening)
        counts = replace(gripper, width_m=None, raw_position=-8512, position_unit="encoder_counts")
        self.assertIn("Encoder counts -8512", _measurements(view(gripper=counts), 0)[1])
        self.assertIn("10 ms ago", opening)
        self.assertIn("Uncalibrated", _measurements(view(gripper=replace(gripper, width_m=None)), 0)[1])
        headline, detail = _lane_text("arm", WorkerStatus("backoff", "Timeout", 1, 3, 2), 1_000_003)
        self.assertIn("Retries 2", headline)
        self.assertEqual(detail, "Timeout")
        self.assertIn("unavailable", _force_text(None))
        self.assertIn("Torque", _force_text((0.0,) * 6))
        stats = {"sensors": {"camera": {"age_ns": 1_100_000, "bundle_skew_ns": 9_100_000,
                                        "decode": {"p95_ns": 2_500_000}, "lost": 2}}}
        self.assertIn("decode 2.5 ms p95", _sensor_text(stats))
        self.assertIn("skew  9.1 ms", _sensor_text(stats))
        stats["devices"] = {"arm": {"queue_p50_ms": 1, "queue_p95_ms": 2, "sent": 3}}
        diagnostics = _diagnostic_text(view(stats=stats, statuses={"arm": WorkerStatus("fault", "Test error")}))
        self.assertIn("Queue 1.00 / 2.00", diagnostics)
        self.assertIn("Sent 3", diagnostics)
        self.assertIn("Franka  ·  Test error", diagnostics)
