import unittest
from decimal import Decimal

from tacclaw_eval.handoff import _board_task_range, _valid_frames


class BoardTaskTests(unittest.TestCase):
    def setUp(self):
        # Ticks cover board sighting, three marked task frames, then board revisit.
        self.ticks = [1_000_000_000 + (i * 1_000_000_000 + 15) // 30 for i in range(5)]
        marks = {"task_start_s": Decimal("1.033333333"), "task_stop_s": Decimal("1.100000000")}
        self.recorder = {"data_uuid": "one", **marks}
        self.header = {"episode": "sample", "data_uuid": "one", "reference_id": "wall-1", "task_time_crop": False,
                       "vendor_frames": dict.fromkeys(("left", "right"), "apriltag_frame"),
                       "recorder_task_markers": {key: float(value) for key, value in marks.items()}}
        self.quality = {"sides": [{"side": side, "coordinate_frame": "apriltag_frame",
                                   "quality_verdict": "usable", "trajectory_status": "success"}
                                  for side in ("left", "right")]}
        self.join = {"source_episode": "sample", "reference_id": "wall-1", "rows": 5,
                     "reference_frame": "apriltag_frame", "task_window_unix_ns": None}

    def interval(self, requested=None, audit=False):
        return _board_task_range(self.header, self.quality, self.recorder, self.join,
                                self.ticks, requested, audit)

    def test_marks_exclude_board_view_and_revisit_from_complete_horizon(self):
        self.assertEqual(self.interval(), (1, 3))
        self.assertEqual(_valid_frames([True]*5, self.interval(), 2), (1,))
        with self.assertRaisesRegex(ValueError, "inside"):
            self.interval((1, 4))
        self.header["task_time_crop"] = True
        self.join["task_window_unix_ns"] = [self.ticks[1], self.ticks[3]]
        with self.assertRaisesRegex(ValueError, "window"):
            self.interval()
        self.ticks = self.ticks[1:4]
        self.join["rows"] = 3
        self.assertEqual(self.interval(), (0, 2))

    def test_requires_two_usable_hands_and_same_placement(self):
        self.quality["sides"][1]["quality_verdict"] = "poor"
        with self.assertRaisesRegex(ValueError, "both recorded hands"):
            self.interval()
        self.quality["sides"][1]["quality_verdict"] = "usable"
        self.join["reference_id"] = "moved"
        with self.assertRaisesRegex(ValueError, "placement"):
            self.interval()

    def test_zero_markers_only_allow_uncropped_audit(self):
        for k in self.header["recorder_task_markers"]:
            self.recorder[k] = self.header["recorder_task_markers"][k] = 0
        with self.assertRaisesRegex(ValueError, "nonzero"):
            self.interval()
        self.assertEqual(self.interval(audit=True), (0, 4))
