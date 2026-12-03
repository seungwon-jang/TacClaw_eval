import unittest

import numpy as np

from tacclaw_eval.handoff import HandoffDataset, _convert_pad, _pad_spec, _valid_frames, _width_curve
from tacclaw_eval.policy import HANDOFF_FLOW


class HandoffTests(unittest.TestCase):
    def test_selected_hand_must_be_valid_through_end_inclusive(self):
        # A missing row in the gap before the first supervised target invalidates the sample too.
        valid = [True, False, True, True, True, True, True, True]
        self.assertEqual(_valid_frames(valid, (0, 6), 3), (2, 3))
        self.assertEqual(_valid_frames(valid, (3, 4), 3), ())
        with self.assertRaisesRegex(ValueError, "outside"):
            _valid_frames(valid, (0, len(valid)), 1)

    def test_native_gbr_plane_selection_signed_gain_and_serial_check(self):
        gbr = np.array([[[29999, 30000]], [[55555, 55555]], [[30002, 30010]]], dtype=np.uint16)
        spec = dict(serial="pad-A", planes=[2, 0], zero=[30000, 30000], gain=[0.5, -0.5])
        meta = {"serial": "pad-A", "deformation_quant": {"min_val": -2, "max_val": 3, "scale": 1000}}
        flow = _convert_pad(gbr, _pad_spec(spec, meta))
        self.assertEqual(flow.dtype, np.float32)
        np.testing.assert_array_equal(flow, [[[1, 0.5], [5, 0]]])
        with self.assertRaisesRegex(ValueError, "serial"):
            _pad_spec(spec, {"serial": "pad-B"})
        with self.assertRaisesRegex(ValueError, "plane"):
            _pad_spec(dict(spec, planes=[1, 1]), meta)
        canonical = dict(spec, gain=[0.001, 0.001])
        _pad_spec(canonical, meta, HANDOFF_FLOW)
        with self.assertRaisesRegex(ValueError, "q1000"):
            _pad_spec(spec, meta, HANDOFF_FLOW)
        with self.assertRaisesRegex(ValueError, "q1000"):
            _pad_spec(canonical, dict(meta, deformation_quant=dict(min_val=0, max_val=3, scale=1000)),
                      HANDOFF_FLOW)

    def test_width_calibration_is_monotone_and_never_extrapolates(self):
        with self.assertRaisesRegex(ValueError, "monotone"):
            _width_curve(dict(encoder_rad=[-1, 0, 1], width_m=[0.08, 0.01, 0.03]))
        # Isolate conversion of an indexed row from media I/O.
        demo = HandoffDataset.__new__(HandoffDataset)
        demo.hand = "right"
        demo.angle_knots, demo.width_knots = _width_curve(dict(encoder_rad=[-1, 0], width_m=[0.08, 0]))
        demo.poses = [{"right": {"base_xyz_xyzw": [0, 1, 0, 0, 0, 2**-0.5, 2**-0.5]}}]
        demo.base_from_world = np.eye(4)
        demo.base_from_world[0, 3] = 2
        demo.posebase_from_ee = np.eye(4)
        demo.posebase_from_ee[0, 3] = 0.5
        demo.angles = [-0.25]
        transform, width = demo._state(0)
        # The tool offset is in rotated local axes; the base offset is in world axes.
        np.testing.assert_allclose(transform[:3, 3], [2., 1.5, 0.])
        self.assertAlmostEqual(width, 0.02)
        demo.angles = [0.01]
        with self.assertRaisesRegex(ValueError, "outside measured"):
            demo._state(0)

    def test_audit_values_cannot_be_returned_by_training_index(self):
        demo = HandoffDataset.__new__(HandoffDataset)
        demo.audit_only = True
        with self.assertRaisesRegex(ValueError, "audit-only"):
            demo[0]
