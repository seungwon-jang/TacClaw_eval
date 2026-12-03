import asyncio
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from tacclaw_eval.contracts import ArmState, Frame, GripperState, Observation, SensorBundle
from tacclaw_eval.policy import (
    HANDOFF_FLOW,
    MockPolicy,
    OpenPiPolicy,
    PolicyManifest,
    _OpenPiTransport,
    _handoff_flow,
    decode_actions,
    preprocess_observation,
    verify_parity_fixture,
)
from tacclaw_eval.poses import encode_delta_action, matrix_to_pose6, pose6_to_matrix


EXAMPLE = Path(__file__).resolve().parents[1] / "configs/policies/openpi/single_arm_flow_v1.example.json"


def settings():
    source = json.loads(EXAMPLE.read_text(encoding="utf-8"))
    for spec in source["images"].values():
        spec.update(source_hw=[2, 3], crop_xywh=[1, 0, 2, 2], output_hw=[1, 1],
                    interpolation="nearest")
    source["images"]["left"]["magnitude_scale"] = 2.0
    source["images"]["right"]["magnitude_scale"] = 1.0
    source["action"].update(horizon=3, exec_horizon=2)
    return source


def observation():
    rgb = np.array([[[3, 9, 26], [80, 33, 190], [200, 8, 3]],
                    [[7, 99, 13], [16, 200, 13], [100, 35, 200]]], dtype=np.uint8)
    left = np.full((2, 3, 2), (1.0, -0.5), dtype=np.float32)
    right = np.full((2, 3, 2), (-2.0, 0.5), dtype=np.float32)
    frames = {
        role: Frame(role, data, 1, 2, "boot")
        for role, data in (("camera", rgb), ("left", left), ("right", right))
    }
    return Observation(
        SensorBundle(frames, 2, 0),
        ArmState(2, (0.4, 0.1, 0.2, 1.0, 0.3, -0.2), (0.0,) * 7, 1.0, 0, 2),
        GripperState(2, 0.065, 650),
        "place the cube",
    )


def response():
    return {"actions": np.array([
        [0.4, 0, 0.25, 1, 0, 0, 0.05],
        [0.5, 0, 0.25, 1, 0, 0, 0.05],
        [0.6, 0, 0.25, 1, 0, 0, 0.05],
    ], dtype=np.float32)}


class PolicyTests(unittest.TestCase):
    def test_handoff_vector_filter_threshold_rounding_saturation_and_idempotence(self):
        raw = np.array([[(.011, .016), (.012, .016), (.015, -.015), (.01949, 0.),
                         (.0195, 0.), (.0205, -.0215), (-.0205, .0215), (-8., 10.)]], np.float32)
        expected = np.array([[(0., 0.), (.012, .016), (.015, -.015), (0., 0.),
                              (.020, 0.), (.020, -.022), (-.020, .022), (-2., 3.)]])
        actual = _handoff_flow(raw)
        np.testing.assert_array_equal(actual, expected)
        np.testing.assert_array_equal(_handoff_flow(actual.astype(np.float32)), actual)

    def test_handoff_filter_is_bound_to_nominal_mm_and_manifest(self):
        source = settings()
        legacy = PolicyManifest.from_dict(source)
        source["images"]["left"]["canonicalization"] = HANDOFF_FLOW
        with self.assertRaisesRegex(ValueError, "source_units"):
            PolicyManifest.from_dict(source)
        source["images"]["left"]["source_units"] = "mm"
        chosen = PolicyManifest.from_dict(source)
        source["images"]["left"]["canonicalization"] = "unknown"
        with self.assertRaisesRegex(ValueError, "canonicalization"):
            PolicyManifest.from_dict(source)
        obs = observation()
        frames = dict(obs.sensors.frames)
        frames["left"] = replace(frames["left"], data=np.full_like(frames["left"].data, .01))
        obs = replace(obs, sensors=replace(obs.sensors, frames=frames))
        old = preprocess_observation(legacy, obs)["images"]
        new = preprocess_observation(chosen, obs)["images"]
        self.assertNotEqual(legacy.contract_sha256, chosen.contract_sha256)
        np.testing.assert_array_equal(old["left_pad"], [[[129, 129, 2]]])
        np.testing.assert_array_equal(new["left_pad"], [[[128, 128, 0]]])
        np.testing.assert_array_equal(old["right_pad"], new["right_pad"])

    def test_preprocessing_order_layout_units_and_tactile_influence(self):
        manifest = PolicyManifest.from_dict(settings())
        obs = observation()
        output = preprocess_observation(manifest, obs)
        images = output["images"]
        self.assertEqual(tuple(images), ("wrist_rgb", "left_pad", "right_pad"))
        expected = ([80, 33, 190], [255, 64, 143], [0, 191, 255])
        for image, pixels in zip(images.values(), expected):
            self.assertEqual(image.dtype, np.uint8)
            np.testing.assert_array_equal(image, [[pixels]])
        state = np.array([0.4, 0.1, 0.2, 1, 0.3, -0.2, 0.065], dtype=np.float32)
        self.assertEqual(output["state"].dtype, np.float32)
        np.testing.assert_array_equal(output["state"], state)
        self.assertEqual(output["prompt"], obs.prompt)

        frames = dict(obs.sensors.frames)
        frames["left"] = replace(frames["left"], data=np.zeros((2, 3, 2), dtype=np.float32))
        new = preprocess_observation(manifest, replace(obs, sensors=replace(obs.sensors, frames=frames)))
        np.testing.assert_array_equal(new["images"]["wrist_rgb"], images["wrist_rgb"])
        np.testing.assert_array_equal(new["images"]["right_pad"], images["right_pad"])
        np.testing.assert_array_equal(new["images"]["left_pad"], [[[128, 128, 0]]])

    def test_invalid_inputs_and_contract_rejected(self):
        manifest = PolicyManifest.from_dict(settings())
        obs = observation()
        frames = dict(obs.sensors.frames)
        del frames["right"]
        invalid = replace(obs, sensors=replace(obs.sensors, frames=frames))
        with self.assertRaisesRegex(ValueError, "missing right"):
            preprocess_observation(manifest, invalid)
        for invalid_flow in (np.zeros((1, 3, 2), np.float32), np.full((2, 3, 2), np.nan, np.float32)):
            with self.subTest(shape=invalid_flow.shape):
                frames = dict(obs.sensors.frames)
                frames["left"] = replace(frames["left"], data=invalid_flow)
                with self.assertRaisesRegex(ValueError, "left"):
                    preprocess_observation(manifest, replace(obs, sensors=replace(obs.sensors, frames=frames)))
        for section, key, value in (
            ("left", "source_quantity", "depth"),
            ("right", "axes", ["image_x_left", "image_y_down"]),
            ("right", "component_scale", [-1, 1]),
            ("action", "mode", "relative"),
            ("state", "frame", "flange"),
        ):
            with self.subTest(section=section, field=key):
                source = settings()
                target = source["images"] if section in ("left", "right") else source
                target[section][key] = value
                with self.assertRaises(ValueError):
                    PolicyManifest.from_dict(source)

    def test_decode_validates_full_chunk_before_returning_execution_horizon(self):
        manifest = PolicyManifest.from_dict(settings())
        actions = decode_actions(manifest, response())
        self.assertEqual(len(actions), 2)
        self.assertAlmostEqual(actions[0].pose6[0], 0.4)
        self.assertAlmostEqual(actions[1].width_m, 0.05)
        boundary = response()
        boundary["actions"][0, 6] = 0.10
        self.assertAlmostEqual(decode_actions(manifest, boundary)[0].width_m, 0.10)
        boundary["actions"][0, 6] = np.nextafter(np.float32(0.10), np.float32(1))
        with self.assertRaisesRegex(ValueError, "manifest range"):
            decode_actions(manifest, boundary)
        for index, value in (((2, 0), np.nan), ((2, 6), -0.01), ((2, 0), 0.8)):
            with self.subTest(index=index, value=value):
                invalid = response()
                invalid["actions"][index] = value
                with self.assertRaises(ValueError):
                    decode_actions(manifest, invalid)
        invalid = response()
        invalid["actions"][2, 3:6] = 2.0
        with self.assertRaisesRegex(ValueError, "rotation-vector"):
            decode_actions(manifest, invalid)
        with self.assertRaisesRegex(ValueError, "array of shape"):
            decode_actions(manifest, {"actions": [[0.4] * 7] * 3})

    def test_first_action_offset_is_explicit_checkpoint_contract(self):
        source = settings()
        self.assertEqual(MockPolicy.first_action_offset_ticks, 1)
        default = PolicyManifest.from_dict(source)
        self.assertEqual(default.first_action_offset_ticks, 1)
        source["action"]["first_step_offset_ticks"] = 0
        current_tick = PolicyManifest.from_dict(source)
        self.assertNotEqual(default.contract_sha256, current_tick.contract_sha256)
        self.assertEqual(OpenPiPolicy(current_tick, "ws://example:8000").first_action_offset_ticks, 0)
        for invalid in (-1, 1025, 1.5, True):
            source["action"]["first_step_offset_ticks"] = invalid
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "first_step_offset_ticks"):
                PolicyManifest.from_dict(source)
        del source["action"]["first_step_offset_ticks"]
        with self.assertRaisesRegex(ValueError, "first_step_offset_ticks"):
            PolicyManifest.from_dict(source)

    def test_delta_targets_recover_future_ee_in_the_request_frame(self):
        source = settings()
        source["example_only"] = False
        source["action"].update(mode="delta_ee_pose", frame="observation_EE", horizon=2,
                                min=[-0.2] * 3 + [-3.15] * 3 + [0.0],
                                max=[0.2] * 3 + [3.15] * 3 + [0.1])
        manifest = PolicyManifest.from_dict(source)
        anchor = np.array([[0., -1., 0., .4], [1., 0., 0., .1],
                           [0., 0., 1., .35], [0., 0., 0., 1.]])
        future = [
            np.array([[0., 0., 1., .4], [1., 0., 0., .12],
                      [0., 1., 0., .35], [0., 0., 0., 1.]]),
            np.array([[0., -1., 0., .37], [0., 0., -1., .1],
                      [1., 0., 0., .35], [0., 0., 0., 1.]]),
        ]
        widths = [.032, .041]
        labels = np.stack([encode_delta_action(anchor, target, width)
                           for target, width in zip(future, widths)])
        np.testing.assert_allclose(labels, [[.02, 0., 0., np.pi / 2, 0., 0., .032],
                                            [0., .03, 0., 0., -np.pi / 2, 0., .041]], atol=1e-7)
        moved_base = np.array([[1., 0., 0., .13], [0., 0., -1., -.18],
                               [0., 1., 0., .28], [0., 0., 0., 1.]])
        obs = observation()
        obs = replace(obs, arm=replace(obs.arm, pose6=tuple(matrix_to_pose6(moved_base @ anchor))))
        with patch("tacclaw_eval.policy._OpenPiTransport") as connector:
            wire = connector.return_value
            wire.prepare.return_value = {"tacclaw_eval": manifest.server_metadata()}
            wire.infer.return_value = {"actions": labels}
            policy = OpenPiPolicy(manifest, "ws://example:8000", require_parity=False)
            policy.prepare()
            actions = policy.infer(obs)
            policy.close()
            np.testing.assert_allclose(wire.infer.call_args.args[0]["state"][:6], obs.arm.pose6)
        for action, expected, width in zip(actions, future, widths):
            np.testing.assert_allclose(pose6_to_matrix(action.pose6), moved_base @ expected, atol=1e-7)
            self.assertAlmostEqual(action.width_m, width)

        with self.assertRaisesRegex(ValueError, "pose6"):
            decode_actions(manifest, {"actions": labels})
        source["action"]["frame"] = "franka_base_O_T_EE"
        with self.assertRaisesRegex(ValueError, "action.frame"):
            PolicyManifest.from_dict(source)
        source["action"].update(frame="observation_EE", first_step_offset_ticks=0)
        with self.assertRaisesRegex(ValueError, "first_step_offset_ticks"):
            PolicyManifest.from_dict(source)
        with self.assertRaisesRegex(ValueError, "SE\\(3\\)"):
            encode_delta_action(anchor, np.diag([-1, 1, 1, 1]), 0.04)

    def test_mock_changes_with_each_modality_and_prompt(self):
        policy = MockPolicy()
        obs = observation()
        policy.prepare()
        baseline = policy.infer(obs)
        self.assertEqual(baseline, policy.infer(obs))
        for role, frame in obs.sensors.frames.items():
            frames = dict(obs.sensors.frames)
            frames[role] = replace(frame, data=np.zeros_like(frame.data))
            changed = replace(obs, sensors=replace(obs.sensors, frames=frames))
            self.assertNotEqual(baseline, policy.infer(changed))
        self.assertNotEqual(baseline, policy.infer(replace(obs, prompt="open")))
        policy.close()
        with self.assertRaises(RuntimeError):
            policy.infer(obs)

    def test_training_parity_is_required_before_network_and_metadata_is_checked(self):
        source = settings()
        source["example_only"] = False
        manifest = PolicyManifest.from_dict(source)
        with patch("tacclaw_eval.policy._OpenPiTransport") as connector:
            with self.assertRaisesRegex(ValueError, "example-only"):
                OpenPiPolicy(PolicyManifest.load(EXAMPLE), "ws://example:8000").prepare()
            with self.assertRaisesRegex(ValueError, "fixture"):
                OpenPiPolicy(manifest, "ws://example:8000").prepare()
            connector.assert_not_called()

            test = observation()
            rgb = np.full((2, 3, 3), [25, 50, 100], np.uint8)
            success, jpeg = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            self.assertTrue(success)
            fixture = {
                "contract_sha256": manifest.contract_sha256, "camera_jpeg": jpeg,
                "left": test.sensors.frames["left"].data,
                "right": test.sensors.frames["right"].data,
                "state": (*test.arm.pose6, test.gripper.width_m), "prompt": test.prompt,
                # OpenCV JPEG encoding/decoding of the uniform color is (24, 50, 99).
                "expected_camera": np.array([[[24, 50, 99]]], dtype=np.uint8),
                "expected_left": np.array([[[255, 64, 143]]], dtype=np.uint8),
                "expected_right": np.array([[[0, 191, 255]]], dtype=np.uint8),
                "expected_state": np.array([0.4, 0.1, 0.2, 1, 0.3, -0.2, 0.065], dtype=np.float32),
            }
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "training-reference.npz"
                np.savez(path, **fixture)
                verify_parity_fixture(manifest, path)
                policy = OpenPiPolicy(manifest, "ws://example:8000", parity_fixture=path)
                wire = connector.return_value
                wire.prepare.return_value = {"tacclaw_eval": {"model_id": "wrong"}}
                with self.assertRaisesRegex(ValueError, "metadata"):
                    policy.prepare()
                wire.close.assert_called_once()
                wire.prepare.return_value = {"tacclaw_eval": manifest.server_metadata()}
                wire.infer.return_value = response()
                policy.prepare()
                self.assertEqual(len(policy.infer(test)), 2)
                self.assertEqual(wire.infer.call_args.kwargs, {})
                self.assertIsNone(policy.warmup(test))
                self.assertEqual(wire.infer.call_args.kwargs, {"timeout_s": 30.0})
                wire.infer.side_effect = TimeoutError
                with self.assertRaises(TimeoutError):
                    policy.infer(test)
                with self.assertRaisesRegex(RuntimeError, "deploy"):
                    policy.infer(test)

                warmup_policy = OpenPiPolicy(
                    manifest, "ws://example:8000", parity_fixture=path, warmup_timeout_s=12,
                )
                wire.infer.side_effect = None
                wire.infer.return_value = {"actions": np.zeros((3, 6), np.float32)}
                warmup_policy.prepare()
                with self.assertRaisesRegex(ValueError, "array of shape"):
                    warmup_policy.warmup(test)
                self.assertEqual(wire.infer.call_args.kwargs, {"timeout_s": 12.0})
                with self.assertRaisesRegex(RuntimeError, "deploy"):
                    warmup_policy.infer(test)

                fixture["expected_left"].fill(0)
                np.savez(path, **fixture)
                connector.reset_mock()
                with self.assertRaisesRegex(ValueError, "differs for left"):
                    policy.prepare()
                connector.assert_not_called()
                del fixture["expected_left"]
                np.savez(path, **fixture)
                with self.assertRaisesRegex(ValueError, "missing: expected_left"):
                    policy.prepare()
                connector.assert_not_called()

    def test_wire_total_deadline_covers_send_and_receive(self):
        class Wire:
            async def send(self, payload):
                if payload == b"send":
                    await asyncio.Future()

            async def recv(self):
                await asyncio.Future()

        wire = _OpenPiTransport.__new__(_OpenPiTransport)
        wire._loop = asyncio.new_event_loop()
        wire._timeout = 0.01
        wire._shutdown = None
        wire._ws = Wire()
        try:
            for payload in (b"send", b"receive"):
                with self.subTest(payload=payload), self.assertRaisesRegex(TimeoutError, "deadline"):
                    wire._run(wire._request(payload))
            wire._pack = lambda payload: payload
            with self.assertRaisesRegex(TimeoutError, "0.005 s deadline"):
                wire.infer(b"receive", timeout_s=0.005)
        finally:
            wire._loop.close()


if __name__ == "__main__":
    unittest.main()
