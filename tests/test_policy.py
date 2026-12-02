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
    MockPolicy,
    OpenPiPolicy,
    PolicyManifest,
    _OpenPiTransport,
    decode_actions,
    preprocess_observation,
    verify_parity_fixture,
)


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
