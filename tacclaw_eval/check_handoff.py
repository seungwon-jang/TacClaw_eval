"""Check one exported demonstration against the online policy boundary without hardware."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .contracts import Frame, Observation, SensorBundle
from .devices import MockArm, MockGripper
from .handoff import HandoffDataset, load_reader
from .policy import PolicyManifest, decode_actions, preprocess_observation
from .poses import matrix_to_pose6, pose6_to_matrix


def _reference_state(arrays, meta, hand, calibration, posebase_from_vendorbase, angle_index):
    pose = meta["common_pose"][hand]["base_xyz_xyzw"]
    world_from_posebase = np.eye(4)
    world_from_posebase[:3, 3] = pose[:3]
    world_from_posebase[:3, :3] = Rotation.from_quat(pose[3:]).as_matrix()
    base_from_ee = (calibration["T_franka_base_from_world"] @ world_from_posebase
                    @ posebase_from_vendorbase @ calibration["T_vendorbase_from_ee"])
    angle = arrays["observation.state"][angle_index]
    width_m = np.interp(angle, calibration["encoder_rad"], calibration["width_m"])
    return base_from_ee, width_m


def check(handoff_path, reader_path, manifest, calibration, frame):
    hand = calibration["hand"]
    reader = load_reader(reader_path)
    handoff = json.loads(handoff_path.read_text())
    root = handoff_path.parent
    dataset_dir = reader.relative_artifact(root, handoff["artifacts"]["lerobot"])
    info = json.loads((dataset_dir / "meta/info.json").read_text())
    angle_index = info["features"]["observation.state"]["names"].index(f"{hand}_Position_Rad")
    report = reader.relative_artifact(root, handoff["artifacts"]["sensor_grid_report"])
    basis = np.array(json.loads(report.read_text())["T_posebase_from_vendorbase"][hand])
    prompt = "Offline handoff verification"
    dataset = HandoffDataset(handoff_path, reader_path=reader_path, hand=hand, manifest=manifest,
                             calibration=calibration, prompt=prompt, audit_only=True)
    sample = dataset.sample(frame)
    index = dataset.episode_index
    length = reader.select_episode(dataset_dir, index)["length"]
    arrays, meta = reader.read_handoff(handoff_path, index, frame)
    anchor, width_m = _reference_state(arrays, meta, hand, calibration, basis, angle_index)

    # Build the online Observation independently from the producer's complete reference sample.
    decoded = {"camera": arrays[f"observation.images.cam_{hand}_wrist"].transpose(1, 2, 0)}
    for pad in ("left", "right"):
        spec = calibration["pads"][pad]
        native = arrays[f"observation.deformation.{hand}_gripper_{pad}_tactile"]
        xy = native[spec["planes"]].transpose(1, 2, 0).astype(np.float32)
        decoded[pad] = (xy - np.asarray(spec["zero"], np.float32)) * np.asarray(spec["gain"], np.float32)
    stamp = meta["common_pose"]["timestamp_unix_ns"]
    frames = {k: Frame(k, v, stamp, stamp, "offline-replay") for k, v in decoded.items()}
    observation = Observation(SensorBundle(frames, stamp, 0), MockArm(matrix_to_pose6(anchor)).read(),
                              MockGripper(width_m).read(), prompt)
    online = preprocess_observation(manifest, observation)
    for role, spec in zip(("camera", "left", "right"), manifest.images):
        np.testing.assert_allclose(sample.raw_frames[role], decoded[role], rtol=0, atol=1e-6)
        np.testing.assert_array_equal(online[manifest.image_key][spec.key],
                                      sample.inputs[manifest.image_key][spec.key], strict=True)
    np.testing.assert_array_equal(online[manifest.state_key], sample.inputs[manifest.state_key], strict=True)
    if sample.inputs[manifest.prompt_key] != online[manifest.prompt_key]:
        raise ValueError("Offline and online prompts differ")

    # Reference the future endpoints through the full reader, independent of the indexed loader.
    for i in {0, manifest.action_horizon - 1}:
        future_frame = frame + manifest.first_action_offset_ticks + i
        arrays_k, meta_k = reader.read_handoff(handoff_path, index, future_frame)
        future, width_k = _reference_state(arrays_k, meta_k, hand, calibration, basis, angle_index)
        np.testing.assert_allclose(anchor @ pose6_to_matrix(sample.actions[i, :6]), future, atol=1e-6, rtol=0)
        np.testing.assert_allclose(sample.actions[i, 6], width_k, atol=1e-7, rtol=0)

    # Shift and rotate the mock base to detect a label accidentally expressed in world axes.
    mock = MockArm((0.41, -0.08, 0.35, 0.35, -0.22, 0.91))
    gripper = MockGripper(width_m)
    initial = mock.read().pose6
    base_change = pose6_to_matrix(initial) @ np.linalg.inv(anchor)
    commands = decode_actions(manifest, {manifest.action_key: sample.actions}, initial)
    position_errors, rotation_errors = [], []
    for i, action in enumerate(commands):
        mock.target(action.pose6)
        gripper.target(action.width_m)
        ref = base_change @ pose6_to_matrix(sample.absolute_states[i + 1][:6])
        result = pose6_to_matrix(mock.read().pose6)
        position_errors.append(float(np.linalg.norm(result[:3, 3] - ref[:3, 3])))
        rotation_errors.append(float(Rotation.from_matrix(ref[:3, :3].T @ result[:3, :3]).magnitude()))
        np.testing.assert_allclose(gripper.read().width_m, sample.absolute_states[i + 1][6], atol=1e-7, rtol=0)
    if max(position_errors) > 1e-6 or max(rotation_errors) > 1e-6:
        raise ValueError("Relative-to-absolute mock replay disagrees with the demonstrated future")
    return {
        "episode": handoff["episode"], "data_uuid": handoff["data_uuid"], "hand": hand,
        "audit_only": True, "rows": int(length), "frame": frame, "frame_range": dataset.frame_range, "eligible_starts": len(dataset),
        "reference_features": len(arrays),
        "identical_images": [spec.key for spec in manifest.images], "identical_state_and_prompt": True,
        "actions_shape": list(sample.actions.shape),
        "future_frame_range": [int(sample.future_frames[0]), int(sample.future_frames[-1])],
        "mock_commands": len(commands), "mock_position_error_max_m": max(position_errors),
        "mock_orientation_error_max_rad": max(rotation_errors),
        "sensor_grid_offsets_ns": sample.source_offsets_ns,
        "calibration_id": calibration["calibration_id"],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("handoff", type=Path)
    parser.add_argument("--reader", type=Path, required=True, help="Path to preprocess read_episode.py")
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--frame", type=int, required=True)
    args = parser.parse_args()
    print(json.dumps(check(args.handoff, args.reader, PolicyManifest.load(args.manifest),
                           json.loads(args.calibration.read_text()), args.frame), indent=2))


if __name__ == "__main__":
    main()
