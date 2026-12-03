"""Single-arm, observation-anchored EE samples from a v1 TacClaw_preprocess export."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from decimal import Decimal
from fractions import Fraction
from functools import lru_cache
import importlib.util
import io
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .policy import HANDOFF_FLOW, preprocess_inputs
from .poses import encode_delta_action, matrix_to_pose6, validate_transform


@lru_cache(maxsize=4)
def load_reader(path):
    # This is the trusted preprocessing checkout, never a module from the data package.
    spec = importlib.util.spec_from_file_location("tacclaw_preprocess_reader", path)
    if spec is None or spec.loader is None:
        raise ValueError(f"expected path to preprocessing read_episode.py, got {path}")
    reader = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(reader)
    return reader


class _SidecarRow:
    """Present an indexed CSV record to the reference reader's path-based map_record()."""

    def __init__(self, row):
        self.row = row

    def open(self, *, newline):
        stream = io.StringIO(newline=newline)
        writer = csv.DictWriter(stream, fieldnames=self.row)
        writer.writeheader()
        writer.writerow(self.row)
        stream.seek(0)
        return stream


def _valid_frames(valid, frame_range, last_offset):
    if len(frame_range) != 2 or any(type(n) is not int for n in frame_range):
        raise ValueError("frame_range must contain two inclusive integer frame IDs")
    start, stop = frame_range
    if not 0 <= start <= stop < len(valid):
        raise ValueError("frame_range outside episode")
    # Prefix counts also check the intermediate ticks before the first future label.
    invalid = np.r_[0, np.cumsum(~np.asarray(valid, dtype=bool))]
    return tuple(t for t in range(start, stop - last_offset + 1)
                 if invalid[t] == invalid[t + last_offset + 1])


def _board_task_range(header, quality, recorder, join, ticks, requested, audit_only):
    expected = {"left": "apriltag_frame", "right": "apriltag_frame"}
    sides = quality["sides"]
    usable = {s["side"]: s["coordinate_frame"] for s in sides
              if s["trajectory_status"] == "success" and s["quality_verdict"] == "usable"}
    if len(sides) != 2 or usable != expected or header["vendor_frames"] != expected:
        raise ValueError("both recorded hands must have usable AprilGrid-aligned trajectories")
    if (recorder["data_uuid"] != header["data_uuid"]
            or join["source_episode"] != header["episode"]
            or (join["reference_frame"], join["reference_id"]) != ("apriltag_frame", header["reference_id"])):
        raise ValueError("AprilGrid placement or source recording differs across artifacts")
    ticks = np.asarray(ticks, dtype=np.int64)
    if len(ticks) != join["rows"] or not len(ticks) or np.any(np.diff(ticks) <= 0):
        raise ValueError("episode rows must have increasing UNIX nanosecond ticks")
    markers = []
    for name in ("task_start_s", "task_stop_s"):
        seconds = recorder[name]
        if not isinstance(seconds, (int, Decimal)) or float(seconds) != header["recorder_task_markers"][name]:
            raise ValueError("handoff and original recording task markers disagree")
        markers.append(round(Decimal(seconds) * 1_000_000_000))
    full = (0, len(ticks) - 1)
    cropped = header["task_time_crop"]
    if type(cropped) is not bool or join["task_window_unix_ns"] != (markers if cropped else None):
        raise ValueError("export crop and joined task window disagree")
    if markers == [0, 0] and audit_only and not cropped:
        return full if requested is None else tuple(requested)
    start, stop = markers
    if not 0 < start < stop:
        raise ValueError("AprilGrid training requires ordered, nonzero task start and stop marks")
    inside = int(ticks.searchsorted(start)), int(ticks.searchsorted(stop, side="right")) - 1
    if inside[1] < inside[0] or (cropped and inside != full):
        raise ValueError("exported episode and recorded task window disagree")
    if requested is None:
        return inside
    if len(requested) != 2 or not inside[0] <= requested[0] <= requested[1] <= inside[1]:
        raise ValueError("selected segment must be inside the recorded task window")
    return tuple(requested)


def _width_curve(calibration):
    angles = np.asarray(calibration["encoder_rad"], dtype=np.float64)
    widths = np.asarray(calibration["width_m"], dtype=np.float64)
    if (angles.ndim != 1 or angles.size < 2 or angles.shape != widths.shape
            or not np.all(np.isfinite(angles)) or not np.all(np.isfinite(widths))
            or not np.all(np.diff(angles) > 0) or np.any(widths < 0)
            or not (np.all(np.diff(widths) > 0) or np.all(np.diff(widths) < 0))):
        raise ValueError("expected increasing encoder_rad and monotone nonnegative measured width_m")
    return angles, widths


def _pad_spec(mapping, metadata, canonicalization=None):
    planes = mapping["planes"]
    serial = metadata["serial"]
    if not serial or mapping["serial"] != serial:
        raise ValueError("pad serial does not match calibration")
    if (len(planes) != 2 or any(type(i) is not int or not 0 <= i <= 2 for i in planes)
            or planes[0] == planes[1]):
        raise ValueError("expected two distinct native GBR plane indices")
    zero = np.asarray(mapping["zero"], dtype=np.float32)
    gain = np.asarray(mapping["gain"], dtype=np.float32)
    if (zero.shape != (2,) or gain.shape != (2,) or not np.isfinite(zero).all()
            or not np.isfinite(gain).all() or np.any(gain == 0)):
        raise ValueError("expected two finite code offsets and two nonzero signed gains")
    if canonicalization == HANDOFF_FLOW:
        quant = metadata["deformation_quant"]
        if (planes != [2, 0] or not np.all(zero == 30000) or not np.all(gain == np.float32(0.001))
                or (quant["min_val"], quant["max_val"], quant["scale"]) != (-2, 3, 1000)):
            raise ValueError("handoff tactile encoding requires calibrated R/G, zero 30000 and q1000")
    return planes, zero, gain


def _convert_pad(native, spec):
    if native.dtype != np.uint16 or native.ndim != 3 or native.shape[0] != 3:
        raise ValueError("expected native three-plane GBR uint16 deformation")
    planes, zero, gain = spec
    xy = native[planes].transpose(1, 2, 0).astype(np.float32)
    return np.ascontiguousarray((xy - zero) * gain)


@dataclass(frozen=True)
class HandoffSample:
    inputs: dict
    actions: np.ndarray
    raw_frames: dict
    absolute_states: np.ndarray
    future_frames: tuple[int, ...]
    timestamp_ns: int
    source_offsets_ns: dict
    meta: dict


class HandoffDataset:
    """One task interval, one episode, one hand. Frame ranges are inclusive.

    Positional indexing yields model-ready training examples. Explicit sample(frame)
    also exposes raw model inputs, targets and provenance for integration checks.
    """

    def __init__(self, handoff_path, *, reader_path, hand, manifest, calibration,
                 prompt, frame_range=None, audit_only=False):
        path = Path(handoff_path).resolve()
        self.reader_path = Path(reader_path).resolve(strict=True)
        reader = load_reader(self.reader_path)
        self.handoff = header = json.loads(path.read_text())
        if (header["schema_version"] != 1 or header["pose_mode"] not in ("map", "board")
                or hand not in ("left", "right") or not header["data_uuid"]):
            raise ValueError("expected v1 single-episode handoff and an explicit hand")
        if manifest.action_mode != "delta_ee_pose" or manifest.first_action_offset_ticks < 1:
            raise ValueError("handoff labels require observation-anchored delta_ee_pose and future offset >=1")
        if manifest.action_key in (manifest.image_key, manifest.state_key, manifest.prompt_key):
            raise ValueError("training action key would overwrite an input field")
        if not isinstance(prompt, str) or not prompt.strip():
            raise ValueError("supply the selected interval's task prompt")
        if not audit_only and (manifest.example_only or calibration.get("verified") is not True
                               or calibration.get("contract_sha256") != manifest.contract_sha256):
            raise ValueError("training requires verified calibration bound to the training manifest")
        if (not isinstance(calibration["calibration_id"], str) or not calibration["calibration_id"].strip()
                or hand != calibration["hand"] or header["reference_id"] != calibration["reference_id"]):
            raise ValueError("calibration ID, hand or world reference mismatch")
        if manifest.action_key in (manifest.image_key, manifest.state_key, manifest.prompt_key):
            raise ValueError("training action key collides with an observation key")
        self.calibration_id = calibration["calibration_id"]
        self.hand, self.manifest, self.prompt, self.audit_only = hand, manifest, prompt, audit_only
        self.angle_knots, self.width_knots = _width_curve(calibration)
        artifacts = header["artifacts"]
        def artifact(name):
            return reader.relative_artifact(path.parent, artifacts[name])

        grid = json.loads(artifact("sensor_grid_report").read_text())
        frame = {"map": "frozen_map", "board": "apriltag_frame"}[header["pose_mode"]]
        if (grid["reference_id"], grid["reference_frame"]) != (header["reference_id"], frame):
            raise ValueError("grid report and handoff reference disagree")
        self.base_from_world = validate_transform(calibration["T_franka_base_from_world"])
        self.posebase_from_ee = (validate_transform(grid["T_posebase_from_vendorbase"][hand])
                                 @ validate_transform(calibration["T_vendorbase_from_ee"]))
        self.pads = {}
        for pad, spec in zip(("left", "right"), manifest.images[1:]):
            meta = json.loads(artifact(f"tactile_meta_{hand}_{pad[0]}").read_text())
            self.pads[pad] = _pad_spec(calibration["pads"][pad], meta, spec.canonicalization)

        dataset = artifact("lerobot")
        info = json.loads((dataset / "meta/info.json").read_text())
        fps = info["fps"]
        if not (header["fps"] == grid["grid_hz"] == fps == manifest.control_hz == 30):
            raise ValueError("expected a common 30 Hz media, pose and policy grid")
        with artifact("sidecar").open(newline="") as stream:
            sidecar = sorted(csv.DictReader(stream), key=lambda row: int(row["frame_index"]))
        if not sidecar:
            raise ValueError("empty episode sidecar")
        episode_index = int(sidecar[0]["episode_index"])
        self.episode_index = episode_index
        episode = reader.select_episode(dataset, episode_index)
        record = json.loads((dataset / "meta/episode_records" / f"episode_{episode_index:06d}.json").read_text())
        if (Path(record["source_episode_path"]).name != header["episode"] or
                len(sidecar) != episode["length"] or len(sidecar) != record["length"]):
            raise ValueError("handoff, sidecar and episode record disagree")
        rel = info["data_path"].format(chunk_index=episode["data/chunk_index"], file_index=episode["data/file_index"])
        shard = reader.relative_artifact(dataset, rel)
        digest = reader.sha256(shard)
        columns = ["index", "episode_index", "frame_index", "timestamp", "observation.state"]
        rows = reader.pq.read_table(shard, columns=columns).to_pylist()
        if sum(row["episode_index"] == episode_index for row in rows) != len(sidecar):
            raise ValueError("missing or extra Parquet rows for this episode")
        field_names = info["features"]["observation.state"]["names"]
        encoder_name = f"{hand}_Position_Rad"
        if field_names.count(encoder_name) != 1:
            raise ValueError(f"expected one encoder field named {encoder_name}")
        encoder_idx = field_names.index(encoder_name)
        self.poses, self.angles, self.offsets = [], [], []
        source = {"camera": f"cam_{hand}", "left": f"tcam_{hand}_l", "right": f"tcam_{hand}_r",
                  "encoder": f"encoder_{hand}"}
        for frame_id, side in enumerate(sidecar):
            physical = int(side["parquet_row"])
            if not 0 <= physical < len(rows):
                raise ValueError("sidecar Parquet row outside shard")
            row = rows[physical]
            if ((row["episode_index"], row["frame_index"]) != (episode_index, frame_id)
                    or not abs(row["timestamp"] - frame_id / fps) < 1e-4):
                raise ValueError("missing, repeated or mistimed episode frame")
            # The producer constructs meta['common_pose'] with this same validator.
            pose = reader.map_record(_SidecarRow(side), header["episode"], dataset.name, episode_index,
                                     row, rel, physical, digest)
            if (pose["frame"], pose["reference_id"]) != (frame, header["reference_id"]):
                raise ValueError("common pose and handoff reference disagree")
            self.poses.append(pose)
            self.angles.append(row["observation.state"][encoder_idx])
            offsets = {role: int(side[f"grid_{key}_source_minus_vendor_ns"]) for role, key in source.items()}
            offsets["pose"] = pose[hand]["stereo_minus_tick_ns" if frame == "frozen_map" else "pose_minus_tick_ns"]
            self.offsets.append(offsets)
        self.media = {}
        keys = {"camera": f"observation.images.cam_{hand}_wrist",
                **{pad: f"observation.deformation.{hand}_gripper_{pad}_tactile" for pad in self.pads}}
        for role, key in keys.items():
            feature = info["features"][key]
            rgb = role == "camera"
            meta = feature["info"]
            if feature["dtype"] != ("video" if rgb else "tactile") or meta["video.fps"] != fps:
                raise ValueError(f"invalid type or sampling rate for {key}")
            prefix = f"videos/{key}/"
            begin = episode[prefix + "from_timestamp"] * fps
            if abs(begin - round(begin)) >= 1e-4:
                raise ValueError(f"off-grid video start for {key}")
            pattern = info["video_path" if rgb else "mov_path"]
            rel = pattern.format(video_key=key, chunk_index=episode[prefix + "chunk_index"],
                                 file_index=episode[prefix + "file_index"])
            self.media[role] = (reader.relative_artifact(dataset, rel), round(begin), meta["video.pix_fmt"])
        if header["pose_mode"] == "board":
            self.frame_range = _board_task_range(
                header, json.loads(artifact("vendor_quality").read_text()),
                json.loads(artifact("recorder_metadata").read_text(), parse_float=Decimal),
                json.loads(artifact("join_report").read_text()),
                [pose["timestamp_unix_ns"] for pose in self.poses], frame_range, audit_only,
            )
        elif frame_range is None:
            if not audit_only:
                raise ValueError("a legacy map episode requires an explicit video-reviewed task interval")
            self.frame_range = (0, len(self.poses) - 1)
        else:
            self.frame_range = tuple(frame_range)
        self.frames = _valid_frames([p[hand]["valid"] for p in self.poses], self.frame_range,
                                    manifest.first_action_offset_ticks + manifest.action_horizon - 1)

    def __len__(self):
        return len(self.frames)

    def __getitem__(self, index):
        if self.audit_only:
            raise ValueError("audit-only dataset: use sample(frame) for validation; training indexing is disabled")
        sample = self.sample(self.frames[index])
        return {**sample.inputs, self.manifest.action_key: sample.actions}

    def _state(self, frame):
        pose = self.poses[frame][self.hand]["base_xyz_xyzw"]
        world_from_posebase = np.eye(4)
        world_from_posebase[:3, :3] = Rotation.from_quat(pose[3:]).as_matrix()
        world_from_posebase[:3, 3] = pose[:3]
        angle = self.angles[frame]
        if not self.angle_knots[0] <= angle <= self.angle_knots[-1]:
            raise ValueError(f"frame {frame} encoder outside measured width curve")
        width = np.interp(angle, self.angle_knots, self.width_knots)
        return self.base_from_world @ world_from_posebase @ self.posebase_from_ee, width

    def sample(self, frame):
        if (isinstance(frame, bool) or not isinstance(frame, (np.integer, int))
                or frame not in self.frames):
            raise ValueError(f"frame {frame} falls outside a continuous valid {self.hand} task window")
        manifest = self.manifest
        first = frame + manifest.first_action_offset_ticks
        future = tuple(range(first, first + manifest.action_horizon))
        anchor, width = self._state(frame)
        absolute = [np.r_[matrix_to_pose6(anchor), width]]
        actions = []
        for k in future:
            target, future_width = self._state(k)
            actions.append(encode_delta_action(anchor, target, future_width))
            absolute.append(np.r_[matrix_to_pose6(target), future_width])
        actions = np.stack(actions)
        if np.any(actions < manifest.action_min) or np.any(actions > manifest.action_max):
            raise ValueError("demo action outside the manifest bounds")
        frames = {}
        reader = load_reader(self.reader_path)
        for role, (path, begin, pixel_format) in self.media.items():
            rgb = role == "camera"
            native = reader.read_frame(path, Fraction(begin + frame, 30), pixel_format, rgb)
            frames[role] = (np.ascontiguousarray(native.transpose(1, 2, 0)) if rgb
                            else _convert_pad(native, self.pads[role]))
        inputs = preprocess_inputs(manifest, frames, absolute[0][:6], width, self.prompt)
        meta = {"episode": self.handoff["episode"], "data_uuid": self.handoff["data_uuid"],
                "episode_index": self.episode_index, "frame_index": frame, "hand": self.hand,
                "common_pose": self.poses[frame],
                "calibration_id": self.calibration_id, "audit_only": self.audit_only}
        return HandoffSample(inputs, actions, frames, np.stack(absolute), future,
                             self.poses[frame]["timestamp_unix_ns"], self.offsets[frame], meta)
