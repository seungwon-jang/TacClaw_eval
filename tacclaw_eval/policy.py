"""Single-arm training/serving input contract and policy adapters."""

from __future__ import annotations

import asyncio
import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping
from urllib.parse import urlsplit

import numpy as np

from .contracts import Action, Observation
from .poses import matrix_to_pose6, pose6_to_matrix


ROLES = ("camera", "left", "right")
MODEL_SLOTS = ("base_0_rgb", "left_wrist_0_rgb", "right_wrist_0_rgb")
POSE_FIELDS = ("x", "y", "z", "rx", "ry", "rz", "width")
POSE_UNITS = ("m", "m", "m", "rad", "rad", "rad", "m")
INTERPOLATIONS = {"nearest": 0, "linear": 1, "area": 3}
HANDOFF_FLOW = "handoff_q1000_deadzone20_v1"


def _fields(value, required, label):
    if not isinstance(value, dict):
        raise ValueError(f"{label} must be an object")
    if set(value) != set(required):
        raise ValueError(f"{label} requires exactly these fields: {', '.join(sorted(required))}")


def _match(value, expected, label):
    if type(value) is not type(expected) or value != expected:
        raise ValueError(f"unsupported {label}: expected {expected!r}")


def _string(value, label):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label} must be a nonempty string")
    return value


def _positive(value, label):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{label} must be positive and finite")
    return float(value)


def _dimensions(value, length, label, *, minimum=1, maximum=4096):
    if (
        not isinstance(value, list) or len(value) != length
        or any(type(item) is not int or not minimum <= item <= maximum for item in value)
    ):
        raise ValueError(f"{label} must contain {length} integers in [{minimum}, {maximum}]")
    return tuple(value)


def _vector(value, label):
    array = np.asarray(value)
    if array.shape != (7,) or array.dtype.kind not in "fiu" or not np.isfinite(array).all():
        raise ValueError(f"{label} must contain seven finite numbers")
    return array


def _physical_pose(state, label):
    values = _vector(state, label)
    # The adapter uses the principal rotation vector of Franka O_T_EE.
    if np.linalg.norm(values[3:6].astype(np.float64)) > np.pi + 1e-6 or values[6] < 0:
        raise ValueError(f"{label} has an invalid rotation-vector magnitude or opening width")
    return values


@dataclass(frozen=True)
class _ImageSpec:
    key: str
    source_hw: tuple[int, int]
    crop_xywh: tuple[int, int, int, int]
    output_hw: tuple[int, int]
    interpolation: str
    source_units: str | None
    component_scale: tuple[float, float] | None
    magnitude_scale: float | None
    canonicalization: str | None = None

    @classmethod
    def parse(cls, data, role, slot):
        label = f"images.{role}"
        shared = {"key", "model_slot", "source_hw", "crop_xywh", "output_hw",
                  "interpolation", "output_dtype", "output_layout"}
        color = {"source_color", "output_color"}
        tactile = {"source_quantity", "source_dtype", "source_layout", "source_units", "axes",
                   "reference", "encoding", "component_scale", "magnitude_scale"}
        if isinstance(data, dict) and "canonicalization" in data:
            tactile.add("canonicalization")
        _fields(data, shared | (color if role == "camera" else tactile), label)
        key = _string(data["key"], f"{label}.key")
        _match(data["model_slot"], slot, f"{label}.model_slot")
        _match(data["output_dtype"], "uint8", f"{label}.output_dtype")
        _match(data["output_layout"], "HWC", f"{label}.output_layout")
        source_hw = _dimensions(data["source_hw"], 2, f"{label}.source_hw")
        crop = _dimensions(data["crop_xywh"], 4, f"{label}.crop_xywh", minimum=0)
        output_hw = _dimensions(data["output_hw"], 2, f"{label}.output_hw")
        x, y, width, height = crop
        if not width or not height or x + width > source_hw[1] or y + height > source_hw[0]:
            raise ValueError(f"{label}.crop_xywh exceeds source bounds or has zero area")
        interpolation = _string(data["interpolation"], f"{label}.interpolation")
        if interpolation not in INTERPOLATIONS:
            raise ValueError(f"unsupported {label}.interpolation: {interpolation}")
        if role == "camera":
            _match(data["source_color"], "RGB", f"{label}.source_color")
            _match(data["output_color"], "RGB", f"{label}.output_color")
            return cls(key, source_hw, crop, output_hw, interpolation, None, None, None)

        _match(data["source_quantity"], "deformation_2d", f"{label}.source_quantity")
        _match(data["source_dtype"], "float32", f"{label}.source_dtype")
        _match(data["source_layout"], "HWC", f"{label}.source_layout")
        _match(data["axes"], ["image_x_right", "image_y_down"], f"{label}.axes")
        _match(data["encoding"], "signed_xy_magnitude_v1", f"{label}.encoding")
        units = _string(data["source_units"], f"{label}.source_units")
        if units not in ("mm", "pixel", "sensor_unit"):
            raise ValueError(f"unsupported {label}.source_units: {units}")
        if "canonicalization" in data:
            _match(data["canonicalization"], HANDOFF_FLOW, f"{label}.canonicalization")
            _match(units, "mm", f"{label}.source_units")
        _string(data["reference"], f"{label}.reference")
        scales = data["component_scale"]
        if not isinstance(scales, list) or len(scales) != 2:
            raise ValueError(f"{label}.component_scale must contain two positive scales")
        return cls(
            key, source_hw, crop, output_hw, interpolation, units,
            tuple(_positive(value, f"{label}.component_scale") for value in scales),
            _positive(data["magnitude_scale"], f"{label}.magnitude_scale"),
            data.get("canonicalization"),
        )


@dataclass(frozen=True)
class PolicyManifest:
    """Client boundary for a custom single-arm OpenPI transform."""

    model_id: str
    preprocess_version: str
    example_only: bool
    contract_sha256: str
    control_hz: float
    action_horizon: int
    exec_horizon: int
    first_action_offset_ticks: int
    image_key: str
    state_key: str
    prompt_key: str
    action_key: str
    action_mode: str
    images: tuple[_ImageSpec, ...]
    action_min: tuple[float, ...]
    action_max: tuple[float, ...]
    parity_atol: float

    @classmethod
    def load(cls, path):
        with Path(path).open(encoding="utf-8") as source:
            return cls.from_dict(json.load(source, object_pairs_hook=_unique_object))

    @classmethod
    def from_dict(cls, data):
        _fields(data, {
            "schema_version", "model_id", "preprocess_version", "example_only", "control_hz",
            "observation_history", "force_input", "server_transform", "image_key", "images",
            "state", "prompt_key", "action", "parity_atol",
        }, "manifest")
        _match(data["schema_version"], 1, "schema_version")
        _match(data["observation_history"], 1, "observation_history")
        _match(data["force_input"], False, "force_input")
        _match(data["server_transform"], "custom_openpi", "server_transform")
        if type(data["example_only"]) is not bool:
            raise ValueError("example_only must be a boolean")
        _fields(data["images"], ROLES, "images")
        images = tuple(
            _ImageSpec.parse(data["images"][role], role, slot)
            for role, slot in zip(ROLES, MODEL_SLOTS)
        )
        if len({spec.key for spec in images}) != len(images):
            raise ValueError("image keys must be distinct")

        state = data["state"]
        action = data["action"]
        pose_fields = {"key", "dtype", "order", "units", "frame", "rotation", "width_semantics"}
        _fields(state, pose_fields, "state")
        _fields(action, pose_fields | {
            "mode", "horizon", "exec_horizon", "first_step_offset_ticks", "min", "max",
        }, "action")
        action_mode = _string(action["mode"], "action.mode")
        if action_mode not in ("absolute", "delta_ee_pose"):
            raise ValueError(f"unsupported action.mode: {action_mode}")
        for label, spec in (("state", state), ("action", action)):
            _match(spec["dtype"], "float32", f"{label}.dtype")
            _match(spec["order"], list(POSE_FIELDS), f"{label}.order")
            _match(spec["units"], list(POSE_UNITS), f"{label}.units")
            _match(spec["rotation"], "principal_rotvec", f"{label}.rotation")
            _match(spec["width_semantics"], "total_pad_opening", f"{label}.width_semantics")
        _match(state["frame"], "franka_base_O_T_EE", "state.frame")
        action_frame = "observation_EE" if action_mode == "delta_ee_pose" else "franka_base_O_T_EE"
        _match(action["frame"], action_frame, "action.frame")
        horizon, execution = _dimensions(
            [action["horizon"], action["exec_horizon"]], 2, "action horizons", maximum=1024,
        )
        if execution > horizon:
            raise ValueError("action.exec_horizon exceeds action.horizon")
        (offset,) = _dimensions(
            [action["first_step_offset_ticks"]], 1, "action.first_step_offset_ticks",
            minimum=1 if action_mode == "delta_ee_pose" else 0, maximum=1024,
        )
        action_min = _vector(action["min"], "action.min")
        action_max = _vector(action["max"], "action.max")
        if np.any(action_min > action_max) or action_min[6] < 0:
            raise ValueError("invalid action bounds")
        # Compare values and manifest bounds in the declared float32 wire precision.
        with np.errstate(over="ignore"):
            action_min = action_min.astype(np.float32)
            action_max = action_max.astype(np.float32)
        if not np.isfinite(action_min).all() or not np.isfinite(action_max).all():
            raise ValueError("action bounds exceed float32 encoding range")
        input_keys = tuple(
            _string(value, name) for value, name in (
                (data["image_key"], "image_key"), (state["key"], "state.key"),
                (data["prompt_key"], "prompt_key"),
            )
        )
        if len(set(input_keys)) != len(input_keys):
            raise ValueError("image, state, and prompt keys must be distinct")
        model = _string(data["model_id"], "model_id")
        version = _string(data["preprocess_version"], "preprocess_version")
        fingerprint = hashlib.sha256(
            json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
        ).hexdigest()
        atol = data["parity_atol"]
        if type(atol) not in (int, float) or not math.isfinite(atol) or not 0 <= atol <= 1e-3:
            raise ValueError("parity_atol must be finite and in [0, 0.001]")
        return cls(
            model, version, data["example_only"], fingerprint,
            _positive(data["control_hz"], "control_hz"), horizon, execution, offset, *input_keys,
            _string(action["key"], "action.key"), action_mode, images,
            tuple(float(value) for value in action_min), tuple(float(value) for value in action_max),
            float(atol),
        )

    def server_metadata(self):
        """Values for the OpenPI policy metadata's tacclaw_eval object."""
        return {
            "model_id": self.model_id,
            "preprocess_version": self.preprocess_version,
            "contract_sha256": self.contract_sha256,
        }


def _unique_object(pairs):
    data = {}
    for key, value in pairs:
        if key in data:
            raise ValueError(f"duplicate manifest field: {key}")
        data[key] = value
    return data


def _handoff_flow(image):
    """Quantize nominal SDK mm with ties to even, then apply the MOV vector deadzone."""
    codes = np.rint(np.clip(image, -2.0, 3.0) * np.float32(1000)).astype(np.int32)
    below = codes[..., 0] ** 2 + codes[..., 1] ** 2 < 20 ** 2
    codes[below] = 0
    return codes.astype(np.float64) / 1000


def _encode_image(spec, role, raw):
    dtype, channels = (np.uint8, 3) if role == "camera" else (np.float32, 2)
    if (
        not isinstance(raw, np.ndarray) or raw.dtype != dtype
        or raw.shape != (*spec.source_hw, channels)
    ):
        raise ValueError(f"{role} requires {dtype.__name__} with shape {(*spec.source_hw, channels)}")
    if role != "camera" and not np.isfinite(raw).all():
        raise ValueError(f"{role} has non-finite deformation values")
    x, y, width, height = spec.crop_xywh
    image = raw[y:y + height, x:x + width]
    if role != "camera":
        # Round ties to even. Encode physical values with fixed training scales before resizing.
        flow = _handoff_flow(image) if spec.canonicalization == HANDOFF_FLOW else image.astype(np.float64)
        with np.errstate(over="ignore"):
            xy = (np.clip(flow / spec.component_scale, -1.0, 1.0) + 1.0) * 127.5
            norm = np.hypot(flow[..., 0], flow[..., 1])
            magnitude = np.clip(norm / spec.magnitude_scale, 0.0, 1.0) * 255.0
        image = np.rint(np.dstack((xy, magnitude))).astype(np.uint8)
    out_h, out_w = spec.output_hw
    if image.shape[:2] != spec.output_hw:
        import cv2
        image = cv2.resize(image, (out_w, out_h), interpolation=INTERPOLATIONS[spec.interpolation])
    return np.ascontiguousarray(image)


def preprocess_inputs(manifest: PolicyManifest, frames: Mapping[str, np.ndarray],
                      pose6, width_m: float, prompt: str) -> dict:
    """Build the serving payload from decoded RGB, raw flow, and measured O_T_EE.

    Training exports can call this function at the same boundary. Policy-server
    normalization, padding and conversion to model slots belong to its transform.
    """
    if not isinstance(prompt, str):
        raise ValueError("prompt must be a string")
    pose = np.asarray(pose6)
    if pose.shape != (6,) or pose.dtype.kind not in "fiu":
        raise ValueError("pose6 must contain six real numbers")
    if np.asarray(width_m).ndim != 0 or np.asarray(width_m).dtype.kind not in "fiu":
        raise ValueError("width must be a real scalar")
    values = _physical_pose((*pose, width_m), "state")
    with np.errstate(over="ignore"):
        state = values.astype(np.float32)
    if not np.isfinite(state).all():
        raise ValueError("state exceeds float32 encoding range")
    images = {}
    for role, spec in zip(ROLES, manifest.images):
        if role not in frames:
            raise ValueError(f"missing {role} modality")
        images[spec.key] = _encode_image(spec, role, frames[role])
    return {
        manifest.image_key: images,
        manifest.state_key: state,
        manifest.prompt_key: prompt,
    }


def preprocess_observation(manifest: PolicyManifest, observation: Observation) -> dict:
    frames = {}
    for role in ROLES:
        frame = observation.sensors.frames.get(role)
        if frame is not None:
            if frame.stream != role:
                raise ValueError(f"{role} has frame labeled {frame.stream!r}")
            frames[role] = frame.data
    return preprocess_inputs(
        manifest, frames, observation.arm.pose6, observation.gripper.width_m, observation.prompt,
    )


def decode_actions(manifest: PolicyManifest, response, observation_pose6=None) -> tuple[Action, ...]:
    if not isinstance(response, Mapping) or manifest.action_key not in response:
        raise ValueError(f"OpenPI response is missing {manifest.action_key!r}")
    values = response[manifest.action_key]
    expected_shape = (manifest.action_horizon, 7)
    if not isinstance(values, np.ndarray) or values.shape != expected_shape or values.dtype != np.float32:
        raise ValueError(f"OpenPI actions must be a float32 array of shape {expected_shape}")
    if not np.isfinite(values).all():
        raise ValueError("OpenPI actions contain non-finite values")
    if np.any(values < np.asarray(manifest.action_min, dtype=np.float32)) or np.any(
        values > np.asarray(manifest.action_max, dtype=np.float32)
    ):
        raise ValueError("OpenPI actions exceed the manifest range")
    rotation = values[:, 3:6].astype(np.float64)
    if np.any(np.linalg.norm(rotation, axis=1) > np.pi + 1e-6):
        raise ValueError("OpenPI actions exceed the principal rotation-vector magnitude")
    rows = values[:manifest.exec_horizon]
    if manifest.action_mode == "delta_ee_pose":
        # Every prediction in a chunk uses the EE pose from the same inference request.
        anchor = pose6_to_matrix(observation_pose6)
        return tuple(
            Action(tuple(matrix_to_pose6(anchor @ pose6_to_matrix(row[:6]))), float(row[6]))
            for row in rows
        )
    return tuple(
        Action(tuple(float(value) for value in row[:6]), float(row[6]))
        for row in rows
    )


def verify_parity_fixture(manifest: PolicyManifest, path) -> None:
    """Compare the training team's saved serving tensors with the local pipeline."""
    import cv2

    with np.load(path, allow_pickle=False) as fixture:
        required = {
            "contract_sha256", "camera_jpeg", "left", "right", "state", "prompt",
            "expected_camera", "expected_left", "expected_right", "expected_state",
        }
        missing = required.difference(fixture.files)
        if missing:
            raise ValueError(f"parity fixture is missing: {', '.join(sorted(missing))}")
        fingerprint = fixture["contract_sha256"]
        if fingerprint.shape != () or fingerprint.item() != manifest.contract_sha256:
            raise ValueError("parity fixture contract fingerprint mismatch")
        encoded = fixture["camera_jpeg"]
        if encoded.dtype != np.uint8 or encoded.ndim != 1 or encoded[:2].tobytes() != b"\xff\xd8":
            raise ValueError("parity fixture requires a one-dimensional uint8 JPEG payload")
        bgr = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
        if bgr is None:
            raise ValueError("parity fixture camera JPEG cannot be decoded")
        state = _vector(fixture["state"], "fixture state")
        prompt = fixture["prompt"]
        if prompt.shape != () or prompt.dtype.kind != "U":
            raise ValueError("parity fixture prompt must be a scalar string")
        output = preprocess_inputs(
            manifest, {
                "camera": cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB),
                "left": fixture["left"],
                "right": fixture["right"],
            }, state[:6], state[6], prompt.item(),
        )
        images = output[manifest.image_key]
        for role, spec in zip(ROLES, manifest.images):
            expected = fixture[f"expected_{role}"]
            if expected.dtype != np.uint8 or not np.array_equal(images[spec.key], expected):
                raise ValueError(f"parity fixture differs for {role}")
        expected = fixture["expected_state"]
        state_output = output[manifest.state_key]
        if (
            expected.dtype != np.float32 or expected.shape != state_output.shape
            or not np.allclose(state_output, expected, rtol=0.0, atol=manifest.parity_atol)
        ):
            raise ValueError("parity fixture differs for state")


class MockPolicy:
    """Small deterministic targets for mock devices and input-path tests."""

    action_horizon = 1
    exec_horizon = 1
    first_action_offset_ticks = 1

    def __init__(self, control_hz=30.0):
        self.control_hz = _positive(control_hz, "control_hz")
        self._ready = False

    def prepare(self):
        self._ready = True

    def infer(self, observation: Observation) -> tuple[Action, ...]:
        if not self._ready:
            raise RuntimeError("deploy the mock policy before inference")
        means = []
        for role in ROLES:
            frame = observation.sensors.frames.get(role)
            if frame is None or frame.stream != role:
                raise ValueError(f"missing or mismatched {role} modality")
            raw = frame.data
            channels = 3 if role == "camera" else 2
            dtype = np.uint8 if role == "camera" else np.float32
            if raw.ndim != 3 or not raw.size or raw.shape[-1] != channels or raw.dtype != dtype:
                raise ValueError(f"invalid mock {role} input")
            if not np.isfinite(raw).all():
                raise ValueError(f"non-finite mock {role} input")
            means.append(raw.mean(axis=(0, 1), dtype=np.float64))
        if not isinstance(observation.prompt, str):
            raise ValueError("prompt must be a string")
        prompt_bias = hashlib.sha256(observation.prompt.encode("utf-8")).digest()[0] / 255.0
        state = _physical_pose((*observation.arm.pose6, observation.gripper.width_m), "mock state")
        camera, left, right = means
        target = state[:6].astype(np.float64)
        target[:3] += 0.0002 * np.array([
            0.25 + camera @ np.array([1.0, 2.0, 3.0]) / (6 * 255.0),
            (np.tanh(left[0]) + 0.5 * np.tanh(left[1])) / 1.5,
            (np.tanh(right[0]) + 0.5 * np.tanh(right[1])) / 1.5,
        ])
        return (Action(tuple(target), max(0.0, float(state[6]) - 0.0001 * prompt_bias)),)

    def close(self):
        self._ready = False


class _OpenPiTransport:
    """Official NumPy MessagePack wire format with per-operation deadlines."""

    def __init__(self, uri, api_key, timeout_s):
        try:
            from openpi_client import msgpack_numpy
            from websockets.legacy.client import connect
        except ImportError as exc:
            raise RuntimeError("install openpi-client and websockets>=11 for OpenPI") from exc
        self._connect = connect
        self._pack = msgpack_numpy.Packer().pack
        self._unpack = msgpack_numpy.unpackb
        self._uri = uri
        self._headers = {"Authorization": f"Api-Key {api_key}"} if api_key else None
        self._timeout = timeout_s
        self._ws = None
        self._loop = asyncio.new_event_loop()
        self._shutdown = None

    async def _open(self):
        self._ws = await self._connect(
            self._uri, compression=None, max_size=8 * 1024 * 1024, ping_interval=None,
            open_timeout=self._timeout, close_timeout=0.25, extra_headers=self._headers,
        )
        return await self._ws.recv()

    async def _request(self, payload):
        await self._ws.send(payload)
        return await self._ws.recv()

    def _run(self, operation, timeout_s=None):
        timeout = self._timeout if timeout_s is None else timeout_s
        shutdown = self._shutdown
        if shutdown is not None:
            operation = self._wait_or_cancel(operation, shutdown)
        try:
            frame = self._loop.run_until_complete(asyncio.wait_for(operation, timeout))
        except asyncio.TimeoutError as exc:
            raise TimeoutError(f"OpenPI WebSocket exceeded {timeout:g} s deadline") from exc
        except asyncio.CancelledError as exc:
            raise RuntimeError("OpenPI WebSocket operation was cancelled") from exc
        if not isinstance(frame, bytes):
            raise RuntimeError("OpenPI server returned a text error frame")
        return self._unpack(frame)

    def prepare(self, timeout_s=None):
        return self._run(self._open(), timeout_s)

    def infer(self, payload, timeout_s=None):
        return self._run(self._request(self._pack(payload)), timeout_s)

    async def _wait_or_cancel(self, operation, shutdown):
        """Check the cross-thread shutdown signal on the owning event loop."""
        task = asyncio.create_task(operation)
        try:
            while not shutdown.is_set():
                done, _ = await asyncio.wait((task,), timeout=0.05)
                if done:
                    return task.result()
            raise RuntimeError("OpenPI WebSocket operation was cancelled")
        finally:
            if not task.done():
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)

    def close(self):
        if self._loop.is_closed():
            return
        if self._ws is not None:
            self._ws.transport.abort()
        tasks = asyncio.all_tasks(self._loop)
        for task in tasks:
            task.cancel()
        if tasks:
            self._loop.run_until_complete(asyncio.gather(*tasks, return_exceptions=True))
        self._loop.close()


class OpenPiPolicy:
    """Client for a separately trained and served single-arm checkpoint.

    Call prepare, infer and close sequentially from the policy worker. Re-deploy
    after connection, protocol or inference failure.
    """

    def __init__(self, manifest: PolicyManifest, uri: str, *,
                 parity_fixture: Path | None = None, require_parity: bool = True,
                 timeout_s: float = 2.0, warmup_timeout_s: float = 30.0,
                 api_key: str | None = None):
        uri = _string(uri, "OpenPI URI")
        address = urlsplit(uri)
        if (
            address.scheme not in {"ws", "wss"} or not address.hostname
            or address.username is not None or address.password is not None or address.fragment
        ):
            raise ValueError("OpenPI URI must use ws:// or wss:// and a host")
        if address.port == 0:
            raise ValueError("OpenPI port must be nonzero")
        self._manifest = manifest
        self._uri = uri
        self._api_key = None if api_key is None else _string(api_key, "OpenPI API key")
        self._fixture = parity_fixture
        self._require_parity = require_parity
        self._timeout = _positive(timeout_s, "OpenPI timeout_s")
        self._warmup_timeout = _positive(warmup_timeout_s, "OpenPI warmup_timeout_s")
        self._transport = None

    @property
    def control_hz(self):
        return self._manifest.control_hz

    @property
    def action_horizon(self):
        return self._manifest.action_horizon

    @property
    def exec_horizon(self):
        return self._manifest.exec_horizon

    @property
    def first_action_offset_ticks(self):
        return self._manifest.first_action_offset_ticks

    def prepare(self):
        self.close()
        if self._manifest.example_only:
            raise ValueError("example-only manifest cannot deploy an OpenPI checkpoint")
        if self._fixture is not None:
            verify_parity_fixture(self._manifest, self._fixture)
        elif self._require_parity:
            raise ValueError("deployment requires a training preprocessing parity fixture")
        self._connect()

    def _connect(self, *, timeout_s=None, launch_token=None, shutdown=None):
        transport = _OpenPiTransport(self._uri, self._api_key, self._timeout)
        transport._shutdown = shutdown
        try:
            if shutdown is not None and shutdown.is_set():
                raise RuntimeError("local OpenPI startup was cancelled")
            metadata = transport.prepare() if timeout_s is None else transport.prepare(timeout_s)
            expected = self._manifest.server_metadata()
            if not isinstance(metadata, Mapping) or metadata.get("tacclaw_eval") != expected:
                raise ValueError("OpenPI server metadata differs from the model/preprocessing manifest")
            if launch_token is not None and metadata.get("tacclaw_eval_launch_token") != launch_token:
                raise ValueError("OpenPI port belongs to a different launch")
        except Exception:
            transport.close()
            raise
        self._transport = transport

    def check_observation(self, observation: Observation) -> None:
        """Check the incoming observation against the checkpoint's input contract."""
        preprocess_observation(self._manifest, observation)

    def infer(self, observation: Observation) -> tuple[Action, ...]:
        return self._infer(observation)

    def warmup(self, observation: Observation) -> None:
        """Run one validated inference on the serving path and discard its actions."""
        self._infer(observation, timeout_s=self._warmup_timeout)

    def _infer(self, observation: Observation, timeout_s=None) -> tuple[Action, ...]:
        if self._transport is None:
            raise RuntimeError("deploy the OpenPI policy before inference")
        payload = preprocess_observation(self._manifest, observation)
        try:
            if timeout_s is None:
                response = self._transport.infer(payload)
            else:
                response = self._transport.infer(payload, timeout_s=timeout_s)
            return decode_actions(self._manifest, response, observation.arm.pose6)
        except Exception:
            self.close()
            raise

    def close(self):
        transport, self._transport = self._transport, None
        if transport is not None:
            transport.close()
