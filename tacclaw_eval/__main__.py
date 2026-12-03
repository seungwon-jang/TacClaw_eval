"""Launch the TacClaw evaluation console or its socket-free mock benchmark."""

import argparse
from functools import partial
import json
import os
from pathlib import Path
import time

# Keep numerical libraries from creating competing pools in the I/O process.
for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(name, "1")

import cv2

from .checkpoints import CheckpointDirectory, LocalOpenPiPolicy
from .devices import (HOME_Q, DMGripper, DeviceHub, FrankaUDP, MockArm, MockGripper, MotionLimits,
                      ProcessDMGripper, WidthCalibration)
from .packed_gripper import PackedGripper
from .policy import MockPolicy, OpenPiPolicy, PolicyManifest
from .runtime import EvalRuntime, Timing
from .sensors import MockSensors, SensorHub


def _read_config(path):
    if path is None:
        return {}, Path.cwd()
    with path.open(encoding="utf-8") as stream:
        config = json.load(stream)
    allowed = {"sensors", "franka", "gripper", "policy", "motion", "timing", "cpus", "ui_hz"}
    if not isinstance(config, dict) or config.keys() - allowed:
        raise ValueError(f"Expected configuration fields from {sorted(allowed)}")
    return config, path.resolve().parent


def _cpu_sets(affinity):
    allowed_roles = {"camera", "left", "right", "arm", "gripper", "policy", "scheduler", "ui"}
    if not isinstance(affinity, dict) or affinity.keys() - allowed_roles:
        raise ValueError(f"Invalid CPU roles. Available: {sorted(allowed_roles)}")
    available = os.sched_getaffinity(0) if affinity else set()
    for role, cpus in affinity.items():
        if (not isinstance(cpus, list) or any(type(cpu) is not int for cpu in cpus)
                or not set(cpus) <= available):
            raise ValueError(f"CPU affinity for {role} must be a list from {sorted(available)}")
    return affinity


def _policy(config, base, mode):
    if mode == "mock":
        return MockPolicy()
    manifest_path = config.get("manifest")
    if manifest_path is None:
        return None
    manifest = PolicyManifest.load(base / manifest_path)
    fixture = config.get("parity_fixture")
    return OpenPiPolicy(manifest, config.get("uri", "ws://127.0.0.1:8000"),
                        parity_fixture=base / fixture if fixture else None,
                        require_parity=True, timeout_s=config.get("timeout_s", 2.0),
                        warmup_timeout_s=config.get("warmup_timeout_s", 30.0))


def _checkpoint_factory(config, base, mode, limits, calibration):
    if mode == "mock":
        def mock_checkpoint(path):
            CheckpointDirectory.load(path)
            return MockPolicy()

        return mock_checkpoint, "Simulation validates the folder. Deploy uses the built-in mock policy."
    local = config.get("local")
    if local is None:
        return None, "Set policy.local in the launch profile to select a local OpenPI checkpoint."
    if not isinstance(local, dict) or not all(isinstance(local.get(key), str) and local[key].strip()
                                              for key in ("python", "openpi_root", "train_config")):
        raise ValueError("policy.local requires python, openpi_root, and train_config")

    def local_checkpoint(path):
        if limits is not None and (calibration is None
                or limits.width_min_m < calibration.pairs[0][1]
                or limits.width_max_m > calibration.pairs[-1][1]):
            raise ValueError("The policy gripper limits must be within the measured aperture calibration")
        return LocalOpenPiPolicy(
            CheckpointDirectory.load(path), python=base / local["python"],
            openpi_root=base / local["openpi_root"], train_config=local["train_config"],
            port=local.get("port", 8001), startup_timeout_s=local.get("startup_timeout_s", 90.0),
            timeout_s=config.get("timeout_s", 2.0), warmup_timeout_s=config.get("warmup_timeout_s", 30.0),
        )

    return local_checkpoint, "Choose a checkpoint directory, then Deploy loads the selected weights."


def _build(mode, enable_motion, config, base):
    timings = Timing(**config.get("timing", {}))
    affinity = _cpu_sets(config.get("cpus", {}))
    policy_config = config.get("policy", {})
    policy = _policy(policy_config, base, mode)
    control_hz = policy.control_hz if policy else 30.0
    arm_config = config.get("franka", {})
    gripper_config = config.get("gripper", {})
    limits = None
    calibration = None
    native_home_enabled = mode == "mock"
    sensors_config = config.get("sensors", {})
    age_ns = int(timings.max_sensor_age_s * 1e9)
    skew_ns = int(sensors_config.get("max_skew_ms", 40.0) * 1e6)
    if mode == "mock":
        sensors = MockSensors(max_age_ns=age_ns, max_skew_ns=skew_ns)
        arm, gripper = MockArm(), MockGripper()
        limits = MotionLimits((0.1, -0.4, 0.02), (0.75, 0.4, 0.6), 0.25, 0.8,
                              0., 0.08, 0.08, HOME_Q, command_period_s=1 / control_hz)
    else:
        sensor_options = {k: v for k, v in sensors_config.items() if k not in {"max_skew_ms"}}
        sensors = SensorHub(**sensor_options, max_age_ns=age_ns, max_skew_ns=skew_ns,
                            affinity={role: affinity.get(role) for role in ("camera", "left", "right")})
        arm = lambda: FrankaUDP(arm_config.get("host", "192.168.1.14"), arm_config.get("port", 50100),
                                max_transport_delay_s=arm_config.get("max_transport_delay_s", .05))
        pairs = gripper_config.get("width_calibration")
        calibration = WidthCalibration(tuple(pairs)) if pairs is not None else None
        driver = DMGripper
        sdk_path = gripper_config.get("sdk_path")
        if sdk_path is not None:
            if not isinstance(sdk_path, str) or not sdk_path.strip():
                raise ValueError("gripper.sdk_path must name the directory containing gripper/")
            package_root = (base / Path(sdk_path).expanduser()).resolve()
            if not (package_root / "gripper" / "__init__.py").is_file():
                raise ValueError(f"Missing gripper/__init__.py under {package_root}")
            driver = partial(PackedGripper, sdk_path=package_root, allow_home=mode == "live" and enable_motion)
        gripper = partial(ProcessDMGripper, gripper_config.get("server_address", "192.168.127.10:55551"),
                          calibration, timeout_s=gripper_config.get("timeout_s", .5),
                          startup_timeout_s=gripper_config.get("startup_timeout_s", 3.0), driver_factory=driver)
        if enable_motion:
            motion = dict(config.get("motion", {}))
            if motion.pop("desk_ee_verified", None) is not True:
                raise ValueError("Live motion requires a measured and verified Desk EE/TacClaw TCP")
            native_home_enabled = motion.pop("native_home_enabled", False)
            if type(native_home_enabled) is not bool:
                raise ValueError("native_home_enabled must be a boolean")
            limits = MotionLimits(**motion, command_period_s=1 / control_hz)
            if policy is not None and (calibration is None
                    or limits.width_min_m < calibration.pairs[0][1]
                    or limits.width_max_m > calibration.pairs[-1][1]):
                raise ValueError("The policy gripper limits must be within the measured aperture calibration")
    choose_checkpoint, checkpoint_note = _checkpoint_factory(policy_config, base, mode, limits, calibration)
    checkpoint = ("Built-in mock policy" if mode == "mock" else
                  str(base / policy_config["manifest"]) if policy is not None else "")
    devices = DeviceHub(arm, gripper, limits,
                        arm_poll_s=arm_config.get("poll_s", 0.01), arm_stale_s=arm_config.get("stale_s", 0.30),
                        gripper_poll_s=gripper_config.get("poll_s", 0.02),
                        gripper_stale_s=gripper_config.get("stale_s", 0.50),
                        arm_cpus=affinity.get("arm"), gripper_cpus=affinity.get("gripper"))
    return EvalRuntime(sensors, devices, policy, timing=timings, mode=mode,
                       motion_allowed=(mode == "mock" or enable_motion),
                       home_joints=limits.home_joints if limits and native_home_enabled else None,
                       scheduler_cpus=affinity.get("scheduler"), policy_cpus=affinity.get("policy"),
                       checkpoint_factory=choose_checkpoint, checkpoint=checkpoint,
                       checkpoint_note=checkpoint_note)


def _headless(runtime, seconds, prompt):
    if runtime.mode == "mock":
        runtime.request("deploy")
    started = False
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        view = runtime.snapshot(include_frames=False)
        if view.can_start and not started:
            runtime.request("start", prompt)
            started = True
        if view.phase == "fault":
            break
        time.sleep(0.02)
    view = runtime.snapshot(include_frames=False)
    print(json.dumps({"mode": view.mode, "phase": view.phase, "message": view.message,
                      "statuses": {k: v.state for k, v in view.statuses.items()},
                      "stats": view.stats}, ensure_ascii=False, indent=2))
    if runtime.mode == "mock":
        lanes = view.stats["devices"]
        if not lanes["arm"]["sent"] or not lanes["gripper"]["sent"]:
            return 1
    return int(view.phase == "fault")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("mock", "observe", "live"), default="mock")
    parser.add_argument("--config", type=Path, help="local JSON hardware, policy and timing profile")
    parser.add_argument("--gripper-sdk-path", type=Path,
                        help="select the unpacked gripper.Gripper SDK directory (parent of gripper/)")
    parser.add_argument("--enable-motion", action="store_true", help="allow confirmed UI motion in live mode")
    parser.add_argument("--headless", action="store_true", help="print a timing report without a display")
    parser.add_argument("--seconds", type=float, default=3.0, help="duration for headless mode")
    parser.add_argument("--prompt", default="Pick up the cup")
    args = parser.parse_args(argv)
    if args.enable_motion != (args.mode == "live") or (args.enable_motion and (args.config is None or args.headless)):
        parser.error("live mode requires --enable-motion, calibrated --config and the desktop UI")
    if not 0 < args.seconds <= 3600 or not args.prompt.strip():
        parser.error("provide a positive finite duration and a nonempty prompt")
    try:
        config, base = _read_config(args.config)
        if args.gripper_sdk_path is not None:
            config.setdefault("gripper", {})["sdk_path"] = str(args.gripper_sdk_path.expanduser().resolve())
        runtime = _build(args.mode, args.enable_motion, config, base)
        ui_hz = config.get("ui_hz", 12)
        if not isinstance(ui_hz, (float, int)) or not 1 <= ui_hz <= 30:
            raise ValueError("ui_hz must be between 1 and 30")
    except (AttributeError, KeyError, TypeError, ValueError, OSError) as exc:
        parser.error(str(exc))

    cv2.setNumThreads(1)
    try:
        if args.headless:
            runtime.start()
            return _headless(runtime, args.seconds, args.prompt)
        from .desktop import run_desktop

        return run_desktop(runtime, prompt=args.prompt, ui_hz=ui_hz, ui_cpus=config.get("cpus", {}).get("ui"))
    except KeyboardInterrupt:
        return 130
    finally:
        runtime.close()


if __name__ == "__main__":
    raise SystemExit(main())
