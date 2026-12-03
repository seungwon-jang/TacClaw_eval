"""Run inference away from the scheduler and keep device I/O off the UI thread."""

from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, Lock, Thread
import time

from .contracts import NS, Action, ArmState, Frame, GripperState, Observation, WorkerStatus, pin_current_thread


@dataclass(frozen=True, slots=True)
class Timing:
    max_sensor_age_s: float = 0.18
    max_sync_error_s: float = 0.10
    max_state_skew_s: float = 0.10
    max_result_age_s: float = 0.30
    max_command_late_s: float = 0.025
    command_watchdog_s: float = 0.35
    home_timeout_s: float = 8.0
    scheduler_poll_s: float = 0.005

    def __post_init__(self):
        for name in self.__slots__:
            if not 0 < getattr(self, name) < 60:
                raise ValueError(f"Invalid timing setting {name}")


@dataclass(frozen=True, slots=True)
class RuntimeView:
    mode: str
    phase: str
    message: str
    policy_ready: bool
    motion_allowed: bool
    can_start: bool
    can_home: bool
    frames: dict[str, Frame]
    statuses: dict[str, WorkerStatus]
    arm: ArmState | None
    gripper: GripperState | None
    stats: dict
    checkpoint: str = ""
    can_choose_checkpoint: bool = False
    checkpoint_note: str = ""
    can_home_gripper: bool = False


class EvalRuntime:
    """Combines a fixed device profile with an operator-selected policy."""

    def __init__(self, sensors, devices, policy, *, timing=None, mode="mock",
                 motion_allowed=False, home_joints=None,
                 scheduler_cpus=None, policy_cpus=None, checkpoint_factory=None,
                 checkpoint="", checkpoint_note=""):
        self.sensors, self.devices, self.policy = sensors, devices, policy
        self.timing = timing or Timing()
        self.mode = mode
        self.motion_allowed = motion_allowed
        self.home_joints = home_joints
        self.scheduler_cpus = scheduler_cpus
        self.policy_cpus = policy_cpus
        self._checkpoint_factory = checkpoint_factory
        self._checkpoint = checkpoint
        self._checkpoint_note = checkpoint_note
        self._phase, self._message = "idle", "Waiting for device observations"
        self._policy_ready = False
        self._waiting_observation_check = False
        self._probe = None
        self._prompt = ""
        self._epoch = 0
        self._seen_generations = None
        self._frame_key = None
        self._last_command_ns = 0
        self._rollout_started_ns = 0
        self._next_request_ns = 0
        self._home_deadline_ns = None
        self._gripper_home_generation = None
        self._commands = Queue(maxsize=8)
        self._jobs = Queue(maxsize=1)
        self._results = Queue(maxsize=1)
        self._predicted = deque()
        self._in_flight = False
        self._stop_request = Event()
        self._closed = Event()
        self._wake = Event()
        self._view_lock = Lock()
        self._interlock = Lock()
        self._metrics = {key: deque(maxlen=512) for key in (
            "inference_ms", "sensor_age_ms", "sensor_skew_ms", "state_skew_ms",
            "result_age_ms", "schedule_late_ms", "command_period_ms")}
        self._counters = dict(submitted=0, expired=0, discarded=0, faults=0)
        self._worker = None
        self._inference = None

    def start(self):
        if self._worker is not None or self._closed.is_set():
            raise RuntimeError("Runtime can only be started once")
        self.devices.start()
        self.sensors.start()
        if self.policy is not None or self._checkpoint_factory is not None:
            self._inference = Thread(target=self._policy_loop, name="TacClaw policy", daemon=True)
            self._inference.start()
        self._worker = Thread(target=self._main, name="TacClaw scheduler", daemon=True)
        self._worker.start()

    def request(self, command, prompt="", *, expected_generation=None):
        """Queue operator intent. Stop bypasses the ordinary command queue."""
        if self._closed.is_set():
            return False
        if command == "stop":
            self._stop_request.set()
            # Fence already queued device work before returning to the caller.
            with self._interlock:
                self.devices.stop_motion()
        elif command in {"deploy", "start", "home", "home-gripper", "recover-arm", "recover-gripper", "select-checkpoint"}:
            if self._phase == "homing-gripper" or self._stop_request.is_set():
                return False
            if command == "home-gripper":
                status = self.devices.status().get("gripper")
                if (status is None or status.state != "ready" or not self._can_home_gripper(self._phase)
                        or (expected_generation is not None and expected_generation != status.generation)):
                    return False
                expected_generation = status.generation
            try:
                self._commands.put_nowait((command, prompt.strip(), expected_generation))
            except Full:
                return False
        else:
            raise ValueError(f"Unknown command: {command}")
        self._wake.set()
        return True

    def request_checkpoint(self, path):
        if self._checkpoint_factory is None or not str(path).strip():
            return False
        return self.request("select-checkpoint", str(path))

    def _can_home_gripper(self, phase):
        return (self.mode == "live" and self.motion_allowed and phase in {"idle", "ready", "fault"}
                and not self._in_flight and not self._stop_request.is_set() and not self._closed.is_set()
                and self.devices.can_home_gripper())

    def close(self):
        self._closed.set()
        shutdown = getattr(self.policy, "request_shutdown", None)
        if shutdown is not None:
            shutdown()
        with self._interlock:
            self.devices.stop_motion()
        self._wake.set()
        if self._worker is not None:
            self._worker.join(1.0)
        self.devices.close()
        self.sensors.close()
        if self._inference is not None:
            self._inference.join(4.0 if shutdown is not None else 0.2)

    @staticmethod
    def _summary(values):
        if not values:
            return {"n": 0}
        ordered = sorted(values)
        count = len(ordered)
        quantiles = {f"p{p}": round(ordered[(count * p + 99) // 100 - 1], 3) for p in (50, 95)}
        return dict(n=count, max=round(ordered[-1], 3), **quantiles)

    def snapshot(self, *, include_frames=True):
        arm, gripper = self.devices.states()
        statuses = {**self.sensors.status(), **self.devices.status()}
        with self._view_lock:
            phase, message, ready, probe = self._phase, self._message, self._policy_ready, self._probe
            checkpoint = self._checkpoint
            metrics = {key: tuple(xs) for key, xs in self._metrics.items()}
            counts = self._counters.copy()
        for key, values in metrics.items():
            counts[key] = self._summary(values)
        if hasattr(self.sensors, "metrics"):
            counts["sensors"] = self.sensors.metrics()
        if hasattr(self.devices, "metrics"):
            counts["devices"] = self.devices.metrics()
        can_start = (self.mode != "observe" and self.motion_allowed and ready and probe is not None
                     and phase in {"ready", "fault"})
        can_home = (self.motion_allowed and self.home_joints is not None and arm is not None
                    and statuses.get("arm") is not None and statuses["arm"].state == "ready"
                    and phase in {"idle", "ready", "fault"})
        choose = (self._checkpoint_factory is not None and not self._in_flight
                  and phase in {"idle", "ready", "fault"})
        return RuntimeView(self.mode, phase, message, ready, self.motion_allowed, can_start, can_home,
                           self.sensors.latest() if include_frames else {}, statuses, arm, gripper, counts,
                           checkpoint, choose, self._checkpoint_note, self._can_home_gripper(phase))

    def _set_phase(self, phase, message):
        with self._view_lock:
            self._phase, self._message = phase, message

    def _record(self, key, ns):
        with self._view_lock:
            self._metrics[key].append(ns / 1_000_000)

    def _count(self, key, add=1):
        with self._view_lock:
            self._counters[key] += add

    def _invalidate(self):
        self._epoch += 1
        self._predicted.clear()
        self._frame_key = None
        self._seen_generations = None
        self._waiting_observation_check = False
        with self._interlock:
            self.devices.stop_motion()

    def _motion_call(self, callback, *args):
        with self._interlock:
            if self._stop_request.is_set() or self._closed.is_set():
                return False
            return callback(*args)

    def _fault(self, reason):
        self._invalidate()
        self._home_deadline_ns = None
        self._count("faults")
        self._set_phase("fault", reason)

    def _stop(self):
        while not self._commands.empty():
            try:
                self._commands.get_nowait()
            except Empty:
                break
        self._invalidate()
        if self._phase == "homing":
            self._set_phase("homing", "Stop requested. Native RT Home can continue. Check Desk.")
        elif self._phase == "homing-gripper":
            self._set_phase("homing-gripper", "Stop requested. An accepted SDK gripper Home may continue.")
        else:
            self._set_phase("ready" if self._policy_ready else "idle", "Stopped")
        self._stop_request.clear()

    def _observation(self, now_ns, statuses):
        bundle = self.sensors.snapshot(now_ns)
        if bundle is None:
            return None, "Waiting for synchronized camera and two tactile frames"
        if now_ns - bundle.sample_ns > self.timing.max_sensor_age_s * NS:
            return None, "Sensor sample expired"
        if bundle.timing_error_ns > self.timing.max_sync_error_s * NS:
            return None, "Sensor-to-host clock alignment outside tolerance"
        if any(role not in statuses or statuses[role].state != "ready" for role in ("arm", "gripper")):
            return None, "Franka or gripper state unavailable"
        arm, gripper = self.devices.nearby(bundle.sample_ns)
        if arm is None or gripper is None:
            return None, "Waiting for paired Franka and gripper state"
        if gripper.position_unit != "sdk_position":
            return None, "Gripper encoder counts need an explicit gripper Home"
        if gripper.width_m is None:
            return None, "Measured gripper width calibration is required"
        skew = max(abs(arm.received_ns - bundle.sample_ns), abs(gripper.received_ns - bundle.sample_ns))
        if skew > self.timing.max_state_skew_s * NS:
            return None, "Franka or gripper sample outside sensor alignment tolerance"
        return Observation(bundle, arm, gripper, self._prompt), ""

    def _generations(self, observation, statuses):
        return (observation.sensors.epoch, *(statuses[role].generation for role in ("arm", "gripper")))

    def _job(self, kind, payload=None, period_ns=0):
        if self._in_flight:
            return False
        self._jobs.put_nowait((self._epoch, kind, payload, period_ns))
        self._in_flight = True
        return True

    def _policy_probe(self):
        return getattr(self.policy, "warmup", None) or getattr(self.policy, "check_observation", None)

    def _validate_policy_timing(self, policy):
        if not (0 < policy.control_hz <= 100 and
                1 <= policy.exec_horizon <= policy.action_horizon <= 1024 and
                0 <= policy.first_action_offset_ticks / policy.control_hz < self.timing.max_result_age_s):
            raise ValueError("Policy timing is incompatible with the command age budget")

    def _operator(self, command, prompt, now, observation, reason, statuses, expected_generation=None):
        if command == "select-checkpoint":
            if (self._checkpoint_factory is not None and not self._in_flight
                    and self._phase in {"idle", "ready", "fault"}):
                self._invalidate()
                with self._view_lock:
                    self._policy_ready = False
                self._job("select", prompt)
                self._set_phase("selecting", "Checking the selected checkpoint directory")
        elif command.startswith("recover-"):
            if self._phase == "homing-gripper":
                return
            if self._phase == "homing":
                self._set_phase("homing", "Wait for Home completion or check Desk before reconnecting")
                return
            role = command.split("-", 1)[1]
            self._invalidate()
            self._home_deadline_ns = None
            self.devices.recover(role)
            self._set_phase("ready" if self._policy_ready else "idle", f"Reconnecting {role}")
        elif command == "deploy" and self._phase in {"idle", "ready", "fault"}:
            if self.policy is None:
                self._set_phase("fault", "No trained policy configured")
            elif self._job("prepare", replace(observation, prompt=prompt) if observation and prompt else None):
                with self._view_lock:
                    self._policy_ready = False
                self._set_phase("loading", "Checking policy contract and warming inference")
        elif command == "start" and self._phase in {"ready", "fault"}:
            if self.mode == "observe" or not self.motion_allowed:
                self._set_phase(self._phase, "Motion disabled in this session")
            elif not self._policy_ready or self._in_flight:
                self._set_phase(self._phase, "Deploy a policy and wait for it to be ready")
            elif observation is None or not prompt:
                self._set_phase(self._phase, reason or "Enter a language instruction")
            elif not self._motion_call(self.devices.allow_motion):
                self._set_phase(self._phase, "Device motion interlock is closed")
            else:
                self._prompt = prompt
                self._epoch += 1
                self._frame_key = None
                self._seen_generations = self._generations(observation, statuses)
                self._next_request_ns = self._last_command_ns = self._rollout_started_ns = now
                self._set_phase("running", "Policy active")
        elif command == "home" and self._phase in {"idle", "ready", "fault"}:
            if not self.motion_allowed or self.home_joints is None:
                self._set_phase(self._phase, "Calibrated Home is unavailable")
            else:
                self._invalidate()
                deadline = now + int(NS * self.timing.home_timeout_s)
                if self._motion_call(self.devices.request_home, deadline):
                    self._home_deadline_ns = deadline
                    self._set_phase("homing", "Waiting for fresh joint convergence")
                else:
                    self._fault("Home rejected by arm interlock")
        elif command == "home-gripper" and self._can_home_gripper(self._phase):
            if self._motion_call(self.devices.home_gripper, expected_generation):
                self._gripper_home_generation = expected_generation
                self._set_phase("homing-gripper", "Gripper Home accepted. Waiting for referenced SDK position.")
            else:
                self._set_phase(self._phase, "Gripper state changed. Review and confirm Home again.")

    def _consume_result(self, now):
        try:
            epoch, kind, data, error, elapsed, sample_ns, period_ns = self._results.get_nowait()
        except Empty:
            return
        self._in_flight = False
        if epoch != self._epoch:
            self._count("discarded")
            return
        if error:
            with self._view_lock:
                self._policy_ready = False
            self._fault(error)
        elif kind == "select":
            path, policy = data
            if not self.devices.set_command_period(1 / policy.control_hz):
                self._fault("Checkpoint switch requires idle devices")
                return
            self.policy = policy
            with self._view_lock:
                self._checkpoint = path
            self._set_phase("idle", "Checkpoint selected. Select Deploy to load it.")
        elif kind == "prepare" and sample_ns is None and self._policy_probe() is not None:
            self._waiting_observation_check = True
            self._set_phase("loading", "Policy loaded. Waiting for calibrated camera, tactile and state.")
        elif kind in {"prepare", "check"}:
            with self._view_lock:
                self._policy_ready = True
            self._set_phase("ready", "Policy ready. Start is explicit.")
        elif self._phase == "running":
            self._record("inference_ms", elapsed)
            self._record("result_age_ms", now - sample_ns)
            expires = sample_ns + int(self.timing.max_result_age_s * NS)
            if expires <= now:
                self._count("discarded")
                return
            first_due = sample_ns + self.policy.first_action_offset_ticks * period_ns
            late_allowance = int(self.timing.max_command_late_s * NS)
            upcoming = []
            for i, action in enumerate(data):
                due = first_due + i * period_ns
                deadline = min(expires, due + late_allowance)
                if deadline <= max(now, due):
                    self._count("expired")
                else:
                    upcoming.append((due, deadline, action))
            if upcoming:
                kept = (slot for slot in self._predicted if slot[0] < upcoming[0][0])
                self._predicted = deque((*kept, *upcoming))

    def _run(self, now, observation, reason, statuses):
        if observation is None:
            self._fault(reason)
            return
        if self._generations(observation, statuses) != self._seen_generations:
            self._fault("Device reconnected. Previous commands discarded.")
            return
        if now - self._last_command_ns > self.timing.command_watchdog_s * NS:
            self._fault("Policy command deadline missed")
            return
        for role, last_dispatch in zip(("Franka", "Gripper"), self.devices.dispatch_progress()):
            if now - max(self._rollout_started_ns, last_dispatch) > self.timing.command_watchdog_s * NS:
                self._fault(f"{role} did not dispatch policy commands before the watchdog deadline")
                return

        latest = None
        while self._predicted and self._predicted[0][0] <= now:
            due, expires, action = self._predicted.popleft()
            if now >= expires or latest is not None:
                self._count("expired")
            if now < expires:
                latest = due, expires, action
        if latest is not None and not self._stop_request.is_set():
            due, expires, action = latest
            if not self._motion_call(self.devices.submit, action, expires):
                if self._stop_request.is_set() or self._closed.is_set():
                    return
                self._fault("Device rejected or expired a policy command")
                return
            self._count("submitted")
            submitted_ns = time.monotonic_ns()
            self._record("schedule_late_ms", submitted_ns - due)
            self._record("command_period_ms", submitted_ns - self._last_command_ns)
            self._last_command_ns = submitted_ns

        frame = observation.sensors.frames["camera"]
        key = frame.boot_id, frame.exposure_ns
        period_ns = int(NS / self.policy.control_hz)
        # Refill ahead of queue depletion. Keep only one inference in flight.
        if (now >= self._next_request_ns and key != self._frame_key
                and not self._stop_request.is_set()
                and self._job("infer", observation, period_ns)):
            interval_ns = period_ns * self.policy.exec_horizon
            ticks = (now - self._next_request_ns) // interval_ns + 1
            self._next_request_ns += ticks * interval_ns
            self._frame_key = key
            self._record("sensor_age_ms", now - observation.sensors.sample_ns)
            self._record("sensor_skew_ms", observation.sensors.skew_ns)
            self._record("state_skew_ms", max(abs(x.received_ns - observation.sensors.sample_ns)
                                              for x in (observation.arm, observation.gripper)))

    def _home_status(self, now, statuses):
        status = statuses.get("arm")
        arm, _ = self.devices.states()
        outcome = self.devices.home_outcome()
        if now >= self._home_deadline_ns:
            self._fault("Home completion timed out. Verify arm position in Desk.")
        elif outcome == "failed" or status is None or status.state not in {"homing", "ready"} or arm is None:
            self._fault("Arm state was lost during Home. Verify arm position in Desk.")
        elif outcome in {"succeeded", "cancelled"}:
            self._home_deadline_ns = None
            message = "Home reached" if outcome == "succeeded" else "Home cancelled or ended after Stop"
            self._set_phase("ready" if self._policy_ready else "idle", message)

    def _gripper_home_status(self):
        status = self.devices.status()["gripper"]
        if status.state == "referencing":
            return
        _, state = self.devices.states()
        if (status.generation == self._gripper_home_generation and status.state == "ready"
                and state is not None and state.position_unit == "sdk_position"):
            self._set_phase("ready" if self._policy_ready else "idle", "Gripper Home reached. SDK position is referenced.")
        else:
            self._fault(f"Gripper Home ended without a confirmed reference. {status.detail or status.state}")
        self._gripper_home_generation = None

    def _main(self):
        try:
            pin_current_thread(self.scheduler_cpus)
            while not self._closed.is_set():
                now = time.monotonic_ns()
                if self._stop_request.is_set():
                    self._stop()
                statuses = self.devices.status()
                observation, reason = self._observation(now, statuses)
                with self._view_lock:
                    self._probe = observation
                try:
                    command, prompt, expected_generation = self._commands.get_nowait()
                except Empty:
                    pass
                else:
                    self._operator(command, prompt, now, observation, reason, statuses, expected_generation)
                    # A newly accepted Start uses the new prompt from the next tick.
                    observation = None
                self._consume_result(now)
                if self._waiting_observation_check and observation is not None:
                    probe = replace(observation, prompt=self._prompt or "Observation contract check")
                    if self._job("check", probe):
                        self._waiting_observation_check = False
                        self._set_phase("loading", "Warming inference with the current observation")
                if self._phase == "running" and observation is not None:
                    self._run(now, observation, reason, statuses)
                elif self._phase == "running" and reason:
                    self._fault(reason)
                elif self._phase == "homing":
                    self._home_status(now, self.devices.status())
                elif self._phase == "homing-gripper":
                    self._gripper_home_status()
                delay = self.timing.scheduler_poll_s
                if self._predicted:
                    until_due = (self._predicted[0][0] - time.monotonic_ns()) / NS
                    delay = max(0.0, min(delay, until_due))
                self._wake.wait(delay)
                self._wake.clear()
        except Exception as exc:
            self._fault(f"Scheduler error: {exc}")
        finally:
            self._invalidate()

    def _policy_loop(self):
        affinity_error = None
        try:
            pin_current_thread(self.policy_cpus)
        except (ValueError, OSError) as exc:
            affinity_error = str(exc)
        try:
            while not self._closed.is_set():
                try:
                    epoch, kind, observation, period_ns = self._jobs.get(timeout=0.1)
                except Empty:
                    continue
                started = time.monotonic_ns()
                sample_ns = None if kind == "select" or observation is None else observation.sensors.sample_ns
                error, data = affinity_error, None
                if not error:
                    try:
                        if kind == "select":
                            path = Path(observation).expanduser().resolve()
                            policy = self._checkpoint_factory(path)
                            self._validate_policy_timing(policy)
                            if self.policy is not None:
                                self.policy.close()
                            data = str(path), policy
                        elif kind == "prepare":
                            self._validate_policy_timing(self.policy)
                            self.policy.prepare()
                            probe = self._policy_probe()
                            if observation is not None and probe is not None:
                                probe(observation)
                        elif kind == "check":
                            self._policy_probe()(observation)
                        else:
                            data = tuple(self.policy.infer(observation))
                            if not (self.policy.exec_horizon <= len(data) <= self.policy.action_horizon
                                    and all(isinstance(action, Action) for action in data)):
                                raise ValueError("Malformed policy action chunk")
                            data = data[:self.policy.exec_horizon]
                    except Exception as exc:
                        error = f"Policy {kind} failed: {exc}"
                self._results.put_nowait((epoch, kind, data, error, time.monotonic_ns() - started,
                                          sample_ns, period_ns))
                self._wake.set()
        finally:
            if self.policy is not None:
                self.policy.close()
