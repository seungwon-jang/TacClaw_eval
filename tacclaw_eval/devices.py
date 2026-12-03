"""Independent actuator workers for the Franka NUC and DM-TacClaw."""
from __future__ import annotations

from bisect import bisect_left
from collections import deque
from dataclasses import dataclass, field, replace
from math import ceil, dist, isfinite
import multiprocessing
from numbers import Integral
import socket
import struct
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .contracts import Action, ArmState, GripperState, WorkerStatus, pin_current_thread


HOME_Q = (0., -.785398, 0., -2.356194, 0., 1.570796, .785398)
_CMD = struct.Struct('<IIB3xd3d4d3d3d')
_STATE = struct.Struct('<IId7d7d7d16ddIB3x7d7d7d6d6d3dIBB2x')
_REGISTER = struct.Struct('<IIB3x5d').pack(0x46525447, 0, 0, *([0.] * 5))
_ZERO_POSE = (0.,) * 6


def _finite(values, size):
    return len(values) == size and all(isfinite(x) for x in values)


class _ArmEpochError(ConnectionError):
    """A reflex counter or the server's clock changed unexpectedly."""


class _GripperReferenceError(RuntimeError):
    """An explicitly requested reference did not yield fresh normalized feedback."""


class _MotionError(ValueError):
    """A queued target violates a limit when the worker checks it."""


class FrankaUDP:
    """Desk-configured O_T_EE over the NUC's little-endian RT UDP protocol."""

    def __init__(self, host, port=50100, *, max_transport_delay_s=.05):
        if not isfinite(max_transport_delay_s) or max_transport_delay_s <= 0:
            raise ValueError('arm transport delay limit must be finite and positive')
        self._max_transport_delay_ns = round(max_transport_delay_s * 1e9)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._socket.setblocking(False)
            self._socket.connect((host, port))
        except BaseException:
            self._socket.close()
            raise
        self._next_registration = 0.
        self._server_stamp = None
        self._clock_offset_ns = None
        self._reflex_count = None
        # cmd_seq on the NUC is compared against the last applied target.
        self._seq = time.monotonic_ns() & 0xFFFFFFFF

    def read(self):
        now = time.monotonic()
        if now >= self._next_registration:
            self._socket.send(_REGISTER)
            self._next_registration = now + .8
        result = None
        had_progress = self._server_stamp is not None
        for _ in range(64):
            try:
                packet = self._socket.recv(_STATE.size + 1)
            except BlockingIOError:
                break
            received_ns = time.monotonic_ns()
            if len(packet) != _STATE.size:
                continue
            values = _STATE.unpack(packet)
            stamp, reflex = values[2], values[41]
            if values[0] != 0x46525453 or not isfinite(stamp) or stamp <= 0:
                continue
            if self._server_stamp is not None and stamp <= self._server_stamp:
                if self._server_stamp - stamp > 1.:
                    raise _ArmEpochError('NUC monotonic clock regressed')
                continue
            matrix = np.array(values[24:40]).reshape(4, 4, order='F')
            rotation = matrix[:3, :3]
            if (not np.isfinite(matrix).all() or not _finite(values[3:10], 7)
                    or not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-4)
                    or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
                    or not np.isclose(np.linalg.det(rotation), 1, atol=1e-4)
                    or not 0 <= values[40] <= 1 or values[42] not in (0, 1, 2)):
                continue
            if self._reflex_count is not None and reflex != self._reflex_count:
                raise _ArmEpochError('NUC reflex counter changed. Inspect the arm and NUC before recovery')
            observed_offset = received_ns - round(stamp * 1e9)
            if self._clock_offset_ns is None:
                self._clock_offset_ns = observed_offset
            else:
                # Allow 200 ppm of relative clock drift. The minimum observed
                # transit time anchors the offset even as more packets queue.
                drift_ns = round((stamp - self._server_stamp) * 200_000)
                self._clock_offset_ns = min(observed_offset, self._clock_offset_ns + drift_ns)
            self._server_stamp = stamp
            self._reflex_count = reflex
            # A fresh socket can receive the server's frozen packet. Require
            # progress across reads before it can authorize motion.
            if (had_progress
                    and observed_offset - self._clock_offset_ns <= self._max_transport_delay_ns):
                pose = (*matrix[:3, 3], *Rotation.from_matrix(rotation).as_rotvec())
                result = ArmState(received_ns, pose, values[3:10], values[40], reflex, values[42],
                                  source_timestamp_ns=round(stamp * 1e9))
        else:
            # A full receive budget cannot establish that the sampled packet
            # is near the head of a backed-up kernel queue.
            return None
        return result

    def _send(self, mode, pose):
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        quat = Rotation.from_rotvec(pose[3:]).as_quat()
        if quat[3] < 0:
            quat = -quat
        packet = _CMD.pack(0x46525443, self._seq, mode, time.time(),
                           *pose[:3], *quat, *([0.] * 6))
        self._socket.send(packet)

    def target(self, pose):
        self._send(0, pose)

    def hold(self):
        self._send(1, _ZERO_POSE)

    def home(self):
        self._send(2, _ZERO_POSE)

    def close(self):
        self._socket.close()


@dataclass(frozen=True)
class WidthCalibration:
    """Measured raw-position/width pairs, increasing in both coordinates."""

    pairs: tuple[tuple[int, float], ...]

    def __post_init__(self):
        pairs = tuple(tuple(p) for p in self.pairs)
        if len(pairs) < 2 or any(len(p) != 2 for p in pairs):
            raise ValueError('at least two measured raw/width pairs are required')
        if any(isinstance(raw, bool) or not isinstance(raw, Integral)
               or not 0 <= raw <= 1000 or not isfinite(width) or width < 0
               for raw, width in pairs):
            raise ValueError('raw calibration positions must be integers in 0–1000 and widths nonnegative')
        if any(a >= b or x >= y for (a, x), (b, y) in zip(pairs, pairs[1:])):
            raise ValueError('calibration requires strictly increasing raw positions and widths')
        object.__setattr__(self, 'pairs', pairs)

    def _interpolate(self, x, inputs, outputs):
        if not inputs[0] <= x <= inputs[-1]:
            raise ValueError('gripper position is outside measured calibration')
        i = max(1, bisect_left(inputs, x))
        fraction = (x - inputs[i - 1]) / (inputs[i] - inputs[i - 1])
        return outputs[i - 1] + fraction * (outputs[i] - outputs[i - 1])

    def to_width(self, raw):
        if isinstance(raw, bool) or not isinstance(raw, Integral):
            raise ValueError('gripper read_pos did not return an integer')
        positions, widths = zip(*self.pairs)
        return self._interpolate(raw, positions, widths)

    def to_raw(self, width):
        positions, widths = zip(*self.pairs)
        return round(self._interpolate(width, widths, positions))


class DMGripper:
    """SDK calls are serialized by the hub's gripper worker."""

    def __init__(self, server_address, calibration=None):
        from dm_lingkong_grip_sdk import LingkongGrip

        self._calibration = calibration
        self._grip = LingkongGrip(server_address=server_address)

    def read(self):
        start = time.monotonic_ns()
        raw = self._grip.read_pos()
        if isinstance(raw, bool) or not isinstance(raw, Integral) or not 0 <= raw <= 1000:
            raise ValueError('gripper read_pos returned an invalid raw position')
        width = None if self._calibration is None else self._calibration.to_width(raw)
        return GripperState(start, width, int(raw))

    def quantize(self, width):
        if self._calibration is None:
            raise ValueError('gripper width calibration is required for motion')
        raw = self._calibration.to_raw(width)
        return self._calibration.to_width(raw), raw

    def target(self, raw):
        self._grip.move_to_pos(raw)

    def close(self):
        self._grip.close()


def _dm_process(driver_factory, address, calibration, requests, replies):
    """Run one SDK instance. The parent owns deadlines and child termination."""
    driver = None
    try:
        driver = driver_factory(address, calibration)
        replies.send((True, None))
        while True:
            operation, value = requests.recv()
            if operation == 'close':
                closing_driver = driver
                driver = None
                closing_driver.close()
                replies.send((True, None))
                return
            if operation == 'read':
                result = driver.read()
            elif operation == 'target':
                result = driver.target(value)
            elif operation == 'home_gripper':
                result = driver.home_gripper()
            else:
                raise ValueError('unknown gripper SDK operation')
            replies.send((True, result))
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        try:
            replies.send((False, f'{type(exc).__name__}: {exc}'))
        except OSError:
            pass
    finally:
        if driver is not None:
            driver.close()
        requests.close()
        replies.close()


class ProcessDMGripper:
    """Serial SDK transport whose child is reaped before reuse or recovery."""

    def __init__(self, server_address, calibration=None, *, timeout_s=.5,
                 startup_timeout_s=3., home_timeout_s=15., driver_factory=DMGripper):
        if any(not isfinite(x) or x <= 0 for x in (timeout_s, startup_timeout_s, home_timeout_s)):
            raise ValueError('gripper IPC deadlines must be finite and positive')
        self._address = server_address
        self._calibration = calibration
        self._timeout_s = timeout_s
        self._startup_timeout_s = startup_timeout_s
        self._home_timeout_s = home_timeout_s
        self._driver_factory = driver_factory
        self._interrupted = threading.Event()
        self._process = self._requests = self._replies = None
        self._closed = False

    def _wait_reply(self, deadline, operation):
        while not self._interrupted.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f'gripper SDK {operation} timed out')
            if self._replies.poll(min(remaining, .02)):
                success, result = self._replies.recv()
                if success:
                    return result
                raise ConnectionError(f'gripper SDK {operation}: {result}')
        raise ConnectionError(f'gripper SDK {operation} interrupted')

    def _start(self):
        if self._closed or self._interrupted.is_set():
            raise ConnectionError('gripper SDK worker is closed or interrupted')
        deadline = time.monotonic() + self._startup_timeout_s
        context = multiprocessing.get_context('spawn')
        child_requests, self._requests = context.Pipe(duplex=False)
        self._replies, child_replies = context.Pipe(duplex=False)
        process = context.Process(target=_dm_process, name='tacclaw-dm-sdk', daemon=True,
                                  args=(self._driver_factory, self._address, self._calibration,
                                        child_requests, child_replies))
        try:
            process.start()
            self._process = process
        finally:
            child_requests.close()
            child_replies.close()
        self._wait_reply(deadline, 'startup')

    def _request(self, operation, value=None, timeout_s=None):
        try:
            if self._process is None:
                self._start()
            if self._interrupted.is_set():
                raise ConnectionError(f'gripper SDK {operation} interrupted')
            deadline = time.monotonic() + (self._timeout_s if timeout_s is None else timeout_s)
            # One small request is outstanding at a time on an empty pipe.
            self._requests.send((operation, value))
            return self._wait_reply(deadline, operation)
        except Exception:
            self.interrupt()
            self.close()
            raise

    def read(self):
        return self._request('read')

    def home_gripper(self):
        if self._process is None:
            raise ConnectionError('referencing requires the current connected gripper')
        return self._request('home_gripper', timeout_s=self._home_timeout_s)

    def quantize(self, width):
        if self._calibration is None:
            raise ValueError('gripper width calibration is required for motion')
        raw = self._calibration.to_raw(width)
        return self._calibration.to_width(raw), raw

    def target(self, raw):
        self._request('target', raw)

    def interrupt(self):
        """Wake a waiting worker without racing its pipe reads or cleanup."""
        self._interrupted.set()

    def close(self):
        self._closed = True
        process = self._process
        try:
            if process is not None and process.is_alive() and not self._interrupted.is_set():
                self._requests.send(('close', None))
                self._wait_reply(time.monotonic() + min(self._timeout_s, .1), 'close')
                process.join(.02)
        except (OSError, ConnectionError, EOFError):
            pass
        finally:
            if process is not None:
                if process.is_alive():
                    process.terminate()
                    process.join(.08)
                if process.is_alive():
                    process.kill()
                # A new SDK instance must never overlap the old process.
                process.join()
                process.close()
            for endpoint in (self._requests, self._replies):
                if endpoint is not None:
                    endpoint.close()
            self._process = self._requests = self._replies = None


@dataclass(frozen=True)
class MotionLimits:
    xyz_min: tuple[float, float, float]
    xyz_max: tuple[float, float, float]
    max_linear_m_s: float
    max_angular_rad_s: float
    width_min_m: float
    width_max_m: float
    max_width_m_s: float
    home_joints: tuple[float, ...]
    command_period_s: float = field(default=1 / 30, kw_only=True)
    home_tolerance_rad: float = field(default=.05, kw_only=True)
    min_success_rate: float = field(default=.9, kw_only=True)

    def __post_init__(self):
        for name, size in (('xyz_min', 3), ('xyz_max', 3), ('home_joints', 7)):
            vector = tuple(getattr(self, name))
            if not _finite(vector, size):
                raise ValueError(f'{name} must have {size} finite entries')
            object.__setattr__(self, name, vector)
        if any(low >= high for low, high in zip(self.xyz_min, self.xyz_max)):
            raise ValueError('xyz_min must be strictly below xyz_max')
        positive = (self.max_linear_m_s, self.max_angular_rad_s, self.max_width_m_s,
                    self.command_period_s, self.home_tolerance_rad)
        if any(not isfinite(x) or x <= 0 for x in positive):
            raise ValueError('speed, period and HOME tolerance limits must be finite and positive')
        if not 0 <= self.width_min_m < self.width_max_m < float('inf'):
            raise ValueError('invalid width limits')
        if not 0 < self.min_success_rate <= 1:
            raise ValueError('invalid minimum arm success rate')

    def check(self, action):
        if not _finite(action.pose6, 6) or not isfinite(action.width_m):
            return False
        return (all(low <= x <= high
                    for low, x, high in zip(self.xyz_min, action.pose6, self.xyz_max))
                and self.width_min_m <= action.width_m <= self.width_max_m)


@dataclass
class _Home:
    deadline_ns: int
    event: threading.Event = field(default_factory=threading.Event)
    sent_ns: int | None = None
    saw_motion: bool = False
    success: bool = False
    cancelled: bool = False


@dataclass
class _CommandMetrics:
    queue_ns: deque = field(default_factory=lambda: deque(maxlen=256))
    send_ns: deque = field(default_factory=lambda: deque(maxlen=256))
    sent: int = 0
    deduplicated: int = 0
    expired: int = 0
    rejected: int = 0
    superseded: int = 0

    @staticmethod
    def _percentile_ms(values, percentile):
        if not values:
            return None
        ordered = sorted(values)
        return ordered[ceil(len(ordered) * percentile) - 1] / 1e6

    def snapshot(self):
        return {
            'sent': self.sent, 'deduplicated': self.deduplicated,
            'expired': self.expired, 'rejected': self.rejected,
            'superseded': self.superseded,
            'queue_p50_ms': self._percentile_ms(self.queue_ns, .5),
            'queue_p95_ms': self._percentile_ms(self.queue_ns, .95),
            'send_p50_ms': self._percentile_ms(self.send_ns, .5),
            'send_p95_ms': self._percentile_ms(self.send_ns, .95),
        }


@dataclass
class _Worker:
    factory: object
    max_age_ns: int
    period: float
    cpus: object
    wake: threading.Event = field(default_factory=threading.Event)
    history: deque = field(default_factory=lambda: deque(maxlen=64))
    state: str = 'idle'
    detail: str = ''
    generation: int = 0
    retries: int = 0
    last_sample_ns: int | None = None
    phase_started_ns: int = 0
    reset: bool = False
    pending: tuple | None = None
    last_target: tuple | None = None
    serviced_ns: int = 0
    metrics: _CommandMetrics = field(default_factory=_CommandMetrics)
    interrupt_io: object = None


class DeviceHub:
    """Own both serial device workers and their latest-only command mailboxes.

    Arm drivers have nonblocking target/hold/home methods. Gripper drivers
    may block and own their RPC independently of the arm and caller.
    """

    def __init__(self, arm_factory, gripper_factory, limits, *, arm_stale_s=.3,
                 gripper_stale_s=.5, arm_poll_s=.01, gripper_poll_s=.05,
                 arm_cpus=None, gripper_cpus=None):
        if any(not isfinite(x) or x <= 0
               for x in (arm_stale_s, gripper_stale_s, arm_poll_s, gripper_poll_s)):
            raise ValueError('poll and stale intervals must be finite and positive')
        self._workers = {
            'arm': _Worker(arm_factory, int(arm_stale_s * 1e9), arm_poll_s, arm_cpus),
            'gripper': _Worker(gripper_factory, int(gripper_stale_s * 1e9), gripper_poll_s, gripper_cpus),
        }
        self._limits = limits
        self._threads = []
        self._lock = threading.Lock()
        self._closing = False
        self._allowed = False
        self._motion_epoch = 0
        self._motion_fault = None
        self._arm_active = False
        self._arm_dispatch_queued_ns = None
        self._holding = False
        self._home = None
        self._home_uncertain = False
        self._home_outcome = 'idle'
        self._gripper_reference = None

    def start(self):
        with self._lock:
            if self._threads or self._closing:
                return
            for role in self._workers:
                thread = threading.Thread(target=self._run, args=(role,), name=f'device-{role}', daemon=True)
                self._threads.append(thread)
                thread.start()

    def _fresh(self, role, now, *, during_reset=False):
        worker = self._workers[role]
        if worker.history and (during_reset or not worker.reset):
            state = worker.history[-1]
            if 0 <= now - state.received_ns <= worker.max_age_ns:
                return state
        return None

    def states(self):
        with self._lock:
            now = time.monotonic_ns()
            return tuple(self._fresh(role, now) for role in self._workers)

    def nearby(self, at_ns):
        with self._lock:
            now = time.monotonic_ns()
            return tuple(
                min(worker.history, key=lambda s: abs(s.received_ns - at_ns))
                if self._fresh(role, now) is not None else None
                for role, worker in self._workers.items()
            )

    def status(self):
        with self._lock:
            now = time.monotonic_ns()
            result = {}
            for role, worker in self._workers.items():
                state, detail = worker.state, worker.detail
                if role == 'gripper' and self._gripper_reference is not None:
                    state, detail = 'referencing', 'SDK gripper reference pending or in progress'
                if role == 'arm' and self._home is not None and state == 'ready':
                    state, detail = 'homing', 'Native HOME pending or in progress'
                if state in ('ready', 'homing') and self._fresh(role, now) is None:
                    state, detail = 'stale', 'State stopped advancing or the device call is blocked'
                if state == 'connecting' and now - worker.phase_started_ns > worker.max_age_ns:
                    state, detail = 'stale', 'Connection or initial state read is blocked'
                if role == 'arm' and self._home_uncertain and state == 'ready':
                    state, detail = 'fault', 'Native HOME completion was not confirmed. Inspect the arm and reconnect'
                if self._motion_fault is not None and state == 'ready':
                    fault_role, error = self._motion_fault
                    if fault_role == role:
                        state, detail = 'fault', error
                result[role] = WorkerStatus(state, detail, worker.generation,
                                            worker.last_sample_ns, worker.retries)
            return result

    def metrics(self):
        with self._lock:
            return {role: worker.metrics.snapshot() for role, worker in self._workers.items()}

    def dispatch_progress(self):
        """Monotonic time of successful local dispatch or validated no-op."""
        with self._lock:
            return tuple(worker.serviced_ns for worker in self._workers.values())

    def set_command_period(self, period_s):
        with self._lock:
            if self._allowed or self._home is not None or self._closing:
                return False
            if self._limits is not None:
                self._limits = replace(self._limits, command_period_s=period_s)
            return True

    def _arm_safe(self, now, *, during_reset=False):
        arm = self._fresh('arm', now, during_reset=during_reset)
        return (self._limits is not None and arm is not None and arm.mode in (0, 1)
                and arm.success_rate >= self._limits.min_success_rate)

    def _gripper_safe(self, now):
        state = self._fresh('gripper', now)
        return state is not None and state.position_unit == 'sdk_position' and state.width_m is not None

    def _reference_ready(self, now):
        worker = self._workers['gripper']
        state = self._fresh('gripper', now)
        arm = self._fresh('arm', now)
        return (self._limits is not None and not self._closing and not self._allowed and not self._holding
                and self._home is None and not self._home_uncertain and self._motion_fault is None
                and (arm is None or arm.mode != 2) and worker.state == 'ready'
                and state is not None and state.position_unit == 'encoder_counts')

    def can_home_gripper(self):
        with self._lock:
            return self._gripper_reference is None and self._reference_ready(time.monotonic_ns())

    def home_gripper(self, expected_generation=None):
        with self._lock:
            worker = self._workers['gripper']
            if (self._gripper_reference is not None or not self._reference_ready(time.monotonic_ns())
                    or (expected_generation is not None and expected_generation != worker.generation)):
                return False
            self._gripper_reference = (worker.generation, self._motion_epoch)
            worker.wake.set()
            return True

    def allow_motion(self):
        with self._lock:
            now = time.monotonic_ns()
            if (self._closing or self._holding or self._home is not None or self._home_uncertain
                    or self._gripper_reference is not None
                    or not self._arm_safe(now) or not self._gripper_safe(now)):
                return False
            self._allowed = True
            self._motion_fault = None
            return True

    def submit(self, action, expires_ns):
        with self._lock:
            now = time.monotonic_ns()
            if expires_ns <= now:
                for worker in self._workers.values():
                    worker.metrics.expired += 1
                return False
            if not self._allowed:
                for worker in self._workers.values():
                    worker.metrics.rejected += 1
                return False
            if (not self._arm_safe(now) or not self._gripper_safe(now)
                    or not self._limits.check(action)):
                for worker in self._workers.values():
                    worker.metrics.rejected += 1
                self._stop_locked()
                return False
            action = Action(tuple(action.pose6), float(action.width_m))
            for worker in self._workers.values():
                if worker.pending is not None:
                    worker.metrics.superseded += 1
                worker.pending = (action, expires_ns, worker.generation, now)
                worker.wake.set()
            return True

    def _stop_locked(self):
        self._allowed = False
        self._motion_epoch += 1
        self._arm_dispatch_queued_ns = None
        if self._gripper_reference is not None:
            gripper = self._workers['gripper']
            gripper.reset = True
            if gripper.interrupt_io is not None:
                gripper.interrupt_io()
            gripper.wake.set()
        for worker in self._workers.values():
            if worker.pending is not None:
                worker.metrics.rejected += 1
            worker.pending = None
            worker.last_target = None
        if self._arm_active:
            self._holding = True
            self._workers['arm'].wake.set()

    def _cancel_home(self):
        if self._home is not None:
            self._home.cancelled = True
            self._home.event.set()
            if self._home.sent_ns is None:
                self._finish_home('cancelled')

    def _finish_home(self, outcome):
        request = self._home
        request.success = outcome == 'succeeded'
        self._home = None
        self._home_outcome = outcome
        request.event.set()

    def home_outcome(self):
        with self._lock:
            return self._home_outcome

    def stop_motion(self):
        with self._lock:
            self._stop_locked()
            self._cancel_home()

    def _enqueue_home(self, deadline_ns):
        with self._lock:
            now = time.monotonic_ns()
            if (self._closing or self._home is not None or self._home_uncertain or self._gripper_reference is not None
                    or not self._arm_safe(now) or deadline_ns <= now
                    or not np.allclose(self._limits.home_joints, HOME_Q, rtol=0, atol=1e-6)):
                return None
            self._stop_locked()
            request = self._home = _Home(deadline_ns)
            self._home_outcome = 'pending'
            self._workers['arm'].wake.set()
            return request

    def request_home(self, deadline_ns):
        return self._enqueue_home(deadline_ns) is not None

    def home(self, deadline_ns):
        request = self._enqueue_home(deadline_ns)
        if request is None:
            return False
        request.event.wait(max(0, (deadline_ns - time.monotonic_ns()) / 1e9))
        with self._lock:
            if self._home is request and time.monotonic_ns() >= deadline_ns:
                self._home_uncertain = request.sent_ns is not None
                self._finish_home('failed')
            return request.success

    def recover(self, role):
        with self._lock:
            worker = self._workers[role]
            if self._closing:
                return False
            self._stop_locked()
            self._cancel_home()
            if self._motion_fault is not None and self._motion_fault[0] == role:
                self._motion_fault = None
            worker.reset = True
            if worker.interrupt_io is not None:
                worker.interrupt_io()
            worker.wake.set()
            return True

    def close(self):
        with self._lock:
            self._stop_locked()
            self._cancel_home()
            self._closing = True
            for worker in self._workers.values():
                if worker.interrupt_io is not None:
                    worker.interrupt_io()
                worker.wake.set()
        for thread in self._threads:
            thread.join(timeout=.3)

    def _publish(self, role, sample, worker, epoch):
        if sample is None:
            return
        previous = worker.history[-1] if worker.history else None
        if (worker.reset or worker.generation != epoch
                or (previous is not None and sample.received_ns <= previous.received_ns)):
            return
        if role == 'arm':
            if (not _finite(sample.pose6, 6) or not _finite(sample.joints, 7)
                    or sample.mode not in (0, 1, 2) or not 0 <= sample.success_rate <= 1):
                raise ValueError('invalid arm state')
            if previous is not None and sample.reflex_count != previous.reflex_count:
                raise _ArmEpochError('NUC reflex counter changed. Inspect the arm and NUC before recovery')
        else:
            if (sample.position_unit not in ('encoder_counts', 'sdk_position')
                    or isinstance(sample.raw_position, bool) or not isinstance(sample.raw_position, Integral)
                    or (sample.position_unit == 'sdk_position' and not 0 <= sample.raw_position <= 1000)
                    or (sample.position_unit == 'encoder_counts' and sample.width_m is not None)):
                raise ValueError('invalid gripper position or reference')
            if sample.width_m is not None and (not isfinite(sample.width_m) or sample.width_m < 0):
                raise ValueError('invalid gripper width')
        worker.history.append(sample)
        worker.last_sample_ns = sample.received_ns
        worker.state = 'homing' if role == 'arm' and sample.mode == 2 else 'ready'
        worker.detail = ''
        if role == 'gripper' and sample.width_m is None:
            worker.detail = ('Encoder counts available; SDK gripper reference required' if sample.position_unit == 'encoder_counts'
                             else 'SDK position available; no measured width calibration at this position')
        worker.retries = 0

    def _home_step(self, device, request, now):
        arm = self._fresh('arm', now)
        if now >= request.deadline_ns:
            self._home_uncertain = request.sent_ns is not None
            self._finish_home('failed')
        elif request.sent_ns is None:
            if self._arm_safe(now) and not request.cancelled:
                device.home()
                request.sent_ns = time.monotonic_ns()
                self._arm_active = False
        elif arm is not None and arm.received_ns > request.sent_ns:
            if arm.mode == 2:
                request.saw_motion = True
            elif (request.saw_motion and self._arm_safe(now)
                  and max(abs(measured - target)
                          for measured, target in zip(arm.joints, HOME_Q))
                  <= self._limits.home_tolerance_rad):
                self._home_uncertain = False
                self._finish_home('cancelled' if request.cancelled else 'succeeded')

    def _service(self, role, worker, device):
        now = time.monotonic_ns()
        state = self._fresh(role, now)
        if self._allowed and (not self._arm_safe(now) or not self._gripper_safe(now)):
            self._stop_locked()
        if role == 'arm':
            if self._holding:
                if self._arm_safe(now):
                    device.hold()
                self._holding = self._arm_active = False
            if self._home is not None:
                self._home_step(device, self._home, now)
        if self._closing or worker.reset or not self._allowed or worker.pending is None:
            return None
        action, expires_ns, generation, queued_ns = worker.pending
        if (role == 'gripper' and now < expires_ns and generation == worker.generation
                and queued_ns != self._arm_dispatch_queued_ns):
            return None
        worker.pending = None
        if expires_ns <= now:
            worker.metrics.expired += 1
            return None
        if generation != worker.generation:
            worker.metrics.rejected += 1
            return None
        limits = self._limits
        if not limits.check(action):
            raise _MotionError('action exceeds the configured workspace or width limits')
        previous = worker.last_target
        dt = limits.command_period_s
        if previous is not None:
            dt = min(dt, (now - previous[0]) / 1e9)
        if role == 'arm':
            pose = action.pose6
            checks = [(state.pose6, limits.command_period_s)]
            if previous is not None:
                checks.append((previous[1], dt))
            rotation = Rotation.from_rotvec(pose[3:])
            for baseline, duration in checks:
                linear = dist(pose[:3], baseline[:3])
                angular = (rotation * Rotation.from_rotvec(baseline[3:]).inv()).magnitude()
                if (linear > limits.max_linear_m_s * duration
                        or angular > limits.max_angular_rad_s * duration):
                    raise _MotionError('arm action exceeds configured linear or angular speed')
            admitted_ns = time.monotonic_ns()
            if admitted_ns >= expires_ns:
                worker.metrics.expired += 1
                return None
            worker.metrics.queue_ns.append(admitted_ns - queued_ns)
            try:
                device.target(pose)
            finally:
                worker.metrics.send_ns.append(time.monotonic_ns() - admitted_ns)
            worker.metrics.sent += 1
            worker.serviced_ns = time.monotonic_ns()
            worker.last_target = (admitted_ns, pose)
            self._arm_active = True
            self._arm_dispatch_queued_ns = queued_ns
            self._workers['gripper'].wake.set()
            return None
        try:
            width, raw = device.quantize(action.width_m)
        except ValueError as exc:
            raise _MotionError(str(exc)) from exc
        baseline = state.width_m if previous is None else previous[1]
        if (not limits.width_min_m <= width <= limits.width_max_m
                or abs(width - baseline) > limits.max_width_m_s * dt
                or abs(width - state.width_m) > limits.max_width_m_s * limits.command_period_s):
            raise _MotionError('gripper action exceeds configured width or speed after calibration')
        if time.monotonic_ns() >= expires_ns:
            worker.metrics.expired += 1
            return None
        if previous is not None and raw == previous[2]:
            worker.metrics.deduplicated += 1
            worker.serviced_ns = time.monotonic_ns()
            return None
        return width, raw, expires_ns, self._motion_epoch, queued_ns

    def _send_gripper(self, worker, device, command):
        width, raw, expires_ns, epoch, queued_ns = command
        with self._lock:
            now = time.monotonic_ns()
            if now >= expires_ns:
                worker.metrics.expired += 1
                return
            if worker.pending is not None:
                worker.metrics.superseded += 1
                return
            if (not self._allowed or self._motion_epoch != epoch or queued_ns != self._arm_dispatch_queued_ns
                    or worker.reset or not self._arm_safe(now)
                    or not self._gripper_safe(now)):
                worker.metrics.rejected += 1
                return
            worker.last_target = (now, width, raw)
            worker.metrics.queue_ns.append(now - queued_ns)
        # Admission above commits this one RPC. An SDK call already admitted
        # can block, so Stop clears queued work without waiting for this call.
        start = time.monotonic_ns()
        sent = False
        try:
            device.target(raw)
            sent = True
        finally:
            duration = time.monotonic_ns() - start
            with self._lock:
                worker.metrics.send_ns.append(duration)
                worker.metrics.sent += sent
                if sent and epoch == self._motion_epoch:
                    worker.serviced_ns = start + duration

    def _run(self, role):
        worker = self._workers[role]
        try:
            if worker.cpus is not None:
                pin_current_thread(worker.cpus)
        except (OSError, ValueError) as exc:
            with self._lock:
                worker.state, worker.detail = 'fault', f'CPU affinity failed: {exc}'
            return
        while True:
            worker.wake.clear()
            with self._lock:
                if self._closing:
                    worker.state = 'closed'
                    return
                explicit_reset = worker.reset
                worker.reset = False
                if role == 'arm' and explicit_reset:
                    self._home_uncertain = False
                worker.generation += 1
                epoch = worker.generation
                worker.state = 'connecting'
                worker.phase_started_ns = time.monotonic_ns()
            device = None
            try:
                device = worker.factory()
                with self._lock:
                    worker.interrupt_io = getattr(device, 'interrupt', None)
                connected_ns = time.monotonic_ns()
                while True:
                    worker.wake.clear()
                    with self._lock:
                        if self._closing or worker.reset:
                            if role == 'arm' and self._holding:
                                if self._arm_safe(time.monotonic_ns(), during_reset=True):
                                    device.hold()
                                self._holding = self._arm_active = False
                            break
                        reference = self._gripper_reference if role == 'gripper' else None
                        if reference and (reference != (epoch, self._motion_epoch)
                                          or not self._reference_ready(time.monotonic_ns())):
                            raise _GripperReferenceError('gripper reference preconditions changed')
                    if reference:
                        # One admitted SDK call runs outside the hub lock. Stop can interrupt its child.
                        try:
                            issued = time.monotonic_ns()
                            if device.home_gripper() is False:
                                raise RuntimeError('SDK rejected gripper reference')
                            sample = device.read()
                            if (sample is None or sample.position_unit != 'sdk_position'
                                    or sample.received_ns < issued):
                                raise RuntimeError('missing fresh referenced gripper position')
                        except Exception as exc:
                            raise _GripperReferenceError(f'Gripper reference failed: {exc}') from exc
                    else:
                        sample = device.read()
                    with self._lock:
                        if reference:
                            if worker.reset or self._closing or reference != (worker.generation, self._motion_epoch):
                                break
                            worker.history.clear()
                            self._gripper_reference = None
                        if not self._closing:
                            self._publish(role, sample, worker, epoch)
                            now = time.monotonic_ns()
                            last = worker.history[-1].received_ns if worker.history else connected_ns
                            if now - last > worker.max_age_ns:
                                raise TimeoutError('device state did not advance within its deadline')
                        try:
                            command = self._service(role, worker, device)
                        except _MotionError as exc:
                            worker.metrics.rejected += 1
                            self._motion_fault = (role, str(exc))
                            self._stop_locked()
                            command = None
                    if command is not None:
                        self._send_gripper(worker, device, command)
                    worker.wake.wait(worker.period)
            except Exception as exc:
                with self._lock:
                    worker.retries += 1
                    worker.state = 'fault' if isinstance(exc, (_ArmEpochError, _GripperReferenceError)) else 'retrying'
                    worker.detail = f'{type(exc).__name__}: {exc}'
            finally:
                with self._lock:
                    worker.history.clear()
                    worker.interrupt_io = None
                    # Referencing is exclusive. Passive arm reconnects cannot cancel a gripper-only request.
                    if self._gripper_reference is None or (role == 'arm' and worker.state == 'fault'):
                        self._stop_locked()
                    if role == 'arm':
                        self._holding = self._arm_active = False
                        if self._home is not None:
                            self._home_uncertain = self._home.sent_ns is not None
                            self._finish_home('failed')
                if device is not None:
                    try:
                        device.close()
                    except Exception:
                        pass
            with self._lock:
                if role == 'gripper':
                    self._gripper_reference = None
                retry = worker.retries
                fault = worker.state == 'fault'
            while fault:
                with self._lock:
                    if self._closing or worker.reset:
                        break
                worker.wake.wait(.25)
                worker.wake.clear()
            if retry and not fault:
                worker.wake.wait(min(.1 * 2 ** min(retry - 1, 5), 3.2))


class _MockDevice:
    """A reusable, thread-safe factory with injectable connection failures."""

    def __init__(self):
        self.commands = []
        self._failed = threading.Event()

    def __call__(self):
        self._check()
        return self

    def _check(self):
        if self._failed.is_set():
            raise ConnectionError('simulated device failure')

    def fail(self):
        self._failed.set()

    def restore(self):
        self._failed.clear()

    def close(self):
        pass


class MockArm(_MockDevice):
    def __init__(self, pose6=(.4, 0., .35, 0., 0., 0.)):
        super().__init__()
        self._pose = tuple(pose6)
        self._home_until = 0

    def read(self):
        self._check()
        now = time.monotonic_ns()
        mode = 2 if now < self._home_until else 1
        joints = (0.,) * 7 if mode == 2 else HOME_Q
        return ArmState(now, self._pose, joints, 1., 0, mode)

    def target(self, pose):
        self._check()
        self.commands.append(('target', pose))
        self._pose = pose

    def hold(self):
        self._check()
        self.commands.append(('hold',))

    def home(self):
        self._check()
        self.commands.append(('home',))
        self._home_until = time.monotonic_ns() + 40_000_000


class MockGripper(_MockDevice):
    def __init__(self, width_m=.04):
        super().__init__()
        self._width = width_m

    def read(self):
        self._check()
        return GripperState(time.monotonic_ns(), self._width, round(self._width * 10000))

    def quantize(self, width):
        return width, width

    def target(self, width):
        self._check()
        self.commands.append(('target', width))
        self._width = width
