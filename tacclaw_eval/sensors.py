"""TacClaw RGB and tactile workers with bounded, boot-aware alignment."""

import math
import socket
import threading
from collections import deque
from dataclasses import dataclass, replace
from time import monotonic_ns
from types import MappingProxyType

import cv2
import numpy as np

from tacclaw_exposure import SENSOR_PORTS, read_sensor_frame
from .contracts import Frame, SensorBundle, WorkerStatus, pin_current_thread


class _FrameRead:
    """Limit total frame time even if the peer continually sends partial data."""

    def __init__(self, connection, timeout, clock):
        self.connection = connection
        self.clock = clock
        self.deadline_ns = clock() + int(timeout * 1e9)
        self.first_received_ns = None
        self.received_ns = None

    def recv_into(self, buffer):
        remaining_ns = self.deadline_ns - self.clock()
        if remaining_ns <= 0:
            raise TimeoutError("TacClaw frame read deadline expired")
        self.connection.settimeout(remaining_ns / 1e9)
        size = self.connection.recv_into(buffer)
        self.received_ns = self.clock()
        if size and self.first_received_ns is None:
            self.first_received_ns = self.received_ns
        if self.received_ns > self.deadline_ns:
            raise TimeoutError("TacClaw frame read deadline expired")
        return size


def _decode(stream, meta, payload, received_ns):
    if meta["sensor"] != stream:
        raise ValueError(f"Expected {stream}, received {meta['sensor']}")
    if stream == "camera":
        if meta.get("format") != "jpeg" or payload[:2] != b"\xff\xd8":
            raise ValueError("Expected camera JPEG")
        data = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
        if data is None or data.ndim != 3 or data.shape[2] != 3:
            raise ValueError("Invalid camera JPEG")
        data = cv2.cvtColor(data, cv2.COLOR_BGR2RGB)
    else:
        shape = meta.get("shape")
        if (meta.get("format") != "flow_f32le" or not isinstance(shape, list)
                or len(shape) != 3 or shape[2] != 2
                or not all(type(dimension) is int and dimension > 0 for dimension in shape)
                or math.prod(shape) * 4 != len(payload)):
            raise ValueError("Invalid tactile flow")
        data = np.frombuffer(payload, dtype="<f4").reshape(shape)
        if not np.isfinite(data).all():
            raise ValueError("Non-finite tactile flow")
    sequence = meta.get("sequence")
    if sequence is not None and (type(sequence) is not int or sequence < 0):
        raise ValueError("Invalid frame sequence")
    exposed_ns = meta["exposure_ns"]
    encoded_ns = meta.get("encoded_ns")
    if encoded_ns is not None and (type(encoded_ns) is not int or encoded_ns < exposed_ns):
        raise ValueError("Invalid frame encoding timestamp")
    force = meta.get("force")
    if force is not None:
        if (not isinstance(force, list) or len(force) != 6
                or not all(type(value) in (int, float) and math.isfinite(value) for value in force)):
            raise ValueError("Invalid six-axis force")
        force = tuple(force)
    data.setflags(write=False)
    return Frame(stream, data, exposed_ns, received_ns, meta["boot_id"], sequence, encoded_ns, force)


@dataclass(frozen=True, slots=True)
class _Sample:
    frame: Frame
    assembly_ns: int
    elapsed_offset_ns: int = 0

    @property
    def known_delay_ns(self):
        encoded_ns = self.frame.encoded_ns
        delay_ns = 0 if encoded_ns is None else encoded_ns - self.frame.exposure_ns
        return delay_ns + self.assembly_ns

    def excess_delay_ns(self, offset_floor_ns):
        return max(0, self.elapsed_offset_ns - offset_floor_ns)

    def age_ns(self, now_ns, offset_floor_ns):
        return (now_ns - self.frame.received_ns + self.known_delay_ns
                + self.excess_delay_ns(offset_floor_ns))


def _quantiles(samples):
    if not samples:
        return {"p50_ns": None, "p95_ns": None}
    ordered = sorted(samples)
    return {f"p{percentile}_ns": ordered[math.ceil(len(ordered) * percentile / 100) - 1]
            for percentile in (50, 95)}


class _SensorBuffer:
    def __init__(self, *, max_age_ns, max_skew_ns, history_size, timing_allowance_ns, clock):
        if max_age_ns <= 0 or max_skew_ns < 0 or history_size < 1 or timing_allowance_ns < 0:
            raise ValueError("Invalid sensor freshness, skew, history, or timing allowance")
        self.max_age_ns = max_age_ns
        self.max_skew_ns = max_skew_ns
        self.timing_allowance_ns = timing_allowance_ns
        self._clock = clock
        self._lock = threading.Lock()
        self._history = {stream: deque(maxlen=history_size) for stream in SENSOR_PORTS}
        self._clock_anchors = {}
        self._offset_floors = {}
        self._latest = {}
        self._status = {stream: WorkerStatus("stopped") for stream in SENSOR_PORTS}
        self._counts = {stream: dict(received=0, lost=0, overwritten=0, discarded=0)
                        for stream in SENSOR_PORTS}
        self._read_times = {stream: deque(maxlen=256) for stream in SENSOR_PORTS}
        self._decode_times = {stream: deque(maxlen=256) for stream in SENSOR_PORTS}
        self._affinity_details = {}
        self._epoch = 0
        self._barrier_ns = 0
        self._boot_id = None
        self._boot_confirmed = False
        self._retired_boot_ids = set()

    def _invalidate(self, barrier_ns):
        self._epoch += 1
        self._barrier_ns = max(self._barrier_ns, barrier_ns)
        for stream, history in self._history.items():
            self._counts[stream]["discarded"] += len(history)
            history.clear()
        self._clock_anchors.clear()
        self._offset_floors.clear()

    def _publish(self, frame, read_ns=0, decode_ns=0, assembly_ns=0):
        with self._lock:
            return self._publish_locked(frame, read_ns, decode_ns, assembly_ns)

    def _publish_locked(self, frame, read_ns=0, decode_ns=0, assembly_ns=0):
        stream = frame.stream
        counts = self._counts[stream]
        prior_sample = self._latest.get(stream)
        prior = prior_sample.frame if prior_sample is not None else None
        status = self._status[stream]
        if frame.received_ns < self._barrier_ns or frame.boot_id in self._retired_boot_ids:
            counts["discarded"] += 1
            return False
        if self._boot_id != frame.boot_id:
            if self._boot_id is not None:
                # One stream may still carry a frame from an intermediate boot
                # that the other streams never observed. Retire only a cohort
                # that all lanes have actually published.
                if self._boot_confirmed:
                    self._retired_boot_ids.add(self._boot_id)
                self._invalidate(frame.received_ns)
                self._latest.clear()
                for lane in SENSOR_PORTS:
                    current = self._status[lane]
                    if current.state == "ready":
                        self._status[lane] = replace(current, state="connecting",
                                                     detail="Board boot changed",
                                                     generation=current.generation + 1)
                prior = None
                status = self._status[stream]
            self._boot_id = frame.boot_id
            self._boot_confirmed = False
        if prior is not None and frame.exposure_ns <= prior.exposure_ns:
            counts["discarded"] += 1
            return False
        if status.state == "connecting" and status.retries and status.detail == "Reconnecting":
            self._invalidate(frame.received_ns)
        if prior is not None and prior.sequence is not None and frame.sequence is not None:
            counts["lost"] += max(0, frame.sequence - prior.sequence - 1)
        history = self._history[stream]
        counts["received"] += 1
        counts["overwritten"] += int(len(history) == history.maxlen)
        sample = _Sample(frame, assembly_ns)
        # Only compare elapsed intervals within each clock domain. An increase
        # beyond the lowest seen offset reveals queueing even if all lanes lag.
        exposure_anchor, receipt_anchor = self._clock_anchors.setdefault(
            stream, (frame.exposure_ns, frame.received_ns)
        )
        offset_ns = ((frame.received_ns - receipt_anchor) - (frame.exposure_ns - exposure_anchor)
                     - sample.known_delay_ns)
        self._offset_floors[stream] = min(offset_ns, self._offset_floors.get(stream, offset_ns))
        sample = replace(sample, elapsed_offset_ns=offset_ns)
        history.append(sample)
        self._latest[stream] = sample
        self._boot_confirmed |= len(self._latest) == len(SENSOR_PORTS)
        self._read_times[stream].append(read_ns)
        self._decode_times[stream].append(decode_ns)
        self._status[stream] = replace(status, state="ready",
                                       detail=self._affinity_details.get(stream, ""),
                                       sample_ns=frame.received_ns)
        return True

    def _failed(self, stream, reason):
        with self._lock:
            self._failed_locked(stream, reason)

    def _failed_locked(self, stream, reason):
        self._invalidate(self._clock())
        self._latest.pop(stream, None)
        status = self._status[stream]
        self._status[stream] = replace(status, state="backoff", detail=reason,
                                       generation=status.generation + 1, retries=status.retries + 1)

    def _stopped(self):
        with self._lock:
            self._invalidate(self._clock())
            self._latest.clear()
            for stream, status in self._status.items():
                self._status[stream] = replace(status, state="stopped", detail="")

    def snapshot(self, now_ns):
        with self._lock:
            epoch = self._epoch
            histories = {stream: tuple(history) for stream, history in self._history.items()}
            offset_floors = dict(self._offset_floors)
        samples = self._align(histories, offset_floors, now_ns)
        if samples is None:
            return None
        frames = {stream: sample.frame for stream, sample in samples.items()}
        camera = frames["camera"]
        exposures = [frame.exposure_ns for frame in frames.values()]
        skew = max(exposures) - min(exposures)
        # Use host receipt as an estimate. Relative delivery jitter compares elapsed
        # quantities on each clock. Allowance covers configured unobserved latency.
        error = max(
            sample.known_delay_ns + max(
                sample.excess_delay_ns(offset_floors[stream]),
                abs((sample.frame.received_ns - camera.received_ns)
                    - (sample.frame.exposure_ns - camera.exposure_ns)),
            )
            for stream, sample in samples.items()
        ) + self.timing_allowance_ns
        with self._lock:
            if self._epoch != epoch:
                return None
        return SensorBundle(MappingProxyType(frames), camera.received_ns, skew, epoch, error)

    def _align(self, histories, offset_floors, now_ns):
        camera_frames, left_frames, right_frames = (
            tuple(sample for sample in histories[stream]
                  if sample.frame.received_ns <= now_ns
                  and sample.age_ns(now_ns, offset_floors[stream]) <= self.max_age_ns)
            for stream in SENSOR_PORTS
        )
        for camera in reversed(camera_frames):
            left = self._near_camera(left_frames, camera.frame)
            right = self._near_camera(right_frames, camera.frame)
            best = None
            best_score = None
            for left_distance, left_sample in left:
                left_frame = left_sample.frame
                for right_distance, right_sample in right:
                    right_frame = right_sample.frame
                    if abs(left_frame.exposure_ns - right_frame.exposure_ns) > self.max_skew_ns:
                        continue
                    score = (left_distance + right_distance, max(left_distance, right_distance),
                             -left_frame.exposure_ns, -right_frame.exposure_ns)
                    if best_score is None or score < best_score:
                        best = {"camera": camera, "left": left_sample, "right": right_sample}
                        best_score = score
            if best is not None:
                return best
        return None

    def _near_camera(self, samples, camera):
        return [(abs(sample.frame.exposure_ns - camera.exposure_ns), sample) for sample in samples
                if sample.frame.boot_id == camera.boot_id
                and abs(sample.frame.exposure_ns - camera.exposure_ns) <= self.max_skew_ns]

    def frame_history(self):
        """Atomic copy of the buffered source frames for timestamp-based observations."""
        with self._lock:
            return self._epoch, {stream: tuple(sample.frame for sample in history)
                                 for stream, history in self._history.items()}

    def latest(self):
        with self._lock:
            return {stream: sample.frame for stream, sample in self._latest.items()}

    def status(self):
        now_ns = self._clock()
        with self._lock:
            states = dict(self._status)
            for stream, sample in self._latest.items():
                offset_floor = self._offset_floors.get(stream, sample.elapsed_offset_ns)
                if states[stream].state == "ready" and sample.age_ns(now_ns, offset_floor) > self.max_age_ns:
                    states[stream] = replace(states[stream], state="stale", detail="Frame age limit exceeded")
            return states

    def metrics(self):
        now_ns = self._clock()
        with self._lock:
            stats = {stream: {**self._counts[stream], "epoch": self._epoch,
                              "retries": state.retries,
                              "read": tuple(self._read_times[stream]),
                              "decode": tuple(self._decode_times[stream])}
                     for stream, state in self._status.items()}
            for stream, lane in stats.items():
                sample = self._latest.get(stream)
                if sample is not None:
                    offset_floor = self._offset_floors.get(stream, sample.elapsed_offset_ns)
                    lane["age_ns"] = sample.age_ns(now_ns, offset_floor)
                else:
                    lane["age_ns"] = None
                lane["affinity"] = self._affinity_details.get(stream, "")
        for lane in stats.values():
            lane["read"] = _quantiles(lane["read"])
            lane["decode"] = _quantiles(lane["decode"])
        bundle = self.snapshot(now_ns)
        for lane in stats.values():
            lane["bundle_skew_ns"] = bundle.skew_ns if bundle is not None else None
        return stats


class SensorHub(_SensorBuffer):
    """Read each TacClaw stream using a dedicated, independently reconnecting worker."""

    def __init__(self, host="192.168.127.10", *, max_age_ns=250_000_000, max_skew_ns=40_000_000,
                 history_size=24, timing_allowance_ns=10_000_000, connect_timeout=0.5,
                 read_timeout=0.4, startup_read_timeout=4.0, backoff_initial=0.1, backoff_max=2.0, affinity=None,
                 connection_factory=socket.create_connection, clock=monotonic_ns):
        super().__init__(max_age_ns=max_age_ns, max_skew_ns=max_skew_ns, history_size=history_size,
                         timing_allowance_ns=timing_allowance_ns, clock=clock)
        if not all(math.isfinite(value) and value > 0 for value in
                   (connect_timeout, read_timeout, startup_read_timeout, backoff_initial, backoff_max)) or backoff_max < backoff_initial:
            raise ValueError("Invalid sensor timeouts or backoff")
        self._host = host
        self._connect_timeout = connect_timeout
        self._read_timeout = read_timeout
        self._startup_read_timeout = startup_read_timeout
        self._backoff_initial = backoff_initial
        self._backoff_max = backoff_max
        self._affinity = dict(affinity or {})
        self._connection_factory = connection_factory
        self._stop = threading.Event()
        self._lifecycle = threading.Lock()
        self._threads = []

    def start(self):
        with self._lifecycle:
            self._threads = [thread for thread in self._threads if thread.is_alive()]
            if self._threads:
                return
            self._stop.clear()
            self._threads = [
                threading.Thread(target=self._run, args=(stream, port), name=f"sensor-{stream}", daemon=True)
                for stream, port in SENSOR_PORTS.items()
            ]
            for thread in self._threads:
                thread.start()

    def close(self):
        with self._lifecycle:
            self._stop.set()
            for thread in self._threads:
                thread.join(timeout=max(self._connect_timeout, self._read_timeout, self._startup_read_timeout) + 0.1)
            self._threads = [thread for thread in self._threads if thread.is_alive()]
            self._stopped()

    def _run(self, stream, port):
        cpus = self._affinity.get(stream)
        if cpus is not None:
            try:
                detail = pin_current_thread(cpus)
            except (AttributeError, OSError, ValueError) as error:
                detail = f"CPU affinity unavailable: {error}"
            if detail:
                with self._lock:
                    self._affinity_details[stream] = str(detail)
        backoff = self._backoff_initial
        while not self._stop.is_set():
            with self._lock:
                status = self._status[stream]
                detail = "Reconnecting" if status.state == "backoff" else self._affinity_details.get(stream, "")
                self._status[stream] = replace(status, state="connecting", detail=detail)
            try:
                with self._connection_factory((self._host, port), timeout=self._connect_timeout) as connection:
                    first_frame = True
                    while not self._stop.is_set():
                        started_ns = self._clock()
                        reader = _FrameRead(connection, self._startup_read_timeout if first_frame else self._read_timeout,
                                            self._clock)
                        meta, payload = read_sensor_frame(reader)
                        frame = _decode(stream, meta, payload, reader.received_ns)
                        first_frame = False
                        if not self._stop.is_set() and self._publish(
                            frame, reader.received_ns - started_ns, self._clock() - reader.received_ns,
                            reader.received_ns - reader.first_received_ns,
                        ):
                            backoff = self._backoff_initial
            except (OSError, ValueError, OverflowError, cv2.error) as error:
                if self._stop.is_set():
                    return
                self._failed(stream, f"{type(error).__name__}: {error}")
            self._stop.wait(backoff)
            backoff = min(self._backoff_max, backoff * 2)


class MockSensors(_SensorBuffer):
    """Generate aligned camera and tactile samples with independently faultable lanes."""

    def __init__(self, *, max_age_ns=250_000_000, max_skew_ns=40_000_000, history_size=24,
                 interval_s=1 / 30, clock=monotonic_ns):
        super().__init__(max_age_ns=max_age_ns, max_skew_ns=max_skew_ns, history_size=history_size,
                         timing_allowance_ns=0, clock=clock)
        if not math.isfinite(interval_s) or interval_s <= 0:
            raise ValueError("Mock sensor interval must be positive and finite")
        self._interval_s = interval_s
        self._stop = threading.Event()
        self._lifecycle = threading.Lock()
        self._thread = None
        self._down = set()
        self._mock_boot = 1
        self._sequence = 0
        rgb = np.zeros((240, 320, 3), dtype=np.uint8)
        rgb[..., 0] = np.linspace(10, 115, 320, dtype=np.uint8)
        rgb[..., 1] = np.linspace(25, 155, 240, dtype=np.uint8)[:, None]
        rgb[..., 2] = 64
        y, x = np.ogrid[-1:1:288j, -1:1:384j]
        scale = np.exp(-4 * (x**2 + y**2))
        flow = np.stack((x * scale, y * scale), axis=-1).astype("<f4")
        right = np.negative(flow)
        self._data = {"camera": rgb, "left": flow, "right": right}
        for data in self._data.values():
            data.setflags(write=False)

    def start(self):
        with self._lifecycle:
            if self._thread is not None:
                return
            self._stop.clear()
            self._tick()
            self._thread = threading.Thread(target=self._run, name="mock-sensors", daemon=True)
            self._thread.start()

    def close(self):
        with self._lifecycle:
            self._stop.set()
            if self._thread is not None:
                self._thread.join()
                self._thread = None
            self._stopped()

    def fail(self, stream):
        with self._lock:
            if stream not in SENSOR_PORTS:
                raise ValueError(f"Unknown sensor stream {stream!r}")
            if stream not in self._down:
                self._down.add(stream)
                self._failed_locked(stream, "Injected sensor failure")

    def restore(self, stream):
        with self._lock:
            if stream not in SENSOR_PORTS:
                raise ValueError(f"Unknown sensor stream {stream!r}")
            if stream in self._down:
                self._down.remove(stream)
                self._invalidate(self._clock())
                self._status[stream] = replace(self._status[stream], state="connecting", detail="Restoring mock lane")

    def reboot(self):
        with self._lock:
            self._mock_boot += 1
            self._sequence = 0
            self._invalidate(self._clock())
            self._latest.clear()

    def _run(self):
        while not self._stop.wait(self._interval_s):
            self._tick()

    def _tick(self):
        with self._lock:
            now_ns = self._clock()
            self._sequence += 1
            for stream, data in self._data.items():
                if stream not in self._down:
                    force = (0.0,) * 6 if stream != "camera" else None
                    frame = Frame(stream, data, now_ns, now_ns, f"mock-{self._mock_boot}",
                                  self._sequence, now_ns, force)
                    self._publish_locked(frame)
