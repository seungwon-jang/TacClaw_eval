"""Read-only common-clock 30 Hz observations; never starts robot motion."""
from collections import deque
from dataclasses import asdict, dataclass
import argparse
import json
from pathlib import Path
import sys
import threading
import time

from .clock_sync import ClockSync, connect_clock, exchange
from .sensors import SensorHub
from .contracts import NS


@dataclass(frozen=True)
class TimedSample:
    value: object
    source_timestamp: int
    source_clock: str
    common_ns: int
    uncertainty_ns: int
    received_ns: int


@dataclass(frozen=True)
class MotorFeedback:
    raw_counts: int
    board_wall_ms: int
    received_ns: int
    boot_id: str
    width_m: float | None = None


@dataclass(frozen=True)
class GridObservation:
    target_ns: int
    samples: dict
    missing: tuple
    policy_ready: bool


def tick_ns(origin, index):
    return origin + (index * NS + 15) // 30


def select_causal(samples, target_ns, now_ns, max_age_ns, max_clock_error_ns=5_000_000):
    """Only samples already delivered, and not later than the reference even at the bound."""
    eligible = [s for s in samples if s.received_ns <= now_ns
                and 0 <= s.uncertainty_ns <= max_clock_error_ns
                and s.common_ns + s.uncertainty_ns <= target_ns
                and target_ns - s.common_ns + s.uncertainty_ns <= max_age_ns]
    return max(eligible, key=lambda s: s.common_ns, default=None)


def assemble(target, now, clocks, histories, motor, arm=(), max_age_ns=50_000_000):
    lanes = {}
    for role in ('camera', 'left', 'right'):
        mapped = []
        for frame in histories.get(role, ()):
            stamp = clocks.board_to_pc(frame.exposure_ns, frame.boot_id, now)
            if stamp is not None:
                mapped.append(TimedSample(frame, frame.exposure_ns, 'board_monotonic_ns',
                                          *stamp, frame.received_ns))
        lanes[role] = select_causal(mapped, target, now, max_age_ns)
    mapped_motor = []
    for feedback in motor:
        stamp = clocks.wall_to_pc(feedback.board_wall_ms * 1_000_000, feedback.boot_id, now)
        if stamp is not None:
            # Observed CAN-server timestamp error allowance, not motor encoder measurement accuracy.
            mapped_motor.append(TimedSample(feedback, feedback.board_wall_ms, 'board_wall_ms_can_rx_proxy',
                                            stamp[0], stamp[1]+2_000_000, feedback.received_ns))
    lanes['motor'] = select_causal(mapped_motor, target, now, max_age_ns)
    # Arm samples must already have a validated measurement -> PC clock conversion.
    lanes['fr3'] = select_causal(arm, target, now, max_age_ns)
    missing = tuple(role for role, sample in lanes.items() if sample is None)
    # This is a read-only path; a CAN receipt proxy has not been validated as encoder measurement time.
    return GridObservation(target, lanes, missing, False)


class MotorReader:
    """Use vendor's position/status request loop, without grip_init or motion."""
    def __init__(self, boot_id, address='192.168.127.10:55551'):
        from gripper import Gripper
        self._grip = Gripper(server_address=address)
        if not self._grip.init_status:
            self._grip.client.channel.close()
            raise RuntimeError('CAN initialization failed')
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._samples = deque(maxlen=256)
        self._error = None
        self._boot_id = boot_id
        self._sender = self._receiver = None
        original_send = self._grip.client.send_can

        def send(can_id, data, *args, **kwargs):
            if self._stop.is_set():
                raise InterruptedError('Stopped')
            if can_id != self._grip._can_id or bytes(data) not in (b'\x92'+b'\0'*7, b'\x9a'+b'\0'*7):
                raise RuntimeError('Only motor feedback reads are allowed')
            if not original_send(can_id, data, *args, **kwargs):
                raise OSError('Motor feedback request failed')
            return True
        self._grip.client.send_can = send

    def _receive(self, msg):
        received = time.monotonic_ns()
        data = bytes(msg['data'])
        if msg['can_id'] != self._grip._can_id or len(data) != 8 or data[0] != 0x92:
            return
        stamp = int(msg['timestamp'])
        if stamp <= 0:
            return
        with self._lock:
            if self._samples and stamp <= self._samples[-1].board_wall_ms:
                if stamp < self._samples[-1].board_wall_ms:
                    self._error = RuntimeError('Motor wall clock regressed')
                    self._stop.set()
                return
            self._samples.append(MotorFeedback(self._grip._seven_uint8_to_int64(data[1:]), stamp,
                                               received, self._boot_id))

    def start(self):
        def poll():
            try:
                self._grip._send_request()
            except InterruptedError as error:
                if not self._stop.is_set(): self._error = error
            except Exception as error:
                self._error = error
        self._receiver = self._grip.client.recv_can_async(self._receive, 1000, self._grip._can_id)
        self._sender = threading.Thread(target=poll, daemon=True)
        self._sender.start()

    def history(self):
        if self._error is not None:
            raise RuntimeError('Motor feedback worker failed') from self._error
        with self._lock:
            return tuple(self._samples)

    def close(self):
        self._stop.set()
        if self._sender is not None:
            self._sender.join(.3)  # let the final read RPC finish before closing its channel
        self._grip.client.channel.close()
        for thread in (self._sender, self._receiver):
            if thread is not None: thread.join(1)
        assert not self._grip._init_flag
        self._grip.close()


def metadata(observation, now):
    result = dict(target_ns=observation.target_ns, emitted_ns=now,
                  missing=observation.missing, policy_ready=observation.policy_ready, samples={})
    for role, sample in observation.samples.items():
        if sample is None:
            continue
        row = dict(source_timestamp=sample.source_timestamp, source_clock=sample.source_clock,
                   common_ns=sample.common_ns, uncertainty_ns=sample.uncertainty_ns,
                   received_ns=sample.received_ns, delta_ns=observation.target_ns-sample.common_ns)
        if role == 'motor':
            row.update(raw_counts=sample.value.raw_counts, width_m=sample.value.width_m,
                       boot_id=sample.value.boot_id)
        elif role == 'fr3':
            row.update(pose6=sample.value.pose6, joints=sample.value.joints)
        else:
            row.update(sequence=sample.value.sequence, boot_id=sample.value.boot_id,
                       encoded_ns=sample.value.encoded_ns, shape=sample.value.data.shape)
        result['samples'][role] = row
    return result


def run(seconds, lag_ms, output, sdk_path):
    import cv2
    cv2.setNumThreads(1)
    sys.path.insert(0, str(Path(sdk_path).resolve(strict=True)))
    clocks = ClockSync()
    hub = SensorHub(max_age_ns=180_000_000, max_skew_ns=40_000_000)
    motor = None
    with connect_clock() as connection:
        try:
            for _ in range(8): clocks.add(exchange(connection))
            boot = clocks.samples[-1].boot_id
            motor = MotorReader(boot); motor.start(); hub.start()
            deadline = time.monotonic()+8
            while time.monotonic()<deadline:
                clocks.add(exchange(connection))
                if clocks.samples[-1].boot_id != boot: raise RuntimeError('Board rebooted')
                if all(x.state=='ready' for x in hub.status().values()) and motor.history(): break
                time.sleep(.05)
            else: raise RuntimeError('Sensor or motor did not become ready')
            origin = time.monotonic_ns(); lag = round(lag_ms*1e6)
            last_probe = 0; count = ready = 0; epochs = clocks.wall_epoch_ns
            with Path(output).open('x') as log:
                for i in range(round(seconds*30)):
                    target = tick_ns(origin,i); due = target+lag
                    while time.monotonic_ns()<due:
                        now = time.monotonic_ns()
                        if now-last_probe>=100_000_000:
                            try:
                                clocks.add(exchange(connection))
                            except ValueError:
                                pass  # rejected exchange; a stale estimate will produce missing lanes
                            last_probe=time.monotonic_ns()
                            if clocks.samples[-1].boot_id!=boot or clocks.wall_epoch_ns!=epochs:
                                raise RuntimeError('Board clock epoch changed; restart observation')
                        time.sleep(max(0,min(.005,(due-time.monotonic_ns())/NS)))
                    now=time.monotonic_ns(); _, histories=hub.frame_history()
                    row=assemble(target,now,clocks,histories,motor.history())
                    record=metadata(row,now)
                    anchor=clocks.estimate(now)
                    record['clock_anchor']=asdict(anchor) if anchor is not None else None
                    log.write(json.dumps(record)+'\n');count+=1
                    ready += all(k in row.samples and row.samples[k] is not None for k in ('camera','left','right','motor'))
            print(json.dumps(dict(ticks=count,sensor_motor_complete=ready,fr3_verified=False,
                                  policy_ready=False,output=str(output))),flush=True)
        finally:
            try:
                if motor is not None: motor.close()
            finally:
                hub.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds',type=float,default=5)
    p.add_argument('--lag-ms',type=float,default=100)
    p.add_argument('--output',required=True)
    p.add_argument('--sdk-path',required=True, help='directory containing vendor gripper package')
    a=p.parse_args()
    if not 0<a.seconds<=60 or not 0<=a.lag_ms<=180: p.error('invalid duration or lag')
    run(a.seconds,a.lag_ms,a.output,a.sdk_path)


if __name__=='__main__': main()
