"""Bounded board-monotonic to PC-monotonic conversion, with wall-clock anchors."""
from collections import deque
from dataclasses import dataclass
import socket
import struct
import time
import uuid

from tacclaw_exposure import read_exact

REPLY = struct.Struct('!16sQQQQQ')
DRIFT_PPM = 200  # assumption, not a certified oscillator bound
MAX_AGE_NS = 1_000_000_000


@dataclass(frozen=True)
class ClockSample:
    boot_id: str
    pc_received_ns: int
    board_ns: int
    offset_ns: int
    uncertainty_ns: int
    wall_offset_ns: int
    wall_uncertainty_ns: int

    @classmethod
    def from_exchange(cls, sent, received, reply):
        boot, t1, t2, wall, before, after = REPLY.unpack(reply)
        if not 0 < t1 <= before <= after <= t2 or not wall:
            raise ValueError('Invalid board clock sample')
        lo, hi = sent - t1, received - t2
        if lo > hi or hi - lo > 20_000_000:
            raise ValueError('Clock round trip too large or inconsistent')
        return cls(str(uuid.UUID(bytes=boot)), received, (t1+t2)//2,
                   (lo+hi)//2, (hi-lo+1)//2, wall-(before+after)//2, (after-before+1)//2)


class ClockSync:
    """Use a recent low-round-trip sample; reject expired or reset clock domains."""
    def __init__(self):
        self.samples = deque(maxlen=16)
        self.wall_epoch_ns = 0

    def add(self, sample):
        if self.samples:
            previous = self.samples[-1]
            if sample.boot_id != previous.boot_id or sample.board_ns <= previous.board_ns:
                self.samples.clear()
                self.wall_epoch_ns = sample.board_ns
            elif abs(sample.wall_offset_ns - previous.wall_offset_ns) > 2_000_000:
                self.samples.clear()
                self.wall_epoch_ns = sample.board_ns
        self.samples.append(sample)

    def estimate(self, now_ns):
        eligible = [s for s in self.samples if 0 <= now_ns-s.pc_received_ns <= MAX_AGE_NS]
        if not eligible:
            return None
        return min(eligible, key=lambda s: s.uncertainty_ns +
                   (now_ns-s.pc_received_ns)*DRIFT_PPM//1_000_000)

    def board_to_pc(self, stamp, boot_id, now_ns):
        sample = self.estimate(now_ns)
        if sample is None or sample.boot_id != boot_id or abs(stamp-sample.board_ns) > 2*MAX_AGE_NS:
            return None
        drift = abs(stamp-sample.board_ns)*DRIFT_PPM//1_000_000
        return stamp+sample.offset_ns, sample.uncertainty_ns+drift

    def wall_to_pc(self, stamp_ns, boot_id, now_ns):
        sample = self.estimate(now_ns)
        if sample is None or sample.boot_id != boot_id:
            return None
        board_ns = stamp_ns-sample.wall_offset_ns
        if board_ns < self.wall_epoch_ns:
            return None
        result = self.board_to_pc(board_ns, boot_id, now_ns)
        if result is None:
            return None
        return result[0], result[1]+sample.wall_uncertainty_ns


def exchange(connection):
    sent = time.monotonic_ns()
    connection.sendall(b'T')
    payload = read_exact(connection, REPLY.size)
    received = time.monotonic_ns()
    return ClockSample.from_exchange(sent, received, payload)


def connect_clock(host='192.168.127.10', port=50103):
    connection = socket.create_connection((host, port), timeout=1)
    connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    connection.settimeout(.2)
    return connection
