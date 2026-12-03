"""Adapter for the bundled gripper.Gripper gRPC client, confined to one SDK child."""

import importlib
from numbers import Integral
from pathlib import Path
import sys
import threading
import time

from .contracts import GripperState

HOME_ARRIVAL_TIMEOUT_S = 3.0


def _sdk_class(directory):
    root = Path(directory).resolve(strict=True)
    package = root / 'gripper' / '__init__.py'
    if not package.is_file():
        raise ValueError(f'no bundled gripper package in {root}')
    sys.path.insert(0, str(root))
    try:
        module = importlib.import_module('gripper')
    finally:
        sys.path.remove(str(root))
    if Path(module.__file__).resolve() != package.resolve():
        raise RuntimeError('another gripper SDK is already imported in this process')
    return module.Gripper


class PackedGripper:
    """Read encoder counts immediately; keep SDK homing references only in this instance."""

    def __init__(self, server_address, calibration=None, *, sdk_path, allow_home=False):
        self._grip = _sdk_class(sdk_path)(server_address=server_address)
        self._calibration = calibration
        self._allow_home = allow_home is True
        self._stop = threading.Event()
        self._condition = threading.Condition()
        self._error = None
        self._homed = False
        self._writer = None
        self._writes = ()
        self._home_moves = None
        self._position_ns = self._status_ns = 0
        self._board_ms = {}
        self._receiver = self._poller = None
        client = self._grip.client
        try:
            if not self._grip.init_status:
                raise OSError('CAN initialization failed')
            self._send_can = client.send_can
            client.send_can = self._send
            self._receiver = client.recv_can_async(self._receive, 1000, self._grip._can_id)
            self._poller = threading.Thread(target=self._poll, daemon=True)
            self._poller.start()
        except Exception:
            self.close()
            raise

    def _failed(self, message):
        with self._condition:
            if self._error is None:
                self._error = str(message)
            self._stop.set()
            self._condition.notify_all()

    def _active(self):
        if self._stop.is_set():
            raise RuntimeError(self._error or 'gripper session closed')

    def _fresh(self):
        self._active()
        now = time.monotonic_ns()
        if now - self._position_ns > 180_000_000 or now - self._status_ns > 450_000_000:
            self._failed('fresh encoder position and motor status required')
            self._active()

    def _send(self, can_id, data, *args, **kwargs):
        self._active()
        payload = bytes(data)
        read = payload in (b'\x92' + bytes(7), b'\x9a' + bytes(7))
        try:
            if can_id != self._grip._can_id or len(payload) != 8 or args or kwargs:
                raise ValueError('unexpected CAN message from bundled gripper')
            if not read:
                if self._writer is not threading.current_thread() or payload[0] not in self._writes:
                    raise RuntimeError('unauthorized gripper write')
                with self._condition:
                    self._fresh()
                    if self._home_moves is not None:
                        self._check_homing_stroke(payload[0])
            if not self._send_can(can_id, data):
                raise OSError('gripper CAN send failed')
        except Exception as error:
            self._failed(error)
            raise
        return True

    def _check_homing_stroke(self, opcode):
        grip = self._grip
        if grip._init_flag:
            # The SDK elects 25k nominal counts even for a stationary motor. Check
            # actual feedback since the opening command before final torque/position.
            if len(self._home_moves) != 2:
                raise RuntimeError('unexpected SDK homing sequence')
            clamped, opening_ns = self._home_moves[1]
            nominal = grip._max_itinerary
            # The largest supported SDK band starts at 150k and elects 180k.
            if (nominal < 25_000 or self._position_ns <= opening_ns
                    or 6 * (clamped - grip._cur_pos) < 5 * nominal):
                raise RuntimeError('insufficient measured opening travel; gripper reference rejected')
        if opcode == 0xA4:
            self._home_moves.append((grip._cur_pos, self._position_ns))

    def _receive(self, msg):
        try:
            data = bytes(msg['data'])
            if msg['can_id'] != self._grip._can_id or len(data) != 8 or data[0] not in (0x92, 0x9A):
                return
            with self._condition:
                if self._stop.is_set():
                    return
                op = data[0]
                stamp = int(msg['timestamp'])
                previous = self._board_ms.get(op, 0)
                if stamp <= 0 or stamp < previous:
                    raise RuntimeError('invalid or regressing motor timestamp')
                if stamp == previous:
                    return
                self._board_ms[op] = stamp
                self._grip._on_message_received(msg)
                if op == 0x92:
                    self._position_ns = time.monotonic_ns()
                else:
                    if self._grip._error_status:
                        raise RuntimeError(f'motor reported error {self._grip._error_status}')
                    self._status_ns = time.monotonic_ns()
                self._condition.notify_all()
        except Exception as error:
            self._failed(error)

    def _poll(self):
        try:
            tick = 0
            while not self._stop.is_set():
                self._grip._send_read_pos_cmd()
                if tick % 10 == 0:
                    self._grip._send_read_status_cmd()
                tick += 1
                self._stop.wait(.01)
        except Exception as error:
            self._failed(error)

    def _feedback(self, after=0, *, finishing_home=False):
        deadline = time.monotonic() + HOME_ARRIVAL_TIMEOUT_S
        arrived_frames = 0
        with self._condition:
            while True:
                if not self._condition.wait_for(
                    lambda: self._stop.is_set() or (self._position_ns > after and self._status_ns > 0), .35
                ):
                    self._failed('timed out waiting for motor feedback')
                self._fresh()
                if not self._homed and not finishing_home:
                    return GripperState(self._position_ns, None, self._grip._cur_pos, 'encoder_counts')
                value = self._grip.read_pos()
                valid = isinstance(value, Integral) and not isinstance(value, bool) and 0 <= value <= 1000
                if finishing_home:
                    # grip_init returns on dispatch of its final target at 100 SDK units.
                    if time.monotonic() >= deadline:
                        raise TimeoutError('gripper failed to reach final home target 100 ±5 SDK units')
                    arrived_frames = arrived_frames + 1 if valid and abs(value - 100) <= 5 else 0
                    if arrived_frames < 2:
                        after = self._position_ns
                        continue
                if not valid:
                    raise ValueError('invalid referenced SDK position')
                width = None
                if (self._calibration is not None and
                        self._calibration.pairs[0][0] <= value <= self._calibration.pairs[-1][0]):
                    width = self._calibration.to_width(value)
                return GripperState(self._position_ns, width, int(value), 'sdk_position')

    def read(self):
        return self._feedback()

    def home_gripper(self):
        if not self._allow_home or self._homed:
            raise RuntimeError('homing requires a new explicitly enabled live session')
        self._feedback()
        grip = self._grip
        # grip_init starts its own unbounded poll/receiver. Reuse our running pair.
        recv, poll = grip.client.recv_can_async, grip._send_request
        grip.client.recv_can_async = lambda *args: self._receiver
        grip._send_request = lambda: None
        try:
            self._home_moves = []
            self._writer, self._writes = threading.current_thread(), (0xA4, 0xC1)
            if not grip.grip_init() or not grip._init_flag or len(self._home_moves) != 3:
                raise RuntimeError('bundled gripper homing failed')
            self._feedback(after=time.monotonic_ns(), finishing_home=True)
            self._homed = True
        except Exception as error:
            self._failed(error)
            raise
        finally:
            self._home_moves = None
            self._writer, self._writes = None, ()
            grip.client.recv_can_async, grip._send_request = recv, poll

    def target(self, raw):
        if not self._homed or self._calibration is None:
            raise RuntimeError('gripper target requires homing and measured width calibration')
        if isinstance(raw, bool) or not isinstance(raw, Integral) or not 0 <= raw <= 1000:
            raise ValueError('expected a referenced gripper target in 0..1000')
        self._calibration.to_width(raw)
        self._feedback()
        try:
            self._writer, self._writes = threading.current_thread(), (0xA4,)
            if not self._grip.move_to_pos(int(raw)):
                raise RuntimeError('bundled gripper rejected its target')
        except Exception as error:
            self._failed(error)
            raise
        finally:
            self._writer, self._writes = None, ()

    def close(self):
        with self._condition:
            self._stop.set()
            self._condition.notify_all()
        grip = self._grip
        # SDK close/__del__ would write torque after homing. Close transport without that write.
        grip._init_flag = False
        if grip.client.channel is not None:
            grip.client.channel.close()
        grip.close()
        for thread in (self._poller, self._receiver):
            if thread is not None:
                thread.join(.3)
