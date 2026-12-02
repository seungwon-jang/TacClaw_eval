import json
import queue
import time
import unittest

import cv2
import numpy as np
from lz4 import block

from tacclaw_eval.contracts import Frame
from tacclaw_eval.sensors import MockSensors, SensorHub, _FrameRead, _decode
from tacclaw_exposure import HEADER, SENSOR_PORTS


def packet(stream, exposure, sequence):
    if stream == "camera":
        bgr = np.zeros((5, 7, 3), dtype=np.uint8)
        bgr[:, :, 2] = 200
        success, jpeg = cv2.imencode(".jpg", bgr)
        assert success
        payload = jpeg.tobytes()
        meta = {"format": "jpeg"}
    else:
        payload = block.compress(np.zeros((6, 8, 2), dtype="<f4").tobytes(), store_size=False)
        meta = {"format": "flow_f32le_lz4", "shape": [6, 8, 2], "force": [1, 2, 3, 4, 5, 6]}
    meta.update(sensor=stream, boot_id="board", exposure_ns=exposure,
                encoded_ns=exposure + 1, sequence=sequence, bytes=len(payload))
    encoded = json.dumps(meta).encode()
    return HEADER.pack(len(encoded)) + encoded + payload


class FakeConnection:
    def __init__(self):
        self.input = queue.Queue()
        self.closed = False
        self.pending = b""
        self.timeout = 0

    def settimeout(self, timeout):
        self.timeout = timeout

    def recv_into(self, buffer):
        if not self.pending:
            try:
                self.pending = self.input.get(timeout=self.timeout)
            except queue.Empty as error:
                raise TimeoutError("Fake stream is idle") from error
        count = min(len(self.pending), len(buffer), 33)
        buffer[:count] = self.pending[:count]
        self.pending = self.pending[count:]
        return count

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.closed = True


class SensorHubTest(unittest.TestCase):
    def test_startup_timeout_does_not_relax_steady_state_timeout(self):
        connections = {port: FakeConnection() for port in SENSOR_PORTS.values()}

        def connect(address, *, timeout):
            return connections[address[1]]

        hub = SensorHub(connection_factory=connect, read_timeout=0.15,
                        startup_read_timeout=0.8, backoff_initial=0.2, backoff_max=0.2)
        self.addCleanup(hub.close)
        hub.start()
        time.sleep(0.25)  # first frame is later than the steady timeout
        self.assertTrue(all(status.retries == 0 for status in hub.status().values()))
        for stream, port in SENSOR_PORTS.items():
            connections[port].input.put(packet(stream, 10, 0))
        self.wait_for(lambda: all(status.state == "ready" for status in hub.status().values()))
        self.wait_for(lambda: all(status.retries > 0 for status in hub.status().values()))

    def test_tcp_lanes_decode_and_reconnect_independently(self):
        first = {stream: FakeConnection() for stream in SENSOR_PORTS}
        second_right = FakeConnection()
        connections = {port: queue.Queue() for port in SENSOR_PORTS.values()}
        for stream, port in SENSOR_PORTS.items():
            connections[port].put(first[stream])
            first[stream].input.put(packet(stream, 10, 0))
        connections[SENSOR_PORTS["right"]].put(second_right)

        def connect(address, *, timeout):
            try:
                return connections[address[1]].get(timeout=timeout)
            except queue.Empty as error:
                raise TimeoutError("No fake socket") from error

        hub = SensorHub(connection_factory=connect, read_timeout=0.5, backoff_initial=0.01)
        self.addCleanup(hub.close)
        hub.start()
        bundle = self.wait_for(lambda: hub.snapshot(time.monotonic_ns()))
        self.assertGreater(bundle.frames["camera"].data[0, 0, 0], 198)
        self.assertTrue(np.all(bundle.frames["right"].data == 0))
        self.assertEqual(bundle.frames["left"].force, (1, 2, 3, 4, 5, 6))
        self.assertFalse(bundle.frames["left"].data.flags.writeable)
        first["right"].input.put(b"")
        self.wait_for(lambda: hub.status()["right"].retries == 1)
        self.assertIsNone(hub.snapshot(time.monotonic_ns()))
        self.assertSetEqual(set(hub.latest()), {"camera", "left"})
        self.assertTrue(first["right"].closed)
        self.assertFalse(first["camera"].closed)
        self.assertFalse(first["left"].closed)
        second_right.input.put(packet("right", 20, 1))
        self.wait_for(lambda: hub.status()["right"].state == "ready")
        self.assertIsNone(hub.snapshot(time.monotonic_ns()))
        for stream in ("camera", "left"):
            first[stream].input.put(packet(stream, 20, 2))
        recovered = self.wait_for(lambda: hub.snapshot(time.monotonic_ns()))
        self.assertGreater(recovered.epoch, bundle.epoch)
        self.assertEqual({frame.exposure_ns for frame in recovered.frames.values()}, {20})
        metrics = hub.metrics()
        self.assertEqual(metrics["camera"]["lost"], 1)
        self.assertEqual(metrics["right"]["retries"], 1)
        self.assertIsInstance(metrics["camera"]["decode"]["p95_ns"], int)

    def test_nearest_history_and_pairwise_skew(self):
        hub = SensorHub(max_skew_ns=5, timing_allowance_ns=0)
        self.publish(hub, "camera", 100, 1000)
        self.publish(hub, "left", 96, 1001)
        self.publish(hub, "left", 105, 1002)
        self.publish(hub, "right", 104, 1003)
        self.publish(hub, "right", 120, 1019)
        bundle = hub.snapshot(1020)
        self.assertEqual(bundle.frames["left"].exposure_ns, 105)
        self.assertEqual(bundle.frames["right"].exposure_ns, 104)
        self.assertEqual(bundle.sample_ns, 1000)
        self.assertEqual(bundle.skew_ns, 5)
        self.assertEqual(bundle.timing_error_ns, 3)

    def test_board_reboot_invalidates_and_excludes_retired_boot(self):
        hub = SensorHub()
        for stream in SENSOR_PORTS:
            self.publish(hub, stream, 20000, 1000)
        bundle = hub.snapshot(1000)
        self.publish(hub, "left", 3, 1010, boot="new")
        self.publish(hub, "right", 20001, 1020)
        self.assertIsNone(hub.snapshot(1020))
        self.assertSetEqual(set(hub.latest()), {"left"})
        for stream in ("camera", "right"):
            self.publish(hub, stream, 3, 1030, boot="new")
        recovered = hub.snapshot(1030)
        self.assertGreater(recovered.epoch, bundle.epoch)
        self.assertEqual({frame.boot_id for frame in recovered.frames.values()}, {"new"})
        self.assertGreater(hub.metrics()["right"]["discarded"], 0)

    def test_stale_wire_and_encoded_frames_are_excluded(self):
        hub = SensorHub(max_age_ns=100, clock=lambda: 1_000)
        for stream in ("left", "right"):
            self.publish(hub, stream, 100, 995)
        self.publish(hub, "camera", 100, 990, encoded_ns=150, assembly_ns=45)
        self.assertIsNone(hub.snapshot(1_000))
        self.assertEqual(hub.status()["camera"].state, "stale")
        self.assertEqual(hub.metrics()["camera"]["age_ns"], 105)
        self.publish(hub, "camera", 205, 999)
        self.assertIsNotNone(hub.snapshot(1_000))

    def test_common_backlog_is_stale_even_when_all_frames_arrive_together(self):
        now = 2_000_000_000
        hub = SensorHub(clock=lambda: now, timing_allowance_ns=0)
        for stream in SENSOR_PORTS:
            self.publish(hub, stream, 1_000_000_000, now)
        self.assertIsNotNone(hub.snapshot(now))
        now = 4_000_000_000
        for stream in SENSOR_PORTS:
            self.publish(hub, stream, 1_033_000_000, now)
        self.assertIsNone(hub.snapshot(now))
        self.assertEqual(hub.metrics()["camera"]["age_ns"], 1_967_000_000)
        self.assertTrue(all(status.state == "stale" for status in hub.status().values()))
        now = 4_033_000_000
        for stream in SENSOR_PORTS:
            self.publish(hub, stream, 3_033_000_000, now)
        self.assertIsNotNone(hub.snapshot(now))

    def test_intermediate_boot_cannot_retire_an_unconfirmed_current_boot(self):
        hub = SensorHub()
        for stream in SENSOR_PORTS:
            self.publish(hub, stream, 100, 1000)
        self.publish(hub, "left", 10, 1010, boot="current")
        self.publish(hub, "right", 30, 1020, boot="intermediate")
        self.assertIsNone(hub.snapshot(1020))
        for stream in SENSOR_PORTS:
            self.publish(hub, stream, 11, 1030, boot="current")
        bundle = hub.snapshot(1030)
        self.assertEqual({frame.boot_id for frame in bundle.frames.values()}, {"current"})

    def test_frame_timeout_covers_repeated_partial_reads(self):
        now = 0

        class Trickle:
            def settimeout(self, timeout):
                self.timeout = timeout

            def recv_into(self, buffer):
                nonlocal now
                now += 40_000_000
                buffer[0] = 0
                return 1

        connection = Trickle()
        reader = _FrameRead(connection, 0.1, lambda: now)
        reader.recv_into(bytearray(6))
        reader.recv_into(bytearray(5))
        with self.assertRaisesRegex(TimeoutError, "frame read deadline"):
            reader.recv_into(bytearray(4))
        self.assertAlmostEqual(connection.timeout, 0.02)

    def test_flow_and_camera_validation(self):
        meta = {"sensor": "left", "format": "flow_f32le", "shape": [1, 1, 2],
                "boot_id": "board", "exposure_ns": 1}
        with self.assertRaisesRegex(ValueError, "Non-finite"):
            _decode("left", meta, np.array([1, np.inf], dtype="<f4").tobytes(), 2)
        with self.assertRaisesRegex(ValueError, "Invalid tactile flow"):
            _decode("left", meta, b"", 2)
        with self.assertRaisesRegex(ValueError, "Expected right, received left"):
            _decode("right", meta, b"", 2)
        with self.assertRaisesRegex(ValueError, "Invalid camera JPEG"):
            _decode("camera", {**meta, "sensor": "camera", "format": "jpeg"}, b"\xff\xd8\x00", 2)

    def test_mock_failure_restore_and_reboot(self):
        hub = MockSensors(interval_s=0.005)
        self.addCleanup(hub.close)
        hub.start()
        bundle = hub.snapshot(time.monotonic_ns())
        self.assertIsNotNone(bundle)
        hub.fail("left")
        self.assertIsNone(hub.snapshot(time.monotonic_ns()))
        self.assertSetEqual(set(hub.latest()), {"camera", "right"})
        hub.restore("left")
        restored = self.wait_for(lambda: hub.snapshot(time.monotonic_ns()))
        self.assertGreater(restored.epoch, bundle.epoch)
        hub.reboot()
        rebooted = self.wait_for(lambda: hub.snapshot(time.monotonic_ns()))
        self.assertNotEqual(rebooted.frames["camera"].boot_id, restored.frames["camera"].boot_id)
        self.assertGreater(rebooted.epoch, restored.epoch)

    @staticmethod
    def publish(hub, stream, exposure, received, boot="board", encoded_ns=None, assembly_ns=0):
        frame = Frame(stream, np.zeros(1), exposure, received, boot, encoded_ns=encoded_ns)
        hub._publish(frame, assembly_ns=assembly_ns)

    @staticmethod
    def wait_for(predicate):
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            result = predicate()
            if result:
                return result
            time.sleep(0.002)
        raise AssertionError("Timed out waiting for fake sensor worker")
