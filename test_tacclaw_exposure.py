import json
import socket
import struct
import unittest

from lz4 import block

from tacclaw_exposure import HEADER, read_sensor_frame


class ReadSensorFrameTest(unittest.TestCase):
    def test_reads_consecutive_jpeg_frames(self):
        first = {"sensor": "camera", "boot_id": "test-board", "exposure_ns": 1, "format": "jpeg", "bytes": 4}
        jpeg = b"\xff\xd8\xff\xd9"
        receiver, sender = socket.socketpair()
        with receiver, sender:
            for stamp in (1, 2):
                meta = {**first, "exposure_ns": stamp}
                self.send(sender, meta, jpeg)
                self.assertEqual(read_sensor_frame(receiver), (meta, jpeg))

    def test_restores_exact_float32_payload_and_preserves_capture_time(self):
        raw = struct.pack("<ff", -0.0, 0.123456) * 128
        wire = block.compress(raw, store_size=False)
        meta = {"sensor": "left", "boot_id": "test-board", "exposure_ns": 42,
                "format": "flow_f32le_lz4", "bytes": len(wire), "shape": [8, 16, 2]}
        receiver, sender = socket.socketpair()
        with receiver, sender:
            self.send(sender, meta, wire)
            observed, data = read_sensor_frame(receiver)
        self.assertEqual(bytes(data), raw)
        self.assertEqual(
            observed, {**meta, "format": "flow_f32le", "bytes": len(raw), "wire_bytes": len(wire)}
        )

    def test_rejects_oversized_metadata_before_reading_it(self):
        receiver, sender = socket.socketpair()
        with receiver, sender:
            sender.sendall(HEADER.pack(16_385))
            with self.assertRaisesRegex(ValueError, "metadata length"):
                read_sensor_frame(receiver)

    @staticmethod
    def send(sender, meta, payload):
        encoded = json.dumps(meta).encode()
        sender.sendall(HEADER.pack(len(encoded)) + encoded + payload)
