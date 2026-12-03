"""Exercise the locally supplied manufacturer's SDK against a loopback-only CAN service."""

import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Empty, Queue
import sys
import time
import unittest
from unittest.mock import patch

from tacclaw_eval.__main__ import _build
from tacclaw_eval.devices import HOME_Q


@unittest.skipUnless(os.environ.get("TACCLAW_TEST_GRIPPER_SDK"), "optional unpacked manufacturer SDK")
class GripperSDKLoopbackTest(unittest.TestCase):
    def test_packed_sdk_observe_home_move_and_reconnect(self):
        import grpc

        sdk_path = Path(os.environ["TACCLAW_TEST_GRIPPER_SDK"]).resolve(strict=True)
        with patch.object(sys, "path", [str(sdk_path), *sys.path]):
            from gripper import can_service_pb2 as pb, can_service_pb2_grpc as rpc

        class Board(rpc.CanServiceServicer):
            def __init__(self):
                self.counts = 36000
                self.responses = Queue()
                self.commands = []

            def InitCan(self, request, context):
                return pb.CanInitResponse(success=True)

            def SendCan(self, request, context):
                data = request.data
                self.commands.append(data[0])
                if data[0] == 0xA4:
                    target = int.from_bytes(data[4:8], "little", signed=True)
                    self.counts = max(0, min(90000, target))
                elif data[0] in (0x92, 0x9A):
                    value = self.counts if data[0] == 0x92 else 0
                    reply = data[:1] + value.to_bytes(7, "little", signed=True)
                    self.responses.put(pb.CanMessage(can_id=request.can_id, data=reply,
                                                     timestamp=time.time_ns() // 1_000_000))
                return pb.CanResponse(success=True)

            def RecvCan(self, request, context):
                while context.is_active():
                    try:
                        yield self.responses.get(timeout=.05)
                    except Empty:
                        continue

        board = Board()
        pool = ThreadPoolExecutor(max_workers=4)
        self.addCleanup(pool.shutdown)
        server = grpc.server(pool)
        rpc.add_CanServiceServicer_to_server(board, server)
        port = server.add_insecure_port("127.0.0.1:0")
        server.start()
        self.addCleanup(lambda: server.stop(0).wait())
        config = {
            "gripper": {"server_address": f"127.0.0.1:{port}", "sdk_path": sdk_path.name,
                        "startup_timeout_s": 5, "width_calibration": [[0, 0.0], [1000, .08]]},
            "motion": {"desk_ee_verified": True, "xyz_min": [0, 0, 0], "xyz_max": [1, 1, 1],
                       "max_linear_m_s": .1, "max_angular_rad_s": .1, "width_min_m": 0,
                       "width_max_m": .08, "max_width_m_s": .1, "home_joints": HOME_Q},
        }

        def connect(mode):
            runtime = _build(mode, mode == "live", config, sdk_path.parent)
            # Start only the gripper subprocess; the simulated server owns all traffic.
            driver = runtime.devices._workers["gripper"].factory()
            self.addCleanup(driver.close)
            return driver

        def next_state(driver, predicate):
            end = time.monotonic() + 2
            while time.monotonic() < end:
                state = driver.read()
                if state is not None and predicate(state):
                    return state
                time.sleep(.01)
            self.fail("expected motor feedback before the deadline")

        for mode in ("observe", "live"):
            driver = connect(mode)
            initial = next_state(driver, lambda s: s.position_unit == "encoder_counts")
            self.assertEqual(initial.raw_position, 36000)
            self.assertIsNone(initial.width_m)
            if mode == "observe":
                driver.close()
        self.assertTrue(set(board.commands) <= {0x92, 0x9A})

        driver.home_gripper()
        next_state(driver, lambda s: s.position_unit == "sdk_position" and s.raw_position == 100)
        for expected in (600, 250):
            width, raw = driver.quantize(expected / 1000 * .08)
            driver.target(raw)
            state = next_state(driver, lambda s: s.raw_position == expected)
            self.assertAlmostEqual(state.width_m, width)

        before = len(board.commands)
        driver.close()
        fresh = connect("live")
        state = next_state(fresh, lambda s: s.position_unit == "encoder_counts")
        self.assertIsNone(state.width_m)
        self.assertTrue(set(board.commands[before:]) <= {0x92, 0x9A})
