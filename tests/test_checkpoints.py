import asyncio
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
from threading import Event, Thread
import unittest
from unittest.mock import Mock, patch

from tacclaw_eval.checkpoints import CheckpointDirectory, LocalOpenPiPolicy
from tacclaw_eval.policy import _OpenPiTransport
from tacclaw_eval.serve_checkpoint import serve
from tests.test_policy import observation, settings


class CheckpointTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.checkpoint = self.root / "checkpoint 020000"
        (self.checkpoint / "params").mkdir(parents=True)
        (self.checkpoint / "params" / "_METADATA").touch()
        (self.checkpoint / "assets").mkdir()
        (self.checkpoint / "assets" / "robot").mkdir()
        self.manifest_path = self.checkpoint / "tacclaw_eval.json"
        source = settings()
        source["example_only"] = False
        self.manifest_path.write_text(json.dumps(source), encoding="utf-8")
        (self.checkpoint / "tacclaw_parity.npz").touch()
        self.openpi = self.root / "openpi"
        (self.openpi / "src" / "openpi").mkdir(parents=True)

    def local(self, **kwargs):
        return LocalOpenPiPolicy(
            CheckpointDirectory.load(self.checkpoint),
            python=sys.executable, openpi_root=self.openpi,
            train_config="franka_tactile_pi05", port=8432, **kwargs,
        )

    def test_directory_requires_weights_assets_and_exported_contract(self):
        self.assertEqual(CheckpointDirectory.load(self.checkpoint).path, self.checkpoint)
        (self.checkpoint / "params" / "_METADATA").unlink()
        with self.assertRaisesRegex(ValueError, "params directory"):
            CheckpointDirectory.load(self.checkpoint)
        torch_file = self.checkpoint / "model.safetensors"
        torch_file.write_bytes(b"test weights")
        self.assertEqual(CheckpointDirectory.load(self.checkpoint).path, self.checkpoint)
        (self.checkpoint / "assets" / "robot").rmdir()
        with self.assertRaisesRegex(ValueError, "normalization assets"):
            CheckpointDirectory.load(self.checkpoint)
        (self.checkpoint / "assets" / "robot").mkdir()
        (self.checkpoint / "tacclaw_parity.npz").unlink()
        with self.assertRaisesRegex(ValueError, "tacclaw_parity.npz"):
            CheckpointDirectory.load(self.checkpoint)

    @patch("tacclaw_eval.checkpoints.subprocess.Popen")
    @patch("tacclaw_eval.checkpoints.verify_parity_fixture")
    @patch("tacclaw_eval.policy._OpenPiTransport")
    def test_local_launch_uses_exact_weights_and_authenticates_launch(self, transport, parity, popen):
        policy = self.local()
        process = popen.return_value
        process.poll.return_value = None
        good = transport.return_value
        try:
            def handshake(_timeout):
                argv = popen.call_args.args[0]
                return {
                    "tacclaw_eval": policy.selection.manifest.server_metadata(),
                    "tacclaw_eval_launch_token": argv[argv.index("--launch-token") + 1],
                }

            good.prepare.side_effect = handshake
            policy.prepare()
            argv = popen.call_args.args[0]
            self.assertEqual(argv[argv.index("--checkpoint") + 1], str(self.checkpoint))
            self.assertEqual(argv[argv.index("--train-config") + 1], "franka_tactile_pi05")
            self.assertEqual(argv[argv.index("--port") + 1], "8432")
            self.assertFalse(popen.call_args.kwargs["shell"])
            self.assertEqual(popen.call_args.kwargs["cwd"], self.openpi)
            self.assertEqual(transport.call_args.args[0], "ws://127.0.0.1:8432")
            parity.assert_called_once_with(policy.selection.manifest, policy.selection.parity_fixture)
            first_token = argv[argv.index("--launch-token") + 1]

            good.prepare.side_effect = None
            good.prepare.return_value = {
                "tacclaw_eval": policy.selection.manifest.server_metadata(),
                "tacclaw_eval_launch_token": first_token,
            }
            with self.assertRaisesRegex(ValueError, "different launch"):
                policy.prepare()
            self.assertEqual(process.terminate.call_count, 2)
            self.assertEqual(process.wait.call_count, 2)
        finally:
            policy.close()

    @patch("tacclaw_eval.checkpoints.subprocess.Popen")
    @patch("tacclaw_eval.checkpoints.verify_parity_fixture")
    @patch("tacclaw_eval.policy._OpenPiTransport")
    def test_parity_precedes_launch_and_startup_timeout_reaps_child(self, transport, parity, popen):
        policy = self.local(startup_timeout_s=0.015)
        parity.side_effect = ValueError("invalid fixture")
        with self.assertRaisesRegex(ValueError, "invalid fixture"):
            policy.prepare()
        popen.assert_not_called()

        parity.side_effect = None
        process = popen.return_value
        process.poll.return_value = None
        process.wait.side_effect = [subprocess.TimeoutExpired("python", 1), 0]
        transport.return_value.prepare.side_effect = ConnectionRefusedError
        with self.assertRaisesRegex(TimeoutError, "not ready"):
            policy.prepare()
        process.terminate.assert_called_once()
        process.kill.assert_called_once()
        self.assertEqual(process.wait.call_count, 2)
        policy.close()
        process.kill.assert_called_once()

    def test_already_requested_shutdown_does_not_spawn(self):
        policy = self.local()
        policy.request_shutdown()
        with patch("tacclaw_eval.checkpoints.subprocess.Popen") as popen:
            with self.assertRaisesRegex(RuntimeError, "cancelled"):
                policy.prepare()
            popen.assert_not_called()

    @patch("tacclaw_eval.checkpoints.verify_parity_fixture")
    @patch("tacclaw_eval.checkpoints.subprocess.Popen")
    def test_shutdown_racing_process_creation_reaps_returned_child(self, popen, parity):
        policy = self.local()
        process = Mock()
        process.poll.return_value = None

        def spawn(*args, **kwargs):
            policy.request_shutdown()
            return process

        popen.side_effect = spawn
        with self.assertRaisesRegex(RuntimeError, "cancelled"):
            policy.prepare()
        process.terminate.assert_called_once()
        process.wait.assert_called_once_with(timeout=1.0)

    def test_shutdown_cancels_connect_handshake_and_warmup_and_reaps_child(self):
        for blocked_stage in ("connect", "handshake", "warmup"):
            with self.subTest(stage=blocked_stage):
                self.check_shutdown_during_rpc(blocked_stage)

    def check_shutdown_during_rpc(self, blocked_stage):
        policy = self.local(timeout_s=30.0, warmup_timeout_s=30.0)
        started = Event()
        socket_transport = Mock()
        errors = []
        process = Mock()
        process.poll.return_value = None

        class Socket:
            transport = socket_transport

            async def send(self, _payload):
                return None

            async def recv(self):
                if blocked_stage == "handshake" or getattr(self, "handshake_sent", False):
                    started.set()
                    return await asyncio.Future()
                self.handshake_sent = True
                return b"metadata"

        async def connect(*args, **kwargs):
            if blocked_stage == "connect":
                started.set()
                await asyncio.Future()
            return Socket()

        def make_transport(*args):
            transport = _OpenPiTransport.__new__(_OpenPiTransport)
            transport._loop = asyncio.new_event_loop()
            transport._timeout = args[2]
            transport._uri = args[0]
            transport._headers = None
            transport._connect = connect
            transport._pack = lambda payload: b"request"
            transport._ws = None
            argv = popen.call_args.args[0]
            transport._unpack = lambda frame: {
                "tacclaw_eval": policy.selection.manifest.server_metadata(),
                "tacclaw_eval_launch_token": argv[argv.index("--launch-token") + 1],
            }
            return transport

        def worker():
            try:
                policy.prepare()
                policy.warmup(observation())
            except RuntimeError as exc:
                errors.append(str(exc))
            finally:
                policy.close()

        with (
            patch("tacclaw_eval.checkpoints.verify_parity_fixture"),
            patch("tacclaw_eval.checkpoints.subprocess.Popen", return_value=process) as popen,
            patch("tacclaw_eval.policy._OpenPiTransport", side_effect=make_transport),
        ):
            thread = Thread(target=worker, daemon=True)
            thread.start()
            try:
                self.assertTrue(started.wait(1.0))
            finally:
                policy.request_shutdown()
                thread.join(1.0)
            self.assertFalse(thread.is_alive())
        self.assertEqual(errors, ["OpenPI WebSocket operation was cancelled"])
        process.terminate.assert_called_once()
        process.wait.assert_called_once_with(timeout=1.0)
        if blocked_stage == "connect":
            socket_transport.abort.assert_not_called()
        else:
            socket_transport.abort.assert_called_once()

    def test_child_validates_training_config_then_uses_official_policy_loader(self):
        manifest = CheckpointDirectory.load(self.checkpoint).manifest
        identity = manifest.server_metadata()
        create = Mock()
        websocket = Mock()
        train = SimpleNamespace(policy_metadata={"tacclaw_eval": identity})
        get_config = Mock(return_value=train)
        modules = {
            "openpi": SimpleNamespace(),
            "openpi.policies": SimpleNamespace(policy_config=SimpleNamespace(create_trained_policy=create)),
            "openpi.serving": SimpleNamespace(websocket_policy_server=SimpleNamespace(WebsocketPolicyServer=websocket)),
            "openpi.training": SimpleNamespace(config=SimpleNamespace(get_config=get_config)),
        }
        with patch.dict(sys.modules, modules):
            with self.assertRaisesRegex(ValueError, "training config"):
                serve(self.checkpoint, "custom", 8432, {"model_id": "other"}, "unique")
            create.assert_not_called()
            serve(self.checkpoint, "custom", 8432, identity, "unique")

        get_config.assert_called_with("custom")
        create.assert_called_once_with(train, self.checkpoint)
        websocket.assert_called_once_with(
            policy=create.return_value, host="127.0.0.1", port=8432,
            metadata={"tacclaw_eval": identity, "tacclaw_eval_launch_token": "unique"},
        )
        websocket.return_value.serve_forever.assert_called_once()
