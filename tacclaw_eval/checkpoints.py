"""Checkpoint validation and ownership of a local OpenPI serving process."""

from dataclasses import dataclass
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import tempfile
import threading
import time

from .policy import OpenPiPolicy, PolicyManifest, _positive, _string, verify_parity_fixture


@dataclass(frozen=True)
class CheckpointDirectory:
    path: Path
    manifest: PolicyManifest
    parity_fixture: Path

    @classmethod
    def load(cls, path):
        path = Path(path).expanduser().resolve(strict=True)
        if not path.is_dir():
            raise ValueError("select an OpenPI checkpoint directory")
        params = path / "params"
        weights = path / "model.safetensors"
        if weights.exists():
            if not weights.is_file() or not weights.stat().st_size:
                raise ValueError("checkpoint model.safetensors must be a nonempty file")
        elif not params.is_dir() or not any(params.iterdir()):
            raise ValueError("checkpoint needs a nonempty params directory or model.safetensors")
        assets = path / "assets"
        if not assets.is_dir() or not any(assets.iterdir()):
            raise ValueError("checkpoint needs training normalization assets in assets/")
        manifest_path = path / "tacclaw_eval.json"
        parity = path / "tacclaw_parity.npz"
        if not manifest_path.is_file() or not parity.is_file():
            raise ValueError("checkpoint needs tacclaw_eval.json and tacclaw_parity.npz")
        manifest = PolicyManifest.load(manifest_path)
        if manifest.example_only:
            raise ValueError("example-only manifest cannot deploy an OpenPI checkpoint")
        return cls(path, manifest, parity)


def _executable(python):
    raw = os.path.expanduser(os.fspath(python))
    if not raw.strip():
        raise ValueError("OpenPI Python executable is required")
    found = shutil.which(raw)
    if found is None:
        raise ValueError(f"OpenPI Python executable is unavailable: {raw}")
    # A venv's Python may be a symlink. Preserve the venv entry point.
    return Path(found).absolute()


class LocalOpenPiPolicy(OpenPiPolicy):
    """Serve the selected weights in a separate OpenPI Python environment."""

    def __init__(self, selection: CheckpointDirectory, *, python, openpi_root,
                 train_config: str, port: int = 8000, startup_timeout_s: float = 90.0,
                 timeout_s: float = 2.0, warmup_timeout_s: float = 30.0):
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError("local OpenPI port must be an integer in [1, 65535]")
        super().__init__(
            selection.manifest, f"ws://127.0.0.1:{port}", require_parity=False,
            timeout_s=timeout_s, warmup_timeout_s=warmup_timeout_s,
        )
        self.selection = selection
        self._python = _executable(python)
        self._openpi_root = Path(openpi_root).expanduser().resolve(strict=True)
        if not (self._openpi_root / "src" / "openpi").is_dir():
            raise ValueError("OpenPI root must be a checkout with src/openpi")
        self._train_config = _string(train_config, "OpenPI training config")
        self._port = port
        self._startup_timeout = _positive(startup_timeout_s, "OpenPI startup_timeout_s")
        self._process = None
        self._log = None
        self._shutdown = threading.Event()

    def request_shutdown(self) -> None:
        """Interrupt startup or inference while the policy worker owns cleanup."""
        self._shutdown.set()

    def prepare(self):
        self.close()
        if self._shutdown.is_set():
            raise RuntimeError("local OpenPI startup was cancelled")
        current = CheckpointDirectory.load(self.selection.path)
        if current.manifest != self.selection.manifest:
            raise ValueError("checkpoint manifest changed since selection; select the directory again")
        verify_parity_fixture(current.manifest, current.parity_fixture)
        if self._shutdown.is_set():
            raise RuntimeError("local OpenPI startup was cancelled")
        token = secrets.token_hex(24)
        server = Path(__file__).with_name("serve_checkpoint.py").absolute()
        argv = [
            str(self._python), "-u", str(server),
            "--checkpoint", str(current.path),
            "--train-config", self._train_config,
            "--port", str(self._port),
            "--model-id", current.manifest.model_id,
            "--preprocess-version", current.manifest.preprocess_version,
            "--contract-sha256", current.manifest.contract_sha256,
            "--launch-token", token,
        ]
        env = os.environ.copy()
        source_paths = [
            str(self._openpi_root / "src"),
            str(self._openpi_root / "packages" / "openpi-client" / "src"),
        ]
        if env.get("PYTHONPATH"):
            source_paths.append(env["PYTHONPATH"])
        env["PYTHONPATH"] = os.pathsep.join(source_paths)

        self._log = tempfile.TemporaryFile(mode="w+b")
        try:
            self._process = subprocess.Popen(
                argv, cwd=self._openpi_root, env=env, shell=False,
                stdin=subprocess.DEVNULL, stdout=self._log, stderr=subprocess.STDOUT,
            )
            self._wait_until_ready(token)
        except Exception:
            self.close()
            raise

    def _wait_until_ready(self, token):
        deadline = time.monotonic() + self._startup_timeout
        while not self._shutdown.is_set():
            exit_code = self._process.poll()
            if exit_code is not None:
                raise RuntimeError(f"local OpenPI exited during startup (status {exit_code}){self._log_tail()}")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    f"local OpenPI was not ready within {self._startup_timeout:g} s{self._log_tail()}"
                )
            try:
                self._connect(
                    timeout_s=min(remaining, self._timeout), launch_token=token,
                    shutdown=self._shutdown,
                )
            except (ConnectionRefusedError, TimeoutError):
                self._shutdown.wait(min(0.1, max(0.0, deadline - time.monotonic())))
                continue
            if self._shutdown.is_set():
                break
            return
        raise RuntimeError("local OpenPI startup was cancelled")

    def _log_tail(self):
        size = os.fstat(self._log.fileno()).st_size
        tail = os.pread(self._log.fileno(), min(size, 4096), max(0, size - 4096))
        message = tail.decode("utf-8", errors="replace").strip()
        return f"\n{message}" if message else ""

    def close(self):
        try:
            super().close()
        finally:
            process, self._process = self._process, None
            log, self._log = self._log, None
            try:
                if process is not None and process.poll() is None:
                    try:
                        process.terminate()
                    except ProcessLookupError:
                        pass
                    try:
                        process.wait(timeout=1.0)
                    except subprocess.TimeoutExpired:
                        try:
                            process.kill()
                        except ProcessLookupError:
                            pass
                        process.wait(timeout=1.0)
            finally:
                if log is not None:
                    log.close()
