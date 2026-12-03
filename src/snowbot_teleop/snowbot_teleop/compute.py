"""Run Snowbot planning workers over an authenticated SSH stdio stream."""
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import queue
import shlex
import subprocess
import sys
import threading

from bindu_kinematics.bimanual_worker import BimanualWorker


def _encode(value):
    import numpy as np
    if isinstance(value, np.ndarray):
        return {"array": value.tolist(), "dtype": value.dtype.name}
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


def _decode(value):
    if value.keys() == {"array", "dtype"}:
        import numpy as np
        return np.array(value["array"], dtype=value["dtype"])
    return value


def _send(stream, message):
    stream.write(json.dumps(message, default=_encode, separators=(",", ":")).encode() + b"\n")
    stream.flush()


def _receive(stream):
    line = stream.readline()
    if not line:
        return None
    return json.loads(line, object_hook=_decode)


def _asset(path):
    return path.name, hashlib.sha256(path.read_bytes()).hexdigest()


def _matching_asset(root, identity):
    name, digest = identity
    if Path(name).name != name:
        raise ValueError("SNOWBOT_COMPUTE_ASSET_NAME")
    path = root / name
    if _asset(path)[1] != digest:
        raise ValueError("SNOWBOT_COMPUTE_ASSET_CHANGED:" + name)
    return str(path)


def compute_command(host, workspace):
    """Mount the Thor install at the same container path used to build it."""
    if not Path(workspace).is_absolute() or "," in workspace:
        raise ValueError("SNOWBOT_COMPUTE_WORKSPACE")
    command = [
        "docker", "run", "--rm", "-i", "--network", "none", "--user", "1000:1000",
        "--mount", f"type=bind,src={workspace},dst=/workspace,readonly",
        "-e", "HOME=/tmp", "snowbot-upper:humble-arm64", "bash", "-lc",
        "source /workspace/snowbot/artifacts/robot/upper/env.sh && "
        "exec python3 -u -m snowbot_teleop.compute",
    ]
    return [
        "ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
        "-o", "IdentitiesOnly=yes", "-i", str(Path.home() / ".ssh/snowbot-thor-compute"),
        "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=2",
        "-o", "ServerAliveCountMax=2", "--", host, shlex.join(command),
    ]


class ComputeStream:
    def __init__(self, command, setup):
        self.child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.requests = queue.Queue(maxsize=1)
        self.results = queue.Queue()
        self.closed = threading.Event()
        self.writer = threading.Thread(target=self._write, args=(setup,), daemon=True)
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.writer.start()
        self.reader.start()

    def _write(self, setup):
        try:
            with self.child.stdin as stream:
                _send(stream, setup)
                while not self.closed.is_set():
                    try:
                        request = self.requests.get(timeout=.2)
                    except queue.Empty:
                        continue
                    if self.closed.is_set():
                        return
                    _send(stream, request)
        except (OSError, TypeError, ValueError) as exc:
            self.results.put(("fatal", 0, str(exc)))

    def _read(self):
        try:
            with self.child.stdout as stream:
                while (item := _receive(stream)) is not None:
                    self.results.put(item)
        except (OSError, ValueError) as exc:
            self.results.put(("fatal", 0, str(exc)))
        finally:
            self.results.put(("fatal", 0, "SNOWBOT_COMPUTE_DISCONNECTED"))

    def is_alive(self):
        return self.child.poll() is None

    def close(self):
        self.closed.set()
        threading.Thread(target=self._reap, daemon=True).start()

    def _reap(self):
        try:
            self.child.wait(timeout=.5)
        except subprocess.TimeoutExpired:
            self.child.kill()
            self.child.wait()


def _setup(kind, config, profile, **options):
    config = dict(config)
    model = _asset(Path(config.pop("urdf")))
    return dict(kind=kind, config=config, profile=asdict(profile), model=model,
                build=build_identity(), **options)


def build_identity():
    path = Path(os.environ["BINDU_VR_ENV"]).with_name("build.json")
    receipt = json.loads(path.read_text())
    if not receipt["ready"]:
        raise RuntimeError("SNOWBOT_COMPUTE_BUILD_NOT_READY")
    return receipt["source_sha256"]


def configured_command(simulation):
    host = os.environ.get("SNOWBOT_VR_COMPUTE_SSH")
    if host and not simulation:
        return compute_command(host, os.environ["SNOWBOT_VR_COMPUTE_WORKSPACE"])


class RemoteBimanualWorker(BimanualWorker):
    def __init__(self, command, *args, **kwargs):
        self.command = command
        super().__init__(*args, **kwargs)

    def _start(self, config, profile, preload_path_checks, grasp_checkpoint):
        setup = _setup("bimanual", config, profile, preload=preload_path_checks,
                       checkpoint=grasp_checkpoint)
        self.process = ComputeStream(self.command, setup)
        self.requests, self.results = self.process.requests, self.process.results

    def close(self):
        self.process.close()


def flip_stream(command, config, profile, settings, names):
    setup = _setup("flip", config, profile, settings=_asset(Path(settings)), names=names)
    return ComputeStream(command, setup)


class _Requests:
    def get(self):
        return _receive(sys.stdin.buffer)


class _Results:
    def __init__(self, stream):
        self.stream = stream

    def put(self, item):
        kind, _, value = item
        if kind == "diagnostic" and value.get("solve_span") is not None:
            span = value["solve_span"]
            span["worker_wall_s"] = span.pop("finished_monotonic") - span.pop("started_monotonic")
            span["worker_host"] = "thor"
        _send(self.stream, item)


def serve(stream):
    from ament_index_python.packages import get_package_share_directory
    from bindu_contracts.profile import Profile
    from bindu_kinematics.bimanual_worker import _run

    request = _receive(sys.stdin.buffer)
    if request is None:
        return
    if request["build"] != build_identity():
        raise ValueError("SNOWBOT_COMPUTE_BUILD_MISMATCH")
    root = Path(get_package_share_directory("snowbot_description")) / "urdf"
    config = request["config"]
    config["urdf"] = _matching_asset(root, request["model"])
    profile = Profile(**request["profile"])
    if request["kind"] == "bimanual":
        _run(config, profile, _Requests(), _Results(stream), request["preload"], request["checkpoint"])
        return
    if request["kind"] != "flip":
        raise ValueError("SNOWBOT_COMPUTE_KIND")
    from snowbot_teleop.compact_flip import plan_flip
    share = Path(get_package_share_directory("snowbot_bringup"))
    settings = _matching_asset(share / "config/robots/snowbot/control", request["settings"])
    _send(stream, ("ready", 0, None))
    while (item := _receive(sys.stdin.buffer)) is not None:
        token, measured = item
        try:
            result = plan_flip(settings, config, profile, measured, request["names"])
        except (ValueError, RuntimeError, TimeoutError) as exc:
            _send(stream, ("error", token, str(exc)))
        else:
            _send(stream, ("result", token, result))


def main():
    # Give native and Python diagnostics stderr. Only framed results use stdout.
    with os.fdopen(os.dup(sys.stdout.fileno()), "wb") as stream:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        sys.stdout = sys.stderr
        try:
            serve(stream)
        except (OSError, ValueError, RuntimeError) as exc:
            _send(stream, ("fatal", 0, str(exc)))
            raise


if __name__ == "__main__":
    main()
