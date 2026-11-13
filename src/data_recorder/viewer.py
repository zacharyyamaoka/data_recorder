"""Open Rerun's native viewer on the live recorder or on .rrd files, bound to localhost: `data-recorder view [FILE ...]`.

WHY a wrapper and never a bare `rerun ...` launch line (2026-11-13): the native viewer starts its OWN gRPC server, and in Rerun
0.40 that server binds 0.0.0.0 unless told otherwise. Zach's first live view opened "Listening for gRPC connections on
0.0.0.0:43655" (LAN-reachable). Without `--connect`, it also defaults to port 9876, the always-on recorder's port, so
`rerun file.rrd` could push a replay into the live server instead of opening its own window. `--bind 127.0.0.1
--port auto` gives every viewer its own free loopback port (checked with ss: 127.0.0.1:36733, 127.0.0.1:44005).
Stdlib only: the viewer is a separate process, so this never imports rerun.
"""

from __future__ import annotations

import shutil
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

LOOPBACK = "127.0.0.1"
DEFAULT_LIVE_URL = f"rerun+http://{LOOPBACK}:9876/proxy"


def rerun_binary() -> str:
    """The real rerun binary (the venv's `bin/rerun` is a Python launcher that spawns it), else whatever is on PATH."""
    try:
        import rerun_cli  # noqa: PLC0415 - optional, only to find the binary

        binary = Path(rerun_cli.__file__).parent / "rerun"
        if binary.exists():
            return str(binary)
    except ImportError:
        pass
    beside = Path(sys.executable).with_name("rerun")
    return str(beside) if beside.exists() else (shutil.which("rerun") or "rerun")


def viewer_command(files: Sequence[str | Path] = (), *, live_url: str = DEFAULT_LIVE_URL, binary: str | None = None) -> list[str]:
    """The argv that opens a native viewer bound to loopback on a free port: on `files` if any, else connected to `live_url`."""
    command = [binary or rerun_binary(), "--bind", LOOPBACK, "--port", "auto"]
    if files:
        return command + [str(Path(path)) for path in files]
    return command + ["--connect", live_url]


def open_viewer(files: Sequence[str | Path] = (), *, live_url: str = DEFAULT_LIVE_URL) -> subprocess.Popen:
    """Start the viewer detached (its own session), so the command that asked for it returns at once."""
    missing = [str(path) for path in files if not Path(path).exists()]
    if missing:
        raise FileNotFoundError(f"no such recording: {', '.join(missing)}")
    return subprocess.Popen(viewer_command(files, live_url=live_url), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, start_new_session=True)
