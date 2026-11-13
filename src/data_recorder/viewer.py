"""Open Rerun's native viewer on the live recorder or on .rrd files, bound to localhost: `data-recorder view [FILE ...]`.

WHY a wrapper and never a bare `rerun ...` launch line (2026-11-13): the native viewer starts its OWN gRPC server, and in Rerun
0.40 that server binds 0.0.0.0 unless told otherwise. Zach's first live view opened "Listening for gRPC connections on
0.0.0.0:43655" (LAN-reachable). Without `--connect`, it also defaults to port 9876, the always-on recorder's port, so
`rerun file.rrd` could push a replay into the live server instead of opening its own window. `--bind 127.0.0.1
--port auto` gives every viewer its own free loopback port (checked with ss: 127.0.0.1:36733, 127.0.0.1:44005).
Stdlib only: the viewer is a separate process, so this never imports rerun.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

LOOPBACK = "127.0.0.1"
DEFAULT_LIVE_URL = f"rerun+http://{LOOPBACK}:9877/proxy"
DISCOVERY = Path("~/.cache/data-recorder/rerun.json").expanduser()


def live_url(discovery: Path = DISCOVERY) -> str:
    """The running recorder's gRPC proxy, read from its discovery doc (so a port move never strands this command)."""
    try:
        import json
        from urllib.parse import parse_qs, urlparse

        cell = json.loads(discovery.read_text())["cell_url"]
        return parse_qs(urlparse(cell).query)["url"][0]
    except (OSError, ValueError, KeyError, IndexError, TypeError):
        return DEFAULT_LIVE_URL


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


def check_recording(path: str | Path) -> str | None:
    """None when `path` is a complete, loadable recording; otherwise why not (incl. which process is writing it).

    WHY: a viewer opened on a half-written file shows a blank window and "Data source finished without loading a recording";
    the command must name the bad file instead (2026-11-13)."""
    path = Path(path)
    if not path.exists():
        return f"{path}: no such recording"
    writers = _writers(path)
    if writers:
        return f"{path}: being written by pid {', '.join(map(str, writers))}; try again when it finishes"
    result = subprocess.run([rerun_binary(), "rrd", "verify", str(path)], capture_output=True, text=True)
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip().splitlines()[-1:] or ["unreadable"]
        return f"{path}: not a complete recording ({detail[0][:160]})"
    return None


def _writers(path: Path) -> list[int]:
    """PIDs holding `path` or its in-progress temp files open (Linux /proc)."""
    targets = {str(path.resolve())}
    targets |= {str(p.resolve()) for p in path.parent.glob(f".{path.name}.*.tmp")}
    pids: list[int] = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            for fd in (proc / "fd").iterdir():
                try:
                    if os.readlink(fd) in targets:
                        pids.append(int(proc.name))
                        break
                except OSError:
                    continue
        except OSError:
            continue
    return [pid for pid in pids if pid != os.getpid()]


def open_viewer(files: Sequence[str | Path] = (), *, live_url: str = DEFAULT_LIVE_URL, confirm_s: float = 8.0,
                log: Path | None = None) -> tuple[subprocess.Popen, str]:
    """Start a NEW viewer detached (its own session) and confirm it came up with its own server.

    Returns (process, "127.0.0.1:<port>" of its server). Raises RuntimeError when it exits early or says another viewer is
    running. WHY confirm: Zach saw "another thing is already open but I cannot see it" (2026-11-13); a launch must either
    show a window or say why it did not."""
    import re
    import tempfile
    import time

    missing = [str(path) for path in files if not Path(path).exists()]
    if missing:
        raise FileNotFoundError(f"no such recording: {', '.join(missing)}")
    problems = [problem for problem in (check_recording(path) for path in files) if problem]
    if problems:
        raise RuntimeError("; ".join(problems))
    log = log or Path(tempfile.gettempdir()) / f"data-recorder-view-{int(time.time() * 1000)}.log"
    handle = log.open("w")
    process = subprocess.Popen(viewer_command(files, live_url=live_url), stdin=subprocess.DEVNULL, stdout=handle,
                               stderr=subprocess.STDOUT, start_new_session=True)
    handle.close()
    deadline = time.monotonic() + confirm_s
    while time.monotonic() < deadline:
        text = re.sub(r"\x1b\[[0-9;]*m", "", log.read_text(errors="replace"))
        if "already running" in text:
            raise RuntimeError(f"rerun handed the data to another viewer instead of opening one (log: {log})")
        match = re.search(r"Listening for gRPC connections on (\S+):(\d+)", text)
        if match:
            return process, f"{match.group(1)}:{match.group(2)}"
        if process.poll() is not None:
            raise RuntimeError(f"the viewer exited with {process.returncode} (log: {log})")
        time.sleep(0.1)
    return process, "unconfirmed (still starting)"
