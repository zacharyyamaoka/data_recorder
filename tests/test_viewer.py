"""`data-recorder view` opens the native viewer bound to localhost on a free port (data_recorder/viewer.py: WHY)."""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest

from data_recorder.viewer import viewer_command


def test_live_view_binds_loopback_on_a_free_port_and_connects():
    command = viewer_command(binary="rerun")
    assert command[command.index("--bind") + 1] == "127.0.0.1"
    assert command[command.index("--port") + 1] == "auto"  # never the recorder's 9876
    assert command[-2:] == ["--connect", "rerun+http://127.0.0.1:9876/proxy"]


def test_file_view_binds_loopback_and_never_connects(tmp_path: Path):
    command = viewer_command([tmp_path / "a.rrd", tmp_path / "b.rrd"], binary="rerun")
    assert command[command.index("--bind") + 1] == "127.0.0.1" and command[command.index("--port") + 1] == "auto"
    assert "--connect" not in command and command[-2:] == [str(tmp_path / "a.rrd"), str(tmp_path / "b.rrd")]


def test_view_refuses_a_missing_file(tmp_path: Path):
    result = subprocess.run([sys.executable, "-m", "data_recorder", "view", str(tmp_path / "nope.rrd")], capture_output=True,
                            text=True, timeout=30)
    assert result.returncode == 1 and "no such recording" in result.stderr


def _listen_addresses(port: int) -> set[str]:
    found: set[str] = set()
    for table in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            lines = open(table).read().splitlines()[1:]
        except OSError:
            continue
        for line in lines:
            local, state = line.split()[1], line.split()[3]
            address, port_hex = local.rsplit(":", 1)
            if state == "0A" and int(port_hex, 16) == port:
                found.add(address)
    return found


@pytest.mark.skipif(not shutil.which("Xvfb"), reason="needs Xvfb for an invisible display")
def test_the_real_viewer_listens_on_loopback_only(tmp_path: Path):
    """Runs the real native viewer on a private, invisible X display and reads where its own gRPC server listens."""
    display = next(f":{n}" for n in range(140, 200) if not Path(f"/tmp/.X{n}-lock").exists())
    xvfb = subprocess.Popen(["Xvfb", display, "-screen", "0", "800x600x24", "-nolisten", "tcp"], stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL)
    log = tmp_path / "viewer.log"
    viewer = None
    try:
        time.sleep(1.0)
        with log.open("w") as out:
            viewer = subprocess.Popen(viewer_command(), stdout=out, stderr=subprocess.STDOUT, env={**os.environ, "DISPLAY": display})
        deadline = time.monotonic() + 20
        match = None
        while time.monotonic() < deadline and not match:
            match = re.search(r"Listening for gRPC connections on (\S+):(\d+)", re.sub(r"\x1b\[[0-9;]*m", "", log.read_text()))
            time.sleep(0.2)
        assert match, log.read_text()[-2000:]
        assert match.group(1) == "127.0.0.1", match.group(0)
        assert _listen_addresses(int(match.group(2))) <= {"0100007F"}
    finally:
        for process in (viewer, xvfb):
            if process is not None and process.poll() is None:
                process.terminate()
                process.wait(timeout=10)
