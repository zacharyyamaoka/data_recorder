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
    assert command[-2:] == ["--connect", "rerun+http://127.0.0.1:9877/proxy"]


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


RERUN_DEFAULT_PORT = 9876  # where a bare `rerun` looks for "another viewer"


def test_the_live_recorder_is_never_on_rerun_s_default_port():
    """WHY: at 20:58Z a bare `rerun file.rrd` found the live server on 9876 and streamed the replay into it, invisibly."""
    from data_recorder.config import load_config

    config = load_config(Path(__file__).resolve().parents[1] / "rigs" / "bam_arm.toml")
    assert config.live.grpc_port != RERUN_DEFAULT_PORT
    from data_recorder.config import LiveConfig

    assert LiveConfig().grpc_port != RERUN_DEFAULT_PORT


def test_view_reads_the_live_url_from_the_discovery_doc(tmp_path: Path):
    import json

    from data_recorder.viewer import DEFAULT_LIVE_URL, live_url

    doc = tmp_path / "rerun.json"
    doc.write_text(json.dumps({"cell_url": "http://127.0.0.1:9090/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A9123%2Fproxy"}))
    assert live_url(doc) == "rerun+http://127.0.0.1:9123/proxy"
    assert live_url(tmp_path / "missing.json") == DEFAULT_LIVE_URL


def test_a_udp_device_with_fault_102_in_mode_10_is_a_limiter_not_a_fault(tmp_path: Path):
    import socket as _socket

    from data_recorder import Recorder
    from data_recorder.tap import Publisher
    from data_recorder.taps import UdpTap

    with _socket.socket(_socket.AF_INET, _socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    reasons: list[str] = []
    rec = Recorder(domain="real", sinks=[], blueprint=False)
    rec.on_trigger(reasons.append)
    tap = UdpTap(port=port, recorder=rec, on_control=lambda message: None)
    tap.start()
    try:
        publisher = Publisher(port=port)
        publisher.device("can_14", position=0.1, fault=0, mode=10)
        publisher.device("can_14", position=0.1, fault=102, mode=10)
        publisher.device("can_14", position=0.1, fault=33, mode=1)
        publisher.dump("sync")
        time.sleep(1.0)
        publisher.close()
    finally:
        tap.stop()
        rec.close()
    assert len(reasons) == 1 and "33" in reasons[0], reasons


def _port_in_use(port: int) -> bool:
    return bool(_listen_addresses(port))


@pytest.mark.skipif(not shutil.which("Xvfb"), reason="needs Xvfb for an invisible display")
def test_with_the_live_server_up_a_bare_rerun_opens_its_own_viewer(tmp_path: Path):
    """The structural fix: the live server is off 9876, so a bare `rerun some.rrd` starts its own viewer and never streams
    into the recorder. Skipped if something already holds 9876 (a viewer of Zach's), so the test can never push into it."""
    if _port_in_use(RERUN_DEFAULT_PORT):
        pytest.skip("port 9876 is in use on this machine; a bare rerun would hand its data to that viewer")
    from data_recorder import Recorder
    from data_recorder.config import LiveConfig
    from data_recorder.sinks import FileSink, LiveSink
    from data_recorder.viewer import rerun_binary

    sample = tmp_path / "sample.rrd"
    with Recorder.to_file(sample, domain="sim") as rec:
        rec.joints({"revolute_11": 0.1})
    live = LiveSink(grpc_port=_free_tcp_port(), web_port=_free_tcp_port(), memory_limit="64MiB")
    assert live.grpc_port != RERUN_DEFAULT_PORT and LiveConfig().grpc_port != RERUN_DEFAULT_PORT
    display = next(f":{n}" for n in range(140, 200) if not Path(f"/tmp/.X{n}-lock").exists())
    xvfb = subprocess.Popen(["Xvfb", display, "-screen", "0", "800x600x24", "-nolisten", "tcp"], stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL)
    log = tmp_path / "bare.log"
    bare = None
    try:
        time.sleep(1.0)
        with log.open("w") as out:
            bare = subprocess.Popen([rerun_binary(), str(sample)], stdout=out, stderr=subprocess.STDOUT,
                                    env={**os.environ, "DISPLAY": display})
        deadline, text = time.monotonic() + 20, ""
        while time.monotonic() < deadline and "Listening for gRPC" not in text and "already running" not in text:
            time.sleep(0.2)
            text = re.sub(r"\x1b\[[0-9;]*m", "", log.read_text())
        assert "already running" not in text, text[-1500:]
        match = re.search(r"Listening for gRPC connections on \S+:(\d+)", text)
        assert match and int(match.group(1)) != live.grpc_port, text[-1500:]
    finally:
        for process in (bare, xvfb):
            if process is not None and process.poll() is None:
                process.terminate()
                process.wait(timeout=10)
        live.close()


def _free_tcp_port() -> int:
    import socket as _socket

    with _socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def test_a_file_export_is_atomic_readers_see_old_or_new_never_partial(tmp_path: Path):
    """WHY: an in-place re-export truncated wrist_ab.rrd while Zach had it open (2026-11-13)."""
    from data_recorder import Recorder
    from data_recorder.viewer import check_recording

    out = tmp_path / "run.rrd"
    with Recorder.to_file(out, domain="sim") as rec:
        rec.joints({"revolute_11": 0.1})
    old = out.read_bytes()
    assert check_recording(out) is None
    rec = Recorder.to_file(out, domain="sim")  # a re-export in progress
    for k in range(2000):
        rec.set_time(k * 0.01)
        rec.joints({"revolute_11": 0.001 * k})
    assert out.read_bytes() == old  # mid-export, the published file is still the old complete one
    assert check_recording(out) is None
    rec.close()
    assert out.read_bytes() != old and check_recording(out) is None
    assert not list(tmp_path.glob(".run.rrd.*.tmp"))  # no temp left behind


def test_view_names_a_truncated_file_instead_of_opening_a_blank_viewer(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.viewer import check_recording

    good = tmp_path / "good.rrd"
    with Recorder.to_file(good, domain="sim") as rec:
        for k in range(500):
            rec.set_time(k * 0.01)
            rec.joints({"revolute_11": 0.001 * k})
    bad = tmp_path / "bad.rrd"
    bad.write_bytes(good.read_bytes()[: len(good.read_bytes()) // 3])
    problem = check_recording(bad)
    assert problem and "bad.rrd" in problem
    result = subprocess.run([sys.executable, "-m", "data_recorder", "view", str(good), str(bad)], capture_output=True, text=True,
                            timeout=60)
    assert result.returncode == 1 and "bad.rrd" in result.stderr
