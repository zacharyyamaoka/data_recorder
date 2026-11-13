"""Acceptance tests for data_recorder — FROZEN (written before the build, 2026-11-13).

Builders must not edit this file or tests/rrd_oracle.py. If a test cannot pass, report FAIL with the reason.
Every assertion about an .rrd reads it with Rerun's own CLI (rrd_oracle), never with data_recorder code.
"""

from __future__ import annotations

import json
import math
import os
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np
import pytest

from rrd_oracle import rrd_columns, rrd_rows, rrd_verify


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _wait_for(predicate, timeout_s: float = 10.0, period_s: float = 0.05):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(period_s)
    return predicate()


def _utc(wall: float) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(wall)) + f".{int((wall % 1.0) * 1e3):03d}Z"


def _joint_state_doc(boards: dict[int, dict]) -> dict:
    now = time.time()
    return {"schema": "bam-joint-state/1", "stamp_utc": _utc(now), "source": "test (pid 1)",
            "boards": {str(can): {"board_rad": b["board_rad"], "qd": b.get("qd", 0.0), "mode": 10, "fault": b.get("fault", 0),
                                  "voltage": 36.5, "temp_c": 31.0, "stamp_utc": _utc(b["wall"])} for can, b in boards.items()}}


def _write_atomic(path: Path, document: dict) -> None:
    temp = path.with_name(f".{path.name}.tmp")
    temp.write_text(json.dumps(document))
    os.replace(temp, path)


HOMED = {"schema": "bam-homed/1", "stamp_utc": "2026-11-13T20:00:00Z",
         "joints": {"revolute_5": {"homed": True, "can_id": 17, "sign": -1, "zero_board_rad": 0.30, "joint_at_zero_rad": 0.0,
                                   "stops_board_rad": [0.30, 1.62], "source": "test"}}}


# ── the schema, offline (what a sim adapter does) ─────────────────────────────────────────────────


def test_offline_file_carries_the_one_schema(tmp_path: Path):
    from data_recorder import Recorder

    out = tmp_path / "run.rrd"
    with Recorder.to_file(out, domain="mujoco", episode="pick-0007") as rec:
        for step in range(10):
            rec.set_time(step * 0.01, step=step)
            rec.joints({"revolute_5": 0.1 * step, "revolute_3": -0.2}, kind="measured", velocities={"revolute_5": 1.0})
            rec.joints({"revolute_5": 0.1 * step + 0.01}, kind="command")
            rec.flag("collision", step == 4)
        rec.stage("approach")
        rec.stage("grasp")
        rec.event("hello", level="WARN")
        rec.fault("can_17", code=33, message="overcurrent")
        rec.image("overhead", np.zeros((48, 64, 3), dtype=np.uint8))
        rec.pose("tool", xyz=(0.1, 0.2, 0.3), quat_xyzw=(0.0, 0.0, 0.0, 1.0))

    rrd_verify(out)
    rows = rrd_rows(out)
    assert rows["/positions_deg/revolute_5/mujoco"] == 10
    assert rows["/positions_deg/revolute_3/mujoco"] == 10
    assert rows["/velocities_deg_s/revolute_5/mujoco"] == 10
    assert rows["/positions_deg/revolute_5/mujoco.command"] == 10
    assert rows["/flags/collision/mujoco"] == 10
    assert rows["/stage/mujoco"] == 2
    assert rows["/events/mujoco"] >= 2  # the WARN and the fault's ERROR line
    assert rows["/devices/can_17/fault/mujoco"] == 1
    assert rows["/devices/overhead/image/mujoco"] == 1
    assert any(path.startswith("/world/mujoco/tool") for path in rows)
    columns = rrd_columns(out)
    assert "StateChange:state" in columns["/stage/mujoco"]
    assert "StateChange:state" in columns["/flags/collision/mujoco"]
    assert any(c.startswith("Scalars:") for c in columns["/positions_deg/revolute_5/mujoco"])
    assert any(c.startswith("TextLog:") for c in columns["/events/mujoco"])


def test_none_and_non_finite_values_are_skipped(tmp_path: Path):
    from data_recorder import Recorder

    out = tmp_path / "skip.rrd"
    with Recorder.to_file(out, domain="real") as rec:
        rec.set_time(0.0)
        rec.joints({"a": None, "b": math.nan, "c": 1.0})
        rec.device("can_1", position=None, voltage=math.inf, temp_c=30.0)
    rows = rrd_rows(out)
    assert rows["/positions_deg/c/real"] == 1
    assert "/positions_deg/a/real" not in rows and "/positions_deg/b/real" not in rows
    assert rows["/devices/can_1/temp_c/real"] == 1
    assert "/devices/can_1/position_deg/real" not in rows and "/devices/can_1/voltage/real" not in rows


# ── the flight recorder: ring + triggers + low-rate ───────────────────────────────────────────────


def test_ring_dump_holds_only_the_last_seconds(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.sinks import RingSink

    ring = RingSink(seconds=60)
    rec = Recorder(domain="real", sinks=[ring])
    start = 1_763_000_000.0
    for second in range(300):  # 1 Hz for 5 minutes of wall time
        rec.set_time(wall=start + second)
        rec.device("can_17", position=float(second))
    path = ring.dump(tmp_path / "dump.rrd", reason="test")
    rec.close()
    rrd_verify(path)
    assert rrd_rows(path)["/devices/can_17/position_deg/real"] in (60, 61)


def test_fault_trigger_fires_on_rising_edges_only():
    from data_recorder import Recorder

    reasons: list[str] = []
    rec = Recorder(domain="real", sinks=[])
    rec.on_trigger(reasons.append)
    for code in (0, 0, 33, 33, 0, 7, None, 7):
        rec.device("can_17", fault=code)
    rec.close()
    assert len(reasons) == 2, reasons
    assert "can_17" in reasons[0] and "33" in reasons[0]
    assert "7" in reasons[1]


def test_lowrate_sink_decimates_samples_but_keeps_every_transition(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.sinks import LowRateSink

    low = LowRateSink(tmp_path / "low", rate_hz=2.0, image_rate_hz=0.2, rotate_s=3600, max_bytes=10**9)
    rec = Recorder(domain="real", sinks=[low])
    start = 1_763_000_000.0
    for index in range(1000):  # 100 Hz for 10 s
        rec.set_time(wall=start + index * 0.01)
        rec.device("can_17", position=float(index))
        if index % 200 == 0:
            rec.stage(f"s{index}")
    rec.close()
    files = sorted((tmp_path / "low").rglob("lowrate_*.rrd"))
    assert files, "no low-rate segment written"
    rows = sum((rrd_rows(f) for f in files), start=__import__("collections").Counter())
    assert 18 <= rows["/devices/can_17/position_deg/real"] <= 22
    assert rows["/stage/real"] == 5


def test_lowrate_sink_deletes_only_its_own_oldest_segments(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.sinks import LowRateSink

    folder = tmp_path / "low"
    folder.mkdir()
    foreign = folder / "keep_me.rrd"
    foreign.write_bytes(b"x" * 10_000)
    low = LowRateSink(folder, rate_hz=1000.0, image_rate_hz=1000.0, rotate_s=1.0, max_bytes=60_000)
    rec = Recorder(domain="real", sinks=[low])
    start = 1_763_000_000.0
    for index in range(4000):  # 40 s of wall time at 100 Hz -> ~40 one-second segments
        rec.set_time(wall=start + index * 0.01)
        rec.device("can_17", position=float(index), voltage=36.0, temp_c=30.0)
    rec.close()
    assert foreign.exists() and foreign.stat().st_size == 10_000
    segments = sorted(folder.rglob("lowrate_*.rrd"))
    assert segments, "every segment was deleted"
    assert len(segments) < 40, "nothing was rotated out"


# ── taps (passive inputs) ─────────────────────────────────────────────────────────────────────────


def test_joint_state_file_tap_logs_boards_and_homed_joints(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.taps import JointStateFileTap

    joints = tmp_path / "joints.json"
    homed = tmp_path / "homed.json"
    homed.write_text(json.dumps(HOMED))
    wall = time.time()
    _write_atomic(joints, _joint_state_doc({17: {"board_rad": 0.50, "wall": wall}, 14: {"board_rad": -0.25, "wall": wall}}))
    before = joints.read_bytes()
    out = tmp_path / "tap.rrd"
    rec = Recorder.to_file(out, domain="real")
    tap = JointStateFileTap(joints, homed=homed, recorder=rec)
    assert tap.poll_once() >= 2
    assert tap.poll_once() == 0  # same stamps: nothing new
    _write_atomic(joints, _joint_state_doc({17: {"board_rad": 0.60, "wall": wall + 0.05}, 14: {"board_rad": -0.25, "wall": wall}}))
    assert tap.poll_once() >= 1
    rec.close()
    rows = rrd_rows(out)
    assert rows["/devices/can_17/position_deg/real"] == 2
    assert rows["/devices/can_14/position_deg/real"] == 1  # board 14's stamp never changed
    assert rows["/positions_deg/revolute_5/real"] == 2  # CAN 17 is homed -> URDF joint
    assert not any(p.startswith("/positions_deg/") and "can_14" in p for p in rows)
    assert joints.read_bytes() != before  # (we rewrote it) — and the tap never wrote either file:
    assert json.loads(homed.read_text()) == HOMED


def test_joint_state_file_tap_survives_missing_and_garbage_files(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.taps import JointStateFileTap

    joints = tmp_path / "joints.json"
    rec = Recorder(domain="real", sinks=[])
    tap = JointStateFileTap(joints, homed=tmp_path / "missing.json", recorder=rec)
    assert tap.poll_once() == 0
    joints.write_text("{not json")
    assert tap.poll_once() == 0
    rec.close()


def test_tap_module_never_imports_rerun():
    code = "import sys, data_recorder.tap; assert 'rerun' not in sys.modules, 'tap pulled in rerun'"
    subprocess.run([sys.executable, "-c", code], check=True)


def test_publisher_never_raises_without_a_listener():
    from data_recorder.tap import Publisher

    publisher = Publisher(port=_free_udp_port())
    for _ in range(100):
        publisher.joints({"revolute_5": 0.1}, kind="command")
        publisher.device("can_17", position=0.3, fault=0)
        publisher.stage("x")
        publisher.event("y")
    publisher.close()


def test_udp_tap_round_trip_and_control(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.tap import Publisher
    from data_recorder.taps import UdpTap

    controls: list[dict] = []
    out = tmp_path / "udp.rrd"
    rec = Recorder.to_file(out, domain="real")
    port = _free_udp_port()
    tap = UdpTap(port=port, recorder=rec, on_control=controls.append)
    tap.start()
    try:
        publisher = Publisher(port=port)
        for index in range(20):
            publisher.joints({"revolute_5": 0.01 * index}, kind="command")
        publisher.device("can_17", position=0.3, i_q=0.2, fault=0)
        publisher.stage("homing:touch")
        publisher.flag("collision", True)
        publisher.event("warned", level="WARN")
        publisher.fault("can_17", code=33, message="overcurrent")
        publisher.dump("manual")
        assert _wait_for(lambda: controls, timeout_s=5.0), "control datagram never arrived"
        publisher.close()
    finally:
        tap.stop()
    rec.close()
    rows = rrd_rows(out)
    assert rows["/positions_deg/revolute_5/real.command"] == 20
    assert rows["/devices/can_17/i_q/real"] == 1
    assert rows["/stage/real"] == 1
    assert rows["/flags/collision/real"] == 1
    assert rows["/events/real"] >= 2
    assert controls[0]["op"] == "dump" and controls[0]["reason"] == "manual"


# ── discovery doc (RobotDx seam) ──────────────────────────────────────────────────────────────────


def _config_text(tmp_path: Path, *, joints: Path, udp_port: int, live: bool = False, grpc: int = 9876, web: int = 9090) -> str:
    return f"""
domain = "real"
rig = "test-rig"

[live]
enabled = {"true" if live else "false"}
grpc_port = {grpc}
web_port = {web}
memory_limit = "256MiB"

[ring]
seconds = 60
after_s = 0.5

[lowrate]
enabled = true
rate_hz = 2.0
image_rate_hz = 0.2
rotate_s = 3600
max_bytes = 1000000000

[output]
dir = "{tmp_path / 'out'}"
discovery = "{tmp_path / 'rerun.json'}"

[[tap]]
kind = "bam-joint-state"
path = "{joints}"
homed = "{tmp_path / 'homed.json'}"

[[tap]]
kind = "udp"
port = {udp_port}

[[device]]
name = "can_17"
key = "moteus:FDA81D29/can:17"
label = "claw (CAN 17)"

[[device]]
name = "overhead_d435"
key = "usb:8086:0b07:042222070792"
label = "RealSense D435 overhead"
"""


def test_discovery_doc_matches_the_robotdx_seam(tmp_path: Path):
    from data_recorder.config import load_config
    from data_recorder.discovery import build_discovery, write_discovery

    config_path = tmp_path / "rig.toml"
    config_path.write_text(_config_text(tmp_path, joints=tmp_path / "joints.json", udp_port=_free_udp_port()))
    config = load_config(config_path)
    now = 1_763_060_000.0
    doc = build_discovery(config, last_seen={"can_17": now - 0.5}, now=now)
    assert doc["schema"] == "rerun-discovery/1"
    assert doc["updated"] == now
    for key in ("viewer_url", "cell_url", "start_cmd", "rrd_dir"):
        assert isinstance(doc[key], str) and doc[key], key
    assert "rerun%2Bhttp" in doc["viewer_url"] or "rerun+http" in doc["viewer_url"]
    by_key = {d["key"]: d for d in doc["devices"]}
    claw = by_key["moteus:FDA81D29/can:17"]
    assert claw["label"] == "claw (CAN 17)" and claw["entity_root"] == "/devices/can_17"
    assert claw["live"] is True and claw["last_t"] == now - 0.5 and claw["url"]
    cam = by_key["usb:8086:0b07:042222070792"]
    assert cam["live"] is False and cam["last_t"] is None and cam["entity_root"] == "/devices/overhead_d435"
    target = tmp_path / "cache" / "rerun.json"
    write_discovery(doc, target)
    assert json.loads(target.read_text()) == doc
    assert [p.name for p in target.parent.iterdir()] == ["rerun.json"]  # atomic: no temp left behind


# ── the service, end to end (no live viewer) ──────────────────────────────────────────────────────


def test_service_dumps_the_ring_after_a_fault(tmp_path: Path):
    from data_recorder.config import load_config
    from data_recorder.service import Service

    joints = tmp_path / "joints.json"
    (tmp_path / "homed.json").write_text(json.dumps(HOMED))
    config_path = tmp_path / "rig.toml"
    config_path.write_text(_config_text(tmp_path, joints=joints, udp_port=_free_udp_port()))
    service = Service(load_config(config_path))
    service.start()
    try:
        wall = time.time()
        for index in range(10):
            _write_atomic(joints, _joint_state_doc({17: {"board_rad": 0.3 + 0.01 * index, "wall": wall + index * 0.05, "fault": 0}}))
            time.sleep(0.06)
        _write_atomic(joints, _joint_state_doc({17: {"board_rad": 0.5, "wall": wall + 0.6, "fault": 33}}))
        index_file = tmp_path / "out" / "dumps" / "index.jsonl"
        assert _wait_for(lambda: index_file.exists() and index_file.read_text().strip(), timeout_s=15.0), "no dump after a fault"
        assert _wait_for(lambda: (tmp_path / "rerun.json").exists(), timeout_s=5.0), "no discovery doc"
    finally:
        service.stop()
    entry = json.loads(index_file.read_text().strip().splitlines()[0])
    assert "fault" in entry["reason"] and "can_17" in entry["reason"]
    dump = Path(entry["path"])
    assert dump.exists() and dump.parent.parent == tmp_path / "out" / "dumps"
    rrd_verify(dump)
    rows = rrd_rows(dump)
    assert rows["/devices/can_17/position_deg/real"] >= 5
    assert rows["/devices/can_17/fault/real"] >= 1
    assert rows["/positions_deg/revolute_5/real"] >= 5
    doc = json.loads((tmp_path / "rerun.json").read_text())
    assert doc["schema"] == "rerun-discovery/1"


def test_service_dumps_on_demand_from_the_cli(tmp_path: Path):
    from data_recorder.config import load_config
    from data_recorder.service import Service

    joints = tmp_path / "joints.json"
    port = _free_udp_port()
    config_path = tmp_path / "rig.toml"
    config_path.write_text(_config_text(tmp_path, joints=joints, udp_port=port))
    service = Service(load_config(config_path))
    service.start()
    try:
        _write_atomic(joints, _joint_state_doc({17: {"board_rad": 0.3, "wall": time.time()}}))
        time.sleep(0.2)
        subprocess.run([sys.executable, "-m", "data_recorder", "dump", "--reason", "look here", "--port", str(port)], check=True,
                       timeout=30)
        index_file = tmp_path / "out" / "dumps" / "index.jsonl"
        assert _wait_for(lambda: index_file.exists() and "look here" in index_file.read_text(), timeout_s=15.0)
    finally:
        service.stop()


# ── live: the same viewer, served (no browser, no window) ─────────────────────────────────────────


def test_live_sink_serves_grpc_and_the_web_viewer():
    from data_recorder import Recorder
    from data_recorder.sinks import LiveSink

    grpc, web = _free_port(), _free_port()
    live = LiveSink(grpc_port=grpc, web_port=web, memory_limit="64MiB")
    rec = Recorder(domain="real", sinks=[live])
    try:
        rec.device("can_17", position=0.3)
        assert live.viewer_url.startswith(f"http://127.0.0.1:{web}/")
        assert f"127.0.0.1%3A{grpc}" in live.viewer_url or f"127.0.0.1:{grpc}" in live.viewer_url
        body = _wait_for(lambda: _http_ok(f"http://127.0.0.1:{web}/"), timeout_s=10.0)
        assert body, "web viewer did not answer"
        with socket.create_connection(("127.0.0.1", grpc), timeout=5.0):
            pass
    finally:
        rec.close()


def _http_ok(url: str) -> bool:
    try:
        with urllib.request.urlopen(url, timeout=2.0) as response:
            return response.status == 200
    except OSError:
        return False
