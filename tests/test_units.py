"""Unit tests beside the frozen acceptance file: the edges the acceptance tests do not pin."""

from __future__ import annotations

import json
import socket
import time
from pathlib import Path

import pytest

from rrd_oracle import rrd_rows

ROOT = Path(__file__).resolve().parents[1]


def test_config_refuses_unknown_keys_by_name(tmp_path: Path):
    from data_recorder.config import ConfigError, load_config

    for text, name in [('domian = "real"\n', "domian"), ("[ring]\nsecond = 3\n", "second"),
                       ('[[tap]]\nkind = "udp"\nprot = 1\n', "prot"), ('[[device]]\nname = "a"\nkey = "k"\nlable = "x"\n', "lable"),
                       ('[[tap]]\nkind = "serial"\n', "serial")]:
        path = tmp_path / "bad.toml"
        path.write_text(text)
        with pytest.raises(ConfigError, match=name):
            load_config(path)


def test_config_defaults_and_tilde(tmp_path: Path):
    from data_recorder.config import load_config

    path = tmp_path / "min.toml"
    path.write_text('[output]\ndir = "~/somewhere"\n')
    config = load_config(path)
    assert config.domain == "real" and config.live.grpc_port == 9877 and config.ring.seconds == 300
    assert config.lowrate.max_bytes == 5368709120 and config.taps == ()
    assert "~" not in str(config.output.dir) and config.output.dir.name == "somewhere"


def test_the_real_rig_config_loads():
    from data_recorder.config import load_config

    config = load_config(ROOT / "rigs" / "bam_arm.toml")
    assert config.rig == "bam-arm" and config.live.web_port == 9090 and config.ring.after_s == 5.0
    assert [tap.kind for tap in config.taps] == ["box-joint-state", "udp", "udp", "jpeg-file", "jpeg-file", "jpeg-file"]
    assert [tap.camera for tap in config.taps if tap.kind == "jpeg-file"] == ["side_d435", "overhead_d435", "obsbot"]
    assert {d.name for d in config.devices} >= {"can_11", "can_13", "can_17", "overhead_d435", "side_d435", "wrist_d405", "obsbot"}
    assert all("UNKNOWN" not in d.key for d in config.devices)
    assert all("~" not in str(tap.path) for tap in config.taps if tap.path)


def test_entity_names_go_through_path_part():
    from data_recorder import schema

    assert schema.joint_path("positions", "a/b c", "real", "command") == "/positions_deg/a_b_c/real.command"
    assert schema.device_path("can 17", "i_q", "real") == "/devices/can_17/i_q/real"


def test_set_time_with_only_wall_counts_from_the_first_wall(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.sinks import Record, Sink

    class Collect(Sink):
        def __init__(self):
            self.records: list[Record] = []

        def write(self, record):
            self.records.append(record)

    sink = Collect()
    rec = Recorder(domain="real", sinks=[sink])
    rec.set_time(wall=1000.0)
    rec.stage("a")
    rec.set_time(wall=1002.5)
    rec.stage("b")
    rec.set_time(0.25, step=3)
    rec.stage("c")
    rec.close()
    stages = [r for r in sink.records if r.entity == "/stage/real"]
    assert [(r.t, r.wall, r.step) for r in stages] == [(0.0, 1000.0, None), (2.5, 1002.5, None), (0.25, None, 3)]


def test_skip_counters_and_a_failing_sink_never_raise():
    from data_recorder import Recorder
    from data_recorder.sinks import Sink

    class Broken(Sink):
        def write(self, record):
            raise RuntimeError("disk gone")

    rec = Recorder(domain="real", sinks=[Broken()])
    rec.joints({"a": float("nan"), "b": "text", "c": 1.0})
    rec.close()
    assert rec.stats["skipped_non_finite"] == 1 and rec.stats["skipped_invalid"] == 1 and rec.stats["sink_errors"] > 0


def test_ring_dump_keeps_the_blueprint_and_original_timelines(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.sinks import RingSink

    ring = RingSink(seconds=5)
    rec = Recorder(domain="real", sinks=[ring])
    for second in range(100):
        rec.set_time(wall=1_763_000_000.0 + second)
        rec.joints({"revolute_5": float(second)})
    path = ring.dump(tmp_path / "d.rrd", reason="unit")
    rec.close()
    rows = rrd_rows(path)
    assert rows["/positions_deg/revolute_5/real"] in (5, 6)
    assert any(entity.startswith("/viewport") for entity in rows), "the blueprint must survive in a dump"
    assert ring.last_dump["records"] in (5, 6)


def test_lowrate_never_deletes_the_open_segment(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.sinks import LowRateSink

    low = LowRateSink(tmp_path, rate_hz=1000.0, rotate_s=1.0, max_bytes=1)  # a budget nothing can meet
    rec = Recorder(domain="real", sinks=[low])
    for index in range(500):
        rec.set_time(wall=1_763_000_000.0 + index * 0.01)
        rec.device("can_17", position=float(index))
    assert list(tmp_path.glob("lowrate_*.rrd")), "the segment being written was deleted"
    rec.close()


def _rows_per_chunk(path: Path) -> dict[str, list[int]]:
    """Rows of every chunk in `path`, per entity, as Rerun's own `rerun rrd print` lists them (reads a still-open or
    killed file too: it needs no footer)."""
    import subprocess

    import rrd_oracle

    printed = subprocess.run([rrd_oracle._rerun_cli(), "rrd", "print", str(path)], check=True, capture_output=True, text=True).stdout
    chunks: dict[str, list[int]] = {}
    for line in printed.splitlines():
        match = rrd_oracle._CHUNK.match(line.strip())
        if match:
            chunks.setdefault(match.group(2), []).append(int(match.group(1)))
    return chunks


CAN_17_POSITION = "/devices/can_17/position_deg/real"


def test_lowrate_writes_many_rows_per_chunk(tmp_path: Path):
    """Six samples of one entity spread over 1.5 s of real time (longer than Rerun's default 0.2 s batcher tick, as the
    2 Hz low tier always is) must land in ONE chunk: one chunk per row is what made an hour 330-720 MB."""
    from data_recorder import Recorder
    from data_recorder.sinks import LowRateSink

    low = LowRateSink(tmp_path, rate_hz=1000.0, rotate_s=3600.0)
    rec = Recorder(domain="real", sinks=[low])
    for index in range(6):
        rec.set_time(wall=1_763_000_000.0 + index * 0.3)
        rec.device("can_17", position=float(index))
        time.sleep(0.3)
    rec.close()  # nothing waits for the tick: close() flushes what is pending
    (segment,) = tmp_path.glob("lowrate_*.rrd")
    assert _rows_per_chunk(segment)[CAN_17_POSITION] == [6]


def test_only_the_lowrate_stream_gets_the_long_batcher_tick(tmp_path: Path, monkeypatch):
    """The live view, the ring's dump and a plain file keep Rerun's default batcher (0.2 s): each sink builds its own
    RecordingStream, and only LowRateSink hands one a batcher config."""
    import datetime

    import rerun as rr

    from data_recorder import sinks

    batcher_configs: list = []
    real_stream = rr.RecordingStream

    def recording_stream(*args, **kwargs):
        batcher_configs.append(kwargs.get("batcher_config"))
        return real_stream(*args, **kwargs)

    monkeypatch.setattr(sinks.rr, "RecordingStream", recording_stream)

    monkeypatch.setattr(sinks, "_start_rerun_server", lambda *args, **kwargs: None)  # no viewer server in a unit test
    monkeypatch.setattr(sinks, "_stop", lambda server: None)
    live = sinks.LiveSink(grpc_port=_free_port(), web_port=_free_port())
    live._writer.stream.disconnect()  # nothing listens; do not wait on a flush to nowhere
    assert batcher_configs == [None], "the live stream must keep Rerun's default batcher (0.2 s tick)"
    assert rr.ChunkBatcherConfig.DEFAULT().flush_tick == datetime.timedelta(seconds=0.2)

    batcher_configs.clear()
    ring = sinks.RingSink(seconds=5)
    ring.dump(tmp_path / "dump.rrd", reason="unit")
    sinks.FileSink(tmp_path / "file.rrd").close()
    assert batcher_configs == [None, None], "dumps and plain files keep the default batcher too"

    batcher_configs.clear()
    low = sinks.LowRateSink(tmp_path / "low", rate_hz=1000.0)
    low.write(sinks.Record(wall=1_763_000_000.0, t=0.0, step=None, entity="/x", archetype=rr.Scalars(1.0)))
    low.close()
    (lowrate_config,) = batcher_configs
    assert lowrate_config.flush_tick == datetime.timedelta(seconds=sinks.LOWRATE_FLUSH_S)
    assert sinks.LOWRATE_FLUSH_S >= 10.0


def _free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def test_lowrate_rotation_and_close_lose_no_row(tmp_path: Path):
    """Rows still waiting in the batcher when a segment rotates or the sink closes are written, not dropped."""
    from data_recorder import Recorder
    from data_recorder.sinks import LowRateSink

    low = LowRateSink(tmp_path, rate_hz=1000.0, rotate_s=1.0)
    rec = Recorder(domain="real", sinks=[low])
    for index in range(350):  # 3.5 s of record time in a few ms of real time: every row is pending at each rotation
        rec.set_time(wall=1_763_000_000.0 + index * 0.01)
        rec.device("can_17", position=float(index))
    rec.close()
    segments = sorted(tmp_path.glob("lowrate_*.rrd"))
    assert len(segments) == 4
    rows = [sum(_rows_per_chunk(segment)[CAN_17_POSITION]) for segment in segments]
    assert rows == [100, 100, 100, 50]


@pytest.mark.parametrize(("tick_s", "rate_hz", "killed_after_s"), [
    # the SHIPPED tick, killed just short of two ticks into the segment: where Rerun's own batcher has written nothing yet
    pytest.param(None, 5.0, 19.5, id="shipped tick, in the segment's first two"),
    # steady state, on a 1 s tick so it is quick: three ticks in
    pytest.param(1.0, 20.0, 3.5, id="1 s tick, steady state"),
])
def test_a_killed_lowrate_recorder_loses_at_most_one_tick_from_its_first_second_on(tmp_path: Path, tick_s, rate_hz, killed_after_s):
    """kill -9 (or a power cut) loses what has not reached the disk: at most ONE tick of the low-rate log, never the file,
    and at most 10 s as shipped. A real process, killed with SIGKILL and no close().

    WHY the first case exists: Rerun's batcher writes for the first time TWO ticks after a stream opens (measured
    2026-12-08: a 30 s tick killed at 47 s lost 45.5 s), and a segment opens every hour and at every service start. The
    sink's own flush, one tick after the last, closes that hole; the long tick alone would lose every row here."""
    import os
    import subprocess
    import sys

    from data_recorder import sinks

    tick = sinks.LOWRATE_FLUSH_S if tick_s is None else tick_s
    rows = int(rate_hz * killed_after_s)
    script = f"""
import os, signal, time
from data_recorder import Recorder, sinks
if {tick_s!r} is not None:
    sinks.LOWRATE_FLUSH_S = {tick_s!r}
rec = Recorder(domain="real", sinks=[sinks.LowRateSink({str(tmp_path)!r}, rate_hz=1000.0)])
for index in range({rows}):
    rec.set_time(wall=1_763_000_000.0 + index / {rate_hz})
    rec.device("can_17", position=float(index))
    time.sleep(1.0 / {rate_hz})
os.kill(os.getpid(), signal.SIGKILL)
"""
    import data_recorder

    source = str(Path(data_recorder.__file__).parent.parent)  # the child must run THIS checkout's sinks.py
    killed = subprocess.run([sys.executable, "-c", script], env={**os.environ, "PYTHONPATH": source}, capture_output=True, text=True,
                            timeout=120)
    assert killed.returncode == -9, killed.stderr
    (segment,) = tmp_path.glob("lowrate_*.rrd")
    written = sum(_rows_per_chunk(segment).get(CAN_17_POSITION, []))  # also proves the killed file still reads
    lost_s = (rows - written) / rate_hz
    # WHY + 0.5 s: sleep() overshoots, and the flush is made on the first row after the tick is up
    assert 0 <= lost_s <= tick + 0.5, f"{lost_s:.1f} s of rows lost of {killed_after_s} s logged; one tick is {tick:g} s"
    assert sinks.LOWRATE_FLUSH_S <= 10.0, "a flight recorder loses little: the shipped tick is at most 10 s"


def test_the_sinks_own_flush_does_not_cut_the_chunks_smaller_than_a_tick(tmp_path: Path, monkeypatch):
    """The flush that bounds a kill's loss must not undo the batching: over 3.5 ticks, about one chunk per tick, not two."""
    from data_recorder import Recorder, sinks

    monkeypatch.setattr(sinks, "LOWRATE_FLUSH_S", 1.0)
    low = sinks.LowRateSink(tmp_path, rate_hz=1000.0)
    rec = Recorder(domain="real", sinks=[low])
    for index in range(35):
        rec.set_time(wall=1_763_000_000.0 + index * 0.1)
        rec.device("can_17", position=float(index))
        time.sleep(0.1)
    rec.close()
    (segment,) = tmp_path.glob("lowrate_*.rrd")
    chunks = _rows_per_chunk(segment)[CAN_17_POSITION]
    assert sum(chunks) == 35 and len(chunks) <= 5, chunks


def test_publisher_writes_the_wire_format():
    from data_recorder.tap import Publisher

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener:
        listener.bind(("127.0.0.1", 0))
        listener.settimeout(2.0)
        publisher = Publisher(port=listener.getsockname()[1])
        publisher.joints({"revolute_5": 0.1}, kind="command")
        publisher.dump("why")
        first, second = json.loads(listener.recv(65535)), json.loads(listener.recv(65535))
        publisher.close()
    assert first["v"] == 1 and first["stream"] == "joints" and first["kind"] == "command" and first["positions"] == {"revolute_5": 0.1}
    assert isinstance(first["wall"], float)
    assert second == {"v": 1, "stream": "control", "op": "dump", "reason": "why"}


def test_udp_tap_counts_garbage_and_unknown_streams(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.taps import UdpTap

    rec = Recorder(domain="real", sinks=[])
    tap = UdpTap(port=0, recorder=rec)
    tap.handle(b"not json")
    tap.handle(json.dumps({"v": 2, "stream": "stage", "name": "x"}).encode())
    tap.handle(json.dumps({"v": 1, "stream": "teleport", "wall": 1.0}).encode())
    tap.handle(json.dumps({"v": 1, "stream": "device", "device": "can_1", "fields": {"name": 1.0}}).encode())
    rec.close()
    assert tap.stats["bad"] == 2 and tap.stats["unknown_stream"] == 1 and tap.stats["errors"] == 0


def test_joint_state_tap_skips_a_stale_first_sight(tmp_path: Path):
    from data_recorder import Recorder
    from data_recorder.taps import JointStateFileTap

    old = time.strftime("%Y-%m-%dT%H:%M:%S.000Z", time.gmtime(time.time() - 3600))
    joints = tmp_path / "joints.json"
    joints.write_text(json.dumps({"schema": "bam-joint-state/1", "stamp_utc": old, "boards": {
        "17": {"board_rad": 0.5, "qd": 0.0, "mode": 10, "fault": 0, "voltage": 36.0, "temp_c": 30.0, "stamp_utc": old}}}))
    rec = Recorder(domain="real", sinks=[])
    tap = JointStateFileTap(joints, recorder=rec)
    assert tap.poll_once() == 0 and tap.stats["stale_skipped"] == 1
    rec.close()


def test_jpeg_tap_logs_a_new_frame_once_and_skips_a_torn_one(tmp_path: Path):
    import os

    from data_recorder import Recorder
    from data_recorder.taps import JpegFileTap

    frame = tmp_path / "cam.jpg"
    rec = Recorder.to_file(tmp_path / "cam.rrd", domain="real")
    tap = JpegFileTap(frame, "obsbot", rec)
    assert tap.poll_once() == 0  # no file yet
    frame.write_bytes(b"\xff\xd8 torn")
    assert tap.poll_once() == 0 and tap.stats["invalid"] == 1
    frame.write_bytes(b"\xff\xd8" + b"\x00" * 100 + b"\xff\xd9")
    os.utime(frame, ns=(time.time_ns(), time.time_ns() + 5_000_000))
    assert tap.poll_once() == 1
    assert tap.poll_once() == 0
    rec.close()


def test_cli_status_reads_the_discovery_doc(tmp_path: Path, capsys):
    from data_recorder import cli
    from data_recorder.config import load_config
    from data_recorder.discovery import build_discovery, write_discovery

    config = load_config(ROOT / "rigs" / "bam_arm.toml")
    now = time.time()
    doc = build_discovery(config, {"can_17": now}, now)
    doc["rrd_dir"] = str(tmp_path / "dumps")
    (tmp_path / "dumps").mkdir()
    (tmp_path / "dumps" / "index.jsonl").write_text(json.dumps({"path": "/x.rrd", "reason": "fault can_17 code 33", "wall": now, "seconds": 9.0}) + "\n")
    write_discovery(doc, tmp_path / "rerun.json")
    assert cli.main(["status", "--discovery", str(tmp_path / "rerun.json")]) == 0
    out = capsys.readouterr().out
    assert "FRESH" in out and "claw · revolute_5 (CAN 17)" in out and "fault can_17 code 33" in out
    assert cli.main(["status", "--discovery", str(tmp_path / "missing.json")]) == 1


def test_encoded_images_log_as_images(tmp_path: Path):
    import io

    import numpy as np
    from PIL import Image

    from data_recorder import Recorder

    frames = {}
    for fmt in ("JPEG", "PNG"):
        buffer = io.BytesIO()
        Image.fromarray(np.full((8, 8, 3), 90, dtype=np.uint8)).save(buffer, fmt)
        frames[fmt] = buffer.getvalue()
    out = tmp_path / "img.rrd"
    with Recorder.to_file(out, domain="real") as rec:
        rec.image("obsbot", frames["JPEG"])
        rec.image("obsbot", frames["PNG"])
    assert rrd_rows(out)["/devices/obsbot/image/real"] == 2


def _listen_addresses(port: int) -> set[str]:
    """Local addresses LISTENing on `port`, from /proc/net/tcp{,6} (hex, little-endian for IPv4)."""
    found: set[str] = set()
    for table in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            lines = open(table).read().splitlines()[1:]
        except OSError:
            continue
        for line in lines:
            fields = line.split()
            local, state = fields[1], fields[3]
            address, port_hex = local.rsplit(":", 1)
            if state == "0A" and int(port_hex, 16) == port:
                found.add(address)
    return found


def test_live_sink_listens_on_loopback_only():
    """WHY: Rerun 0.40's SDK servers bind 0.0.0.0; the live rig must not be on the LAN (docs/CONTRACT.md)."""
    import socket as _socket

    from data_recorder import Recorder
    from data_recorder.sinks import LiveSink

    def free() -> int:
        with _socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            return sock.getsockname()[1]

    grpc, web = free(), free()
    live = LiveSink(grpc_port=grpc, web_port=web, memory_limit="64MiB")
    rec = Recorder(domain="real", sinks=[live])
    try:
        rec.device("can_17", position=0.3)
        for port in (grpc, web):
            addresses = _listen_addresses(port)
            assert addresses, f"nothing listens on {port}"
            assert addresses <= {"0100007F", "00000000000000000000000001000000"}, (port, addresses)
    finally:
        rec.close()
    assert not _listen_addresses(grpc) and not _listen_addresses(web), "the rerun server outlived close()"


def test_no_angular_series_is_logged_without_its_degree_unit():
    """Zach's rule (2026-11-13): every angle shown in Rerun is in degrees, with the unit in the path and the legend."""
    import math

    from data_recorder import Recorder
    from data_recorder.sinks import Sink

    class Capture(Sink):
        def __init__(self) -> None:
            self.records = []

        def write(self, record) -> None:
            self.records.append(record)

    capture = Capture()
    rec = Recorder(domain="kin", sinks=[capture], blueprint=False)
    rec.joints({"revolute_14": math.pi / 2}, kind="target", velocities={"revolute_14": 1.0}, tracking_errors={"revolute_14": 0.01})
    rec.device("can_15", position=math.pi, velocity=0.5, i_q=0.2, temp_c=30.0)
    rec.close()
    entities = {r.entity.lstrip("/") for r in capture.records}
    angular_roots = ("positions", "velocities", "tracking_errors")
    for entity in entities:
        first = entity.split("/")[0]
        if first in angular_roots:
            raise AssertionError(f"angular series without a unit: {entity}")
        if entity.startswith("devices/") and entity.split("/")[2] in ("position", "velocity"):
            raise AssertionError(f"angular device field without a unit: {entity}")
    values = {r.entity.lstrip("/"): r.archetype for r in capture.records if type(r.archetype).__name__ == "Scalars"}
    assert float(values["positions_deg/revolute_14/kin.target"].scalars.as_arrow_array()[0].as_py()) == 90.0
    assert float(values["devices/can_15/position_deg/kin"].scalars.as_arrow_array()[0].as_py()) == 180.0
    names = {entity.lstrip("/"): name for entity, name in rec._names.items()}
    assert names["positions_deg/revolute_14/kin.target"] == "W2 kin.target [deg]"
    assert names["tracking_errors_deg/revolute_14/kin.target"].endswith("[deg]")
    assert names["devices/can_15/i_q/kin"].endswith("[A]")
