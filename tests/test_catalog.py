"""Find: the catalog over recorder dumps, low-rate segments and run/1.x folders, and robot-view's plan and route.

Synthetic fixtures carry the oracle (every span is written down before the catalog reads it); the last tests read the real
archive and skip where it is absent.
"""

from __future__ import annotations

import json
import os
import subprocess
from datetime import datetime, timezone
from pathlib import Path

import pytest

from data_recorder import catalog, robot_view
from data_recorder.catalog import RecorderSource, RobotSpec

T0 = 1_796_000_000.0  # 2026-11-29T...Z, an arbitrary epoch anchor


def utc(t: float) -> str:
    return datetime.fromtimestamp(t, timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def make_recorder(root: Path) -> RecorderSource:
    (root / "lowrate").mkdir(parents=True)
    for start, closed in ((T0, T0 + 3600), (T0 + 3600, T0 + 5000)):
        path = root / "lowrate" / f"lowrate_{utc(start)}.rrd"
        path.write_bytes(b"x" * 10)
        os.utime(path, (closed, closed))
    day = root / "dumps" / "2026-11-29"
    day.mkdir(parents=True)
    rows = [("dump_a_fault-can-14-code-33.rrd", "fault can_14 code 33", T0 + 1000, 300.0),
            ("dump_b_look-here.rrd", "look here", T0 + 2000, 120.0),
            ("dump_c_fault-can-12-code-37.rrd", "fault can_12 code 37", T0 + 1500, 300.0)]
    with (root / "dumps" / "index.jsonl").open("w") as index:
        for name, reason, wall, seconds in rows:
            (day / name).write_bytes(b"rrd")
            # a dump pulled from another machine: its index keeps that machine's absolute path
            index.write(json.dumps({"path": f"/elsewhere/dumps/2026-11-29/{name}", "reason": reason, "wall": wall, "seconds": seconds}) + "\n")
    extra = day / "dump_999999_copied-in.rrd"
    extra.write_bytes(b"rrd")
    os.utime(extra, (T0 + 4000, T0 + 4000))
    return RecorderSource("bench", root)


def make_run(root: Path, run_id: str, *, start: float, chunk_end: float, ended: float, backend: str = "real",
             deployment: str | None = "bam_fb_v2", robot: str | None = "Robot3.FiveBar_CrabClaw", kind: str = "evidence",
             events: list[dict] | None = None) -> Path:
    folder = root / "2026-11-29" / run_id
    folder.mkdir(parents=True)
    iso = lambda t: datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.000Z")  # noqa: E731
    manifest = {"schema": "run/1", "run_id": run_id, "name": f"run {run_id}", "kind": kind, "deployment": deployment, "robot": robot,
                "backend": backend, "started_utc": iso(start), "ended_utc": iso(ended), "clock": "epoch", "t0_epoch": start,
                "files": [{"path": "run.0001.mcap", "t_start": start + 1, "t_end": chunk_end, "topics": {"/servo/state": 10}},
                          {"path": "events.jsonl", "format": "jsonl"}]}
    (folder / "run.json").write_text(json.dumps(manifest))
    (folder / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events or []))
    return folder


@pytest.fixture
def world(tmp_path: Path, monkeypatch):
    monkeypatch.setattr(catalog, "CACHE", tmp_path / "cache")
    recorder = make_recorder(tmp_path / "recorder")
    runs_root = tmp_path / "runs"
    make_run(runs_root, "R1", start=T0 + 900, chunk_end=T0 + 1100, ended=T0 + 900 + 6 * 86400,  # converted later: ended_utc lies
             events=[{"name": "pick", "start": T0 + 950, "end": T0 + 960, "fields": {"outcome": "fail"}},
                     {"name": "stage", "start": 20.0, "end": 25.0, "fields": {"stage": "approach"}}])  # run-relative (pre run/1.2)
    make_run(runs_root, "S1", start=T0 + 100, chunk_end=T0 + 200, ended=T0 + 200, backend="mujoco", robot="Robot1.UR5e_2F85",
             deployment=None, kind="sim")
    spec = RobotSpec("arm", "test arm", (recorder,), ({"deployment": "bam_fb_v2", "backend": "real"},))
    runs = catalog.run_summaries([runs_root])
    return spec, runs, runs_root


def test_lowrate_segments_span_from_their_name_to_the_next_one(world):
    spec, runs, _ = world
    items = catalog.lowrate_items("arm", spec.recorders[0])
    assert [(i.start, i.end) for i in items] == [(T0, T0 + 3600), (T0 + 3600, T0 + 5000)]


def test_dumps_span_their_ring_before_the_write_and_are_found_where_they_landed(world):
    spec, _, _ = world
    dumps = {i.label: i for i in catalog.dump_items("arm", spec.recorders[0])}
    fault = dumps["fault can_14 code 33"]
    assert (fault.start, fault.end) == (T0 + 700, T0 + 1000) and fault.extra["fault"]
    assert fault.path.exists() and "elsewhere" not in str(fault.path)  # relocated beside the index
    assert not dumps["look here"].extra["fault"]
    assert dumps["copied in"].extra.get("unindexed") and dumps["copied in"].end == T0 + 4000


def test_a_run_ends_at_its_last_chunk_not_at_a_later_conversion(world):
    _, runs, _ = world
    run = next(r for r in runs if r["run_id"] == "R1")
    assert run["end"] == T0 + 1100  # ended_utc says six days later


def test_runs_map_to_one_robot_id_and_sims_stay_apart(world):
    spec, runs, _ = world
    assert {r["run_id"]: catalog.robot_of_run(r, (spec,)) for r in runs} == {"R1": "arm", "S1": "sim:Robot1.UR5e_2F85"}
    summaries = {s.id: s for s in catalog.robots((spec,), runs)}
    assert summaries["arm"].counts == {"lowrate": 2, "dump": 4, "run": 1}
    assert summaries["sim:Robot1.UR5e_2F85"].counts == {"run": 1}


def test_timeline_answers_what_happened_between_t0_and_t1(world):
    spec, runs, _ = world
    items = catalog.timeline("arm", T0 + 950, T0 + 1050, specs=(spec,), runs=runs)
    assert [(i.kind, i.id) for i in items] == [("lowrate", f"lowrate_{utc(T0)}"), ("dump", "dump_a_fault-can-14-code-33"),
                                               ("run", "R1")]  # dump_c's ring starts at T0 + 1200
    assert catalog.timeline("arm", T0 + 6000, T0 + 7000, specs=(spec,), runs=runs) == []


def test_moments_put_run_events_on_the_epoch_clock(world):
    spec, runs, _ = world
    moments = catalog.events("arm", T0, T0 + 5000, items=catalog.timeline("arm", specs=(spec,), runs=runs))
    texts = {(m.t, m.text, m.level) for m in moments}
    assert (T0 + 950, "pick: fail", "WARN") in texts
    assert (T0 + 920, "stage: approach", "INFO") in texts  # 20 s after the run's start
    assert (T0 + 1000, "dump: fault can_14 code 33", "ERROR") in texts


def test_last_fault_is_the_newest_fault_not_the_newest_dump(world):
    spec, _, _ = world
    assert catalog.last_fault("arm", (spec,)).label == "fault can_12 code 37"


def test_parse_time_reads_relative_iso_and_epoch():
    now = T0
    assert catalog.parse_time("2h ago", now) == now - 7200
    assert catalog.parse_time("-90m", now) == now - 5400
    assert catalog.parse_time("2026-12-03T15:53:18Z") == datetime(2026, 12, 3, 15, 53, 18, tzinfo=timezone.utc).timestamp()
    assert catalog.parse_time(str(T0)) == T0
    assert catalog.parse_span("10m") == 600 and catalog.parse_span("1h") == 3600


def test_plans_pick_the_window_and_the_cursor(world):
    spec, runs, _ = world
    fault = robot_view.plan("arm", last_fault=True, live=False, specs=(spec,), runs=runs)
    assert fault.cursor == T0 + 1500 - robot_view.AFTERMATH_S and fault.start == T0 + 1200 - robot_view.FAULT_PAD_S
    assert [p.name for p in fault.files] == [f"lowrate_{utc(T0)}.rrd", "dump_c_fault-can-12-code-37.rrd"]  # dump_a ended at T0 + 1000
    run = robot_view.plan("arm", run="R1", live=False, specs=(spec,), runs=runs)
    assert run.cursor == T0 + 900 and [i.id for i in run.runs] == ["R1"]
    at = robot_view.plan("arm", at=str(T0 + 4000), span="10m", live=False, specs=(spec,), runs=runs)
    assert (at.start, at.end, at.cursor) == (T0 + 3700, T0 + 4300, T0 + 4000)


def test_route_targets_one_recording_and_the_viewer_reads_it_from_stdin(world, tmp_path):
    spec, runs, _ = world
    view = robot_view.plan("arm", last_fault=True, live=False, specs=(spec,), runs=runs)
    live = catalog.LiveEndpoint("arm", "bench", "rerun+http://127.0.0.1:9877/proxy", "", 0.0, "LIVE-ID")
    route, viewer = robot_view.commands(view, "LIVE-ID", [tmp_path / "a.rrd"], tmp_path / "l.rbl", "rerun", tmp_path / "h.rrd")
    assert route[route.index("--recording-id") + 1] == "LIVE-ID" and route[-2:] == ["-o", str(tmp_path / "h.rrd")]
    assert viewer[viewer.index("--bind") + 1] == "127.0.0.1" and "-" in viewer and viewer[-1] == str(tmp_path / "l.rbl")
    with_live = robot_view.ViewPlan(**{**view.__dict__, "live": live})
    assert robot_view.commands(with_live, "LIVE-ID", [], tmp_path / "l.rbl", "rerun", tmp_path / "h.rrd")[1][-1] == live.url


def _rerun() -> str:
    from data_recorder.viewer import rerun_binary

    return rerun_binary()


def _recorder_like_rrd(path: Path) -> None:
    """A file shaped like a dump: a blueprint store (views) beside a recording store with data on `t` and `wall`."""
    import rerun as rr
    import rerun.blueprint as rrb

    stream = rr.RecordingStream("data_recorder", recording_id="orig")
    memory = stream.memory_recording()
    stream.send_blueprint(rrb.Blueprint(rrb.TimeSeriesView(origin="/positions_deg", name="joints")))
    for i in range(50):
        stream.set_time("t", duration=i * 0.1)
        stream.set_time("wall", timestamp=T0 + i * 0.1)
        stream.log(f"/positions_deg/j{i % 5}/real", rr.Scalars(float(i)))
    stream.flush()
    path.write_bytes(memory.drain_as_bytes())


def test_cleaned_files_route_into_one_recording_with_every_data_chunk(tmp_path, monkeypatch):
    """The blueprint store is what made `rrd route --recording-id` panic and drop the tail chunks; cleaned, it exits 0."""
    monkeypatch.setattr(catalog, "CACHE", tmp_path / "cache")
    binary = _rerun()
    sources = [tmp_path / "a.rrd", tmp_path / "b.rrd"]
    for source in sources:
        _recorder_like_rrd(source)
        os.utime(source, (T0, T0))  # closed: its clean copy is cached
    cleaned = [robot_view.clean(source, binary, tmp_path) for source in sources]
    assert all(p.parent == tmp_path / "cache" / "clean" for p in cleaned)
    out = tmp_path / "routed.rrd"
    result = subprocess.run([binary, "rrd", "route", "--recording-id", "LIVE", *map(str, cleaned), "-o", str(out)], capture_output=True)
    assert result.returncode == 0
    printed = subprocess.run([binary, "rrd", "print", "-vv", str(out)], capture_output=True, text=True).stdout
    data = [line for line in printed.splitlines() if line.startswith("Chunk(") and "/positions_deg/" in line]
    view = [line for line in printed.splitlines() if line.startswith("Chunk(") and " - /view" in line]
    assert data and not view
    assert '"LIVE"' in printed and '"orig"' not in printed
    assert "index_name: wall" in printed and "index_name: t\n" not in printed + "\n"
    source_data = sum(1 for line in subprocess.run([binary, "rrd", "print", str(sources[0])], capture_output=True, text=True).stdout.splitlines()
                      if line.startswith("Chunk(") and "/positions_deg/" in line)
    assert len(data) == 2 * source_data


ARCHIVE = Path("/archive/datasets/bam_rig/recorder/dumps/index.jsonl")


@pytest.mark.skipif(not ARCHIVE.exists(), reason="the workstation recorder's archive is not here")
def test_the_real_archive_answers_robots_and_the_last_fault():
    arm = next(s for s in catalog.robots() if s.id == "bam-arm")
    assert arm.counts.get("dump", 0) >= 13 and arm.counts.get("lowrate", 0) >= 1 and arm.counts.get("run", 0) >= 1
    fault = catalog.last_fault("bam-arm")
    assert fault is not None and fault.extra["fault"] and fault.path.exists()
    window = catalog.timeline("bam-arm", fault.start, fault.end)
    assert fault in window
