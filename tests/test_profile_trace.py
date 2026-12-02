"""adapters.profile_trace: a run's profile.trace.json (bam_trace, epoch microseconds) as top-level lanes on the run recording's own clock."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from rrd_oracle import rrd_rows
from test_repick import make_run

WALL0 = 1_800_000_000.0  # make_run's first cycle: wall_start = WALL0 + plant 1.0 s


def _profile(run: Path) -> None:
    """A run (pid 10) planning then moving, and its plan worker (pid 11) planning twice - on make_run's wall clock."""

    def x(name, t0, t1, pid, tid=None):
        return {"ph": "X", "name": name, "ts": (WALL0 + t0) * 1e6, "dur": (t1 - t0) * 1e6, "pid": pid, "tid": pid if tid is None else tid}

    events = [x("process · pick_loop_v1 --allow-motion", 0.0, 19.0, 10), x("preflight_static.run_preflight", 0.5, 2.5, 10),
              x("repick.plan_repick", 0.6, 2.4, 10), x("first_grasp.run_attempt", 4.0, 9.0, 10), x("first_grasp.run_attempt", 13.0, 18.0, 10),
              x("plan", 0.5, 2.5, 10, 1), x("move", 4.0, 9.0, 10, 1),
              x("process · pick_loop_v1 --allow-motion · session-plan-worker", 2.6, 19.0, 11),
              x("plan_worker._serve", 10.0, 12.0, 11), x("plan_worker._serve", 12.1, 12.9, 11), x("plan_worker.loads", 12.2, 12.21, 11),
              x("tiny", 12.95, 12.96, 11),
              {"ph": "M", "name": "process_name", "pid": 10, "tid": 0, "args": {"name": "pick_loop_v1 --allow-motion (pid 10)"}},
              {"ph": "M", "name": "process_name", "pid": 11, "tid": 0,
               "args": {"name": "pick_loop_v1 --allow-motion · session-plan-worker (pid 11)"}}]
    (run / "profile.trace.json").write_text(json.dumps({"traceEvents": events, "otherData": {"bam_trace": {"clock": "unix_epoch_us"}}}))


def test_each_process_gets_its_sections_and_top_calls_on_the_recordings_clock(tmp_path: Path):
    from data_recorder.adapters import profile_trace

    run = make_run(tmp_path)
    _profile(run)
    lanes = profile_trace.lanes(profile_trace.read(run / "profile.trace.json"))
    assert set(lanes) == {"profile run · sections", "profile run · calls", "profile plan worker · calls"}
    assert [s for _, _, s in lanes["profile run · calls"]] == ["preflight_static.run_preflight", "first_grasp.run_attempt #1",
                                                              "first_grasp.run_attempt #2"]
    assert [s for _, _, s in lanes["profile plan worker · calls"]] == ["plan_worker._serve #1", "plan_worker._serve #2"]  # "tiny" < 50 ms
    events = profile_trace.lane_events(run / "profile.trace.json", wall_offset=WALL0)
    # t = wall - offset: the preflight starts at plant 0.5 s, the worker's first plan at 10.0 s and goes idle at 12.0 s
    assert (0.5, "profile run · calls", "preflight_static.run_preflight") in [(round(t, 6), lane, s) for t, lane, s in events]
    rounded = [(round(t, 6), lane, s) for t, lane, s in events]
    assert (12.0, "profile plan worker · calls", "idle") in rounded and (12.9, "profile plan worker · calls", "idle") in rounded


def test_a_monotonic_profile_is_refused_not_misplaced(tmp_path: Path):
    from data_recorder.adapters import profile_trace

    path = tmp_path / "profile.trace.json"
    path.write_text(json.dumps({"traceEvents": [], "otherData": {"bam_trace": {}}}))
    with pytest.raises(ValueError, match="clock"):
        profile_trace.lane_events(path, 0.0)


def test_convert_draws_the_profile_lanes_beside_the_runs_lanes(tmp_path: Path):
    from data_recorder.adapters import repick

    run = make_run(tmp_path)
    _profile(run)
    rows = rrd_rows(repick.convert(run, tmp_path / "run.rrd", urdf=False, profile=False))
    assert rows["/lanes/arm/real"] >= 2
    lanes = {path for path in rows if path.startswith("/lanes/profile")}
    assert len(lanes) == 3, lanes
    assert all(rows[path] >= 2 for path in lanes)
