"""Find: the catalog over recorder dumps, low-rate segments and run/1.x folders, and robot-view's plan and route.

Synthetic fixtures carry the oracle (every span is written down before the catalog reads it); the last tests read the real
archive and skip where it is absent.
"""

from __future__ import annotations

import json
import os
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


ARCHIVE = Path("/archive/datasets/bam_rig/recorder/dumps/index.jsonl")


@pytest.mark.skipif(not ARCHIVE.exists(), reason="the workstation recorder's archive is not here")
def test_the_real_archive_answers_robots_and_the_last_fault():
    arm = next(s for s in catalog.robots() if s.id == "bam-arm")
    assert arm.counts.get("dump", 0) >= 13 and arm.counts.get("lowrate", 0) >= 1 and arm.counts.get("run", 0) >= 1
    fault = catalog.last_fault("bam-arm")
    assert fault is not None and fault.extra["fault"] and fault.path.exists()
    window = catalog.timeline("bam-arm", fault.start, fault.end)
    assert fault in window


# ---------------------------------------------------------------- history shows each thing once (two recorders, one arm)
#
# The arm has two recorders: the box's own (source "box_recorder", pulled into minipc/) and the workstation's, whose SSH
# tap relays the same phases and sessions as source "box:<host>". History reads both ledgers.

RELAY = "box:cell-test"
FOLDER = "pick_loop_full_arm_repick_real_20261129T000000Z"


def write_events(root: Path, rows: list[dict]) -> None:
    root.mkdir(parents=True, exist_ok=True)
    (root / "events.jsonl").write_text("".join(json.dumps({"level": "INFO", "args": {}, **row}) + "\n" for row in rows))


def two_recorders(tmp_path: Path, workstation: list[dict], box: list[dict] | None) -> RobotSpec:
    """A robot watched by both recorders. `box=None`: the box recorder wrote nothing (it was down, or never deployed)."""
    write_events(tmp_path / "workstation", workstation)
    if box is not None:
        write_events(tmp_path / "minipc", box)
    return RobotSpec("arm", "test arm", (RecorderSource("workstation", tmp_path / "workstation"),
                                          RecorderSource("minipc", tmp_path / "minipc")))


def coded(moments, code: str):
    return [m for m in moments if m.code == code]


def test_a_coded_event_keeps_its_code_args_and_source(tmp_path: Path):
    spec = two_recorders(tmp_path, [{"wall": T0, "code": "arm.phase", "source": RELAY, "text": "session 4: planning",
                                     "args": {"phase": "planning", "session": "4"}}], None)
    (moment,) = catalog.events("arm", T0 - 10, T0 + 10, items=[], specs=(spec,))
    assert (moment.code, moment.source, dict(moment.args)) == ("arm.phase", RELAY, {"phase": "planning", "session": "4"})
    assert moment.text == f"[arm.phase] {RELAY}: session 4: planning (phase=planning session=4)"  # the text is unchanged


def test_a_relayed_phase_is_dropped_when_the_box_recorder_logged_it(tmp_path: Path):
    spec = two_recorders(
        tmp_path,
        workstation=[{"wall": T0, "code": "arm.phase", "source": RELAY, "text": "PAUSE: hold", "args": {"phase": "pause"}},
                     {"wall": T0 + 100, "code": "arm.phase", "source": RELAY, "text": "release", "args": {"phase": "release"}}],
        box=[{"wall": T0 + 0.6, "code": "arm.phase", "source": "box_recorder", "level": "WARN", "text": "arm: PAUSE: hold - belt",
              "args": {"phase": "PAUSE: hold", "mode": "run", "why": "belt"}}])
    phases = coded(catalog.events("arm", T0 - 10, T0 + 200, items=[], specs=(spec,)), "arm.phase")
    # the pair is one moment, the box's own (it carries the level and the why); the phase only the relay saw stays
    assert [(m.t, m.source, m.level) for m in phases] == [(T0 + 0.6, "box_recorder", "WARN"), (T0 + 100, RELAY, "INFO")]


def test_a_ledger_line_written_twice_is_one_event(tmp_path: Path):
    """Real: the workstation ledger holds 2 byte-identical lines (12-07 14:52:51 and 14:59:26, same stamp to 100 ns): a
    restarted recorder's tap reads the box's unchanged heartbeat and logs its phase again under the heartbeat's own stamp,
    after its `box.link_up` line. The second copy found no box twin left and showed beside the box's row."""
    row = {"wall": T0, "code": "arm.phase", "source": RELAY, "text": "session 4: planning", "args": {"session": "4"}}
    link_up = {"wall": T0 + 55, "code": "box.link_up", "source": "data_recorder.box_tap", "text": "streaming joints"}
    spec = two_recorders(tmp_path, [row, link_up, row, {**row, "wall": T0 + 0.001}],
                         box=[{"wall": T0 + 0.3, "code": "arm.phase", "source": "box_recorder", "text": "arm: session 4: planning",
                               "args": {"phase": "session 4: planning"}}])
    assert len(catalog.coded_events("arm", spec.recorders[0])) == 3  # a line that differs at all (1 ms later) is another event
    phases = coded(catalog.events("arm", T0 - 10, T0 + 10, items=[], specs=(spec,)), "arm.phase")
    assert [(m.t, m.source) for m in phases] == [(T0 + 0.001, RELAY), (T0 + 0.3, "box_recorder")]


def test_each_box_row_stands_in_for_one_relay_only(tmp_path: Path):
    """Two real changes to the same phase text 2 s apart, the box recorder saw one: one relay is still the only record."""
    spec = two_recorders(
        tmp_path,
        workstation=[{"wall": T0, "code": "arm.phase", "source": RELAY, "text": "release"},
                     {"wall": T0 + 2.0, "code": "arm.phase", "source": RELAY, "text": "release"}],
        box=[{"wall": T0 + 0.4, "code": "arm.phase", "source": "box_recorder", "text": "arm: release", "args": {"phase": "release"}}])
    phases = coded(catalog.events("arm", T0 - 10, T0 + 10, items=[], specs=(spec,)), "arm.phase")
    assert [(m.t, m.source) for m in phases] == [(T0 + 0.4, "box_recorder"), (T0 + 2.0, RELAY)]


def test_a_phase_with_the_same_text_minutes_apart_is_not_a_twin(tmp_path: Path):
    spec = two_recorders(
        tmp_path,
        workstation=[{"wall": T0, "code": "arm.phase", "source": RELAY, "text": "release"}],
        box=[{"wall": T0 + 300, "code": "arm.phase", "source": "box_recorder", "text": "arm: release", "args": {"phase": "release"}}])
    assert len(coded(catalog.events("arm", T0 - 10, T0 + 400, items=[], specs=(spec,)), "arm.phase")) == 2


def test_a_lone_relay_survives_when_the_box_recorder_is_down(tmp_path: Path):
    relayed = [{"wall": T0, "code": "session.start", "source": RELAY, "text": "session 4 started", "args": {"session": "4"}},
               {"wall": T0 + 5, "code": "arm.phase", "source": RELAY, "text": "session 4: planning"},
               {"wall": T0 + 90, "code": "session.end", "source": RELAY, "text": "session 4 ended rc 0",
                "args": {"session": "4", "rc": "0", "folder": FOLDER}}]
    spec = two_recorders(tmp_path, relayed, box=None)  # no events.jsonl under minipc/
    moments = catalog.events("arm", T0 - 10, T0 + 200, items=[], specs=(spec,))
    assert [m.code for m in moments] == ["session.start", "arm.phase", "session.end"]
    assert {m.source for m in moments} == {RELAY}


def test_a_session_start_and_end_show_once_across_the_two_recorders(tmp_path: Path):
    spec = two_recorders(
        tmp_path,
        workstation=[{"wall": T0, "code": "session.start", "source": RELAY, "text": "session 4 started", "args": {"session": "4"}},
                     {"wall": T0 + 90, "code": "session.end", "source": RELAY, "text": "session 4 ended rc 0",
                      "args": {"session": "4", "rc": "0", "folder": FOLDER}},
                     # session 5 died before it made a folder: the box recorder has no start for it
                     {"wall": T0 + 120, "code": "session.start", "source": RELAY, "text": "session 5 started", "args": {"session": "5"}},
                     # the supervisor restarted its counter: another session 4, hours later, the box recorder did not see
                     {"wall": T0 + 9000, "code": "session.start", "source": RELAY, "text": "session 4 started", "args": {"session": "4"}}],
        # the box stamps a start when the run folder appears, about a minute after the supervisor announced the session
        box=[{"wall": T0 + 62, "code": "session.start", "source": "box_recorder", "text": f"session folder {FOLDER}",
              "args": {"run": FOLDER, "n": "4"}},
             {"wall": T0 + 90.7, "code": "session.end", "source": "box_recorder", "text": "session 4 ended rc 0: 5 attempts, 1 successes",
              "args": {"n": "4", "rc": "0", "attempts": "5", "successes": "1", "run": FOLDER}}])
    moments = catalog.events("arm", T0 - 10, T0 + 10000, items=[], specs=(spec,))
    assert [(m.t, m.source) for m in coded(moments, "session.start")] == [(T0 + 62, "box_recorder"), (T0 + 120, RELAY), (T0 + 9000, RELAY)]
    assert [(m.t, m.source) for m in coded(moments, "session.end")] == [(T0 + 90.7, "box_recorder")]


def test_a_relayed_session_end_without_a_folder_pairs_on_number_rc_and_time(tmp_path: Path):
    spec = two_recorders(
        tmp_path,
        workstation=[{"wall": T0, "code": "session.end", "source": RELAY, "text": "session 7 ended rc 1", "args": {"session": "7", "rc": "1"}},
                     {"wall": T0 + 50, "code": "session.end", "source": RELAY, "text": "session 8 ended rc 1", "args": {"session": "8", "rc": "1"}}],
        box=[{"wall": T0 + 0.5, "code": "session.end", "source": "box_recorder", "text": "session 7 ended rc 1", "args": {"n": "7", "rc": "1", "run": ""}},
             {"wall": T0 + 50.5, "code": "session.end", "source": "box_recorder", "text": "session 8 ended rc 0", "args": {"n": "8", "rc": "0", "run": ""}}])
    ends = coded(catalog.events("arm", T0 - 10, T0 + 100, items=[], specs=(spec,)), "session.end")
    # session 8: the two ledgers disagree on rc, so neither is hidden
    assert [(m.t, m.source) for m in ends] == [(T0 + 0.5, "box_recorder"), (T0 + 50, RELAY), (T0 + 50.5, "box_recorder")]


def session_item(start: float, end: float, number: int = 4) -> catalog.Item:
    return catalog.Item("arm", "session", FOLDER, start, end, f"session {number}: picked", Path("/nowhere") / FOLDER, "minipc",
                        {"number": number, "rc": 0, "attempts": 5, "successes": 1, "result": None, "looks": 5, "refusals": {},
                         "nothing_admissible": 0, "has_timelines": False, "failures": {}})


def test_a_pulled_session_folder_is_the_one_record_of_its_start_and_end(tmp_path: Path):
    """The third copy: a pulled session folder gives its own session.start / session.end moments (with the outcome)."""
    spec = two_recorders(
        tmp_path,
        workstation=[{"wall": T0 + 0.9, "code": "session.start", "source": RELAY, "text": "session 4 started", "args": {"session": "4"}},
                     {"wall": T0 + 90, "code": "session.end", "source": RELAY, "text": "session 4 ended rc 0",
                      "args": {"session": "4", "rc": "0", "folder": FOLDER}}],
        box=[{"wall": T0 + 62, "code": "session.start", "source": "box_recorder", "text": f"session folder {FOLDER}",
              "args": {"run": FOLDER, "n": "4"}},
             {"wall": T0 + 90.7, "code": "session.end", "source": "box_recorder", "text": "session 4 ended rc 0",
              "args": {"n": "4", "rc": "0", "run": FOLDER}}])
    moments = catalog.events("arm", T0 - 10, T0 + 200, items=[session_item(T0, T0 + 91)], specs=(spec,))
    assert [(m.t, m.ref) for m in coded(moments, "session.start")] == [(T0, FOLDER)]
    assert [(m.t, m.ref) for m in coded(moments, "session.end")] == [(T0 + 91, FOLDER)]


def test_a_pulled_session_folder_replaces_a_lone_relay_too(tmp_path: Path):
    """Box recorder down, folder pulled: the relay's start (no folder in its args) is still the same session's start."""
    spec = two_recorders(
        tmp_path,
        workstation=[{"wall": T0 + 0.9, "code": "session.start", "source": RELAY, "text": "session 4 started", "args": {"session": "4"}},
                     {"wall": T0 + 90, "code": "session.end", "source": RELAY, "text": "session 4 ended rc 0",
                      "args": {"session": "4", "rc": "0", "folder": FOLDER}},
                     {"wall": T0 + 120, "code": "session.start", "source": RELAY, "text": "session 5 started", "args": {"session": "5"}}],
        box=None)
    moments = catalog.events("arm", T0 - 10, T0 + 200, items=[session_item(T0, T0 + 91)], specs=(spec,))
    assert [(m.t, m.source or m.ref) for m in coded(moments, "session.start")] == [(T0, FOLDER), (T0 + 120, RELAY)]
    assert [m.ref for m in coded(moments, "session.end")] == [FOLDER]


def test_a_relayed_end_that_names_no_folder_is_still_the_end_of_the_pulled_session(tmp_path: Path):
    """Real, 2026-12-08 09:23:56: "session 13: rc 1, never flew (REFUSED ...)" has no folder in the heartbeat, so the relay
    cannot name one; the box's own row can, and the folder was pulled."""
    relayed = [{"wall": T0 + 91.5, "code": "session.end", "level": "WARN", "source": RELAY, "text": "session 4 ended rc 1",
                "args": {"session": "4", "rc": "1"}}]
    own = [{"wall": T0 + 91.9, "code": "session.end", "source": "box_recorder", "text": "session 4 ended rc 1: 0 attempts, 0 successes",
            "args": {"n": "4", "rc": "1", "attempts": "0", "successes": "0", "run": FOLDER}}]
    both = two_recorders(tmp_path / "both", relayed, own)
    assert [m.source for m in coded(catalog.events("arm", T0, T0 + 200, items=[], specs=(both,)), "session.end")] == ["box_recorder"]
    for spec in (both, two_recorders(tmp_path / "box_down", relayed, None)):
        ends = coded(catalog.events("arm", T0, T0 + 200, items=[session_item(T0, T0 + 91)], specs=(spec,)), "session.end")
        assert [(m.t, m.ref) for m in ends] == [(T0 + 91, FOLDER)]
    # another session 4, hours from the pulled one: its relayed end is not that folder's
    late = two_recorders(tmp_path / "late", [{**relayed[0], "wall": T0 + 9000}], None)
    assert len(coded(catalog.events("arm", T0, T0 + 9999, items=[session_item(T0, T0 + 91)], specs=(late,)), "session.end")) == 2


# ---------------------------------------------------------------- a box dump: one entry, labelled with why, real faults apart


def write_dumps(root: Path, rows: list[tuple[str, str, float, bool]], home: str) -> None:
    day = root / "dumps" / "2026-11-29"
    day.mkdir(parents=True, exist_ok=True)
    with (root / "dumps" / "index.jsonl").open("a") as index:
        for name, reason, wall, fault in rows:
            (day / name).write_bytes(b"rrd")
            index.write(json.dumps({"path": f"{home}/dumps/2026-11-29/{name}", "reason": reason, "wall": wall, "seconds": 300.0,
                                    "fault": fault}) + "\n")


STOPPED = "arm stopped: arm.phase box_recorder"
EMPTY = "first empty session of a streak: session.empty_streak_start box_recorder"
TRIP = "any coded error: pick.trip_recovery box_recorder"
RELAYED_DUMP = "box dump: box.dump box:cell-test"


def box_dump_event(wall: float, reason: str, box_file: str) -> dict:
    return {"wall": wall, "code": "box.dump", "level": "WARN", "source": RELAY, "text": f"the arm's box dumped its ring: {reason}",
            "args": {"reason": reason, "box_path": f"/recorder/dumps/2026-11-29/{box_file}", "box_wall": str(wall - 8), "seconds": "300",
                     "fault": "True"}}


@pytest.fixture
def dumped(tmp_path: Path) -> RobotSpec:
    """The box dumped three times (a trip, then an operator pause, then an empty streak); each time the workstation kept its
    own ring 13 s later. The third box dump has not been pulled yet; a fourth workstation copy has lost its event."""
    spec = two_recorders(tmp_path, workstation=[
        box_dump_event(T0 + 1008, TRIP, "dump_a_any-coded-error-pick-trip-recovery-box-recorder.rrd"),
        box_dump_event(T0 + 2008, STOPPED, "dump_b_arm-stopped-arm-phase-box-recorder.rrd"),
        box_dump_event(T0 + 3008, EMPTY, "dump_c_first-empty-session-of-a-streak.rrd")], box=[])
    write_dumps(tmp_path / "minipc", [("dump_a_any-coded-error-pick-trip-recovery-box-recorder.rrd", TRIP, T0 + 1000, True),
                                      ("dump_b_arm-stopped-arm-phase-box-recorder.rrd", STOPPED, T0 + 2000, True)], "/recorder")
    write_dumps(tmp_path / "workstation", [("dump_1_box-dump.rrd", RELAYED_DUMP, T0 + 1013, True),
                                           ("dump_2_box-dump.rrd", RELAYED_DUMP, T0 + 2013, True),
                                           ("dump_3_box-dump.rrd", RELAYED_DUMP, T0 + 3013, True),
                                           ("dump_4_box-dump.rrd", RELAYED_DUMP, T0 + 4013, True)], str(tmp_path / "workstation"))
    return spec


def test_the_workstation_copy_of_a_box_dump_says_why_the_box_dumped(dumped: RobotSpec):
    copies = {i.id: i for i in catalog.dump_items("arm", dumped.recorders[0])}
    assert copies["dump_1_box-dump"].label == f"box dump: {TRIP}"
    assert copies["dump_2_box-dump"].label == f"box dump: {STOPPED}"
    assert copies["dump_2_box-dump"].extra["reason"] == RELAYED_DUMP  # what its own index says is kept
    assert copies["dump_2_box-dump"].extra["box_dump"] == "dump_b_arm-stopped-arm-phase-box-recorder"
    # no box.dump event near it (the ledger rolled): the label stays what the index said, never a guess
    assert copies["dump_4_box-dump"].label == RELAYED_DUMP and copies["dump_4_box-dump"].extra["real_fault"] is None


def test_a_box_dump_and_its_workstation_copy_list_as_one_entry_with_both_files(dumped: RobotSpec):
    every = catalog.timeline("arm", specs=(dumped,), runs=[], kinds=("dump",))
    assert len(every) == 6  # the timeline still carries every file (the viewer and the hub read it)
    listed = catalog.fold_box_dump_pairs(every)
    assert [i.id for i in listed] == ["dump_a_any-coded-error-pick-trip-recovery-box-recorder", "dump_b_arm-stopped-arm-phase-box-recorder",
                                      "dump_3_box-dump", "dump_4_box-dump"]
    pair = listed[1]
    assert pair.label == f"{STOPPED} (box ring + workstation ring)"
    assert [Path(p).name for p in pair.extra["files"]] == ["dump_b_arm-stopped-arm-phase-box-recorder.rrd", "dump_2_box-dump.rrd"]
    assert all(Path(p).exists() for p in pair.extra["files"])
    assert (pair.start, pair.end) == (T0 + 1700, T0 + 2013)  # the two rings together
    assert listed[2].label == f"box dump: {EMPTY}"  # not pulled yet: the workstation copy stands alone, with the reason
    assert catalog.robots((dumped,), runs=[])[0].counts == {"dump": 4}


def test_a_box_dump_is_one_moment(dumped: RobotSpec):
    items = catalog.timeline("arm", specs=(dumped,), runs=[])
    moments = catalog.events("arm", T0, T0 + 5000, items=items, specs=(dumped,))
    assert [(m.t, m.text, m.level) for m in moments] == [
        (T0 + 1000, f"dump: {TRIP} (box ring + workstation ring)", "ERROR"),
        (T0 + 2000, f"dump: {STOPPED} (box ring + workstation ring)", "INFO"),  # an operator pause is not a problem
        (T0 + 3013, f"dump: box dump: {EMPTY}", "INFO"),
        (T0 + 4013, f"dump: {RELAYED_DUMP} (why the box dumped is not recorded here)", "WARN")]


def test_real_faults_are_told_from_stops_and_empty_streaks():
    real = catalog.real_fault
    assert real("fault can_11 code 33; fault can_12 code 33 (+3 more)", True) is True  # a board's fault code
    assert real(TRIP, True) is True and real("any coded error: control.jitter box_pull", True) is True  # a coded ERROR
    assert real(STOPPED, True) is False and real(EMPTY, True) is False
    assert real(f"{STOPPED}; {EMPTY}", True) is False
    assert real(f"{STOPPED}; {TRIP}", True) is True  # one real cause is enough
    assert real("wrist too hot: thermal.limit box_recorder", True) is True  # a rule nobody listed as harmless stays a fault
    assert real("look here", False) is False  # an operator asked for it
    assert real(RELAYED_DUMP, True) is None  # the relay alone does not say


def test_last_fault_prefers_a_real_fault_over_a_newer_stop(dumped: RobotSpec):
    fault = catalog.last_fault("arm", (dumped,))
    # the newest dumps are an empty streak (T0+3013), an operator pause and one with no reason; the trip is the last real fault
    assert fault.label == f"box dump: {TRIP}" and fault.extra["real_fault"] is True and fault.end == T0 + 1013
    assert catalog.robots((dumped,), runs=[])[0].last_fault == fault


def test_last_fault_falls_back_to_the_newest_flagged_dump_when_none_is_real(tmp_path: Path):
    spec = two_recorders(tmp_path, workstation=[], box=[])
    write_dumps(tmp_path / "minipc", [("dump_b_arm-stopped.rrd", STOPPED, T0 + 2000, True),
                                      ("dump_c_look-here.rrd", "look here", T0 + 3000, False)], "/recorder")
    assert catalog.last_fault("arm", (spec,)).label == STOPPED


# ---------------------------------------------------------------- wave 2: what a listing says about a pair and a session's end


def test_the_last_fault_as_listed_is_the_box_dumps_own_entry(dumped: RobotSpec, world):
    listed = catalog.last_fault_listed("arm", (dumped,))
    # the trip is the last real fault; its workstation copy was written 13 s after the box's own dump
    assert listed.id == "dump_a_any-coded-error-pick-trip-recovery-box-recorder" and listed.extra["written"] == T0 + 1000
    assert listed.label == f"{TRIP} (box ring + workstation ring)" and listed.extra["real_fault"] is True
    assert [Path(p).name for p in listed.extra["files"]] == ["dump_a_any-coded-error-pick-trip-recovery-box-recorder.rrd", "dump_1_box-dump.rrd"]
    assert listed.extra["copy"] == catalog.last_fault("arm", (dumped,)).id  # the same fault `last_fault` ranks first
    # a dump with no twin is listed as itself
    spec, _, _ = world
    assert catalog.last_fault_listed("arm", (spec,)) == catalog.last_fault("arm", (spec,))
    assert catalog.last_fault_listed("nobody", (spec,)) is None


def test_a_session_item_carries_the_boxs_own_words_for_its_end_and_its_failures(tmp_path: Path, monkeypatch):
    monkeypatch.setenv("ROBOT_VIEW_CACHE", str(tmp_path / "cache"))
    dest = tmp_path / "minipc"
    paused, tried = "pick_loop_full_arm_repick_real_20261208T162204Z", "pick_loop_full_arm_repick_real_20261208T163000Z"
    for name, summary in ((paused, {"attempts": 0, "successes": 0}),
                          (tried, {"attempts": 1, "successes": 0, "failures": {"details": {"grasp: wedged under the guard (J2 stalled)": 1}}})):
        (dest / "runs" / name).mkdir(parents=True)
        (dest / "runs" / name / "summary.json").write_text(json.dumps({"schema": "bam-rack-twin/pick-loop-v1-summary", "result": "complete", **summary}))
    line = "2026-12-08T{}Z arm[run] session {}: {}"
    (dest / "arm_log").mkdir()
    (dest / "arm_log" / "arm_20261208.log").write_text("\n".join([
        line.format("16:22:04.0", 13, "planning"),
        line.format("16:22:40.0", 13, 'hand-over hold -> pick (rated25) {"out": "/home/bam/bam_rig_runs/%s"}' % paused),
        # verbatim (2026-12-08T16:23:56Z): an operator's PAUSE file ended it before the first cycle
        line.format("16:23:56.508485000", 13, "rc 1, never flew (REFUSED: --session-stop-file: /data/runs/PAUSE exists at the cycle boundary "
                                              "after 0 cycles (0 held at the lift top): the session ends here)"),
        line.format("16:30:00.0", 14, "planning"),
        line.format("16:30:40.0", 14, 'hand-over hold -> pick (rated25) {"out": "/home/bam/bam_rig_runs/%s"}' % tried),
        line.format("16:32:00.0", 14, f"rc 1 (/home/bam/bam_rig_runs/{tried})")]) + "\n")
    first, second = catalog.session_items("arm", RecorderSource("minipc", dest))
    assert "REFUSED: --session-stop-file: /data/runs/PAUSE exists" in first.extra["end_note"]
    end = catalog._session_moments(first)[-1]
    assert end.code == "session.end" and "session 13 ended: held by PAUSE before the first cycle (rc 1)" in end.text
    assert "ended: rc 1 (rc 1)" not in end.text
    assert second.extra["failure_said"] == {"WEDGED_UNDER_THE_GUARD_J2_STALLED": "wedged under the guard (J2 stalled)"}
    attempts = next(m for m in catalog._session_moments(second) if m.code == "pick.attempts")
    assert "1 x wedged under the guard (J2 stalled)" in attempts.text
