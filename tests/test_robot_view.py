"""robot-view opens live FIRST and streams only the window's history in after it (Zach, 2026-12-07 16:25: "nothing comes up").

The oracle for each test is written down before the code runs: the order of the steps, the bytes and distances of synthetic
kept files, and the exact rows a cut must keep.
"""

from __future__ import annotations

import os
from pathlib import Path

import pytest

from data_recorder import catalog, robot_view
from data_recorder.catalog import Item, LiveEndpoint

T0 = 1_796_000_000.0
LIVE = LiveEndpoint("arm", "bench", "rerun+http://127.0.0.1:9877/proxy", "", 0.0, "LIVE-ID")


def _view(items=(), *, live=LIVE, start=T0, end=T0 + 600, cursor=None, mode="live") -> robot_view.ViewPlan:
    return robot_view.ViewPlan("arm", mode, start, end, (start, end), tuple(items), live, "arm · test", cursor)


def _kept(tmp_path: Path, name: str, start: float, end: float, size: int, kind: str = "lowrate") -> Item:
    path = tmp_path / name
    with path.open("wb") as handle:  # sparse: the plan reads only its size
        handle.truncate(size)
    os.utime(path, (end, end))
    return Item("arm", kind, name, start, end, name, path)


# ---------------------------------------------------------------- live before history


@pytest.fixture
def steps(monkeypatch, tmp_path):
    """open_view with every outside effect replaced by a recorder of the step it took."""
    order: list[str] = []

    class Process:
        pid = 4242

    monkeypatch.setattr(robot_view, "launch_viewer", lambda view, workdir, binary, **_: (order.append("viewer"), (Process(), "127.0.0.1:5555", tmp_path / "v.log"))[1])
    monkeypatch.setattr(robot_view, "recording_id", lambda view: (order.append("recording id"), "LIVE-ID")[1])
    monkeypatch.setattr(robot_view, "send_layout", lambda view, rid, server: order.append("layout"))
    monkeypatch.setattr(robot_view, "place_cursor", lambda view, server: order.append("cursor"))
    monkeypatch.setattr(robot_view, "load_history", lambda view, rid, server, **_: order.append(f"history into {rid}"))
    return order


def test_live_opens_the_viewer_before_any_history_work(steps, tmp_path):
    said: list[str] = []
    opened = robot_view.open_view(_view(), workdir=tmp_path / "w", binary="rerun", say=said.append)
    assert steps == ["viewer", "recording id", "layout", "cursor", "history into LIVE-ID", "cursor"]
    assert said[0].startswith("viewer open (live) in ") and opened.server == "127.0.0.1:5555"


def test_no_history_opens_live_and_loads_nothing(steps, tmp_path):
    robot_view.open_view(_view(), workdir=tmp_path / "w", binary="rerun", history=False, say=lambda _: None)
    assert steps == ["viewer", "recording id", "layout", "cursor"]


def test_a_history_mode_places_its_cursor_after_the_history_arrived(steps, tmp_path):
    robot_view.open_view(_view(live=None, cursor=T0 + 300, mode="at"), workdir=tmp_path / "w", binary="rerun", say=lambda _: None)
    assert steps == ["viewer", "recording id", "layout", "history into LIVE-ID", "cursor"]


def test_the_viewer_never_waits_for_history_on_its_stdin(tmp_path):
    argv = robot_view.viewer_argv(_view(), tmp_path / "l.rbl", "rerun")
    assert "-" not in argv and argv[-2:] == [str(tmp_path / "l.rbl"), LIVE.url]
    assert argv[argv.index("--bind") + 1] == "127.0.0.1"
    assert robot_view.viewer_argv(_view(live=None), tmp_path / "l.rbl", "rerun")[-1] == str(tmp_path / "l.rbl")


def test_no_history_plans_without_reading_the_catalog(monkeypatch):
    monkeypatch.setattr(catalog, "timeline", lambda *a, **k: pytest.fail("--no-history read the catalog"))
    spec = catalog.RobotSpec("arm", "test arm", (), ())
    view = robot_view.plan("arm", live=False, history=False, specs=(spec,), now=T0)
    assert view.items == ()


# ---------------------------------------------------------------- only what the window needs


def test_the_plan_takes_the_files_nearest_the_cursor_and_skips_the_rest_with_a_reason(tmp_path, monkeypatch):
    monkeypatch.setattr(catalog, "CACHE", tmp_path / "cache")
    MB = 2**20
    now = _kept(tmp_path, "lowrate_now.rrd", T0 + 500, T0 + 700, 400 * MB)
    hour = _kept(tmp_path, "lowrate_hour.rrd", T0 - 3000, T0 + 500, 450 * MB)
    old = _kept(tmp_path, "lowrate_old.rrd", T0 - 9000, T0 - 3000, 500 * MB)  # outside the window: never read
    view = _view([old, hour, now], start=T0 - 2400, end=T0 + 600)
    whole = lambda path, start, end: (robot_view.Slice(path, robot_view.RRD_HEADER, path.stat().st_size),)  # noqa: E731
    monkeypatch.setattr(robot_view, "window_slices", whole)
    taken = robot_view.history_plan(view, budget=1024 * MB, available=16 * 1024 * MB)
    assert [item.id for item in taken.files] == ["lowrate_now.rrd", "lowrate_hour.rrd"] and not taken.skipped
    tight = robot_view.history_plan(view, budget=600 * MB, available=16 * 1024 * MB)
    assert [item.id for item in tight.files] == ["lowrate_now.rrd"]
    assert [(item.id, "history budget" in reason) for item, reason in tight.skipped] == [("lowrate_hour.rrd", True)]
    starved = robot_view.history_plan(view, available=robot_view.MEMORY_RESERVE_BYTES + 100 * MB)
    assert starved.files == () and all("can be spared" in reason for _item, reason in starved.skipped) and len(starved.skipped) == 2


def test_covered_counts_overlapping_files_once():
    a = Item("arm", "lowrate", "a", T0 - 100, T0 + 300, "a")
    b = Item("arm", "lowrate", "b", T0 + 200, T0 + 900, "b")
    assert robot_view.covered([a, b], T0, T0 + 600) == 600.0
    assert robot_view.covered([a], T0, T0 + 600) == 300.0


def _recorder_like_rrd(path: Path, seconds: int = 100) -> None:
    """A file shaped like a low-rate segment: a blueprint store beside a recording store with one chunk per sample on `t`,
    `log_time` and `wall`, and recording properties."""
    import rerun as rr
    import rerun.blueprint as rrb

    stream = rr.RecordingStream("data_recorder", recording_id="orig", batcher_config=rr.ChunkBatcherConfig.ALWAYS_TEST_ONLY())
    memory = stream.memory_recording()
    stream.send_blueprint(rrb.Blueprint(rrb.TimeSeriesView(origin="/positions_deg", name="joints")))
    for i in range(seconds):
        stream.set_time("t", duration=float(i))
        stream.set_time("log_time", timestamp=T0 + i)
        stream.set_time("wall", timestamp=T0 + i)
        stream.log(f"/positions_deg/j{i % 2}/real", rr.Scalars(float(i)))
    stream.flush()
    path.write_bytes(memory.drain_as_bytes())


def _read_back(stream) -> list:
    """Send a chunk stream through a memory recording and read what a viewer would receive."""
    import rerun as rr
    from rerun.chunk import RrdReader

    sink = rr.RecordingStream("data_recorder", recording_id="LIVE-ID", send_properties=False)
    memory = sink.memory_recording()
    sink.send_chunks(stream)
    sink.flush()
    out = Path(os.environ["ROBOT_VIEW_TEST_TMP"]) / "received.rrd"
    out.write_bytes(memory.drain_as_bytes())
    reader = RrdReader(str(out))
    assert [entry.recording_id for entry in reader.recordings()] in ([], ["LIVE-ID"]) and reader.blueprints() == []
    return list(reader.stream()) if reader.recordings() else []  # a slice with nothing in the window sends nothing


def test_a_kept_file_is_compacted_then_cut_to_the_window_on_wall(tmp_path, monkeypatch):
    from data_recorder.viewer import rerun_binary

    monkeypatch.setattr(catalog, "CACHE", tmp_path / "cache")
    monkeypatch.setenv("ROBOT_VIEW_TEST_TMP", str(tmp_path))
    source = tmp_path / "lowrate_x.rrd"
    _recorder_like_rrd(source)
    pieces = robot_view.window_slices(source, T0 + 20, T0 + 39)
    assert [(piece.start, piece.head) for piece in pieces] == [(robot_view.RRD_HEADER, True)]  # small: one slice
    compacted = robot_view.compact(pieces[0], rerun_binary())
    assert compacted.is_relative_to(tmp_path / "cache" / "compact") and robot_view.compact(pieces[0], rerun_binary()) == compacted
    chunks = _read_back(robot_view.window_chunks(compacted, T0 + 20, T0 + 39))
    data = [chunk for chunk in chunks if str(chunk.entity_path).startswith("/positions_deg/")]
    walls = sorted(int(value.value) for chunk in data for value in chunk.to_record_batch().column("wall"))
    assert walls == [int((T0 + i) * 1e9) for i in range(20, 40)]  # exactly the window's 20 samples
    assert {str(chunk.entity_path) for chunk in data} == {"/positions_deg/j0/real", "/positions_deg/j1/real"}
    assert all(set(chunk.timeline_names) == {"wall"} for chunk in data)  # no `t`, no `log_time`
    assert not any(str(chunk.entity_path).startswith("/__properties") for chunk in chunks)


def test_a_short_window_compacts_only_the_slices_it_meets(tmp_path, monkeypatch):
    """1000 s logged one chunk per sample; a 100 s window near the end takes the head (static names) and the few slices
    around it, never the whole file, and still gets every one of its samples."""
    import rerun as rr

    from data_recorder.viewer import rerun_binary

    monkeypatch.setattr(catalog, "CACHE", tmp_path / "cache")
    monkeypatch.setenv("ROBOT_VIEW_TEST_TMP", str(tmp_path))
    monkeypatch.setattr(robot_view, "HEAD_BYTES", 4096)
    monkeypatch.setattr(robot_view, "SLICE_BYTES", 32 * 1024)
    monkeypatch.setattr(robot_view, "SLICE_MARGIN_S", 10.0)
    source = tmp_path / "lowrate_long.rrd"
    stream = rr.RecordingStream("data_recorder", recording_id="orig", batcher_config=rr.ChunkBatcherConfig.ALWAYS_TEST_ONLY())
    memory = stream.memory_recording()
    stream.log("/positions_deg/j0/real", rr.SeriesLines(names=["J0"]), static=True)
    for i in range(1000):
        stream.set_time("t", duration=float(i))
        stream.set_time("wall", timestamp=T0 + i)
        stream.log("/positions_deg/j0/real", rr.Scalars(float(i)))
    stream.flush()
    source.write_bytes(memory.drain_as_bytes())
    pieces = robot_view.window_slices(source, T0 + 800, T0 + 899)
    taken = sum(piece.bytes for piece in pieces)
    assert pieces[0].head and taken < 0.3 * source.stat().st_size, (taken, source.stat().st_size, len(pieces))
    chunks = [chunk for piece in pieces for chunk in _read_back(robot_view.window_chunks(robot_view.compact(piece, rerun_binary()), T0 + 800, T0 + 899))]
    walls = sorted(int(v.value) for c in chunks if not c.is_static for v in c.to_record_batch().column("wall"))
    assert walls == [int((T0 + i) * 1e9) for i in range(800, 900)]
    assert any(c.is_static and str(c.entity_path) == "/positions_deg/j0/real" for c in chunks)  # its name, from the head
    again = robot_view.window_slices(source, T0 + 800, T0 + 899)  # the index is reused, the slices are cached
    assert again == pieces and all(piece.cached for piece in again)


def test_live_tabs_get_history_joints_under_the_body_paths(tmp_path, monkeypatch):
    """The Body tab plots /robot/<part>/position/real (live only); the low-rate log has /positions_deg/<joint>/real."""
    monkeypatch.setenv("ROBOT_VIEW_TEST_TMP", str(tmp_path))
    source = tmp_path / "lowrate_x.rrd"
    _recorder_like_rrd(source)
    renames = {"/positions_deg/j0/real": "/robot/l1/J0/position/real"}
    chunks = _read_back(robot_view.window_chunks(source, T0, T0 + 99, renames))
    paths = {str(chunk.entity_path) for chunk in chunks if not chunk.is_static}
    assert paths == {"/robot/l1/J0/position/real", "/positions_deg/j1/real"}


# ---------------------------------------------------------------- skip with a reason, never silent


class _Stream:
    sent: list = []

    def __init__(self, *args, **kwargs):
        pass

    def connect_grpc(self, url):
        pass

    def send_chunks(self, chunks):
        _Stream.sent.append(chunks)

    def flush(self, timeout_sec=None):
        pass

    def disconnect(self):
        pass


def test_a_file_that_cannot_be_compacted_is_skipped_with_its_reason(tmp_path, monkeypatch):
    import rerun

    monkeypatch.setattr(catalog, "CACHE", tmp_path / "cache")
    monkeypatch.setattr(rerun, "RecordingStream", _Stream)
    monkeypatch.setattr(robot_view, "write_overlay", lambda view, path: path)
    monkeypatch.setattr(robot_view, "window_chunks", lambda path, start, end, renames=None: ("chunks of", path.name))
    monkeypatch.setattr(robot_view, "body_renames", lambda view: {})

    def compact(piece, binary):
        if piece.path.name == "lowrate_bad.rrd":
            raise RuntimeError("rerun rrd optimize exited 1: ['bad header']")
        return piece.path

    monkeypatch.setattr(robot_view, "compact", compact)
    good = _kept(tmp_path, "lowrate_good.rrd", T0 + 300, T0 + 600, 1000)
    bad = _kept(tmp_path, "lowrate_bad.rrd", T0, T0 + 300, 1000)
    whole = lambda item: (robot_view.Slice(item.path, robot_view.RRD_HEADER, 1000),)  # noqa: E731
    plan = robot_view.HistoryPlan((good, bad), (whole(good), whole(bad)), (), ())
    said: list[str] = []
    result = robot_view.load_history(_view([bad, good]), "LIVE-ID", "127.0.0.1:1", binary="rerun", workdir=tmp_path,
                                     say=said.append, plan_=plan)
    assert [item.id for item in result.loaded] == ["lowrate_good.rrd"] and result.covered_s == 300.0
    assert [(item.id, "bad header" in reason) for item, reason in result.skipped] == [("lowrate_bad.rrd", True)]
    assert said[0].startswith("history: preparing 2 files")
    assert any(line.startswith("history: skipping lowrate_bad.rrd: RuntimeError") for line in said)
    assert said[-1].startswith("history: loaded 5 min of the 10 min window")

    said.clear()
    monkeypatch.setattr(robot_view, "compact", lambda piece, binary: (_ for _ in ()).throw(RuntimeError("disk gone")))
    nothing = robot_view.load_history(_view([bad]), "LIVE-ID", "127.0.0.1:1", binary="rerun", workdir=tmp_path, say=said.append,
                                      plan_=robot_view.HistoryPlan((bad,), (whole(bad),), (), ()))
    assert nothing.loaded == [] and said[-1] == "history: skipped: RuntimeError: disk gone"


def test_a_long_span_degrades_to_a_shorter_history_with_its_reason(tmp_path, monkeypatch):
    """The default span on a busy day: what fits the budget nearest the cursor loads, the rest is named and skipped."""
    monkeypatch.setattr(catalog, "CACHE", tmp_path / "cache")
    MB = 2**20
    hours = [_kept(tmp_path, f"lowrate_{i}.rrd", T0 - 3600 * (i + 1), T0 - 3600 * i, 600 * MB) for i in range(4)]
    monkeypatch.setattr(robot_view, "window_slices",
                        lambda path, start, end: (robot_view.Slice(path, robot_view.RRD_HEADER, path.stat().st_size),))
    plan = robot_view.history_plan(_view(hours, start=T0 - 4 * 3600, end=T0), available=32 * 1024 * MB)
    assert [item.id for item in plan.files] == ["lowrate_0.rrd", "lowrate_1.rrd"]
    assert [item.id for item, _reason in plan.skipped] == ["lowrate_2.rrd", "lowrate_3.rrd"]
    assert "history budget" in plan.skipped[0][1] and "2.0 h nearer the cursor" in plan.skipped[0][1]


# ---------------------------------------------------------------- --today tells the truth (2026-12-08)

import json  # noqa: E402
import re  # noqa: E402

from data_recorder import box_sessions  # noqa: E402

ARM = "2026-12-08T{}Z arm[run] session {}: {}"
REAL = "pick_loop_full_arm_repick_real_20261208T{}Z"
PLAN = "nothing admissible to plan (/home/bam/bam_rig_runs/pick_loop_full_arm_repick_plan_20261208T{}Z.log) - ARM_BELT=off"
LOOK_REFUSED = ("nothing admissible to plan (look: look refused (belt): /home/bam/bam_rig_runs/pick_loop_full_arm_background_20261208T161503Z/"
                "background.npz: 561.6 mm under C1 at (420, 10) mm, tilted 1.13 deg; 1.40 deg from the hand) - no belt step on a refused look")
PAUSED = ("rc 1, never flew (REFUSED: --session-stop-file: /data/runs/PAUSE exists at the cycle boundary after 0 cycles "
          "(0 held at the lift top): the session ends here)")


def utc(clock: str) -> float:
    return box_sessions.stamp_time(f"2026-12-08T{clock}Z")


class Box:
    """A pulled box folder written line by line: an arm log and the session folders its lines name."""

    def __init__(self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
        self.dest = tmp_path / "minipc"
        (self.dest / "arm_log").mkdir(parents=True)
        (self.dest / "runs").mkdir()
        self.lines: list[str] = []
        monkeypatch.setenv("ROBOT_VIEW_CACHE", str(tmp_path / "cache"))
        self.specs = (catalog.RobotSpec("bam-arm", "BAM five-bar arm", (catalog.RecorderSource("minipc", self.dest),)),)

    def line(self, clock: str, number: int, text: str) -> None:
        self.lines.append(ARM.format(clock, number, text))
        (self.dest / "arm_log" / "arm_20261208.log").write_text("\n".join(self.lines) + "\n")

    def flew(self, number: int, stamp: str, end: str, *, rc: str = "rc 0", attempts: int = 0, successes: int = 0, failure: str | None = None,
             cycles: tuple[tuple[str, str], ...] = (), log: str = "", details: dict[str, int] | None = None) -> str:
        """A session that got past planning: `stamp` HHMMSS names its folder; `cycles` are (wall clock, outcome) rows;
        `details` are summary.json failure details as the box writes them."""
        name = REAL.format(stamp)
        folder = self.dest / "runs" / name
        folder.mkdir()
        details = details or ({f"grasp: full close - {failure} (jaw)": attempts - successes} if failure else {})
        (folder / "summary.json").write_text(json.dumps({"schema": "bam-rack-twin/pick-loop-v1-summary", "result": "complete",
                                                         "attempts": attempts, "successes": successes, "failures": {"details": details}}))
        rows = [{"cycle": n + 1, "look_number": n + 1, "wall_start": utc(clock), "outcome": outcome} for n, (clock, outcome) in enumerate(cycles)]
        (folder / "attempts.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))
        (self.dest / "runs" / f"{name}.log").write_text(log)
        clock = f"{stamp[:2]}:{stamp[2:4]}:{stamp[4:]}.0"
        self.line(clock, number, "planning")
        self.line(clock[:6] + "30.0", number, 'hand-over hold -> pick (rated25) {"out": "/home/bam/bam_rig_runs/%s"}' % name)
        self.line(end, number, rc if rc.startswith("rc 1, never") else f"{rc} (/home/bam/bam_rig_runs/{name})")
        return name

    def planned_nothing(self, number: int, start: str, end: str, text: str | None = None) -> None:
        self.line(start, number, "planning")
        self.line(end, number, text or PLAN.format(start[:8].replace(":", "")))


@pytest.fixture
def box(tmp_path, monkeypatch) -> Box:
    return Box(tmp_path, monkeypatch)


def _ended_rows(text: str) -> list[tuple[int, str]]:
    block = text.split("How the sessions ended", 1)[1].split("exit codes", 1)[0]
    return [(int(m.group(1)), m.group(2)) for m in re.finditer(r"^\s+(\d+)  (\S.*)$", block, re.M)]


def test_today_counts_the_sessions_that_ended_at_planning(box: Box):
    box.planned_nothing(1, "16:15:03.0", "16:15:21.0", LOOK_REFUSED)
    box.flew(7, "174137", "17:45:10.0", attempts=2, successes=1)
    box.planned_nothing(8, "17:45:19.0", "17:46:20.0")
    box.planned_nothing(9, "17:47:00.0", "17:47:50.0")
    box.line("17:48:30.0", 10, "planning")  # started, no later line yet
    text = robot_view.today("bam-arm", since=utc("16:00:00"), now=utc("17:50:00"), status=None, specs=box.specs)
    # the oracle is the arm log: 5 `planning` lines, of which 4 have an end (1 flew, 3 ended at planning) and 1 has none yet
    assert "4 sessions since" in text and "2 pick attempts in 1 of them, 1 picked" in text
    assert "3 of 4 sessions (75 %) ended without trying a pick" in text
    assert (3, "ended at planning: nothing admissible to plan  [look.nothing_admissible]") in _ended_rows(text)
    assert "1 more started and has no end line yet" in text and "session 10" in text
    reasons = text.split("Why sessions ended at planning", 1)[1]
    assert re.search(r"2  reason not read: its plan log is not pulled yet  \[PLAN_LOG_NOT_PULLED\]", reasons)
    assert re.search(r"1  the look itself was refused \(belt check\)  \[LOOK_REFUSED_BELT\]", reasons)


def test_today_rows_of_how_the_sessions_ended_sum_to_the_headline(box: Box):
    for n in range(14):  # 14 sessions, 14 different endings
        box.flew(n + 1, f"17{n:02d}00", f"17:{n:02d}:50.0", rc="rc 1", attempts=1, failure=f"claw/ending number {chr(65 + n)}")
    box.planned_nothing(15, "17:20:00.0", "17:20:40.0")
    box.planned_nothing(16, "17:21:00.0", "17:21:40.0")
    text = robot_view.today("bam-arm", since=utc("16:00:00"), now=utc("17:50:00"), status=None, specs=box.specs)
    assert "16 sessions since" in text
    rows = _ended_rows(text)
    assert sum(count for count, _words in rows) == 16, rows


def test_today_shows_a_session_the_pause_file_stopped(box: Box):
    box.flew(13, "162204", "16:23:56.0", rc=PAUSED)
    text = robot_view.today("bam-arm", since=utc("16:00:00"), now=utc("17:50:00"), status=None, specs=box.specs)
    assert (1, "held by PAUSE before the first cycle  [session.end]") in _ended_rows(text)
    assert "rc 1 x1" in text and "rc unknown" not in text and "complete" not in text


def test_today_right_now_prints_the_boxs_own_reason(box: Box):
    status = {"arm": {"phase": "PAUSE: holding at the session boundary", "mode": "run", "age_seconds": 4, "stale": False,
                      "why": "push next87 with the belt back on (session Robot pick rate optimization)"},
              "update_lock": {"phase": "ready"}}
    text = robot_view.today("bam-arm", since=utc("16:00:00"), now=utc("17:50:00"), status=status, specs=box.specs)
    right_now = next(line for line in text.splitlines() if "Right now" in line)
    assert "PAUSE: holding at the session boundary" in right_now
    assert "push next87 with the belt back on (session Robot pick rate optimization)" in right_now
    status["arm"]["why"] = ""  # the box gave no reason: nothing is invented in its place
    quiet = robot_view.today("bam-arm", since=utc("16:00:00"), now=utc("17:50:00"), status=status, specs=box.specs)
    assert "why: not stated by the box" in next(line for line in quiet.splitlines() if "Right now" in line)


def test_today_counts_refused_looks_against_every_look(box: Box):
    look = "[repick look] NOTHING ADMISSIBLE: 3 planned, 0 refused before planning; #325 at (-0.494, -0.147): CLUTTER_NOT_AN_ITEM: its object is no item\n"
    box.flew(7, "174137", "17:45:10.0", attempts=3, successes=1, log=look,
             cycles=(("17:42:00", "missed"), ("17:43:00", "success"), ("17:44:00", "refused")))
    text = robot_view.today("bam-arm", since=utc("16:00:00"), now=utc("17:50:00"), status=None, specs=box.specs)
    assert "Why looks found nothing to pick (1 of 3 looks)" in text
    assert re.search(r"1  the blob is not an item \(too few cells\)  \[CLUTTER_NOT_AN_ITEM\]", text)


# ---------------------------------------------------------------- --now: one calm screen, state apart from health

import copy  # noqa: E402

NOW_FIXTURES = Path(__file__).parent / "fixtures" / "now"   # GET /api/status and rerun.json as captured 2026-12-08 11:04 MST
T_NOW = 1_796_753_088.0                                      # 1 s after the discovery doc, 4 s after the arm's heartbeat
WHY = "A_TO_B WINDOW: filmed no-pick exercise for Zach (session Robot pick rate optimization)"
CAMERAS = ("RealSense D435 overhead", "RealSense D435 side", "RealSense D405", "OBSBOT Tiny 4K")
AGE = re.compile(r"\((?:[^()]|\([^()]*\))*\b(\d+(\.\d+)? (s|min|h) ago|no sample yet)\)$")


@pytest.fixture
def status() -> dict:
    return json.loads((NOW_FIXTURES / "status.json").read_text())


@pytest.fixture
def discovery() -> dict:
    return json.loads((NOW_FIXTURES / "discovery.json").read_text())


def _raw(box: Box, stamp: str, text: str) -> None:
    """An arm log line that is not a `session N:` line (PAUSE, release ...), `stamp` a full UTC stamp."""
    box.lines.append(f"{stamp} arm[run] {text}")
    (box.dest / "arm_log" / "arm_20261208.log").write_text("\n".join(box.lines) + "\n")


def _pulled(box: Box, seconds_ago: float) -> None:
    (box.dest / "box_status.json").write_text(json.dumps({"ok": True, "last_ok": T_NOW - seconds_ago, "free_bytes": 55e9, "size_bytes": 248e9}))


def _fact(text: str, label: str) -> str:
    return next(line for line in text.splitlines() if line.startswith(f"  {label}"))


def test_now_is_one_screen_with_state_apart_from_health(box: Box, status, discovery):
    _raw(box, "2026-12-08T17:58:38.262339000Z", 'release devices={"d435": "042222070792"} {"release": "e17878fa2a11a371a16f071465dfdc07", "pushed": "e17878fa2a11a371a16f071465dfdc07"}')
    _pulled(box, 40)
    text = robot_view.now_screen("bam-arm", now=T_NOW, status=status, discovery=discovery, specs=box.specs)
    lines = text.splitlines()
    assert len(lines) <= 40 and text.index("STATE") < text.index("HEALTH")
    state, health = text.split("HEALTH", 1)[0], text.split("HEALTH", 1)[1]
    # STATE: the phase, how long, and the box's own words for why
    assert "PAUSE: holding at the session boundary" in _fact(state, "Phase") and "for 6 min" in _fact(state, "Phase")
    assert WHY in _fact(state, "Why")
    setup = _fact(state, "Setup")
    assert "program bt" in setup and "belt step" in setup and "learned off" in setup
    assert "e17878fa" in _fact(state, "Release") and "pin name: not reported by the box" in _fact(state, "Release")
    session = _fact(state, "Session")
    assert "session 9" in session and "rc 0" in session and "5 attempts, 1 held" in session
    assert "0 sessions, 0 attempts, 0 held" in _fact(state, "Last 10 min")
    # HEALTH: a separate block; nothing in it is a guess
    assert "reachable" in _fact(health, "Box")
    assert "7 of 7" in _fact(health, "Boards") and "motor power: not reported by the box" in _fact(health, "Boards")
    for camera in CAMERAS:
        assert sum(camera in line for line in health.splitlines()) == 1, camera
    assert "streaming here" in next(line for line in health.splitlines() if "OBSBOT" in line)
    overhead = next(line for line in health.splitlines() if "D435 overhead" in line)
    assert "042222070792" in overhead and "not reported by the box" in overhead  # plugged into the box; streaming there is unknown
    assert "Box link" in health and "Flight rec" in health and "Control loop" in health and "Pulled" in health
    assert "STALE" not in text
    # every fact line carries its age
    for line in lines:
        if re.match(r"  \S", line):
            assert AGE.search(line), line


def test_now_marks_what_is_older_than_its_freshness_limit(box: Box, status, discovery):
    _pulled(box, 1200)
    old = copy.deepcopy(status)
    old["arm"].update(age_seconds=600, stale=True)
    old["recorder"].update(age_seconds=600, stale=True)
    for device in discovery["devices"]:
        if "OBSBOT" in device["label"]:
            device["last_t"] = T_NOW - 60
    text = robot_view.now_screen("bam-arm", now=T_NOW, status=old, discovery=discovery, specs=box.specs)
    for label in ("Phase", "Why", "Setup", "Boards", "Pulled"):
        assert "STALE" in _fact(text, label), label
    assert "10 min ago" in _fact(text, "Phase") and "20 min ago" in _fact(text, "Pulled")
    obsbot = next(line for line in text.splitlines() if "OBSBOT" in line)
    assert "STALE" in obsbot and "60 s ago" in obsbot
    assert "STALE" not in _fact(text, "Box link")  # the link's own sample is fresh: only what is old is marked


def test_now_without_the_status_page_says_so_and_prints_the_pulled_phase(box: Box, discovery):
    box.flew(9, "174625", "17:48:20.0", attempts=5, successes=1)
    _raw(box, "2026-12-08T17:58:39.462000000Z", "PAUSE: holding at the session boundary")
    _pulled(box, 40)
    text = robot_view.now_screen("bam-arm", now=T_NOW, status=None, discovery=discovery, specs=box.specs)
    assert "did not answer" in _fact(text, "Box")
    phase = _fact(text, "Phase")
    assert "PAUSE: holding at the session boundary" in phase and "pulled arm log" in phase and "STALE" in phase
    assert "unknown: the status page did not answer" in _fact(text, "Why")
    assert "unknown: the status page did not answer" in _fact(text, "Setup")
    assert "session 9" in _fact(text, "Session") and "pulled copy" in _fact(text, "Session")
    assert "unknown: the status page did not answer" in _fact(text, "Boards")


def test_now_never_fills_in_a_fact_the_box_did_not_report(box: Box, status, discovery):
    del status["arm"]["belt"], status["recorder"]["boards_live"]
    status["arm"]["why"] = ""
    status["recorder"]["live"].pop("session")
    text = robot_view.now_screen("bam-arm", now=T_NOW, status=status, discovery=discovery, specs=box.specs)
    assert "belt: not reported by the box" in _fact(text, "Setup") and "program bt" in _fact(text, "Setup")
    assert "not stated by the box" in _fact(text, "Why")
    assert "not reported by the box" in _fact(text, "Boards") and "7 of 7" not in _fact(text, "Boards")
    assert "no session pulled" in _fact(text, "Session")
    assert "no release line" in _fact(text, "Release")


def test_now_last_ten_minutes_counts_sessions_attempts_held_and_the_top_reasons(box: Box, status, discovery):
    look = "[repick look] NOTHING ADMISSIBLE: 3 planned, 0 refused before planning; #325 at (-0.494, -0.147): CLUTTER_NOT_AN_ITEM: its object is no item\n"
    box.flew(3, "162204", "16:23:56.0", attempts=4, successes=4, cycles=(("16:23:00", "success"),) * 4)  # an hour ago: outside the window
    # T_NOW is 18:04:48Z: the window opens at 17:54:48Z
    box.flew(7, "175500", "17:58:10.0", rc="rc 1", attempts=3, successes=1, failure="claw/closed on air", log=look * 3,
             cycles=(("17:56:00", "missed"), ("17:57:00", "success"), ("17:57:30", "missed")))
    box.planned_nothing(8, "17:58:19.0", "17:59:20.0")
    box.planned_nothing(9, "18:00:00.0", "18:00:50.0")
    box.planned_nothing(1, "18:01:00.0", "18:01:20.0", LOOK_REFUSED)
    _pulled(box, 40)
    text = robot_view.now_screen("bam-arm", now=T_NOW, status=status, discovery=discovery, specs=box.specs)
    assert "4 sessions, 3 attempts, 1 held" in _fact(text, "Last 10 min")
    block = text.split("Last 10 min", 1)[1].split("HEALTH", 1)[0]
    reasons = re.findall(r"(\d+) x (.+?)  \[([A-Z0-9_]+)\]", block)
    # the oracle, by hand: 3 refused looks, 2 failed attempts, 2 planning ends without a pulled log, 1 refused look-at-planning;
    # the top three, ties by code
    assert [(int(count), code) for count, _words, code in reasons] == [(3, "CLUTTER_NOT_AN_ITEM"), (2, "CLAW_CLOSED_ON_AIR"), (2, "PLAN_LOG_NOT_PULLED")]
    assert reasons[0][1] == "the blob is not an item (too few cells)"  # plain words first, the code id in brackets


def test_now_is_a_command(box: Box, status, discovery, monkeypatch, capsys):
    args = robot_view._parser().parse_args(["bam-arm", "--now"])
    assert args.now and not args.today
    with pytest.raises(SystemExit):
        robot_view._parser().parse_args(["bam-arm", "--now", "--today"])
    seen = {}
    monkeypatch.setattr(robot_view, "now_screen", lambda robot, **kwargs: seen.setdefault("robot", robot) and "the screen")
    assert robot_view.main(["bam-arm", "--now"]) == 0 and seen["robot"] == "bam-arm"
    assert "the screen" in capsys.readouterr().out


def test_now_without_the_status_page_reads_the_why_the_arm_logged(box: Box, discovery):
    # verbatim shape (2026-12-08T17:59:19Z): the PAUSE line carries the operator's reason as a JSON tail
    _raw(box, "2026-12-08T17:59:19.004648000Z", 'PAUSE: holding at the session boundary devices={"d435": "042222070792"} '
         '{"why": "A_TO_B WINDOW: filmed no-pick exercise for Zach (session Robot pick rate optimization)"}')
    text = robot_view.now_screen("bam-arm", now=T_NOW, status=None, discovery=discovery, specs=box.specs)
    phase, why = _fact(text, "Phase"), _fact(text, "Why")
    assert "PAUSE: holding at the session boundary" in phase and '{"why"' not in phase
    assert WHY in why and "pulled arm log" in why and "STALE" in why and "5 min ago" in why  # 329 s before T_NOW: not a live reading
    assert box_sessions.arm_lines(box.dest / "arm_log")[-1].data == {"why": WHY}


# ---------------------------------------------------------------- wave 2: the notes wave 1 left


def test_now_says_attempt_failures_in_plain_words_and_an_unworded_one_as_the_box_wrote_it(box: Box, status, discovery):
    # T_NOW is 18:04:48Z. Verbatim summary.json details (2026-12-08) plus one wording nobody has given a phrase
    box.flew(7, "175500", "17:58:10.0", rc="rc 1", attempts=6, successes=0,
             details={"grasp: dropped during the lift (no hold)": 3, "tracking: plant trip": 2, "grasp: wedged under the guard (J2 stalled)": 1},
             cycles=tuple((f"17:5{n}:00", "missed") for n in range(6, 8)) * 3)
    _pulled(box, 40)
    text = robot_view.now_screen("bam-arm", now=T_NOW, status=status, discovery=discovery, specs=box.specs)
    block = text.split("Last 10 min", 1)[1].split("HEALTH", 1)[0]
    rows = {code: (int(count), words) for count, words, code in re.findall(r"(\d+) x (.+?)  \[([A-Z0-9_]+)\]", block)}
    assert rows["DROPPED_DURING_THE_LIFT_NO_HOLD"] == (3, "the claw was empty after the lift (nothing held)")
    assert rows["PLANT_TRIP"][0] == 2 and "safety trip stopped the arm" in rows["PLANT_TRIP"][1]
    assert rows["WEDGED_UNDER_THE_GUARD_J2_STALLED"] == (1, "wedged under the guard (J2 stalled)")  # the box's words, whole
    assert "dropped during the lift no hold" not in text and "wedged under the guard j2 stalled" not in text
    # --today names the same failure in the same words
    day = robot_view.today("bam-arm", now=T_NOW, since=utc("00:00:00.0"), status=None, specs=box.specs)
    assert "mostly the claw was empty after the lift (nothing held)  [pick.attempts: DROPPED_DURING_THE_LIFT_NO_HOLD]" in day


def test_now_does_not_time_a_phase_from_an_older_identical_phase(box: Box, status, discovery):
    # the arm held at 17:30, ran session 9, and holds again: the pull has session 9's lines but not the second PAUSE line
    _raw(box, "2026-12-08T17:30:00.000000000Z", "PAUSE: holding at the session boundary")
    box.flew(9, "174625", "17:48:20.0", attempts=5, successes=1)
    _pulled(box, 40)
    del status["recorder"]["live"]["phase_since"]  # the box recorder does not time this phase
    phase = _fact(robot_view.now_screen("bam-arm", now=T_NOW, status=status, discovery=discovery, specs=box.specs), "Phase")
    assert "PAUSE: holding at the session boundary" in phase
    assert "for 35 min" not in phase and not re.search(r"\bfor \d", phase)  # 17:30 is the OLDER hold: never its duration
    # what IS known: it began after the newest pulled line (session 9's rc line, 17:48:20Z = 16 min before T_NOW)
    assert f"began after {robot_view._clock(utc('17:48:20.0'))}" in phase and "under 16 min ago" in phase
    assert "its own line is not in the pulled arm log yet" in phase
    assert AGE.search(phase)


def test_now_times_a_phase_from_the_first_line_of_its_run_in_the_pulled_arm_log(box: Box, status, discovery):
    box.flew(9, "174625", "17:48:20.0", attempts=5, successes=1)
    _raw(box, "2026-12-08T17:58:39.000000000Z", "PAUSE: holding at the session boundary")
    _raw(box, "2026-12-08T17:59:19.000000000Z", "PAUSE: holding at the session boundary")  # the same hold, logged again 40 s on
    _pulled(box, 40)
    del status["recorder"]["live"]["phase_since"]
    phase = _fact(robot_view.now_screen("bam-arm", now=T_NOW, status=status, discovery=discovery, specs=box.specs), "Phase")
    assert "for 6 min" in phase and "by the pulled arm log" in phase  # 369 s since 17:58:39, not 329 s since the repeat


def test_find_prints_a_paused_sessions_end_in_the_boxs_words(box: Box):
    box.flew(13, "162204", "16:23:56.0", rc=PAUSED)
    view = robot_view.plan("bam-arm", run="162204", live=False, specs=box.specs, runs=[])
    text = robot_view.describe(view)
    assert "session 13 ended: held by PAUSE before the first cycle (rc 1) [session.end]" in text
    assert "ended: rc 1 (rc 1)" not in text


TRIP = "any coded error: pick.trip_recovery box_recorder"
STOPPED = "arm stopped: arm.phase box_recorder"
T_DUMPS = 1_796_000_000.0


def _dumped(tmp_path: Path, rows: tuple[tuple[str, str, float], ...]) -> catalog.RobotSpec:
    """Each row (letter, the box's reason, when the box wrote its dump): the box's own dump, the `box.dump` event the
    workstation got 8 s later, and the ring the workstation kept because of it 13 s after the box's."""
    box_dir, here = tmp_path / "minipc", tmp_path / "workstation"
    for root in (box_dir, here):
        (root / "dumps" / "2026-11-29").mkdir(parents=True)
    events = []
    for letter, reason, wall in rows:
        for root, name, why, written in ((box_dir, f"dump_{letter}_box-own.rrd", reason, wall),
                                         (here, f"dump_{letter}_box-dump.rrd", "box dump: box.dump box:cell-test", wall + 13)):
            (root / "dumps" / "2026-11-29" / name).write_bytes(b"rrd")
            with (root / "dumps" / "index.jsonl").open("a") as index:
                index.write(json.dumps({"path": str(root / "dumps" / "2026-11-29" / name), "reason": why, "wall": written, "seconds": 300.0,
                                        "fault": True}) + "\n")
        events.append({"wall": wall + 8, "code": "box.dump", "level": "WARN", "source": "box:cell-test",
                       "text": f"the arm's box dumped its ring: {reason}",
                       "args": {"reason": reason, "box_path": f"/recorder/dumps/2026-11-29/dump_{letter}_box-own.rrd"}})
    (here / "events.jsonl").write_text("".join(json.dumps(row) + "\n" for row in events))
    return catalog.RobotSpec("arm", "test arm", (catalog.RecorderSource("workstation", here), catalog.RecorderSource("minipc", box_dir)))


def test_find_lists_a_box_dump_pair_as_one_row_and_still_loads_both_files(tmp_path: Path):
    spec = _dumped(tmp_path, (("a", TRIP, T_DUMPS + 1000), ("b", STOPPED, T_DUMPS + 2000)))
    view = robot_view.plan("arm", between=(str(T_DUMPS), str(T_DUMPS + 3000)), live=False, specs=(spec,), runs=[])
    rows = [line for line in robot_view.describe(view, moments=False).splitlines() if line.startswith("  dump")]
    assert len(rows) == 2, rows  # two box dumps, each with its workstation copy: two rows, not four
    assert all("(box ring + workstation ring)" in row for row in rows) and TRIP in rows[0] and STOPPED in rows[1]
    listed = robot_view.found(view)["items"]
    assert [item["id"] for item in listed] == ["dump_a_box-own", "dump_b_box-own"]
    assert [Path(p).name for p in listed[0]["extra"]["files"]] == ["dump_a_box-own.rrd", "dump_a_box-dump.rrd"]
    # NOT folded where files are loaded: the viewer still reads all four rings
    assert sorted(path.name for path in view.files) == ["dump_a_box-dump.rrd", "dump_a_box-own.rrd", "dump_b_box-dump.rrd", "dump_b_box-own.rrd"]
    assert len([item for item in view.items if item.kind == "dump"]) == 4


def test_only_a_real_fault_is_called_a_fault_dump(tmp_path: Path):
    spec = _dumped(tmp_path, (("a", TRIP, T_DUMPS + 1000), ("b", STOPPED, T_DUMPS + 2000)))
    dumps = {item.id: item for item in catalog.timeline("arm", specs=(spec,), runs=[], kinds=("dump",))}
    assert robot_view.dump_words(dumps["dump_a_box-own"]) == "fault dump" and robot_view.dump_words(dumps["dump_a_box-dump"]) == "fault dump"
    # an operator pause dumps the ring flagged like a fault; it is a dump, not a fault dump (the box's and the copy alike)
    assert robot_view.dump_words(dumps["dump_b_box-own"]) == "dump" and robot_view.dump_words(dumps["dump_b_box-dump"]) == "dump"
    lone = Item("arm", "dump", "dump_x", 0.0, 1.0, "box dump: box.dump box:cell-test", None, "workstation", {"fault": True, "real_fault": None})
    assert robot_view.dump_words(lone) == "dump (cause not recorded here)"
    assert robot_view.dump_words(Item("arm", "dump", "dump_old", 0.0, 1.0, "fault can_12 code 37", None, "bench", {"fault": True})) == "fault dump"


def test_last_fault_header_shows_the_boxs_own_dump_time_and_reason(tmp_path: Path):
    spec = _dumped(tmp_path, (("a", TRIP, T_DUMPS + 1000), ("b", STOPPED, T_DUMPS + 2000)))
    view = robot_view.plan("arm", last_fault=True, live=False, specs=(spec,), runs=[])
    assert f"last fault: {TRIP}" in view.title
    assert catalog.iso(T_DUMPS + 1000) in view.title and catalog.iso(T_DUMPS + 1013) not in view.title  # when the BOX dumped
    assert view.cursor == T_DUMPS + 1000 - robot_view.AFTERMATH_S
    assert (view.focus, view.start, view.end) == ((T_DUMPS + 700, T_DUMPS + 1013), T_DUMPS + 700 - robot_view.FAULT_PAD_S,
                                                  T_DUMPS + 1013 + robot_view.FAULT_PAD_S)
    assert sorted(path.name for path in view.files) == ["dump_a_box-dump.rrd", "dump_a_box-own.rrd"]  # both rings load


def test_last_fault_header_does_not_call_a_stop_a_fault(tmp_path: Path):
    spec = _dumped(tmp_path, (("b", STOPPED, T_DUMPS + 2000),))
    view = robot_view.plan("arm", last_fault=True, live=False, specs=(spec,), runs=[])
    assert "no real fault in the catalog" in view.title and f"newest flagged dump: {STOPPED}" in view.title
    assert "last fault:" not in view.title
    summary = catalog.robots((spec,), runs=[])[0]
    listing = robot_view.describe_robots([summary])
    assert "last fault" not in listing and "newest flagged dump (not a fault)" in listing
