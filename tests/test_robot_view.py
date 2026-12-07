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
