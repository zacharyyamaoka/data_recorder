"""run/1.1 acceptance (docs/peps/0001-run-1.1-time-chunks-and-events.md): 60 s time chunks, first-class events with a
sidecar index, and stitched reads across chunks and runs — each checked against a brute-force oracle built with the
stock `mcap` reader over every shard, never against data_recorder's own reader."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest
from mcap.reader import make_reader

from data_recorder import runs
from robot_msgs.data import RecordingRef, Window

T0 = 1_764_500_000.0  # an epoch instant on a whole minute (1764500000 % 60 == 20 → shifted below)
T0 = T0 - T0 % 60
RATE_HZ = 50.0


@pytest.fixture
def root(tmp_path: Path, monkeypatch) -> Path:
    monkeypatch.setenv("ROBOT_RUNS_ROOT", str(tmp_path / "runs"))
    monkeypatch.setenv("ROBOT_RUNS_ROOTS_FILE", str(tmp_path / "no-roots"))
    monkeypatch.setenv("ROBOT_RUNS_LIVE", "off")  # never stream test runs into the live cell viewer
    return tmp_path / "runs"


# ---------------------------------------------------------------- the oracle: stock mcap, every shard, no shortcuts


def oracle(paths: list[Path], start: float = float("-inf"), end: float = float("inf"),
           topics: set[str] | None = None) -> list[tuple[str, int, dict]]:
    rows = []
    for path in paths:
        for shard in sorted(path.glob("*.mcap")):
            with open(shard, "rb") as handle:
                for _, channel, message in make_reader(handle).iter_messages():
                    # WHY nanoseconds: an edge at t is the message the writer stamped round(t * 1e9); comparing in
                    # seconds after / 1e9 drops it 1 ulp early at epoch scale (found by the track's ruler v1, I-017).
                    inside = _ns(start) <= message.log_time <= _ns(end)
                    if inside and (topics is None or channel.topic in topics):
                        rows.append((channel.topic, message.log_time, json.loads(message.data)))
    return sorted(rows, key=lambda r: (r[1], r[0], json.dumps(r[2], sort_keys=True)))


def _ns(t: float) -> float:
    return t if t in (float("inf"), float("-inf")) else int(round(t * 1e9))


def as_rows(messages) -> list[tuple[str, int, dict]]:
    return sorted(((m.topic, m.t_ns, m.value) for m in messages),
                  key=lambda r: (r[1], r[0], json.dumps(r[2], sort_keys=True)))


def seed(name: str, start: float, seconds: float, grasps: list[tuple[float, str]], **options) -> runs.Run:
    """A run logging two topics at 50 Hz from `start` for `seconds`, with grasp events at (offset, outcome)."""
    with runs.record(name, kind="dev", backend="sim", **options) as run:
        steps = int(seconds * RATE_HZ)
        pending = sorted(grasps)
        for step in range(steps):
            t = start + step / RATE_HZ
            while pending and start + pending[0][0] <= t:
                offset, outcome = pending.pop(0)
                run.event("grasp", t=start + offset, outcome=outcome, force_n=3.5)
            run.log("/joints/q", {"position": step * 0.001, "i": step}, t=t)
            if step % 5 == 0:
                run.log("/gripper", {"width_m": 0.04, "i": step}, t=t)
    return run


# ---------------------------------------------------------------- 1. standard time chunks


def test_a_run_is_cut_into_aligned_60s_chunks(root: Path):
    run = seed("chunks", T0 + 30.0, 150.0, [])  # 30 s into one minute → spans minutes 0,1,2 (+ the tail of 2)
    manifest = json.loads((run.path / "run.json").read_text())
    assert manifest["schema"] == "run/1" and manifest["minor"] == 1
    mcaps = [f for f in manifest["files"] if f["format"] == "mcap"]
    assert [f["path"] for f in mcaps] == ["run.0001.mcap", "run.0002.mcap", "run.0003.mcap"]
    for f in mcaps:  # each chunk lies inside one aligned minute of log time, and says so in run.json
        assert (f["t_start"] // 60) == (f["t_end"] // 60), f
    assert mcaps[0]["t_start"] == pytest.approx(T0 + 30.0) and mcaps[-1]["t_end"] == pytest.approx(T0 + 180.0 - 1 / RATE_HZ)
    chunks = runs.chunks(run.path)
    assert [c.path.name for c in chunks] == [f["path"] for f in mcaps] and all(c.closed for c in chunks)
    # every chunk is a complete MCAP a stock reader opens; together they hold every message, once
    assert len(oracle([run.path], topics={"/joints/q"})) == int(150.0 * RATE_HZ)


def test_sim_time_chunks_by_log_time_not_wall_time(root: Path):
    with runs.record("fast sim", kind="sim", backend="mujoco") as run:
        for step in range(5 * 60 * 10):  # 5 min of sim time at 10 Hz, written in well under a second of wall time
            run.log("/q", {"i": step}, t=step / 10.0)
    # run/1.2: run-relative t is stored on the absolute clock, so 300 s cut on whole UTC minutes is 5 or 6 chunks
    found = runs.chunks(run.path)
    assert len(found) in (5, 6) and all(c.t_start // 60 == c.t_end // 60 for c in found)


# ---------------------------------------------------------------- 2. first-class events


def test_events_are_in_the_mcap_and_in_the_sidecar(root: Path):
    run = seed("events", T0, 130.0, [(10.0, "ok"), (70.5, "fail"), (125.0, "fail")])
    in_mcap = [row for row in oracle([run.path], topics={"/events"})]
    assert [(r[2]["name"], r[2]["fields"]["outcome"]) for r in in_mcap] == [("grasp", "ok"), ("grasp", "fail"), ("grasp", "fail")]
    assert in_mcap[1][2]["_type"] == "data_recorder/Event" and in_mcap[1][1] == int(round((T0 + 70.5) * 1e9))
    lines = [json.loads(line) for line in (run.path / "events.jsonl").read_text().splitlines()]
    assert [line["chunk"] for line in lines] == ["run.0001.mcap", "run.0002.mcap", "run.0003.mcap"]
    found = runs.events("grasp", where={"outcome": "fail"})
    assert [(e.start, e.fields["force_n"], e.run_id) for e in found] == [(T0 + 70.5, 3.5, run.run_id), (T0 + 125.0, 3.5, run.run_id)]
    assert runs.events("grasp", where={"force_n": lambda v: v > 3.0}, runs=[run.path])[0].start == T0 + 10.0
    assert found[0].to_event().trigger_id == "grasp" and dict(found[0].to_event().labels)["outcome"] == "fail"


def test_events_query_never_reads_the_mcap(root: Path, monkeypatch):
    run = seed("sidecar only", T0, 70.0, [(5.0, "fail")])
    monkeypatch.setattr(runs, "make_reader", None)  # any MCAP read now crashes
    monkeypatch.setattr(runs, "StreamReader", None)
    assert [e.start for e in runs.events("grasp", runs=[run.run_id])] == [T0 + 5.0]


def test_events_rebuilt_from_the_mcap_when_the_sidecar_is_gone(root: Path):
    run = seed("no sidecar", T0, 70.0, [(5.0, "fail"), (65.0, "ok")])
    (run.path / "events.jsonl").unlink()
    assert [(e.start, e.fields["outcome"], e.chunk) for e in runs.events(runs=[run.path])] == [
        (T0 + 5.0, "fail", "run.0001.mcap"), (T0 + 65.0, "ok", "run.0002.mcap")]


def test_span_events_and_reserved_names(root: Path):
    with runs.record("span") as run:
        run.event("pick", t=12.0, end=14.5, outcome="ok")
        with pytest.raises(ValueError):
            run.event("pick", t=1.0, chunk="mine")
        with pytest.raises(ValueError):
            run.event("pick", t=2.0, end=1.0)
    (pick,) = runs.events("pick", runs=[run.path])
    t0 = json.loads((run.path / "run.json").read_text())["t0_epoch"]  # run/1.2: events come back absolute
    assert (round(pick.start - t0, 6), round(pick.end - t0, 6)) == (12.0, 14.5)


# ---------------------------------------------------------------- 3. stitched reads across chunks and runs


def test_load_stitches_a_window_across_chunks_and_runs(root: Path):
    first = seed("run a", T0, 200.0, [])            # minutes 0..3
    second = seed("run b", T0 + 260.0, 200.0, [])   # minutes 4..7, after a 60 s gap
    window = (T0 + 150.0, T0 + 330.0)               # crosses 2 chunks of run a, the gap, 2 chunks of run b
    got = list(runs.load(window=window, topics=["/joints/q", "/gripper"]))
    assert as_rows(got) == oracle([first.path, second.path], *window, {"/joints/q", "/gripper"})
    assert [m.t for m in got] == sorted(m.t for m in got)  # one time-ordered stream
    assert {m.run_id for m in got} == {first.run_id, second.run_id}
    assert got[0].t == pytest.approx(window[0]) and got[-1].t == pytest.approx(window[1])  # inclusive ends
    ref = RecordingRef(store="runs", key="x", start=window[0], end=window[1])
    assert as_rows(runs.load(window=ref, topics=["/joints/q", "/gripper"])) == as_rows(got)


def test_overlapping_runs_interleave_in_time_order(root: Path):
    """Two robots recording the same minutes: one stream, ordered by t across both runs."""
    left = seed("robot left", T0, 90.0, [])
    right = seed("robot right", T0 + 0.01, 90.0, [])  # offset half a sample, so every message has its own t
    got = list(runs.load(window=(T0 + 50.0, T0 + 70.0), topics=["/joints/q"], runs=[left.run_id, right.run_id]))
    assert [m.t_ns for m in got] == sorted(m.t_ns for m in got)
    assert [m.run_id for m in got[:4]] == [left.run_id, right.run_id, left.run_id, right.run_id]
    assert as_rows(got) == oracle([left.path, right.path], T0 + 50.0, T0 + 70.0, {"/joints/q"})


def test_load_opens_only_the_chunks_the_window_touches(root: Path, monkeypatch):
    run = seed("lazy", T0, 300.0, [])  # 5 chunks
    opened: list[str] = []
    real_open = runs._open_chunk
    monkeypatch.setattr(runs, "_open_chunk", lambda path: (opened.append(Path(path).name), real_open(path))[1])
    list(runs.load(window=(T0 + 125.0, T0 + 130.0), runs=[run.run_id]))
    assert opened == ["run.0003.mcap"]


def test_query_failed_grasps_plus_minus_2s_across_runs(root: Path):
    first = seed("picks a", T0, 190.0, [(30.0, "ok"), (59.0, "fail"), (150.0, "fail")])   # 59 s ± 2 crosses a chunk
    second = seed("picks b", T0 + 400.0, 130.0, [(20.0, "fail"), (100.0, "ok")])
    clips = runs.query("grasp", where={"outcome": "fail"}, pad_s=2.0, topics=["/joints/q"])
    assert [(c.event.run_id, c.event.start) for c in clips] == [
        (first.run_id, T0 + 59.0), (first.run_id, T0 + 150.0), (second.run_id, T0 + 420.0)]
    for clip in clips:
        assert (clip.start, clip.end) == (clip.event.start - 2.0, clip.event.end + 2.0)
        assert as_rows(clip.messages) == oracle([clip.event.path], clip.start, clip.end, {"/joints/q"})
        assert len(clip.messages) == int(4.0 * RATE_HZ) + 1
    padded = runs.query("grasp", where={"outcome": "ok"}, pad_s=Window(before_s=1.0, after_s=3.0), topics=["/gripper"])
    assert [(c.start, c.end) for c in padded] == [(T0 + 29.0, T0 + 33.0), (T0 + 499.0, T0 + 503.0)]


def test_a_crashed_run_is_stitched_too(root: Path):
    """A killed writer leaves closed chunks plus one footerless one; load() reads all of it up to the last flush."""
    child = f"""
import os, time
os.environ['ROBOT_RUNS_ROOT'] = {str(root)!r}; os.environ['ROBOT_RUNS_LIVE'] = 'off'
from data_recorder import runs
runs.FLUSH_EVERY_S = 0.0
run = runs.record('crashes')
for step in range(150 * 50):
    t = {T0} + step / 50
    run.log('/joints/q', {{'i': step}}, t=t)
    if step == 100 * 50:
        run.event('grasp', t=t, outcome='fail')
time.sleep(4.0)  # the writer catches up (seconds under load), then chunk 0 idles OPEN_WALL_S (2 s) and closes
print(run.path, flush=True)
time.sleep(60)
"""
    process = subprocess.Popen([sys.executable, "-c", child], stdout=subprocess.PIPE, text=True)
    try:
        path = Path(process.stdout.readline().strip())
        process.kill()
    finally:
        process.wait()
    chunks = runs.chunks(path)
    assert [c.closed for c in chunks] == [True, False, False]  # the newest OPEN_CHUNKS stay open for late messages
    got = list(runs.load(window=(T0 + 50.0, T0 + 149.0), runs=[path], topics=["/joints/q"]))
    assert [m.value["i"] for m in got] == list(range(50 * 50, 149 * 50 + 1))
    (clip,) = runs.query("grasp", pad_s=2.0, runs=[path], topics=["/joints/q"])
    assert len(clip.messages) == 201


def test_run_1_folders_still_load(root: Path, monkeypatch):
    """A run/1 folder (bare run.mcap, no minor, no t_start, no events.jsonl) reads through the new API."""
    monkeypatch.setattr(runs, "CHUNK_S", None)  # the run/1 writer: one shard, no time cuts
    with runs.record("old") as run:
        for step in range(100):
            run.log("/q", {"i": step}, t=T0 + step)
    manifest = json.loads((run.path / "run.json").read_text())
    shard = run.path / manifest["files"][0]["path"]
    shard.rename(run.path / "run.mcap")
    manifest.pop("minor", None)
    manifest["files"] = [{"path": "run.mcap", "bytes": 1, "format": "mcap"}]
    (run.path / "run.json").write_text(json.dumps(manifest))
    (run.path / "events.jsonl").unlink(missing_ok=True)
    assert [m.value["i"] for m in runs.load(window=(T0 + 10, T0 + 12), runs=[run.path])] == [10, 11, 12]
    assert list(runs.events(runs=[run.path])) == []


# ---------------------------------------------------------------- 4. fidelity tiers


def test_low_fidelity_thins_each_topic_but_never_events(root: Path):
    from robot_msgs.data import Fidelity

    run = seed("low", T0, 20.0, [(5.0, "fail")], fidelity=Fidelity(rate_hz=2.0, image_rate_hz=0.2))
    manifest = json.loads((run.path / "run.json").read_text())
    assert manifest["fidelity"] == {"tier": "low", "rate_hz": 2.0}
    counts = {}
    for topic, _, _ in oracle([run.path]):
        counts[topic] = counts.get(topic, 0) + 1
    assert counts["/joints/q"] == 40 and counts["/gripper"] == 40 and counts["/events"] == 1


def test_load_falls_back_to_low_rate_where_full_rate_is_gone(root: Path):
    from robot_msgs.data import Fidelity

    low = seed("always on", T0, 180.0, [], fidelity=Fidelity(rate_hz=2.0, image_rate_hz=0.2))
    full = seed("full burst", T0 + 60.0, 30.0, [])
    got = list(runs.load(window=(T0 + 50.0, T0 + 100.0), topics=["/joints/q"]))
    tiers = [(m.t, m.tier) for m in got]
    assert all(tier == "low" for t, tier in tiers if t < T0 + 60.0 or t > T0 + 90.0 - 1 / RATE_HZ)
    assert all(tier == "full" for t, tier in tiers if T0 + 60.0 <= t <= T0 + 90.0 - 1 / RATE_HZ)
    assert sum(tier == "full" for _, tier in tiers) == int(30 * RATE_HZ)
    assert as_rows(m for m in got if m.tier == "low") == [
        r for r in oracle([low.path], T0 + 50.0, T0 + 100.0, {"/joints/q"})
        if not (T0 + 60.0 <= r[1] / 1e9 <= T0 + 90.0 - 1 / RATE_HZ)]
    assert {m.run_id for m in runs.load(window=(T0 + 50.0, T0 + 100.0), topics=["/joints/q"], fidelity="full")} == {full.run_id}
    assert {m.run_id for m in runs.load(window=(T0 + 50.0, T0 + 100.0), topics=["/joints/q"], fidelity="low")} == {low.run_id}


def test_a_retired_chunk_is_a_gap_not_an_error(root: Path):
    """A chunk file removed after close (the Storage Monitor's draft run/1.2 retires chunk by chunk) leaves a gap:
    load() returns the rest, events() still lists the event that sat in it."""
    run = seed("partly retired", T0, 180.0, [(90.0, "fail")])
    (run.path / "run.0002.mcap").unlink()
    got = list(runs.load(window=(T0 + 50.0, T0 + 130.0), runs=[run.path], topics=["/joints/q"]))
    assert {int(m.t - T0) // 60 for m in got} == {0, 2}
    assert [c.path.name for c in runs.chunks(run.path)] == ["run.0001.mcap", "run.0003.mcap"]
    assert [e.chunk for e in runs.events(runs=[run.path])] == ["run.0002.mcap"]
    assert {int(t - T0) // 60 for topic, t, _ in runs.read_messages(run.path)} == {0, 2}
    window = (T0 + 50.0, T0 + 130.0)
    assert [g.reason for g in runs.gaps(window, runs=[run.path])] == ["missing"]
    with open(run.path / "chunks.jsonl", "a") as states:  # draft run/1.2: storage-monitor says why it is gone
        states.write(json.dumps({"path": "run.0002.mcap", "state": "uploaded"}) + "\n")
    assert [g.reason for g in runs.gaps(window, runs=[run.path])] == ["in_pool"]  # robot_msgs Availability (was "offsite")
    with open(run.path / "chunks.jsonl", "a") as states:
        states.write(json.dumps({"path": "run.0002.mcap", "state": "deleted"}) + "\n")
    assert [(g.reason, g.chunk) for g in runs.gaps(window, runs=[run.path])] == [("retired", "run.0002.mcap")]
    with open(run.path / "chunks.jsonl", "a") as states:  # the downloader: it never left the robot, ask the robot
        states.write(json.dumps({"path": "run.0002.mcap", "state": "at_edge"}) + "\n")
    assert [g.reason for g in runs.gaps(window, runs=[run.path])] == ["at_edge"]


# ---------------------------------------------------------------- 5. partial caches and gaps say so (the downloader's case)


def partial_cache(run: runs.Run, keep: set[str]) -> None:
    """What the downloader leaves: run.json and events.jsonl intact, only the chunks a query needed."""
    for shard in run.path.glob("run.*.mcap"):
        if shard.name not in keep:
            shard.unlink()


def test_a_partial_cache_reports_its_missing_chunks(root: Path):
    run = seed("cached", T0, 180.0, [(30.0, "fail"), (90.0, "fail"), (150.0, "ok")])
    partial_cache(run, {"run.0001.mcap", "run.0003.mcap"})
    clips = runs.query("grasp", where={"outcome": "fail"}, pad_s=2.0, topics=["/joints/q"])
    assert [c.event.start for c in clips] == [T0 + 30.0, T0 + 90.0]  # the event index survives the missing chunk
    assert clips[0].gaps == [] and len(clips[0].messages) == 201
    assert clips[1].messages == []
    (gap,) = clips[1].gaps
    assert (gap.reason, gap.chunk, gap.run_id) == ("missing", "run.0002.mcap", run.run_id)
    assert (gap.start, gap.end) == (T0 + 88.0, T0 + 92.0)  # clipped to the window asked for
    with pytest.warns(runs.GapWarning, match="run.0002.mcap"):
        got = list(runs.load(window=(T0 + 50.0, T0 + 130.0), runs=[run.path], topics=["/joints/q"]))
    assert as_rows(got) == oracle([run.path], T0 + 50.0, T0 + 130.0, {"/joints/q"})  # nothing invented
    with pytest.raises(runs.GapError):
        list(runs.load(window=(T0 + 50.0, T0 + 130.0), runs=[run.path], on_gap="raise"))
    missing = [c for c in runs.chunks(run.path, include_missing=True) if not c.present]
    assert [c.path.name for c in missing] == ["run.0002.mcap"]


def test_a_window_with_no_data_says_so_instead_of_returning_empty(root: Path):
    seed("early", T0, 70.0, [])
    window = (T0 + 1000.0, T0 + 1010.0)
    assert [(g.reason, g.start, g.end) for g in runs.gaps(window)] == [("unrecorded", *window)]
    with pytest.warns(runs.GapWarning, match="unrecorded"):
        assert list(runs.load(window=window)) == []
    # a window that is fully covered reports nothing; chunk edges inside one run are not gaps
    assert runs.gaps((T0 + 10.0, T0 + 65.0)) == []


def test_each_chunk_carries_a_summary_of_what_is_in_it(root: Path):
    run = seed("summary", T0, 130.0, [(10.0, "ok"), (20.0, "fail"), (70.0, "fail")])
    manifest = json.loads((run.path / "run.json").read_text())
    for entry in [f for f in manifest["files"] if f["format"] == "mcap"]:
        counts: dict[str, int] = {}
        with open(run.path / entry["path"], "rb") as handle:
            for _, channel, message in make_reader(handle).iter_messages():
                counts[channel.topic] = counts.get(channel.topic, 0) + 1
        assert entry["topics"] == counts
    assert [f.get("events") for f in manifest["files"] if f["format"] == "mcap"] == [{"grasp": 2}, {"grasp": 1}, {}]
    first = runs.chunks(run.path)[0]
    assert first.topics["/joints/q"] == 3000 and first.events == {"grasp": 2}


def test_mcap_chunks_inside_a_file_stay_about_128_kib(root: Path):
    """Seek precision inside a 60 s file comes from MCAP's own chunks, 128 KiB since 2026-12-01 (1.8x faster window
    queries than the 1 MiB default for ~1 % on disk; PEP 0001 s9)."""
    with runs.record("heavy") as run:
        for step in range(60):
            run.log("/blob", {"payload": os.urandom(50_000).hex()}, t=T0 + step)  # ~6 MB in one minute
    (only,) = runs.chunks(run.path)
    with open(only.path, "rb") as handle:
        indexes = make_reader(handle).get_summary().chunk_indexes
    # 6 MB of 100 kB messages: one message past 128 KiB closes a chunk, so each holds ~2 (an index entry per ~230 kB)
    assert len(indexes) >= 20 and max(i.uncompressed_size for i in indexes) < 512 * 1024


def test_a_message_exactly_on_a_padded_edge_is_in_the_clip(root: Path):
    """Regression (Data Save/Load ruler v1, I-017): at epoch scale log_time / 1e9 can land 1 ulp outside an edge the
    producer logged exactly, so clips lost their first or last message. Every quarter-second edge must hold."""
    with runs.record("edges", kind="sim") as run:
        for step in range(4 * 120):  # 4 Hz for two minutes, every stamp on a quarter second
            t = T0 + step / 4
            if step % 7 == 3 and 8 <= step <= 4 * 110:
                run.event("tick", t=t)
            run.log("/q", {"i": step}, t=t)
    for pad in (0.25, 0.5, 1.75, 2.0):
        for clip in runs.query("tick", pad_s=pad, runs=[run.path], topics=["/q"]):
            assert len(clip.messages) == int(round(2 * pad * 4)) + 1, (pad, clip.event.start - T0)
            assert as_rows(clip.messages) == oracle([run.path], clip.start, clip.end, {"/q"})
