"""The writer never blocks the robot (ruler v2's log_stall) and every message lands in the chunk of its own t.

- `Run.log()` / `Run.event()` only enqueue; a writer thread owns encoding, chunk routing, flush, shard close, live
  fan-out. A slow disk or a stalled viewer never reaches the caller; `close()` is bounded.
- Routing (dashboard-session bug, 2026-11-30): a FUTURE-t event moved the writer to the last chunk and everything after
  it, the t=0 samples included, piled into that chunk. Now each message goes to its own chunk; a small window of chunks
  stays open; a message later than the window goes to the oldest open chunk, is counted, and is still found by time.
Checked with the stock mcap reader."""

from __future__ import annotations

import json
import socket
import threading
import time
from pathlib import Path

import pytest
from mcap.reader import make_reader

from data_recorder import live, runs
from test_run_chunks_events import T0, as_rows, oracle, root  # noqa: F401 (root is a fixture)


def per_file(path: Path) -> dict[str, dict[str, int]]:
    """{file: {topic: messages}} by the stock reader."""
    found = {}
    for shard in sorted(path.glob("run.*.mcap")):
        counts: dict[str, int] = {}
        with open(shard, "rb") as handle:
            for _, channel, _ in make_reader(handle).iter_messages():
                counts[channel.topic] = counts.get(channel.topic, 0) + 1
        found[shard.name] = counts
    return found


def minute_of(path: Path) -> dict[str, set[int]]:
    found = {}
    for shard in sorted(path.glob("run.*.mcap")):
        with open(shard, "rb") as handle:
            found[shard.name] = {int(m.log_time / 1e9 // 60) for _, _, m in make_reader(handle).iter_messages()}
    return found


def test_a_planned_future_event_does_not_drag_the_samples(root: Path):
    with runs.record("planned") as run:
        run.event("plan", t=T0 + 140.0, end=T0 + 145.0, step="place")  # planned before anything happens
        for step in range(150 * 50):
            run.log("/joints", {"i": step}, t=T0 + step / 50)
    files = per_file(run.path)
    joints = sorted(counts.get("/joints", 0) for counts in files.values())
    assert joints == [1500, 3000, 3000], files  # one minute of samples per file, not 1.4 KB / 1.4 KB / 2 MB
    assert all(len(minutes) == 1 for minutes in minute_of(run.path).values())  # chunk N holds [N*60, (N+1)*60)
    (plan,) = runs.events("plan", runs=[run.path])
    assert minute_of(run.path)[plan.chunk] == {int((T0 + 140.0) // 60)}


def test_an_event_logged_at_its_end_lands_in_its_start_chunk(root: Path):
    with runs.record("at end") as run:
        for step in range(130 * 50):
            t = T0 + step / 50
            if t == T0 + 65.0:
                run.event("grasp", t=T0 + 58.0, end=T0 + 65.0, outcome="fail")  # known only once it ended
            run.log("/joints", {"i": step}, t=t)
    (grasp,) = runs.events("grasp", runs=[run.path])
    assert minute_of(run.path)[grasp.chunk] == {int((T0 + 58.0) // 60)}
    assert json.loads((run.path / "run.json").read_text()).get("late_messages", 0) == 0


def test_a_message_later_than_the_open_window_is_counted_and_still_found(root: Path, monkeypatch):
    monkeypatch.setattr(runs, "OPEN_WALL_S", 0.0)  # close by the high-water mark alone (a test runs in milliseconds)
    with pytest.warns(UserWarning, match="late"):
        with runs.record("late") as run:
            for step in range(270 * 10):
                run.log("/joints", {"i": step}, t=T0 + step / 10)
            time.sleep(0.3)
            run.log("/joints", {"i": -1}, t=T0 + 5.0)  # minute 0, long closed
    manifest = json.loads((run.path / "run.json").read_text())
    assert manifest["late_messages"] == 1
    got = list(runs.load(window=(T0 + 4.95, T0 + 5.05), runs=[run.path], topics=["/joints"]))
    assert sorted(m.value["i"] for m in got) == [-1, 50]  # found by time, wherever it was written
    assert as_rows(got) == oracle([run.path], T0 + 4.95, T0 + 5.05, {"/joints"})
    for entry in (f for f in manifest["files"] if f["format"] == "mcap"):  # t_start / t_end = the file's actual range
        with open(run.path / entry["path"], "rb") as handle:
            stamps = [m.log_time for _, _, m in make_reader(handle).iter_messages()]
        assert abs(entry["t_start"] - min(stamps) / 1e9) < 1e-6 and abs(entry["t_end"] - max(stamps) / 1e9) < 1e-6


def test_log_only_enqueues(root: Path, monkeypatch):
    """A writer that takes 20 ms per message never shows in the caller; nothing is lost."""
    with runs.record("slow writer") as run:
        real = run._write_now
        monkeypatch.setattr(run, "_write_now", lambda *a, **k: (time.sleep(0.02), real(*a, **k))[1])
        took = []
        for step in range(100):
            start = time.perf_counter()
            run.log("/joints", {"i": step}, t=T0 + step / 100)
            took.append(time.perf_counter() - start)
    assert max(took) < 0.005, max(took)
    assert [v["i"] for _, _, v in runs.read_messages(run.path)] == list(range(100))


def test_a_robot_never_waits_a_full_queue_drops_counts_and_shows_a_gap(root: Path, monkeypatch):
    """Zach's top concern: never block the robot. On a real backend a full queue drops (counted) and the dropped span
    is a `missing` gap, so the record says what it lost; log() never waits."""
    monkeypatch.setattr(runs, "DROP_QUEUE_MAX", 50)
    with runs.record("flooded robot", backend="real") as run:
        gate = threading.Event()
        real = run._write_now
        monkeypatch.setattr(run, "_write_now", lambda *a, **k: (gate.wait(5), real(*a, **k))[1])
        took = []
        for step in range(500):
            start = time.perf_counter()
            run.log("/joints", {"i": step}, t=T0 + step / 100)
            took.append(time.perf_counter() - start)
        run.event("grasp", t=T0 + 4.5, outcome="fail")  # events are never dropped
        gate.set()
    assert max(took) < 0.005, max(took)
    manifest = json.loads((run.path / "run.json").read_text())
    kept = [v["i"] for topic, _, v in runs.read_messages(run.path) if topic == "/joints"]
    assert manifest["dropped_messages"] > 0 and len(kept) + manifest["dropped_messages"] == 500
    assert manifest["backpressure_s"] == 0
    first_lost = min(set(range(500)) - set(kept))
    holes = runs.gaps((T0, T0 + 5.0), runs=[run.path])
    assert any(g.reason == "missing" and g.start <= T0 + first_lost / 100 <= g.end for g in holes), holes
    assert [e.name for e in runs.events(runs=[run.path])] == ["grasp"]


def test_a_sim_waits_for_room_so_its_record_is_complete(root: Path, monkeypatch):
    """A sim is not a robot: its record must be complete (ruler v2 checks every message), so a full queue waits."""
    monkeypatch.setattr(runs, "QUEUE_MAX", 50)
    with runs.record("backpressure", backend="sim") as run:
        real = run._write_now
        monkeypatch.setattr(run, "_write_now", lambda *a, **k: (time.sleep(0.001), real(*a, **k))[1])
        for step in range(500):
            run.log("/joints", {"i": step}, t=T0 + step / 100)
            assert run._queue.qsize() <= 50 + 1
    manifest = json.loads((run.path / "run.json").read_text())
    assert manifest["dropped_messages"] == 0 and manifest["backpressure_s"] > 0
    assert [v["i"] for _, _, v in runs.read_messages(run.path)] == list(range(500))


def test_events_are_never_dropped(root: Path, monkeypatch):
    monkeypatch.setattr(runs, "DROP_QUEUE_MAX", 10)
    with runs.record("event flood", backend="real") as run:
        gate = threading.Event()
        real = run._write_now
        monkeypatch.setattr(run, "_write_now", lambda *a, **k: (gate.wait(5), real(*a, **k))[1])
        for step in range(200):
            run.log("/joints", {"i": step}, t=T0 + step / 100)
            run.event("tick", t=T0 + step / 100, n=step)
        gate.set()
    assert [e.fields["n"] for e in runs.events(runs=[run.path])] == list(range(200))


def test_close_is_bounded_with_a_stalled_viewer(root: Path, tmp_path: Path, monkeypatch):
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(8)
    held, stop = [], threading.Event()

    def accept_and_ignore():
        server.settimeout(0.2)
        while not stop.is_set():
            try:
                held.append(server.accept()[0])
            except OSError:
                pass

    threading.Thread(target=accept_and_ignore, daemon=True).start()
    doc = tmp_path / "service.json"
    doc.write_text(json.dumps({"updated": time.time(), "viewer_url": "http://viewer",
                               "view_cmd": f"data-recorder view --url rerun+http://127.0.0.1:{server.getsockname()[1]}/proxy"}))
    monkeypatch.setattr(live, "DISCOVERY", doc)
    try:
        run = runs.record("viewer stalls", live="auto")
        for step in range(3000):
            run.log("/x", {"position": float(step), "pad": "y" * 500}, t=T0 + step * 0.01)
        start = time.perf_counter()
        run.close()
        took = time.perf_counter() - start
    finally:
        stop.set()
        for connection in held:
            connection.close()
        server.close()
    assert took < runs.CLOSE_BUDGET_S + 1.0, took
    assert len(list(runs.read_messages(run.path))) == 3000


def test_a_writer_failure_reaches_the_caller_and_the_manifest(root: Path, monkeypatch):
    run = runs.record("disk full")
    monkeypatch.setattr(run, "_write_now", lambda *a, **k: (_ for _ in ()).throw(OSError("No space left on device")))
    run.log("/x", {"v": 1}, t=T0)
    deadline = time.monotonic() + 5.0
    while run._failed is None and time.monotonic() < deadline:
        time.sleep(0.01)
    with pytest.raises(RuntimeError, match="No space left"):
        run.log("/x", {"v": 2}, t=T0 + 1)
    run.close()
    assert "No space left" in json.loads((run.path / "run.json").read_text())["tags"]["writer_error"]


def test_the_writer_keeps_up_with_a_fast_sim(root: Path):
    """Throughput (S006: ~5k msg/s, a GIL yield per message): the writer must do at least 15k small messages / s."""
    with runs.record("fast sim", kind="sim", backend="sim") as run:
        start = time.perf_counter()
        for step in range(30_000):
            run.log("/joints", {"position": [0.001 * step] * 6}, t=T0 + step / 1000)
        run.close()
        took = time.perf_counter() - start
    assert 30_000 / took > 15_000, f"{30_000 / took:.0f} msg/s"


def test_a_crash_right_after_a_burst_loses_under_a_second_and_the_sidecar_never_lies(root: Path):
    """Ruler v2, S007 (2026-11-30): a sim logging flat out, then 1.2 s idle, then SIGKILL lost up to 8.8 s of log time
    (the backlog drained but was flushed only on the 1 s tick), and events.jsonl named a chunk whose MCAP had lost the
    event. Now the writer flushes as soon as it goes idle, and a sidecar line is written only after its MCAP is."""
    import signal
    import subprocess
    import sys

    child = f"""
import os, time
os.environ['ROBOT_RUNS_ROOT'] = {str(root)!r}; os.environ['ROBOT_RUNS_LIVE'] = 'off'
from data_recorder import runs
run = runs.record('burst then crash', backend='sim')
t = {T0}
blob = 'y' * 6000  # heavy messages, so the writer drains its backlog slowly (the ruler's corpus has camera frames)
for step in range(40_000):
    t = {T0} + step / 1000
    if step % 100 == 0:
        run.event('tick', t=t, n=step)
    run.log('/joints', {{'i': step, 'pad': blob}}, t=t)
time.sleep(1.2)
print(run.path, t, flush=True)
time.sleep(60)
"""
    process = subprocess.Popen([sys.executable, "-c", child], stdout=subprocess.PIPE, text=True)
    try:
        path, last = process.stdout.readline().split()
        process.kill()
    finally:
        process.wait()
    path = Path(path)
    stamps = [t for topic, t, _ in runs.read_messages(path) if topic == "/joints"]
    assert float(last) - max(stamps) <= 1.0, float(last) - max(stamps)  # crash_lost <= 1 s of log time
    in_mcap = {}
    for chunk in runs.chunks(path):
        reader = runs._open_chunk(chunk.path)
        for _, _, value in reader.messages(float("-inf"), float("inf"), {"/events"}):
            in_mcap[(value["fields"]["n"])] = chunk.path.name
    for line in (path / "events.jsonl").read_text().splitlines():
        row = json.loads(line)
        assert in_mcap.get(row["fields"]["n"]) == row["chunk"], row  # the sidecar never names what the MCAP lost
