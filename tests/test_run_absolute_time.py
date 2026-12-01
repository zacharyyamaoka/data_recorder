"""run/1.2 absolute time (PEP 0001 §6): MCAP log_time is always absolute epoch ns, so Foxglove, Rerun and cross-run
stitching see real dates. A producer may still pass run-relative seconds (any t < 1e9 is offset by the run's start);
readers give it back in the producer's own clock (Message.t, read_messages) and absolute everywhere else (t_ns,
windows, events, chunks, Clips). Runs written before this rule (relative log_time) still read.
Checked with the stock mcap reader."""

from __future__ import annotations

import json
import time
from pathlib import Path

import pytest
from mcap.reader import make_reader
from mcap.writer import CompressionType, Writer

from data_recorder import runs
from test_run_chunks_events import root  # noqa: F401 (fixture)


def stock_log_times(path: Path) -> list[int]:
    found = []
    for shard in sorted(path.glob("run*.mcap")):
        with open(shard, "rb") as handle:
            found += [m.log_time for _, _, m in make_reader(handle).iter_messages()]
    return sorted(found)


def test_relative_t_is_stored_as_absolute_epoch(root: Path):
    before = time.time()
    with runs.record("relative") as run:
        for step in range(150 * 10):  # 150 s of run-relative time at 10 Hz
            if step == 750:
                run.event("grasp", t=75.0, end=76.0, outcome="fail")
            run.log("/q", {"i": step}, t=step / 10)
    t0 = json.loads((run.path / "run.json").read_text())["t0_epoch"]
    assert before - 1 <= t0 <= time.time()
    stamps = stock_log_times(run.path)
    assert abs(stamps[0] / 1e9 - t0) < 1e-3 and abs(stamps[-1] / 1e9 - (t0 + 149.9)) < 1e-3  # a real date, not 1970
    manifest = json.loads((run.path / "run.json").read_text())
    assert manifest["clock"] == "relative"
    mcaps = [f for f in manifest["files"] if f["format"] == "mcap"]
    assert abs(mcaps[0]["t_start"] - t0) < 1e-3
    for entry in mcaps:  # chunks aligned to whole minutes of the ABSOLUTE clock
        assert entry["t_start"] // 60 == entry["t_end"] // 60
    # readers: the producer's clock in Message.t / read_messages, absolute in t_ns, events, chunks
    assert [t for _, t, _ in runs.read_messages(run.path)][:3] == [0.0, 0.1, 0.2]
    (grasp,) = runs.events(runs=[run.path])
    assert abs(grasp.start - (t0 + 75.0)) < 1e-6 and abs(grasp.end - (t0 + 76.0)) < 1e-6
    got = list(runs.load(window=(t0 + 10.0, t0 + 10.25), runs=[run.path]))
    assert [round(m.t - t0, 6) for m in got] == [10.0, 10.1, 10.2] and abs(got[0].t_ns / 1e9 - (t0 + 10.0)) < 1e-6
    # a small-number window on ONE run is read on that run's clock (existing scripts keep working); answers are epoch
    assert [round(m.t - t0, 6) for m in runs.load(window=(10.0, 10.25), runs=[run.path])] == [10.0, 10.1, 10.2]
    (clip,) = runs.query("grasp", pad_s=1.0, runs=[run.path], topics=["/q"])
    assert abs(clip.start - (t0 + 74.0)) < 1e-6 and len(clip.messages) == 31


def test_epoch_t_passes_through_unchanged(root: Path):
    t = 1_764_500_000.25
    with runs.record("epoch") as run:
        run.log("/q", {"i": 0}, t=t)
    assert stock_log_times(run.path) == [int(round(t * 1e9))]
    assert json.loads((run.path / "run.json").read_text())["clock"] == "epoch"
    assert [round(m.t - t, 6) for m in runs.load(runs=[run.path])] == [0.0]  # float -> ns -> float, to the microsecond


def test_a_run_written_with_relative_log_time_still_reads(root: Path):
    """A run/1.1 folder from before this rule: log_time and t_start/t_end are seconds from the run's start."""
    folder = root / "2026-11-30" / "20261130T120000Z-old-relative-0a0a"
    folder.mkdir(parents=True)
    with open(folder / "run.0001.mcap", "wb") as handle:
        writer = Writer(handle, compression=CompressionType.ZSTD)
        writer.start()
        schema = writer.register_schema(name="json", encoding="jsonschema", data=b'{"type":"object"}')
        channel = writer.register_channel(topic="/q", message_encoding="json", schema_id=schema)
        for step in range(50):
            writer.add_message(channel, log_time=int(step * 1e9), data=json.dumps({"i": step}).encode(),
                               publish_time=int(step * 1e9))
        writer.finish()
    (folder / "run.json").write_text(json.dumps({
        "schema": "run/1", "minor": 1, "run_id": folder.name, "name": "old", "kind": "dev", "deployment": None,
        "robot": None, "backend": "sim", "started_utc": "2026-11-30T12:00:00.000Z", "ended_utc": "2026-11-30T12:00:50.000Z",
        "files": [{"path": "run.0001.mcap", "bytes": 1, "format": "mcap", "t_start": 0.0, "t_end": 49.0}],
        "bytes_total": 1, "keep": False, "tags": {}}))
    (folder / "events.jsonl").write_text(json.dumps({"name": "grasp", "start": 20.0, "end": 20.0, "fields": {},
                                                     "chunk": "run.0001.mcap"}) + "\n")
    t0 = 1_796_040_000.0  # 2026-11-30T12:00:00Z
    (chunk,) = runs.chunks(folder)
    assert (chunk.t_start, chunk.t_end) == (t0, t0 + 49.0)
    assert runs.events(runs=[folder])[0].start == t0 + 20.0
    got = list(runs.load(window=(t0 + 10.0, t0 + 12.0), runs=[folder]))
    assert [m.t - t0 for m in got] == [10.0, 11.0, 12.0] and got[0].t_ns == int((t0 + 10.0) * 1e9)
    assert [t for _, t, _ in runs.read_messages(folder)][:2] == [0.0, 1.0]


def test_a_message_on_a_padded_edge_is_in_the_clip_for_a_relative_run_too(root: Path, monkeypatch):
    """I-017's twin for run-relative producers: an event's absolute start is t0 + t in floats, up to ~360 ns from the
    ns the writer stamped, and a window starting just after a chunk's last message must still pick that chunk.
    t0 is pinned to a dozen values (it is wall time otherwise, and only some values land on the float edge)."""
    import types

    for k in range(12):
        fixed = 1_796_040_000.0 + k * 0.123456789 + k * 7.0
        clock = {name: getattr(time, name) for name in dir(time) if not name.startswith("_")}
        monkeypatch.setattr(runs, "time", types.SimpleNamespace(**{**clock, "time": lambda fixed=fixed: fixed}))
        with runs.record(f"relative edges {k}", kind="sim") as run:
            for step in range(4 * 120):
                t = step / 4
                if step % 7 == 3 and 8 <= step <= 4 * 110:
                    run.event("tick", t=t)
                run.log("/q", {"i": step}, t=t)
        monkeypatch.undo()
        for pad in (0.25, 0.5, 1.75, 2.0):
            clips = runs.query("tick", pad_s=pad, runs=[run.path], topics=["/q"])
            assert clips and all(len(c.messages) == int(round(2 * pad * 4)) + 1 for c in clips), (k, pad)


@pytest.mark.parametrize("relative", [True, False])
def test_the_clock_boundary_epoch_everywhere_but_read_messages(root: Path, relative: bool):
    """The rule (2026-11-30, after a 56-year offset in the dashboard): every reader speaks epoch seconds except
    read_messages(), which keeps the producer's clock. An event and a message logged at the same moment agree."""
    at = 10.0 if relative else 1_764_500_010.0
    with runs.record("boundary") as run:
        run.log("/q", {"i": 0}, t=at)
        run.event("grasp", t=at, outcome="ok")
    t0 = json.loads((run.path / "run.json").read_text())["t0_epoch"]
    (event,) = runs.events(runs=[run.path])
    (message,) = runs.load(runs=[run.path], topics=["/q"])
    ((_, produced, _),) = [m for m in runs.read_messages(run.path) if m[0] == "/q"]
    (clip,) = runs.query("grasp", runs=[run.path], topics=["/q"])
    assert abs(message.t - event.start) < 1e-6 and abs(message.t_ns / 1e9 - event.start) < 1e-6
    assert abs(clip.start - event.start) < 1e-6
    assert abs((produced + t0 if relative else produced) - event.start) < 1e-6
    assert abs(produced - at) < 1e-6  # read_messages(): exactly the producer's clock
