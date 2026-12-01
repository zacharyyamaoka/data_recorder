"""One pass per chunk (I-004; Upload/Download's S2b, 2026-11-30): loading hundreds of windows of a run reads each chunk
file once per call, not once per window. `load(Query)`, `load([Clip, ...])` and `load(..., by_clip=True)`.
Checked against the stock-mcap oracle."""

from __future__ import annotations

from pathlib import Path

from robot_msgs.data import Query, Window

from data_recorder import runs
from test_run_chunks_events import T0, as_rows, oracle, root, seed  # noqa: F401 (root is a fixture)


def corpus():
    picks = [(5.0 + 6.0 * k, "ok" if k % 3 else "fail") for k in range(40)]  # 40 picks over 4 minutes
    a = seed("one pass a", T0, 245.0, picks)
    b = seed("one pass b", T0 + 300.0, 70.0, [(10.0, "ok"), (11.5, "ok")])  # two overlapping clips
    return a, b


def count_opens(monkeypatch) -> list[str]:
    opened: list[str] = []
    real = runs._open_chunk
    # by full path: two runs each have a run.0001.mcap
    monkeypatch.setattr(runs, "_open_chunk", lambda path: (opened.append(str(path)), real(path))[1])
    return opened


def test_load_a_query_reads_each_chunk_once(root: Path, monkeypatch):
    a, b = corpus()
    query = Query(event="grasp", pad=Window(1.0, 1.0), topics=("/joints/q",))
    opened = count_opens(monkeypatch)
    got = list(runs.load(query))
    per_file = {(name, opened.count(name)) for name in opened}
    assert all(times == 1 for _, times in per_file), sorted(per_file)  # once per chunk per call, not per window
    expected = {}  # overlapping windows share messages; the merged stream carries each once
    for event in runs.events("grasp"):
        for row in oracle([event.path], event.start - 1.0, event.end + 1.0, {"/joints/q"}):
            expected[(row[0], row[1])] = row
    assert as_rows(got) == sorted(expected.values(), key=lambda r: (r[1], r[0]))
    assert [m.t_ns for m in got] == sorted(m.t_ns for m in got)


def test_load_a_list_of_clips_by_clip_reads_each_chunk_once(root: Path, monkeypatch):
    a, b = corpus()
    clips = runs.query(Query(event="grasp", pad=Window(1.0, 1.0)))
    assert len(clips) == 42
    opened = count_opens(monkeypatch)
    grouped = list(runs.load(clips, topics=["/joints/q"], by_clip=True))
    assert all(opened.count(name) == 1 for name in opened), opened
    assert [clip for clip, _ in grouped] == clips
    for clip, messages in grouped:  # each clip gets exactly its own window, overlaps included in both
        path = a.path if clip.run_id == a.run_id else b.path
        assert as_rows(messages) == oracle([path], clip.start, clip.end, {"/joints/q"})
    (first, *_), (second, *_) = grouped[-2], grouped[-1]
    assert first.end > second.start  # b's two clips overlap; the shared messages are in both


def test_one_pass_decodes_each_mcap_chunk_once_where_a_load_per_window_repeats(root: Path, monkeypatch):
    """The work, counted (a wall-clock ratio flaked 1 in 8 on a busy host at 1.85x vs a 2x bar): reading 42 windows
    one by one decodes the same MCAP chunks again and again; one pass decodes each at most once. 21x faster measured
    on 400 windows (PEP 0001 s8)."""
    import mcap.reader

    corpus()
    clips = runs.query(Query(event="grasp", pad=Window(1.0, 1.0)))
    decoded: list[int] = []
    real = mcap.reader.breakup_chunk
    monkeypatch.setattr(mcap.reader, "breakup_chunk", lambda chunk, **k: (decoded.append(id(chunk)), real(chunk, **k))[1])
    for clip in clips:
        list(runs.load(clip, topics=["/joints/q"], on_gap="ignore"))
    per_window = len(decoded)
    decoded.clear()
    list(runs.load(clips, topics=["/joints/q"], by_clip=True))
    one_pass = len(decoded)
    assert one_pass * 2 <= per_window, (one_pass, per_window)


def test_an_unchanged_crashed_chunk_is_scanned_once(root: Path, monkeypatch):
    """G1 profile (2026-12-01): one query called chunks() 26 times (gaps() per clip) and each re-scanned the crashed
    run's footerless chunk end to end: 0.63 s of a 1.6 s query. What a file holds is cached by (path, size, mtime)."""
    import subprocess
    import sys

    child = f"""
import os, time
os.environ['ROBOT_RUNS_ROOT'] = {str(root)!r}; os.environ['ROBOT_RUNS_LIVE'] = 'off'
from data_recorder import runs
run = runs.record('crashes', backend='sim')
for step in range(90 * 50):
    t = {T0} + step / 50
    if step % 500 == 250:
        run.event('grasp', t=t, outcome='fail')
    run.log('/joints/q', {{'i': step}}, t=t)
time.sleep(3); print(run.path, flush=True); time.sleep(60)
"""
    process = subprocess.Popen([sys.executable, "-c", child], stdout=subprocess.PIPE, text=True)
    try:
        path = Path(process.stdout.readline().strip())
        process.kill()
    finally:
        process.wait()
    assert any(not c.closed for c in runs.chunks(path))  # the crash left a footerless chunk
    scans: list[str] = []
    real = runs._stream_records
    monkeypatch.setattr(runs, "_stream_records", lambda shard: (scans.append(Path(shard).name), real(shard))[1])
    first = runs.query("grasp", where={"outcome": "fail"}, pad_s=2.0, runs=[path], topics=["/joints/q"])
    second = runs.query("grasp", where={"outcome": "fail"}, pad_s=2.0, runs=[path], topics=["/joints/q"])
    assert [len(c.messages) for c in first] == [len(c.messages) for c in second] == [201] * len(first)
    assert len(scans) == len(set(scans)), scans  # each footerless file scanned once, however many clips and calls


def test_load_clips_reads_the_runs_it_was_given_not_the_catalog(root: Path, tmp_path: Path):
    """Upload/Download bug (2026-12-01): load([Clip...], runs=[cache]) resolved run ids through the catalog under
    roots(), so a cache outside $ROBOT_RUNS_ROOT raised KeyError, and a run id present in both silently read the
    robot's own copy instead of the cache. `runs=` is now the only place clips are looked up."""
    import shutil

    a, _ = corpus()
    cache = tmp_path / "cache" / a.path.parent.name / a.path.name
    shutil.copytree(a.path, cache)
    (a.path / "run.0002.mcap").unlink()  # the default root's copy is now partial; the cache's is whole
    query = Query(event="grasp", pad=Window(1.0, 1.0), topics=("/joints/q",))
    clips = runs.query(query, runs=[cache])
    from_cache = sum(len(m) for _, m in runs.load(clips, topics=["/joints/q"], runs=[cache], by_clip=True))
    expected = sum(len(oracle([cache], c.start, c.end, {"/joints/q"})) for c in clips)
    assert from_cache == expected
    assert len(list(runs.load(clips, topics=["/joints/q"], runs=[cache]))) > 0
    assert sum(1 for _ in runs.load(query, runs=[cache])) == len(list(runs.load(clips, topics=["/joints/q"],
                                                                                    runs=[cache])))
    import pytest

    one = clips[0]
    with runs.record("overlapping robot") as overlap:  # another run with the same topic inside the clip's window
        overlap.log("/joints/q", {"i": -1}, t=(one.start + one.end) / 2)
    other = overlap.path
    got = list(runs.load(one, topics=["/joints/q"], runs=[cache, other]))  # a single Clip: its own run only
    assert {m.run_id for m in got} == {one.run_id} and len(got) == len(oracle([cache], one.start, one.end, {"/joints/q"}))
    with pytest.raises(KeyError):  # a clip whose run is not among runs= is an error, not a silent catalog lookup
        list(runs.load(clips, runs=[_another_run()]))


def _another_run() -> Path:
    with runs.record("unrelated") as run:
        run.log("/x", {"v": 1}, t=T0)
    return run.path
