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


def test_one_pass_is_faster_than_a_load_per_window(root: Path):
    import time

    corpus()
    clips = runs.query(Query(event="grasp", pad=Window(1.0, 1.0)))
    start = time.perf_counter()
    for clip in clips:
        list(runs.load(clip, topics=["/joints/q"], on_gap="ignore"))
    per_window = time.perf_counter() - start
    start = time.perf_counter()
    list(runs.load(clips, topics=["/joints/q"], by_clip=True))
    one_pass = time.perf_counter() - start
    assert one_pass < per_window / 3, (one_pass, per_window)
