"""The frozen outer API (robot_msgs PEP 0001) on data_recorder: query / load / gaps / catalog take a robot_msgs
`Query`, answer with robot_msgs `Clip`s and the shared `Availability` words; the keyword forms stay as sugar.
Every message set is checked against the stock-mcap oracle of test_run_chunks_events."""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from robot_msgs.data import AVAILABILITY, Clip, Event, Query, Region, TimeRange, Window

from data_recorder import runs
from test_run_chunks_events import RATE_HZ, T0, as_rows, oracle, root, seed  # noqa: F401 (root is a fixture)


def corpus():
    a = seed("arm a", T0, 130.0, [(10.0, "ok"), (59.0, "fail"), (100.0, "fail")])
    b = seed("arm b", T0 + 200.0, 70.0, [(20.0, "fail")])
    runs.update(b.path, tags={"suite": "heldout"})
    return a, b


def test_query_returns_robot_msgs_clips_without_messages(root: Path):
    a, b = corpus()
    clips = runs.query(Query(event="grasp", where="labels['outcome'] == 'fail'", pad=Window(2.0, 2.0)))
    assert all(isinstance(c, Clip) for c in clips)
    assert [(c.run_id, c.start, c.end) for c in clips] == [
        (a.run_id, T0 + 57.0, T0 + 61.0), (a.run_id, T0 + 98.0, T0 + 102.0), (b.run_id, T0 + 218.0, T0 + 222.0)]
    assert all(c.availability == "here" and c.gaps == () for c in clips)
    assert clips[0].event.trigger_id == "grasp" and dict(clips[0].event.labels)["outcome"] == "fail"
    assert dict(clips[0].event.values)["force_n"] == 3.5  # numbers stay numbers (Event.values)
    # load(clip) fetches the messages, exactly
    got = list(runs.load(clips[0], topics=["/joints/q"]))
    assert as_rows(got) == oracle([a.path], T0 + 57.0, T0 + 61.0, {"/joints/q"})


def test_query_narrows_by_run_fields_values_and_region(root: Path):
    a, b = corpus()
    assert [c.run_id for c in runs.query(Query(event="grasp", tags={"suite": "heldout"}))] == [b.run_id]
    assert runs.query(Query(event="grasp", where="values['force_n'] > 4")) == []
    assert len(runs.query(Query(event="grasp", where="values['force_n'] > 3"))) == 4
    assert len(runs.query(Query(event="grasp", time=TimeRange(T0 + 50.0, T0 + 110.0)))) == 2
    assert runs.query(Query(event="grasp", region=Region("cell", (0.0, 0.0, 0.0), 1.0))) == []  # no x/y values


def test_query_sample_is_stable(root: Path):
    with runs.record("many picks") as run:
        for i in range(40):
            run.event("pick", t=T0 + i)
    half = Query(event="pick", sample=0.5, seed=1)
    first = runs.query(half)
    assert first == runs.query(half) and 5 < len(first) < 35  # P(outside) < 1e-6
    assert [c.event.start for c in first] == [T0 + i for i in range(40) if half.sampled(f"{run.run_id}:{T0 + i!r}")]


def test_load_a_query_stitches_its_clips_across_runs(root: Path):
    a, b = corpus()
    query = Query(event="grasp", where="labels['outcome'] == 'fail'", pad=Window(2.0, 2.0), topics=("/joints/q",))
    got = list(runs.load(query))
    expected = sorted(oracle([a.path], T0 + 57.0, T0 + 61.0, {"/joints/q"}) + oracle([a.path], T0 + 98.0, T0 + 102.0, {"/joints/q"})
                      + oracle([b.path], T0 + 218.0, T0 + 222.0, {"/joints/q"}), key=lambda r: (r[1], r[0]))
    assert as_rows(got) == expected and [m.t_ns for m in got] == sorted(m.t_ns for m in got)


def test_load_a_time_query_is_a_window_over_matching_runs(root: Path):
    a, b = corpus()
    window = Query(time=TimeRange(T0 + 120.0, T0 + 210.0), topics=("/gripper",))
    with pytest.warns(runs.GapWarning, match="unrecorded"):  # 130..200 s is between the two runs
        got = list(runs.load(window))
    assert as_rows(got) == oracle([a.path, b.path], T0 + 120.0, T0 + 210.0, {"/gripper"})
    assert {m.run_id for m in runs.load(Query(time=TimeRange(T0 + 120.0, T0 + 210.0), tags={"suite": "heldout"}),
                                        on_gap="ignore")} == {b.run_id}


def test_gaps_speak_availability(root: Path):
    a, _ = corpus()
    (a.path / "run.0002.mcap").unlink()
    with open(a.path / "chunks.jsonl", "a") as states:
        states.write(json.dumps({"path": "run.0002.mcap", "state": "uploaded"}) + "\n")
    found = runs.gaps(Query(time=TimeRange(T0 + 50.0, T0 + 125.0)))  # inside run a (its last message is 129.98 s)
    assert [(g.availability, g.range) for g in found] == [("in_pool", TimeRange(T0 + 60.0, T0 + 120.0))]
    assert all(g.reason in AVAILABILITY for g in found)
    clips = runs.query(Query(event="grasp", where="labels['outcome'] == 'fail'", pad=Window(2.0, 2.0)))
    near_edge = clips[0]  # 57..61 s: half here, half in the pool
    assert near_edge.availability == "in_pool" and near_edge.gaps == ((TimeRange(T0 + 60.0, T0 + 61.0), "in_pool"),)
    gone = clips[1]  # 98..102 s: all in the missing chunk
    assert gone.availability == "in_pool" and list(runs.load(gone, on_gap="ignore")) == []
    for state, word in (("deleted", "retired"), ("retired", "retired"), ("at_edge", "at_edge")):
        with open(a.path / "chunks.jsonl", "a") as states:
            states.write(json.dumps({"path": "run.0002.mcap", "state": state}) + "\n")
        assert [g.availability for g in runs.gaps((T0 + 50.0, T0 + 125.0), runs=[a.path])] == [word]


def test_catalog_takes_a_query(root: Path):
    a, b = corpus()
    assert [e.run_id for e in runs.catalog(Query(tags={"suite": "heldout"}))] == [b.run_id]
    assert {e.run_id for e in runs.catalog()} == {a.run_id, b.run_id}


def test_run_event_is_a_view_of_event(root: Path):
    with runs.record("view") as run:
        run.event("grasp", t=T0, outcome="fail", force_n=3.5, ok=False, n=2)
    (row,) = runs.events(runs=[run.path])
    event = row.to_event()
    assert isinstance(event, Event)
    assert dict(event.labels) == {"outcome": "fail", "ok": "False"} and dict(event.values) == {"force_n": 3.5, "n": 2.0}


def test_keyword_forms_still_work(root: Path):
    a, _ = corpus()
    (clip, *_) = runs.query("grasp", where={"outcome": "fail"}, pad_s=2.0, topics=["/joints/q"])
    assert len(clip.messages) == 201 and clip.event.name == "grasp"
    assert list(runs.load(window=(T0 + 1.0, T0 + 2.0), runs=[a.path], topics=["/joints/q"]))


def test_load_a_query_interleaves_overlapping_runs(root: Path):
    """Two robots grasping at the same moment: one stream in t order across both runs' clips."""
    left = seed("left arm", T0, 70.0, [(30.0, "fail")])
    right = seed("right arm", T0 + 0.01, 70.0, [(30.0, "fail")])
    got = list(runs.load(Query(event="grasp", pad=Window(1.0, 1.0), topics=("/joints/q",))))
    assert [m.t_ns for m in got] == sorted(m.t_ns for m in got)
    assert {m.run_id for m in got[:4]} == {left.run_id, right.run_id}
