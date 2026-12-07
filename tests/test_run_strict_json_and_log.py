"""runs.py, 2026-12-07: every MCAP message is strict JSON (NaN / Infinity written as null, never bare), and every run.event()
is ALSO a foxglove.Log on /log (run/1.3, additive). Read back with the stock mcap reader and a JSON parser that refuses
NaN, so the oracle is not our own decoder."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest
from mcap.reader import make_reader

from data_recorder import runs


def _refuse(constant: str):
    raise ValueError(f"not JSON: bare {constant}")


def _strict(data: bytes):
    return json.loads(data, parse_constant=_refuse)


def _messages(run_path: Path) -> list[tuple[str, str, dict]]:
    out = []
    for shard in sorted(run_path.glob("run.*.mcap")):
        with shard.open("rb") as handle:
            for schema, channel, message in make_reader(handle).iter_messages():
                out.append((channel.topic, schema.name, _strict(message.data)))
    return out


def test_nan_and_infinity_are_written_as_null_never_bare(tmp_path):
    with runs.record("nan run", root=tmp_path, live=False, backend="sim") as run:
        run.log("/servo/state", {"name": ["a", "b", "c"], "position": [0.5, float("nan"), float("inf")]}, t=1.0)
        run.log("/scalar", float("-inf"), t=1.1)
        run.log("/array", {"dtype": "<f8", "shape": [2], "data": [math.nan, 1.0]}, t=1.2)
        run.event("measured", t=1.3, error=float("nan"))
        path = run.path
    by_topic = {topic: value for topic, _schema, value in _messages(path)}  # _strict raises on any bare NaN
    assert by_topic["/servo/state"]["position"] == [0.5, None, None]
    assert by_topic["/scalar"] is None
    assert by_topic["/array"]["data"] == [None, 1.0]
    assert by_topic["/events"]["fields"] == {"error": None}
    for line in (path / "events.jsonl").read_text().splitlines():
        _strict(line.encode())
    _strict((path / "run.json").read_bytes())
    # a float array reads back as NaN where null was written (robot_msgs/numpy float dtype)
    import numpy as np

    assert np.isnan(np.asarray(by_topic["/array"]["data"], dtype=float)[0])


def test_every_event_is_also_a_foxglove_log_on_slash_log(tmp_path):
    with runs.record("log run", root=tmp_path, live=False, backend="sim") as run:
        run.event("pick.attempt", t=1.0, outcome="held")
        run.event("box.fault", t=2.0, text="claw stalled", level="ERROR", source="/events/real")
        path = run.path
    messages = _messages(path)
    schemas = {topic: schema for topic, schema, _ in messages}
    assert schemas["/events"] == runs.EVENT_TYPE and schemas["/log"] == "foxglove.Log"
    logs = [value for topic, _schema, value in messages if topic == "/log"]
    assert [(log["name"], log["level"], log["message"]) for log in logs] == [
        ("pick.attempt", 2, "pick.attempt: outcome=held"), ("box.fault", 4, "claw stalled")]
    assert logs[1]["file"] == "/events/real"
    t0 = json.loads((path / "run.json").read_text())["t0_epoch"]
    stamp = logs[0]["timestamp"]["sec"] + logs[0]["timestamp"]["nsec"] / 1e9
    assert stamp == pytest.approx(t0 + 1.0, abs=1e-6)
    # the schema of /log is Foxglove's own foxglove.Log JSON schema, not a placeholder (the Log panel keys on it)
    with sorted(path.glob("run.*.mcap"))[0].open("rb") as handle:
        summary = make_reader(handle).get_summary()
    log_schema = next(s for s in summary.schemas.values() if s.name == "foxglove.Log")
    assert json.loads(log_schema.data)["properties"]["level"]["title"] == "foxglove.LogLevel"
    # run/1.1 readers are unchanged: events() still reads the sidecar
    assert [event.name for event in runs.events(runs=[path])] == ["pick.attempt", "box.fault"]


def test_a_producer_schema_names_the_message_type(tmp_path):
    schema = {"title": "data_recorder/JointState", "type": "object", "properties": {"name": {"type": "array"}}}
    with runs.record("schema run", root=tmp_path, live=False, backend="sim") as run:
        run.log("/servo/state", {"name": ["a"], "position": [0.1]}, t=1.0, schema=schema)
        path = run.path
    with sorted(path.glob("run.*.mcap"))[0].open("rb") as handle:
        summary = make_reader(handle).get_summary()
    channel = next(c for c in summary.channels.values() if c.topic == "/servo/state")
    recorded = summary.schemas[channel.schema_id]
    assert recorded.name == "data_recorder/JointState" and json.loads(recorded.data) == schema
