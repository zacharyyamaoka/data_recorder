"""Triggers (data_recorder.triggers): coded events fire the flight recorder's ring dump; plain logs never do.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/data_recorder --extra test pytest -q tests/test_triggers.py

The end-to-end test runs a like_keras twin (no device, no bus) in real time with `FlightRecorder` as its DataRecorder
backend: the twin emits a coded ERROR event at 1 s, and one dump must appear holding the second before it, the event,
and 5 s after it. The dump is read with Rerun's own CLI (`rerun rrd print`), never with data_recorder code.
Mutation check: drop "any coded error" from DEFAULT_RULES and the end-to-end test goes red (no dump).
"""

from __future__ import annotations

import json
import logging
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from robot_msgs.sensor import JointState
from robot_msgs.std import Header, LogRecord

from data_recorder.triggers import DEFAULT_RULES, FlightRecorder, Rule, bt_row_event, event_of, first_match, load_rules

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rrd_oracle import _rerun_cli, rrd_verify  # noqa: E402  (the frozen oracle: Rerun's own reader)

LIKE_KERAS_SRC = Path("/home/bam/like_keras/src")  # WHY a path, not a dependency: like_keras' core is stdlib-only


def event(code: str, level: int, path: str = "cell.twin") -> LogRecord:
    return LogRecord.event(code, "text", path=path, level=level, header=Header(stamp=1.0)) if code else \
        LogRecord(header=Header(stamp=1.0), path=path, tick=0, level=level, message="text")


# ── the rules ──────────────────────────────────────────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize(("code", "level", "fires"), [
    ("twin.overcurrent", logging.ERROR, "any coded error"),
    ("jtc.collision", logging.WARNING, "jtc collision"),
    ("procedure.fail", logging.INFO, "procedure failed"),
    ("bt.node_failure", logging.WARNING, "bt node failure"),
    ("rezero", logging.INFO, None),
    ("", logging.ERROR, None),  # a plain ERROR log line is a log, not an event: never a dump
    ("", logging.CRITICAL, None),
])
def test_default_rules(code, level, fires):
    found = event_of(event(code, level))
    rule = first_match(DEFAULT_RULES, found.code, found.level)
    assert (rule.name if rule else None) == fires


def test_a_code_rule_is_a_pattern_and_rules_load_from_toml(tmp_path):
    path = tmp_path / "triggers.toml"
    path.write_text('[[trigger]]\nname = "any jtc"\ncode = "jtc.*"\n\n[[trigger]]\nname = "loud"\nmin_level = "error"\n')
    rules = load_rules(path)
    assert rules == (Rule("any jtc", "jtc.*", 0), Rule("loud", "", logging.ERROR))
    assert first_match(rules, "jtc.servo_timeout", logging.INFO).name == "any jtc"
    assert first_match(rules, "rezero", logging.INFO) is None


def test_event_of_reads_code_and_args_and_ignores_other_messages():
    record = LogRecord.event("rezero", "J14 re-zeroed", path="rig.arm", joint=14, deg=-169.85)
    found = event_of(record)
    assert (found.code, found.args, found.path) == ("rezero", {"joint": "14", "deg": "-169.85"}, "rig.arm")
    assert found.describe() == "[rezero] rig.arm: J14 re-zeroed (joint=14 deg=-169.85)"
    assert event_of(3.0) is None


def test_bt_failure_rows_become_events():
    row = {"type": "tick", "node": "PickItem", "path": "Main/PickItem", "kind": "action", "status": "FAILURE"}
    assert bt_row_event(row) == ("bt.node_failure", logging.WARNING, "PickItem failed",
                                 {"node": "PickItem", "path": "Main/PickItem", "kind": "action"})
    assert bt_row_event({**row, "status": "SUCCESS"}) is None
    assert bt_row_event({**row, "kind": "condition"}) is None  # a fallback branching is not news


# ── end to end: a like_keras twin -> DataRecorder -> FlightRecorder -> a dump file ─────────────────────────────────────

def rows(path: Path) -> list[tuple[str, float, str]]:
    """(entity, `t` in seconds, the row's printed line) for every data row, from Rerun's own `rerun rrd print -vvv`."""
    out = subprocess.run([_rerun_cli(), "rrd", "print", "-vvv", str(path)], check=True, capture_output=True,
                         text=True).stdout
    found = []
    for block in out.split("Chunk(")[1:]:
        entity = block.splitlines()[0].split(" - ")[1].strip()
        for line in block.splitlines():
            match = re.search(r"┆ PT([\d.]+)S\s+┆", line)
            if match:
                found.append((entity, float(match.group(1)), line))
    return found


def run_twin(output: Path, rules=DEFAULT_RULES, seconds: float = 7.0) -> FlightRecorder:
    if not LIKE_KERAS_SRC.exists():
        pytest.skip("like_keras is not checked out at /home/bam/like_keras")
    sys.path.insert(0, str(LIKE_KERAS_SRC))
    import like_keras as lk
    from like_keras.data_recorder import DataRecorder

    class Twin(lk.Component):
        """A twin motor: its joint angle every step; at step 50 (1 s) an over-current, as a coded ERROR event."""

        joints = lk.Out(JointState)

        def activate(self):
            self.steps = 0

        def forward(self):
            self.steps += 1
            if self.steps == 50:
                self.log.event("twin.overcurrent", "J3 over current", level=logging.ERROR, joint=3, amps=41.5)
            self.log.info("step %d", self.steps)  # plain logs at 50 Hz: none of them may dump
            return JointState(name=("revolute_3",), position=np.array([0.01 * self.steps]))

    system = lk.System("cell")
    twin = system.add(Twin(), "twin")
    system.expose(twin.joints)  # the recorder records every edge and every exposed Out
    flight = FlightRecorder(output, rules=rules, domain="sim")
    deployment = lk.Deployment(system, recorder=DataRecorder(flight, hz=50))
    deployment.place(system.twin, hz=50)
    deployment.start(until=seconds)
    return flight


def test_a_coded_error_event_dumps_the_ring_before_and_5_s_after(tmp_path):
    flight = run_twin(tmp_path / "out")
    index = flight.dumps_dir / "index.jsonl"
    assert index.exists(), f"no dump; fired {flight.fired}"
    entries = [json.loads(line) for line in index.read_text().splitlines()]
    assert len(entries) == 1, entries  # one event, one dump: the plain logs never fired
    assert entries[0]["reason"] == "any coded error: twin.overcurrent cell.twin"
    dump = Path(entries[0]["path"])
    assert dump.parent.parent == flight.dumps_dir
    rrd_verify(dump)

    found = rows(dump)
    events = [(t, line) for entity, t, line in found if entity == "/events/sim" and "[twin.overcurrent]" in line]
    assert len(events) == 1, sorted({entity for entity, _, _ in found})
    event_t, line = events[0]
    assert "[ERROR]" in line and "J3 over current (joint=3 amps=41.5)" in line
    angle_t = sorted(t for entity, t, _ in found if entity.startswith("/positions_deg/revolute_3/"))
    assert angle_t, sorted({entity for entity, _, _ in found})
    assert angle_t[0] <= event_t - 0.9, (angle_t[0], event_t)  # the ring before the event
    assert angle_t[-1] >= event_t + 4.8, (angle_t[-1], event_t)  # and the 5 s of aftermath


def test_without_a_matching_rule_nothing_is_dumped(tmp_path):
    flight = run_twin(tmp_path / "out", rules=[rule for rule in DEFAULT_RULES if rule.name != "any coded error"],
                      seconds=1.5)
    assert flight.fired == [] and not (flight.dumps_dir / "index.jsonl").exists()
