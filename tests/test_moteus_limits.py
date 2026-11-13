"""moteus limiter flags (96-105 in an active mode) are WARNs, never fault triggers (data_recorder/moteus.py)."""

from __future__ import annotations

import json
import time
from pathlib import Path

import pytest
import rerun as rr

from data_recorder import Recorder
from data_recorder.moteus import split_fault
from data_recorder.sinks import Sink


class Capture(Sink):
    def __init__(self) -> None:
        self.records = []

    def write(self, record) -> None:
        self.records.append(record)

    def events(self) -> list[tuple[str, str]]:
        out = []
        for record in self.records:
            if record.entity.startswith("events/") or record.entity.startswith("/events/"):
                log = record.archetype
                out.append((str(log.level.as_arrow_array()[0]) if log.level is not None else "", str(log.text.as_arrow_array()[0])))
        return out


@pytest.mark.parametrize("code, mode, expected", [
    (102, 10, (0.0, 102.0)),   # kLimitMaxTorque while in position mode: a limiter
    (96, 10, (0.0, 96.0)),
    (33, 10, (33.0, 0.0)),     # a real fault code
    (102, 1, (102.0, 0.0)),    # anything in mode 1 (fault) is a fault
    (7, 10, (7.0, 0.0)),       # unknown non-zero: look at it
    (0, 10, (0.0, 0.0)),
    (None, 10, (None, None)),
])
def test_split_fault(code, mode, expected):
    assert split_fault(code, mode) == expected


def test_a_limiter_warns_and_never_triggers_a_fault_does():
    capture = Capture()
    reasons: list[str] = []
    rec = Recorder(domain="real", sinks=[capture], blueprint=False)
    rec.on_trigger(reasons.append)
    for code in (0, 102, 102, 0, 102):
        fault, limit = split_fault(code, 10)
        rec.device("can_15", fault=fault, limit=limit, mode=10)
    assert reasons == []
    rec.device("can_15", fault=33, limit=0, mode=1)
    rec.close()
    assert len(reasons) == 1 and "33" in reasons[0]
    events = capture.events()
    warns = [text for level, text in events if "WARN" in level]
    errors = [text for level, text in events if "ERROR" in level]
    assert len(warns) == 2 and all("kLimitMaxTorque" in text for text in warns), events  # two rising edges of 102
    assert len(errors) == 1 and "fault can_15 code 33" in errors[0], events


def test_the_joint_state_tap_routes_102_to_limit(tmp_path: Path):
    from data_recorder.taps import JointStateFileTap

    stamp = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime()) + ".000Z"
    doc = {"schema": "bam-joint-state/1", "stamp_utc": stamp, "source": "t",
           "boards": {"15": {"board_rad": 0.1, "qd": 0.0, "mode": 10, "fault": 102, "voltage": 36.5, "temp_c": 30.0, "stamp_utc": stamp}}}
    (tmp_path / "joints.json").write_text(json.dumps(doc))
    capture = Capture()
    reasons: list[str] = []
    rec = Recorder(domain="real", sinks=[capture], blueprint=False)
    rec.on_trigger(reasons.append)
    JointStateFileTap(tmp_path / "joints.json", homed=None, recorder=rec).poll_once()
    rec.close()
    assert reasons == []
    entities = {record.entity.lstrip("/") for record in capture.records}
    assert "devices/can_15/limit/real" in entities


HOME = Path("/archive/datasets/bam_rig/rack_2026-11-13/wrist_home_v1/wrist_home_v1_182448.json")


def test_the_real_homing_run_has_limiter_warnings_and_no_fault_errors(tmp_path: Path, monkeypatch):
    """wrist_home_v1_182448: 55 ticks of code 102 in mode 10 during the seeks. They are the torque cap at the hard stop."""
    if not HOME.exists():
        pytest.skip("not on this machine")
    from data_recorder.adapters import rack_run

    capture = Capture()
    original = Recorder.__init__

    def with_capture(self, *args, **kwargs):
        original(self, *args, **kwargs)
        self.sinks.append(capture)

    monkeypatch.setattr(Recorder, "__init__", with_capture)
    rack_run.convert(HOME, tmp_path / "home.rrd", homed=None)
    events = capture.events()
    assert not [text for level, text in events if "ERROR" in level and "fault" in text], events
    assert any("WARN" in level and "kLimitMaxTorque" in text for level, text in events), events
