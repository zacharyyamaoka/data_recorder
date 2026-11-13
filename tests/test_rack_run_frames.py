"""wrist_ab rows carry q / q_ref / q_target in the URDF joint frame and q_board in the board frame; older rack rows put the
board angle in q. The adapter must not map a joint-frame q a second time (it put revolute_14 at 3.13 rad instead of 0.60)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from data_recorder import Recorder
from data_recorder.sinks import Sink


class Capture(Sink):
    def __init__(self) -> None:
        self.records = []

    def write(self, record) -> None:
        self.records.append(record)

    def first(self, entity: str) -> float:
        for record in self.records:
            if record.entity.lstrip("/") == entity and hasattr(record.archetype, "scalars") and record.archetype.scalars is not None:
                return float(record.archetype.scalars.as_arrow_array()[0].as_py())
        raise KeyError(entity)


def _convert_with_capture(monkeypatch, path: Path, out: Path) -> Capture:
    from data_recorder.adapters import rack_run

    capture = Capture()
    original = Recorder.__init__

    def with_capture(self, *args, **kwargs):
        original(self, *args, **kwargs)
        self.sinks.append(capture)

    monkeypatch.setattr(Recorder, "__init__", with_capture)
    rack_run.convert(path, out, homed=None)
    return capture


def test_joint_frame_rows_are_not_mapped_twice(tmp_path: Path, monkeypatch):
    rows = [{"t_wall": 1_763_060_000.0 + k * 0.01, "q": 0.60, "q_board": -1.93, "q_ref": 0.61, "q_target": 0.61, "qd": 0.0,
             "tau": 0.1, "i_q": 0.2, "temp_c": 30.0, "voltage": 36.5, "mode": 10, "fault": 0} for k in range(5)]
    doc = {"joints": {"revolute_14": {"can_id": 15, "sign": 1.0, "zero_board_rad": -2.53, "joint_at_zero_rad": 0.0, "rows": rows}}}
    (tmp_path / "run.json").write_text(json.dumps(doc))
    capture = _convert_with_capture(monkeypatch, tmp_path / "run.json", tmp_path / "run.rrd")
    assert capture.first("positions_deg/revolute_14/real") == pytest.approx(math.degrees(0.60))
    assert capture.first("positions_deg/revolute_14/real.target") == pytest.approx(math.degrees(0.61))
    assert capture.first("devices/can_15/position_deg/real") == pytest.approx(math.degrees(-1.93))
    assert capture.first("devices/can_15/position_deg/real.target") == pytest.approx(math.degrees(0.61 - 2.53))  # inverted to the board frame
    assert capture.first("tracking_errors_deg/revolute_14/real") == pytest.approx(math.degrees(0.01))


def test_board_frame_rows_still_map(tmp_path: Path, monkeypatch):
    rows = [{"t_wall": 1_763_060_000.0, "q": -1.93, "q_ref": -1.92, "qd": 0.0, "mode": 10, "fault": 0}]
    doc = {"joints": {"revolute_14": {"can_id": 15, "sign": 1.0, "zero_board_rad": -2.53, "joint_at_zero_rad": 0.0, "rows": rows}}}
    (tmp_path / "run.json").write_text(json.dumps(doc))
    capture = _convert_with_capture(monkeypatch, tmp_path / "run.json", tmp_path / "run.rrd")
    assert capture.first("positions_deg/revolute_14/real") == pytest.approx(math.degrees(0.60))


WRIST_AB = Path("/archive/datasets/bam_rig/rack_2026-11-13/wrist_ab/wrist_ab_194839/wrist_ab.json")


def test_the_real_wrist_ab_run_lands_in_the_joint_frame(tmp_path: Path, monkeypatch):
    if not WRIST_AB.exists():
        pytest.skip("not on this machine")
    first_row = json.loads(WRIST_AB.read_text())["joints"]["revolute_14"]["rows"][0]
    capture = _convert_with_capture(monkeypatch, WRIST_AB, tmp_path / "ab.rrd")
    assert capture.first("positions_deg/revolute_14/real") == pytest.approx(math.degrees(first_row["q"]))
    assert capture.first("devices/can_15/position_deg/real") == pytest.approx(math.degrees(first_row["q_board"]))


def test_a_hidden_camera_stays_in_the_layout_but_switched_off():
    """The overhead D435 never sees the wrist in wrist runs (Sim to Real Agent, 2026-11-13): logged, but its view starts off."""
    from data_recorder.blueprint import camera_views

    views = {view.name: view for view in camera_views((), ("obsbot", "overhead_d435", "side_d435"), hidden=("overhead_d435",))}
    assert set(views) == {"obsbot", "overhead_d435", "side_d435"}
    assert views["overhead_d435"].visible is False
    assert views["side_d435"].visible is not False and views["obsbot"].visible is not False
