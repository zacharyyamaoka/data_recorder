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


HOMED_1824 = Path("/archive/datasets/bam_rig/full_arm/homed/homed_2026-11-13T182448Z.json")


def test_the_3d_arm_uses_the_same_joint_angles_as_the_plots_and_the_homed_file():
    """Ground truth (Sim to Real Agent, 2026-11-13, confirmed by the ArUco sign fits): for revolute_11/14/17/5,
    q_joint = +1 * (q_board - zero_board_rad) + 0 per homed_2026-11-13T182448Z.json. The 3D arm once re-mapped a joint-frame q
    and drew W2 145 deg off."""
    if not (WRIST_AB.exists() and HOMED_1824.exists()):
        pytest.skip("not on this machine")
    from data_recorder.adapters import rack_run
    from data_recorder.replay import urdf_angles

    homed = json.loads(HOMED_1824.read_text())["joints"]
    source = json.loads(WRIST_AB.read_text())["joints"]
    angles = urdf_angles(rack_run.parse(WRIST_AB, homed=None))
    for joint in ("revolute_11", "revolute_14", "revolute_17", "revolute_5"):
        entry = homed[joint]
        rows = source[joint]["rows"]
        expected = [entry["sign"] * (row["q_board"] - entry["zero_board_rad"]) + (entry.get("joint_at_zero_rad") or 0.0) for row in rows]
        got = angles[joint][1]
        assert len(got) == len(rows), joint
        assert max(abs(g - e) for g, e in zip(got, expected)) < 1e-6, joint
        assert max(abs(g - row["q"]) for g, row in zip(got, rows)) < 1e-6, joint


def test_the_unpowered_five_bar_is_drawn_at_its_stated_pose_and_flagged():
    if not WRIST_AB.exists():
        pytest.skip("not on this machine")
    from data_recorder.adapters import rack_run
    from data_recorder.replay import FIVEBAR_JOINTS, assumed_fivebar

    run = rack_run.parse(WRIST_AB, homed=None)
    pose = assumed_fivebar(run)
    assert set(pose) == set(FIVEBAR_JOINTS)  # none of them has rows: all five are assumptions
    assert all(value == 0.0 for value in pose.values())  # the run states the description's zero (fivebar_pose.assumed_for_gravity_deg)
    assert run.fivebar_pose and run.fivebar_pose.get("angles_deg") is None
