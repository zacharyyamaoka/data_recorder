"""Own tests for the rack-run adapter's optional additions (moves, sim rows) and its board/time rules, on synthetic evidence."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

from rrd_oracle import rrd_rows

T0 = 1_763_060_000.0
N = 200


def _rows(can: int, *, wall: bool = True) -> list[dict]:
    rows = []
    for k in range(N):
        t = 0.01 * k
        row = {"tick": k, "t_mono": 500.0 + t, "phase": "a" if k < 100 else "b", "q": 0.1 * t, "qd": 0.1, "tau": 0.2, "q_ref": 0.1 * t,
               "mode": 10, "fault": 0, "voltage": 36.5}
        if wall:
            row["t_wall"] = T0 + t
        rows.append(row)
    return rows


def _write(tmp_path: Path, **extra) -> Path:
    doc = {"joints": {"revolute_11": {"can_id": 14, "sign": -1, "zero_board_rad": 0.5, "joint_at_zero_rad": 0.25, "rows": _rows(14)}},
           **extra}
    path = tmp_path / "run.json"
    path.write_text(json.dumps(doc))
    return path


def test_moves_with_wall_start_replace_the_phase_stages_and_log_j(tmp_path: Path):
    from data_recorder.adapters import rack_run

    moves = [{"index": i, "t_wall_start": T0 + 0.5 * i, "t_wall_end": T0 + 0.5 * i + 0.4, "J": 1.5 + i, "tracking_rms_deg": 0.1 * i}
             for i in range(3)]
    out = rack_run.convert(_write(tmp_path, moves=moves), tmp_path / "moves.rrd", homed=None)
    rows = rrd_rows(out)
    assert rows["/stage/real"] == 3  # one per move, not the two phases
    assert rows["/metrics/J/real"] == 3
    assert rows["/events/real"] == 3


def test_moves_without_wall_start_fall_back_to_phases(tmp_path: Path):
    from data_recorder.adapters import rack_run

    out = rack_run.convert(_write(tmp_path, moves=[{"index": 0, "J": 1.0}]), tmp_path / "phases.rrd", homed=None)
    rows = rrd_rows(out)
    assert rows["/stage/real"] == 2
    assert "/metrics/J/real" not in rows


def test_sim_rows_overlay_as_domain_sim(tmp_path: Path):
    from data_recorder.adapters import rack_run

    path = _write(tmp_path)
    doc = json.loads(path.read_text())
    doc["joints"]["revolute_11"]["sim_rows"] = [{"t_wall": T0 + 0.01 * k, "q": 0.01 * k, "qd": 0.1} for k in range(50)]
    path.write_text(json.dumps(doc))
    rows = rrd_rows(rack_run.convert(path, tmp_path / "sim.rrd", homed=None))
    assert rows["/positions_deg/revolute_11/sim"] == 50
    assert rows["/velocities_deg_s/revolute_11/sim"] == 50
    assert rows["/positions_deg/revolute_11/real"] == N and rows["/positions_deg/revolute_11/real.target"] == N


def test_sim_board_rows_use_the_joints_own_sign_and_zero(tmp_path: Path):
    from data_recorder.adapters import rack_run

    path = _write(tmp_path)
    doc = json.loads(path.read_text())
    doc["joints"]["revolute_11"]["sim_board_rows"] = [{"t_wall": T0, "q": 1.5, "qd": 2.0, "tau": 3.0}]
    path.write_text(json.dumps(doc))
    run = rack_run.parse(path, homed=None)
    assert run.sim == [(T0, "revolute_11", -1 * (1.5 - 0.5) + 0.25, -2.0, -3.0)]


def test_sim_board_rows_without_a_mapping_are_skipped_not_guessed(tmp_path: Path):
    from data_recorder.adapters import rack_run

    doc = {"joints": {"14": {"can_id": 14, "rows": _rows(14), "sim_board_rows": [{"t_wall": T0, "q": 1.0}]}}}
    path = tmp_path / "nomap.json"
    path.write_text(json.dumps(doc))
    run = rack_run.parse(path, homed=None)
    assert run.sim == [] and run.skipped == 1


def test_wall_time_without_t_wall_comes_from_the_files_mtime(tmp_path: Path):
    from data_recorder.adapters import rack_run

    doc = {"can_id": 17, "rows": _rows(17, wall=False)}
    path = tmp_path / "old.json"
    path.write_text(json.dumps(doc))
    os.utime(path, (T0, T0))
    run = rack_run.parse(path, homed=None)
    walls = [w for w, _, _ in run.samples]
    assert math.isclose(walls[-1], T0) and math.isclose(walls[0], T0 - 0.01 * (N - 1)) and {c for _, c, _ in run.samples} == {17}


def test_board_identity_rules(tmp_path: Path):
    from data_recorder.adapters import rack_run

    doc = {"joints": {"revolute_14": {"can_id": 15, "rows": _rows(15)[:3]}, "16": {"rows": _rows(16)[:3]}},
           "park": {"revolute_14": {"rows": _rows(15)[:2]}}, "claw": {"rows": _rows(17)[:1]},
           "legs": [{"can_id": 14, "joint": "revolute_11", "rows": _rows(14)[:4]}]}
    path = tmp_path / "ids.json"
    path.write_text(json.dumps(doc))
    from collections import Counter

    assert Counter(c for _, c, _ in rack_run.parse(path, homed=None).samples) == {15: 5, 16: 3, 17: 1, 14: 4}
