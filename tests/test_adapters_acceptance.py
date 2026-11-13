"""Acceptance tests for the offline adapters (one per producer) — FROZEN, written before the adapters were built.

They read today's real files under /archive read-only and skip where those files are absent (another machine).
Expected counts are computed here from the SOURCE files, never from data_recorder code; the .rrd is read with
Rerun's own CLI (rrd_oracle).
"""

from __future__ import annotations

import json
import subprocess
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from rrd_oracle import rrd_rows, rrd_verify

RACK = Path("/archive/datasets/bam_rig/rack_2026-11-13")
CLAW = RACK / "claw_jog" / "claw_jog_can17_174717.json"
HOME = RACK / "wrist_home_v1" / "wrist_home_v1_182448.json"
BRINGUP = RACK / "wrist_bringup" / "wrist_bringup_171356.json"
PICK = Path("/archive/datasets/bam_rig/rack_2026-11-10/fivebar_real/pick_loop_full_arm_twin_1113_5983a8220_173543")


def _rows_lists(node):
    if isinstance(node, dict):
        for key, value in node.items():
            if key == "rows" and isinstance(value, list) and value and isinstance(value[0], dict) and "q" in value[0]:
                yield value
            else:
                yield from _rows_lists(value)
    elif isinstance(node, list):
        for value in node:
            yield from _rows_lists(value)


def _phase_changes(rows: list[dict]) -> int:
    changes, last = 0, object()
    for row in rows:
        if row.get("phase") != last:
            changes += 1
            last = row.get("phase")
    return changes


def _need(path: Path):
    if not path.exists():
        pytest.skip(f"{path} not on this machine")


# ── rack runs (Sim to Real Agent's tools: claw_jog, wrist_home_v1, wrist_bringup, wrist_burnin) ────────────


def test_rack_run_claw_jog_every_tick_measured_and_commanded(tmp_path: Path):
    _need(CLAW)
    from data_recorder.adapters import rack_run

    source = json.loads(CLAW.read_text())
    rows = source["rows"]
    out = rack_run.convert(CLAW, tmp_path / "claw.rrd")
    rrd_verify(out)
    counts = rrd_rows(out)
    assert counts["/devices/can_17/position_deg/real"] == len(rows)
    assert counts["/devices/can_17/position_deg/real.command"] == len(rows)
    assert counts["/devices/can_17/velocity_deg_s/real"] == len(rows)
    assert counts["/devices/can_17/torque/real"] == len(rows)
    assert counts["/stage/real"] == _phase_changes(rows)


def test_rack_run_wrist_home_keeps_every_board_and_every_row(tmp_path: Path):
    _need(HOME)
    from data_recorder.adapters import rack_run

    source = json.loads(HOME.read_text())
    total = sum(len(rows) for rows in _rows_lists(source))
    out = rack_run.convert(HOME, tmp_path / "home.rrd")
    counts = rrd_rows(out)
    positions = {path: n for path, n in counts.items() if path.startswith("/devices/can_") and path.endswith("/position_deg/real")}
    assert sum(positions.values()) == total, positions
    expected_cans = {str(j["can_id"]) for j in source["joints"].values()}
    assert {path.split("/")[2].removeprefix("can_") for path in positions} >= expected_cans


def test_rack_run_wrist_bringup_carries_current_and_temperature(tmp_path: Path):
    _need(BRINGUP)
    from data_recorder.adapters import rack_run

    source = json.loads(BRINGUP.read_text())
    rows16 = source["joints"]["16"]["rows"]
    out = rack_run.convert(BRINGUP, tmp_path / "bringup.rrd")
    counts = rrd_rows(out)
    assert counts["/devices/can_16/i_q/real"] == len(rows16)
    assert counts["/devices/can_16/temp_c/real"] == len(rows16)
    assert counts["/devices/can_16/voltage/real"] == len(rows16)


def test_rack_run_import_from_the_cli(tmp_path: Path):
    _need(CLAW)
    out = tmp_path / "cli.rrd"
    subprocess.run([sys.executable, "-m", "data_recorder", "import", "rack-run", str(CLAW), "-o", str(out)], check=True, timeout=120)
    assert rrd_rows(out)["/devices/can_17/position_deg/real"] == len(json.loads(CLAW.read_text())["rows"])


# ── the full-arm twin pick loop (PnP agent's pick_loop_v1 / full_arm) ─────────────────────────────────────


def test_pick_loop_twin_lands_on_the_one_schema(tmp_path: Path):
    _need(PICK)
    from data_recorder.adapters import pick_loop

    commands = np.load(PICK / "commands.npz")
    timeline = np.load(PICK / "timeline.npz")
    wrist = np.load(PICK / "wrist.npz")
    n_cmd = len(commands["t"])
    n_measured = sum(timeline[k].shape[0] for k in timeline.files)
    n_wrist = len(wrist["t"])
    out = pick_loop.convert(PICK, tmp_path / "pick.rrd")
    rrd_verify(out)
    counts = rrd_rows(out)
    # the five-bar's two driven joints, in URDF names, commanded and measured
    for joint in ("revolute_6", "revolute_7"):
        assert counts[f"/positions_deg/{joint}/twin.command"] == n_cmd, joint
        assert counts[f"/positions_deg/{joint}/twin"] == n_measured, joint
    # the wrist, target and measured
    for joint in ("revolute_11", "revolute_14", "revolute_17"):
        assert counts[f"/positions_deg/{joint}/twin"] == n_wrist, joint
        assert counts[f"/positions_deg/{joint}/twin.target"] == n_wrist, joint
    # one stage transition per move: the move names are the stage lane
    assert counts["/stage/twin"] == len(timeline.files)
    # every attempt's outcome is an event
    attempts = [json.loads(line) for line in (PICK / "attempts.jsonl").read_text().splitlines() if line.strip()]
    assert counts["/events/twin"] >= sum(1 for a in attempts if "outcome" in a)


def test_pick_loop_import_from_the_cli(tmp_path: Path):
    _need(PICK)
    out = tmp_path / "cli_pick.rrd"
    subprocess.run([sys.executable, "-m", "data_recorder", "import", "pick-loop", str(PICK), "-o", str(out)], check=True, timeout=300)
    assert rrd_rows(out)["/stage/twin"] == len(np.load(PICK / "timeline.npz").files)


def test_real_and_twin_share_joint_paths(tmp_path: Path):
    """Sim/twin and real overlay per joint only if both write /positions_deg/<urdf joint>/<series>."""
    _need(PICK)
    _need(HOME)
    from data_recorder.adapters import pick_loop, rack_run

    twin = rrd_rows(pick_loop.convert(PICK, tmp_path / "twin.rrd"))
    real = rrd_rows(rack_run.convert(HOME, tmp_path / "real.rrd", homed=None))
    twin_joints = {p.split("/")[2] for p in twin if p.startswith("/positions_deg/")}
    assert {"revolute_11", "revolute_14", "revolute_17"} <= twin_joints
    # the real wrist run names its joints (joints/revolute_11/...), so it lands on the same URDF paths
    real_joints = {p.split("/")[2] for p in real if p.startswith("/positions_deg/")}
    assert {"revolute_11", "revolute_14", "revolute_17"} <= real_joints
