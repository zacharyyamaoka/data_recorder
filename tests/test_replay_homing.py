"""Own tests for the replay's ghost-until-homed: each homing joint's child-link geometry is GHOST_RGBA from t = 0 and its own colour
from the end of its seek (a tiny mesh URDF), and the real wrist_home_v1_182448 (skipped when /archive is not on this machine)."""

from __future__ import annotations

import collections
import json
import subprocess
import sys
from pathlib import Path

import pytest

from rrd_oracle import rrd_verify

T0 = 1_763_060_000.0
GHOST = 0x7D8CAF38  # blueprint.GHOST_RGBA (125, 140, 175, round(0.22 * 255)) packed RGBA
STL = """solid tri
facet normal 0 0 1
 outer loop
  vertex 0 0 0
  vertex 0.05 0 0
  vertex 0 0.05 0
 endloop
endfacet
endsolid tri
"""
URDF = """<?xml version="1.0"?>
<robot name="tiny">
  <link name="base"/>
  <link name="w1"><visual><geometry><mesh filename="tri.stl"/></geometry><material name="red"><color rgba="1 0 0 1"/></material></visual></link>
  <link name="w2"><visual><geometry><mesh filename="tri.stl"/></geometry></visual></link>
  <link name="claw"><visual><geometry><mesh filename="tri.stl"/></geometry></visual></link>
  <joint name="revolute_11" type="revolute"><parent link="base"/><child link="w1"/><origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="revolute_14" type="revolute"><parent link="w1"/><child link="w2"/><origin xyz="0 0 0.1"/><axis xyz="0 1 0"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="revolute_5" type="revolute"><parent link="w2"/><child link="claw"/><origin xyz="0 0 0.1"/><axis xyz="0 1 0"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
</robot>
"""
WRIST_HOME = Path("/archive/datasets/bam_rig/rack_2026-11-13/wrist_home_v1/wrist_home_v1_182448.json")


def _rows(phases: list[tuple[str, int]], start: float) -> list[dict]:
    rows, k = [], 0
    for phase, count in phases:
        for _ in range(count):
            rows.append({"t_wall": start + 0.01 * k, "phase": phase, "q": 0.001 * k, "qd": 0.0, "mode": 10, "fault": 0})
            k += 1
    return rows


def _evidence(tmp_path: Path) -> tuple[Path, Path]:
    w1 = {"can_id": 14, "sign": 1, "zero_board_rad": 0.0, "joint_at_zero_rad": 0.0, "seek": {"contact": True}, "homed": True,
          "rows": _rows([("seek+", 50), ("backoff+", 10), ("revolute_11 to 0", 20)], T0)}
    w2 = {"can_id": 15, "sign": 1, "zero_board_rad": 0.0, "joint_at_zero_rad": 0.0, "seek": {"contact": False},
          "rows": _rows([("seek-", 40)], T0 + 1.0)}
    doc = {"joints": {"revolute_11": w1, "revolute_14": w2},
           "claw": {"rows": _rows([("claw to its hold", 30)], T0 - 0.5)}}  # the claw (CAN 17) was homed before this run
    evidence = tmp_path / "wrist_home_v1_test.json"
    evidence.write_text(json.dumps(doc))
    homed = tmp_path / "homed.json"
    homed.write_text(json.dumps({"schema": "bam-homed/1", "joints": {
        "revolute_5": {"can_id": 17, "homed": True, "sign": 1, "zero_board_rad": 0.0, "joint_at_zero_rad": 0.0}}}))
    (tmp_path / "tri.stl").write_text(STL)
    urdf = tmp_path / "tiny.urdf"
    urdf.write_text(URDF)
    return evidence, homed, urdf


def albedo_rows(path: Path) -> tuple[dict[str, list[tuple[float, int | None]]], collections.Counter]:
    """link -> sorted (t, packed RGBA) of every TEMPORAL albedo_factor row, and the links with static mesh components (Rerun's reader)."""
    from rerun.chunk import RrdReader

    temporal: dict[str, list[tuple[float, int | None]]] = collections.defaultdict(list)
    static: collections.Counter = collections.Counter()
    for chunk in RrdReader(path).stream():
        if "/visual_geometries/" not in chunk.entity_path:
            continue
        batch = chunk.to_record_batch()
        link = chunk.entity_path.split("/visual_geometries/")[1].split("/")[0]
        if chunk.is_static:
            static[link] += any(name.startswith("Asset3D:") for name in batch.schema.names)
            continue
        if "Asset3D:albedo_factor" not in batch.schema.names:
            continue
        times = batch.column("t").cast("int64").to_pylist()
        for ns, value in zip(times, batch.column("Asset3D:albedo_factor").to_pylist()):
            temporal[link].append((ns / 1e9, value[0] if value else None))
    return {link: sorted(rows) for link, rows in temporal.items()}, static


def test_homing_parse_finds_the_end_of_each_seek(tmp_path: Path):
    from data_recorder.adapters import rack_run

    evidence, homed, _ = _evidence(tmp_path)
    run = rack_run.parse(evidence, homed)
    assert run.homing == {"revolute_11": pytest.approx(T0 + 0.49), "revolute_14": None}  # W2's seek found no stop: never homed


def test_explicit_homed_time_and_homed_rows_win(tmp_path: Path):
    from data_recorder.adapters import rack_run

    rows = _rows([("seek+", 5), ("hold", 5)], T0)
    rows[7]["homed"] = True
    doc = {"joints": {"revolute_11": {"can_id": 14, "rows": rows, "homed": True, "seek": {}, "homed_t_wall": T0 + 3.0},
                      "revolute_14": {"can_id": 15, "rows": rows, "homed": True, "seek": {}},
                      "revolute_17": {"can_id": 16, "sign": 1, "zero_board_rad": 0.0, "joint_at_zero_rad": 0.0,
                                      "rows": _rows([("hold", 5)], T0)}}}  # not a homing step: not listed
    path = tmp_path / "e.json"
    path.write_text(json.dumps(doc))
    assert rack_run.parse(path, None).homing == {"revolute_11": T0 + 3.0, "revolute_14": pytest.approx(T0 + 0.07)}


def test_links_are_ghosted_until_their_joint_is_homed(tmp_path: Path):
    evidence, homed, urdf = _evidence(tmp_path)
    out = tmp_path / "home.rrd"
    subprocess.run([sys.executable, "-m", "data_recorder.replay", str(evidence), "--urdf", str(urdf), "--homed", str(homed),
                    "-o", str(out)], check=True, timeout=300)
    rrd_verify(out)
    temporal, static = albedo_rows(out)
    # W1: ghost at t = 0 (the claw's first row, T0 - 0.5), its own red from its last seek row on
    assert temporal["w1"] == [(0.0, GHOST), (pytest.approx(0.49 + 0.5, abs=1e-6), 0xFF0000FF)]
    # W2: its seek found no stop, so ghosted the whole run
    assert temporal["w2"] == [(0.0, GHOST)]
    # the claw was homed before the run: static, normal, no temporal albedo
    assert "claw" not in temporal and static["claw"] >= 1
    assert static["w1"] == static["w2"] == 0  # a static mesh would shadow the temporal albedo


@pytest.mark.skipif(not WRIST_HOME.exists(), reason="/archive rack evidence absent")
def test_wrist_home_v1_182448_ghosts_each_wrist_link_until_its_seek_ends(tmp_path: Path):
    from data_recorder import replay

    if replay.find_urdf() is None:
        pytest.skip("bam_fb_v2 URDF not on this machine")
    out = tmp_path / "wrist_home.rrd"
    subprocess.run([sys.executable, "-m", "data_recorder.replay", str(WRIST_HOME), "-o", str(out)], check=True, timeout=600)
    rrd_verify(out)
    doc = json.loads(WRIST_HOME.read_text())
    # the oracle, from the file alone: every row has only a monotonic t, so a seek's end relative to the first row of the file is
    # exactly t(last seek row) - min t (rack_run's wall = mtime - (latest - t) shifts both by the same amount)
    first = min(row["t"] for rows in ([doc["claw"]["rows"]] + [p["rows"] for p in doc["park"].values()]
                                       + [j["rows"] for j in doc["joints"].values()]) for row in rows)
    expected = {joint: max(r["t"] for r in entry["rows"] if r["phase"].startswith("seek")) - first
                for joint, entry in doc["joints"].items()}
    temporal, static = albedo_rows(out)
    links = {"revolute_11": "hard_stop", "revolute_14": "hard_stop_2", "revolute_17": "hard_stop_3"}  # each wrist joint's child link
    for joint, link in links.items():
        rows = temporal[link]
        visuals = len(rows) // 2
        assert visuals > 0 and len(rows) == 2 * visuals  # one ghost and one normal row per visual mesh
        assert sorted({t for t, _ in rows}) == [0.0, pytest.approx(expected[joint], abs=1e-3)]
        assert [value for t, value in rows if t == 0.0] == [GHOST] * visuals
        assert all(value != GHOST for t, value in rows if t > 0.0)
        assert static[link] == 0
    assert expected["revolute_11"] < expected["revolute_14"] < expected["revolute_17"]  # one at a time, W1 first
    assert "moving_finger" in static and "moving_finger" not in temporal  # the claw: homed by claw_jog before the run
