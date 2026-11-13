"""Own tests for the replay: the URDF animation (a tiny stand-in URDF), the moves metrics and the URDF finder."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

from rrd_oracle import rrd_rows, rrd_verify

T0 = 1_763_060_000.0
N = 100
URDF = """<?xml version="1.0"?>
<robot name="tiny">
  <link name="base"/><link name="l1"/><link name="l2"/>
  <joint name="revolute_11" type="revolute"><parent link="base"/><child link="l1"/><origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
  <joint name="revolute_14" type="revolute"><parent link="l1"/><child link="l2"/><origin xyz="0 0 0.1"/><axis xyz="0 1 0"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
</robot>
"""


def _evidence(tmp_path: Path) -> tuple[Path, Path]:
    rows = [{"t_wall": T0 + 0.01 * k, "t_mono": 9.0 + 0.01 * k, "phase": "x", "q": 0.1 * math.sin(k / 10), "qd": 0.0, "tau": 0.0,
             "q_ref": 0.1 * math.sin(k / 10), "mode": 10, "fault": 0, "voltage": 36.5} for k in range(N)]
    doc = {"joints": {"revolute_11": {"can_id": 14, "sign": 1, "zero_board_rad": 0.0, "joint_at_zero_rad": 0.0, "rows": rows},
                      "revolute_14": {"can_id": 15, "sign": -1, "zero_board_rad": 0.0, "joint_at_zero_rad": 0.0, "rows": rows}},
           "moves": [{"index": 0, "t_wall_start": T0, "J": 2.0}]}
    evidence = tmp_path / "ab.json"
    evidence.write_text(json.dumps(doc))
    urdf = tmp_path / "tiny.urdf"
    urdf.write_text(URDF)
    return evidence, urdf


def test_replay_logs_and_animates_the_urdf(tmp_path: Path):
    evidence, urdf = _evidence(tmp_path)
    out = tmp_path / "ab.rrd"
    subprocess.run([sys.executable, "-m", "data_recorder.replay", str(evidence), "--urdf", str(urdf), "-o", str(out)], check=True,
                   timeout=300)
    rrd_verify(out)
    rows = rrd_rows(out)
    assert rows["/robot/joint_transforms/revolute_11"] == N
    assert rows["/robot/joint_transforms/revolute_14"] == N
    assert any(path.startswith("/robot/") and "joint_transforms" not in path for path in rows)  # the URDF's own entities
    assert rows["/metrics/J/real"] == 1


def test_replay_without_a_findable_urdf_still_writes_the_recording(tmp_path: Path):
    evidence, _ = _evidence(tmp_path)
    out = tmp_path / "nourdf.rrd"
    subprocess.run([sys.executable, "-m", "data_recorder.replay", str(evidence), "--urdf", str(tmp_path / "missing.urdf"), "-o", str(out)],
                   check=True, timeout=300)
    rows = rrd_rows(out)
    assert rows["/positions_deg/revolute_11/real"] == N
    assert not any(path.startswith("/robot/") for path in rows)


def test_find_urdf_reads_the_record_when_the_library_is_not_installed(tmp_path: Path, monkeypatch):
    from data_recorder import replay

    bundle = tmp_path / "bundle"
    (bundle / "urdf").mkdir(parents=True)
    (bundle / "urdf" / "x.urdf").write_text(URDF)
    (bundle / "robot.json").write_text(json.dumps({"urdf": "urdf/x.urdf"}))
    records = tmp_path / "records"
    records.mkdir()
    (records / "demo_v1.py").write_text(f"DESCRIPTION = VersionedDescription(name='demo', bundle=BundleRef(path='{bundle}'))\n")
    monkeypatch.setenv("BAM_CAD_DESCRIPTIONS_DIR", str(records))
    assert replay.find_urdf("demo_v1") == bundle / "urdf" / "x.urdf"
    assert replay.find_urdf("nothing_v9") is None
