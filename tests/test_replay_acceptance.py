"""Acceptance tests for `python -m data_recorder.replay` — FROZEN, written before it was built (2026-11-13).

The Sim to Real Agent's wrist A->B runs: an evidence JSON with 10 ms rows per board (t_wall, t_mono, q, qd, tau, i_q,
temp_c, voltage, mode, fault, q_ref, qd_ref) plus camera videos, each with a per-frame wall-clock CSV (frame_index,t_wall).
The fixture below is synthetic in that shape so the test does not wait for the first real run. Read back with Rerun's CLI.
"""

from __future__ import annotations

import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from rrd_oracle import rrd_columns, rrd_rows, rrd_verify

T0 = 1_763_060_000.0
N = 300  # 3 s at 10 ms
HOMED = {"schema": "bam-homed/1", "stamp_utc": "2026-11-13T20:00:00Z",
         "joints": {"revolute_11": {"homed": True, "can_id": 14, "sign": 1, "zero_board_rad": 0.10, "joint_at_zero_rad": 0.0,
                                    "stops_board_rad": None, "source": "test"},
                    "revolute_14": {"homed": True, "can_id": 15, "sign": -1, "zero_board_rad": -0.20, "joint_at_zero_rad": 0.0,
                                    "stops_board_rad": None, "source": "test"}}}


def _rows(can: int, phase_shift: float) -> list[dict]:
    rows = []
    for k in range(N):
        t = k * 0.01
        ref = 0.5 * math.sin(2 * math.pi * 0.5 * t + phase_shift)
        rows.append({"tick": k, "t_wall": T0 + t, "t_mono": 1000.0 + t, "phase": f"move {k // 100}", "q": ref - 0.002,
                     "qd": 0.0, "tau": 0.1, "i_q": 0.3, "temp_c": 31.0, "voltage": 36.5, "mode": 10, "fault": 0,
                     "q_ref": ref, "qd_ref": 0.0})
    return rows


def _evidence(tmp_path: Path) -> Path:
    doc = {"schema": "wrist-ab/1", "port": "/dev/serial/by-id/usb-mjbots_fdcanusb_0607623A-if00",
           "joints": {"revolute_11": {"can_id": 14, "rows": _rows(14, 0.0)},
                      "revolute_14": {"can_id": 15, "rows": _rows(15, 1.0)}},
           "moves": [{"index": i, "tracking_rms_deg": 0.1, "J": 1.0} for i in range(3)]}
    path = tmp_path / "wrist_ab_120000.json"
    path.write_text(json.dumps(doc))
    return path


def _video(folder: Path, name: str, frames: int = 30, fps: int = 15) -> None:
    if not shutil.which("ffmpeg"):
        pytest.skip("ffmpeg not installed")
    folder.mkdir(parents=True, exist_ok=True)
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "lavfi", "-i", f"testsrc=size=320x240:rate={fps}", "-frames:v",
                    str(frames), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-g", "15", str(folder / f"{name}.mp4")], check=True)
    lines = ["frame_index,t_wall"] + [f"{i},{T0 + i / fps:.6f}" for i in range(frames)]
    (folder / f"{name}.csv").write_text("\n".join(lines) + "\n")


def test_replay_writes_one_rrd_with_joints_targets_errors_and_cameras(tmp_path: Path):
    evidence = _evidence(tmp_path)
    homed = tmp_path / "homed.json"
    homed.write_text(json.dumps(HOMED))
    videos = tmp_path / "videos"
    _video(videos, "side_d435")
    _video(videos, "overhead_d435")
    out = tmp_path / "replay.rrd"
    subprocess.run([sys.executable, "-m", "data_recorder.replay", str(evidence), "--videos", str(videos), "--homed", str(homed),
                    "--no-urdf", "-o", str(out)], check=True, timeout=300)
    rrd_verify(out)
    rows = rrd_rows(out)
    for can, joint in ((14, "revolute_11"), (15, "revolute_14")):
        assert rows[f"/devices/can_{can}/position_deg/real"] == N
        assert rows[f"/devices/can_{can}/position_deg/real.target"] == N  # q_ref is the (Ruckig) reference
        assert rows[f"/devices/can_{can}/i_q/real"] == N
        assert rows[f"/devices/can_{can}/temp_c/real"] == N
        assert rows[f"/positions_deg/{joint}/real"] == N  # mapped to the URDF joint via bam-homed/1
        assert rows[f"/positions_deg/{joint}/real.target"] == N
        assert rows[f"/tracking_errors_deg/{joint}/real"] == N  # target - measured, per tick
    # each camera is a video asset plus one frame reference per CSV row, on the wall clock
    for camera in ("side_d435", "overhead_d435"):
        entity = f"/devices/{camera}/video/real"
        assert rows[entity] >= 30, (entity, rows[entity])
        assert any("VideoFrameReference" in c or "AssetVideo" in c for c in rrd_columns(out)[entity])
    assert rows["/stage/real"] == 3  # one transition per distinct phase


def test_replay_defaults_its_output_beside_the_evidence(tmp_path: Path):
    evidence = _evidence(tmp_path)
    homed = tmp_path / "homed.json"
    homed.write_text(json.dumps(HOMED))
    subprocess.run([sys.executable, "-m", "data_recorder.replay", str(evidence), "--homed", str(homed), "--no-urdf"], check=True,
                   timeout=300)
    out = evidence.with_suffix(".rrd")
    assert out.exists()
    assert rrd_rows(out)["/positions_deg/revolute_11/real"] == N
