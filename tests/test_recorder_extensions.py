"""Unit tests for the contract extensions: device kinds, tracking errors and video."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

from rrd_oracle import rrd_columns, rrd_rows, rrd_verify

T0 = 1_763_060_000.0


def test_device_kind_picks_the_series(tmp_path: Path):
    from data_recorder import Recorder

    out = tmp_path / "kinds.rrd"
    with Recorder.to_file(out, domain="real") as rec:
        for k in range(5):
            rec.set_time(wall=T0 + 0.01 * k)
            rec.device("can_14", position=0.1 * k, i_q=0.3)
            rec.device("can_14", kind="command", position=0.1 * k + 0.01)
            rec.device("can_14", kind="target", position=0.1 * k + 0.02, velocity=0.0)
    rows = rrd_rows(out)
    assert rows["/devices/can_14/position_deg/real"] == 5
    assert rows["/devices/can_14/position_deg/real.command"] == 5
    assert rows["/devices/can_14/position_deg/real.target"] == 5
    assert rows["/devices/can_14/velocity_deg_s/real.target"] == 5
    assert "/devices/can_14/velocity/real" not in rows


def test_device_kind_is_checked_and_a_command_fault_is_no_trigger():
    from data_recorder import Recorder

    rec = Recorder(domain="real", sinks=[], blueprint=False)
    fired: list[str] = []
    rec.on_trigger(fired.append)
    with pytest.raises(ValueError, match="comand"):
        rec.device("can_1", kind="comand", position=0.0)
    rec.device("can_1", kind="command", fault=33)
    assert fired == []
    rec.device("can_1", fault=33)
    assert fired == ["fault can_1 code 33"]


def test_tracking_errors_land_beside_the_other_joint_fields(tmp_path: Path):
    from data_recorder import Recorder

    out = tmp_path / "errors.rrd"
    with Recorder.to_file(out, domain="real") as rec:
        for k in range(4):
            rec.set_time(wall=T0 + 0.01 * k)
            rec.joints({"revolute_11": 0.5}, tracking_errors={"revolute_11": 0.002})
            rec.joints({"revolute_11": 0.502}, kind="target")
    rows = rrd_rows(out)
    assert rows["/tracking_errors_deg/revolute_11/real"] == 4
    assert rows["/positions_deg/revolute_11/real.target"] == 4


def _video(path: Path, frames: int = 20, fps: int = 10) -> None:
    if not shutil.which("ffmpeg"):
        pytest.skip("ffmpeg not installed")
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-f", "lavfi", "-i", f"testsrc=size=160x120:rate={fps}", "-frames:v",
                    str(frames), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-g", "10", str(path)], check=True)


def test_video_is_one_asset_and_one_reference_per_frame(tmp_path: Path):
    from data_recorder import Recorder

    mp4 = tmp_path / "cam.mp4"
    _video(mp4, frames=20)
    out = tmp_path / "video.rrd"
    with Recorder.to_file(out, domain="real") as rec:
        rec.video("side_d435", mp4, [T0 + 0.1 * i for i in range(20)])
    rrd_verify(out)
    rows = rrd_rows(out)
    assert rows["/devices/side_d435/video/real"] == 21  # the static asset + 20 frame references
    columns = rrd_columns(out)["/devices/side_d435/video/real"]
    assert any("AssetVideo" in c for c in columns) and any("VideoFrameReference" in c for c in columns)


def test_video_with_a_short_csv_pairs_the_overlap_and_warns(tmp_path: Path):
    from data_recorder import Recorder

    mp4 = tmp_path / "cam.mp4"
    _video(mp4, frames=20)
    out = tmp_path / "short.rrd"
    with Recorder.to_file(out, domain="real") as rec:
        rec.video("side_d435", mp4, [T0 + 0.1 * i for i in range(12)])
    rows = rrd_rows(out)
    assert rows["/devices/side_d435/video/real"] == 13
    assert rows["/events/real"] == 1


def test_blueprint_has_a_2d_view_per_video():
    from data_recorder.blueprint import camera_views, default_blueprint

    assert len(camera_views(videos=["a", "b"])) == 2
    assert default_blueprint(videos=["a"]) is not None
