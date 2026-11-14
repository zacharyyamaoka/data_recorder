"""Own tests for the bam_pick_worlds adapter: a synthetic run (exact rows, lanes, label, layout on t) and real case files (skipped
when bam_ws' reports are not on this machine)."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

from rrd_oracle import rrd_rows, rrd_verify

REPORTS = Path("/home/bam/bam_ws/reports/media/pick-worlds-2026-11-13")
R0_RUN = REPORTS / "r0-o1-v9-oracle-017da23"  # seed20260733 case 10: a finger on the conveyor rim in both worlds
LEFT_HAND_RUN = REPORTS / "Robot3.FiveBar_CrabClaw-Obj0.Rectangles-Belt0.Static-lefthand"  # after the left-hand fix (hand -1)
MIRROR_RUN = REPORTS / "Robot3.FiveBar_CrabClaw-Obj0.Rectangles-Belt2.Runway-ridecarry"  # 03a6a6e3e, before the fix

NAMES = ["shoulder_joint", "l1_joint", "rail_joint"]


def _case(world: str, n: int, *, hand: int | None, contacts: list[dict], passed: bool = True) -> dict:
    t = [0.1 * k for k in range(n)]
    q = [[0.01 * k, -0.02 * k, 0.001 * k] for k in range(n)]
    target = q if world == "kinematic" else [[a + 0.001, b, c] for a, b, c in q]
    mount = {"rule": "rail_two_stops_per_pick"} | ({"hand": hand} if hand is not None else {})
    return {"schema": "bam-pick-worlds-episode-log/1", "world": world, "episode_id": "four_dof_static/0000", "robot": "bam_fb_crab_claw",
            "samples": {"t": t, "q": q, "qd": [[0.0, 0.0, 0.0]] * n, "q_target": target},
            "events": [{"time_s": 0.2, "name": "close_command", "detail": "hand channel starts closing"}],
            "contacts": contacts,
            "outcome": {"passed": passed, "failure_codes": [] if passed else ["bin_collision"], "placed_bin": "left_far",
                        "cause": "" if passed else "fixed_finger hit bin_left_far_wall at 0.3 s", "warnings": []},
            "scene": {"object_type": "blue_brick", "destination_bin": "left_far", "mount": mount}}


def _run(tmp_path: Path, hand: int | None) -> Path:
    run = tmp_path / "Robot3.synthetic"
    seed = run / "seed7"
    for folder in ("kinematic", "mujoco", "trajectories"):
        (seed / folder).mkdir(parents=True)
    rejected = {"kind": "robot_scene", "phase": "carry", "robot_body": "fixed_finger", "scene_body": "bin_left_far_wall",
                "time_s": 0.3, "accepted": False}
    accepted = {"kind": "robot_target_approach", "phase": "approach", "robot_body": "fixed_finger", "scene_body": "workpiece_00",
                "time_s": 0.15, "accepted": True}
    for case, (kin_rows, mj_rows) in enumerate(((10, 6), (8, 12))):
        (seed / "kinematic" / f"case_{case:04d}.json").write_text(json.dumps(_case("kinematic", kin_rows, hand=hand, contacts=[accepted])))
        (seed / "mujoco" / f"case_{case:04d}.json").write_text(json.dumps(
            _case("mujoco", mj_rows, hand=hand, contacts=[accepted, rejected, dict(rejected, phase="release", time_s=0.4)], passed=False)))
        (seed / "trajectories" / f"case_{case:04d}.json").write_text(json.dumps(
            {"joint_names": NAMES, "waypoint_names": ["start", "start_joint_line_01", "pre_grasp-start_grasp-1", "lift_f2",
                                                      "carry_transit_joint_line"], "t_waypoint": [0.0, 0.1, 0.2, 0.3, 0.4]}))
    return run


def _texts(path: Path, entity: str) -> list[str]:
    from rerun.chunk import RrdReader

    texts = []
    for chunk in RrdReader(path).stream():
        if chunk.entity_path == entity:
            batch = chunk.to_record_batch()
            for name in ("TextLog:text", "StateChange:state", "RecordingInfo:name"):
                if name in batch.schema.names:
                    texts += [value[0] for value in batch.column(name).to_pylist()]
    return texts


def _times(path: Path, entity: str) -> list[float]:
    from rerun.chunk import RrdReader

    times = []
    for chunk in RrdReader(path).stream():
        if chunk.entity_path == entity and not chunk.is_static:
            times += [ns / 1e9 for ns in chunk.to_record_batch().column("t").cast("int64").to_pylist()]
    return sorted(times)


def test_synthetic_run_overlays_both_worlds_per_case(tmp_path: Path):
    run = _run(tmp_path, hand=-1)
    out_dir = tmp_path / "out"
    subprocess.run([sys.executable, "-m", "data_recorder", "import", "pick-worlds", str(run), "-o", str(out_dir), "--no-video"], check=True,
                   timeout=300)
    out = out_dir / "Robot3.synthetic_seed7.rrd"
    rrd_verify(out)
    rows = rrd_rows(out)
    for joint in ("shoulder_joint", "l1_joint"):
        assert rows[f"/positions_deg/{joint}/kin"] == 10 + 8
        assert rows[f"/positions_deg/{joint}/mujoco"] == 6 + 12
        assert rows[f"/positions_deg/{joint}/mujoco.target"] == 6 + 12
        assert rows[f"/tracking_errors_deg/{joint}/mujoco"] == 6 + 12
        assert f"/positions_deg/{joint}/kin.target" not in rows  # the kinematic world's target is its q
    # the rail is metres: never under /positions_deg
    assert "/positions_deg/rail_joint/kin" not in rows
    assert rows["/devices/rail_joint/linear_position_mm/kin"] == 18
    assert rows["/devices/rail_joint/linear_position_mm/mujoco.target"] == 18
    # collision lane: "no collision" at each case's start, then "collision" at the FIRST rejected contact only
    assert _texts(out, "/flags/collision/mujoco") == ["no collision", "collision", "no collision", "collision"]
    assert _texts(out, "/flags/collision/kin") == ["no collision", "no collision"]
    # case 1 starts GAP_S after the longer world of case 0 (the kinematic one: its last sample at 0.9 s)
    from data_recorder.adapters.pick_worlds import GAP_S

    starts = _times(out, "/flags/collision/kin")
    assert starts == pytest.approx([0.0, 0.9 + GAP_S])
    assert _times(out, "/flags/collision/mujoco") == pytest.approx([0.0, 0.3, 0.9 + GAP_S, 0.9 + GAP_S + 0.3])
    stages = _texts(out, "/stage/kin")
    assert stages[:4] == ["start", "pre_grasp", "lift", "carry_transit"]
    events = _texts(out, "/events/mujoco")
    assert any(text.startswith("outcome FAIL") and "bin_collision" in text for text in events)
    assert any(text.startswith("collision: fixed_finger x bin_left_far_wall") for text in events)
    assert not any("mirror" in text for text in events + _texts(out, "/__properties"))


def test_a_five_bar_run_without_the_left_hand_says_mirror_image(tmp_path: Path):
    from data_recorder.adapters import pick_worlds

    run = _run(tmp_path, hand=None)
    [out] = pick_worlds.convert(run, tmp_path / "out", cases=[0], video=False)
    assert out.name == "Robot3.synthetic_seed7_mirror-image-arm.rrd"
    assert _texts(out, "/__properties") == [f"Robot3.synthetic · seed 7 · {pick_worlds.MIRROR_LABEL}"]
    for domain in ("kin", "mujoco"):
        events = _texts(out, f"/events/{domain}")
        assert events[0].startswith(pick_worlds.MIRROR_LABEL)
        assert events[1].endswith(pick_worlds.MIRROR_LABEL)  # the case's own first line


def test_phase_names_drop_their_interpolation_suffixes():
    from data_recorder.adapters.pick_worlds import _phases

    tape = {"waypoint_names": ["start", "start_joint_line_01", "above_pick_f1", "above_pick_f3", "start_grasp-closed_grasp-3",
                               "closed_grasp", "gripped_joint_line", "ready"], "t_waypoint": list(range(8))}
    assert _phases(tape) == [(0.0, "start"), (2.0, "above_pick"), (4.0, "start_grasp"), (5.0, "closed_grasp"), (6.0, "gripped"),
                             (7.0, "ready")]


@pytest.mark.skipif(not (R0_RUN / "seed20260733" / "mujoco" / "case_0010.json").exists(), reason="bam_ws pick-worlds reports absent")
def test_real_case_rows_and_collisions(tmp_path: Path):
    from data_recorder.adapters import pick_worlds

    [out] = pick_worlds.convert(R0_RUN, tmp_path, seeds=[20260733], cases=[10], video=False)
    rrd_verify(out)
    rows = rrd_rows(out)
    seed = R0_RUN / "seed20260733"
    names = json.loads((seed / "trajectories" / "case_0010.json").read_text())["joint_names"]
    for folder, domain in pick_worlds.WORLDS:
        doc = json.loads((seed / folder / "case_0010.json").read_text())
        count = len(doc["samples"]["t"])
        assert rows[f"/positions_deg/wrist_yaw_joint/{domain}"] == count
        assert rows[f"/devices/x_joint/linear_position_mm/{domain}"] == count  # cartesian_linear's axes are metres
        rejected = sorted(c["time_s"] for c in doc["contacts"] if not c["accepted"])
        assert _texts(out, f"/flags/collision/{domain}") == ["no collision", "collision"]
        assert _times(out, f"/flags/collision/{domain}") == pytest.approx([0.0, rejected[0]], abs=1e-6)
        assert any(t.startswith("outcome FAIL") for t in _texts(out, f"/events/{domain}"))
    assert names[0] == "x_joint" and "/positions_deg/x_joint/kin" not in rows


@pytest.mark.skipif(not (MIRROR_RUN / "seed20260731" / "kinematic" / "case_0003.json").exists()
                    or not (LEFT_HAND_RUN / "seed20260731" / "kinematic" / "case_0000.json").exists(),
                    reason="bam_ws pick-worlds reports absent")
def test_real_runs_before_the_left_hand_fix_are_labelled_and_after_it_are_not(tmp_path: Path):
    from data_recorder.adapters import pick_worlds

    [mirror] = pick_worlds.convert(MIRROR_RUN, tmp_path, seeds=[20260731], cases=[3], video=False)
    [left] = pick_worlds.convert(LEFT_HAND_RUN, tmp_path, seeds=[20260731], cases=[0], video=False)
    assert mirror.name.endswith("_mirror-image-arm.rrd") and pick_worlds.MIRROR_LABEL in _texts(mirror, "/__properties")[0]
    assert "mirror" not in left.name and not any("mirror" in text for text in _texts(left, "/events/kin") + _texts(left, "/__properties"))
    rows = rrd_rows(left)
    assert rows["/positions_deg/shoulder_joint/kin"] == len(json.loads(
        (LEFT_HAND_RUN / "seed20260731" / "kinematic" / "case_0000.json").read_text())["samples"]["t"])
    assert "/positions_deg/rail_joint/kin" not in rows and rows["/devices/rail_joint/linear_position_mm/kin"] > 0


@pytest.mark.skipif(not (LEFT_HAND_RUN / "seed20260731" / "mujoco" / "case_0001.json").exists() or not
                    __import__("data_recorder.adapters.pick_worlds", fromlist=["x"]).PICK_WORLDS_PYTHON.exists(),
                    reason="bam_ws pick-worlds reports or bam_pick_worlds' environment absent")
def test_real_cases_get_a_video_per_camera_and_world_on_the_lanes_t(tmp_path: Path):
    """The render (bam_pick_worlds' own renderer, its own venv) of two cases: four streams, each frame at one of its world's
    sample times, case 1's frames after case 1's start on t, and as many references as the MP4 has frames."""
    import csv

    from data_recorder.adapters import pick_worlds

    [out] = pick_worlds.convert(LEFT_HAND_RUN, tmp_path, seeds=[20260731], cases=[0, 1])
    rrd_verify(out)
    rows = rrd_rows(out)
    videos = out.with_name(out.stem + "_videos")
    seed = LEFT_HAND_RUN / "seed20260731"
    kin0 = json.loads((seed / "kinematic" / "case_0000.json").read_text())["samples"]["t"]
    mj0 = json.loads((seed / "mujoco" / "case_0000.json").read_text())["samples"]["t"]
    case1_start = max(kin0[-1], mj0[-1]) + pick_worlds.GAP_S
    for folder, domain in pick_worlds.WORLDS:
        for camera in pick_worlds.VIDEO_CAMERAS:
            with (videos / f"{camera}_{folder}.csv").open(newline="") as handle:
                frames = list(csv.DictReader(handle))
            entity = f"/devices/{camera}/video/{domain}"
            assert rows[entity] == len(frames) + 1  # one static AssetVideo + one VideoFrameReference per frame
            times = _times(out, entity)
            assert times[0] == pytest.approx(0.0)
            first_of_case1 = next(float(f["t"]) for f in frames if f["case"] == "1")
            assert case1_start + first_of_case1 == pytest.approx(min(t for t in times if t >= case1_start))
            events = _texts(out, f"/events/{domain}")
            assert (f"video {camera} {domain}: {len(frames)} frames over 2 case(s), every frame at one of the world's own sample "
                    "times") in events
            assert not any("paired the first" in text or "not at one of" in text for text in events)
