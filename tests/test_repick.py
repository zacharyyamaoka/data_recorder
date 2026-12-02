"""adapters.repick on a small synthetic repick run folder (the real loop's file layout, made up numbers), plus the Recorder's
pick-loop calls (lane, depth, points, frustum, grasp, note, arm) and StreamSink."""

from __future__ import annotations

import io
import json
import math
from pathlib import Path

import numpy as np
import pytest

from rrd_oracle import rrd_columns, rrd_rows, rrd_verify

WRIST_COLUMNS = ("t_s", "W1_board_rad", "W2_board_rad", "W3_board_rad", "tilt_rad", "W1_cmd_board_rad", "W2_cmd_board_rad",
                 "W3_cmd_board_rad", "W1_torque_nm", "W2_torque_nm", "W3_torque_nm", "W1_temperature_c", "W2_temperature_c",
                 "W3_temperature_c")
CLAW_COLUMNS = ("t_s", "position_board_rad", "velocity_rad_s", "torque_nm", "temperature_c", "cmd_position_board_rad",
                "gap_mm", "cmd_gap_mm")
BOARD_COLUMNS = ("t_s", "J2_torque_nm", "C1_torque_nm", "J2_temperature_c", "C1_temperature_c")


def make_run(root: Path) -> Path:
    """Two cycles over 20 s at 20 ms ticks: a success and a miss, the files the real loop writes."""
    run = root / "pick_loop_full_arm_repick_real_000000"
    (run / "plans").mkdir(parents=True)
    (run / "looks").mkdir()
    (run / "hover").mkdir()
    t = np.round(np.arange(0.0, 20.0, 0.02), 4)
    homed = root / "homed.json"
    homed.write_text(json.dumps({"stamp_utc": "2026-12-01T00:00:00Z", "joints": {
        "revolute_5": {"sign": 1, "zero_board_rad": -0.2, "joint_at_zero_rad": 0.0}}}))
    pose = root / "camera_pose.json"
    pose.write_text(json.dumps({"T_base_camera": np.diag([1.0, -1.0, -1.0, 1.0]).tolist(),
                                "intrinsics": {"fx": 50.0, "fy": 50.0, "ppx": 31.5, "ppy": 23.5, "width": 64, "height": 48}}))
    loop = {"homed": {"path": str(homed), "stamp_utc": "2026-12-01T00:00:00Z"},
            "maps": {"wrist": [{"sign": 1, "zero_board_rad": 0.1 * k, "joint_at_zero_rad": 0.0} for k in range(3)]}}
    (run / "pick_loop.json").write_text(json.dumps(loop))
    cycles, rows = [], []
    for number, (start, end, outcome) in enumerate(((1.0, 10.0, "success"), (10.0, 19.5, "missed")), start=1):
        legs = [{"name": "park->hover", "t0": start + 4.0, "t1": start + 5.0}, {"name": "hover settle.hold", "t0": start + 5.0, "t1": start + 5.1},
                {"name": "hover->grasp (slow)", "t0": start + 5.2, "t1": start + 6.0}, {"name": "grasp stop.hold", "t0": start + 6.0, "t1": start + 6.4},
                {"name": "grasp->lift (slow)", "t0": start + 6.5, "t1": start + 7.2}, {"name": "lift->park", "t0": start + 7.5, "t1": start + 8.5}]
        rows.append({"event": "j1_tracking", "stage": "look", "plant_t_s": start})
        rows.append({"cycle": number, "outcome": outcome, "plant_t_start_s": start, "plant_t_end_s": end, "wall_start": 1_800_000_000.0 + start,
                     "legs": legs, "stage_failed": None if outcome == "success" else "lift", "bucket": None if outcome == "success" else "grasp",
                     "bucket_detail": None if outcome == "success" else "dropped during the 0.26 s hold"})
        cycles.append({"cycle": number, "outcome": outcome, "why": None, "item": {"label": "clear_vial", "width_mm": 28.0},
                       "seconds": {"look_settle_s": 1.0, "plan_s": 3.0, "motion_s": 4.5, "total_s": 9.0}})
        tp = np.round(np.arange(0.0, 4.5, 0.02), 4)
        np.savez(run / "plans" / f"c{number:03d}.npz", t=tp, j1=np.full_like(tp, -0.1), w=np.zeros((len(tp), 3)) + 0.2,
                 theta_claw=np.full_like(tp, 0.7), tree=np.tile([2.0, -0.8, -1.7, -2.3], (len(tp), 1)))
        (run / "plans" / f"c{number:03d}.json").write_text(json.dumps({
            "legs": [{"name": "to_above", "t0_s": 0.0}, {"name": "descend", "t0_s": 1.0}, {"name": "lift", "t0_s": 2.5},
                     {"name": "to_park", "t0_s": 3.5}],
            "grasp": {"tcp_base_m": [0.0, 0.1, -0.6], "approach_base": [0.0, 0.0, -1.0], "opening_dir_base": [1.0, 0.0, 0.0]},
            "camera_pose": {"path": str(pose)}}))
        from PIL import Image

        buffer = io.BytesIO()
        Image.fromarray(np.full((48, 64, 3), 120, dtype=np.uint8)).save(buffer, format="JPEG")
        (run / "looks" / f"look_{number:04d}.jpg").write_bytes(buffer.getvalue())
        np.savez(run / "hover" / f"hover_c{number:03d}.npz", colour=np.full((48, 64, 3), 90, dtype=np.uint8),
                 depth_m=np.full((48, 64), 0.6, dtype=np.float32))
    (run / "attempts.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    (run / "session.json").write_text(json.dumps({"cycles": cycles, "stopped_by": None}))
    (run / "summary.json").write_text(json.dumps({"cycles": {"ppm_measured": 0.3}}))
    tapes, commands = {}, {}
    for row in (r for r in rows if "legs" in r):
        for leg in row["legs"]:
            tick = t[(t >= leg["t0"]) & (t <= leg["t1"])]
            key = f"m{len(tapes):04d}_{leg['name'].replace(' ', '_').replace('>', '')}"
            tapes[key] = np.column_stack([tick, 2.0 + 0 * tick, -1.7 + 0 * tick, -0.1 + 0 * tick])
            commands[key] = tapes[key][:, :3]
    np.savez(run / "timeline.npz", **tapes)
    np.savez(run / "timeline_command.npz", **commands)
    np.savez(run / "j1.npz", t=t, joint_rad=np.full_like(t, -0.1), target_rad=np.full_like(t, -0.1))
    phase = (t - 1.0) % 9.0  # each cycle: close over 6.0-6.4 s, open over 7.2-7.6 s (a ramp, never a step)
    gap = np.interp(phase, [0.0, 6.0, 6.4, 7.2, 7.6, 9.0], [60.0, 60.0, 25.0, 25.0, 60.0, 60.0])
    wrist = np.column_stack([t, 0.3 + 0 * t, 0.4 + 0 * t, 0.5 + 0 * t, 0 * t, 0.3 + 0 * t, 0.4 + 0 * t, 0.5 + 0 * t,
                             0.1 + 0 * t, 0.1 + 0 * t, 0.1 + 0 * t, 30 + 0 * t, 31 + 0 * t, 32 + 0 * t])
    np.savez(run / "wrist_timeline.npz", trace=wrist, columns=np.array(WRIST_COLUMNS))
    claw = np.column_stack([t, 0.3 + 0 * t, 0 * t, 0.2 + 0 * t, 33 + 0 * t, 0.3 + 0 * t, gap, gap])
    np.savez(run / "claw_timeline.npz", trace=claw, columns=np.array(CLAW_COLUMNS))
    np.savez(run / "board_timeline.npz", trace=np.column_stack([t, 0 * t, 0 * t, 35 + 0 * t, 36 + 0 * t]), columns=np.array(BOARD_COLUMNS))
    return run


def test_a_repick_run_lands_on_the_schema_paths(tmp_path: Path):
    from data_recorder.adapters import repick

    run = make_run(tmp_path)
    out = repick.convert(run, tmp_path / "run.rrd", urdf=False, profile=False)
    rrd_verify(out)
    rows = rrd_rows(out)
    for joint in ("revolute_3", "revolute_6", "revolute_7", "revolute_11", "revolute_14", "revolute_17", "revolute_5"):
        assert rows[f"/positions_deg/{joint}/real"] > 0, joint
        assert rows[f"/positions_deg/{joint}/real.command"] > 0, joint
        assert rows[f"/positions_deg/{joint}/real.target"] > 0, joint  # the plan
    assert rows["/devices/can_17/gap_mm/real"] == 1000 and rows["/devices/can_17/gap_mm/real.command"] == 1000
    for lane in repick.LANES:
        assert rows[f"/lanes/{lane}/real"] >= 2, lane
    assert rows["/stage/real"] >= 1
    assert rows["/notes/cycle/real"] == 2
    assert rows["/devices/overhead_d435/image/real"] == 4  # two looks, two hovers
    assert rows["/devices/overhead_d435/depth/real"] == 2
    assert rows["/devices/overhead_d435/points/real"] == 2
    assert rows["/world/real/grasp"] == 2
    columns = rrd_columns(out)
    assert any("DepthImage" in c for c in columns["/devices/overhead_d435/depth/real"])
    assert any("StateChange" in c for c in columns["/lanes/arm/real"])


def test_the_runs_coordinates_and_lanes(tmp_path: Path):
    from data_recorder.adapters import repick

    run = repick.read(make_run(tmp_path))
    assert [c.outcome for c in run.cycles] == ["success", "missed"]
    assert run.wall_offset == pytest.approx(1_800_000_000.0)
    # wrist: joint = joint_at_zero + sign * (board - zero_board); claw: the homed map with the session's stamp
    assert run.measured["W2"].value[0] == pytest.approx(0.4 - 0.1)
    assert run.measured["CLAW"].value[0] == pytest.approx(0.3 + 0.2)
    # the five-bar: Craig -> revolute_6 / revolute_7 by pick_loop's offsets (FullArm's export tree)
    assert repick.craig_to_urdf("J2", np.array([math.pi / 2]))[0] == pytest.approx(0.0)
    assert repick.craig_to_urdf("C1", np.array([math.radians(137.459)]))[0] == pytest.approx(0.0, abs=1e-9)
    lanes = {(lane, state) for _, lane, state, _ in repick.lane_events(run)}
    assert {("camera", "look"), ("planner", "plan"), ("arm", "approach"), ("arm", "descend"), ("arm", "close"),
            ("arm", "lift"), ("arm", "return"), ("claw", "closing"), ("claw", "opening"), ("loop", "cycle 2 · missed")} <= lanes
    # the plan's legs land on the executed moves that start them
    place = repick.plan_clock(run.cycles[0])
    assert place(np.array([0.0, 1.0, 2.5, 3.5])) == pytest.approx([5.0, 6.2, 7.5, 8.5])


def test_a_window_writes_one_attempt_on_the_runs_clock(tmp_path: Path):
    """convert(window=...) keeps only that stretch (one attempt's recording for a failure page), on the same `t`."""
    from data_recorder.adapters import repick

    run = make_run(tmp_path)
    out = repick.convert(run, tmp_path / "c2.rrd", urdf=False, profile=False, window=(10.0, 19.5))
    rrd_verify(out)
    rows = rrd_rows(out)
    assert rows["/devices/can_17/gap_mm/real"] == 476  # 10.00-19.50 s inclusive at 20 ms, not the whole run's 1000
    assert rows["/notes/cycle/real"] == 1  # cycle 2's card only
    assert rows["/devices/overhead_d435/image/real"] == 2  # its look and its hover
    assert rows["/world/real/grasp"] == 1
    # a window that starts after the look and the plan still shows them: the cycle's context stays at its own time
    late = rrd_rows(repick.convert(run, tmp_path / "late.rrd", urdf=False, profile=False, window=(16.0, 19.5)))
    assert late["/devices/overhead_d435/image/real"] == 1  # the look at 11.0 s (the hover at 15.1 s is outside)
    assert late["/world/real/grasp"] == 1 and late["/notes/cycle/real"] == 1
    assert late["/devices/can_17/gap_mm/real"] == 176  # 16.00-19.50 s
    clipped = repick.clip(repick.read(run), 10.0, 19.5)
    assert (clipped.t0, clipped.t_end) == (10.0, 19.5) and len(clipped.cycles) == 2  # the card still says "of 2"
    assert clipped.measured["CLAW"].t.min() >= 10.0 and clipped.measured["CLAW"].t.max() <= 19.5


def test_the_profile_is_pick_loop_agents(tmp_path: Path):
    from data_recorder.adapters import repick

    if repick._pick_loop_outputs() is None:
        pytest.skip("pick_loop_agent is not checked out here")
    doc = repick.profile_doc(repick.read(make_run(tmp_path)))
    assert doc["schema"] == "sppm-time-profile/1"
    row = doc["rows"][0]
    assert row["clock"] == "plant" and len(row["iterations"]) == 2
    lanes = {s["lane"] for s in row["iterations"][0]["parallel_stages"]}
    assert {"camera", "planner", "claw", "loop"} <= lanes
    plan = [s for s in row["iterations"][0]["parallel_stages"] if s["lane"] == "planner"]
    assert plan[0]["seconds"] == pytest.approx(3.0)


def test_stream_sink_writes_at_the_callers_time(tmp_path: Path):
    import rerun as rr

    from data_recorder import Recorder, schema
    from data_recorder.sinks import StreamSink

    out = tmp_path / "caller.rrd"
    stream = rr.RecordingStream("test")
    stream.save(str(out))
    rec = Recorder(domain="real", sinks=[StreamSink(stream)], blueprint=False)
    for k in range(3):
        stream.set_time(schema.TIMELINE_T, duration=10.0 + k)
        rec.lane("arm", "lift" if k else "idle")
        rec.grasp("grasp", np.eye(4), 0.03)
        rec.note("cycle", f"cycle {k}")
        rec.depth("cam", np.ones((4, 4)))
        rec.points("cam", np.zeros((5, 3)))
        rec.frustum("cam", 10.0, 10.0, 2.0, 2.0, 4, 4, np.eye(4))
    stream.flush()
    stream.disconnect()
    rows = rrd_rows(out)
    for path in ("/world/real/grasp", "/notes/cycle/real", "/devices/cam/depth/real", "/devices/cam/points/real",
                 "/devices/cam/frustum/real"):
        assert rows[path] == 3, path
    # a lane: its 3 changes plus one static colour table per new state (idle, lift), so no state is painted red by default
    assert rows["/lanes/arm/real"] == 3 + 2
    assert any("StateConfiguration" in column for column in rrd_columns(out)["/lanes/arm/real"])


def test_a_live_loop_sends_the_same_paths_through_the_tap(tmp_path: Path):
    """What a pick loop streaming through tap.Publisher would send lands where `import repick` writes (wire data-recorder-tap/1)."""
    import json as _json

    from data_recorder import Recorder
    from data_recorder.tap import Publisher
    from data_recorder.taps import UdpTap

    out = tmp_path / "live.rrd"
    rec = Recorder.to_file(out, domain="real")
    tap = UdpTap(port=0, recorder=rec)  # handle() only: no socket needed to check the wire
    sent: list[bytes] = []
    publisher = Publisher(port=9)
    publisher._socket = type("Capture", (), {"sendto": lambda _self, payload, _address: sent.append(payload)})()
    wall = 1_800_000_000.0
    publisher.joints({"revolute_11": 0.3}, wall=wall)
    publisher.joints({"revolute_11": 0.31}, kind="command", wall=wall)
    publisher.device("can_17", gap=0.025, wall=wall)
    publisher.device("can_17", kind="command", gap=0.018, wall=wall)
    publisher.lane("arm", "descend", wall=wall)
    publisher.lane("planner", "plan", wall=wall)
    publisher.note("cycle", "**Cycle 1 · success**", wall=wall)
    publisher.grasp("grasp", np.eye(4), 0.03, wall=wall)
    assert all(_json.loads(p)["v"] == 1 for p in sent)
    for payload in sent:
        tap.handle(payload)
    rec.close()
    rows = rrd_rows(out)
    for path in ("/positions_deg/revolute_11/real", "/positions_deg/revolute_11/real.command", "/devices/can_17/gap_mm/real",
                 "/devices/can_17/gap_mm/real.command", "/notes/cycle/real", "/world/real/grasp"):
        assert rows[path] == 1, path
    assert rows["/lanes/arm/real"] == 2 and rows["/lanes/planner/real"] == 2  # the change + its colour table
