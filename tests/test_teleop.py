"""teleop.Arbiter's rules (stop wins, enable first, last writer wins, deadman expiry, joint-range clamp) and the joint-state feed
that turns a live /servo/state stream into the bam_live_viewer's documents. Pure: no server, no sim."""

from __future__ import annotations

import json
import math

import pytest

from data_recorder import teleop
from data_recorder.joint_state_feed import BAM_FB_V2_CAN, JointStateFeed, write_atomic

JOINTS = ("revolute_3", "revolute_6", "revolute_5")
HERE = {"revolute_3": 0.1, "revolute_6": -0.2, "revolute_5": 0.3}


def _arbiter(**kwargs) -> teleop.Arbiter:
    arbiter = teleop.Arbiter(JOINTS, limits={"revolute_5": (0.0, 1.3455)}, max_effort={"revolute_3": 24.25}, **kwargs)
    arbiter.setpoint = dict(HERE)
    return arbiter


def test_motion_is_refused_until_enabled_and_every_refusal_says_why():
    arbiter = _arbiter()
    decision = arbiter.handle({"source": "a", "kind": "jog", "joint": "revolute_3", "velocity": 0.5}, 0.0, HERE)
    assert not decision.accepted and decision.code == "teleop.jog" and "not enabled" in decision.reason
    decision = arbiter.handle({"source": "a", "kind": "joint_target", "positions": {"revolute_3": 1.0}}, 0.0, HERE)
    assert not decision.accepted and "not enabled" in decision.reason
    arbiter.tick(0.0)
    arbiter.tick(1.0)
    assert arbiter.setpoint == HERE  # nothing moved


def test_stop_always_wins_from_any_source_and_holds_where_the_robot_is():
    arbiter = _arbiter()
    assert arbiter.handle({"source": "viser", "kind": "enable"}, 0.0, HERE).accepted
    arbiter.handle({"source": "viser", "kind": "jog", "joint": "revolute_3", "velocity": 1.0}, 0.0, HERE)
    moved = {**HERE, "revolute_3": 0.4}
    decision = arbiter.handle({"source": "foxglove", "kind": "stop"}, 0.1, moved)
    assert decision.accepted and not arbiter.enabled and not arbiter.jogs
    assert arbiter.setpoint["revolute_3"] == 0.4  # holds where it IS, not where a setpoint was heading
    assert {command["mode"] for command in decision.joint_commands} == {"hold"}  # a hold, never driver-off
    assert arbiter.handle({"source": "anyone", "kind": "stop"}, 0.2, moved).accepted  # stop while stopped: still accepted
    assert not arbiter.handle({"source": "viser", "kind": "jog", "joint": "revolute_3", "velocity": 1.0}, 0.3, moved).accepted


def test_jog_integrates_and_the_deadman_stops_it_without_anyone_sending_stop():
    arbiter = _arbiter()
    arbiter.handle({"source": "viser", "kind": "enable"}, 0.0, HERE)
    arbiter.tick(0.0)
    decision = arbiter.handle({"source": "viser", "kind": "jog", "joint": "revolute_3", "velocity": 0.5}, 0.0, HERE)
    assert decision.joint_commands[0] == {"_type": "control/JointCommand", "joint": "revolute_3", "mode": "velocity",
                                          "max_effort": 24.25, "velocity": 0.5}
    arbiter.tick(0.4)
    assert arbiter.setpoint["revolute_3"] == pytest.approx(0.1 + 0.5 * 0.4)
    expired = arbiter.tick(0.6)  # 0.6 s after the last refresh at 0: past DEADMAN_S
    assert [d.code for d in expired] == ["teleop.jog_expired"] and not arbiter.jogs
    frozen = arbiter.setpoint["revolute_3"]
    arbiter.tick(2.0)
    assert arbiter.setpoint["revolute_3"] == frozen
    # a refreshed jog keeps going
    arbiter.handle({"source": "viser", "kind": "jog", "joint": "revolute_3", "velocity": 0.5}, 2.0, HERE)
    for now in (2.2, 2.4, 2.6, 2.8):
        arbiter.handle({"source": "viser", "kind": "jog", "joint": "revolute_3", "velocity": 0.5}, now, HERE)
        assert arbiter.tick(now) == []
    assert arbiter.setpoint["revolute_3"] == pytest.approx(frozen + 0.5 * 0.8)


def test_last_writer_wins_between_targets_and_jogs():
    arbiter = _arbiter()
    arbiter.handle({"source": "viser", "kind": "enable"}, 0.0, HERE)
    arbiter.tick(0.0)
    arbiter.handle({"source": "viser", "kind": "jog", "joint": "revolute_6", "velocity": 0.2}, 0.0, HERE)
    decision = arbiter.handle({"source": "foxglove", "kind": "joint_target", "positions": {"revolute_3": 0.5}, "speed": 1.0}, 0.0,
                              HERE)
    assert decision.accepted and not arbiter.jogs and arbiter.last_source == "foxglove"
    assert decision.joint_commands[0]["mode"] == "position" and decision.joint_commands[0]["position"] == 0.5
    arbiter.tick(0.2)
    assert arbiter.setpoint["revolute_3"] == pytest.approx(0.3)  # ramps at its speed
    arbiter.tick(1.0)
    assert arbiter.setpoint["revolute_3"] == pytest.approx(0.5)  # and arrives
    arbiter.handle({"source": "viser", "kind": "joint_target", "positions": {"revolute_3": -0.5}}, 1.0, HERE)
    arbiter.handle({"source": "phone", "kind": "jog", "joint": "revolute_3", "velocity": -0.1}, 1.0, HERE)
    assert not arbiter.goal and arbiter.last_source == "phone"  # the jog cancelled the newer-than-it goal


def test_targets_are_clamped_to_the_robots_own_range_and_bad_envelopes_refused_by_name():
    arbiter = _arbiter()
    arbiter.handle({"source": "s", "kind": "enable"}, 0.0, HERE)
    decision = arbiter.handle({"source": "s", "kind": "joint_target", "positions": {"revolute_5": 3.0}}, 0.0, HERE)
    assert decision.accepted and arbiter.goal["revolute_5"] == 1.3455 and "clamped" in decision.reason
    for bad, why in (({"kind": "stop"}, "source"), ({"source": "s", "kind": "fly"}, "kind"),
                     ({"source": "s", "kind": "jog", "joint": "elbow", "velocity": 1}, "known joint"),
                     ({"source": "s", "kind": "jog", "joint": "revolute_3", "velocity": math.inf}, "finite"),
                     (b"not json", "not JSON")):
        decision = arbiter.handle(bad, 0.0, HERE)
        assert not decision.accepted and why in decision.reason, (bad, decision)


def test_record_and_event_show_who_commanded_what_in_degrees():
    arbiter = _arbiter()
    arbiter.handle({"source": "s", "kind": "enable"}, 0.0, HERE)
    document = {"source": "foxglove-panel", "kind": "joint_target", "positions": {"revolute_3": math.radians(10)}}
    decision = arbiter.handle(document, 0.0, HERE)
    record = teleop.record(decision, document=document, client_id=3, enabled=arbiter.enabled)
    assert record["source"] == "foxglove-panel" and record["client_id"] == 3 and record["accepted"] and record["kind"] == "joint_target"
    fields = teleop.event_fields(decision, 3)
    assert fields["target_deg"] == "revolute_3=+10.0" and fields["source"] == "foxglove-panel"
    json.dumps(record)
    json.dumps(arbiter.state())


# ---------------------------------------------------------------- the joint-state feed (the Viser adapter's mapping)

REAL_SERVO_STATE = {  # what the real arm's ws://127.0.0.1:8765 /servo/state carried, 2026-12-07 23:35Z (trimmed)
    "name": ["revolute_3", "revolute_6", "revolute_7", "revolute_11", "revolute_14", "revolute_17", "revolute_5"],
    "header": {"stamp": 1796686557.05},
    "position": [-0.0406, 0.0126, -5.8499, -1.1578, 1.5758, -0.0050, 0.0101],
    "velocity": [-0.0049, 0.0121, -0.0013, 0.0009, None, 0.0, 0.0],
}
REAL_CAN_11 = {"position_deg": -19.34, "velocity_deg_s": -0.15, "voltage": 36.5, "temp_c": 26.0, "fault": 0.0, "limit": 104.0,
               "mode": 10.0}


def test_feed_maps_servo_state_to_the_viewer_documents_by_can_id():
    feed = JointStateFeed(BAM_FB_V2_CAN)
    assert not feed.offer("/devices/can_11", REAL_CAN_11, 0.0)
    assert feed.offer("/servo/state", REAL_SERVO_STATE, 1796686557.2)
    document = feed.joint_state()
    assert document["schema"] == "bam-joint-state/1" and "not board angles" in document["source"]
    assert document["stamp_utc"].startswith("2026-12-07T") and document["stamp_utc"].endswith("Z")
    board = document["boards"]["11"]
    assert board["board_rad"] == -0.0406  # the JOINT angle (homing applied upstream)
    assert board["qd"] == -0.0049 and board["voltage"] == 36.5 and board["temp_c"] == 26.0 and board["mode"] == 10
    assert board["fault"] == 0  # the real fault; the limiter flag 104 has no field here
    assert "limit" not in board and board["stamp_utc"] == document["stamp_utc"]
    assert document["boards"]["15"]["qd"] is None  # unmeasured stays None
    assert document["boards"]["17"]["voltage"] is None  # no /devices/can_17 seen yet: not invented
    homed = feed.homed()
    assert set(homed["joints"]) == set(REAL_SERVO_STATE["name"])
    entry = homed["joints"]["revolute_7"]
    assert entry == {**entry, "homed": True, "can_id": 13, "sign": 1, "zero_board_rad": 0.0, "joint_at_zero_rad": 0.0}


def test_feed_never_invents_joints_and_reports_names_it_cannot_map(tmp_path):
    feed = JointStateFeed({"revolute_3": 11})
    feed.offer("/servo/state", {"name": ["revolute_3", "mystery"], "position": [0.5, 1.0], "header": {"stamp": 1.8e9}}, 1.8e9)
    assert list(feed.joint_state()["boards"]) == ["11"] and feed.unmapped == {"mystery"}
    assert list(feed.homed()["joints"]) == ["revolute_3"]
    assert not feed.offer("/servo/state", {"name": ["revolute_3"], "position": [None]}, 1.8e9)  # a null position is skipped
    target = tmp_path / "state" / "joints.json"
    write_atomic(target, feed.joint_state())
    assert json.loads(target.read_text())["boards"]["11"]["board_rad"] == 0.5
    assert [p.name for p in target.parent.iterdir()] == ["joints.json"]  # no temp file left behind


def test_feed_documents_pass_the_viewers_own_validators_when_available():
    """The viewer's schemas module is the oracle (bam_live_viewer, not importable here unless its path is on sys.path)."""
    import importlib.util
    import sys
    from pathlib import Path

    schemas_path = Path("/home/bam/bam_ws/src/dev/bam_live_viewer/bam_live_viewer/schemas.py")
    if not schemas_path.exists():
        pytest.skip("bam_live_viewer not checked out")
    spec = importlib.util.spec_from_file_location("bam_live_viewer_schemas", schemas_path)
    schemas = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = schemas
    spec.loader.exec_module(schemas)
    feed = JointStateFeed(BAM_FB_V2_CAN)
    feed.offer("/devices/can_11", REAL_CAN_11, 0.0)
    feed.offer("/servo/state", REAL_SERVO_STATE, 1796686557.2)
    schemas.validate_joint_state(feed.joint_state())
    schemas.validate_homed(feed.homed(), list(BAM_FB_V2_CAN))


# ---------------------------------------------------------------- several joints in one command, and the follow step limit

ARM = ("revolute_3", "revolute_6", "revolute_7", "revolute_11", "revolute_14", "revolute_17")
ARM_HERE = dict.fromkeys(ARM, 0.0)


def _arm_arbiter(**kwargs) -> teleop.Arbiter:
    arbiter = teleop.Arbiter(ARM, max_follow_step=math.radians(10.0), **kwargs)
    arbiter.setpoint = dict(ARM_HERE)
    arbiter.handle({"source": "viser", "kind": "enable"}, 0.0, ARM_HERE)
    arbiter.tick(0.0)
    return arbiter


def test_one_joint_target_carries_every_joint_of_a_solved_claw_pose_and_the_old_single_joint_form_still_works():
    arbiter = _arm_arbiter()
    solved = {joint: math.radians(5.0 + index) for index, joint in enumerate(ARM)}
    document = {"source": "viser", "kind": "joint_target", "positions": solved, "speed": 1.0, "follow": True,
                "claw_pose": {"position": [-0.35, -0.07, -0.53], "wxyz": [0.0, 1.0, 0.0, 0.0]}}
    decision = arbiter.handle(document, 0.0, ARM_HERE)
    assert decision.accepted and arbiter.goal == solved and len(decision.joint_commands) == 6
    assert {command["joint"] for command in decision.joint_commands} == set(ARM)
    arbiter.tick(1.0)
    assert arbiter.setpoint == pytest.approx(solved)  # every joint arrived from the one command
    fields = teleop.event_fields(decision, 7)
    assert fields["follow"] is True and fields["claw_target_mm"] == "-350.0, -70.0, -530.0"
    record = teleop.record(decision, document=document, client_id=7, enabled=True)
    assert record["command"]["claw_pose"]["position"] == [-0.35, -0.07, -0.53]  # the asked pose is in the record, as sent
    # the old one-joint form, no follow, no claw_pose: unchanged
    old = arbiter.handle({"source": "fox-1", "kind": "joint_target", "positions": {"revolute_3": 0.2}, "speed": 0.5}, 1.0, ARM_HERE)
    assert old.accepted and arbiter.goal == {"revolute_3": 0.2} and old.command.follow is False and old.command.claw_pose is None
    assert "follow" not in teleop.event_fields(old, 1)


def test_a_follow_step_over_the_limit_is_refused_logged_and_moves_nothing():
    arbiter = _arm_arbiter()
    small = {**ARM_HERE, "revolute_6": math.radians(9.0), "revolute_17": math.radians(-9.5)}
    assert arbiter.handle({"source": "viser", "kind": "joint_target", "positions": small, "follow": True}, 0.0, ARM_HERE).accepted
    arbiter.tick(1.0)
    before = dict(arbiter.setpoint)
    flip = {**small, "revolute_17": math.radians(-9.5 + 170.0)}  # a wrist branch flip: 170 deg in one command
    decision = arbiter.handle({"source": "viser", "kind": "joint_target", "positions": flip, "follow": True}, 1.0, ARM_HERE)
    assert not decision.accepted and decision.code == "teleop.joint_target"
    assert "step too large" in decision.reason and "revolute_17" in decision.reason and "170.0 deg" in decision.reason
    assert arbiter.goal == small  # the old goal stands
    arbiter.tick(2.0)
    assert arbiter.setpoint == before  # nothing moved
    fields = teleop.event_fields(decision, 2)
    assert fields["accepted"] is False and fields["source"] == "viser" and fields["follow"] is True
    # measured against the setpoint, not the refused target: the same far target stays refused however often it is sent
    assert not arbiter.handle({"source": "viser", "kind": "joint_target", "positions": flip, "follow": True}, 2.1, ARM_HERE).accepted
    # a one-shot target (no follow) to the same place is NOT step-limited: it ramps at its speed, as before
    assert arbiter.handle({"source": "viser", "kind": "joint_target", "positions": flip}, 2.2, ARM_HERE).accepted
    # just under the limit passes
    arbiter.goal.clear()
    arbiter.setpoint = dict(ARM_HERE)
    edge = {**ARM_HERE, "revolute_3": math.radians(9.99)}
    assert arbiter.handle({"source": "viser", "kind": "joint_target", "positions": edge, "follow": True}, 3.0, ARM_HERE).accepted


def test_follow_and_claw_pose_fields_are_checked_by_name():
    arbiter = _arm_arbiter()
    for bad, why in (({"follow": "yes"}, "follow must be true or false"), ({"claw_pose": [1, 2, 3]}, "claw_pose must be an object"),
                     ({"claw_pose": {"position": [1, 2]}}, "claw_pose.position must be 3 numbers"),
                     ({"claw_pose": {"position": [0, 0, math.nan]}}, "finite"),
                     ({"claw_pose": {"position": [0, 0, 0], "wxyz": [1, 0, 0]}}, "claw_pose.wxyz must be 4 numbers")):
        document = {"source": "viser", "kind": "joint_target", "positions": {"revolute_3": 0.1}, **bad}
        decision = arbiter.handle(document, 0.0, ARM_HERE)
        assert not decision.accepted and why in decision.reason, (bad, decision.reason)
