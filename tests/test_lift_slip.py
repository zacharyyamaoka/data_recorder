"""End-to-end checks of the offline rule on a recorded lift, with no device dependencies."""
import json

import numpy as np
import pytest

from data_recorder.cli import main


def write_run(folder, *, drop=2.1, torque=-0.8, at_ms=160, held=False, last_ms=200):
    attempt = {
        "cycle": 6,
        "close": {"torque_cap_nm": 1.0},
        "session": {"measured_held_at_lift_top": held},
        "legs": [{"name": "grasp->lift (slow)", "t0": 10.0, "t1": 10.4}],
    }
    (folder / "attempts.jsonl").write_text(json.dumps({"event": "tracking"}) + "\n" + json.dumps(attempt))
    elapsed = np.arange(-20, last_ms + 1, 20)
    gaps = np.where(elapsed < at_ms, 20.0, 20.0 - drop)
    gaps[0] = 40.0  # pre-lift motion must never become the gap baseline
    samples = np.column_stack((gaps, 10 + elapsed / 1000, np.full_like(gaps, torque)))
    np.savez(folder / "claw_timeline.npz", trace=samples, columns=["gap_mm", "t_s", "torque_nm"])


@pytest.mark.parametrize(("drop", "torque", "at_ms", "flagged"), [
    (2.1, -0.8, 160, True),
    (2, -1, 160, False),
    (2.1, -0.79, 160, False),
    (2.1, 1, 160, False),
    (2.1, -1, 180, False),
])
def test_signal_uses_measured_closure_and_signed_torque(tmp_path, capsys, drop, torque, at_ms, flagged):
    write_run(tmp_path, drop=drop, torque=torque, at_ms=at_ms, held=True)
    assert main(["lift-slip", str(tmp_path)]) == 0
    report = json.loads(capsys.readouterr().out)
    lift, = report["lifts"]
    assert lift["held"] is True
    assert lift["flagged"] is flagged
    assert lift["first_ms"] == (160 if flagged else None)


@pytest.mark.parametrize("missing", ["absent", "short", "nan", "missing_column"])
def test_missing_telemetry_never_counts_as_a_clean_lift(tmp_path, capsys, missing):
    write_run(tmp_path, last_ms=140 if missing == "short" else 200)
    path = tmp_path / "claw_timeline.npz"
    if missing == "absent":
        path.unlink()
    elif missing in ("nan", "missing_column"):
        with np.load(path) as data:
            trace, columns = data["trace"], data["columns"]
        if missing == "nan":
            trace[2, 0] = np.nan
        else:
            columns[2] = "unused"
        np.savez(path, trace=trace, columns=columns)
    assert main(["lift-slip", str(tmp_path)]) == 1
    report = json.loads(capsys.readouterr().out)
    assert report["scored"] == 0
    assert report["lifts"][0]["flagged"] is None
    assert report["lifts"][0]["reason"]


def write_release(folder, *, held=True, at_open=False, top_gap=-0.02, tail_gap=-0.70, target=0.1):
    write_run(folder, held=held)
    attempt = json.loads((folder / "attempts.jsonl").read_text().splitlines()[-1])
    attempt.update(
        plant_t_end_s=10.49,
        first_grasp={"held_after_hold": {"gap_mm": top_gap}},
        open={"held_to_bin": at_open, "target_board_rev": target},
    )
    (folder / "attempts.jsonl").write_text(json.dumps(attempt))
    elapsed = np.arange(0, 521, 20)
    gaps = np.select([elapsed < 400, elapsed < 460, elapsed < 480], [50, tail_gap, 7], 30)
    command = np.where(elapsed >= 460, np.pi * 0.2, -0.1)
    trace = np.column_stack((10 + elapsed / 1000, gaps, -np.ones(len(gaps)), command, elapsed == 440))
    np.savez(folder / "claw_timeline.npz", trace=trace,
             columns=["t_s", "gap_mm", "torque_nm", "cmd_position_board_rad", "reply_late"])


@pytest.mark.parametrize(("held", "at_open", "gap", "tail", "contradiction"), [
    (True, False, -0.02, -0.70, True),
    (True, False, 6.52, 6.51, False),
    (False, True, 10.29, 10.29, False),
    (True, True, 31.57, 31.56, False),
])
def test_alignment_keeps_both_verdicts_and_excludes_opening_and_late_replies(
    tmp_path, capsys, held, at_open, gap, tail, contradiction,
):
    write_release(tmp_path, held=held, at_open=at_open, top_gap=gap, tail_gap=tail)
    assert main(["lift-slip", str(tmp_path)]) == 0
    lift, = json.loads(capsys.readouterr().out)["lifts"]
    assert lift["held"] is held and lift["flagged"] is False
    check = lift["release_check"]
    assert check["held_to_bin"] is at_open
    assert check["disagreement"] is (at_open != held)
    assert check["held_at_nonpositive_gap"] is contradiction
    assert check["hold_gap_mm"] == gap
    assert check["gap_before_open_mm"] == tail
    assert check["sample_ms_after_lift"] == 20
    assert check["open_command_ms_after_lift"] == 60


@pytest.mark.parametrize("issue", ["no_marker", "after_cycle", "no_fresh_sample", "missing_hold_gap"])
def test_release_alignment_leaves_missing_evidence_unknown(tmp_path, capsys, issue):
    write_release(tmp_path, target=0.2 if issue == "no_marker" else 0.1)
    path = tmp_path / "attempts.jsonl"
    attempt = json.loads(path.read_text())
    if issue == "after_cycle":
        attempt["plant_t_end_s"] = 10.45
    if issue == "missing_hold_gap":
        del attempt["first_grasp"]["held_after_hold"]["gap_mm"]
    if issue == "no_fresh_sample":
        tape = tmp_path / "claw_timeline.npz"
        with np.load(tape) as data:
            trace, columns = data["trace"], data["columns"]
        trace[20:23, 4] = 1
        np.savez(tape, trace=trace, columns=columns)
    path.write_text(json.dumps(attempt))
    assert main(["lift-slip", str(tmp_path)]) == 0
    check = json.loads(capsys.readouterr().out)["lifts"][0]["release_check"]
    if issue == "missing_hold_gap":
        assert check["held_at_nonpositive_gap"] is None
    else:
        assert check["gap_before_open_mm"] is None


@pytest.mark.parametrize(("gaps", "held", "corroborated", "crossing"), [
    ([18.49, -3.78, -0.74], True, False, 20),  # 102725 c19 lost after lift end
    ([-0.71, 1.55, -0.70], True, False, 0),  # 070113 c3 rebounded briefly
    ([5.91, 5.91, 5.91], True, True, None),  # thin hold despite the bin judge
    ([-0.71, 1.55, 1.55], True, None, 0),  # a rebound cannot prove retention
    ([10.29, 10.29, 10.29], False, None, None),  # never promote a native loss
    ([6.0, np.nan, 6.0], True, None, None),
])
def test_retention_uses_fresh_lift_samples_without_relabeling(
    tmp_path, capsys, gaps, held, corroborated, crossing,
):
    write_release(tmp_path, held=held, top_gap=gaps[0])
    tape = tmp_path / "claw_timeline.npz"
    with np.load(tape) as data:
        trace, columns = data["trace"], data["columns"]
    trace[20:23, 1] = gaps
    trace[20:23, 4] = 0
    trace[19, 1] = -1  # stale reply must not invalidate a thin grip
    trace[19, 4] = 1
    trace[23, 1] = -1  # first open command is outside the measurement
    np.savez(tape, trace=trace, columns=columns)
    assert main(["lift-slip", str(tmp_path)]) == 0
    lift, = json.loads(capsys.readouterr().out)["lifts"]
    assert lift["held"] is held and lift["flagged"] is False
    check = lift["release_check"]
    assert check["retention_corroborated"] is corroborated
    assert check["first_nonpositive_ms_from_top"] == crossing


@pytest.mark.parametrize("issue", ["absent", "late_rise", "late_top", "wrong_target", "invalid_clock"])
def test_retention_requires_fresh_replies_across_lift_end(tmp_path, capsys, issue):
    write_release(tmp_path, target=0.2 if issue == "wrong_target" else 0.1)
    tape = tmp_path / "claw_timeline.npz"
    with np.load(tape) as data:
        trace, columns = data["trace"], data["columns"]
    if issue == "late_rise":
        trace[:20, 4] = 1
    elif issue == "late_top":
        trace[20:23, 4] = 1
    elif issue == "invalid_clock":
        trace[8, 0] = trace[7, 0]
    elif issue == "absent":
        columns[4] = "unknown"
    np.savez(tape, trace=trace, columns=columns)
    assert main(["lift-slip", str(tmp_path)]) == 0
    check = json.loads(capsys.readouterr().out)["lifts"][0]["release_check"]
    assert check["retention_corroborated"] is None
    assert check["first_nonpositive_ms_from_top"] is None


def rejected_close():
    return {
        "cycle": 24, "stage_failed": "close", "plant_t_start_s": 9.8, "plant_t_end_s": 10.4,
        "close": {"grasped": False, "stall_gap_mm": 34.2, "torque_nm": -1.0,
                  "judge_reference_gap_mm": 33.6, "command_board_rev": -0.04},
        "open": {"held_to_bin": True, "width_before_m": .0326, "torque_before_nm": -.99,
                 "target_board_rev": .1},
        "legs": [{"name": "grasp->retreat (slow)", "t0": 10.0, "t1": 10.3}],
    }


@pytest.mark.parametrize("offset_ms", [-8, 7])
def test_release_after_rejected_close_is_separate_from_actual_lifts(tmp_path, capsys, offset_ms):
    write_run(tmp_path, held=True)
    path = tmp_path / "attempts.jsonl"
    path.write_text(path.read_text() + "\n" + json.dumps(rejected_close()))
    # The same opening target also appeared before the squeeze. The open reply is already moving.
    trace = [[9.81, 40, 0, .1, 0], [9.91, 34.21, -.99, -.04, 0], [9.94, 0, -.4, -.04, 1],
             [10 + offset_ms / 1000, 37, 0, .1, 0], [10.1, 39, 0, .1, 0], [10.2, 40, 0, .1, 0],
             [10.3, 41, 0, .1, 0], [10.4, 42, 0, .1, 0]]
    data = np.array(trace)
    data[:, 3] *= 2 * np.pi
    np.savez(tmp_path / "claw_timeline.npz", trace=data,
             columns=["t_s", "gap_mm", "torque_nm", "cmd_position_board_rad", "reply_late"])
    assert main(["lift-slip", str(tmp_path)]) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["scored"] == 1 and [r["cycle"] for r in report["lifts"]] == [6]
    check, = report["rejected_close_disagreements"]
    assert check["cycle"] == 24 and check["grasped"] is False and check["held_to_bin"] is True
    assert check["open_command_ms_from_retreat"] == offset_ms
    assert check["sample_age_ms_at_open"] == 90 + offset_ms
    assert check["gap_before_open_mm"] == 34.21 and check["torque_before_open_nm"] == -.99
    assert check["stall_gap_mm"] == 34.2 and check["judge_reference_gap_mm"] == 33.6


def test_no_lift_or_trace_cannot_count_as_scored(tmp_path, capsys):
    (tmp_path / "attempts.jsonl").write_text(json.dumps(rejected_close()))
    assert main(["lift-slip", str(tmp_path)]) == 1
    report = json.loads(capsys.readouterr().out)
    assert report["scored"] == 0 and report["lifts"] == []
    check, = report["rejected_close_disagreements"]
    assert check["open_command_ms_from_retreat"] is check["gap_before_open_mm"] is None


@pytest.mark.parametrize("issue", ["missing_close", "no_retreat", "no_release", "positive_close", "has_lift", "top_read"])
def test_only_contradictory_close_retreats_are_categorized(tmp_path, capsys, issue):
    row = rejected_close()
    if issue == "missing_close":
        del row["close"]["grasped"]
    elif issue == "no_retreat":
        row["legs"] = []
    elif issue == "no_release":
        row["open"]["held_to_bin"] = False
    elif issue == "positive_close":
        row["close"]["grasped"] = True
    elif issue == "has_lift":
        row["legs"].append({"name": "grasp->lift (slow)"})
    elif issue == "top_read":
        row["session"] = {"measured_held_at_lift_top": False}
    (tmp_path / "attempts.jsonl").write_text(json.dumps(row))
    assert main(["lift-slip", str(tmp_path)]) == 1
    assert json.loads(capsys.readouterr().out)["rejected_close_disagreements"] == []


@pytest.mark.parametrize("commands, late, aligned", [
    ([.1, .1, .1, .1], 0, False),  # preset without squeeze
    ([-.04, .1, -.04, .1], 0, False),  # ambiguous double transition
    ([-.04, -.04, .1, .1], 1, True),  # the open command is known, the gap is not
])
def test_retreat_evidence_requires_unique_command_and_fresh_reply(tmp_path, capsys, commands, late, aligned):
    (tmp_path / "attempts.jsonl").write_text(json.dumps(rejected_close()))
    data = np.column_stack(([9.9, 9.95, 10., 10.05], [31., 31., 32., 38.], -np.ones(4),
                            np.array(commands) * 2 * np.pi, [late, late, 0, 0]))
    np.savez(tmp_path / "claw_timeline.npz", trace=data,
             columns=["t_s", "gap_mm", "torque_nm", "cmd_position_board_rad", "reply_late"])
    assert main(["lift-slip", str(tmp_path)]) == 1
    check, = json.loads(capsys.readouterr().out)["rejected_close_disagreements"]
    assert (check["open_command_ms_from_retreat"] == 0) is aligned
    assert check["gap_before_open_mm"] is check["sample_age_ms_at_open"] is None


@pytest.mark.parametrize("issue", [None, "duplicate", "after_open", "missing", "other_command", "stale", "unloaded"])
def test_rejected_close_records_only_fresh_pre_verdict_squeeze(tmp_path, capsys, issue):
    row = rejected_close()
    row["close"]["torque_cap_nm"] = 1.
    event = {"event": "close", "plant_t_s": 10.01 if issue == "after_open" else 9.98}
    events = [] if issue == "missing" else [event] * (2 if issue == "duplicate" else 1)
    row["first_grasp"] = {"events": events}
    (tmp_path / "attempts.jsonl").write_text(json.dumps(row))
    # The final pre-open read is after the verdict. A late reply inside the
    # squeeze and a reply exactly at the verdict cannot supply earlier evidence.
    data = np.array([
        [9.90, 32.25, -.91, -.04, 0], [9.92, 32.10, -.99, -.04, 0],
        [9.94, 0., 0., -.04, 1], [9.95, 32., -1., -.04, 0],
        [9.98, 28., -.99, -.04, 0], [9.99, 27., -.99, -.04, 0], [10., 30., 0., .1, 0],
    ])
    if issue == "other_command":
        data[2, 3] = -.03
    elif issue == "stale":
        data[3, 4] = 1
    elif issue == "unloaded":
        data[1, 2] = -.1
    data[:, 3] *= 2 * np.pi
    np.savez(tmp_path / "claw_timeline.npz", trace=np.column_stack((data, np.full(7, 10), np.zeros(7))),
             columns=["t_s", "gap_mm", "torque_nm", "cmd_position_board_rad", "reply_late", "mode", "fault"])
    assert main(["lift-slip", str(tmp_path)]) == 1
    report = json.loads(capsys.readouterr().out)
    assert report["lifts"] == [] and report["scored"] == 0
    check, = report["rejected_close_disagreements"]
    assert check["gap_before_open_mm"] == 27. and not check["grasped"] and check["held_to_bin"]
    evidence = check["before_close_verdict"]
    if issue:
        assert evidence is None
    else:
        assert evidence == {"span_ms": 50., "last_age_ms": 30., "start_gap_mm": 32.25,
                            "end_gap_mm": 32., "min_closing_torque_nm": .91}
