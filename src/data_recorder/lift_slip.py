"""Read-only early slip analysis of an archived repick run, on the plant clock.

The pre_lift field measures closing velocity before lift onset. It is
descriptive only and never changes the early slip flag or either verdict.
The signal and the measured lift-top verdict are independent. A positive signal
means that the loaded jaws closed rapidly during the rise. It does not establish
what was between the fingers or whether a recovery would have succeeded.
The release check reports gaps from separate reads and keeps both original
verdicts. The motor command marks the end of the pre-open window.
Rejected closes with a positive pre-retreat grip read are listed separately.
Their before_close_verdict field describes the last three fresh loaded samples
of the same squeeze strictly before the close event, or null without that evidence.
They never contribute to lift totals or provide evidence of cargo at lift top.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from zipfile import BadZipFile

import numpy as np

from data_recorder.adapters.repick import _trace

# Frozen on the Dec 9 lift traces. Small movements also occur as the pads settle
# on held objects. Count motion only while the drive is squeezing near its cap.
CLOSURE_MM = 2.0
CAP_FRACTION = 0.8
WINDOW_MS = 160


def _measure(trace, leg, cap_nm):
    if not trace or not {"t_s", "gap_mm", "torque_nm"}.issubset(trace):
        return {"reason": "missing claw timeline or required columns"}
    if not isinstance(cap_nm, (float, int)) or not math.isfinite(cap_nm) or cap_nm <= 0:
        return {"reason": "missing or invalid torque cap"}
    start, end = leg.get("t0"), leg.get("t1")
    if any(not isinstance(t, (float, int)) or not math.isfinite(t) for t in (start, end)):
        return {"reason": "missing or invalid lift time"}
    times = trace["t_s"]
    during = (times >= start) & (times <= end)
    elapsed = np.round((times[during] - start) * 1000, 3)
    gap, torque = trace["gap_mm"][during], trace["torque_nm"][during]
    if len(elapsed) < 4 or elapsed[0] > 120 or elapsed[-1] < WINDOW_MS:
        return {"reason": "incomplete lift trace"}
    if np.any(np.diff(elapsed) < 0) or not np.isfinite([gap, torque]).all():
        return {"reason": "invalid lift samples"}
    closed = gap[0] - gap
    loaded = torque <= -CAP_FRACTION * cap_nm
    early = elapsed <= WINDOW_MS
    hits = np.flatnonzero(early & loaded & (closed > CLOSURE_MM))
    return {
        "flagged": bool(hits.size),
        "first_ms": float(elapsed[hits[0]]) if hits.size else None,
        "start_gap_mm": float(gap[0]),
        "max_closure_mm": float(closed[early].max()),
    }


def _number(value):
    return type(value) in (float, int) and math.isfinite(value)


def _loaded_replies(trace, start, cap_nm):
    """Indices of the last three fresh loaded replies before an event, or a reason string."""

    columns = {"t_s", "gap_mm", "torque_nm", "mode", "fault", "reply_late", "cmd_position_board_rad"}
    if not trace or not columns.issubset(trace):
        return "missing pre-lift telemetry"
    if not _number(start) or not _number(cap_nm) or cap_nm <= 0:
        return "missing lift start or torque cap"
    times = trace["t_s"]
    # WHY: repeated late replies mimic settling. At the 20 ms sample period, allow two
    # ticks of age and six ticks to collect three fresh readings. Never bridge lift onset.
    fresh = np.flatnonzero((times >= start - .120) & (times < start) & (trace["reply_late"] == 0))[-3:]
    if len(fresh) < 3:
        return "fewer than three fresh replies"
    if np.any(np.diff(times[fresh]) <= 0) or not all(np.isfinite(trace[key][fresh]).all() for key in columns):
        return "invalid pre-lift samples"
    age_ms = float(start - times[fresh[-1]]) * 1000
    if age_ms > 40 + 1e-8:
        return "last fresh reply too old"
    # In position mode, moteus 102 means the drive reached the torque cap.
    if np.any(trace["mode"][fresh] != 10) or not np.isin(trace["fault"][fresh], (0, 102)).all():
        return "unexpected drive status"
    command = trace["cmd_position_board_rad"][fresh]
    if np.any(command != command[-1]) or np.any(trace["torque_nm"][fresh] > -CAP_FRACTION * cap_nm):
        return "no sustained loaded close"
    return fresh


def _pre_lift(trace, start, cap_nm):
    """Signed closing rate over the final three fresh, loaded replies strictly before lift."""
    fresh = _loaded_replies(trace, start, cap_nm)
    if isinstance(fresh, str):
        return {"closing_mm_s": None, "reason": fresh}
    times = trace["t_s"]
    age_ms = float(start - times[fresh[-1]]) * 1000
    span = float(times[fresh[-1]] - times[fresh[0]])
    closed = float(trace["gap_mm"][fresh[0]] - trace["gap_mm"][fresh[-1]])
    return {"closing_mm_s": closed / span, "span_ms": round(1000 * span, 3), "last_age_ms": round(age_ms, 3)}


def _release_check(row, leg, trace, held):
    """Keep the two native judges separate and align the last fresh reply before the recorded open command."""
    opened = row.get("open") or {}
    release = opened.get("held_to_bin")
    gap = ((row.get("first_grasp") or {}).get("held_after_hold") or {}).get("gap_mm")
    # WHY: a loaded motor can squeeze against the closed stop. Conversely, a small positive gap can be
    # below the open routine's air threshold. Neither signal should silently replace the recorded verdict.
    check = {
        "held_to_bin": release,
        "disagreement": held != release if isinstance(held, bool) and isinstance(release, bool) else None,
        "hold_gap_mm": gap if _number(gap) else None,
        "held_at_nonpositive_gap": held and gap <= 0 if isinstance(held, bool) and _number(gap) else None,
        "open_command_ms_after_lift": None,
        "sample_ms_after_lift": None,
        "gap_before_open_mm": None,
        "retention_corroborated": None,
        "first_nonpositive_ms_from_top": None,
    }
    top, end, target = leg.get("t1"), row.get("plant_t_end_s"), opened.get("target_board_rev")
    if not all(_number(value) for value in (top, end, target)):
        return check
    if not trace or not {"t_s", "gap_mm", "cmd_position_board_rad", "reply_late"}.issubset(trace):
        return check
    times = trace["t_s"]
    window = np.flatnonzero((times >= top) & (times <= end))
    if not window.size or np.any(np.diff(times[window]) < 0):
        return check
    # The command and its measured reply can share a row. Exclude that row and all later opening motion.
    command = trace["cmd_position_board_rad"][window]
    matches = np.flatnonzero(np.isclose(command, target * math.tau, rtol=0, atol=1e-7))
    if not matches.size:
        return check
    start = matches[0]
    check["open_command_ms_after_lift"] = round(1000 * float(times[window[start]] - top), 3)
    before = window[:start]
    fresh = before[(trace["reply_late"][before] == 0) & np.isfinite(trace["gap_mm"][before])]
    if fresh.size:
        last = fresh[-1]
        check["sample_ms_after_lift"] = round(1000 * float(times[last] - top), 3)
        check["gap_before_open_mm"] = float(trace["gap_mm"][last])
    # WHY: the motor may still squeeze at its closed stop, and a thin item can
    # fall below the bin judge's threshold. Check observed separation throughout
    # the lift without changing either verdict or promoting a recorded miss.
    lift_start = leg.get("t0")
    if held is not True or not _number(lift_start) or not fresh.size:
        return check
    span = np.flatnonzero((times >= lift_start) & (times < top))
    span = np.concatenate((span, before))
    if not np.isfinite(trace["cmd_position_board_rad"][span]).all() or np.any(np.diff(times[span]) <= 0):
        return check
    replies = span[trace["reply_late"][span] == 0]
    gaps = trace["gap_mm"][replies]
    if times[replies[0]] >= top or not np.isfinite(gaps).all():
        return check
    closed = np.flatnonzero(gaps <= 0)
    if closed.size:
        check["first_nonpositive_ms_from_top"] = round(1000 * float(times[replies[closed[0]]] - top), 3)
        # A rebound after reaching zero leaves retention ambiguous.
        if gaps[-1] <= 0:
            check["retention_corroborated"] = False
    else:
        check["retention_corroborated"] = True
    return check


def _rejected_close(row, trace):
    """A positive grip read on the retreat branch, with no recorded lift."""
    close, opened = row.get("close") or {}, row.get("open") or {}
    if row.get("stage_failed") != "close" or close.get("grasped") is not False or opened.get("held_to_bin") is not True:
        return None
    if (row.get("session") or {}).get("measured_held_at_lift_top") is not None:
        return None
    retreat = next((leg for leg in row.get("legs") or () if "grasp->retreat" in leg.get("name", "")), None)
    if not retreat:
        return None
    # WHY: the same open routine records held_to_bin at grasp depth on a rejected close.
    # A loaded reading there is worth auditing but cannot establish a successful lift.
    check = {
        "cycle": row.get("cycle"), "grasped": close["grasped"], "held_to_bin": opened["held_to_bin"],
        "before_close_verdict": None,
        "open_command_ms_from_retreat": None, "sample_age_ms_at_open": None,
        "gap_before_open_mm": None, "torque_before_open_nm": None,
    }
    for key in ("stall_gap_mm", "judge_reference_gap_mm", "torque_nm"):
        check[key] = close[key] if _number(close.get(key)) else None
    required = {"t_s", "cmd_position_board_rad", "gap_mm", "torque_nm", "reply_late"}
    if not trace or not required.issubset(trace):
        return check
    start, end, retreat_start = row.get("plant_t_start_s"), row.get("plant_t_end_s"), retreat.get("t0")
    squeeze, target = close.get("command_board_rev"), opened.get("target_board_rev")
    if not all(_number(v) for v in (start, end, retreat_start, squeeze, target)) or not start <= retreat_start <= end:
        return check
    times = trace["t_s"]
    window = np.flatnonzero((times >= start) & (times <= end))
    command = trace["cmd_position_board_rad"][window]
    if not np.isfinite(command).all() or np.any(np.diff(times[window]) <= 0):
        return check
    # A preset can share the open target. Require an actual squeeze → open transition.
    closing = np.isclose(command, squeeze * math.tau, rtol=0, atol=1e-7)
    opening = np.isclose(command, target * math.tau, rtol=0, atol=1e-7)
    changes = np.flatnonzero(closing[:-1] & ~opening[:-1] & opening[1:])
    if len(changes) != 1:
        return check
    last = int(changes[0])
    check["open_command_ms_from_retreat"] = round(1000 * float(times[window[last + 1]] - retreat_start), 3)
    first = last
    while first and closing[first - 1]:
        first -= 1
    # WHY: the pre-open reply may come after the rejection. Restrict the
    # existing three-reply measurement to this uninterrupted squeeze, even
    # when a late reply hides a command change between two fresh reads.
    events = (row.get("first_grasp") or {}).get("events") or ()
    decisions = [event.get("plant_t_s") for event in events if isinstance(event, dict) and event.get("event") == "close"]
    if len(decisions) == 1 and _number(decisions[0]) and times[window[first]] < decisions[0] < times[window[last + 1]]:
        decision = decisions[0]
        samples = _loaded_replies(trace, decision, close.get("torque_cap_nm"))
        if not isinstance(samples, str) and samples[0] >= window[first]:
            check["before_close_verdict"] = {
                "span_ms": round(1000 * float(times[samples[-1]] - times[samples[0]]), 3),
                "last_age_ms": round(1000 * float(decision - times[samples[-1]]), 3),
                "start_gap_mm": float(trace["gap_mm"][samples[0]]),
                "end_gap_mm": float(trace["gap_mm"][samples[-1]]),
                "min_closing_torque_nm": float(-trace["torque_nm"][samples].max()),
            }
    before = window[first:last + 1]
    fresh = before[trace["reply_late"][before] == 0]
    if fresh.size:
        gap, torque = (float(trace[key][fresh[-1]]) for key in ("gap_mm", "torque_nm"))
        if math.isfinite(gap) and math.isfinite(torque):
            age = float(times[window[last + 1]] - times[fresh[-1]])
            check.update(gap_before_open_mm=gap, torque_before_open_nm=torque, sample_age_ms_at_open=round(1000 * age, 3))
    return check


def analyze(folder: Path) -> dict:
    try:
        trace = _trace(folder / "claw_timeline.npz")
    except (BadZipFile, IndexError):
        trace = None
    lifts = []
    disagreements = []
    with (folder / "attempts.jsonl").open() as attempts:
        for line in attempts:
            if not line.strip():
                continue
            row = json.loads(line)
            leg = next((leg for leg in row.get("legs") or () if "grasp->lift" in leg.get("name", "")), None)
            if not leg:
                check = _rejected_close(row, trace)
                if check is not None:
                    disagreements.append(check)
                continue
            cap = (row.get("close") or {}).get("torque_cap_nm")
            held = (row.get("session") or {}).get("measured_held_at_lift_top")
            lifts.append({
                "cycle": row.get("cycle"), "held": held, "flagged": None,
                "pre_lift": _pre_lift(trace, leg.get("t0"), cap),
                "release_check": _release_check(row, leg, trace, held), **_measure(trace, leg, cap),
            })
    return {
        "run": folder.name,
        "scored": sum(lift["flagged"] is not None for lift in lifts),
        "flagged": sum(lift["flagged"] is True for lift in lifts),
        "lifts": lifts,
        "rejected_close_disagreements": disagreements,
    }
