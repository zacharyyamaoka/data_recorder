"""Read-only early slip analysis of an archived repick run, on the plant clock.

The signal and the measured lift-top verdict are independent. A positive signal
means that the loaded jaws closed rapidly during the rise. It does not establish
what was between the fingers or whether a recovery would have succeeded.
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


def analyze(folder: Path) -> dict:
    try:
        trace = _trace(folder / "claw_timeline.npz")
    except (BadZipFile, IndexError):
        trace = None
    lifts = []
    with (folder / "attempts.jsonl").open() as attempts:
        for line in attempts:
            if not line.strip():
                continue
            row = json.loads(line)
            leg = next((leg for leg in row.get("legs") or () if "grasp->lift" in leg.get("name", "")), None)
            if not leg:
                continue
            cap = (row.get("close") or {}).get("torque_cap_nm")
            held = (row.get("session") or {}).get("measured_held_at_lift_top")
            lifts.append({"cycle": row.get("cycle"), "held": held, "flagged": None, **_measure(trace, leg, cap)})
    return {
        "run": folder.name,
        "scored": sum(lift["flagged"] is not None for lift in lifts),
        "flagged": sum(lift["flagged"] is True for lift in lifts),
        "lifts": lifts,
    }
