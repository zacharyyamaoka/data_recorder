"""A run's function-level profile (`profile.trace.json`, Chrome Trace Event JSON) as top-level lanes beside the run's other lanes.

WHY (Zach, 2026-12-01): "we can kind of show those top level profiling things [in Rerun] ... having the rerun view on one side, and then I
can have the profiler window also open ... if I go to set time in rerun, I can go to the same time in that stock profiler". The drill-down
is Perfetto's (the trace file itself); here only the glance: per process of the run, two lanes on the recording's own clock -

* `profile <process> · sections`: bam_trace's `▶ sections` track (look / plan / move / grasp / hold / return / startup), and
* `profile <process> · calls`: the shallowest call depth of the process's main thread where the time splits (>= 2 slices of >= 1 % of
  its busy time): `preflight_static.run_preflight`, `repick.plan_repick #2`, `first_grasp.run_attempt` ...

The trace's `ts` is UNIX-epoch microseconds (bam_trace.chrome.CLOCK), the number the recording's `wall` timeline holds, so a lane's state
starts at `wall = ts / 1e6`, `t = wall - wall_offset` (the run's own offset, repick.Run.wall_offset). The producer is
bam_ws src/dev/bam_rack_twin/bam_rack_twin/hardware/run_profile.py (`--profile-trace`); this module reads only the file.
"""

from __future__ import annotations

import gzip
import json
import re
from collections import defaultdict
from pathlib import Path
from typing import Any

PROFILE_FILE = "profile.trace.json"
CLOCK = "unix_epoch_us"
SECTIONS_TID = 1  # bam_trace.chrome.SECTIONS_TID
MIN_SHARE = 0.01  # a slice counts towards a depth's split at >= 1 % of the thread's busy time (bam_trace.to_rerun._glance_depths)
MIN_S = 0.05  # slices shorter than 50 ms stay out of the lanes (they are invisible at a run's zoom; Perfetto has them)
IDLE = "idle"


def read(path: str | Path) -> dict[str, Any]:
    path = Path(path)
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8") as handle:
        data = json.load(handle)
    return {"traceEvents": data} if isinstance(data, list) else data


def _short(process: str) -> str:
    """`pick_loop_v1 --allow-motion · session-plan-worker (pid 123)` -> `plan worker`; the run's own process -> `run`."""
    name = re.sub(r" \(pid \d+\)$", "", process)
    return "plan worker" if "plan-worker" in name or "plan_worker" in name else "run" if " · " not in name else name.split(" · ")[-1]


def _depths(slices: list[dict[str, Any]]) -> dict[int, list[dict[str, Any]]]:
    out: dict[int, list[dict[str, Any]]] = defaultdict(list)
    stack: list[float] = []
    for item in sorted(slices, key=lambda s: (s["ts"], -s["dur"])):
        while stack and stack[-1] <= item["ts"]:
            stack.pop()
        out[len(stack)].append(item)
        stack.append(item["ts"] + item["dur"])
    return out


def _calls(slices: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """The shallowest depth whose time splits into >= 2 slices of >= MIN_SHARE of the busiest depth, numbered `#k` when repeated."""
    by_depth = _depths([s for s in slices if not s["name"].startswith("process · ")])
    if not by_depth:
        return []
    busy = max(sum(s["dur"] for s in rows) for rows in by_depth.values()) or 1.0
    depth = next((d for d in sorted(by_depth) if sum(s["dur"] >= MIN_SHARE * busy for s in by_depth[d]) >= 2), None)
    if depth is None:
        return []
    rows = [s for s in by_depth[depth] if s["dur"] >= MIN_S * 1e6]
    counts: dict[str, int] = defaultdict(int)
    for s in rows:
        counts[s["name"]] += 1
    seen: dict[str, int] = defaultdict(int)
    out = []
    for s in sorted(rows, key=lambda r: r["ts"]):
        if counts[s["name"]] > 1:
            seen[s["name"]] += 1
            s = dict(s, name=f"{s['name']} #{seen[s['name']]}")
        out.append(s)
    return out


def lanes(trace: dict[str, Any]) -> dict[str, list[tuple[float, float, str]]]:
    """{lane: [(start epoch s, end epoch s, state)]} - each process's sections and calls lane (module docstring)."""
    info = (trace.get("otherData") or {}).get("bam_trace") or {}
    if info.get("clock") != CLOCK:
        raise ValueError(f"profile clock {info.get('clock')!r}, not {CLOCK}: re-merge it with bam_trace (python -m bam_trace merge)")
    events = trace.get("traceEvents") or []
    names = {e["pid"]: e["args"]["name"] for e in events if e.get("ph") == "M" and e.get("name") == "process_name"}
    by_thread: dict[tuple[int, int], list[dict[str, Any]]] = defaultdict(list)
    for e in events:
        if e.get("ph") == "X":
            by_thread[(e["pid"], e["tid"])].append(e)
    out: dict[str, list[tuple[float, float, str]]] = {}
    labels: dict[int, str] = {}
    for pid in sorted({pid for pid, _ in by_thread}, key=lambda p: min(e["ts"] for (q, _), rows in by_thread.items() if q == p
                                                                        for e in rows)):
        label = _short(names.get(pid, str(pid)))
        labels[pid] = label if label not in labels.values() else f"{label} {pid}"
        label = labels[pid]
        sections = by_thread.get((pid, SECTIONS_TID), [])
        if sections:
            out[f"profile {label} · sections"] = [(s["ts"] / 1e6, (s["ts"] + s["dur"]) / 1e6, s["name"])
                                                  for s in sorted(sections, key=lambda r: r["ts"])]
        calls = _calls(by_thread.get((pid, pid), []))
        if calls:
            out[f"profile {label} · calls"] = [(s["ts"] / 1e6, (s["ts"] + s["dur"]) / 1e6, s["name"]) for s in calls]
    return out


def lane_events(path: str | Path, wall_offset: float) -> list[tuple[float, str, str]]:
    """(t, lane, state) on the recording's `t` clock (`t = wall - wall_offset`): each slice's start, and `idle` at its end unless the next
    slice of the lane starts there."""
    out: list[tuple[float, str, str]] = []
    for lane, rows in lanes(read(path)).items():
        for k, (start, end, state) in enumerate(rows):
            out.append((start - wall_offset, lane, state))
            following = rows[k + 1][0] if k + 1 < len(rows) else None
            if following is None or following > end + 1e-6:
                out.append((end - wall_offset, lane, IDLE))
    return sorted(out, key=lambda e: e[0])
