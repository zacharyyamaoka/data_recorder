"""Adapter for the PnP agent's full-arm twin pick-loop run directory (pick_loop_v1 / full_arm) -> one `.rrd` on the twin domain.

Files read: commands.npz (`t`, `joint_rad` (N, 2) = Craig J2 and C1 as commanded at each 10 ms tick), timeline.npz (one array per
move, key `m<NNNN>_<move>`, rows (t_s, J2, C1) MEASURED, Craig), wrist.npz (`t`, `joint_rad` (N, 3) measured W1-W3, `target_rad`
(N, 3)) and attempts.jsonl (one line per attempt with `outcome`, `stage_failed`, `bucket`; event lines carry `event`).

Craig angle -> URDF joint (bam_fb_v2, from the PnP agent): revolute_6 (J2) = j2 - 90 deg, revolute_7 (C1) = c1 - 137.459 deg;
revolute_11 / 14 / 17 = W1 / W2 / W3. revolute_3 (J1) is held at 0 and revolute_5 (the claw) has no logged command, so neither is
logged: a number nobody measured would read as a measurement.

Time is the plant's own `t` in seconds (`Recorder.set_time(t)`); the run has no wall clock per tick. The stage lane is one
`rec.stage(<move>)` at each move's first row.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np

from data_recorder.recorder import Recorder

J2_OFFSET_RAD = -math.pi / 2  # revolute_6 = Craig j2 + this
C1_OFFSET_RAD = -math.radians(137.459)  # revolute_7 = Craig c1 + this
WRIST_JOINTS = ("revolute_11", "revolute_14", "revolute_17")


def convert(run_dir: str | Path, out: str | Path | None = None, *, domain: str = "twin") -> Path:
    """One pick-loop run directory -> one `.rrd` (default: `<run_dir>/<run_dir name>.rrd`). Returns the output path."""
    run_dir = Path(run_dir)
    out = Path(out) if out is not None else run_dir / f"{run_dir.name}.rrd"
    commands = np.load(run_dir / "commands.npz")
    timeline = np.load(run_dir / "timeline.npz")
    wrist = np.load(run_dir / "wrist.npz")
    attempts = _attempts(run_dir / "attempts.jsonl")

    # (t, order, action): one list in plant-time order, so the file is written the way a live recording would have been
    steps: list[tuple[float, int, Callable[[Recorder], None]]] = []
    for index, t in enumerate(commands["t"]):
        j2, c1 = commands["joint_rad"][index]
        steps.append((float(t), 1, lambda rec, j2=j2, c1=c1: rec.joints(
            {"revolute_6": j2 + J2_OFFSET_RAD, "revolute_7": c1 + C1_OFFSET_RAD}, kind="command")))
    for name in timeline.files:
        rows = timeline[name]
        steps.append((float(rows[0, 0]), 0, lambda rec, move=_move_name(name): rec.stage(move)))
        for t, j2, c1 in rows:
            steps.append((float(t), 1, lambda rec, j2=j2, c1=c1: rec.joints(
                {"revolute_6": j2 + J2_OFFSET_RAD, "revolute_7": c1 + C1_OFFSET_RAD})))
    for index, t in enumerate(wrist["t"]):
        measured, target = wrist["joint_rad"][index], wrist["target_rad"][index]
        steps.append((float(t), 1, lambda rec, measured=measured, target=target: _log_wrist(rec, measured, target)))
    for t, level, text in attempts:
        steps.append((t, 2, lambda rec, level=level, text=text: rec.event(text, level=level)))
    steps.sort(key=lambda step: (step[0], step[1]))  # stable: equal times keep the order they were added in

    with Recorder.to_file(out, domain=domain, episode=run_dir.name, source=f"pick-loop:{run_dir}") as rec:
        for t, _, action in steps:
            rec.set_time(t)
            action(rec)
    return out


def _log_wrist(rec: Recorder, measured: np.ndarray, target: np.ndarray) -> None:
    rec.joints(dict(zip(WRIST_JOINTS, map(float, measured), strict=True)))
    rec.joints(dict(zip(WRIST_JOINTS, map(float, target), strict=True)), kind="target")
    rec.joints(tracking_errors={joint: float(want - got) for joint, got, want in zip(WRIST_JOINTS, measured, target, strict=True)})


def _move_name(key: str) -> str:
    """`m0003_close` -> `close`."""
    head, _, rest = key.partition("_")
    return rest if head[:1] == "m" and head[1:].isdigit() and rest else key


def _attempts(path: Path) -> list[tuple[float, str, str]]:
    """(plant t, level, text) per attempt outcome and per event line, in file order.

    An attempt is stamped at its `plant_t_end_s`. An event line is stamped at its own `plant_t_s`, else at the end of the attempt
    before it (the loop writes `verify` right after its cycle)."""
    events: list[tuple[float, str, str]] = []
    last_end = 0.0
    for line in path.read_text().splitlines():
        if not line.strip():
            continue
        record = json.loads(line)
        if "outcome" in record:
            last_end = float(record.get("plant_t_end_s", last_end))
            ok = record["outcome"] == "success"
            text = f"cycle {record.get('cycle')}: {record['outcome']}"
            if not ok:
                text += f" (stage {record.get('stage_failed')}, bucket {record.get('bucket')}: {record.get('bucket_detail')})"
            events.append((last_end, "INFO" if ok else "ERROR", text))
        elif "event" in record:
            at = record.get("plant_t_s")
            detail = " ".join(f"{key}={_plain(value)}" for key, value in record.items() if key not in ("event", "plant_t_s", "wall"))
            events.append((float(at) if at is not None else last_end, "INFO", f"{record['event']} {detail}".strip()))
    return events


def _plain(value: Any) -> Any:
    return round(value, 4) if isinstance(value, float) else value
