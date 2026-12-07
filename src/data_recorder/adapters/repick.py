"""Adapter for a REAL five-bar repick / lift-drop session (``pick_loop_v1 --robot full_arm --mode repick``, bam_rack_twin) ->
one `.rrd` in schema data-recorder/1 on the `real` domain, so it overlays a kinematic or MuJoCo run of the same arm.

    data-recorder import repick <run dir> [-o OUT] [--no-urdf] [--no-profile]

Read-only: the run folder's files as the loop wrote them (bam_rack_twin/hardware/repick.py is the writer; nothing here changes
them). What each becomes (plant seconds on `t`; `wall` = t + the first cycle's wall_start - plant_t_start_s, sppm_record's rule):

| file | what | where |
|---|---|---|
| j1.npz | J1 measured / target (joint rad) | `/positions_deg/revolute_3/{real,real.command}` |
| timeline.npz, timeline_command.npz | J2 / C1 measured / commanded, bench Craig angles | `/positions_deg/revolute_6|7/...` (pick_loop's Craig -> URDF offsets) |
| wrist_timeline.npz | W1-W3 board rad measured / commanded, torque, temperature | `/positions_deg/revolute_11|14|17/...` (pick_loop.json `maps.wrist`), `/devices/can_14..16/{torque,temp_c}/real` |
| claw_timeline.npz | claw board rad, pad gap, torque, temperature | `/positions_deg/revolute_5/...` (the session's homed map), `/devices/can_17/{gap_mm,torque,temp_c}/real[.command]` |
| board_timeline.npz | J2 / C1 torque, temperature, i_q | `/devices/can_12|13/...` |
| plans/cNNN.npz + .json | each cycle's plan, its legs placed on the executed legs | `/positions_deg/<joint>/real.target`; its grasp at `/world/real/grasp` |
| looks/look_NNNN.jpg, hover/hover_cNNN.npz | the look's frame; the hover's colour + depth | `/devices/overhead_d435/{image,depth,points}/real`, the frustum |
| attempts.jsonl, session.json | cycles: look / plan / motion seconds, legs, outcome, why | `/lanes/{arm,claw,camera,planner,loop}/real`, `/stage/real`, `/events/real`, `/notes/cycle/real` |
| profile.trace.json (when the run saved one: `--profile-trace`) | each process's sections and top calls, epoch us | `/lanes/profile_<process>_sections` and `..._calls` (profile_trace.py) |

The arm (`/robot`, the bam_fb_v2 URDF; `--no-urdf` skips it) is posed at 10 Hz from the last measured value of every joint, the
five-bar's passive hinges closed by bam_cad_descriptions' FullArm (``bam_fb_v2_fk.py``, run in that package's venv, as
pick_worlds_render runs in bam_pick_worlds'). Without that venv the arm is not drawn (an EVENT says so); the joints still are.

The lanes are pick_loop_agent's (arm, claw - its gripper -, camera, planner, loop); ``profile.json`` beside the `.rrd` is its
``outputs.profile`` (``sppm-time-profile/1``) over the same lanes, imported from the checkout when present.

Live: every call here is a stock Recorder call, so the loop streaming through ``data_recorder.tap.Publisher`` lands on the same
paths for joints, devices, stage and events; the lanes, notes and images need the tap streams listed in docs/CONTRACT.md's
"repick" section.
"""

from __future__ import annotations

import hashlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np

from data_recorder.adapters.pick_loop import C1_OFFSET_RAD, J2_OFFSET_RAD
from data_recorder.recorder import Recorder

DOMAIN = "real"
CAMERA = "overhead_d435"
ROLE_JOINT = {"J1": "revolute_3", "J2": "revolute_6", "C1": "revolute_7", "W1": "revolute_11", "W2": "revolute_14",
              "W3": "revolute_17", "CLAW": "revolute_5"}
ROLE_DEVICE = {"J1": "can_11", "J2": "can_12", "C1": "can_13", "W1": "can_14", "W2": "can_15", "W3": "can_16", "CLAW": "can_17"}
FIVE_BAR = ("revolute_6", "revolute_8", "revolute_7", "revolute_34")  # (J2, L2 hinge, C1, C2 hinge): the helper's order
LANES = ("arm", "claw", "camera", "planner", "loop")
ARM_HZ = 10.0  # WHY 10 Hz: a 26 min session at the tick rate is 52k poses x 9 joints for no visible difference
HOVER_SCALE = 2  # the hover frames are 1920x1080; halved for the image, depth and cloud (intrinsics scaled with them)
CLOUD_STRIDE = 3  # of the halved depth: ~25k points a frame
BAM_CAD = Path(os.environ.get("BAM_CAD_DESCRIPTIONS", "/home/bam/bam_ws/src/dev/bam_cad_descriptions"))
PICK_LOOP_AGENT = Path(os.environ.get("PICK_LOOP_AGENT_SRC", "/home/bam/pick_loop_agent/src"))
CACHE = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "data-recorder" / "repick"


# ── the run folder ────────────────────────────────────────────────────────────


@dataclass
class Series:
    """Samples on the plant clock; NaN = not on file at that tick (never logged: Recorder skips non-finite values)."""

    t: np.ndarray
    value: np.ndarray


@dataclass
class Cycle:
    number: int
    start: float
    end: float
    outcome: str
    row: dict[str, Any]
    session: dict[str, Any]
    plan_npz: Path | None = None
    plan_json: dict[str, Any] | None = None

    @property
    def look_end(self) -> float:
        return self.start + float((self.session.get("seconds") or {}).get("look_settle_s")
                                  or (self.row.get("look") or {}).get("seconds") or 0.0)

    @property
    def plan_end(self) -> float:
        return self.look_end + float((self.session.get("seconds") or {}).get("plan_s") or self.row.get("plan_wall_s") or 0.0)

    @property
    def why(self) -> str:
        return str(self.row.get("bucket_detail") or self.session.get("why") or "")


@dataclass
class Run:
    folder: Path
    summary: dict[str, Any]
    session: dict[str, Any]
    loop: dict[str, Any]
    cycles: list[Cycle]
    moves: list[tuple[str, float, float]]
    measured: dict[str, Series]  # role -> URDF joint angle (rad), except J2 / C1: the bench's Craig angles
    commanded: dict[str, Series]
    devices: dict[tuple[str, str, str], Series]  # (device, field, kind) -> SI values
    t0: float
    t_end: float
    wall_offset: float | None
    notes: list[str] = field(default_factory=list)

    @property
    def name(self) -> str:
        return self.folder.name


def _json(path: Path) -> Any:
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def _trace(path: Path) -> dict[str, np.ndarray] | None:
    try:
        with np.load(path) as data:
            trace, columns = np.asarray(data["trace"], dtype=float), [str(c) for c in data["columns"]]
    except (OSError, KeyError, ValueError):
        return None
    return {name: trace[:, index] for index, name in enumerate(columns)}


def _tapes(path: Path) -> tuple[list[tuple[str, float, float]], np.ndarray]:
    """timeline.npz's moves as (name, first t, last t), and every row (t, J2, C1) sorted by t."""
    try:
        with np.load(path) as data:
            tapes = {key: np.asarray(data[key], dtype=float) for key in data.files}
    except (OSError, ValueError):
        return [], np.empty((0, 3))
    moves = [(key.split("_", 1)[1].replace("_", " ") if "_" in key else key, float(r[0, 0]), float(r[-1, 0]))
             for key, r in tapes.items() if r.ndim == 2 and len(r)]
    rows = [r[:, :3] for r in tapes.values() if r.ndim == 2 and r.shape[1] >= 3]
    stacked = np.concatenate(rows) if rows else np.empty((0, 3))
    return sorted(moves, key=lambda m: m[1]), stacked[np.argsort(stacked[:, 0], kind="stable")]


def board_to_joint(entry: Mapping[str, Any] | None) -> Callable[[np.ndarray], np.ndarray] | None:
    """`joint = joint_at_zero + sign * (board - zero_board)` (pick_loop.json maps.wrist, bam-homed/1), or None."""
    if not entry or entry.get("zero_board_rad") is None:
        return None
    sign, zero = float(entry.get("sign", 1)), float(entry["zero_board_rad"])
    at_zero = float(entry.get("joint_at_zero_rad", 0.0))
    return lambda board: at_zero + sign * (np.asarray(board, dtype=float) - zero)


def homed_entry(loop: Mapping[str, Any], joint: str) -> Mapping[str, Any] | None:
    """The session's own homed-map entry: the homed file (or a sibling copy) whose stamp is the one pick_loop.json names.
    WHY by stamp: latest.json moves on after every rehome; a later map would put the claw off by whatever changed since."""
    homed = loop.get("homed") or {}
    stamp, named = homed.get("stamp_utc"), Path(str(homed.get("path") or ""))
    if not stamp or not named.name:
        return None
    for path in [named, *sorted(named.parent.glob("latest*.json*"))]:
        doc = _json(path)
        if isinstance(doc, dict) and doc.get("stamp_utc") == stamp:
            return (doc.get("joints") or {}).get(joint)
    return None


def read(folder: str | Path) -> Run:
    folder = Path(folder)
    rows = [json.loads(line) for line in (folder / "attempts.jsonl").read_text().splitlines() if line.strip()]
    session, loop, summary = (_json(folder / name) or {} for name in ("session.json", "pick_loop.json", "summary.json"))
    by_cycle = {int(c["cycle"]): c for c in session.get("cycles") or () if isinstance(c, dict) and "cycle" in c}
    cycles: list[Cycle] = []
    wall_offset = None
    for row in rows:
        if row.get("cycle") is None or row.get("plant_t_start_s") is None:
            continue  # the j1_tracking lines between cycles
        number, start = int(row["cycle"]), float(row["plant_t_start_s"])
        end = float(row["plant_t_end_s"]) if row.get("plant_t_end_s") is not None else start + float(row.get("seconds") or 0.0)
        if wall_offset is None and row.get("wall_start") is not None:
            wall_offset = float(row["wall_start"]) - start
        npz = folder / "plans" / f"c{number:03d}.npz"
        cycles.append(Cycle(number, start, end, str(row.get("outcome") or "?"), row, by_cycle.get(number, {}),
                            npz if npz.exists() else None, _json(folder / "plans" / f"c{number:03d}.json")))
    if wall_offset is None:
        wall_offset = utc_offset(rows)
    moves, five_bar = _tapes(folder / "timeline.npz")
    _, five_bar_cmd = _tapes(folder / "timeline_command.npz")
    measured: dict[str, Series] = {}
    commanded: dict[str, Series] = {}
    devices: dict[tuple[str, str, str], Series] = {}
    notes: list[str] = []
    for rows_, out in ((five_bar, measured), (five_bar_cmd, commanded)):
        if len(rows_):
            out["J2"], out["C1"] = Series(rows_[:, 0], rows_[:, 1]), Series(rows_[:, 0], rows_[:, 2])
    try:
        with np.load(folder / "j1.npz") as j1:
            t = np.asarray(j1["t"], float)
            measured["J1"], commanded["J1"] = Series(t, np.asarray(j1["joint_rad"], float)), Series(t, np.asarray(j1["target_rad"], float))
    except (OSError, KeyError, ValueError):
        notes.append("J1: no j1.npz")
    wrist = _trace(folder / "wrist_timeline.npz")
    for k, role in enumerate(("W1", "W2", "W3")):
        if wrist is None:
            break
        to_joint = board_to_joint(((loop.get("maps") or {}).get("wrist") or [None] * 3)[k])
        if to_joint is None:
            notes.append(f"{role}: no board map in pick_loop.json, so its joint angle is not drawn")
        else:
            measured[role] = Series(wrist["t_s"], to_joint(wrist[f"{role}_board_rad"]))
            commanded[role] = Series(wrist["t_s"], to_joint(wrist[f"{role}_cmd_board_rad"]))
        device = ROLE_DEVICE[role]
        for column, name in (("board_rad", "position"), ("torque_nm", "torque"), ("temperature_c", "temp_c"), ("i_q_a", "i_q")):
            if f"{role}_{column}" in wrist:
                devices[(device, name, "measured")] = Series(wrist["t_s"], wrist[f"{role}_{column}"])
        if f"{role}_cmd_board_rad" in wrist:
            devices[(device, "position", "command")] = Series(wrist["t_s"], wrist[f"{role}_cmd_board_rad"])
    board = _trace(folder / "board_timeline.npz")
    for role in ("J2", "C1"):
        if board is None:
            break
        for column, name in (("torque_nm", "torque"), ("temperature_c", "temp_c"), ("i_q_a", "i_q"), ("voltage_v", "voltage")):
            if f"{role}_{column}" in board:
                devices[(ROLE_DEVICE[role], name, "measured")] = Series(board["t_s"], board[f"{role}_{column}"])
    claw = _trace(folder / "claw_timeline.npz")
    if claw is not None:
        to_joint = board_to_joint(homed_entry(loop, ROLE_JOINT["CLAW"]))
        if to_joint is None:
            notes.append("claw: no homed map with this session's stamp, so its joint angle is not drawn (its gap is)")
        else:
            measured["CLAW"] = Series(claw["t_s"], to_joint(claw["position_board_rad"]))
            commanded["CLAW"] = Series(claw["t_s"], to_joint(claw["cmd_position_board_rad"]))
        device = ROLE_DEVICE["CLAW"]
        for column, name, kind, scale in (("position_board_rad", "position", "measured", 1.0), ("cmd_position_board_rad", "position", "command", 1.0),
                                          ("gap_mm", "gap", "measured", 1e-3), ("cmd_gap_mm", "gap", "command", 1e-3),
                                          ("torque_nm", "torque", "measured", 1.0), ("temperature_c", "temp_c", "measured", 1.0)):
            if column in claw:
                devices[(device, name, kind)] = Series(claw["t_s"], claw[column] * scale)
    starts = [s.t[0] for s in measured.values() if len(s.t)] + [c.start for c in cycles]
    ends = [s.t[-1] for s in measured.values() if len(s.t)] + [c.end for c in cycles]
    return Run(folder, summary, session, loop, cycles, moves, measured, commanded, devices,
               float(min(starts)) if starts else 0.0, float(max(ends)) if ends else 0.0, wall_offset, notes)


def utc_offset(rows: Sequence[Mapping[str, Any]]) -> float | None:
    """wall - plant seconds from the rows that carry both a whole-second `utc` stamp and `plant_t_s` (the unclump rows), or None.

    A row is written at or after its plant time (the unclump decision follows its look), so each bounds the offset from above:
    offset <= utc + 1 - t. The tightest bound less half a second is the estimate: never later than any row allows, within a
    few seconds (the look-to-row delay; 2026-12-07's sessions: bounds 1.0 s apart across a session's rows).

    WHY (2026-12-07): a session that never attempted a pick has no cycle row, so no `wall_start`, and its joints and claw could
    not be placed on the robot's wall clock beside everything else; ~410 of that day's 443 real sessions were such sessions."""
    from datetime import datetime, timezone

    high = math.inf
    for row in rows:
        try:
            utc = datetime.strptime(str(row["utc"]), "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=timezone.utc).timestamp()
            t = float(row["plant_t_s"])
        except (KeyError, ValueError, TypeError):
            continue
        high = min(high, utc + 1.0 - t)
    return high - 0.5 if math.isfinite(high) else None


def empty_looks(run: Run) -> list[tuple[float, int, str]]:
    """(plant t, look number, text) for each `empty` row of a session without cycles: the k-th such row is looks/look_k
    (lift-drop-look/1 numbers a session's looks from 1, and the unclump row after each repeats its number). With cycles the
    looks belong to them (`look_<cycle>`), so this returns nothing rather than guess a mixed numbering."""
    if run.cycles:
        return []
    out = []
    try:
        lines = (run.folder / "attempts.jsonl").read_text().splitlines()
    except OSError:
        return out
    for line in lines:
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if row.get("event") != "empty" or row.get("plant_t_s") is None:
            continue
        refused = str(row.get("refused") or row.get("bucket_detail") or "nothing found")
        out.append((float(row["plant_t_s"]), len(out) + 1, f"look {len(out) + 1}: {refused[:300]}"))
    return out


def clip(run: Run, start: float, end: float) -> Run:
    """The run between plant `start` and `end` s: every series and move cut to it, t0 / t_end the window. The cycles stay whole
    (a card still reads "cycle 2 of 13"); `convert(window=...)` drops whatever they log outside the window. WHY: one attempt's
    recording (about 20 s) loads in seconds where the whole session's is 100+ MB."""

    def cut(series: Series) -> Series:
        keep = (series.t >= start) & (series.t <= end)
        return Series(series.t[keep], series.value[keep])

    return Run(run.folder, run.summary, run.session, run.loop, run.cycles,
               [(name, max(a, start), min(b, end)) for name, a, b in run.moves if b >= start and a <= end],
               {k: cut(s) for k, s in run.measured.items()}, {k: cut(s) for k, s in run.commanded.items()},
               {k: cut(s) for k, s in run.devices.items()}, float(start), float(end), run.wall_offset,
               [*run.notes, f"clipped to plant t {start:.2f}-{end:.2f} s of {run.name}"])


def craig_to_urdf(role: str, craig: np.ndarray) -> np.ndarray:
    """J2 / C1 bench Craig angle -> revolute_6 / revolute_7 (pick_loop's offsets; FullArm's export tree, sign +1)."""
    offset = J2_OFFSET_RAD if role == "J2" else C1_OFFSET_RAD
    return np.remainder(np.asarray(craig, dtype=float) + offset + math.pi, 2 * math.pi) - math.pi


def joint_values(role: str, values: np.ndarray) -> np.ndarray:
    return craig_to_urdf(role, values) if role in ("J2", "C1") else np.asarray(values, dtype=float)


# ── the lanes (pick_loop_agent's), the plan's clock, the cycle card ───────────


def arm_stage(move: str) -> str:
    """A move's name -> pick_loop_agent's arm words (approach / descend / close / lift / release / return)."""
    name = move.lower().replace("(slow)", "").strip()
    # WHY "-" too: timeline.npz's keys drop the ">" (write_tick_records), so "park->hover" is stored as "park-hover"
    src, _, dst = (part.strip() for part in name.partition("->" if "->" in name else "-"))
    if name.startswith(("start", "end")):
        return "wrist to ready"
    if "settle" in name:
        return "settle over the item"
    if "grasp stop" in name:
        return "close"
    if "lift hold" in name:
        return "release at the lift"
    if dst.startswith(("hover", "above")):
        return "approach"
    if dst.startswith("grasp"):
        return "descend"
    if dst.startswith("lift") or (src == "hold empty" and dst == "up"):
        return "lift"
    if dst.startswith("retreat"):
        return "retreat"
    if dst.startswith(("park", "ready")):
        return "return"
    return name


def claw_states(gap: Series, threshold_m_s: float = 0.015, hold_s: float = 0.15) -> list[tuple[float, str]]:
    """(t, state) changes of the claw from its measured pad gap: closing / opening while it moves faster than `threshold_m_s`
    for at least `hold_s`; else closed (after a close) or open."""
    ok = np.isfinite(gap.value)
    t, g = gap.t[ok], gap.value[ok]
    if len(t) < 3:
        return []
    speed = np.gradient(g, t)
    moving = np.where(speed < -threshold_m_s, -1, np.where(speed > threshold_m_s, 1, 0))
    out: list[tuple[float, str]] = []
    last, current, k = 1, None, 0
    while k < len(t):
        j = k
        while j + 1 < len(t) and moving[j + 1] == moving[k]:
            j += 1
        direction = int(moving[k]) if t[j] - t[k] >= hold_s else 0  # a blip is not a motion
        if direction:
            last = direction
        label = ("closing" if direction < 0 else "opening") if direction else ("closed" if last < 0 else "open")
        if label != current:
            out.append((float(t[k]), label))
            current = label
        k = j + 1
    return out


def lane_events(run: Run) -> list[tuple[float, str, str, dict[str, Any]]]:
    """(t, lane, state, fields) for the five lanes, in time order (pick_loop_agent's trace.events, from the run's files)."""
    events: list[tuple[float, str, str, dict[str, Any]]] = [(run.t0, lane, "idle" if lane != "loop" else "start", {}) for lane in LANES]
    for name, a, b in run.moves:
        events += [(a, "arm", arm_stage(name), {"move": name}), (b, "arm", "idle", {})]
    gap = run.devices.get((ROLE_DEVICE["CLAW"], "gap", "measured"))
    if gap is not None:
        events += [(t, "claw", state, {}) for t, state in claw_states(gap)]
    for cycle in run.cycles:
        events += [(cycle.start, "camera", "look", {"cycle": cycle.number}), (cycle.look_end, "camera", "idle", {})]
        if cycle.plan_end > cycle.look_end:
            events += [(cycle.look_end, "planner", "plan", {"cycle": cycle.number}), (cycle.plan_end, "planner", "idle", {})]
        events.append((cycle.start, "loop", f"cycle {cycle.number} · {cycle.outcome}", {"why": cycle.why}))
    if run.cycles:
        events.append((run.cycles[-1].end, "loop", "end", {"stopped_by": run.session.get("stopped_by")}))
    return sorted(events, key=lambda e: (e[0], e[2] not in ("idle", "start")))


def plan_clock(cycle: Cycle) -> Callable[[np.ndarray], np.ndarray] | None:
    """Plan seconds -> plant seconds: each planned leg's start on the executed move that starts it (to_above on the move into the
    hover, descend on the descent, lift / retreat on the move up, to_park on the move home), linear between, the plan's own pace
    outside. WHY: the real moves wait for settles, holds and the claw, so a plan on one offset drifts seconds off its motion."""
    legs = {str(leg.get("name")): float(leg.get("t0_s", 0.0)) for leg in (cycle.plan_json or {}).get("legs") or ()}
    real = [(str(leg.get("name", "")), float(leg["t0"])) for leg in cycle.row.get("legs") or () if "t0" in leg]

    def dest(name: str) -> str:
        return name.split("->", 1)[1].strip() if "->" in name else ""

    anchors: list[tuple[float, float]] = []
    for planned, test in (("to_above", lambda n: dest(n).startswith(("hover", "above"))),
                          ("descend", lambda n: dest(n).startswith("grasp")),
                          ("lift", lambda n: n.startswith("grasp->") and not dest(n).startswith("grasp")),
                          ("retreat", lambda n: n.startswith("grasp->retreat")),
                          ("to_park", lambda n: dest(n).startswith("park"))):
        at = next((t for name, t in real if test(name)), None)
        if planned in legs and at is not None and (not anchors or (at > anchors[-1][1] and legs[planned] > anchors[-1][0])):
            anchors.append((legs[planned], at))
    if not anchors:
        return None
    plan_t, real_t = np.array([a for a, _ in anchors]), np.array([b for _, b in anchors])

    def place(t: np.ndarray) -> np.ndarray:
        t = np.asarray(t, dtype=float)
        return np.where(t > plan_t[-1], real_t[-1] + t - plan_t[-1],
                        np.where(t < plan_t[0], real_t[0] + t - plan_t[0], np.interp(t, plan_t, real_t)))

    return place


def plan_joints(cycle: Cycle) -> tuple[np.ndarray, dict[str, np.ndarray]] | None:
    """(plant t, {URDF joint: rad}) of the cycle's plan (plans/cNNN.json urdf_mapping), its legs placed by `plan_clock`."""
    place = plan_clock(cycle)
    if cycle.plan_npz is None or place is None:
        return None
    with np.load(cycle.plan_npz) as data:
        plan = {key: np.asarray(data[key], dtype=float) for key in data.files}
    t = place(plan["t"])
    keep = np.concatenate(([True], np.diff(t) > 1e-9))  # a leg boundary repeats its stamp
    out: dict[str, np.ndarray] = {}
    if "j1" in plan:
        out[ROLE_JOINT["J1"]] = plan["j1"]
    if "w" in plan and plan["w"].ndim == 2:
        mount = float((cycle.plan_json or {}).get("claw_mount_yaw_rad") or 0.0)
        for k, role in enumerate(("W1", "W2", "W3")):
            out[ROLE_JOINT[role]] = plan["w"][:, k] + (mount if role == "W3" else 0.0)
    if "theta_claw" in plan:
        out[ROLE_JOINT["CLAW"]] = plan["theta_claw"]
    if "tree" in plan and plan["tree"].ndim == 2:
        out[ROLE_JOINT["J2"]] = craig_to_urdf("J2", plan["tree"][:, 0])
        out[ROLE_JOINT["C1"]] = craig_to_urdf("C1", plan["tree"][:, 2])
    return t[keep], {joint: values[keep] for joint, values in out.items()}


def grasp_matrix(cycle: Cycle) -> tuple[np.ndarray, float] | None:
    """(T_base_grasp, jaw gap m) from the plan's grasp: z = its approach, x = its closing direction, at its TCP."""
    grasp = (cycle.plan_json or {}).get("grasp") or {}
    if "tcp_base_m" not in grasp or "approach_base" not in grasp:
        return None
    z = np.asarray(grasp["approach_base"], dtype=float)
    z /= np.linalg.norm(z)
    x = np.asarray(grasp.get("opening_dir_base") or (1.0, 0.0, 0.0), dtype=float)
    x = x - (x @ z) * z
    x /= np.linalg.norm(x)
    matrix = np.eye(4)
    matrix[:3, :3] = np.column_stack([x, np.cross(z, x), z])
    matrix[:3, 3] = grasp["tcp_base_m"]
    opening = ((cycle.row.get("first_grasp") or {}).get("opening") or {}).get("gap_mm")
    width = float(opening) / 1000.0 if opening else float((cycle.session.get("item") or {}).get("width_mm") or 40.0) / 1000.0
    return matrix, width


def cycle_card(run: Run, cycle: Cycle) -> str:
    """Markdown: the cycle's outcome and why, its item, where its seconds went, what it refused first."""
    seconds, item = cycle.session.get("seconds") or {}, cycle.session.get("item") or {}
    mark = "✅" if cycle.outcome == "success" else "⚠️" if cycle.outcome == "suspect" else "❌"
    lines = [f"**Cycle {cycle.number} of {len(run.cycles)} · {mark} {cycle.outcome}**" + (f" · {cycle.why}" if cycle.why else ""), ""]
    if cycle.row.get("stage_failed") or cycle.row.get("bucket"):
        lines += [f"stage failed: **{cycle.row.get('stage_failed') or '–'}** · bucket {cycle.row.get('bucket') or '–'}", ""]
    if item:
        lines += [f"item **{item.get('label', '?')}** {item.get('width_mm', '?')} × {item.get('length_mm', '?')} mm "
                  f"{item.get('posture', '')} · candidate {cycle.session.get('rank', '?')} of {cycle.session.get('candidates', '?')}", ""]
    if seconds:
        lines += [f"look {seconds.get('look_settle_s', 0):.1f} s · **plan {seconds.get('plan_s', 0):.1f} s** · motion "
                  f"{seconds.get('motion_s', 0):.1f} s · total {seconds.get('total_s', 0):.1f} s", ""]
    close, opened = cycle.row.get("close") or {}, cycle.row.get("open") or {}
    if close.get("stall_gap_mm") is not None:
        lines += [f"close: {close.get('claw', '–')}, stalled at {close['stall_gap_mm']:.1f} mm "
                  f"(a grasp stalls over {close.get('threshold_mm') or float('nan'):.1f})", ""]
    if opened:
        lines += [f"at the lift: {opened.get('held_verdict', '–')} · gap after the open {opened.get('gap_mm_after') or float('nan'):.1f} mm", ""]
    if cycle.session.get("held_at_lift_top") is not None:
        lines += [f"held at the lift top: **{'yes' if cycle.session['held_at_lift_top'] else 'no'}** · claw empty after the open: "
                  f"{cycle.session.get('claw_empty_after_open')}", ""]
    skipped = cycle.session.get("refusals_skipped") or []
    if skipped:
        lines += ["refused first:"] + [f"- rank {s.get('rank')} {s.get('label')}: {s.get('refusal')} · {str(s.get('why') or '')[:220]}"
                                       for s in skipped] + [""]
    lines.append(f"*{run.name} · plant t {cycle.start:.1f}–{cycle.end:.1f} s*")
    return "\n".join(lines)


# ── the five-bar closed in bam_cad_descriptions' venv ─────────────────────────


def five_bar_q(drives: np.ndarray, python: Path = BAM_CAD / ".venv" / "bin" / "python") -> tuple[np.ndarray, Path | None] | None:
    """(N, 4) URDF values of FIVE_BAR for (N, 2) Craig (J2, C1) and the URDF it is for, via ``bam_fb_v2_fk.py``; cached by
    input hash. None when that venv is missing or the helper fails."""
    drives = np.ascontiguousarray(drives, dtype=float).reshape(-1, 2)
    key = hashlib.sha1(drives.tobytes() + b"|v1").hexdigest()[:20]
    cached = CACHE / f"{key}.npz"
    if not cached.exists():
        if not python.exists():
            return None
        CACHE.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory() as scratch:
            source, target = Path(scratch) / "in.npz", Path(scratch) / "out.npz"
            np.savez(source, drives=drives, trees=np.zeros((0, 4)))
            done = subprocess.run([str(python), str(Path(__file__).with_name("bam_fb_v2_fk.py")), str(source), str(target)],
                                  capture_output=True, text=True, timeout=900, env={**os.environ, "OPENBLAS_NUM_THREADS": "1"})
            if done.returncode != 0:
                print(f"repick: bam_fb_v2_fk.py failed: {done.stderr[-800:]}", file=sys.stderr)
                return None
            os.replace(target, cached)
    with np.load(cached) as out:
        meta = json.loads(str(out["meta"]))
        if tuple(meta.get("five_bar") or ()) != FIVE_BAR:
            print(f"repick: the five-bar's joints are {meta.get('five_bar')}, not {FIVE_BAR}", file=sys.stderr)
            return None
        return np.asarray(out["drive_q"]), Path(meta["urdf"]) if meta.get("urdf") else None


def held(series: Series, grid: np.ndarray) -> np.ndarray:
    """The last finite sample at or before each grid time (the arm stays where it was last measured)."""
    ok = np.isfinite(series.value)
    t, v = series.t[ok], series.value[ok]
    if not len(t):
        return np.full(len(grid), np.nan)
    index = np.searchsorted(t, grid, side="right") - 1
    return np.where(index >= 0, v[np.clip(index, 0, None)], v[0])


# ── convert ───────────────────────────────────────────────────────────────────


def _camera(run: Run) -> dict[str, Any] | None:
    for cycle in run.cycles:
        path = ((cycle.plan_json or {}).get("camera_pose") or {}).get("path")
        doc = _json(Path(path)) if path else None
        if isinstance(doc, dict) and "T_base_camera" in doc and "intrinsics" in doc:
            return doc
    return None


def _jpeg(rgb: np.ndarray) -> bytes | np.ndarray:
    try:
        from PIL import Image

        buffer = io.BytesIO()
        Image.fromarray(np.ascontiguousarray(rgb)).save(buffer, format="JPEG", quality=85)
        return buffer.getvalue()
    except ImportError:
        return rgb


def convert(run_dir: str | Path, out: str | Path | None = None, *, urdf: bool | Path = True, profile: bool = True,
            blueprint: bool | Callable[..., Any] = True, progress: Callable[[str], None] | None = None,
            window: tuple[float, float] | None = None) -> Path:
    """One repick run folder -> one `.rrd` (default `<run_dir>/run.rrd`) and `profile.json` beside it. `blueprint`: True for
    data_recorder's review layout, or a `Recorder(blueprint=...)` callable (robot_dashboards' pick_and_lift). `window`:
    (start, end) plant seconds - only that stretch is written (`clip`), on the same `t` as the whole run's recording."""
    from data_recorder.blueprint import review_blueprint

    say = progress or (lambda _text: None)
    run = read(run_dir)
    if window is not None:
        run = clip(run, *window)
    out = Path(out) if out is not None else run.folder / "run.rrd"
    layout = review_blueprint(urdf=bool(urdf)) if blueprint is True else blueprint
    steps: list[tuple[float, int, Callable[[Recorder], None]]] = []

    context: list[tuple[float, int, Callable[[Recorder], None], Cycle]] = []

    def at(t: float, order: int, action: Callable[[Recorder], None], cycle: Cycle | None = None) -> None:
        """`cycle`: this step is that cycle's context (its card, look, grasp) - kept at its own time when a `window` cuts
        into the cycle, so the look the plan was made on is still the one on screen at the close."""
        if cycle is not None:
            context.append((float(t), order, action, cycle))
        else:
            steps.append((float(t), order, action))

    # the joints and devices: one Recorder call per tick and kind (the loop's files share one tick clock), each joint in its
    # URDF angle. WHY grouped: one call per sample was 2 M calls and 4.5 min for a 26 min session.
    joint_ticks: dict[tuple[float, str], dict[str, float]] = {}
    device_ticks: dict[tuple[float, str, str], dict[str, float]] = {}
    for source, kind in ((run.measured, "measured"), (run.commanded, "command")):
        for role, series in source.items():
            for t, value in zip(series.t.tolist(), joint_values(role, series.value).tolist()):
                if math.isfinite(value):
                    joint_ticks.setdefault((t, kind), {})[ROLE_JOINT[role]] = value
    for (device, field_name, kind), series in run.devices.items():
        for t, value in zip(series.t.tolist(), series.value.tolist()):
            if math.isfinite(value):
                device_ticks.setdefault((t, device, kind), {})[field_name] = value
    for (t, kind), q in joint_ticks.items():
        at(t, 1, lambda rec, q=q, kind=kind: rec.joints(q, kind=kind))
    for (t, device, kind), fields in device_ticks.items():
        at(t, 1, lambda rec, d=device, k=kind, f=fields: rec.device(d, kind=k, **f))
    say(f"{len(steps)} joint and device samples")

    # the plan as each joint's target, its grasp, the look, the hover's depth and cloud, the card, the outcome
    camera = _camera(run)
    # a session that never attempted: each look's frame and why nothing was admissible, at the look's own time
    for t, number, text in empty_looks(run):
        look = run.folder / "looks" / f"look_{number:04d}.jpg"
        if look.exists():
            at(t, 2, lambda rec, data=look.read_bytes(): rec.image(CAMERA, data))
        at(t, 3, lambda rec, text=text: rec.event(text, level="WARN"))
    for cycle in run.cycles:
        planned = plan_joints(cycle)
        if planned is not None:
            times, joints = planned
            for k, t in enumerate(times):
                at(t, 1, lambda rec, q={j: float(v[k]) for j, v in joints.items()}: rec.joints(q, kind="target"))
        at(cycle.start, 0, lambda rec, md=cycle_card(run, cycle): rec.note("cycle", md), cycle)
        look = run.folder / "looks" / f"look_{cycle.number:04d}.jpg"
        if look.exists():
            at(cycle.look_end, 2, lambda rec, data=look.read_bytes(): rec.image(CAMERA, data), cycle)
        grasp = grasp_matrix(cycle)
        if grasp is not None:
            at(cycle.plan_end, 2, lambda rec, g=grasp: rec.grasp("grasp", g[0], g[1]), cycle)
        hover = run.folder / "hover" / f"hover_c{cycle.number:03d}.npz"
        settle = next((float(leg["t0"]) for leg in cycle.row.get("legs") or () if "settle" in str(leg.get("name"))), None)
        if hover.exists() and settle is not None:
            at(settle, 2, lambda rec, path=hover: _log_hover(rec, path, camera))
        level = "INFO" if cycle.outcome == "success" else "WARN" if cycle.outcome == "suspect" else "ERROR"
        text = f"cycle {cycle.number}: {cycle.outcome}" + (f" · {cycle.why}" if cycle.why else "")
        at(cycle.end, 3, lambda rec, text=text, level=level: rec.event(text, level=level))
    if camera is not None:
        intr = camera["intrinsics"]
        at(run.t0, 0, lambda rec, k=intr: rec.frustum(CAMERA, k["fx"], k["fy"], k["ppx"], k["ppy"], k["width"], k["height"],
                                                       np.asarray(camera["T_base_camera"])))

    # the lanes, and the arm's move as the stock stage lane
    events = lane_events(run)
    for t, lane, state, fields in events:
        at(t, 0, lambda rec, lane=lane, state=state: rec.lane(lane, state))
        if lane == "arm" and fields.get("move"):
            at(t, 0, lambda rec, move=fields["move"]: rec.stage(move))
    # the run's function-level profile, when it saved one, as top-level lanes on the same clock (profile_trace.py)
    for t, lane, state in _profile_lanes(run):
        at(t, 0, lambda rec, lane=lane, state=state: rec.lane(lane, state))

    # the arm at 10 Hz, every joint held at its last measured value, the five-bar closed
    urdf_path: Path | None = None
    if urdf:
        grid = np.arange(run.t0, run.t_end + 1e-9, 1.0 / ARM_HZ)
        poses = {ROLE_JOINT[role]: held(series, grid) if role not in ("J2", "C1") else None for role, series in run.measured.items()}
        closed = five_bar_q(np.column_stack([held(run.measured["J2"], grid), held(run.measured["C1"], grid)])) \
            if "J2" in run.measured and "C1" in run.measured else None
        if closed is None:
            run.notes.append("arm: bam_cad_descriptions' venv could not close the five-bar, so the arm is not drawn")
        else:
            five, urdf_path = closed
            urdf_path = Path(urdf) if isinstance(urdf, Path) else urdf_path
            for column, joint in enumerate(FIVE_BAR):
                poses[joint] = five[:, column]
            columns = {joint: values for joint, values in poses.items() if values is not None}
            for k, t in enumerate(grid):
                at(t, 4, lambda rec, q={j: float(v[k]) for j, v in columns.items()}: rec.arm_pose(q))
            open_loop = int(np.isnan(five[:, 0]).sum())
            if open_loop:
                run.notes.append(f"arm: {open_loop} of {len(grid)} poses did not close the five-bar (left where they were)")

    if window is not None:  # what falls outside the window goes, except the context of a cycle the window cuts into
        steps = [step for step in steps if window[0] <= step[0] <= window[1]]
        steps += [(t, order, action) for t, order, action, cycle in context
                  if t <= window[1] and cycle.end > window[0] and cycle.start <= window[1]]
    else:
        steps += [(t, order, action) for t, order, action, _ in context]
    steps.sort(key=lambda step: (step[0], step[1]))
    say(f"writing {len(steps)} steps to {out}")
    with Recorder.to_file(out, domain=DOMAIN, episode=run.name, source=f"repick:{run.folder}", blueprint=layout) as rec:
        if urdf_path is not None:
            rec.set_time(run.t0, wall=None if run.wall_offset is None else run.t0 + run.wall_offset)
            rec.arm(urdf_path)
        for note in run.notes:
            rec.set_time(run.t0)
            rec.event(note, level="WARN")
        for t, _, action in steps:
            rec.set_time(t, wall=None if run.wall_offset is None else t + run.wall_offset)
            action(rec)
    if profile:
        doc = profile_doc(run, events)
        if doc is not None:
            out.with_name("profile.json").write_text(json.dumps(doc, indent=1))
    return out


def _profile_lanes(run: Run) -> list[tuple[float, str, str]]:
    """`profile.trace.json`'s lanes (profile_trace.lane_events) on this run's `t`, or none - a note says why when the file is there."""
    from data_recorder.adapters import profile_trace

    path = run.folder / profile_trace.PROFILE_FILE
    if not path.exists():
        return []
    if run.wall_offset is None:
        run.notes.append(f"profile: {path.name} not drawn - the run has no wall clock to put it on")
        return []
    try:
        return profile_trace.lane_events(path, run.wall_offset)
    except (OSError, ValueError, KeyError) as error:
        run.notes.append(f"profile: {path.name} not drawn - {error}")
        return []


def _log_hover(rec: Recorder, path: Path, camera: Mapping[str, Any] | None) -> None:
    """The hover's colour (JPEG) and depth, halved, and its cloud in base_link through the camera pose of record."""
    with np.load(path) as frame:
        colour = np.ascontiguousarray(frame["colour"][::HOVER_SCALE, ::HOVER_SCALE])
        depth = np.ascontiguousarray(frame["depth_m"][::HOVER_SCALE, ::HOVER_SCALE]).astype(np.float32)
    rec.image(CAMERA, _jpeg(colour))
    rec.depth(CAMERA, depth)
    if camera is None:
        return
    k, s = camera["intrinsics"], float(HOVER_SCALE)
    v, u = np.mgrid[0:depth.shape[0]:CLOUD_STRIDE, 0:depth.shape[1]:CLOUD_STRIDE]
    z = depth[v, u]
    ok = np.isfinite(z) & (z > 0.05)
    cam = np.column_stack([((u[ok] + 0.5) * s - 0.5 - k["ppx"]) / k["fx"] * z[ok], ((v[ok] + 0.5) * s - 0.5 - k["ppy"]) / k["fy"] * z[ok], z[ok]])
    pose = np.asarray(camera["T_base_camera"], dtype=float)
    rec.points(CAMERA, cam @ pose[:3, :3].T + pose[:3, 3], colour[v[ok], u[ok]])


# ── the profile: pick_loop_agent's own sppm-time-profile/1 ────────────────────


def _pick_loop_outputs() -> Any | None:
    if PICK_LOOP_AGENT.exists() and str(PICK_LOOP_AGENT) not in sys.path:
        sys.path.append(str(PICK_LOOP_AGENT))
    try:
        import importlib

        return importlib.import_module("pick_loop_agent.outputs")
    except ImportError:
        return None


def profile_doc(run: Run, events: Sequence[tuple[float, str, str, dict[str, Any]]] | None = None) -> dict[str, Any] | None:
    """``sppm-time-profile/1`` from pick_loop_agent's ``outputs.profile`` (its arm stages per attempt) on the plant clock, each
    attempt's claw / camera / planner / loop spans (its ``_spans``) added as ``parallel_stages``. None without the checkout."""
    outputs = _pick_loop_outputs()
    if outputs is None or not run.cycles:
        return None
    events = list(events if events is not None else lane_events(run))
    trace = SimpleNamespace(events=[SimpleNamespace(t_s=t, lane=lane, state=state, fields=f) for t, lane, state, f in events])
    picks = []
    for cycle in run.cycles:
        seconds = {k: float(v) for k, v in (cycle.session.get("seconds") or {}).items() if k in ("look_settle_s", "plan_s", "motion_s")}
        item = (cycle.session.get("item") or {}).get("label") or "item"
        picks.append({"t_start": cycle.start, "object_id": item, "class_id": item, "attempt": cycle.number, "outcome": cycle.outcome,
                      "stage_failed": cycle.row.get("stage_failed"), "bottleneck": max(seconds, key=seconds.get) if seconds else None})
    summary = {"sim_seconds": run.t_end, "robot": "fivebar_claw", "backend": "real", "mode": "repick", "seed": 0,
               "sppm": (run.summary.get("cycles") or {}).get("ppm_measured")}
    doc = outputs.profile(trace, SimpleNamespace(picks=picks), SimpleNamespace(busy_spans=[]), summary)
    row = doc["rows"][0]
    row.update(id=f"real-{run.name}", label=f"Real repick · {run.name}", clock="plant", world="real", source=str(run.folder))
    doc["producer"] = "data_recorder.adapters.repick (pick_loop_agent.outputs.profile)"
    windows = [(c.start, run.cycles[k + 1].start if k + 1 < len(run.cycles) else run.t_end) for k, c in enumerate(run.cycles)]
    for iteration, (start, stop) in zip(row["iterations"], windows, strict=True):
        extra = []
        for lane in ("claw", "camera", "planner", "loop"):
            for name, a, b in outputs._spans(trace.events, lane, run.t_end):
                lo, hi = max(a, start), min(b, stop)
                if hi > lo and name not in ("idle", "start", "end"):
                    extra.append({"name": name, "lane": lane, "start_s": round(lo - start, 6), "end_s": round(hi - start, 6),
                                  "seconds": round(hi - lo, 6)})
        iteration["stages"] = [s for s in iteration["stages"] if s["name"] != "idle"]
        iteration["parallel_stages"] = iteration.get("parallel_stages", []) + extra
    return doc
