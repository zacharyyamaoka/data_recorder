"""Adapter for the Sim to Real Agent's rack-run evidence JSONs (claw_jog, wrist_home_v1, wrist_bringup, wrist_burnin, wrist_ab).

The files differ in shape but not in what a row is, so ONE adapter walks the JSON and finds every list named `rows` whose items
have `q` (top level, `joints/<urdf joint or can id>/rows`, `claw/rows`, `park/<joint>/rows`, `legs/<i>/rows`, ...).

Board identity of a rows-list, first match wins:
  1. the `can_id` of the nearest ancestor dict below the root (`legs/<i>`, `joints/revolute_11`, `joints/16`),
  2. a numeric key on the path (`joints/14/rows`),
  3. a URDF joint name on the path (`park/revolute_11/rows`) looked up in the file's own `joints[<name>].can_id`, then in `homed`,
  4. `claw` is CAN 17 (homed revolute_5),
  5. the root's `can_id` (claw_jog keeps its rows at the top level).

Time of a row: `t_wall` (unix seconds) when it has one. Older runs only have a monotonic `t` / `t_mono` (a clock with no
epoch), so their wall time is derived from the file's mtime: `wall = mtime - (latest_monotonic_in_the_file - t)`, i.e. the last
row is taken to be written at the file's mtime. That is approximate to the time the run took to write its JSON (about a second),
and it is lost if the file is copied without its mtime; only `t_wall` is exact.

Board angle -> URDF joint uses the run's OWN per-joint `sign` / `zero_board_rad` / `joint_at_zero_rad` when it states them
(wrist_home_v1 does, under `joints/<name>`), else `bam-homed/1` (bam_live_viewer/docs/SEAM.md):
`joint_rad = sign * (board_rad - zero_board_rad) + joint_at_zero_rad`. `homed=None` means only the run's own mapping.
Two optional additions the producer may write (the Sim to Real Agent's wrist A->B runs):
  - top-level `moves: [{"index", "t_wall_start", "t_wall_end", "J", ...flat numeric metrics}]`: at each `t_wall_start` the stage lane
    gets `move <index> · J <J>`, an INFO event lists every flat numeric metric, and J is logged at `/metrics/J/<domain>`. When any
    move has a `t_wall_start`, these replace the per-row `phase` stages so the lane is not doubled; a `moves` list without
    `t_wall_start` is ignored and the phases are the lane.
  - `joints/<urdf joint>/sim_rows: [{"t_wall", "q", "qd"?, "tau"?}]` (URDF frame) lands as domain `sim`, so one plot overlays
    real.target, real and sim. `sim_board_rows` is the same in the board frame and is mapped with the joint's own sign / zero.
Parsed here from files only; never imports bam_rack_twin or bam_live_viewer.
"""

from __future__ import annotations

import json
import math
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from data_recorder import moteus
from data_recorder.recorder import Recorder

HOMED_SCHEMA = "bam-homed/1"
DEFAULT_HOMED = Path("/archive/datasets/bam_rig/full_arm/homed/latest.json")
CLAW_CAN_ID = 17

# row key -> device field; what the board reported
_MEASURED = {"q": "position", "qd": "velocity", "tau": "torque", "i_q": "i_q", "i_d": "i_d", "voltage": "voltage",
             "temp_c": "temp_c", "power_w": "power_w", "fault": "fault", "mode": "mode"}


@dataclass(frozen=True, slots=True)
class BoardMapping:
    """`joint_rad = sign * (board_rad - zero_board_rad) + joint_at_zero_rad`."""

    joint: str
    sign: float
    zero_board_rad: float
    joint_at_zero_rad: float

    def __call__(self, board_rad: float) -> float:
        return self.sign * (board_rad - self.zero_board_rad) + self.joint_at_zero_rad

    def to_board(self, joint_rad: float) -> float:
        return (joint_rad - self.joint_at_zero_rad) / self.sign + self.zero_board_rad


@dataclass(frozen=True, slots=True)
class Move:
    """One of the producer's moves: when it started and its flat numeric metrics (`J` among them)."""

    index: Any
    wall: float
    metrics: dict[str, float]


@dataclass(slots=True)
class RackRun:
    """One evidence file, parsed: every row with its board and wall time, in time order."""

    path: Path
    samples: list[tuple[float, int, dict[str, Any]]] = field(default_factory=list)  # (wall, can_id, row)
    mappings: dict[int, BoardMapping] = field(default_factory=dict)
    moves: list[Move] = field(default_factory=list)  # only those with a t_wall_start
    sim: list[tuple[float, str, float, float | None, float | None]] = field(default_factory=list)  # (wall, joint, q, qd, tau), URDF frame
    skipped: int = 0  # rows with no usable time, or in a rows-list with no board identity
    fivebar_pose: dict[str, Any] | None = None  # the run's own statement of the unpowered five-bar's pose (wrist_ab), if any
    # joints this run homes -> the wall time it homed each (None: tried and never homed); a joint not listed was not homed by this
    # run (already homed before it, or not a homing run at all). See `_homing`.
    homing: dict[str, float | None] = field(default_factory=dict)

    @property
    def first_wall(self) -> float | None:
        firsts = [*(s[0] for s in self.samples[:1]), *(m.wall for m in self.moves[:1]), *(s[0] for s in self.sim[:1])]
        return min(firsts) if firsts else None

    @property
    def joints(self) -> list[str]:
        return sorted({mapping.joint for mapping in self.mappings.values()})


def parse(path: str | Path, homed: str | Path | None = DEFAULT_HOMED) -> RackRun:
    path = Path(path)
    document = json.loads(path.read_text())
    run = RackRun(path)
    if isinstance(document, dict) and isinstance(document.get("fivebar_pose"), dict):
        run.fivebar_pose = document["fivebar_pose"]
    homed_by_can = _read_homed(homed)
    own_by_can, can_by_joint = _own_mappings(document)
    run.mappings = {**homed_by_can, **own_by_can}
    lists = list(_rows_lists(document))
    # WHY the latest monotonic stamp over the whole file, not per list: one process wrote one monotonic clock, and the
    # boards of one run overlap in time; a per-list offset would shuffle them against each other.
    latest_mono = max((_mono(row) for _, rows in lists for row in rows if "t_wall" not in row and _mono(row) is not None),
                      default=None)
    mtime = path.stat().st_mtime
    for trail, rows in lists:
        can_id = _board(trail, can_by_joint, homed_by_can)
        if can_id is None:
            run.skipped += len(rows)
            continue
        for row in rows:
            wall = _wall(row, mtime, latest_mono)
            if wall is None:
                run.skipped += 1
                continue
            run.samples.append((wall, can_id, row))
    run.samples.sort(key=lambda sample: sample[0])  # stable: ties keep the file's order
    run.moves = _moves(document)
    run.sim = _sim_rows(document, run)
    run.homing = _homing(document, mtime, latest_mono)
    return run


def log(rec: Recorder, run: RackRun) -> None:
    """Log a parsed run into `rec`: devices, mapped joints, tracking errors, the phase lane and fault edges."""
    phase: object = None
    # WHY the move/sim records are merged by wall time into the sample stream: the file is then written in time order, and
    # the recording's first wall (its t = 0) is the earliest thing in it, whichever list it came from.
    extras = sorted([(m.wall, 0, m) for m in run.moves] + [(s[0], 1, s) for s in run.sim], key=lambda e: (e[0], e[1]))
    pending = iter(extras)
    upcoming = next(pending, None)

    def flush(until: float) -> None:
        nonlocal upcoming
        while upcoming is not None and upcoming[0] <= until:
            if upcoming[1] == 0:
                _log_move(rec, upcoming[2])
            else:
                _log_sim(rec, upcoming[2])
            upcoming = next(pending, None)

    for wall, can_id, row in run.samples:
        flush(wall)
        device = f"can_{can_id}"
        with rec.at(wall=wall):
            if not run.moves and row.get("phase") is not None and row["phase"] != phase:
                phase = row["phase"]
                rec.stage(str(phase))
            mapping = run.mappings.get(can_id)
            # WHY two frames: wrist_ab rows (2026-11-13) carry q / q_ref / q_target ALREADY in the URDF joint frame and the board
            # angle as q_board; the older rack tools put the board angle in q. Mapping a joint-frame q again put revolute_14 at
            # 3.13 rad instead of 0.60 (measured on wrist_ab_194839). A row with q_board is joint-frame for everything else.
            joint_frame = row.get("q_board") is not None
            measured = {field_name: _number(row.get(key)) for key, field_name in _MEASURED.items()}
            if joint_frame:
                measured["position"] = _number(row.get("q_board"))
                if mapping is not None and measured.get("velocity") is not None:
                    measured["velocity"] = mapping.sign * measured["velocity"]
            # WHY split: 96-105 in an active mode are limiter flags, not faults (data_recorder/moteus.py); the Recorder logs a
            # fault's rising edge as ERROR and a limiter's as WARN.
            measured["fault"], measured["limit"] = moteus.split_fault(measured.get("fault"), measured.get("mode"))
            rec.device(device, **measured)
            # WHY command and target are different series: q_target is what the board was sent, q_ref the Ruckig reference
            # that command was meant to follow; a tracking error is measured against the reference when there is one.
            for kind, position_key, velocity_key in (("command", "q_target", "qd_target"), ("target", "q_ref", "qd_ref")):
                position, velocity = _number(row.get(position_key)), _number(row.get(velocity_key))
                if joint_frame:  # device series stay in the board frame: invert the run's own mapping, or skip
                    position = None if (position is None or mapping is None) else mapping.to_board(position)
                    velocity = None if (velocity is None or mapping is None) else mapping.sign * velocity
                rec.device(device, kind=kind, position=position, velocity=velocity)
            if joint_frame and mapping is not None:
                _log_joint(rec, mapping, row, joint_frame=True)
            elif mapping is not None:
                _log_joint(rec, mapping, row)
    flush(math.inf)


def convert(path: str | Path, out: str | Path | None = None, *, domain: str = "real",
            homed: str | Path | None = DEFAULT_HOMED) -> Path:
    """One evidence JSON -> one `.rrd` (default: beside the JSON). Returns the output path."""
    path = Path(path)
    out = Path(out) if out is not None else path.with_suffix(".rrd")
    run = parse(path, homed)
    with Recorder.to_file(out, domain=domain, episode=path.stem, source=f"rack-run:{path}") as rec:
        log(rec, run)
    return out


# ── moves and the sim's rows ───────────────────────────────────────────────────────────────────────────────


def _log_move(rec: Recorder, move: Move) -> None:
    metrics = move.metrics
    j = metrics.get("J")
    with rec.at(wall=move.wall):
        rec.stage(f"move {move.index}" if j is None else f"move {move.index} \u00b7 J {j:.3g}")
        rec.event(f"move {move.index}: " + " ".join(f"{name}={value:.4g}" for name, value in metrics.items()))
        rec.metric("J", j)


def _log_sim(rec: Recorder, sample: tuple[float, str, float, float | None, float | None]) -> None:
    wall, joint, q, qd, tau = sample
    with rec.at(wall=wall):
        rec.joints({joint: q}, velocities={joint: qd}, efforts={joint: tau}, domain="sim")


def _moves(document: Any) -> list[Move]:
    moves = []
    for item in document.get("moves") or [] if isinstance(document, dict) else []:
        wall = _number(item.get("t_wall_start")) if isinstance(item, dict) else None
        if wall is None:
            continue
        metrics = {key: number for key, value in item.items()
                   if key not in ("index", "t_wall_start", "t_wall_end") and (number := _number(value)) is not None}
        moves.append(Move(item.get("index", len(moves)), wall, metrics))
    return sorted(moves, key=lambda move: move.wall)


def _sim_rows(document: Any, run: RackRun) -> list[tuple[float, str, float, float | None, float | None]]:
    """`sim_rows` (URDF frame) and `sim_board_rows` (board frame, mapped like the real rows) under a joint's dict."""
    by_joint = {mapping.joint: mapping for mapping in run.mappings.values()}
    samples = []
    for key, node in _dicts(document):
        for rows_key, board_frame in (("sim_rows", False), ("sim_board_rows", True)):
            rows = node.get(rows_key)
            if not isinstance(rows, list):
                continue
            joint = node.get("joint") if isinstance(node.get("joint"), str) else key
            can_id = _can_id(node.get("can_id"))
            mapping = run.mappings.get(can_id) if can_id is not None else None
            mapping = mapping if mapping is not None and mapping.joint == joint else by_joint.get(joint)
            if board_frame and mapping is None:
                run.skipped += len(rows)  # a board angle with no sign/zero to turn it into the joint's
                continue
            for row in rows:
                wall, q = (_number(row.get("t_wall")), _number(row.get("q"))) if isinstance(row, dict) else (None, None)
                if wall is None or q is None:
                    run.skipped += 1
                    continue
                qd, tau = _number(row.get("qd")), _number(row.get("tau"))
                if board_frame:
                    sign = mapping.sign  # type: ignore[union-attr]
                    q, qd, tau = mapping(q), None if qd is None else sign * qd, None if tau is None else sign * tau  # type: ignore[misc]
                samples.append((wall, str(joint), q, qd, tau))
    return sorted(samples, key=lambda sample: sample[0])


def _homing(document: Any, mtime: float, latest_mono: float | None) -> dict[str, float | None]:
    """joint -> the wall time this run homed it, for every `joints/<joint>` entry that is a homing step (None: never homed).

    WHY the end of the seek (wrist_home_v1, bam_rack_twin/hardware/wrist_home_v1.py run_home): a joint's zero is assigned from the
    stop its seek stalled on (`zero = found.q_board - stop`) the moment `jog.seek` returns, before the back-off and the move to 0, so
    the joint is homed at its last `seek*` row. First match wins:
      1. an explicit `homed_t_wall` (unix s) on the entry, for a producer that states it (the coming full-arm homing may);
      2. the first of its rows with `homed: true`;
      3. `homed: true` with a `seek` record: the last row whose phase starts with "seek" (else its last row);
    an entry with a `seek` (or `homed: false`) and none of the above was tried and never homed. An entry with neither (wrist_ab's
    sign/zero entries, a bam-homed map) is not a homing step, so its joint is not listed."""
    homing: dict[str, float | None] = {}
    joints = document.get("joints") if isinstance(document, dict) else None
    for key, entry in (joints or {}).items() if isinstance(joints, dict) else ():
        if not isinstance(entry, dict):
            continue
        joint = entry.get("joint") if isinstance(entry.get("joint"), str) else key
        if not isinstance(joint, str) or not joint.startswith("revolute_"):
            continue
        rows = [row for row in entry.get("rows") or [] if isinstance(row, dict)]
        explicit = _number(entry.get("homed_t_wall"))
        flagged = next((row for row in rows if row.get("homed") is True), None)
        if explicit is not None:
            homing[joint] = explicit
        elif flagged is not None:
            homing[joint] = _wall(flagged, mtime, latest_mono)
        elif "seek" in entry or ("homed" in entry and "rows" in entry):
            if entry.get("homed") is not True:
                homing[joint] = None
                continue
            seeks = [row for row in rows if str(row.get("phase", "")).startswith("seek")]
            last = (seeks or rows or [None])[-1]
            homing[joint] = None if last is None else _wall(last, mtime, latest_mono)
    return homing


# ── the board -> URDF joint ───────────────────────────────────────────────────────────────────────────────


def joint_angle(row: dict[str, Any], mapping: BoardMapping | None, key: str = "q") -> float | None:
    """The URDF joint angle (rad) a row means, for every consumer (plots and the 3D arm).

    WHY one function: a row with `q_board` (wrist_ab) already carries q in the joint frame; older rack rows carry the board angle
    in q. The 3D arm once applied the board->joint map to a joint-frame q and drew W2 145 deg off while the plots were right
    (Zach, 2026-11-13: "the 3D model doesn't match the real arm")."""
    value = _number(row.get(key))
    if value is None:
        return None
    if row.get("q_board") is not None:
        return value
    return None if mapping is None else mapping(value)


def _log_joint(rec: Recorder, mapping: BoardMapping, row: dict[str, Any], *, joint_frame: bool = False) -> None:
    """`joint_frame`: the row's q / q_ref / q_target / rates / tau are already URDF-joint values (wrist_ab), so log them as-is."""
    joint = mapping.joint
    sign = 1.0 if joint_frame else mapping.sign
    if joint_frame:
        mapping = BoardMapping(joint, 1.0, 0.0, 0.0)  # identity
    q, qd, tau = _number(row.get("q")), _number(row.get("qd")), _number(row.get("tau"))
    measured = None if q is None else mapping(q)
    rec.joints({joint: measured}, velocities={joint: None if qd is None else sign * qd},
               efforts={joint: None if tau is None else sign * tau})
    reference = None
    for kind, position_key, velocity_key in (("target", "q_ref", "qd_ref"), ("command", "q_target", "qd_target")):
        board, board_rate = _number(row.get(position_key)), _number(row.get(velocity_key))
        mapped = None if board is None else mapping(board)
        rec.joints({joint: mapped}, kind=kind, velocities={joint: None if board_rate is None else sign * board_rate})
        if reference is None:
            reference = mapped
    if reference is not None and measured is not None:
        rec.joints(tracking_errors={joint: reference - measured})


def _own_mappings(document: Any) -> tuple[dict[int, BoardMapping], dict[str, int]]:
    """The run's own `sign`/`zero_board_rad`/`joint_at_zero_rad` per CAN id, and every `<joint name> -> can_id` it states."""
    mappings: dict[int, BoardMapping] = {}
    can_by_joint: dict[str, int] = {}
    for key, node in _dicts(document):
        can_id = _can_id(node.get("can_id"))
        joint = node.get("joint") if isinstance(node.get("joint"), str) else (key if isinstance(key, str) and key.startswith("revolute_") else None)
        if can_id is None or joint is None:
            continue
        can_by_joint.setdefault(joint, can_id)
        sign, zero, at_zero = _number(node.get("sign")), _number(node.get("zero_board_rad")), _number(node.get("joint_at_zero_rad"))
        if sign is not None and zero is not None and at_zero is not None:
            mappings[can_id] = BoardMapping(joint, sign, zero, at_zero)
    return mappings, can_by_joint


def _read_homed(homed: str | Path | None) -> dict[int, BoardMapping]:
    if homed is None:
        return {}
    path = Path(homed)
    if not path.exists() and path == DEFAULT_HOMED:
        return {}  # the default lives under /archive; another machine simply has no mapping to apply
    document = json.loads(path.read_text())
    if not isinstance(document, dict) or document.get("schema") != HOMED_SCHEMA:
        raise ValueError(f"{path} is not a {HOMED_SCHEMA} file")
    mappings: dict[int, BoardMapping] = {}
    for joint, entry in (document.get("joints") or {}).items():
        if not isinstance(entry, dict):
            continue
        can_id = _can_id(entry.get("can_id"))
        sign, zero, at_zero = _number(entry.get("sign")), _number(entry.get("zero_board_rad")), _number(entry.get("joint_at_zero_rad"))
        if can_id is not None and sign is not None and zero is not None and at_zero is not None:
            mappings[can_id] = BoardMapping(joint, sign, zero, at_zero)
    return mappings


# ── finding the rows ──────────────────────────────────────────────────────────────────────────────────────


def _rows_lists(node: Any, trail: tuple[Any, ...] = ()) -> Iterator[tuple[tuple[Any, ...], list[dict[str, Any]]]]:
    """Every `rows` list of dicts that have `q`, with the trail of (key, dict) pairs from the root down to its owner."""
    if isinstance(node, dict):
        here = (*trail, node)
        for key, value in node.items():
            if key == "rows" and isinstance(value, list) and value and isinstance(value[0], dict) and "q" in value[0]:
                yield here, value
            else:
                yield from _rows_lists(value, (*here, key))
    elif isinstance(node, list):
        for index, value in enumerate(node):
            yield from _rows_lists(value, (*trail, index))


def _dicts(node: Any, key: Any = None) -> Iterator[tuple[Any, dict[str, Any]]]:
    if isinstance(node, dict):
        yield key, node
        for child_key, value in node.items():
            yield from _dicts(value, child_key)
    elif isinstance(node, list):
        for index, value in enumerate(node):
            yield from _dicts(value, index)


def _board(trail: tuple[Any, ...], can_by_joint: dict[str, int], homed_by_can: dict[int, BoardMapping]) -> int | None:
    owners = [node for node in trail if isinstance(node, dict)]
    keys = [node for node in trail if not isinstance(node, dict)]
    for owner in reversed(owners[1:]):  # nearest first, the root last
        can_id = _can_id(owner.get("can_id"))
        if can_id is not None:
            return can_id
    for key in reversed(keys):
        if isinstance(key, str) and key.isdigit():
            return int(key)
    homed_can = {mapping.joint: can for can, mapping in homed_by_can.items()}
    for key in reversed(keys):
        if isinstance(key, str) and key.startswith("revolute_"):
            can_id = can_by_joint.get(key, homed_can.get(key))
            if can_id is not None:
                return can_id
    if "claw" in keys:
        return CLAW_CAN_ID
    return _can_id(owners[0].get("can_id")) if owners else None


def _wall(row: dict[str, Any], mtime: float, latest_mono: float | None) -> float | None:
    wall = _number(row.get("t_wall"))
    if wall is not None:
        return wall
    mono = _mono(row)
    if mono is None or latest_mono is None:
        return None
    return mtime - (latest_mono - mono)


def _mono(row: dict[str, Any]) -> float | None:
    mono = _number(row.get("t_mono"))
    return mono if mono is not None else _number(row.get("t"))


def _can_id(value: Any) -> int | None:
    number = _number(value)
    return None if number is None or isinstance(value, bool) else int(number)


def _number(value: Any) -> float | None:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None
