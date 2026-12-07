"""Is the real arm's 20 ms control loop being blocked? One small record per session, kept as a trend, graded per gate.

    python -m data_recorder.control_cycle --dest /archive/datasets/bam_rig/minipc        # record every pulled session not yet kept
    python -m data_recorder.control_cycle --session 20261207T185733Z                     # one session's record and verdict

Functional core (numpy only, no file, no clock):
    measure(tick_times_s, exchange_s, tick_ms)         -> ControlCycle   one session's tick period, late ticks, USB round trip
    measure_board_timeline(trace, columns, tick_ms)    -> ControlCycle   the same from board_timeline.npz's arrays
    combine(cycles)                                    -> ControlCycle   a day of sessions as one record (see its WHY)
    grade(cycle, gates)                                -> Verdict        green / yellow / red per gate, the worst overall
    sentence(cycle, verdict)                           -> str            "control loop: 2.3 % of ticks late (>25 ms), ..."

I/O shell: `record_session(folder)` reads a pulled session folder; `update(dest)` appends every finished session not yet in
`<dest>/control_cycle.jsonl` (append-only, one row per session, idempotent: a re-pull or a second run adds nothing) and, for
a session that ended within `EMIT_WITHIN_S`, sends one coded event `control.jitter` (INFO green, WARN yellow or no data,
ERROR red) through the recorder's tap seam, so trigger rules can act on it. box_pull.py calls `update` after every pull.

What a session's numbers are made of (board_timeline.npz, written by the arm's pick loop with summary.json at session end):
  - `t_s`: the time of each control tick (s, session-relative). Tick period = the difference of consecutive ticks.
  - `exchange_s`: that tick's CAN round trip through the fdcanusb (USB), s.
  - tick_ms: pick_loop.json `exchange_budget.tick_ms` (20.0), else TICK_MS_FALLBACK.

WHY (Zach, 2026-12-07): "being able to monitor jitter, etc on the control cycle so we know if its being blocked ... monitoring
a good control cycle should 100% be a diagnostic thing that is being tracked."
"""

from __future__ import annotations

import argparse
import dataclasses
import fcntl
import json
import math
import re
import sys
import time
from collections.abc import Callable, Iterable, Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np

from data_recorder.config import ControlCycleConfig

SCHEMA = "data-recorder/control-cycle/1"
TREND_FILE = "control_cycle.jsonl"
EVENT_CODE = "control.jitter"
TICK_MS_FALLBACK = 20.0
FINAL_AFTER_S = 2 * 3600.0  # box_pull.FINAL_AFTER_S: a session this old without its timeline never gets one
EMIT_WITHIN_S = 15 * 60.0   # WHY: a backfill or a first run over old sessions must not fire hundreds of events (and dumps)
SESSION_DIR = re.compile(r"^pick_loop_[a-z0-9_]*_real_(\d{8}T\d{6}Z)$")
LEVELS = ("green", "yellow", "red")
EVENT_LEVEL = {"green": "INFO", "yellow": "WARN", "unknown": "WARN", "red": "ERROR"}
VERDICT_WORDS = {"green": "normal", "yellow": "degraded", "red": "BLOCKED", "unknown": "no control data"}


# ── the functional core ────────────────────────────────────────────────────────────────────────────────────────────


@dataclasses.dataclass(frozen=True)
class ControlCycle:
    """One session's (or a day's) control-cycle health. Every `_ms` is milliseconds; None = not measured."""

    tick_ms: float
    ticks: int
    late_threshold_ms: float
    tick_period_p50_ms: float | None = None
    tick_period_p99_ms: float | None = None
    tick_period_p999_ms: float | None = None
    tick_period_max_ms: float | None = None
    late_ticks: int = 0
    late_fraction: float | None = None      # late tick periods / tick periods
    longest_late_run: int = 0               # the most consecutive late tick periods
    exchange_p50_ms: float | None = None
    exchange_p99_ms: float | None = None
    exchange_p999_ms: float | None = None
    exchange_max_ms: float | None = None
    measured: bool = False                  # False: too few ticks (or no timeline) - never read as healthy
    note: str = ""                          # why it is not measured, or what was assumed
    sessions: int = 1                       # >1 for `combine`

    @property
    def late_percent(self) -> float | None:
        return None if self.late_fraction is None else 100.0 * self.late_fraction


def _percentiles(values_ms: np.ndarray) -> tuple[float, float, float, float] | tuple[None, None, None, None]:
    if values_ms.size == 0:
        return None, None, None, None
    p50, p99, p999 = np.percentile(values_ms, [50.0, 99.0, 99.9])
    return float(p50), float(p99), float(p999), float(values_ms.max())


def longest_run(flags: np.ndarray) -> int:
    """The longest run of consecutive True values."""
    longest = current = 0
    for flag in flags.tolist():
        current = current + 1 if flag else 0
        longest = max(longest, current)
    return longest


def measure(tick_times_s: Sequence[float] | np.ndarray, exchange_s: Sequence[float] | np.ndarray | None, tick_ms: float, *,
            late_factor: float = 1.25, min_ticks: int = 50, note: str = "") -> ControlCycle:
    """One session's control-cycle record from the time of each tick (s) and each tick's CAN round trip (s, or None)."""
    tick_times = np.asarray(tick_times_s, dtype=float)
    tick_times = tick_times[np.isfinite(tick_times)]
    late_threshold_ms = late_factor * tick_ms
    ticks = int(tick_times.size)
    if ticks < max(2, min_ticks):
        why = f"only {ticks} ticks (fewer than {min_ticks})"
        return ControlCycle(tick_ms, ticks, late_threshold_ms, measured=False, note="; ".join(p for p in (why, note) if p))
    periods_ms = np.diff(tick_times) * 1000.0
    late = periods_ms > late_threshold_ms
    p50, p99, p999, worst = _percentiles(periods_ms)
    exchange_ms = np.asarray(exchange_s if exchange_s is not None else [], dtype=float) * 1000.0
    exchange_ms = exchange_ms[np.isfinite(exchange_ms)]
    e50, e99, e999, emax = _percentiles(exchange_ms)
    if exchange_s is None:
        note = "; ".join(p for p in ("no exchange_s column", note) if p)
    return ControlCycle(tick_ms, ticks, late_threshold_ms, p50, p99, p999, worst, int(late.sum()), float(late.mean()),
                        longest_run(late), e50, e99, e999, emax, measured=True, note=note)


def measure_board_timeline(trace: np.ndarray, columns: Sequence[str], tick_ms: float, **options: Any) -> ControlCycle:
    """`measure` on board_timeline.npz's `trace` (N x columns) and `columns` (`t_s`, ..., `exchange_s`)."""
    names = [str(name) for name in columns]
    trace = np.asarray(trace, dtype=float).reshape(-1, len(names)) if names else np.empty((0, 0))
    if "t_s" not in names:
        return measure([], None, tick_ms, note="no t_s column", **{k: v for k, v in options.items() if k != "note"})
    exchange = trace[:, names.index("exchange_s")] if "exchange_s" in names else None
    return measure(trace[:, names.index("t_s")], exchange, tick_ms, **options)


def combine(cycles: Iterable[ControlCycle]) -> ControlCycle:
    """Many sessions as one record. Ticks, late ticks and the late fraction are pooled exactly; maxima are the worst session's.
    WHY the percentiles are the MEDIAN session's: a session record keeps percentiles, not every tick, and the median session
    is what a normal session looks like today; the worst sessions are listed beside it (`robot-view --today`)."""
    measured = [cycle for cycle in cycles if cycle.measured]
    if not measured:
        return ControlCycle(TICK_MS_FALLBACK, 0, 1.25 * TICK_MS_FALLBACK, measured=False, note="no measured session", sessions=0)

    def median(field: str) -> float | None:
        values = [getattr(cycle, field) for cycle in measured if getattr(cycle, field) is not None]
        return float(np.median(values)) if values else None

    def worst(field: str) -> float | None:
        values = [getattr(cycle, field) for cycle in measured if getattr(cycle, field) is not None]
        return float(max(values)) if values else None

    periods = sum(max(cycle.ticks - 1, 0) for cycle in measured)
    late = sum(cycle.late_ticks for cycle in measured)
    first = measured[0]
    return ControlCycle(first.tick_ms, sum(cycle.ticks for cycle in measured), first.late_threshold_ms,
                        median("tick_period_p50_ms"), median("tick_period_p99_ms"), median("tick_period_p999_ms"),
                        worst("tick_period_max_ms"), late, late / periods if periods else None,
                        max(cycle.longest_late_run for cycle in measured),
                        median("exchange_p50_ms"), median("exchange_p99_ms"), median("exchange_p999_ms"), worst("exchange_max_ms"),
                        measured=True, sessions=len(measured))


@dataclasses.dataclass(frozen=True)
class Gate:
    name: str            # late_ticks | tick_tail | usb_round_trip
    words: str           # what it measures, in plain words
    value: float | None
    unit: str
    yellow_above: float
    red_above: float
    level: str           # green | yellow | red | unknown


@dataclasses.dataclass(frozen=True)
class Verdict:
    level: str           # the worst gate's: green | yellow | red | unknown (not measured: never green)
    gates: tuple[Gate, ...]

    @property
    def event_level(self) -> str:
        return EVENT_LEVEL[self.level]

    @property
    def words(self) -> str:
        return VERDICT_WORDS[self.level]


def _level(value: float | None, yellow_above: float, red_above: float) -> str:
    if value is None or not math.isfinite(value):
        return "unknown"
    return "red" if value > red_above else "yellow" if value > yellow_above else "green"


def grade(cycle: ControlCycle, gates: ControlCycleConfig = ControlCycleConfig()) -> Verdict:
    """Green / yellow / red per gate (the rig TOML's `[control_cycle]`), and the worst of them. A record that is not measured is
    `unknown` on every gate and overall: an empty or short session never reads as healthy."""
    rows = (
        Gate("late_ticks", f"ticks late (>{cycle.late_threshold_ms:g} ms)", cycle.late_percent, "%",
             gates.yellow_late_percent, gates.red_late_percent, "unknown"),
        Gate("tick_tail", "tick period p99.9", cycle.tick_period_p999_ms, "ms", gates.yellow_tick_p999_ms, gates.red_tick_p999_ms,
             "unknown"),
        Gate("usb_round_trip", "USB round trip p99", cycle.exchange_p99_ms, "ms", gates.yellow_exchange_p99_ms,
             gates.red_exchange_p99_ms, "unknown"),
    )
    graded = tuple(dataclasses.replace(gate, level=_level(gate.value, gate.yellow_above, gate.red_above) if cycle.measured
                                       else "unknown") for gate in rows)
    if not cycle.measured:
        return Verdict("unknown", graded)
    known = [gate.level for gate in graded if gate.level != "unknown"]
    level = max(known, key=LEVELS.index) if known else "unknown"
    return Verdict(level, graded)


def _ms(value: float | None) -> str:
    return "?" if value is None else f"{value:.0f}" if value >= 20 else f"{value:.1f}"


def sentence(cycle: ControlCycle, verdict: Verdict) -> str:
    """One plain-English line: `control loop: 2.3 % of ticks late (>25 ms), p99.9 46 ms; USB round trip p99 7.8 ms - normal`."""
    if not cycle.measured:
        return f"control loop: no control data ({cycle.note or 'not measured'}) - not known to be healthy [{EVENT_CODE}: unknown]"
    flagged = [gate.words for gate in verdict.gates if gate.level in ("yellow", "red")]
    why = f" ({', '.join(flagged)})" if flagged else ""
    run = f", longest late run {cycle.longest_late_run} ticks" if cycle.longest_late_run > 1 else ""
    return (f"control loop: {cycle.late_percent:.1f} % of ticks late (>{cycle.late_threshold_ms:g} ms), "
            f"p99.9 {_ms(cycle.tick_period_p999_ms)} ms, worst {_ms(cycle.tick_period_max_ms)} ms{run}; "
            f"USB round trip p99 {_ms(cycle.exchange_p99_ms)} ms - {verdict.words}{why} [{EVENT_CODE}: {verdict.level}]")


# ── the I/O shell: one pulled session folder, the trend file, the coded event ─────────────────────────────────────────


def tick_ms_of(folder: Path) -> tuple[float, str]:
    """pick_loop.json `exchange_budget.tick_ms`, else TICK_MS_FALLBACK with a note saying so."""
    try:
        value = float(json.loads((folder / "pick_loop.json").read_text())["exchange_budget"]["tick_ms"])
        if value > 0 and math.isfinite(value):
            return value, ""
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return TICK_MS_FALLBACK, f"tick_ms not in pick_loop.json, assumed {TICK_MS_FALLBACK:g}"


def record_session(folder: Path | str, gates: ControlCycleConfig = ControlCycleConfig()) -> ControlCycle:
    """A pulled session folder's record (board_timeline.npz + pick_loop.json). A missing or unreadable timeline is not measured."""
    folder = Path(folder)
    tick_ms, note = tick_ms_of(folder)
    options = {"late_factor": gates.late_factor, "min_ticks": gates.min_ticks}
    try:
        with np.load(folder / "board_timeline.npz", allow_pickle=False) as timeline:
            trace, columns = timeline["trace"], [str(name) for name in timeline["columns"]]
    except (OSError, ValueError, KeyError) as error:
        return measure([], None, tick_ms, note="; ".join(p for p in (f"no board_timeline.npz ({type(error).__name__})", note) if p),
                       **options)
    return measure_board_timeline(trace, columns, tick_ms, note=note, **options)


def session_start(name: str) -> float | None:
    from data_recorder.box_sessions import stamp_time

    match = SESSION_DIR.match(name)
    return stamp_time(match.group(1)) if match else None


def session_end(folder: Path) -> float | None:
    """When the loop wrote its session-end files (rsync keeps the box's mtimes)."""
    times = []
    for name in ("board_timeline.npz", "summary.json", "pick_loop.json", "attempts.jsonl"):
        try:
            times.append((folder / name).stat().st_mtime)
        except OSError:
            continue
    return max(times) if times else None


def finished(folder: Path, now: float) -> bool:
    """The session wrote its end files (board_timeline.npz with summary.json), or it is too old to ever write them."""
    if (folder / "board_timeline.npz").exists() and (folder / "summary.json").exists():
        return True
    start = session_start(folder.name)
    return start is not None and now - start > FINAL_AFTER_S


def row_of(name: str, cycle: ControlCycle, start: float | None, end: float | None, now: float) -> dict[str, Any]:
    return {"schema": SCHEMA, "session": name, "start": start, "end": end, "recorded": now, **dataclasses.asdict(cycle)}


def cycle_of(row: Mapping[str, Any]) -> ControlCycle:
    return ControlCycle(**{field.name: row[field.name] for field in dataclasses.fields(ControlCycle) if field.name in row})


def read_trend(dest: Path | str) -> dict[str, dict[str, Any]]:
    """`<dest>/control_cycle.jsonl` by session name (the first row of a name wins; a torn last line is skipped)."""
    rows: dict[str, dict[str, Any]] = {}
    try:
        lines = (Path(dest) / TREND_FILE).read_text().splitlines()
    except OSError:
        return rows
    for line in lines:
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if isinstance(row, dict) and row.get("schema") == SCHEMA and row.get("session"):
            rows.setdefault(str(row["session"]), row)
    return rows


Emitter = Callable[[str, str, str, float | None, dict[str, Any]], None]  # (code, text, level, wall, args)


def tap_emitter(port: int = 47800, source: str = "control_cycle") -> Emitter:
    """The recorder's tap seam (`data_recorder.tap`): one fire-and-forget datagram per event, never raises."""
    from data_recorder.tap import Publisher

    publisher = Publisher(port)

    def send(code: str, text: str, level: str, wall: float | None, args: dict[str, Any]) -> None:
        publisher.emit(code, text, level, source, wall=wall, **args)

    return send


def event_args(name: str, cycle: ControlCycle, verdict: Verdict) -> dict[str, Any]:
    def rounded(value: float | None) -> Any:
        return None if value is None else round(value, 2)

    return {"session": name, "verdict": verdict.level, "ticks": cycle.ticks, "late_percent": rounded(cycle.late_percent),
            "longest_late_run": cycle.longest_late_run, "tick_p999_ms": rounded(cycle.tick_period_p999_ms),
            "tick_max_ms": rounded(cycle.tick_period_max_ms), "exchange_p99_ms": rounded(cycle.exchange_p99_ms),
            "exchange_max_ms": rounded(cycle.exchange_max_ms)}


def update(dest: Path | str, *, gates: ControlCycleConfig | None = None, emit: Emitter | None = None, now: float | None = None,
           emit_within_s: float = EMIT_WITHIN_S) -> list[dict[str, Any]]:
    """Append a row for every finished session under `<dest>/runs/` not yet in the trend; the rows added. With `emit`, a
    session that ended within `emit_within_s` of `now` also sends its `control.jitter` event (one per session: only the run
    that appends its row sends it)."""
    dest = Path(dest)
    gates = gates or gates_for(dest)
    now = time.time() if now is None else now
    runs = dest / "runs"
    if not runs.is_dir():
        return []
    added: list[dict[str, Any]] = []
    with (dest / ".control_cycle.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)  # WHY: the pull timer and a manual backfill must not both append one session
        known = read_trend(dest)
        names = sorted(path.name for path in runs.iterdir() if path.is_dir() and SESSION_DIR.match(path.name))
        for name in names:
            folder = runs / name
            if name in known or not finished(folder, now):
                continue
            cycle = record_session(folder, gates)
            row = row_of(name, cycle, session_start(name), session_end(folder), now)
            with (dest / TREND_FILE).open("a") as handle:
                handle.write(json.dumps(row) + "\n")
            added.append(row)
            end = row["end"] or row["start"]
            if emit is not None and end is not None and now - end <= emit_within_s:
                verdict = grade(cycle, gates)
                emit(EVENT_CODE, sentence(cycle, verdict), verdict.event_level, end, event_args(name, cycle, verdict))
    return added


def gates_for(dest: Path | str) -> ControlCycleConfig:
    """The `[control_cycle]` gates of the rig whose recorder folder is `dest` (catalog.ROBOTS), else the defaults."""
    from data_recorder import catalog
    from data_recorder.config import ConfigError, load_config

    dest = Path(dest).resolve()
    for robot in catalog.ROBOTS:
        if robot.rig and any(source.dir.resolve() == dest for source in robot.recorders):
            try:
                return load_config(robot.rig).control_cycle
            except (OSError, ConfigError):
                break
    return ControlCycleConfig()


def session_record(folder: Path | str, gates: ControlCycleConfig | None = None) -> ControlCycle:
    """A session's kept row from the trend beside its `runs/`, else measured now (nothing is written)."""
    folder = Path(folder)
    row = read_trend(folder.parent.parent).get(folder.name)
    return cycle_of(row) if row else record_session(folder, gates or ControlCycleConfig())


def describe(name: str, cycle: ControlCycle, gates: ControlCycleConfig) -> str:
    """A session's record, multi-line: the sentence, then each gate with its bands."""
    verdict = grade(cycle, gates)
    lines = [sentence(cycle, verdict)]
    for gate in verdict.gates:
        value = "?" if gate.value is None else f"{gate.value:.2f} {gate.unit}"
        lines.append(f"    {gate.level:7} {gate.words:28} {value:>10}   (yellow > {gate.yellow_above:g}, red > {gate.red_above:g} {gate.unit})")
    if cycle.measured:
        lines.append(f"    {cycle.ticks} ticks at {cycle.tick_ms:g} ms; tick period p50 {_ms(cycle.tick_period_p50_ms)} / p99 "
                     f"{_ms(cycle.tick_period_p99_ms)} ms, {cycle.late_ticks} late; USB round trip p50 {_ms(cycle.exchange_p50_ms)} / "
                     f"p99.9 {_ms(cycle.exchange_p999_ms)} / max {_ms(cycle.exchange_max_ms)} ms" + (f"; {cycle.note}" if cycle.note else ""))
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m data_recorder.control_cycle", description=__doc__.split("\n\n")[0])
    parser.add_argument("--dest", default="/archive/datasets/bam_rig/minipc")
    parser.add_argument("--session", help="print one session's record (folder name, its UTC stamp or a unique part); writes nothing")
    parser.add_argument("--emit", action="store_true", help=f"send control.jitter for sessions that ended in the last {EMIT_WITHIN_S / 60:.0f} min "
                                                            "(box_pull does this; a backfill does not)")
    args = parser.parse_args(argv)
    dest = Path(args.dest)
    gates = gates_for(dest)
    if args.session:
        matches = sorted(path for path in (dest / "runs").glob(f"*{args.session}*") if path.is_dir())
        if len(matches) != 1:
            print(f"control_cycle: {len(matches)} sessions match {args.session!r}", file=sys.stderr)
            return 1
        print(describe(matches[0].name, session_record(matches[0], gates), gates))
        return 0
    added = update(dest, gates=gates, emit=tap_emitter() if args.emit else None)
    counts: dict[str, int] = {}
    for row in added:
        level = grade(cycle_of(row), gates).level
        counts[level] = counts.get(level, 0) + 1
    print(f"control_cycle: {len(added)} sessions recorded into {dest / TREND_FILE}"
          + (f" ({', '.join(f'{n} {level}' for level, n in sorted(counts.items()))})" if counts else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
