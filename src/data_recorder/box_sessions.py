"""The arm mini PC's real sessions as the catalog sees them: one `Session` per pulled `runs/<session>/` folder, with its outcome
as coded moments, plus the arm container's phase log. Stdlib only (catalog and `robot-view --today` import it without rerun).

    sessions(Path("/archive/datasets/bam_rig/minipc"))     every pulled session, oldest first (cached by its files' mtimes)
    read_arm_log(dest / "arm_log")                          the container's "session N: <phase>" lines as Phase rows
    session_moments(session)                                start, the dominant refusal, attempts, the end (rc), as Moments' fields

What a session's outcome is made of (each from the file that owns it; a missing file is a missing fact, never a guess):
  - start: the folder's UTC stamp (the loop names it when the session's planning starts; the container log agrees to the second);
  - end and rc: the container log's `session N: rc <rc> (<folder>)` line; without it, the newest of its files' mtimes and rc unknown;
  - attempts, successes, result: summary.json (`bam-rack-twin/pick-loop-v1-summary`);
  - why nothing was picked: each look's `[repick look] NOTHING ADMISSIBLE ...` line in <session>.log, reduced to the reason its
    first candidate gave (TOO_WIDE, TOP_OUT_OF_REACH, OWN_TOP, ...); without the log, the same text in attempts.jsonl's `empty`
    rows.

WHY (2026-12-07): ~410 of 443 sessions that day ended with 0 attempts, every look NOTHING ADMISSIBLE on one item, rc 1, a
restart every ~2 min - visible only to someone who SSHed in and grepped. These are the facts that make it visible at a glance.
"""

from __future__ import annotations

import collections
import dataclasses
import json
import os
import re
from collections.abc import Iterable, Mapping
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

SESSION_DIR = re.compile(r"^pick_loop_[a-z0-9_]*_real_(\d{8}T\d{6}Z)$")
ARM_LINE = re.compile(r"^(?P<stamp>\S+Z) arm\[(?P<mode>[^\]]+)\] session (?P<number>\d+): (?P<text>.*)$")
DEVICES = re.compile(r"\s+devices=\{.*?\}(?=\s*(\{|$))")
RC = re.compile(r"^rc (?P<rc>-?\d+) \((?P<path>[^)]*)\)")
OUT = re.compile(r'\{"out":\s*"(?P<path>[^"]+)"\}')
LOOK = re.compile(r"^\[repick look\] (?P<text>.*)$")
NOTHING = "NOTHING ADMISSIBLE"
# the first candidate's reason: "#1 at (-0.061, -0.120): the sighting: TOO_WIDE: ..." or "#1 at (...): OWN_TOP: ..."
FIRST_REASON = re.compile(r"#1 at \([^)]*\):\s*(?:the sighting:\s*)?(?P<reason>[^:;]+)")
CODE = re.compile(r"^[A-Z][A-Z0-9_]{2,}$")
# reasons the planner words without a code: a code of our own (plain words stay in `REASON_WORDS`)
UNCODED = (("pads on the object", "PADS_ON_OBJECT"), ("no yaw / family solves", "NO_SOLUTION"), ("over every yaw", "J1_RANGE"),
           ("does not reach", "OUT_OF_REACH"))
REASON_WORDS = {
    "TOO_WIDE": "item wider than the open jaws",
    "TOP_OUT_OF_REACH": "item's top out of reach",
    "OWN_TOP": "item too flat (its top at the pads)",
    "PADS_ON_OBJECT": "the open pads would land on the item",
    "CLAW_CLOSED_ON_AIR": "the claw closed on air",
    "NO_SOLUTION": "no arm pose reaches the grasp",
    "J1_RANGE": "outside J1's pan range",
    "OUT_OF_REACH": "out of reach",
    "NOTHING_SEEN": "no item seen",
}
CACHE_SCHEMA = 3
FAILURE = re.compile(r" - (?P<words>[^(]+?)\s*(\(|$)")  # "grasp: full close: the claw stopped at 7.0 mm - claw/closed on air (jaw ..."


@dataclasses.dataclass(frozen=True)
class Phase:
    """One `session N: <text>` line of the arm container's log."""

    t: float
    number: int
    kind: str  # planning | seed | memory | hold | rc | other
    text: str
    folder: str | None = None  # the session folder's name, on `hold` (its out) and `rc` lines
    rc: int | None = None


@dataclasses.dataclass(frozen=True)
class Session:
    name: str
    path: str
    start: float
    end: float
    number: int | None
    rc: int | None
    attempts: int | None
    successes: int | None
    result: str | None
    looks: int
    refusals: Mapping[str, int]  # reason code -> looks whose first candidate gave it
    nothing_admissible: int  # looks that found nothing admissible
    has_timelines: bool
    failures: Mapping[str, int] = dataclasses.field(default_factory=dict)  # attempt failure code -> attempts (summary.json)

    @property
    def reason(self) -> str | None:
        """The reason most looks gave, or None."""
        return max(self.refusals, key=lambda key: (self.refusals[key], key)) if self.refusals else None

    @property
    def outcome(self) -> str:
        """One coded exit reason per session (what `--today` counts): picked / attempted / nothing admissible (<reason>) /
        nothing seen / rc <n> / running."""
        if self.attempts:
            if self.successes:
                return "picked"
            worst = max(self.failures, key=lambda key: (self.failures[key], key)) if self.failures else None
            return f"attempted, nothing held ({worst})" if worst else "attempted, nothing held"
        if self.nothing_admissible:
            return f"nothing admissible ({self.reason or 'unknown'})"
        if self.looks and self.attempts == 0:
            return "nothing seen"
        if self.rc is not None:
            return f"rc {self.rc}"
        return "running" if self.result is None else str(self.result)


# ── the arm container's log ───────────────────────────────────────────────────────────────────────────────────────


def stamp_time(stamp: str) -> float:
    """Epoch seconds of `20261207T170808Z` or of a `--timestamps` stamp `2026-12-07T17:08:08.131024000Z`."""
    if "-" not in stamp:
        return datetime.strptime(stamp, "%Y%m%dT%H%M%SZ").replace(tzinfo=timezone.utc).timestamp()
    whole, _, fraction = stamp.rstrip("Z").partition(".")
    base = datetime.strptime(whole, "%Y-%m-%dT%H:%M:%S").replace(tzinfo=timezone.utc).timestamp()
    return base + (float("0." + fraction) if fraction else 0.0)


def parse_arm_line(line: str) -> Phase | None:
    match = ARM_LINE.match(line.strip())
    if not match:
        return None
    try:
        t = stamp_time(match.group("stamp"))
    except ValueError:
        return None
    raw = match.group("text")
    text = DEVICES.sub("", raw).strip()
    out = OUT.search(text)
    text = OUT.sub("", text).strip()
    number, folder, rc = int(match.group("number")), None, None
    rc_match = RC.match(text)
    if rc_match:
        kind, rc, folder = "rc", int(rc_match.group("rc")), Path(rc_match.group("path")).name or None
    elif text.startswith("planning"):
        kind = "planning"
    elif text.startswith("seed"):
        kind = "seed"
    elif text.startswith("memory"):
        kind = "memory"
    elif text.startswith("hand-over hold"):
        kind = "hold"
    else:
        kind = "other"
    if out and folder is None:
        folder = Path(out.group("path")).name
    return Phase(t, number, kind, text, folder, rc)


def read_arm_log(folder: Path | str) -> list[Phase]:
    """Every `session N:` line in arm_log/arm_*.log, time order (a backfill may have appended out of order)."""
    phases = []
    for path in sorted(Path(folder).glob("arm_*.log")):
        try:
            lines = path.read_text(errors="replace").splitlines()
        except OSError:
            continue
        phases += [phase for phase in map(parse_arm_line, lines) if phase is not None]
    return sorted(phases, key=lambda phase: phase.t)


def last_phase(folder: Path | str) -> Phase | None:
    """The newest `session N:` line (the newest day file only: cheap enough for every `--today`)."""
    files = sorted(Path(folder).glob("arm_*.log"))
    for path in reversed(files):
        try:
            lines = path.read_text(errors="replace").splitlines()
        except OSError:
            continue
        found = [phase for phase in map(parse_arm_line, lines) if phase is not None]
        if found:
            return max(found, key=lambda phase: phase.t)
    return None


# ── one session folder ───────────────────────────────────────────────────────────────────────────────────────────


def look_reason(text: str) -> str:
    """The reason code of one NOTHING ADMISSIBLE look: its first cluster's first candidate's (TOO_WIDE ...), else a code
    for the planner's uncoded wording, else OTHER."""
    match = FIRST_REASON.search(text)
    if not match:
        return "OTHER"
    words = match.group("reason").strip()
    if CODE.match(words):
        return words
    for phrase, code in UNCODED:
        if phrase in words:
            return code
    return "OTHER"


def look_refusals(lines: Iterable[str]) -> tuple[int, collections.Counter[str]]:
    """(looks, reason counts) from a session log's `[repick look]` lines."""
    looks, reasons = 0, collections.Counter()
    for line in lines:
        match = LOOK.match(line)
        if not match:
            continue
        looks += 1
        if NOTHING in match.group("text"):
            reasons[look_reason(match.group("text"))] += 1
    return looks, reasons


def attempts_refusals(path: Path) -> tuple[int, collections.Counter[str]]:
    """The same from attempts.jsonl's `empty` rows (their `refused` text), for a session whose log was not pulled."""
    looks, reasons = 0, collections.Counter()
    try:
        lines = path.read_text(errors="replace").splitlines()
    except OSError:
        return 0, reasons
    for line in lines:
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if row.get("event") == "empty":
            looks += 1
            refused = str(row.get("refused") or "")
            if NOTHING in refused:
                reasons[look_reason(refused)] += 1
            else:
                reasons["NOTHING_SEEN"] += 1
    return looks, reasons


def attempt_failures(summary: Mapping[str, Any]) -> dict[str, int]:
    """summary.json's failure details that are attempts (not the `no item` looks), as codes: `... - claw/closed on air (jaw
    ...)` -> CLAW_CLOSED_ON_AIR."""
    out: dict[str, int] = {}
    details = ((summary.get("failures") or {}).get("details") or {}) if isinstance(summary, Mapping) else {}
    for text, count in details.items():
        if str(text).endswith("no item"):
            continue
        match = FAILURE.search(str(text))
        words = match.group("words") if match else str(text).split(":")[-1]
        code = re.sub(r"[^A-Z0-9]+", "_", words.upper()).strip("_")[:40] or "OTHER"
        out[code] = out.get(code, 0) + int(count or 0)
    return out


def summarise(folder: Path, phases: Mapping[str, list[Phase]] | None = None) -> Session | None:
    """One pulled session folder -> Session. `phases`: the container log's lines by session folder name."""
    folder = Path(folder)
    match = SESSION_DIR.match(folder.name)
    if not match:
        return None
    start = stamp_time(match.group(1))
    try:
        summary = json.loads((folder / "summary.json").read_text())
    except (OSError, ValueError):
        summary = {}
    log = folder.with_name(folder.name + ".log")
    try:
        looks, reasons = look_refusals(log.read_text(errors="replace").splitlines())
    except OSError:
        looks, reasons = attempts_refusals(folder / "attempts.jsonl")
    if not looks:
        looks, reasons = attempts_refusals(folder / "attempts.jsonl")
    mine = (phases or {}).get(folder.name, [])
    ended = [phase for phase in mine if phase.kind == "rc"]
    mtimes = [path.stat().st_mtime for path in (folder / "summary.json", log, folder / "attempts.jsonl") if path.exists()]
    end = ended[-1].t if ended else max(mtimes, default=start)
    numbers = [phase.number for phase in mine]
    attempts = summary.get("attempts")
    return Session(folder.name, str(folder), start, max(start, end), numbers[-1] if numbers else None,
                   ended[-1].rc if ended else None,
                   int(attempts) if attempts is not None else None,
                   int(summary["successes"]) if summary.get("successes") is not None else None,
                   summary.get("result"), looks, dict(reasons), sum(reasons.values()),
                   (folder / "j1.npz").exists() or (folder / "timeline.npz").exists(), attempt_failures(summary))


def phases_by_folder(phases: Iterable[Phase]) -> dict[str, list[Phase]]:
    """The log's lines grouped by session folder: a session number's lines go to the folder its `hold` or `rc` line names."""
    folder_of: dict[int, str] = {}
    by_number: dict[int, list[Phase]] = collections.defaultdict(list)
    out: dict[str, list[Phase]] = collections.defaultdict(list)
    for phase in phases:
        # WHY by number AND time: the arm restarts its session counter when the container restarts
        if phase.kind == "planning" and phase.number in folder_of:
            for earlier in by_number.pop(phase.number, []):
                out[folder_of[phase.number]].append(earlier)
            del folder_of[phase.number]
        by_number[phase.number].append(phase)
        if phase.folder:
            folder_of[phase.number] = phase.folder
    for number, rows in by_number.items():
        if number in folder_of:
            out[folder_of[number]] += rows
    return dict(out)


def sessions(dest: Path | str, cache: Path | None = None) -> list[Session]:
    """Every pulled session under `dest/runs/`, oldest first. Cached in `<cache>/box_sessions.json` by each session's
    files' mtimes and the arm log's, so a second call reads nothing it has read before."""
    dest = Path(dest)
    runs = dest / "runs"
    if not runs.is_dir():
        return []
    phases = phases_by_folder(read_arm_log(dest / "arm_log"))
    cache_file = (cache or Path(os.environ.get("ROBOT_VIEW_CACHE", "~/.cache/robot-view")).expanduser()) / "box_sessions.json"
    try:
        known = json.loads(cache_file.read_text())
        if known.get("schema") != CACHE_SCHEMA:
            known = {}
    except (OSError, ValueError):
        known = {}
    rows: dict[str, Any] = known.get("sessions", {})
    fresh: dict[str, Any] = {}
    out: list[Session] = []
    with os.scandir(runs) as entries:
        names = sorted(entry.name for entry in entries if entry.is_dir() and SESSION_DIR.match(entry.name))
    for name in names:
        folder = runs / name
        key = [_mtime(folder / "summary.json"), _mtime(runs / (name + ".log")), _mtime(folder / "attempts.jsonl"),
               [(phase.t, phase.kind) for phase in phases.get(name, []) if phase.kind == "rc"]]
        hit = rows.get(name)
        if hit and hit.get("key") == json.loads(json.dumps(key)):
            session = from_dict(hit["session"])
        else:
            session = summarise(folder, phases)
            if session is None:
                continue
        fresh[name] = {"key": key, "session": dataclasses.asdict(session)}
        out.append(session)
    if fresh != rows:
        try:
            cache_file.parent.mkdir(parents=True, exist_ok=True)
            temporary = cache_file.with_suffix(f".{os.getpid()}.tmp")
            temporary.write_text(json.dumps({"schema": CACHE_SCHEMA, "sessions": fresh}))
            os.replace(temporary, cache_file)
        except OSError:
            pass
    return sorted(out, key=lambda session: session.start)


def from_dict(row: Mapping[str, Any]) -> Session:
    return Session(**{f.name: row[f.name] for f in dataclasses.fields(Session) if f.name in row})


def _mtime(path: Path) -> float | None:
    try:
        return path.stat().st_mtime
    except OSError:
        return None


# ── the outcome as coded moments ──────────────────────────────────────────────────────────────────────────────────


def reason_words(code: str) -> str:
    return REASON_WORDS.get(code, code.replace("_", " ").lower())


def session_moments(session: Session) -> list[dict[str, Any]]:
    """The session's outcome as moments (`t`, `text`, `level`, `code`, `args`): plain words first, the code in brackets.

        session.start                 when its planning started
        pick.nothing_admissible       {reason, looks, of}: the reason most of its looks gave (at the end)
        pick.attempts                 {attempts, successes}
        session.end                   {rc, outcome}: WARN when rc != 0 or nothing was picked
    """
    label = f"session {session.number}" if session.number is not None else "session"
    out = [{"t": session.start, "code": "session.start", "level": "INFO", "args": {"name": session.name},
            "text": f"{label} started [session.start]"}]
    if session.nothing_admissible:
        reason = session.reason or "OTHER"
        out.append({"t": session.end, "code": "pick.nothing_admissible", "level": "WARN",
                    "args": {"reason": reason, "looks": session.nothing_admissible, "of": session.looks, "reasons": dict(session.refusals)},
                    "text": f"nothing it could pick in {session.nothing_admissible} of {session.looks} looks, mostly "
                            f"{reason_words(reason)} [pick.nothing_admissible: {reason}]"})
    if session.attempts is not None:
        why = "".join(f"; {count} x {reason_words(code)}" for code, count in sorted(session.failures.items(), key=lambda kv: -kv[1]))
        out.append({"t": session.end, "code": "pick.attempts", "level": "INFO" if session.successes else "WARN",
                    "args": {"attempts": session.attempts, "successes": session.successes, "failures": dict(session.failures)},
                    "text": f"{session.attempts} attempts, {session.successes or 0} picked{why} [pick.attempts]"})
    bad = (session.rc not in (None, 0)) or not session.attempts
    rc = "rc unknown" if session.rc is None else f"rc {session.rc}"
    out.append({"t": session.end, "code": "session.end", "level": "WARN" if bad else "INFO",
                "args": {"rc": session.rc, "outcome": session.outcome},
                "text": f"{label} ended: {session.outcome} ({rc}) [session.end]"})
    return out
