"""The arm mini PC's real sessions as the catalog sees them: one `Session` per pulled `runs/<session>/` folder, with its outcome
as coded moments, plus the arm container's phase log. Stdlib only (catalog and `robot-view --today` import it without rerun).

    sessions(Path("/archive/datasets/bam_rig/minipc"))     every pulled session, oldest first (cached by its files' mtimes)
    read_arm_log(dest / "arm_log")                          the container's "session N: <phase>" lines as Phase rows
    session_moments(session)                                start, the dominant refusal, attempts, the end (rc), as Moments' fields
    session_starts(read_arm_log(dest / "arm_log"))          every `session N: planning` line with how that session ended
    planning_ends(dest)                                     the sessions that ended at planning ("nothing admissible to plan")

What a session's outcome is made of (each from the file that owns it; a missing file is a missing fact, never a guess):
  - start: the folder's UTC stamp (the loop names it when the session's planning starts; the container log agrees to the second);
  - end and rc: the container log's `session N: rc <rc>[, <the box's words>] (<folder>)` line; without it, the newest of its
    files' mtimes and rc unknown. The words are kept whole (`end_note`): "never flew (REFUSED: --session-stop-file: ...PAUSE ...)";
  - attempts, successes, result: summary.json (`bam-rack-twin/pick-loop-v1-summary`);
  - why nothing was picked: each look's `[repick look] NOTHING ADMISSIBLE ...` line in <session>.log, reduced to the reason its
    first listed candidate gave (TOO_WIDE, TOP_OUT_OF_REACH, CLUTTER_NOT_AN_ITEM, ...); without the log, the same text in
    attempts.jsonl's `empty` rows. A wording nobody coded stays OTHER: it is never folded into a neighbouring reason.
  - a session that ends at planning makes no folder: it is the log's `session N: nothing admissible to plan (...)` line, and its
    reason is what the box wrote (the line's own "look refused (belt)", or its plan log's `REFUSED <CODE>`), else "not stated".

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
# three shapes (2026-12-08): "rc 1 (<folder>)", "rc 1, 0 attempts - nothing admissible: ... (<folder>)" and
# "rc 1, never flew (REFUSED: --session-stop-file: /data/runs/PAUSE exists ...)" which names no folder
RC = re.compile(r"^rc (?P<rc>-?\d+)\b(?P<rest>.*)$")
RC_FOLDER = re.compile(r"\s*\((?P<path>/[^()\s]+)\)\s*$")
STOP_FILE = re.compile(r"REFUSED: --session-stop-file: (?P<path>\S+) exists at the cycle boundary after (?P<cycles>\d+) cycles")
NOTHING_TO_PLAN = re.compile(r"^nothing admissible to plan \((?P<inside>.*)\)(?: - (?P<after>.*))?$")
PLAN_LOG_NAME = re.compile(r"(pick_loop_[a-z0-9_]*_plan_\d{8}T\d{6}Z\.log)$")
LOOK_REFUSED = re.compile(r"look refused \((?P<check>[^)]*)\)")
PLAN_REFUSED = re.compile(r" - REFUSED (?P<code>[A-Z][A-Z0-9_]{2,}):")  # a plan-only run's "first grasp, the sighting: ... - REFUSED BELT_RESIDUAL: ..."
OUT = re.compile(r'\{"out":\s*"(?P<path>[^"]+)"\}')
LOOK = re.compile(r"^\[repick look\] (?P<text>.*)$")
NOTHING = "NOTHING ADMISSIBLE"
# the first LISTED candidate's reason, up to the next candidate: "#1 at (-0.061, -0.120): the sighting: TOO_WIDE: ..." or
# "#204 at (-0.490, -0.239): CLUTTER_NOT_AN_ITEM: ...". WHY any number: the clutter chooser (next8x) numbers candidates over
# the whole view, so the first one listed is rarely #1 - pinning "#1" turned 52 of 53 looks into OTHER on 2026-12-08.
FIRST_REASON = re.compile(r"#\d+ at \([^)]*\):\s*(?:the sighting:\s*)?(?P<reason>.*?)(?=; #\d+ at \(|; cluster \d+ \(|$)")
CODE = re.compile(r"^[A-Z][A-Z0-9_]{2,}$")
JOINT_OUTSIDE = re.compile(r"\bJ(?P<joint>\d) [-+]?[\d.]+ deg outside \[")
PATH_LEG = re.compile(r"\b(?P<from>[a-z]+)->(?P<to>[a-z]+)\b")
# reasons the planner words without a code: a code of our own (plain words stay in `REASON_WORDS`). First match wins, so
# the specific wording comes before the general one. The box cuts each candidate's text at ~75 characters: a code here
# is only ever read from words that survive the cut.
UNCODED = (("pads on the object", "PADS_ON_OBJECT"),
           ("closes on air in a row", "EXCLUDED_AFTER_AIR_CLOSES"), ("full-close misses", "EXCLUDED_AFTER_MISSES"),
           ("refusals / stops / overruns", "EXCLUDED_AFTER_REFUSALS"), ("excluded after the cycle bound", "EXCLUDED_AFTER_CYCLE_BOUND"),
           ("excluded after", "EXCLUDED"),
           ("the cycle bound in the walk", "CYCLE_BOUND"),
           ("over every yaw", "J1_RANGE"), ("does not reach", "OUT_OF_REACH"), ("self-collision", "SELF_COLLISION"),
           ("fold margin", "FOLD_MARGIN"), ("transfer over the heightmap", "TRANSFER_CLEARANCE"),
           ("no yaw / family solves", "NO_SOLUTION"))
# what "no yaw / family solves: <yaw> deg fam <f>: ..." goes on to say, when the cut left it readable
SOLVE_WHY = (("deg past", "WRIST_PAST_STOP"), ("(j", "JOINT_PAIR_REGION"))
REASON_WORDS = {
    "TOO_WIDE": "item wider than the open jaws",
    "TOP_OUT_OF_REACH": "item's top out of reach",
    "OWN_TOP": "item too flat (its top at the pads)",
    "PADS_ON_OBJECT": "the open pads would land on the item",
    "CLAW_CLOSED_ON_AIR": "the claw closed on air",
    "NO_SOLUTION": "no arm pose reaches the grasp",
    "J1_RANGE": "outside J1's pan range",
    "OUT_OF_REACH": "the five-bar does not reach the grasp",
    "NOTHING_SEEN": "no item seen",
    "CLUTTER_NOT_AN_ITEM": "the blob is not an item (too few cells)",
    "CLUTTER_OVER_TOP": "neighbours stand over where the pads would close",
    "EXCLUDED_AFTER_AIR_CLOSES": "spot skipped after closing on air there in a row",
    "EXCLUDED_AFTER_MISSES": "spot skipped after full-close misses there",
    "EXCLUDED_AFTER_REFUSALS": "spot skipped after refusals, stops or overruns there",
    "EXCLUDED_AFTER_CYCLE_BOUND": "spot skipped after the cycle time bound refused it",
    "EXCLUDED": "spot skipped after earlier failures there",
    "CYCLE_BOUND": "out of cycle time while choosing a grasp",
    "SELF_COLLISION": "the arm could hit itself",
    "WRIST_PAST_STOP": "a wrist joint would pass its stop",
    "JOINT_PAIR_REGION": "a joint pair sits in a refused region (the box's line is cut off there)",
    "PATH_PARK_TO_HOVER": "the move from park to the hover is refused",
    "PATH_HOVER_TO_GRASP": "the move from the hover down to the grasp is refused",
    "FOLD_MARGIN": "the five-bar would come too close to folding",
    "TRANSFER_CLEARANCE": "the transfer would pass too low over the items",
    "BELT_RESIDUAL": "the belt under the item reads higher than the measured belt plane",
    "LOOK_REFUSED": "the look itself was refused",
    "LOOK_REFUSED_BELT": "the look itself was refused (belt check)",
    "PLAN_LOG_NOT_PULLED": "reason not read: its plan log is not pulled yet",
    "PLAN_LOG_BEFORE_PULL_WINDOW": "reason not read: its plan log is not pulled (older than the pull window)",
    "NO_REASON_STATED": "the box stated no reason (its plan log has none)",
    # attempt failures (summary.json's `failures.details`, coded by `attempt_failures`). Every value the pulled sessions
    # carried by 2026-12-08 has a phrase here; one that appears later is printed as the box wrote it (`failure_words`).
    "DROPPED_DURING_THE_LIFT_NO_HOLD": "the claw was empty after the lift (nothing held)",
    "PLANT_TRIP": "a safety trip stopped the arm mid-move (plant trip: a drive off its command, or a collision)",
    "NONE": "a grasp failed and the box named no cause",
    "FIRSTGRASPSTOPPED_AT_FIRST_GRASP": "the first grasp was stopped before it finished (its next move could not be planned)",
}
# 4 (2026-12-08): any candidate number, the excluded-after / J1 / clutter codes, every look counted, rc lines with words
# 5 (2026-12-08): each attempt failure's own words (`failure_said`)
CACHE_SCHEMA = 5
FAILURE = re.compile(r" - (?P<words>[^(]+?)\s*(\(|$)")  # "grasp: full close: the claw stopped at 7.0 mm - claw/closed on air (jaw ..."


@dataclasses.dataclass(frozen=True)
class Phase:
    """One `session N: <text>` line of the arm container's log."""

    t: float
    number: int
    kind: str  # planning | seed | memory | hold | rc | nothing_to_plan | other
    text: str
    folder: str | None = None  # the session folder's name, on `hold` (its out) and `rc` lines
    rc: int | None = None
    note: str | None = None  # an rc line's own words between the code and the folder ("never flew (REFUSED: ...)")
    plan_log: str | None = None  # a `nothing_to_plan` line's plan log name, when it names one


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
    end_note: str | None = None  # the rc line's own words, whole ("never flew (REFUSED: --session-stop-file: ...)")
    failure_said: Mapping[str, str] = dataclasses.field(default_factory=dict)  # attempt failure code -> the box's words for it

    @property
    def reason(self) -> str | None:
        """The reason most looks gave, or None."""
        return max(self.refusals, key=lambda key: (self.refusals[key], key)) if self.refusals else None

    @property
    def outcome(self) -> str:
        """One coded exit reason per session (what `--today` counts): picked / attempted / nothing admissible (<reason>) /
        held by PAUSE before the first cycle / never flew / nothing seen / rc <n> / running."""
        if self.attempts:
            if self.successes:
                return "picked"
            worst = max(self.failures, key=lambda key: (self.failures[key], key)) if self.failures else None
            return f"attempted, nothing held ({worst})" if worst else "attempted, nothing held"
        if self.nothing_admissible:
            return f"nothing admissible ({self.reason or 'unknown'})"
        # WHY before "nothing seen" / "complete": a session an operator's stop file ended made no look and its summary says
        # "complete"; the box's rc line is the only place that says a hold ended it
        stopped = stop_words(self.end_note)
        if stopped:
            return stopped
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
    number, folder, rc, note, plan_log = int(match.group("number")), None, None, None, None
    rc_match = RC.match(text)
    if rc_match:
        kind, rc, rest = "rc", int(rc_match.group("rc")), rc_match.group("rest")
        named = RC_FOLDER.search(rest)
        if named:
            folder, rest = Path(named.group("path")).name or None, rest[:named.start()]
        note = rest.lstrip(", ").strip() or None
    elif text.startswith("nothing admissible to plan"):
        kind = "nothing_to_plan"
        named = PLAN_LOG_NAME.search((NOTHING_TO_PLAN.match(text) or match).groupdict().get("inside") or "")
        plan_log = named.group(1) if named else None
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
    return Phase(t, number, kind, text, folder, rc, note, plan_log)


def stop_words(note: str | None) -> str | None:
    """An rc line's words -> how the session was stopped, or None when they say nothing of a stop:
    "never flew (REFUSED: --session-stop-file: /data/runs/PAUSE exists at the cycle boundary after 0 cycles ...)" ->
    "held by PAUSE before the first cycle". Any other "never flew (...)" stays "never flew": its words are in `end_note`."""
    if not note:
        return None
    stopped = STOP_FILE.search(note)
    if stopped:
        name, cycles = Path(stopped.group("path")).name, int(stopped.group("cycles"))
        return f"held by {name} before the first cycle" if cycles == 0 else f"stopped by {name} after {cycles} cycles"
    return "never flew" if note.startswith("never flew") else None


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


@dataclasses.dataclass(frozen=True)
class ArmLine:
    """Any line of the arm container's log, `session N:` or not ("PAUSE: holding at the session boundary", "release ...")."""

    t: float
    mode: str
    text: str  # without the devices={...} block and without the trailing JSON object
    data: Mapping[str, Any] = dataclasses.field(default_factory=dict)  # that JSON object: {"why": ...} on PAUSE, {"release": ...}


JSON_TAIL = re.compile(r"\s*(?P<json>\{.*\})\s*$")
ARM_ANY = re.compile(r"^(?P<stamp>\S+Z) arm\[(?P<mode>[^\]]+)\] (?P<text>.*)$")


def arm_lines(folder: Path | str, files: int = 2) -> list[ArmLine]:
    """Every line of the newest `files` day files of arm_log/, time order (`robot-view --now` reads the phase the arm
    last logged and the release it started with; two files cover a container that started before UTC midnight)."""
    out = []
    for path in sorted(Path(folder).glob("arm_*.log"))[-files:]:
        try:
            lines = path.read_text(errors="replace").splitlines()
        except OSError:
            continue
        for line in lines:
            match = ARM_ANY.match(line.strip())
            if not match:
                continue
            text, data = DEVICES.sub("", match.group("text")).strip(), {}
            tail = JSON_TAIL.search(text)
            if tail:
                try:
                    parsed = json.loads(tail.group("json"))
                except ValueError:
                    parsed = None
                if isinstance(parsed, dict):  # anything else in braces is the line's own words and stays in the text
                    text, data = text[:tail.start()].strip(), parsed
            try:
                out.append(ArmLine(stamp_time(match.group("stamp")), match.group("mode"), text, data))
            except ValueError:
                continue
    return sorted(out, key=lambda line: line.t)


def last_release(lines: Iterable[ArmLine]) -> tuple[float, str] | None:
    """(when, release sha) of the newest `arm[run] release {"release": "<sha>", ...}` line, or None."""
    found = None
    for line in lines:
        if line.text == "release" and isinstance(line.data.get("release"), str):
            found = (line.t, line.data["release"])
    return found


# ── one session folder ───────────────────────────────────────────────────────────────────────────────────────────


def look_reason(text: str) -> str:
    """The reason code of one NOTHING ADMISSIBLE look: its first cluster's first listed candidate's (TOO_WIDE ...), else a
    code for the planner's uncoded wording, else OTHER."""
    match = FIRST_REASON.search(text)
    return candidate_reason(match.group("reason")) if match else "OTHER"


def candidate_reason(words: str) -> str:
    """One candidate's refusal text -> its code. The planner's own code when it leads the text ("CLUTTER_OVER_TOP: ...");
    for "no yaw / family solves: <yaw> deg fam <f>: <why>" the <why> when it is readable (J1_RANGE, OUT_OF_REACH,
    SELF_COLLISION, a path leg ...), else NO_SOLUTION; else a code for a known wording; else OTHER."""
    words = words.strip()
    head = words.split(":", 1)[0].strip()
    if CODE.match(head):
        return head
    if "no yaw / family solves" in words:
        why = words.split("no yaw / family solves", 1)[1]
        joint = JOINT_OUTSIDE.search(why)
        if joint:
            return f"J{joint.group('joint')}_RANGE"
        leg = PATH_LEG.search(why)
        if leg:
            return f"PATH_{leg.group('from')}_TO_{leg.group('to')}".upper()
        for phrase, code in SOLVE_WHY:
            if phrase in why:
                return code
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


def looks_taken(path: Path) -> int:
    """Looks attempts.jsonl accounts for: one per cycle row (the look that chose its grasp) and one per `empty` row.
    WHY: since next8x the session log writes a `[repick look]` line only for a NOTHING ADMISSIBLE look."""
    taken = 0
    try:
        lines = path.read_text(errors="replace").splitlines()
    except OSError:
        return 0
    for line in lines:
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if isinstance(row, dict) and (row.get("event") == "empty" or (row.get("event") is None and row.get("cycle") is not None)):
            taken += 1
    return taken


def attempt_failures(summary: Mapping[str, Any]) -> dict[str, int]:
    """summary.json's failure details that are attempts (not the `no item` looks), as codes: `... - claw/closed on air (jaw
    ...)` -> CLAW_CLOSED_ON_AIR."""
    out: dict[str, int] = {}
    for code, _said, count in _failure_rows(summary):
        out[code] = out.get(code, 0) + count
    return out


def attempt_failure_said(summary: Mapping[str, Any]) -> dict[str, str]:
    """Each attempt failure code -> the box's own words it was coded from (the first seen): `dropped during the lift (no
    hold)` for DROPPED_DURING_THE_LIFT_NO_HOLD. WHY kept: the code is those words upper-cased with the punctuation gone,
    so a failure nobody has worded yet can only be printed truthfully from the words themselves."""
    out: dict[str, str] = {}
    for code, said, _count in _failure_rows(summary):
        out.setdefault(code, said)
    return out


def _failure_rows(summary: Mapping[str, Any]) -> list[tuple[str, str, int]]:
    """(code, the box's words, attempts) per summary.json failure detail that is an attempt (not a `no item` look)."""
    rows = []
    details = ((summary.get("failures") or {}).get("details") or {}) if isinstance(summary, Mapping) else {}
    for text, count in details.items():
        if str(text).endswith("no item"):
            continue
        match = FAILURE.search(str(text))
        words = match.group("words") if match else str(text).split(":")[-1]
        code = re.sub(r"[^A-Z0-9]+", "_", words.upper()).strip("_")[:40] or "OTHER"
        rows.append((code, words.strip(), int(count or 0)))
    return rows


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
    looks = max(looks, looks_taken(folder / "attempts.jsonl"))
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
                   (folder / "j1.npz").exists() or (folder / "timeline.npz").exists(), attempt_failures(summary),
                   ended[-1].note if ended else None, attempt_failure_said(summary))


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


@dataclasses.dataclass(frozen=True)
class Start:
    """One `session N: planning` line and how the log says that session went on."""

    t: float
    number: int
    ended: str | None  # "folder" (it flew: a hold or rc line names its folder) | "nothing_to_plan" | None (no later line yet)
    folder: str | None = None
    end: float | None = None  # when the `nothing_to_plan` or `rc` line was written
    last: Phase | None = None  # its newest line


def session_starts(phases: Iterable[Phase]) -> list[Start]:
    """Every session the arm container started, oldest first: one per `planning` line, closed by the same number's lines
    up to the next `planning` (the counter restarts with the container, so the number alone does not name a session)."""
    starts: list[Start] = []
    open_index: dict[int, int] = {}
    for phase in sorted(phases, key=lambda phase: phase.t):
        if phase.kind == "planning":
            open_index[phase.number] = len(starts)
            starts.append(Start(phase.t, phase.number, None, last=phase))
            continue
        index = open_index.get(phase.number)
        if index is None:
            continue
        start = starts[index]
        if phase.kind == "nothing_to_plan":
            start = dataclasses.replace(start, ended="nothing_to_plan", end=phase.t, last=phase)
        elif phase.folder or phase.kind == "rc":
            start = dataclasses.replace(start, ended="folder", folder=phase.folder or start.folder,
                                        end=phase.t if phase.kind == "rc" else start.end, last=phase)
        else:
            start = dataclasses.replace(start, last=phase)
        starts[index] = start
    return starts


@dataclasses.dataclass(frozen=True)
class PlanningEnd:
    """A session that ended at planning: it made no folder, only the arm log's line (and a small plan log on the box)."""

    start: float
    end: float
    number: int
    reason: str  # a code: the box's (BELT_RESIDUAL), ours for its wording (LOOK_REFUSED_BELT), or that none was read
    words: str  # the arm log line, whole
    plan_log: str | None = None


def plan_log_reason(lines: Iterable[str]) -> str:
    """The reason a plan-only run's log states: its `... - REFUSED <CODE>: ...` line, else NO_REASON_STATED (7 of the 12
    plan logs read on 2026-12-08 end "plan only" without saying why: that is what the box wrote, so that is what we say)."""
    for line in lines:
        refused = PLAN_REFUSED.search(line)
        if refused:
            return refused.group("code")
        look = LOOK.match(line)
        if look and NOTHING in look.group("text"):
            return look_reason(look.group("text"))
    return "NO_REASON_STATED"


def planning_ends(dest: Path | str, phases: Iterable[Phase] | None = None) -> list[PlanningEnd]:
    """The sessions that ended "nothing admissible to plan", oldest first, each with the reason the box gave: the line's
    own "look refused (<check>)", else its plan log's (`dest/runs/<plan log>`, pulled by box_pull), else that the log is
    not pulled yet - or, for a log stamped before the pull's floor, that it is older than the pull window."""
    dest = Path(dest)
    floor = pull_floor(dest)
    out = []
    for start in session_starts(read_arm_log(dest / "arm_log") if phases is None else phases):
        if start.ended != "nothing_to_plan" or start.last is None:
            continue
        line = start.last
        refused = LOOK_REFUSED.search(line.text)
        if refused:
            check = re.sub(r"[^A-Z0-9]+", "_", refused.group("check").upper()).strip("_")
            reason = f"LOOK_REFUSED_{check}" if check and check != "NONE" else "LOOK_REFUSED"
        elif line.plan_log:
            try:
                reason = plan_log_reason((dest / "runs" / line.plan_log).read_text(errors="replace").splitlines())
            except OSError:
                # WHY two codes: the pull never asks for a log stamped before its floor, so "yet" would promise a file
                # that will not come; inside the window (or with no floor known) it may still arrive
                stamp = re.search(r"_plan_(\d{8}T\d{6}Z)\.log$", line.plan_log)  # the pull compares the name's stamp
                made = stamp_time(stamp.group(1)) if stamp else start.t
                reason = "PLAN_LOG_BEFORE_PULL_WINDOW" if floor is not None and made < floor else "PLAN_LOG_NOT_PULLED"
        else:
            reason = "NO_REASON_STATED"
        out.append(PlanningEnd(start.t, line.t, start.number, reason, line.text, line.plan_log))
    return out


def pull_floor(dest: Path | str) -> float | None:
    """How far back box_pull fetches into `dest` (its state file's `since`, epoch seconds): it asks for no session and no
    plan log stamped before this. None when the folder has no pull state (the floor is then not known, never assumed)."""
    try:
        since = json.loads((Path(dest) / ".box_pull_state.json").read_text()).get("since")
    except (OSError, ValueError, AttributeError):
        return None
    return float(since) if isinstance(since, (int, float)) and not isinstance(since, bool) else None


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
    if code in REASON_WORDS:
        return REASON_WORDS[code]
    joint = re.fullmatch(r"J(\d)_RANGE", code)
    if joint:
        return f"outside J{joint.group(1)}'s range"
    leg = re.fullmatch(r"PATH_([A-Z]+)_TO_([A-Z]+)", code)
    if leg:
        return f"the move from {leg.group(1).lower()} to {leg.group(2).lower()} is refused"
    check = re.fullmatch(r"LOOK_REFUSED_([A-Z0-9_]+)", code)
    if check:
        return f"the look itself was refused ({check.group(1).replace('_', ' ').lower()} check)"
    return code.replace("_", " ").lower()


def failure_words(code: str, said: str | None = None) -> str:
    """An attempt failure in plain words: the phrase written for its code, else the box's own words for it, whole (`said`,
    from `Session.failure_said`), else the code itself. Never the code spelled out in lower case: that drops the box's
    punctuation ("dropped during the lift no hold") and reads like a sentence nobody wrote."""
    if code in REASON_WORDS:
        return REASON_WORDS[code]
    return said or code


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
        why = "".join(f"; {count} x {failure_words(code, session.failure_said.get(code))}"
                      for code, count in sorted(session.failures.items(), key=lambda kv: -kv[1]))
        out.append({"t": session.end, "code": "pick.attempts", "level": "INFO" if session.successes else "WARN",
                    "args": {"attempts": session.attempts, "successes": session.successes, "failures": dict(session.failures)},
                    "text": f"{session.attempts} attempts, {session.successes or 0} picked{why} [pick.attempts]"})
    bad = (session.rc not in (None, 0)) or not session.attempts
    rc = "rc unknown" if session.rc is None else f"rc {session.rc}"
    out.append({"t": session.end, "code": "session.end", "level": "WARN" if bad else "INFO",
                "args": {"rc": session.rc, "outcome": session.outcome},
                "text": f"{label} ended: {session.outcome} ({rc}) [session.end]"})
    return out
