"""Find: one catalog over every place a robot's history lives, on one clock (epoch seconds) and one robot id.

    robots()                                   every robot: is it live, how far back its history goes, how many dumps/runs
    timeline("bam-arm", t0, t1)                what happened between t0 and t1: low-rate segments, fault dumps, script runs, box sessions
    events("bam-arm", t0, t1)                  the same window as moments: each dump's reason, each run's start/end/events
    last_fault("bam-arm")                      the newest dump a fault triggered
    last_fault_listed("bam-arm")               the same, as one entry when it is a box dump and the workstation's copy of it

Sources per robot (a `RobotSpec`):
  - each always-on data-recorder's output folder (`RecorderSource`): `dumps/index.jsonl` + `dumps/**/dump_*.rrd` (the ring,
    dumped on a fault) and `lowrate/lowrate_<UTC>.rrd` (2 Hz, kept), plus the live gRPC proxy its discovery doc names;
  - run/1.x folders (`data_recorder.runs.roots()`) whose run.json matches the robot (`deployment`, `robot`, `backend`);
  - a box's real sessions pulled into its recorder folder (`runs/pick_loop_*_real_<UTC>/` + `arm_log/`, box_sessions.py): kind
    "session", each with its outcome as coded moments (session.start, pick.nothing_admissible, pick.attempts, session.end).
A run that matches no robot is still catalogued, under `sim:<robot>` (any non-real backend) or its own robot name.

History shows each thing once (2026-12-08). One arm has two recorders, and both keep writing (the workstation's SSH tap feeds
the live view, the box's own recorder feeds the box's trigger rules), so the read side folds what they both saw:
  - `events()`: a phase / session start / session end the workstation relayed (source `box:<host>`) is dropped when the box's
    own recorder logged the same one (`drop_relayed`); the relay stays when the box has no row (its recorder was down). A
    pulled session folder is the one record of that session's start and end.
  - a box dump and the ring the workstation kept because of it are two files of one event: the workstation copy is labelled
    with why the box dumped (from its `box.dump` event), `fold_box_dump_pairs` lists the pair as one entry holding both
    files, and `events()` gives it one moment. `timeline()` still returns both items: the viewer and the hub load each file.
  - a dump's `real_fault` tells a fault (a board's fault code, a trip, a coded ERROR) from "the arm stopped" (an operator
    pause) and "first empty session of a streak"; `last_fault` prefers real ones.

WHY one module and no database (Zach, 2026-12-07, "Find is the biggest gap"): every source already writes a self-describing
index (index.jsonl, run.json, a timestamped file name); the catalog is a read of those, so nothing can drift. The run scan
reads only run.json (never stats every chunk the way `runs.catalog()` does: 800 runs on the HDD took minutes) and caches each
summary by its run.json mtime.

Stdlib only: `robot-view --find` and `robots` answer without importing rerun.
"""

from __future__ import annotations

import dataclasses
import json
import os
import re
import time
from collections.abc import Iterable, Mapping, Sequence
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

CACHE = Path(os.environ.get("ROBOT_VIEW_CACHE", "~/.cache/robot-view")).expanduser()
LIVE_FRESH_S = 30.0  # the recorder rewrites its discovery doc every 2 s; older than this, the recorder is not running


@dataclasses.dataclass(frozen=True)
class RecorderSource:
    """One always-on data-recorder's output folder (rigs/<rig>.toml `[output] dir`) and, if it runs here, its discovery doc."""

    name: str  # where it runs: "workstation", "minipc"
    dir: Path
    discovery: Path | None = None  # rerun-discovery/1 (only the local recorder has one)


@dataclasses.dataclass(frozen=True)
class RobotSpec:
    """A physical robot: every recorder that ever watched it and the run.json fields that name it in script runs."""

    id: str
    label: str
    recorders: tuple[RecorderSource, ...] = ()
    # a run belongs to this robot when ALL fields of ANY of these match its run.json (top level)
    runs: tuple[Mapping[str, str], ...] = ()
    rig: Path | None = None  # the recorder's rig TOML: its devices and cameras lay out the view


# WHY one robot for both recorders: it is one arm. The workstation recorder watched it until Dec 4 (rig "bam-arm"); since then
# it runs from the mini PC, whose recorder's dumps land in /archive/datasets/bam_rig/minipc (Lane A, 2026-12-07). Script runs
# name it by deployment (bam_fb_v2) or robot (Robot3.FiveBar_CrabClaw) with backend "real".
ROBOTS: tuple[RobotSpec, ...] = (
    RobotSpec(
        id="bam-arm",
        label="BAM five-bar arm (bam_fb_v2)",
        recorders=(
            RecorderSource("workstation", Path("/archive/datasets/bam_rig/recorder"), Path("~/.cache/data-recorder/rerun.json").expanduser()),
            RecorderSource("minipc", Path("/archive/datasets/bam_rig/minipc")),
        ),
        runs=({"deployment": "bam_fb_v2", "backend": "real"}, {"robot": "Robot3.FiveBar_CrabClaw", "backend": "real"},
              {"robot": "bam-arm", "backend": "real"}),
        rig=Path(__file__).resolve().parents[2] / "rigs" / "bam_arm.toml",
    ),
)


@dataclasses.dataclass(frozen=True)
class Item:
    """One piece of kept history: a span of epoch time and the file(s) that hold it."""

    robot: str
    kind: str  # "lowrate" | "dump" | "run" | "session" | "live"
    id: str
    start: float
    end: float
    label: str
    path: Path | None = None
    source: str = ""  # which recorder, or the run root
    extra: Mapping[str, Any] = dataclasses.field(default_factory=dict)

    def overlaps(self, start: float, end: float) -> bool:
        return self.start <= end and self.end >= start

    def as_json(self) -> dict[str, Any]:
        out = dataclasses.asdict(self)
        out["path"] = str(self.path) if self.path else None
        out["start_iso"], out["end_iso"] = iso(self.start), iso(self.end)
        return out


@dataclasses.dataclass(frozen=True)
class Moment:
    """A point (or short span) worth jumping to: a dump's fault, a run start/end, a run event."""

    robot: str
    t: float
    text: str
    level: str = "INFO"  # INFO | WARN | ERROR
    end: float | None = None
    ref: str = ""  # the item id it comes from
    code: str = ""  # a coded moment's code (session.end, pick.nothing_admissible), "" for plain text
    args: Mapping[str, Any] = dataclasses.field(default_factory=dict)
    source: str = ""  # who emitted a coded event ("box_recorder", "box:<host>" for the workstation's relay), "" otherwise
    said: str = ""  # a coded event's own words, without the `[code] source:` and `(args)` that `text` wraps around them


@dataclasses.dataclass(frozen=True)
class LiveEndpoint:
    robot: str
    source: str
    url: str  # rerun+http://127.0.0.1:9877/proxy
    web_url: str
    updated: float
    recording_id: str | None  # the live recording's id when the recorder publishes it (else robot_view probes it)

    @property
    def fresh(self) -> bool:
        return time.time() - self.updated <= LIVE_FRESH_S


@dataclasses.dataclass(frozen=True)
class RobotSummary:
    id: str
    label: str
    live: LiveEndpoint | None
    first: float | None
    last: float | None
    counts: Mapping[str, int]
    last_fault: Item | None


# ---------------------------------------------------------------- time


def iso(t: float | None) -> str:
    """Local wall time with its offset: what Zach reads (the recorder names dump folders in local time too)."""
    if t is None:
        return "-"
    return datetime.fromtimestamp(t).astimezone().isoformat(timespec="seconds")


_RELATIVE = re.compile(r"^-?\s*(\d+(?:\.\d+)?)\s*(s|sec|m|min|h|hr|d|day)s?(?:\s+ago)?$")


def parse_time(text: str | float, now: float | None = None) -> float:
    """Epoch seconds from: a number (epoch), "now", "-90m" / "2h ago" / "3d", or ISO 8601 (no offset = this machine's local time)."""
    if isinstance(text, (int, float)):
        return float(text)
    now = time.time() if now is None else now
    word = str(text).strip().lower()
    if word == "now":
        return now
    try:
        return float(word)
    except ValueError:
        pass
    match = _RELATIVE.match(word)
    if match:
        scale = {"s": 1, "sec": 1, "m": 60, "min": 60, "h": 3600, "hr": 3600, "d": 86400, "day": 86400}[match.group(2)]
        return now - float(match.group(1)) * scale
    stamp = datetime.fromisoformat(str(text).strip().replace("Z", "+00:00"))
    if stamp.tzinfo is None:
        stamp = stamp.astimezone()  # naive = local
    return stamp.timestamp()


def parse_span(text: str | float) -> float:
    """Seconds from "10m", "1h", "90s", "300"."""
    if isinstance(text, (int, float)):
        return float(text)
    word = str(text).strip().lower()
    try:
        return float(word)
    except ValueError:
        pass
    return 0.0 - parse_time("-" + word.lstrip("-"), now=0.0)


def _utc_stamp(text: str) -> float | None:
    try:
        return datetime.strptime(text, "%Y%m%dT%H%M%SZ").replace(tzinfo=timezone.utc).timestamp()
    except ValueError:
        return None


# ---------------------------------------------------------------- recorder sources


def recorder_items(robot: str, source: RecorderSource) -> list[Item]:
    """The recorder's low-rate segments, fault dumps and pulled box sessions, each with its span. A missing folder is no items,
    not an error."""
    items = lowrate_items(robot, source) + dump_items(robot, source) + session_items(robot, source)
    return sorted(items, key=lambda item: item.start)


def lowrate_items(robot: str, source: RecorderSource) -> list[Item]:
    """`lowrate_<UTC start>.rrd`: from its name's time to its last write (the next segment's start, or now if still open)."""
    files = sorted({*source.dir.glob("lowrate/lowrate_*.rrd"), *source.dir.glob("lowrate_*.rrd")})
    found: list[tuple[float, Path, os.stat_result]] = []
    for path in files:
        start = _utc_stamp(path.stem.removeprefix("lowrate_"))
        try:
            stat = path.stat()
        except FileNotFoundError:
            continue
        if start is not None:
            found.append((start, path, stat))
    found.sort(key=lambda row: row[0])
    items = []
    for index, (start, path, stat) in enumerate(found):
        end = max(start, stat.st_mtime)
        if index + 1 < len(found):
            end = min(end, found[index + 1][0]) if found[index + 1][0] > start else end
        items.append(Item(robot, "lowrate", path.stem, start, end, f"low-rate log {path.name}", path, source.name,
                          {"bytes": stat.st_size}))
    return items


def dump_items(robot: str, source: RecorderSource) -> list[Item]:
    """Every dump in `dumps/index.jsonl` (its `wall` is when the dump was written, after `seconds` of ring); a `dump_*.rrd`
    on disk the index does not name (a copied-in dump) is added from its mtime."""
    items: dict[str, Item] = {}
    box_dumps = _box_dump_events(source)
    for index in sorted({*source.dir.glob("dumps/index.jsonl"), *source.dir.glob("index.jsonl")}):
        for line in index.read_text().splitlines():
            try:
                row = json.loads(line)
                wall, seconds = float(row["wall"]), float(row.get("seconds") or 0.0)
            except (ValueError, KeyError, TypeError):
                continue
            path = Path(row["path"])
            if not path.is_absolute() or not path.exists():
                # WHY: a dump pulled from another machine keeps that machine's path in its index; find it beside the index
                path = next(iter(index.parent.rglob(path.name)), index.parent / path.name)
            reason = str(row.get("reason") or "dump")
            # WHY the row's own flag first: since 2026-12-07 a trigger rule over a coded event dumps too ("any coded error:
            # observability.selftest ..."), and the service writes `fault`; older rows only had fault-edge reasons
            fault = bool(row["fault"]) if isinstance(row.get("fault"), bool) else reason.startswith("fault")
            extra: dict[str, Any] = {"reason": reason, "fault": fault, "seconds": seconds}
            label, why = reason, reason
            if _trigger_codes(reason) == {BOX_DUMP_CODE}:
                # this recorder kept its ring because the box said it dumped: the box's reason is in that event, not here
                event = _nearest_before(box_dumps, wall, BOX_DUMP_EVENT_WINDOW_S)
                why = str((event or {}).get("args", {}).get("reason") or "")
                if event is not None and why:
                    label = f"box dump: {why}"
                    extra |= {"box_reason": why, "box_dump": Path(str(event["args"].get("box_path") or "")).stem,
                              "box_event_wall": float(event["wall"])}
            extra["real_fault"] = real_fault(why, fault) if why else None
            items[path.name] = Item(robot, "dump", path.stem, wall - seconds, wall, label, path, source.name, extra)
    for path in sorted(source.dir.glob("**/dump_*.rrd")):
        if path.name not in items:
            try:
                end = path.stat().st_mtime
            except FileNotFoundError:
                continue
            reason = path.stem.split("_", 2)[-1].replace("-", " ")
            fault = reason.startswith("fault")
            items[path.name] = Item(robot, "dump", path.stem, end - 300.0, end, reason, path, source.name,
                                    {"reason": reason, "fault": fault, "seconds": None, "unindexed": True, "real_fault": fault})
    return sorted(items.values(), key=lambda item: item.start)


# ---------------------------------------------------------------- why a dump was taken

BOX_DUMP_CODE = "box.dump"  # the box's recorder told the workstation "I dumped my ring" (its LAN door carries only this)
BOX_DUMP_EVENT_WINDOW_S = 30.0  # the workstation writes its ring 5.0 s after that event (54 of 54, 2026-12-08)
# WHY codes, not rule names: a dump's reason is `<rule name>: <code> <source>`; the rule names are the box's config words,
# the codes are the contract. These two dump the ring with fault=true but are not faults: `arm.phase` at WARN is "the arm
# stopped" (an operator PAUSE: 28 of the box's 54 dumps by 2026-12-08) and an empty streak is "nothing to pick". Anything
# NOT listed stays a fault, so a rule added on the box tomorrow is never buried.
NOT_A_FAULT_CODES = frozenset({"arm.phase", "session.empty_streak_start", "session.empty_streak"})
_TRIGGER = re.compile(r"^(?P<rule>.+): (?P<code>[a-z0-9_]+(?:\.[a-z0-9_]+)+) (?P<source>\S+)$")


def _trigger_parts(reason: str) -> list[tuple[str, str | None]]:
    """A dump reason split into its causes: (text, the coded event's code or None). `a; b; c (+2 more)` is several."""
    parts = []
    for part in re.sub(r" \(\+\d+ more\)$", "", reason).split("; "):
        match = _TRIGGER.match(part.strip())
        parts.append((part.strip(), match["code"] if match else None))
    return parts


def _trigger_codes(reason: str) -> set[str | None]:
    return {code for _, code in _trigger_parts(reason)}


def real_fault(reason: str, fault: bool = True) -> bool | None:
    """Was this dump taken because something went wrong? True: a board's fault code, or a coded event that is not on the
    not-a-fault list (a trip, any coded ERROR). False: the recorder did not flag it (an operator asked for the dump), or
    every cause is "the arm stopped" / an empty streak. None: the reason does not say (a workstation copy of a box dump
    whose `box.dump` event is gone)."""
    if not fault:
        return False
    verdicts: list[bool | None] = []
    for text, code in _trigger_parts(reason):
        if code == BOX_DUMP_CODE:
            verdicts.append(None)
        elif code is None:
            verdicts.append(True)  # `fault can_11 code 33`, or words the recorder flagged as a fault
        else:
            verdicts.append(code not in NOT_A_FAULT_CODES)
    if any(verdict is True for verdict in verdicts):
        return True
    return None if any(verdict is None for verdict in verdicts) else False


def _event_rows(source: RecorderSource) -> list[dict[str, Any]]:
    """Every row of the recorder's coded-event ledger (`events.1.jsonl` then `events.jsonl`), oldest first."""
    rows: list[dict[str, Any]] = []
    seen: set[str] = set()
    for path in (source.dir / "events.1.jsonl", source.dir / "events.jsonl"):
        try:
            lines = path.read_text().splitlines()
        except OSError:
            continue
        for line in lines:
            # WHY: a byte-identical line (same stamp to 100 ns) is one event written twice, not two events. A restarted
            # recorder's box tap logs the box's current phase again under the heartbeat's own stamp (2 of 3087 workstation
            # rows by 2026-12-08, each right after a `box.link_up`).
            if line in seen:
                continue
            seen.add(line)
            try:
                row = json.loads(line)
                row["wall"] = float(row["wall"])
            except (ValueError, KeyError, TypeError):
                continue
            if not isinstance(row.get("args"), Mapping):
                row["args"] = {}
            row["_file"] = path.name
            rows.append(row)
    return rows


def _box_dump_events(source: RecorderSource) -> list[dict[str, Any]]:
    return sorted((row for row in _event_rows(source) if row.get("code") == BOX_DUMP_CODE), key=lambda row: row["wall"])


def _nearest_before(rows: Sequence[Mapping[str, Any]], wall: float, window_s: float) -> Mapping[str, Any] | None:
    near = [row for row in rows if 0.0 <= wall - row["wall"] <= window_s]
    return max(near, key=lambda row: row["wall"]) if near else None


def fold_box_dump_pairs(items: Iterable[Item]) -> list[Item]:
    """The same items with each box dump and the workstation's copy of it as ONE entry (for a listing or a count).

    The entry is the box's own dump (the origin: its reason, its file) over the two rings' span, labelled `<reason> (box
    ring + workstation ring)`, with both files in `extra["files"]`, the copy's id in `extra["copy"]` and the box's own
    write time in `extra["written"]`. A copy whose box
    dump is not here (not pulled yet) stands alone, already labelled with the box's reason."""
    items = list(items)
    originals = {item.id: item for item in items if item.kind == "dump" and not item.extra.get("box_dump")}
    copies: dict[str, Item] = {}
    for item in items:
        twin = originals.get(str(item.extra.get("box_dump") or "")) if item.kind == "dump" else None
        if twin is not None and twin.source != item.source and twin.id not in copies:
            copies[twin.id] = item
    paired = {id(copy) for copy in copies.values()}
    out = []
    for item in items:
        if id(item) in paired:
            continue
        copy = copies.get(item.id) if item.kind == "dump" and originals.get(item.id) is item else None
        if copy is not None:
            files = [str(path) for path in (item.path, copy.path) if path]
            item = dataclasses.replace(item, start=min(item.start, copy.start), end=max(item.end, copy.end),
                                       label=f"{item.label} (box ring + workstation ring)", source=f"{item.source}+{copy.source}",
                                       extra={**item.extra, "files": files, "copy": copy.id, "written": item.end})
        out.append(item)
    return out


def coded_events(robot: str, source: RecorderSource, start: float = float("-inf"), end: float = float("inf")) -> list[Moment]:
    """The recorder's coded events (`events.jsonl`, rolled to `events.1.jsonl`; what `tap.emit` and the trigger rules
    see) as moments, written like the ring's text: ``[code] source: text (arg=value)``. Each keeps its code, args and
    source, so a reader can key on them (the relay dedupe does)."""
    moments: list[Moment] = []
    for row in _event_rows(source):
        t = row["wall"]
        if not start <= t <= end:
            continue
        args = " ".join(f"{name}={value}" for name, value in row["args"].items())
        text = " ".join(part for part in (f"[{row.get('code', '')}]", f"{row['source']}:" if row.get("source") else "",
                                          str(row.get("text", "")), f"({args})" if args else "") if part)
        moments.append(Moment(robot, t, text, str(row.get("level") or "INFO"), None, row["_file"], str(row.get("code") or ""),
                              dict(row["args"]), str(row.get("source") or ""), str(row.get("text", ""))))
    return moments


def session_items(robot: str, source: RecorderSource) -> list[Item]:
    """The box's real sessions pulled under `<dir>/runs/` (box_pull.py over SSH, or remote_pull.py over HTTP): one item each,
    from its folder stamp to its `rc` line, labelled with how it ended."""
    from data_recorder import box_sessions

    items = []
    for session in box_sessions.sessions(source.dir):
        number = f"session {session.number}" if session.number is not None else "session"
        items.append(Item(robot, "session", session.name, session.start, session.end, f"{number}: {session.outcome}",
                          Path(session.path), source.name,
                          {"number": session.number, "rc": session.rc, "attempts": session.attempts, "successes": session.successes,
                           "outcome": session.outcome, "reason": session.reason, "looks": session.looks,
                           "nothing_admissible": session.nothing_admissible, "refusals": dict(session.refusals),
                           "failures": dict(session.failures), "has_timelines": session.has_timelines, "result": session.result,
                           # WHY the box's words ride along: `_session_moments` rebuilds the Session from this dict, and
                           # without end_note a PAUSE-stopped session read "ended: rc 1" instead of "held by PAUSE ..."
                           "end_note": session.end_note, "failure_said": dict(session.failure_said)}))
    return items


def live_endpoint(robot: str, source: RecorderSource) -> LiveEndpoint | None:
    """The recorder's live proxy from its rerun-discovery/1 doc, or None when it has none."""
    if source.discovery is None:
        return None
    try:
        doc = json.loads(Path(source.discovery).read_text())
        from urllib.parse import parse_qs, urlparse

        cell = doc["cell_url"]
        url = parse_qs(urlparse(cell).query)["url"][0]
        return LiveEndpoint(robot, source.name, url, cell, float(doc.get("updated") or 0.0), doc.get("recording_id"))
    except (OSError, ValueError, KeyError, IndexError, TypeError):
        return None


# ---------------------------------------------------------------- script runs (run/1.x)


def _run_roots() -> list[Path]:
    from data_recorder.runs import roots

    return roots()


def run_summaries(roots: Sequence[Path] | None = None, cache: Path | None = None) -> list[dict[str, Any]]:
    """One small dict per run/1.x folder (id, name, robot, deployment, backend, kind, start, end, path), from run.json only.

    Cached in `<cache>/runs.json` by run.json path + mtime, so a second call stats ~800 files and reads none."""
    roots = list(roots) if roots is not None else _run_roots()
    cache = (cache or CACHE) / "runs.json"
    try:
        known: dict[str, Any] = json.loads(cache.read_text())
    except (OSError, ValueError):
        known = {}
    fresh: dict[str, Any] = {}
    out = []
    for root in roots:
        for manifest in Path(root).glob("*/*/run.json"):
            key = str(manifest)
            try:
                mtime = manifest.stat().st_mtime
            except FileNotFoundError:
                continue
            hit = known.get(key)
            if hit and hit.get("mtime") == mtime:
                summary = hit["run"]
            else:
                summary = _summarise(manifest)
                if summary is None:
                    continue
            fresh[key] = {"mtime": mtime, "run": summary}
            out.append(summary)
    if fresh != known:
        try:
            cache.parent.mkdir(parents=True, exist_ok=True)
            temp = cache.with_suffix(f".{os.getpid()}.tmp")
            temp.write_text(json.dumps(fresh))
            os.replace(temp, cache)
        except OSError:
            pass
    return sorted(out, key=lambda run: run["start"])


def _summarise(manifest: Path) -> dict[str, Any] | None:
    try:
        doc = json.loads(manifest.read_text())
    except (OSError, ValueError):
        return None
    if not str(doc.get("schema", "")).startswith("run/1"):
        return None
    try:
        start = parse_time(doc["started_utc"])
    except (KeyError, ValueError):
        return None
    ends = [float(f["t_end"]) for f in doc.get("files", []) if isinstance(f, Mapping) and f.get("t_end") is not None]
    # WHY the chunks' own t_end before ended_utc: runs converted into run/1 later (Nov 25 -> Dec 1) carry the conversion's
    # close time as ended_utc, which made a 4-minute run span six days and claim every dump after it
    end = max(ends) if ends else (parse_time(doc["ended_utc"]) if doc.get("ended_utc") else manifest.stat().st_mtime)
    return {"run_id": doc.get("run_id", manifest.parent.name), "name": doc.get("name", ""), "robot": doc.get("robot"),
            "deployment": doc.get("deployment"), "backend": doc.get("backend"), "kind": doc.get("kind"),
            "host": doc.get("host"), "start": start, "end": max(start, end), "path": str(manifest.parent),
            "status": "done" if doc.get("ended_utc") else "open", "bytes": doc.get("bytes_total"),
            "clock": doc.get("clock"), "t0_epoch": doc.get("t0_epoch")}


def robot_of_run(run: Mapping[str, Any], specs: Iterable[RobotSpec] = ROBOTS) -> str:
    """The robot id a run belongs to: a spec whose match it meets, else `sim:<robot>` for a sim, else its own robot name."""
    for spec in specs:
        for match in spec.runs:
            if all(str(run.get(key)) == str(value) for key, value in match.items()):
                return spec.id
    name = run.get("robot") or run.get("deployment") or "unknown"
    return name if run.get("backend") == "real" and run.get("kind") != "sim" else f"sim:{name}"


def run_items(robot: str | None = None, runs: Sequence[Mapping[str, Any]] | None = None,
              specs: Iterable[RobotSpec] = ROBOTS) -> list[Item]:
    specs = tuple(specs)
    runs = run_summaries() if runs is None else runs
    items = []
    for run in runs:
        owner = robot_of_run(run, specs)
        if robot is not None and owner != robot:
            continue
        items.append(Item(owner, "run", run["run_id"], float(run["start"]), float(run["end"]), run.get("name") or run["run_id"],
                          Path(run["path"]), "runs", {k: run.get(k) for k in ("backend", "kind", "deployment", "status", "host")}))
    return items


# ---------------------------------------------------------------- the catalog


def spec(robot: str, specs: Iterable[RobotSpec] = ROBOTS) -> RobotSpec:
    for candidate in specs:
        if candidate.id == robot:
            return candidate
    return RobotSpec(robot, robot)


def timeline(robot: str, start: float = float("-inf"), end: float = float("inf"), *, kinds: Iterable[str] | None = None,
             specs: Iterable[RobotSpec] = ROBOTS, runs: Sequence[Mapping[str, Any]] | None = None) -> list[Item]:
    """Every kept item of `robot` that overlaps [start, end], in time order."""
    specs = tuple(specs)
    robot_spec = spec(robot, specs)
    items: list[Item] = []
    for source in robot_spec.recorders:
        items += recorder_items(robot, source)
    items += run_items(robot, runs, specs)
    wanted = set(kinds) if kinds else None
    return sorted((item for item in items if item.overlaps(start, end) and (wanted is None or item.kind in wanted)),
                  key=lambda item: (item.start, item.kind))


def run_events(item: Item, limit: int = 2000) -> list[Moment]:
    """A run's `events.jsonl` (run/1.1) as moments; `start`/`end` are epoch (run/1.2), or run-relative before it."""
    path = (item.path or Path()) / "events.jsonl"
    moments: list[Moment] = []
    try:
        lines = path.read_text().splitlines()[:limit]
    except OSError:
        return moments
    for line in lines:
        try:
            row = json.loads(line)
            t = float(row["start"])
        except (ValueError, KeyError, TypeError):
            continue
        if t < 1e9:  # run-relative (before run/1.2): the run's own start is t = 0
            t += item.start
        fields = row.get("fields") or {}
        outcome = fields.get("outcome") or fields.get("stage") or ""
        level = "WARN" if str(outcome).lower() in ("fail", "failed", "error", "missed") else "INFO"
        end = row.get("end")
        end = (float(end) + (item.start if float(end) < 1e9 else 0.0)) if end is not None else None
        detail = outcome or ", ".join(f"{key}={value}" for key, value in list(fields.items())[:3])
        moments.append(Moment(item.robot, t, f"{row.get('name', 'event')}: {detail}".rstrip(": "), level, end, item.id))
    return moments


def events(robot: str, start: float = float("-inf"), end: float = float("inf"), *, items: Sequence[Item] | None = None,
           run_detail: bool = True, specs: Iterable[RobotSpec] = ROBOTS) -> list[Moment]:
    """What happened in the window, as moments, each thing once: each dump (a real fault is ERROR), each coded event the
    robot's recorders received (a workstation relay of something the box's own recorder logged is dropped), each run's
    start and end, and (run_detail) every event the runs wrote."""
    specs = tuple(specs)
    items = timeline(robot, start, end, specs=specs) if items is None else items
    moments: list[Moment] = []
    for source in spec(robot, specs).recorders:
        moments += coded_events(robot, source, start, end)
    moments = drop_relayed(moments, items)
    # WHY drop the box.dump event: the workstation ring it asked for is in the window and now says why the box dumped,
    # so the event would be the same thing a second (with the box's own dump, a third) time
    explained = {item.extra.get("box_event_wall") for item in items if item.kind == "dump"} - {None}
    moments = [m for m in moments if not (m.code == BOX_DUMP_CODE and m.t in explained)]
    for item in fold_box_dump_pairs(item for item in items if item.kind == "dump"):
        moments.append(_dump_moment(item))
    for item in items:
        if item.kind == "session":
            moments += _session_moments(item)
        elif item.kind == "run":
            moments.append(Moment(robot, item.start, f"run start: {item.label}", "INFO", item.end, item.id))
            moments.append(Moment(robot, item.end, f"run end: {item.label} ({item.extra.get('status')})", "INFO", None, item.id))
            if run_detail:
                moments += run_events(item)
    return sorted((m for m in moments if start <= m.t <= end), key=lambda m: m.t)


def _dump_moment(item: Item) -> Moment:
    """One moment per dump (a folded pair is one), when it was written (a pair: when the box wrote its own). ERROR only for a real fault: an
    operator pause or an empty streak is not a problem (INFO); a flagged dump whose reason is not known here is WARN."""
    real = item.extra.get("real_fault", bool(item.extra.get("fault")))
    text = f"dump: {item.label}"
    if real is None:
        text += " (why the box dumped is not recorded here)"
    return Moment(item.robot, float(item.extra.get("written", item.end)), text, {True: "ERROR", None: "WARN", False: "INFO"}[real], None, item.id)


# ---------------------------------------------------------------- one arm, two recorders: each coded event once

RELAY_PREFIX = "box:"  # the workstation's SSH tap (box_tap.py) emits what it reads off the box as source `box:<host>`
RELAYED_CODES = ("arm.phase", "session.start", "session.end")  # what the tap derives from the box's heartbeat
TWIN_WINDOW_S = 3.0  # relay -> box row for the same change: 0.0-1.5 s over 2191 pairs (2026-12-07/08)
SESSION_START_LAG_S = 600.0  # the box stamps session.start when the run folder appears: 40-100 s after the relay's


def drop_relayed(moments: Sequence[Moment], items: Sequence[Item] = ()) -> list[Moment]:
    """`moments` without the copies of one event. Both recorders keep writing; this is the read side's dedupe.

    1. A relayed arm.phase / session.start / session.end (source `box:<host>`) is dropped when the box's own recorder
       logged the same one; the box's row is kept (it has the level, the why, rc, attempts). Each box row stands in for at
       most one relay, and a relay with no twin stays (the box recorder was down, or sampled past a short phase).
           arm.phase      relay text == box args.phase, the box row 0..3 s around it
           session.end    relay args.folder == box args.run; a relay with no folder: same number, same rc, within 3 s
           session.start  relay args.session == box args.n, the box row after it and before the relay's next session.start
    2. A pulled session folder (a `session` item) is the one record of its own start and end: a coded session.start /
       session.end that names the folder is dropped, and so is a relayed start / folder-less end with the same number
       stamped at the folder's own start / end.
    """
    box_rows: dict[str, list[Moment]] = {code: [] for code in RELAYED_CODES}
    relays: dict[str, list[Moment]] = {code: [] for code in RELAYED_CODES}
    for moment in moments:
        if moment.code in RELAYED_CODES:
            (relays if moment.source.startswith(RELAY_PREFIX) else box_rows)[moment.code].append(moment)
    dropped: set[int] = set()
    taken: set[int] = set()

    def pair(relay: Moment, candidates: Iterable[Moment]) -> None:
        free = [row for row in candidates if id(row) not in taken]
        if free:
            taken.add(id(min(free, key=lambda row: abs(row.t - relay.t))))
            dropped.add(id(relay))

    for relay in relays["arm.phase"]:
        phase = relay.said[:200]
        pair(relay, (row for row in box_rows["arm.phase"]
                     if abs(row.t - relay.t) <= TWIN_WINDOW_S and str(row.args.get("phase", ""))[:200] == phase))
    for relay in relays["session.end"]:
        folder = str(relay.args.get("folder") or "")
        if folder:
            pair(relay, (row for row in box_rows["session.end"] if str(row.args.get("run") or "") == folder))
        else:
            pair(relay, (row for row in box_rows["session.end"]
                         if abs(row.t - relay.t) <= TWIN_WINDOW_S
                         and str(row.args.get("n")) == str(relay.args.get("session")) and str(row.args.get("rc")) == str(relay.args.get("rc"))))
    starts = sorted(relays["session.start"], key=lambda m: m.t)
    for index, relay in enumerate(starts):
        until = min(starts[index + 1].t if index + 1 < len(starts) else float("inf"), relay.t + SESSION_START_LAG_S)
        pair(relay, (row for row in box_rows["session.start"]
                     if relay.t <= row.t < until and str(row.args.get("n")) == str(relay.args.get("session"))))

    sessions = {item.id: item for item in items if item.kind == "session"}
    for code in ("session.start", "session.end"):
        for moment in (*box_rows[code], *relays[code]):
            if str(moment.args.get("run") or moment.args.get("folder") or "") in sessions:
                dropped.add(id(moment))
    # a relay that cannot name the folder (a start never can; an end like "rc 1, never flew" does not): same number, and
    # stamped at the folder's own start / end (0.1-0.9 s apart over the 19 sessions of 2026-12-08)
    for code, edge in (("session.start", "start"), ("session.end", "end")):
        for relay in relays[code]:
            if not relay.args.get("folder") and any(
                    str(item.extra.get("number")) == str(relay.args.get("session"))
                    and abs(getattr(item, edge) - relay.t) <= TWIN_WINDOW_S for item in sessions.values()):
                dropped.add(id(relay))
    return [moment for moment in moments if id(moment) not in dropped]


def _session_moments(item: Item) -> list[Moment]:
    """A session item's coded moments, from the facts the item already carries (no file is read again)."""
    from data_recorder import box_sessions

    session = box_sessions.from_dict({**item.extra, "name": item.id, "path": str(item.path), "start": item.start, "end": item.end})
    return [Moment(item.robot, row["t"], row["text"], row["level"], None, item.id, row["code"], row["args"])
            for row in box_sessions.session_moments(session)]


def find_session(name: str, specs: Iterable[RobotSpec] = ROBOTS) -> Item | None:
    """A pulled box session by folder name, its UTC stamp or a unique part of it (`20261207T170808Z`, `170808`)."""
    items = [item for robot_spec in specs for source in robot_spec.recorders for item in session_items(robot_spec.id, source)]
    exact = [item for item in items if item.id == name]
    if exact:
        return exact[0]
    partial = [item for item in items if name in item.id]
    return partial[-1] if partial else None


def last_fault(robot: str, specs: Iterable[RobotSpec] = ROBOTS) -> Item | None:
    """The newest dump of a real fault. With none, the newest flagged dump whose reason is unknown, then the newest
    flagged dump of any kind (its label says it was a stop or an empty streak)."""
    return _last_fault(timeline(robot, kinds=("dump",), specs=specs, runs=[]))


def last_fault_listed(robot: str, specs: Iterable[RobotSpec] = ROBOTS) -> Item | None:
    """`last_fault` as a listing shows it: when that dump is half of a box dump pair, the pair's ONE entry
    (`fold_box_dump_pairs`: the box's own reason, both files, the box's own write time in `extra["written"]`), else the
    dump itself. WHY beside `last_fault`: that one returns a single file's item (the hub and the viewer load it), and for
    a pair it is the workstation copy, written 13 s after the box dumped."""
    dumps = timeline(robot, kinds=("dump",), specs=specs, runs=[])
    fault = _last_fault(dumps)
    if fault is None:
        return None
    for entry in fold_box_dump_pairs(dumps):
        if entry.extra.get("files") and fault.id in (entry.id, entry.extra.get("copy")):
            return entry
    return fault


def _last_fault(items: Iterable[Item]) -> Item | None:
    # WHY real ones first (2026-12-08): the box dumps its ring on every operator PAUSE and on the first empty session of a
    # streak, flagged like a fault; `--last-fault` opened those and the one real board fault of the day sat under them
    rank = {True: 2, None: 1, False: 0}
    dumps = [item for item in items if item.kind == "dump" and item.extra.get("fault")]
    return max(dumps, key=lambda item: (rank[item.extra.get("real_fault", True)], item.end)) if dumps else None


def live(robot: str, specs: Iterable[RobotSpec] = ROBOTS) -> LiveEndpoint | None:
    """The robot's live endpoint when its recorder is running (doc fresh), else None."""
    for source in spec(robot, specs).recorders:
        endpoint = live_endpoint(robot, source)
        if endpoint is not None and endpoint.fresh:
            return endpoint
    return None


def find_run(run_id: str, runs: Sequence[Mapping[str, Any]] | None = None, specs: Iterable[RobotSpec] = ROBOTS) -> Item | None:
    """A run by id, id prefix or unique substring."""
    items = run_items(None, runs, specs)
    exact = [item for item in items if item.id == run_id]
    if exact:
        return exact[0]
    partial = [item for item in items if item.id.startswith(run_id)] or [item for item in items if run_id in item.id]
    return partial[-1] if partial else None


def robots(specs: Iterable[RobotSpec] = ROBOTS, runs: Sequence[Mapping[str, Any]] | None = None,
           include_sims: bool = True) -> list[RobotSummary]:
    """Every robot the catalog knows: the specs, plus every robot id script runs name."""
    specs = tuple(specs)
    runs = run_summaries() if runs is None else runs
    by_robot: dict[str, list[Item]] = {robot_spec.id: [] for robot_spec in specs}
    for robot_spec in specs:
        for source in robot_spec.recorders:
            by_robot[robot_spec.id] += recorder_items(robot_spec.id, source)
    for item in run_items(None, runs, specs):
        by_robot.setdefault(item.robot, []).append(item)
    out = []
    for robot, items in by_robot.items():
        if not include_sims and robot.startswith("sim:"):
            continue
        counts: dict[str, int] = {}
        for item in fold_box_dump_pairs(items):  # a box dump and the workstation's copy of it count as one dump
            counts[item.kind] = counts.get(item.kind, 0) + 1
        out.append(RobotSummary(robot, spec(robot, specs).label, live(robot, specs),
                                min((i.start for i in items), default=None), max((i.end for i in items), default=None),
                                counts, _last_fault(items)))
    return sorted(out, key=lambda summary: (summary.id.startswith("sim:"), summary.id))
