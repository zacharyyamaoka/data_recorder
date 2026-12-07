"""`robot-view`: connect to a robot and see it live AND scroll back through its history, on one timeline, in stock Rerun.

    robot-view                                 the robots the catalog knows (live? history from/to, dumps, runs, last fault)
    robot-view bam-arm                         live, with the last hour of kept history under it (same recording, `wall`)
    robot-view bam-arm --at "2026-12-04 08:00" ±15 min of history around that moment, live attached after it
    robot-view bam-arm --last-fault            the newest fault dump, ±2 min of low-rate log around it, live attached
    robot-view bam-arm --run 20261203T0459     a script run (its MCAP replayed on wall time) with everything kept around it
    robot-view bam-arm --between T0 T1 --find  what happened between T0 and T1 (items + moments), no viewer
    robot-view bam-arm --run 20261207T170808Z  a box session (the mini PC's real repick session): its joints, claw and looks
    robot-view bam-arm --today                 plain text: what the arm is doing now and how today went (no viewer)

How (Zach, 2026-12-07: "in the same timeline you can go live, or just go back to the previous history"):
  1. `catalog` picks the kept files for the window: low-rate segments, dumps, runs (Find).
  2. `rerun rrd filter --drop-timeline t | rerun rrd route --recording-id <live id>` rewrites them, without decoding, into the
     LIVE recording's id. Rerun's viewer merges everything with one recording id into one store, so the files and the live
     gRPC stream become one recording: one `wall` timeline, history on the left, live growing on the right. `t` is dropped
     because each file's `t` restarts at its own zero; `wall` is epoch everywhere (run/1.2's absolute time, the recorder's
     wall).
  3. An overlay recording adds what only the catalog knows: a `run` and a `dump` lane under /stage, one event line per dump,
     run start/end and run event (/events/catalog), and each run's MCAP topics under /run/<topic> on wall time.
  4. The layout is data_recorder's cell blueprint (the live view's own: joints | devices | cameras, stage lanes, events), with
     a `run` tab when the window holds runs and the time panel on `wall`, saved as a .rbl beside the stream.
  5. The native viewer opens bound to loopback on a free port (viewer.py WHY), detached, reading the routed stream on stdin.

WHY no viewer of our own: the brief and the house rule are off-the-shelf first. Rerun already merges sources by recording id
and already has a live/following time panel; this module only chooses files and ids.
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time
import uuid
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from data_recorder import catalog
from data_recorder.catalog import Item, LiveEndpoint, iso, parse_span, parse_time

APPLICATION_ID = "data_recorder"  # schema.APPLICATION_ID, kept literal so `robot-view` with no robot never imports rerun
RUN_ROOT = "/run"
DEFAULT_SPAN = "1h"
AROUND_SPAN = "30m"
FAULT_PAD_S = 120.0
AFTERMATH_S = 5.0  # rigs/bam_arm.toml [ring] after_s: a fault dump is written this long after the fault
RUN_PAD_S = 60.0
MAX_SESSIONS = 6  # box sessions converted into a view (nearest the cursor first); the rest stay lanes and moments
BOX_STATUS_URL = "http://192.168.1.67/api/status"
WARN_BYTES = 2 * 1024**3
KEEP_VIEWS_S = 6 * 3600.0
VIEWER_MEMORY = "16GB"  # WHY explicit: history + the live proxy replay (1 GiB) must both stay in the viewer
SCOPE_BEFORE_S, SCOPE_AFTER_S = 240.0, 60.0  # each plot shows the cursor's last 4 min and next 1 min
DEVICE_FIELDS = ("position_deg", "velocity_deg_s", "temp_c", "voltage", "fault", "mode", "limit")


@dataclasses.dataclass(frozen=True)
class ViewPlan:
    robot: str
    mode: str  # live | at | run | last-fault | between
    start: float
    end: float
    focus: tuple[float, float]  # the span the time panel selects
    items: tuple[Item, ...]
    live: LiveEndpoint | None
    title: str
    cursor: float | None = None  # where the time cursor lands (None: follow live)

    @property
    def files(self) -> list[Path]:
        return [item.path for item in self.items if item.kind in ("lowrate", "dump") and item.path and item.path.exists()]

    @property
    def runs(self) -> list[Item]:
        return [item for item in self.items if item.kind == "run"]

    @property
    def sessions(self) -> list[Item]:
        return [item for item in self.items if item.kind == "session"]

    @property
    def bytes(self) -> int:
        return sum(path.stat().st_size for path in self.files)


# ---------------------------------------------------------------- planning


def plan(robot: str, *, live: bool | None = None, at: str | None = None, run: str | None = None, last_fault: bool = False,
         between: Sequence[str] | None = None, span: str | None = None, now: float | None = None,
         specs: Sequence[catalog.RobotSpec] = catalog.ROBOTS, runs: Sequence[dict] | None = None) -> ViewPlan:
    """Which window to show and which kept items fill it. Live is attached whenever the robot's recorder is running (the
    timeline is one: an old window scrolls forward into live), unless `live=False`."""
    now = time.time() if now is None else now
    endpoint = catalog.live(robot, specs) if live is not False else None
    if run:
        # a box session first when the text names one (its UTC stamp is what people copy), else a run/1.x run
        item = catalog.find_session(run, specs) if re.search(r"\d{6}", run) else None
        item = item or catalog.find_run(run, runs, specs) or catalog.find_session(run, specs)
        if item is None:
            raise LookupError(f"no run or box session matching {run!r} under {catalog._run_roots()} or the robots' recorder folders")
        robot = item.robot
        endpoint = catalog.live(robot, specs) if live is not False else None
        word = "session" if item.kind == "session" else "run"
        start, end, focus, mode, title = item.start - RUN_PAD_S, item.end + RUN_PAD_S, (item.start, item.end), "run", f"{word} {item.id}"
        # WHY a session's end: its plots look back 4 min (the whole ~2 min session) and its last look's frame is on screen
        cursor = item.end if item.kind == "session" else item.start
    elif last_fault:
        item = catalog.last_fault(robot, specs)
        if item is None:
            raise LookupError(f"{robot}: no fault dump in the catalog")
        start, end, focus = item.start - FAULT_PAD_S, item.end + FAULT_PAD_S, (item.start, item.end)
        mode, title = "last-fault", f"last fault: {item.label} ({iso(item.end)})"
        cursor = item.end - AFTERMATH_S
    elif between:
        start, end = parse_time(between[0], now), parse_time(between[1], now)
        focus, mode, title = (start, end), "between", f"{iso(start)} -> {iso(end)}"
        cursor = start
    elif at:
        moment, half = parse_time(at, now), parse_span(span or AROUND_SPAN) / 2
        start, end, focus, mode, title = moment - half, moment + half, (moment - 30.0, moment + 30.0), "at", f"around {iso(moment)}"
        cursor = moment
    else:
        start, end = now - parse_span(span or DEFAULT_SPAN), now
        focus, mode, title = (start, end), "live", "live" if endpoint else "latest (recorder not running)"
        cursor = None if endpoint else end
    items = catalog.timeline(robot, start, end, specs=specs, runs=runs)
    return ViewPlan(robot, mode, start, end, focus, tuple(items), endpoint, f"{robot} · {title}", cursor)


# ---------------------------------------------------------------- the live recording's id


def probe_recording_id(url: str, *, seconds: float = 6.0, binary: str | None = None) -> str | None:
    """The live recording's id, read from the proxy's first StoreInfo: a throwaway `rerun --save` for a moment, then
    `rerun rrd print` on what it caught. Used only when the discovery doc does not publish `recording_id` (a recorder
    started before 2026-12-07)."""
    from data_recorder.viewer import rerun_binary

    binary = binary or rerun_binary()
    with tempfile.TemporaryDirectory(prefix="robot-view-probe-") as folder:
        capture = Path(folder) / "probe.rrd"
        process = subprocess.Popen([binary, "--save", str(capture), "--bind", "127.0.0.1", "--port", "auto", url],
                                   stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                   start_new_session=True)
        try:
            deadline = time.monotonic() + seconds
            found = None
            while time.monotonic() < deadline and found is None:
                time.sleep(0.5)
                if capture.exists() and capture.stat().st_size > 0:
                    found = _first_recording_id(capture, binary)
            return found
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)


_STORE = re.compile(r'StoreId\(\s*Recording,\s*"[^"]*",\s*"([^"]+)"', re.S)


def _first_recording_id(path: Path, binary: str) -> str | None:
    try:
        result = subprocess.run([binary, "rrd", "print", str(path)], capture_output=True, text=True, timeout=30)
    except subprocess.TimeoutExpired:
        return None
    match = _STORE.search(result.stdout)
    return match.group(1) if match else None


def recording_id(view: ViewPlan) -> str:
    """The id history is routed into: the live recording's when live is attached, else a fresh one for this view."""
    if view.live is not None:
        found = view.live.recording_id or probe_recording_id(view.live.url)
        if found:
            return found
    return f"robot-view-{view.robot}-{uuid.uuid4().hex[:8]}"


# ---------------------------------------------------------------- what only the catalog knows: lanes, moments, runs


def write_overlay(view: ViewPlan, path: Path, *, cache: Path | None = None) -> Path:
    """One small .rrd on the `wall` timeline only: the run / dump lanes, the catalog's moments, and each run's topics."""
    import rerun as rr

    stream = rr.RecordingStream(APPLICATION_ID, recording_id=f"robot-view-overlay-{uuid.uuid4().hex[:8]}")
    # WHY in memory, then one write: with stream.save() the file was still being finalised by Rerun's writer thread when
    # `rrd route` read it, and the overlay's lanes and moments silently missed the view (2026-12-07)
    memory = stream.memory_recording()
    levels = {"INFO": rr.TextLogLevel.INFO, "WARN": rr.TextLogLevel.WARN, "ERROR": rr.TextLogLevel.ERROR}

    def at(t: float) -> None:
        stream.set_time("wall", timestamp=t)

    for item in view.items:
        if item.kind == "session":
            at(item.start)
            stream.log("/stage/session", rr.StateChange(state=item.label[:80]))
            at(item.end)
            stream.log("/stage/session", rr.StateChange(state="between sessions"))
        elif item.kind == "run":
            at(item.start)
            stream.log("/stage/run", rr.StateChange(state=f"run: {item.label}"[:80]))
            at(item.end)
            stream.log("/stage/run", rr.StateChange(state="no run"))
        elif item.kind == "dump":
            at(item.start)
            stream.log("/stage/dump", rr.StateChange(state=("fault dump: " if item.extra.get("fault") else "dump: ") + item.label[:60]))
            at(item.end)
            stream.log("/stage/dump", rr.StateChange(state="no dump"))
    for moment in catalog.events(view.robot, view.start, view.end, items=view.items):
        at(moment.t)
        stream.log("/events/catalog", rr.TextLog(moment.text, level=levels.get(moment.level, rr.TextLogLevel.INFO)))
    for item in view.runs:
        _log_run(stream, item, view.start, view.end)
    stream.flush()
    temp = path.with_suffix(".tmp")
    temp.write_bytes(memory.drain_as_bytes())
    os.replace(temp, path)
    return path


def _log_run(stream: Any, item: Item, start: float, end: float) -> None:
    """A run's MCAP messages under /run/<topic>, at their epoch time (run/1.2), through the live sink's own mapping."""
    from data_recorder.live import log_tree
    from data_recorder.runs import read_messages

    try:
        manifest = json.loads((item.path / "run.json").read_text())
    except (OSError, ValueError):
        return
    offset = float(manifest.get("t0_epoch") or item.start) if manifest.get("clock") == "relative" else 0.0
    try:
        for topic, seconds, tree in read_messages(item.path):
            t = seconds + offset
            if t < start or t > end or topic == "/events":
                continue
            stream.set_time("wall", timestamp=t)
            log_tree(stream, RUN_ROOT + "/" + topic.strip("/"), tree, max_text=200)
    except Exception as error:  # noqa: BLE001 - a damaged run must not cost the rest of the view
        print(f"robot-view: run {item.id}: {type(error).__name__}: {error}", file=sys.stderr)


def run_topics(view: ViewPlan) -> list[str]:
    topics: set[str] = set()
    for item in view.runs:
        try:
            manifest = json.loads((item.path / "run.json").read_text())
        except (OSError, ValueError):
            continue
        for entry in manifest.get("files", []):
            topics |= {topic for topic in (entry.get("topics") or {}) if topic != "/events"}
    return sorted(topics)


# ---------------------------------------------------------------- the layout


def _live_tabs(spec: catalog.RobotSpec) -> Any:
    """The recorder's own four-tab layout when its rig says `[live] layout = "live_tabs"`, else None. WHY: in live mode this
    viewer shows the live recording, whose recorder sends live_tabs; sending the history layout here replaced those tabs in
    this window (the blueprint fight of 2026-12-07)."""
    if spec.rig is None or not Path(spec.rig).exists():
        return None
    from data_recorder.config import load_config
    from data_recorder.rerun_layouts import live_tabs_layout
    from data_recorder.robots import JOINT_LABELS

    config = load_config(spec.rig)
    if config.live.layout != "live_tabs":
        return None
    cameras = [tap.camera for tap in config.taps if tap.kind == "jpeg-file" and tap.camera]
    return live_tabs_layout(config)(tuple(JOINT_LABELS), {device.name: () for device in config.devices}, cameras, ())


def blueprint(view: ViewPlan, spec: catalog.RobotSpec) -> Any:
    """data_recorder's cell layout (the live view's own) for this robot's joints, devices and cameras, plus a `run` tab and
    the lanes the overlay adds, with the time panel on `wall`: following live, or paused on the focus span."""
    import rerun.blueprint as rrb

    live_tabs = _live_tabs(spec) if view.mode == "live" else None
    if live_tabs is not None:
        return live_tabs
    from data_recorder.blueprint import _joint_title, camera_views
    from data_recorder.robots import JOINT_LABELS
    from data_recorder.schema import JOINT_FIELDS, device_root, path_part

    devices, cameras = _rig_layout(spec)
    # WHY a window that moves with the cursor (an oscilloscope, Monitor proposal p3, robot_dashboards 2026-12-05): one
    # recording spans days once live and kept history merge, so a plot of everything is a sliver; scrubbing the cursor
    # through history, or following live, shows the last few minutes at readable density.
    scope = [rrb.VisibleTimeRange("wall", start=rrb.TimeRangeBoundary.cursor_relative(seconds=-SCOPE_BEFORE_S),
                                  end=rrb.TimeRangeBoundary.cursor_relative(seconds=SCOPE_AFTER_S))]
    tabs: list[Any] = [rrb.Grid(*(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['positions']}/{path_part(joint)}",
                                                    name=_joint_title(joint), time_ranges=scope) for joint in JOINT_LABELS),
                                name="joints [deg]")]
    tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin="/devices", contents=[f"+ {device_root(device)}/{field}/**" for device in devices],
                                              name=field, time_ranges=scope) for field in DEVICE_FIELDS), name="devices"))
    topics = run_topics(view)
    if topics:
        tabs.insert(0 if view.mode == "run" else len(tabs), rrb.Grid(*(rrb.TimeSeriesView(origin=f"{RUN_ROOT}/{topic.strip('/')}", name=topic, time_ranges=scope)
                                  for topic in topics[:12]), name="run"))
    upper: Any = rrb.Tabs(*tabs)
    views = camera_views(cameras)
    if views:
        upper = rrb.Horizontal(upper, views[0] if len(views) == 1 else rrb.Vertical(*views), column_shares=[3, 2])
    lanes = rrb.Horizontal(
        rrb.StateTimelineView(origin="/", contents=["+ /stage/**", "+ /flags/**"], name="run · dump · stage"),
        rrb.TextLogView(origin="/events", name="events"),
        column_shares=[3, 2],
    )
    following = view.mode == "live" and view.live is not None
    from rerun.encodings import AbsoluteTimeRange

    # a timestamp timeline's TimeInt is epoch nanoseconds
    selection = AbsoluteTimeRange(min=int(view.focus[0] * 1e9), max=int(view.focus[1] * 1e9))
    panel = rrb.TimePanel(timeline="wall", play_state="following" if following else "paused",
                          time_selection=None if following else selection)
    return rrb.Blueprint(rrb.Vertical(upper, lanes, row_shares=[5, 2]), panel, collapse_panels=False)


def _rig_layout(spec: catalog.RobotSpec) -> tuple[list[str], list[str]]:
    if spec.rig is None or not spec.rig.exists():
        return [], []
    from data_recorder.config import load_config

    config = load_config(spec.rig)
    devices = [device.name for device in config.devices if device.name.startswith("can_")]
    cameras = [device.name for device in config.devices if not device.name.startswith("can_")]
    return devices, cameras


# ---------------------------------------------------------------- opening it


@dataclasses.dataclass
class Opened:
    viewer: subprocess.Popen
    pipeline: list[subprocess.Popen]
    server: str
    recording_id: str
    log: Path


def build(view: ViewPlan, workdir: Path) -> tuple[str, Path, Path]:
    """The recording id, the overlay .rrd and the blueprint .rbl for `view`, written into `workdir`."""
    workdir.mkdir(parents=True, exist_ok=True)
    rid = recording_id(view)
    overlay = write_overlay(view, workdir / "overlay.rrd")
    layout = workdir / "layout.rbl"
    blueprint(view, catalog.spec(view.robot)).save(APPLICATION_ID, str(layout))
    return rid, overlay, layout


# where a blueprint store keeps its views and panels (never data paths). WHY the panels (2026-12-07): the four-tab live layout
# sets the blueprint, selection and time panels; a lowrate segment holding it kept those chunks through clean() and
# `rrd route` panicked on it (exit 102), so robot-view could not open live.
BLUEPRINT_ROOTS = ("/view", "/container", "/viewport", "/time_panel", "/selection_panel", "/blueprint_panel", "/top_panel")
CLEAN_CACHE_BYTES = 12 * 1024**3


def blueprint_entities(path: Path, binary: str) -> list[str]:
    """The blueprint entity paths in an .rrd (its views, containers, viewport), read with `rerun rrd print`."""
    result = subprocess.run([binary, "rrd", "print", str(path)], capture_output=True, text=True)
    found = set()
    for line in result.stdout.splitlines():
        if line.startswith("Chunk(") and " - /" in line:
            entity = line.split(" - ", 1)[1].split(" ", 1)[0]
            if entity.startswith(BLUEPRINT_ROOTS):
                found.add(entity)
    return sorted(found)


def clean(path: Path, binary: str, workdir: Path) -> Path:
    """`path` without its blueprint and its per-file `t` timeline, ready to route. A closed file's clean copy is cached
    (by name, size and mtime) so the next view of the same hour is instant; one still being written goes to `workdir`.

    WHY strip the blueprint: `rrd route --recording-id` also renames each file's BLUEPRINT store to that id, and Rerun 0.40's
    writer then panics while closing the stream (`assertion left == right ... chunk_.. != chunk_..`), dropping the last
    chunks it held: a dump lost its final three (aftermath) chunks, a lowrate + dump route lost more (measured 2026-12-07).
    Without blueprint stores the route exits 0 and every data chunk arrives. Our own layout is sent separately anyway."""
    stat = path.stat()
    closed = time.time() - stat.st_mtime > 120
    folder = catalog.CACHE / "clean" if closed else workdir / "clean"
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / f"{path.stem}-{stat.st_size}-{int(stat.st_mtime)}.rrd"
    if target.exists():
        os.utime(target)
        return target
    drops = [arg for entity in blueprint_entities(path, binary) for arg in ("--drop-entity", entity)]
    temp = target.with_suffix(".tmp")
    result = subprocess.run([binary, "rrd", "filter", "--drop-timeline", "t", *drops, str(path), "-o", str(temp)],
                            capture_output=True, text=True)
    if result.returncode != 0:
        temp.unlink(missing_ok=True)
        raise RuntimeError(f"rerun rrd filter {path}: exit {result.returncode}")
    os.replace(temp, target)
    if closed:
        _evict(folder)
    return target


def hours(cleaned: Path, binary: str, start: float, end: float) -> list[tuple[float, float, Path]]:
    """A cleaned, closed segment cut on `wall` at every whole hour, cached beside it: [(start, end, piece)].

    WHY: a low-rate segment stays open while the recorder idles, so one file can span days (lowrate_20261204T202720Z: 3 days,
    407 MB, all but 250 KB of it in its first hour). Loading it whole for "the last hour" fed the viewer 400 MB it never
    showed and took minutes on its stdin (measured 2026-12-07). `rrd split` cuts once; every later window takes its hours."""
    folder = cleaned.with_suffix(".hours")
    manifest = folder / "pieces.json"
    if not manifest.exists():
        folder.mkdir(parents=True, exist_ok=True)
        first = math.floor(start / 3600.0) * 3600.0 + 3600.0
        cuts = [first + 3600.0 * i for i in range(max(0, math.ceil((end - first) / 3600.0)))]
        result = subprocess.run([binary, "rrd", "split", "-o", str(folder), "--timeline", "wall",
                                 *[arg for cut in cuts for arg in ("-t", str(int(cut * 1e9)))], str(cleaned)],
                                capture_output=True, text=True)
        produced = sorted(folder.glob("*.rrd"))
        if result.returncode != 0 or len(produced) != len(cuts) + 1:
            return [(start, end, cleaned)]  # not cut: the whole cleaned file still answers the window
        bounds = [start, *cuts, end]
        rows = [{"start": bounds[i], "end": bounds[i + 1], "file": produced[i].name} for i in range(len(produced))]
        manifest.write_text(json.dumps(rows))
    rows = json.loads(manifest.read_text())
    return [(row["start"], row["end"], folder / row["file"]) for row in rows]


def session_recording(item: Item, cache: Path | None = None) -> Path | None:
    """A box session's joints, claw, boards and looks as an .rrd on `wall` (the repick importer, adapters/repick.py), cached
    by the session's files' mtimes; None when the session has no timelines (only its small files were pulled)."""
    if item.path is None or not item.extra.get("has_timelines"):
        return None
    folder = Path(item.path)
    stamp = max((path.stat().st_mtime for path in folder.iterdir() if path.is_file()), default=0.0)
    target = (cache or catalog.CACHE) / "sessions" / f"{item.id}-{int(stamp)}.rrd"
    if target.exists():
        return target
    from data_recorder.adapters import repick

    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(".tmp.rrd")
    # WHY no arm and no profile: the view's layout has no 3D arm, and profile.json belongs beside a review recording
    repick.convert(folder, temporary, urdf=False, profile=False)
    os.replace(temporary, target)
    return target


def history_inputs(view: ViewPlan, binary: str, workdir: Path) -> list[Path]:
    """The files to route for `view`: each kept file cleaned; a long closed low-rate segment only its hours in the window; the
    MAX_SESSIONS box sessions nearest the cursor as their converted recordings."""
    from concurrent.futures import ThreadPoolExecutor

    items = [item for item in view.items if item.kind in ("lowrate", "dump") and item.path and item.path.exists()]
    focus = view.cursor if view.cursor is not None else view.end
    near = sorted(view.sessions, key=lambda item: 0.0 if item.start <= focus <= item.end else min(abs(item.start - focus), abs(item.end - focus)))
    for item in near[:MAX_SESSIONS]:
        try:
            recording = session_recording(item)
        except Exception as error:  # noqa: BLE001 - one unreadable session must not cost the view
            print(f"robot-view: session {item.id}: {type(error).__name__}: {error}", file=sys.stderr)
            continue
        if recording is not None:
            items.append(dataclasses.replace(item, kind="session-recording", path=recording))

    def one(item: Item) -> list[tuple[float, float, Path]]:
        cleaned = clean(item.path, binary, workdir)
        if item.kind != "lowrate" or cleaned.parent != catalog.CACHE / "clean" or item.end - item.start <= 5400.0:
            return [(item.start, item.end, cleaned)]
        return [(start, end, piece) for start, end, piece in hours(cleaned, binary, item.start, item.end)
                if start <= view.end and end >= view.start]

    with ThreadPoolExecutor(max_workers=4) as pool:
        pieces = [piece for found in pool.map(one, items) for piece in found]
    # WHY nearest the cursor first: the viewer ingests a busy low-rate hour (camera frames) at ~30 s of data per second
    # (measured 2026-12-07, the same from stdin or a gRPC proxy), so the moment asked for must not wait behind the rest
    pieces.sort(key=lambda piece: 0.0 if piece[0] <= focus <= piece[1] else min(abs(piece[0] - focus), abs(piece[1] - focus)))
    return [piece[2] for piece in pieces]


def _evict(folder: Path) -> None:
    """Keep the clean cache under CLEAN_CACHE_BYTES, newest use first; a cleaned file goes with its hours."""
    files = sorted(folder.glob("*.rrd"), key=lambda f: f.stat().st_mtime, reverse=True)
    total = 0
    for file in files:
        pieces = file.with_suffix(".hours")
        parts = list(pieces.iterdir()) if pieces.is_dir() else []
        total += file.stat().st_size + sum(part.stat().st_size for part in parts)
        if total > CLEAN_CACHE_BYTES:
            for part in parts:
                part.unlink(missing_ok=True)
            if parts or pieces.is_dir():
                pieces.rmdir()
            file.unlink(missing_ok=True)


def commands(view: ViewPlan, rid: str, inputs: Sequence[Path], layout: Path, binary: str, history: Path) -> tuple[list[str], list[str]]:
    """(route, viewer) argv. Route merges the cleaned files and the overlay into ONE stream with every store set to `rid`
    and writes `history`; the viewer opens it, the layout and the live proxy.

    Open_view then runs `rrd merge` over the routed file: route keeps one store header per input file, and a viewer that
    already holds the live recording took only the FIRST input's data and dropped the rest (the overlay, a second
    low-rate hour); merged, the history is one store and all of it arrives (measured 2026-12-07).

    WHY a file on the viewer's stdin, not a pipe and not a path: reading a pipe it stopped after the first input's data,
    and a path argument goes through the viewer's catalog, which files the recording under a new application id, so it
    no longer merged with the live recording (both measured 2026-12-07). The same file on stdin does both right."""
    route = [binary, "rrd", "route", "--recording-id", rid, "--application-id", APPLICATION_ID, *map(str, inputs), "-o", str(history)]
    viewer = [binary, "--bind", "127.0.0.1", "--port", "auto", "--memory-limit", VIEWER_MEMORY, "-", str(layout)]  # stdin: `history`
    if view.live is not None:
        viewer.append(view.live.url)
    return route, viewer


def open_view(view: ViewPlan, *, workdir: Path | None = None, binary: str | None = None, confirm_s: float = 15.0,
              extra_args: Sequence[str] = (), settle_s: float = 4.0) -> Opened:
    """Write the routed history, start a NEW native viewer on it (+ live), detached (own session), confirm it listens,
    then make this view's layout active and put the time cursor on the moment."""
    from data_recorder.viewer import rerun_binary

    binary = binary or rerun_binary()
    workdir = workdir or _workdir(view)
    rid, overlay, layout = build(view, workdir)
    history = workdir / "history.rrd"
    cleaned = history_inputs(view, binary, workdir)
    route, viewer = commands(view, rid, [*cleaned, overlay], layout, binary, history)
    merge = [binary, "rrd", "merge", route[route.index("-o") + 1], "-o", str(history)]
    route[route.index("-o") + 1] = str(workdir / "routed.rrd")
    merge[3] = str(workdir / "routed.rrd")
    for argv in (route, merge):
        result = subprocess.run(argv, stdin=subprocess.DEVNULL, capture_output=True, text=True)
        if result.returncode != 0:
            tail = re.sub(r"\x1b\[[0-9;]*m", "", result.stderr).strip().splitlines()[-1:]
            raise RuntimeError(f"rerun rrd {argv[2]} exited {result.returncode}: {tail}")
    (workdir / "routed.rrd").unlink(missing_ok=True)
    log = workdir / "viewer.log"
    with log.open("w") as handle, history.open("rb") as source:
        process = subprocess.Popen([*viewer, *extra_args], stdin=source, stdout=handle, stderr=subprocess.STDOUT,
                                   start_new_session=True)
    # WHY unlink now: the viewer holds the file open on its stdin, so its bytes live until it has read them; nothing else
    # needs this copy (as big as the window's kept files), and the cache does not fill up with them
    history.unlink(missing_ok=True)
    for scratch in (workdir / "clean").glob("*.rrd"):
        scratch.unlink(missing_ok=True)
    deadline = time.monotonic() + confirm_s
    server = "unconfirmed (still starting)"
    while time.monotonic() < deadline:
        text = re.sub(r"\x1b\[[0-9;]*m", "", log.read_text(errors="replace"))
        match = re.search(r"Listening for gRPC connections on (\S+):(\d+)", text)
        if match:
            server = f"{match.group(1)}:{match.group(2)}"
            break
        if process.poll() is not None:
            raise RuntimeError(f"the viewer exited with {process.returncode} (log: {log})")
        time.sleep(0.1)
    if server.startswith("127.0.0.1:"):
        time.sleep(settle_s)
        send_layout(view, rid, server)
    return Opened(process, [], server, rid, log)


def send_layout(view: ViewPlan, rid: str, server: str) -> None:
    """Make this view's layout the active one, sent to the viewer's own server AFTER the files and the live proxy had their
    turn. WHY: every dump, low-rate segment and the live recorder carry the recorder's blueprint and activate it; whichever
    arrives last wins, and the proxy's arrives last. Sent once here, ours wins until the live recorder re-sends its own
    (it does when a new series appears)."""
    import rerun as rr

    stream = rr.RecordingStream(APPLICATION_ID, recording_id=rid)
    try:
        stream.connect_grpc(f"rerun+http://{server}/proxy")
        stream.send_blueprint(blueprint(view, catalog.spec(view.robot)), make_active=True, make_default=True)
        stream.flush(timeout_sec=5.0)
    finally:
        stream.disconnect()
    from rerun.experimental import ViewerClient

    error: Exception | None = None
    for _ in range(40):  # the history may still be loading: a recording with no timelines yet refuses a cursor
        try:
            client = ViewerClient.connect(f"rerun+http://{server}/proxy")
            if view.cursor is None:
                client.set_time("wall", timestamp=time.time(), play=True)  # live: play from now, i.e. follow
            else:
                client.set_time("wall", timestamp=view.cursor, play=False)
            return
        except Exception as caught:  # noqa: BLE001 - the view is still right, only the cursor is not placed
            error = caught
            time.sleep(0.5)
    print(f"robot-view: could not place the time cursor: {type(error).__name__}: {str(error).splitlines()[0]}", file=sys.stderr)


def _workdir(view: ViewPlan) -> Path:
    """Under the cache, one folder per view. Views older than KEEP_VIEWS_S are removed first: each holds a copy of its
    history (history.rrd, as big as the kept files it routed), which the viewer has read by then."""
    root = catalog.CACHE / "views"
    root.mkdir(parents=True, exist_ok=True)
    for old in root.iterdir():
        try:
            if time.time() - old.stat().st_mtime > KEEP_VIEWS_S:
                for child in old.iterdir():
                    child.unlink()
                old.rmdir()
        except OSError:
            pass
    key = hashlib.sha1(f"{view.robot}{view.start}{view.end}{time.time()}".encode()).hexdigest()[:8]
    return root / f"{time.strftime('%Y%m%dT%H%M%S')}-{view.robot}-{view.mode}-{key}"


# ---------------------------------------------------------------- text answers


def describe(view: ViewPlan, moments: bool = True) -> str:
    lines = [f"{view.title}", f"  window  {iso(view.start)} -> {iso(view.end)}",
             f"  live    {view.live.url + ' (' + view.live.source + ')' if view.live else 'not attached'}"]
    if view.mode == "run":
        # a box session's control-cycle record (the trend's row, else measured now): is its 20 ms loop being blocked?
        from data_recorder import control_cycle

        for item in view.sessions:
            if (item.start, item.end) == view.focus and item.path:
                gates = _gates(catalog.spec(view.robot))
                text = control_cycle.describe(item.id, control_cycle.session_record(item.path, gates), gates)
                lines += ["  control " + text.splitlines()[0], *("  " + line for line in text.splitlines()[1:])]
    for item in view.items:
        size = f"{item.extra['bytes'] / 2**20:.0f} MB" if item.extra.get("bytes") else ""
        lines.append(f"  {item.kind:8} {iso(item.start)} -> {iso(item.end)[11:]}  {item.label[:90]}  {size}".rstrip())
    if moments:
        found = catalog.events(view.robot, view.start, view.end, items=view.items)
        if found:
            lines.append(f"  moments ({len(found)}):")
            for moment in found[:40]:
                lines.append(f"    {iso(moment.t)}  {moment.level:5}  {moment.text[:160]}")
            if len(found) > 40:
                lines.append(f"    ... {len(found) - 40} more (--json for all)")
    return "\n".join(lines)


def describe_robots(summaries: Sequence[catalog.RobotSummary]) -> str:
    lines = []
    for summary in summaries:
        counts = ", ".join(f"{n} {kind}{'s' if n != 1 else ''}" for kind, n in sorted(summary.counts.items()))
        live = f"LIVE {summary.live.url}" if summary.live else "not live"
        lines.append(f"{summary.id:28} {live:44} {iso(summary.first)} -> {iso(summary.last)}  {counts}")
        if summary.last_fault:
            lines.append(f"{'':28} last fault {iso(summary.last_fault.end)}: {summary.last_fault.label[:80]}")
    return "\n".join(lines)


# ---------------------------------------------------------------- today, at a glance


def box_status(url: str = BOX_STATUS_URL, timeout: float = 4.0) -> dict[str, Any] | None:
    """The box's status page (bam-cell-provisioning release/status), or None when it does not answer."""
    import urllib.request

    try:
        with urllib.request.urlopen(url, timeout=timeout) as response:
            return json.load(response)
    except (OSError, ValueError):
        return None


def _ago(seconds: float) -> str:
    seconds = max(0.0, seconds)
    if seconds < 90:
        return f"{seconds:.0f} s ago"
    if seconds < 5400:
        return f"{seconds / 60:.0f} min ago"
    return f"{seconds / 3600:.1f} h ago"


def _clock(t: float) -> str:
    return time.strftime("%H:%M", time.localtime(t))


def _last_attempt(item: Item) -> float | None:
    """The newest cycle's wall start in a session's attempts.jsonl, else the session's end."""
    newest = None
    try:
        with (Path(item.path) / "attempts.jsonl").open() as handle:
            for line in handle:
                if '"wall_start"' not in line:
                    continue
                try:
                    newest = max(newest or 0.0, float(json.loads(line)["wall_start"]))
                except (ValueError, KeyError, TypeError):
                    continue
    except (OSError, TypeError):
        pass
    return newest or item.end


def today(robot: str, *, since: float | None = None, now: float | None = None, status: dict[str, Any] | None | bool = True,
          specs: Sequence[catalog.RobotSpec] = catalog.ROBOTS) -> str:
    """What the robot is doing right now and how the day has gone, in plain words with the codes in brackets: the box's live
    phase, sessions since local midnight, attempts and picks, how the sessions ended, why the looks found nothing, the time of
    the last attempt, the box's free disk and how fresh the pulled copy is. `status`: True fetches the box's status page."""
    from collections import Counter

    from data_recorder import box_sessions

    now = time.time() if now is None else now
    if since is None:
        midnight = time.localtime(now)
        since = time.mktime((midnight.tm_year, midnight.tm_mon, midnight.tm_mday, 0, 0, 0, 0, 0, -1))
    robot_spec = catalog.spec(robot, specs)
    items = [item for source in robot_spec.recorders for item in catalog.session_items(robot, source)
             if item.start >= since and item.start <= now]
    items.sort(key=lambda item: item.start)
    lines = [f"{robot_spec.label} [{robot}] - {time.strftime('%a %d %b, %H:%M %Z', time.localtime(now))}", ""]

    # right now: the box's own status page, else the newest phase the pulled container log holds
    if status is True:
        status = box_status()
    arm = (status or {}).get("arm") if isinstance(status, dict) else None
    if arm:
        age = arm.get("age_seconds")
        stale = " (STALE)" if arm.get("stale") else ""
        lock = ((status or {}).get("update_lock") or {}).get("phase")
        lines.append(f"  Right now     {arm.get('phase') or arm.get('mode') or '?'}  (mode {arm.get('mode')}, "
                     f"status {age:.0f} s old{stale}{'; ' + lock if lock else ''})")
    else:
        newest = None
        for source in robot_spec.recorders:
            phase = box_sessions.last_phase(source.dir / "arm_log")
            if phase and (newest is None or phase.t > newest.t):
                newest = phase
        said = f"last seen: session {newest.number}: {newest.text[:60]} ({_ago(now - newest.t)}, pulled log)" if newest else "no phase pulled yet"
        lines.append(f"  Right now     the box's status page did not answer; {said}")

    if not items:
        lines.append(f"  Today         no sessions pulled since {_clock(since)}")
    else:
        attempts = sum(item.extra.get("attempts") or 0 for item in items)
        picked = sum(item.extra.get("successes") or 0 for item in items)
        with_attempts = [item for item in items if item.extra.get("attempts")]
        gaps = sorted(b.start - a.start for a, b in zip(items, items[1:]))
        every = f"; a new session every {gaps[len(gaps) // 2] / 60:.1f} min (median)" if gaps else ""
        lines.append(f"  Today         {len(items)} sessions since {_clock(since)}: {attempts} pick attempts in {len(with_attempts)} of them, "
                     f"{picked} picked{every}")
        if with_attempts:
            last = _last_attempt(with_attempts[-1])
            lines.append(f"  Last attempt  {_clock(last)} ({_ago(now - last)}), {with_attempts[-1].id}")
        else:
            lines.append("  Last attempt  none today")
        zero = len(items) - len(with_attempts)
        if zero:
            lines.append(f"                {zero} of {len(items)} sessions ({100 * zero / len(items):.0f} %) ended without trying a pick")
        lines += control_lines(robot_spec, items)
        lines += ["", "  How the sessions ended"]
        outcomes = Counter(item.extra.get("outcome") or "?" for item in items)
        for outcome, count in outcomes.most_common(6):
            lines.append(f"    {count:5d}  {_outcome_words(outcome)}")
        rcs = Counter("unknown" if item.extra.get("rc") is None else str(item.extra.get("rc")) for item in items)
        lines.append("           exit codes: " + ", ".join(f"rc {rc} x{n}" for rc, n in rcs.most_common()))
        reasons: Counter[str] = Counter()
        looks = 0
        for item in items:
            reasons.update(item.extra.get("refusals") or {})
            looks += item.extra.get("looks") or 0
        if reasons:
            lines += ["", f"  Why looks found nothing to pick ({sum(reasons.values())} of {looks} looks)"]
            for code, count in reasons.most_common(5):
                lines.append(f"    {count:5d}  {box_sessions.reason_words(code)}  [{code}]")
        lines += ["", f"  Newest        {items[-1].label} at {_clock(items[-1].start)} ({items[-1].id})"]

    for source in robot_spec.recorders:
        try:
            pulled = json.loads((source.dir / "box_status.json").read_text())
        except (OSError, ValueError):
            continue
        free, size = pulled.get("free_bytes"), pulled.get("size_bytes")
        if free and size:
            lines.append(f"  Box disk      {free / 1e9:.0f} GB free of {size / 1e9:.0f} GB ({100 * free / size:.0f} %), as of the last pull")
        ok = pulled.get("last_ok")
        lines.append(f"  Pulled        {'last good pull ' + _ago(now - ok) if ok else 'no good pull yet'} into {source.dir}"
                     + ("" if pulled.get("ok") else f"; the last pull FAILED: {(pulled.get('unreachable') or '; '.join(pulled.get('errors') or []))[:80]}"))
    return "\n".join(lines)


def _gates(robot_spec: catalog.RobotSpec) -> Any:
    from data_recorder.config import ConfigError, ControlCycleConfig, load_config

    try:
        return load_config(robot_spec.rig).control_cycle if robot_spec.rig and robot_spec.rig.exists() else ControlCycleConfig()
    except (OSError, ConfigError):
        return ControlCycleConfig()


def control_lines(robot_spec: catalog.RobotSpec, items: Sequence[Item], worst: int = 3) -> list[str]:
    """The control loop's health over these sessions in one line (control_cycle.combine + grade), then the sessions that were
    not green, worst first. Sessions not in the trend yet are left out and counted."""
    from data_recorder import control_cycle

    gates = _gates(robot_spec)
    trend: dict[str, dict[str, Any]] = {}
    for source in robot_spec.recorders:
        trend.update(control_cycle.read_trend(source.dir))
    kept = [(item, control_cycle.cycle_of(trend[item.id])) for item in items if item.id in trend]
    if not kept:
        return [f"  Control loop  no control-cycle record yet for these {len(items)} sessions [{control_cycle.EVENT_CODE}]"]
    day = control_cycle.combine(cycle for _item, cycle in kept)
    verdicts = [(item, cycle, control_cycle.grade(cycle, gates)) for item, cycle in kept]
    counts = {level: sum(verdict.level == level for _i, _c, verdict in verdicts) for level in ("green", "yellow", "red", "unknown")}
    tally = ", ".join(f"{n} {level}" for level, n in counts.items() if n)
    missing = len(items) - len(kept)
    lines = [f"  Control loop  {control_cycle.sentence(day, control_cycle.grade(day, gates)).removeprefix('control loop: ')}",
             f"                over {len(kept)} sessions ({tally}{f'; {missing} not recorded yet' if missing else ''}); "
             f"p99.9 and USB p99 are the median session's"]
    rank = {"red": 0, "yellow": 1, "unknown": 2}
    bad = sorted((row for row in verdicts if row[2].level != "green"),
                 key=lambda row: (rank[row[2].level], -(row[1].late_fraction or 0.0)))
    for item, cycle, verdict in bad[:worst]:
        lines.append(f"                {verdict.level:7} {_clock(item.start)} {item.id.rsplit('_', 1)[-1]}: "
                     f"{control_cycle.sentence(cycle, verdict).removeprefix('control loop: ')}")
    return lines


def _outcome_words(outcome: str) -> str:
    """`nothing admissible (TOO_WIDE)` -> `nothing admissible to pick: item wider than the open jaws  [pick.nothing_admissible: TOO_WIDE]`."""
    from data_recorder import box_sessions

    match = re.match(r"nothing admissible \((\w+)\)", outcome)
    if match:
        return f"nothing it could pick, mostly {box_sessions.reason_words(match.group(1))}  [pick.nothing_admissible: {match.group(1)}]"
    match = re.match(r"attempted, nothing held \((\w+)\)", outcome)
    if match:
        return f"tried to pick, held nothing: mostly {box_sessions.reason_words(match.group(1))}  [pick.attempts: {match.group(1)}]"
    words = {"picked": "picked at least one item  [pick.attempts]", "attempted, nothing held": "tried to pick, held nothing  [pick.attempts]",
             "nothing seen": "saw no item  [pick.nothing_seen]", "running": "still running  [session.start]"}
    return words.get(outcome, f"{outcome}  [session.end]")


def foxglove_live(discovery: Path | None = None) -> dict[str, Any] | None:
    """The running recorder's Foxglove backend as its discovery doc publishes it (`url`, `open`, `remote_access`, `channels`),
    or None when the service is down, stale, or runs without the "foxglove" backend (rig TOML `[live] backends`)."""
    from data_recorder import live

    try:
        document = json.loads(Path(discovery or live.DISCOVERY).expanduser().read_text())
    except (OSError, ValueError):
        return None
    if time.time() - float(document.get("updated", 0)) > live.SERVICE_FRESH_S:
        return None
    fox = document.get("foxglove")
    return fox if isinstance(fox, dict) and fox.get("url") else None


def _print_foxglove(robot: str | None, *, as_json: bool = False, discovery: Path | None = None) -> int:
    """`robot-view bam-arm --foxglove`. WHY print, never open: nothing an agent or script starts takes Zach's focus; the link
    is one click for him (app.foxglove.dev -> this connection, any layout from the layout menu)."""
    fox = foxglove_live(discovery)
    if as_json:
        print(json.dumps({"robot": robot, "foxglove": fox}, indent=1))
        return 0 if fox else 1
    if fox is None:
        print("robot-view: the recorder is not streaming to Foxglove (service down, or rig TOML [live] backends lacks "
              '"foxglove")', file=sys.stderr)
        return 1
    print(f"{robot or 'robot'} live in Foxglove: {fox['url']}")
    print(f"  open: {fox['open']}")
    print(f"  remote access: {fox.get('remote_access', 'off')}")
    print(f"  topics: {', '.join(fox.get('channels') or []) or '(none yet)'}")
    return 0


def foxglove_app_command(websocket_url: str, app: str | None = None) -> list[str] | None:
    """The command that opens `websocket_url` in the installed Foxglove desktop app (its `foxglove://open` link, the same
    `ds` / `ds.url` keys as the web link), or None when the app is not installed."""
    import shutil

    app = app or shutil.which("foxglove-studio") or shutil.which("foxglove")
    return [app, f"foxglove://open?ds=foxglove-websocket&ds.url={websocket_url}"] if app else None


def _open_foxglove(robot: str | None, *, discovery: Path | None = None) -> int:
    """`robot-view bam-arm --foxglove --open`: the desktop launcher's command ("BAM Arm Live (Foxglove)").
    WHY a separate flag: plain `--foxglove` never opens anything (agents use it); this one is Zach's own click, and it reads
    the port from the discovery doc because the recorder falls back to a free port when 8765 is taken."""
    import subprocess

    fox = foxglove_live(discovery)
    if fox is None:
        return _print_foxglove(robot, discovery=discovery)
    command = foxglove_app_command(fox["url"])
    if command is None:
        print(f"robot-view: the Foxglove desktop app is not installed; open {fox['open']}", file=sys.stderr)
        return 1
    subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                     start_new_session=True)
    print(f"{robot or 'robot'} live in Foxglove: {fox['url']} (opening the desktop app)")
    return 0


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="robot-view", description="A robot, live and its whole history, on one Rerun timeline.")
    parser.add_argument("robot", nargs="?", help="robot id (no robot: list the robots)")
    when = parser.add_mutually_exclusive_group()
    when.add_argument("--live", action="store_true", help="live plus the last --span of history (the default)")
    when.add_argument("--at", metavar="TIME", help="around a moment: ISO local time, epoch, or '2h ago' / '-90m'")
    when.add_argument("--run", metavar="ID", help="a script run (run/1.x id, prefix or unique part)")
    when.add_argument("--last-fault", action="store_true", help="the newest fault dump")
    when.add_argument("--between", nargs=2, metavar=("T0", "T1"))
    when.add_argument("--today", action="store_true", help="plain text: what the arm is doing now and how today went (box sessions)")
    parser.add_argument("--since", metavar="TIME", help="with --today: count from this moment instead of local midnight")
    parser.add_argument("--span", help=f"history length (--live: default {DEFAULT_SPAN}; --at: whole window, default {AROUND_SPAN})")
    parser.add_argument("--no-live", action="store_true", help="history only, even when the recorder is running")
    parser.add_argument("--find", action="store_true", help="print what the window holds (items and moments); open nothing")
    parser.add_argument("--json", action="store_true", help="with --find or no robot: JSON")
    parser.add_argument("--sims", action="store_true", help="list sim robots too")
    parser.add_argument("--foxglove", action="store_true",
                        help="print where the running recorder streams this robot to Foxglove (ws:// URL + app link); open nothing")
    parser.add_argument("--open", action="store_true",
                        help="with --foxglove: open that connection in the Foxglove desktop app (the launcher's command)")
    return parser


def _plan_from(args: argparse.Namespace) -> ViewPlan:
    return plan(args.robot or "", live=False if args.no_live else None, at=args.at, run=args.run,
                last_fault=args.last_fault, between=args.between, span=args.span)


def argparse_view(argv: Sequence[str]) -> ViewPlan:
    """The ViewPlan the same command line would open (docs/capture_robot_view.py drives the viewer with it)."""
    return _plan_from(_parser().parse_args(list(argv)))


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)

    if not args.robot and not args.run and not args.today:
        summaries = catalog.robots(include_sims=args.sims)
        if args.json:
            print(json.dumps([{"id": s.id, "label": s.label, "live": s.live.url if s.live else None, "first": s.first, "last": s.last,
                               "counts": s.counts, "last_fault": s.last_fault.as_json() if s.last_fault else None}
                              for s in summaries], indent=1))
        else:
            print(describe_robots(summaries))
            if not args.sims:
                print("(sim robots hidden: --sims)")
        return 0
    if args.today:
        print(today(args.robot or "bam-arm", since=parse_time(args.since) if args.since else None))
        return 0
    if args.foxglove:
        if args.open:
            return _open_foxglove(args.robot)
        return _print_foxglove(args.robot, as_json=args.json)
    try:
        view = _plan_from(args)
    except (LookupError, ValueError) as error:
        print(f"robot-view: {error}", file=sys.stderr)
        return 1
    if args.find:
        if args.json:
            print(json.dumps({"robot": view.robot, "start": view.start, "end": view.end, "live": view.live.url if view.live else None,
                              "items": [item.as_json() for item in view.items],
                              "moments": [dataclasses.asdict(m) for m in catalog.events(view.robot, view.start, view.end, items=view.items)]},
                             indent=1, default=str))
        else:
            print(describe(view))
        return 0
    if not view.files and not view.runs and not view.sessions and view.live is None:
        print(f"robot-view: {view.robot}: nothing kept between {iso(view.start)} and {iso(view.end)}, and not live", file=sys.stderr)
        return 1
    if view.bytes > WARN_BYTES:
        print(f"robot-view: loading {view.bytes / 2**30:.1f} GiB of history (narrow it with --span)", file=sys.stderr)
    print(describe(view, moments=False))
    try:
        opened = open_view(view)
    except RuntimeError as error:
        print(f"robot-view: {error}", file=sys.stderr)
        return 1
    print(f"viewer opened: pid {opened.viewer.pid}, its own server on {opened.server}, recording {opened.recording_id}"
          f"{' (history + live)' if view.live else ''}; log {opened.log}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
