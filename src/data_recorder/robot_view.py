"""`robot-view`: connect to a robot and see it live AND scroll back through its history, on one timeline, in stock Rerun.

    robot-view                                 the robots the catalog knows (live? history from/to, dumps, runs, last fault)
    robot-view bam-arm                         live, with the last hour of kept history under it (same recording, `wall`)
    robot-view bam-arm --no-history            live only, nothing loaded from the archive (the fastest way to see the arm)
    robot-view bam-arm --at "2026-12-04 08:00" ±15 min of history around that moment, live attached after it
    robot-view bam-arm --last-fault            the newest fault dump, ±2 min of low-rate log around it, live attached
    robot-view bam-arm --run 20261203T0459     a script run (its MCAP replayed on wall time) with everything kept around it
    robot-view bam-arm --between T0 T1 --find  what happened between T0 and T1 (items + moments), no viewer
    robot-view bam-arm --run 20261207T170808Z  a box session (the mini PC's real repick session): its joints, claw and looks
    robot-view bam-arm --today                 plain text: what the arm is doing now and how today went (no viewer)
    robot-view bam-arm --now                   one screen: STATE (phase, the box's why, last 10 min) apart from HEALTH (no viewer)

How (Zach, 2026-12-07: "in the same timeline you can go live, or just go back to the previous history"):
  1. `catalog` picks the kept files for the window: low-rate segments, dumps, runs (Find).
  2. The native viewer opens FIRST, bound to loopback on a free port (viewer.py WHY), detached, on the live proxy when the
     recorder runs, with this view's layout (step 4). Then, in the foreground of `robot-view` with a progress line at least
     every 5 s, each kept file is compacted (`rerun rrd optimize`, cached for closed files), cut to the window on `wall` and
     streamed over the viewer's own gRPC server into the LIVE recording's id. Rerun's viewer merges everything with one
     recording id into one store, so history and the live stream become one recording: one `wall` timeline, history on the
     left, live growing on the right. `t` is dropped because each file's `t` restarts at its own zero; `wall` is epoch
     everywhere (run/1.2's absolute time, the recorder's wall). `--no-history` skips this step.
  3. An overlay recording adds what only the catalog knows: a `run` and a `dump` lane under /stage, one event line per dump,
     run start/end and run event (/events/catalog), and each run's MCAP topics under /run/<topic> on wall time.
  4. The layout is data_recorder's cell blueprint (the live view's own: joints | devices | cameras, stage lanes, events), with
     a `run` tab when the window holds runs and the time panel on `wall`, saved as a .rbl beside the stream.
  5. Past a byte budget, or when compacting a file would not fit in free memory, the files farthest from the cursor are
     skipped with a printed reason: a long span degrades to a shorter history, never to an OOM kill.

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
import struct
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from collections.abc import Mapping, Sequence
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
         specs: Sequence[catalog.RobotSpec] = catalog.ROBOTS, runs: Sequence[dict] | None = None, history: bool = True) -> ViewPlan:
    """Which window to show and which kept items fill it. Live is attached whenever the robot's recorder is running (the
    timeline is one: an old window scrolls forward into live), unless `live=False`. `history=False` (live only) skips the
    catalog: the plan carries no items."""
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
        # WHY the listed entry: a box dump and the workstation's copy of it are one fault; the header says the box's own
        # reason and when the BOX dumped (the copy is written 13 s later), and the window spans both rings
        item = catalog.last_fault_listed(robot, specs)
        if item is None:
            raise LookupError(f"{robot}: no fault dump in the catalog")
        start, end, focus = item.start - FAULT_PAD_S, item.end + FAULT_PAD_S, (item.start, item.end)
        mode, title = "last-fault", fault_title(item)
        cursor = float(item.extra.get("written", item.end)) - AFTERMATH_S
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
    items = catalog.timeline(robot, start, end, specs=specs, runs=runs) if history else []
    return ViewPlan(robot, mode, start, end, focus, tuple(items), endpoint, f"{robot} · {title}", cursor)


def is_real_fault(item: Item) -> bool | None:
    """The catalog's verdict on a dump: True a fault (a board's fault code, a trip, a coded ERROR), False not one (an
    operator pause, an empty streak, a dump somebody asked for), None flagged but its cause is not recorded here. An item
    from before the flag existed falls back to what its recorder flagged."""
    return item.extra.get("real_fault", bool(item.extra.get("fault")))


def dump_words(item: Item) -> str:
    """What a dump is called in a lane or a listing. Only a real fault is a "fault dump": the box dumps its ring on every
    operator PAUSE too, flagged the same way, and calling those faults buried the real ones."""
    return {True: "fault dump", False: "dump", None: "dump (cause not recorded here)"}[is_real_fault(item)]


def fault_title(item: Item) -> str:
    """The --last-fault header: the reason, and when the dump was written (a box dump pair: when the BOX wrote its own).
    When the catalog holds no real fault it says so, and names what it is showing instead."""
    pair = bool(item.extra.get("files"))
    reason = item.label.removesuffix(" (box ring + workstation ring)")
    written = iso(float(item.extra.get("written", item.end)))
    when = f"the box dumped at {written}; box ring + workstation ring" if pair else f"dumped at {written}"
    real = is_real_fault(item)
    if real is True:
        return f"last fault: {reason} ({when})"
    if real is None:
        return f"no known fault in the catalog; newest flagged dump, cause not recorded here: {reason} ({when})"
    return f"no real fault in the catalog; newest flagged dump: {reason} ({when})"


def _short(text: str, limit: int) -> str:
    """`text`, or its first `limit` characters and an ellipsis (a cut is shown, never silent)."""
    return text if len(text) <= limit else text[:limit] + "…"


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
            stream.log("/stage/dump", rr.StateChange(state=f"{dump_words(item)}: {_short(item.label, 60)}"))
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
    if (manifest.get("tags") or {}).get("source") == "data-recorder audio":
        # WHY skipped (2026-12-08): Rerun plays no sound, and the microphone's level is already in the recorder's own
        # logs as device scalars; reading 0.6 GB of PCM per hour here would only make the view slow. Foxglove plays it.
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


def body_renames(view: ViewPlan) -> dict[str, str]:
    """Low-rate joint paths -> the four tabs' Body paths, in live mode with the recorder's `live_tabs` layout; else {}.

    WHY: the Body tab plots `/robot/<part path>/position|velocity/real`, which mind_feed.py logs from the LIVE joints only;
    the low-rate log keeps the same joints, in the same degrees, under `/positions_deg/<joint>/real`. Filed under the Body's
    paths, history shows in the Body plots instead of under entities no tab draws (seen 2026-12-07: empty Body plots)."""
    spec = catalog.spec(view.robot)
    if view.mode != "live" or spec.rig is None or not Path(spec.rig).exists():
        return {}
    from data_recorder.config import load_config

    if load_config(spec.rig).live.layout != "live_tabs":
        return {}
    from data_recorder import mind_feed, rerun_layouts
    from data_recorder.schema import JOINT_FIELDS, path_part

    body = rerun_layouts.body_parts(mind_feed.LIGHT_URDF)
    renames = {}
    for joint, part in body.joint_paths.items():
        renames[f"/{JOINT_FIELDS['positions']}/{path_part(joint)}/{rerun_layouts.DOMAIN}"] = rerun_layouts.robot_signal_path(part, "position")
        renames[f"/{JOINT_FIELDS['velocities']}/{path_part(joint)}/{rerun_layouts.DOMAIN}"] = rerun_layouts.robot_signal_path(part, "velocity")
    return renames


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


# ---------------------------------------------------------------- opening it: live first, history streamed in after
#
# WHY live first (Zach, 2026-12-07 16:25: "nothing comes up"): the viewer used to open only after the window's kept files were
# cleaned, routed and merged (`rrd merge` at 3.7 GB RSS for a 10 min span, 1.5-5 min of silence on a 5 GB-free machine, OOM
# killed for the default span). Now the window opens on the live recording (or empty, in a history mode) within seconds, and
# history follows into the SAME recording id over the viewer's own gRPC server, file by file, with a progress line each.

COMPACT_CACHE_BYTES = 12 * 1024**3
HISTORY_BUDGET_BYTES = int(1.5 * 1024**3)  # raw bytes one view may compact; the slices farthest from the cursor past it are skipped
MEMORY_RESERVE_BYTES = int(1.5 * 1024**3)  # left free for the viewer and the peers while compacting
# WHY 0.8: `rerun rrd optimize` peak RSS measured 2026-12-07: 206 MB on a 482 MB low-rate log (scalars only), 326 MB on a
# 446 MB one with camera frames; 0.8 x the input covers both with margin
COMPACT_RSS_PER_BYTE = 0.8
SLICE_BYTES = 64 * 2**20  # a kept file is compacted in byte slices of whole messages, only those the window needs
HEAD_BYTES = 2 * 2**20  # the first slice: the series' static names and colours are logged when they first appear
SLICE_MARGIN_S = 120.0  # a slice's time range is estimated from its first timed chunk; this much slack either side
DROP_TIMELINES = ("t", "log_time")  # `t` restarts at each file's zero; `log_time` made the viewer show "529 s latency"
DROP_ENTITY_ROOTS = ("/__properties",)  # a file's recording properties must not overwrite the live recording's
PROGRESS_S = 5.0  # never silent for longer than this while history is prepared
MAX_COMPACTIONS = 3  # rrd optimize processes at once (each <= ~0.1 GB on a slice), fewer when free memory says so
RRD_HEADER = 12  # "RRF2" + version + options; then messages framed as (kind: u64, length: u64, payload)
_FRAME = struct.Struct("<QQ")
_MESSAGE_KINDS = (1, 2, 3)  # SetStoreInfo, ArrowMsg, BlueprintActivationCommand; anything else is the end (footer)


@dataclasses.dataclass
class Opened:
    viewer: subprocess.Popen
    pipeline: list[subprocess.Popen]  # kept for callers that stop it (always empty since history is streamed)
    server: str
    recording_id: str | None
    log: Path
    history: HistoryResult | None = None


@dataclasses.dataclass(frozen=True)
class Slice:
    """Whole messages [start, end) of a kept .rrd, with the wall time of its first timed chunk (None: not known)."""

    path: Path
    start: int
    end: int
    first_wall: float | None = None
    head: bool = False

    @property
    def bytes(self) -> int:
        return self.end - self.start

    @property
    def target(self) -> Path:
        return _slice_folder(self.path) / f"{self.start}-{self.end}.rrd"

    @property
    def cached(self) -> bool:
        return self.target.exists()


@dataclasses.dataclass(frozen=True)
class HistoryPlan:
    """What one view loads: kept files (nearest the cursor first) with the slices of each that the window needs, box
    sessions, and what it skips, with why."""

    files: tuple[Item, ...]
    slices: tuple[tuple[Slice, ...], ...]
    sessions: tuple[Item, ...]
    skipped: tuple[tuple[Item, str], ...]

    @property
    def bytes(self) -> int:
        return sum(piece.bytes for pieces in self.slices for piece in pieces)

    @property
    def to_compact(self) -> list[Slice]:
        return [piece for pieces in self.slices for piece in pieces if not piece.cached]


@dataclasses.dataclass
class HistoryResult:
    loaded: list[Item]
    skipped: list[tuple[Item, str]]
    covered_s: float
    window_s: float
    seconds: float


def _distance(item: Item, focus: float) -> float:
    return 0.0 if item.start <= focus <= item.end else min(abs(item.start - focus), abs(item.end - focus))


def _mem_available() -> int:
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith("MemAvailable:"):
                return int(line.split()[1]) * 1024
    except (OSError, ValueError, IndexError):
        pass
    return 4 * 1024**3


def _slice_folder(path: Path) -> Path:
    """One cache folder per kept file. WHY keyed by name and first bytes, not size/mtime: kept files only ever grow (the
    recorder appends), so a slice of whole messages already written never changes and stays valid while the file grows."""
    with path.open("rb") as handle:
        identity = hashlib.sha1(handle.read(4096)).hexdigest()[:10]
    return catalog.CACHE / "compact" / f"{path.stem}-{identity}"


def _scan(path: Path) -> dict[str, Any]:
    """The file's message index, extended from where the last view stopped: the slice cuts, the end of the last whole
    message, and the store-info messages (the prelude every slice needs to decode on its own)."""
    folder = _slice_folder(path)
    index_path = folder / "index.json"
    try:
        index = json.loads(index_path.read_text())
    except (OSError, ValueError):
        index = {"cuts": [RRD_HEADER], "scanned": RRD_HEADER, "prelude": "", "walls": {}}
    if index["scanned"] > path.stat().st_size:
        index = {"cuts": [RRD_HEADER], "scanned": RRD_HEADER, "prelude": "", "walls": {}}  # rewritten, not appended
    prelude = bytearray.fromhex(index["prelude"])
    cuts, offset, size = index["cuts"], index["scanned"], path.stat().st_size
    # WHY buffered blocks, not mmap or a read per message: only the 16-byte frames are needed, and an mmap of a 0.6 GB file
    # counted its pages in this process's RSS (629 MB peak, measured 2026-12-07)
    with path.open("rb", buffering=0) as handle:
        block, base = b"", offset
        while True:
            at = offset - base
            if at + _FRAME.size > len(block):
                if offset + _FRAME.size > size:
                    break
                handle.seek(offset)
                block, base, at = handle.read(8 * 2**20), offset, 0
                if len(block) < _FRAME.size:
                    break
            kind, length = _FRAME.unpack_from(block, at)
            if kind not in _MESSAGE_KINDS or offset + _FRAME.size + length > size:
                break  # the footer of a closed file, or the message the recorder is writing right now
            if kind == 1:
                handle.seek(offset)
                prelude += handle.read(_FRAME.size + length)
                block, base = b"", offset  # the handle moved: refill at the next frame
            if offset - cuts[-1] >= (HEAD_BYTES if len(cuts) == 1 else SLICE_BYTES):
                cuts.append(offset)
            offset += _FRAME.size + length
    index.update(cuts=cuts, scanned=offset, prelude=prelude.hex())
    folder.mkdir(parents=True, exist_ok=True)
    temp = index_path.with_suffix(".tmp")
    temp.write_text(json.dumps(index))
    os.replace(temp, index_path)
    return index


def _slice_bytes(path: Path, prelude: bytes, start: int, end: int) -> bytes:
    """A stand-alone .rrd of messages [start, end): the file's header, its store infos, then those messages."""
    with path.open("rb") as handle:
        header = handle.read(RRD_HEADER)
        handle.seek(start)
        return header + prelude + handle.read(end - start)


def _first_wall(path: Path, prelude: bytes, start: int, end: int) -> float | None:
    """The wall time of the first timed chunk in [start, end), read from its first ~256 KB only."""
    import warnings

    from rerun.chunk import RrdReader

    with path.open("rb") as handle:
        handle.seek(start)
        block = handle.read(min(end - start, 256 * 1024))
    whole, offset = bytearray(), 0
    while offset + _FRAME.size <= len(block):
        _kind, length = _FRAME.unpack_from(block, offset)
        if offset + _FRAME.size + length > len(block):
            break
        whole += block[offset:offset + _FRAME.size + length]
        offset += _FRAME.size + length
    with tempfile.NamedTemporaryFile(suffix=".rrd") as probe:
        probe.write(_slice_bytes(path, prelude, 0, 0) + bytes(whole))
        probe.flush()
        try:
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                for chunk in RrdReader(probe.name).stream():
                    if not chunk.is_static and "wall" in chunk.timeline_names:
                        walls = chunk.to_record_batch().column("wall").cast("int64").to_pylist()
                        found = [w for w in walls if w is not None]
                        if found:
                            return min(found) / 1e9
        except Exception:  # noqa: BLE001 - unknown: the slice is taken (conservative)
            return None
    return None


def window_slices(path: Path, start: float, end: float) -> tuple[Slice, ...]:
    """The slices of `path` the window [start, end] needs: the head (static names and colours) and every slice whose time
    range, estimated from first timed chunks (the recorder appends in time order), meets the window +- SLICE_MARGIN_S.

    WHY slices (2026-12-07): a 10 min window of a 50 min, 480 MB low-rate log needs ~1/5 of its bytes; compacting the whole
    file took 12-24 s, compacting only the slices the window meets takes a few seconds, and each slice is cached for good."""
    index = _scan(path)
    prelude = bytes.fromhex(index["prelude"])
    bounds = [*index["cuts"], index["scanned"]]
    pieces = [(bounds[i], bounds[i + 1]) for i in range(len(bounds) - 1) if bounds[i + 1] > bounds[i]]
    walls: dict[str, float | None] = index.setdefault("walls", {})
    firsts = []
    for low, high in pieces:
        key = str(low)
        if key not in walls or walls[key] is None:
            walls[key] = _first_wall(path, prelude, low, high)
        firsts.append(walls[key])
    folder = _slice_folder(path)
    (folder / "index.json").write_text(json.dumps(index))
    taken = []
    for i, (low, high) in enumerate(pieces):
        first = firsts[i]
        following = next((w for w in firsts[i + 1:] if w is not None), None)
        head = i == 0
        meets = first is None or (first <= end + SLICE_MARGIN_S and (following is None or following >= start - SLICE_MARGIN_S))
        if head or meets:
            taken.append(Slice(path, low, high, first, head))
    return tuple(taken)


def history_plan(view: ViewPlan, *, budget: int = HISTORY_BUDGET_BYTES, available: int | None = None,
                 slicer: Any = None) -> HistoryPlan:
    """The kept files that overlap the window, nearest the cursor first, each with only the slices the window needs, within
    a byte budget of slices still to compact and the free memory; the rest skipped with a reason, so a long span degrades
    to a shorter history instead of being OOM-killed."""
    slicer = slicer or window_slices
    focus = view.cursor if view.cursor is not None else view.end
    files = sorted((item for item in view.items if item.kind in ("lowrate", "dump") and item.path and item.path.exists()
                    and item.overlaps(view.start, view.end)), key=lambda item: _distance(item, focus))
    available = _mem_available() if available is None else available
    take: list[Item] = []
    slices: list[tuple[Slice, ...]] = []
    skipped: list[tuple[Item, str]] = []
    total = 0
    for item in files:
        try:
            pieces = tuple(slicer(item.path, view.start, view.end))
        except Exception as error:  # noqa: BLE001 - an unreadable file is skipped, the rest still load
            skipped.append((item, f"cannot index it: {type(error).__name__}: {error}"))
            continue
        fresh = [piece for piece in pieces if not piece.cached]
        cost = sum(piece.bytes for piece in fresh)
        need = int(max((piece.bytes for piece in fresh), default=0) * COMPACT_RSS_PER_BYTE)
        if cost and total + cost > budget:
            done = covered(take, view.start, view.end)
            skipped.append((item, f"over the {budget / 2**30:.1f} GiB history budget ({cost / 2**20:.0f} MB to compact; "
                                  f"{_minutes(done)} nearer the cursor already taken)"))
        elif need > available - MEMORY_RESERVE_BYTES:
            skipped.append((item, f"compacting a {max(piece.bytes for piece in fresh) / 2**20:.0f} MB slice needs ~{need / 2**20:.0f} MB, "
                                  f"only {max(0, available - MEMORY_RESERVE_BYTES) / 2**20:.0f} MB can be spared"))
        else:
            take.append(item)
            slices.append(pieces)
            total += cost
    near = sorted(view.sessions, key=lambda item: _distance(item, focus))
    return HistoryPlan(tuple(take), tuple(slices), tuple(near[:MAX_SESSIONS]), tuple(skipped))


def covered(items: Sequence[Item], start: float, end: float) -> float:
    """Seconds of [start, end] that `items` cover together (overlaps counted once)."""
    spans = sorted((max(item.start, start), min(item.end, end)) for item in items if item.overlaps(start, end))
    total, reach = 0.0, start
    for low, high in spans:
        low = max(low, reach)
        if high > low:
            total += high - low
            reach = high
    return total


def _minutes(seconds: float) -> str:
    return f"{seconds / 60:.0f} min" if seconds < 5400 else f"{seconds / 3600:.1f} h"


def compact(piece: Slice, binary: str) -> Path:
    """One slice compacted with `rerun rrd optimize` (stdin -> cache), once for good.

    WHY: the low-rate log writes one chunk per sample (352 k chunks of ~1.2 KiB for 50 min, 1.6 KiB of each Arrow schema), so a
    482 MB file holds ~16 MB once compacted (measured 2026-12-07); the old clean -> route -> merge of whole files took
    minutes and 3.7 GB."""
    target = piece.target
    if target.exists():
        os.utime(target)
        return target
    target.parent.mkdir(parents=True, exist_ok=True)
    prelude = bytes.fromhex(json.loads((target.parent / "index.json").read_text())["prelude"])
    temp = target.with_suffix(f".{os.getpid()}.{threading.get_ident()}.tmp")
    with tempfile.TemporaryFile() as errors:
        process = subprocess.Popen([binary, "rrd", "optimize", "--continue-on-error", "-o", str(temp)], stdin=subprocess.PIPE,
                                   stdout=subprocess.DEVNULL, stderr=errors)
        try:
            # WHY streamed in blocks: a slice held whole in this process cost 64 MB per running compaction
            with piece.path.open("rb") as source:
                process.stdin.write(_slice_bytes(piece.path, prelude, 0, 0))
                source.seek(piece.start)
                left = piece.bytes
                while left > 0:
                    block = source.read(min(left, 4 * 2**20))
                    if not block:
                        break
                    process.stdin.write(block)
                    left -= len(block)
        except BrokenPipeError:
            pass
        finally:
            process.stdin.close()
            code = process.wait()
        if code != 0:
            temp.unlink(missing_ok=True)
            errors.seek(0)
            tail = re.sub(r"\x1b\[[0-9;]*m", "", errors.read().decode(errors="replace")).strip().splitlines()[-1:]
            raise RuntimeError(f"rerun rrd optimize exited {code}: {tail}")
    os.replace(temp, target)
    _evict(catalog.CACHE / "compact")
    return target


def window_chunks(path: Path, start: float, end: float, renames: Mapping[str, str] | None = None) -> Any:
    """`path`'s recording store cut to [start, end] on `wall`, without `t`/`log_time` and recording properties, as a lazy
    chunk stream. Only the first recording store is read, so a file's blueprint never reaches the viewer (it used to win the
    layout fight, and it made `rrd route` panic)."""
    import warnings

    import pyarrow as pa
    import pyarrow.compute as pc
    from rerun.chunk import Chunk, RrdReader

    low, high = int(start * 1e9), int(end * 1e9)

    renames = renames or {}

    def keep(chunk: Any) -> list[Any]:
        entity = str(chunk.entity_path)
        if entity.startswith(DROP_ENTITY_ROOTS):
            return []
        if chunk.is_static:
            return [] if entity in renames else [chunk]  # the renamed series keep the live feed's own names and colours
        if "wall" not in chunk.timeline_names:
            return []
        batch = chunk.to_record_batch()
        wall = batch.column("wall").cast(pa.int64())
        inside = pc.and_(pc.greater_equal(wall, low), pc.less_equal(wall, high))
        kept = pc.sum(inside).as_py() or 0
        if kept == 0:
            return []
        if kept < batch.num_rows:
            batch = batch.filter(inside)
        dropped = [name for name in batch.schema.names if name in DROP_TIMELINES]
        if dropped:
            batch = batch.drop_columns(dropped)
        chunks = Chunk.from_record_batch(batch)
        return [piece.with_entity_path(renames[entity]) for piece in chunks] if entity in renames else chunks

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # "RRD file has no footer": the recorder's still-open file; stream() reads it fine
        reader = RrdReader(str(path))
    return reader.stream().flat_map(keep)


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


def _evict(folder: Path) -> None:
    """Keep the compacted cache under COMPACT_CACHE_BYTES, newest use first."""
    total = 0
    for file in sorted(folder.rglob("*.rrd"), key=lambda f: f.stat().st_mtime, reverse=True):
        total += file.stat().st_size
        if total > COMPACT_CACHE_BYTES:
            file.unlink(missing_ok=True)


def viewer_argv(view: ViewPlan, layout: Path, binary: str) -> list[str]:
    """The native viewer: loopback, a free port, our layout, and the live proxy when live is attached. No history on its
    stdin: history is streamed into its own server once the window is up (open_view)."""
    argv = [binary, "--bind", "127.0.0.1", "--port", "auto", "--memory-limit", VIEWER_MEMORY, str(layout)]
    if view.live is not None:
        argv.append(view.live.url)
    return argv


def launch_viewer(view: ViewPlan, workdir: Path, binary: str, *, extra_args: Sequence[str] = (),
                  confirm_s: float = 15.0) -> tuple[subprocess.Popen, str, Path]:
    """Write the layout, start a NEW native viewer (detached, own session) and wait until its server listens."""
    workdir.mkdir(parents=True, exist_ok=True)
    layout = workdir / "layout.rbl"
    blueprint(view, catalog.spec(view.robot)).save(APPLICATION_ID, str(layout))
    log = workdir / "viewer.log"
    with log.open("w") as handle:
        process = subprocess.Popen([*viewer_argv(view, layout, binary), *extra_args], stdin=subprocess.DEVNULL, stdout=handle,
                                   stderr=subprocess.STDOUT, start_new_session=True)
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
    return process, server, log


def load_history(view: ViewPlan, rid: str, server: str, *, binary: str, workdir: Path, say: Any = print,
                 plan_: HistoryPlan | None = None) -> HistoryResult:
    """Compact the slices the window needs (up to MAX_COMPACTIONS at once), cut each to the window and stream it into the
    viewer's recording `rid` as soon as it is ready, with a line at least every PROGRESS_S."""
    import rerun as rr
    from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait

    began = time.monotonic()
    if plan_ is None:
        files = [item for item in view.items if item.kind in ("lowrate", "dump") and item.path and item.path.exists()]
        say(f"history: finding the slices of {len(files)} kept file{'s' if len(files) != 1 else ''} the window needs ...")
        plan_ = history_plan(view)
    skipped = list(plan_.skipped)
    for item, reason in plan_.skipped:
        say(f"history: skipping {item.path.name if item.path else item.id}: {reason}")
    fresh = plan_.to_compact
    jobs = len(plan_.files) + len(plan_.sessions)
    say(f"history: preparing {len(plan_.files)} file{'s' if len(plan_.files) != 1 else ''}"
        + (f" + {len(plan_.sessions)} box sessions" if plan_.sessions else "")
        + f": {plan_.bytes / 2**20:.0f} MB of them meet the window, {sum(p.bytes for p in fresh) / 2**20:.0f} MB to compact "
          f"({len(fresh)} slices; the rest cached) ...")
    try:
        renames = body_renames(view)
    except Exception as error:  # noqa: BLE001 - history still loads, under its own paths
        renames = {}
        say(f"history: joints stay under /positions_deg (Body paths unknown: {type(error).__name__}: {error})")
    stream = rr.RecordingStream(APPLICATION_ID, recording_id=rid, send_properties=False)
    stream.connect_grpc(f"rerun+http://{server}/proxy")
    loaded: list[Item] = []
    try:
        overlay = write_overlay(view, workdir / "overlay.rrd")
        stream.send_chunks(window_chunks(overlay, view.start, view.end))
        # WHY biggest first: the wait is the longest compaction, so it starts first; the memory gate counts every compaction
        # that may run together
        order = sorted(((item, piece) for item, pieces in zip(plan_.files, plan_.slices) for piece in pieces),
                       key=lambda pair: (pair[1].cached, -pair[1].bytes))
        needs = sorted((piece.bytes * COMPACT_RSS_PER_BYTE for piece in fresh), reverse=True)
        spare = _mem_available() - MEMORY_RESERVE_BYTES
        workers = max([1, *(k for k in range(1, MAX_COMPACTIONS + 1) if sum(needs[:k]) <= spare)])
        left = {item.id: len(pieces) for item, pieces in zip(plan_.files, plan_.slices)}
        failed: set[str] = set()
        with ThreadPoolExecutor(max_workers=workers) as pool:
            futures = {pool.submit(compact, piece, binary): item for item, piece in order}
            futures |= {pool.submit(session_recording, item): item for item in plan_.sessions}
            pending = set(futures)
            last_said = time.monotonic()
            while pending:
                done, pending = wait(pending, timeout=PROGRESS_S, return_when=FIRST_COMPLETED)
                if time.monotonic() - last_said >= PROGRESS_S:
                    say(f"history: still compacting ({time.monotonic() - began:.0f} s, {len(futures) - len(pending)} of "
                        f"{len(futures)} pieces sent)")
                    last_said = time.monotonic()
                for future in done:
                    item = futures[future]
                    name = item.path.name if item.kind != "session" and item.path else f"session {item.id}"
                    try:
                        path = future.result()
                        if path is not None:
                            stream.send_chunks(window_chunks(path, view.start, view.end, renames))
                    except Exception as error:  # noqa: BLE001 - one unreadable piece must not cost the rest
                        if item.id not in failed:
                            failed.add(item.id)
                            skipped.append((item, f"{type(error).__name__}: {error}"))
                            say(f"history: skipping {name}: {type(error).__name__}: {error}")
                        continue
                    if item.kind == "session":
                        loaded.append(item)
                        continue
                    left[item.id] -= 1
                    if left[item.id] == 0 and item.id not in failed:
                        loaded.append(item)
                        span = min(item.end, view.end) - max(item.start, view.start)
                        say(f"history: {name}: {_minutes(span)} in the window, sent ({time.monotonic() - began:.0f} s)")
                        last_said = time.monotonic()
        stream.flush(timeout_sec=60.0)
    finally:
        stream.disconnect()
    window = view.end - view.start
    result = HistoryResult(loaded, skipped, covered([i for i in loaded if i.kind != "session"], view.start, view.end),
                           window, time.monotonic() - began)
    if loaded:
        say(f"history: loaded {_minutes(result.covered_s)} of the {_minutes(window)} window ({len(loaded)} of {jobs} items) "
            f"in {result.seconds:.0f} s" + (f"; skipped {len(skipped)} (above)" if skipped else ""))
    else:
        reason = "; ".join(sorted({r for _i, r in skipped})) or "nothing kept in the window"
        say(f"history: skipped: {reason}")
    return result


def open_view(view: ViewPlan, *, workdir: Path | None = None, binary: str | None = None, confirm_s: float = 15.0,
              extra_args: Sequence[str] = (), history: bool = True, say: Any = print) -> Opened:
    """Open the viewer FIRST (on live when attached, with this view's layout), then stream the window's history into the
    same recording, then place the time cursor (a history mode) or keep following live."""
    from data_recorder.viewer import rerun_binary

    began = time.monotonic()
    binary = binary or rerun_binary()
    workdir = workdir or _workdir(view)
    process, server, log = launch_viewer(view, workdir, binary, extra_args=extra_args, confirm_s=confirm_s)
    local = server.startswith("127.0.0.1:")
    say(f"viewer open ({'live' if view.live else view.mode}) in {time.monotonic() - began:.1f} s: pid {process.pid}, server {server}")
    rid = recording_id(view) if (history or view.live is not None) else None
    if local and rid:
        send_layout(view, rid, server)
    if view.live is not None and local:
        place_cursor(view, server)  # follow live now; history arriving later does not move it
    opened = Opened(process, [], server, rid, log)
    if history and local and rid:
        opened.history = load_history(view, rid, server, binary=binary, workdir=workdir, say=say)
        # WHY again in live mode: the cursor placed at open lands inside what the live proxy's replay held then and plays at
        # 1x from there; with history in, "now" is put back under it (measured 2026-12-07: 10 min behind without this)
        place_cursor(view, server)
    elif history and not local:
        say(f"history: skipped: the viewer's server did not confirm within {confirm_s:.0f} s (log: {log})")
    return opened


def send_layout(view: ViewPlan, rid: str, server: str) -> None:
    """Make this view's layout the active one on the viewer's own server. WHY: the live recorder sends its blueprint through
    the proxy and activates it; ours, sent after the viewer is up, wins until the recorder re-sends its own (it does when a
    new series appears). History files' blueprints are never sent (window_chunks reads only the recording store)."""
    import rerun as rr

    stream = rr.RecordingStream(APPLICATION_ID, recording_id=rid, send_properties=False)
    try:
        stream.connect_grpc(f"rerun+http://{server}/proxy")
        stream.send_blueprint(blueprint(view, catalog.spec(view.robot)), make_active=True, make_default=True)
        stream.flush(timeout_sec=5.0)
    finally:
        stream.disconnect()


def place_cursor(view: ViewPlan, server: str, tries: int = 40) -> None:
    """Follow live (cursor None) or put the time cursor on the view's moment."""
    from rerun.experimental import ViewerClient

    error: Exception | None = None
    for _ in range(tries):  # a recording with no timelines yet refuses a cursor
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
    """Under the cache, one folder per view (its layout, overlay, viewer log). Views older than KEEP_VIEWS_S are removed."""
    import shutil

    root = catalog.CACHE / "views"
    root.mkdir(parents=True, exist_ok=True)
    for old in root.iterdir():
        try:
            if time.time() - old.stat().st_mtime > KEEP_VIEWS_S:
                shutil.rmtree(old)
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
    # WHY folded here and nowhere a file is loaded: a box dump and the workstation's copy of it are one event, so a
    # listing shows one row; `view.items` keeps both, because the viewer and the hub read each ring's file
    for item in catalog.fold_box_dump_pairs(view.items):
        size = f"{item.extra['bytes'] / 2**20:.0f} MB" if item.extra.get("bytes") else ""
        lines.append(f"  {item.kind:8} {iso(item.start)} -> {iso(item.end)[11:]}  {_short(item.label, 110)}  {size}".rstrip())
    if moments:
        happened = catalog.events(view.robot, view.start, view.end, items=view.items)
        if happened:
            lines.append(f"  moments ({len(happened)}):")
            for moment in happened[:40]:
                lines.append(f"    {iso(moment.t)}  {moment.level:5}  {_short(moment.text, 160)}")
            if len(happened) > 40:
                lines.append(f"    ... {len(happened) - 40} more (--json for all)")
    return "\n".join(lines)


def found(view: ViewPlan) -> dict[str, Any]:
    """`--find --json`: the window, its items as a listing shows them (a box dump pair is ONE item holding both files in
    `extra["files"]`) and its moments."""
    return {"robot": view.robot, "start": view.start, "end": view.end, "live": view.live.url if view.live else None,
            "items": [item.as_json() for item in catalog.fold_box_dump_pairs(view.items)],
            "moments": [dataclasses.asdict(m) for m in catalog.events(view.robot, view.start, view.end, items=view.items)]}


def describe_robots(summaries: Sequence[catalog.RobotSummary]) -> str:
    lines = []
    for summary in summaries:
        counts = ", ".join(f"{n} {kind}{'s' if n != 1 else ''}" for kind, n in sorted(summary.counts.items()))
        live = f"LIVE {summary.live.url}" if summary.live else "not live"
        lines.append(f"{summary.id:28} {live:44} {iso(summary.first)} -> {iso(summary.last)}  {counts}")
        if summary.last_fault:
            head = {True: "last fault", False: "newest flagged dump (not a fault)",
                    None: "newest flagged dump (cause not recorded here)"}[is_real_fault(summary.last_fault)]
            lines.append(f"{'':28} {head} {iso(summary.last_fault.end)}: {_short(summary.last_fault.label, 80)}")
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
    phase and its own stated reason, sessions since local midnight (those that flew AND those that ended at planning),
    attempts and picks, how the sessions ended (rows sum to the headline), why the looks found nothing, the time of the last
    attempt, the box's free disk and how fresh the pulled copy is. `status`: True fetches the box's status page."""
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
    # WHY the arm log too: a session that ends "nothing admissible to plan" makes no folder, so the folders alone showed 19
    # of the 43 sessions the arm started on 2026-12-08
    plan_ends, unended = _sessions_without_a_folder(robot_spec, since, now, {item.id for item in items})
    lines = [f"{robot_spec.label} [{robot}] - {time.strftime('%a %d %b, %H:%M %Z', time.localtime(now))}", ""]

    # right now: the box's own status page, else the newest phase the pulled container log holds
    if status is True:
        status = box_status()
    arm = (status or {}).get("arm") if isinstance(status, dict) else None
    if arm:
        age = arm.get("age_seconds")
        stale = " (STALE)" if arm.get("stale") else ""
        lock = ((status or {}).get("update_lock") or {}).get("phase")
        # the box's own stated reason, verbatim: on a hold it IS the answer to "why is it not picking"
        why = str(arm.get("why") or "").strip()
        lines.append(f"  Right now     {arm.get('phase') or arm.get('mode') or '?'} - {'why: ' + why if why else 'why: not stated by the box'}  "
                     f"(mode {arm.get('mode')}, status {_age_s(age)} old{stale}{'; update lock: ' + lock if lock else ''})")
    else:
        newest = None
        for source in robot_spec.recorders:
            phase = box_sessions.last_phase(source.dir / "arm_log")
            if phase and (newest is None or phase.t > newest.t):
                newest = phase
        said = f"last seen: session {newest.number}: {newest.text[:60]} ({_ago(now - newest.t)}, pulled log)" if newest else "no phase pulled yet"
        lines.append(f"  Right now     the box's status page did not answer; {said}")

    total = len(items) + len(plan_ends)
    if not total:
        lines.append(f"  Today         no sessions pulled since {_clock(since)}")
    else:
        attempts = sum(item.extra.get("attempts") or 0 for item in items)
        picked = sum(item.extra.get("successes") or 0 for item in items)
        with_attempts = [item for item in items if item.extra.get("attempts")]
        started = sorted([item.start for item in items] + [end.start for end in plan_ends])
        gaps = sorted(b - a for a, b in zip(started, started[1:]))
        every = f"; a new session every {gaps[len(gaps) // 2] / 60:.1f} min (median)" if gaps else ""
        lines.append(f"  Today         {total} sessions since {_clock(since)}: {attempts} pick attempts in {len(with_attempts)} of them, "
                     f"{picked} picked{every}")
        if with_attempts:
            last = _last_attempt(with_attempts[-1])
            lines.append(f"  Last attempt  {_clock(last)} ({_ago(now - last)}), {with_attempts[-1].id}")
        else:
            lines.append("  Last attempt  none today")
        zero = total - len(with_attempts)
        if zero:
            lines.append(f"                {zero} of {total} sessions ({100 * zero / total:.0f} %) ended without trying a pick")
        if items:
            lines += control_lines(robot_spec, items)
        lines += ["", "  How the sessions ended"]
        outcomes = Counter(item.extra.get("outcome") or "?" for item in items)
        if plan_ends:
            outcomes[PLANNING_END] = len(plan_ends)
        # WHY every row or a counted remainder: the rows must sum to the headline (2026-12-08 they showed 18 of 19)
        ranked = outcomes.most_common()
        said = {code: words for item in items for code, words in (item.extra.get("failure_said") or {}).items()}
        for outcome, count in ranked[:OUTCOME_ROWS]:
            lines.append(f"    {count:5d}  {_outcome_words(outcome, said)}")
        if ranked[OUTCOME_ROWS:]:
            lines.append(f"    {sum(count for _o, count in ranked[OUTCOME_ROWS:]):5d}  ended {len(ranked) - OUTCOME_ROWS} other ways, each rarer than the rows above")
        rcs = Counter("unknown" if item.extra.get("rc") is None else str(item.extra.get("rc")) for item in items)
        if rcs:
            lines.append("           exit codes: " + ", ".join(f"rc {rc} x{n}" for rc, n in rcs.most_common())
                         + (f"; {len(plan_ends)} ended at planning (no exit code)" if plan_ends else ""))
        else:
            lines.append(f"           exit codes: none ({len(plan_ends)} ended at planning, which has no exit code)")
        reasons: Counter[str] = Counter()
        looks = 0
        for item in items:
            reasons.update(item.extra.get("refusals") or {})
            looks += item.extra.get("looks") or 0
        if reasons:
            lines += ["", f"  Why looks found nothing to pick ({sum(reasons.values())} of {looks} looks)"]
            ranked_reasons = reasons.most_common()
            for code, count in ranked_reasons[:REASON_ROWS]:
                lines.append(f"    {count:5d}  {box_sessions.reason_words(code)}  [{code}]")
            if ranked_reasons[REASON_ROWS:]:
                lines.append(f"    {sum(count for _c, count in ranked_reasons[REASON_ROWS:]):5d}  {len(ranked_reasons) - REASON_ROWS} rarer reasons")
        if plan_ends:
            lines += ["", f"  Why sessions ended at planning ({len(plan_ends)})"]
            for code, count in Counter(end.reason for end in plan_ends).most_common():
                lines.append(f"    {count:5d}  {box_sessions.reason_words(code)}  [{code}]")
        if items:
            lines += ["", f"  Newest        {items[-1].label} at {_clock(items[-1].start)} ({items[-1].id})"]
    if unended:
        newest = unended[-1]
        said = (newest.last.text if newest.last else "planning")[:60]
        lines.append(f"  Not ended     {len(unended)} more started and {'has' if len(unended) == 1 else 'have'} no end line yet in the pulled arm "
                     f"log (running, or the container was replaced); newest: session {newest.number}: {said} ({_ago(now - newest.t)})")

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


PLANNING_END = "ended at planning"
OUTCOME_ROWS = 10  # endings listed by name; the rest are one counted row, so the rows always sum to the headline
REASON_ROWS = 6


def _age_s(seconds: Any) -> str:
    """`4 s`, `10 min`, `2.1 h`; `?` for an age the page did not give."""
    if not isinstance(seconds, (int, float)):
        return "?"
    return _ago(float(seconds)).removesuffix(" ago")


def _sessions_without_a_folder(robot_spec: catalog.RobotSpec, since: float, now: float, pulled: set[str]) -> tuple[list[Any], list[Any]]:
    """From the pulled arm log, the sessions started in [since, now] that the session folders do not show: those that ended
    at planning (box_sessions.PlanningEnd) and the starts with no end line (or whose folder is not pulled yet)."""
    from data_recorder import box_sessions

    plan_ends: list[Any] = []
    unended: list[Any] = []
    for source in robot_spec.recorders:
        phases = box_sessions.read_arm_log(source.dir / "arm_log")
        if not phases:
            continue
        plan_ends += [end for end in box_sessions.planning_ends(source.dir, phases) if since <= end.start <= now]
        for start in box_sessions.session_starts(phases):
            if not since <= start.t <= now or start.ended == "nothing_to_plan":
                continue
            if start.ended is None or (start.folder and start.folder not in pulled and start.end is None):
                unended.append(start)
    return sorted(plan_ends, key=lambda end: end.start), sorted(unended, key=lambda start: start.t)


# ---------------------------------------------------------------- now, on one screen

NOT_REPORTED = "not reported by the box"
NO_STATUS = "unknown: the status page did not answer"
# How old a fact may be before its line is marked STALE. WHY one limit per source: each has its own cadence - the arm's
# heartbeat and the status page are a few seconds old when healthy, a CAN sample about one, the pulled copy up to the
# 2 min timer plus the pull itself, and a control-loop grade is as old as the last session that ended.
STATUS_FRESH_S = 30.0
BOARDS_FRESH_S = 5.0
DEVICE_FRESH_S = 3.0
RECORDER_FRESH_S = 10.0
PULL_FRESH_S = 300.0
CONTROL_FRESH_S = 1800.0
NOW_WINDOW_S = 600.0
NOW_REASONS = 3


def _fact(label: str, text: str, age_s: float | None, fresh_s: float | None, source: str = "", stale: bool = False) -> str:
    """One line of the now screen: what, then (where it comes from, how old). STALE leads the text when the fact is older
    than `fresh_s` (or its source flagged itself stale); a fact with no sample at all says so instead of an age."""
    old = stale or (age_s is not None and fresh_s is not None and age_s > fresh_s)
    when = _ago(age_s) if age_s is not None else "no sample yet"
    return f"  {label:<13} {'STALE  ' if old else ''}{text}  ({source + ', ' if source else ''}{when})"


def _number(value: Any) -> float | None:
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None


def _window_attempts(item: Item, start: float, end: float) -> tuple[int, int]:
    """(attempts, held) among a session's cycles that started in [start, end], from attempts.jsonl's cycle rows; a session
    whose rows carry no wall time counts whole when it ended inside the window."""
    attempts = held = 0
    timed = False
    try:
        with (Path(item.path) / "attempts.jsonl").open() as handle:
            for line in handle:
                if '"wall_start"' not in line:
                    continue
                try:
                    row = json.loads(line)
                    wall = float(row["wall_start"])
                except (ValueError, KeyError, TypeError):
                    continue
                timed = True
                if start <= wall <= end:
                    attempts += 1
                    held += str(row.get("outcome")) == "success"
    except (OSError, TypeError):
        pass
    if not timed and start <= item.end <= end:
        return int(item.extra.get("attempts") or 0), int(item.extra.get("successes") or 0)
    return attempts, held


def _last_ten_minutes(robot_spec: catalog.RobotSpec, items: Sequence[Item], now: float, window_s: float) -> tuple[str, list[str]]:
    """("N sessions, N attempts, N held", the top reasons nothing was picked) over the pulled sessions active in the window:
    refused looks, failed attempts and planning ends, each row with its plain words, its code id and what it counts."""
    from collections import Counter

    from data_recorder import box_sessions

    start = now - window_s
    active = [item for item in items if item.end >= start and item.start <= now]
    plan_ends, _unended = _sessions_without_a_folder(robot_spec, 0.0, now, {item.id for item in items})
    plan_ends = [end for end in plan_ends if end.end >= start]
    attempts = held = 0
    reasons: Counter[tuple[str, str]] = Counter()
    said: dict[str, str] = {}  # an attempt failure's code -> the box's own words for it
    for item in active:
        tried, kept = _window_attempts(item, start, now)
        attempts, held = attempts + tried, held + kept
        said.update(item.extra.get("failure_said") or {})
        for code, count in (item.extra.get("refusals") or {}).items():
            reasons[(code, "looks")] += count
        for code, count in (item.extra.get("failures") or {}).items():
            reasons[(code, "attempts")] += count
    for end in plan_ends:
        reasons[(end.reason, "sessions ended at planning")] += 1
    ranked = sorted(reasons.items(), key=lambda row: (-row[1], row[0]))[:NOW_REASONS]
    rows = [f"{count} x {box_sessions.failure_words(code, said.get(code)) if unit == 'attempts' else box_sessions.reason_words(code)}"
            f"  [{code}] ({unit})" for (code, unit), count in ranked]
    return f"{len(active) + len(plan_ends)} sessions, {attempts} attempts, {held} held", rows


def _last_control(robot_spec: catalog.RobotSpec, items: Sequence[Item]) -> tuple[Item, str] | None:
    """The newest session with a control-cycle record and its graded sentence, or None."""
    from data_recorder import control_cycle

    trend: dict[str, dict[str, Any]] = {}
    for source in robot_spec.recorders:
        trend.update(control_cycle.read_trend(source.dir))
    gates = _gates(robot_spec)
    for item in reversed(items):
        if item.id in trend:
            cycle = control_cycle.cycle_of(trend[item.id])
            return item, control_cycle.sentence(cycle, control_cycle.grade(cycle, gates)).removeprefix("control loop: ")
    return None


def now_screen(robot: str, *, now: float | None = None, status: dict[str, Any] | None | bool = True,
               discovery: Mapping[str, Any] | None | bool = True, specs: Sequence[catalog.RobotSpec] = catalog.ROBOTS,
               window_s: float = NOW_WINDOW_S) -> str:
    """"Why is the robot not doing anything useful right now?" on one screen, from what the workstation already has.

    STATE: the phase and for how long, the box's own stated why, program / belt setting / learned, the release, the current
    or last session (rc, attempts, held) and the last `window_s`: sessions, attempts, held, the top reasons nothing was picked.
    HEALTH, apart from state: is the box reachable, boards answering, each camera, the box link, the flight recorders, the
    control loop's last grade, the pulled copy.

    Every line ends with where the fact comes from and its age; older than its limit it leads with STALE. A fact the box
    does not report is printed as "not reported by the box" (motor power, the pin's name, whether the belt moves, whether a
    box camera streams), never guessed. `status`: True fetches the box's status page, None means it did not answer;
    `discovery`: True reads the workstation recorder's discovery doc."""
    from data_recorder import box_sessions, cell_state

    now = time.time() if now is None else now
    robot_spec = catalog.spec(robot, specs)
    if status is True:
        status = box_status()
    status = status if isinstance(status, dict) else None
    if discovery is True:
        discovery = None
        for source in robot_spec.recorders:
            if source.discovery is None:
                continue
            try:
                discovery = json.loads(Path(source.discovery).read_text())
                break
            except (OSError, ValueError):
                continue
    discovery = discovery if isinstance(discovery, Mapping) else None
    arm = (status or {}).get("arm") or {}
    recorder = (status or {}).get("recorder") or {}
    live = recorder.get("live") or {}
    arm_age = _number(arm.get("age_seconds"))
    recorder_age = _number(recorder.get("age_seconds"))
    arm_log = [line for source in robot_spec.recorders for line in box_sessions.arm_lines(source.dir / "arm_log")]
    arm_log.sort(key=lambda line: line.t)
    items = sorted((item for source in robot_spec.recorders for item in catalog.session_items(robot, source) if item.start <= now),
                   key=lambda item: item.start)
    pulled_ok, pull_failed = None, ""
    for source in robot_spec.recorders:
        try:
            pulled = json.loads((source.dir / "box_status.json").read_text())
        except (OSError, ValueError):
            continue
        pulled_ok = _number(pulled.get("last_ok"))
        if not pulled.get("ok"):
            pull_failed = str(pulled.get("unreachable") or "; ".join(pulled.get("errors") or []))[:80]
    pull_age = None if pulled_ok is None else max(0.0, now - pulled_ok)

    lines = [f"{robot_spec.label} [{robot}] - now, {time.strftime('%a %d %b %H:%M:%S %Z', time.localtime(now))}", "",
             "STATE  what the arm is doing"]
    if status is not None and arm:
        phase = str(arm.get("phase") or arm.get("mode") or "?")
        since = _number(live.get("phase_since")) if live.get("phase") == phase else None
        if since is not None:
            held_for = f"for {_age_s(max(0.0, now - since))}"
        else:  # the box recorder does not time this phase: the pulled arm log may hold the line that opened it
            opened, after = _phase_start(arm_log, phase)
            if opened is not None:
                held_for = f"for {_age_s(max(0.0, now - opened))} by the pulled arm log"
            elif after is not None:
                held_for = (f"began after {_clock(after)} (under {_ago(now - after)}); its own line is not in the pulled arm log yet, "
                            f"only an older identical phase")
            else:
                held_for = f"for how long: {NOT_REPORTED}"
        lines.append(_fact("Phase", f"{phase}, {held_for}", arm_age, STATUS_FRESH_S, "box heartbeat", bool(arm.get("stale"))))
        why = str(arm.get("why") or "").strip()
        lines.append(_fact("Why", why or "not stated by the box", arm_age, STATUS_FRESH_S, "the box's own words", bool(arm.get("stale"))))
        setup = "; ".join(f"{name} {arm[key]}" if arm.get(key) not in (None, "") else f"{name}: {NOT_REPORTED}"
                          for name, key in (("program", "program"), ("belt", "belt"), ("learned", "learned"), ("mode", "mode")))
        lines.append(_fact("Setup", f"{setup} (belt is the setting; moving or blocked: {NOT_REPORTED})", arm_age, STATUS_FRESH_S,
                           "box heartbeat", bool(arm.get("stale"))))
    else:
        newest = arm_log[-1] if arm_log else None
        if newest:
            lines.append(_fact("Phase", f"{newest.text[:90]} (mode {newest.mode}); live phase {NO_STATUS}", now - newest.t, STATUS_FRESH_S,
                               "pulled arm log"))
        else:
            lines.append(_fact("Phase", f"{NO_STATUS}; no arm log pulled either", pull_age, PULL_FRESH_S, "pulled copy"))
        logged_why = str(newest.data.get("why") or "").strip() if newest else ""
        if logged_why:  # the arm writes its reason on the line itself: the box's words, as old as that line
            lines.append(_fact("Why", f"{logged_why}; live: {NO_STATUS}", now - newest.t, STATUS_FRESH_S, "the box's own words, pulled arm log"))
        else:
            lines.append(_fact("Why", NO_STATUS, 0.0, None, "asked"))
        lines.append(_fact("Setup", NO_STATUS, 0.0, None, "asked"))
    release = box_sessions.last_release(arm_log)
    if release:
        lines.append(_fact("Release", f"{release[1][:8]} (pin name: {NOT_REPORTED})", now - release[0], None, "pulled arm log, started"))
    else:
        lines.append(_fact("Release", f"no release line in the pulled arm log (pin name: {NOT_REPORTED})", pull_age, PULL_FRESH_S, "pulled copy"))
    session = live.get("session") if isinstance(live.get("session"), Mapping) else None
    if session:
        ended = _number(session.get("ended"))
        how = (f"ended {_ago(now - ended)} with rc {session.get('rc') if session.get('rc') is not None else 'unknown'}" if ended is not None
               else "running")
        started = _number(session.get("started"))
        lines.append(_fact("Session", f"session {session.get('n', '?')} {how}: {session.get('attempts', 0)} attempts, {session.get('successes', 0)} held"
                           f"{'; started ' + _clock(started) if started is not None else ''}; {str(session.get('run') or '').rsplit('_', 1)[-1]}",
                           recorder_age, STATUS_FRESH_S, "box recorder", bool(recorder.get("stale"))))
    elif items:
        last = items[-1]
        rc = last.extra.get("rc")
        lines.append(_fact("Session", f"{last.label}, rc {'unknown' if rc is None else rc}: {last.extra.get('attempts') or 0} attempts, "
                           f"{last.extra.get('successes') or 0} held; {last.id.rsplit('_', 1)[-1]}", now - last.end, None, "pulled copy, ended"))
    else:
        lines.append(_fact("Session", "no session pulled", pull_age, PULL_FRESH_S, "pulled copy"))
    counts, reasons = _last_ten_minutes(robot_spec, items, now, window_s)
    lines.append(_fact(f"Last {window_s / 60:.0f} min", counts + ("; why nothing was picked:" if reasons else ""), pull_age, PULL_FRESH_S, "pulled copy"))
    lines += [f"{'':16}{row}" for row in reasons]

    lines += ["", "HEALTH  is the equipment answering (apart from what the arm is doing)"]
    if status is not None:
        lines.append(_fact("Box", "reachable: its status page answered", arm_age, STATUS_FRESH_S, "box heartbeat", bool(arm.get("stale"))))
        live_boards, boards = recorder.get("boards_live"), recorder.get("boards")
        sample_age = _number(recorder.get("last_sample_age_s"))
        boards_age = None if sample_age is None else sample_age + (recorder_age or 0.0)
        said = (f"{live_boards} of {boards} answering on CAN" if live_boards is not None and boards is not None
                else f"boards answering: {NOT_REPORTED}")
        # WHY two limits, not their sum: the sample's age is the recorder's own number (limit BOARDS_FRESH_S) and the page
        # carrying it is refreshed every few seconds (limit STATUS_FRESH_S); the age shown is both added up
        boards_stale = bool(recorder.get("stale")) or (sample_age is not None and sample_age > BOARDS_FRESH_S) \
            or (recorder_age is not None and recorder_age > STATUS_FRESH_S)
        lines.append(_fact("Boards", f"{said} (motor power: {NOT_REPORTED})", boards_age, None, "box recorder, newest sample", boards_stale))
    else:
        lines.append(_fact("Box", f"NOT reachable: its status page did not answer ({BOX_STATUS_URL})", 0.0, None, "asked"))
        lines.append(_fact("Boards", NO_STATUS, 0.0, None, "asked"))
    rows = cell_state.hardware_health(discovery, now, live_within_s=DEVICE_FRESH_S, discovery_stale_s=RECORDER_FRESH_S, box_status=status)
    by_name = {str(device.get("entity_root", "")).rsplit("/", 1)[-1]: device for device in (discovery or {}).get("devices") or ()}
    boards_here = [row for row in rows if row.name.startswith("can_")]
    if boards_here:
        ages = [row.age_s for row in boards_here if row.age_s is not None]
        streaming = sum(row.state == cell_state.LIVE for row in boards_here)
        lines.append(_fact("Joints here", f"{streaming} of {len(boards_here)} CAN boards streaming to this workstation", max(ages) if ages else None,
                           DEVICE_FRESH_S, "workstation recorder, oldest sample"))
    box_devices = " ".join(str(value) for value in (arm.get("devices") or {}).values())
    for row in rows:
        if row.name.startswith("can_") or row.name in ("recorder", "box_link", "control_loop", "mind_feed"):
            continue
        serial = cell_state._serial(str(by_name.get(row.name, {}).get("key") or ""))
        if row.state == cell_state.LIVE:
            lines.append(_fact("Camera", f"{row.label}: streaming here", row.age_s, DEVICE_FRESH_S, "workstation recorder, newest frame"))
        elif row.state == cell_state.STALE:
            lines.append(_fact("Camera", f"{row.label}: frames stopped", row.age_s, DEVICE_FRESH_S, "workstation recorder, newest frame"))
        elif serial and serial in box_devices:
            lines.append(_fact("Camera", f"{row.label}: plugged into the box (serial {serial} in its heartbeat), not streamed here; "
                               f"streaming on the box: {NOT_REPORTED}", arm_age, STATUS_FRESH_S, "box heartbeat", bool(arm.get("stale"))))
        else:
            lines.append(_fact("Camera", f"{row.label}: no frame at this workstation; whether the box has it: {NOT_REPORTED}", None, None,
                               "workstation recorder"))
    for row in rows:
        if row.name == "box_link":
            lines.append(_fact("Box link", f"{row.state}: {row.label.removeprefix('box link: ')}, {row.note}", row.age_s, DEVICE_FRESH_S,
                               "ssh tap, newest joints", row.state != cell_state.LIVE))
    here = next((row for row in rows if row.name == "recorder"), None)
    if here is not None:
        words = "workstation recorder running" if here.state == cell_state.LIVE else f"workstation recorder NOT running: {here.note}"
        lines.append(_fact("Flight rec", words, here.age_s, RECORDER_FRESH_S, "its discovery doc", here.state != cell_state.LIVE and here.age_s is not None))
    if status is not None:
        if recorder:
            up = _number(recorder.get("up_s"))
            words = ("box recorder running" if recorder.get("running") else "box recorder NOT running") + \
                    (f", up {_age_s(up)}" if up is not None else "") + ("; paused for disk" if recorder.get("paused_for_disk") else "")
            lines.append(_fact("Flight rec", words, recorder_age, STATUS_FRESH_S, "box recorder", bool(recorder.get("stale"))))
        else:
            lines.append(_fact("Flight rec", f"box recorder: {NOT_REPORTED}", arm_age, STATUS_FRESH_S, "status page"))
    control = _last_control(robot_spec, items)
    if control:
        item, sentence = control
        lines.append(_fact("Control loop", sentence, now - item.end, CONTROL_FRESH_S, f"session {_clock(item.start)}, pulled copy, ended"))
    else:
        lines.append(_fact("Control loop", "no control-cycle record pulled yet", None, None, "pulled copy"))
    lines.append(_fact("Pulled", ("last good pull" if pulled_ok is not None else "no good pull yet")
                       + (f"; the last pull FAILED: {pull_failed}" if pull_failed else ""), pull_age, PULL_FRESH_S, "pulled copy"))
    return "\n".join(lines)


def _phase_start(arm_log: Sequence[Any], phase: str) -> tuple[float | None, float | None]:
    """When the phase the heartbeat names began, read from the pulled arm log (time order): (start, None) when the log
    ENDS on that phase (the first line of its closing run: a hold logged twice 40 s apart is one hold); (None, t of the
    newest pulled line) when the log only holds an OLDER identical phase and has moved on since; (None, None) when the
    log never names it.

    WHY not just the newest line with the same text: after PAUSE -> a session -> PAUSE with the second PAUSE not pulled
    yet, that line is the earlier hold, and its age was printed as this one's (2026-12-08)."""
    if not arm_log:
        return None, None
    if arm_log[-1].text == phase:
        opened = arm_log[-1].t
        for line in reversed(arm_log):
            if line.text != phase:
                break
            opened = line.t
        return opened, None
    if any(line.text == phase for line in arm_log):
        return None, arm_log[-1].t
    return None, None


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


def _outcome_words(outcome: str, said: Mapping[str, str] | None = None) -> str:
    """`nothing admissible (TOO_WIDE)` -> `nothing admissible to pick: item wider than the open jaws  [pick.nothing_admissible: TOO_WIDE]`.
    `said`: each attempt failure code's own words from the box, for a failure nobody has given a phrase."""
    from data_recorder import box_sessions

    match = re.match(r"nothing admissible \((\w+)\)", outcome)
    if match:
        return f"nothing it could pick, mostly {box_sessions.reason_words(match.group(1))}  [pick.nothing_admissible: {match.group(1)}]"
    match = re.match(r"attempted, nothing held \((\w+)\)", outcome)
    if match:
        return (f"tried to pick, held nothing: mostly {box_sessions.failure_words(match.group(1), (said or {}).get(match.group(1)))}"
                f"  [pick.attempts: {match.group(1)}]")
    words = {"picked": "picked at least one item  [pick.attempts]", "attempted, nothing held": "tried to pick, held nothing  [pick.attempts]",
             "nothing seen": "saw no item  [pick.nothing_seen]", "running": "still running  [session.start]",
             PLANNING_END: "ended at planning: nothing admissible to plan  [look.nothing_admissible]"}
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
    when.add_argument("--now", action="store_true",
                      help="plain text, one screen: why the arm is or is not picking right now. STATE (phase and for how long, the box's "
                           "own stated why, program / belt setting / release, the current or last session, the last 10 min: sessions, "
                           "attempts, held, top 3 reasons nothing was picked) and, apart from it, HEALTH (box reachable, boards n of 7, "
                           "each camera, box link, flight recorders, control loop grade, pulled copy). Every line ends with its source "
                           "and age; STALE marks a line older than its limit; 'not reported by the box' marks a fact the box does not "
                           "expose (never a guess). Opens no viewer.")
    parser.add_argument("--since", metavar="TIME", help="with --today: count from this moment instead of local midnight")
    parser.add_argument("--span", help=f"history length (--live: default {DEFAULT_SPAN}; --at: whole window, default {AROUND_SPAN})")
    parser.add_argument("--no-live", action="store_true", help="history only, even when the recorder is running")
    parser.add_argument("--no-history", action="store_true", help="live only: open the viewer on the live recording, load no history")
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
                last_fault=args.last_fault, between=args.between, span=args.span,
                history=not getattr(args, "no_history", False))


def argparse_view(argv: Sequence[str]) -> ViewPlan:
    """The ViewPlan the same command line would open (docs/capture_robot_view.py drives the viewer with it)."""
    return _plan_from(_parser().parse_args(list(argv)))


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)

    if not args.robot and not args.run and not args.today and not args.now:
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
    if args.now:
        print(now_screen(args.robot or "bam-arm"))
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
            print(json.dumps(found(view), indent=1, default=str))
        else:
            print(describe(view))
        return 0
    if args.no_history and view.live is None:
        print(f"robot-view: {view.robot}: --no-history needs the live recorder, and it is not running", file=sys.stderr)
        return 1
    if not view.files and not view.runs and not view.sessions and view.live is None:
        print(f"robot-view: {view.robot}: nothing kept between {iso(view.start)} and {iso(view.end)}, and not live", file=sys.stderr)
        return 1
    print(describe(view, moments=False), flush=True)
    try:
        opened = open_view(view, history=not args.no_history, say=lambda text: print(text, flush=True))
    except RuntimeError as error:
        print(f"robot-view: {error}", file=sys.stderr)
        return 1
    print(f"viewer: pid {opened.viewer.pid}, its own server on {opened.server}, recording {opened.recording_id}"
          f"{' (live' + (' + history)' if opened.history and opened.history.loaded else ')') if view.live else ''}; log {opened.log}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
