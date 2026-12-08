"""The live "body + mind" feed: a sidecar beside data-recorder.service that tells the live view what the arm is doing.

    python -m data_recorder.mind_feed --config /home/bam/data_recorder/rigs/bam_arm.toml           # live, runs until stopped
    python -m data_recorder.mind_feed --replay <run folder> --out bt.rrd                            # one session -> an .rrd

What it reads, all read-only and with nothing deployed to the box:
- ONE SSH session to the box's host OS (`remote_loop`, `nice -n 19 ionice -c3`, as box_tap.py): the newest run folder's
  attempts.jsonl / tree_events.jsonl lines as they are written, the name of each new look frame (looks/look_NNNN.jpg), and
  joints.json at <= 5 Hz for the Body tab's composed layout and 3D arm. It forks nothing in steady state, writes nothing,
  and dies with the session.
- `GET http://<box>:8077/files/runs/<folder>/looks/<look>.jpg` once per look (about every 10 s in a session): the overhead
  camera's picture the grasp was ranked on, from the box recorder's read-only file server.
- The newest pinned tree stack (`/home/bam/bam_rig_runtime/armhold-next<N>/tree_stack`), re-checked every minute: when a
  newer pin appears the behaviour-tree description is read again, so a renamed or added node gets its lane without a restart.
- `GET http://<box>/api/status` at 0.5 Hz: the supervisor's services, the arm heartbeat (program, mode, phase), the box recorder.
- The recorder's own discovery doc (each device's newest sample, the box link), /proc (listening ports, which helpers run),
  the rig TOML and the box release's compose file from git (`git show HEAD:release/docker-compose.yml`).

What it writes:
- Status through the recorder's own tap (`data_recorder.tap.Publisher`, UDP 127.0.0.1:47800), so BOTH backends (Rerun and
  Foxglove) get it, under names that read in an MCAP too: lanes `bt.program`, `bt.now`, `bt.<program>.<NN_node>`,
  `hw.<device>`, `system.<service>`; notes `bt.now`, `hw.table`, `system.launched`; plain event lines; and each tree row as
  a coded event (`pick.step.entered` / `pick.step.left` / `pick.decision` / `pick.loop.*`: mind_state.TreeSteps), which the
  recorder keeps in events.jsonl, so `robot-view --find` lists the steps. None of these codes fires a ring dump.
- The look frame into the file the recorder's own jpeg-file tap already watches (the rig's `overhead_d435` camera file),
  written beside it and renamed over it, stamped with the time the picture was taken.
- Rerun-only drawing straight into the live recording (same application id and recording id as the recorder, from its
  discovery doc, like live.RerunLive): the tree graph `/mind/tree`, the system graph `/system/graph`, the Body tab's
  `/robot/<part>/<signal>/real` and the 3D arm `/world/real/robot`, the tracking error of each move of a finished cycle
  `/tracking_errors/<max_mm|end_mm|j1_deg>/<move>/real`, and the four-tab blueprint (rerun_layouts.live_tabs).

WHY a sidecar (2026-12-07): data-recorder.service and its tap code have a peer's edits in flight; this adds the view without
touching them. docs/patches/service-live-tabs.patch is the change that makes the recorder send the same blueprint itself.
WHY it re-sends the blueprint: Rerun 0.40 keeps one active blueprint per app id, and the recorder re-sends its default one
when a new series appears (a device coming live) and `robot-view` sends its own when it opens; the feed watches for both
and puts the four tabs back a few seconds later. It never re-sends on a timer: that would yank the tab Zach is on.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import re
import selectors
import shlex
import signal
import subprocess
import sys
import tempfile
import threading
import time
import tomllib
import urllib.error
import urllib.request
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from data_recorder import cell_state, five_bar_hinges, mind_state, rerun_layouts
from data_recorder.box_pull import BOX_RUNS
from data_recorder.box_tap import SSH_OPTIONS, _Lines
from data_recorder.config import REMOTE_HOMED, REMOTE_JOINTS
from data_recorder.mind_state import Observation, TreeNode
from data_recorder.schema import APPLICATION_ID, DEFAULT_UDP_PORT, lane_path, path_part

PROTOCOL = "mind-tail/1"
STATUS_PERIOD_S = 2.0  # /api/status at 0.5 Hz (the brief's ceiling)
PUBLISH_PERIOD_S = 1.0
JOINTS_HZ = 5.0
FEED_STALE_S = 30.0
TREE_RECHECK_S = 60.0  # how often the newest tree pin is looked for (a glob and one `git rev-parse`)
LOOK_FRESH_S = 60.0  # a look frame older than this on the box's own clock is history: never written as a live picture
LOOK_REFUSED_BACKOFF_S = 600.0  # after the box's file server refuses a look frame: each refused GET bumps its `refused` counter
LOOK_TRIES = 3  # a frame read while the box is still writing it is asked for again, this many times
LOOK_SERVER_PORT = 8077  # the box recorder's read-only file server (remote_pull.DEFAULT_PORT)
REASSERT_AFTER_S = (4.0, 15.0, 30.0)  # after a viewer or a new series: robot-view sends its layout once history has loaded
LIGHT_URDF = Path.home() / ".cache/cad2robot-build/light/09374d7/bam_fb_v2/urdf/bam_fb_v2.urdf"
RUNTIME = Path("/home/bam/bam_rig_runtime")
PROVISIONING = Path("/home/bam/bam-cell-provisioning")
J2, C1 = "revolute_6", "revolute_7"


# ── the box side ─────────────────────────────────────────────────────────────────────────────────────────────────────────


def remote_loop(runs: str = BOX_RUNS, joints: str = REMOTE_JOINTS, homed: str = REMOTE_HOMED, joints_hz: float = JOINTS_HZ) -> str:
    """The bash loop the box runs (read-only by construction; tests/test_mind_feed.py runs it locally on a fake box):
    `F <folder>` when a newer `pick_loop_*_real_*` run folder appears, `T attempts|tree <line>` for each new line of its
    attempts.jsonl / tree_events.jsonl (whole lines only: a half-written line waits for its end), `L <look_NNNN.jpg>` when a
    newer look frame appears in its looks/ (checked once a second, a glob: no fork), `J <joints.json>` when it changed
    (<= joints_hz), `H <homed map>` every 10 s when it changed, `K <box clock>` once a second."""
    period = 1.0 / joints_hz
    every = max(1, round(joints_hz))
    return f"""R={shlex.quote(runs)}; J={shlex.quote(joints)}; H={shlex.quote(homed)}
P={period:.3f}; EVERY={every}; FOLDER_EVERY={every * 2}; HOMED_EVERY={every * 10}
exec 3<> <(:)
printf 'V {PROTOCOL} %s %s\\n' "$$" "$EPOCHREALTIME"
f=; lj=; lh=; ll=; i=0; pa=; pt=; oa=; ot=
while :; do
  if (( i % FOLDER_EVERY == 0 )); then
    fs=("$R"/pick_loop_*_real_*/); n=${{fs[-1]%/}}
    if [ -d "$n" ] && [ "$n" != "$f" ]; then
      f=$n; exec 4<&- 5<&-; oa=; ot=; pa=; pt=; ll=
      printf 'F %s\\n' "${{f##*/}}"
    fi
  fi
  if [ -n "$f" ]; then
    if [ -z "$oa" ] && [ -r "$f/attempts.jsonl" ]; then exec 4< "$f/attempts.jsonl" && oa=1; fi
    if [ -z "$ot" ] && [ -r "$f/tree_events.jsonl" ]; then exec 5< "$f/tree_events.jsonl" && ot=1; fi
    k=0
    while [ -n "$oa" ] && (( k < 400 )); do
      l=; if IFS= read -r l <&4; then printf 'T attempts %s\\n' "$pa$l"; pa=; k=$((k + 1)); else pa+=$l; break; fi
    done
    k=0
    while [ -n "$ot" ] && (( k < 400 )); do
      l=; if IFS= read -r l <&5; then printf 'T tree %s\\n' "$pt$l"; pt=; k=$((k + 1)); else pt+=$l; break; fi
    done
    if (( i % EVERY == 0 )); then
      ls=("$f"/looks/look_*.jpg); n=${{ls[-1]}}
      if [ -f "$n" ] && [ "$n" != "$ll" ]; then ll=$n; printf 'L %s\\n' "${{n##*/}}"; fi
    fi
  fi
  j=; IFS= read -r -d '' j < "$J" 2>/dev/null
  if [ -n "$j" ] && [ "$j" != "$lj" ]; then lj=$j; printf 'J %s\\n' "${{j//$'\\n'/}}"; fi
  if (( i % EVERY == 0 )); then printf 'K %s\\n' "$EPOCHREALTIME"; fi
  if (( i % HOMED_EVERY == 0 )); then
    h=; IFS= read -r -d '' h < "$H" 2>/dev/null
    if [ -n "$h" ] && [ "$h" != "$lh" ]; then lh=$h; printf 'H %s\\n' "${{h//$'\\n'/}}"; fi
  fi
  i=$((i + 1))
  read -t "$P" -u 3 _; [ $? -gt 128 ] || sleep "$P"
done
"""


def ssh_argv(host: str, script: str, *, port: int = 22222, key: str | None = None, user: str = "root") -> list[str]:
    """box_tap.ssh_argv's shape: one session, `nice -n 19 ionice -c3` (lowest CPU priority, idle I/O class)."""
    argv = ["ssh", *SSH_OPTIONS, "-p", str(port)]
    if key:
        argv += ["-i", str(key)]
    return [*argv, f"{user}@{host}", f"exec nice -n 19 ionice -c3 bash -c {shlex.quote(script)}"]


# ── what the feed knows ──────────────────────────────────────────────────────────────────────────────────────────────────


class _JointCapture:
    """A stand-in Recorder for taps.JointStateFileTap.log_document: keeps the URDF joint values it computes, so the Body tab's
    joints are the SAME numbers (homed map, sign, stale-skip) the recorder logs at /positions_deg."""

    def __init__(self) -> None:
        self.samples: list[tuple[float, str, float, float | None]] = []  # (wall, joint, rad, rad/s)
        self._wall = 0.0

    @contextlib.contextmanager
    def at(self, wall: float | None = None, **_: Any) -> Iterator[None]:
        self._wall = wall if wall is not None else time.time()
        yield

    def device(self, *_: Any, **__: Any) -> None:
        pass

    def joints(self, positions: Mapping[str, float] | None = None, velocities: Mapping[str, float | None] | None = None, **_: Any) -> None:
        for joint, value in (positions or {}).items():
            self.samples.append((self._wall, joint, float(value), (velocities or {}).get(joint)))


@dataclass
class FeedState:
    """Everything the box said, guarded by one lock (the tail and the poller write it, the publisher reads it)."""

    folder: str = ""
    lines: list[Observation] = field(default_factory=list)  # the current folder's attempts / tree lines
    phases: list[Observation] = field(default_factory=list)  # arm heartbeat phases (last hour)
    last_line_wall: float | None = None  # when the tail last printed anything (keepalives included)
    status: dict[str, Any] | None = None
    status_wall: float | None = None
    status_error: str = ""
    link_state: str = "connecting"
    link_error: str = ""
    # WHY history: the tail prints the newest folder from its first line, so a feed that starts part-way through a session
    # (or beside one that ended hours ago) gets lines that happened before it looked. They are shown; they are not re-sent as
    # coded events (events.jsonl would get them again on every restart, stamped now). `joining` is True until the box's first
    # keepalive after the first folder: everything before it arrived in that one burst.
    joining: bool = True
    history_lines: int = 0  # how many of `lines`, from the start, are history
    box_clock_offset: float | None = None  # the box's clock minus ours (its `K` keepalive), for a look frame's age
    look_pending: str = ""  # the newest look frame the box named and the feed has not fetched yet
    look_pending_history: bool = False  # it was named in the joining burst (it may be hours old)
    look_note: str = ""  # one plain sentence about the look frames (the newest one written, or why not)
    stats: dict[str, int] = field(default_factory=lambda: {"connects": 0, "lines": 0, "folders": 0, "malformed": 0, "joint_docs": 0,
                                                           "status_polls": 0, "status_errors": 0, "published": 0,
                                                           "coded_events": 0, "tree_reloads": 0, "looks_named": 0,
                                                           "looks_written": 0, "looks_stale": 0, "looks_torn": 0,
                                                           "looks_refused": 0, "looks_errors": 0})


# ── the outlets: the tap (live) or a Recorder writing into a stream (replay) ─────────────────────────────────────────────


class TapOutlet:
    """Status into the recorder's UDP tap: both of its backends get it."""

    def __init__(self, port: int = DEFAULT_UDP_PORT) -> None:
        from data_recorder.tap import Publisher

        self.publisher = Publisher(port)

    def lane(self, component: str, state: str, wall: float) -> None:
        self.publisher.lane(component, state, wall=wall)

    def note(self, name: str, markdown: str, wall: float) -> None:
        self.publisher.note(name, markdown[:55_000], wall=wall)

    def event(self, text: str, level: str, wall: float) -> None:
        self.publisher.event(text, level, wall=wall)

    def coded_event(self, code: str, text: str, level: int, wall: float, args: Mapping[str, Any]) -> None:
        """A coded event (the recorder keeps it in events.jsonl and checks its trigger rules against it)."""
        self.publisher.event(text, level, wall, code=code, source=EVENT_SOURCE, args=dict(args))


class StreamOutlet:
    """Replay: the same calls into a Recorder that writes into `stream` at its `wall` time (the tap's UdpTap does the same
    Recorder calls when a datagram arrives, so a replay lands on the live paths)."""

    def __init__(self, stream: Any) -> None:
        from data_recorder.recorder import Recorder
        from data_recorder.sinks import StreamSink

        self.stream = stream
        self.recorder = Recorder(sinks=[StreamSink(stream)], blueprint=False, source="mind_feed replay")

    def _at(self, wall: float) -> None:
        self.stream.set_time(rerun_layouts.TIMELINE, timestamp=wall)

    def lane(self, component: str, state: str, wall: float) -> None:
        self._at(wall)
        self.recorder.lane(component, state)

    def note(self, name: str, markdown: str, wall: float) -> None:
        self._at(wall)
        self.recorder.note(name, markdown)

    def event(self, text: str, level: str, wall: float) -> None:
        self._at(wall)
        self.recorder.event(text, level)

    def coded_event(self, code: str, text: str, level: int, wall: float, args: Mapping[str, Any]) -> None:
        """The line the recorder's UdpTap logs for the same datagram: `[code] mind_feed: text (args)` at its level."""
        from data_recorder.tap import level_name
        from data_recorder.triggers import Event

        self._at(wall)
        self.recorder.event(Event(code, {str(k): str(v) for k, v in args.items()}, level, text, EVENT_SOURCE).describe(),
                            level_name(level))

    def image(self, camera: str, data: bytes, wall: float) -> None:
        self._at(wall)
        self.recorder.image(camera, data)


EVENT_SOURCE = "mind_feed"  # who sent a coded event (events.jsonl's `source`)


# ── drawing (Rerun only) ─────────────────────────────────────────────────────────────────────────────────────────────────


def draw_tree(stream: Any, tree: TreeNode, statuses: Mapping[str, str], wall: float, *, edges: bool) -> None:
    """The program's tree at /mind/tree, coloured by status (robot_bt's colours and layout rule)."""
    import rerun as rr

    stream.set_time(rerun_layouts.TIMELINE, timestamp=wall)
    if edges:
        stream.log(rerun_layouts.TREE_ENTITY, rr.GraphEdges(mind_state.tree_edges(tree), graph_type="directed"))
    positions = mind_state.tree_layout(tree)
    nodes = list(tree.walk())
    radius = {"subtree": 14.0, "control": 9.0, "decorator": 8.0, "step": 12.0}
    stream.log(rerun_layouts.TREE_ENTITY, rr.GraphNodes(
        node_ids=[n.node_id for n in nodes], positions=[positions[n.node_id] for n in nodes],
        colors=[mind_state.STATUS_COLOURS[statuses.get(n.node_id, mind_state.IDLE)] for n in nodes],
        labels=[n.label for n in nodes], radii=[radius.get(n.kind, 11.0) for n in nodes], show_labels=True))


def draw_log(stream: Any, level: str, text: str, wall: float) -> None:
    """The Mind tab's own log (/mind/log): program steps only. WHY beside the tap's event line: /events also carries every
    board's limiter WARN (several a second), which buries the steps; Foxglove gets the tap's line."""
    import rerun as rr

    stream.set_time(rerun_layouts.TIMELINE, timestamp=wall)
    colour = {"WARN": (230, 160, 40), "ERROR": (215, 60, 60)}.get(level)
    stream.log(rerun_layouts.MIND_LOG, rr.TextLog(text, level=level, color=colour))


def draw_tracking(stream: Any, rows: Sequence[mind_state.TrackingRow]) -> None:
    """Each move's tracking error as a time series at the moment the move ended: `/tracking_errors/<quantity>/<move>/real`
    (mind_state.tracking_rows; mm and degrees, as the box reported them). Rerun only: the tap's wire has no scalar stream.
    WHY no static legend name for "park->hover" (its path part is "park-_hover"): a static row adds a row to every series,
    which Rerun's reader counts (recorder._scalar's WHY)."""
    if not rows:
        return
    import rerun as rr

    for row in rows:
        stream.set_time(rerun_layouts.TIMELINE, timestamp=row.wall)
        stream.log(rerun_layouts.tracking_path(row.quantity, row.move), rr.Scalars(row.value))


def publish_line(outlet: Any, stream: Any, observation: Observation, steps: Any, *, run: str = "", coded: bool = True) -> None:
    """One line the box wrote, published once (the live feed and a replay both come through here): as its coded events when it
    has any (a tree row: `steps.events`), else as one plain line in plain words; into the Mind tab's own log; and its tracking
    errors as series. `coded=False` (history: the line happened before the feed looked) sends the plain line only.
    WHY not both for a tree row: the recorder logs a coded event as a line too, so /events would say everything twice."""
    said = mind_state.describe(observation)
    events = steps.events(observation) if steps is not None else []  # always asked: the steps are read in order
    if coded and events:
        for code, level, text, args in events:
            outlet.coded_event(code, text, level, observation.wall, {**args, "run": run})
    elif said is not None:
        outlet.event(f"mind: {said[1]}", said[0], observation.wall)
    if stream is not None:
        if said is not None:
            draw_log(stream, said[0], said[1], observation.wall)
        draw_tracking(stream, mind_state.tracking_rows(observation))


def draw_system(stream: Any, graph: cell_state.SystemGraph, wall: float) -> None:
    import rerun as rr

    stream.set_time(rerun_layouts.TIMELINE, timestamp=wall)
    positions = graph.positions()
    stream.log(rerun_layouts.SYSTEM_ENTITY, rr.GraphEdges([(e.source, e.target) for e in graph.edges], graph_type="directed"))
    stream.log(rerun_layouts.SYSTEM_ENTITY, rr.GraphNodes(
        node_ids=[n.node_id for n in graph.nodes], positions=[positions[n.node_id] for n in graph.nodes],
        colors=[cell_state.HEALTH_COLOURS.get(n.state, cell_state.HEALTH_COLOURS["info"]) for n in graph.nodes],
        labels=[n.label for n in graph.nodes], radii=[14.0 if n.state != "info" else 9.0 for n in graph.nodes], show_labels=True))


class ArmDrawer:
    """The Body tab's data: each driven joint at `/robot/<part path>/{position,velocity}/real` (degrees, compose's paths) and
    the 3D arm at /world/real/robot, the five-bar's passive hinges closed in-process by five_bar_hinges (the stdlib five_bar
    core; WHY not bam_cad_descriptions' FullArm: ~1.1 GB as a worker, five_bar_hinges.py's WHY)."""

    def __init__(self, body: rerun_layouts.BodyParts, urdf: Path | None) -> None:
        self.body = body
        self.urdf = urdf if urdf is not None and urdf.exists() else None
        self._tree: Any = None
        self.note = ""
        self._last_3d = 0.0

    def start_stream(self, stream: Any) -> None:
        """Draw the arm's meshes once into this stream (a new recording needs them again)."""
        self._tree = None
        if self.urdf is None:
            self.note = "no URDF: 3D arm not drawn"
            return
        try:
            from robot_dashboards.dashboards._motion_state_helpers import log_arm

            self._tree = log_arm(stream, self.urdf, "real", (150, 160, 175, 255))
        except ImportError:
            import rerun as rr

            # WHY a fallback: data_recorder's own venv has no robot_dashboards; draw the URDF the stock way under the same root
            tree = rr.urdf.UrdfTree.from_file_path(self.urdf, entity_path_prefix=rerun_layouts.WORLD_ROOT.strip("/") + "/robot")
            stream.send_chunks(tree.stream())
            self._tree = tree
        import rerun as rr

        stream.log(rerun_layouts.WORLD_ROOT, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)

    def close_hinges(self, joints: Mapping[str, float]) -> dict[str, float]:
        if J2 not in joints or C1 not in joints:
            return {}
        try:
            return five_bar_hinges.passive_hinges(joints[J2], joints[C1]) or {}
        except ImportError as error:  # no five_bar core on this machine: the hinges stay where they are, and the card says so
            self.note = f"five-bar not closed ({error.name} not importable): its passive hinges are not drawn moving"
            return {}

    def draw(self, stream: Any, samples: Sequence[tuple[float, str, float, float | None]], latest: Mapping[str, float]) -> None:
        import rerun as rr

        for wall, joint, rad, rad_s in samples:
            part = self.body.joint_paths.get(joint)
            if part is None:
                continue
            stream.set_time(rerun_layouts.TIMELINE, timestamp=wall)
            stream.log(rerun_layouts.robot_signal_path(part, "position"), rr.Scalars(math.degrees(rad)))
            if rad_s is not None and math.isfinite(rad_s):
                stream.log(rerun_layouts.robot_signal_path(part, "velocity"), rr.Scalars(math.degrees(rad_s)))
        if self._tree is None or not samples or time.monotonic() - self._last_3d < 1.0 / JOINTS_HZ:
            return
        self._last_3d = time.monotonic()
        stream.set_time(rerun_layouts.TIMELINE, timestamp=max(s[0] for s in samples))
        values = {**latest, **self.close_hinges(latest)}
        for joint in self._tree.joints():
            if joint.joint_type == "fixed" or joint.name not in values:
                continue
            stream.log(f"{rerun_layouts.WORLD_ROOT}/robot/joint_transforms/{path_part(joint.name)}",
                       joint.compute_transform(float(values[joint.name]), clamp=False))

    def close(self) -> None:
        pass


class LaneColours:
    """Fixed colours for lanes this feed publishes, by state (robot_bt's for node status, health colours for devices).

    WHY: the recorder colours a lane's states in the order they first appear (recorder.lane_colour), so "success" or "live"
    was green on one lane and blue or purple on the next. Its static StateConfiguration goes out (over UDP) when a state first
    appears; ours goes out on the NEXT apply (a second later), so it lands after the recorder's and wins. `now`: everything
    pending at once (the end of a replay, where the order is ours)."""

    def __init__(self, colour_of: Any) -> None:
        self.colour_of = colour_of
        self.reset()

    def reset(self) -> None:
        self._seen: dict[str, list[str]] = {}
        self._coloured: dict[str, int] = {}
        self._due: dict[str, int] = {}

    def note(self, component: str, state: str) -> None:
        seen = self._seen.setdefault(component, [])
        if state not in seen:
            seen.append(state)

    def apply(self, stream: Any, *, now: bool = False) -> None:
        import rerun as rr

        due = dict(self._due)
        if now:
            due.update({c: len(seen) for c, seen in self._seen.items() if self._coloured.get(c, 0) < len(seen)})
        for component, count in due.items():
            states = self._seen[component]
            stream.log(lane_path(component, "real"),
                       rr.StateConfiguration(values=states, colors=[tuple(self.colour_of(state))[:3] for state in states]), static=True)
            self._coloured[component] = max(self._coloured.get(component, 0), count)
        self._due = {c: len(seen) for c, seen in self._seen.items() if self._coloured.get(c, 0) < len(seen)}


def health_colour(words: str) -> tuple[int, ...]:
    state = next((state for state, lane in cell_state.LANE_WORDS.items() if lane == words), cell_state.NO_DATA)
    return cell_state.HEALTH_COLOURS[state]


def service_colour(words: str) -> tuple[int, ...]:
    return cell_state.HEALTH_COLOURS[cell_state.LIVE if words == "running" else cell_state.NO_DATA]


# ── the mind publisher (used live and in replay) ─────────────────────────────────────────────────────────────────────────


class MindPublisher:
    """Publishes what changed in a MindSnapshot: lanes per node, the now lane and card, and the tree drawing."""

    def __init__(self, outlet: Any, trees: Mapping[str, TreeNode]) -> None:
        self.outlet = outlet
        self.trees = dict(trees)
        self._lanes: dict[str, str] = {}
        self.colours = LaneColours(lambda status: mind_state.STATUS_COLOURS.get(status, mind_state.STATUS_COLOURS[mind_state.IDLE]))
        self._drawn: tuple[str, tuple[tuple[str, str], ...]] | None = None
        self._edges_for: str | None = None
        self._card = ""

    def reset(self) -> None:
        """A new recording: everything is published again."""
        self._lanes.clear()
        self.colours.reset()
        self._drawn = None
        self._edges_for = None
        self._card = ""

    def _lane(self, component: str, state: str, wall: float) -> None:
        if self._lanes.get(component) != state:
            self._lanes[component] = state
            self.outlet.lane(component, state, wall)

    def publish(self, snapshot: mind_state.MindSnapshot, *, now_wall: float, feed_age_s: float | None, stream: Any = None,
                run: str = "") -> None:
        wall = snapshot.since_wall or now_wall
        program = snapshot.program
        stale = feed_age_s is None or feed_age_s > FEED_STALE_S
        self._lane(rerun_layouts.PROGRAM_LANE, "waiting (no data)" if feed_age_s is None else
                   f"stale (warn): {program}" if stale else {"v1": "v1 · repick loop", "bt": "bt · PickLoopSequential"}.get(program, program),
                   now_wall)
        for lane, node in mind_state.lane_nodes(snapshot.tree):
            component, status = rerun_layouts.program_lane(program, lane), snapshot.statuses.get(node.node_id, mind_state.IDLE)
            self._lane(component, status, wall)
            self.colours.note(component, status)
        if stream is not None:
            self.colours.apply(stream)
        now_label = snapshot.label(snapshot.now_id) or "waiting"
        self._lane(rerun_layouts.NOW_LANE, now_label if snapshot.now_running or not snapshot.now_id
                   else f"{now_label} ({snapshot.statuses.get(snapshot.now_id)})", wall)
        card = mind_state.now_card(snapshot, now_wall=now_wall, feed_age_s=feed_age_s, stale_after_s=FEED_STALE_S, run=run)
        if card != self._card:
            self._card = card
            self.outlet.note(rerun_layouts.NOW_NOTE, card, now_wall)
        if stream is not None:
            key = (program, tuple(sorted(snapshot.statuses.items())))
            if key != self._drawn:
                self._drawn = key
                draw_tree(stream, snapshot.tree, snapshot.statuses, wall, edges=self._edges_for != program)
                self._edges_for = program


def derive(program: str, trees: Mapping[str, TreeNode], lines: Sequence[Observation], phases: Sequence[Observation],
           session: str = "") -> mind_state.MindSnapshot:
    """The snapshot for whichever program runs: bt when the folder has tree events (or the box says bt) and a tree is loaded."""
    has_tree_lines = any(o.source == "tree" for o in lines)
    if (program == "bt" or has_tree_lines) and "bt" in trees:
        snapshot = mind_state.derive_bt(trees["bt"], lines, session=session)
        return snapshot
    return mind_state.derive_v1(lines, session=session)


# ── the tree description (robot_bt, from the pinned tree stack) ──────────────────────────────────────────────────────────


def newest_tree_stack(runtime: Path = RUNTIME) -> Path | None:
    """The highest-numbered `armhold-next<N>/tree_stack` (the pin the rig deploys from)."""
    found = []
    for path in runtime.glob("armhold-next*/tree_stack"):
        match = re.search(r"armhold-next(\d+)", str(path))
        if match and (path / "robot_bt" / "src").is_dir():
            found.append((int(match[1]), path))
    return max(found)[1] if found else None


_DESCRIBE = """
import json, sys
from pathlib import Path
from robot_bt.engine import TreeBuilder
from robot_bt.repo import Repo
import robot_skills.tasks.two_loops as two_loops
tree = TreeBuilder(Repo.load(Path(two_loops.HERE).parent)).build(sys.argv[1]).describe()
def strip(node):
    return {k: node[k] for k in ("tag", "kind", "label", "name", "path")} | {"children": [strip(c) for c in node["children"]]}
print(json.dumps(strip(tree)))
"""


def describe_tree(tree_stack: Path, root: str = "PickLoopSequential", python: str = sys.executable) -> dict[str, Any]:
    """robot_bt's describe() of `root`, built in a child process from the pinned stack (robot_bt's core is stdlib; WHY a child:
    the stack's modules never enter this process, so a stack that fails to import costs the bt tree, not the feed)."""
    env = {**os.environ, "PYTHONPATH": f"{tree_stack / 'robot_bt' / 'src'}{os.pathsep}{tree_stack / 'robot_skills' / 'src'}"}
    done = subprocess.run([python, "-c", _DESCRIBE, root], capture_output=True, text=True, timeout=120, env=env)
    if done.returncode != 0:
        raise RuntimeError(f"robot_bt describe failed: {done.stderr.strip().splitlines()[-1:] or done.returncode}")
    return json.loads(done.stdout)


def load_trees(tree_stack: Path | None, root: str = "PickLoopSequential") -> tuple[dict[str, TreeNode], str]:
    """{"v1": V1_TREE, "bt": the real tree} and a note (where the bt tree came from, or why it is missing)."""
    trees: dict[str, TreeNode] = {"v1": mind_state.V1_TREE}
    if tree_stack is None:
        return trees, "bt tree: no pinned tree stack found"
    try:
        trees["bt"] = mind_state.tree_from_description(describe_tree(tree_stack, root))
        commit = _git(tree_stack / "robot_skills", "rev-parse", "--short", "HEAD")
        return trees, f"bt tree: {root} from {tree_stack} (robot_skills {commit or '?'})"
    except Exception as error:  # noqa: BLE001 - the v1 view still works
        return trees, f"bt tree unavailable: {type(error).__name__}: {error}"


def tree_key(tree_stack: Path | None) -> tuple[str, str]:
    """What tells one pin's tree from another's: where the stack is and its robot_skills commit."""
    if tree_stack is None:
        return "", ""
    return str(tree_stack), _git(tree_stack / "robot_skills", "rev-parse", "--short", "HEAD")


def _git(repo: Path, *args: str) -> str:
    try:
        return subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


# ── the look frame (the overhead camera's picture a grasp was ranked on) ─────────────────────────────────────────────────

_RUN_FOLDER = re.compile(r"^pick_loop_[A-Za-z0-9_]+$")
_LOOK_NAME = re.compile(r"^look_\d+\.jpg$")


def _checked_look(folder: str, name: str) -> None:
    """WHY checked: both come from the box's output and go into a URL or a remote command."""
    if not _RUN_FOLDER.match(folder) or not _LOOK_NAME.match(name):
        raise ValueError(f"not a run folder's look frame: {folder!r} / {name!r}")


def look_url(config: FeedConfig, folder: str, name: str) -> str:
    """Where the box recorder's read-only file server has a look frame (remote_pull's /files/<tree>/<path>)."""
    _checked_look(folder, name)
    return f"http://{config.host}:{config.look_port}/files/runs/{folder}/looks/{name}"


def http_look(url: str, timeout_s: float = 3.0) -> tuple[bytes, float | None]:
    """(the frame's bytes, when the box wrote it on the box's clock: the server's X-Mtime header). One read-only GET."""
    with urllib.request.urlopen(url, timeout=timeout_s) as response:
        data = response.read()
        try:
            written = float(response.headers.get("X-Mtime") or "")
        except ValueError:
            written = None
    return data, written


def ssh_look_argv(config: FeedConfig, folder: str, name: str) -> list[str]:
    """`cat` of the frame over its own SSH session, at the tail's priority (--looks-over-ssh: one fork on the box per look)."""
    _checked_look(folder, name)
    argv = ["ssh", *SSH_OPTIONS, "-p", str(config.ssh_port)]
    if config.ssh_key:
        argv += ["-i", str(config.ssh_key)]
    return [*argv, f"root@{config.host}", f"exec nice -n 19 ionice -c3 cat {shlex.quote(f'{BOX_RUNS}/{folder}/looks/{name}')}"]


def ssh_look(argv: Sequence[str], timeout_s: float = 8.0) -> tuple[bytes, float | None]:
    done = subprocess.run(list(argv), stdin=subprocess.DEVNULL, capture_output=True, timeout=timeout_s)
    if done.returncode != 0:
        raise OSError(f"ssh cat: {(done.stderr.decode(errors='replace').strip().splitlines() or [done.returncode])[-1]}")
    return done.stdout, None  # no clock: the frame's age is unknown, so only a frame named while the feed watches is shown


def whole_jpeg(data: bytes) -> bool:
    """taps.JpegFileTap's own check: start and end markers, so a frame read mid-write is never passed on."""
    return data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9"


def write_frame(path: Path, data: bytes, taken_wall: float) -> None:
    """The frame into the camera file the recorder's jpeg-file tap polls: written beside it, stamped with the time the
    picture was taken (the tap logs a frame at its file time), then renamed over it, so the tap never reads half a frame."""
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".part", dir=path.parent)
    try:
        with os.fdopen(handle, "wb") as file:
            file.write(data)
        os.utime(temporary, (taken_wall, taken_wall))
        os.replace(temporary, path)
    except BaseException:
        with contextlib.suppress(OSError):
            os.unlink(temporary)
        raise


def _age_words(seconds: float) -> str:
    return f"{seconds:.0f} s" if seconds < 120 else f"{seconds / 60:.0f} min" if seconds < 7200 else f"{seconds / 3600:.1f} h"


# ── /proc ────────────────────────────────────────────────────────────────────────────────────────────────────────────────


def listening() -> set[int]:
    ports: set[int] = set()
    for name in ("/proc/net/tcp", "/proc/net/tcp6"):
        with contextlib.suppress(OSError):
            ports |= cell_state.listening_ports(Path(name).read_text().splitlines()[1:])
    return ports


VIEWER_PATTERNS = {"robot-view": re.compile(r"robot[-_]view"), "data-recorder view": re.compile(r"data-recorder view")}
HELPER_PATTERNS = {"obsbot tap": re.compile(r"obsbot_net\.cli tap"), "box pull": re.compile(r"box_pull")}


def processes() -> dict[str, set[int]]:
    """pid sets per named pattern (viewers that send a layout, helpers the system map shows), from /proc; no fork."""
    found: dict[str, set[int]] = {name: set() for name in (*VIEWER_PATTERNS, *HELPER_PATTERNS)}
    me = os.getpid()
    for entry in os.scandir("/proc"):
        if not entry.name.isdigit() or int(entry.name) == me:
            continue
        try:
            command = Path(entry.path, "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
        except OSError:
            continue
        for name, pattern in {**VIEWER_PATTERNS, **HELPER_PATTERNS}.items():
            if pattern.search(command) and "mind_feed" not in command:
                found[name].add(int(entry.name))
    return found


# ── the live feed ────────────────────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class FeedConfig:
    host: str = "192.168.1.67"
    ssh_port: int = 22222
    ssh_key: str | None = str(Path.home() / ".ssh/id_ed25519_cell")
    box: str = "cell-3lf70284"
    udp_port: int = DEFAULT_UDP_PORT
    discovery: Path = Path.home() / ".cache/data-recorder/rerun.json"
    rig_path: Path | None = None
    urdf: Path | None = LIGHT_URDF
    tree_stack: Path | None = None
    control_cycle: Path = Path("/archive/datasets/bam_rig/minipc/control_cycle.jsonl")
    pull_status: Path = Path("/archive/datasets/bam_rig/minipc/pull_status.json")
    joints_hz: float = JOINTS_HZ
    runtime: Path = RUNTIME  # where the pinned tree stacks are (armhold-next<N>/tree_stack)
    look_file: Path | None = None  # the camera file the recorder's jpeg-file tap watches for the look frame; None: not fetched
    look_port: int = LOOK_SERVER_PORT
    looks_over_ssh: bool = False  # fetch a look frame with `ssh cat` instead of the box's file server


def config_from_rig(path: Path, **overrides: Any) -> FeedConfig:
    """The box host, key and UDP port from the rig TOML (read with tomllib: no dependency on the recorder's config parser)."""
    rig = tomllib.loads(path.read_text())
    box = next((t for t in rig.get("tap") or () if t.get("kind") == "box-joint-state"), {})
    udp = next((t for t in rig.get("tap") or () if t.get("kind") == "udp" and t.get("host", "127.0.0.1") in ("127.0.0.1", "localhost")), {})
    values: dict[str, Any] = {"rig_path": path}
    if box:
        values.update(host=str(box.get("host", FeedConfig.host)), box=str(box.get("box", FeedConfig.box)),
                      ssh_port=int(box.get("ssh_port", 22222)), ssh_key=str(Path(str(box.get("ssh_key", FeedConfig.ssh_key))).expanduser()))
    if udp:
        values["udp_port"] = int(udp.get("port", DEFAULT_UDP_PORT))
    discovery = (rig.get("output") or {}).get("discovery")
    if discovery:
        values["discovery"] = Path(str(discovery)).expanduser()
    # the look frame goes where the rig's own jpeg-file tap for that camera already looks: no new tap, no rig change
    look = next((t for t in rig.get("tap") or () if t.get("kind") == "jpeg-file" and t.get("camera") == rerun_layouts.LOOK_CAMERA), {})
    if look.get("path"):
        values["look_file"] = Path(str(look["path"])).expanduser()
    values.update({k: v for k, v in overrides.items() if v is not None})
    return FeedConfig(**values)


class MindFeed:
    def __init__(self, config: FeedConfig, *, argv: list[str] | None = None, status_url: str | None = None,
                 send_blueprint: bool = True) -> None:
        self.config = config
        self.send_blueprint = send_blueprint
        self.state = FeedState()
        self.lock = threading.Lock()
        self.rig: dict[str, Any] = tomllib.loads(config.rig_path.read_text()) if config.rig_path else {}
        stack = config.tree_stack or newest_tree_stack(config.runtime)
        self.trees, self.tree_note = load_trees(stack)
        self._tree_key, self._tree_loaded_note, self._tree_checked = tree_key(stack), self.tree_note, time.monotonic()
        self._tree_version = 0
        self.body = rerun_layouts.body_parts(config.urdf)
        self.outlet = TapOutlet(config.udp_port)
        self.mind = MindPublisher(self.outlet, self.trees)
        self.arm = ArmDrawer(self.body, config.urdf)
        self.argv = argv or ssh_argv(config.host, remote_loop(joints_hz=config.joints_hz), port=config.ssh_port, key=config.ssh_key)
        self.status_url = status_url or f"http://{config.host}/api/status"
        self.joints = _JointCapture()
        from data_recorder.taps import JointStateFileTap

        self._joint_tap = JointStateFileTap(f"mind:{config.box}", self.joints, homed=None)  # type: ignore[arg-type]
        self._latest: dict[str, float] = {}
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._proc: subprocess.Popen | None = None
        self._stream: Any = None
        self._stream_lock = threading.Lock()
        self._recording_id: str | None = None
        self._hardware: dict[str, str] = {}
        self.hardware_colours, self.service_colours = LaneColours(health_colour), LaneColours(service_colour)
        self._services: dict[str, str] = {}
        self._launched = ("", 0.0)
        self._reassert_at: list[float] = []
        self._blueprint_key: tuple[Any, ...] | None = None
        self._viewers: set[int] = set()
        self._helpers: dict[str, bool] = {}
        self._live_devices: frozenset[str] = frozenset()
        self._logged = 0
        self._folder_logged = ""
        self._history_said = ""
        self.steps: mind_state.TreeSteps | None = None  # the current folder's tree rows -> coded events
        # the look frame: fetch_look(folder, name) -> (bytes, when the box wrote it or None); tests put a stub here
        if config.looks_over_ssh:
            self.fetch_look: Any = lambda folder, name: ssh_look(ssh_look_argv(config, folder, name))
        else:
            self.fetch_look = lambda folder, name: http_look(look_url(config, folder, name))
        self._look_wake = threading.Event()
        self._look_done: tuple[str, str] = ("", "")
        self._look_tries = 0
        self._look_refused_until = 0.0
        self.command = " ".join(shlex.quote(a) for a in [sys.executable, "-m", "data_recorder.mind_feed", "--config", str(config.rig_path)])

    # lifecycle
    def start(self) -> None:
        for name, target in (("tail", self._tail_loop), ("status", self._status_loop), ("looks", self._look_loop)):
            thread = threading.Thread(target=target, name=f"mind-feed-{name}", daemon=True)
            thread.start()
            self._threads.append(thread)

    def stop(self) -> None:
        self._stop.set()
        self._kill()
        for thread in self._threads:
            thread.join(timeout=5.0)
        self.arm.close()
        with self._stream_lock:
            if self._stream is not None:
                with contextlib.suppress(Exception):
                    self._stream.flush(timeout_sec=5.0)
                    self._stream.disconnect()
                self._stream = None

    def run(self, seconds: float | None = None) -> None:
        self.start()
        started = time.monotonic()
        try:
            while not self._stop.is_set() and (seconds is None or time.monotonic() - started < seconds):
                try:
                    self.publish_once()
                except Exception as error:  # noqa: BLE001 - the feed keeps going; the error is shown on the card
                    print(f"mind_feed: publish: {type(error).__name__}: {error}", file=sys.stderr)
                self._stop.wait(PUBLISH_PERIOD_S)
        finally:
            self.stop()

    # the SSH tail
    def _tail_loop(self) -> None:
        delay = 1.0
        while not self._stop.is_set():
            started = time.monotonic()
            got = self._connect_once()
            if self._stop.is_set():
                break
            with self.lock:
                self.state.link_state = "link down"
            delay = 1.0 if got and time.monotonic() - started > 30.0 else min(delay * 2, 60.0)
            self._stop.wait(delay)

    def _connect_once(self) -> bool:
        with self.lock:
            self.state.stats["connects"] += 1
        try:
            proc = subprocess.Popen(self.argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except OSError as error:
            with self.lock:
                self.state.link_error = f"start: {error}"
            return False
        self._proc = proc
        lines = _Lines(proc.stdout.fileno())  # type: ignore[union-attr]
        selector = selectors.DefaultSelector()
        selector.register(proc.stdout, selectors.EVENT_READ)  # type: ignore[arg-type]
        got = False
        last = time.monotonic()
        try:
            while not self._stop.is_set() and not lines.eof:
                if selector.select(timeout=0.25):
                    for raw in lines.read():
                        if raw.strip():
                            got, last = True, time.monotonic()
                            self.handle_line(raw.decode("utf-8", errors="replace"))
                if time.monotonic() - last > 10.0:
                    with self.lock:
                        self.state.link_error = "link silent 10 s: reconnecting"
                    break
        finally:
            selector.close()
            self._kill()
            with contextlib.suppress(Exception):
                stderr = (proc.stderr.read() or b"").decode(errors="replace").strip()  # type: ignore[union-attr]
                if stderr:
                    with self.lock:
                        self.state.link_error = stderr.splitlines()[-1][:200]
            proc.wait()
            for stream in (proc.stdout, proc.stderr):
                if stream is not None:
                    stream.close()
        return got

    def _kill(self) -> None:
        proc, self._proc = self._proc, None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()

    def handle_line(self, line: str) -> None:
        tag, _, payload = line.rstrip("\r\n").partition(" ")
        now = time.time()
        with self.lock:
            self.state.stats["lines"] += 1
            self.state.last_line_wall = now
            self.state.link_state = "live"
        try:
            if tag == "F":
                with self.lock:
                    if payload.strip() != self.state.folder:
                        self.state.history_lines = 0  # the same folder again (the tail reconnected) keeps its count
                    self.state.folder = payload.strip()
                    self.state.lines = []
                    self.state.stats["folders"] += 1
            elif tag == "K":
                with self.lock:
                    self.state.box_clock_offset = float(payload) - now
                    if self.state.folder:
                        self.state.joining = False  # the burst that came with the first folder is over
            elif tag == "L":
                with self.lock:
                    self.state.look_pending, self.state.look_pending_history = payload.strip(), self.state.joining
                    self.state.stats["looks_named"] += 1
                self._look_tries = 0
                self._look_wake.set()
            elif tag == "T":
                source, _, text = payload.partition(" ")
                record = json.loads(text)
                if not isinstance(record, dict):
                    raise ValueError("not an object")
                with self.lock:
                    start = mind_state.folder_start(self.state.folder)
                    wall = mind_state.record_walls([record], start)[0]
                    # WHY the receive time for a line without its own clock offset: it was flushed when it happened, and a
                    # folder-stamp guess is a minute early (record_walls' WHY)
                    if wall is None or (source == "tree" and record.get("t_s") is not None) or \
                            (source == "attempts" and record.get("utc") is None and record.get("wall_end") is None):
                        wall = now
                    self.state.lines.append(Observation(min(wall, now), "tree" if source == "tree" else "attempts", record))
                    if self.state.joining:
                        self.state.history_lines = len(self.state.lines)
            elif tag == "J":
                document = json.loads(payload)
                with self.lock:
                    self.state.stats["joint_docs"] += 1
                self.joints.samples.clear()
                self._joint_tap.log_document(document)
                samples = list(self.joints.samples)
                for _, joint, rad, _ in samples:
                    self._latest[joint] = rad
                with self._stream_lock:
                    if self._stream is not None and samples:
                        self.arm.draw(self._stream, samples, dict(self._latest))
            elif tag == "H":
                self._joint_tap.set_homed(json.loads(payload))
        except (ValueError, TypeError, AttributeError, KeyError):
            with self.lock:
                self.state.stats["malformed"] += 1

    # the look frame
    def _look_loop(self) -> None:
        while not self._stop.is_set():
            self._look_wake.wait(timeout=0.5)
            self._look_wake.clear()
            try:
                self.deliver_look()
            except Exception as error:  # noqa: BLE001 - a frame that cannot be written is said on the card, never fatal
                with self.lock:
                    self.state.look_note = f"look frames: {type(error).__name__}: {error}"
                    self.state.stats["looks_errors"] += 1

    def deliver_look(self) -> bool:
        """Fetch the newest look frame the box named and write it to the recorder's camera file. True when a frame was written.
        A frame is NOT written, and the note says why in plain words, when it is old on the box's own clock (the last look of
        a session that ended), torn (read mid-write: asked for again), refused by the box's file server, or already shown."""
        target = self.config.look_file
        with self.lock:
            folder, name, history = self.state.folder, self.state.look_pending, self.state.look_pending_history
            offset = self.state.box_clock_offset
        if target is None or not folder or not name or (folder, name) == self._look_done:
            return False
        if time.monotonic() < self._look_refused_until:
            return False

        def settle(note: str, counter: str, *, done: bool = True) -> bool:
            with self.lock:
                self.state.look_note = note
                self.state.stats[counter] += 1
                if done and self.state.look_pending == name:
                    self.state.look_pending = ""
            if done:
                self._look_done = (folder, name)
            return False

        try:
            data, written_box = self.fetch_look(folder, name)
        except urllib.error.HTTPError as error:
            self._look_refused_until = time.monotonic() + LOOK_REFUSED_BACKOFF_S
            # WHY only 404 is "does not serve": a 403 or a 503 is the server refusing or failing, and its own code and
            # reason are the fact. The back-off is the same: every refused GET bumps the box server's counter.
            said = "HTTP 404 (a file it does not serve)" if error.code == 404 else f"HTTP {error.code} {error.reason}".rstrip()
            return settle(f"look frames: the box's file server answered {said} for {folder}/looks/{name}; "
                          f"not asking again for {_age_words(LOOK_REFUSED_BACKOFF_S)}", "looks_refused")
        except (OSError, ValueError) as error:  # the box did not answer: the next look is asked for as usual
            return settle(f"look frames: {name} not fetched ({type(error).__name__}: {error})", "looks_errors")
        now = time.time()
        if not whole_jpeg(data):
            self._look_tries += 1
            return settle(f"look frames: {name} is not a whole JPEG yet ({len(data)} bytes, try {self._look_tries} of {LOOK_TRIES})",
                          "looks_torn", done=self._look_tries >= LOOK_TRIES)
        if written_box is not None and offset is None:
            return False  # the box's clock is not known yet (its first keepalive is a moment away): asked again
        if written_box is None:
            if history:  # no clock to judge it by, and it was already there when the feed joined
                return settle(f"look frames: {name} was on the box before the feed joined: not shown as live", "looks_stale")
            age = 0.0
        else:
            age = max(0.0, (now + (offset or 0.0)) - written_box)
            if age > LOOK_FRESH_S:
                return settle(f"look frames: {name} is {_age_words(age)} old on the box: not shown as live", "looks_stale")
        write_frame(target, data, now - age)
        with self.lock:
            self.state.look_note = f"look frames: {name} of {folder} ({len(data) / 1024:.0f} KB) written to {target}"
            self.state.stats["looks_written"] += 1
            if self.state.look_pending == name:
                self.state.look_pending = ""
        self._look_done = (folder, name)
        return True

    # the tree description
    def refresh_trees(self) -> bool:
        """Look for a newer tree pin (at most every TREE_RECHECK_S) and read its tree. True when the tree changed.
        WHY: the description was read once at start, so after a pin that renames or adds a node the Mind tab's lanes for it
        never lit until someone restarted the feed. A stack given by hand (--tree-stack) is never replaced.
        WHY a pin that cannot be described keeps the tree in use: a pin is copied in over seconds; a half-copied one must
        cost nothing, be said, and be tried again."""
        if self.config.tree_stack is not None or time.monotonic() - self._tree_checked < TREE_RECHECK_S:
            return False
        self._tree_checked = time.monotonic()
        stack = newest_tree_stack(self.config.runtime)
        key = tree_key(stack)
        if key == self._tree_key:
            return False
        trees, note = load_trees(stack)
        if "bt" not in trees and "bt" in self.trees:
            self.tree_note = f"{self._tree_loaded_note}; a newer pin ({stack}) could not be read ({note}): still drawing this one"
            return False
        self.trees, self.tree_note, self._tree_loaded_note, self._tree_key = trees, note, note, key
        self._tree_version += 1
        self.mind = MindPublisher(self.outlet, self.trees)  # every lane and the tree drawing go out again
        self.steps = None
        with self.lock:
            self.state.stats["tree_reloads"] += 1
        print(f"mind_feed: tree description re-read: {note}", file=sys.stderr)
        return True

    # /api/status
    def _status_loop(self) -> None:
        while not self._stop.is_set():
            try:
                with urllib.request.urlopen(self.status_url, timeout=3.0) as response:
                    document = json.loads(response.read())
                with self.lock:
                    self.state.status, self.state.status_wall, self.state.status_error = document, time.time(), ""
                    self.state.stats["status_polls"] += 1
                    arm = document.get("arm") or {}
                    phase = str(arm.get("phase") or "")
                    if phase and (not self.state.phases or self.state.phases[-1].record.get("phase") != phase):
                        stamp = arm.get("time")
                        wall = float(stamp) if isinstance(stamp, (int, float)) else time.time()
                        self.state.phases.append(Observation(wall, "phase", {"phase": phase}))
                        self.state.phases = [p for p in self.state.phases if p.wall > time.time() - 3600.0][-200:]
            except Exception as error:  # noqa: BLE001 - a box that does not answer is shown as down, never fatal
                with self.lock:
                    self.state.status_error = f"{type(error).__name__}: {error}"
                    self.state.stats["status_errors"] += 1
            self._stop.wait(STATUS_PERIOD_S)

    # the recording
    def _discovery(self) -> dict[str, Any] | None:
        try:
            return json.loads(self.config.discovery.read_text())
        except (OSError, ValueError):
            return None

    def _ensure_stream(self, discovery: Mapping[str, Any] | None) -> Any:
        """Join the live recording (the recorder's recording id). A new id (the recorder restarted) is joined afresh and
        everything static is drawn again."""
        recording = (discovery or {}).get("recording_id")
        grpc = int(((self.rig.get("live") or {}).get("grpc_port")) or 9877)
        if not recording:
            return None
        with self._stream_lock:
            if recording == self._recording_id and self._stream is not None:
                return self._stream
            import rerun as rr

            if self._stream is not None:
                with contextlib.suppress(Exception):
                    self._stream.flush(timeout_sec=5.0)
                    self._stream.disconnect()
            stream = rr.RecordingStream(APPLICATION_ID, recording_id=recording)
            stream.connect_grpc(f"rerun+http://127.0.0.1:{grpc}/proxy")
            self._stream, self._recording_id = stream, recording
            self.mind.reset()
            self._hardware.clear()
            self.hardware_colours.reset()
            self.service_colours.reset()
            self._services.clear()
            self._launched = ("", 0.0)
            self._blueprint_key = None
            self.arm.start_stream(stream)
            return stream

    def _blueprint(self, discovery: Mapping[str, Any] | None, program: str, services: Sequence[str],
                   hardware: Sequence[str]) -> Any:
        devices = {str(d.get("entity_root", "")).rsplit("/", 1)[-1]: () for d in (discovery or {}).get("devices") or ()}
        cameras = [name for name, d in zip(devices, (discovery or {}).get("devices") or ())
                   if not name.startswith("can_") and d.get("last_t") is not None]
        trees = {program: self.trees[program]} if program in self.trees else {"v1": self.trees["v1"]}
        return rerun_layouts.live_tabs(devices=devices, cameras=cameras, body=self.body, trees=trees, hardware=hardware,
                                       services=services)

    def _send_blueprint(self, stream: Any, blueprint: Any) -> None:
        with self._stream_lock:
            stream.send_blueprint(blueprint, make_active=True, make_default=True)

    def publish_once(self) -> None:
        now = time.time()
        self.refresh_trees()
        discovery = self._discovery()
        stream = self._ensure_stream(discovery)
        with self.lock:
            state = self.state
            lines, phases = list(state.lines), list(state.phases)
            folder, status, last_line = state.folder, state.status, state.last_line_wall
            status_fresh = status is not None and state.status_wall is not None and now - state.status_wall < 10.0
            history_lines, joining, look_note = state.history_lines, state.joining, state.look_note
        arm = (status or {}).get("arm") or {}
        program = str(arm.get("program") or ("bt" if any(o.source == "tree" for o in lines) else "v1"))
        # WHY the run folder names the session, not the heartbeat's phase text: one place (the program's records) decides
        snapshot = derive(program, self.trees, lines, phases, session=folder)
        feed_age = None if last_line is None else now - last_line
        self.mind.publish(snapshot, now_wall=now, feed_age_s=feed_age, stream=stream, run=folder)
        # the event log: each new box line once (phases come from box_tap's own arm.phase events)
        if folder != self._folder_logged:
            self._folder_logged, self._logged, self.steps = folder, 0, None
        if self.steps is None and "bt" in self.trees:
            self.steps = mind_state.TreeSteps(self.trees["bt"])
        with self._stream_lock:
            # WHY min/max: after a reconnect the tail prints the folder again from its start, and for a moment there are
            # fewer lines than were already published; they must not go out a second time
            for index in range(min(self._logged, len(lines)), len(lines)):
                publish_line(self.outlet, stream, lines[index], self.steps, run=folder,
                             coded=index >= history_lines)
        self._logged = max(self._logged, len(lines))
        if history_lines and not joining and self._history_said != folder:
            self._history_said = folder
            self.outlet.event(f"mind: joined run {folder} part-way: {history_lines} earlier line{'s' if history_lines != 1 else ''} "
                              f"shown here, not re-sent as coded events", "INFO", now)
        # hardware
        control = self._control()
        rows = cell_state.hardware_health(discovery, now, box_status=status if status_fresh else None, control=control,
                                          mind_feed=(last_line, f"ssh {self.config.host} run folder tail"))
        for row in rows:
            if self._hardware.get(row.name) != row.lane:
                self._hardware[row.name] = row.lane
                self.outlet.lane(rerun_layouts.hardware_lane(row.name), row.lane, now)
                self.hardware_colours.note(rerun_layouts.hardware_lane(row.name), row.lane)
        self.outlet.note(rerun_layouts.HARDWARE_NOTE, cell_state.hardware_markdown(rows, now), now)
        # system
        found = processes()
        helpers = {name: bool(found[name]) for name in cell_state_helpers()}
        helpers["box pull"] = helpers["box pull"] or pulled_within(self.config.pull_status, 300.0, now)
        services = []
        if status_fresh:
            _, running, _ = cell_state.running_app(status or {})
            for service in running:
                name, words = str(service.get("service")), cell_state.service_lane_words(str(service.get("status")))
                services.append(name)
                if self._services.get(name) != words:
                    if name in self._services:
                        self.outlet.event(f"box service {name}: {self._services[name]} -> {words}", "WARN" if words != "running" else "INFO", now)
                    self._services[name] = words
                    self.outlet.lane(rerun_layouts.system_lane(name), words, now)
                    self.service_colours.note(rerun_layouts.system_lane(name), words)
        graph = cell_state.system_graph(status if status_fresh else None, discovery, self.rig, now=now, listening=listening(),
                                        processes=helpers, mind_feed=(last_line, "ssh tail"), health=rows)
        compose_text, compose_source = compose_file()
        launched = cell_state.launched_markdown(status if status_fresh else None, self.rig, cell_state.compose_services(compose_text),
                                                compose_source, discovery, mind_command=self.command) \
            + "\n\n" + cell_state.connections_markdown(graph) + f"\n\n_{self.tree_note}_" + \
            (f"\n\n_{self.body.reason}_" if self.body.reason else "") + (f"\n\n_{self.arm.note}_" if self.arm.note else "") + \
            (f"\n\n_{look_note}_" if look_note else "")
        if launched != self._launched[0] or now - self._launched[1] > 60.0:
            self._launched = (launched, now)
            self.outlet.note(rerun_layouts.LAUNCHED_NOTE, launched, now)
        if stream is not None:
            with self._stream_lock:
                draw_system(stream, graph, now)
                self.hardware_colours.apply(stream)
                self.service_colours.apply(stream)
        # the blueprint: on a new recording, a program / service / device change, or a viewer that sends its own layout
        live_devices = frozenset(str(d.get("entity_root")) for d in (discovery or {}).get("devices") or () if d.get("live"))
        viewers = found["robot-view"] | found["data-recorder view"]
        if viewers - self._viewers or live_devices - self._live_devices:
            self._reassert_at = [now + delay for delay in REASSERT_AFTER_S]
        self._viewers, self._live_devices = viewers, live_devices
        key = (self._recording_id, program, tuple(services), tuple(row.name for row in rows), self._tree_version)
        due = [t for t in self._reassert_at if t <= now]
        if stream is not None and self.send_blueprint and (key != self._blueprint_key or due):
            self._reassert_at = [t for t in self._reassert_at if t > now]
            self._blueprint_key = key
            self._send_blueprint(stream, self._blueprint(discovery, program, services, [row.name for row in rows]))
        with self.lock:
            self.state.stats["published"] += 1

    def _control(self) -> tuple[str, str] | None:
        """The newest pulled session's control-loop verdict (control_cycle.grade + sentence on its trend row)."""
        try:
            with self.config.control_cycle.open("rb") as handle:
                handle.seek(0, os.SEEK_END)
                handle.seek(max(0, handle.tell() - 8192))
                last = handle.read().decode(errors="replace").strip().splitlines()[-1]
            from data_recorder import control_cycle

            row = json.loads(last)
            cycle = control_cycle.cycle_of(row)
            verdict = control_cycle.grade(cycle)
            age = time.time() - float(row.get("end") or row.get("recorded") or 0)
            return verdict.level, f"{control_cycle.sentence(cycle, verdict)} ({row.get('session')}, {age / 60:.0f} min ago)"
        except Exception:  # noqa: BLE001 - no trend file yet: the row says no data
            return None


def cell_state_helpers() -> tuple[str, ...]:
    return tuple(HELPER_PATTERNS)


def pulled_within(status: Path, seconds: float, now: float) -> bool:
    """box_pull runs from a timer (no long-lived process): it counts as running when its status file is recent and ok."""
    try:
        document = json.loads(status.read_text())
        return bool(document.get("ok")) and now - float(document.get("time") or 0) <= seconds
    except (OSError, ValueError, TypeError):
        return False


def compose_file(repo: Path = PROVISIONING, path: str = "release/docker-compose.yml") -> tuple[str, str]:
    """The box release's launch file as committed (WHY HEAD, not the working tree: a peer may have edits there that never
    reached the box)."""
    commit = _git(repo, "rev-parse", "--short", "HEAD")
    text = _git(repo, "show", f"HEAD:{path}")
    return text, f"{repo.name}@{commit or '?'}:{path}"


# ── replay (the offline proof of the bt Mind tab) ────────────────────────────────────────────────────────────────────────


def folder_observations(folder: Path) -> list[Observation]:
    """A run folder's attempts.jsonl and tree_events.jsonl lines with their unix times. WHY the tree clock is aligned to the
    attempt records: tree_events' `t_s` runs from the loop's start, not the folder's; each `pick-*` play's `finished` is the
    end of an attempt whose record carries `wall_end`, so the median of those pairs puts the two files on one clock."""
    start = mind_state.folder_start(folder.name)
    found: dict[str, list[dict]] = {}
    for name, source in (("attempts.jsonl", "attempts"), ("tree_events.jsonl", "tree")):
        path = folder / name
        if path.exists():
            found[source] = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    out: list[Observation] = []
    attempts = found.get("attempts", [])
    walls = mind_state.record_walls(attempts, start)
    out += [Observation(wall if wall is not None else (start or 0.0), "attempts", r) for wall, r in zip(walls, attempts)]
    tree = found.get("tree", [])
    if tree:
        ends = [float(r["wall_end"]) for r in attempts if "stage_failed" in r and r.get("wall_end") is not None]
        plays = [float(r["t_s"]) for r in tree if r.get("kind") == "jtc" and r.get("event") == "finished"
                 and str(r.get("name", "")).startswith("pick")]
        pairs = sorted(end - t for end, t in zip(ends, plays))
        offset = pairs[len(pairs) // 2] if pairs else (start or 0.0)
        out += [Observation(offset + float(r.get("t_s") or 0.0), "tree", r) for r in tree]
    return sorted(out, key=lambda o: o.wall)


def replay(folder: Path, out: Path, *, tree_stack: Path | None = None) -> Path:
    """One run folder through the same derivation, publisher and drawing as the live feed, into an .rrd with the four-tab
    blueprint (Mind tab active)."""
    import rerun as rr

    trees, note = load_trees(tree_stack or newest_tree_stack())
    observations = folder_observations(folder)
    program = "bt" if any(o.source == "tree" for o in observations) else "v1"
    if program == "bt" and "bt" not in trees:
        raise RuntimeError(note)
    stream = rr.RecordingStream(APPLICATION_ID, recording_id=f"mind-replay-{folder.name}")
    out.parent.mkdir(parents=True, exist_ok=True)
    stream.save(str(out))
    outlet = StreamOutlet(stream)  # WHY never TapOutlet here: a replay writes a file; it must not reach the live recorder
    publisher = MindPublisher(outlet, trees)
    steps = mind_state.TreeSteps(trees["bt"]) if program == "bt" else None
    for index, observation in enumerate(observations):
        lines = [o for o in observations[: index + 1]]
        snapshot = derive(program, trees, lines, [], session=folder.name)
        publisher.publish(snapshot, now_wall=observation.wall, feed_age_s=0.0, stream=stream, run=folder.name)
        publish_line(outlet, stream, observation, steps, run=folder.name)
    # the look frames the pull kept (rsync keeps the box's file time: when each picture was taken), where the live tap logs them
    for look in sorted((folder / "looks").glob("look_*.jpg")):
        data = look.read_bytes()
        if whole_jpeg(data):
            outlet.image(rerun_layouts.LOOK_CAMERA, data, look.stat().st_mtime)
    publisher.colours.apply(stream, now=True)
    blueprint = rerun_layouts.live_tabs(trees={program: trees[program]}, body=rerun_layouts.BodyParts(reason="replay: no joints"),
                                        active_tab=1)
    stream.send_blueprint(blueprint, make_active=True, make_default=True)
    stream.flush(timeout_sec=10.0)
    stream.disconnect()
    return out


def _exit_on_term(*_: Any) -> None:
    raise SystemExit(0)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m data_recorder.mind_feed", description=__doc__.split("\n\n")[0])
    parser.add_argument("--config", type=Path, help="the rig TOML (box host, key, UDP port, discovery doc)")
    parser.add_argument("--urdf", type=Path, default=None, help=f"the arm's URDF for Body (default {LIGHT_URDF})")
    parser.add_argument("--tree-stack", type=Path, default=None,
                        help="robot_bt + robot_skills pin (default: the newest armhold-next*, re-checked every minute)")
    parser.add_argument("--looks-over-ssh", action="store_true",
                        help="fetch each look frame with `ssh cat` (one fork on the box per look) instead of the box's :8077 file server")
    parser.add_argument("--seconds", type=float, default=None, help="stop after this long (default: run until stopped)")
    parser.add_argument("--replay", type=Path, help="a run folder: write its Mind tab to --out instead of running live")
    parser.add_argument("--out", type=Path, help="the .rrd --replay writes")
    parser.add_argument("--no-blueprint", action="store_true",
                        help="never send the layout (once the recorder sends live_tabs itself: docs/patches/service-live-tabs.patch)")
    args = parser.parse_args(argv)
    if args.replay:
        out = replay(args.replay, args.out or Path(f"{args.replay.name}.mind.rrd"), tree_stack=args.tree_stack)
        print(out)
        return 0
    if args.config is None:
        parser.error("--config is required for the live feed")
    config = config_from_rig(args.config, urdf=args.urdf, tree_stack=args.tree_stack, looks_over_ssh=args.looks_over_ssh or None)
    feed = MindFeed(config, send_blueprint=not args.no_blueprint)
    # WHY: systemd stops a unit with SIGTERM; as SystemExit it runs run()'s finally, which stops the ssh session and the FK
    # worker by their recorded process, never leaving them behind
    signal.signal(signal.SIGTERM, _exit_on_term)
    print(f"mind_feed: box {config.host}, tap udp :{config.udp_port}, {feed.tree_note}; body: {feed.body.reason or 'composed layout'}",
          file=sys.stderr)
    feed.run(args.seconds)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
