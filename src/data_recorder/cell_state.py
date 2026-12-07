"""The arm cell's "body" health and "system" map, from documents that already exist. Pure functions only.

    rows = hardware_health(discovery, now, box_status=status, control=("green", "control loop: 2.4 % late ..."))
    hardware_markdown(rows, now)                     # the Hardware tab's table
    graph = system_graph(status, discovery, rig, listening={9877, 9090}, processes={"obsbot tap": True}, mind=...)
    launched_markdown(status, rig, compose_text, compose_source, discovery)   # "what is launched", generated, never hand-kept

Inputs (read by mind_feed.py, the I/O shell): the recorder's discovery doc (`rerun-discovery/1`: each device's last sample
and each remote link), the box's `GET /api/status` (supervisor services, the arm heartbeat, the box recorder), the rig TOML
and the box release's compose file.

WHY truthful states (Zach's rule): a device with no sample reads "no data", never live; one that had samples and stopped reads
"stale" with its age. Nothing here fills in a missing value.
"""

from __future__ import annotations

from collections.abc import Collection, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

LIVE, STALE, NO_DATA, DOWN = "live", "stale", "no data", "down"
# The lane state each health state is published as. WHY these words: the recorder colours a lane by its words
# (recorder.lane_colour: "waiting..." grey, "...warn..." amber, "...dropped..." red, anything else a calm hue), so the words
# carry the colour through both backends without a second palette.
LANE_WORDS = {LIVE: "live", STALE: "stale (warn)", NO_DATA: "waiting (no data)", DOWN: "down (link dropped)"}
HEALTH_COLOURS = {LIVE: (52, 168, 83, 255), STALE: (230, 160, 40, 255), NO_DATA: (150, 150, 150, 255),
                  DOWN: (215, 60, 60, 255), "info": (110, 130, 160, 255)}
# a box service's supervisor status -> a health state for the system graph
SERVICE_STATES = {"running": LIVE, "exited": NO_DATA, "downloaded": NO_DATA, "installing": STALE, "starting": STALE,
                  "stopped": DOWN, "dead": DOWN, "restarting": STALE}
JOINTS_GAP_NOTE = "joints.json is written by arm-hold only: a ~45 s gap during each pick is expected (box_tap.py)"


@dataclass(frozen=True)
class DeviceHealth:
    name: str  # code id: can_11, obsbot, box_link, mind_feed, control_loop, recorder
    label: str  # plain words
    state: str  # LIVE | STALE | NO_DATA | DOWN
    age_s: float | None = None  # since the newest sample
    source: str = ""
    note: str = ""
    words: str = ""  # what the table says instead of the state's own word (the control loop's verdict)

    @property
    def lane(self) -> str:
        return LANE_WORDS[self.state]


def _age_state(last: float | None, now: float, live_within_s: float) -> tuple[str, float | None]:
    if last is None:
        return NO_DATA, None
    age = max(0.0, now - float(last))
    return (LIVE if age <= live_within_s else STALE), age


def _serial(key: str) -> str:
    """`usb:8086:0b07:042222070792` -> `042222070792` (a device key's serial, if it has one)."""
    parts = key.split(":")
    return parts[3].split("@")[0] if key.startswith("usb:") and len(parts) >= 4 else ""


def hardware_health(discovery: Mapping[str, Any] | None, now: float, *, live_within_s: float = 3.0,
                    discovery_stale_s: float = 10.0, box_status: Mapping[str, Any] | None = None,
                    control: tuple[str, str] | None = None, mind_feed: tuple[float | None, str] | None = None
                    ) -> tuple[DeviceHealth, ...]:
    """One row per thing that should be streaming: the recorder itself, each rig device (CAN boards, cameras, OBSBOT), each
    remote link (the box), the control loop's last graded session (`control`: (green|yellow|red|unknown, sentence)) and the
    mind feed (`mind_feed`: (its last line's wall time, where it reads from))."""
    rows: list[DeviceHealth] = []
    if discovery is None:
        rows.append(DeviceHealth("recorder", "flight recorder (data-recorder.service)", NO_DATA, None, "",
                                 "no discovery doc: the recorder is not running"))
        return tuple(rows)
    updated = discovery.get("updated")
    state, age = _age_state(updated, now, discovery_stale_s)
    rows.append(DeviceHealth("recorder", "flight recorder (data-recorder.service)", state if state == LIVE else DOWN, age,
                             "its discovery doc (rerun.json)", "" if state == LIVE else
                             "its discovery doc stopped updating: every row below is as of then"))
    box_devices = " ".join(str(v) for v in ((box_status or {}).get("arm") or {}).get("devices", {}).values()) if box_status else ""
    for device in discovery.get("devices") or ():
        name = str(device.get("entity_root", "")).rsplit("/", 1)[-1] or str(device.get("key"))
        state, age = _age_state(device.get("last_t"), now, live_within_s)
        source = str(device.get("source") or "")
        note = ""
        if name.startswith("can_") and source.startswith("box"):
            note = JOINTS_GAP_NOTE if state == STALE else ""
        serial = _serial(str(device.get("key") or ""))
        if state == NO_DATA and serial and serial in box_devices:
            note = f"plugged into the arm's mini PC (its arm uses {serial}); no tap streams it to this recorder"
        elif state == NO_DATA and not source:
            note = "no sample since the recorder started"
        rows.append(DeviceHealth(name, f"{device.get('label') or name} ({name})", state, age, source, note))
    for link in discovery.get("links") or ():
        link_state = str(link.get("state") or "")
        state = {"live": LIVE, "joints stale": STALE, "link down": DOWN, "stopped": DOWN}.get(link_state, NO_DATA)
        age = link.get("joints_age_s")
        rows.append(DeviceHealth("box_link", f"box link: {link.get('name')} ({link.get('host')})", state,
                                 None if age is None else float(age), "ssh box tap (box-joint-state)",
                                 f"tap says {link_state!r}" + (f"; last error: {link.get('last_error')}" if link.get("last_error") else "")))
    if control is not None:
        verdict, sentence = control
        state = {"green": LIVE, "yellow": STALE, "red": DOWN}.get(verdict, NO_DATA)
        rows.append(DeviceHealth("control_loop", "control loop (20 ms arm loop, last pulled session)", state, None,
                                 "control_cycle.jsonl (box_pull)", sentence, words=f"{verdict}"))
    if mind_feed is not None:
        last, where = mind_feed
        state, age = _age_state(last, now, 30.0)
        rows.append(DeviceHealth("mind_feed", "mind feed (program steps from the box run folder)", state, age, where,
                                 "" if state == LIVE else "no new line from the box's run folder"))
    return tuple(rows)


def _age_words(age: float | None) -> str:
    if age is None:
        return "never"
    return f"{age:.1f} s ago" if age < 60 else f"{age / 60:.0f} min ago" if age < 7200 else f"{age / 3600:.1f} h ago"


def hardware_markdown(rows: Sequence[DeviceHealth], now: float) -> str:
    """The Hardware tab's table: every row's state, its newest sample's age, where it comes from, and a note."""
    # WHY words, no coloured emoji: Rerun's markdown font has none (they render as grey circles); a problem is in bold
    icon = {LIVE: "live", STALE: "**STALE**", NO_DATA: "no data", DOWN: "**DOWN**"}
    counts = {state: sum(1 for row in rows if row.state == state) for state in (LIVE, STALE, NO_DATA, DOWN)}
    lines = [f"**{counts[LIVE]} live · {counts[STALE]} stale · {counts[NO_DATA]} no data · {counts[DOWN]} down**", "",
             "| device | state | newest sample | source | note |", "|---|---|---|---|---|"]
    for row in rows:
        state = (f"**{row.words}**" if row.state != LIVE else row.words) if row.words else icon[row.state]
        lines.append(f"| {row.label} | {state} | {_age_words(row.age_s) if row.name not in ('control_loop',) else '-'} "
                     f"| {row.source.replace('|', '/')} | {row.note.replace('|', '/')} |")
    return "\n".join(lines)


# ── the system map ───────────────────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class GraphNode:
    node_id: str
    label: str
    state: str  # a health state (LIVE ...) or "info" for a passive thing (a file)
    column: int  # 0 box services, 1 box files/ports, 2 workstation taps, 3 workstation services, 4 viewers


@dataclass(frozen=True)
class GraphEdge:
    source: str
    target: str
    label: str


@dataclass(frozen=True)
class SystemGraph:
    nodes: tuple[GraphNode, ...] = ()
    edges: tuple[GraphEdge, ...] = ()

    def positions(self, column_gap: float = 260.0, row_gap: float = 46.0) -> dict[str, tuple[float, float]]:
        rows: dict[int, int] = {}
        out = {}
        for node in self.nodes:
            row = rows.get(node.column, 0)
            rows[node.column] = row + 1
            out[node.node_id] = (node.column * column_gap, row * row_gap)
        return out


@dataclass(frozen=True)
class RigTap:
    """One `[[tap]]` of the rig TOML, as the system map names it."""

    kind: str
    where: str  # host / path / port


def rig_taps(rig: Mapping[str, Any]) -> tuple[RigTap, ...]:
    out = []
    for tap in rig.get("tap") or ():
        kind = str(tap.get("kind"))
        if tap.get("enabled") is False:
            continue
        where = tap.get("host") if kind == "box-joint-state" else tap.get("path") or f"{tap.get('host') or '127.0.0.1'}:{tap.get('port')}"
        if kind == "jpeg-file":
            where = f"{tap.get('camera')}: {tap.get('path')}"
        out.append(RigTap(kind, str(where)))
    return tuple(out)


def _service_state(status: str) -> str:
    return SERVICE_STATES.get(status.lower(), STALE)


def running_app(box_status: Mapping[str, Any]) -> tuple[str, list[Mapping[str, Any]], list[Mapping[str, Any]]]:
    """(the app the box runs, its services, every other app's services): the app with the most running services."""
    services = list(((box_status.get("supervisor") or {}).get("services")) or ())
    apps: dict[str, list[Mapping[str, Any]]] = {}
    for service in services:
        apps.setdefault(str(service.get("app")), []).append(service)
    if not apps:
        return "", [], []
    app = max(apps, key=lambda name: (sum(str(s.get("status")).lower() == "running" for s in apps[name]), name != "amd64-supervisor"))
    return app, apps[app], [s for name, group in apps.items() if name != app for s in group]


def system_graph(box_status: Mapping[str, Any] | None, discovery: Mapping[str, Any] | None, rig: Mapping[str, Any], *,
                 now: float, listening: Collection[int] = (), processes: Mapping[str, bool] | None = None,
                 mind_feed: tuple[float | None, str] | None = None, health: Sequence[DeviceHealth] = ()) -> SystemGraph:
    """Components and who talks to whom, from what each one reports (never a hand-kept diagram):
    box services (supervisor) -> the files and ports they expose -> the workstation's taps -> the recorder -> its backends
    -> the viewers."""
    nodes: list[GraphNode] = []
    edges: list[GraphEdge] = []
    by_name = {row.name: row for row in health}
    processes = processes or {}

    def node(node_id: str, label: str, state: str, column: int) -> None:
        nodes.append(GraphNode(node_id, label, state, column))

    def edge(source: str, target: str, label: str) -> None:
        edges.append(GraphEdge(source, target, label))

    # the box
    if box_status is None:
        node("box", "arm mini PC: /api/status unreachable", DOWN, 0)
    else:
        app, services, others = running_app(box_status)
        arm = box_status.get("arm") or {}
        services = sorted(services, key=lambda s: (str(s.get("service")) != "arm", str(s.get("service")) not in ("status", "recorder", "obsbot")))
        for service in services:
            name = str(service.get("service"))
            status = str(service.get("status"))
            extra = f" · {arm.get('program')} {arm.get('mode')}" if name == "arm" and arm else ""
            node(f"box:{name}", f"{name} ({status}{extra})", _service_state(status), 0)
        staged = sorted({(str(s.get("app")), str(s.get("status")), str(s.get("release_id"))) for s in others
                         if str(s.get("app")) != "amd64-supervisor"})
        for other_app, status, release in staged:
            node(f"box:app:{other_app}", f"release {other_app} #{release}: {status.lower()}, not running", NO_DATA, 0)
        node("box:files:joints", "joints.json (arm-hold)", "info", 1)
        node("box:files:heartbeat", "arm.json heartbeat", "info", 1)
        node("box:files:runs", "run folder (attempts / tree_events)", "info", 1)
        node("box:port:status", "status :80 /api/status", LIVE, 1)
        edge("box:arm", "box:files:joints", "writes")
        edge("box:arm", "box:files:heartbeat", "writes")
        edge("box:arm", "box:files:runs", "writes")
        if any(str(s.get("service")) == "status" for s in services):
            edge("box:files:heartbeat", "box:status", "reads")
            edge("box:status", "box:port:status", "serves")
        if any(str(s.get("service")) == "recorder" for s in services):
            node("box:port:recorder", "box recorder :8077 (dumps, lowrate, runs)", LIVE, 1)
            edge("box:recorder", "box:port:recorder", "serves")
            edge("box:files:joints", "box:recorder", "reads")
        if any(str(s.get("service")) == "obsbot" for s in services):
            node("box:port:obsbot", "OBSBOT stream :47911", LIVE, 1)
            edge("box:obsbot", "box:port:obsbot", "serves")
    # the workstation's taps (rig TOML) into the recorder
    recorder_state = by_name.get("recorder").state if "recorder" in by_name else (LIVE if discovery else NO_DATA)
    node("ws:recorder", "data-recorder.service (flight recorder)", recorder_state, 3)
    for tap in rig_taps(rig):
        if tap.kind == "box-joint-state":
            state = by_name["box_link"].state if "box_link" in by_name else NO_DATA
            node("ws:tap:box", f"ssh box tap -> {tap.where}:22222 (nice 19)", state, 2)
            edge("box:files:joints", "ws:tap:box", "joints 10 Hz")
            edge("box:files:heartbeat", "ws:tap:box", "phases")
            edge("ws:tap:box", "ws:recorder", "devices, joints, events")
        elif tap.kind == "udp":
            port = tap.where.rsplit(":", 1)[-1]
            node(f"ws:tap:udp{port}", f"udp {tap.where}", LIVE if recorder_state == LIVE else NO_DATA, 2)
            edge(f"ws:tap:udp{port}", "ws:recorder", "datagrams")
            if tap.where.startswith("0.0.0.0") and box_status is not None:
                edge("box:recorder", f"ws:tap:udp{port}", "box.dump")
        elif tap.kind == "jpeg-file":
            camera = tap.where.split(":", 1)[0]
            state = by_name[camera].state if camera in by_name else NO_DATA
            node(f"ws:tap:{camera}", f"jpeg file: {camera}", state, 2)
            edge(f"ws:tap:{camera}", "ws:recorder", "frames")
    if processes.get("obsbot tap"):
        node("ws:obsbot_tap", "obsbot-net tap (writes obsbot.jpg)", LIVE, 2)
        if box_status is not None and any(n.node_id == "box:port:obsbot" for n in nodes):
            edge("box:port:obsbot", "ws:obsbot_tap", "frames")
        if any(n.node_id == "ws:tap:obsbot" for n in nodes):
            edge("ws:obsbot_tap", "ws:tap:obsbot", "obsbot.jpg")
    # the mind feed (this sidecar)
    if mind_feed is not None:
        state, _ = _age_state(mind_feed[0], now, 30.0)
        node("ws:mind", "mind feed (data-recorder-mind)", state, 2)
        if box_status is not None:
            edge("box:files:runs", "ws:mind", "ssh tail (nice 19)")
            edge("box:port:status", "ws:mind", "GET 0.5 Hz")
        edge("ws:mind", "ws:tap:udp47800" if any(n.node_id == "ws:tap:udp47800" for n in nodes) else "ws:recorder",
             "lanes, notes, events")
    if processes.get("box pull"):
        node("ws:box_pull", "box_pull (every 2 min, rsync)", LIVE, 3)
        if box_status is not None:
            edge("box:port:recorder" if any(n.node_id == "box:port:recorder" for n in nodes) else "box:files:runs",
                 "ws:box_pull", "sessions, dumps")
    # backends and viewers
    backends = [str(b) for b in ((rig.get("live") or {}).get("backends") or ["rerun"])]
    live = rig.get("live") or {}
    grpc, web, fox = int(live.get("grpc_port", 9877)), int(live.get("web_port", 9090)), int(live.get("foxglove_port", 8765))
    node("ws:rerun", f"Rerun server gRPC :{grpc}", LIVE if grpc in listening else DOWN, 3)
    edge("ws:recorder", "ws:rerun", "records")
    if mind_feed is not None:
        edge("ws:mind", "ws:rerun", "tree graph, layout")
    node("viewer:web", f"Rerun web viewer :{web}", LIVE if web in listening else DOWN, 4)
    node("viewer:native", "robot-view bam-arm (native viewer)", "info", 4)
    edge("ws:rerun", "viewer:web", "")
    edge("ws:rerun", "viewer:native", "")
    if "foxglove" in backends:
        node("ws:foxglove", f"Foxglove ws :{fox}" + ("" if fox in listening else " (configured, not listening)"),
             LIVE if fox in listening else DOWN, 3)
        edge("ws:recorder", "ws:foxglove", "records")
        node("viewer:foxglove", "app.foxglove.dev", "info", 4)
        edge("ws:foxglove", "viewer:foxglove", "")
    return SystemGraph(tuple(nodes), tuple(edges))


# ── "what is launched" ───────────────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class ComposeService:
    name: str
    settings: Mapping[str, str] = field(default_factory=dict)  # network_mode, restart, ports, mem_limit, cpu_shares ...
    environment: tuple[str, ...] = ()


def compose_services(text: str) -> tuple[ComposeService, ...]:
    """The services of a docker-compose file, read by indentation (no YAML library: data_recorder stays dependency-light).
    Only what the launch summary shows: each service's scalar settings, its ports and its environment lines."""
    services: list[ComposeService] = []
    in_services = False
    name, settings, environment, section = None, {}, [], ""

    def flush() -> None:
        if name is not None:
            services.append(ComposeService(name, dict(settings), tuple(environment)))

    for raw in text.splitlines():
        line = raw.split(" #", 1)[0].rstrip() if not raw.lstrip().startswith("#") else ""
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip())
        stripped = line.strip()
        if indent == 0:
            if in_services:
                flush()
                name = None
            in_services = stripped == "services:"
            continue
        if not in_services:
            continue
        if indent == 2 and stripped.endswith(":"):
            flush()
            name, settings, environment, section = stripped[:-1], {}, [], ""
        elif indent == 4 and name is not None:
            key, _, value = stripped.partition(":")
            section = key if not value.strip() else ""
            if value.strip():
                settings[key] = value.strip().strip("'\"")
        elif indent >= 6 and name is not None and section:
            item = stripped[2:] if stripped.startswith("- ") else stripped
            item = item.strip("'\"")
            if section == "environment":
                if "=" not in item and ": " in item:  # the mapping form, KEY: "value"
                    key, _, value = item.partition(": ")
                    item = f"{key}={value.strip().strip(chr(34) + chr(39))}"
                environment.append(item)
            elif section in ("ports", "volumes"):
                settings[section] = (settings.get(section, "") + " " + item).strip()
    flush()
    return tuple(services)


def launched_markdown(box_status: Mapping[str, Any] | None, rig: Mapping[str, Any], compose: Sequence[ComposeService],
                      compose_source: str, discovery: Mapping[str, Any] | None, *, mind_command: str = "") -> str:
    """The System tab's "what is launched": what the box's supervisor runs, the arm program, the release compose (its
    launch file) and the workstation side, each generated from the document that states it."""
    lines = ["## The arm's mini PC (box)"]
    if box_status is None:
        lines.append("**/api/status unreachable** - nothing below is from the box.")
    else:
        app, services, others = running_app(box_status)
        lines += [f"`{box_status.get('name')}` · {(box_status.get('balena_os') or {}).get('version', '')} · running app "
                  f"**{app}** (from the supervisor)", "", "| service | status | release |", "|---|---|---|"]
        lines += [f"| {s.get('service')} | {s.get('status')} | {s.get('release_id')} |" for s in services]
        staged = [s for s in others if str(s.get("app")) != "amd64-supervisor"]
        if staged:
            apps = sorted({f"{s.get('app')} #{s.get('release_id')} ({str(s.get('status')).lower()})" for s in staged})
            lines += ["", f"Also on the box, not running: {', '.join(apps)}."]
        arm = box_status.get("arm") or {}
        if arm:
            lines += ["", "### The arm program (heartbeat)",
                      f"program **{arm.get('program')}** · mode **{arm.get('mode')}** · belt {arm.get('belt')} · learned "
                      f"{arm.get('learned')} · phase `{arm.get('phase')}` · heartbeat {arm.get('age_seconds')} s old"]
            devices = arm.get("devices") or {}
            if devices:
                lines.append("devices: " + ", ".join(f"{k} `{v}`" for k, v in devices.items()))
        recorder = box_status.get("recorder") or {}
        if recorder:
            lines += ["", f"box recorder: running {recorder.get('running')}, {recorder.get('boards_live')}/{recorder.get('boards')} "
                      f"boards live, empty-session streak {recorder.get('empty_streak')}"]
    lines += ["", f"### Launch file: `{compose_source}`",
              "What each service is started with (the box was pushed as a local release; the box does not report which "
              "commit it was built from, so this is the committed file, not proof of what runs).", "",
              "| service | network | restart | ports | limits |", "|---|---|---|---|---|"]
    for service in compose:
        settings = service.settings
        limits = ", ".join(f"{k} {settings[k]}" for k in ("cpu_shares", "mem_limit", "privileged") if k in settings)
        lines.append(f"| {service.name} | {settings.get('network_mode', 'bridge')} | {settings.get('restart', '')} | "
                     f"{settings.get('ports', '')} | {limits} |")
    for service in compose:
        if service.environment:
            lines += ["", f"`{service.name}` environment: " + " · ".join(f"`{item}`" for item in service.environment)]
    lines += ["", "## This workstation"]
    if discovery is not None:
        lines.append(f"- **data-recorder.service**: `{discovery.get('start_cmd')}`")
    else:
        lines.append("- **data-recorder.service**: no discovery doc (not running)")
    live = rig.get("live") or {}
    lines.append(f"- live backends: {', '.join(map(str, live.get('backends') or ['rerun']))} · gRPC :{live.get('grpc_port', 9877)} · "
                 f"web :{live.get('web_port', 9090)}")
    for tap in rig_taps(rig):
        lines.append(f"- tap **{tap.kind}**: {tap.where}")
    if mind_command:
        lines.append(f"- **mind feed** (data-recorder-mind.service): `{mind_command}`")
    return "\n".join(lines)


def listening_ports(proc_net_tcp: Iterable[str]) -> set[int]:
    """Local ports in LISTEN state from /proc/net/tcp lines (state 0A), no `ss` fork."""
    ports = set()
    for line in proc_net_tcp:
        parts = line.split()
        if len(parts) > 3 and parts[3] == "0A" and ":" in parts[1]:
            ports.add(int(parts[1].rsplit(":", 1)[1], 16))
    return ports



def service_lane_words(status: str) -> str:
    """A box service's supervisor status as lane words (recorder.lane_colour colours them: running calm, the rest grey)."""
    word = status.lower()
    return "running" if word == "running" else f"waiting ({word})"


def connections_markdown(graph: SystemGraph) -> str:
    """Who talks to whom, as a table generated from the same edges the graph draws (Rerun 0.40 draws no edge labels)."""
    labels = {node.node_id: node.label for node in graph.nodes}
    lines = ["### Who talks to whom", "", "| from | to | what |", "|---|---|---|"]
    lines += [f"| {labels.get(e.source, e.source)} | {labels.get(e.target, e.target)} | {e.label} |" for e in graph.edges]
    return "\n".join(lines)
