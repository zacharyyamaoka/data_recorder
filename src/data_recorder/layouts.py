"""Foxglove layouts for what the recorder and the runs actually emit, generated from code, never hand-kept.

    from data_recorder import layouts

    layouts.all_layouts()                     # [Layout("Live arm"), Layout("Fault review"), Layout("Joint tracking"), Layout("Sim device")]
    layouts.live_arm()                        # one Layout: its name, the Foxglove layout document (`data`), the topics it reads
    layouts.write()                           # layouts/foxglove/<slug>.json, byte-stable, for Foxglove's Layouts -> Import from file
    layouts.push(layouts.all_layouts(), dry_run=True)   # what POST/PATCH /v1/layouts would do; without dry_run it does it

    python -m data_recorder.layouts write             # regenerate layouts/foxglove/*.json
    python -m data_recorder.layouts check             # exit 1 if the committed JSON differs from a fresh generation
    python -m data_recorder.layouts push --dry-run    # no key needed; prints the plan
    python -m data_recorder.layouts push              # needs FOXGLOVE_API_KEY or ~/.config/foxglove/api_key (600)

Our domain, Foxglove's nouns: a `Layout` is a frozen value (name + Foxglove's own layout document); a `Profile` says which
topics one kind of device writes and what its joints are called. Each layout is ONE function of a Profile; the verbs
(`write`, `check`, `push`) are plain module functions. WHY (Zach, 2026-12-07): "keep our own functional domain model, using
Foxglove's nouns" - types flow, verbs are functions, no manager class.

Where the topic names come from (read from the producers, 2026-12-07):
  - the real arm, live: `sinks.FoxgloveSink` (the always-on recorder's Foxglove backend) maps the box tap's joints to
    `/servo/state` ({name[], position[] rad, position_deg[]}, ONE board per message: each board has its own stamp),
    `.command` series to `/servo/command`, the OBSBOT frames to `/devices/obsbot/image/real` (foxglove.CompressedImage),
    coded events and faults to `/events` (data_recorder/Event) AND `/log` (foxglove.Log). The always-on recorder's low-rate
    tier is ALSO written as run/1.x MCAP on exactly these topics and schemas (`sinks.LowRateRunSink`), so the device's
    history timeline opens in the same layouts;
  - run/1 MCAPs (`runs.record`, what hub.py uploads): `/servo/state`, `/servo/command` (robot_msgs ServoState/ServoCommand,
    arrays as {dtype, shape, data}), `/events` (data_recorder/Event: name, start, end, fields), `/world/object`,
    `/camera/look`, `/plan/servo_command_trajectory` (the sppm pick sims, 1528 runs on /archive by 12-07), and since
    run/1.3 (2026-12-07) `/log` (foxglove.Log, one per run.event()). Runs written before 2026-12-07 hold bare `NaN` in
    /servo/state and /servo/command (Python's json.dumps); runs.py now writes null (strict JSON), and the script skips both.

One schema per topic, live and history alike: every Log panel reads `/log` (foxglove.Log, which the Log panel needs), every
event marker reads `/events` (data_recorder/Event, the run/1.1 event). WHY (Zach, 2026-12-07): the same layout must work on
the live robot and on its history timeline.

Joints are shown in DEGREES by name through one Foxglove user script per layout (`/joints_deg`), carried inside the
layout. WHY a user script rather than message-path math alone: Foxglove's `.degrees()` converts a value, but `position`
is an array parallel to `name`, and on the live arm each message holds whichever board just moved, so `position[2]` is not
a fixed joint. The script keeps the latest angle per joint name, from either message shape, and publishes
{measured_deg, command_deg, error_deg} with one field per joint. Zach reads angles in degrees (memory: angles in degrees).

Not here, on purpose:
  - a 3D/URDF panel: Foxglove's URDF layer moves its links from TF (foxglove.FrameTransforms), which nothing emits yet;
    `/world/object` is our JSON PoseStamped, not foxglove.PoseInFrame, so the 3D panel would draw nothing. Cheap once a
    producer publishes FrameTransforms; until then a panel that shows nothing is a dead control.
  - Foxglove Events (the hub's device events, hub.upload_events) need no panel: Foxglove draws them on the timeline of a
    device's data. The `/events` StateTransitions row is the in-plot marker for the same moments.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import re
import sys
from collections.abc import Iterable, Mapping, Sequence
from pathlib import Path
from typing import Any

from data_recorder.schema import audio_path, device_root, image_path

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
OUTPUT_DIR = PACKAGE_ROOT / "layouts" / "foxglove"
SCRIPT_TOPIC = "/joints_deg"  # the user script's output; a layout topic that no recording carries, by design
HUB_FOLDER = "data_recorder"  # the Foxglove layout folder the pushed layouts live in
# WHY ORG_READ: the layouts are generated from this file, so an edit made in Foxglove would be overwritten by the next
# push. Read-only for the org says so up front; "Save as" makes a personal copy anyone can change.
HUB_PERMISSION = "ORG_READ"
TIMESTAMP_METHOD = "receiveTime"  # MCAP log time: runs.py stamps it with the producer's absolute clock
PANEL_TYPES = frozenset({"Plot", "Image", "Log", "StateTransitions", "RawMessages", "3D", "Table", "Indicator", "Audio"})


# ---------------------------------------------------------------- the domain


@dataclasses.dataclass(frozen=True)
class Profile:
    """What one kind of device writes: its topics and the joint names its state messages carry."""

    name: str
    joints: tuple[str, ...]
    joint_state_topic: str = "/servo/state"
    joint_command_topic: str = "/servo/command"
    events_topic: str = "/events"
    log_topic: str = "/log"  # foxglove.Log: what the Log panel renders (run/1.3 runs and the live backend both write it)
    image_topic: str | None = None
    # A microphone (2026-12-08): its sound (foxglove.RawAudio, the Audio panel plays it with the timeline) and the topic
    # its level scalars are on (sinks.FoxgloveTopics: /devices/<microphone> {sound_dbfs, sound_peak_dbfs, band_*_dbfs}).
    audio_topic: str | None = None
    sound_level_topic: str | None = None
    extra_topics: tuple[str, ...] = ()  # shown raw (RawMessages), e.g. a sim's object pose


@dataclasses.dataclass(frozen=True)
class Layout:
    """A Foxglove layout: its name and Foxglove's layout document (`configById`, `layout`, `userNodes`, ...)."""

    name: str
    data: Mapping[str, Any]
    profile: str = ""

    @property
    def slug(self) -> str:
        return re.sub(r"[^a-z0-9]+", "-", self.name.lower()).strip("-")

    @property
    def topics(self) -> frozenset[str]:
        """Every recorded topic a panel or the user script reads (the script's own output excluded)."""
        return panel_topics(self.data) - {script_output(self.data)}


# The real arm (catalog robot "bam-arm", bam_fb_v2 on the mini PC): joint names from the homed map
# (/archive/datasets/bam_rig/full_arm/homed/latest.json, 2026-12-03), in CAN order 11..17.
REAL_ARM = Profile(
    name="bam-arm",
    joints=("revolute_3", "revolute_6", "revolute_7", "revolute_11", "revolute_14", "revolute_17", "revolute_5"),
    image_topic=image_path("obsbot", "real"),
    audio_topic=audio_path("obsbot_mic", "real"),  # the OBSBOT's own microphone (obsbot_ptz_camera's obsbot_microphone node)
    sound_level_topic=device_root("obsbot_mic"),
)

# The five-bar pick sim (catalog "sim:Robot3.FiveBar_CrabClaw", the sppm runs): names as its /servo/state carries them.
# A sim twin of the real arm that names its joints like the real one (sim:bam_fb_v2) opens in "Live arm" unchanged.
SIM_FIVEBAR = Profile(
    name="sim:Robot3.FiveBar_CrabClaw",
    joints=("shoulder_joint", "l1_joint", "l2_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint", "eef_joint_1",
            "rail_joint"),
    extra_topics=("/camera/look",),  # /world/object is in only 279 of 1528 of its runs (none since 12-02): not shown
)


# ---------------------------------------------------------------- the user script


def joints_script(profile: Profile) -> str:
    """TypeScript for a Foxglove user script: latest angle per joint name in degrees, from either message shape
    (live: position[] in rad; run/1 MCAP: position = {dtype, shape, data}), plus command minus measured."""
    fields = "".join(f"  {joint}: number;\n" for joint in profile.joints)
    unknown = ", ".join(f"{joint}: NaN" for joint in profile.joints)
    return f"""\
// Generated by data_recorder.layouts for {profile.name}: edit the Python, never this script (it is regenerated).
// Joints in degrees by name. WHY: `position` is an array parallel to `name`, and the live arm sends one board per message,
// so a fixed index is not a fixed joint. Keeps the latest angle per joint; NaN until a joint has been seen.
import {{ Input }} from "./types";

export const inputs = ["{profile.joint_state_topic}", "{profile.joint_command_topic}"];
export const output = "{SCRIPT_TOPIC}";

type Joints = {{
{fields}}};
type Output = {{ measured_deg: Joints; command_deg: Joints; error_deg: Joints }};
type JointMessage = {{ name?: string[]; position?: number[] | {{ data?: number[] }} | null }};

const RAD_TO_DEG = 180 / Math.PI;
const measured: Joints = {{ {unknown} }};
const command: Joints = {{ {unknown} }};

function values(field: JointMessage["position"]): number[] {{
  if (Array.isArray(field)) return field;
  if (field && Array.isArray(field.data)) return field.data;
  return [];
}}

export default function script(event: Input<"{profile.joint_state_topic}"> | Input<"{profile.joint_command_topic}">): Output {{
  const message = event.message as unknown as JointMessage;
  const target = (event.topic === "{profile.joint_command_topic}" ? command : measured) as Record<string, number>;
  const positions = values(message.position);
  (message.name ?? []).forEach((joint, index) => {{
    const radians = positions[index];
    // WHY finite only: the sims send NaN for a joint they did not sample this tick; it must not erase the last angle
    if (joint in target && typeof radians === "number" && Number.isFinite(radians)) target[joint] = radians * RAD_TO_DEG;
  }});
  const error = {{ ...measured }} as Record<string, number>;
  for (const joint of Object.keys(error)) error[joint] = (command as Record<string, number>)[joint] - (measured as Record<string, number>)[joint];
  return {{ measured_deg: {{ ...measured }}, command_deg: {{ ...command }}, error_deg: error as Joints }};
}}
"""


def _user_nodes(profile: Profile) -> dict[str, Any]:
    # WHY a fixed id: the JSON must be byte-identical on every generation (the check test), and Foxglove keys user
    # scripts by an id of the layout's choosing.
    return {"joints-deg": {"name": f"Joints in degrees ({profile.name})", "sourceCode": joints_script(profile)}}


# ---------------------------------------------------------------- panels (Foxglove panel configs, by type)


def plot(title: str, series: Sequence[tuple[str, str]]) -> dict[str, Any]:
    """A time plot; `series` is (message path, label). Synced so every plot shares the timeline cursor."""
    return {"paths": [{"value": path, "enabled": True, "timestampMethod": TIMESTAMP_METHOD, "label": label}
                      for path, label in series],
            "showLegend": True, "legendDisplay": "top", "showXAxisLabels": True, "showYAxisLabels": True,
            "isSynced": True, "xAxisVal": "timestamp", "foxglovePanelTitle": title}


def image(title: str, topic: str) -> dict[str, Any]:
    return {"imageMode": {"imageTopic": topic}, "foxglovePanelTitle": title}


def audio(title: str, topic: str) -> dict[str, Any]:
    """Foxglove's Audio panel: plays a foxglove.RawAudio (or CompressedAudio) topic in step with the timeline, live or
    from a recording, and draws its waveform."""
    return {"topic": topic, "foxglovePanelTitle": title}


def sound_level(profile: Profile) -> dict[str, Any]:
    """How loud the cell is, dB re full scale: overall and the two bands the arm's clicks and squeals live in."""
    topic = profile.sound_level_topic
    return plot("Sound level (dBFS)", [(f"{topic}.sound_dbfs", "all"), (f"{topic}.band_1_3khz_dbfs", "1-3 kHz"),
                                       (f"{topic}.band_3_8khz_dbfs", "3-8 kHz")])


def log(title: str, topic: str) -> dict[str, Any]:
    """Foxglove's Log panel: needs foxglove.Log messages (`/log`: FoxgloveSink live, runs.event() in every run/1.3 MCAP)."""
    return {"topicToRender": topic, "searchTerms": [], "minLogLevel": 1, "foxglovePanelTitle": title}


def event_markers(title: str, topic: str) -> dict[str, Any]:
    """Events as coloured spans on the shared time axis. `name` is the event's name in a run's data_recorder/Event and
    the emitting path in a live foxglove.Log, so the one path marks both."""
    return {"paths": [{"value": f"{topic}.name", "timestampMethod": TIMESTAMP_METHOD, "label": "event"}],
            "isSynced": True, "showPoints": True, "foxglovePanelTitle": title}


def raw(title: str, topic: str) -> dict[str, Any]:
    return {"topicPath": topic, "diffEnabled": False, "expansion": "all", "showFullMessageForDiff": False,
            "foxglovePanelTitle": title}


def split(direction: str, panels: Sequence[Any], weights: Sequence[float] | None = None) -> Any:
    """Foxglove's mosaic tree: nested binary splits. Panels share the space by `weights` (equal by default)."""
    if len(panels) == 1:
        return panels[0]
    weights = list(weights or [1.0] * len(panels))
    first_share = weights[0] / sum(weights)
    return {"direction": direction, "first": panels[0], "second": split(direction, panels[1:], weights[1:]),
            "splitPercentage": round(100 * first_share, 1)}


def _document(config: Mapping[str, Any], tree: Any, user_nodes: Mapping[str, Any]) -> dict[str, Any]:
    # The shape of a Foxglove layout export (and of robot_dashboards' foxglove-kit layouts, 2026-11-30)
    return {"configById": dict(config), "globalVariables": {}, "userNodes": dict(user_nodes),
            "playbackConfig": {"speed": 1}, "layout": tree}


def _joint_series(profile: Profile, field: str, label: str) -> list[tuple[str, str]]:
    return [(f"{SCRIPT_TOPIC}.{field}.{joint}", f"{joint} {label}") for joint in profile.joints]


# ---------------------------------------------------------------- the layouts, one function each


def live_arm(profile: Profile = REAL_ARM, name: str = "Live arm") -> Layout:
    """The running robot: every joint in degrees, the camera, the event log and event markers."""
    config: dict[str, Any] = {"Plot!joints": plot("Joints measured (deg)", _joint_series(profile, "measured_deg", "deg")),
                              "StateTransitions!events": event_markers(f"Events ({profile.events_topic})", profile.events_topic),
                              "Log!events": log(f"Event log ({profile.log_topic})", profile.log_topic)}
    right = ["Log!events"]
    if profile.image_topic:
        config["Image!camera"] = image(f"Camera ({profile.image_topic})", profile.image_topic)
        right.insert(0, "Image!camera")
    if profile.audio_topic:  # under the picture: what the camera sees and what its microphone hears, one cursor
        config["Audio!microphone"] = audio(f"Microphone ({profile.audio_topic})", profile.audio_topic)
        right.insert(len(right) - 1, "Audio!microphone")
    for topic in profile.extra_topics:
        panel_id = f"RawMessages!{topic.strip('/').replace('/', '-')}"
        config[panel_id] = raw(topic, topic)
        right.append(panel_id)
    left_panels, left_weights = ["Plot!joints", "StateTransitions!events"], [3.0, 1.0]
    if profile.sound_level_topic:
        config["Plot!sound"] = sound_level(profile)
        left_panels.insert(1, "Plot!sound")
        left_weights.insert(1, 1.0)
    left = split("column", left_panels, left_weights)
    tree = split("row", [left, split("column", right)], [3, 2])
    return Layout(name, _document(config, tree, _user_nodes(profile)), profile.name)


def fault_review(profile: Profile = REAL_ARM, name: str = "Fault review") -> Layout:
    """Around a fault: event markers on top, joints (measured, and tracking error), the camera, the log."""
    config: dict[str, Any] = {
        "StateTransitions!events": event_markers(f"Events ({profile.events_topic})", profile.events_topic),
        "Plot!joints": plot("Joints measured (deg)", _joint_series(profile, "measured_deg", "deg")),
        "Plot!error": plot("Tracking error, command - measured (deg)", _joint_series(profile, "error_deg", "error deg")),
        "Log!events": log(f"Event log ({profile.log_topic})", profile.log_topic),
        "RawMessages!events": raw(f"Event detail ({profile.events_topic})", profile.events_topic),
    }
    right = ["Log!events", "RawMessages!events"]
    if profile.image_topic:
        config["Image!camera"] = image(f"Camera ({profile.image_topic})", profile.image_topic)
        right.insert(0, "Image!camera")
    right_weights = [2.0, 1.0, 1.0][:len(right)]
    if profile.audio_topic:
        config["Audio!microphone"] = audio(f"Microphone ({profile.audio_topic})", profile.audio_topic)
        at = 1 if profile.image_topic else 0
        right.insert(at, "Audio!microphone")
        right_weights.insert(at, 1.0)
    left_panels, left_weights = ["StateTransitions!events", "Plot!joints", "Plot!error"], [1.0, 2.0, 2.0]
    if profile.sound_level_topic:
        config["Plot!sound"] = sound_level(profile)
        left_panels.append("Plot!sound")
        left_weights.append(1.0)
    left = split("column", left_panels, left_weights)
    tree = split("row", [left, split("column", right, right_weights)], [3, 2])
    return Layout(name, _document(config, tree, _user_nodes(profile)), profile.name)


def joint_tracking(profile: Profile = REAL_ARM, name: str = "Joint tracking") -> Layout:
    """Command vs measured, one plot per joint, in degrees, plus every joint's error in one plot."""
    config: dict[str, Any] = {}
    panel_ids = []
    for joint in profile.joints:
        panel_id = f"Plot!{joint}"
        config[panel_id] = plot(f"{joint} (deg)", [(f"{SCRIPT_TOPIC}.command_deg.{joint}", "command"),
                                                    (f"{SCRIPT_TOPIC}.measured_deg.{joint}", "measured")])
        panel_ids.append(panel_id)
    config["Plot!error"] = plot("Error, command - measured (deg)", _joint_series(profile, "error_deg", "error"))
    config["StateTransitions!events"] = event_markers(f"Events ({profile.events_topic})", profile.events_topic)
    half = (len(panel_ids) + 1) // 2
    grid = split("row", [split("column", panel_ids[:half]), split("column", panel_ids[half:])])
    tree = split("column", [grid, "Plot!error", "StateTransitions!events"], [5, 2, 1])
    return Layout(name, _document(config, tree, _user_nodes(profile)), profile.name)


def sim_device(profile: Profile = SIM_FIVEBAR, name: str = "Sim device") -> Layout:
    """A simulated robot as a device: the Live arm view over the sim's topics (no camera image: the sims log a look's
    result and a file path on /camera/look, not pictures)."""
    return live_arm(profile, name)


LAYOUTS = (live_arm, fault_review, joint_tracking, sim_device)


def all_layouts() -> list[Layout]:
    return [make() for make in LAYOUTS]


# ---------------------------------------------------------------- reading a layout back


def path_topic(message_path: str) -> str:
    """The topic of a Foxglove message path: `/a/b.c[0]{x==1}` -> `/a/b`."""
    match = re.match(r"(/[^.\[{\s]*)", message_path.strip())
    return match.group(1) if match else ""


def script_inputs(data: Mapping[str, Any]) -> set[str]:
    found: set[str] = set()
    for node in (data.get("userNodes") or {}).values():
        match = re.search(r"export const inputs\s*=\s*\[([^\]]*)\]", node.get("sourceCode", ""))
        if match:
            found |= set(re.findall(r"\"([^\"]+)\"", match.group(1)))
    return found


def script_output(data: Mapping[str, Any]) -> str:
    for node in (data.get("userNodes") or {}).values():
        match = re.search(r"export const output\s*=\s*\"([^\"]+)\"", node.get("sourceCode", ""))
        if match:
            return match.group(1)
    return ""


def panel_topics(data: Mapping[str, Any]) -> frozenset[str]:
    """Every topic a panel config names (plot and state paths, image, log, raw), plus the user scripts' inputs."""
    topics: set[str] = set()
    for config in data.get("configById", {}).values():
        for path in config.get("paths", []):
            topics.add(path_topic(path["value"]))
        for key in ("topicToRender", "topicPath", "topic"):  # Log, RawMessages, Audio
            if config.get(key):
                topics.add(path_topic(config[key]))
        if (config.get("imageMode") or {}).get("imageTopic"):
            topics.add(config["imageMode"]["imageTopic"])
    return frozenset((topics | script_inputs(data)) - {""})


def mosaic_leaves(tree: Any) -> list[str]:
    if isinstance(tree, str):
        return [tree]
    return mosaic_leaves(tree["first"]) + mosaic_leaves(tree["second"])


def problems(layout: Layout) -> list[str]:
    """What is wrong with a layout document, by Foxglove's layout format (empty = fine)."""
    data, found = layout.data, []
    expected = {"configById", "globalVariables", "userNodes", "playbackConfig", "layout"}
    if set(data) != expected:
        found.append(f"top-level keys {sorted(data)} != {sorted(expected)}")
    leaves = mosaic_leaves(data["layout"])
    if sorted(leaves) != sorted(data["configById"]):
        found.append(f"mosaic leaves {sorted(leaves)} != configured panels {sorted(data['configById'])}")
    for panel_id in data["configById"]:
        kind = panel_id.split("!", 1)[0]
        if "!" not in panel_id or kind not in PANEL_TYPES:
            found.append(f"panel id {panel_id!r} is not <PanelType>!<id> of a known Foxglove panel")

    def walk(tree: Any) -> None:
        if isinstance(tree, str):
            return
        if tree.get("direction") not in ("row", "column") or not 0 < tree.get("splitPercentage", 50) < 100:
            found.append(f"bad split {({k: v for k, v in tree.items() if k in ('direction', 'splitPercentage')})}")
        walk(tree["first"])
        walk(tree["second"])

    walk(data["layout"])
    return found


# ---------------------------------------------------------------- verbs: write, check, push


def render(layout: Layout) -> str:
    """The layout file's exact text. WHY fixed formatting: `check` compares bytes, so a stale file is caught."""
    return json.dumps(layout.data, indent=2, ensure_ascii=False) + "\n"


def write(layouts: Iterable[Layout] | None = None, directory: Path = OUTPUT_DIR) -> list[Path]:
    directory.mkdir(parents=True, exist_ok=True)
    written = []
    for layout in layouts if layouts is not None else all_layouts():
        target = directory / f"{layout.slug}.json"
        target.write_text(render(layout))
        written.append(target)
    return written


def check(directory: Path = OUTPUT_DIR) -> list[str]:
    """Files in `directory` that differ from a fresh generation (missing, stale or extra)."""
    fresh = {f"{layout.slug}.json": render(layout) for layout in all_layouts()}
    on_disk = {path.name: path.read_text() for path in directory.glob("*.json")} if directory.exists() else {}
    return sorted(name for name in fresh.keys() | on_disk.keys() if fresh.get(name) != on_disk.get(name))


@dataclasses.dataclass(frozen=True)
class Push:
    """One layout's fate on the hub: "create", "update" or "unchanged"; `id` once known."""

    name: str
    action: str
    id: str | None = None


def push(layouts: Iterable[Layout], hub: Any = None, *, dry_run: bool = False, folder: str = HUB_FOLDER) -> list[Push]:
    """Put the layouts in the org's shared layouts (Foxglove API: GET/POST /v1/layouts, PATCH /v1/layouts/{id}).

    One layout per name in `folder`: an existing one is updated in place (its id, and so every link to it, stays), a
    new one is created. `dry_run` reads (if a key exists) and plans, writes nothing; with no key at all it plans every
    layout as "create" so the command still says what it would do. The key comes from hub.api_key() and is never shown.
    """
    from data_recorder import hub as hub_api  # the one place the key is read and the API is called (hub.py)

    layouts = list(layouts)
    if hub is None:
        key = hub_api.api_key()
        if not key:
            if dry_run:
                return [Push(layout.name, "create") for layout in layouts]
            raise hub_api.MissingKey()
        hub = hub_api.connect(key=key)
    existing = {(row.get("folderName") or "", row["name"]): row
                for row in hub_api.request(hub, "GET", "/v1/layouts", params={"includeData": "true"}) or []}
    results = []
    for layout in layouts:
        data = json.loads(render(layout))
        row = existing.get((folder, layout.name))
        if row is None:
            if dry_run:
                results.append(Push(layout.name, "create"))
                continue
            created = hub_api.request(hub, "POST", "/v1/layouts",
                                      {"name": layout.name, "folderName": folder, "permission": HUB_PERMISSION, "data": data})
            results.append(Push(layout.name, "create", created.get("id")))
        elif row.get("data") == data and row.get("permission") == HUB_PERMISSION:
            results.append(Push(layout.name, "unchanged", row["id"]))
        elif dry_run:
            results.append(Push(layout.name, "update", row["id"]))
        else:
            hub_api.request(hub, "PATCH", f"/v1/layouts/{row['id']}", {"permission": HUB_PERMISSION, "data": data})
            results.append(Push(layout.name, "update", row["id"]))
    return results


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m data_recorder.layouts", description=__doc__.split("\n\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("write", help=f"regenerate {OUTPUT_DIR}")
    commands.add_parser("check", help="exit 1 if the committed JSON differs from a fresh generation")
    push_parser = commands.add_parser("push", help="create/update the layouts in the Foxglove org")
    push_parser.add_argument("--dry-run", action="store_true", help="plan only; works without a key")
    args = parser.parse_args(argv)
    if args.command == "write":
        for path in write():
            print(path)
        return 0
    if args.command == "check":
        stale = check()
        for name in stale:
            print(f"stale: {OUTPUT_DIR / name}  (python -m data_recorder.layouts write)")
        return 1 if stale else 0
    from data_recorder import hub as hub_api

    try:
        results = push(all_layouts(), dry_run=args.dry_run)
    except hub_api.HubError as error:
        print(error, file=sys.stderr)
        return 2
    for result in results:
        print(f"{'would ' if args.dry_run else ''}{result.action}: {HUB_FOLDER}/{result.name}"
              + (f"  (id {result.id})" if result.id else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
