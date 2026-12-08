"""The live arm view as ONE blueprint with four top-level tabs: Body · Mind · Hardware · System. Pure functions only.

    blueprint = live_tabs(joints, devices, cameras, videos, names=names, body=body_parts(urdf_path), bt_tree=tree)

WHY one blueprint with tabs (not a layout drop-down): Rerun 0.40 keeps one active blueprint per application id, and a live
recording has no layout switcher, so "switchable layouts" are tabs of one blueprint (`rrb.Tabs`).

- **Body**: robot_dashboards' composed robot layout (robot_viewer.layout.compose: one tab per part of the description tree,
  each servo's position and velocity in degrees) beside the 3D arm, on live data at the paths compose expects:
  `/robot/<part path>/<signal>/real` and `/world/real/robot` (mind_feed.py logs them from the live joints). robot_dashboards
  depends on data_recorder, so it is imported lazily and only if importable; without it Body falls back to data_recorder's
  own joint plots (`/positions_deg/<joint>`), and says so in the tab's name.
- **Mind**: the running-now card (`/notes/bt.now/real`), the program's tree as a graph coloured by node status
  (`/mind/tree`), one status lane per reporting node (`/lanes/bt.<program>.<NN_name>/real`) with the arm phase and box link
  lanes, the event log (`/events`), and the tracking error per move (`/tracking_errors/<quantity>/<move>/real`: how far the
  arm was from where it was told to be on each move of a finished cycle, in mm and degrees).
- **Hardware**: one lane per device (`/lanes/hw.<device>/real`: live / stale / no data / down), the table with each one's
  age (`/notes/hw.table/real`), and the boards' temperature and voltage.
- **System**: the components and who talks to whom (`/system/graph`), each box service's lane (`/lanes/system.<service>/real`)
  and the generated "what is launched" (`/notes/system.launched/real`).

Every path a view names is in `view_entities(...)`, and the tests hold that to what mind_feed.py logs (zero dead views).
"""

from __future__ import annotations

import dataclasses
import os
import sys
from collections.abc import Collection, Iterator, Mapping, Sequence
from pathlib import Path
from typing import Any

import rerun.blueprint as rrb

from data_recorder.blueprint import camera_views
from data_recorder.mind_state import TRACKING_QUANTITIES, V1_TREE, TreeNode, lane_nodes
from data_recorder.robots import JOINT_LABELS
from data_recorder.schema import JOINT_FIELDS, device_root, lane_path, note_path, path_part

DOMAIN = "real"
TIMELINE = "wall"
TAB_NAMES = ("Body", "Mind", "Hardware", "System")
NOW_NOTE, HARDWARE_NOTE, LAUNCHED_NOTE = "bt.now", "hw.table", "system.launched"
TREE_ENTITY, SYSTEM_ENTITY, MIND_LOG = "/mind/tree", "/system/graph", "/mind/log"
TRACKING_ROOT = "/tracking_errors"  # per move, from the finished cycle's record (NOT /tracking_errors_deg: per tick, per joint)
LOOK_CAMERA = "overhead_d435"  # the camera whose look frame each grasp is ranked on
WORLD_ROOT = "/world/real"  # the 3D arm: /world/real/robot (robot_viewer's /world/<source>/robot)
PROGRAM_LANE, NOW_LANE = "bt.program", "bt.now"
TAP_LANES = ("arm_phase", "box_link")  # box_tap.py's own lanes, invisible in the recorder's default layout
DEVICE_FIELDS_SHOWN = ("temp_c", "voltage")
# WHY windows that move with the cursor: the live recording spans hours; a lane or plot of all of it is a sliver (robot_view's
# oscilloscope window, Monitor proposal p3). Ten minutes of lanes holds ~4 v1 sessions; two of joints shows a pick.
LANE_WINDOW_S, PLOT_WINDOW_S = 600.0, 120.0
STILL_GRAPH = dict(force_link=rrb.archetypes.ForceLink(enabled=False), force_many_body=rrb.archetypes.ForceManyBody(enabled=False),
                   force_position=rrb.archetypes.ForcePosition(enabled=False), force_center=rrb.archetypes.ForceCenter(enabled=False),
                   force_collision_radius=rrb.archetypes.ForceCollisionRadius(enabled=False))  # robot_bt's WHY: a computed layout


def _window(seconds: float) -> list[Any]:
    return [rrb.VisibleTimeRange(TIMELINE, start=rrb.TimeRangeBoundary.cursor_relative(seconds=-seconds),
                                 end=rrb.TimeRangeBoundary.cursor_relative(seconds=5.0))]


def program_lane(program: str, lane: str) -> str:
    """A tree node's lane component: `bt.v1.03_look`, `bt.bt.04_ChooseGrasp` (program first: both trees can share a recording)."""
    return f"bt.{program}.{lane}"


def hardware_lane(name: str) -> str:
    return f"hw.{name}"


def system_lane(service: str) -> str:
    return f"system.{service}"


def tracking_path(quantity: str, move: str) -> str:
    """One move's series: `/tracking_errors/max_mm/park-_hover/real` (the move's name as the box wrote it, made path-safe)."""
    return f"{TRACKING_ROOT}/{path_part(quantity)}/{path_part(move)}/{DOMAIN}"


def lane_entity(component: str) -> str:
    return lane_path(component, DOMAIN)


def note_entity(name: str) -> str:
    return note_path(name, DOMAIN)


# ── Body ─────────────────────────────────────────────────────────────────────────────────────────────────────────────────


@dataclasses.dataclass(frozen=True)
class BodyParts:
    """The composed layout's inputs: robot_viewer's Part tree (driven joints only, named as Zach names them) and where each
    joint's samples go. `tree` is None when robot_dashboards is not importable (the fallback layout is used)."""

    tree: Any = None  # robot_dashboards.robot_viewer.tree.Part
    joint_paths: Mapping[str, str] = dataclasses.field(default_factory=dict)  # URDF joint -> its part path ("l1/J2")
    has_velocity: bool = True
    reason: str = ""  # why the composed layout is unavailable
    eye: Any = None  # rrb.EyeControls3D framing the whole arm (robot_dashboards' eye helper), else Rerun's own


ROBOT_DASHBOARDS_SRC = Path(os.environ.get("ROBOT_DASHBOARDS_SRC", "/home/bam/bam_ws/src/core/robot_dashboards/src"))
ROBOT_MSG_VIZ_SRC = Path(os.environ.get("ROBOT_MSG_VIZ_SRC", "/home/bam/robot_msg_viz/src"))


def robot_viewer() -> tuple[Any, Any]:
    """robot_dashboards' (layout, tree) modules. WHY the source fallback: robot_dashboards depends on data_recorder, so it can
    never be data_recorder's dependency, yet the recorder's own venv must compose the same Body tab; robot_viewer.layout and
    .tree need only rerun and robot_msg_viz's path helper, so they import from their checkouts (env-overridable)."""
    try:
        from robot_dashboards.robot_viewer import layout, tree
    except ImportError:
        for source in (ROBOT_DASHBOARDS_SRC, ROBOT_MSG_VIZ_SRC):
            if source.is_dir() and str(source) not in sys.path:
                sys.path.append(str(source))
        from robot_dashboards.robot_viewer import layout, tree
    return layout, tree


# The description's groups in plain words with their code id (Zach: plain words, the code id in brackets). bam_fb_v2's URDF
# branches at the five-bar: J1 pans the whole arm; `l1` is the link J2 drives (upper arm, then wrist and claw); `c1` the crank
# C1 drives, the five-bar's other input.
GROUP_WORDS = {"bam_fb_v2": "pan joint J1 [bam_fb_v2]", "l1": "upper arm J2 + wrist W1-W3 + claw [l1]",
               "c1": "five-bar crank C1 [c1]"}


def body_parts(urdf: str | Path | None, driven: Collection[str] = tuple(JOINT_LABELS)) -> BodyParts:
    """robot_viewer's Part tree for this URDF, cut to the `driven` joints (a five-bar's passive hinges have no reading, so a
    view for them would be dead) and each servo renamed to its joint label (J1, J2, C1, W1-W3, claw: Zach's names)."""
    try:
        _, tree_module = robot_viewer()
        Part, parts_of = tree_module.Part, tree_module.parts_of
    except ImportError as error:
        return BodyParts(reason=f"robot_dashboards not importable here ({error.name}): data_recorder's own joint plots")
    if urdf is None or not Path(urdf).exists():
        return BodyParts(reason=f"no URDF at {urdf}: data_recorder's own joint plots")
    driven = set(driven)

    def prune(part: Any) -> Any | None:
        if part.kind == "servo":
            if not set(part.joints) & driven:
                return None
            joint = part.joints[0]
            return dataclasses.replace(part, name=JOINT_LABELS.get(joint, joint))
        children = tuple(child for child in (prune(c) for c in part.children) if child is not None)
        if part.kind == "group" and not children:
            return None
        return dataclasses.replace(part, children=children)

    tree = prune(parts_of(str(urdf)))
    if not isinstance(tree, Part):
        return BodyParts(reason="the URDF has none of the driven joints")
    return BodyParts(tree=tree, joint_paths={joint: path for joint, (path, _) in tree.joint_parts().items()}, eye=_arm_eye(urdf))


def _arm_eye(urdf: str | Path) -> Any:
    """A camera on every link origin at the zero pose, robot_dashboards' `eye` rule (front-right, ~29 deg above, 3 radii out).
    WHY its own few lines: that helper's package imports every dashboard (traj_compare, ...), which the recorder's venv lacks."""
    try:
        import xml.etree.ElementTree as ElementTree

        import numpy as np

        def transform(origin: Any) -> Any:
            xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
            r, p, y = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
            rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
            ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
            rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
            out = np.eye(4)
            out[:3, :3], out[:3, 3] = rz @ ry @ rx, xyz
            return out

        joints = list(ElementTree.parse(str(urdf)).getroot().iter("joint"))
        children = {j.find("child").get("link") for j in joints}
        poses = {j.find("parent").get("link"): np.eye(4) for j in joints if j.find("parent").get("link") not in children}
        pending = joints
        while pending:
            ready = [j for j in pending if j.find("parent").get("link") in poses]
            if not ready:
                break
            for joint in ready:
                poses[joint.find("child").get("link")] = poses[joint.find("parent").get("link")] @ transform(joint.find("origin"))
            pending = [j for j in pending if j not in ready]
        points = np.array([pose[:3, 3] for pose in poses.values()] + [[0.0, 0.0, 0.0]])
        low, high = points.min(axis=0), points.max(axis=0)
        look = 0.5 * (low + high)
        radius = max(0.5 * float(np.linalg.norm(high - low)), 0.1)
        direction = np.array([1.5, -1.9, 0.0]) / np.linalg.norm([1.5, -1.9])
        direction[2] = 0.55
        direction /= np.linalg.norm(direction)
        return rrb.EyeControls3D(kind="Orbital", look_target=look.tolist(), eye_up=[0.0, 0.0, 1.0],
                                 position=(look + 3.0 * radius * direction).tolist())
    except Exception:  # noqa: BLE001 - Rerun frames the scene itself
        return None


def robot_signal_path(part_path: str, signal: str) -> str:
    """Where compose's servo views look: `/robot/<part path>/<signal>/real` (robot_viewer's entity layout)."""
    return f"/robot/{part_path}/{signal}/{DOMAIN}"


class _LiveData:
    """robot_viewer.layout._Ctx's `data`: one source (real), no reference, velocity measured, no effort."""

    def __init__(self, joints: Collection[str], velocity: bool) -> None:
        sample = type("Sample", (), {"velocity": 0.0 if velocity else None, "effort": None, "max_effort": None})()
        self.order = (DOMAIN,)
        self.reference = None
        self.measured = {DOMAIN: {joint: sample for joint in joints}}
        self.commanded = {DOMAIN: {}}
        self.images = {DOMAIN: {}}


def body_tab(body: BodyParts, *, cameras: Collection[str] = (), joints: Collection[str] = (),
             names: Mapping[str, str] | None = None) -> rrb.Container:
    """3D arm | the composed part tabs (+ a Cameras tab for cameras that log images)."""
    three_d = rrb.Spatial3DView(origin=WORLD_ROOT, name="3D · bam_fb_v2 · live joints",
                                **({"eye_controls": body.eye} if body.eye is not None else {}))
    if body.tree is not None:
        robot_layout, _ = robot_viewer()
        context = robot_layout._Ctx(_LiveData(body.joint_paths, body.has_velocity))
        parts = list(robot_layout.compose(body.tree, context))
        for container in _containers(parts):
            container.name = GROUP_WORDS.get(str(container.name), container.name)
        # WHY an overview first: the description nests the joints by branch, so 6 of the 7 sat one click away behind l1 / c1
        overview = rrb.Grid(*(rrb.TimeSeriesView(origin=robot_signal_path(path, "position").rsplit("/", 1)[0],
                                                 name=f"{JOINT_LABELS.get(joint, joint)} · position ° [{joint}]",
                                                 time_ranges=_window(PLOT_WINDOW_S))
                              for joint, path in body.joint_paths.items()), name="all 7 joints · position °")
        tabs = [overview, *parts]
        title = "Body"
    else:
        tabs = [rrb.Grid(*(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['positions']}/{path_part(joint)}",
                                              name=f"{JOINT_LABELS.get(joint, joint)} · {joint} [deg]", time_ranges=_window(PLOT_WINDOW_S))
                           for joint in (joints or JOINT_LABELS)), name="joints [deg]")]
        title = "Body"
    views = camera_views(cameras)
    if views:
        tabs.append(rrb.Grid(*views, name="cameras"))
    right = tabs[0] if len(tabs) == 1 else rrb.Tabs(*tabs)
    return rrb.Horizontal(three_d, right, column_shares=[1, 2], name=title)


def _containers(items: Sequence[Any]) -> Iterator[Any]:
    for item in items:
        if not isinstance(item, rrb.View):
            yield item
            yield from _containers(_children(item))


# ── Mind ─────────────────────────────────────────────────────────────────────────────────────────────────────────────────


def mind_lanes(trees: Mapping[str, TreeNode]) -> list[str]:
    """Every lane component the Mind tab shows, in order: program, now, then each tree's node lanes."""
    out = [PROGRAM_LANE, NOW_LANE]
    for program, tree in trees.items():
        out += [program_lane(program, lane) for lane, _ in lane_nodes(tree)]
    return out


TRACKING_TITLES = {"max_mm": "largest during the move", "end_mm": "when the move ended", "j1_deg": "pan joint J1"}


def tracking_views() -> rrb.Container:
    """Intent vs actual, move by move: one plot per quantity the box reports, one series per move (its own name in the legend).
    WHY three plots, not one: mm and degrees share no axis, and the largest error (~10 mm mid-move) would flatten the end error
    (~0.3 mm) it is plotted with. WHY the lane window: a point arrives per move of a finished cycle (~10 s apart)."""
    return rrb.Tabs(*(rrb.TimeSeriesView(origin=f"{TRACKING_ROOT}/{quantity}",
                                         name=f"tracking error per move · {TRACKING_TITLES[quantity]} [{unit}] [{quantity}]",
                                         time_ranges=_window(LANE_WINDOW_S))
                      for quantity, unit in TRACKING_QUANTITIES.items()), name="tracking error per move")


def mind_tab(trees: Mapping[str, TreeNode]) -> rrb.Container:
    title = " | ".join({"v1": "v1 cycle", "bt": "PickLoopSequential"}.get(p, p) for p in trees)
    lanes = [lane_entity(component) for component in mind_lanes(trees)] + [lane_entity(lane) for lane in TAP_LANES]
    return rrb.Vertical(
        rrb.Horizontal(
            rrb.TextDocumentView(origin=note_entity(NOW_NOTE), name="running now"),
            rrb.GraphView(origin=TREE_ENTITY, name=f"behaviour tree · {title} (grey idle · blue running · green done · red failed)",
                          **STILL_GRAPH),
            column_shares=[2, 3]),
        rrb.Horizontal(
            rrb.StateTimelineView(origin="/lanes", contents=[f"+ {entity}" for entity in lanes], name="node status over time",
                                  time_ranges=_window(LANE_WINDOW_S)),
            rrb.Tabs(rrb.TextLogView(origin=MIND_LOG, name="program steps (mind log)"),
                     rrb.TextLogView(origin="/events", name="every recorder event")),
            tracking_views(),
            column_shares=[3, 2, 2]),
        row_shares=[3, 2], name="Mind")


# ── Hardware ─────────────────────────────────────────────────────────────────────────────────────────────────────────────


def hardware_tab(device_names: Sequence[str], boards: Sequence[str]) -> rrb.Container:
    """`device_names`: every hardware row (hw.<name> lanes); `boards`: the CAN devices whose temperature/voltage are plotted."""
    lanes = [lane_entity(hardware_lane(name)) for name in device_names]
    plots = [rrb.TimeSeriesView(origin="/devices", contents=[f"+ {device_root(board)}/{field}/**" for board in boards],
                                name={"temp_c": "board temperature [°C]", "voltage": "bus voltage [V]"}[field],
                                time_ranges=_window(LANE_WINDOW_S))
             for field in DEVICE_FIELDS_SHOWN] if boards else []
    right = [rrb.TextDocumentView(origin=note_entity(HARDWARE_NOTE), name="every device: state, newest sample, source")]
    if plots:
        right.append(rrb.Tabs(*plots))
    # WHY lanes in a column of their own: ~16 devices need the full height to read without scrolling
    return rrb.Horizontal(
        rrb.StateTimelineView(origin="/lanes", contents=[f"+ {entity}" for entity in lanes], name="streaming? one lane per device",
                              time_ranges=_window(LANE_WINDOW_S)),
        rrb.Vertical(*right, row_shares=[3, 2][:len(right)]),
        column_shares=[2, 3], name="Hardware")


# ── System ───────────────────────────────────────────────────────────────────────────────────────────────────────────────


def system_tab(services: Sequence[str]) -> rrb.Container:
    left = [rrb.GraphView(origin=SYSTEM_ENTITY, name="components · who talks to whom (green live · amber stale · grey idle/no data · red down)",
                          **STILL_GRAPH)]
    if services:
        left.append(rrb.StateTimelineView(origin="/lanes", contents=[f"+ {lane_entity(system_lane(s))}" for s in services],
                                          name="box services", time_ranges=_window(LANE_WINDOW_S)))
    return rrb.Horizontal(
        rrb.Vertical(*left, row_shares=[3, 1][:len(left)]),
        rrb.TextDocumentView(origin=note_entity(LAUNCHED_NOTE), name="what is launched (generated)"),
        column_shares=[3, 2], name="System")


# ── the four tabs ────────────────────────────────────────────────────────────────────────────────────────────────────────


def live_tabs(joints: Collection[str] = (), devices: Mapping[str, Collection[str]] | None = None, cameras: Collection[str] = (),
              videos: Collection[str] = (), names: Mapping[str, str] | None = None, *, body: BodyParts | None = None,
              trees: Mapping[str, TreeNode] | None = None, hardware: Sequence[str] = (), services: Sequence[str] = (),
              active_tab: int = 0) -> rrb.Blueprint:
    """The live view. The first five arguments are `Recorder(blueprint=...)`'s (so the recorder can send this itself:
    docs/patches/service-live-tabs.patch); the rest say what the feed has: the body parts, the program trees, the hardware rows
    and the box services. Defaults draw the v1 tree and every rig device."""
    trees = trees or {"v1": V1_TREE}
    devices = devices or {}
    boards = sorted(name for name in devices if name.startswith("can_"))
    hardware = list(hardware) or ["recorder", *sorted(devices), "box_link", "control_loop", "mind_feed"]
    tabs = rrb.Tabs(body_tab(body or BodyParts(reason="no body parts given"), cameras=cameras, joints=joints, names=names),
                    mind_tab(trees), hardware_tab(hardware, boards), system_tab(services), active_tab=active_tab)
    return rrb.Blueprint(tabs, rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed"),
                         rrb.TimePanel(timeline=TIMELINE, play_state="following", state="collapsed"), collapse_panels=False)


def live_tabs_layout(config: Any, urdf: str | Path | None = None) -> Any:
    """`Recorder(blueprint=...)` for data-recorder.service itself (docs/patches/service-live-tabs.patch): the four tabs with
    the rig's devices as Hardware rows, the composed Body when robot_dashboards imports, and the v1 + bt trees (the bt tree
    is described once, from the pinned tree stack, in a child process: mind_feed.load_trees)."""
    from data_recorder import mind_feed  # WHY here: mind_feed imports this module

    body = body_parts(urdf or mind_feed.LIGHT_URDF)
    trees, _ = mind_feed.load_trees(mind_feed.newest_tree_stack())
    hardware = ["recorder", *[device.name for device in config.devices], "box_link", "control_loop", "mind_feed"]
    from data_recorder.cell_state import compose_services

    services = [service.name for service in compose_services(mind_feed.compose_file()[0])]  # the release's own list

    def layout(joints: Collection[str], devices: Mapping[str, Collection[str]], cameras: Collection[str], videos: Collection[str],
               names: Mapping[str, str] | None = None) -> rrb.Blueprint:
        return live_tabs(joints, devices, cameras, videos, names, body=body, trees=trees, hardware=hardware, services=services)

    return layout


# ── inspection (tests, the report) ───────────────────────────────────────────────────────────────────────────────────────


def _children(container: Any) -> list[Any]:
    return list(getattr(container, "contents", None) or [])


def walk_views(item: Any) -> Iterator[Any]:
    """Every view below a blueprint or container."""
    if isinstance(item, rrb.Blueprint):
        yield from walk_views(item.root_container)
        return
    if isinstance(item, rrb.View):
        yield item
        return
    for child in _children(item):
        yield from walk_views(child)


def tab_names(blueprint: rrb.Blueprint) -> list[str]:
    return [str(getattr(tab, "name", "")) for tab in _children(blueprint.root_container)]


def view_entities(view: Any) -> list[str]:
    """The entity paths a view shows: its origin, or the paths its `+` content lines name (without a trailing /**)."""
    contents = [str(c) for c in (view.contents if isinstance(view.contents, (list, tuple)) else [view.contents] if view.contents else [])]
    included = [c[2:].strip() for c in contents if c.startswith("+ ")]
    if included:
        return [c.removesuffix("/**") for c in included]
    return [str(view.origin)]


__all__ = ["BodyParts", "TAB_NAMES", "body_parts", "body_tab", "hardware_tab", "live_tabs", "live_tabs_layout", "mind_lanes", "mind_tab",
           "robot_signal_path", "system_tab", "tab_names", "tracking_path", "tracking_views", "view_entities", "walk_views"]
