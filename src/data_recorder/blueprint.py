"""The default cell blueprint: what the Rerun viewer shows for a data-recorder/1 recording.

    left   tabs: `joints` (one plot per joint, every series overlaid) | `devices` (one plot per field, every device overlaid)
    right  one 2D view per camera
    bottom stage + flags as state lanes, and the event log

WHY one plot per joint overlaying every series (measured, command, target, any domain): that is how a real run, its
commands and a MuJoCo replay of the same joint compare by eye. Same rule as robot_msgs.viz.rerun's `_blueprint`.
"""

from __future__ import annotations

from collections.abc import Callable, Collection, Mapping
from typing import Any

import rerun.blueprint as rrb

from data_recorder.robots import joint_label
from data_recorder.schema import DEVICE_DISPLAY, JOINT_FIELDS, device_root, path_part

# path name -> display unit, for view titles (Rerun 0.40 has no axis labels: the unit goes in the title)
URDF_ROBOT = "bam_fb_v2"  # rerun.urdf logs under /robot/<robot name>
_UNIT_BY_PATH = {path_name: unit for path_name, _, unit in DEVICE_DISPLAY.values()}


def _joint_title(joint: str, unit: str = "deg") -> str:
    return f"{joint_label(joint)} · {joint} [{unit}]"


def _field_title(field: str) -> str:
    unit = _UNIT_BY_PATH.get(field, "")
    base = field.removesuffix("_deg_s").removesuffix("_deg")
    return f"{base} [{unit}]" if unit else field


def _legend(names: Mapping[str, str] | None, *prefixes: str) -> dict[str, Any]:
    """Per-series legend overrides for a view: every named entity under one of `prefixes` gets its name (with its unit)."""
    if not names:
        return {}
    import rerun as rr

    return {entity: rr.SeriesLines(names=[name]) for entity, name in names.items()
            if any(entity == prefix or entity.startswith(prefix.rstrip("/") + "/") for prefix in prefixes)}


def camera_views(cameras: Collection[str] = (), videos: Collection[str] = (), hidden: Collection[str] = ()) -> list[Any]:
    """One 2D view per camera that logs images (`/devices/<camera>/image`) and per camera that logs a video. A `hidden` camera's
    view is in the layout but switched off (its eye icon in the blueprint panel brings it back), so it takes no space."""
    hidden = set(hidden)
    return ([rrb.Spatial2DView(origin=f"{device_root(camera)}/image", name=camera, visible=camera not in hidden)
             for camera in sorted(cameras)]
            + [rrb.Spatial2DView(origin=f"{device_root(camera)}/video", name=f"{camera} (video)" if camera in cameras else camera,
                                 visible=camera not in hidden)
               for camera in sorted(videos)])


def default_blueprint(joints: Collection[str] = (), devices: Mapping[str, Collection[str]] | None = None,
                      cameras: Collection[str] = (), videos: Collection[str] = (), names: Mapping[str, str] | None = None) -> Any:
    """`devices` maps a device name to the scalar fields it logs; `cameras` are the names that log images and `videos`
    the names that log an MP4 (`Recorder.video`)."""
    devices = devices or {}
    tabs: list[Any] = []
    if joints:
        tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['positions']}/{path_part(joint)}", name=_joint_title(joint),
                                                  overrides=_legend(names, f"/{JOINT_FIELDS['positions']}/{path_part(joint)}"))
                               for joint in sorted(joints)), name="joints [deg]"))
    by_field: dict[str, list[str]] = {}
    for device, fields in sorted(devices.items()):
        for field in sorted(fields):
            by_field.setdefault(field, []).append(device)
    if by_field:
        tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin="/devices",
                                                  contents=[f"+ {device_root(device)}/{path_part(field)}/**" for device in devices_with],
                                                  name=_field_title(field),
                                                  overrides=_legend(names, *(f"{device_root(device)}/{path_part(field)}" for device in devices_with)))
                               for field, devices_with in sorted(by_field.items())), name="devices"))
    top: list[Any] = []
    if tabs:
        top.append(tabs[0] if len(tabs) == 1 else rrb.Tabs(*tabs))
    if cameras or videos:
        views = camera_views(cameras, videos)
        top.append(views[0] if len(views) == 1 else rrb.Vertical(*views))
    lanes = rrb.Horizontal(
        rrb.StateTimelineView(origin="/", contents=["+ /stage/**", "+ /flags/**"], name="stage"),
        rrb.TextLogView(origin="/events", name="events"),
        column_shares=[3, 2],
    )
    if not top:
        return rrb.Blueprint(lanes, collapse_panels=False)
    upper = top[0] if len(top) == 1 else rrb.Horizontal(*top, column_shares=[3, 2])
    return rrb.Blueprint(rrb.Vertical(upper, lanes, row_shares=[5, 1]), collapse_panels=False)


# WHY these numbers: bam_live_viewer (Viser) ghosts a link whose pose rests on an unhomed joint in this cool tint at this opacity
# (bam_live_viewer/scene.py GHOST_RGB / GHOST_OPACITY); the replay uses the same so the two viewers agree.
GHOST_RGBA = (125, 140, 175, round(0.22 * 255))


def worlds_blueprint(label: str = "", streams: Collection[tuple[str, str]] = ()) -> Callable[..., Any]:
    """The pick-worlds layout (`adapters.pick_worlds`) as a `Recorder(blueprint=...)` callable: one recording, two worlds.

        top     `streams` ((camera, world) pairs): one 2D view per rendered stream, a row per camera, the worlds side by side
        middle  tabs: one plot per revolute joint (kin, mujoco, mujoco.target overlaid) [deg], one per prismatic joint [mm]
                (`/devices/<joint>/linear_position_mm`), and the tracking error
        bottom  stage + flags (`/flags/collision/<world>`) as state lanes, and the event log

    `label` goes in the joint tabs' names (a run that models the mirror-image arm says so on every plot tab)."""
    suffix = f" · {label}" if label else ""

    def layout(joints: Collection[str], devices: Mapping[str, Collection[str]], cameras: Collection[str], videos: Collection[str],
               names: Mapping[str, str] | None = None) -> Any:
        tabs: list[Any] = []
        if joints:
            tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['positions']}/{path_part(joint)}", name=_joint_title(joint),
                                                      overrides=_legend(names, f"/{JOINT_FIELDS['positions']}/{path_part(joint)}"))
                                   for joint in sorted(joints)), name=f"joints [deg]{suffix}"))
        linear = sorted(device for device, fields in devices.items() if "linear_position_mm" in fields)
        if linear:
            tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin=f"{device_root(joint)}/linear_position_mm", name=f"{joint} [mm]",
                                                      overrides=_legend(names, f"{device_root(joint)}/linear_position_mm"))
                                   for joint in linear), name=f"linear joints [mm]{suffix}"))
        if joints:
            tabs.append(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['tracking_errors']}", name="tracking error [deg]",
                                           overrides=_legend(names, f"/{JOINT_FIELDS['tracking_errors']}")))
        lanes = rrb.Horizontal(
            rrb.StateTimelineView(origin="/", contents=["+ /stage/**", "+ /flags/**"], name="stage + collision"),
            rrb.TextLogView(origin="/events", name="events"),
            column_shares=[3, 2],
        )
        # WHY the renders on top and visible by default (Zach, 2026-11-13: "I cannot see any video of what is going on"): the
        # picture of the pick is what the plots and lanes below are read against, on the same time cursor.
        rows = [rrb.Horizontal(*(rrb.Spatial2DView(origin=f"{device_root(camera)}/video/{path_part(world)}",
                                                   name=f"{camera.replace('_', ' ')} · {world}")
                                 for other, world in sorted(streams) if other == camera))
                for camera in sorted({camera for camera, _ in streams})]
        if not tabs and not rows:
            return rrb.Blueprint(lanes, collapse_panels=False)
        parts = ([rrb.Vertical(*rows)] if rows else []) + ([rrb.Tabs(*tabs)] if tabs else []) + [lanes]
        shares = ([5] if rows else []) + ([3] if tabs else []) + [2]
        return rrb.Blueprint(rrb.Vertical(*parts, row_shares=shares), collapse_panels=False)

    return layout


OVERLAY_TITLE = "{camera} · twin overlay (anchored on L2 strip)"
OVERLAY_TITLE_LABELLED = "{camera} · twin overlay · {label}"  # below the trusted bar: the measured error, in the title


def review_blueprint(urdf: bool = False, metrics: bool = False, hidden_cameras: Collection[str] = (),
                     ghost_paths: Collection[str] = (), arm_name: str = "arm", overlays: Collection[str] = (),
                     overlay_labels: Mapping[str, str] | None = None) -> Callable[..., Any]:
    """The "A->B review" layout as a `Recorder(blueprint=...)` callable: the recorder passes it (joints, devices, cameras, videos).

        top     one 2D view per video (a camera in `overlays` gets its twin overlay view beside it), and the arm's 3D view
                when a URDF was logged under `/robot`
        middle  tabs: per-joint q vs q_ref (everything under `/positions/<joint>`: real, real.target, real.command, sim),
                tracking error, i_q, temperature, and the move metrics when there are any
        bottom  stage lane + events

    WHY the per-joint plot is the whole `/positions/<joint>` origin: the reference, the reading and a sim of the same move
    share one plot, which is what an A->B comparison is looked at with."""

    def layout(joints: Collection[str], devices: Mapping[str, Collection[str]], cameras: Collection[str], videos: Collection[str],
               names: Mapping[str, str] | None = None) -> Any:
        def by_field(field: str) -> list[str]:
            return [f"+ {device_root(device)}/{path_part(field)}/**" for device, fields in sorted(devices.items()) if field in fields]

        tabs: list[Any] = []
        if joints:
            tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['positions']}/{path_part(joint)}", name=_joint_title(joint),
                                                      overrides=_legend(names, f"/{JOINT_FIELDS['positions']}/{path_part(joint)}"))
                                   for joint in sorted(joints)), name="q vs q_ref [deg]"))
        else:
            tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin=f"{device_root(device)}/position_deg", name=f"{device} [deg]")
                                   for device, fields in sorted(devices.items()) if "position_deg" in fields), name="q vs q_ref [deg]"))
        if joints:
            tabs.append(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['tracking_errors']}", name="tracking error [deg]",
                                           overrides=_legend(names, f"/{JOINT_FIELDS['tracking_errors']}")))
        for field, name in (("i_q", "i_q [A]"), ("temp_c", "temperature [°C]")):
            if by_field(field):
                tabs.append(rrb.TimeSeriesView(origin="/devices", contents=by_field(field), name=name,
                                               overrides=_legend(names, *(f"{device_root(d)}/{field}" for d in devices))))
        if metrics:
            tabs.append(rrb.TimeSeriesView(origin="/metrics", name="J per move"))
        if overlays:
            fields = (("anchor_reproj_px", "oracle_reproj_px"), ("anchor_shift_mm",))
            tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin="/devices", name=name, contents=[
                f"+ {device_root(camera)}/{path_part(field)}/**" for camera in sorted(overlays) for field in group])
                for name, group in zip(("anchor fit and marker #20 check [px]", "anchor shift from its run estimate [mm]"), fields)),
                name="twin overlay"))
        # WHY one row: stacked, three 16:9 cameras each got a sliver of the height (seen on wrist_ab_194839); side by side
        # each is readable, and the 3D arm sits in the same row so cameras, arm and plots all share one time cursor.
        # WHY hidden, not dropped: an uninformative stream for this run (the overhead D435 looks at the belt, never the wrist,
        # in wrist runs: Sim to Real Agent, 2026-11-13) stays in the file and one click away, but the row goes to the others.
        top: list[Any] = []
        for view in camera_views(cameras, videos, hidden=hidden_cameras):
            top.append(view)
            camera = next((c for c in overlays if str(view.origin) == f"{device_root(c)}/video"), None)
            if camera is not None:
                # WHY beside its camera: the raw frame and the twin over it share one row and one time cursor, so the eye goes
                # straight from "what the camera saw" to "where the twin disagrees".
                label = (overlay_labels or {}).get(camera)
                title = OVERLAY_TITLE_LABELLED.format(camera=camera, label=label) if label else OVERLAY_TITLE.format(camera=camera)
                top.append(rrb.Spatial2DView(origin=f"{device_root(camera)}/overlay", name=title))
        if urdf:
            # WHY hidden, not excluded (Zach via W1, 2026-11-13): the collision boxes outline every link and bury the visual
            # meshes; they stay in the view's tree one eye-click away.
            import rerun as rr

            overrides: dict[str, Any] = {f"/robot/{URDF_ROBOT}/collision_geometries": rrb.EntityBehavior(visible=False)}
            for path in ghost_paths:
                overrides["/" + path.lstrip("/")] = [rr.Asset3D.from_fields(albedo_factor=GHOST_RGBA),
                                                     rr.Mesh3D.from_fields(albedo_factor=GHOST_RGBA)]
            top.append(rrb.Spatial3DView(origin="/robot", name=arm_name, overrides=overrides))
        lanes = rrb.Horizontal(
            rrb.StateTimelineView(origin="/", contents=["+ /stage/**", "+ /flags/**"], name="stage"),
            rrb.TextLogView(origin="/events", name="events"),
            column_shares=[3, 2],
        )
        middle = rrb.Tabs(*tabs)
        if not top:
            return rrb.Blueprint(rrb.Vertical(middle, lanes, row_shares=[5, 1]), collapse_panels=False)
        upper = top[0] if len(top) == 1 else rrb.Horizontal(*top)
        return rrb.Blueprint(rrb.Vertical(upper, middle, lanes, row_shares=[3, 4, 1]), collapse_panels=False)

    return layout
