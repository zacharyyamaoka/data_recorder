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

from data_recorder.schema import JOINT_FIELDS, device_root, path_part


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
                      cameras: Collection[str] = (), videos: Collection[str] = ()) -> Any:
    """`devices` maps a device name to the scalar fields it logs; `cameras` are the names that log images and `videos`
    the names that log an MP4 (`Recorder.video`)."""
    devices = devices or {}
    tabs: list[Any] = []
    if joints:
        tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['positions']}/{path_part(joint)}", name=joint)
                               for joint in sorted(joints)), name="joints"))
    by_field: dict[str, list[str]] = {}
    for device, fields in sorted(devices.items()):
        for field in sorted(fields):
            by_field.setdefault(field, []).append(device)
    if by_field:
        tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin="/devices",
                                                  contents=[f"+ {device_root(device)}/{path_part(field)}/**" for device in names],
                                                  name=field)
                               for field, names in sorted(by_field.items())), name="devices"))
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


def review_blueprint(urdf: bool = False, metrics: bool = False, hidden_cameras: Collection[str] = ()) -> Callable[..., Any]:
    """The "A->B review" layout as a `Recorder(blueprint=...)` callable: the recorder passes it (joints, devices, cameras, videos).

        top     one 2D view per video, and the arm's 3D view when a URDF was logged under `/robot`
        middle  tabs: per-joint q vs q_ref (everything under `/positions/<joint>`: real, real.target, real.command, sim),
                tracking error, i_q, temperature, and the move metrics when there are any
        bottom  stage lane + events

    WHY the per-joint plot is the whole `/positions/<joint>` origin: the reference, the reading and a sim of the same move
    share one plot, which is what an A->B comparison is looked at with."""

    def layout(joints: Collection[str], devices: Mapping[str, Collection[str]], cameras: Collection[str], videos: Collection[str]) -> Any:
        def by_field(field: str) -> list[str]:
            return [f"+ {device_root(device)}/{path_part(field)}/**" for device, fields in sorted(devices.items()) if field in fields]

        tabs: list[Any] = []
        if joints:
            tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['positions']}/{path_part(joint)}", name=joint)
                                   for joint in sorted(joints)), name="q vs q_ref"))
        else:
            tabs.append(rrb.Grid(*(rrb.TimeSeriesView(origin=f"{device_root(device)}/position", name=device)
                                   for device, fields in sorted(devices.items()) if "position" in fields), name="q vs q_ref"))
        if joints:
            tabs.append(rrb.TimeSeriesView(origin=f"/{JOINT_FIELDS['tracking_errors']}", name="tracking error"))
        for field, name in (("i_q", "i_q"), ("temp_c", "temperature")):
            if by_field(field):
                tabs.append(rrb.TimeSeriesView(origin="/devices", contents=by_field(field), name=name))
        if metrics:
            tabs.append(rrb.TimeSeriesView(origin="/metrics", name="metrics"))
        # WHY one row: stacked, three 16:9 cameras each got a sliver of the height (seen on wrist_ab_194839); side by side
        # each is readable, and the 3D arm sits in the same row so cameras, arm and plots all share one time cursor.
        # WHY hidden, not dropped: an uninformative stream for this run (the overhead D435 looks at the belt, never the wrist,
        # in wrist runs: Sim to Real Agent, 2026-11-13) stays in the file and one click away, but the row goes to the others.
        top: list[Any] = camera_views(cameras, videos, hidden=hidden_cameras)
        if urdf:
            top.append(rrb.Spatial3DView(origin="/robot", name="arm"))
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
