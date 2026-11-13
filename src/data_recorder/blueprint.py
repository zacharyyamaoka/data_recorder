"""The default cell blueprint: what the Rerun viewer shows for a data-recorder/1 recording.

    left   tabs: `joints` (one plot per joint, every series overlaid) | `devices` (one plot per field, every device overlaid)
    right  one 2D view per camera
    bottom stage + flags as state lanes, and the event log

WHY one plot per joint overlaying every series (measured, command, target, any domain): that is how a real run, its
commands and a MuJoCo replay of the same joint compare by eye. Same rule as robot_msgs.viz.rerun's `_blueprint`.
"""

from __future__ import annotations

from collections.abc import Collection, Mapping
from typing import Any

import rerun.blueprint as rrb

from data_recorder.schema import JOINT_FIELDS, device_root, path_part


def camera_views(cameras: Collection[str] = (), videos: Collection[str] = ()) -> list[Any]:
    """One 2D view per camera that logs images (`/devices/<camera>/image`) and per camera that logs a video."""
    return ([rrb.Spatial2DView(origin=f"{device_root(camera)}/image", name=camera) for camera in sorted(cameras)]
            + [rrb.Spatial2DView(origin=f"{device_root(camera)}/video", name=f"{camera} (video)" if camera in cameras else camera)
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
