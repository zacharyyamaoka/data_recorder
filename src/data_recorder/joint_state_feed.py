"""A live `/servo/state` stream (any robot's Foxglove server, via data_recorder.attach) -> the bam_live_viewer's joint-state seam.

The stock Viser viewer (bam_ws/src/dev/bam_live_viewer) draws bam_fb_v2 from two files: `bam-joint-state/1` (board angles
per CAN id) and `bam-homed/1` (board angle -> URDF joint angle). This module writes both, atomically, into a PRIVATE state
dir, so the viewer runs unchanged on a robot it has never polled. Stdlib only (runs in the viewer's venv).

What maps, and what does not (measured on the real arm's ws://127.0.0.1:8765, 2026-12-07):

* `/servo/state` carries URDF joint angles (rad, SI) by joint name: the box's own homed map was applied upstream (box_tap ->
  JointStateFileTap). So the viewer's `board_rad` is filled with that JOINT angle and the private homed file is the identity
  (sign +1, zero 0) for each joint; the document's `source` says so. The viewer then poses exactly what Rerun and Foxglove
  plot, which is the point.
* `homed`: the box's homed map does not travel on 8765 (box_tap reads it as `H` lines but does not republish it). A joint
  appears on /servo/state only when that map has a zero for it, so a joint present here is marked homed with the note
  "homed = on /servo/state (box map applied upstream)"; a joint absent from the stream stays "no data". The box map's own
  homed flag and its stops are NOT carried and cannot be shown.
* `qd` comes from /servo/state velocity; `voltage`, `temp_c`, `mode`, `fault` from `/devices/can_NN` when subscribed.
  `fault` is the board's real fault only: the recorder split moteus' limiter flags (96-105) off into `limit`, which the
  joint-state schema has no field for (dropped here, still on /devices/can_NN).
* the board's RAW angle (`/devices/can_NN` position_deg) is not used for the pose.
* staleness is shown, never filled in: each board carries the message's own stamp; while the real arm's feed is silent (~45 s
  of every pick, or an idle arm) nothing is written, and the viewer's age column grows and marks the joint stale.
"""

from __future__ import annotations

import json
import math
import os
import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any

JOINT_STATE = "bam-joint-state/1"
HOMED = "bam-homed/1"
# bam_fb_v2's joints in CAN order 11..17 (rigs/bam_arm.toml's devices; examples/sim_device.JOINTS). The viewer script passes
# its OWN map (LiveViewer.actuated) when it has one; this is the fallback and the test fixture.
BAM_FB_V2_CAN = {"revolute_3": 11, "revolute_6": 12, "revolute_7": 13, "revolute_11": 14, "revolute_14": 15, "revolute_17": 16,
                 "revolute_5": 17}


def utc(wall: float) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(wall)) + f".{int((wall % 1.0) * 1e3):03d}Z"


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        return None
    return float(value)


def servo_stamp(message: Mapping[str, Any], fallback: float) -> float:
    """The sample's wall time: header.stamp (FoxgloveTopics' and robot_msgs ServoState's), else `fallback` (the log time)."""
    header = message.get("header")
    stamp = header.get("stamp") if isinstance(header, Mapping) else None
    if isinstance(stamp, Mapping):  # a {sec, nsec} stamp
        stamp = float(stamp.get("sec", 0)) + float(stamp.get("nsec", 0)) / 1e9
    value = _number(stamp)
    return value if value is not None and value > 1e9 else fallback


class JointStateFeed:
    """Folds /servo/state (+ /devices/can_NN) messages into the viewer's two documents and writes them on demand."""

    def __init__(self, can_by_joint: Mapping[str, int] | None = None, *, source: str = "attach /servo/state") -> None:
        self.can_by_joint = dict(can_by_joint or BAM_FB_V2_CAN)
        self.source = source
        self.boards: dict[str, dict[str, Any]] = {}  # CAN id (str) -> board row
        self.devices: dict[int, dict[str, Any]] = {}  # CAN id -> latest /devices/can_NN fields
        self.joints_seen: set[str] = set()
        self.unmapped: set[str] = set()  # joint names on the stream the CAN map does not know
        self.last_stamp: float | None = None

    def offer(self, topic: str, message: Any, log_time: float) -> bool:
        """One decoded message; True if it changed the joint-state document."""
        if not isinstance(message, Mapping):
            return False
        if topic.startswith("/devices/can_"):
            try:
                can_id = int(topic.rsplit("_", 1)[1])
            except ValueError:
                return False
            self.devices[can_id] = dict(message)
            return False
        if topic != "/servo/state":
            return False
        names, positions = message.get("name"), message.get("position")
        if not isinstance(names, list) or not isinstance(positions, list):
            return False
        velocities = message.get("velocity") if isinstance(message.get("velocity"), list) else []
        stamp = servo_stamp(message, log_time)
        changed = False
        for index, joint in enumerate(names):
            position = _number(positions[index]) if index < len(positions) else None
            if position is None:
                continue
            can_id = self.can_by_joint.get(str(joint))
            if can_id is None:
                self.unmapped.add(str(joint))
                continue
            device = self.devices.get(can_id, {})
            fault = _number(device.get("fault"))
            mode = _number(device.get("mode"))
            self.boards[str(can_id)] = {
                "board_rad": position,  # WHY the joint angle: /servo/state is post-homing (module doc); the homed file is identity
                "qd": _number(velocities[index]) if index < len(velocities) else None,
                "mode": None if mode is None else int(mode), "fault": None if fault is None else int(fault),
                "voltage": _number(device.get("voltage")), "temp_c": _number(device.get("temp_c")), "stamp_utc": utc(stamp)}
            self.joints_seen.add(str(joint))
            changed = True
        if changed:
            self.last_stamp = stamp
        return changed

    def joint_state(self, now: float | None = None) -> dict[str, Any]:
        return {"schema": JOINT_STATE, "stamp_utc": utc(self.last_stamp if self.last_stamp is not None else (now or time.time())),
                "source": f"{self.source} (URDF joint rad, not board angles: homing applied upstream)",
                "boards": {key: dict(row) for key, row in sorted(self.boards.items(), key=lambda item: int(item[0]))}}

    def homed(self) -> dict[str, Any]:
        """Identity entries for every joint the stream carried (module doc: what `homed` means here)."""
        return {"schema": HOMED, "stamp_utc": utc(time.time()),
                "source": "data_recorder.joint_state_feed: identity map, /servo/state is already in URDF joint angles",
                "joints": {joint: {"homed": True, "can_id": can_id, "sign": 1, "zero_board_rad": 0.0, "joint_at_zero_rad": 0.0,
                                   "stops_board_rad": None,
                                   "source": "homed = on /servo/state (box map applied upstream); its own flag is not carried"}
                           for joint, can_id in sorted(self.can_by_joint.items()) if joint in self.joints_seen}}


def write_atomic(path: Path, document: Mapping[str, Any]) -> None:
    """Write JSON so a reader never sees half a file (temp name per writer, then os.replace)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps(document, separators=(",", ":")))
    os.replace(tmp, path)
