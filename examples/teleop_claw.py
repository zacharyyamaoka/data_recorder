"""The cockpit's claw kinematics for bam_fb_v2: forward (joints -> grasp-centre pose) and inverse (pose -> joints), never new maths.

Both are bam_ws `docs/robot_reach_bam_fb_v2/arm.py` (`BamFbV2`): robot_reach's five_bar_pan IK/FK (the pick planner's own maths)
generalised to any claw orientation, every branch (wrist family x elbow x shoulder x J1 root = 32 slots), with the pan
planner's admit rule (five-bar valid region, wrist stops less margins, the wrist self-collision rules). This module only
picks ONE branch for a dragged claw and says in words why a pose has none. It runs in the bam_live_viewer venv (numpy) with
/home/bam/robot_reach/src and arm.py's folder put on sys.path (imported, never copied or edited).

What the pose means (arm.py's tool frame, in bam_fb_v2's base_link, z up, metres): origin = the grasp centre between the pads
at the planner's open claw (41.09 deg; a fixed point on wrist 3, so the claw's actual opening does not move it), +Z = the
claw's bisector (the approach direction: straight down at a top-down grasp), +Y = the moving finger's opening direction.

Freedom: the arm has 6 joints (J1 pan, the five-bar's J2 / C1, the Y-X-Y wrist W1-W3) and the IK takes a full 6-DoF pose, so
the gizmo offers position AND orientation. Many orientations have no solution at a given position (the wrist's stops and its
self-collision rule); those come back unreachable, in words, and nothing is sent.
"""

from __future__ import annotations

import math
import sys
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROBOT_REACH_SRC = Path("/home/bam/robot_reach/src")
ARM_DIR = Path("/home/bam/bam_ws/docs/robot_reach_bam_fb_v2")
for _path in (ROBOT_REACH_SRC, ARM_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import arm as bam_fb_v2_arm  # noqa: E402  - bam_ws docs/robot_reach_bam_fb_v2/arm.py
from robot_reach.codes import Code  # noqa: E402

ARM_JOINTS: tuple[str, ...] = tuple(bam_fb_v2_arm.URDF)  # revolute_3, 6, 7, 11, 14, 17 (the claw revolute_5 is not solved)
LOWER = np.asarray(bam_fb_v2_arm.LOWER)
UPPER = np.asarray(bam_fb_v2_arm.UPPER)
TAU = 2.0 * math.pi
NAMES = dict(zip(bam_fb_v2_arm.URDF, bam_fb_v2_arm.JOINTS))  # revolute_3 -> J1 ...
REACHED_MM = 1.0  # a solution whose own FK misses the asked pose by more than this is not used (the IK's own round trip)
REACHED_DEG = 1.0
WHY_NOT = {  # robot_reach codes -> plain words for the panel
    int(Code.NO_SOLUTION): "out of the arm's reach for this claw orientation",
    int(Code.JOINT_LIMIT): "only reachable past a joint limit (the five-bar's valid region or a wrist stop)",
    int(Code.SELF_COLLISION): "only reachable with the claw against the arm (wrist self-collision rule)",
}


@dataclass(frozen=True)
class Solution:
    """One IK answer. `positions` is None when the pose is unreachable; `reason` says why in words."""

    positions: dict[str, float] | None
    reason: str
    branches_ok: int = 0  # how many of the 32 branches were admitted (before the joint-range and nearest pick)
    position_error_mm: float | None = None  # FK of the answer vs the asked pose
    rotation_error_deg: float | None = None
    largest_step_deg: float | None = None  # the biggest joint change from `near`


def matrix_from_wxyz(wxyz) -> np.ndarray:
    w, x, y, z = (float(v) for v in wxyz)
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array(((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
                     (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
                     (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y))))


def wxyz_from_matrix(rotation) -> tuple[float, float, float, float]:
    m = np.asarray(rotation, float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 0.5 / math.sqrt(trace + 1.0)
        out = (0.25 / s, (m[2, 1] - m[1, 2]) * s, (m[0, 2] - m[2, 0]) * s, (m[1, 0] - m[0, 1]) * s)
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        out = ((m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s)
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        out = ((m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s)
    else:
        s = 2.0 * math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        out = ((m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s)
    if out[0] < 0:  # one sign, so logged quaternions compare
        out = tuple(-v for v in out)
    return tuple(float(v) for v in out)


def pose_matrix(position, wxyz) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, :3] = matrix_from_wxyz(wxyz)
    pose[:3, 3] = np.asarray(position, float)
    return pose


def pose_error(asked: np.ndarray, reached: np.ndarray) -> tuple[float, float]:
    """(position error mm, rotation error deg) between two 4x4 poses."""
    position_mm = 1000.0 * float(np.linalg.norm(asked[:3, 3] - reached[:3, 3]))
    cosine = (np.trace(asked[:3, :3].T @ reached[:3, :3]) - 1.0) / 2.0
    return position_mm, math.degrees(math.acos(max(-1.0, min(1.0, float(cosine)))))


class ClawKinematics:
    """arm.py's BamFbV2 behind two calls: `pose(joints)` and `solve(pose, near=joints)`."""

    def __init__(self, geometry: Path | None = None) -> None:
        self.model = bam_fb_v2_arm.BamFbV2(geometry or bam_fb_v2_arm.GEOMETRY)

    def pose(self, positions: Mapping[str, float]) -> np.ndarray | None:
        """The grasp centre's 4x4 pose in base_link from URDF joint angles (rad); None if the five-bar loop does not close."""
        joints = np.array([[float(positions.get(joint, 0.0)) for joint in ARM_JOINTS]])
        pose, _codes = self.model.fk(joints)
        return None if np.isnan(pose[0]).any() else pose[0]

    def solve(self, target: np.ndarray, near: Mapping[str, float]) -> Solution:
        """The admitted IK branch closest to `near` (the arm's current joints): each joint taken at its 2 pi twin inside arm.py's
        joint range nearest where it is, then the branch with the smallest largest joint change. J1 (the pan) is admitted only
        over [-90, 0] deg (arm.py: the bench's range), so the claw reaches one side of the arm's plane.

        WHY nearest-to-current and not arm.py's "first admitted": a dragged claw must move the arm a little, never flip it to
        another branch that lands on the same pose (the robot side refuses big steps too; this keeps them from being asked)."""
        target = np.asarray(target, float)
        with np.errstate(invalid="ignore", divide="ignore"):
            solutions, codes = self.model.ik(target[None])
        here = np.array([float(near.get(joint, 0.0)) for joint in ARM_JOINTS])
        admitted = [slot for slot in range(solutions.shape[1]) if codes[0, slot] == Code.OK]
        best, best_step, past = None, math.inf, set()
        for slot in admitted:
            joints = self._in_range_nearest(solutions[0, slot], here)
            if joints is None:
                past |= {ARM_JOINTS[index] for index in range(len(ARM_JOINTS))
                         if not any(LOWER[index] - 1e-9 <= solutions[0, slot][index] + TAU * turns <= UPPER[index] + 1e-9
                                    for turns in (-1, 0, 1))}
                continue
            step = float(np.max(np.abs(joints - here)))
            if step < best_step:
                best, best_step = joints, step
        if best is None:
            if admitted:
                names = ", ".join(f"{NAMES.get(joint, joint)} ({joint}, range {math.degrees(LOWER[ARM_JOINTS.index(joint)]):.0f}.."
                                  f"{math.degrees(UPPER[ARM_JOINTS.index(joint)]):.0f} deg)" for joint in ARM_JOINTS if joint in past)
                return Solution(None, f"unreachable: only with {names or 'a joint'} past its range", len(admitted))
            seen = {int(code) for code in codes[0]}
            for code in (Code.SELF_COLLISION, Code.JOINT_LIMIT):
                if int(code) in seen:
                    return Solution(None, f"unreachable: {WHY_NOT[int(code)]}", 0)
            return Solution(None, f"unreachable: {WHY_NOT[int(Code.NO_SOLUTION)]}", 0)
        positions = dict(zip(ARM_JOINTS, (float(value) for value in best)))
        reached = self.pose(positions)
        if reached is None:
            return Solution(None, "unreachable: the solved joints do not close the five-bar", len(admitted))
        position_mm, rotation_deg = pose_error(target, reached)
        if position_mm > REACHED_MM or rotation_deg > REACHED_DEG:
            return Solution(None, f"unreachable: the IK's answer misses by {position_mm:.1f} mm / {rotation_deg:.1f} deg",
                            len(admitted), position_mm, rotation_deg)
        return Solution(positions, "reachable", len(admitted), position_mm, rotation_deg, math.degrees(best_step))

    @staticmethod
    def _in_range_nearest(joints: np.ndarray, here: np.ndarray) -> np.ndarray | None:
        """Each joint at its 2 pi twin inside arm.py's range nearest `here`; None if a joint has no twin in range."""
        out = np.empty_like(joints)
        for index, value in enumerate(joints):
            twins = [value + TAU * turns for turns in (-2, -1, 0, 1, 2)
                     if LOWER[index] - 1e-9 <= value + TAU * turns <= UPPER[index] + 1e-9]
            if not twins:
                return None
            out[index] = min(twins, key=lambda twin: abs(twin - here[index]))
        return out

    def tool_in_wrist_body(self, positions: Mapping[str, float]) -> np.ndarray:
        """The grasp centre in wrist 3's body frame (hard_stop_3): a constant of the arm (tests pin the sim's copy to it)."""
        joints = np.array([[float(positions.get(joint, 0.0)) for joint in ARM_JOINTS]])
        bodies = self.model.body_poses(joints)[0]
        return np.linalg.inv(bodies[self.wrist_body_index()]) @ self.pose(positions)

    def wrist_body_index(self) -> int:
        """hard_stop_3's index in arm.py's baked tree: the body whose joint is revolute_17 (W3)."""
        address = int(self.model.z["qadr_revolute_17"])
        return int(np.nonzero(self.model.body_qadr == address)[0][0])
