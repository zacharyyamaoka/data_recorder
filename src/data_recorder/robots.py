"""Display names for the robots this records. Paths keep the URDF joint id; legends and view titles use the name Zach uses.

WHY (Zach via W1, 2026-11-13): "joint names as W1/W2/W3/claw rather than revolute_11/14/17/5 in the legend". bam_fb_v2's ids
are from bam_live_viewer/docs/SEAM.md (J1 revolute_3, J2 revolute_6, C1 revolute_7, wrist revolute_11/14/17, claw revolute_5).
"""

from __future__ import annotations

JOINT_LABELS = {
    "revolute_3": "J1",
    "revolute_6": "J2",
    "revolute_7": "C1",
    "revolute_11": "W1",
    "revolute_14": "W2",
    "revolute_17": "W3",
    "revolute_5": "claw",
}


def joint_label(joint: str) -> str:
    return JOINT_LABELS.get(joint, joint)
