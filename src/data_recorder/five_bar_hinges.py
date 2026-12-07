"""bam_fb_v2's five-bar passive hinges (L2 hinge `revolute_8`, C2 hinge `revolute_34`) from its two motors, for the live 3D arm.

    hinges = passive_hinges(j2_urdf_rad, c1_urdf_rad)    # {"revolute_8": .., "revolute_34": ..} or None (the loop cannot close)

The loop is closed by `five_bar.forward`: the dependency-free five-bar core (bam_ws five_bar_kin_dyn, stdlib only, ~15 MB),
the SAME function bam_cad_descriptions' heavy path calls (bam_fivebar.kinematics.forward_pose -> five_bar.forward). The
bench geometry and the URDF export offsets below are bam_fb_v2's, read from `FullArm(registry.load("bam_fb_v2"))` on
2026-12-07 (bundle 09374d7); tests/test_mind_feed.py holds this module to that heavy path's answers (an oracle captured once,
docs/five_bar_hinge_oracle.py) to 0.01 deg.

WHY not the heavy path live (2026-12-07): bam_cad_descriptions' FullArm loads the CAD record, MuJoCo and SciPy; as a worker
it sat at ~1.1 GB RSS and pinned the mind unit at its 1 GB cap on a workstation whose peers were being OOM-killed. A viewer
side channel must stay small.
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path

FIVE_BAR_SRC = Path(os.environ.get("FIVE_BAR_SRC",
                                   "/home/bam/bam_ws/src/core/mdp/agent/actor/trajectory_generation/five_bar_kin_dyn/src"))
J2, L2_HINGE, C1, C2_HINGE = "revolute_6", "revolute_8", "revolute_7", "revolute_34"


@dataclass(frozen=True)
class FiveBar:
    """The bench five-bar (five_bar.FivebarConfig's geometry, metres and radians) and how its angles map onto the URDF:
    urdf = sign * (bench angle - export offset), per joint, in tree order (J2, L2 hinge, C1, C2 hinge)."""

    L_l1: float = 0.24000000000000007
    L_l2: float = 0.29965800000000004
    L_c1: float = 0.11999999466741652
    L_c2: float = 0.2599998485684368
    L_shoulder: float = 0.08700000000000006
    L_elbow: float = 0.11999990985467454
    theta_elbow_offset: float = 0.7853975741413541
    closure_branch: int = -1
    secondary_branch: int = -1
    export: tuple[float, float, float, float] = (1.5707963267948966, -1.5707963267948966, 2.3991054713172137, -1.184082294746857)
    sign: tuple[float, float, float, float] = (1.0, -1.0, 1.0, 1.0)


BAM_FB_V2 = FiveBar()


def _five_bar():
    """The five_bar core, imported from its source checkout when it is not installed (it has no dependencies)."""
    try:
        import five_bar
    except ImportError:
        if str(FIVE_BAR_SRC) not in sys.path:
            sys.path.append(str(FIVE_BAR_SRC))
        import five_bar
    return five_bar


def passive_hinges(j2: float, c1: float, arm: FiveBar = BAM_FB_V2) -> dict[str, float] | None:
    """The two passive hinges' URDF angles (rad) for the motors' URDF angles, or None where the loop does not close."""
    five_bar = _five_bar()
    config = five_bar.FivebarConfig(L_l1=arm.L_l1, L_l2=arm.L_l2, L_c1=arm.L_c1, L_c2=arm.L_c2, L_shoulder=arm.L_shoulder,
                                    L_elbow=arm.L_elbow, theta_elbow_offset=arm.theta_elbow_offset,
                                    j2_min_pos=-math.pi, j2_max_pos=math.pi, j3_min_pos=-math.pi, j3_max_pos=math.pi,
                                    closure_branch=arm.closure_branch, secondary_branch=arm.secondary_branch)
    bench_j2 = math.remainder(j2 / arm.sign[0] + arm.export[0], 2 * math.pi)
    bench_c1 = math.remainder(c1 / arm.sign[2] + arm.export[2], 2 * math.pi)
    result = five_bar.forward(five_bar.FivebarData(j2=five_bar.PerJointData(q=bench_j2), c1=five_bar.PerJointData(q=bench_c1)),
                              config)
    if not result or result.value is None:
        return None
    j3, c2 = float(result.value.j3.q), float(result.value.c2.q)
    return {L2_HINGE: math.remainder(arm.sign[1] * (j3 - arm.export[1]), 2 * math.pi),
            C2_HINGE: math.remainder(arm.sign[3] * (c2 - arm.export[3]), 2 * math.pi)}
