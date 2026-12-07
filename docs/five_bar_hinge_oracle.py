"""Capture the heavy path's five-bar hinge angles once, as the oracle for data_recorder.five_bar_hinges (run INSIDE
bam_cad_descriptions' venv; data_recorder never imports it):

    /home/bam/bam_ws/src/dev/bam_cad_descriptions/.venv/bin/python /home/bam/data_recorder/docs/five_bar_hinge_oracle.py \
        /home/bam/data_recorder/tests/fixtures/mind/five_bar_hinges_oracle.json

Motor angles (URDF revolute_6 / revolute_7, rad) on a grid over their range plus the arm's real READY pose; each answered by
FullArm.urdf_q(forward_pose(...)) - the path adapters/bam_fb_v2_fk.py uses for replays - or null where the loop does not close.
"""

from __future__ import annotations

import json
import math
import os
import sys


def main(out: str) -> int:
    os.environ.setdefault("MUJOCO_GL", "egl")
    from bam_cad_descriptions import registry
    from bam_cad_descriptions.gate1_topdown import FullArm
    from bam_fivebar.kinematics import forward_pose

    arm = FullArm(registry.load("bam_fb_v2"))
    e = arm.export_tree
    poses = [(-0.552, 2.884)]  # READY-ish
    poses += [(-1.5 + 0.25 * i, -1.9 + 0.35 * k) for i in range(15) for k in range(16)]
    rows = []
    for j2, c1 in poses:
        closed = forward_pose(arm.bench, math.remainder(j2 + e[0], 2 * math.pi), math.remainder(c1 + e[2], 2 * math.pi))
        q = None
        if closed is not None:
            values = arm.urdf_q(tuple(float(v) for v in closed.tree), 0.0, (0.0, 0.0, 0.0), 0.0)
            q = {name: values[name] for name in (arm.j2, arm.l2_hinge, arm.c1, arm.c2_hinge)}
        rows.append({"j2": j2, "c1": c1, "q": q})
    with open(out, "w") as handle:
        json.dump({"source": "FullArm(registry.load('bam_fb_v2')) + bam_fivebar.kinematics.forward_pose", "rows": rows}, handle)
    print(f"{out}: {len(rows)} poses, {sum(r['q'] is None for r in rows)} do not close")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1]))
