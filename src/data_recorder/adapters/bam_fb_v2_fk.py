"""bam_fb_v2's URDF joint values from the loop's own coordinates, run INSIDE bam_cad_descriptions' venv (never imported here).

    <bam_cad_descriptions>/.venv/bin/python bam_fb_v2_fk.py <in.npz> <out.npz>

in.npz:  ``drives`` (N, 2) the five-bar's J2 / C1 in the bench's Craig convention (timeline.npz's columns 1-2),
         ``trees`` (M, 4) planned five-bar trees (plans/cNNN.npz ``tree``: j2, j3, c1, c2, Craig).
out.npz: ``drive_q`` (N, 4) and ``tree_q`` (M, 4) URDF values of (J2, L2 hinge, C1, C2 hinge) - NaN where the loop does not
         close (a raw angle the bench cannot assemble) - plus ``meta`` (JSON: the URDF path, the joint names by role).

WHY a script in another venv and not an import: the five-bar closes through ``bam_cad_descriptions.gate1_topdown.FullArm``
and ``bam_fivebar.kinematics.forward_pose`` (MuJoCo, SciPy, the CAD bundle): the code that already does it, held equal to
the bench by bam_cad_descriptions' tests. data_recorder stays free of those dependencies;
``adapters.repick`` runs this file and reads the numbers back.
"""

from __future__ import annotations

import json
import os
import sys

import numpy as np


def main(source: str, target: str) -> int:
    os.environ.setdefault("MUJOCO_GL", "egl")
    from bam_cad_descriptions import registry
    from bam_cad_descriptions.gate1_topdown import FullArm
    from bam_fivebar.kinematics import forward_pose

    record = registry.load("bam_fb_v2")
    arm = FullArm(record)
    data = np.load(source)
    drives = np.asarray(data["drives"], dtype=float).reshape(-1, 2)
    trees = np.asarray(data["trees"], dtype=float).reshape(-1, 4)
    names = (arm.j2, arm.l2_hinge, arm.c1, arm.c2_hinge)

    def urdf(tree) -> list[float]:
        q = arm.urdf_q(tree, 0.0, (0.0, 0.0, 0.0), 0.0)
        return [q[name] for name in names]

    drive_q = np.full((len(drives), 4), np.nan)
    for row, (j2, c1) in enumerate(drives):
        if not (np.isfinite(j2) and np.isfinite(c1)):
            continue
        closed = forward_pose(arm.bench, float(j2), float(c1))
        if closed is not None:
            drive_q[row] = urdf(tuple(float(v) for v in closed.tree))
    tree_q = np.array([urdf(tree) for tree in trees]).reshape(-1, 4)
    urdf_path = next((p for p in sorted((record.root() / "urdf").glob("*.urdf")) if ".cad2robot." not in p.name), None)
    meta = {"urdf": str(urdf_path) if urdf_path else None, "five_bar": list(names),
            "roles": {"J1": arm.j1, "J2": arm.j2, "C1": arm.c1, "W1": arm.w1, "W2": arm.w2, "W3": arm.w3, "CLAW": arm.claw},
            "record_root": str(record.root())}
    np.savez(target, drive_q=drive_q, tree_q=tree_q, meta=np.array(json.dumps(meta)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1], sys.argv[2]))
