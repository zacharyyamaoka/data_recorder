"""bam_fb_v2's five-bar closed for the LIVE 3D arm, run INSIDE bam_cad_descriptions' venv as one long-lived worker.

    <bam_cad_descriptions>/.venv/bin/python bam_fb_v2_fk_stream.py <j2 offset rad> <c1 offset rad>
    stdin : one JSON line per pose  {"j2": <revolute_6 rad>, "c1": <revolute_7 rad>}
    stdout: one JSON line per pose  {"q": {"revolute_6": .., "revolute_8": .., "revolute_7": .., "revolute_34": ..}}
            or {"q": null} where the loop does not close; the first line is {"ready": true, "urdf": <path>, "roles": {...}}

WHY a worker and not bam_fb_v2_fk.py per pose: that script imports MuJoCo and the CAD bundle (~3 s) for every call; the live
arm needs one pose a few times a second. Same code path as bam_fb_v2_fk.py (FullArm + bam_fivebar.kinematics.forward_pose),
so the live arm and a replayed session close the loop identically. data_recorder never imports these dependencies.
"""

from __future__ import annotations

import json
import math
import os
import sys


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def main(j2_offset: float, c1_offset: float) -> int:
    os.environ.setdefault("MUJOCO_GL", "egl")
    from bam_cad_descriptions import registry
    from bam_cad_descriptions.gate1_topdown import FullArm
    from bam_fivebar.kinematics import forward_pose

    record = registry.load("bam_fb_v2")
    arm = FullArm(record)
    names = (arm.j2, arm.l2_hinge, arm.c1, arm.c2_hinge)
    print(json.dumps({"ready": True, "five_bar": list(names), "record_root": str(record.root()),
                      "roles": {"J1": arm.j1, "J2": arm.j2, "C1": arm.c1}}), flush=True)
    for line in sys.stdin:
        try:
            pose = json.loads(line)
            craig_j2, craig_c1 = _wrap(float(pose["j2"]) - j2_offset), _wrap(float(pose["c1"]) - c1_offset)
            closed = forward_pose(arm.bench, craig_j2, craig_c1)
            if closed is None:
                print(json.dumps({"q": None}), flush=True)
                continue
            q = arm.urdf_q(tuple(float(v) for v in closed.tree), 0.0, (0.0, 0.0, 0.0), 0.0)
            print(json.dumps({"q": {name: float(q[name]) for name in names}}), flush=True)
        except Exception as error:  # noqa: BLE001 - one bad pose answers null, the worker keeps serving
            print(json.dumps({"q": None, "error": f"{type(error).__name__}: {error}"}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(float(sys.argv[1]), float(sys.argv[2])))
