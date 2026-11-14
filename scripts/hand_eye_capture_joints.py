"""Board angles of saved hand-eye captures -> URDF joint angles (rad), the way the hand-eye fit read them.

    <bam_rack_twin venv>/python scripts/hand_eye_capture_joints.py <bam_rack_twin src> <captures dir> [...] -o joints.json

Runs under bam_rack_twin's environment, NOT this package's: the board -> URDF map is the hand-eye fit's own
(`hand_eye_overhead.Frames.to_urdf`: the five-bar's homed servo map and closure, J1 from its vertical rest, the wrist and claw by
bam-homed/1), then `joint_offsets.json`'s `q_used = q_homed + offset` per URDF joint. WHY a second process and not an import:
data_recorder takes no dependency on bam_rack_twin / bam_fivebar / MuJoCo; it reads the JSON this writes
(`data_recorder.pointcloud --joints`). The homed maps are pinned to the files the fit's report names, never "latest".

Reads files only: never opens a camera or a bus.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

POSE_DIR = Path("/archive/datasets/bam_rig/calibration/hand_eye/d435_042222070792")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("rack_twin", type=Path, help="the bam_rack_twin source tree whose hand_eye_overhead fitted the pose")
    parser.add_argument("captures", type=Path, nargs="+", help="bam-hand-eye-capture/1 folders")
    parser.add_argument("--fit-report", type=Path, required=True, help="the fit's fit_report.json (names the homed maps it used)")
    parser.add_argument("--offsets", type=Path, default=POSE_DIR / "joint_offsets.json")
    parser.add_argument("-o", "--out", type=Path, required=True)
    args = parser.parse_args(argv)

    sys.path.insert(0, str(args.rack_twin))
    from bam_rack_twin.hand_eye_overhead import Arm, Frames

    report = json.loads(args.fit_report.read_text())
    frames = Frames.load(fivebar_homed=Path(report["frames"]["fivebar_homed"]), full_arm_homed=Path(report["frames"]["full_arm_homed"]))
    offsets = json.loads(args.offsets.read_text())
    arm = Arm()
    out = {"schema": "bam-capture-joints/1", "convention": "q_used = Frames.to_urdf(board_rad) + joint_offsets_rad",
           "frames": frames.source, "offsets": {"path": str(args.offsets), **offsets}, "captures": {}}
    for folder in args.captures:
        for path in sorted(Path(folder).glob("*.json")):
            capture = json.loads(path.read_text())
            if capture.get("schema") != "bam-hand-eye-capture/1":
                continue
            q = frames.to_urdf(arm, capture["board_rad"])
            if q is None:
                print(f"{path}: the five-bar does not close at these boards; skipped", file=sys.stderr)
                continue
            q = {joint: float(value) + float(offsets["joint_offsets_rad"].get(joint, 0.0)) for joint, value in q.items()}
            out["captures"][str(path)] = {"name": capture["name"], "stamp_utc": capture["stamp_utc"], "held_out": capture.get("held_out"),
                                          "board_rad": capture["board_rad"], "q_rad": q}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(out, indent=1) + "\n")
    print(f"{len(out['captures'])} captures -> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
