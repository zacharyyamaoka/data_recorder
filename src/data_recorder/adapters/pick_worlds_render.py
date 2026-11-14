"""Render a pick-worlds seed's cases as videos: both worlds, two fixed cell cameras, H.264, one MP4 per (camera, world).

    MUJOCO_GL=egl <bam_pick_worlds venv>/python -B pick_worlds_render.py <run dir> --seed N [--case K ...] -o <dir>

Runs under bam_pick_worlds' environment, NOT this package's, and is never imported by data_recorder (`adapters.pick_worlds`
starts it as a subprocess and reads what it writes). WHY a second process: data_recorder takes no dependency on MuJoCo or
bam_pick_worlds, and bam_pick_worlds already draws its worlds this way; this only drives its own parts, it renders nothing new:
  - `failures._load_episode`: the case's cell rebuilt exactly as the run built it, and both worlds' EpisodeLogs;
  - `render._cell_for` + `render.CellRenderer`: the one compiled MuJoCo cell, offscreen;
  - `render.pose_from_log`: each frame posed from that world's own log sample (robot joints + block pose). The kinematic world has
    no renderer of its own; it is drawn in the same cell from its log, as bam_pick_worlds' hero clip, failure clips and stills
    draw it, so the two worlds' frames differ only where the worlds do;
  - `render._label`: the frame's caption.

Frames are on a 1/fps grid of the tape's t (0, 0.04, ...; 25 fps is the MuJoCo world's own log period), each posed from the
log sample nearest that instant and stamped with THAT sample's t, up to the world's last sample. Per (camera, world) the seed's
cases are one MP4 in case order, and `<camera>_<world>.csv` (`frame_index,case,t`) says which case and tape t each frame shows.

Cameras (`--width`/`--height`, default 640 x 360):
  - `overhead_d435`: the overhead D435's vertical field of view and its optical axis's tilt (bam-camera-pose/1), looking down
    at the case's pick from `OVERHEAD_DISTANCE_M`. NOT its calibrated position: that is in the real arm's base_link over the
    real tray, with no declared map into this cell (`_cameras` says why). The cell defines no camera of its own.
  - `three_quarter`: a fixed 3/4 view of the belt, the bins and the arm.
`render.json` records the cameras and every case rendered or skipped (and why).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

D435_POSE = Path("/archive/datasets/bam_rig/calibration/hand_eye/d435_042222070792/latest.json")
WORLDS = ("kinematic", "mujoco")
CAMERAS = ("overhead_d435", "three_quarter")
OVERHEAD_DISTANCE_M = 1.2  # from the belt's centre line under the pick: the belt, the bins beside it and the arm in frame
OVERHEAD_AZIMUTH_DEG = 90.0
THREE_QUARTER = {"distance": 2.1, "azimuth": 135.0, "elevation": -28.0}  # about the belt between the block and the arm's base


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--case", type=int, action="append", default=None, help="only this case (repeatable; default: every case)")
    parser.add_argument("-o", "--out", type=Path, required=True)
    parser.add_argument("--fps", type=float, default=25.0)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=360)
    parser.add_argument("--pose", type=Path, default=D435_POSE, help="bam-camera-pose/1 of the overhead D435")
    args = parser.parse_args(argv)

    import imageio.v2 as imageio
    import mujoco
    import numpy as np

    from bam_pick_worlds.failures import _load_episode
    from bam_pick_worlds.mujoco_world import MujocoWorldConfig
    from bam_pick_worlds.render import CellRenderer, _camera, _cell_for, _label, pose_from_log

    run_dir = args.run_dir.resolve()
    seed_dir = run_dir / f"seed{args.seed}"
    summary = json.loads((run_dir / "summary.json").read_text())
    cases = sorted(args.case) if args.case else sorted({int(p.stem.removeprefix("case_")) for world in WORLDS
                                                        for p in (seed_dir / world).glob("case_*.json")})
    pose = json.loads(args.pose.read_text()) if args.pose.exists() else None
    args.out.mkdir(parents=True, exist_ok=True)
    writers: dict[tuple[str, str], object] = {}
    tables: dict[tuple[str, str], list[tuple[int, int, float]]] = {}
    record = {"schema": "data-recorder/pick-worlds-render/1", "run": str(run_dir), "seed": args.seed, "fps": args.fps,
              "size": [args.width, args.height], "cameras": {}, "cases": {}}
    try:
        for case in cases:
            try:
                scene, logs, _trajectory = _load_episode(run_dir, summary, {"seed": args.seed, "case": case})
            except Exception as error:  # noqa: BLE001 - one case that cannot be rebuilt costs that case's video, not the seed's
                record["cases"][str(case)] = f"skipped: {type(error).__name__}: {error}"
                print(f"case {case:04d}: skipped ({type(error).__name__}: {error})", flush=True)
                continue
            cell = _cell_for(scene, MujocoWorldConfig())
            data = mujoco.MjData(cell.model)
            mujoco.mj_forward(cell.model, data)
            base = data.xpos[cell.model.body("arm_base_link").id].copy()
            cameras = _cameras(_camera, base, logs, pose, args.width / args.height)
            record["cameras"] = {name: info for name, (_, _, info) in cameras.items()}
            renderer = CellRenderer(cell, width=args.width, height=args.height)
            default_fovy = float(cell.model.vis.global_.fovy)
            counts = {}
            try:
                for world in WORLDS:
                    log = logs.get(world)
                    if log is None or log.samples is None or not len(log.samples.t):
                        continue
                    end = float(log.samples.t[-1])
                    verdict = "pass" if log.outcome.passed else "FAIL " + ",".join(log.outcome.failure_codes[:2])
                    shown = []
                    for k in range(int(math.floor(end * args.fps + 1e-9)) + 1):
                        t = pose_from_log(cell, data, log, k / args.fps)
                        if shown and t == shown[-1]:
                            continue  # the log is sparser than the grid here: one frame per sample, never a repeat
                        shown.append(t)
                        for name, (camera, fovy, info) in cameras.items():
                            cell.model.vis.global_.fovy = fovy if fovy is not None else default_fovy
                            image = renderer.view(data, camera)
                            caption = [f"{'kinematic' if world == 'kinematic' else 'MuJoCo'} world   case {args.seed}/{case:04d}   "
                                       f"t = {t:5.2f} s   {verdict}", info["title"]]
                            key = (name, world)
                            if key not in writers:
                                writers[key] = imageio.get_writer(str(args.out / f"{name}_{world}.mp4"), fps=args.fps, codec="libx264",
                                                                  quality=6, macro_block_size=8)
                                tables[key] = []
                            writers[key].append_data(_label(image, caption, size=13))
                            tables[key].append((len(tables[key]), case, t))
                    counts[world] = len(shown)
            finally:
                cell.model.vis.global_.fovy = default_fovy
                renderer.release()
            record["cases"][str(case)] = {"frames": counts}
            print(f"case {case:04d}: {counts}", flush=True)
    finally:
        for writer in writers.values():
            writer.close()  # type: ignore[attr-defined]
        for (name, world), rows in tables.items():
            lines = ["frame_index,case,t"] + [f"{index},{case},{t!r}" for index, case, t in rows]
            (args.out / f"{name}_{world}.csv").write_text("\n".join(lines) + "\n")
        (args.out / "render.json").write_text(json.dumps(record, indent=1) + "\n")
    return 0


def _cameras(free_camera, base, logs, pose, aspect: float) -> dict[str, tuple[object, float | None, dict]]:
    """name -> (MjvCamera, vertical field of view in deg or None for MuJoCo's default, what to record about it)."""
    import numpy as np

    block = next((np.asarray(log.samples.object_position[0], dtype=float) for log in logs.values()
                  if log.samples is not None and len(log.samples.t)), np.array([0.3, 0.0, 0.95]))
    cameras = {}
    if pose is not None:
        # WHY not its calibrated position: T_base_camera is in the REAL bam_fb_v2 base_link (z up, over the real tray), and no
        # map from that frame into this cell's hung, z-down arm_base_link over a belt is declared anywhere (taken as-is it looks
        # at the ceiling; taken world-aligned it misses the pick). So the camera keeps what does carry over - the D435's
        # vertical field of view and its optical axis's tilt - and looks at this case's pick from OVERHEAD_DISTANCE_M.
        transform = np.asarray(pose["T_base_camera"], dtype=float)
        forward = transform[:3, 2] / np.linalg.norm(transform[:3, 2])
        elevation = -abs(math.degrees(math.asin(max(-1.0, min(1.0, forward[2])))))
        intrinsics = pose["intrinsics"]
        fovy = math.degrees(2.0 * math.atan(intrinsics["height"] / 2.0 / intrinsics["fy"]))
        lookat = np.array([block[0], 0.0, block[2]])
        cameras["overhead_d435"] = (free_camera(tuple(lookat), OVERHEAD_DISTANCE_M, OVERHEAD_AZIMUTH_DEG, elevation), fovy, {
            "title": "overhead, D435 field of view and tilt, over the pick (not its calibrated position; sim render)",
            "pose": str(pose.get("source", "")), "stamp_utc": pose.get("stamp_utc"), "lookat_m": lookat.round(4).tolist(),
            "distance_m": OVERHEAD_DISTANCE_M, "azimuth_deg": OVERHEAD_AZIMUTH_DEG, "elevation_deg": round(elevation, 2),
            "fovy_deg": round(fovy, 2), "aspect": round(aspect, 4)})
    lookat = 0.5 * (block + base)
    lookat[2] = block[2] + 0.25
    cameras["three_quarter"] = (free_camera(tuple(lookat), THREE_QUARTER["distance"], THREE_QUARTER["azimuth"],
                                            THREE_QUARTER["elevation"]), None, {
        "title": "3/4 view of the cell (sim render)", "lookat_m": lookat.round(4).tolist(), **THREE_QUARTER})
    return cameras


if __name__ == "__main__":
    sys.exit(main())
