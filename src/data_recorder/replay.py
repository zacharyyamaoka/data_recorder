"""`python -m data_recorder.replay <evidence.json> [--videos DIR] [--homed PATH] [--urdf PATH | --no-urdf] [-o OUT]`

One Rerun recording of a rack run for an A->B review: the evidence JSON through `adapters.rack_run`, every `<name>.mp4` in
`--videos` beside its `<name>.csv` (columns frame_index,t_wall) as a video on the wall clock, and the bam_fb_v2 URDF animated
by every mapped joint at every row. Default output: the evidence path with `.rrd`.
"""

from __future__ import annotations

import argparse
import csv
from collections.abc import Mapping
import math
import re
import sys
import warnings
from pathlib import Path

import numpy as np

from data_recorder import schema
from data_recorder.adapters import rack_run
from data_recorder.blueprint import review_blueprint

URDF_ENTITY = "robot"  # the URDF's geometry and static transforms; the 3D view's origin
URDF_DESCRIPTION_ID = "bam_fb_v2"
DESCRIPTIONS_DIR = Path("/home/bam/bam_ws/src/dev/bam_cad_descriptions/bam_cad_descriptions/descriptions")
BUNDLE_CACHE = Path.home() / ".cache" / "cad2robot-build" / "bundles"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m data_recorder.replay", description="Evidence JSON (+ videos) -> one .rrd for review.")
    parser.add_argument("evidence", type=Path, help="a rack-run evidence JSON")
    parser.add_argument("--videos", type=Path, help="a folder of <name>.mp4 + <name>.csv (frame_index,t_wall) pairs")
    parser.add_argument("--pad-s", type=float, default=2.0, help="keep video frames within the run's wall span +- this (default 2 s)")
    parser.add_argument("--no-trim", action="store_true", help="keep every video frame, even long before or after the run")
    parser.add_argument("--hide-camera", action="append", default=[], metavar="NAME",
                        help="log this camera but leave its view off in the layout (repeatable), e.g. overhead_d435 on wrist runs")
    parser.add_argument("--homed", type=Path, default=rack_run.DEFAULT_HOMED, help="bam-homed/1 file (board angle -> URDF joint)")
    urdf = parser.add_mutually_exclusive_group()
    urdf.add_argument("--urdf", type=Path, help="the URDF to animate (default: bam_fb_v2 from the description registry)")
    urdf.add_argument("--no-urdf", action="store_true", help="skip the 3D arm")
    parser.add_argument("-o", "--out", type=Path, help="output .rrd (default: the evidence path with .rrd)")
    args = parser.parse_args(argv)
    out = replay(args.evidence, args.out, videos=args.videos, homed=args.homed, urdf=None if args.no_urdf else (args.urdf or True),
                 pad_s=None if args.no_trim else args.pad_s, hidden_cameras=tuple(args.hide_camera))
    print(f"wrote {out}")
    # WHY the wrapper and not `rerun <out>`: a bare native viewer binds its own server to 0.0.0.0 (data_recorder/viewer.py).
    print(f"open it: {Path(sys.executable).with_name('data-recorder')} view {out}")
    return 0


def replay(evidence: Path, out: Path | None = None, *, videos: Path | None = None, homed: Path | None = rack_run.DEFAULT_HOMED,
           urdf: Path | bool | None = True, pad_s: float | None = 2.0, hidden_cameras: tuple[str, ...] = ()) -> Path:
    """`urdf`: a path to use, True to find bam_fb_v2, None for no 3D arm. Returns the output path."""
    from data_recorder.recorder import Recorder
    from data_recorder.sinks import FileSink

    evidence = Path(evidence)
    out = Path(out) if out is not None else evidence.with_suffix(".rrd")
    run = rack_run.parse(evidence, homed)
    clips = _clips(videos) if videos else []
    # WHY trim to the run (+-pad_s): a camera recorder may start long before the run (wrist_ab_193737: ~57 s) and the review
    # would open on a minute of video with no robot data. Frames outside the window get a NaN wall, which Recorder.video skips,
    # so the in-video timestamps stay paired by index.
    run_walls = [wall for wall, _, _ in run.samples]
    if clips and run_walls and pad_s is not None:
        low, high = min(run_walls) - pad_s, max(run_walls) + pad_s
        clips = [(name, mp4, [wall if low <= wall <= high else math.nan for wall in walls]) for name, mp4, walls in clips]
    urdf_path: Path | None = None
    if urdf is not None:
        urdf_path = Path(urdf) if urdf is not True else find_urdf()
        if urdf_path is None:
            warnings.warn(f"replay: no {URDF_DESCRIPTION_ID} URDF found; continuing without the 3D arm")
    if not run.mappings:
        warnings.warn("replay: no board -> joint mapping (no homed file entry, none in the run): only devices are logged")

    # WHY the earliest wall of anything is t = 0: the camera may start before the first row, and a negative t would hide it.
    first_frames = [next((w for w in walls if not math.isnan(w)), None) for _, _, walls in clips]
    origin = min([wall for wall in (run.first_wall, *first_frames) if wall is not None], default=None)
    ghost: list[str] = []
    arm_name = "arm"
    fivebar = assumed_fivebar(run) if urdf_path is not None else {}
    if fivebar:
        measured = bool((run.fivebar_pose or {}).get("angles_deg"))
        arm_name = "arm · five-bar " + ("measured pose" if measured else "ASSUMED pose (unpowered, not measured)")
        if not measured:
            try:
                ghost = _fivebar_visual_paths(urdf_path, fivebar)
            except Exception as error:  # noqa: BLE001 - a bad URDF must cost the ghosting, never the recording
                warnings.warn(f"replay: could not read {urdf_path} for the five-bar ghost ({type(error).__name__}: {error})")
    sink = FileSink(out)
    rec = Recorder("real", episode=evidence.stem, sinks=[sink], source=f"replay:{evidence}",
                   blueprint=review_blueprint(urdf=urdf_path is not None, metrics=bool(run.moves), hidden_cameras=hidden_cameras,
                                              ghost_paths=ghost, arm_name=arm_name))
    try:
        if origin is not None:
            rec.set_time(wall=origin)
        rack_run.log(rec, run)
        if fivebar and not (run.fivebar_pose or {}).get("angles_deg"):
            with rec.at(wall=origin):
                rec.event("five-bar drawn at an ASSUMED pose (" + str((run.fivebar_pose or {}).get("state") or "unpowered")
                          + "): not measured; ghosted in the 3D view", level="WARN")
        for name, mp4, walls in clips:
            rec.video(name, mp4, walls)
        if urdf_path is not None and origin is not None:
            try:
                _log_urdf(sink, run, urdf_path, origin)
            except Exception as error:  # noqa: BLE001 - a bad URDF must cost the 3D view, never the recording
                warnings.warn(f"replay: could not log the URDF {urdf_path} ({type(error).__name__}: {error}); continuing without it")
    finally:
        rec.close()
    return out


def find_urdf(description_id: str = URDF_DESCRIPTION_ID) -> Path | None:
    """The URDF of a registered description: `bam_cad_descriptions.registry.load(id)` is what bam_live_viewer calls.

    Imported when that library is installed in this environment; otherwise the record file is read as text for its
    `BundleRef` (a path, or a commit + subdir in the cad2robot bundle cache) so this package needs none of its dependencies
    (mujoco, trimesh). Returns None when the bundle is not on this machine."""
    try:
        from bam_cad_descriptions import registry

        root = registry.find(description_id).root(fetch=False)
        return _bundle_urdf(root)
    except Exception:  # noqa: BLE001 - not installed, not here, or not fetched: fall back to the text of the record
        pass
    import os

    for directory in (os.environ.get("BAM_CAD_DESCRIPTIONS_DIR"), DESCRIPTIONS_DIR):
        record = Path(directory) / f"{description_id}.py" if directory else None
        if record is None or not record.exists():
            continue
        text = record.read_text()
        ref = re.search(r"BundleRef\((.*?)\)", text, re.S)
        if ref is None:
            continue
        field = {key: value for key, value in re.findall(r"(\w+)\s*=\s*'([^']*)'", ref.group(1))}
        field.update({key: value for key, value in re.findall(r'(\w+)\s*=\s*"([^"]*)"', ref.group(1))})
        root = Path(field["path"]) if "path" in field else BUNDLE_CACHE / field.get("commit", "") / field.get("subdir", "")
        urdf = _bundle_urdf(root)
        if urdf is not None:
            return urdf
    return None


def _bundle_urdf(root: Path) -> Path | None:
    import json

    try:
        urdf = root / json.loads((root / "robot.json").read_text())["urdf"]
    except (OSError, ValueError, KeyError):
        return None
    return urdf if urdf.exists() else None


def _clips(folder: Path) -> list[tuple[str, Path, list[float]]]:
    """(camera name, mp4, per-frame wall times) for each `<name>.mp4` with a `<name>.csv` beside it."""
    clips = []
    for mp4 in sorted(Path(folder).glob("*.mp4")):
        table = mp4.with_suffix(".csv")
        if not table.exists():
            warnings.warn(f"replay: {mp4.name} has no {table.name} beside it; skipped")
            continue
        with table.open(newline="") as handle:
            rows = sorted(csv.DictReader(handle), key=lambda row: int(row["frame_index"]))
        walls = [float(row["t_wall"]) for row in rows]
        if walls:
            clips.append((mp4.stem, mp4, walls))
    return clips


FIVEBAR_JOINTS = ("revolute_3", "revolute_6", "revolute_7", "revolute_8", "revolute_34")  # J1, J2, C1 + the two passives


def _fivebar_visual_paths(urdf_path: Path, joints: Mapping[str, float]) -> list[str]:
    """The visual-mesh entity paths of the links the given (unmeasured) joints move: what the 3D view ghosts."""
    import rerun as rr

    tree = rr.urdf.UrdfTree.from_file_path(urdf_path, entity_path_prefix=URDF_ENTITY)
    paths: list[str] = []
    for name in joints:
        joint = tree.get_joint_by_name(name)
        if joint is not None:
            paths += [path.replace("\\", "") for path in tree.get_visual_geometry_paths(tree.get_joint_child(joint))]
    return paths


def urdf_angles(run: rack_run.RackRun) -> dict[str, tuple[list[float], list[float]]]:
    """joint -> (walls, URDF angles in rad) for every mapped joint, by `rack_run.joint_angle` (the one rule)."""
    angles: dict[str, tuple[list[float], list[float]]] = {}
    for wall, can_id, row in run.samples:
        mapping = run.mappings.get(can_id)
        if mapping is None:
            continue
        angle = rack_run.joint_angle(row, mapping)
        if angle is not None:
            walls, values = angles.setdefault(mapping.joint, ([], []))
            walls.append(wall)
            values.append(angle)
    return angles


def assumed_fivebar(run: rack_run.RackRun) -> dict[str, float]:
    """Five-bar joints with no rows -> the pose the run states for them (rad): `fivebar_pose.angles_deg` when measured, else
    its `assumed_for_gravity_deg`, else the description's zero."""
    mapped = {mapping.joint for mapping in run.mappings.values()}
    stated = run.fivebar_pose or {}
    degrees = stated.get("angles_deg") or stated.get("assumed_for_gravity_deg") or {}
    return {joint: math.radians(float(degrees.get(joint, 0.0) or 0.0)) for joint in FIVEBAR_JOINTS if joint not in mapped}


def _log_urdf(sink: object, run: rack_run.RackRun, urdf_path: Path, origin: float) -> None:
    """The URDF's geometry once, then every mapped joint's transform at each of its measured rows."""
    import rerun as rr

    stream = sink.stream  # type: ignore[attr-defined]
    # WHY flush first: Rerun 0.40's batcher deadlocks when ~tens of MB of mesh arrive while earlier scalar rows are still buffered
    # (reproduced: 5000 Scalars + log_urdf_to_recording hangs; with a flush between them it takes a second).
    stream.flush()
    tree = rr.urdf.UrdfTree.from_file_path(urdf_path, entity_path_prefix=URDF_ENTITY)
    tree.log_urdf_to_recording(stream)
    stream.log(URDF_ENTITY, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)  # the v2 export is hung: z up (SEAM.md)
    angles = urdf_angles(run)
    # WHY the five-bar is logged at its stated pose: unpowered joints (J1/J2/C1 and the passives) have no rows, and an unlogged
    # joint silently draws the description's zero. Its pose is an assumption, so the blueprint ghosts it and labels it.
    for name, angle_rad in assumed_fivebar(run).items():
        joint = tree.get_joint_by_name(name)
        if joint is not None:
            stream.log(f"{URDF_ENTITY}/joint_transforms/{name}", joint.compute_transform(angle_rad, clamp=False), static=True)
    for name, (walls, values) in angles.items():
        joint = tree.get_joint_by_name(name)
        if joint is None:
            warnings.warn(f"replay: {name} is not a joint of {urdf_path.name}; not animated")
            continue
        wall_s = np.asarray(walls, dtype=np.float64)
        # WHY clamp=False: the arm is drawn where the board says it is, not where the URDF's limits would like it.
        stream.send_columns(f"{URDF_ENTITY}/joint_transforms/{name}",
                            indexes=[rr.TimeColumn(schema.TIMELINE_T, duration=wall_s - origin),
                                     rr.TimeColumn(schema.TIMELINE_WALL, timestamp=wall_s)],
                            columns=joint.compute_transform_columns(values, clamp=False))


if __name__ == "__main__":
    raise SystemExit(main())
