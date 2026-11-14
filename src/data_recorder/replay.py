"""`python -m data_recorder.replay <evidence.json> [--videos DIR] [--homed PATH] [--urdf PATH | --no-urdf] [--overlay CAMERA] [-o OUT]`

One Rerun recording of a rack run for an A->B review: the evidence JSON through `adapters.rack_run`, every `<name>.mp4` in
`--videos` beside its `<name>.csv` (columns frame_index,t_wall) as a video on the wall clock, and the bam_fb_v2 URDF animated
by every mapped joint at every row. Default output: the evidence path with `.rrd`.

`--overlay side_d435` (off by default; needs the `[overlay]` extra) adds that camera's frames with the twin's wrist blended over
them (`data_recorder.overlay`) at `/devices/<camera>/overlay/real`, and writes the same as `<evidence stem>_overlay_<camera>.mp4`
beside the evidence.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
from collections.abc import Callable, Mapping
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
    parser.add_argument("--overlay", action="append", default=[], metavar="CAMERA",
                        help="blend the twin's wrist over this camera's video, anchored on the L2 strip (repeatable), e.g. side_d435")
    parser.add_argument("--overlay-alpha", type=float, default=0.5, help="the twin's opacity where it covers the frame (default 0.5)")
    parser.add_argument("--overlay-link", action="append", default=None, metavar="LINK",
                        help="a URDF link that blends (repeatable; default: every link below L2, i.e. the wrist and the claw)")
    parser.add_argument("--overlay-anchor", default=None, metavar="MODE",
                        help="what the camera anchor may move: free | rotation | mechanism | mechanism+camera-rotation | "
                             "mechanism+camera (default; overlay.ANCHOR_MODES says what each trusts)")
    parser.add_argument("--overlay-mp4", type=Path, default=None,
                        help="the overlay MP4 (one --overlay only; default <evidence stem>_overlay_<camera>.mp4 beside the evidence)")
    parser.add_argument("-o", "--out", type=Path, help="output .rrd (default: the evidence path with .rrd)")
    args = parser.parse_args(argv)
    if args.overlay and args.no_urdf:
        parser.error("--overlay renders the URDF: it cannot go with --no-urdf")
    if args.overlay_mp4 is not None and len(args.overlay) != 1:
        parser.error("--overlay-mp4 names one file: give exactly one --overlay")
    from data_recorder.overlay import ANCHOR_MODES, OverlayConfig

    if args.overlay_anchor is not None and args.overlay_anchor not in ANCHOR_MODES:
        parser.error(f"--overlay-anchor must be one of {', '.join(ANCHOR_MODES)}")
    config = OverlayConfig(alpha=args.overlay_alpha, links=tuple(args.overlay_link) if args.overlay_link else None,
                           **({"anchor": args.overlay_anchor} if args.overlay_anchor else {}))
    out = replay(args.evidence, args.out, videos=args.videos, homed=args.homed, urdf=None if args.no_urdf else (args.urdf or True),
                 pad_s=None if args.no_trim else args.pad_s, hidden_cameras=tuple(args.hide_camera), overlays=tuple(args.overlay),
                 overlay_config=config, overlay_mp4=args.overlay_mp4, progress=print)
    print(f"wrote {out}")
    # WHY the wrapper and not `rerun <out>`: a bare native viewer binds its own server to 0.0.0.0 (data_recorder/viewer.py).
    print(f"open it: {Path(sys.executable).with_name('data-recorder')} view {out}")
    return 0


def replay(evidence: Path, out: Path | None = None, *, videos: Path | None = None, homed: Path | None = rack_run.DEFAULT_HOMED,
           urdf: Path | bool | None = True, pad_s: float | None = 2.0, hidden_cameras: tuple[str, ...] = (),
           overlays: tuple[str, ...] = (), overlay_config: object | None = None, overlay_mp4: Path | None = None,
           progress: Callable[[str], None] | None = None) -> Path:
    """`urdf`: a path to use, True to find bam_fb_v2, None for no 3D arm. `overlays`: cameras to blend the twin over
    (`overlay.OverlayConfig` in `overlay_config`), each also written as `<evidence stem>_overlay_<camera>.mp4` (or `overlay_mp4`
    for a single camera). An overlay below the trusted bar is labelled EXPERIMENTAL with its measured error in its view's title
    and in a WARN event at t = 0. Returns the output path."""
    from data_recorder.recorder import Recorder
    from data_recorder.sinks import FileSink

    evidence = Path(evidence)
    out = Path(out) if out is not None else evidence.with_suffix(".rrd")
    run = rack_run.parse(evidence, homed)
    clips = _trim(_clips(videos), run, pad_s) if videos else []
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
    homing = run.homing if urdf_path is not None else {}
    fivebar = assumed_fivebar(run) if urdf_path is not None else {}
    if fivebar:
        measured = bool((run.fivebar_pose or {}).get("angles_deg"))
        arm_name = "arm · five-bar " + ("measured pose" if measured else "ASSUMED pose (unpowered, not measured)")
        if not measured:
            try:
                ghost = _fivebar_visual_paths(urdf_path, fivebar)
            except Exception as error:  # noqa: BLE001 - a bad URDF must cost the ghosting, never the recording
                warnings.warn(f"replay: could not read {urdf_path} for the five-bar ghost ({type(error).__name__}: {error})")
    if homing:
        arm_name += " · a link is ghosted until its joint is homed"
    # WHY the overlays are built before the recording opens: the view's title carries the overlay's measured trust label, and
    # the blueprint is written with the recording.
    built: dict[str, object] = {}
    failed: dict[str, str] = {}
    for camera in overlays:
        try:
            if urdf_path is None or origin is None:
                raise ValueError("needs the URDF and a run with data")
            mp4_out = overlay_mp4 if overlay_mp4 is not None else evidence.parent / f"{evidence.stem}_overlay_{camera}.mp4"
            built[camera] = _build_overlay(run, camera, clips, urdf_path, overlay_config, mp4_out, progress)
        except Exception as error:  # noqa: BLE001 - a failed overlay must cost the overlay, never the recording
            warnings.warn(f"replay: no {camera} overlay ({type(error).__name__}: {error})")
            failed[camera] = f"{type(error).__name__}: {error}"
    labels = {camera: result.summary["label"] for camera, result in built.items()}  # type: ignore[attr-defined]
    sink = FileSink(out)
    rec = Recorder("real", episode=evidence.stem, sinks=[sink], source=f"replay:{evidence}",
                   blueprint=review_blueprint(urdf=urdf_path is not None, metrics=bool(run.moves), hidden_cameras=hidden_cameras,
                                              ghost_paths=ghost, arm_name=arm_name, overlays=overlays, overlay_labels=labels))
    try:
        if origin is not None:
            rec.set_time(wall=origin)
        rack_run.log(rec, run)
        if fivebar and not (run.fivebar_pose or {}).get("angles_deg"):
            with rec.at(wall=origin):
                rec.event("five-bar drawn at an ASSUMED pose (" + str((run.fivebar_pose or {}).get("state") or "unpowered")
                          + "): not measured; ghosted in the 3D view", level="WARN")
        if homing and origin is not None:
            with rec.at(wall=origin):
                rec.event("homing: each joint's link drawn ghosted until that joint is homed (the end of its seek); "
                          + ", ".join(f"{joint} homed at t = {wall - origin:.2f} s" if wall is not None else f"{joint} never homed"
                                      for joint, wall in sorted(homing.items())))
        for name, mp4, walls in clips:
            rec.video(name, mp4, walls)
        if urdf_path is not None and origin is not None:
            try:
                _log_urdf(sink, run, urdf_path, origin, homing)
            except Exception as error:  # noqa: BLE001 - a bad URDF must cost the 3D view, never the recording
                warnings.warn(f"replay: could not log the URDF {urdf_path} ({type(error).__name__}: {error}); continuing without it")
        for camera, result in built.items():
            _log_overlay(rec, sink, camera, result, origin)  # type: ignore[arg-type]
        for camera, why in failed.items():
            with rec.at(wall=origin):
                rec.event(f"no {camera} twin overlay: {why}", level="WARN")
    finally:
        rec.close()
    return out


def overlay(evidence: Path, videos: Path, camera: str = "side_d435", out: Path | None = None, *,
            homed: Path | None = rack_run.DEFAULT_HOMED, urdf: Path | None = None, pad_s: float | None = 2.0,
            config: object | None = None, progress: Callable[[str], None] | None = None):
    """Only the overlay of one camera, as an MP4 (default `<evidence stem>_overlay_<camera>.mp4` beside the evidence): the
    same frames, window and anchor as `replay(..., overlays=(camera,))`. Returns the `overlay.OverlayResult`."""
    evidence = Path(evidence)
    run = rack_run.parse(evidence, homed)
    urdf_path = Path(urdf) if urdf is not None else find_urdf()
    if urdf_path is None:
        raise FileNotFoundError(f"no {URDF_DESCRIPTION_ID} URDF found")
    out = Path(out) if out is not None else evidence.parent / f"{evidence.stem}_overlay_{camera}.mp4"
    return _build_overlay(run, camera, _trim(_clips(Path(videos)), run, pad_s), urdf_path, config, out, progress)


def overlay_config_for(run: rack_run.RackRun, camera: str, config: object | None = None):
    """The overlay's config for this run and camera: J1 at the pose the run states for the five-bar (`assumed_fivebar`)."""
    from data_recorder import overlay as overlay_module

    config = config or overlay_module.OverlayConfig()
    j1 = assumed_fivebar(run).get(overlay_module.FIVEBAR_J1, config.j1_rad)  # type: ignore[attr-defined]
    return dataclasses.replace(config, camera=camera, j1_rad=j1)  # type: ignore[type-var]


def overlay_inputs(evidence: Path, videos: Path, camera: str, *, homed: Path | None = rack_run.DEFAULT_HOMED,
                   pad_s: float | None = 2.0) -> tuple[dict[str, tuple[list[float], list[float]]], Path, list[float]]:
    """(joint -> (walls, URDF angles rad), the camera's MP4, its per-frame walls with NaN outside the run's window): what
    `overlay.build` / `overlay.measure` take, cut the same way `replay` cuts its videos."""
    run = rack_run.parse(Path(evidence), homed)
    clip = next(((mp4, walls) for name, mp4, walls in _trim(_clips(Path(videos)), run, pad_s) if name == camera), None)
    if clip is None:
        raise FileNotFoundError(f"no {camera}.mp4 with {camera}.csv in {videos}")
    return urdf_angles(run), clip[0], clip[1]


def _build_overlay(run: rack_run.RackRun, camera: str, clips: list[tuple[str, Path, list[float]]], urdf_path: Path,
                   config: object | None, mp4_out: Path, progress: Callable[[str], None] | None):
    from data_recorder import overlay as overlay_module

    clip = next(((mp4, walls) for name, mp4, walls in clips if name == camera), None)
    if clip is None:
        raise FileNotFoundError(f"no {camera}.mp4 with {camera}.csv in the videos folder")
    return overlay_module.build(urdf_angles(run), clip[0], clip[1], urdf_path, overlay_config_for(run, camera, config),
                                mp4_out=mp4_out, progress=progress)


def _log_overlay(rec: object, sink: object, camera: str, result: object, origin: float) -> None:
    """One built overlay: its composites as JPEG images at `/devices/<camera>/overlay/<domain>` on the wall/t timelines, the
    anchor's fit and the marker check per frame as that camera's device fields, a summary event, and (below the trusted bar)
    the EXPERIMENTAL warning at t = 0."""
    import rerun as rr

    from data_recorder import overlay as overlay_module

    stream = sink.stream  # type: ignore[attr-defined]
    stream.flush()  # WHY: the same Rerun 0.40 batcher deadlock as _log_urdf, with ~50 MB of JPEGs behind buffered scalars
    walls = np.asarray(result.walls, dtype=np.float64)
    entity = schema.overlay_path(camera, rec.domain)  # type: ignore[attr-defined]
    for start in range(0, len(walls), 100):
        part = slice(start, start + 100)
        stream.send_columns(entity, indexes=[rr.TimeColumn(schema.TIMELINE_T, duration=walls[part] - origin),
                                             rr.TimeColumn(schema.TIMELINE_WALL, timestamp=walls[part])],
                            columns=rr.EncodedImage.columns(blob=result.jpegs[part], media_type=["image/jpeg"] * len(walls[part])))
    anchor = result.anchor  # type: ignore[attr-defined]
    for k, wall in enumerate(result.walls):  # type: ignore[attr-defined]
        seen = [errors[k] for errors in result.oracle_px.values() if math.isfinite(errors[k])]
        with rec.at(wall=wall):  # type: ignore[attr-defined]
            rec.device(camera, anchor_reproj_px=_finite(anchor.reproj_px[k]),  # type: ignore[attr-defined]
                       anchor_shift=None if not math.isfinite(anchor.shift_mm[k]) else anchor.shift_mm[k] / 1000.0,
                       oracle_reproj_px=float(np.sqrt(np.mean(np.square(seen)))) if seen else None)
    with rec.at(wall=float(walls[0])):  # type: ignore[attr-defined]
        rec.event(overlay_module.describe(result))  # type: ignore[attr-defined]
    if not result.summary["trusted"]:  # type: ignore[attr-defined]
        with rec.at(wall=origin):  # type: ignore[attr-defined]
            rec.event(f"{camera} twin overlay is {result.summary['label']}: below the trusted bar (marker check median <= "  # type: ignore[attr-defined]
                      f"{overlay_module.TRUSTED_MEDIAN_PX:g} px, p95 <= {overlay_module.TRUSTED_P95_PX:g} px); read differences "
                      "smaller than that error as noise", level="WARN")


def _finite(value: float) -> float | None:
    return value if math.isfinite(value) else None


def _trim(clips: list[tuple[str, Path, list[float]]], run: rack_run.RackRun, pad_s: float | None) -> list[tuple[str, Path, list[float]]]:
    """WHY trim to the run (+-pad_s): a camera recorder may start long before the run (wrist_ab_193737: ~57 s) and the review
    would open on a minute of video with no robot data. Frames outside the window get a NaN wall, which Recorder.video (and the
    overlay) skip, so the in-video timestamps stay paired by index."""
    run_walls = [wall for wall, _, _ in run.samples]
    if not clips or not run_walls or pad_s is None:
        return clips
    low, high = min(run_walls) - pad_s, max(run_walls) + pad_s
    return [(name, mp4, [wall if low <= wall <= high else math.nan for wall in walls]) for name, mp4, walls in clips]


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
    its `assumed_for_gravity_deg`, else the description's zero.

    WHY rows and not a mapping: the homed file can map J1/J2/C1 (it does since 2026-11-14) for a run that never moved them
    (wrist_home_v1_182448); with no rows they are assumed for the whole run, and a mapping alone left them unlogged and unghosted."""
    mapped = set(urdf_angles(run))
    stated = run.fivebar_pose or {}
    degrees = stated.get("angles_deg") or stated.get("assumed_for_gravity_deg") or {}
    return {joint: math.radians(float(degrees.get(joint, 0.0) or 0.0)) for joint in FIVEBAR_JOINTS if joint not in mapped}


# component that colours each URDF geometry archetype rerun.urdf logs (meshes: albedo factor; primitives: colours)
_COLOUR_FIELDS = {"Asset3D": "albedo_factor", "Mesh3D": "albedo_factor", "Boxes3D": "colors", "Cylinders3D": "colors",
                  "Ellipsoids3D": "colors", "Capsules3D": "colors"}
_WHITE = 0xFFFFFFFF


def homing_visual_paths(tree: object, homing: Mapping[str, float | None]) -> dict[str, list[str]]:
    """joint -> the visual-geometry entity paths of its child link (what is ghosted until that joint is homed)."""
    paths: dict[str, list[str]] = {}
    for name in homing:
        joint = tree.get_joint_by_name(name)  # type: ignore[attr-defined]
        if joint is not None:
            paths[name] = [path.replace("\\", "") for path in tree.get_visual_geometry_paths(tree.get_joint_child(joint))]  # type: ignore[attr-defined]
    return paths


def _log_ghosted_geometry(stream: object, tree: object, homing: Mapping[str, float | None], origin: float) -> None:
    """The URDF as `log_urdf_to_recording` logs it, except each homing joint's child-link geometry: GHOST_RGBA from t = 0, its own
    colour from the moment the joint was homed, ghosted the whole run if it never was.

    WHY the geometry is re-logged at t = 0 instead of static (Rerun 0.40; bam_3d_status_grammar's mockup hit it): a component
    logged static shadows every temporal value of the same component, and the URDF's static mesh carries its albedo, so a later
    temporal albedo_factor never shows. The colour column is dropped from that chunk and logged on the timelines instead. Joints
    the run did not home (already homed before it) keep the static geometry and draw normal."""
    import pyarrow as pa
    import rerun as rr
    from rerun.chunk import Chunk

    from data_recorder.blueprint import GHOST_RGBA

    homed_at = {path: homing[joint] for joint, paths in homing_visual_paths(tree, homing).items() for path in paths}
    own_colour: dict[tuple[str, str], int] = {}
    t0_ns, wall0_ns = 0, int(round(origin * 1e9))
    for chunk in tree.stream(include_joint_transforms=True):  # type: ignore[attr-defined]
        batch = chunk.to_record_batch()
        archetypes = {name.split(":")[0] for name in batch.schema.names if ":" in name}
        coloured = [arch for arch in archetypes if arch in _COLOUR_FIELDS]
        if chunk.entity_path not in homed_at or not coloured:
            rr.send_chunks(chunk, recording=stream)
            continue
        keep = [index for index, field in enumerate(batch.schema)
                if field.name != "rerun.controls.RowId" and field.name not in {f"{arch}:{_COLOUR_FIELDS[arch]}" for arch in coloured}]
        for arch in coloured:
            column = f"{arch}:{_COLOUR_FIELDS[arch]}"
            values = batch.column(column).to_pylist() if column in batch.schema.names else [None]
            own_colour[(chunk.entity_path, arch)] = next((int(v[0]) for v in values if v), _WHITE)
        rows = batch.num_rows
        fields = [batch.schema.field(index) for index in keep] + [pa.field(schema.TIMELINE_T, pa.duration("ns")),
                                                                 pa.field(schema.TIMELINE_WALL, pa.timestamp("ns"))]
        columns = [batch.column(index) for index in keep] + [pa.array([t0_ns] * rows, pa.duration("ns")),
                                                            pa.array([wall0_ns] * rows, pa.timestamp("ns"))]
        metadata = {key: value for key, value in (batch.schema.metadata or {}).items() if key != b"rerun:id"}
        timed = pa.RecordBatch.from_arrays(columns, schema=pa.schema(fields, metadata=metadata))
        rr.send_chunks(Chunk.from_record_batch(timed, index=[schema.TIMELINE_T, schema.TIMELINE_WALL]), recording=stream)
    for (path, arch), colour in sorted(own_colour.items()):
        when = homed_at[path]
        for wall, rgba in ((origin, GHOST_RGBA), *(((when, colour),) if when is not None else ())):
            stream.set_time(schema.TIMELINE_T, duration=max(0.0, wall - origin))  # type: ignore[attr-defined]
            stream.set_time(schema.TIMELINE_WALL, timestamp=wall)  # type: ignore[attr-defined]
            stream.log(path, getattr(rr, arch).from_fields(**{_COLOUR_FIELDS[arch]: rgba}))  # type: ignore[attr-defined]
    # WHY: set_time is sticky, and a later record of the recorder's own without a wall must not inherit this one's
    stream.disable_timeline(schema.TIMELINE_WALL)  # type: ignore[attr-defined]


def _log_urdf(sink: object, run: rack_run.RackRun, urdf_path: Path, origin: float,
              homing: Mapping[str, float | None] | None = None) -> None:
    """The URDF's geometry once, then every mapped joint's transform at each of its measured rows. `homing` (joint -> the wall
    time it was homed, None for never): those joints' child links are ghosted until then (`_log_ghosted_geometry`)."""
    import rerun as rr

    stream = sink.stream  # type: ignore[attr-defined]
    # WHY flush first: Rerun 0.40's batcher deadlocks when ~tens of MB of mesh arrive while earlier scalar rows are still buffered
    # (reproduced: 5000 Scalars + log_urdf_to_recording hangs; with a flush between them it takes a second).
    stream.flush()
    tree = rr.urdf.UrdfTree.from_file_path(urdf_path, entity_path_prefix=URDF_ENTITY)
    if homing:
        _log_ghosted_geometry(stream, tree, homing, origin)
    else:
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
