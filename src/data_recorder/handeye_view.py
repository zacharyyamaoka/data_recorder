"""Is the hand-eye calibration right? One Rerun recording that shows it: the camera's image with the FK robot as a ghost over it, beside
a 3D view of the same robot with the camera's RGBD cloud in base_link.

    data-recorder handeye-view <run dir> [...] --joints <joints.json> [--pose latest.json] [-o out.rrd]

Per saved hand-eye capture (bam-hand-eye-capture/1 under `<run dir>/captures`), one step of the `capture` timeline:

- LEFT, `/devices/overhead_d435/image`: the colour frame (the capture's last, the one its depth belongs to), with
  `.../image/ghost`: the bam_fb_v2 visual meshes at that capture's joints, posed by `T_base_camera` and projected with the pose
  file's intrinsics, translucent (`GHOST_ALPHA`), and `.../image/markers`: every ArUco marker found in the frame (green) and where
  the FK + pose put its corners (magenta). Each is its own entity: its eye icon toggles it.
- RIGHT: the URDF at the same joints and, when the capture saved depth, the cloud at `/devices/overhead_d435/points/real`
  (`data_recorder.pointcloud`). A colour-only capture shows the ghost only and says so.
- TEXT: per capture and summarised, `/handeye/report` and `/handeye/summary`:
  - marker corners, detected vs predicted (px RMS, and mm across the line of sight at the marker's depth), each marker flagged
    "in the fit" when the pose's fit used it (#20, whose CAD mount is used here, not the fit's corrected one) or "independent";
  - ghost outline -> nearest image edge (Canny), px: a cheap all-arm check that clutter flatters (any edge near the outline counts),
    so it bounds, never proves;
  - cloud -> robot surface (mm, median / p95) and the claw's fitted offset (`pointcloud.compare`).

The pose is a parameter (`--pose`), the joints a file per pose (its joint offsets are baked in; `pointcloud.load_joints` refuses a
mismatch), so a v2 pose renders as a second recording beside v1 (`data-recorder view v1.rrd v2.rrd`).

Never opens a camera or any hardware: saved files only. Needs the `[overlay]` extra (opencv, moderngl on EGL, scipy).
"""

from __future__ import annotations

import json
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from data_recorder import pointcloud as pc
from data_recorder import schema
from data_recorder.overlay import (DEFAULT_TINT_RGB, Detector, Intrinsics, Renderer, Urdf, inverse, load_boards, load_urdf, project,
                                   transform_points)

CAMERA = pc.CAMERA
IMAGE_ENTITY = f"{schema.device_root(CAMERA)}/image"
GHOST_ENTITY = f"{IMAGE_ENTITY}/ghost"
MARKERS_ENTITY = f"{IMAGE_ENTITY}/markers"
REPORT_ENTITY = "/handeye/report"
SUMMARY_ENTITY = "/handeye/summary"
GHOST_ALPHA = 0.45
DETECTED_RGB, PREDICTED_RGB = (40, 220, 60), (230, 40, 200)
FIT_MARKERS_DEFAULT = (20,)  # the 02:19:17Z fit's markers_used (its fit_report.json); --fit-markers overrides
CANNY = (50, 150)


@dataclass
class Capture:
    path: Path
    run: str
    rgbd: pc.Rgbd
    q: dict[str, float]
    has_depth: bool


def find_captures(runs: Sequence[str | Path]) -> list[Path]:
    """Every bam-hand-eye-capture/1 JSON in `<run>/captures` (or `<run>` itself), in run order then stamp order."""
    out = []
    for run in runs:
        folder = Path(run) / "captures" if (Path(run) / "captures").is_dir() else Path(run)
        found = []
        for path in sorted(folder.glob("*.json")):
            try:
                document = json.loads(path.read_text())
            except ValueError:
                continue
            if isinstance(document, dict) and document.get("schema") == "bam-hand-eye-capture/1":
                found.append((document.get("stamp_utc", ""), path))
        if not found:
            raise FileNotFoundError(f"{folder}: no bam-hand-eye-capture/1 files")
        out += [path for _, path in sorted(found)]
    return out


def _run_name(path: Path) -> str:
    return path.parent.parent.name if path.parent.name == "captures" else path.parent.name


# ── the ghost and its checks ────────────────────────────────────────────────────────────────────────────


def ghost_rgba(render_rgb: np.ndarray, mask: np.ndarray, alpha: float = GHOST_ALPHA) -> np.ndarray:
    """The render as an RGBA overlay: `alpha` where the robot is, transparent elsewhere, its 1-px outline opaque."""
    import cv2

    rgba = np.zeros((*mask.shape, 4), np.uint8)
    rgba[..., :3] = render_rgb
    rgba[mask, 3] = int(round(alpha * 255))
    edge = mask & ~cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    rgba[edge, 3] = 255
    return rgba


def edge_offset(image_rgb: np.ndarray, mask: np.ndarray) -> dict:
    """Ghost outline pixels -> distance (px) to the nearest Canny edge of the real image: median / p95 over the outline."""
    import cv2

    if not mask.any():
        return {"n": 0}
    outline = mask & ~cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    edges = cv2.Canny(cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY), *CANNY)
    distance = cv2.distanceTransform((edges == 0).astype(np.uint8), cv2.DIST_L2, 5)
    values = distance[outline]
    return {"n": int(values.size), "median_px": float(np.median(values)), "p95_px": float(np.percentile(values, 95))}


def marker_corners_link(inventory: str | Path | None = None) -> dict[int, tuple[str, str, np.ndarray]]:
    """marker id -> (board, link, (4, 3) corners in the link frame) for every printed marker on the arm (marker_inventory.json)."""
    boards = load_boards() if inventory is None else load_boards(inventory)
    out = {}
    for board in boards.values():
        for marker_id, corners in board.corners_link().items():
            out[int(marker_id)] = (board.name, board.link, corners)
    return out


def marker_residuals(image_rgb: np.ndarray, markers: Mapping[int, tuple[str, str, np.ndarray]], urdf: Urdf, q: Mapping[str, float],
                     T_camera_base: np.ndarray, intr: Intrinsics, fit_markers: Sequence[int], detector: Detector) -> list[dict]:
    """Per detected marker on the arm: corners detected vs predicted by FK + pose (px RMS; mm = px x depth / fx, across the line of
    sight), and whether the pose's fit used it."""
    found = detector(image_rgb[..., ::-1].copy(), ids=list(markers))
    out = []
    for marker_id, detected in sorted(found.items()):
        board, link, corners = markers[marker_id]
        corners_cam = transform_points(T_camera_base @ urdf.link_pose(link, q, pc.BASE_FRAME), corners)
        predicted = project(corners_cam, intr)
        rms = float(np.sqrt(np.mean(np.sum((predicted - detected) ** 2, axis=1))))
        depth = float(np.mean(corners_cam[:, 2]))
        out.append({"id": marker_id, "board": board, "link": link, "in_fit": marker_id in fit_markers, "rms_px": rms,
                    "mm": rms * depth / intr.fx * 1000.0, "depth_m": depth, "detected": detected.tolist(), "predicted": predicted.tolist()})
    return out


# ── the report ──────────────────────────────────────────────────────────────────────────────────────────


def _fmt(value: float | None, digits: int = 1) -> str:
    return "n/a" if value is None else f"{value:.{digits}f}"


def describe_capture(entry: Mapping) -> str:
    lines = [f"**{entry['run']} / {entry['name']}** · {entry['stamp_utc']} · {'held out' if entry.get('held_out') else 'fit stop'}"
             f"{' (a fit stop of THIS pose)' if entry.get('in_pose_fit') else ''}", ""]
    markers = entry["markers"]
    if markers:
        lines += ["| marker | board · link | px RMS | mm | in the fit? |", "|---|---|---|---|---|"]
        lines += [f"| #{m['id']} | {m['board']} · {m['link']} | {m['rms_px']:.1f} | {m['mm']:.1f} | "
                  f"{'yes (residual)' if m['in_fit'] else 'no (independent)'} |" for m in markers]
    else:
        lines.append("no arm marker found in this frame")
    edge = entry["ghost_edge"]
    lines += ["", f"ghost outline → nearest image edge: median {_fmt(edge.get('median_px'))} px, p95 {_fmt(edge.get('p95_px'))} px "
              f"({edge['n']:,} outline px; arm links only)", ""]
    cloud = entry.get("cloud")
    if not entry.get("has_depth"):
        lines.append("**no depth saved in this capture: ghost only**")
    elif cloud is None:
        lines.append("depth saved; its cloud is shown, its error numbers were skipped (--no-cloud-metrics)")
    else:
        arm, claw = cloud["groups"]["arm"], cloud["groups"]["claw"]
        fit = claw.get("fit", {})
        lines.append(f"cloud → robot surface (within {cloud['radius_mm']:.0f} mm): arm median {_fmt(arm['point_to_mesh'].get('median_mm'))} / "
                     f"p95 {_fmt(arm['point_to_mesh'].get('p95_mm'))} mm; claw {_fmt(claw['point_to_mesh'].get('median_mm'))} / "
                     f"{_fmt(claw['point_to_mesh'].get('p95_mm'))} mm; claw fitted offset "
                     f"{_fmt(fit.get('distance_mm'))} mm ({_fmt(fit.get('across_weakest_mm'))} across its weakest axis)")
    return "\n".join(lines)


def summarise(entries: Sequence[Mapping], pose: Mapping, pose_path: Path) -> str:
    def stats(values: list[float]) -> str:
        return "n/a" if not values else f"median {np.median(values):.1f}, max {np.max(values):.1f} (n={len(values)})"

    lines = [f"**pose** {pose_path} · stamp {pose.get('stamp_utc')} · its own residual {pose.get('residual_mm', float('nan')):.2f} mm", "",
             "| run | captures (depth) | #20 px (in fit) | independent markers px / mm | ghost edge px | arm cloud mm | claw offset mm |",
             "|---|---|---|---|---|---|---|"]
    for run in dict.fromkeys(entry["run"] for entry in entries):
        group = [entry for entry in entries if entry["run"] == run]
        in_fit = [m["rms_px"] for entry in group for m in entry["markers"] if m["in_fit"]]
        independent = [m for entry in group for m in entry["markers"] if not m["in_fit"]]
        edges = [entry["ghost_edge"]["median_px"] for entry in group if entry["ghost_edge"].get("n")]
        clouds = [entry["cloud"] for entry in group if entry.get("cloud")]
        arm = [c["groups"]["arm"]["point_to_mesh"]["median_mm"] for c in clouds if c["groups"]["arm"]["point_to_mesh"].get("n")]
        claw = [c["groups"]["claw"]["fit"]["distance_mm"] for c in clouds if c["groups"]["claw"].get("fit", {}).get("offset_mm")]
        lines.append(f"| {run} | {len(group)} ({len(clouds)}) | {stats(in_fit)} | "
                     f"{stats([m['rms_px'] for m in independent])} px / {stats([m['mm'] for m in independent])} mm "
                     f"(ids {sorted({m['id'] for m in independent}) or '-'}) | {stats(edges)} | {stats(arm)} | {stats(claw)} |")
    lines += ["", "#20 is in the fit (camera AND its mount were fitted on it; the CAD mount is used here), so its number is a residual. "
              "The L2 strip markers (#8-19, #34-58) were not in the fit: they are the independent check, and they ride on the five-bar "
              "(J2 / C1 / passives), so they also test the joints. Ghost-edge distances are flattered by clutter. Cloud numbers are "
              "gated within the radius; see data_recorder/pointcloud.py for what each measures."]
    return "\n".join(lines)


# ── the recording ───────────────────────────────────────────────────────────────────────────────────────


def blueprint(pose_stamp: str, eye: Mapping | None = None) -> object:
    import rerun.blueprint as rrb

    image = rrb.Spatial2DView(origin=IMAGE_ENTITY, name=f"overhead D435 · FK ghost (pose {pose_stamp})",
                              overrides={GHOST_ENTITY: rrb.EntityBehavior(visible=True),
                                         MARKERS_ENTITY: rrb.EntityBehavior(visible=True)})
    scene = rrb.Spatial3DView(origin="/", name="robot + RGBD cloud (base_link)",
                              contents=["+ /robot/**", f"+ {pc.POINTS_ENTITY}", "- /robot/bam_fb_v2/collision_geometries/**"],
                              overrides={pc.POINTS_ENTITY: rrb.EntityBehavior(visible=True)},
                              eye_controls=rrb.EyeControls3D(**eye) if eye else None)
    text = rrb.Vertical(rrb.TextDocumentView(origin=REPORT_ENTITY, name="this capture"),
                        rrb.TextDocumentView(origin=SUMMARY_ENTITY, name="summary"), row_shares=[1, 1])
    # WHY the blueprint panel open: the ghost's, the markers' and the cloud's eye icons there are the toggles this view is for
    return rrb.Blueprint(rrb.Horizontal(image, scene, text, column_shares=[5, 4, 3]),
                         rrb.BlueprintPanel(state="expanded"), rrb.SelectionPanel(state="collapsed"),
                         rrb.TimePanel(state="expanded", timeline="capture"))


def build(runs: Sequence[str | Path], joints_path: str | Path, out: str | Path, *, pose_path: str | Path = pc.POSE,
          urdf_path: str | Path | None = None, fit_markers: Sequence[int] = FIT_MARKERS_DEFAULT, stride: int = 3,
          cloud_metrics: bool = True, progress=print) -> tuple[Path, list[dict]]:
    import cv2
    import rerun as rr

    from data_recorder.replay import find_urdf
    from data_recorder.sinks import FileSink

    pose_path = Path(pose_path)
    T_base_camera, intr, pose = pc.load_camera_pose(pose_path)
    T_camera_base = inverse(T_base_camera)
    joints = pc.load_joints(joints_path, pose)
    urdf_path = Path(urdf_path) if urdf_path else find_urdf()
    if urdf_path is None:
        raise FileNotFoundError("no bam_fb_v2 URDF found")
    urdf = load_urdf(urdf_path)
    fit_source = str(pose.get("source", ""))
    fit_folder = fit_source.split(" fit ", 1)[1].strip() if " fit " in fit_source else ""
    markers = marker_corners_link()
    detector = Detector(upscale=1)  # the arm's markers are 60-130 px across at 0.3-0.4 m in this 1920x1080 frame
    renderer = Renderer(urdf, list(urdf.visuals), intr, tint_rgb=DEFAULT_TINT_RGB)

    sink = FileSink(out)
    stream = sink.stream
    stream.send_recording_name(f"hand-eye view · pose {pose.get('stamp_utc')}")
    tree = rr.urdf.UrdfTree.from_file_path(urdf_path, entity_path_prefix="robot")
    stream.send_chunks(tree.stream().filter(content=["+ /**", "- /robot/bam_fb_v2/collision_geometries/**"]))
    stream.log("robot", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)  # the v2 export is hung: z up (SEAM.md)
    stream.log(pc.POINTS_ENTITY, rr.CoordinateFrame(pc.BASE_FRAME), static=True)

    entries: list[dict] = []
    eye = None
    for index, path in enumerate(find_captures(runs)):
        q = joints.get(str(path.resolve()))
        if q is None:
            raise KeyError(f"{joints_path} has no joints for {path}: regenerate it over this run (scripts/hand_eye_capture_joints.py)")
        document = json.loads(path.read_text())
        rgbd = pc.load_capture(path, require_depth=False)
        has_depth = bool(document.get("depth"))
        mine, theirs = (rgbd.intr.width, rgbd.intr.height, rgbd.intr.fx, rgbd.intr.fy, rgbd.intr.cx, rgbd.intr.cy), \
            (intr.width, intr.height, intr.fx, intr.fy, intr.cx, intr.cy)
        if not np.allclose(mine, theirs, atol=1e-3):
            raise ValueError(f"{path}: its intrinsics {mine} are not the pose's {theirs}")
        cam_T_links = {link: T_camera_base @ urdf.link_pose(link, q, pc.BASE_FRAME) for link in renderer.links}
        render_rgb, mask = renderer.render(cam_T_links)
        _, arm_mask = renderer.render({link: cam_T_links[link] for link in pc.ARM_LINKS if link in cam_T_links})
        entry = {"run": _run_name(path), "name": rgbd.name, "path": str(path), "stamp_utc": document.get("stamp_utc"),
                 "held_out": document.get("held_out"), "in_pose_fit": bool(fit_folder) and str(path.parent) == fit_folder,
                 "joints_rad": q, "has_depth": has_depth,
                 "markers": marker_residuals(rgbd.colour_rgb, markers, urdf, q, T_camera_base, intr, fit_markers, detector),
                 "ghost_edge": edge_offset(rgbd.colour_rgb, arm_mask)}
        cloud = None
        if has_depth and cloud_metrics:
            cloud, _, report = pc.evaluate(rgbd, T_base_camera, urdf, q, fit_groups=("claw",))
            entry["cloud"] = report
        elif has_depth:
            cloud = pc.cloud_in_base(rgbd, T_base_camera)
        entries.append(entry)
        if eye is None and has_depth:
            eye = pc.default_eye({"groups": {"claw": {"fk_origin_m": urdf.link_pose("moving_finger", q, pc.BASE_FRAME)[:3, 3].tolist()}}})

        stream.set_time("capture", sequence=index)
        stream.set_time(schema.TIMELINE_WALL, timestamp=rgbd.wall)
        ok, jpeg = cv2.imencode(".jpg", rgbd.colour_rgb[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
        stream.log(IMAGE_ENTITY, rr.EncodedImage(contents=jpeg.tobytes(), media_type="image/jpeg", draw_order=0.0))
        ok, png = cv2.imencode(".png", cv2.cvtColor(ghost_rgba(render_rgb, mask), cv2.COLOR_RGBA2BGRA))
        stream.log(GHOST_ENTITY, rr.EncodedImage(contents=png.tobytes(), media_type="image/png", draw_order=10.0))
        if entry["markers"]:
            labels = [f"#{m['id']}" for m in entry["markers"] for _ in range(4)]
            stream.log(f"{MARKERS_ENTITY}/detected", rr.Points2D(np.vstack([m["detected"] for m in entry["markers"]]), radii=3.0,
                                                              colors=DETECTED_RGB, labels=labels, show_labels=False, draw_order=20.0))
            stream.log(f"{MARKERS_ENTITY}/predicted", rr.Points2D(np.vstack([m["predicted"] for m in entry["markers"]]), radii=3.0,
                                                               colors=PREDICTED_RGB, labels=labels, show_labels=False, draw_order=21.0))
        else:
            stream.log(MARKERS_ENTITY, rr.Clear(recursive=True))
        for name, angle in q.items():
            joint = tree.get_joint_by_name(name)
            if joint is not None:
                # WHY clamp=False: the arm is drawn where the board says it is, not where the URDF's limits would like it.
                stream.log(f"robot/joint_transforms/{name}", joint.compute_transform(float(angle), clamp=False))
        if cloud is not None:
            thin = cloud.pixels[:, 0] % stride == 0
            thin &= cloud.pixels[:, 1] % stride == 0
            stream.log(pc.POINTS_ENTITY, rr.Points3D(cloud.points[thin], colors=cloud.rgb[thin], radii=0.0012))
        else:
            stream.log(pc.POINTS_ENTITY, rr.Clear(recursive=False))  # never the previous capture's cloud under this one's arm
        text = describe_capture(entry)
        stream.log(REPORT_ENTITY, rr.TextDocument(text, media_type="text/markdown"))
        stream.flush()
        progress(text + "\n")
    renderer.close()
    summary = summarise(entries, pose, pose_path)
    stream.log(SUMMARY_ENTITY, rr.TextDocument(summary, media_type="text/markdown"), static=True)
    stream.send_blueprint(blueprint(str(pose.get("stamp_utc")), eye))
    stream.flush()
    sink.close()
    progress(summary)
    for entry in entries:  # the 2D corner lists stay in the recording, not in the JSON summary
        for marker in entry["markers"]:
            marker.pop("detected"), marker.pop("predicted")
    return Path(out), entries
