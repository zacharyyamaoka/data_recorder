"""Own tests for data_recorder.pointcloud: depth -> cloud in base_link -> distance to the twin's mesh.

The oracle is synthetic and outside the code under test: a box of known size at a known pose over a known plane, its depth
ray-cast analytically (slab intersection, not the module's z-buffer), quantized like the D435 (16-bit PNG, 1 mm) and saved as a
bam-hand-eye-capture/1 folder, so the whole path from the files is exercised. The real-frame test skips when /archive is not here
and reports the measured error on the hand-eye captures taken AFTER the fit (02:19:17Z), which the fit never saw."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2", reason="needs the [overlay] extra")
pytest.importorskip("scipy", reason="needs the [overlay] extra")

from data_recorder import pointcloud as pc  # noqa: E402
from data_recorder.overlay import Intrinsics, axis_rotation, inverse, transform, transform_points  # noqa: E402

INTR = Intrinsics(640, 360, 480.0, 480.0, 319.5, 179.5, "synthetic")
# The real overhead pose's shape: looking down (-z of base_link), tilted ~14 deg, ~0.35 m over the box's top.
T_BASE_CAMERA = transform(np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]) @ axis_rotation(np.array([1.0, 0.0, 0.0]),
                                                                                                      math.radians(14.0)),
                          [-0.22, 0.03, -0.10])
BOX_SIZE = np.array([0.08, 0.05, 0.04])
T_BASE_BOX = transform(axis_rotation(np.array([0.0, 0.0, 1.0]), math.radians(30.0)), [-0.18, -0.02, -0.47])
PLANE_Z = -0.70  # the belt's top under the box

H = Path("/archive/datasets/bam_rig/calibration/hand_eye")
JOINTS = Path(__file__).parent / "data" / "hand_eye_1114_joints.json"
POST_FIT = [H / "run_021955" / "captures" / f"{name}.json" for name in ("h02", "s03", "s09", "s10")]
needs_archive = pytest.mark.skipif(not pc.POSE.exists() or not all(p.exists() for p in POST_FIT), reason="/archive is not here")


def box_triangles(size: np.ndarray, T: np.ndarray) -> np.ndarray:
    corners = np.array([[x, y, z] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]) * size
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    triangles = [[corners[a], corners[b], corners[c]] for a, b, c, d in faces] + [[corners[a], corners[c], corners[d]] for a, b, c, d in faces]
    return transform_points(T, np.asarray(triangles).reshape(-1, 3)).reshape(-1, 3, 3)


def raycast_depth(T_base_camera: np.ndarray = T_BASE_CAMERA, T_base_box: np.ndarray = T_BASE_BOX) -> np.ndarray:
    """Optical-frame z (m) per pixel: the box (slab method in its own frame), else the plane z = PLANE_Z, else 0."""
    u, v = np.meshgrid(np.arange(INTR.width), np.arange(INTR.height))
    rays = np.stack([(u - INTR.cx) / INTR.fx, (v - INTR.cy) / INTR.fy, np.ones_like(u, dtype=float)], axis=-1).reshape(-1, 3)
    origin, direction = T_base_camera[:3, 3], rays @ T_base_camera[:3, :3].T  # t along `direction` IS the optical z
    T_box_base = inverse(T_base_box)
    o, d = T_box_base[:3, :3] @ origin + T_box_base[:3, 3], direction @ T_box_base[:3, :3].T
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (-BOX_SIZE / 2 - o) / d, (BOX_SIZE / 2 - o) / d
    near, far = np.nanmax(np.minimum(t1, t2), axis=1), np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (near <= far) & (near > 0)
    plane = (PLANE_Z - origin[2]) / direction[:, 2]
    depth = np.where(hit, near, np.where(plane > 0, plane, 0.0))
    return depth.reshape(INTR.height, INTR.width)


def write_capture(folder: Path, depth_m: np.ndarray, name: str = "x01", with_depth: bool = True) -> Path:
    colour = np.full((INTR.height, INTR.width, 3), 128, np.uint8)
    cv2.imwrite(str(folder / f"{name}_0.png"), colour)
    document = {"schema": "bam-hand-eye-capture/1", "name": name, "stamp_utc": "2026-11-14T02:20:00Z", "images": [f"{name}_0.png"],
                "intrinsics": {"width": INTR.width, "height": INTR.height, "fx": INTR.fx, "fy": INTR.fy, "ppx": INTR.cx, "ppy": INTR.cy,
                               "model": "inverse_brown_conrady", "coeffs": [0.0] * 5}}
    if with_depth:
        cv2.imwrite(str(folder / f"{name}_depth.png"), np.round(depth_m / 0.001).astype(np.uint16))  # the D435's 1 mm units
        document["depth"] = {"image": f"{name}_depth.png", "scale_m": 0.001, "aligned_to": "color"}
    path = folder / f"{name}.json"
    path.write_text(json.dumps(document))
    return path


def box_mesh(T: np.ndarray = T_BASE_BOX) -> pc.Mesh:
    triangles = box_triangles(BOX_SIZE, T)
    return pc.Mesh(triangles, np.zeros(len(triangles), dtype=int), ("box",))


def run(tmp_path: Path, T_twin: np.ndarray = T_BASE_BOX, T_pose: np.ndarray = T_BASE_CAMERA) -> dict:
    rgbd = pc.load_capture(write_capture(tmp_path, raycast_depth()))
    cloud = pc.cloud_in_base(rgbd, T_pose, box=None)
    return pc.compare(cloud, box_mesh(T_twin), rgbd, T_pose, radius_m=0.03, groups={"box": ("box",)})


def test_cloud_lands_on_the_known_box(tmp_path):
    """The twin at the true pose: every error measure under 1 mm (the depth is quantized to 1 mm, so ~0.3 mm is the floor)."""
    box = run(tmp_path)["groups"]["box"]
    assert box["point_to_mesh"]["n"] > 2000
    assert box["point_to_mesh"]["median_mm"] < 0.5 and box["point_to_mesh"]["p95_mm"] < 1.0, box["point_to_mesh"]
    assert box["line_of_sight"]["median_mm"] < 1.0, box["line_of_sight"]
    assert box["line_of_sight"]["miss_fraction"] < 0.05  # only the z-buffer's silhouette cells can see past the edge
    assert box["fit"]["distance_mm"] < 1.0, box["fit"]
    assert box["centroid"]["distance_mm"] < 3.0, box["centroid"]  # density-matched, but a silhouette cell is all-or-nothing


@pytest.mark.parametrize("shift_mm", [(6.0, -4.0, 3.0), (-3.0, 5.0, -8.0)])
def test_fit_recovers_a_known_twin_offset_within_1_mm(tmp_path, shift_mm):
    """The twin drawn `shift_mm` off the real box: the fit says real = twin - shift, each axis within 1 mm, and the gated
    point-to-mesh median grows past 1 mm (the ruler can fail)."""
    shift = np.asarray(shift_mm) / 1000.0
    box = run(tmp_path, T_twin=transform(T_BASE_BOX[:3, :3], T_BASE_BOX[:3, 3] + shift))["groups"]["box"]
    np.testing.assert_allclose(box["fit"]["offset_mm"], -np.asarray(shift_mm), atol=1.0)
    assert box["point_to_mesh"]["median_mm"] > 1.0


def test_the_inverse_pose_does_not_land(tmp_path):
    """p_camera = T @ p_base read the wrong way round: the cloud misses the box (the convention is checked, never assumed)."""
    report = run(tmp_path, T_pose=inverse(T_BASE_CAMERA))
    assert report["near_points"] < 0.05 * run(tmp_path)["near_points"]


def test_closest_point_on_triangles_matches_brute_force():
    rng = np.random.default_rng(1)
    triangles, points = rng.normal(size=(200, 3, 3)), rng.normal(size=(200, 3)) * 2
    exact = np.linalg.norm(points - pc.closest_on_triangles(points, triangles[:, 0], triangles[:, 1], triangles[:, 2]), axis=1)
    s, t = np.meshgrid(np.linspace(0, 1, 201), np.linspace(0, 1, 201))
    s, t = s[s + t <= 1], t[s + t <= 1]
    for point, tri, distance in zip(points, triangles, exact):
        dense = tri[0] + s[:, None] * (tri[1] - tri[0]) + t[:, None] * (tri[2] - tri[0])
        brute = np.linalg.norm(dense - point, axis=1).min()
        assert distance <= brute + 1e-9 and brute - distance < 0.02 * np.linalg.norm(tri[1] - tri[0]) + 1e-3


def test_backprojection_inverts_the_pinhole():
    depth = raycast_depth()
    points, pixels = pc.backproject(depth.astype(np.float32), INTR)
    np.testing.assert_allclose(INTR.fx * points[:, 0] / points[:, 2] + INTR.cx, pixels[:, 0], atol=1e-6)
    np.testing.assert_allclose(INTR.fy * points[:, 1] / points[:, 2] + INTR.cy, pixels[:, 1], atol=1e-6)


def test_a_colour_only_capture_is_refused(tmp_path):
    with pytest.raises(ValueError, match="colour only"):
        pc.load_capture(write_capture(tmp_path, raycast_depth(), with_depth=False))


def test_a_pose_in_another_convention_is_refused(tmp_path):
    document = json.loads(pc.POSE.read_text()) if pc.POSE.exists() else {
        "schema": "bam-camera-pose/1", "frame": "base_link", "T_base_camera": np.eye(4).tolist(),
        "intrinsics": {"width": 1, "height": 1, "fx": 1, "fy": 1, "ppx": 0, "ppy": 0}}
    document["convention"] = "p_camera = T_camera_base @ p_base"
    (tmp_path / "pose.json").write_text(json.dumps(document))
    with pytest.raises(ValueError, match="convention"):
        pc.load_camera_pose(tmp_path / "pose.json")


# ── the real frames ─────────────────────────────────────────────────────────────────────────────────────

# WHY these bars (set by the builder after seeing h02 and s03, recorded here so a regression is visible; the dispatcher owns the
# acceptance call): the twin's own known error is 5-7 mm (overlay.py's #20 check, test_overlay.ORACLE_MEDIAN_PX), so the claw's
# fitted offset must sit under 7 mm; and a calibration that lands the cloud ON the arm puts half its nearby points within 3 mm
# of the mesh (the D435 at ~0.3-0.4 m is ~1-3 mm RMS on a good surface).
ARM_POINT_TO_MESH_MEDIAN_MM = 3.0
CLAW_FIT_MM = 7.0


@needs_archive
def test_real_cloud_lands_on_the_twin_after_the_fit(capsys):
    from data_recorder.overlay import load_urdf
    from data_recorder.replay import find_urdf

    urdf_path = find_urdf()
    if urdf_path is None:
        pytest.skip("the bam_fb_v2 bundle is not on this machine")
    T, _, _ = pc.load_camera_pose()
    joints, urdf = pc.load_joints(JOINTS, pc.load_camera_pose()[2]), load_urdf(urdf_path)
    failures = []
    for path in POST_FIT:
        rgbd = pc.load_capture(path)
        _, _, report = pc.evaluate(rgbd, T, urdf, joints[str(path.resolve())])
        with capsys.disabled():
            print("\n" + pc.describe(report))
        arm, claw = report["groups"]["arm"], report["groups"]["claw"]
        if arm["point_to_mesh"]["median_mm"] > ARM_POINT_TO_MESH_MEDIAN_MM:
            failures.append(f"{rgbd.name}: arm point-to-mesh median {arm['point_to_mesh']['median_mm']:.1f} mm")
        if claw["fit"]["offset_mm"] is None or claw["fit"]["distance_mm"] > CLAW_FIT_MM:
            failures.append(f"{rgbd.name}: claw fit {claw['fit'].get('distance_mm')} mm")
    assert not failures, failures
