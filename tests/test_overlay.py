"""Own tests for the sim-vs-real camera overlay (data_recorder.overlay): the marker geometry it is built on, its projection and
renderer, the composite, and the INDEPENDENT check on the recorded wrist A->B runs: marker #20 on the claw (hard_stop_3) detected
in the side D435's frames against where the L2-anchored twin puts it. The run tests skip when /archive is not on this machine."""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2", reason="needs the [overlay] extra")

from data_recorder import overlay  # noqa: E402

WRIST_AB = Path("/archive/datasets/bam_rig/rack_2026-11-13/wrist_ab")
BUNDLE_MARKERS = Path("/home/bam/.cache/cad2robot-build/bundles/09374d7/fixtures/cad2robot/bam_fb_v2/aruco_markers.json")
needs_archive = pytest.mark.skipif(not overlay.DEFAULT_INVENTORY.exists() or not WRIST_AB.exists(), reason="/archive is not here")

# WHY these limits (px in the side D435's 848x480 frame, fx 608 px, #20 at ~1.08 m: 1 px ~ 1.8 mm at the claw):
# - median 3 px ~ 5 mm: the largest robust (across the line of sight) l2 -> #20 error the 2026-11-13 ArUco check measured with
#   the OBSBOT (aruco_check/summary_1113.json, lateral 5.3 mm). An overlay worse than that cannot tell the twin's known error from
#   its own, which is the one thing it is for.
# - p95 5 px: + 2 px for a 15-px marker's corner noise and motion blur mid-move.
# Frozen: if the runs miss them, the test reports FAIL with the numbers; the limits are never moved to make it pass.
ORACLE_MEDIAN_PX = 3.0
ORACLE_P95_PX = 5.0
MIN_ORACLE_FRAMES = 10


def _quat_matrix(wxyz) -> np.ndarray:
    w, x, y, z = wxyz
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


@needs_archive
@pytest.mark.skipif(not BUNDLE_MARKERS.exists(), reason="the cad2robot bundle is not here")
def test_inventory_boards_match_the_bundles_own_markers():
    """marker_inventory.json's T_link_board read as OpenCV's CharucoBoard frame (single: the marker's centre frame) must put every
    corner where the bundle's aruco_markers.json puts it, in the same order: the frame convention is checked, never assumed."""
    bundle = {}
    for board in json.loads(BUNDLE_MARKERS.read_text())["markers"]:
        half = board["marker_m"] / 2.0
        square = np.array([[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]])
        for marker in board["single_markers_in_link"]["markers"]:
            T = overlay.transform(_quat_matrix(marker["quat_wxyz"]), marker["xyz_m"])
            bundle[marker["id"]] = (board["link"], overlay.transform_points(T, square))
    boards = overlay.load_boards()
    assert {"#8-19", "#20"} <= set(boards)
    for board in boards.values():
        for marker_id, corners in board.corners_link().items():
            link, expected = bundle[marker_id]
            assert link == board.link
            assert np.abs(corners - expected).max() < 1e-6, f"{board.name} #{marker_id}"


def test_intrinsics_scale_to_the_848x480_mode_and_refuse_another_aspect():
    full = overlay.Intrinsics(1920, 1080, 1367.85, 1367.81, 961.95, 531.22)
    scaled = full.scaled_to(848, 480)
    s = 480 / 1080
    assert scaled.fx == pytest.approx(1367.85 * s) and scaled.fy == pytest.approx(1367.81 * s)
    assert scaled.cx == pytest.approx((961.95 + 0.5) * s - 0.5 - (1920 * s - 848) / 2)
    assert scaled.cy == pytest.approx((531.22 + 0.5) * s - 0.5)
    with pytest.raises(ValueError, match="640x480"):
        full.scaled_to(640, 480)


def test_gl_projection_puts_points_where_opencv_does():
    intr = overlay.Intrinsics(848, 480, 607.9, 607.9, 424.6, 235.8)
    rng = np.random.default_rng(3)
    points = np.column_stack([rng.uniform(-0.4, 0.4, 50), rng.uniform(-0.3, 0.3, 50), rng.uniform(0.3, 3.0, 50)])
    clip = np.column_stack([points, np.ones(50)]) @ overlay.gl_projection(intr).T
    ndc = clip[:, :3] / clip[:, 3:]
    column = (ndc[:, 0] + 1) / 2 * intr.width - 0.5  # GL window x of a pixel centre is u + 0.5
    row = intr.height - (ndc[:, 1] + 1) / 2 * intr.height - 0.5  # read back flipped: row 0 at the top
    np.testing.assert_allclose(np.column_stack([column, row]), overlay.project(points, intr), atol=1e-9)
    assert np.all((ndc[:, 2] > -1) & (ndc[:, 2] < 1))


def _cube_stl(path: Path, half: float) -> None:
    corners = np.array([[x, y, z] for x in (-half, half) for y in (-half, half) for z in (-half, half)])
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4),
             (1, 5, 7), (1, 7, 3)]
    blob = bytearray(b"\0" * 80 + struct.pack("<I", len(faces)))
    for face in faces:
        blob += struct.pack("<3f", 0, 0, 0) + b"".join(struct.pack("<3f", *corners[i]) for i in face) + b"\0\0"
    path.write_bytes(bytes(blob))


def test_the_renderer_covers_exactly_the_projected_mesh(tmp_path: Path):
    """A 40 mm cube on a link below `l2`, posed 0.6 m in front of the camera: the rendered coverage spans the projected corners to
    a pixel, and the URDF's visual origin and mesh scale are applied (a mm STL scaled 0.001)."""
    pytest.importorskip("moderngl")
    _cube_stl(tmp_path / "cube.stl", 20.0)
    (tmp_path / "tiny.urdf").write_text("""<?xml version="1.0"?>
<robot name="tiny"><link name="l2"/><link name="w"><visual><origin xyz="0.01 0 0" rpy="0 0 0.3"/>
<geometry><mesh filename="cube.stl" scale="0.001 0.001 0.001"/></geometry></visual></link>
<joint name="revolute_11" type="revolute"><parent link="l2"/><child link="w"/><origin xyz="0 0 0.05"/><axis xyz="0 1 0"/>
<limit lower="-3" upper="3" effort="1" velocity="1"/></joint></robot>""")
    urdf = overlay.load_urdf(tmp_path / "tiny.urdf")
    assert urdf.descendants("l2") == ["w"]
    intr = overlay.Intrinsics(848, 480, 607.9, 607.9, 424.6, 235.8)
    try:
        renderer = overlay.Renderer(urdf, ["w"], intr, overlay.DEFAULT_TINT_RGB)
    except Exception as error:  # noqa: BLE001 - no EGL on this machine
        pytest.skip(f"no offscreen GL: {error}")
    try:
        T_cam_l2 = overlay.transform(overlay.rpy_matrix((0.2, -0.1, 0.4)), (0.03, -0.02, 0.55))
        T_cam_w = T_cam_l2 @ urdf.link_pose("w", {"revolute_11": 0.5}, "l2")
        rgb, mask = renderer.render({"w": T_cam_w})
    finally:
        renderer.close()
    visual = urdf.visuals["w"][0]
    corners = overlay.read_stl(visual.mesh).reshape(-1, 3) * visual.scale
    pixels = overlay.project(overlay.transform_points(T_cam_w @ visual.T_link_visual, corners), intr)
    # independent of GL: a convex solid covers exactly the pixels whose centre is inside its projected outline (the hull)
    hull = cv2.convexHull(pixels.astype(np.float32))
    rows, columns = np.mgrid[0:intr.height, 0:intr.width]
    near = (np.abs(columns - pixels[:, 0].mean()) < 80) & (np.abs(rows - pixels[:, 1].mean()) < 80)
    distance = np.full(mask.shape, -99.0)
    for r, c in zip(rows[near], columns[near]):
        distance[r, c] = cv2.pointPolygonTest(hull, (float(c), float(r)), True)
    assert mask.sum() > 500
    disagree = mask != (distance > 0)
    assert np.all(np.abs(distance[disagree]) < 0.05), f"{disagree.sum()} pixels off the outline by up to {np.abs(distance[disagree]).max():.2f} px"
    assert rgb[mask].max() > 0 and not rgb[~mask].any()


def test_composite_blends_only_where_the_robot_is():
    frame = np.full((4, 5, 3), 100, np.uint8)
    render = np.zeros((4, 5, 3), np.uint8)
    render[1:3, 1:4] = (200, 0, 50)  # RGB
    mask = render.any(axis=2)
    out = overlay.composite(frame, render, mask, alpha=0.5, outline=False)
    assert np.array_equal(out[~mask], frame[~mask])  # the background stays crisp: untouched pixels
    assert np.array_equal(out[2, 2], [75, 50, 150])  # BGR: 100/2 + (50, 0, 200)/2


def _wrist_check(run: str) -> dict:
    from data_recorder import replay

    folder = WRIST_AB / run
    angles, mp4, walls = replay.overlay_inputs(folder / "wrist_ab.json", folder / "videos", "side_d435")
    result = overlay.measure(angles, mp4, walls, replay.find_urdf())
    return result.summary


@needs_archive
@pytest.mark.parametrize("run", ["wrist_ab_194839", "wrist_ab_200342"])
def test_the_l2_anchored_twin_puts_the_claw_marker_where_the_camera_sees_it(run: str):
    summary = _wrist_check(run)
    anchor = summary["anchor"]
    check = summary["oracle"]["20"]["px"]
    print(json.dumps({"run": run, "anchor": {k: v for k, v in anchor.items() if k != "T_cam_link"}, "oracle_20": summary["oracle"]["20"]},
                     indent=1))
    # the anchor itself: one fixed cam_T_l2 explains every frame's strip markers (L2 rests on blocks)
    assert anchor["frames_solved"] >= 0.5 * summary["frames"]
    assert anchor["fixed_pose_reproj_px"]["median"] < 1.5
    # the independent check
    assert check["frames"] >= MIN_ORACLE_FRAMES, f"#20 seen in {check['frames']} frames"
    assert check["median"] <= ORACLE_MEDIAN_PX and check["p95"] <= ORACLE_P95_PX, (
        f"FAIL {run}: marker #20 is {check['median']:.2f} px (median) / {check['p95']:.2f} px (p95) from the L2-anchored twin's "
        f"prediction over {check['frames']} frames; limits {ORACLE_MEDIAN_PX} / {ORACLE_P95_PX} px")
    assert math.isfinite(anchor["reproj_px"]["median"])
