"""The overhead D435's depth as a point cloud in base_link, and how far it lands from the twin's forearm and claw.

    python -m data_recorder.pointcloud <capture.json> [...] --joints <joints.json> [--pose latest.json] [-o out.rrd] [--report out.json]

Per saved RGBD frame (a bam-hand-eye-capture/1 JSON: colour PNGs + a 16-bit depth PNG aligned to colour, its scale and intrinsics):

1. cloud: every depth pixel back-projected through the colour intrinsics into the camera's optical frame (x right, y down, z out of
   the lens), then `p_base = T_base_camera @ p_camera_optical` (bam-camera-pose/1), cropped to `WORKSPACE`.
2. twin: the bam_fb_v2 URDF's visual meshes of the forearm (l2), the wrist (hard_stop, hard_stop_2) and the claw (hard_stop_3,
   moving_finger), posed in base_link by this package's own FK at the frame's joint angles (`--joints`: URDF angles in rad, written
   by scripts/hand_eye_capture_joints.py with the hand-eye fit's own board -> URDF map and joint_offsets.json applied).
3. error, three ways, each honest about a different thing:
   - point-to-mesh: for cloud points within `radius_m` of the arm's mesh, the exact distance to the nearest triangle (median / p95);
     gated by the radius, so it says how tight the surfaces agree, never whether the arm was found;
   - line of sight: over the pixels the twin covers (a z-buffer of the mesh), measured depth minus the twin's depth. Signed, ungated
     but for a far bound, so a twin drawn beside the real arm shows up as pixels that see the belt behind it (`miss_fraction`);
   - claw centroid: the mean of the cloud points nearest the claw vs the mean of the claw's VISIBLE surface (the camera sees one
     side of it; the FK origin of a link is not a point on its surface, so it is reported beside, never compared).

WHY all three: one number hides the failure modes of the others. Occlusion (the wrist hides part of the claw; the claw hides the
belt) and the D435's depth noise (~2 % of range RMS for the stereo pair, more at edges, where aligned depth also smears "flying
pixels" between the arm and the belt) are reported, never filtered away: see `describe`.

Never opens a camera or any hardware: it reads saved files only. Needs the `[overlay]` extra (opencv for the PNGs, scipy for the
k-d tree).
"""

from __future__ import annotations

import argparse
import datetime
import json
import math
import os
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from data_recorder import schema
from data_recorder.overlay import Intrinsics, Urdf, inverse, load_urdf, read_stl, transform_points

POSE = Path("/archive/datasets/bam_rig/calibration/hand_eye/d435_042222070792/latest.json")
CAMERA = "overhead_d435"
POINTS_ENTITY = f"{schema.device_root(CAMERA)}/points/real"
BASE_FRAME = "base_link"  # the URDF's root link, i.e. the frame rerun.urdf's transforms hang off

LINK_GROUPS = {"forearm": ("l2",), "wrist": ("hard_stop", "hard_stop_2"), "claw": ("hard_stop_3", "moving_finger")}
ARM_LINKS = tuple(link for links in LINK_GROUPS.values() for link in links)

# base_link metres: the belt's top sits at z ~ -0.70 under this camera; the floor (z ~ -1.4) and the room past the rails are cut.
WORKSPACE = ((-0.65, -0.45, -0.78), (0.35, 0.30, 0.10))
RADIUS_M = 0.03  # point-to-mesh gate: 30 mm, past the twin's known 5-7 mm error, short of the belt under a raised claw
FAR_M = 0.10  # line of sight: a pixel whose measured depth is this much past the twin's sees something behind it (a miss)
SAMPLE_M = 0.001  # surface samples for the nearest-triangle search (every triangle also gets its centroid)
ZBUFFER_STRIDE = 4  # the twin's z-buffer at 1/4 resolution: ~1 mm pixels at 0.3 m, wider than SAMPLE_M, so the splat has no holes
VISIBLE_M = 0.002  # a surface sample is visible when it is within this of its z-buffer pixel's nearest depth


# ── the frame ───────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Rgbd:
    """One saved colour frame and the depth aligned to it. `depth_m` is NaN where the D435 gave no return (a stored 0)."""

    name: str
    colour_rgb: np.ndarray  # (H, W, 3) uint8
    depth_m: np.ndarray  # (H, W) float32
    intr: Intrinsics
    wall: float  # unix seconds
    source: Path


def _intrinsics(document: Mapping, source: str) -> Intrinsics:
    coeffs = np.asarray(document.get("coeffs", [0.0] * 5), dtype=float)
    if np.any(np.abs(coeffs) > 1e-9):
        raise ValueError(f"{source}: non-zero distortion {coeffs.tolist()} ({document.get('model')}) is not modelled here")
    return Intrinsics(int(document["width"]), int(document["height"]), float(document["fx"]), float(document["fy"]),
                      float(document["ppx"]), float(document["ppy"]), source)


def _utc(stamp: str) -> float:
    return datetime.datetime.fromisoformat(stamp.replace("Z", "+00:00")).timestamp()


def load_capture(path: str | Path, require_depth: bool = True) -> Rgbd:
    """A bam-hand-eye-capture/1 JSON. The colour is the LAST image: the capture states its depth is "the last colour frame's".
    Without `require_depth`, a colour-only capture loads with `depth_m` all NaN (no returns)."""
    import cv2

    path = Path(path)
    document = json.loads(path.read_text())
    if document.get("schema") != "bam-hand-eye-capture/1":
        raise ValueError(f"{path}: not a bam-hand-eye-capture/1 file")
    depth = document.get("depth")
    if not depth and not require_depth:
        intr = _intrinsics(document["intrinsics"], f"{path.name} intrinsics")
        colour = cv2.imread(str(path.parent / document["images"][-1]), cv2.IMREAD_COLOR)
        if colour is None or colour.shape[:2] != (intr.height, intr.width):
            raise ValueError(f"{document['images'][-1]}: missing or not {intr.width}x{intr.height}")
        return Rgbd(document["name"], np.ascontiguousarray(colour[..., ::-1]), np.full((intr.height, intr.width), np.nan, np.float32),
                    intr, _utc(document["stamp_utc"]), path)
    if not depth:
        raise ValueError(f"{path}: this capture saved no depth (colour only)")
    if depth.get("aligned_to") != "color":
        raise ValueError(f"{path}: depth aligned to {depth.get('aligned_to')!r}; only depth aligned to colour is read here")
    intr = _intrinsics(document["intrinsics"], f"{path.name} intrinsics")
    raw = cv2.imread(str(path.parent / depth["image"]), cv2.IMREAD_UNCHANGED)
    if raw is None or raw.dtype != np.uint16:
        raise ValueError(f"{path.parent / depth['image']}: not a 16-bit depth PNG")
    if raw.shape != (intr.height, intr.width):
        raise ValueError(f"{depth['image']}: {raw.shape[1]}x{raw.shape[0]} is not the colour's {intr.width}x{intr.height}")
    depth_m = raw.astype(np.float32) * np.float32(depth["scale_m"])
    depth_m[raw == 0] = np.nan
    colour = cv2.imread(str(path.parent / document["images"][-1]), cv2.IMREAD_COLOR)
    if colour is None or colour.shape[:2] != raw.shape:
        raise ValueError(f"{document['images'][-1]}: missing or not {intr.width}x{intr.height}")
    return Rgbd(document["name"], np.ascontiguousarray(colour[..., ::-1]), depth_m, intr, _utc(document["stamp_utc"]), path)


def load_camera_pose(path: str | Path = POSE) -> tuple[np.ndarray, Intrinsics, dict]:
    """(T_base_camera, its intrinsics, the document) from a bam-camera-pose/1 file; refuses another convention or frame."""
    path = Path(path)
    document = json.loads(path.read_text())
    if document.get("schema") != "bam-camera-pose/1":
        raise ValueError(f"{path}: not a bam-camera-pose/1 file")
    if document.get("convention") != "p_base = T_base_camera @ p_camera_optical" or document.get("frame") != BASE_FRAME:
        raise ValueError(f"{path}: convention {document.get('convention')!r} in {document.get('frame')!r} is not the one read here")
    T = np.asarray(document["T_base_camera"], dtype=float)
    if T.shape != (4, 4) or not np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-6):
        raise ValueError(f"{path}: T_base_camera is not a rigid transform")
    return T, _intrinsics(document["intrinsics"], f"{path.name} intrinsics"), document


def load_joints(path: str | Path, pose: Mapping | None = None) -> dict[str, dict[str, float]]:
    """bam-capture-joints/1 -> capture JSON path (str, resolved) -> URDF joint angles (rad). Keyed by path: stop names repeat across runs.

    With `pose` (a bam-camera-pose/1 document), a joints file whose offsets belong to another pose is refused: the joints carry that
    pose's joint_offsets.json, so a v2 pose needs its own joints file (scripts/hand_eye_capture_joints.py --offsets)."""
    document = json.loads(Path(path).read_text())
    if document.get("schema") != "bam-capture-joints/1":
        raise ValueError(f"{path}: not a bam-capture-joints/1 file")
    stamp = document.get("camera_pose_stamp_utc") or document.get("offsets", {}).get("camera_pose_stamp_utc")
    if pose is not None and stamp != pose.get("stamp_utc"):
        raise ValueError(f"{path}: its joint offsets are for the pose of {stamp}, not {pose.get('stamp_utc')}: regenerate the joints "
                         "with that pose's joint_offsets.json")
    return {str(Path(key).resolve()): {joint: float(value) for joint, value in entry["q_rad"].items()}
            for key, entry in document["captures"].items()}


# ── the cloud ───────────────────────────────────────────────────────────────────────────────────────────


def backproject(depth_m: np.ndarray, intr: Intrinsics, stride: int = 1) -> tuple[np.ndarray, np.ndarray]:
    """(N, 3) points in the optical frame and their (N, 2) integer pixels (u, v), for every finite depth on a `stride` grid."""
    grid = depth_m[::stride, ::stride]
    v, u = np.nonzero(np.isfinite(grid) & (grid > 0))
    z = grid[v, u].astype(float)
    u, v = u * stride, v * stride
    points = np.stack([(u - intr.cx) / intr.fx * z, (v - intr.cy) / intr.fy * z, z], axis=1)
    return points, np.stack([u, v], axis=1)


def in_box(points: np.ndarray, box: tuple[Sequence[float], Sequence[float]] = WORKSPACE) -> np.ndarray:
    lo, hi = np.asarray(box[0], dtype=float), np.asarray(box[1], dtype=float)
    return np.all((points >= lo) & (points <= hi), axis=1)


@dataclass(frozen=True)
class Cloud:
    points: np.ndarray  # (N, 3) base_link
    rgb: np.ndarray  # (N, 3) uint8
    pixels: np.ndarray  # (N, 2) int (u, v)


def cloud_in_base(rgbd: Rgbd, T_base_camera: np.ndarray, stride: int = 1,
                  box: tuple[Sequence[float], Sequence[float]] | None = WORKSPACE) -> Cloud:
    points, pixels = backproject(rgbd.depth_m, rgbd.intr, stride)
    base = transform_points(T_base_camera, points)
    keep = in_box(base, box) if box is not None else np.ones(len(base), dtype=bool)
    pixels = pixels[keep]
    return Cloud(base[keep], rgbd.colour_rgb[pixels[:, 1], pixels[:, 0]], pixels)


# ── the twin's surface ──────────────────────────────────────────────────────────────────────────────────


@dataclass
class Mesh:
    """Triangles (M, 3, 3) in base_link and the index into `links` of each one's link."""

    triangles: np.ndarray
    link_index: np.ndarray
    links: tuple[str, ...]
    _samples: tuple[np.ndarray, np.ndarray] | None = field(default=None, repr=False)
    _tree: object | None = field(default=None, repr=False)

    def in_group(self, group: Sequence[str]) -> np.ndarray:
        return np.isin(self.link_index, [self.links.index(link) for link in group if link in self.links])

    def samples(self, spacing_m: float = SAMPLE_M) -> tuple[np.ndarray, np.ndarray]:
        """(K, 3) points on the surface and the triangle each lies on: every triangle's centroid, plus area-weighted extras so that
        no patch of surface is more than ~`spacing_m` from a sample. Deterministic (a fixed seed)."""
        if self._samples is None:
            a, b, c = self.triangles[:, 0], self.triangles[:, 1], self.triangles[:, 2]
            area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
            extra = np.floor(area / spacing_m**2).astype(int)
            owner = np.concatenate([np.arange(len(area)), np.repeat(np.arange(len(area)), extra)])
            rng = np.random.default_rng(0)
            r1, r2 = rng.random(len(owner) - len(area)), rng.random(len(owner) - len(area))
            flip = r1 + r2 > 1.0
            r1[flip], r2[flip] = 1.0 - r1[flip], 1.0 - r2[flip]
            weights = np.concatenate([np.full((len(area), 2), 1.0 / 3.0), np.stack([r1, r2], axis=1)])
            tri = self.triangles[owner]
            points = tri[:, 0] + weights[:, :1] * (tri[:, 1] - tri[:, 0]) + weights[:, 1:] * (tri[:, 2] - tri[:, 0])
            self._samples = (points, owner)
        return self._samples

    def nearest(self, points: np.ndarray, k: int = 8) -> tuple[np.ndarray, np.ndarray]:
        """(distance m, triangle index) of each point's nearest triangle: the triangles of its `k` nearest surface samples, measured
        exactly (point-to-triangle), so the sampling only finds candidates and never sets the distance."""
        from scipy.spatial import cKDTree

        samples, owner = self.samples()
        if self._tree is None:
            self._tree = cKDTree(samples)
        points = np.asarray(points, dtype=float)
        if not len(points):
            return np.zeros(0), np.zeros(0, dtype=int)
        _, index = self._tree.query(points, k=k)  # type: ignore[attr-defined]
        candidates = owner[np.atleast_2d(index.reshape(len(points), -1))]
        distance = np.full(candidates.shape, np.inf)
        for column in range(candidates.shape[1]):
            tri = self.triangles[candidates[:, column]]
            distance[:, column] = np.linalg.norm(points - closest_on_triangles(points, tri[:, 0], tri[:, 1], tri[:, 2]), axis=1)
        best = np.argmin(distance, axis=1)
        rows = np.arange(len(points))
        return distance[rows, best], candidates[rows, best]


def closest_on_triangles(p: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray) -> np.ndarray:
    """Row-wise closest point to p on triangle (a, b, c) (Ericson, Real-Time Collision Detection 5.1.5), vectorized."""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
    bp = p - b
    d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
    cp = p - c
    d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    with np.errstate(divide="ignore", invalid="ignore"):
        denom = va + vb + vc
        v, w = vb / denom, vc / denom
        out = a + ab * v[:, None] + ac * w[:, None]  # inside the face
        t_bc = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        t_ab, t_ac = d1 / (d1 - d3), d2 / (d2 - d6)
    regions = [  # later entries win, in Ericson's order reversed so the vertex cases override the edges they sit on
        (va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0), b + (c - b) * t_bc[:, None],
        (vb <= 0) & (d2 >= 0) & (d6 <= 0), a + ac * t_ac[:, None],
        (vc <= 0) & (d1 >= 0) & (d3 <= 0), a + ab * t_ab[:, None],
        (d6 >= 0) & (d5 <= d6), c,
        (d3 >= 0) & (d4 <= d3), b,
        (d1 <= 0) & (d2 <= 0), a,
    ]
    for mask, value in zip(regions[::2], regions[1::2]):
        out = np.where(mask[:, None], value, out)
    degenerate = ~np.isfinite(out).all(axis=1)
    if degenerate.any():  # a zero-area triangle: its nearest vertex
        stack = np.stack([a[degenerate], b[degenerate], c[degenerate]], axis=1)
        nearest = np.argmin(np.linalg.norm(stack - p[degenerate][:, None], axis=2), axis=1)
        out[degenerate] = stack[np.arange(len(nearest)), nearest]
    return out


def arm_mesh(urdf: Urdf, q: Mapping[str, float], links: Sequence[str] = ARM_LINKS, base: str = BASE_FRAME) -> Mesh:
    """The links' visual meshes posed by FK at `q` (a moving joint missing from `q` is an error)."""
    parts, owners = [], []
    for index, link in enumerate(links):
        T_base_link = urdf.link_pose(link, q, base)
        for visual in urdf.visuals.get(link, []):
            triangles = read_stl(visual.mesh).reshape(-1, 3).astype(float) * visual.scale
            parts.append(transform_points(T_base_link @ visual.T_link_visual, triangles).reshape(-1, 3, 3))
            owners.append(np.full(len(parts[-1]), index))
    if not parts:
        raise ValueError(f"{urdf.path.name}: none of {list(links)} has a visual mesh")
    return Mesh(np.concatenate(parts), np.concatenate(owners), tuple(links))


# ── the comparison ──────────────────────────────────────────────────────────────────────────────────────


def zbuffer(points_cam: np.ndarray, intr: Intrinsics, stride: int = ZBUFFER_STRIDE) -> tuple[np.ndarray, np.ndarray]:
    """The nearest depth per `stride`-pixel cell of points splatted into the camera ((H/stride, W/stride), inf where empty), and each
    point's cell as a flat index (-1 off the image or behind the camera)."""
    height, width = math.ceil(intr.height / stride), math.ceil(intr.width / stride)
    z = points_cam[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        # cell (i, j) is centred on pixel (i * stride, j * stride): the pixel `depth_m[::stride, ::stride]` reads
        u = np.floor((intr.fx * points_cam[:, 0] / z + intr.cx) / stride + 0.5).astype(np.int64)
        v = np.floor((intr.fy * points_cam[:, 1] / z + intr.cy) / stride + 0.5).astype(np.int64)
    inside = (z > 0) & (u >= 0) & (u < width) & (v >= 0) & (v < height)
    cell = np.where(inside, v * width + u, -1)
    depth = np.full(height * width, np.inf)
    np.minimum.at(depth, cell[inside], z[inside])
    return depth.reshape(height, width), cell


def _stats(values: np.ndarray) -> dict:
    values = np.asarray(values, dtype=float)
    if not len(values):
        return {"n": 0}
    return {"n": int(len(values)), "median_mm": float(np.median(values) * 1000), "p95_mm": float(np.percentile(values, 95) * 1000),
            "mean_mm": float(np.mean(values) * 1000)}


def fit_offset(points: np.ndarray, mesh: Mesh, links: Sequence[str], *, radius_m: float = RADIUS_M, iterations: int = 10,
               huber_m: float = 0.003, min_gate_m: float = 0.008) -> dict:
    """The translation t (base_link) that puts the twin's `links` onto the cloud, real ~ twin + t: point-to-plane least squares on
    the points whose nearest triangle is one of `links`, the gate shrinking from `radius_m` to `min_gate_m`, Huber-weighted.

    WHY translation only: it is the claw's "where is it" in mm, and a few thousand points on a small part pin three numbers far
    better than six. `information_mm` is the square root of the normal matrix's eigenvalues per point: a direction the visible
    surface does not constrain (no face looking along it) has a small value, and its component of t is not measured."""
    members = [mesh.links.index(link) for link in links if link in mesh.links]
    t = np.zeros(3)
    A = np.zeros((3, 3))
    used = 0
    for iteration in range(iterations):
        gate = max(radius_m * 0.6**iteration, min_gate_m)
        shifted = points - t
        lo = mesh.triangles[mesh.in_group(links)].reshape(-1, 3).min(axis=0) - gate
        hi = mesh.triangles[mesh.in_group(links)].reshape(-1, 3).max(axis=0) + gate
        candidates = np.flatnonzero(in_box(shifted, (lo, hi)))
        distance, triangle = mesh.nearest(shifted[candidates])
        keep = (distance <= gate) & np.isin(mesh.link_index[triangle], members)
        if keep.sum() < 10:
            return {"n": int(keep.sum()), "offset_mm": None}
        p, tri = shifted[candidates[keep]], mesh.triangles[triangle[keep]]
        normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
        residual = np.einsum("ij,ij->i", normal, p - closest_on_triangles(p, tri[:, 0], tri[:, 1], tri[:, 2]))
        weight = np.minimum(1.0, huber_m / np.maximum(np.abs(residual), 1e-12))
        A = (normal * weight[:, None]).T @ normal
        step = np.linalg.solve(A + 1e-9 * np.eye(3), (normal * (weight * residual)[:, None]).sum(axis=0))
        t, used = t + step, len(p)
        if np.linalg.norm(step) < 1e-5 and gate == min_gate_m:
            break
    eigenvalues, eigenvectors = np.linalg.eigh(A / max(used, 1))
    weakest = eigenvectors[:, 0]
    return {"n": used, "offset_mm": (t * 1000).tolist(), "distance_mm": float(np.linalg.norm(t) * 1000),
            "information": {"eigenvalues_per_point": eigenvalues.tolist(), "directions": eigenvectors.T.tolist()},
            # a long part (the forearm) seen from above barely constrains t along its length: that share is reported apart
            "weakest_direction": weakest.tolist(), "along_weakest_mm": float(weakest @ t * 1000),
            "across_weakest_mm": float(np.linalg.norm(t - weakest * (weakest @ t)) * 1000)}


def compare(cloud: Cloud, mesh: Mesh, rgbd: Rgbd, T_base_camera: np.ndarray, *, radius_m: float = RADIUS_M, far_m: float = FAR_M,
            stride: int = ZBUFFER_STRIDE, groups: Mapping[str, Sequence[str]] | None = None,
            fit_groups: Sequence[str] | None = None) -> dict:
    """The three error measures (module docstring) for one frame, per link group (default `LINK_GROUPS` and "arm", all of them)."""
    groups = dict(groups) if groups is not None else {**LINK_GROUPS, "arm": ARM_LINKS}
    T_camera_base = inverse(T_base_camera)
    # point-to-mesh, gated by the radius: a cheap box around the mesh first, then the exact nearest triangle
    lo, hi = mesh.triangles.reshape(-1, 3).min(axis=0) - radius_m, mesh.triangles.reshape(-1, 3).max(axis=0) + radius_m
    near_box = np.flatnonzero(in_box(cloud.points, (lo, hi)))
    distance, triangle = mesh.nearest(cloud.points[near_box])
    gated = distance <= radius_m
    near_index, near_distance, near_link = near_box[gated], distance[gated], mesh.link_index[triangle[gated]]

    # line of sight: the twin's z-buffer against the measured depth in the same cells (both at `stride`)
    samples, owner = mesh.samples()
    samples_cam = transform_points(T_camera_base, samples)
    twin_depth, cell = zbuffer(samples_cam, rgbd.intr, stride)
    measured = rgbd.depth_m[::stride, ::stride][: twin_depth.shape[0], : twin_depth.shape[1]].astype(float)
    # WHY the silhouette's cells are dropped: a cell counts as covered when any sample lands in its stride x stride footprint, but
    # the measured depth is read at its centre pixel, which on the twin's outline can sit just off the part (10 % false misses on
    # the synthetic box). Only cells whose four neighbours are covered too are compared.
    filled = np.isfinite(twin_depth)
    covered = filled.copy()
    covered[1:-1, 1:-1] &= filled[:-2, 1:-1] & filled[2:, 1:-1] & filled[1:-1, :-2] & filled[1:-1, 2:]
    covered[[0, -1], :], covered[:, [0, -1]] = False, False
    visible = np.zeros(len(samples), dtype=bool)
    ok = cell >= 0
    visible[ok] = samples_cam[ok, 2] <= twin_depth.ravel()[cell[ok]] + VISIBLE_M
    # the twin as the camera would sample it: one point per covered cell, its z-buffer depth on the cell's centre ray
    rows, cols = np.indices(twin_depth.shape)
    with np.errstate(invalid="ignore"):
        twin_cells_cam = np.stack([(cols * stride - rgbd.intr.cx) / rgbd.intr.fx * twin_depth,
                                   (rows * stride - rgbd.intr.cy) / rgbd.intr.fy * twin_depth, twin_depth], axis=-1).reshape(-1, 3)
    twin_cells = transform_points(T_base_camera, np.where(np.isfinite(twin_cells_cam), twin_cells_cam, 0.0))
    on_grid = np.all(cloud.pixels[near_index] % stride == 0, axis=1)  # the cloud at the same density: one point per cell

    entries: dict[str, dict] = {}
    for group, links in groups.items():
        members = [mesh.links.index(link) for link in links if link in mesh.links]
        in_group = np.isin(near_link, members)
        sample_in_group = np.isin(mesh.link_index[owner], members)
        entry: dict = {"links": list(links), "point_to_mesh": _stats(near_distance[in_group])}
        cell_group = np.zeros(twin_depth.size, dtype=bool)
        cell_group[cell[ok & visible & sample_in_group]] = True
        cell_group = cell_group.reshape(twin_depth.shape)
        outline_too, cell_group = cell_group & filled, cell_group & covered
        sight = (measured - twin_depth)[cell_group & np.isfinite(measured)]
        entry["line_of_sight"] = {**_stats(np.abs(sight[sight < far_m])),
                                  "signed_median_mm": float(np.median(sight[sight < far_m]) * 1000) if (sight < far_m).any() else None,
                                  "cells": int(cell_group.sum()), "no_return": int((cell_group & ~np.isfinite(measured)).sum()),
                                  "miss_fraction": float((sight >= far_m).mean()) if len(sight) else None}
        # centroids at matched density (one point per cell on both sides; area-uniform mesh samples would over-weight faces the
        # camera sees edge-on): the cloud's cells nearest this group within the gate vs the twin's cells this group shows
        # the twin where depth returned, its outline kept: the cloud's side has its outline too
        real_cells, twin_seen = in_group & on_grid, (outline_too & np.isfinite(measured)).ravel()
        if real_cells.any() and twin_seen.any():
            real = cloud.points[near_index[real_cells]].mean(axis=0)
            twin = twin_cells[twin_seen].mean(axis=0)
            entry["centroid"] = {"cloud_m": real.tolist(), "twin_m": twin.tolist(), "offset_mm": ((real - twin) * 1000).tolist(),
                                 "distance_mm": float(np.linalg.norm(real - twin) * 1000), "cloud_cells": int(real_cells.sum()),
                                 "twin_cells": int(twin_seen.sum())}
        if fit_groups is None or group in fit_groups:  # the fit is most of the time: a caller in a hurry names the groups it needs
            entry["fit"] = fit_offset(cloud.points[near_index], mesh, links, radius_m=radius_m)
        entries[group] = entry
    return {"frame": rgbd.name, "cloud_points": int(len(cloud.points)), "near_points": int(len(near_index)),
            "radius_mm": radius_m * 1000, "far_mm": far_m * 1000, "zbuffer_stride": stride, "groups": entries}


def evaluate(rgbd: Rgbd, T_base_camera: np.ndarray, urdf: Urdf, q: Mapping[str, float], *, stride: int = 1,
             box: tuple[Sequence[float], Sequence[float]] | None = WORKSPACE, **options) -> tuple[Cloud, Mesh, dict]:
    """One frame end to end: its cloud in base_link, the twin's mesh at `q`, and `compare`'s report plus each group's FK origin
    (its last link's frame, base_link)."""
    cloud = cloud_in_base(rgbd, T_base_camera, stride, box)
    mesh = arm_mesh(urdf, q)
    report = compare(cloud, mesh, rgbd, T_base_camera, **options)
    report.update(wall=rgbd.wall, source=str(rgbd.source), joints_rad=dict(q))
    for group, links in LINK_GROUPS.items():
        report["groups"][group]["fk_origin_m"] = urdf.link_pose(links[-1], q, BASE_FRAME)[:3, 3].tolist()
    return cloud, mesh, report


# ── the recording ───────────────────────────────────────────────────────────────────────────────────────


def blueprint(eye: Mapping | None = None) -> object:
    """One 3D view of the arm and the cloud in base_link, the cloud's eye icon on (toggle it there), and each frame's numbers.

    WHY the collision geometries are excluded, not just hidden: they are tens of MB of boxes and stop meshes that bury the visual
    meshes and stall the web viewer; this recording is about where the visual surface is."""
    import rerun.blueprint as rrb

    view = rrb.Spatial3DView(origin="/", name="overhead D435 cloud on the twin (base_link)",
                             contents=["+ /robot/**", f"+ {schema.device_root(CAMERA)}/**", "- /robot/bam_fb_v2/collision_geometries/**"],
                             overrides={POINTS_ENTITY: rrb.EntityBehavior(visible=True, interactive=True)},
                             eye_controls=rrb.EyeControls3D(**eye) if eye else None)
    # WHY the blueprint panel open: the cloud's eye icon there is the toggle this recording is for (on -> off -> on over the arm)
    return rrb.Blueprint(rrb.Horizontal(view, rrb.TextDocumentView(origin=f"{schema.device_root(CAMERA)}/points/report", name="error"),
                                        column_shares=[3, 1]),
                         rrb.BlueprintPanel(state="expanded"), rrb.SelectionPanel(state="collapsed"), rrb.TimePanel(state="collapsed"))


EYE_OFFSET_M = (0.12, 0.30, 0.38)  # from the claw: above and beside it, near the overhead camera's side, so the cloud (top-down) is not hidden under the mesh


def default_eye(report: Mapping) -> dict:
    """The 3D view's starting eye: looking at the first frame's claw (its FK origin) from `EYE_OFFSET_M`, z up."""
    target = np.asarray(report["groups"]["claw"]["fk_origin_m"], dtype=float)
    return {"kind": "Orbital", "position": (target + EYE_OFFSET_M).tolist(), "look_target": target.tolist(), "eye_up": [0.0, 0.0, 1.0]}


def write_recording(out: str | Path, frames: Sequence[tuple[Rgbd, Cloud, Mapping[str, float], dict]], urdf_path: str | Path, *,
                    collision: bool = False, eye: Mapping | None = None, point_radius_m: float = 0.0012) -> Path:
    """One .rrd (published atomically): the URDF, then per frame (timeline `capture`, plus `wall`) its joints, its cloud at
    `POINTS_ENTITY` in base_link coloured from the RGB, and its report as text."""
    import rerun as rr

    from data_recorder.sinks import FileSink

    sink = FileSink(out)
    stream = sink.stream
    tree = rr.urdf.UrdfTree.from_file_path(urdf_path, entity_path_prefix="robot")
    chunks = tree.stream()
    if not collision:
        chunks = chunks.filter(content=["+ /**", "- /robot/bam_fb_v2/collision_geometries/**"])
    stream.send_chunks(chunks)
    stream.log("robot", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)  # the v2 export is hung: z up (SEAM.md)
    stream.log(POINTS_ENTITY, rr.CoordinateFrame(BASE_FRAME), static=True)
    if eye is None and frames:
        eye = default_eye(frames[0][3])
    stream.send_blueprint(blueprint(eye))
    for index, (rgbd, cloud, q, report) in enumerate(frames):
        stream.set_time("capture", sequence=index)
        stream.set_time(schema.TIMELINE_WALL, timestamp=rgbd.wall)
        for name, angle in q.items():
            joint = tree.get_joint_by_name(name)
            if joint is not None:
                # WHY clamp=False: the arm is drawn where the board says it is, not where the URDF's limits would like it.
                stream.log(f"robot/joint_transforms/{name}", joint.compute_transform(float(angle), clamp=False))
        stream.log(POINTS_ENTITY, rr.Points3D(cloud.points, colors=cloud.rgb, radii=point_radius_m))
        stream.log(f"{schema.device_root(CAMERA)}/points/report", rr.TextDocument(describe(report), media_type="text/markdown"))
    stream.flush()
    sink.close()
    return Path(out)


def _mm(value: float | None, digits: int = 1) -> str:
    return "n/a" if value is None else f"{value:.{digits}f}"


def describe(report: Mapping) -> str:
    """Markdown: per group, point-to-mesh, line of sight, the fitted offset and the density-matched centroid."""
    lines = [f"**{report['frame']}** · {report.get('source', '')}", "",
             f"{report['cloud_points']:,} points in the box; {report['near_points']:,} within {report['radius_mm']:.0f} mm of the twin", "",
             "| group | point→mesh median / p95 mm | line of sight median / p95 mm (signed) | miss / no return | fit offset mm | centroid mm |",
             "|---|---|---|---|---|---|"]
    for group, entry in report["groups"].items():
        p2m, los, fit, centroid = entry["point_to_mesh"], entry["line_of_sight"], entry.get("fit", {}), entry.get("centroid")
        offset = fit.get("offset_mm")
        lines.append(f"| {group} | {_mm(p2m.get('median_mm'))} / {_mm(p2m.get('p95_mm'))} | {_mm(los.get('median_mm'))} / "
                     f"{_mm(los.get('p95_mm'))} ({_mm(los.get('signed_median_mm'))}) | "
                     f"{_mm(100 * los['miss_fraction'] if los.get('miss_fraction') is not None else None, 0)} % / "
                     f"{los.get('no_return', 0)} of {los.get('cells', 0)} | "
                     f"{'n/a' if offset is None else ', '.join(f'{v:+.1f}' for v in offset) + f' ({fit["across_weakest_mm"]:.1f} across its weakest axis)'} | "
                     f"{'n/a' if not centroid else ', '.join(f'{v:+.1f}' for v in centroid['offset_mm'])} |")
    lines += ["", "point→mesh is gated by the radius; line of sight is measured − twin depth over the twin's z-buffer (+ = real farther); "
              "a miss sees past the twin by > far; fit is the translation that best puts the twin on the cloud (real ≈ twin + t), "
              "its size across the one direction the visible surface constrains least in brackets; the centroid is the crude check "
              "(flying pixels at the outline pull it toward the belt)."]
    return "\n".join(lines)


def _write_json(path: Path, document: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    temp.write_text(json.dumps(document, indent=1) + "\n")
    os.replace(temp, path)


def main(argv: list[str] | None = None) -> int:
    from data_recorder.replay import find_urdf

    parser = argparse.ArgumentParser(prog="python -m data_recorder.pointcloud", description=__doc__.splitlines()[0])
    parser.add_argument("captures", type=Path, nargs="+", help="bam-hand-eye-capture/1 JSONs (colour + aligned depth)")
    parser.add_argument("--joints", type=Path, required=True, help="bam-capture-joints/1: URDF angles per capture name")
    parser.add_argument("--pose", type=Path, default=POSE, help="bam-camera-pose/1 (default: the overhead D435's latest.json)")
    parser.add_argument("--urdf", type=Path, help="default: bam_fb_v2 from the description registry")
    parser.add_argument("-o", "--out", type=Path, help="the .rrd to write")
    parser.add_argument("--report", type=Path, help="the per-frame numbers as JSON")
    parser.add_argument("--stride", type=int, default=2, help="cloud pixel stride IN THE RECORDING (the numbers always use every pixel)")
    parser.add_argument("--collision", action="store_true", help="also log the URDF's collision geometries")
    args = parser.parse_args(argv)

    T_base_camera, _, pose = load_camera_pose(args.pose)
    joints = load_joints(args.joints, pose)
    urdf_path = args.urdf or find_urdf()
    if urdf_path is None:
        parser.error("no bam_fb_v2 URDF found: pass --urdf")
    urdf = load_urdf(urdf_path)
    frames, reports = [], []
    for path in args.captures:
        rgbd = load_capture(path)
        q = joints.get(str(path.resolve()))
        if q is None:
            parser.error(f"{args.joints} has no joints for {path}")
        _, _, report = evaluate(rgbd, T_base_camera, urdf, q)
        reports.append(report)
        print(describe(report), end="\n\n", flush=True)
        if args.out:
            frames.append((rgbd, cloud_in_base(rgbd, T_base_camera, args.stride), q, report))
    if args.report:
        _write_json(args.report, {"schema": "bam-pointcloud-check/1", "pose": str(args.pose), "pose_stamp_utc": pose.get("stamp_utc"),
                                  "joints": str(args.joints), "urdf": str(urdf_path), "frames": reports})
    if args.out:
        print(f"wrote {write_recording(args.out, frames, urdf_path, collision=args.collision)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
