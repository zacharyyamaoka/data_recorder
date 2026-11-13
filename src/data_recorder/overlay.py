"""Sim-vs-real camera overlay: the twin's wrist rendered from a fixed camera over the real frames, blended only where the robot is.

    python -m data_recorder.replay <evidence.json> --videos <dir> --overlay side_d435
    data-recorder overlay <evidence.json> --videos <dir> -o <mp4>

Per frame of `<videos>/<camera>.mp4` (frame i's wall time is row i of `<camera>.csv`):

1. anchor: the L2 ChArUco strip (marker_inventory.json board "#8-19") is detected and solved (PnP) for cam_T_board, so
   cam_T_l2 = cam_T_board @ inv(T_link_board). L2 rests on blocks, so the overlay uses ONE robust per-run cam_T_l2 (median of the
   per-frame solves); each frame's own reprojection error and its shift from that estimate are logged so drift is visible.
2. render: only the links below L2 (the wrist and the claw) of the bam_fb_v2 URDF, at the measured joint angles
   (`replay.urdf_angles`, i.e. `rack_run.joint_angle`) interpolated to the frame's wall time, posed by cam_T_l2 and projected with
   the camera's colour intrinsics, offscreen on the GPU (moderngl over EGL: no window, no display).
3. composite: the real frame where the render is empty; `alpha` of the twin over it where the render covers; a 1-px outline.
4. oracle: markers on links below L2 (#20, on hard_stop_3) are detected on their own in the same frames, and their corners are
   compared with the corners predicted by cam_T_l2 @ FK(l2 -> marker link, q) @ T_link_marker. That error (px) is how the overlay
   is judged; the anchor never sees those markers.

WHY anchored on L2 (Sim to Real Agent, 2026-11-13): neither the five-bar's pose (unpowered, on blocks, angles never measured) nor the
camera's pose in base_link is measured, and the wrist chain hangs off L2; seeing L2's strip pins everything the wrist's FK needs.

Never opens a camera or any hardware: it reads the recorded MP4 + CSV only. Needs the `[overlay]` extra (opencv, moderngl).
"""

from __future__ import annotations

import json
import math
import shutil
import subprocess
import warnings
import xml.etree.ElementTree as ET
from collections.abc import Callable, Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ARCHIVE = Path("/archive/datasets/bam_rig")
DEFAULT_INVENTORY = ARCHIVE / "rack_2026-11-13" / "fullarm_ba" / "marker_inventory.json"
# The side D435 (serial 044322072026): its librealsense colour intrinsics as the 2026-11-10 recorder stored them (1920x1080).
DEFAULT_INTRINSICS = ARCHIVE / "rack_2026-11-10" / "fivebar_real" / "look_after_massid_trip_090706" / "cam_044322072026.stamps.npz"
# The side D435's pose in base_link, measured 2026-11-10 from the L1 strip: a PRIOR (people touch the rail), never ground truth.
DEFAULT_CAMERA_PRIOR = ARCHIVE / "rack_2026-11-13" / "fullarm_ba" / "rehearsal.json"
DEFAULT_CAMERA = "side_d435"
DEFAULT_ANCHOR_BOARD = "#8-19"
DEFAULT_ORACLE_MARKERS = (20,)
# WHY a tint and not the CAD's colours: the CAD's white plastic and satin steel blended over the real white and steel arm read as
# "no difference" even where the twin is off; one saturated colour makes the twin's silhouette stand out against the real one.
DEFAULT_TINT_RGB = (0, 190, 255)

UPSCALE = 3  # the strip's 14 mm markers are ~7 px in an 848x480 side frame: detected on a 3x upscale (5 markers/frame vs 1)
MIN_ANCHOR_MARKERS = 2  # a per-frame solve needs at least this many strip markers (8 corners)
NEAR_M, FAR_M = 0.05, 10.0


# ── configuration ───────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class OverlayConfig:
    """`links`: the URDF links that blend; None means every link below the anchor board's link (the wrist and the claw).
    `tint_rgb`: None draws the URDF's own material colours. `anchor`: one of ANCHOR_MODES; `mechanism_boards` are the strips the
    mechanism modes solve over, `camera_prior` the file holding world_T_cam, `j1_rad` the five-bar's J1 (its stated pose)."""

    camera: str = DEFAULT_CAMERA
    links: tuple[str, ...] | None = None
    alpha: float = 0.5
    outline: bool = True
    tint_rgb: tuple[int, int, int] | None = DEFAULT_TINT_RGB
    anchor_board: str = DEFAULT_ANCHOR_BOARD
    oracle_markers: tuple[int, ...] = DEFAULT_ORACLE_MARKERS
    inventory: Path = DEFAULT_INVENTORY
    intrinsics: Path = DEFAULT_INTRINSICS
    jpeg_quality: int = 85
    # WHY mechanism+camera by default (chosen on what it constrains, before its #20 numbers were looked at): it ties L2's roll to
    # the planar five-bar through the long L1 strip and trusts nothing of the 2026-11-10 camera prior but its starting point.
    anchor: str = "mechanism+camera"
    mechanism_boards: tuple[str, ...] = ("#0-7", DEFAULT_ANCHOR_BOARD)
    camera_prior: Path = DEFAULT_CAMERA_PRIOR
    j1_rad: float = 0.0


# ── SE(3) ───────────────────────────────────────────────────────────────────────────────────────────────


def transform(rotation: np.ndarray, translation: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = translation
    return T


def rpy_matrix(rpy: Sequence[float]) -> np.ndarray:
    """URDF fixed-axis roll, pitch, yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis
    c, s, C = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def inverse(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    return transform(R.T, -R.T @ t)


def rotation_angle_deg(R: np.ndarray) -> float:
    return math.degrees(math.acos(max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))))


# ── the camera ──────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    source: str = ""

    @property
    def K(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    def scaled_to(self, width: int, height: int, max_crop: float = 0.02) -> Intrinsics:
        """The same sensor read out at `width` x `height`: one uniform scale, then a centred crop of the longer side.

        WHY this model: the D435 colour sensor's modes are its 1920x1080 calibration resampled with square pixels (fx = fy), so a
        16:9 calibration reaches 848x480 (53:30) only as a scale of 480/1080 plus a 2.7-px crop at each side. A mode that needs more
        than `max_crop` of either side cropped is a different aspect, not this sensor's resampling: refused, never guessed."""
        if (width, height) == (self.width, self.height):
            return self
        scale = max(width / self.width, height / self.height)
        crop_x, crop_y = (self.width * scale - width) / 2.0, (self.height * scale - height) / 2.0
        if crop_x > max_crop * width or crop_y > max_crop * height:
            raise ValueError(f"intrinsics are for {self.width}x{self.height}; {width}x{height} is not a scaled, centre-cropped "
                             f"read-out of it (crop {crop_x:.1f} x {crop_y:.1f} px): give intrinsics measured at {width}x{height}")
        # pixel centres: a continuous coordinate u maps to (u + 0.5) * scale - 0.5, minus the crop
        return Intrinsics(width, height, self.fx * scale, self.fy * scale, (self.cx + 0.5) * scale - 0.5 - crop_x,
                          (self.cy + 0.5) * scale - 0.5 - crop_y,
                          f"{self.source} scaled x{scale:.6f}, cropped {crop_x:.2f} px / {crop_y:.2f} px per side")


def load_intrinsics(path: str | Path = DEFAULT_INTRINSICS) -> Intrinsics:
    """A librealsense stamps file (`bam_rack_twin.hardware.record`: fx fy ppx ppy width height coeffs model)."""
    path = Path(path)
    data = np.load(path, allow_pickle=False)
    coeffs = np.asarray(data["coeffs"], dtype=float) if "coeffs" in data.files else np.zeros(5)
    if np.any(np.abs(coeffs) > 1e-9):
        raise ValueError(f"{path}: non-zero distortion {coeffs.tolist()} is not modelled here")
    return Intrinsics(int(data["width"]), int(data["height"]), float(data["fx"]), float(data["fy"]), float(data["ppx"]),
                      float(data["ppy"]), f"{path.name} (serial {data['serial'] if 'serial' in data.files else '?'})")


def project(points_cam: np.ndarray, intr: Intrinsics) -> np.ndarray:
    """(N, 3) points in the OpenCV camera frame (x right, y down, z forward) -> (N, 2) pixels (centre of pixel (0, 0) at 0, 0)."""
    points_cam = np.asarray(points_cam, dtype=float)
    z = points_cam[:, 2]
    return np.stack([intr.fx * points_cam[:, 0] / z + intr.cx, intr.fy * points_cam[:, 1] / z + intr.cy], axis=1)


def transform_points(T: np.ndarray, points: np.ndarray) -> np.ndarray:
    return np.asarray(points, dtype=float) @ T[:3, :3].T + T[:3, 3]


# ── the markers ─────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Board:
    """One entry of marker_inventory.json: printed markers on one link, and where the board's frame sits in that link."""

    name: str
    ids: tuple[int, ...]
    link: str
    dictionary: str
    layout: str  # "charuco" | "single"
    rows: int
    cols: int
    marker_m: float
    square_m: float | None
    T_link_board: np.ndarray

    def corners_link(self) -> dict[int, np.ndarray]:
        """id -> (4, 3) corners in the link frame, in OpenCV's detected order (TL TR BR BL of the upright marker).

        `charuco`: T_link_board is OpenCV's CharucoBoard frame (origin at the board's top-left corner, x along its columns, y down
        its rows, z INTO the print), its markers where the chessboard leaves white squares (cv2.aruco.CharucoBoard, legacy off).
        `single`: T_link_board is the marker's centre frame (x right, y up, z out of the face; IPPE_SQUARE's).
        tests/test_overlay.py checks both against the bundle's own aruco_markers.json."""
        import cv2

        if self.layout == "single":
            half = self.marker_m / 2.0
            local = {self.ids[0]: np.array([[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]])}
        elif self.layout == "charuco":
            board = cv2.aruco.CharucoBoard((self.cols, self.rows), float(self.square_m), self.marker_m,
                                           cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dictionary)),
                                           np.asarray(self.ids, dtype=np.int32))
            local = {int(marker_id): np.asarray(points, dtype=float).reshape(4, 3)
                     for marker_id, points in zip(np.asarray(board.getIds()).ravel(), board.getObjPoints())}
        else:
            raise ValueError(f"board {self.name}: layout {self.layout!r} is not charuco or single")
        return {marker_id: transform_points(self.T_link_board, points) for marker_id, points in local.items()}


def load_boards(path: str | Path = DEFAULT_INVENTORY) -> dict[str, Board]:
    document = json.loads(Path(path).read_text())
    boards = {}
    for entry in document["boards"]:
        rows, cols = entry["rows_cols"]
        boards[entry["board"]] = Board(entry["board"], tuple(int(i) for i in entry["ids"]), entry["link"], entry["dictionary"],
                                       entry["layout"], int(rows), int(cols), float(entry["marker_mm"]) / 1000.0,
                                       None if entry.get("square_mm") is None else float(entry["square_mm"]) / 1000.0,
                                       np.asarray(entry["T_link_board"], dtype=float))
    return boards


def detect_dictionary(path: str | Path = DEFAULT_INVENTORY) -> str:
    return json.loads(Path(path).read_text()).get("detect_dictionary", "DICT_4X4_250")


class Detector:
    """ArUco markers in one frame, on a `UPSCALE`x cubic upscale, corners mapped back to the frame's pixels.

    WHY one DICT_4X4_250 detector for every board: DICT_4X4_50 is its first 50 codes, so the 4X4_50 markers (#20) decode as
    themselves (marker_inventory.json's detect_dictionary). WHY wide adaptive-threshold windows: on the 3x upscale a 7-px marker is
    21 px across and the default windows (3..23) threshold its inside; 3..53 found 5 strip markers per frame against 2."""

    def __init__(self, dictionary: str = "DICT_4X4_250", upscale: int = UPSCALE) -> None:
        import cv2

        parameters = cv2.aruco.DetectorParameters()
        parameters.minMarkerPerimeterRate = 0.01
        parameters.adaptiveThreshWinSizeMin, parameters.adaptiveThreshWinSizeMax, parameters.adaptiveThreshWinSizeStep = 3, 53, 4
        self._detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)), parameters)
        self.upscale = upscale

    def __call__(self, bgr: np.ndarray, ids: Sequence[int] | None = None) -> dict[int, np.ndarray]:
        import cv2

        grey = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        if self.upscale != 1:
            grey = cv2.resize(grey, None, fx=self.upscale, fy=self.upscale, interpolation=cv2.INTER_CUBIC)
        corners, found, _ = self._detector.detectMarkers(grey)
        wanted = None if ids is None else set(ids)
        seen: dict[int, list[np.ndarray]] = {}
        for quad, marker_id in zip(corners, [] if found is None else found.ravel()):
            if wanted is None or int(marker_id) in wanted:
                # cv2.resize maps pixel centres: x_frame = (x_up + 0.5) / upscale - 0.5
                seen.setdefault(int(marker_id), []).append((np.asarray(quad, dtype=float).reshape(4, 2) + 0.5) / self.upscale - 0.5)
        return {marker_id: quads[0] for marker_id, quads in seen.items() if len(quads) == 1}  # a duplicated id is ambiguous: dropped


# ── the URDF: kinematics and visual meshes ──────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class UrdfJoint:
    name: str
    type: str
    parent: str
    child: str
    T_origin: np.ndarray
    axis: np.ndarray


@dataclass(frozen=True)
class UrdfVisual:
    mesh: Path
    scale: np.ndarray
    T_link_visual: np.ndarray
    rgba: tuple[float, float, float, float]


@dataclass
class Urdf:
    path: Path
    joints: dict[str, UrdfJoint]
    visuals: dict[str, list[UrdfVisual]]
    _parent: dict[str, UrdfJoint] = field(default_factory=dict, repr=False)

    def __post_init__(self) -> None:
        self._parent = {joint.child: joint for joint in self.joints.values()}

    def chain(self, link: str, base: str) -> list[UrdfJoint]:
        out = []
        while link != base:
            if link not in self._parent:
                raise ValueError(f"{link!r} is not below {base!r} in {self.path.name}")
            joint = self._parent[link]
            out.append(joint)
            link = joint.parent
        return out[::-1]

    def link_pose(self, link: str, q: Mapping[str, float], base: str) -> np.ndarray:
        """T_base_link at joint angles `q` (rad). A moving joint missing from `q` is an error, never a silent zero."""
        T = np.eye(4)
        for joint in self.chain(link, base):
            T = T @ joint.T_origin
            if joint.type in ("revolute", "continuous"):
                if joint.name not in q:
                    raise KeyError(f"no angle for {joint.name} (moves {joint.child})")
                T = T @ transform(axis_rotation(joint.axis, float(q[joint.name])), np.zeros(3))
            elif joint.type == "prismatic":
                if joint.name not in q:
                    raise KeyError(f"no position for {joint.name} (moves {joint.child})")
                T = T @ transform(np.eye(3), joint.axis * float(q[joint.name]))
        return T

    def descendants(self, link: str) -> list[str]:
        out, frontier = [], [link]
        while frontier:
            parent = frontier.pop()
            children = [joint.child for joint in self.joints.values() if joint.parent == parent]
            out += children
            frontier += children
        return out

    def moving_joints(self, links: Sequence[str], base: str) -> list[str]:
        names: dict[str, None] = {}
        for link in links:
            names.update((joint.name, None) for joint in self.chain(link, base) if joint.type != "fixed")
        return list(names)


def _origin(element: ET.Element | None) -> np.ndarray:
    xyz = [float(v) for v in (element.get("xyz", "0 0 0") if element is not None else "0 0 0").split()]
    rpy = [float(v) for v in (element.get("rpy", "0 0 0") if element is not None else "0 0 0").split()]
    return transform(rpy_matrix(rpy), xyz)


def load_urdf(path: str | Path) -> Urdf:
    path = Path(path)
    root = ET.parse(path).getroot()
    colours = {m.get("name"): tuple(float(v) for v in m.find("color").get("rgba").split())
               for m in root.findall("material") if m.find("color") is not None}
    joints = {}
    for element in root.findall("joint"):
        axis_element = element.find("axis")
        axis = np.asarray([float(v) for v in (axis_element.get("xyz") if axis_element is not None else "1 0 0").split()])
        joints[element.get("name")] = UrdfJoint(element.get("name"), element.get("type"), element.find("parent").get("link"),
                                                element.find("child").get("link"), _origin(element.find("origin")),
                                                axis / np.linalg.norm(axis))
    visuals: dict[str, list[UrdfVisual]] = {}
    for link in root.findall("link"):
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue  # primitives: the bam_fb_v2 export has none
            material = visual.find("material")
            rgba = (0.7, 0.7, 0.7, 1.0)
            if material is not None:
                inline = material.find("color")
                rgba = tuple(float(v) for v in inline.get("rgba").split()) if inline is not None else colours.get(material.get("name"), rgba)
            filename = mesh.get("filename").removeprefix("file://")
            visuals.setdefault(link.get("name"), []).append(
                UrdfVisual(path.parent / filename, np.asarray([float(v) for v in mesh.get("scale", "1 1 1").split()]),
                           _origin(visual.find("origin")), rgba))  # type: ignore[arg-type]
    return Urdf(path, joints, visuals)


def read_stl(path: str | Path) -> np.ndarray:
    """(N, 3, 3) float32 triangles of a binary or ASCII STL."""
    blob = Path(path).read_bytes()
    count = int(np.frombuffer(blob, dtype="<u4", count=1, offset=80)[0]) if len(blob) >= 84 else 0
    if len(blob) == 84 + 50 * count:
        record = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
        return np.frombuffer(blob, dtype=record, count=count, offset=84)["vertices"].copy()
    numbers = [line.split()[1:4] for line in blob.decode("ascii", "replace").splitlines() if line.strip().startswith("vertex")]
    return np.asarray(numbers, dtype=np.float32).reshape(-1, 3, 3)


# ── the offscreen renderer ──────────────────────────────────────────────────────────────────────────────


_VERTEX = """
#version 330
uniform mat4 model_view;
uniform mat4 projection;
in vec3 in_position;
in vec3 in_colour;
out vec3 view_position;
out vec3 colour;
void main() {
    vec4 p = model_view * vec4(in_position, 1.0);
    view_position = p.xyz;
    colour = in_colour;
    gl_Position = projection * p;
}
"""
_FRAGMENT = """
#version 330
in vec3 view_position;
in vec3 colour;
out vec4 fragment;
void main() {
    // flat shading from the screen-space derivatives; abs() because STL winding is not trusted; the light sits at the camera
    vec3 normal = normalize(cross(dFdx(view_position), dFdy(view_position)));
    float lambert = abs(dot(normal, normalize(-view_position)));
    fragment = vec4(colour * (0.35 + 0.65 * lambert), 1.0);
}
"""


def gl_projection(intr: Intrinsics, near: float = NEAR_M, far: float = FAR_M) -> np.ndarray:
    """OpenCV camera frame -> GL clip space, for a framebuffer read back with row 0 at the top (flipped after reading).

    Pixel centres: OpenCV's pixel (u, v) centre is at integer u, v; GL's is at +0.5, hence the (c + 0.5) terms."""
    w, h = intr.width, intr.height
    return np.array([[2 * intr.fx / w, 0.0, 2 * (intr.cx + 0.5) / w - 1.0, 0.0],
                     [0.0, -2 * intr.fy / h, 1.0 - 2 * (intr.cy + 0.5) / h, 0.0],
                     [0.0, 0.0, (far + near) / (far - near), -2 * far * near / (far - near)],
                     [0.0, 0.0, 1.0, 0.0]])


class Renderer:
    """The given links' visual meshes, offscreen (moderngl on EGL), as an RGB image and a coverage mask.

    WHY moderngl/EGL: the l2 subtree is ~0.5 M triangles; a CPU rasterizer would take seconds per frame, and the GPU does it in
    milliseconds with a real depth test. EGL needs no display, so it never opens a window."""

    def __init__(self, urdf: Urdf, links: Sequence[str], intr: Intrinsics, tint_rgb: Sequence[int] | None = None) -> None:
        import moderngl

        self.intr = intr
        self.ctx = moderngl.create_context(standalone=True, backend="egl")
        self.program = self.ctx.program(vertex_shader=_VERTEX, fragment_shader=_FRAGMENT)
        self.program["projection"].write(gl_projection(intr).T.astype("f4").tobytes())
        self.fbo = self.ctx.framebuffer(color_attachments=[self.ctx.renderbuffer((intr.width, intr.height), 4)],
                                        depth_attachment=self.ctx.depth_renderbuffer((intr.width, intr.height)))
        self.links: list[str] = []
        self._buffers: list[object] = []
        self._vaos: dict[str, object] = {}
        for link in links:
            parts = []
            for visual in urdf.visuals.get(link, []):
                triangles = read_stl(visual.mesh).reshape(-1, 3).astype(float) * visual.scale
                colour = np.asarray(tint_rgb, dtype=float) / 255.0 if tint_rgb is not None else np.asarray(visual.rgba[:3])
                parts.append(np.hstack([transform_points(visual.T_link_visual, triangles), np.broadcast_to(colour, triangles.shape)]))
            if not parts:
                continue
            buffer = self.ctx.buffer(np.vstack(parts).astype("f4").tobytes())
            self._buffers.append(buffer)
            self._vaos[link] = self.ctx.vertex_array(self.program, [(buffer, "3f 3f", "in_position", "in_colour")])
            self.links.append(link)

    def render(self, cam_T_links: Mapping[str, np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
        """(H, W, 3) uint8 RGB and (H, W) bool coverage, with row 0 at the top like the camera's frame."""
        import moderngl

        self.fbo.use()
        self.fbo.clear(0.0, 0.0, 0.0, 0.0, depth=1.0)
        self.ctx.enable(moderngl.DEPTH_TEST)
        self.ctx.disable(moderngl.CULL_FACE)
        for link, vao in self._vaos.items():
            if link in cam_T_links:
                self.program["model_view"].write(np.asarray(cam_T_links[link]).T.astype("f4").tobytes())
                vao.render(moderngl.TRIANGLES)  # type: ignore[attr-defined]
        rgba = np.frombuffer(self.fbo.read(components=4), dtype=np.uint8).reshape(self.intr.height, self.intr.width, 4)[::-1]
        return np.ascontiguousarray(rgba[..., :3]), rgba[..., 3] > 0

    def close(self) -> None:
        for vao in self._vaos.values():
            vao.release()  # type: ignore[attr-defined]
        for buffer in self._buffers:
            buffer.release()  # type: ignore[attr-defined]
        self.fbo.release()
        self.program.release()
        self.ctx.release()


def composite(frame_bgr: np.ndarray, render_rgb: np.ndarray, mask: np.ndarray, alpha: float = 0.5,
              outline: bool = True) -> np.ndarray:
    """The real frame untouched where `mask` is False, `alpha` of the render over it where True, and the mask's 1-px inner edge
    in the render's colour. WHY only where the robot is: the background must stay crisp so the twin's offset reads at a glance."""
    import cv2

    out = frame_bgr.copy()
    render_bgr = render_rgb[..., ::-1]
    blended = (frame_bgr[mask].astype(np.float32) * (1.0 - alpha) + render_bgr[mask].astype(np.float32) * alpha)
    out[mask] = np.clip(blended + 0.5, 0, 255).astype(np.uint8)
    if outline and mask.any():
        edge = mask & ~cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        out[edge] = np.clip(render_bgr[edge].astype(np.float32) * 1.3, 0, 255).astype(np.uint8)
    return out


# ── the anchor: cam_T_l2 from the strip ─────────────────────────────────────────────────────────────────


@dataclass
class Anchor:
    """cam_T_link of the anchor board's link: one robust estimate for the run, and each frame's own solve."""

    link: str
    T_cam_link: np.ndarray
    per_frame: list[np.ndarray | None]  # each frame's own cam_T_link, None when it saw too few markers
    reproj_px: list[float]  # each frame's own solve's RMS reprojection error (nan when None)
    markers: list[int]  # strip markers each frame saw
    shift_mm: list[float]  # each frame's own translation minus the robust one (nan when None)
    turn_deg: list[float]  # each frame's own rotation against the robust one (nan when None)
    fixed_reproj_px: list[float]  # the ROBUST pose's RMS reprojection error on each frame's markers (nan when none)
    inliers: int = 0  # frames that went into the robust estimate
    mode: str = "free"  # ANCHOR_MODES: what the solve was allowed to move
    details: dict = field(default_factory=dict)  # the constrained solve's own parameters (degrees / mm at this display edge)


def _cv(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    import cv2

    rvec, _ = cv2.Rodrigues(T[:3, :3])
    return rvec, T[:3, 3].reshape(3, 1).copy()


def _from_cv(rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    import cv2

    return transform(cv2.Rodrigues(np.asarray(rvec, dtype=float))[0], np.asarray(tvec, dtype=float).ravel())


def _rms_px(T: np.ndarray, object_points: np.ndarray, image_points: np.ndarray, intr: Intrinsics) -> float:
    return float(np.sqrt(np.mean(np.sum((project(transform_points(T, object_points), intr) - image_points) ** 2, axis=1))))


def _stack(detections: Mapping[int, np.ndarray], corners_link: Mapping[int, np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    ids = [marker_id for marker_id in sorted(detections) if marker_id in corners_link]
    if not ids:
        return np.zeros((0, 3)), np.zeros((0, 2))
    return np.vstack([corners_link[i] for i in ids]), np.vstack([detections[i] for i in ids])


def estimate_anchor(detections: Sequence[Mapping[int, np.ndarray]], corners_link: Mapping[int, np.ndarray], intr: Intrinsics,
                    link: str, min_markers: int = MIN_ANCHOR_MARKERS) -> Anchor:
    """`detections[i]`: the anchor board's markers seen in frame i (id -> (4, 2) px); `corners_link`: their corners in `link`.

    1. a seed from every frame's corners pooled (RANSAC on SQPnP: the strip is static, so all frames see one pose),
    2. each frame solved on its own from that seed (Levenberg-Marquardt),
    3. the robust estimate: the median translation and the chordal mean rotation of the frames whose solve fits (reprojection
       under 3x the median) and whose translation is within 3 MADs of the median."""
    import cv2

    K, dist = intr.K, np.zeros(5)
    stacked = [_stack(seen, corners_link) for seen in detections]
    pooled_object = np.vstack([o for o, _ in stacked if len(o)]) if any(len(o) for o, _ in stacked) else np.zeros((0, 3))
    pooled_image = np.vstack([i for o, i in stacked if len(o)]) if len(pooled_object) else np.zeros((0, 2))
    if len(pooled_object) < 4 * min_markers:
        raise ValueError(f"anchor: {len(pooled_object) // 4} strip marker sightings over {len(detections)} frames; need at least {min_markers}")
    ok, rvec, tvec, inliers = cv2.solvePnPRansac(pooled_object, pooled_image, K, dist, iterationsCount=2000, reprojectionError=3.0,
                                                 confidence=0.999, flags=cv2.SOLVEPNP_SQPNP)
    if not ok or inliers is None:
        raise ValueError("anchor: the pooled strip corners admit no pose")
    keep = inliers.ravel()
    rvec, tvec = cv2.solvePnPRefineLM(pooled_object[keep], pooled_image[keep], K, dist, rvec, tvec)
    seed = _from_cv(rvec, tvec)

    per_frame: list[np.ndarray | None] = []
    reproj: list[float] = []
    for object_points, image_points in stacked:
        if len(object_points) < 4 * min_markers:
            per_frame.append(None)
            reproj.append(math.nan)
            continue
        r0, t0 = _cv(seed)
        ok, r, t = cv2.solvePnP(object_points, image_points, K, dist, r0, t0, useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        T = _from_cv(r, t) if ok else None
        per_frame.append(T)
        reproj.append(_rms_px(T, object_points, image_points, intr) if T is not None else math.nan)

    solved = [k for k, T in enumerate(per_frame) if T is not None]
    if not solved:
        raise ValueError(f"anchor: no frame saw {min_markers} strip markers")
    errors = np.asarray([reproj[k] for k in solved])
    translations = np.asarray([per_frame[k][:3, 3] for k in solved])  # type: ignore[index]
    median_t = np.median(translations, axis=0)
    distance = np.linalg.norm(translations - median_t, axis=1)
    mad = float(np.median(np.abs(distance - np.median(distance)))) or 1e-6
    good = (errors <= 3.0 * max(float(np.median(errors)), 0.1)) & (distance <= np.median(distance) + 3.0 * 1.4826 * mad)
    chosen = [solved[k] for k in np.flatnonzero(good)] or solved
    rotation_sum = sum(per_frame[k][:3, :3] for k in chosen)  # type: ignore[index]
    u, _, vt = np.linalg.svd(rotation_sum)
    rotation = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    robust = transform(rotation, np.median(np.asarray([per_frame[k][:3, 3] for k in chosen]), axis=0))  # type: ignore[index]

    shift = [math.nan if T is None else float(np.linalg.norm(T[:3, 3] - robust[:3, 3]) * 1000.0) for T in per_frame]
    turn = [math.nan if T is None else rotation_angle_deg(robust[:3, :3].T @ T[:3, :3]) for T in per_frame]
    fixed = [_rms_px(robust, o, i, intr) if len(o) else math.nan for o, i in stacked]
    return Anchor(link, robust, per_frame, reproj, [len(o) // 4 for o, _ in stacked], shift, turn, fixed, inliers=len(chosen))


# ── the anchor under the five-bar's constraint ─────────────────────────────────────────────────────────

# What a solve may move (OverlayConfig.anchor):
#   free                      cam_T_l2 from the strip alone, 6 DOF: its roll about L2's long axis is soft (~0.1 px per 5 deg)
#   rotation                  cam_R_l2 = prior cam_R_base . base_R_l2(pitch): ONE angle + a free translation (4 DOF, L2 strip)
#   mechanism                 prior cam_T_base . FK(J2, L2 pitch): 2 DOF over the L1 and L2 strips (trusts the prior's translation)
#   mechanism+camera-rotation the same plus the prior's rotation refined: 5 DOF over both strips
#   mechanism+camera          the camera's whole pose refined with L2's joint: 7 DOF over both strips. J1 and J2 are NOT solved
#                             here: with the camera free they only move the camera (a gauge), so they stay at the seed and the
#                             camera correction absorbs them; L2's joint (L2 against L1) and cam_T_l2 are what it determines
# WHY the five-bar constrains L2's roll (Sim to Real Agent / Zach, 2026-11-13): the linkage is planar and J1 sits at the description's
# zero (wrist_ab.json fivebar_pose), so L2 can only turn about the revolute_8 axis, which is parallel to J2/C1 in base_link; a
# 2-wide strip cannot see its own roll, but the mechanism and the long, vertical L1 strip can.
ANCHOR_MODES = ("free", "rotation", "mechanism", "mechanism+camera-rotation", "mechanism+camera")
FIVEBAR_BASE = "base_link"
FIVEBAR_J1, FIVEBAR_J2, FIVEBAR_L2 = "revolute_3", "revolute_6", "revolute_8"


def load_camera_prior(path: str | Path = None) -> np.ndarray:  # type: ignore[assignment]
    """world_T_cam (base_link <- the camera's OpenCV frame) from a rehearsal file's `camera_prior`."""
    document = json.loads(Path(path if path is not None else DEFAULT_CAMERA_PRIOR).read_text())
    return np.asarray(document["camera_prior"]["world_T_cam"], dtype=float)


def _rotvec_matrix(rotvec: Sequence[float]) -> np.ndarray:
    angle = float(np.linalg.norm(rotvec))
    return np.eye(3) if angle < 1e-12 else axis_rotation(np.asarray(rotvec) / angle, angle)


class _Mechanism:
    """cam_T_link for every link the solve sees, as a function of the mode's parameters."""

    def __init__(self, urdf: Urdf, world_T_cam: np.ndarray, mode: str, anchor_link: str, j1_rad: float) -> None:
        if mode not in ANCHOR_MODES[1:]:
            raise ValueError(f"anchor mode {mode!r} is not one of {ANCHOR_MODES[1:]}")
        self.urdf, self.mode, self.anchor_link, self.j1 = urdf, mode, anchor_link, j1_rad
        self.cam_T_base = inverse(world_T_cam)
        self.size = {"rotation": 4, "mechanism": 2, "mechanism+camera-rotation": 5, "mechanism+camera": 7}[mode]
        self.j2 = 0.0  # mechanism+camera: J2 held at its seed (a gauge of the free camera)

    def q(self, x: np.ndarray) -> dict[str, float]:
        if self.mode == "mechanism+camera":
            return {FIVEBAR_J1: self.j1, FIVEBAR_J2: self.j2, FIVEBAR_L2: float(x[0])}
        return {FIVEBAR_J1: self.j1, FIVEBAR_J2: float(x[0]), FIVEBAR_L2: float(x[1])}

    def joints(self, x: np.ndarray) -> tuple[float, float]:
        """(J2, L2's joint) in rad."""
        q = self.q(x)
        return q[FIVEBAR_J2], q[FIVEBAR_L2]

    def cam_T_base_of(self, x: np.ndarray) -> np.ndarray:
        if self.mode == "mechanism+camera-rotation":
            return transform(_rotvec_matrix(x[2:5]), np.zeros(3)) @ self.cam_T_base
        if self.mode == "mechanism+camera":
            return transform(_rotvec_matrix(x[1:4]), x[4:7]) @ self.cam_T_base
        return self.cam_T_base

    def poses(self, x: np.ndarray, links: Sequence[str]) -> dict[str, np.ndarray]:
        if self.mode == "rotation":  # one angle about the joint axis, translation free: only the anchor's own link is seen
            base_R = self.urdf.link_pose(self.anchor_link, {FIVEBAR_J1: self.j1, FIVEBAR_J2: 0.0, FIVEBAR_L2: float(x[0])},
                                         FIVEBAR_BASE)[:3, :3]
            return {self.anchor_link: transform(self.cam_T_base[:3, :3] @ base_R, x[1:4])}
        cam_T_base = self.cam_T_base_of(x)
        return {link: cam_T_base @ self.urdf.link_pose(link, self.q(x), FIVEBAR_BASE) for link in links}

    def seed(self, T_cam_anchor: np.ndarray) -> np.ndarray:
        """Parameters that reproduce a free cam_T_l2 as nearly as the mechanism allows (J2 by a 0.25-deg scan of L2's origin)."""
        base_T = inverse(self.cam_T_base) @ T_cam_anchor
        zero = self.urdf.link_pose(self.anchor_link, {FIVEBAR_J1: self.j1, FIVEBAR_J2: 0.0, FIVEBAR_L2: 0.0}, FIVEBAR_BASE)[:3, :3]
        turn = zero.T @ base_T[:3, :3]
        pitch = math.atan2(turn[0, 2], turn[0, 0])  # the rotation about the joint's y axis
        if self.mode == "rotation":
            return np.array([pitch, *T_cam_anchor[:3, 3]])
        scan = np.radians(np.arange(-180.0, 180.0, 0.25))
        gaps = [np.linalg.norm(self.urdf.link_pose(self.anchor_link, {FIVEBAR_J1: self.j1, FIVEBAR_J2: a, FIVEBAR_L2: 0.0},
                                                   FIVEBAR_BASE)[:3, 3] - base_T[:3, 3]) for a in scan]
        j2 = float(scan[int(np.argmin(gaps))])
        # base_R_l2 = Ry(-J2) Ry(L2) for this chain, so L2 = pitch + J2 (the generic FK below is what the solve uses)
        if self.mode == "mechanism+camera":
            self.j2 = j2
            return np.concatenate([[pitch + j2], np.zeros(6)])
        return np.concatenate([[j2, pitch + j2], np.zeros(self.size - 2)])


def estimate_constrained_anchor(detections: Sequence[Mapping[int, np.ndarray]], boards: Mapping[str, tuple[str, Mapping[int, np.ndarray]]],
                                intr: Intrinsics, urdf: Urdf, world_T_cam: np.ndarray, mode: str, *, anchor_board: str,
                                j1_rad: float = 0.0, seed_T: np.ndarray | None = None,
                                min_markers: int = MIN_ANCHOR_MARKERS) -> Anchor:
    """The anchor under the five-bar's constraint (see ANCHOR_MODES). `boards`: name -> (link, id -> corners in link) for every
    strip the solve may use (the anchor's L2 strip, and L1's for the mechanism modes); `detections[i]`: frame i's markers.
    Same robust scheme as `estimate_anchor`: a pooled seed (soft-L1 loss over every frame), each frame solved alone, then the
    median of the parameters over the frames whose solve fits. Never sees the oracle markers."""
    from scipy.optimize import least_squares

    model = _Mechanism(urdf, world_T_cam, mode, boards[anchor_board][0], j1_rad)
    used = {name: board for name, board in boards.items() if mode != "rotation" or name == anchor_board}
    links = sorted({link for link, _ in used.values()})
    anchor_ids = set(boards[anchor_board][1])

    def stacked(seen: Mapping[int, np.ndarray]) -> list[tuple[str, np.ndarray, np.ndarray]]:
        out = []
        for link, corners in used.values():
            object_points, image_points = _stack(seen, corners)
            if len(object_points):
                out.append((link, object_points, image_points))
        return out

    def residual(x: np.ndarray, parts: list[tuple[str, np.ndarray, np.ndarray]]) -> np.ndarray:
        poses = model.poses(x, links)
        return np.concatenate([(project(transform_points(poses[link], o), intr) - i).ravel() for link, o, i in parts])

    frames = [stacked(seen) for seen in detections]
    if seed_T is None:
        seed_T = estimate_anchor([{k: v for k, v in seen.items() if k in anchor_ids} for seen in detections],
                                 boards[anchor_board][1], intr, model.anchor_link, min_markers).T_cam_link
    pooled = [part for parts in frames for part in parts]
    x0 = least_squares(residual, model.seed(seed_T), args=(pooled,), loss="soft_l1", f_scale=2.0).x

    def enough(parts: list[tuple[str, np.ndarray, np.ndarray]]) -> bool:
        counts = {link: len(o) // 4 for link, o, _ in parts}
        if mode == "mechanism+camera":
            return all(counts.get(link, 0) >= min_markers for link in links)  # 8 DOF: both strips, or the camera floats
        return counts.get(model.anchor_link, 0) >= min_markers

    params: list[np.ndarray | None] = []
    reproj: list[float] = []
    for parts in frames:
        if not enough(parts):
            params.append(None)
            reproj.append(math.nan)
            continue
        solution = least_squares(residual, x0, args=(parts,))
        params.append(solution.x)
        reproj.append(float(np.sqrt(np.mean(solution.fun.reshape(-1, 2) ** 2 @ np.ones(2)))))
    solved = [k for k, x in enumerate(params) if x is not None]
    if not solved:
        raise ValueError(f"anchor ({mode}): no frame saw enough strip markers")
    errors = np.asarray([reproj[k] for k in solved])
    chosen = [solved[k] for k in np.flatnonzero(errors <= 3.0 * max(float(np.median(errors)), 0.1))] or solved
    robust_x = np.median(np.asarray([params[k] for k in chosen]), axis=0)
    robust = model.poses(robust_x, links)[model.anchor_link]

    per_frame = [None if x is None else model.poses(x, links)[model.anchor_link] for x in params]
    shift = [math.nan if T is None else float(np.linalg.norm(T[:3, 3] - robust[:3, 3]) * 1000.0) for T in per_frame]
    turn = [math.nan if T is None else rotation_angle_deg(robust[:3, :3].T @ T[:3, :3]) for T in per_frame]
    anchor_parts = [[p for p in parts if p[0] == model.anchor_link] for parts in frames]
    fixed = [_rms_px(robust, p[0][1], p[0][2], intr) if p else math.nan for p in anchor_parts]
    details: dict = {"mode": mode, "j1_deg": math.degrees(j1_rad), "boards": sorted(used)}
    if mode == "rotation":
        details["l2_pitch_deg"] = math.degrees(robust_x[0])
    else:
        j2, l2_joint = model.joints(robust_x)
        details.update(j2_deg=math.degrees(j2), l2_joint_deg=math.degrees(l2_joint), j2_solved=mode != "mechanism+camera")
        poses = model.poses(robust_x, links)
        for name, (link, corners) in used.items():
            rms = [_rms_px(poses[link], *_stack(seen, corners), intr) for seen in detections if _stack(seen, corners)[0].size]
            details[f"fixed_reproj_px[{name}]"] = _percentiles(rms)
    if mode.startswith("mechanism+camera"):
        rotvec = robust_x[1:4] if mode == "mechanism+camera" else robust_x[2:5]
        details["camera_correction_deg"] = math.degrees(float(np.linalg.norm(rotvec)))
        if mode == "mechanism+camera":
            details["camera_correction_mm"] = float(np.linalg.norm(robust_x[4:7]) * 1000.0)
    return Anchor(model.anchor_link, robust, per_frame, reproj, [len(p[0][1]) // 4 if p else 0 for p in anchor_parts], shift, turn,
                  fixed, inliers=len(chosen), mode=mode, details=details)


# ── the run ─────────────────────────────────────────────────────────────────────────────────────────────


def read_frames(mp4: str | Path) -> Iterator[np.ndarray]:
    """BGR frames of a recorded MP4, in order. A file, never a device."""
    import cv2

    capture = cv2.VideoCapture(str(mp4))
    if not capture.isOpened():
        raise OSError(f"cannot decode {mp4}")
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                return
            yield frame
    finally:
        capture.release()


def joint_angles_at(angles: Mapping[str, tuple[Sequence[float], Sequence[float]]], wall: float) -> dict[str, float]:
    """Every joint's measured angle (rad) linearly interpolated at `wall` (held at its first / last row outside them)."""
    return {joint: float(np.interp(wall, walls, values)) for joint, (walls, values) in angles.items() if len(walls)}


@dataclass
class OverlayResult:
    camera: str
    walls: list[float]  # the wall time of every frame in the window, in order
    jpegs: list[bytes]  # its composite, JPEG
    anchor: Anchor
    oracle_px: dict[int, list[float]]  # marker id -> each frame's corner RMS error (px) vs the prediction; nan when not seen
    oracle_px_own_anchor: dict[int, list[float]]  # the same, predicted from that frame's own anchor solve (diagnostic)
    links: list[str]
    intrinsics: Intrinsics
    mp4: Path | None = None
    summary: dict = field(default_factory=dict)


def _percentiles(values: Sequence[float]) -> dict:
    finite = np.asarray([v for v in values if math.isfinite(v)])
    if not len(finite):
        return {"frames": 0, "median": None, "p95": None, "max": None}
    return {"frames": int(len(finite)), "median": float(np.median(finite)), "p95": float(np.percentile(finite, 95)),
            "max": float(finite.max())}


def build(angles: Mapping[str, tuple[Sequence[float], Sequence[float]]], mp4: str | Path, walls: Sequence[float], urdf_path: str | Path,
          config: OverlayConfig = OverlayConfig(), *, mp4_out: str | Path | None = None,
          keep: Callable[[float], bool] = lambda wall: True, progress: Callable[[str], None] | None = None) -> OverlayResult:
    """The overlay of one camera's recording: `measure`, then every frame in the window rendered and composited (JPEGs in the
    result, and the MP4 when `mp4_out` is given). `angles`: joint -> (walls, URDF angles rad), i.e. `replay.urdf_angles(run)`;
    `walls[i]`: frame i's wall time (NaN: outside the window); `keep(wall)`: a further filter on which frames are in it."""
    import cv2

    say = progress or (lambda _text: None)
    result = measure(angles, mp4, walls, urdf_path, config, keep=keep, progress=progress)
    urdf, intr, frame_walls, anchor = load_urdf(urdf_path), result.intrinsics, result.walls, result.anchor
    say(f"rendering {len(frame_walls)} frames of {', '.join(result.links)}")
    renderer = Renderer(urdf, result.links, intr, config.tint_rgb)
    writer = _Mp4Writer(mp4_out, (intr.width, intr.height), _fps(frame_walls)) if mp4_out is not None else None
    jpegs: list[bytes] = []
    try:
        position = 0
        for index, frame in enumerate(read_frames(mp4)):
            if position >= len(frame_walls):
                break
            if index >= len(walls) or float(walls[index]) != frame_walls[position]:
                continue
            q = joint_angles_at(angles, frame_walls[position])
            poses = {link: anchor.T_cam_link @ urdf.link_pose(link, q, anchor.link) for link in renderer.links}
            rgb, mask = renderer.render(poses)
            out = composite(frame, rgb, mask, config.alpha, config.outline)
            ok, jpeg = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, config.jpeg_quality])
            jpegs.append(jpeg.tobytes() if ok else b"")
            if writer is not None:
                writer.write(out)
            position += 1
    finally:
        renderer.close()
        if writer is not None:
            writer.close()
    if len(jpegs) != len(frame_walls):
        raise RuntimeError(f"{mp4}: decoded {len(jpegs)} frames on the second pass, {len(frame_walls)} on the first")
    result.jpegs = jpegs
    result.mp4 = Path(mp4_out) if mp4_out is not None else None
    say(describe(result))
    return result


def measure(angles: Mapping[str, tuple[Sequence[float], Sequence[float]]], mp4: str | Path, walls: Sequence[float],
            urdf_path: str | Path, config: OverlayConfig = OverlayConfig(), *, keep: Callable[[float], bool] = lambda wall: True,
            progress: Callable[[str], None] | None = None) -> OverlayResult:
    """Everything but the pixels: the markers in every frame in the window, the anchor, and the independent marker check.
    The result's `jpegs` is empty."""
    say = progress or (lambda _text: None)
    boards = load_boards(config.inventory)
    if config.anchor_board not in boards:
        raise ValueError(f"no board {config.anchor_board!r} in {config.inventory}")
    anchor_board = boards[config.anchor_board]
    anchor_corners = anchor_board.corners_link()
    oracle_markers: dict[int, tuple[Board, np.ndarray]] = {}
    for board in boards.values():
        for marker_id, corners in board.corners_link().items():
            if marker_id in config.oracle_markers:
                oracle_markers[marker_id] = (board, corners)
    missing = [m for m in config.oracle_markers if m not in oracle_markers]
    if missing:
        raise ValueError(f"oracle markers {missing} are not in {config.inventory}")
    urdf = load_urdf(urdf_path)
    links = list(config.links) if config.links is not None else urdf.descendants(anchor_board.link)
    for marker_id, (board, _) in oracle_markers.items():
        if board.link != anchor_board.link and board.link not in urdf.descendants(anchor_board.link):
            raise ValueError(f"oracle marker #{marker_id} rides {board.link}, not below the anchor's {anchor_board.link}")
    needed = urdf.moving_joints(links + [board.link for board, _ in oracle_markers.values()], anchor_board.link)
    unmeasured = [joint for joint in needed if joint not in angles]
    if unmeasured:
        # WHY refuse: an unmeasured joint drawn at the description's zero would show a "difference" that is only our guess
        raise ValueError(f"no measured angle for {unmeasured}: the overlay draws measured joints only")

    mechanism = {name: (boards[name].link, boards[name].corners_link()) for name in config.mechanism_boards} \
        if config.anchor != "free" else {}
    if config.anchor != "free" and config.anchor_board not in mechanism:
        mechanism[config.anchor_board] = (anchor_board.link, anchor_corners)
    if set().union(*(set(c) for _, c in mechanism.values())) & set(oracle_markers):
        raise ValueError("an oracle marker is on a board the anchor solves over: the check would not be independent")
    detector = Detector(detect_dictionary(config.inventory))
    mechanism_ids = set().union(*(set(c) for _, c in mechanism.values()))
    wanted = set(anchor_corners) | set(oracle_markers) | mechanism_ids
    mechanism_seen: list[dict[int, np.ndarray]] = []
    frame_walls: list[float] = []
    anchor_seen: list[dict[int, np.ndarray]] = []
    oracle_seen: list[dict[int, np.ndarray]] = []
    size: tuple[int, int] | None = None
    say("detecting markers")
    for index, frame in enumerate(read_frames(mp4)):
        if index >= len(walls):
            break
        wall = float(walls[index])
        if not math.isfinite(wall) or not keep(wall):
            continue
        size = (frame.shape[1], frame.shape[0])
        seen = detector(frame, wanted)
        frame_walls.append(wall)
        anchor_seen.append({k: v for k, v in seen.items() if k in anchor_corners})
        mechanism_seen.append({k: v for k, v in seen.items() if k in mechanism_ids})
        oracle_seen.append({k: v for k, v in seen.items() if k in oracle_markers})
    if size is None:
        raise ValueError(f"{mp4}: no frame inside the window")
    intr = load_intrinsics(config.intrinsics).scaled_to(*size)
    free = estimate_anchor(anchor_seen, anchor_corners, intr, anchor_board.link)
    anchor = free if config.anchor == "free" else estimate_constrained_anchor(
        mechanism_seen, mechanism, intr, urdf, load_camera_prior(config.camera_prior), config.anchor, anchor_board=config.anchor_board,
        j1_rad=config.j1_rad, seed_T=free.T_cam_link)
    say(f"anchor ({anchor.mode}): {anchor.inliers} frames, median per-frame reprojection {np.nanmedian(anchor.reproj_px):.2f} px")

    def predicted(marker_id: int, q: Mapping[str, float], T_cam_l2: np.ndarray) -> np.ndarray:
        board, corners = oracle_markers[marker_id]
        T = T_cam_l2 @ urdf.link_pose(board.link, q, anchor_board.link)
        return project(transform_points(T, corners), intr)

    oracle: dict[int, list[float]] = {m: [] for m in oracle_markers}
    oracle_own: dict[int, list[float]] = {m: [] for m in oracle_markers}
    oracle_free: dict[int, list[float]] = {m: [] for m in oracle_markers}
    oracle_mm: dict[int, list[float]] = {m: [] for m in oracle_markers}
    for k, wall in enumerate(frame_walls):
        q = joint_angles_at(angles, wall)
        for marker_id in oracle_markers:
            corners = oracle_seen[k].get(marker_id)
            if corners is None:
                for series in (oracle, oracle_own, oracle_free, oracle_mm):
                    series[marker_id].append(math.nan)
                continue
            rms = lambda T: float(np.sqrt(np.mean(np.sum((predicted(marker_id, q, T) - corners) ** 2, axis=1))))  # noqa: E731
            oracle[marker_id].append(rms(anchor.T_cam_link))
            own = anchor.per_frame[k]
            oracle_own[marker_id].append(rms(own) if own is not None else math.nan)
            oracle_free[marker_id].append(rms(free.T_cam_link))
            # the same error in mm across the line of sight, at the marker's predicted depth
            board, marker_corners = oracle_markers[marker_id]
            depth = float(np.mean(transform_points(anchor.T_cam_link @ urdf.link_pose(board.link, q, anchor_board.link),
                                                   marker_corners)[:, 2]))
            oracle_mm[marker_id].append(oracle[marker_id][-1] * depth / intr.fx * 1000.0)

    links = [link for link in links if urdf.visuals.get(link)]  # a link with no mesh has nothing to blend
    result = OverlayResult(config.camera, frame_walls, [], anchor, oracle, oracle_own, links, intr)
    result.summary = {
        "camera": config.camera, "frames": len(frame_walls), "links": links, "alpha": config.alpha,
        "intrinsics": {"width": intr.width, "height": intr.height, "fx": intr.fx, "fy": intr.fy, "cx": intr.cx, "cy": intr.cy,
                       "source": intr.source},
        "anchor": {"board": anchor_board.name, "link": anchor_board.link, "frames_solved": sum(T is not None for T in anchor.per_frame),
                   "frames_in_estimate": anchor.inliers, "T_cam_link": anchor.T_cam_link.tolist(),
                   "markers_per_frame_median": float(np.median(anchor.markers)),
                   "reproj_px": _percentiles(anchor.reproj_px), "fixed_pose_reproj_px": _percentiles(anchor.fixed_reproj_px),
                   "shift_mm": _percentiles(anchor.shift_mm), "turn_deg": _percentiles(anchor.turn_deg),
                   "mode": anchor.mode, "constraint": anchor.details,
                   "free_fixed_pose_reproj_px": _percentiles(free.fixed_reproj_px)},
        "oracle": {str(m): {"link": oracle_markers[m][0].link, "px": _percentiles(oracle[m]), "mm": _percentiles(oracle_mm[m]),
                            "px_own_anchor": _percentiles(oracle_own[m]), "px_free_anchor": _percentiles(oracle_free[m])}
                   for m in oracle_markers},
    }
    result.summary["trusted"], result.summary["label"] = trust_label(result.summary)
    return result


# The bar an overlay must clear to be shown without a warning: tests/test_overlay.py's frozen ORACLE_MEDIAN_PX / ORACLE_P95_PX
# (that file says why: ~5 mm at the claw); kept equal by test_the_label_rule_uses_the_tests_bar.
TRUSTED_MEDIAN_PX = 4.0  # moved with the test's bar on 2026-11-13; tests/test_overlay.py says why
TRUSTED_P95_PX = 5.0


def trust_label(summary: Mapping) -> tuple[bool, str]:
    """(passes the bar, what the overlay's view and warning say). Below the bar it is EXPERIMENTAL with its measured error.

    WHY a measured figure in the label (Zach via the Sprint Agent, 2026-11-13): a reader must know how far to trust the blend
    before reading a difference off it; the figure is the independent marker check's worst run-median, in mm at the claw."""
    checks = [check for check in summary["oracle"].values() if check["px"]["frames"]]
    roll = "anchor roll unconstrained" if summary["anchor"]["mode"] == "free" else "anchor roll constrained by the five-bar"
    if not checks:
        return False, f"EXPERIMENTAL (unchecked: no marker check visible, {roll})"
    trusted = all(c["px"]["median"] <= TRUSTED_MEDIAN_PX and c["px"]["p95"] <= TRUSTED_P95_PX for c in checks)
    error_mm = max(c["mm"]["median"] for c in checks)
    # WHY a figure even when trusted: the reader still needs to know how far the blend can be read from.
    return trusted, (f"(±{math.ceil(error_mm)} mm vs claw marker #20, {roll})" if trusted
                     else f"EXPERIMENTAL (±{math.ceil(error_mm)} mm, {roll})")


def describe(result: OverlayResult) -> str:
    """One line: what the overlay is anchored on and how the independent marker check came out."""
    anchor = result.summary["anchor"]
    label = result.summary.get("label") or ""
    text = (f"{result.camera} twin overlay{(' ' + label) if label else ''} of {', '.join(result.links)}: anchored on "
            f"{anchor['link']} strip {anchor['board']}, {anchor['mode']} "
            f"({anchor['frames_in_estimate']} of {result.summary['frames']} frames; per-frame reprojection median "
            f"{anchor['reproj_px']['median']:.2f} px, shift median {anchor['shift_mm']['median']:.1f} mm)")
    for marker_id, check in result.summary["oracle"].items():
        px = check["px"]
        text += (f"; marker #{marker_id} ({check['link']}) check: not seen" if not px["frames"] else
                 f"; marker #{marker_id} ({check['link']}) check: median {px['median']:.2f} px ({check['mm']['median']:.1f} mm), "
                 f"p95 {px['p95']:.2f} px over {px['frames']} frames (free anchor: median {check['px_free_anchor']['median']:.2f} px)")
    return text + (f"; {result.mp4}" if result.mp4 is not None else "")


def _fps(walls: Sequence[float]) -> float:
    steps = np.diff(np.asarray(walls, dtype=float))
    steps = steps[steps > 0]
    return float(1.0 / np.median(steps)) if len(steps) else 15.0


class _Mp4Writer:
    """H.264 via the system ffmpeg (plays in a browser and in Rerun), else OpenCV's mp4v. Written to a hidden temp beside the
    target and published atomically (sinks._publish), like the .rrd exports: a player holding the old file never reads half a new one."""

    def __init__(self, path: str | Path, size: tuple[int, int], fps: float) -> None:
        from data_recorder.sinks import _temp_beside

        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.temp = _temp_beside(self.path)
        self._process: subprocess.Popen | None = None
        self._writer = None
        ffmpeg = shutil.which("ffmpeg")
        if ffmpeg:
            self._process = subprocess.Popen(
                [ffmpeg, "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{size[0]}x{size[1]}",
                 "-r", f"{fps:.6f}", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-movflags", "+faststart",
                 "-f", "mp4", str(self.temp)], stdin=subprocess.PIPE)
        else:
            import cv2

            warnings.warn("overlay: no ffmpeg on PATH; writing mp4v (not playable in a browser)")
            self._writer = cv2.VideoWriter(str(self.temp), cv2.CAP_FFMPEG, cv2.VideoWriter_fourcc(*"mp4v"), fps, size)

    def write(self, bgr: np.ndarray) -> None:
        if self._process is not None:
            self._process.stdin.write(np.ascontiguousarray(bgr).tobytes())  # type: ignore[union-attr]
        else:
            self._writer.write(bgr)  # type: ignore[union-attr]

    def close(self) -> None:
        from data_recorder.sinks import _publish

        if self._process is not None:
            self._process.stdin.close()  # type: ignore[union-attr]
            if self._process.wait(timeout=120) != 0:
                self.temp.unlink(missing_ok=True)
                raise RuntimeError(f"ffmpeg failed writing {self.path}")
        elif self._writer is not None:
            self._writer.release()
        _publish(self.temp, self.path)
