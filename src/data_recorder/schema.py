"""The ONE place entity paths, timelines and ids are defined: schema `data-recorder/1` (docs/CONTRACT.md).

WHY one module: real, kinematic sim and MuJoCo runs must land on the same paths so they overlay in one plot per joint.
A second spelling of a path anywhere else is a second schema.
"""

from __future__ import annotations

from urllib.parse import quote

# WHY robot_msgs' path_part, never our own regex: an entity name here must equal the one robot_msgs.show() writes for the
# same joint, or the two recordings stop overlaying.
from robot_msgs.viz.rerun import path_part

APPLICATION_ID = "data_recorder"
SCHEMA = "data-recorder/1"

TIMELINE_T = "t"  # duration, seconds since the recording started (robot_msgs' timeline)
TIMELINE_WALL = "wall"  # timestamp, unix seconds, on live data
TIMELINE_STEP = "step"  # sequence, for sims that have steps

# WHY degrees in Rerun (Zach's standing rule, restated 2026-11-13 over a tracking-error plot of "+-0.04" with no unit): code and
# stored data stay SI (rad); every angle shown to him is in degrees, converted at the display edge. Rerun 0.40 has no unit or
# axis-label support on Scalars, so the unit lives in the entity path, the legend name and the view title.
RAD_TO_DEG = 57.29577951308232
JOINT_FIELDS = {"positions": "positions_deg", "velocities": "velocities_deg_s", "efforts": "efforts", "currents": "currents",
                "tracking_errors": "tracking_errors_deg"}
JOINT_DISPLAY = {"positions": (RAD_TO_DEG, "deg"), "velocities": (RAD_TO_DEG, "deg/s"), "efforts": (1.0, "N·m"),
                 "currents": (1.0, "A"), "tracking_errors": (RAD_TO_DEG, "deg")}
# device fields the caller passes in SI -> (path name, scale, unit); a field not listed keeps its own name and no scale
DEVICE_DISPLAY = {"position": ("position_deg", RAD_TO_DEG, "deg"), "velocity": ("velocity_deg_s", RAD_TO_DEG, "deg/s"),
                  "torque": ("torque", 1.0, "N·m"), "i_q": ("i_q", 1.0, "A"), "i_d": ("i_d", 1.0, "A"),
                  "voltage": ("voltage", 1.0, "V"), "temp_c": ("temp_c", 1.0, "°C"), "power_w": ("power_w", 1.0, "W"),
                  # a camera's twin overlay (data_recorder.overlay): its anchor's fit and the independent marker check
                  "anchor_reproj_px": ("anchor_reproj_px", 1.0, "px"), "anchor_shift": ("anchor_shift_mm", 1000.0, "mm"),
                  "oracle_reproj_px": ("oracle_reproj_px", 1.0, "px"),
                  # a sim's prismatic joint (a rail, a cartesian axis, a gripper width): metres, never an angle, so never under
                  # /positions_deg (adapters.pick_worlds)
                  "linear_position": ("linear_position_mm", 1000.0, "mm"),
                  # a gripper's jaw gap (adapters.repick: the claw's pad gap), metres in, mm on screen
                  "gap": ("gap_mm", 1000.0, "mm")}


def device_field(field: str) -> tuple[str, float, str]:
    """(path name, scale from SI, display unit) for a device field."""
    return DEVICE_DISPLAY.get(field, (field, 1.0, ""))
KINDS = ("measured", "target", "command")  # what a series is: the reading, the reference it should follow, what was sent
AXIS_LENGTH = 0.1  # metres: the triad drawn at every pose, as robot_msgs does

DEFAULT_GRPC_PORT = 9877  # NOT 9876, Rerun's default: a bare `rerun file.rrd` would stream into it (config.py WHY)
DEFAULT_WEB_PORT = 9090
DEFAULT_UDP_PORT = 47800
LOOPBACK = "127.0.0.1"


def series(domain: str, kind: str = "measured") -> str:
    """`real` for measured values, `real.command` / `kin.target` for the others."""
    return domain if kind == "measured" else f"{domain}.{kind}"


def joint_path(field: str, joint: str, domain: str, kind: str = "measured") -> str:
    return f"/{JOINT_FIELDS[field]}/{path_part(joint)}/{path_part(series(domain, kind))}"


def device_root(device: str) -> str:
    return f"/devices/{path_part(device)}"


def device_path(device: str, field: str, domain: str, kind: str = "measured") -> str:
    return f"{device_root(device)}/{path_part(device_field(field)[0])}/{path_part(series(domain, kind))}"


def image_path(camera: str, domain: str) -> str:
    return f"{device_root(camera)}/image/{path_part(domain)}"


def audio_path(microphone: str, domain: str) -> str:
    """A microphone's PCM stream (foxglove.RawAudio on the Foxglove backends; never in an .rrd: Rerun plays no sound)."""
    return f"{device_root(microphone)}/audio/{path_part(domain)}"


def video_path(camera: str, domain: str) -> str:
    return f"{device_root(camera)}/video/{path_part(domain)}"


def overlay_path(camera: str, domain: str) -> str:
    """A camera's frames with the twin blended over them (data_recorder.overlay), next to its `video`."""
    return f"{device_root(camera)}/overlay/{path_part(domain)}"


def metric_path(name: str, domain: str) -> str:
    return f"/metrics/{path_part(name)}/{path_part(domain)}"


def stage_path(domain: str) -> str:
    return f"/stage/{path_part(domain)}"


def flag_path(name: str, domain: str) -> str:
    return f"/flags/{path_part(name)}/{path_part(domain)}"


def events_path(domain: str) -> str:
    return f"/events/{path_part(domain)}"


def pose_path(name: str, domain: str) -> str:
    return f"/world/{path_part(domain)}/{path_part(name)}"


# ── added 2026-12-01 (adds-only): what a pick loop also shows - one state lane per component, a depth camera, a grasp, a
# cycle's card, the arm itself. WHY lanes beside /stage: a pick loop runs several parts at once (the arm moves while the
# planner plans and the camera looks); one stage lane cannot say that, one lane per part can (pick_loop_agent's lanes).
URDF_ENTITY = "robot"  # the URDF's geometry and joint transforms (replay's spelling, moved here so the Recorder shares it)
BASE_FRAME = "base_link"  # the URDF's root link: points, grasps and frusta logged in base_link carry this CoordinateFrame


def lane_path(component: str, domain: str) -> str:
    """A component's state lane (arm, claw, camera, planner, loop): `/lanes/<component>/<domain>`."""
    return f"/lanes/{path_part(component)}/{path_part(domain)}"


def depth_path(camera: str, domain: str) -> str:
    return f"{device_root(camera)}/depth/{path_part(domain)}"


def points_path(camera: str, domain: str) -> str:
    """A camera's cloud in base_link (pointcloud.py's POINTS_ENTITY is this for overhead_d435 / real)."""
    return f"{device_root(camera)}/points/{path_part(domain)}"


def frustum_path(camera: str, domain: str) -> str:
    return f"{device_root(camera)}/frustum/{path_part(domain)}"


def grasp_path(name: str, domain: str) -> str:
    """A grasp drawn in base_link (the jaws and their approach): beside the poses, `/world/<domain>/<name>`."""
    return pose_path(name, domain)


def note_path(name: str, domain: str) -> str:
    """A markdown card (a cycle's outcome and why): `/notes/<name>/<domain>`."""
    return f"/notes/{path_part(name)}/{path_part(domain)}"


def arm_joint_path(joint: str) -> str:
    return f"/{URDF_ENTITY}/joint_transforms/{path_part(joint)}"


def viewer_url(grpc_port: int, web_port: int) -> str:
    """The web viewer pointed at the gRPC proxy, e.g. http://127.0.0.1:9090/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A9876%2Fproxy."""
    proxy = f"rerun+http://{LOOPBACK}:{grpc_port}/proxy"
    return f"http://{LOOPBACK}:{web_port}/?url={quote(proxy, safe='')}"
