"""The cockpit's claw IK (examples/teleop_claw.py over bam_ws docs/robot_reach_bam_fb_v2/arm.py) and the sim's ground-truth claw.

Runs in the bam_live_viewer venv (numpy, mujoco); skipped where robot_reach / arm.py / its baked geometry are missing:

    env -u VIRTUAL_ENV uv run --directory /home/bam/bam_ws/src/dev/bam_live_viewer --no-sync python -m pytest /home/bam/data_recorder/tests/test_teleop_claw.py -q
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
sys.path.insert(0, str(EXAMPLES))
if not Path("/home/bam/robot_reach/src/robot_reach").exists() or not Path("/home/bam/bam_ws/docs/robot_reach_bam_fb_v2/arm.py").exists():
    pytest.skip("robot_reach or bam_ws arm.py not checked out", allow_module_level=True)
teleop_claw = pytest.importorskip("teleop_claw")
if not teleop_claw.bam_fb_v2_arm.GEOMETRY.exists():
    pytest.skip("arm.py's geometry.npz not baked", allow_module_level=True)

SIM_MODEL = Path("/home/bam/robot_controllers/src/robot_controllers/bench/models/bam_fb_v2_bare.xml")


@pytest.fixture(scope="module")
def kinematics():
    return teleop_claw.ClawKinematics()


@pytest.fixture(scope="module")
def home(kinematics):
    return dict(zip(teleop_claw.ARM_JOINTS, teleop_claw.bam_fb_v2_arm.home(kinematics.model)))


def _turned(pose, axis, degrees):
    """`pose` turned about its own axis (0 x, 1 y, 2 z) by `degrees`."""
    angle = math.radians(degrees)
    c, s = math.cos(angle), math.sin(angle)
    turn = {0: ((1, 0, 0), (0, c, -s), (0, s, c)), 1: ((c, 0, s), (0, 1, 0), (-s, 0, c)), 2: ((c, -s, 0), (s, c, 0), (0, 0, 1))}[axis]
    out = pose.copy()
    out[:3, :3] = pose[:3, :3] @ np.array(turn)
    return out


def test_ik_round_trip_lands_within_1_mm_and_1_degree_for_reachable_claw_poses(kinematics, home):
    start = kinematics.pose(home)
    asked_poses = []
    for offset_mm in ((0, 0, 0), (50, 0, 0), (-40, 30, 0), (0, 50, 40), (30, 30, -60), (-60, 80, 30)):
        pose = start.copy()
        pose[:3, 3] += np.array(offset_mm) / 1000.0
        asked_poses.append(pose)
    asked_poses.append(_turned(start, 2, -25.0))  # yaw the claw about its approach axis (+25 puts W3 past its stop here)
    asked_poses.append(_turned(start, 0, -15.0))  # tilt it (+15 needs J1 past 0 deg here)
    for asked in asked_poses:
        solution = kinematics.solve(asked, home)
        assert solution.positions is not None, (asked[:3, 3], solution.reason)
        reached = kinematics.pose(solution.positions)  # FK of the answer, independently of the solve's own check
        position_mm, rotation_deg = teleop_claw.pose_error(asked, reached)
        assert position_mm < 1.0 and rotation_deg < 1.0, (asked[:3, 3], position_mm, rotation_deg)
        assert set(solution.positions) == set(teleop_claw.ARM_JOINTS)
        assert np.all(np.array(list(solution.positions.values())) >= teleop_claw.LOWER - 1e-9)
        assert np.all(np.array(list(solution.positions.values())) <= teleop_claw.UPPER + 1e-9)


def test_the_nearest_branch_is_picked_so_a_small_drag_is_a_small_joint_step(kinematics, home):
    asked = kinematics.pose(home)
    asked[:3, 3] += (0.005, 0.0, 0.0)  # 5 mm
    solution = kinematics.solve(asked, home)
    assert solution.positions is not None and solution.largest_step_deg < 5.0, solution


def test_unreachable_claw_poses_return_no_joints_and_say_why_in_words(kinematics, home):
    start = kinematics.pose(home)
    far = start.copy()
    far[:3, 3] += (0.0, 0.0, -0.8)  # 0.8 m below the arm's reach
    solution = kinematics.solve(far, home)
    assert solution.positions is None and solution.reason.startswith("unreachable:") and "reach" in solution.reason
    behind = start.copy()
    behind[:3, 3] += (0.0, -0.06, 0.0)  # J1 would have to pass 0 deg (arm.py admits the pan over [-90, 0] deg only)
    solution = kinematics.solve(behind, home)
    assert solution.positions is None and "J1 (revolute_3" in solution.reason, solution
    flipped = _turned(start, 0, 180.0)  # the claw pointing straight UP at the same place: past the wrist's stops
    solution = kinematics.solve(flipped, home)
    assert solution.positions is None and solution.reason.startswith("unreachable:"), solution


def test_quaternion_helpers_round_trip(kinematics, home):
    pose = _turned(kinematics.pose(home), 1, 33.0)
    back = teleop_claw.matrix_from_wxyz(teleop_claw.wxyz_from_matrix(pose[:3, :3]))
    assert np.abs(back - pose[:3, :3]).max() < 1e-12


def test_the_sims_tool_offset_is_arm_pys_grasp_centre_on_the_sim_models_own_wrist_body(kinematics, home):
    """teleop_sim.TOOL_IN_WRIST_BODY (the sim publishes the claw MuJoCo has with it) vs arm.py's tree and vs MuJoCo on the sim's
    own MJCF: the ruler for 'asked vs actual' must be the IK's tool point, on the body the physics moves."""
    import teleop_sim

    sim_tool = np.array(teleop_sim.TOOL_IN_WRIST_BODY)
    assert np.abs(kinematics.tool_in_wrist_body(home) - sim_tool).max() < 2e-6  # 6 decimals: 1 um
    mujoco = pytest.importorskip("mujoco")
    if not SIM_MODEL.exists():
        pytest.skip("robot_controllers' bam_fb_v2_bare.xml not checked out")
    model = mujoco.MjModel.from_xml_path(str(SIM_MODEL))
    data = mujoco.MjData(model)
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    wrist = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, teleop_sim.WRIST_BODY)
    arm_model = kinematics.model
    rng = np.random.default_rng(7)
    start = np.array([home[joint] for joint in teleop_claw.ARM_JOINTS])
    worst_mm, checked = 0.0, 0
    for _ in range(60):
        joints = start + rng.normal(0.0, 0.3, 6)
        qpos, closes = arm_model.qpos(joints[None])  # every MJCF joint, the five-bar's passives from the bench's closure
        if not closes[0]:
            continue
        for index in range(model.njnt):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, index)
            data.qpos[model.jnt_qposadr[index]] = qpos[0, int(arm_model.z[f"qadr_{name}"])]
        mujoco.mj_forward(model, data)
        assert np.abs(data.efc_pos[:3]).max() < 1e-6  # the sim MJCF's loop constraint agrees with the bench's closure
        base_rotation = data.xmat[base].reshape(3, 3)
        body = np.eye(4)
        body[:3, :3] = base_rotation.T @ data.xmat[wrist].reshape(3, 3)
        body[:3, 3] = base_rotation.T @ (data.xpos[wrist] - data.xpos[base])
        claw_mujoco = body @ sim_tool
        claw_ik = kinematics.pose(dict(zip(teleop_claw.ARM_JOINTS, joints)))
        position_mm, rotation_deg = teleop_claw.pose_error(claw_ik, claw_mujoco)
        worst_mm = max(worst_mm, position_mm)
        assert rotation_deg < 0.01
        checked += 1
    assert checked >= 30 and worst_mm < 0.01, (checked, worst_mm)
