"""The stock bam_live_viewer (Viser) on ANY robot's live Foxglove door, plus a "Teleop" panel when that door takes commands.

Runs in the bam_live_viewer venv (viser, viser_3d_viewer, bam_cad_descriptions); it is just one more client of the robot's
Foxglove WebSocket server (data_recorder.attach), like the Foxglove app and the Rerun backend.

    # the simulated arm and this viewer together, one line: view + drive
    env -u VIRTUAL_ENV uv run --directory /home/bam/bam_ws/src/dev/bam_live_viewer --no-sync python /home/bam/data_recorder/examples/teleop_viser.py --start-sim
    # a sim already running (examples/teleop_sim.py prints its ws:// URL)
    env -u VIRTUAL_ENV uv run --directory /home/bam/bam_ws/src/dev/bam_live_viewer --no-sync python /home/bam/data_recorder/examples/teleop_viser.py --url ws://127.0.0.1:<sim port>
    # the REAL arm through the always-on recorder: view only, never a command
    env -u VIRTUAL_ENV uv run --directory /home/bam/bam_ws/src/dev/bam_live_viewer --no-sync python /home/bam/data_recorder/examples/teleop_viser.py --url ws://127.0.0.1:8765 --view-only

How the viewer is fed (data_recorder.joint_state_feed has the mapping and what cannot be mapped): /servo/state (+ the boards'
/devices/can_NN) -> its `bam-joint-state/1` + an identity `bam-homed/1`, written atomically into a PRIVATE state dir
($XDG_RUNTIME_DIR/data-recorder/viser-<port> unless --state-dir). WHY a private dir, never ~/.local/state/bam_viewer: that
one is the rig's own seam (bam_rack_twin writes it, the standalone viewer on 8090 reads it); a second writer would make the
standalone viewer draw another robot. WHY the file seam and not a new viewer: the viewer stays stock (bam_ws is not edited);
the seam is its documented input (docs/SEAM.md).

Teleop panel (only when the server offers clientPublish and --view-only is not given): Enable / Stop, a joint, a jog speed,
"Jog - (1 s)" / "Jog + (1 s)" (re-sent every 0.1 s for 1 s, so the robot's 0.5 s deadman stops the joint if this viewer
dies mid-jog), a target in degrees and "Go to target". Status shows the connection and the robot's arbiter (/teleop/state).

Claw drag (the same panel, "Claw" rows; the stock Viser pattern gizmo -> IK -> joint targets): a transform gizmo sits on the
claw's grasp centre. Dragging it solves bam_fb_v2's own IK in THIS process (examples/teleop_claw.py: bam_ws
docs/robot_reach_bam_fb_v2/arm.py, every branch, nearest to the arm's current joints) and sends ONE `follow` joint_target for
the six arm joints, carrying the asked `claw_pose`. Hold-to-move: commands go out only while the gizmo is held AND the robot
says it is enabled, at most every CLAW_SEND_S, only when the pose changed; an unreachable pose sends nothing and the panel says
why in words; on release (and on Stop) the gizmo snaps back to where the claw IS (forward kinematics of the measured joints),
and with "Follow claw" on it keeps riding the real claw. The robot side refuses a follow step over its per-command limit.

poll_bus is always False: this viewer never opens a CAN bus or a camera.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

DATA_RECORDER_SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(DATA_RECORDER_SRC))

from data_recorder import teleop  # noqa: E402
from data_recorder.attach import Attach  # noqa: E402
from data_recorder.joint_state_feed import JointStateFeed, write_atomic  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))

WRITE_EVERY_S = 0.05  # the viewer ticks at 20 Hz; writing faster only churns the file
JOG_FOR_S = 1.0
JOG_REFRESH_S = 0.1  # under teleop.DEADMAN_S, so a held jog never lapses while this viewer lives
CLAW_SEND_S = 0.1  # WHY ~10 Hz: the usual hold-to-move / servoing command rate; the IK takes ~35 ms, well inside it
CLAW_FOLLOW_SPEED_RAD_S = math.radians(60.0)  # the ramp speed a follow target asks for (the robot's step limit bounds each one)
GIZMO_SCALE_M = 0.15


def _free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def _age(seconds: float | None) -> str:
    if seconds is None:
        return "—"
    return f"{seconds:.1f} s" if seconds < 90 else f"{seconds / 60:.0f} min"


class Feeder:
    """attach -> JointStateFeed -> the private state dir; keeps the latest /teleop/state and counts for the proof log."""

    def __init__(self, robot: Attach, feed: JointStateFeed, joints_path: Path, homed_path: Path, proof_log: Path | None) -> None:
        self.robot = robot
        self.feed = feed
        self.joints_path = joints_path
        self.homed_path = homed_path
        self.proof_log = proof_log
        self.teleop_state: dict | None = None
        self.teleop_state_at: float | None = None
        self.messages = 0
        self.writes = 0
        self.last_message_at: float | None = None
        self.positions: dict[str, float] = {}  # the latest measured joint angles (rad), for the claw's forward kinematics
        self.own_source: str | None = None
        self.last_refusal: tuple[float, str] | None = None  # (wall, reason) of the robot's last refusal of OUR command
        self._homed_joints: set[str] = set()
        self._written_at = 0.0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="viser-feeder", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)

    def _run(self) -> None:
        log = self.proof_log.open("a") if self.proof_log else None
        try:
            while not self._stop.is_set():
                message = self.robot.next(timeout_s=0.2)
                if message is None:
                    continue
                if message.topic == teleop.STATE_TOPIC:
                    self.teleop_state, self.teleop_state_at = message.data, time.time()
                    continue
                if message.topic == teleop.COMMAND_TOPIC:  # the robot's record of every command: keep our own refusals
                    record = message.data if isinstance(message.data, dict) else {}
                    if record.get("source") == self.own_source and record.get("accepted") is False:
                        self.last_refusal = (time.time(), str(record.get("reason")))
                    continue
                if message.topic == "/servo/state" and isinstance(message.data, dict):
                    names, values = message.data.get("name") or [], message.data.get("position") or []
                    self.positions.update({name: float(value) for name, value in zip(names, values) if value is not None})
                if not self.feed.offer(message.topic, message.data, message.log_time):
                    continue
                self.messages += 1
                self.last_message_at = time.time()
                if log is not None and message.topic == "/servo/state":
                    log.write(json.dumps({"kind": "received", "wall": message.received, "stamp": self.feed.last_stamp,
                                          "name": message.data.get("name"), "position": message.data.get("position")}) + "\n")
                if self.feed.joints_seen != self._homed_joints:
                    self._homed_joints = set(self.feed.joints_seen)
                    write_atomic(self.homed_path, self.feed.homed())
                now = time.monotonic()
                if now - self._written_at >= WRITE_EVERY_S:
                    self._written_at = now
                    write_atomic(self.joints_path, self.feed.joint_state())
                    self.writes += 1
        finally:
            if log is not None:
                log.close()


class TeleopPanel:
    """The "Teleop" folder: it publishes the teleop envelope through attach, like any other client."""

    def __init__(self, server, robot: Attach, viewer, feeder: Feeder, source: str, commands: bool) -> None:
        self.robot = robot
        self.viewer = viewer
        self.feeder = feeder
        self.source = source
        self.commands = commands
        self.sent = 0
        self._jog_until = 0.0
        self._jog: tuple[str, float] | None = None
        self._lock = threading.Lock()
        self.on_stop = None
        gui = server.gui
        roles = {a.joint: a.role for a in viewer.actuated}
        self.labels = {f"{roles.get(j, j)} · {j}": j for j in [a.joint for a in viewer.actuated]}
        self.folder = gui.add_folder("Teleop", expand_by_default=True, order=5.0)
        with self.folder:
            self.status = gui.add_markdown("connecting…")
            if commands:
                robot.advertise(teleop.COMMAND_TOPIC, schema_name=teleop.SCHEMA_NAME, schema=teleop.SCHEMA)
                self.enable_button = gui.add_button("Enable", color="green")
                self.stop_button = gui.add_button("Stop", color="red")
                self.joint = gui.add_dropdown("Joint", options=tuple(self.labels), initial_value=next(iter(self.labels)))
                self.speed = gui.add_slider("Jog speed (deg/s)", min=2.0, max=60.0, step=1.0, initial_value=20.0)
                self.jog_minus = gui.add_button("Jog − (1 s)")
                self.jog_plus = gui.add_button("Jog + (1 s)")
                self.target = gui.add_number("Target (deg)", initial_value=0.0, step=1.0)
                self.go = gui.add_button("Go to target")
                self.enable_button.on_click(lambda _event: self.send({"kind": "enable"}))
                self.stop_button.on_click(lambda _event: self.stop())
                self.jog_minus.on_click(lambda _event: self.start_jog(-1.0))
                self.jog_plus.on_click(lambda _event: self.start_jog(+1.0))
                self.go.on_click(lambda _event: self.send({"kind": "joint_target",
                                                           "positions": {self.labels[self.joint.value]: math.radians(float(self.target.value))}}))
                threading.Thread(target=self._jog_loop, name="viser-jog", daemon=True).start()
        self.last_result = ""

    def send(self, body: dict) -> None:
        envelope = {"source": self.source, **body}
        ok = self.robot.publish(teleop.COMMAND_TOPIC, envelope)
        self.sent += ok
        self.last_result = f"sent {body['kind']}" if ok else f"NOT sent ({body['kind']}): not connected"

    def stop(self) -> None:
        with self._lock:
            self._jog = None  # WHY first: a jog this viewer is refreshing must not outlive the stop it just sent
        self.send({"kind": "stop"})
        if self.on_stop is not None:
            self.on_stop()  # the claw gizmo snaps back onto the claw

    def start_jog(self, sign: float) -> None:
        joint = self.labels[self.joint.value]
        with self._lock:
            self._jog = (joint, sign * math.radians(float(self.speed.value)))
            self._jog_until = time.monotonic() + JOG_FOR_S

    def _jog_loop(self) -> None:
        while True:
            with self._lock:
                jog = self._jog if time.monotonic() < self._jog_until else None
                if jog is None:
                    self._jog = None
            if jog is not None:
                self.send({"kind": "jog", "joint": jog[0], "velocity": jog[1]})
            time.sleep(JOG_REFRESH_S)

    def refresh(self) -> None:
        robot, feeder = self.robot, self.feeder
        link = "🟢 connected" if robot.connected.is_set() else f"🔴 disconnected ({robot.last_error or '…'})"
        age = None if feeder.last_message_at is None else time.time() - feeder.last_message_at
        lines = [f"**{link}** · `{robot.url}` · {robot.server_info.get('name', '?')}",
                 f"joint states: {feeder.messages} · last {_age(age)} ago" + (" ⏸ stale" if age is None or age > 2.0 else "")]
        if not self.commands:
            lines.append("**view only**: " + ("--view-only" if "clientPublish" in robot.capabilities else
                                             "this server accepts no commands (no clientPublish)"))
        else:
            state = feeder.teleop_state
            if state is None:
                lines.append("robot arbiter: no /teleop/state yet")
            else:
                jogs = ", ".join(f"{j} {v['velocity_deg_s']:+.0f}°/s ({v['source']})" for j, v in state.get("jogs", {}).items())
                lines.append(f"robot: **{'ENABLED' if state.get('enabled') else 'disabled'}** · last {state.get('last_kind') or '—'}"
                             f" from {state.get('last_source') or '—'}" + (f" · jogging {jogs}" if jogs else ""))
            lines.append(f"this viewer: source `{self.source}`, {self.sent} sent · {self.last_result or '—'}")
        self.status.content = "<br>".join(lines)


class ClawDrag:
    """The claw gizmo (module doc): drag -> IK here -> one follow joint_target through the panel's attach."""

    def __init__(self, server, panel: TeleopPanel, feeder: Feeder, proof_log: Path | None) -> None:
        from teleop_claw import ARM_JOINTS, ClawKinematics, pose_matrix, wxyz_from_matrix

        self.panel = panel
        self.feeder = feeder
        self.kinematics = ClawKinematics()
        self.arm_joints = ARM_JOINTS
        self.pose_matrix = pose_matrix
        self.wxyz_from_matrix = wxyz_from_matrix
        self.proof_log = proof_log.open("a") if proof_log else None
        self._log_lock = threading.Lock()
        self._lock = threading.Lock()
        self.dragging = False
        self.dragged: tuple[tuple[float, ...], tuple[float, ...]] | None = None  # (position, wxyz) while held
        self.release: tuple[tuple[float, ...], tuple[float, ...]] | None = None  # the release pose, sent once if it was not
        self._sent_pose: tuple | None = None
        self.claw_pose = None  # 4x4 numpy array: where the claw IS (FK of the measured joints), base_link
        self.verdict = "—"
        self.sent = 0
        gui = server.gui
        with panel.folder:
            self.follow_box = gui.add_checkbox("Follow claw", initial_value=True,
                                               hint="the gizmo rides the real claw when you are not dragging it")
            self.lock_rotation = gui.add_checkbox("Lock claw orientation", initial_value=False,
                                                  hint="drag position only (the IK solves full pose; this keeps the claw's angle)")
            self.claw_md = gui.add_markdown("claw: waiting for joint states…")
        # WHY depth_test=False: the gizmo sits inside the claw's meshes; it must stay grabbable from every angle
        self.gizmo = server.scene.add_transform_controls("/claw_target", scale=GIZMO_SCALE_M, line_width=4.0, depth_test=False,
                                                         disable_sliders=False, visible=False)
        self.gizmo.on_update(self._on_gizmo)
        self.lock_rotation.on_update(lambda _event: setattr(self.gizmo, "disable_rotations", bool(self.lock_rotation.value)))
        threading.Thread(target=self._send_loop, name="viser-claw", daemon=True).start()

    def log(self, row: dict) -> None:
        if self.proof_log is None:
            return
        with self._log_lock:
            self.proof_log.write(json.dumps({"kind": "claw", "wall": time.time(), **row}, default=float) + "\n")
            self.proof_log.flush()

    async def _on_gizmo(self, event) -> None:
        # WHY async (awaited on viser's loop, nothing awaited inside): viser keeps start / update / end in order only for async
        # callbacks; a threadpool "start" landing after its "end" would leave the gizmo marked held
        position = tuple(float(v) for v in event.target.position)
        wxyz = tuple(float(v) for v in event.target.wxyz)
        with self._lock:
            if event.phase == "start":
                self.dragging = True
            if event.phase in ("start", "update"):
                self.dragged = (position, wxyz)
            if event.phase == "end":
                self.dragging = False
                self.dragged = None
                # WHY one last send: the release pose is the end of the drag; at ~10 Hz the last update may not have gone out
                self.release = (position, wxyz) if (position, wxyz) != self._sent_pose else None
        self.log({"event": f"drag_{event.phase}", "position": position, "wxyz": wxyz})
        if event.phase == "end":
            self.snap_back("released")

    def stopped(self) -> None:
        """Stop was pressed here: drop a pending release send, put the gizmo back on the claw."""
        with self._lock:
            self.release = None
            self._sent_pose = self.dragged
        self.snap_back("stop")

    def snap_back(self, why: str) -> None:
        """The gizmo back onto the claw's actual pose (FK of the measured joints)."""
        pose = self.claw_pose
        if pose is None:
            return
        with self._lock:
            if self.dragging:
                return
            self.gizmo.position = tuple(float(v) for v in pose[:3, 3])
            self.gizmo.wxyz = self.wxyz_from_matrix(pose[:3, :3])
        if why != "follow":  # the 10 Hz follow is in the "drawn" rows' gizmo field; log the snaps that answer an event
            self.log({"event": "snap_back", "why": why, "position": pose[:3, 3].tolist()})

    def _near(self) -> dict[str, float]:
        """Where the robot is told to be (the arbiter's setpoint) if known, else where it is: the IK picks the branch nearest
        it, the same reference the robot's step limit checks against."""
        near = dict(self.feeder.positions)
        state = self.feeder.teleop_state or {}
        for joint, value in (state.get("setpoint_deg") or {}).items():
            near[joint] = math.radians(float(value))
        return near

    def _send_loop(self) -> None:
        while True:
            time.sleep(CLAW_SEND_S)
            with self._lock:
                held = self.dragged if self.dragging else self.release
                self.release = None
                if held is None or held == self._sent_pose:
                    continue
                self._sent_pose = held
            state = self.feeder.teleop_state or {}
            if not state.get("enabled"):
                self.verdict = "robot not enabled: nothing sent (press Enable)"
                self.log({"event": "not_sent", "why": "not enabled", "position": held[0]})
                continue
            target = self.pose_matrix(*held)
            started = time.monotonic()
            solution = self.kinematics.solve(target, self._near())  # WHY in the cockpit: the stock Viser gizmo -> IK -> joints
            solve_ms = 1000.0 * (time.monotonic() - started)
            if solution.positions is None:
                self.verdict = f"**{solution.reason}** — nothing sent"
                self.log({"event": "unreachable", "position": held[0], "wxyz": held[1], "reason": solution.reason,
                          "solve_ms": solve_ms})
                continue
            # WHY one joint_target for all six arm joints: the solved pose is one instant; per-joint commands could be split
            # by the arbiter's last-writer rule. The claw joint (revolute_5) is never touched by a claw-pose drag.
            self.panel.send({"kind": "joint_target", "positions": solution.positions, "speed": CLAW_FOLLOW_SPEED_RAD_S,
                             "follow": True, "claw_pose": {"position": list(held[0]), "wxyz": list(held[1])}})
            self.sent += 1
            self.verdict = f"reachable · sent (largest joint step {solution.largest_step_deg:.1f}°)"
            self.log({"event": "sent", "position": held[0], "wxyz": held[1], "positions": solution.positions,
                      "ik_error_mm": solution.position_error_mm, "ik_error_deg": solution.rotation_error_deg,
                      "largest_step_deg": solution.largest_step_deg, "solve_ms": solve_ms})

    def refresh(self) -> None:
        """At the panel's 10 Hz: the claw's actual pose from the measured joints; the gizmo follows it unless held."""
        positions = self.feeder.positions
        if all(joint in positions for joint in self.arm_joints):
            self.claw_pose = self.kinematics.pose(positions)
        pose = self.claw_pose
        if pose is not None and not self.gizmo.visible:
            self.gizmo.visible = True
            self.snap_back("first joint state")
        elif pose is not None and self.follow_box.value and not self.dragging:
            self.snap_back("follow")
        here = "—" if pose is None else " ".join(f"{1000 * v:+.0f}" for v in pose[:3, 3])
        lines = [f"claw (grasp centre, base_link): **{here} mm**",
                 f"gizmo: {'**held**' if self.dragging else 'free'} · {self.verdict} · {self.sent} sent"]
        refusal = self.feeder.last_refusal
        if refusal is not None and time.time() - refusal[0] < 5.0:
            lines.append(f"robot refused: {refusal[1]}")
        self.claw_md.content = "<br>".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--url", default=None, help="the robot's Foxglove WebSocket, e.g. ws://127.0.0.1:8765")
    parser.add_argument("--start-sim", action="store_true",
                        help="start examples/teleop_sim.py first (its own ports) and drive it; stopped when this viewer stops")
    parser.add_argument("--port", type=int, default=0, help="viser port (0 = a free one; printed)")
    parser.add_argument("--state-dir", type=Path, default=None, help="private viewer state dir (default under $XDG_RUNTIME_DIR)")
    parser.add_argument("--view-only", action="store_true", help="never show the Teleop controls or advertise a command topic")
    parser.add_argument("--source", default=None, help="the name this viewer signs its commands with (default viser-<host>)")
    parser.add_argument("--camera", action="store_true", help="draw the D435 frustum from the rig's hand-eye file (real arm)")
    parser.add_argument("--proof-log", type=Path, default=None, help="append what arrived and what was drawn, as JSON lines")
    parser.add_argument("--title", default=None)
    parser.add_argument("--no-claw", action="store_true", help="no claw gizmo (joint controls only)")
    parser.add_argument("--proof-camera", default=None,
                        help="test hook: 'px,py,pz,lx,ly,lz,fov_deg' camera (base_link, m) set on every client after it connects")
    args = parser.parse_args(argv)
    if (args.url is None) == (not args.start_sim):
        parser.error("give exactly one of --url or --start-sim")
    sim = start_sim() if args.start_sim else None
    if sim is not None:
        args.url = sim[1]
    try:
        return run(args)
    finally:
        if sim is not None:
            stop_sim(sim[0])


def install_proof_camera(server, spec: str, proof_log: Path | None) -> None:
    """Test hook for the browser proof: every client's camera at a known pose (so a script can project the gizmo to pixels).
    Set twice after connect, because the viewer homes each new client's camera itself."""
    values = [float(v) for v in spec.split(",")]
    position, look_at, fov = tuple(values[0:3]), tuple(values[3:6]), math.radians(values[6])

    def place(client) -> None:
        for delay in (1.5, 2.5):
            time.sleep(delay)
            with client.atomic():
                client.camera.up_direction = (0.0, 0.0, 1.0)
                client.camera.position = position
                client.camera.look_at = look_at
                client.camera.fov = fov
        if proof_log is not None:
            with proof_log.open("a") as log:
                log.write(json.dumps({"kind": "camera", "wall": time.time(), "position": list(client.camera.position),
                                      "look_at": list(client.camera.look_at), "up": list(client.camera.up_direction),
                                      "fov_rad": float(client.camera.fov), "aspect": float(client.camera.aspect)}) + "\n")

    server.on_client_connect(lambda client: threading.Thread(target=place, args=(client,), daemon=True).start())


def start_sim() -> tuple[subprocess.Popen, str]:
    """examples/teleop_sim.py in the data_recorder venv, as OUR child: (process, its Foxglove ws:// URL).
    WHY here: one line starts the sim and its teleop viewer together (Zach's rule: two servers, one launcher)."""
    status = Path(tempfile.mkdtemp(prefix="teleop-sim-")) / "status.json"
    python = Path(__file__).resolve().parents[1] / ".venv" / "bin" / "python"
    process = subprocess.Popen([str(python), str(Path(__file__).with_name("teleop_sim.py")), "--status-file", str(status)],
                               start_new_session=True)
    deadline = time.time() + 90
    while time.time() < deadline:
        if status.exists():
            doors = json.loads(status.read_text())
            print(f"[teleop-viser] sim up (pid {process.pid}): Rerun {doors['rerun']}", file=sys.stderr, flush=True)
            return process, doors["foxglove"]
        if process.poll() is not None:
            raise SystemExit(f"teleop_sim.py exited {process.returncode} before it was up")
        time.sleep(0.25)
    stop_sim(process)
    raise SystemExit("teleop_sim.py did not come up within 90 s")


def stop_sim(process: subprocess.Popen) -> None:
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)  # its own session: the sandboxed MuJoCo child goes with it
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def run(args: argparse.Namespace) -> int:
    import viser  # noqa: F401 - the server is viser's (built by bam_live_viewer); viser_robot_viewers' check reads this import

    port = args.port or _free_port()
    runtime = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/tmp/{os.getuid()}")
    state_dir = (args.state_dir or runtime / "data-recorder" / f"viser-{port}").resolve()
    state_dir.mkdir(parents=True, exist_ok=True)
    os.environ["BAM_VIEWER_STATE_DIR"] = str(state_dir)  # WHY: anything in the viewer that resolves paths itself stays private too
    os.environ.setdefault("MUJOCO_GL", "egl")
    from bam_live_viewer.app import LiveViewer, Sources
    from bam_live_viewer.paths import hand_eye_path

    sources = Sources(joints_path=state_dir / "joints.json", layers_dir=state_dir / "layers", homed_path=state_dir / "homed.json",
                      hand_eye_path=hand_eye_path() if args.camera else state_dir / "no-hand-eye.json",
                      bus_lock=state_dir / "bus.lock")
    robot = Attach(args.url, name="viser")
    name = robot.server_info.get("name", args.url)
    viewer = LiveViewer(port=port, sources=sources, poll_bus=False, title=args.title or f"{name} · live (Viser)")
    can_by_joint = {a.joint: a.can_id for a in viewer.actuated}
    feed = JointStateFeed(can_by_joint, source=f"attach {args.url} /servo/state")
    robot.subscribe("/servo/state", teleop.STATE_TOPIC, *(f"/devices/can_{can}" for can in sorted(set(can_by_joint.values()))))
    feeder = Feeder(robot, feed, sources.joints_path, sources.homed_path, args.proof_log)
    commands = "clientPublish" in robot.capabilities and not args.view_only
    panel = TeleopPanel(viewer.server, robot, viewer, feeder, args.source or f"viser-{socket.gethostname()}", commands)
    feeder.own_source = panel.source
    claw = ClawDrag(viewer.server, panel, feeder, args.proof_log) if commands and not args.no_claw else None
    if claw is not None:
        robot.subscribe(teleop.COMMAND_TOPIC)
        panel.on_stop = claw.stopped
    if args.proof_camera:
        install_proof_camera(viewer.server, args.proof_camera, args.proof_log)
    feeder.start()
    stop = threading.Event()

    def panel_loop() -> None:
        drawn_log = args.proof_log.open("a") if args.proof_log else None
        try:
            while not stop.wait(0.1):
                try:
                    panel.refresh()
                    if claw is not None:
                        claw.refresh()
                except Exception as error:  # noqa: BLE001 - shown, never fatal
                    panel.status.content = f"⚠ panel: {type(error).__name__}: {error}"
                if drawn_log is not None:  # what the viewer DREW (its own posed values and ages), not what we fed it
                    views = getattr(viewer, "views", None) or []
                    drawn_log.write(json.dumps({"kind": "drawn", "wall": time.time(),
                                                "joints": {v.actuated.joint: v.joint_rad for v in views if v.sample is not None},
                                                "age_s": {v.actuated.joint: v.age_s for v in views if v.sample is not None},
                                                "sample_wall": {v.actuated.joint: v.sample.wall for v in views if v.sample is not None},
                                                **({"gizmo": [float(v) for v in claw.gizmo.position],
                                                    "gizmo_wxyz": [float(v) for v in claw.gizmo.wxyz], "held": claw.dragging}
                                                   if claw is not None else {})})
                                     + "\n")
                    drawn_log.flush()
        finally:
            if drawn_log is not None:
                drawn_log.close()

    threading.Thread(target=panel_loop, name="viser-panel", daemon=True).start()
    print(f"[teleop-viser] attached to {args.url} ({name}); commands {'ON' if commands else 'off'}; state dir {state_dir}",
          file=sys.stderr, flush=True)
    print(f"[teleop-viser] http://127.0.0.1:{port}", flush=True)

    def on_stop() -> None:
        stop.set()
        feeder.stop()
        robot.close()

    viewer.viewer.on_stop(on_stop)
    viewer.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
