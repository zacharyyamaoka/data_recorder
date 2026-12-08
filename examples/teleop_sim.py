"""A simulated bam_fb_v2 you can drive from any client at once: Viser, the Foxglove app, a script. Never the real arm.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/examples/teleop_sim.py
    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/examples/teleop_sim.py --seconds 120 --status-file /tmp/sim.json

It prints its OWN live doors (free ports, never the always-on service's 8765 / 9090 / 9877):

    [teleop-sim] Rerun     http://127.0.0.1:<web>/?url=rerun%2Bhttp...      watch only
    [teleop-sim] Foxglove  ws://127.0.0.1:<port>                            watch + publish /teleop/command

What runs where:

    sim2real venv inside no_device_run.py (no devices)       data_recorder venv (this file's `main`)
    -----------------------------------------------          ------------------------------------------------------------
    `produce_teleop()`: the bam_fb_v2 MuJoCo twin             runs.record(kind="sim", robot="bam_fb_v2", backend="mujoco")
    (sim2real MjcfConfig, host PD, gravity), holding the  <-  + live Rerun (own server) + live Foxglove (own server, client
    setpoint it last read on stdin; one JSON line per         publish ON) -> teleop.Arbiter on /teleop/command
    state / command out on stdout                         ->  run.log("/servo/state"), run.event("teleop.<kind>"), ...

WHY the real MuJoCo plant and not a kinematic follower: examples/sim_device.py already runs it sandboxed in ~0.6 s start-up,
and a stdin setpoint is the whole command input it needed. The setpoint moves smoothly because the ARBITER moves it (jogs
integrate, targets ramp at their speed); the plant's PD and the drives' torque limits (the model's actuatorfrcrange) do the
rest, so "the joint moved" is a physics answer, not an echo of the command.

WHY own ports and never the service's: the always-on recorder is the REAL arm's door and has no command path; a teleop demo
must not share or shadow it (rules: data_recorder docs/TELEOP.md).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any, TextIO

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_device import BACKEND, JOINTS, MODEL, NO_DEVICE_RUN, ROBOT, SIM_PYTHON, STIFFNESS, DAMPING  # noqa: E402

STATE_TOPIC = "/servo/state"
SERVO_COMMAND_TOPIC = "/servo/command"
LOG_RATE_HZ = 50.0
TICK_S = 0.02  # the arbiter's tick (50 Hz): setpoint updates to the plant
TELEOP_STATE_EVERY_S = 0.1
CLAW_TOPIC = "/sim/claw"  # the grasp centre where MuJoCo HAS it (ground truth for the claw-drag proof), base_link, m
CLAW_TARGET_TOPIC = "/teleop/claw_target"  # what an accepted follow command asked for (its claw_pose), base_link, m
# WHY 10 deg: a follow target is re-sent at ~10 Hz from a dragged gizmo, so one command is a small step; 10 deg per command
# still lets the wrist follow a brisk drag (100 deg/s worth of commands, ramped at the target's speed) while an IK branch
# flip or a wrist singularity (tens of degrees in one solve) is refused. Zach asked for a per-command clamp; the number is
# this file's pick and a flag (--max-follow-step-deg), not a datasheet limit.
MAX_FOLLOW_STEP_DEG = 10.0
WRIST_BODY = "hard_stop_3"  # wrist 3's body in bam_fb_v2_bare.xml (its joint is revolute_17)
# The grasp centre in WRIST_BODY's frame: arm.py's tool point (bam_ws docs/robot_reach_bam_fb_v2, the open claw's grasp
# centre, the cockpit IK's tool) expressed in the sim MJCF's own wrist body. WHY a constant here: this file's venv has no
# arm.py; tests/test_teleop_claw.py recomputes it from arm.py AND from MuJoCo on this MJCF (measured rigid to 3e-6 mm over 167
# random poses, 2026-12-07) and fails if either drifts.
TOOL_IN_WRIST_BODY = ((-1.0, 0.0, 0.0, -0.003914),
                      (0.0, -0.350943, 0.936397, 0.148883),
                      (0.0, 0.936397, 0.350943, 0.034998),
                      (0.0, 0.0, 0.0, 1.0))


# ================================================================ the producer: sim2real venv, inside the sandbox


def _emit(out: TextIO, row: Mapping[str, Any]) -> None:
    out.write(json.dumps(row, separators=(",", ":")) + "\n")
    out.flush()


def produce_teleop(seconds: float, *, out: TextIO = sys.stdout, model: Path = MODEL) -> int:
    """Hold the setpoint last read on stdin ({"position": [rad x 7]} in JOINTS order) and stream state at LOG_RATE_HZ,
    paced to the wall clock. Ends at `seconds` (0 = never), on stdin EOF, or on SIGTERM."""
    import mujoco
    import numpy as np
    from robot_msgs.control import HardwareInterface, JointTable, Servo, ServoCommand
    from robot_msgs.robot import RobotConfig
    from sim2real.hardware import MjcfConfig

    table = JointTable(bus="sim", joints={joint: Servo(can_id=11 + index) for index, joint in enumerate(JOINTS)})
    interface = HardwareInterface.from_robot_description(None, MjcfConfig(model=str(model), gravity_compensation=True),
                                                         config=RobotConfig.for_hardware(f"{ROBOT}_sim", table))
    period = interface.period_s
    log_every = max(1, round(1.0 / (LOG_RATE_HZ * period)))
    stiffness, damping = np.array(STIFFNESS), np.array(DAMPING)
    # the robot's own limits, read from its model (never picked here): joint range and the drives' torque range
    mj_model = mujoco.MjModel.from_xml_path(str(model))
    limits, max_effort = {}, {}
    for joint in JOINTS:
        index = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_JOINT, joint)
        if mj_model.jnt_limited[index]:
            limits[joint] = [float(v) for v in mj_model.jnt_range[index]]
        if mj_model.jnt_actfrclimited[index]:
            max_effort[joint] = float(mj_model.jnt_actfrcrange[index][1])
    setpoint = interface.read().position.copy()
    backend = getattr(interface, "backend", None)
    claw_from = None  # (MjData, base body id, wrist body id) when the backend is MuJoCo's: the claw's ground-truth pose
    if hasattr(backend, "model") and hasattr(backend, "data"):
        base_id = mujoco.mj_name2id(backend.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        wrist_id = mujoco.mj_name2id(backend.model, mujoco.mjtObj.mjOBJ_BODY, WRIST_BODY)
        if base_id >= 0 and wrist_id >= 0:
            claw_from = (backend.data, base_id, wrist_id)
    tool = np.array(TOOL_IN_WRIST_BODY)
    _emit(out, {"kind": "hello", "t": time.time(), "robot": ROBOT, "backend": BACKEND, "joints": list(JOINTS), "period_s": period,
                "sandboxed": os.environ.get("BAM_LANE_NO_DEVICES") == "1", "model": str(model), "limits": limits,
                "max_effort": max_effort, "start": setpoint.tolist()})
    latest: list[Any] = [None]
    ended = threading.Event()

    def read_stdin() -> None:
        for line in sys.stdin:
            line = line.strip()
            if line.startswith("{"):
                try:
                    latest[0] = json.loads(line)
                except ValueError:
                    pass
        ended.set()

    threading.Thread(target=read_stdin, daemon=True).start()
    signal.signal(signal.SIGTERM, lambda *_: ended.set())
    wall_start = time.monotonic()
    epoch_start = time.time()
    step = 0
    try:
        while not ended.is_set():
            sim_t = step * period
            if seconds > 0 and sim_t >= seconds:
                break
            wanted = latest[0]
            if wanted is not None:
                latest[0] = None
                position = wanted.get("position")
                if isinstance(position, list) and len(position) == len(JOINTS):
                    setpoint = np.array(position, float)
            interface.write(ServoCommand(name=JOINTS, position=setpoint, stiffness=stiffness, damping=damping))
            step += 1
            if step % log_every == 0:
                state = interface.read()
                wall = epoch_start + step * period
                _emit(out, {"kind": "command", "t": wall, "name": list(JOINTS), "position": setpoint.tolist()})
                _emit(out, {"kind": "state", "t": wall, "name": list(state.name), "position": state.position.tolist(),
                            "velocity": state.velocity.tolist(), "effort": state.effort.tolist()})
                if claw_from is not None:
                    data, base_id, wrist_id = claw_from
                    base_rotation = data.xmat[base_id].reshape(3, 3)
                    wrist = np.eye(4)
                    wrist[:3, :3] = base_rotation.T @ data.xmat[wrist_id].reshape(3, 3)
                    wrist[:3, 3] = base_rotation.T @ (data.xpos[wrist_id] - data.xpos[base_id])
                    claw = wrist @ tool
                    _emit(out, {"kind": "claw", "t": wall, "position": claw[:3, 3].tolist(), "rotation": claw[:3, :3].ravel().tolist()})
            ahead = step * period - (time.monotonic() - wall_start)
            if ahead > 0:
                time.sleep(ahead)
    except BrokenPipeError:
        pass
    try:
        _emit(out, {"kind": "done", "t": epoch_start + step * period})
    except BrokenPipeError:
        pass
    return 0


def producer_command(seconds: float) -> list[str]:
    return ["/usr/bin/python3", "-I", str(NO_DEVICE_RUN), "--", str(SIM_PYTHON), "-I", str(Path(__file__).resolve()), "produce",
            "--seconds", repr(float(seconds))]


# ================================================================ the robot side: data_recorder venv


def _free_port() -> int:
    import socket

    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def joint_state(row: Mapping[str, Any]) -> dict[str, Any]:
    """The sim's state as the real arm's /servo/state message (sinks.FoxgloveTopics' data_recorder/JointState): SI plus degree
    copies. WHY that shape and not a ServoState: one Foxglove layout, one adapter and one Rerun view read the sim and the arm."""
    message = {"name": list(row["name"]), "header": {"stamp": float(row["t"])}, "position": list(row["position"]),
               "velocity": list(row["velocity"]), "effort": list(row["effort"])}
    message["position_deg"] = [math.degrees(value) for value in message["position"]]
    message["velocity_deg_s"] = [math.degrees(value) for value in message["velocity"]]
    return message


# What the Rerun view keeps of each topic. WHY a filter: the live sink logs every JSON leaf as its own entity (7 joints x 6
# arrays at 50 Hz = ~2000 entities/s), and the Rerun WEB viewer crashed its tab after ~5 min of that (measured 2026-12-07,
# Chrome "Aw, Snap! 9"). People read degrees: the rad copies, efforts and the plant's command stay in the MCAP and on Foxglove.
RERUN_KEEP: dict[str, tuple[str, ...]] = {STATE_TOPIC: ("position_deg",), SERVO_COMMAND_TOPIC: (), CLAW_TOPIC: ("position_mm",),
                                          CLAW_TARGET_TOPIC: ("position_mm",)}


class RerunView:
    """A live sink wrapper: only what people read goes to Rerun (RERUN_KEEP); everything else passes unchanged."""

    def __init__(self, inner: Any) -> None:
        self.inner = inner
        self.url = inner.url

    def log(self, topic: str, seconds: float, tree: Any, value: Any) -> None:
        keep = RERUN_KEEP.get(topic)
        if keep is not None and isinstance(tree, Mapping):
            if not keep:
                return
            tree = {key: tree[key] for key in keep if key in tree}
        self.inner.log(topic, seconds, tree, tree)

    def close(self) -> None:
        self.inner.close()


CLAW_SCHEMA = {"title": "data_recorder/SimClaw", "type": "object",
               "properties": {"position": {"type": "array"}, "position_mm": {"type": "array"}, "rotation": {"type": "array"}}}
CLAW_TARGET_SCHEMA = {"title": "data_recorder/ClawTarget", "type": "object",
                      "properties": {"source": {"type": "string"}, "position": {"type": "array"}, "position_mm": {"type": "array"},
                                     "wxyz": {"type": "array"}}}


def send_blueprint(stream: Any) -> None:
    """The sim's Rerun layout: joints (deg) and the arbiter's setpoint over time, who-commanded-what as a log."""
    import rerun.blueprint as rrb

    stream.send_blueprint(rrb.Blueprint(
        rrb.Vertical(
            rrb.Horizontal(rrb.TimeSeriesView(origin="/servo/state/position_deg", name="joint angles (deg): 0=J1 revolute_3 ... 6=claw"),
                           rrb.TimeSeriesView(origin="/teleop/state/setpoint_deg", name="arbiter setpoint (deg)")),
            rrb.Horizontal(rrb.TimeSeriesView(origin="/", contents=[f"{CLAW_TOPIC}/position_mm/**", f"{CLAW_TARGET_TOPIC}/position_mm/**"],
                                              name="claw: asked (claw_target) vs actual (sim/claw), mm, base_link x y z"),
                           rrb.TextLogView(origin="/log", name="events: teleop.<kind> (who, accepted, why)")),
            row_shares=[1, 1]),
        collapse_panels=True))


def serve(seconds: float, *, root: Path | None, status_file: Path | None, announce: TextIO = sys.stderr,
          max_follow_step_deg: float = MAX_FOLLOW_STEP_DEG) -> int:
    from data_recorder import runs, teleop
    from data_recorder.live import Background, FoxgloveLive, RerunLive
    from data_recorder.sinks import JOINT_STATE_SCHEMA

    inbox: queue.Queue = queue.Queue()
    process = subprocess.Popen(producer_command(seconds), stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    lines: queue.Queue = queue.Queue()

    def read_child() -> None:
        for line in process.stdout:
            line = line.strip()
            if line.startswith("{"):
                lines.put(json.loads(line))
        lines.put(None)

    threading.Thread(target=read_child, daemon=True).start()
    stopping = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    counts = {"states": 0, "commands_in": 0, "accepted": 0, "refused": 0, "expired": 0}
    try:
        with runs.record(f"sim-{ROBOT} teleop", kind="sim", robot=ROBOT, deployment=ROBOT, backend=BACKEND, root=root, live=False,
                         tags={"example": "teleop_sim", "device": f"sim-{ROBOT}"}, announce_live=False) as run:
            # WHY our own two live sinks and not live=("rerun", "foxglove"): "rerun" streams into the always-on service's
            # viewer when it runs, and this sim must have its OWN doors; the Foxglove one has client publish turned on.
            rerun_inner = RerunLive(run_id=run.run_id, name=f"sim-{ROBOT} teleop", own_server=True)
            send_blueprint(rerun_inner.stream)
            rerun = Background(RerunView(rerun_inner))
            fox_inner = FoxgloveLive(run_id=run.run_id, name=f"sim-{ROBOT} teleop", port=_free_port(),
                                     on_client_message=lambda topic, message, client: inbox.put((topic, message, client)))
            fox = Background(fox_inner)
            run.live.extend([rerun, fox])
            fox_url = f"ws://127.0.0.1:{fox_inner.port}"
            print(f"[teleop-sim] Rerun     {rerun.url}   (watch only)", file=announce)
            print(f"[teleop-sim] Foxglove  {fox_url}   (watch + publish {teleop.COMMAND_TOPIC})", file=announce)
            print(f"[teleop-sim] run       {run.path}", file=announce, flush=True)
            hello = lines.get(timeout=60)
            if not hello or hello.get("kind") != "hello":
                raise RuntimeError(f"the sim did not start (got {hello!r}); is the sim2real venv at {SIM_PYTHON}?")
            limits = {joint: tuple(pair) for joint, pair in hello["limits"].items()}
            arbiter = teleop.Arbiter(JOINTS, limits=limits, max_effort=hello["max_effort"],
                                     max_follow_step=math.radians(max_follow_step_deg))
            measured = dict(zip(JOINTS, hello["start"]))
            arbiter.setpoint = dict(measured)
            run.event("sim.start", t=float(hello["t"]), robot=ROBOT, backend=BACKEND, model=Path(hello["model"]).name,
                      sandboxed=bool(hello["sandboxed"]), teleop=True)
            if status_file is not None:
                status_file.parent.mkdir(parents=True, exist_ok=True)
                status_file.write_text(json.dumps({"rerun": rerun.url, "foxglove": fox_url, "run": str(run.path), "pid": os.getpid(),
                                                   "child_pid": process.pid, "joints": list(JOINTS)}))
            sent: list[float] | None = None
            next_state = 0.0
            done = False
            while not stopping.is_set() and not done:
                tick_start = time.monotonic()
                now = time.time()
                while True:  # the plant's output
                    try:
                        row = lines.get_nowait()
                    except queue.Empty:
                        break
                    if row is None or row.get("kind") == "done":
                        done = True
                        break
                    if row["kind"] == "state":
                        message = joint_state(row)
                        measured = dict(zip(message["name"], message["position"]))
                        run.log(STATE_TOPIC, message, t=float(row["t"]), schema=JOINT_STATE_SCHEMA)
                        counts["states"] += 1
                    elif row["kind"] == "command":
                        run.log(SERVO_COMMAND_TOPIC, {"name": row["name"], "header": {"stamp": float(row["t"])},
                                                      "position": row["position"],
                                                      "position_deg": [math.degrees(v) for v in row["position"]]},
                                t=float(row["t"]), schema=JOINT_STATE_SCHEMA)
                    elif row["kind"] == "claw":
                        run.log(CLAW_TOPIC, {"header": {"stamp": float(row["t"])}, "position": row["position"],
                                             "position_mm": [1000.0 * v for v in row["position"]], "rotation": row["rotation"]},
                                t=float(row["t"]), schema=CLAW_SCHEMA)
                while True:  # the clients' commands
                    try:
                        topic, document, client = inbox.get_nowait()
                    except queue.Empty:
                        break
                    if topic != teleop.COMMAND_TOPIC:
                        continue
                    counts["commands_in"] += 1
                    decision = arbiter.handle(document, now, measured)
                    counts["accepted" if decision.accepted else "refused"] += 1
                    # WHY both an event and a record: the event is the coded moment (events.jsonl, every viewer's log
                    # panel, triggers); the record on /teleop/command is the full command for Foxglove / Rerun plots.
                    run.event(decision.code, t=now, **teleop.event_fields(decision, client))
                    run.log(teleop.COMMAND_TOPIC, teleop.record(decision, document=document, client_id=client,
                                                                enabled=arbiter.enabled), t=now, schema=teleop.RECORD_SCHEMA)
                    asked = decision.command.claw_pose if decision.accepted and decision.command is not None else None
                    if asked and "position" in asked:
                        run.log(CLAW_TARGET_TOPIC, {"source": decision.command.source, "position": list(asked["position"]),
                                                    "position_mm": [1000.0 * v for v in asked["position"]],
                                                    "wxyz": list(asked.get("wxyz", ()))}, t=now, schema=CLAW_TARGET_SCHEMA)
                for expired in arbiter.tick(now):
                    counts["expired"] += 1
                    run.event(expired.code, t=now, **teleop.event_fields(expired, None))
                wanted = [arbiter.setpoint.get(joint, measured.get(joint, 0.0)) for joint in JOINTS]
                if wanted != sent and process.poll() is None:
                    try:
                        process.stdin.write(json.dumps({"position": wanted}) + "\n")
                        process.stdin.flush()
                        sent = wanted
                    except BrokenPipeError:
                        done = True
                if now >= next_state:
                    next_state = now + TELEOP_STATE_EVERY_S
                    run.log(teleop.STATE_TOPIC, arbiter.state(), t=now, schema=teleop.STATE_SCHEMA)
                time.sleep(max(0.0, TICK_S - (time.monotonic() - tick_start)))
            run.event("sim.end", t=time.time(), **counts)
    finally:
        if process.poll() is None:
            try:
                process.stdin.close()
            except OSError:
                pass
            process.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
    print(f"[teleop-sim] done: {counts}", file=announce)
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("mode", nargs="?", default="serve", choices=("serve", "produce"),
                        help="serve (default): sim + recorder + live doors; produce: the sim child itself")
    parser.add_argument("--seconds", type=float, default=0.0, help="sim seconds to run (0 = until Ctrl-C)")
    parser.add_argument("--root", type=Path, default=None, help="runs root (default $ROBOT_RUNS_ROOT or /archive/datasets/runs)")
    parser.add_argument("--status-file", type=Path, default=None, help="write the live URLs and pids here as JSON once up")
    parser.add_argument("--max-follow-step-deg", type=float, default=MAX_FOLLOW_STEP_DEG,
                        help="refuse a follow target that moves any joint more than this in one command (deg)")
    args = parser.parse_args(argv)
    if args.mode == "produce":
        return produce_teleop(args.seconds)
    return serve(args.seconds, root=args.root, status_file=args.status_file, max_follow_step_deg=args.max_follow_step_deg)


if __name__ == "__main__":
    sys.exit(main())
