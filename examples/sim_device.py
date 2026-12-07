"""A simulated robot as a Foxglove device: watch it live, then find its history under the device, next to bam-arm.

    .venv/bin/python examples/sim_device.py                    # 60 s of the bam_fb_v2 MuJoCo twin, live on its OWN server
    .venv/bin/python examples/sim_device.py --seconds 0        # until Ctrl-C
    .venv/bin/python examples/sim_device.py --dry-run          # upload: only print what would go to the device

What runs, and where:

    sim2real venv, inside no_device_run.py (no devices,     data_recorder venv (this file's `main`)
    /archive read-only)                                     ------------------------------------------------
    ----------------------------------------------         runs.record(kind="sim", robot="bam_fb_v2",
    `produce()`: sim2real's MjcfConfig MuJoCo backend         backend="mujoco", live=("foxglove",))
    of bam_fb_v2 behind a robot_msgs HardwareInterface,   ->   run.log("/servo/state", ServoState)      same topics,
    one JSON line per state / command / event on stdout        run.log("/servo/command", ServoCommand)  types and joint
                                                               run.event("cycle.grasp", ...)            names as the arm
                                                         then  hub.upload(...) + hub.upload_events(...) to device
                                                               "sim-bam_fb_v2" (a dry run without a key)

WHY bam_fb_v2 in MuJoCo (the cheapest REAL sim, 2026-12-07): the data_recorder venv has no simulator, and the sim2real venv
has MuJoCo, robot_msgs and sim2real.hardware.MjcfConfig, which plays robot_controllers' bam_fb_v2_bare.xml (cad2robot's export
of the real arm) with gravity, the drives' own torque limits and a host PD. Its joints carry the REAL arm's names (revolute_3 ...
revolute_5, data_recorder.layouts.REAL_ARM), so Foxglove's "Live arm" and "Joint tracking" layouts open on the sim unchanged.
It steps ~40x faster than real time; a live run is paced to the wall clock.

Live, the sim is its OWN Foxglove WebSocket connection (live.FoxgloveLive: 8765 if free, else the next free port), never the
always-on arm's server: the always-on recorder holds 8765 on the workstation, so the sim usually gets another port. The one
line it prints names the real ws:// URL and the app.foxglove.dev link that opens it.

WHY a child process speaking JSON lines (the box tap's shape): the sim's venv and the recorder's venv are separate (no package is
installed into either), and the sim must run inside the device-free sandbox while the recorder writes its run under /archive
(which the sandbox makes read-only). The real arm reaches the recorder the same way: box_tap reads JSON lines from the mini PC.
The recorder front end (`runs.record`) is identical for both; Foxglove and Rerun stay swappable live backends behind it.

WHY the device is "sim-bam_fb_v2", one per sim robot TYPE, never per run: Foxglove Pro includes 5 active devices a month and
charges $20/month for each one after that (hub.PRO_DEVICES_INCLUDED). A run is a Recording on the device, not a device.
The name is hub.device_name(catalog.robot_of_run(...)), so the 53 earlier bam_fb_v2 MuJoCo runs land on the same device.

The motion is a scripted pick-shaped cycle (approach, open, descend, close, lift, return) with no object in the scene; its
stages are `cycle.*` events, not `pick.*`, so nothing mistakes it for a real pick.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import signal
import subprocess
import sys
import time
from collections.abc import Iterator, Mapping, Sequence
from pathlib import Path
from typing import Any, TextIO

# The sim robot, and the device it appears as. WHY the real arm's joint names, in CAN order 11..17: the layouts read
# /servo/state by joint name (data_recorder.layouts.REAL_ARM), so a sim named like the arm needs no layout of its own.
ROBOT = "bam_fb_v2"
JOINTS = ("revolute_3", "revolute_6", "revolute_7", "revolute_11", "revolute_14", "revolute_17", "revolute_5")
CLAW = "revolute_5"
BACKEND = "mujoco"
STATE_TOPIC = "/servo/state"
COMMAND_TOPIC = "/servo/command"
LOG_RATE_HZ = 50.0  # what goes to the recorder; the plant steps at 200 Hz (period 5 ms)

HOME = Path.home()
SIM_PYTHON = Path(os.environ.get("SIM_DEVICE_PYTHON", HOME / "sim2real" / ".venv" / "bin" / "python"))
NO_DEVICE_RUN = HOME / "arm_motion_bench" / "scripts" / "no_device_run.py"
MODEL = HOME / "robot_controllers" / "src" / "robot_controllers" / "bench" / "models" / "bam_fb_v2_bare.xml"

# Host PD per joint (N.m/rad, N.m.s/rad), as sim2real's own five-bar hold test: stiff JMC drives carry the passive links'
# weight through the loop closure; the wrist and claw servos are soft.
STIFFNESS = (3000.0, 3000.0, 3000.0, 30.0, 30.0, 30.0, 30.0)
DAMPING = (30.0, 30.0, 30.0, 0.5, 0.5, 0.5, 0.5)


@dataclasses.dataclass(frozen=True)
class Stage:
    """One leg of the cycle: move to `pose_deg` (joint -> degrees from the model's zero pose) over `seconds`."""

    name: str
    seconds: float
    pose_deg: Mapping[str, float]


_REST: Mapping[str, float] = {}
_OVER = {"revolute_3": 25.0, "revolute_6": 10.0, "revolute_7": -8.0, "revolute_17": 30.0}
_DOWN = {**_OVER, "revolute_6": 22.0, "revolute_7": -18.0}
CYCLE = (
    Stage("approach", 0.8, _OVER),
    Stage("open", 0.4, {**_OVER, CLAW: 60.0}),
    Stage("descend", 0.6, {**_DOWN, CLAW: 60.0}),
    Stage("close", 0.4, {**_DOWN, CLAW: 10.0}),
    Stage("lift", 0.6, {**_OVER, CLAW: 10.0}),
    Stage("return", 0.8, _REST),
)


# ================================================================ the producer: sim2real venv, inside the sandbox
# Imports nothing from data_recorder (that venv is not this one).


def _minimum_jerk(fraction: float) -> float:
    fraction = min(max(fraction, 0.0), 1.0)
    return fraction**3 * (10.0 - 15.0 * fraction + 6.0 * fraction**2)


def _emit(out: TextIO, row: Mapping[str, Any]) -> None:
    out.write(json.dumps(row, separators=(",", ":")) + "\n")
    out.flush()


class _Finished(Exception):
    """The sim reached its `seconds` or was told to stop."""


def produce(seconds: float, *, realtime: bool, out: TextIO = sys.stdout, model: Path = MODEL) -> int:
    """Run the bam_fb_v2 MuJoCo twin through CYCLE for `seconds` of sim time (0 = until stopped) and stream it as JSON lines:
    {"kind": "hello"|"state"|"command"|"event"|"done", "t": sim seconds, ...}. Positions in rad (SI on the wire)."""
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
    zero = interface.read().position.copy()
    _emit(out, {"kind": "hello", "t": 0.0, "robot": ROBOT, "backend": BACKEND, "joints": list(JOINTS), "period_s": period,
                "sandboxed": os.environ.get("BAM_LANE_NO_DEVICES") == "1", "model": str(model)})

    def pose(stage: Stage) -> np.ndarray:
        return zero + np.radians([stage.pose_deg.get(joint, 0.0) for joint in JOINTS])

    stopping = False

    def stop(*_: Any) -> None:
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    wall_start = time.monotonic()
    step = 0
    cycle = 0
    previous = zero
    worst_deg, worst_joint = 0.0, ""
    try:
        while not stopping:
            cycle += 1
            for stage in CYCLE:
                target = pose(stage)
                stage_start = step * period
                _emit(out, {"kind": "event", "t": stage_start, "name": f"cycle.{stage.name}", "fields": {"cycle": cycle}})
                stage_steps = max(1, round(stage.seconds / period))
                for index in range(stage_steps):
                    sim_t = step * period
                    if (seconds > 0 and sim_t >= seconds) or stopping:
                        raise _Finished
                    blend = _minimum_jerk((index + 1) / stage_steps)
                    command = previous + (target - previous) * blend
                    interface.write(ServoCommand(name=JOINTS, position=command, stiffness=stiffness, damping=damping))
                    step += 1
                    if step % log_every == 0:
                        state = interface.read()
                        t = step * period
                        error_deg = np.degrees(np.abs(state.position - command))
                        if float(error_deg.max()) > worst_deg:
                            worst_deg, worst_joint = float(error_deg.max()), JOINTS[int(error_deg.argmax())]
                        _emit(out, {"kind": "command", "t": t, "name": list(JOINTS), "position": command.tolist(),
                                    "stiffness": list(STIFFNESS), "damping": list(DAMPING)})
                        _emit(out, {"kind": "state", "t": t, "name": list(state.name), "position": state.position.tolist(),
                                    "velocity": state.velocity.tolist(), "effort": state.effort.tolist()})
                    if realtime:  # pace to the wall clock so the live view moves at the robot's speed
                        ahead = step * period - (time.monotonic() - wall_start)
                        if ahead > 0:
                            time.sleep(ahead)
                previous = target
            _emit(out, {"kind": "event", "t": step * period, "name": "cycle.done",
                        "fields": {"cycle": cycle, "worst_tracking_deg": round(worst_deg, 3), "worst_joint": worst_joint}})
            worst_deg, worst_joint = 0.0, ""
    except (_Finished, BrokenPipeError):
        pass
    try:
        _emit(out, {"kind": "done", "t": step * period, "cycles": cycle})
    except BrokenPipeError:
        pass
    return 0


# ================================================================ the recorder side: data_recorder venv
# WHY data_recorder is imported inside these functions: this same file runs as the producer in the sim2real venv, which has
# no data_recorder.


@dataclasses.dataclass(frozen=True)
class SimRun:
    """A finished sim run: its folder, the device it belongs to, and what the producer reported."""

    path: Path
    run_id: str
    robot: str  # catalog robot id, "sim:bam_fb_v2"
    device: str  # Foxglove device, "sim-bam_fb_v2"
    live_url: str | None  # ws://127.0.0.1:<port> while it ran
    states: int
    events: tuple[str, ...]
    sandboxed: bool  # the producer ran inside no_device_run.py
    sim_seconds: float


def producer_command(seconds: float, *, realtime: bool) -> list[str]:
    """The sim, as a sandboxed child: no_device_run.py -> the sim2real venv's python -I -> this file's `produce`."""
    return ["/usr/bin/python3", "-I", str(NO_DEVICE_RUN), "--", str(SIM_PYTHON), "-I", str(Path(__file__).resolve()), "produce",
            "--seconds", repr(float(seconds)), *([] if realtime else ["--fast"])]


def _lines(process: subprocess.Popen) -> Iterator[dict[str, Any]]:
    for line in process.stdout:
        line = line.strip()
        if line.startswith("{"):
            yield json.loads(line)


def record_sim(seconds: float = 60.0, *, realtime: bool = True, live: Any = ("foxglove",), root: Path | None = None,
               command: Sequence[str] | None = None, announce: TextIO | None = sys.stderr) -> SimRun:
    """Run the sim and record it through the SAME front end as the real arm: runs.record(kind="sim", live=...)."""
    import numpy as np
    from robot_msgs.control import ServoCommand, ServoState
    from robot_msgs.std import Header

    from data_recorder import catalog, hub, runs, sinks

    robot = catalog.robot_of_run({"robot": ROBOT, "deployment": ROBOT, "backend": BACKEND, "kind": "sim"})
    device = hub.device_name(robot)
    process = subprocess.Popen(list(command or producer_command(seconds, realtime=realtime)), stdout=subprocess.PIPE, text=True,
                               bufsize=1)
    states, events = 0, []
    hello: dict[str, Any] = {}
    last_t = 0.0
    live_url = None
    try:
        # WHY announce_live=False: the run would print its live URL too; this prints it once, saying it is the sim's own server
        with runs.record(f"{device} cycle", kind="sim", robot=ROBOT, deployment=ROBOT, backend=BACKEND, root=root, live=live,
                         tags={"device": device, "example": "sim_device"}, announce_live=False) as run:
            for sink in run.live:
                if sink.url and sink.url.startswith("ws://"):
                    live_url = sink.url.split()[0]
            if announce and live_url:
                print(f"[sim-device] {device} live on its own Foxglove server: {live_url}  (Foxglove: Open connection > "
                      f"Foxglove WebSocket, or {sinks.open_in_foxglove(live_url)})", file=announce)
            t0 = run.started  # WHY absolute epoch stamps: the live Foxglove view gets the producer's t as its log time
            try:
                for row in _lines(process):
                    kind, t = row["kind"], t0 + float(row["t"])
                    last_t = float(row["t"])
                    if kind == "hello":
                        hello = row
                        run.event("sim.start", t=t, robot=ROBOT, backend=BACKEND, model=Path(row["model"]).name,
                                  sandboxed=bool(row["sandboxed"]))
                    elif kind == "state":
                        run.log(STATE_TOPIC, ServoState(name=tuple(row["name"]), position=np.array(row["position"]),
                                                        velocity=np.array(row["velocity"]), effort=np.array(row["effort"]),
                                                        header=Header(stamp=t)), t=t)
                        states += 1
                    elif kind == "command":
                        run.log(COMMAND_TOPIC, ServoCommand(name=tuple(row["name"]), position=np.array(row["position"]),
                                                            stiffness=np.array(row["stiffness"]), damping=np.array(row["damping"]),
                                                            header=Header(stamp=t)),
                                t=t)
                    elif kind == "event":
                        run.event(row["name"], t=t, **row.get("fields", {}))
                        events.append(row["name"])
                    elif kind == "done":
                        run.event("sim.end", t=t, cycles=int(row["cycles"]))
                        events.append("sim.end")
            except KeyboardInterrupt:
                process.terminate()
                run.event("sim.end", t=t0 + last_t, stopped="ctrl-c")
                events.append("sim.end")
    finally:
        if process.poll() is None:
            process.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
    if process.returncode not in (0, -signal.SIGTERM):
        raise RuntimeError(f"the sim exited {process.returncode} (see its stderr above)")
    if not hello:
        raise RuntimeError("the sim never said hello: is the sim2real venv at " f"{SIM_PYTHON}?")
    return SimRun(run.path, run.run_id, robot, device, live_url, states, ("sim.start", *events), bool(hello.get("sandboxed")),
                  last_t)


def run_recordings(path: Path) -> list:
    """The run's MCAP chunks as hub Recordings on its device (what hub.recordings() finds for it under the runs root)."""
    from data_recorder import catalog, hub, runs

    manifest = json.loads((Path(path) / "run.json").read_text())
    robot = catalog.robot_of_run(manifest)
    sizes = {entry["path"]: entry.get("bytes") for entry in manifest.get("files", [])}
    return [hub.Recording(robot, chunk.path, f"{manifest['run_id']}/{chunk.path.name}", chunk.t_start, chunk.t_end,
                          int(sizes.get(chunk.path.name) or chunk.path.stat().st_size), chunk.tier, "run", "mcap",
                          bool(manifest.get("keep")), dict(chunk.topics or {}))
            for chunk in runs.chunks(path)]


def run_hub_events(path: Path) -> list:
    """The run's start, end and every event it wrote, as hub Events on its device (the catalog's own moments)."""
    from data_recorder import catalog, hub

    manifest = json.loads((Path(path) / "run.json").read_text())
    robot = catalog.robot_of_run(manifest)
    spans = [(float(f["t_start"]), float(f["t_end"])) for f in manifest.get("files", []) if "t_start" in f]
    start = min((s for s, _ in spans), default=float(manifest["t0_epoch"]))
    end = max((e for _, e in spans), default=start)
    item = catalog.Item(robot, "run", manifest["run_id"], start, end, manifest.get("name") or manifest["run_id"], Path(path), "runs",
                        {"status": "done" if manifest.get("ended_utc") else "open"})
    moments = [catalog.Moment(robot, start, f"run start: {item.label}", "INFO", end, item.id),
               catalog.Moment(robot, end, f"run end: {item.label} ({item.extra['status']})", "INFO", None, item.id),
               *catalog.run_events(item)]
    device = hub.device_name(robot)
    return [hub.event_of(moment, device) for moment in sorted(moments, key=lambda moment: moment.t)]


@dataclasses.dataclass(frozen=True)
class DeviceUpload:
    device: str
    plan: Any  # hub.Plan
    events: tuple  # hub.HubEvent
    uploaded: tuple = ()
    events_posted: int = 0
    dry_run: bool = True
    reason: str = ""  # why it was a dry run


def upload_run(path: Path, *, connection: Any = None, dry_run: bool | None = None, ledger_dir: Path | None = None) -> DeviceUpload:
    """The run's recording and events onto its Foxglove device with lane C's hub functions: plan_uploads (sim runs go up
    whole), ensure_device, upload, upload_events. `dry_run` None = a real upload only when a key exists."""
    from data_recorder import hub

    recordings, events = run_recordings(path), run_hub_events(path)
    device_name = hub.device_name(recordings[0].robot if recordings else catalog_robot(path))
    plan = hub.plan_uploads(recordings, events, hub.Budget(), hub.done_keys(device_name, ledger_dir))
    reason = ""
    if connection is None and dry_run is not True:
        try:
            connection = hub.connect()
        except hub.MissingKey as missing:
            reason = str(missing)
    if dry_run is None:
        dry_run = connection is None
    if dry_run or connection is None:
        return DeviceUpload(device_name, plan, tuple(events), dry_run=True, reason=reason or "--dry-run")
    # WHY filtered: Foxglove ignores device properties the org has not defined as custom properties, and defining them is an
    # admin's call; only keys that already exist are sent (none, on an org that defined none)
    wanted = {"robot": ROBOT, "backend": BACKEND, "kind": "sim"}
    device = hub.ensure_device(connection, device_name, hub.device_properties(connection, wanted))
    uploaded = []
    for chosen in plan.uploads:
        result = hub.upload(connection, chosen.recording, device)
        hub.note_upload(device_name, chosen.recording.key, chosen.recording.bytes, request_id=result.get("request_id"),
                        directory=ledger_dir)
        uploaded.append(result)
    posted = hub.upload_events(connection, events, device, ledger_dir)
    return DeviceUpload(device_name, plan, tuple(events), tuple(uploaded), len(posted), False)


def catalog_robot(path: Path) -> str:
    from data_recorder import catalog

    return catalog.robot_of_run(json.loads((Path(path) / "run.json").read_text()))


def report(sim_run: SimRun, upload: DeviceUpload, out: TextIO = sys.stdout) -> None:
    """What happened, in plain words; angles in degrees."""
    from data_recorder import runs

    worst = [(event.fields.get("worst_tracking_deg"), event.fields.get("worst_joint"))
             for event in runs.events("cycle.done", runs=[sim_run.path])]
    print(f"device     {sim_run.device}   (catalog robot {sim_run.robot}; sim ran sandboxed: {sim_run.sandboxed})", file=out)
    print(f"run        {sim_run.path}", file=out)
    print(f"recorded   {sim_run.sim_seconds:.1f} s sim, {sim_run.states} joint states on {STATE_TOPIC}, "
          f"{len(sim_run.events)} events ({', '.join(sorted(set(sim_run.events)))})", file=out)
    if worst:
        print(f"tracking   worst per cycle (deg): {', '.join(f'{value:.2f} ({joint})' for value, joint in worst if value is not None)}", file=out)
    mode = f"DRY RUN ({upload.reason})" if upload.dry_run else "uploaded"
    print(f"hub        {mode}: {len(upload.plan.uploads)} recording(s), {upload.plan.bytes / 1e3:.1f} kB, "
          f"{len(upload.events)} events -> device {upload.device}", file=out)
    for chosen in upload.plan.uploads:
        print(f"  + {chosen.recording.key}  {chosen.recording.bytes / 1e3:.1f} kB  ({chosen.reason})", file=out)
    for skipped in upload.plan.skipped:
        print(f"  - {skipped.recording.key}  ({skipped.reason})", file=out)
    if not upload.dry_run:
        print(f"  posted {upload.events_posted} new events", file=out)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("mode", nargs="?", default="watch", choices=("watch", "produce"),
                        help="watch (default): run, record, stream live, upload; produce: the sim child itself")
    parser.add_argument("--seconds", type=float, default=60.0, help="sim seconds to run (0 = until Ctrl-C)")
    parser.add_argument("--fast", action="store_true", help="do not pace to the wall clock (tests, backfill)")
    parser.add_argument("--dry-run", action="store_true", help="only print what would go up to the device")
    parser.add_argument("--no-upload", action="store_true", help="record and stream only")
    parser.add_argument("--no-live", action="store_true", help="no Foxglove WebSocket server")
    parser.add_argument("--root", type=Path, default=None, help="runs root (default $ROBOT_RUNS_ROOT or /archive/datasets/runs)")
    args = parser.parse_args(argv)
    if args.mode == "produce":
        return produce(args.seconds, realtime=not args.fast)
    sim_run = record_sim(args.seconds, realtime=not args.fast, live=False if args.no_live else ("foxglove",), root=args.root)
    if args.no_upload:
        print(f"recorded {sim_run.path}")
        return 0
    report(sim_run, upload_run(sim_run.path, dry_run=True if args.dry_run else None))
    return 0


if __name__ == "__main__":
    sys.exit(main())
