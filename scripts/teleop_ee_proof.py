"""The claw-drag proof (2026-12-07): drag the Viser cockpit's claw gizmo in Chrome, measure where the SIMULATED claw lands.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/scripts/teleop_ee_proof.py

Starts examples/teleop_sim.py (bam_fb_v2 in MuJoCo, inside the no-device wrapper, own free ports) and examples/teleop_viser.py
on it with --proof-camera; moves the arm to a start pose with a one-shot joint_target from a plain attach client; then
scripts/teleop_ee_proof_browser.py presses, drags and releases the gizmo's arrows with real pointer events on a private Xvfb
display while Rerun shows the same sim. Asked = the claw pose the cockpit last SENT in each drag (its proof log); actual = the
grasp centre MuJoCo has, published by the sim on /sim/claw (wrist 3's body pose in the physics x the IK's tool offset),
averaged over 0.5 s once settled. Writes reports/media/teleop-three-viewers-2026-12-07/ee/proof-ee.json plus the browser's
media and a 6-20 s hero clip (mp4 + gif). Every process it starts is stopped by its recorded PID before it returns.
"""

from __future__ import annotations

import json
import math
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(REPO / "src"))

from data_recorder.attach import Attach  # noqa: E402

VENV_PYTHON = REPO / ".venv" / "bin" / "python"
VIEWER_DIR = Path("/home/bam/bam_ws/src/dev/bam_live_viewer")
OUT = REPO / "reports" / "media" / "teleop-three-viewers-2026-12-07" / "ee"
SOURCE = "viser-gui"
# The start pose (deg): the claw plumb-down, 100 mm across from arm.py's home(), yaw 0; solved once with examples/teleop_claw.py
# (claw at -346.5, 30.0, -535.5 mm). WHY not arm.py's home(): it sits at J1 -1.7 deg (J1 is admitted over [-90, 0] deg) and
# W3 149 deg (stop 166), so half of every drag direction was unreachable from there.
START_DEG = {"revolute_3": -19.22, "revolute_6": 34.19, "revolute_7": 61.95, "revolute_11": 55.21, "revolute_14": 98.19,
             "revolute_17": 124.29}
# The drags, along the gizmo's own axes (the claw's tool frame: +Z = the approach, straight down here). Boundaries measured
# from START with the same IK: +Z unreachable past ~155 mm (the five-bar's region), so the last drag goes down past it.
PLAN = [
    {"axis": 0, "metres": 0.06, "seconds": 2.0},
    {"axis": 1, "metres": 0.06, "seconds": 2.0},
    {"axis": 2, "metres": -0.06, "seconds": 2.0},
    {"axis": 0, "metres": -0.10, "seconds": 2.5},
    {"axis": 2, "metres": 0.10, "seconds": 4.0},
    {"axis": 2, "metres": 0.20, "seconds": 4.0},  # into the unreachable: the arm stops at the last reachable pose
    {"axis": 2, "metres": -0.15, "seconds": 2.5},  # back out: reachable again
]
CAMERA = "0.38,-0.87,-0.06,-0.31,0.03,-0.58,45"  # base_link m: position, look at; vertical fov deg (the arm's lower half and the claw)
SETTLE_S = 3.0
started: list[subprocess.Popen] = []


def start(command: list[str], log: Path) -> subprocess.Popen:
    process = subprocess.Popen(command, stdout=log.open("w"), stderr=subprocess.STDOUT, start_new_session=True)
    started.append(process)
    print(f"[ee-proof] started pid {process.pid}: {' '.join(command)[:160]}", flush=True)
    return process


def stop_all() -> None:
    for process in reversed(started):
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=20)
            except ProcessLookupError:
                pass
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        print(f"[ee-proof] stopped pid {process.pid} (exit {process.returncode})", flush=True)
    started.clear()


def wait_for(path: Path, pattern: str, timeout_s: float = 120.0) -> re.Match:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if path.exists() and (match := re.search(pattern, path.read_text(errors="replace"))):
            return match
        time.sleep(0.5)
    raise TimeoutError(f"{pattern!r} never appeared in {path}:\n{path.read_text(errors='replace')[-3000:] if path.exists() else ''}")


def free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()] if path.exists() else []


def rotation_from_wxyz(wxyz):
    w, x, y, z = wxyz
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def angle_between_deg(rotation_a, rotation_b) -> float:
    trace = sum(rotation_a[r][c] * rotation_b[r][c] for r in range(3) for c in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    work = Path(os.environ.get("TELEOP_PROOF_SCRATCH") or f"/tmp/teleop-ee-proof-{os.getpid()}")
    work.mkdir(parents=True, exist_ok=True)
    try:
        proof = run(work)
    finally:
        stop_all()
    target = OUT / "proof-ee.json"
    target.write_text(json.dumps(proof, indent=1, default=str))
    print(f"[ee-proof] wrote {target}")
    print(json.dumps({k: proof[k] for k in ("verdict", "table")}, indent=1, default=str))
    return 0


def run(work: Path) -> dict:
    status = work / "sim.json"
    start([str(VENV_PYTHON), str(REPO / "examples" / "teleop_sim.py"), "--status-file", str(status)], work / "sim.log")
    wait_for(status, r"foxglove")
    doors = json.loads(status.read_text())
    viser_port = free_port()
    proof_log = work / "viser_proof.jsonl"
    start(["env", "-u", "VIRTUAL_ENV", "uv", "run", "--directory", str(VIEWER_DIR), "--no-sync", "python",
           str(REPO / "examples" / "teleop_viser.py"), "--url", doors["foxglove"], "--port", str(viser_port), "--state-dir",
           str(work / "viser_state"), "--proof-log", str(proof_log), "--source", SOURCE, "--proof-camera", CAMERA], work / "viser.log")
    wait_for(work / "viser.log", r"\[teleop-viser\] http://127\.0\.0\.1:\d+")
    viser_url = f"http://127.0.0.1:{viser_port}"
    claw_samples: list[tuple[float, list[float], list[float]]] = []
    records: list[tuple[float, dict]] = []
    stop_reading = threading.Event()
    robot = Attach(doors["foxglove"], name="ee-proof")
    robot.subscribe("/sim/claw", "/teleop/command")
    robot.advertise("/teleop/command", schema_name="data_recorder/TeleopCommand")

    def read() -> None:
        while not stop_reading.is_set():
            message = robot.next(timeout_s=0.2)
            if message is None:
                continue
            if message.topic == "/sim/claw":
                claw_samples.append((message.received, message.data["position"], message.data["rotation"]))
            elif message.topic == "/teleop/command":
                records.append((message.received, message.data))

    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    try:
        time.sleep(3)
        robot.publish("/teleop/command", {"source": "ee-proof-setup", "kind": "enable"})
        robot.publish("/teleop/command", {"source": "ee-proof-setup", "kind": "joint_target",
                                          "positions": {joint: math.radians(value) for joint, value in START_DEG.items()}})
        time.sleep(7)
        plan_file = work / "plan.json"
        plan_file.write_text(json.dumps(PLAN))
        command = ["uv", "run", "--script", str(HERE / "teleop_ee_proof_browser.py"), "--viser", viser_url, "--rerun", doors["rerun"],
                   "--proof-log", str(proof_log), "--plan", str(plan_file), "--out", str(OUT), "--settle-s", str(SETTLE_S)]
        browser = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        started.append(browser)
        print(f"[ee-proof] browser pid {browser.pid}", flush=True)
        for line in browser.stdout:
            print(line.rstrip(), flush=True)
        if browser.wait(timeout=900) != 0:
            raise RuntimeError(f"browser exited {browser.returncode}")
        time.sleep(1)
    finally:
        stop_reading.set()
        reader.join(2)
        robot.close()
    timeline = json.loads((OUT / "ee-browser-timeline.json").read_text())
    proof = analyse(timeline, jsonl(proof_log), claw_samples, records)
    proof.update({"doors": doors, "viser": viser_url, "run": doors["run"], "start_deg": START_DEG, "plan": PLAN, "camera": CAMERA,
                  "settle_s": SETTLE_S, "claw_samples": len(claw_samples)})
    proof["hero"] = hero_clip(timeline)
    return proof


def analyse(timeline: list[dict], log: list[dict], claw_samples: list, records: list) -> dict:
    marks = {row["step"]: row for row in timeline}
    claw_rows = [row for row in log if row.get("kind") == "claw"]
    table = []
    for index, step in enumerate(PLAN, start=1):
        pressed, released = marks[f"press {index}"]["wall"], marks[f"release {index}"]["wall"]
        window = [row for row in claw_rows if pressed - 0.2 <= row["wall"] <= released + 0.6]
        sent = [row for row in window if row["event"] == "sent"]
        accepted = [record for wall, record in records if pressed - 0.2 <= wall <= released + 1.0 and record.get("source") == SOURCE
                    and record.get("accepted") is True and (record.get("command") or {}).get("claw_pose")]
        unreachable = [row for row in window if row["event"] == "unreachable"]
        ended = [row for row in window if row["event"] == "drag_end"]
        refused = [record for wall, record in records if pressed - 0.2 <= wall <= released + 1.0
                   and record.get("source") == SOURCE and record.get("accepted") is False]
        settled = [(position, rotation) for wall, position, rotation in claw_samples
                   if released + SETTLE_S - 0.7 <= wall <= released + SETTLE_S - 0.2]
        actual = [sum(position[i] for position, _r in settled) / len(settled) for i in range(3)] if settled else None
        actual_rotation = settled[-1][1] if settled else None
        # asked = the last pose the ROBOT accepted in this drag (a refused one moved nothing), matched to the cockpit's send row
        last_sent = None
        if accepted:
            asked_pose = accepted[-1]["command"]["claw_pose"]
            last_sent = next((row for row in reversed(sent) if list(row["position"]) == list(asked_pose["position"])),
                             {"position": asked_pose["position"], "wxyz": asked_pose["wxyz"]})
        final = ended[-1]["position"] if ended else None
        began = [row for row in window if row["event"] == "drag_start"]
        # what the press actually grabbed: the gizmo's own start -> release (a press on a rotation arc turns instead of moves)
        moved_mm = round(1000 * math.dist(began[0]["position"], ended[-1]["position"]), 1) if began and ended else None
        turned_deg = round(angle_between_deg(rotation_from_wxyz(began[0]["wxyz"]), rotation_from_wxyz(ended[-1]["wxyz"])), 2) \
            if began and ended else None
        ended_unreachable = bool(unreachable) and (not sent or unreachable[-1]["wall"] > sent[-1]["wall"])
        row = {"drag": index, "along": f"gizmo {'xyz'[step['axis']]} {1000 * step['metres']:+.0f} mm",
               "drag_started_at_mm": [round(1000 * v, 1) for v in marks[f"press {index}"]["gizmo"]],
               "sent": len(sent), "robot_accepted": len(accepted), "unreachable_poses": len(unreachable), "robot_refused": len(refused),
               "refusals": sorted({record.get("reason") for record in refused})[:3],
               "released_at_mm": [round(1000 * v, 1) for v in final] if final else None,
               "gizmo_moved_mm": moved_mm, "gizmo_turned_deg": turned_deg,
               "ended": "unreachable" if ended_unreachable else "reachable",
               "unreachable_reason": unreachable[-1]["reason"] if unreachable else None}
        if last_sent is not None and actual is not None:
            asked = last_sent["position"]
            row["asked_mm"] = [round(1000 * v, 1) for v in asked]
            row["actual_mm"] = [round(1000 * v, 1) for v in actual]
            row["asked_vs_actual_mm"] = round(1000 * math.dist(asked, actual), 2)
            row["asked_vs_actual_deg"] = round(angle_between_deg(rotation_from_wxyz(last_sent["wxyz"]),
                                                                 [actual_rotation[0:3], actual_rotation[3:6], actual_rotation[6:9]]), 3)
            row["ik_fk_error_mm"] = last_sent.get("ik_error_mm")
            row["largest_joint_step_deg"] = round(max(r.get("largest_step_deg") or 0.0 for r in sent), 2)
            if ended_unreachable and final is not None:
                row["released_vs_actual_mm"] = round(1000 * math.dist(final, actual), 1)
        table.append(row)
    reachable = [row for row in table if row["ended"] == "reachable" and "asked_vs_actual_mm" in row]
    unreachable = [row for row in table if row["ended"] == "unreachable"]
    verdict = {
        "drags": len(table),
        "reachable_drags_measured": len(reachable),
        "max_asked_vs_actual_mm_reachable": max((row["asked_vs_actual_mm"] for row in reachable), default=None),
        "max_asked_vs_actual_deg_reachable": max((row["asked_vs_actual_deg"] for row in reachable), default=None),
        "unreachable_drags": len(unreachable),
        "commands_sent": sum(row["sent"] for row in table),
        "robot_refusals": sum(row["robot_refused"] for row in table),
    }
    return {"kind": "sim claw drag", "verdict": verdict, "table": table,
            "cockpit_events": {name: sum(1 for row in claw_rows if row["event"] == name)
                               for name in sorted({row["event"] for row in claw_rows})}}


def hero_clip(timeline: list[dict]) -> dict:
    """A muted 16 s cut of the recording around the first two drags (mp4 + gif fallback)."""
    marks = {row["step"]: row["wall"] for row in timeline}
    video = OUT / "ee-side-by-side.mp4"
    begin = max(0.0, marks["press 1"] - marks["recording started"] - 1.0)
    length = 16.0
    clip, gif = OUT / "ee-hero.mp4", OUT / "ee-hero.gif"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", f"{begin:.2f}", "-i", str(video), "-t", f"{length}", "-an",
                    "-vf", "scale=1280:-2", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "26", str(clip)], check=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(clip), "-vf",
                    "fps=6,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer",
                    str(gif)], check=True)
    return {"mp4": str(clip), "gif": str(gif), "from_s": round(begin, 2), "seconds": length,
            "bytes": {"mp4": clip.stat().st_size, "gif": gif.stat().st_size, "full_recording": video.stat().st_size}}


if __name__ == "__main__":
    sys.exit(main())
