"""The three-viewers proof (2026-12-07): Rerun, Foxglove and Viser on one robot at once, commands from two clients at once.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/scripts/teleop_proof.py sim --seconds 75
    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/scripts/teleop_proof.py real --seconds 60

`sim`: starts examples/teleop_sim.py (own ports) and examples/teleop_viser.py on it; attaches a RAW Foxglove-protocol client
(websocket-client only: the exact frames the Foxglove app's Publish panel sends, no data_recorder code) that subscribes and
commands; drives the Viser Teleop panel in headless Chrome (scripts/teleop_proof_browser.py) while Rerun shows the same sim;
captures what the Rerun server received (`rerun download` of the sim's own proxy). Then it compares one joint at the same
sample stamps in all three and writes proof.json.

`real`: the always-on recorder's doors, view only: the Viser adapter on ws://127.0.0.1:8765 (no command path exists), a raw
read-only client, the service's Rerun web viewer (9090) screenshot, and the 8765 client count from `ss`. Never restarts or
reconfigures the service, never binds its ports.

Every process it starts is recorded by PID and stopped by that PID before it returns.
"""

from __future__ import annotations

import argparse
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
from urllib.parse import unquote

import websocket  # websocket-client: the independent raw client

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
VENV_PYTHON = REPO / ".venv" / "bin" / "python"
RERUN = REPO / ".venv" / "bin" / "rerun"
VIEWER_DIR = Path("/home/bam/bam_ws/src/dev/bam_live_viewer")
OUT = REPO / "reports" / "media" / "teleop-three-viewers-2026-12-07"
JOINT = "revolute_3"  # J1: the joint both commanders drive
SUBPROTOCOLS = ["foxglove.websocket.v1", "foxglove.sdk.v1"]  # what the Foxglove app offers
started: list[subprocess.Popen] = []


def scratch() -> Path:
    path = Path(os.environ.get("TELEOP_PROOF_SCRATCH") or f"/tmp/teleop-proof-{os.getpid()}")
    path.mkdir(parents=True, exist_ok=True)
    return path


def start(command: list[str], log: Path, **kwargs) -> subprocess.Popen:
    process = subprocess.Popen(command, stdout=log.open("w"), stderr=subprocess.STDOUT, start_new_session=True, **kwargs)
    started.append(process)
    print(f"[proof] started pid {process.pid}: {' '.join(command)[:160]}", flush=True)
    return process


def stop_all() -> None:
    """Stop what we started, newest first, by recorded PID (its own session/process group: uv's child too)."""
    for process in reversed(started):
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                continue
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        print(f"[proof] stopped pid {process.pid} (exit {process.returncode})", flush=True)


def wait_for(path: Path, pattern: str, timeout_s: float = 90.0) -> re.Match:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if path.exists() and (match := re.search(pattern, path.read_text(errors="replace"))):
            return match
        time.sleep(0.5)
    raise TimeoutError(f"{pattern!r} never appeared in {path}:\n{path.read_text(errors='replace')[-2000:] if path.exists() else ''}")


def free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


class RawClient:
    """A Foxglove-protocol client written straight on websocket-client: what the Foxglove app does on a foxglove-websocket
    connection (subscribe; advertise a client channel; binary 0x01 client message data)."""

    def __init__(self, url: str, topics: tuple[str, ...], publish: bool) -> None:
        self.url = url
        self.socket = websocket.create_connection(url, subprotocols=SUBPROTOCOLS, timeout=1)
        self.server_info: dict = {}
        self.channels: dict[int, dict] = {}
        self.subscriptions: dict[int, str] = {}
        self.wanted = set(topics)
        self.received: dict[str, list] = {topic: [] for topic in topics}
        self.counts: dict[str, int] = {topic: 0 for topic in topics}
        self.publish_enabled = publish
        self.sent: list[dict] = []
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self) -> None:
        while not self.stop.is_set():
            try:
                frame = self.socket.recv()
            except websocket.WebSocketTimeoutException:
                continue
            except Exception:  # noqa: BLE001 - closed
                return
            if isinstance(frame, str):
                message = json.loads(frame)
                if message["op"] == "serverInfo":
                    self.server_info = message
                    if self.publish_enabled:
                        self.send_text({"op": "advertise", "channels": [{"id": 1, "topic": "/teleop/command", "encoding": "json",
                                                                         "schemaName": "data_recorder/TeleopCommand"}]})
                elif message["op"] == "advertise":
                    subscribe = []
                    for channel in message["channels"]:
                        self.channels[channel["id"]] = channel
                        if channel["topic"] in self.wanted and channel["topic"] not in self.subscriptions.values():
                            number = len(self.subscriptions) + 1
                            self.subscriptions[number] = channel["topic"]
                            subscribe.append({"id": number, "channelId": channel["id"]})
                    if subscribe:
                        self.send_text({"op": "subscribe", "subscriptions": subscribe})
            elif frame and frame[0] == 0x01:
                topic = self.subscriptions.get(int.from_bytes(frame[1:5], "little"))
                if topic is None:
                    continue
                self.counts[topic] += 1
                try:
                    data = json.loads(frame[13:])
                except ValueError:
                    continue
                self.received[topic].append((int.from_bytes(frame[5:13], "little") / 1e9, time.time(), data))

    def send_text(self, document: dict) -> None:
        with self.lock:
            self.socket.send(json.dumps(document))

    def publish(self, envelope: dict) -> None:
        with self.lock:
            self.socket.send_binary(b"\x01" + (1).to_bytes(4, "little") + json.dumps(envelope).encode())
        self.sent.append({"wall": time.time(), **envelope})
        print(f"[proof] raw client sent {envelope}", flush=True)

    def close(self) -> None:
        self.stop.set()
        self.socket.close()
        self.thread.join(2)


def viewer_command(url: str, port: int, state_dir: Path, proof_log: Path, *extra: str) -> list[str]:
    return ["env", "-u", "VIRTUAL_ENV", "uv", "run", "--directory", str(VIEWER_DIR), "--no-sync", "python",
            str(REPO / "examples" / "teleop_viser.py"), "--url", url, "--port", str(port), "--state-dir", str(state_dir),
            "--proof-log", str(proof_log), *extra]


BROWSER_STEPS: dict[str, threading.Event] = {}


def browser(viser_url: str, rerun_url: str, *extra: str) -> None:
    """Run the headless browser; each "[browser] <step>" line it prints sets BROWSER_STEPS[<step>] (the raw client times its
    own commands against the Viser clicks with them)."""
    command = ["uv", "run", "--script", str(HERE / "teleop_proof_browser.py"), "--viser", viser_url, "--rerun", rerun_url,
               "--out", str(OUT), *extra]
    print(f"[proof] browser: {' '.join(command)[:200]}", flush=True)
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    started.append(process)
    for line in process.stdout:
        print(line.rstrip(), flush=True)
        if line.startswith("[browser] "):
            BROWSER_STEPS.setdefault(line[10:].strip(), threading.Event()).set()
    if process.wait(timeout=600) != 0:
        raise RuntimeError(f"browser exited {process.returncode}")


def wait_step(prefix: str, timeout_s: float) -> bool:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if any(step.startswith(prefix) for step in list(BROWSER_STEPS)):
            return True
        time.sleep(0.05)
    return False


def jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()] if path.exists() else []


def rerun_series(rrd: Path, entity: str) -> list[tuple[float, float]]:
    """(t, value) rows of one scalar entity, read with Rerun's own CLI (`rerun rrd print -vvv`), never our code."""
    out = subprocess.run([str(RERUN), "rrd", "print", "-vvv", str(rrd)], capture_output=True, text=True, timeout=600).stdout
    rows, inside = [], False
    row = re.compile(r"│ │ row_\S+\s+┆ \S+\s+┆ PT([0-9.]+)S\s+┆ \S+\s+┆ \[([-0-9.e]+)\]")
    for line in out.splitlines():
        if line.startswith("Chunk("):
            inside = f" - {entity} - " in line
        elif inside and (match := row.search(line)):
            rows.append((float(match.group(1)), float(match.group(2))))
    return sorted(rows)


def nearest(series: list[tuple[float, float]], stamp: float) -> tuple[float, float] | None:
    best = min(series, key=lambda item: abs(item[0] - stamp), default=None)
    return best


# ---------------------------------------------------------------- sim


def prove_sim(seconds: float) -> dict:
    work = scratch()
    status = work / "sim.json"
    sim = start([str(VENV_PYTHON), str(REPO / "examples" / "teleop_sim.py"), "--status-file", str(status)], work / "sim.log")
    wait_for(status, r"foxglove")
    doors = json.loads(status.read_text())
    fox_url, rerun_url = doors["foxglove"], doors["rerun"]
    proxy = unquote(rerun_url.split("url=", 1)[1])
    viser_port = free_port()
    viser_log = work / "viser_proof.jsonl"
    start(viewer_command(fox_url, viser_port, work / "viser_state", viser_log, "--source", "viser-gui"), work / "viser.log")
    wait_for(work / "viser.log", r"\[teleop-viser\] http://127\.0\.0\.1:\d+")
    viser_url = f"http://127.0.0.1:{viser_port}"
    rrd_dir = work / "rerun_download"
    rrd_dir.mkdir(exist_ok=True)
    download = start([str(RERUN), "download", proxy, "-o", str(rrd_dir)], work / "download.log")
    raw = RawClient(fox_url, ("/servo/state", "/teleop/command", "/teleop/state", "/events"), publish=True)
    t0 = time.time()
    time.sleep(3)
    raw.publish({"source": "foxglove-raw", "kind": "enable"})
    time.sleep(1)
    raw.publish({"source": "foxglove-raw", "kind": "joint_target", "positions": {JOINT: math.radians(15.0)}, "speed": math.radians(30)})
    time.sleep(1.5)
    # the browser drives Viser (Enable, jog J1 +, target -20, Stop) while Rerun watches; the raw client keeps subscribing
    browser_thread = threading.Thread(target=browser, args=(viser_url, rerun_url), daemon=True)
    browser_thread.start()
    # a second commander at the SAME time as Viser: while Viser jogs J1, the raw client jogs J2 (refreshed, deadman-honest)
    if not wait_step("click Jog +", 300):
        raise RuntimeError("the browser never jogged")
    for _ in range(10):
        raw.publish({"source": "foxglove-raw", "kind": "jog", "joint": "revolute_6", "velocity": math.radians(8)})
        time.sleep(0.1)
    browser_thread.join(timeout=600)
    time.sleep(1)
    raw.publish({"source": "foxglove-raw", "kind": "jog", "joint": JOINT, "velocity": 0.2})  # after Viser's stop: refused
    time.sleep(0.5)
    raw.publish({"source": "foxglove-raw", "kind": "enable"})
    raw.publish({"source": "foxglove-raw", "kind": "joint_target", "positions": {JOINT: 0.0}})
    while time.time() - t0 < seconds:
        time.sleep(0.5)
    raw.publish({"source": "foxglove-raw", "kind": "stop"})
    time.sleep(1.5)
    raw.close()
    duration = time.time() - t0
    for process in (download,):
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=10)
    stop_all()
    started.clear()
    run_path = Path(doors["run"])
    events = jsonl(run_path / "events.jsonl")
    return analyse_sim(raw, viser_log, next(rrd_dir.glob("*.rrd")), events, duration, doors, viser_url, run_path)


def analyse_sim(raw: RawClient, viser_log: Path, rrd: Path, events: list[dict], duration: float, doors: dict, viser_url: str,
                run_path: Path) -> dict:
    index = 0  # JOINT's index in the sim's name list
    fox = [(stamp_from(data), data["position_deg"][index]) for _log, _wall, data in raw.received["/servo/state"]]
    fox = [(s, v) for s, v in fox if s is not None]
    rerun = rerun_series(rrd, f"/servo/state/position_deg/{index}")
    viser_rows = jsonl(viser_log)
    drawn = [row for row in viser_rows if row["kind"] == "drawn" and JOINT in row.get("joints", {})]
    received = [row for row in viser_rows if row["kind"] == "received"]
    # moments: Viser draws ~10 per second; take every drawn sample whose stamp is in all three, then pick spread-out ones
    fox_by_ms = {ms(s): v for s, v in fox}
    rerun_by_ms = {ms(s): v for s, v in rerun}
    matched = []
    for row in drawn:
        key = round(row["sample_wall"][JOINT] * 1000)  # the viewer's stamps are whole ms (bam-joint-state/1 stamp_utc)
        if key in fox_by_ms and key in rerun_by_ms:
            stamp = key / 1000
            matched.append({"stamp": stamp, "stamp_utc": utc(stamp), "foxglove_deg": fox_by_ms[key], "rerun_deg": rerun_by_ms[key],
                            "viser_deg": math.degrees(row["joints"][JOINT])})
    unique = list({row["stamp"]: row for row in matched}.values())
    unique.sort(key=lambda row: row["stamp"])
    # the table: the moments around each command plus the extremes
    for row in unique:
        row["max_diff_deg"] = max(row["foxglove_deg"], row["rerun_deg"], row["viser_deg"]) - min(row["foxglove_deg"], row["rerun_deg"],
                                                                                                    row["viser_deg"])
    teleop_events = [{"name": event["name"], "utc": utc(event["start"]), **{k: event["fields"].get(k) for k in
                      ("source", "accepted", "reason", "joint", "velocity_deg_s", "target_deg")}}
                     for event in events if event["name"].startswith("teleop.")]
    by_source: dict[str, dict] = {}
    for event in teleop_events:
        entry = by_source.setdefault(event["source"], {"accepted": 0, "refused": 0})
        entry["accepted" if event["accepted"] else "refused"] += 1
    values = [v for _s, v in fox]
    picks = pick_moments(unique, events)
    (OUT / "proof-sim-matched.json").write_text(json.dumps(unique))
    proof = {
        "kind": "sim", "duration_s": round(duration, 1), "joint": JOINT, "doors": doors, "viser": viser_url, "run": str(run_path),
        "received": {"foxglove_raw_client_servo_state": raw.counts["/servo/state"], "foxglove_raw_client_teleop_command": raw.counts["/teleop/command"],
                     "rerun_server_rows_position_deg_0": len(rerun), "viser_adapter_servo_state": len(received), "viser_drawn_ticks": len(drawn)},
        "joint_range_deg": [round(min(values), 2), round(max(values), 2)] if values else None,
        "matched_moments": len(unique),
        "max_diff_deg_over_all_matched": round(max((row["max_diff_deg"] for row in unique), default=float("nan")), 9),
        "table": picks, "commands_by_source": by_source, "teleop_events": teleop_events, "raw_client_sent": raw.sent,
    }
    return proof


def ms(stamp: float) -> int:
    """Whole milliseconds, truncated like the viewer's stamp_utc (joint_state_feed.utc)."""
    return int(math.floor(stamp * 1000 + 1e-6))


def stamp_from(data: dict) -> float | None:
    header = data.get("header") or {}
    stamp = header.get("stamp")
    return float(stamp) if isinstance(stamp, (int, float)) else None


def utc(stamp: float) -> str:
    return time.strftime("%H:%M:%S", time.gmtime(stamp)) + f".{int((stamp % 1) * 1000):03d}Z"


def pick_moments(rows: list[dict], events: list[dict]) -> list[dict]:
    """One row per phase: the start, 1.5 s after each command that CHANGED something (the 10 Hz jog refreshes collapse into
    one), and the end; each tagged with the command it follows."""
    if not rows:
        return []
    stamps = [row["stamp"] for row in rows]
    picks = [{**rows[0], "after": "start"}]
    jogs_seen: set[tuple] = set()
    for event in events:
        fields = event["fields"]
        if not event["name"].startswith("teleop.") or event["name"] == "teleop.jog_expired":
            continue
        if event["name"] == "teleop.jog" and fields.get("accepted"):
            # a held jog is ten refreshes a second, interleaved with the other commander's: one row per jog burst
            key = (fields.get("source"), fields.get("joint"), round(event["start"] / 2.5))
            if key in jogs_seen:
                continue
            jogs_seen.add(key)
        index = min(range(len(rows)), key=lambda i: abs(stamps[i] - (event["start"] + 1.5)))
        what = f"{event['name']} from {fields.get('source')}" + ("" if fields.get("accepted") else " (REFUSED)")
        if fields.get("joint"):
            what += f" {fields['joint']} {fields.get('velocity_deg_s', 0):+.0f} deg/s"
        if fields.get("target_deg"):
            what += f" {fields['target_deg']}"
        picks.append({**rows[index], "after": what})
    picks.append({**rows[-1], "after": "end"})
    return picks


# ---------------------------------------------------------------- real (view only)


def service_doors() -> tuple[str, str]:
    doc = json.loads(Path("~/.cache/data-recorder/rerun.json").expanduser().read_text())
    fox = (doc.get("foxglove") or {}).get("url") or "ws://127.0.0.1:8765"
    return fox, doc.get("viewer_url") or "http://127.0.0.1:9090"


def clients_on(port: int) -> int:
    out = subprocess.run(["ss", "-Htn", "state", "established", f"( sport = :{port} )"], capture_output=True, text=True).stdout
    return len([line for line in out.splitlines() if line.strip()])


def prove_real(seconds: float) -> dict:
    work = scratch()
    fox_url, rerun_url = service_doors()
    before = clients_on(int(fox_url.rsplit(":", 1)[1]))
    viser_port = free_port()
    viser_log = work / "real_viser_proof.jsonl"
    start(viewer_command(fox_url, viser_port, work / "real_viser_state", viser_log, "--view-only", "--camera"), work / "real_viser.log")
    wait_for(work / "real_viser.log", r"\[teleop-viser\] http://127\.0\.0\.1:\d+")
    raw = RawClient(fox_url, ("/servo/state",), publish=False)  # read only: never advertises
    time.sleep(3)
    during = clients_on(int(fox_url.rsplit(":", 1)[1]))
    t0 = time.time()
    shots = threading.Thread(target=browser, args=(f"http://127.0.0.1:{viser_port}", rerun_url, "--shots-only", "--prefix", "real-",
                                                   "--load-s", "15"), daemon=True)
    shots.start()
    samples = []
    while time.time() - t0 < seconds:
        time.sleep(1.0)
        samples.append({"wall": time.time(), "clients_8765": clients_on(int(fox_url.rsplit(":", 1)[1])),
                        "raw_servo_state": raw.counts["/servo/state"]})
    shots.join(timeout=300)
    raw.close()
    stop_all()
    started.clear()
    fox = [(stamp_from(data), data["position_deg"][0]) for _l, _w, data in raw.received["/servo/state"]]
    fox_by_ms = {ms(s): v for s, v in fox if s is not None}
    rows = jsonl(viser_log)
    drawn = [row for row in rows if row["kind"] == "drawn" and JOINT in row.get("joints", {})]
    matched = list({round(r["sample_wall"][JOINT] * 1000): {"stamp_utc": utc(r["sample_wall"][JOINT]),
                                                           "foxglove_deg": fox_by_ms[round(r["sample_wall"][JOINT] * 1000)],
                                                           "viser_deg": math.degrees(r["joints"][JOINT]),
                                                           "viser_age_s": round(r["age_s"][JOINT], 2)}
                    for r in drawn if round(r["sample_wall"][JOINT] * 1000) in fox_by_ms}.values())
    gaps = []
    stamps = sorted({s for s, _v in fox if s is not None})
    for a, b in zip(stamps, stamps[1:]):
        if b - a > 3.0:
            gaps.append({"from": utc(a), "to": utc(b), "seconds": round(b - a, 1)})
    return {"kind": "real", "duration_s": seconds, "foxglove": fox_url, "rerun": rerun_url,
            "clients_8765_before_ours": before, "clients_8765_with_ours": during, "samples": samples[::10],
            "raw_client_servo_state": raw.counts["/servo/state"], "viser_adapter_servo_state": len([r for r in rows if r["kind"] == "received"]),
            "viser_drawn_ticks": len(drawn), "matched_moments": len(matched), "table": matched[:: max(1, len(matched) // 8)][:10],
            "max_viser_age_s": max((r["age_s"][JOINT] for r in drawn), default=None), "feed_gaps_over_3s": gaps}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("which", choices=("sim", "real"))
    parser.add_argument("--seconds", type=float, default=75.0)
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    try:
        proof = prove_sim(args.seconds) if args.which == "sim" else prove_real(args.seconds)
    finally:
        stop_all()
    target = OUT / f"proof-{args.which}.json"
    target.write_text(json.dumps(proof, indent=1, default=str))
    print(f"[proof] wrote {target}")
    print(json.dumps({k: v for k, v in proof.items() if k not in ("teleop_events", "raw_client_sent", "samples")}, indent=1, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
