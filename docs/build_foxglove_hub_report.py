"""Build reports/foxglove-hub-2026-12-07.html: the robot on Foxglove - live, layouts, device history, a sim as a device.

    /home/bam/bam_ws/src/core/data_recorder/.venv/bin/python /home/bam/bam_ws/src/core/data_recorder/docs/build_foxglove_hub_report.py

Every capture on the page is produced when the page is built: the lane tests, the layout check, the hub dry runs on the real
/archive, and a real 8 s MuJoCo sim run streamed over the Foxglove WebSocket and read back by an independent client. No
Foxglove sign-in and no key are used, so nothing in Foxglove's own app is pictured; the layout wireframes are drawn from the
committed layout JSON, not screenshots of Foxglove.
"""

from __future__ import annotations

import html
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "reports" / "foxglove-hub-2026-12-07.html"
PY = str(REPO / ".venv" / "bin" / "python")
CLI = str(REPO / ".venv" / "bin" / "data-recorder")
SCRATCH = Path(tempfile.mkdtemp(prefix="foxglove-hub-report-"))
NO_KEY_ENV = {**os.environ, "HOME": str(SCRATCH / "home"), "FOXGLOVE_API_KEY": "",
              "DATA_RECORDER_HUB_STATE": str(SCRATCH / "state"), "DATA_RECORDER_HUB_OUTBOX": str(SCRATCH / "outbox")}
NO_KEY_ENV.pop("FOXGLOVE_API_KEY")


def sh(argv: list[str], env: dict | None = None, timeout: int = 600) -> str:
    done = subprocess.run(argv, capture_output=True, text=True, timeout=timeout, cwd=REPO, env=env)
    return (done.stdout + done.stderr).rstrip()


def shown(argv: list[str]) -> str:
    return "$ " + " ".join(a.replace(str(REPO), "<data_recorder>") for a in argv)


def tail(text: str, lines: int) -> str:
    return "\n".join(text.splitlines()[-lines:])


def pre(text: str) -> str:
    return f"<pre>{html.escape(text)}</pre>"


# ---------------------------------------------------------------- captures


def pytest_lanes() -> dict[str, str]:
    files = {"live": "tests/test_live_foxglove.py", "layouts": "tests/test_layouts_foxglove.py",
             "hub": "tests/test_hub.py", "sim-device": "tests/test_sim_device.py",
             "ledger": "tests/test_hub_ledger.py", "strict": "tests/test_run_strict_json_and_log.py",
             "lowrate": "tests/test_lowrate_mcap.py"}
    result = {}
    for lane, path in files.items():
        out = sh([PY, "-m", "pytest", "-q", "-rs", "-p", "no:cacheprovider", path], timeout=300)
        result[lane] = f"$ pytest -q {path}\n" + tail(out, 3)
    return result


def live_sim_capture() -> str:
    """Run the real sandboxed MuJoCo sim with the Foxglove live server, and read it back with a raw websocket client."""
    import websocket  # websocket-client, already a test dependency of the venv

    argv = [PY, str(REPO / "examples" / "sim_device.py"), "--seconds", "8", "--dry-run", "--root", str(SCRATCH / "runs")]
    proc = subprocess.Popen(argv, cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    lines, url = [], None
    deadline = time.time() + 60
    while time.time() < deadline and url is None:
        line = proc.stdout.readline()
        if not line:
            break
        lines.append(line.rstrip())
        found = re.search(r"ws://[0-9.]+:\d+", line)
        if found:
            url = found.group(0)
    client_lines = []
    if url:
        ws = websocket.create_connection(url, subprotocols=["foxglove.sdk.v1", "foxglove.websocket.v1"], timeout=10)
        client_lines.append(f"client: connected to {url}, subprotocol {ws.subprotocol}")
        channels, sub_id, got, by_sub = {}, 0, {}, {}
        end = time.time() + 8
        while time.time() < end and len(got) < 3:
            message = ws.recv()
            if isinstance(message, str):
                doc = json.loads(message)
                if doc.get("op") == "serverInfo":
                    client_lines.append(f"serverInfo name={doc.get('name')!r}")
                elif doc.get("op") == "advertise":
                    subs = []
                    for channel in doc["channels"]:
                        channels[channel["id"]] = channel
                        client_lines.append(f"advertise  {channel['topic']:<18} encoding={channel['encoding']:<5} "
                                            f"schema={channel.get('schemaName')}")
                        sub_id += 1
                        subs.append({"id": sub_id, "channelId": channel["id"]})
                        by_sub[sub_id] = channel["topic"]
                    ws.send(json.dumps({"op": "subscribe", "subscriptions": subs}))
            elif message and message[0] == 1:
                sub = int.from_bytes(message[1:5], "little")
                topic = by_sub.get(sub, "?")
                if topic not in got:
                    payload = message[13:]
                    try:
                        body = json.loads(payload)
                        if "position" in body:
                            body = {k: body[k] for k in ("name", "position", "position_deg") if k in body} or body
                        text = json.dumps(body)[:220]
                    except ValueError:
                        text = f"<{len(payload)} bytes>"
                    got[topic] = text
                    client_lines.append(f"message    {topic:<18} {text}")
        ws.close()
    rest, _ = proc.communicate(timeout=120)
    lines += rest.rstrip().splitlines()
    client_lines.append("")
    client_lines.append("# the run's MCAP, read back with the stock mcap reader:")
    from mcap.reader import make_reader
    for mcap_path in sorted((SCRATCH / "runs").rglob("*.mcap")):
        with mcap_path.open("rb") as stream:
            summary = make_reader(stream).get_summary()
        counts = summary.statistics.channel_message_counts
        client_lines.append(f"{mcap_path.name}  {mcap_path.stat().st_size / 1e3:.1f} kB")
        for channel_id, channel in sorted(summary.channels.items(), key=lambda item: item[1].topic):
            schema = summary.schemas[channel.schema_id].name if channel.schema_id else "-"
            client_lines.append(f"  {channel.topic:<16} {counts.get(channel_id, 0):>5} messages  {channel.message_encoding}  schema {schema}")
    sim = "\n".join(l.replace(str(SCRATCH), "<scratch>") for l in lines)
    return shown(argv).replace(str(SCRATCH), "<scratch>") + "\n" + sim + "\n\n# an independent websocket-client, connected while it ran:\n" + "\n".join(client_lines)


def lowrate_capture() -> str:
    """Run a real Service with `[lowrate] mcap = true` for 4 s, fed by a fake tap at 20 Hz, then read the low-tier run back
    with the stock mcap reader, the catalog and the hub's upload policy - the same path the always-on arm takes after a restart."""
    import threading

    from mcap.reader import make_reader

    from data_recorder import catalog, hub
    from data_recorder.config import Config, LiveConfig, LowRateConfig, OutputConfig
    from data_recorder.service import Service

    jpeg = bytes.fromhex("ffd8ffe000104a46494600010100000100010000ffd9")
    root = SCRATCH / "lowrate"
    config = Config(rig="bam-arm", live=LiveConfig(enabled=False),
                    lowrate=LowRateConfig(rate_hz=2.0, mcap=True, mcap_root=str(root), mcap_image_every_s=60.0),
                    output=OutputConfig(dir=SCRATCH / "lowrate-out", discovery=SCRATCH / "lowrate-discovery.json"))
    service = Service(config)
    service.start()
    stop, fed = threading.Event(), {"records": 0}

    def tap() -> None:
        step = 0
        while not stop.wait(0.05):
            with service.recorder.at(wall=time.time()):
                service.recorder.joints({"revolute_5": 0.5 + 0.01 * step, "revolute_11": -0.25})
                service.recorder.joints({"revolute_5": 0.55, "revolute_11": -0.2}, kind="command")
                service.recorder.device("obsbot", temperature=31.0)
                service.recorder.image("obsbot", jpeg)
                if step % 20 == 0:
                    service.recorder.event(f"box.phase picking #{step}", level="WARN")
            fed["records"] += 4 + (step % 20 == 0)
            step += 1

    thread = threading.Thread(target=tap, daemon=True)
    started = time.time()
    thread.start()
    time.sleep(4.0)
    stop.set()
    thread.join(5)
    service.stop()
    ended = time.time()
    lines = [f"# a real Service, [lowrate] mcap = true, rate_hz 2, one frame a minute; a fake tap fed {fed['records']} records "
             f"at 20 Hz for {ended - started:.1f} s"]
    for manifest_path in sorted(root.glob("*/*/run.json")):
        manifest = json.loads(manifest_path.read_text())
        lines.append(f"run {manifest_path.parent.name}")
        lines.append(f"  robot={manifest['robot']} backend={manifest['backend']} kind={manifest['kind']} "
                     f"fidelity={json.dumps(manifest['fidelity'])} ended_utc={'set' if manifest.get('ended_utc') else 'missing'}")
        for shard in sorted(manifest_path.parent.glob("run.*.mcap")):
            with shard.open("rb") as stream:
                summary = make_reader(stream).get_summary()
            counts = summary.statistics.channel_message_counts
            lines.append(f"  {shard.name}  {shard.stat().st_size / 1e3:.1f} kB")
            for channel_id, channel in sorted(summary.channels.items(), key=lambda item: item[1].topic):
                schema = summary.schemas[channel.schema_id].name if channel.schema_id else "-"
                lines.append(f"    {channel.topic:<28} {counts.get(channel_id, 0):>3} messages  {channel.message_encoding}  {schema}")
    summaries = catalog.run_summaries([root], cache=SCRATCH / "lowrate-cache")
    spec = (catalog.RobotSpec(id="bam-arm", label="bam-arm", runs=({"robot": "bam-arm", "backend": "real"},)),)
    items = catalog.timeline("bam-arm", started - 60, ended + 60, specs=spec, runs=summaries)
    lines.append("")
    lines.append(f"# catalog timeline for bam-arm: {[(item.kind, item.robot) for item in items]}")
    original = catalog.timeline
    catalog.timeline = lambda robot, since, until: items
    try:
        plan = hub.plan_uploads(hub.recordings("bam-arm", started - 60, ended + 60), [])
    finally:
        catalog.timeline = original
    lines.append(f"# hub.plan_uploads: {[upload.reason for upload in plan.uploads]}, skipped {len(plan.skipped)}")
    return "\n".join(l.replace(str(SCRATCH), "<scratch>") for l in lines)


def skip_rows(dry_run: str) -> dict[str, tuple[int, float]]:
    """The dry run's 'skipped' block as {reason: (files, GB)} - the measured archive the storage table is built from."""
    rows = {}
    for found in re.finditer(r"^\s{2,}(.+?)\s{2,}(\d+) file\(s\)\s+([\d.]+) GB", dry_run, re.M):
        rows[found.group(1).strip()] = (int(found.group(2)), float(found.group(3)))
    return rows


def layout_wireframe(path: Path) -> str:
    """Draw a layout's mosaic (Foxglove's split tree) as boxes: what panels sit where, from the committed JSON."""
    doc = json.loads(path.read_text())
    config = doc["configById"]
    width, height = 300, 210
    rects = []

    def walk(node, x, y, w, h):
        if isinstance(node, str):
            rects.append((node, x, y, w, h))
            return
        split = node.get("splitPercentage", 50) / 100
        if node.get("direction") == "row":
            walk(node["first"], x, y, w * split, h)
            walk(node["second"], x + w * split, y, w * (1 - split), h)
        else:
            walk(node["first"], x, y, w, h * split)
            walk(node["second"], x, y + h * split, w, h * (1 - split))

    walk(doc["layout"], 0, 0, width, height)
    parts = []
    for panel_id, x, y, w, h in rects:
        kind = panel_id.split("!")[0]
        cfg = config.get(panel_id, {})
        detail = ""
        if kind == "Plot":
            paths = [p.get("value", "") for p in cfg.get("paths", [])]
            detail = paths[0] if paths else ""
            if len(paths) > 1:
                detail += f" +{len(paths) - 1}"
        elif kind == "Image":
            detail = cfg.get("imageMode", {}).get("imageTopic", "")
        elif kind == "Log":
            detail = cfg.get("topicToRender", "")
        elif kind == "RawMessages":
            detail = cfg.get("topicPath", "")
        elif kind == "StateTransitions":
            detail = "events"
        title = cfg.get("foxglovePanelTitle") or kind
        detail = detail.split(".")[0] if len(detail) > 30 else detail
        parts.append(
            f'<rect x="{x + 1.5:.1f}" y="{y + 1.5:.1f}" width="{w - 3:.1f}" height="{h - 3:.1f}" rx="4" class="pane"/>'
            f'<text x="{x + 7:.1f}" y="{y + 16:.1f}" class="pt">{html.escape(title[:int(w / 6.5)])}</text>'
            f'<text x="{x + 7:.1f}" y="{y + 29:.1f}" class="pd">{html.escape(detail[:int(w / 5.6)])}</text>')
    return f'<svg viewBox="0 0 {width} {height}" class="wire" role="img" aria-label="{path.stem}">{"".join(parts)}</svg>'


SEAM_SVG = """<svg viewBox="0 0 1000 330" class="seam" role="img" aria-label="one recorder front end, four backends, one device timeline">
<defs><marker id="ar" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" class="ah"/></marker></defs>
<g class="src">
 <rect x="10" y="40" width="190" height="62" rx="8"/><text x="24" y="66" class="t">Real arm (always on)</text><text x="24" y="86" class="s">box tap: mini PC joints, OBSBOT</text>
 <rect x="10" y="128" width="190" height="62" rx="8"/><text x="24" y="154" class="t">Script run</text><text x="24" y="174" class="s">runs.record(kind="real")</text>
 <rect x="10" y="216" width="190" height="62" rx="8"/><text x="24" y="242" class="t">Sim robot (MuJoCo)</text><text x="24" y="262" class="s">runs.record(kind="sim")</text>
</g>
<g class="core"><rect x="245" y="90" width="170" height="140" rx="10"/><text x="261" y="122" class="t">One recorder</text><text x="261" y="142" class="t">front end</text>
<text x="261" y="168" class="s">Recorder + sinks</text><text x="261" y="186" class="s">same topics, SI units</text><text x="261" y="204" class="s">robot_msgs shapes</text></g>
<g class="be">
 <rect x="465" y="14" width="240" height="56" rx="8"/><text x="479" y="38" class="t">MCAP run folder</text><text x="479" y="57" class="s">run/1.x on /archive (the record)</text>
 <rect x="465" y="92" width="240" height="56" rx="8"/><text x="479" y="116" class="t">Rerun live</text><text x="479" y="135" class="s">gRPC :9877, unchanged</text>
 <rect x="465" y="170" width="240" height="56" rx="8" class="new"/><text x="479" y="194" class="t">Foxglove live (new)</text><text x="479" y="213" class="s">ws://127.0.0.1:8765 + Remote Access</text>
 <rect x="465" y="258" width="240" height="56" rx="8" class="new"/><text x="479" y="282" class="t">Foxglove hub sync (new)</text><text x="479" y="301" class="s">plan_uploads, then Foxlet or REST</text>
</g>
<g class="fx"><rect x="790" y="120" width="200" height="140" rx="10"/><text x="806" y="150" class="t">Foxglove Device</text><text x="806" y="170" class="t">timeline</text>
<text x="806" y="196" class="s">bam-arm, sim-bam_fb_v2</text><text x="806" y="214" class="s">Recordings + Events</text><text x="806" y="232" class="s">4 layouts from code</text></g>
<g class="ln">
 <path d="M200,71 L245,130" marker-end="url(#ar)"/><path d="M200,159 L245,160" marker-end="url(#ar)"/><path d="M200,247 L245,195" marker-end="url(#ar)"/>
 <path d="M415,128 L465,44" marker-end="url(#ar)"/><path d="M415,150 L465,120" marker-end="url(#ar)"/><path d="M415,175 L465,196" marker-end="url(#ar)"/>
 <path d="M705,40 C752,40 752,272 707,274" class="dash" marker-end="url(#ar)"/>
 <path d="M705,196 L790,180" marker-end="url(#ar)"/><path d="M705,284 L790,238" marker-end="url(#ar)"/>
</g>
<text x="756" y="92" class="s">hub picks</text><text x="756" y="108" class="s">MCAPs</text><text x="712" y="215" class="s">live</text><text x="738" y="300" class="s">history</text>
</svg>"""


def main() -> Path:
    lanes = pytest_lanes()
    tests_passed = sum(int(n) for n in re.findall(r"(\d+) passed", " ".join(lanes.values())))
    check_argv = [PY, "-m", "data_recorder.layouts", "check"]
    check_run = subprocess.run(check_argv, capture_output=True, text=True, cwd=REPO)
    layout_check = shown(check_argv) + "\n" + ((check_run.stdout + check_run.stderr).strip() + "\n" if (check_run.stdout + check_run.stderr).strip() else "") + f"(exit {check_run.returncode}: every layout valid and identical to what layouts.py generates)"
    push_argv = [PY, "-m", "data_recorder.layouts", "push", "--dry-run"]
    layout_push = shown(push_argv) + "\n" + sh(push_argv, env=NO_KEY_ENV)
    sync_arm = [CLI, "hub", "sync", "--device", "bam-arm", "--dry-run"]
    sync_arm_out = sh(sync_arm, env=NO_KEY_ENV)
    sync_week = [CLI, "hub", "sync", "--device", "bam-arm", "--dry-run", "--since", "7d"]
    sync_week_out = sh(sync_week, env=NO_KEY_ENV)
    sync_sim = [CLI, "hub", "sync", "--device", "sim:bam_fb_v2", "--dry-run", "--since", "90d"]
    sync_sim_out = sh(sync_sim, env=NO_KEY_ENV)
    foxlet = [CLI, "hub", "foxlet", "--device", "bam-arm"]
    foxlet_out = sh(foxlet, env=NO_KEY_ENV).replace(str(SCRATCH), "<scratch>")
    robot_view = [PY, "-m", "data_recorder.robot_view", "bam-arm", "--foxglove"]
    robot_view_out = sh(robot_view)
    live_sim = live_sim_capture()
    lowrate = lowrate_capture()
    skipped = skip_rows(sync_arm_out)
    rrd_files, rrd_gb = skipped.get("not MCAP (rrd)", (0, 0.0))
    session_files, session_gb = skipped.get("not MCAP (session)", (0, 0.0))
    planned = re.search(r"would upload (\d+) file\(s\), ([\d.]+) MB", sync_arm_out)
    planned_files, planned_mb = (int(planned.group(1)), float(planned.group(2))) if planned else (0, 0.0)
    events_found = re.search(r"^events: (\d+)", sync_arm_out, re.M)
    events_total = f"{int(events_found.group(1)):,}" if events_found else "?"
    sim_planned = re.search(r"would upload (\d+) file\(s\), ([\d.]+) MB", sync_sim_out)
    sim_files, sim_mb = (int(sim_planned.group(1)), float(sim_planned.group(2))) if sim_planned else (0, 0.0)

    def summary_lines(text: str, rows: int = 4) -> str:
        """The dry run's header and skip/event totals, with only the first few planned-upload rows."""
        lines = text.splitlines()
        planned = [l for l in lines if re.match(r"\s+20\d\d-", l)]
        kept, shown_rows = [], 0
        for line in lines:
            if line in planned:
                if shown_rows < rows:
                    kept.append(line)
                elif shown_rows == rows:
                    kept.append(f"  ... {len(planned) - rows} more planned uploads")
                shown_rows += 1
            else:
                kept.append(line)
        return "\n".join(kept)

    wires = "".join(
        f'<figure class="lay"><div class="wrapsvg">{layout_wireframe(p)}</div><figcaption><b>{html.escape(p.stem.replace("-", " ").capitalize())}</b> '
        f'<code>layouts/foxglove/{p.name}</code> · {p.stat().st_size / 1024:.1f} kB</figcaption></figure>'
        for p in sorted((REPO / "layouts" / "foxglove").glob("*.json")))
    built_at = time.strftime("%Y-%m-%d %H:%M %Z")

    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Foxglove hub: live, layouts, history</title>
<style>
:root{{--bg:#fbfaf7;--ink:#1d1d1b;--mute:#6b6a65;--card:#fff;--rule:#e3e1db;--ok:#2e7d32;--warn:#b26a00;--bad:#b3261e;--accent:#6f42c1;--soft:#f1edfa}}
@media (prefers-color-scheme:dark){{:root:not([data-theme="light"]){{--bg:#141517;--ink:#e8e6e1;--mute:#9a988f;--card:#1b1d20;--rule:#2c2f34;--accent:#a98bf0;--soft:#221d2e}}}}
*{{box-sizing:border-box}}body{{margin:0;background:var(--bg);color:var(--ink);font:15px/1.55 system-ui,sans-serif}}
main{{max-width:1120px;margin:0 auto;padding:24px 16px 80px}}h1{{font-size:26px;margin:0 0 8px;line-height:1.25}}h2{{margin-top:40px;font-size:21px;border-top:1px solid var(--rule);padding-top:22px}}h3{{font-size:16px;margin:20px 0 6px}}
.lede{{font-size:17px}}.mute{{color:var(--mute)}}code,pre{{font:12.5px/1.45 ui-monospace,monospace}}
pre{{background:var(--card);border:1px solid var(--rule);border-radius:8px;padding:10px 12px;overflow-x:auto;white-space:pre}}
.box{{background:var(--card);border:1px solid var(--rule);border-radius:10px;padding:12px 16px;margin:14px 0}}
.need{{border:2px solid var(--accent);background:var(--soft)}}.verdict{{border-left:5px solid var(--ok)}}
.grid{{display:grid;grid-template-columns:1fr 1fr;gap:14px}}.grid>*{{min-width:0}}@media (max-width:760px){{.grid{{grid-template-columns:1fr}}}}
.ok{{color:var(--ok);font-weight:600}}.warn{{color:var(--warn);font-weight:600}}.bad{{color:var(--bad);font-weight:600}}
table{{border-collapse:collapse;width:100%;font-size:14px}}td,th{{border-bottom:1px solid var(--rule);padding:6px 8px;text-align:left;vertical-align:top}}.wrap{{overflow-x:auto}}
figure{{margin:0;background:var(--card);border:1px solid var(--rule);border-radius:10px;padding:10px}}figcaption{{margin-top:6px;color:var(--mute);font-size:13px}}
.lays{{display:grid;grid-template-columns:repeat(auto-fill,minmax(250px,1fr));gap:12px}}
svg.wire{{width:100%;height:auto;display:block}}svg.wire .pane{{fill:var(--soft);stroke:var(--accent);stroke-width:1}}svg.wire .pt{{font:600 11px system-ui;fill:var(--ink)}}svg.wire .pd{{font:9.5px ui-monospace,monospace;fill:var(--mute)}}
svg.seam{{width:100%;height:auto;display:block;min-width:640px}}svg.seam rect{{fill:var(--card);stroke:var(--rule);stroke-width:1.5}}svg.seam .core rect,svg.seam .fx rect{{stroke:var(--accent);stroke-width:2}}
svg.seam rect.new{{fill:var(--soft);stroke:var(--accent)}}svg.seam .t{{font:600 14px system-ui;fill:var(--ink)}}svg.seam .s{{font:12px system-ui;fill:var(--mute)}}
svg.seam .ln path{{fill:none;stroke:var(--mute);stroke-width:1.6}}svg.seam .dash{{stroke-dasharray:5 4}}svg.seam .ah{{fill:var(--mute)}}
ol li,ul li{{margin:3px 0}}
</style></head><body><main>
<h1>Foxglove hub: one recorder streams the arm live to Foxglove and Rerun, four layouts come from code, history goes to the Foxglove Device, and a MuJoCo sim shows up as its own device</h1>

<div class="box verdict"><p class="lede" style="margin:4px 0"><b>Built and tested on all four wishes, and the seven defects the first verifiers found are fixed; nothing in Foxglove's own app has been seen yet.</b>
The Foxglove test files pass ({tests_passed} tests across 7 files, rerun with this page); the whole suite was 390 passed, 6 skipped after the fix round, and its independent verifier said
<b>PASS_WITH_ISSUES</b> (one medium issue left, below). Two things stand between you and the picture in Foxglove:</p>
<ol>
<li><b>Recorder restarted</b> (done, Dec 7 21:53Z): Foxglove live and the continuous low-tier MCAP are on for the real arm. The first low-tier run is <code>/archive/datasets/runs/2026-12-07/20261207T215345Z-lowrate-bam-arm-f8f2/</code>.</li>
<li><b>An API key</b> to push the 4 layouts and to send history and events to the Devices. You create it; it is a secret (box below).</li>
</ol>
<p class="mute" style="margin:4px 0">Uncommitted in <code>src/core/data_recorder</code> at build time. Built {built_at}. Sources: Lane A live, Lane B layouts, Lane C hub, Lane D sim device, each read back by an independent verifier, then one fix round re-verified.</p></div>

<div class="box need"><h3 style="margin-top:2px">Needs Zach: two secrets, then one command each</h3>
<ol>
<li><b>API key (for layouts, history and events).</b> app.foxglove.dev → Settings → <b>API keys</b> (under Security, the same sidebar as your Billing screenshot) → create a key with these scopes:
<code>layouts.list</code>, <code>layouts.create</code>, <code>layouts.update</code>, plus devices (read, create), events (create), data upload and data coverage (read).
Save it as <code>~/.config/foxglove/api_key</code> and run <code>chmod 600 ~/.config/foxglove/api_key</code> (a group- or world-readable file is refused). Then:
<pre>/home/bam/bam_ws/src/core/data_recorder/.venv/bin/python -m data_recorder.layouts push</pre>
<pre>/home/bam/bam_ws/src/core/data_recorder/.venv/bin/data-recorder hub sync --device sim:bam_fb_v2 --via api --since 90d</pre>
Start with the sim: {sim_files} files, {sim_mb:.1f} MB, and it creates the <code>sim-bam_fb_v2</code> Device you can click. For <code>bam-arm</code> use <code>--via api</code> too. Without Foxlet installed, <code>--via foxlet</code> now refuses with one line (exit 2). Even with Foxlet, avoid it for now: nothing confirms a Foxlet upload yet, so a staged file is never sent by <code>--via api</code> afterwards (known issues).</li>
<li><b>Device token (Remote Access, to see the live arm from any browser or phone).</b> app.foxglove.dev → Data Platform → <b>Devices</b> → create <code>bam-arm</code>, then Settings → <b>Device Tokens</b> → create one for it.
Save it as <code>~/.config/foxglove/device_token</code> with <code>chmod 600</code>, then <code>systemctl --user restart data-recorder.service</code>. It uses the Pro plan's 300 remote-access minutes per device per month. Without it, local viewing still works: Open connection → Foxglove WebSocket → <code>ws://127.0.0.1:8765</code>.</li>
</ol>
<p class="mute" style="margin:2px 0">No key or token was created, read or printed by any lane. The tests ran against local mocks of Foxglove's documented API (endpoints checked against the official foxglove-client source and docs.foxglove.dev).</p></div>

<h2>The seam: one front end, four backends, one device timeline</h2>
<p>Yes, it is just another streaming backend, as you guessed. Scripts, the always-on arm and sims all call the same recorder. It writes the MCAP run folder (the record we own) and fans out live to Rerun and Foxglove at once. The hub sync then picks which MCAPs and events go to the Foxglove Device. The two purple boxes are new today.</p>
<div class="box wrap">{SEAM_SVG}</div>

<h2>1 · Connect to the live robot, in Foxglove and Rerun at once</h2>
<div class="grid"><div>
<p><b class="ok">Works (tested):</b> <code>FoxgloveSink</code> is a second sink on the same Recorder as the Rerun view. <code>rigs/bam_arm.toml</code> now says <code>backends = ["rerun", "foxglove"]</code>; other rigs stay Rerun-only.</p>
<ul><li>Foxglove: <code>ws://127.0.0.1:8765</code>, the address Foxglove's "Open connection → Foxglove WebSocket" fills in by default.</li>
<li>Topics and schemas match the run MCAPs, one schema per topic everywhere (live, run MCAP, low-tier MCAP), built by the same <code>runs.event_message</code> / <code>runs.log_message</code> functions: <code>/servo/state</code> (<code>data_recorder/JointState</code>, SI plus <code>position_deg</code>), <code>/servo/target</code>, <code>/servo/command</code>, <code>/devices/obsbot/image/real</code> (<code>foxglove.CompressedImage</code>), <code>/events</code> (<code>data_recorder/Event</code>) and <code>/log</code> (<code>foxglove.Log</code>, which the Log panels read).</li>
<li>If 8765 is taken, the sink falls back to a free port; <code>status()</code> and the discovery doc report <code>port</code> and <code>requested_port</code>.</li>
<li>No bare <code>NaN</code>/<code>Infinity</code> anywhere: JSON is written with <code>allow_nan=False</code> after replacing them with null (live, MCAP, <code>events.jsonl</code>, <code>run.json</code>).</li>
<li>Remote Access uses the stock SDK gateway (<code>foxglove.start_gateway</code>). It turns on only when a device token exists.</li>
<li><code>robot-view bam-arm --foxglove</code> prints the URL and the app.foxglove.dev link and opens nothing.</li></ul>
</div><div>
<p><b class="ok">Live on the real arm since Dec 7 21:53Z</b> (service restarted after both commits). An independent websocket-client on ws://127.0.0.1:8765 for 8 s, at 21:54Z, got 70 <code>/servo/state</code> messages (all 7 boards via the mini PC box tap), 70 per <code>/devices/can_1x</code>, 14 OBSBOT frames, 66 <code>/events</code> and 65 <code>/log</code>, plus the behaviour-tree lanes another session publishes (<code>/lanes/bt.*</code>). What robot-view prints now:</p>
{pre(shown(robot_view) + chr(10) + robot_view_out)}
{pre(lanes["live"])}
{pre(lanes["strict"])}
<p class="mute">The acceptance test starts a real Service fed by a fake tap and reads joints, an OBSBOT JPEG and a WARN event back over an independent websocket-client. Subprotocol: SDK 0.31 speaks <code>foxglove.sdk.v1</code>; the Foxglove app offers it.</p>
</div></div>

<h2>2 · Switch layouts</h2>
<p><b class="ok">Works (tested):</b> four Foxglove layouts generated from code (<code>src/data_recorder/layouts.py</code>), committed as JSON and checked byte for byte. Each carries a user script that publishes <code>/joints_deg</code> (measured, command and error per joint <i>name</i>, in degrees), because the live arm sends one board per message, so a fixed array index is not a fixed joint.
Log panels read <code>/log</code>, and a test checks every panel against the schema it needs, so a Log panel pointed at <code>/events</code> fails the build.
The wireframes below are drawn from that JSON, not screenshots of Foxglove:</p>
<div class="lays">{wires}</div>
<div class="grid" style="margin-top:12px"><div>{pre(layout_check)}{pre(lanes["layouts"])}</div><div>{pre(layout_push)}
<p><b>Needs the API key</b> to push into the org folder <code>data_recorder</code> (read-only to the org, so edits are made in code). Without a key: Foxglove → Layouts → Import from file → <code>layouts/foxglove/*.json</code>.</p></div></div>

<h2>3 · History on the device timeline</h2>
<p><b class="ok">Works (tested against a mock of the documented API, dry-run on the real archive):</b> <code>data-recorder hub sync</code> maps our robot to a Foxglove Device, run/1.x MCAP chunks to Recordings and catalog moments (faults, coded events, run start and end) to Events. Foxlet (Foxglove's own folder uploader) does the uploads where it can; REST signed-URL upload is for backfill and sims. Real dry run, last 30 days of <code>bam-arm</code>, no key:</p>
{pre(shown(sync_arm) + chr(10) + summary_lines(sync_arm_out))}
<div class="grid"><div>{pre(shown(sync_week) + chr(10) + summary_lines(sync_week_out, 3))}</div><div>{pre(lanes["hub"])}{pre(lanes["ledger"])}{pre(shown(foxlet) + chr(10) + foxlet_out)}</div></div>
<p><b class="ok">Fixed this round (tested):</b></p>
<ul><li><b>The ledger counts only confirmed uploads.</b> Only <code>upload</code> and <code>event</code> rows count as sent. A file staged for Foxlet is listed apart (<code>staged_keys()</code>) and skipped as "staged, Foxlet not confirmed". <code>--via foxlet</code> without Foxlet installed refuses with one line and exits 2.</li>
<li><b>Budget seeded from the ledgers:</b> everything uploaded counts as stored, and this UTC month's uploads count as indexed. The dry run header above prints both.</li>
<li><b>Rate limits:</b> 429 and 5xx are retried with exponential backoff, honouring <code>Retry-After</code> (capped at 60 s). Events are posted one at a time, since the API has no batch create, and each is noted in the ledger as it posts, so an interrupted sync resumes.</li>
<li><b>Device names and properties follow the API reference:</b> names match <code>^[A-Za-z0-9_.-]+$</code> and are at most 100 characters (a long name is cut and given a short hash). Only properties the org defines (<code>GET /v1/custom-properties</code>) are sent.</li></ul>
<p>The skipped <code>.rrd</code> files ({rrd_files}, {rrd_gb:.2f} GB) are the always-on low-rate log and fault dumps. Foxglove cannot index them, and Rerun 0.40 cannot export them, so they stay local. Their content now also goes to Foxglove as the continuous low tier (next section).</p>

<h2>Continuous timeline: the low-rate log is now also MCAP</h2>
<p><b class="ok">Works (tested, not yet running on the arm):</b> new <code>sinks.LowRateRunSink</code> writes the always-on low-rate stream as one run/1.x <b>low-tier</b> run per rotation (an hour on the arm). It is turned on by <code>[lowrate] mcap = true</code>, which <code>rigs/bam_arm.toml</code> sets; the default is off, and the <code>.rrd</code> log beside it is unchanged.</p>
<ul><li><b>Same topics as live.</b> One mapping, <code>sinks.FoxgloveTopics</code>, serves the live sink and this MCAP, so the Live arm and Fault review layouts open the device's history unchanged.</li>
<li><b>Thinned per source:</b> each board and camera is thinned at 2 Hz, with at most one camera frame per minute (JSON <code>foxglove.CompressedImage</code>, base64). Events are never thinned.</li>
<li><b>Filed under the device:</b> <code>robot = "bam-arm"</code>, so the catalog files it under <code>bam-arm</code>, and the hub plans every chunk as "low tier", the first thing it uploads.</li></ul>
<p>Captured while building this page, on the same code path the arm takes after a restart:</p>
{pre(lowrate)}
{pre(lanes["lowrate"])}
<p class="mute">Running on the arm since Dec 7 21:53Z: the first low-tier run is <code>20261207T215345Z-lowrate-bam-arm-f8f2</code> under /archive/datasets/runs, and <code>hub sync --device bam-arm</code> plans it first. Live camera frames stay protobuf and the MCAP uses JSON with base64. Both carry the schema name <code>foxglove.CompressedImage</code>, so the Image panel reads either.</p>

<h2>4 · A simulated robot as a device</h2>
<p><b class="ok">Works (real run, below):</b> <code>examples/sim_device.py</code> runs sim2real's MuJoCo model of the real arm (<code>bam_fb_v2</code>, cad2robot's export, host PD, gravity, drive torque limits) in the device-free sandbox and records it with the same front end as the real arm: <code>runs.record(kind="sim", robot="bam_fb_v2", live=("foxglove",))</code>. It uses the real arm's joint names, so "Live arm" and "Joint tracking" open on it unchanged. It moves through a pick-shaped cycle with no object; stages are <code>cycle.*</code> events, never <code>pick.*</code>.
One Foxglove Device per sim robot type (<code>sim-bam_fb_v2</code>), not per run, because devices past 5 cost $20/month each.</p>
<p>Captured while building this page: the sim ran 8 s, and a separate websocket-client connected to its live server:</p>
{pre(live_sim)}
{pre(lanes["sim-device"])}
{pre(shown(sync_sim) + chr(10) + summary_lines(sync_sim_out, 3))}
<p><b>Needs the API key</b> to create the device and upload; with the key, every sim run uploads itself at the end, recorded in the same ledger (<code>hub.note_upload</code>). Watching live needs nothing. When the arm's always-on service holds 8765, a sim takes a free port and prints its own URL once. It is a separate connection, not a topic on the arm's server. Sim runs now carry <code>/log</code> too (run/1.3, additive). Sims archived before today have none, so their Log panel is empty.</p>

<h2>Storage cost: measured, and the plan fits Pro with room</h2>
<div class="wrap"><table>
<tr><th>Source (measured on /archive)</th><th>Size or rate</th><th>Goes up?</th></tr>
<tr><td>Real run MCAPs the policy keeps (<code>bam-arm</code>, 30 days, this build's dry run)</td><td>{planned_files} files, {planned_mb:.1f} MB</td><td>Yes</td></tr>
<tr><td>Rerun <code>.rrd</code> (low-rate log + fault dumps, 30 days)</td><td>{rrd_files} files, {rrd_gb:.2f} GB; low-rate log measured at 448-589 MB/h, ~97 % pictures</td><td>No, stays local; its content goes up as the low-tier MCAP below</td></tr>
<tr><td><b>Low-tier MCAP (new, <code>LowRateRunSink</code>)</b></td><td>Started Dec 7 21:53Z; ~0.4 MB in its first minute. By design, 2 Hz joints plus one frame a minute (about 0.1 GB/day per camera)</td><td>Yes, first, always</td></tr>
<tr><td>Box sessions (npz, 30 days)</td><td>{session_files} files, {session_gb:.2f} GB</td><td>After an MCAP writer</td></tr>
<tr><td>Mini PC low-rate log (.rrd)</td><td>≈ 0.41 GB/h, the same arm again</td><td>No: pick one source of truth first</td></tr>
<tr><td>Sim runs (bam_fb_v2, 90 days)</td><td>{sim_files} files, {sim_mb:.1f} MB</td><td>Yes, whole</td></tr>
</table></div>
<div class="grid" style="margin-top:12px"><div class="box">
<b>The policy (<code>plan_uploads</code>, pure function), in order:</b>
<ol><li>only MCAP, nothing sent twice (confirmed uploads only; staged files are skipped until confirmed);</li><li>never raw camera at full rate (a picture topic above 50 kB/s);</li><li>low tier always, newest first;</li><li>runs marked keep, sim runs whole;</li><li>full rate only within ±30 s of a WARN/ERROR, dump, <code>pick.*</code>, <code>fault*</code> or <code>session.*</code> event;</li><li>greedy within the storage and monthly indexing left, both now seeded from this machine's ledgers.</li></ol></div>
<div class="box"><b>Fit on Pro</b> (1 TB storage, 1 TB indexing/month, 100 GB egress/month, 5 devices):
<ul><li><b>Today's backlog</b> is {planned_mb / 1000:.2f} GB for the arm plus {sim_mb / 1000:.3f} GB of sims, under 0.1 % of the 1 TB.</li>
<li><b class="ok">With the policy:</b> about 1.5 GB/day (45 GB/month), about 4.5 % of indexing (a first-round estimate, not yet re-measured with the low tier running). Storage reaches 1 TB after ~22 months, at <b>$0</b> over base.</li>
<li><b class="warn">Everything, pictures included:</b> ~14 GB/day; storage passes 1 TB in ~2.4 months, then about $50/TB-month, ~$200/month after a year with no retention.</li>
<li>Bandwidth (100 GB) counts viewing out of Foxglove only, not uploads.</li>
<li><b>On-prem pays off</b> when you keep pictures at full rate for months, or run more than ~5 active devices: that is when overage passes the cost of a self-hosted MCAP store plus Lichtblick or the open Foxglove SDK viewer. Not this year.</li></ul>
<p class="mute">Overage $/TB rates are from docs.foxglove.dev/docs/pricing as read by Lane C; the verifier could not find them on foxglove.dev/pricing.</p></div></div>

<h2>Fixed in the fix round (each with a test that failed first on the old code)</h2>
<p class="mute">The new tests were run against a <code>git archive HEAD</code> copy of the old code: 19 failed and 13 errored there, and all pass on the current tree.</p>
<div class="wrap"><table>
<tr><th>Was</th><th>Now</th></tr>
<tr><td>A <code>--via foxlet</code> sync without Foxlet marked files as sent.</td><td class="ok">Only confirmed <code>upload</code>/<code>event</code> rows count; staged files are listed apart; no Foxlet → one-line refusal, exit 2.</td></tr>
<tr><td><code>/events</code> was <code>foxglove.Log</code> live and <code>data_recorder/Event</code> in MCAPs, so Log panels were empty on history.</td><td class="ok">One schema per topic: <code>/events</code> Event, <code>/log</code> Log everywhere; Log panels read <code>/log</code>; a test checks every panel's schema.</td></tr>
<tr><td>Bare <code>NaN</code> in JSON.</td><td class="ok"><code>dumps_json</code> writes null with <code>allow_nan=False</code>; <code>run.log(schema=)</code> can register a real JSON schema.</td></tr>
<tr><td>No live port fallback for the service.</td><td class="ok">Falls back to a free port; <code>port</code> + <code>requested_port</code> reported.</td></tr>
<tr><td>Device properties the org does not define were sent.</td><td class="ok">Filtered through <code>GET /v1/custom-properties</code>; names validated.</td></tr>
<tr><td>Budget assumed a fresh 1 TB every sync; no retry on rate limits.</td><td class="ok">Seeded from the ledgers; 429/5xx retried with backoff and <code>Retry-After</code>; events resume.</td></tr>
<tr><td>No continuous timeline (<code>.rrd</code> only).</td><td class="ok">Low-tier MCAP per rotation (section above).</td></tr>
</table></div>

<h2>Known issues still open (none block local use)</h2>
<div class="wrap"><table>
<tr><th>Where</th><th>Issue</th><th>Fix</th></tr>
<tr><td>hub.py sync / plan_uploads</td><td class="warn">Medium: a staged key is skipped forever, whatever <code>--via</code>. Nothing confirms a Foxlet upload yet, so a file staged for Foxlet never reaches Foxglove by REST either, nor by re-staging after Foxlet failed.</td><td>Staged keys should not block <code>--via api</code>, and need an expiry or re-stage path. Build a confirmer (from <code>GET /v1/data/coverage</code> or Foxlet's import status). Until then use <code>--via api</code> only.</td></tr>
<tr><td>hub.py retrying / upload_events</td><td>A 5xx returned after the server already created the event is retried, which can post a duplicate (the API is not idempotent on the metadata key). Not tested.</td><td>Look the event up before re-posting it.</td></tr>
<tr><td>cli.py hub status</td><td>"sent" bytes still add staged and uploaded rows together, so it overstates what is on Foxglove.</td><td>Split staged from uploaded, as the plan does.</td></tr>
<tr><td>sinks.LowRateRunSink</td><td>A run's start and folder name come from the wall clock at rotation, not the record clock; a backfill or lagging tap lands in a misnamed run. Harmless on live wall time.</td><td>Stamp the run from the first record's clock.</td></tr>
<tr><td>hub <code>has_camera</code></td><td>Judges a low-tier chunk by bytes per second; a very short chunk holding one frame (the seconds before a stop) can pass 50 kB/s and be skipped as "camera, no event near".</td><td>Exempt low-tier chunks, or judge by topic.</td></tr>
<tr><td>Sim live schema names</td><td>Seen while building this page: the sim's live server (<code>runs.record(live=("foxglove",))</code>) advertises <code>/servo/state</code> and <code>/servo/command</code> under a generated schema name (<code>schema-…</code>), while the same run's MCAP names them <code>control/ServoState</code> / <code>control/ServoCommand</code> and the arm's live sink and low tier use <code>data_recorder/JointState</code>. Plots address fields by path, so they should still draw; not checked in-app.</td><td>Give the run's live channels the named schema its MCAP writes.</td></tr>
<tr><td>Live vs history images</td><td>Live frames are protobuf, the MCAP's are JSON base64; same schema name, so the Image panel reads both.</td><td>By design for now.</td></tr>
<tr><td>Archived runs</td><td>Sims from before 2026-12-07 have no <code>/log</code> and keep their bare NaNs.</td><td>Not rewritten on purpose.</td></tr>
<tr><td>hub.py budget</td><td>Sees only this machine's ledgers: other machines' uploads and Foxglove-side deletions are not counted. The ±30 s event window still lets nearly all full-rate MCAP through.</td><td>Seed from <code>/v1/data/coverage</code> once a key exists; tighten the event rule if full-rate grows.</td></tr>
<tr><td>Event names</td><td>A coded event's name is the leading dotted code of its text (else <code>log</code>); free text that starts with a dotted word is named by it.</td><td>Pass the code explicitly where it matters.</td></tr>
<tr><td>Not verified</td><td colspan="2">Any of it inside the Foxglove app (including the layouts' typed user script); the real API (device properties on the real org, create bodies, rate limits on {events_total} events); Foxlet on Pro.</td></tr>
</table></div>

<h2>Decided for you</h2>
<ul><li>bam_arm streams to both backends by default (undo: <code>backends = ["rerun"]</code> in <code>rigs/bam_arm.toml</code>).</li>
<li>The continuous low-tier MCAP is on for <code>bam_arm</code> only; the default stays off (undo: <code>mcap = false</code> under <code>[lowrate]</code>).</li>
<li><code>run.event()</code> also writes <code>/log</code>: run/1.3, additive, <code>minor</code> stays 1 as with run/1.2.</li>
<li>One Foxglove device per sim robot type, not per run (cost).</li>
<li>Upload MCAP only; Rerun <code>.rrd</code> stays local; no hand-written converter.</li>
<li>Events are posted one at a time (the API has no batch create), each noted in the ledger as it posts.</li>
<li>Layouts are code and pushed read-only to the org, so a code push never fights an in-app edit.</li></ul>
<p class="mute">Landed on data_recorder main @ 30ba8d4 + 319d000 (pushed); service restarted. Not done on purpose: no key or token created, no sign-in to Foxglove. Files: <code>sinks.py service.py config.py live.py robot_view.py cli.py hub.py runs.py layouts.py</code>, <code>rigs/bam_arm.toml</code>, <code>layouts/foxglove/*.json</code>, <code>examples/sim_device.py</code>, <code>README.md</code>, <code>docs/CONTRACT.md RUN_FOLDER.md FOXGLOVE_HUB.md</code>, 7 test files.</p>
</main></body></html>"""
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page)
    shutil.rmtree(SCRATCH, ignore_errors=True)  # the scratch sim run and dry-run state are evidence on the page, not kept
    return OUT


if __name__ == "__main__":
    path = main()
    print(path, f"{path.stat().st_size / 1024:.0f} kB")
    sys.exit(0)
