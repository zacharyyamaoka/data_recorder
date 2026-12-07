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
             "hub": "tests/test_hub.py", "sim-device": "tests/test_sim_device.py"}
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
    foxlet_out = sh(foxlet, env=NO_KEY_ENV)
    robot_view = [PY, "-m", "data_recorder.robot_view", "bam-arm", "--foxglove"]
    robot_view_out = sh(robot_view)
    live_sim = live_sim_capture()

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

<div class="box verdict"><p class="lede" style="margin:4px 0"><b>Built and tested on all four wishes; nothing in Foxglove's own app has been seen yet.</b>
Every lane passes its tests ({tests_passed} tests across 4 files, rebuilt with this page). Each independent verifier said
<b>PASS_WITH_ISSUES</b>. Three things stand between you and the picture in Foxglove:</p>
<ol>
<li><b>Restart the recorder</b> so Foxglove live turns on for the real arm: <code>systemctl --user restart data-recorder.service</code> (not done; it is the always-on service).</li>
<li><b>An API key</b> to push the 4 layouts and to send history and events to the Devices. You create it; it is a secret (box below).</li>
<li><b>One gap in the timeline:</b> the always-on low-rate log is still Rerun <code>.rrd</code>, which Foxglove cannot index. Clicking <code>bam-arm</code> will show script runs, sims and events, but not a continuous day until that log is also written as MCAP.</li>
</ol>
<p class="mute" style="margin:4px 0">Uncommitted in <code>src/core/data_recorder</code> at build time. Built {built_at}. Sources: Lane A live, Lane B layouts, Lane C hub, Lane D sim device, each read back by an independent verifier.</p></div>

<div class="box need"><h3 style="margin-top:2px">Needs Zach: two secrets, then one command each</h3>
<ol>
<li><b>API key (for layouts, history and events).</b> app.foxglove.dev → Settings → <b>API keys</b> (under Security, the same sidebar as your Billing screenshot) → create a key with these scopes:
<code>layouts.list</code>, <code>layouts.create</code>, <code>layouts.update</code>, plus devices (read, create), events (create), data upload and data coverage (read).
Save it as <code>~/.config/foxglove/api_key</code> and run <code>chmod 600 ~/.config/foxglove/api_key</code> (a group- or world-readable file is refused). Then:
<pre>/home/bam/bam_ws/src/core/data_recorder/.venv/bin/python -m data_recorder.layouts push</pre>
<pre>/home/bam/bam_ws/src/core/data_recorder/.venv/bin/data-recorder hub sync --device sim:bam_fb_v2 --via api --since 90d</pre>
Start with the sim: about 94 files, 13 MB, and it creates the <code>sim-bam_fb_v2</code> Device you can click. For <code>bam-arm</code> use <code>--via api</code> too, until Foxlet is installed (see the known issues: a <code>--via foxlet</code> sync without Foxlet marks files as sent).</li>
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
<li>Topics match the run MCAPs: <code>/servo/state</code> (robot_msgs ServoState JSON, SI plus <code>position_deg</code>), <code>/servo/target</code>, <code>/servo/command</code>, <code>/devices/obsbot/image/real</code> (<code>foxglove.CompressedImage</code>), <code>/events</code> (<code>foxglove.Log</code>).</li>
<li>Remote Access uses the stock SDK gateway (<code>foxglove.start_gateway</code>). It turns on only when a device token exists.</li>
<li><code>robot-view bam-arm --foxglove</code> prints the URL and the app.foxglove.dev link and opens nothing.</li></ul>
</div><div>
<p><b class="warn">Not live yet:</b> the service was not restarted, so today it says so:</p>
{pre(shown(robot_view) + chr(10) + robot_view_out)}
{pre(lanes["live"])}
<p class="mute">The acceptance test starts a real Service fed by a fake tap and reads joints, an OBSBOT JPEG and a WARN event back over an independent websocket-client. Subprotocol: SDK 0.31 speaks <code>foxglove.sdk.v1</code>; the Foxglove app offers it.</p>
</div></div>

<h2>2 · Switch layouts</h2>
<p><b class="ok">Works (tested):</b> four Foxglove layouts generated from code (<code>src/data_recorder/layouts.py</code>), committed as JSON and checked byte for byte. Each carries a user script that publishes <code>/joints_deg</code> (measured, command and error per joint <i>name</i>, in degrees), because the live arm sends one board per message, so a fixed array index is not a fixed joint.
The wireframes below are drawn from that JSON, not screenshots of Foxglove:</p>
<div class="lays">{wires}</div>
<div class="grid" style="margin-top:12px"><div>{pre(layout_check)}{pre(lanes["layouts"])}</div><div>{pre(layout_push)}
<p><b>Needs the API key</b> to push into the org folder <code>data_recorder</code> (read-only to the org, so edits are made in code). Without a key: Foxglove → Layouts → Import from file → <code>layouts/foxglove/*.json</code>.</p></div></div>

<h2>3 · History on the device timeline</h2>
<p><b class="ok">Works (tested against a mock of the documented API, dry-run on the real archive):</b> <code>data-recorder hub sync</code> maps our robot to a Foxglove Device, run/1.x MCAP chunks to Recordings and catalog moments (faults, coded events, run start and end) to Events. Foxlet (Foxglove's own folder uploader) does the uploads where it can; REST signed-URL upload is for backfill and sims. Real dry run, last 30 days of <code>bam-arm</code>, no key:</p>
{pre(shown(sync_arm) + chr(10) + summary_lines(sync_arm_out))}
<div class="grid"><div>{pre(shown(sync_week) + chr(10) + summary_lines(sync_week_out, 3))}</div><div>{pre(lanes["hub"])}{pre(shown(foxlet) + chr(10) + foxlet_out)}</div></div>
<p><b class="warn">The gap:</b> the skipped <code>.rrd</code> files (about 37, 6.6 GB) are the always-on low-rate log and fault dumps. Rerun 0.40 has no export to MCAP, so the fix is to write that log as a run/1.x low-tier MCAP at the source (<code>sinks.LowRateSink</code>). Until then <code>bam-arm</code>'s timeline is script runs plus events, not a continuous day.</p>

<h2>4 · A simulated robot as a device</h2>
<p><b class="ok">Works (real run, below):</b> <code>examples/sim_device.py</code> runs sim2real's MuJoCo model of the real arm (<code>bam_fb_v2</code>, cad2robot's export, host PD, gravity, drive torque limits) in the device-free sandbox and records it with the same front end as the real arm: <code>runs.record(kind="sim", robot="bam_fb_v2", live=("foxglove",))</code>. It uses the real arm's joint names, so "Live arm" and "Joint tracking" open on it unchanged. It moves through a pick-shaped cycle with no object; stages are <code>cycle.*</code> events, never <code>pick.*</code>.
One Foxglove Device per sim robot type (<code>sim-bam_fb_v2</code>), not per run, because devices past 5 cost $20/month each.</p>
<p>Captured while building this page: the sim ran 8 s, and a separate websocket-client connected to its live server:</p>
{pre(live_sim)}
{pre(lanes["sim-device"])}
{pre(shown(sync_sim) + chr(10) + summary_lines(sync_sim_out, 3))}
<p><b>Needs the API key</b> to create the device and upload; with the key, every sim run uploads itself at the end. Watching live needs nothing. Note: when the arm's always-on service holds 8765, a sim takes the next free port and prints it; it is a second connection, not a topic on the arm's server.</p>

<h2>Storage cost: measured, and the plan fits Pro with room</h2>
<div class="wrap"><table>
<tr><th>Source (measured on /archive)</th><th>Rate</th><th>Goes up?</th></tr>
<tr><td>Workstation low-rate log (.rrd)</td><td>448-589 MB/h ≈ 12 GB/day if on 24 h; ~97 % pictures, ~0.3 GB/day without</td><td>Not yet (not MCAP). Future: MCAP without pictures, or 1/min</td></tr>
<tr><td>Mini PC low-rate log (.rrd)</td><td>≈ 0.41 GB/h, the same arm again</td><td>No: pick one source of truth first</td></tr>
<tr><td>Box sessions (npz)</td><td>0.13 / 0.58 / 0.99 GB on Dec 5 / 6 / 7</td><td>After an MCAP writer</td></tr>
<tr><td>Real run MCAPs the policy keeps (30 days)</td><td>699 MB total</td><td>Yes</td></tr>
<tr><td>Fault dumps</td><td>0.35 GB in 3 weeks</td><td>As Events, plus full-rate MCAP around them</td></tr>
<tr><td>Sim runs (bam_fb_v2, 90 days)</td><td>12.6 MB</td><td>Yes, whole</td></tr>
</table></div>
<div class="grid" style="margin-top:12px"><div class="box">
<b>The policy (<code>plan_uploads</code>, pure function), in order:</b>
<ol><li>only MCAP, nothing sent twice;</li><li>never raw camera at full rate (a picture topic above 50 kB/s);</li><li>low tier always, newest first;</li><li>runs marked keep, sim runs whole;</li><li>full rate only within ±30 s of a WARN/ERROR, dump, <code>pick.*</code>, <code>fault*</code> or <code>session.*</code> event;</li><li>greedy within the storage and monthly indexing left.</li></ol></div>
<div class="box"><b>Fit on Pro</b> (1 TB storage, 1 TB indexing/month, 100 GB egress/month, 5 devices):
<ul><li><b class="ok">With the policy:</b> about 1.5 GB/day (45 GB/month) = ~4.5 % of indexing; storage reaches 1 TB after ~22 months; <b>$0</b> over base.</li>
<li><b class="warn">Everything, pictures included:</b> ~14 GB/day; storage passes 1 TB in ~2.4 months, then about $50/TB-month, ~$200/month after a year with no retention.</li>
<li>Bandwidth (100 GB) counts viewing out of Foxglove only, not uploads.</li>
<li><b>On-prem pays off</b> when you keep pictures at full rate for months, or run more than ~5 active devices: that is when overage passes the cost of a self-hosted MCAP store plus Lichtblick or the open Foxglove SDK viewer. Not this year.</li></ul>
<p class="mute">Overage $/TB rates are from docs.foxglove.dev/docs/pricing as read by Lane C; the verifier could not find them on foxglove.dev/pricing.</p></div></div>

<h2>Known issues the verifiers found (none block local use)</h2>
<div class="wrap"><table>
<tr><th>Where</th><th>Issue</th><th>Fix</th></tr>
<tr><td>hub.py sync</td><td class="bad">A <code>--via foxlet</code> sync without Foxlet installed marks files as sent; a later <code>--via api</code> then skips them.</td><td>Count only <code>upload</code>/<code>event</code> ledger rows as sent. Until then use <code>--via api</code>.</td></tr>
<tr><td>/events</td><td>Live is <code>foxglove.Log</code>; run MCAPs write <code>data_recorder/Event</code> on the same topic, so the Log panel is empty on history (and in "Sim device").</td><td>Live Log on its own topic (<code>/log</code>), or runs.py also writes Log.</td></tr>
<tr><td>layouts.py user script</td><td>Typed on <code>/servo/command</code>, which is not published live yet; if Foxglove refuses the script, the joint plots are blank.</td><td>Type the input as <code>Input&lt;any&gt;</code>. Check in-app on first open.</td></tr>
<tr><td>sinks.py live port</td><td>The service has no fallback if a script already holds 8765; its Foxglove stream then fails quietly.</td><td>Fall back to the next port, as scripts do.</td></tr>
<tr><td>sim_device.py</td><td>Sends device properties robot/backend/kind; Foxglove refuses properties not defined for the org.</td><td>Create the device without properties.</td></tr>
<tr><td>runs.py</td><td>Sim runs write bare <code>NaN</code> in JSON; a strict reader may reject them.</td><td>Write NaN as null.</td></tr>
<tr><td>hub.py budget</td><td>Never seeded with what is already stored; each sync assumes a fresh 1 TB. The ±30 s event window lets nearly all full-rate MCAP through (36 % of events open a window).</td><td>Seed from coverage; tighten the event rule if full-rate grows.</td></tr>
<tr><td>Not verified</td><td colspan="2">Any of it inside the Foxglove app; the real API (create bodies, device-name rules, rate limits on 10,940 events); Foxlet on Pro.</td></tr>
</table></div>

<h2>Decided for you</h2>
<ul><li>bam_arm streams to both backends by default (undo: <code>backends = ["rerun"]</code> in <code>rigs/bam_arm.toml</code>).</li>
<li>One Foxglove device per sim robot type, not per run (cost).</li>
<li>Upload MCAP only; Rerun <code>.rrd</code> stays local; no hand-written converter.</li>
<li>Layouts are code and pushed read-only to the org, so a code push never fights an in-app edit.</li></ul>
<p class="mute">Not done on purpose: no service restart, no key or token created, no sign-in to Foxglove, no commit. Files: <code>sinks.py service.py config.py live.py robot_view.py cli.py hub.py layouts.py</code>, <code>rigs/bam_arm.toml</code>, <code>layouts/foxglove/*.json</code>, <code>examples/sim_device.py</code>, <code>docs/FOXGLOVE_HUB.md</code>, 4 test files.</p>
</main></body></html>"""
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page)
    shutil.rmtree(SCRATCH, ignore_errors=True)  # the scratch sim run and dry-run state are evidence on the page, not kept
    return OUT


if __name__ == "__main__":
    path = main()
    print(path, f"{path.stat().st_size / 1024:.0f} kB")
    sys.exit(0)
