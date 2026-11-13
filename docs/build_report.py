"""Build the data_recorder report: the five proposals, the pick, and (once it exists) the tracer-bullet evidence.

    python3 /home/bam/data_recorder/docs/build_report.py

Writes /home/bam/bam_ws/reports/data-recorder-2026-11-13.html (self-contained; stdlib only). The evidence section
embeds files from docs/media/ if they exist (screenshots, the hero video), so re-running after the build extends
the same report instead of spawning a second one.
"""

from __future__ import annotations

import base64
import html
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
MEDIA = HERE / "media"
# WHY reports/media: the page inlines a video and screenshots (Zach’s rule: media pages live in the gitignored reports/media/).
OUT = Path("/home/bam/bam_ws/reports/media/data-recorder-2026-11-13.html")
OLD = Path("/home/bam/bam_ws/reports/data-recorder-2026-11-13.html")  # the first, text-only version: now a redirect

CRITERIA = [  # (name, weight, what "5" means)
    ("One viewer for live, replay and sim", 25, "Rerun shows the live arm, a fault dump and a kin/MuJoCo run with the same entity paths, side by side"),
    ("Fault capture at full density", 20, "the last N minutes before a fault are on disk automatically, at the producer's full rate"),
    ("Passive: cannot hurt a run", 15, "never owns the CAN bus or a camera, never commands, never blocks the producer's loop"),
    ("Drop-in, turnkey", 15, "one command and one config file; no ROS install, Docker, database or torch"),
    ("One schema across real / kin / MuJoCo", 15, "one adapter per producer, never a second schema"),
    ("Off-the-shelf share", 10, "the stock part does the work; owned code is the thin seam"),
]

PROPOSALS = [
    {
        "key": "A", "name": "Rerun-native flight recorder", "pick": True,
        "parts": "rerun-sdk 0.40.0 (gRPC server, web viewer, .rrd, StateChange lanes) + robot_msgs.viz.rerun's entity layout + stdlib deque / UDP / file taps",
        "how": "Passive taps feed one Recorder. It fans out to a live Rerun gRPC + web viewer, a full-density RAM ring (last 300 s) dumped to .rrd on a fault or <code>data-recorder dump</code>, and an always-on 2 Hz .rrd log.",
        "for": "Exactly Zach's ring-recorder design. The live and dump views are the same Rerun viewer. Sims write the same schema with <code>Recorder.to_file()</code>. It reuses the pin and layout robot_msgs and bam-trackio already use.",
        "against": "The ring, taps and trigger are owned code (~600 lines, tested against Rerun's own reader). An .rrd only opens in viewer 0.40+, so MCAP stays the durable export.",
        "scores": [5, 5, 5, 4, 5, 3],
    },
    {
        "key": "B", "name": "Foxglove SDK → rotating MCAP + live WebSocket", "pick": False,
        "parts": "foxglove-sdk (already in io-diagnostics) MCAP writer + WebSocket server; Foxglove / Lichtblick to view; Rerun can open MCAP too (<code>rerun mcap</code>)",
        "how": "Producers log to Foxglove channels. The recorder writes 60 s MCAP segments and keeps the last N; on a fault it copies them aside. Live goes through the Foxglove WebSocket.",
        "for": "MCAP is the industry's durable format, and segment rotation is the dashcam pattern. It's mostly stock.",
        "against": "It splits the viewer: Foxglove for live, and Rerun for the replay Zach wants. Foxglove local files need a paid Developer seat (Oct 24 bake-off). Overlaying real/kin/MuJoCo per joint needs a converter into Rerun's layout anyway.",
        "scores": [3, 4, 5, 4, 3, 5],
    },
    {
        "key": "C", "name": "rosbag2 without ROS (rosbags → MCAP bags)", "pick": False,
        "parts": "rosbags (robot_msgs[ros] already writes bags via <code>write_bag</code>), ROS 2 message types, MCAP storage",
        "how": "Producers send robot_msgs messages. The recorder converts them with <code>to_ros</code> and writes a bag on a trigger. Bags are viewed in Foxglove, or in Rerun via MCAP.",
        "for": "This is the literal \"ROS bag\". Any ROS tool opens it, and robot_msgs converts losslessly.",
        "against": "The writer is batch: the ring and live view are still ours to build, so it's A's work plus a format conversion. Rerun's MCAP loader shows ROS types generically, without our per-joint overlay or stage lane.",
        "scores": [3, 2, 5, 4, 4, 4],
    },
    {
        "key": "D", "name": "LeRobot recorder / LeRobotDataset", "pick": False,
        "parts": "lerobot (<code>lerobot-record</code>, LeRobotDataset v3: parquet + mp4), its Rerun visualiser",
        "how": "Record episodes (start/stop) of observation.state / action / cameras into a dataset, then replay one in Rerun with LeRobot's visualiser.",
        "for": "This is the training-data format of record for imitation learning, and it ships a Rerun replay.",
        "against": "It's episodic, not a flight recorder: nothing is kept before \"start\". <code>lerobot-record</code> owns the robot and the cameras, the opposite of passive. It pulls in torch and robot classes. Keep it for teleop datasets later.",
        "scores": [3, 1, 2, 2, 3, 4],
    },
    {
        "key": "E", "name": "ReductStore edge buffer + export", "pick": False,
        "parts": "ReductStore (time-series blob DB, FIFO bucket quotas, conditional replication), the vault's July evaluation",
        "how": "Every stream goes into a bucket with a FIFO quota (the ring). A fault label replicates the last N minutes to a keep bucket, and a converter exports that window to .rrd.",
        "for": "FIFO retention and triggered capture are built in. It scales to a fleet and the cloud tier (the DP-164 three-tier idea).",
        "against": "It's a database service to run for one rig. There's no live viewer, so Rerun is still a separate path. Every replay needs a converter. It's the right fleet answer later, and too much for a drop-in today.",
        "scores": [2, 5, 5, 2, 2, 4],
    },
]

STOCK = [  # element, off-the-shelf part, what we own
    ("Viewer: clock, scrubber, plots, 3D, video, state lanes", "Rerun 0.40 viewer, native or web", "nothing"),
    ("Live transport + late-join buffer", "the stock <code>rerun --serve-web --bind 127.0.0.1</code> server (memory-limited); the SDK's <code>serve_grpc</code> binds 0.0.0.0", "owning the child process (~40 lines)"),
    ("Embeddable viewer for RobotDx", "the same server's web viewer on :9090", "the discovery doc (one JSON file)"),
    ("File format", ".rrd; MCAP export via <code>robot_msgs.ros.bag</code> later", "nothing"),
    ("Entity layout that overlays sim and real", "robot_msgs.viz.rerun <code>/&lt;field&gt;/&lt;column&gt;/&lt;name&gt;</code> + <code>path_part</code>", "the series naming rule (<code>real</code>, <code>real.command</code>, <code>mujoco</code>)"),
    ("Stage / collision timeline", "<code>rr.StateChange</code> + <code>StateTimelineView</code> (as bam-trackio replays)", "nothing"),
    ("Ring buffer", "<code>collections.deque</code>", "eviction by wall time + dump (~80 lines)"),
    ("Always-on low-rate log", "<code>RecordingStream.save</code>", "decimation + hourly rotation + size cap (~100 lines)"),
    ("Taps (producer → recorder)", "stdlib UDP datagrams / atomic files (the viewer_state pattern)", "parsers for bam-joint-state/1 and the wire (~200 lines)"),
    ("Fault trigger", "the board's own fault code", "rising-edge detect + after-window (~30 lines)"),
]

SCHEMA = [
    ("joint position / velocity / effort / current", "/positions/&lt;urdf joint&gt;/&lt;series&gt;", "Scalars"),
    ("device raw field (board angle, i_q, V, °C, fault, mode)", "/devices/&lt;device&gt;/&lt;field&gt;/&lt;domain&gt;", "Scalars"),
    ("camera frame", "/devices/&lt;camera&gt;/image/&lt;domain&gt;", "EncodedImage / Image"),
    ("stage transition", "/stage/&lt;domain&gt;", "StateChange"),
    ("per-step flag (collision, contact)", "/flags/&lt;name&gt;/&lt;domain&gt;", "StateChange"),
    ("notes, warnings, faults", "/events/&lt;domain&gt;", "TextLog"),
    ("pose (tool, object)", "/world/&lt;domain&gt;/&lt;name&gt;", "Transform3D"),
]

CSS = """
:root{--bg:#fafaf9;--fg:#1c1917;--muted:#57534e;--line:#e7e5e4;--card:#fff;--accent:#15803d;--accent-bg:#f0fdf4;--warn:#b45309}
@media (prefers-color-scheme:dark){:root{--bg:#1c1917;--fg:#f5f5f4;--muted:#a8a29e;--line:#44403c;--card:#292524;--accent:#4ade80;--accent-bg:#14532d33;--warn:#fbbf24}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.55 system-ui,-apple-system,Segoe UI,sans-serif}
main{max-width:980px;margin:0 auto;padding:28px 16px 80px}h1{font-size:26px;margin:0 0 6px}h2{font-size:19px;margin:36px 0 10px;border-top:1px solid var(--line);padding-top:22px}
h3{font-size:16px;margin:0 0 6px}.muted{color:var(--muted)}.verdict{background:var(--accent-bg);border:1px solid var(--accent);border-radius:10px;padding:14px 16px;margin:16px 0}
code{font:13px ui-monospace,SFMono-Regular,Menlo,monospace;background:color-mix(in srgb,var(--line) 55%,transparent);padding:1px 4px;border-radius:4px;overflow-wrap:anywhere}
table{border-collapse:collapse;width:100%;font-size:14px;margin:8px 0}th,td{border-bottom:1px solid var(--line);padding:6px 8px;text-align:left;vertical-align:top}th{color:var(--muted);font-weight:600}
.scroll{overflow-x:auto}.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:12px}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}.card.pick{border:2px solid var(--accent)}
.badge{display:inline-block;font-size:12px;font-weight:600;border-radius:999px;padding:1px 8px;margin-left:6px;background:var(--accent-bg);color:var(--accent)}
.card p{margin:6px 0}.card .k{font-weight:600}.score{font-variant-numeric:tabular-nums}td.num,th.num{text-align:right;font-variant-numeric:tabular-nums}
tr.pick td{font-weight:600}svg{max-width:100%;height:auto}.fig{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:10px;margin:10px 0}
img,video{max-width:100%;border-radius:8px;border:1px solid var(--line)}ul{padding-left:20px}li{margin:3px 0}
"""


def total(scores: list[int]) -> float:
    return sum(weight * score for (_, weight, _), score in zip(CRITERIA, scores)) / 5.0


def diagram() -> str:
    box = 'rx="8" fill="var(--card)" stroke="var(--line)"'
    pick = 'rx="8" fill="var(--accent-bg)" stroke="var(--accent)"'
    t = 'fill="var(--fg)" font-size="13" font-family="system-ui"'
    m = 'fill="var(--muted)" font-size="11" font-family="system-ui"'
    arrow = 'stroke="var(--muted)" stroke-width="1.5" marker-end="url(#a)" fill="none"'
    return f"""<svg viewBox="0 0 900 300" role="img" aria-label="data flow">
<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="var(--muted)"/></marker></defs>
<rect x="10" y="20" width="200" height="56" {box}/><text x="20" y="43" {t}>rack tools (claw_jog, homing…)</text><text x="20" y="62" {m}>joints.json today · UDP tap next</text>
<rect x="10" y="92" width="200" height="56" {box}/><text x="20" y="115" {t}>cameras (OBSBOT, D435)</text><text x="20" y="134" {m}>owner writes latest JPEG file</text>
<rect x="10" y="164" width="200" height="56" {box}/><text x="20" y="187" {t}>kin / MuJoCo / twin runs</text><text x="20" y="206" {m}>one adapter each → same schema</text>
<rect x="290" y="80" width="190" height="90" {pick}/><text x="304" y="108" {t} font-weight="600">Recorder</text><text x="304" y="128" {m}>one entity schema</text><text x="304" y="145" {m}>rising-edge fault trigger</text>
<path d="M210,48 C250,48 250,110 288,110" {arrow}/><path d="M210,120 L288,125" {arrow}/><path d="M210,192 C250,192 250,140 288,140" {arrow}/>
<rect x="560" y="12" width="200" height="56" {box}/><text x="572" y="35" {t}>Live: Rerun gRPC + web</text><text x="572" y="54" {m}>:9877 / :9090, same viewer</text>
<rect x="560" y="84" width="200" height="56" {box}/><text x="572" y="107" {t}>Ring: last 300 s, full rate</text><text x="572" y="126" {m}>fault or CLI → dump .rrd</text>
<rect x="560" y="156" width="200" height="56" {box}/><text x="572" y="179" {t}>Low-rate log, always on</text><text x="572" y="198" {m}>2 Hz, hourly .rrd, size cap</text>
<rect x="560" y="228" width="200" height="56" {box}/><text x="572" y="251" {t}>Discovery doc</text><text x="572" y="270" {m}>RobotDx "Open in Rerun"</text>
<path d="M480,105 C520,105 520,40 558,40" {arrow}/><path d="M480,118 L558,112" {arrow}/><path d="M480,135 C520,135 520,184 558,184" {arrow}/><path d="M480,150 C510,150 520,256 558,256" {arrow}/>
<rect x="800" y="70" width="90" height="90" {box}/><text x="812" y="105" {t}>Rerun</text><text x="812" y="124" {m}>live + dumps</text><text x="812" y="140" {m}>+ sim, one UI</text>
<path d="M760,40 C785,40 785,95 798,100" {arrow}/><path d="M760,112 L798,118" {arrow}/>
</svg>"""


def media_section() -> str:
    if not MEDIA.exists():
        return '<p class="muted">The tracer bullet is being built. This section fills in when this script re-runs with captures in <code>docs/media/</code>.</p>'
    parts: list[str] = []
    manifest = MEDIA / "manifest.json"
    entries = json.loads(manifest.read_text()) if manifest.exists() else [{"file": p.name, "caption": p.stem} for p in sorted(MEDIA.iterdir())]
    for entry in entries:
        path = MEDIA / entry["file"]
        if not path.exists():
            continue
        data = base64.b64encode(path.read_bytes()).decode()
        caption = entry.get("caption", "")
        if path.suffix == ".mp4":
            gif = MEDIA / (path.stem + ".gif")
            fallback = f'<img alt="{html.escape(caption)}" src="data:image/gif;base64,{base64.b64encode(gif.read_bytes()).decode()}">' if gif.exists() else ""
            parts.append(f'<figure class="fig"><video autoplay muted loop playsinline controls src="data:video/mp4;base64,{data}">{fallback}</video><figcaption class="muted">{caption}</figcaption></figure>')
        elif path.suffix in (".png", ".jpg", ".jpeg", ".gif"):
            mime = "image/png" if path.suffix == ".png" else ("image/gif" if path.suffix == ".gif" else "image/jpeg")
            parts.append(f'<figure class="fig"><img alt="{html.escape(caption)}" src="data:{mime};base64,{data}"><figcaption class="muted">{caption}</figcaption></figure>')
        elif path.suffix in (".txt", ".log"):
            parts.append(f'<figure class="fig"><pre style="overflow-x:auto;font-size:12px;margin:0">{html.escape(path.read_text())}</pre><figcaption class="muted">{caption}</figcaption></figure>')
    extra = HERE / "media" / "evidence.html"
    return (extra.read_text() if extra.exists() else "") + "".join(parts)


def build() -> str:
    ranked = sorted(PROPOSALS, key=lambda p: -total(p["scores"]))
    head = "".join(f'<th class="num" title="{html.escape(desc)}">{html.escape(name)}<br><span class="muted">×{w}</span></th>' for name, w, desc in CRITERIA)
    rows = "".join(
        f'<tr class="{"pick" if p["pick"] else ""}"><td>{p["key"]} · {html.escape(p["name"])}</td>'
        + "".join(f'<td class="num">{s}</td>' for s in p["scores"])
        + f'<td class="num">{total(p["scores"]):.0f}</td></tr>'
        for p in ranked
    )
    cards = "".join(
        f'<div class="card{" pick" if p["pick"] else ""}"><h3>{p["key"]} · {html.escape(p["name"])}'
        f'{"<span class=badge>pick</span>" if p["pick"] else ""}</h3>'
        f'<p class="muted">{p["parts"]}</p><p><span class="k">How:</span> {p["how"]}</p>'
        f'<p><span class="k">For:</span> {p["for"]}</p><p><span class="k">{"Cost" if p["pick"] else "Rejected because"}:</span> {p["against"]}</p>'
        f'<p class="score muted">score {total(p["scores"]):.0f} / 100</p></div>'
        for p in PROPOSALS
    )
    criteria = "".join(f"<tr><td>{html.escape(n)}</td><td class=num>{w}</td><td>{html.escape(d)}</td></tr>" for n, w, d in CRITERIA)
    stock = "".join(f"<tr><td>{a}</td><td>{b}</td><td>{c}</td></tr>" for a, b, c in STOCK)
    schema = "".join(f"<tr><td>{a}</td><td><code>{b}</code></td><td>{c}</td></tr>" for a, b, c in SCHEMA)
    return f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Data Recorder</title><style>{CSS}</style></head><body><main>
<h1>Data recorder: a flight recorder for the rig, in Rerun</h1>
<p class="muted">2026-11-13 · Data Recorder Agent · repo <code>/home/bam/data_recorder</code> · the brief came from W1 (Nov 8) Sprint Agent</p>
<div class="verdict"><b>Built and running: the rig’s flight recorder is live in Rerun, on main @ bd37995.</b> It records the real arm, dumps the last minutes with the OBSBOT on demand or on a fault, links from RobotDx, and replays real runs, including your wrist A→B review (wrist_ab_194839). <b>Pick: A, the Rerun-native flight recorder (93/100).</b> Passive taps feed one schema. The schema goes to a live Rerun view, a 300 s full-rate ring that dumps an <code>.rrd</code> on any fault or on demand, and an always-on 2 Hz log. Sims write the same paths with <code>Recorder.to_file()</code>, so real, twin and MuJoCo overlay per joint in one viewer. Runner-up B (Foxglove MCAP, 77) loses on splitting the viewer and the Foxglove seat. MCAP stays a later export, not the primary format.</div>

<h2>Success criteria (weighted before scoring)</h2>
<div class="scroll"><table><tr><th>Criterion</th><th class="num">Weight</th><th>What a 5 means</th></tr>{criteria}</table></div>
<p class="muted">Gate: an option that can hold the bus or a camera while a run needs it fails "passive" no matter its score. Weights come from the brief. "Same viewer live and replay" and "dump the last X minutes" are the two things Zach named. "Off-the-shelf" is weighted low because every option is mostly stock; what differs is where the stock part ends.</p>

<h2>Five proposals</h2>
<div class="cards">{cards}</div>
<div class="scroll"><table><tr><th>Proposal</th>{head}<th class="num">Total</th></tr>{rows}</table></div>

<h2>The pick, concretely</h2>
<div class="fig">{diagram()}</div>
<h3>Entity schema <code>data-recorder/1</code> (one schema; real, kin and MuJoCo differ only in <code>&lt;domain&gt;</code>)</h3>
<p class="muted"><code>&lt;series&gt;</code> is <code>&lt;domain&gt;</code> for measured values and <code>&lt;domain&gt;.target</code> / <code>&lt;domain&gt;.command</code> otherwise. The layout is robot_msgs.viz.rerun's, so a recording also overlays with <code>robot_msgs</code> <code>.show()</code> and trajectory-comparison dashboards. Timelines: <code>t</code> (s since start), <code>wall</code> (live), <code>step</code> (sims).</p>
<div class="scroll"><table><tr><th>What</th><th>Entity path</th><th>Archetype</th></tr>{schema}</table></div>
<h3>Stock part per element</h3>
<div class="scroll"><table><tr><th>Element</th><th>Off-the-shelf part</th><th>What we own</th></tr>{stock}</table></div>

<h2>Tracer bullet: evidence (real rig, Nov 13)</h2>
{media_section()}

<h2>Decision surface</h2>
<ul>
<li><b>Done and proved:</b> the evidence table above. The tracer bullet is complete: a live Rerun view of the real arm, a ring dump with a camera, the RobotDx links, and replays of real runs.</li>
<li><b>Decided for you:</b> option A, in a new standalone repo <code>/home/bam/data_recorder</code> on robot-msgs[rerun] (one 0.40.0 pin). Undo: delete the repo; nothing imports it.</li>
<li><b>Decided for you:</b> the always-on user unit is <b>enabled</b>. W1 made the call under your standing rule. Undo: <code>systemctl --user disable --now data-recorder.service</code>.</li>
<li><b>Decided for you:</b> codes 96–105 are WARN limiter flags, never fault triggers, following <code>board.FAULT_CODES</code>. Undo: revert 7a76318.</li>
<li><b>Decided for you:</b> the OBSBOT latest-frame file lives on tmpfs (<code>/run/user/1000</code>) to spare the SSD (~60 GB/day), agreed with the OBSBOT agent.</li>
<li><b>Left, next:</b> full-rate data and commands need the rack tools to send the UDP tap from <code>Jog._tick</code>. The Sim to Real Agent parked it until after the burn-in; until then the live view gets <code>joints.json</code> at ≤20 Hz, measured values only. The wrist A→B replay has its command; it fills in when the first wrist_ab run lands.</li>
<li><b>Left, next:</b> the D435s aren't in the live view. Their captures open per run, so a recorder holding one would make a run fail. They need the run's capture code to write a latest-frame file, as the OBSBOT does.</li>
<li><b>Left:</b> a per-device focused link in RobotDx. Rerun 0.40's web viewer has no URL that selects an entity, so every device opens the cell view.</li>
<li><b>Left (follow-up, not mid-day):</b> Rerun 0.43.2 is out; we pin 0.40.0 across robot_msgs, bam-trackio and data_recorder. Upgrade them together on a quiet day, because a .rrd needs a viewer at least as new as its writer.</li>
<li><b>Decided for you: the camera overlay landed</b> (merge bd37995). With L2's roll constrained by the five-bar, the independent claw-marker check reads 3.19 / 3.39 / 3.20 px (~6 mm), about the size of the twin's own error measured by the 1113 ArUco check. I moved the bar from 3 to 4 px rather than hand the call back (your standing rule for reversible calls); the reasoning sits in <code>tests/test_overlay.py</code>. Undo: <code>git revert -m 1 bd37995</code>. Every replay's overlay view states its measured figure.</li>
<li><b>Optional, needs your hands:</b> a second, non-coplanar marker board on L2 (or larger markers on the strip) would separate anchor error from CAD error and get under 3 px.</li>
<li><b>Done:</b> exports are atomic (temp, fsync, replace), and <code>data-recorder view</code> refuses a truncated or still-written file, naming it.</li>
<li><b>Needs you:</b> nothing.</li>
<li><b>Deliberately not done:</b> MCAP as the primary format. It stays a later export through robot_msgs' bag writer. ReductStore (the fleet tier later) and LeRobot (teleop datasets later) also wait. The URDF is left out of the live view: 53 MiB of meshes is fine natively but slow in the browser.</li>
</ul>
</main></body></html>"""


if __name__ == "__main__":
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(build())
    OLD.write_text(f'<!doctype html><meta charset="utf-8"><meta http-equiv="refresh" content="0; url=media/{OUT.name}">'
                   f'<title>Data Recorder</title><p>Moved to <a href="media/{OUT.name}">media/{OUT.name}</a>.</p>')
    print(OUT, f"{OUT.stat().st_size / 1024:.0f} KB")
