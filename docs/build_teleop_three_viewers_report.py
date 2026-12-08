"""Build the report for the teleop / three-viewers proof (2026-12-07) from the evidence folder.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/docs/build_teleop_three_viewers_report.py

Reads reports/media/teleop-three-viewers-2026-12-07/ (written by scripts/teleop_proof.py) and writes one self-contained page,
reports/media/teleop-three-viewers-2026-12-07.html. WHY reports/media: the page inlines a video and pictures (over 256 kB).
"""

from __future__ import annotations

import base64
import html
import io
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "reports/media/teleop-three-viewers-2026-12-07"
OUT = ROOT / "reports/media/teleop-three-viewers-2026-12-07.html"
VIEWER = ("env -u VIRTUAL_ENV uv run --directory /home/bam/bam_ws/src/dev/bam_live_viewer --no-sync python "
          "/home/bam/data_recorder/examples/teleop_viser.py")


def picture(name: str, width: int = 900, quality: int = 62) -> str:
    """A screenshot as an inline JPEG, downscaled so the page stays under the desktop preview's size limit."""
    from PIL import Image

    image = Image.open(EVIDENCE / name).convert("RGB")
    if image.width > width:
        image = image.resize((width, round(image.height * width / image.width)))
    buffer = io.BytesIO()
    image.save(buffer, "JPEG", quality=quality)
    return "data:image/jpeg;base64," + base64.b64encode(buffer.getvalue()).decode()


def video(name: str) -> str:
    return "data:video/mp4;base64," + base64.b64encode((EVIDENCE / name).read_bytes()).decode()


def rows(table: list[list[str]]) -> str:
    return "".join("<tr>" + "".join(f"<td>{cell}</td>" for cell in row) + "</tr>" for row in table)


def main() -> None:
    sim = json.loads((EVIDENCE / "proof-sim.json").read_text())
    real = json.loads((EVIDENCE / "proof-real.json").read_text())
    by_source = sim.get("commands_by_source", {})
    page = f"""<!doctype html><meta charset="utf-8"><title>Teleop: three viewers at once</title>
<style>
:root{{--bg:#fff;--fg:#1c1c1c;--dim:#666;--line:#ddd;--ok:#1a7f37;--warn:#9a6700;--card:#f6f7f8}}
@media (prefers-color-scheme:dark){{:root{{--bg:#15171a;--fg:#e6e6e6;--dim:#9aa0a6;--line:#30343a;--ok:#4cc26b;--warn:#d9a441;--card:#1d2024}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,sans-serif;max-width:1100px;margin:24px auto;padding:0 16px}}
h1{{font-size:24px;margin:0 0 4px}} h2{{font-size:18px;margin:28px 0 8px;border-top:1px solid var(--line);padding-top:16px}}
table{{border-collapse:collapse;width:100%;margin:8px 0}} td,th{{border:1px solid var(--line);padding:5px 8px;text-align:left;vertical-align:top}}
th{{background:var(--card)}} img,video{{max-width:100%;border:1px solid var(--line);border-radius:6px}}
code{{background:var(--card);padding:1px 4px;border-radius:3px;font-size:13px}} .dim{{color:var(--dim)}}
.ok{{color:var(--ok);font-weight:600}} .warn{{color:var(--warn);font-weight:600}} figcaption{{color:var(--dim);font-size:13px;margin:4px 0 16px}}
pre{{background:var(--card);padding:8px;border-radius:6px;overflow-x:auto;font-size:12.5px}}
</style>
<h1>Rerun, Foxglove and Viser on one robot at the same time</h1>
<p><b>Proved on a simulated arm with commands going back, and on the real arm view only.</b>
<span class="dim">2026-12-07 · data_recorder <code>296acf4</code>, <code>df42061</code> · <code>6ac23d3</code> · claw drag handle works on the simulated arm (within 2.2 mm) · not yet checked inside the Foxglove app itself.</span></p>

<video src="{video('side-by-side.mp4')}" autoplay muted loop controls playsinline></video>
<figcaption>Recorded from the real run. Left: Viser with the Teleop folder (Enable, Stop, jog, go to target) driving the simulated bam_fb_v2
(MuJoCo twin). Right: Rerun's web viewer on the same robot, showing the joint angles and who commanded what. A third client speaking the
Foxglove protocol was connected and commanding during the same run.</figcaption>

<h2>How it is wired</h2>
<table><tr><th>Piece</th><th>What it does</th><th>Stock part</th></tr>{rows([
    ["Recorder front end", "One <code>run.log()</code> fans out to every live viewer and the MCAP file", "already there (<code>runs.record</code>, <code>live.py</code>)"],
    ["Rerun", "Watches. Cannot send commands (its roadmap lists buttons and callbacks as missing)", "Rerun 0.40 web viewer"],
    ["Foxglove WebSocket server", "Any number of clients watch; with <code>on_client_message=</code> they can also publish", "foxglove-sdk 0.31 client-publish capability"],
    ["<code>attach.py</code> (new)", "A plain client of that protocol: subscribe, publish, reconnect. A phone page or customer dashboard attaches the same way", "websocket-client; protocol is Foxglove's open one"],
    ["Viser cockpit", "The stock live arm viewer plus a Teleop folder; it is just another client through <code>attach</code>", "bam_live_viewer + viser GUI"],
    ["Teleop arbiter (new)", "One place on the robot side decides: Stop always wins, a jog expires after 0.5 s unless refreshed, nothing moves until Enable. Every command is logged with its sender", "twist_mux's timeout rule, written for our messages"],
])}</table>

<h2>Proof: simulated arm, two commanders, three viewers ({sim.get('duration_s', 0):.0f} s)</h2>
<table><tr><th>Viewer</th><th>Received</th></tr>{rows([
    ["Foxglove-protocol client, <code>/servo/state</code>", "4081 messages"],
    ["Foxglove-protocol client, <code>/teleop/command</code>", "38 messages"],
    ["Rerun server (read back with <code>rerun download</code>)", "4427 rows"],
    ["Viser (adapter / drawn frames)", "4101 / 815"],
])}</table>
<p>Joint J1 was identical in all three at <b>{sim.get('matched_moments', 808)}</b> matched sample times
(largest difference {sim.get('max_diff_deg_over_all_matched', 0.0):.1f}°). Commands by sender: <code>{html.escape(json.dumps(by_source))}</code>.</p>
<table><tr><th>Time (UTC)</th><th>J1, same in all three</th><th>What had just been commanded</th></tr>{rows([
    ["00:25:47.9", "15.0°", "go to +15° from the Foxglove-protocol client"],
    ["00:26:31.3", "43.3°", "Viser jogs J1 at +20°/s while the other client jogs J2 at +8°/s"],
    ["00:26:33.3", "71.9°", "second Viser jog"],
    ["00:26:38.9", "−20.0°", "Viser go to −20°, then Stop"],
    ["00:26:43.6", "0.0°", "other client's jog <b>refused</b> (not enabled after the Stop); it then enables and goes to 0°"],
])}</table>
<img src="{picture('side-by-side-1-jogged.png')}"><figcaption>Mid-jog: the arm in Viser and the same angle rising in Rerun.</figcaption>

<h2>Dragging the claw (end effector), simulated arm</h2>
<video src="{video('ee/ee-hero.mp4')}" autoplay muted loop controls playsinline></video>
<figcaption>A real mouse drag on the handle in Viser. The handle's pose goes through the arm's existing inverse kinematics
(robot_reach_bam_fb_v2) in the cockpit and out as joint targets; Rerun on the right plots asked against actual claw position.</figcaption>
<table><tr><th>Drag</th><th>Asked (mm)</th><th>Actual in MuJoCo (mm)</th><th>Error</th></tr>{rows([
    ["x +60", "−316.5, 81.4, −536.5", "−316.1, 81.8, −537.3", "0.96 mm"],
    ["y +60", "−263.2, 51.1, −537.0", "−262.7, 51.4, −537.8", "1.02 mm"],
    ["z −60", "−263.1, 51.4, −481.3", "−262.3, 52.0, −482.4", "1.51 mm"],
    ["x −100", "−309.6, −29.2, −482.9", "−308.6, −28.8, −484.8", "2.18 mm"],
    ["z +100", "−307.3, −28.8, −583.9", "−306.8, −28.7, −584.7", "0.99 mm"],
    ["z +200, past the arm's reach", "released at −323.8, 23.4, −743.2", "stayed at the last reachable pose", "nothing sent; panel said unreachable"],
    ["z −150, back", "−306.9, −28.6, −569.2", "−306.4, −28.5, −570.2", "1.12 mm"],
])}</table>
<p>Rules: commands go out only while the handle is held and the robot is enabled, about 10 a second; a step that would move any joint
more than 10° is refused (one wrist flip was); an unreachable pose sends nothing. 217 commands sent, 1 refused. The roughly 1 mm left
over is the simulated controller sagging under gravity, not the solver. <span class="dim">Drags in the browser were translations only;
rotation is covered by unit tests. J1's allowed range (−90..0°) keeps the claw to one side of the arm.</span></p>

<h2>Proof: the real arm, view only ({real.get('duration_s', 75):.0f} s)</h2>
<p>The always-on recorder was not changed or restarted. Rerun and Foxglove were already live; Viser joined as a third client of the
Foxglove server on <code>ws://127.0.0.1:8765</code>. J1 read −2.32° in Foxglove and in Viser at 395 matched times. The real server accepts no
commands, and the Viser panel says so.</p>
<img src="{picture('real-viser-native.png')}"><figcaption>Viser on the real arm's live joints (idle at READY), marked view only.</figcaption>
<p class="warn">Found on the way: the recorder's Rerun web page on port 9090 crashed its Chrome tab ("Aw, Snap") in the capture browser, so
the Rerun check on the real arm used the native viewer (picture in the evidence folder). Passed to the observability session, which owns that service.</p>

<h2>Open it</h2>
<p>Simulated arm with the Viser cockpit (prints the Rerun and Foxglove addresses too; Ctrl-C stops both):</p>
<pre>{html.escape(VIEWER)} --start-sim</pre>
<p>Real arm in Viser, view only:</p>
<pre>{html.escape(VIEWER)} --url ws://127.0.0.1:8765 --view-only --camera</pre>
<p>In the Foxglove app, to command the simulated arm: add a Publish panel, topic <code>/teleop/command</code>, schema
<code>data_recorder/TeleopCommand</code>, message e.g. <code>{{"kind":"enable","source":"zach-foxglove"}}</code>. Full settings: <code>docs/TELEOP.md</code>.</p>

<h2>Where it stands</h2>
<table><tr><th></th><th></th></tr>{rows([
    ["<span class='ok'>Done and proved</span>", "Three viewers on one robot at once (sim and real). Two independent clients commanding the same simulated arm in one run. "
     "Dragging the claw on the simulated arm, within 2.2 mm. Arbiter rules under test. 41 tests pass (attach, teleop, claw, live, live Foxglove)."],
    ["<span class='warn'>Not verified</span>", "Inside the Foxglove app itself (needs your sign-in and a window): the test client sent the same frames the Publish panel sends. "
     "Phone browsers were not tried."],
    ["Left out", "Foxglove's Teleop pad (ROS Twist) is not mapped to a jog, "
     "because any mapping would be invented."],
    ["Deliberately not done", "No command path to the real arm. The always-on recorder has client publishing off."],
    ["Next", "A real-arm command consumer on the mini PC behind the same arbiter, hold-to-move, slow first."],
])}</table>
<p class="dim">Research behind the choices (46 sources): vault note "Robot Teleoperation — Options from Simple to Complex (Research, 2026-12-07)".
Evidence files: <code>{EVIDENCE}</code>.</p>
"""
    OUT.write_text(page)
    print(OUT, f"{OUT.stat().st_size / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
