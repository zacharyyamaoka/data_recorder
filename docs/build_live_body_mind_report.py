"""Build the report for the live Body · Mind · Hardware · System view of the real arm (2026-12-07).

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/docs/build_live_body_mind_report.py

Reads the captures in reports/media/live-body-mind-2026-12-07/ (docs/capture_live_tabs.py made them from the live recording),
shrinks them (JPEG stills, a small H.264 clip) and writes ONE self-contained page to reports/media/ (gitignored: it inlines media).
WHY shrink: the desktop preview tops out near 1.9 MB for a media page.
"""

from __future__ import annotations

import base64
import html
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MEDIA = ROOT / "reports" / "media" / "live-body-mind-2026-12-07"
OUT = ROOT / "reports" / "media" / "live-body-mind-2026-12-07.html"
FLY = "/home/bam/bam_ws/reports/media/bt-on-box-2026-12-07/FLY_SEQUENCE_next69.md"


def _ffmpeg(*args: str) -> None:
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", *args], check=True)


def still(name: str, workdir: Path, width: int = 1280) -> str:
    out = workdir / (Path(name).stem + ".jpg")
    _ffmpeg("-i", str(MEDIA / name), "-vf", f"scale={width}:-2", "-q:v", "5", str(out))
    return "data:image/jpeg;base64," + base64.b64encode(out.read_bytes()).decode()


def clip(name: str, workdir: Path) -> str:
    out = workdir / "clip.mp4"
    _ffmpeg("-i", str(MEDIA / name), "-an", "-vf", "scale=1120:-2,fps=8", "-c:v", "libx264", "-crf", "34", "-preset", "slow",
            "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out))
    return "data:video/mp4;base64," + base64.b64encode(out.read_bytes()).decode()


def figure(src: str, caption: str) -> str:
    return f'<figure><img src="{src}" alt="{html.escape(caption)}"><figcaption>{caption}</figcaption></figure>'


def rows(table: list[tuple[str, ...]]) -> str:
    return "".join("<tr>" + "".join(f"<td>{cell}</td>" for cell in row) + "</tr>" for row in table)


def build() -> Path:
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        hero = clip("live-tabs.mp4", work)
        shots = {name: still(name, work) for name in (
            "live-body.png", "live-mind.png", "live-hardware.png", "live-hardware-midpick.png", "live-system.png", "bt-replay-mid.png")}

    questions = rows([
        ("Are all sensors and actuators streaming?", "<b>Hardware</b>", "one lane + one table row per device: live / stale / no data, with its age and source"),
        ("What is the robot doing right now, and why?", "<b>Mind</b>", "the running step in big type, the last refusal in plain words, the tree coloured by status, lanes over time"),
        ("What does the body look like?", "<b>Body</b>", "the composed robot layout on live joints (degrees) beside the 3D arm"),
        ("Which components run, who talks to whom, what is launched?", "<b>System</b>", "a graph of box services &rarr; files and ports &rarr; workstation taps &rarr; recorder &rarr; viewers, and the launch file as a table"),
    ])
    stock = rows([
        ("Body tab", "robot_dashboards <code>robot_viewer.layout.compose</code> (the composed robot layout)", "live joints logged at the paths it expects; five-bar loop closed with the stdlib <code>five_bar</code> core"),
        ("Tree graph, status lanes", "Rerun GraphView + state lanes, same shape as <code>robot_bt.rerun_view</code> / pick_pipeline's tree tab", "status derived from the box's own <code>tree_events.jsonl</code> / <code>attempts.jsonl</code> (pure functions)"),
        ("Getting data off the box", "the recorder's read-only SSH tap pattern (<code>box_tap</code>) + its UDP tap", "one more tail of the newest run folder; no deploy to the box"),
        ("Hardware liveness", "the recorder's own discovery file", "lanes + a table"),
        ("System graph", "box <code>/api/status</code> + the rig TOML + the release compose file", "a generated graph and table"),
        ("Second backend", "the recorder's Foxglove sink", "nothing: status lanes go through the tap, so Foxglove gets them too"),
    ])
    left = rows([
        ("Joints freeze for ~45 s in every pick", "the box writes <code>joints.json</code> only while arm-hold runs; during a pick the program owns the bus", "next: have the pick program write the same file (a change to the pin), or deploy the on-box recorder that already exists"),
        ("No command or tracking error live", "<code>joints.json</code> carries position, velocity, voltage, temperature, fault only", "same fix as above"),
        ("The three RealSense cameras read &ldquo;no data&rdquo;", "they are plugged into the box and owned by the pick program; nothing forwards frames", "next: forward each look's frame from the run folder tail"),
        ("In the old program, hover / close / lift appear only when the cycle ends", "its record is written once per cycle", "goes away with the behaviour-tree program"),
        ("Behaviour-tree leaf events carry no duration", "<code>took_s</code> is 0 in the pinned tree stack", "per-node rows need a newer robot_bt in the pin (a re-verify for the sim session)"),
        ("Big graphs are readable only zoomed in", "Rerun's graph view", "next: collapse subtrees by default"),
    ])
    page = f"""<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Live arm view: Body, Mind, Hardware, System</title>
<style>
:root{{--bg:#fbfaf7;--ink:#1c1b19;--mute:#6a665e;--line:#dedad0;--card:#fff;--ok:#1f7a3d;--warn:#a05a00;--bad:#a3261d}}
@media (prefers-color-scheme:dark){{:root{{--bg:#141413;--ink:#ecebe6;--mute:#a09c92;--line:#34322d;--card:#1d1c1a;--ok:#6cc487;--warn:#e0a44a;--bad:#ef7d72}}}}
body{{background:var(--bg);color:var(--ink);font:16px/1.55 system-ui,sans-serif;margin:0}}
main{{max-width:1060px;margin:0 auto;padding:28px 16px 64px}}
h1{{font-size:28px;line-height:1.2;margin:0 0 8px}} h2{{font-size:20px;margin:36px 0 10px}}
.lead{{font-size:18px}} .mute{{color:var(--mute)}}
video,img{{width:100%;border:1px solid var(--line);border-radius:8px;display:block}}
figure{{margin:14px 0 22px}} figcaption{{color:var(--mute);font-size:14px;margin-top:6px}}
.wide{{overflow-x:auto}} table{{border-collapse:collapse;width:100%;font-size:14.5px;background:var(--card)}}
td,th{{border:1px solid var(--line);padding:7px 9px;text-align:left;vertical-align:top}} th{{font-weight:600}}
code{{font-size:13px;background:var(--card);border:1px solid var(--line);border-radius:4px;padding:0 4px}}
pre{{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:10px 12px;overflow-x:auto;font-size:13px}}
.ok{{color:var(--ok);font-weight:600}} .warn{{color:var(--warn);font-weight:600}} .bad{{color:var(--bad);font-weight:600}}
li{{margin:4px 0}}
</style><main>
<h1>Connect to the live arm and see body and mind</h1>
<p class="lead"><b>Works now:</b> one Rerun view of the real arm with four tabs &mdash; Body, Mind, Hardware, System &mdash; fed live from the mini PC, read-only.
<b>Not yet:</b> the behaviour-tree program is not running on the box (the box runs the old pick loop), so the live Mind tab shows the old loop; the tree view is proven on a replay of a real tree session.</p>
<p class="mute">data_recorder <code>main</code> @ <code>afb06cc</code> &middot; services <code>data-recorder</code> + <code>data-recorder-mind</code> running &middot; 2026-12-07</p>

<video src="{hero}" autoplay muted loop playsinline controls></video>
<p class="mute">Recorded headless from the live recording: Body &rarr; Mind &rarr; Hardware &rarr; System.</p>

<h2>Your questions, and the tab that answers each</h2>
<div class="wide"><table><tr><th>Question (daily note, Dec 7)</th><th>Tab</th><th>What it shows</th></tr>{questions}</table></div>

<h2>Mind &mdash; what it is doing and why</h2>
{figure(shots["live-mind.png"], "Live, the old pick loop: the running step, the session and cycle, and the last refusal in plain words with its code.")}
{figure(shots["bt-replay-mid.png"], "The same tab on the behaviour-tree program: a replay of the real tree session of Dec 5 05:25Z (PickLoopSequential), through the same code path.")}
<p>What the live Mind tab says about today: <span class="bad">442 sessions since midnight, 17 pick attempts, 0 picked</span>. Every look ends &ldquo;nothing admissible&rdquo; &mdash;
the item is wider than the claw opens, its top is out of reach, or it is too flat. The overhead frame shows about 20 items, but the look merges the pile into one
cluster about 60&ndash;68 mm wide (the claw opens 58.4 mm). The belt is off and a bar lies across its end, so nothing changes between sessions.</p>

<h2>Hardware &mdash; is everything streaming</h2>
{figure(shots["live-hardware.png"], "Between sessions: all 7 boards live, temperatures and bus voltage plotted. The three RealSense cameras read no data (nothing forwards them from the box).")}
{figure(shots["live-hardware-midpick.png"], "Mid-pick: the boards go stale, shown as stale with their age. This is the largest gap in the live view.")}

<h2>Body &mdash; the composed robot layout, live</h2>
{figure(shots["live-body.png"], "The 3D arm from live joints, and all 7 joints in degrees. Tabs per part come from the composed robot layout.")}

<h2>System &mdash; what runs, who talks to whom</h2>
{figure(shots["live-system.png"], "Generated from the box's status page, the recorder's rig file and the release compose file. Nothing here is hand-kept.")}

<h2>Built from what existed</h2>
<div class="wide"><table><tr><th>Piece</th><th>Stock part used</th><th>What was added</th></tr>{stock}</table></div>

<h2>The behaviour tree on the mini PC</h2>
<ul>
<li><span class="ok">Fixed earlier</span>: the three bugs from Dec 4&ndash;5 (missing module on the box, &ldquo;no commit&rdquo; refusal, claw hold tolerance). The last tree session on the real arm (Dec 5 05:25Z) ran 10 cycles with no tree errors.</li>
<li><span class="ok">Done today, off the box</span>: pin <code>next69</code> = the box's current pin + the missing trip-recovery cap, nothing else (bam_ws <code>pin/next69</code> @ <code>24aad255e</code>; cap test red before, green after; 78 + 76 of 78 tests, one of the two fails only under load, one could not run in the sandbox and fails the same way on the current pin).
A ready build (<code>/archive/datasets/worktrees/provisioning-next69</code>) and an exact rollback build of what the box runs now.</li>
<li><span class="ok">Pushed 22:3xZ</span>: the box runs <code>next69</code>, still on the old pick program (release digest <code>348df3e9acae</code>). Session 1 on it ran as before (6 looks, nothing admissible, back at READY, all 7 boards live). The sim session's independent parity check on the pin came back green, including the test that could not run in my lane's sandbox.</li>
<li><span class="warn">Not done</span>: the switch to the tree program and its first slow flight (steps 12&ndash;13). They need someone at the belt (spread the items) and someone watching.</li>
<li>New box behaviour with this build: after 5 sessions in a row that cannot grasp anything, the box pauses itself and says why on its status page, instead of starting a doomed session every 2 minutes. Lift it by renaming <code>runs/PAUSE</code> (step 9 of the sequence).</li>
<li>The sequence, 16 one-command steps with expected result, undo and risk each: <code>{FLY}</code></li>
</ul>

<h2>What the live view still lacks</h2>
<div class="wide"><table><tr><th>Gap</th><th>Cause</th><th>Next</th></tr>{left}</table></div>

<h2>Decision surface</h2>
<p><b>Done and proved</b></p><ul>
<li>Four-tab live view, sent by the recorder itself; <code>robot-view bam-arm</code> keeps it. 35 tests for the new code, plus the recorder's other test files run one by one, all green.</li>
<li>Mind feed unit at about 100 MB (was pinned at 1 GB; its kinematics helper was replaced by the dependency-free five-bar core, held to the heavy path within 0.01&deg; on 241 poses).</li>
<li>Status lanes go through the recorder's tap, so the Foxglove backend carries them too.</li></ul>
<p><b>Decided for you</b> (each with its undo)</p><ul>
<li>Enabled the mind feed as a user service. Undo: <code>systemctl --user disable --now data-recorder-mind.service</code></li>
<li>The recorder's default live layout is now the four tabs. Undo: remove <code>layout = "live_tabs"</code> from <code>rigs/bam_arm.toml</code> and restart the recorder.</li>
<li>The old pick loop is drawn as look &rarr; choose &rarr; hover &rarr; descend &rarr; close &rarr; lift &rarr; drop, from its own records only; the supervisor's phase text stays on its own lane.</li>
<li>Pin <code>next69</code> is the minimal one (cap only), not the whole one-program branch. Undo: delete branch <code>pin/next69</code>.</li>
<li>Pushed pin <code>next69</code> to the box, old program kept (your standing rule for one-command-rollback deploys). Undo: <code>BALENARC_DATA_DIRECTORY=/tmp/claude-1000/-home-bam-bam-ws/bcba2002-b2e8-4cdf-a44c-1a7b8e31781c/scratchpad/balenarc_empty /archive/datasets/worktrees/provisioning-next68-rollback/bin/push-local 192.168.1.67</code> (rebuilds the previous release; run this yourself).</li>
<li>Skipped the box twin round: the real arm would be held only by its boards, with no joint telemetry and nobody there.</li></ul>
<p><b>Needs you</b></p><ul>
<li>At the belt: spread the items apart (each under 58 mm across the jaws). Until then neither program can pick.</li>
<li>The switch + first slow tree flight (steps 12&ndash;13 of the sequence): the first time the real arm moves under the tree program. My recommendation: do it while you are at the rig with the Mind tab open, right after spreading the items.</li></ul>
<p><b>Not verified</b></p><ul>
<li>The tree program live in the Mind tab (replay only). <code>robot-view bam-arm</code> with its default all-day span: the history merge was killed for memory on this machine; <code>--span 10m</code> works.</li>
<li>One whole-suite test run is killed for memory; files were run one by one.</li></ul>
</main></html>"""
    OUT.write_text(page, encoding="utf-8")
    return OUT


if __name__ == "__main__":
    path = build()
    print(path, f"{path.stat().st_size / 1e6:.2f} MB")
