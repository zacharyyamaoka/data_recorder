"""Build reports/robot-view-2026-12-07.html: `robot-view`, the front door to a robot's live stream and its kept history.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/docs/build_robot_view_report.py

Media are files beside the page (reports/media/robot-view-2026-12-07/, gitignored), captured with
docs/capture_robot_view.py on an invisible display from the real archive and the live recorder. The catalog numbers are read
live when the page is built.
"""

from __future__ import annotations

import html
import json
import subprocess
from pathlib import Path

from data_recorder import catalog

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "reports" / "robot-view-2026-12-07.html"
MEDIA = "media/robot-view-2026-12-07"


def sh(argv: list[str]) -> str:
    return subprocess.run(argv, capture_output=True, text=True, timeout=120).stdout.rstrip()


def main() -> Path:
    robots_text = sh(["/home/bam/.local/bin/robot-view"])
    find_text = sh(["/home/bam/.local/bin/robot-view", "bam-arm", "--between", "2026-12-07T09:45", "2026-12-07T09:52", "--find"])
    fault_text = sh(["/home/bam/.local/bin/robot-view", "bam-arm", "--last-fault", "--find"])
    today_text = sh(["/home/bam/.local/bin/robot-view", "bam-arm", "--today"])
    session_find = sh(["/home/bam/.local/bin/robot-view", "bam-arm", "--between", "2026-12-07T10:06", "2026-12-07T10:12", "--find"])
    pulled = json.loads(Path("/archive/datasets/bam_rig/minipc/box_status.json").read_text())
    dumps = catalog.timeline("bam-arm", kinds=("dump",), runs=[])
    dump_rows = "".join(
        f"<tr><td>{html.escape(catalog.iso(d.end))}</td><td>{d.extra.get('seconds') or 0:.0f} s</td>"
        f"<td>{'fault' if d.extra.get('fault') else 'manual'}</td><td>{html.escape(d.label[:90])}</td></tr>" for d in dumps)
    figures = [
        ("01_live.png", "robot-view bam-arm",
         "Live, with the last hour under it. The OBSBOT frame is the live stream; the events are the catalog's (the demo run's "
         "checkpoints); the run lane reads <i>no run</i> now. The joint plots are empty because the arm moved to the mini PC on "
         "Dec 4 and this recorder has seen no joints since (the gap Lane A closes)."),
        ("02_last_fault.png", "robot-view bam-arm --last-fault",
         "The newest fault dump (Dec 3 08:53, code 33 on CAN 11-13 and more), cursor on the fault, merged into the LIVE recording "
         "(recording id 66d467a9..., duration 97 h: Dec 3 to now). The dump lane and the ERROR line come from the catalog overlay."),
        ("03_run_live.png", "robot-view --run 20261207T164816Z",
         "A script run (real: the cell camera's brightness at 2 Hz, run/1.x MCAP) on the same timeline: the run tab, its lane, "
         "its checkpoints, the low-rate log around it and the live stream, one recording. The blue band is the run's span."),
        ("04_at_dec4.png", 'robot-view bam-arm --at "2026-12-04T13:45" --span 30m',
         "History with the arm moving (Dec 4, 2 Hz low-rate log), still attached to live: scrolling right from here reaches now."),
    ]
    figure_html = "".join(
        f'<figure><img src="{MEDIA}/{name}" alt="{html.escape(cmd)}" loading="lazy"><figcaption><code>{html.escape(cmd)}</code><br>{text}</figcaption></figure>'
        for name, cmd, text in figures)
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>robot-view: live + history</title>
<style>
:root{{--bg:#fbfaf7;--ink:#1d1d1b;--mute:#6b6a65;--card:#fff;--rule:#e3e1db;--ok:#2e7d32;--warn:#b26a00;--accent:#2f6fde}}
@media (prefers-color-scheme:dark){{:root{{--bg:#141517;--ink:#e8e6e1;--mute:#9a988f;--card:#1b1d20;--rule:#2c2f34;--accent:#5b9bff}}}}
*{{box-sizing:border-box}}body{{margin:0;background:var(--bg);color:var(--ink);font:15px/1.55 system-ui,sans-serif}}
main{{max-width:1120px;margin:0 auto;padding:24px 16px 80px}}h1{{font-size:26px;margin:0 0 8px}}h2{{margin-top:36px;font-size:20px}}
.lede{{font-size:17px}}.mute{{color:var(--mute)}}code,pre{{font:13px/1.45 ui-monospace,monospace}}
pre{{background:var(--card);border:1px solid var(--rule);border-radius:8px;padding:10px 12px;overflow-x:auto}}
figure{{margin:18px 0;background:var(--card);border:1px solid var(--rule);border-radius:10px;padding:10px}}
figure img,figure video{{width:100%;height:auto;border-radius:6px;display:block}}figcaption{{margin-top:8px;color:var(--mute)}}
table{{border-collapse:collapse;width:100%;font-size:14px}}td,th{{border-bottom:1px solid var(--rule);padding:6px 8px;text-align:left;vertical-align:top}}
.wrap{{overflow-x:auto}}.tag{{display:inline-block;padding:1px 8px;border-radius:10px;border:1px solid var(--rule);font-size:12px}}
</style></head><body><main>
<h1>robot-view: connect to a robot, see it live, scroll back through its history, one timeline</h1>
<p class="lede"><b>Works on the real archive and the live recorder.</b> <code>robot-view bam-arm</code> opens stock Rerun with the live stream
and the kept history (low-rate log, fault dumps, script runs) merged into <b>one recording</b> on the <code>wall</code> clock. A new
catalog (Find) answers "which robots", "what happened between T0 and T1" and "the last fault". 12 catalog tests, committed.</p>
<p class="mute">Lane C of observability day, 2026-12-07. Code: <code>src/data_recorder/catalog.py</code>, <code>src/data_recorder/robot_view.py</code>;
launcher <code>~/.local/bin/robot-view</code>. Caveat up front: the arm has run from the mini PC since Dec 4, so live shows the cell
camera but no joints until Lane A's mini PC pulls land in <code>/archive/datasets/bam_rig/minipc</code> (the catalog already lists that source).</p>

<h2>The real arm today (mini PC, pulled over SSH)</h2>
<p class="lede"><b>The black box is gone: <code>robot-view bam-arm --today</code> says in one screen what the real arm on the mini PC is
doing and how the day went</b> - and today that is: a new session every ~2 min, 98 % of them ending without trying a pick because
every look finds <i>nothing admissible</i> (item too wide for the jaws, its top out of reach, too flat), and the few attempts closing on air.</p>
<p>Real output, read when this page was built (the box's status page for <i>right now</i>, the pulled sessions for the rest):</p>
<pre>{html.escape(today_text)}</pre>
<figure><img src="{MEDIA}/06_box_session.png" alt="robot-view bam-arm --run 20261207T170808Z" loading="lazy">
<figcaption><code>robot-view bam-arm --run 20261207T170808Z</code> - session 433 from the box, converted by the repick importer and routed into the
live recording on <code>wall</code>: J1-W3 and the claw (measured and commanded), the look's overhead frame (the item it refused), the
<code>session</code> lane (<i>nothing admissible (TOO_WIDE)</i>, then session 434 starting), and the events: each look's refusal and the
session's coded moments. The workstation's OBSBOT frame and stage lane are the same moment, from the workstation recorder.</figcaption></figure>
<p>Each session is a catalog item of robot <code>bam-arm</code> with its outcome as coded moments (<code>session.start</code>,
<code>pick.nothing_admissible</code> with its reason, <code>pick.attempts</code>, <code>session.end</code> with the rc):</p>
<pre>{html.escape(session_find)}</pre>
<p><b>How it gets here.</b> <code>minipc-box-pull.timer</code> (every 2 min) runs <code>python -m data_recorder.box_pull</code>: one SSH survey
(the box's clock, <code>df</code>, <code>ls</code> of the runs folder, <code>balena-engine logs --timestamps</code> of the arm container),
then rsync as the <i>sender</i> at <code>nice -n 19 ionice -c3</code>, 4 MB/s: every session's files up to 1.5 MB (summary, attempts,
session.json, the joint timelines, the look frames), plus the big files only for sessions that attempted (never the 2.6 MB look depth
files or raw span dumps). Nothing on the box is written or deleted; the arm container is never entered. Last pull: {pulled.get("synced_sessions")}
sessions re-synced, box disk {pulled.get("free_bytes", 0) / 1e9:.0f} GB free. Today's backfill: 302 sessions, 289 MB, 3 min 23 s.</p>
<p class="mute">It retires itself in stages: once the on-box recorder (release service <code>recorder</code>) is deployed, the HTTP pull
(<code>minipc-recorder-pull.timer</code>) writes the same <code>runs/&lt;session&gt;/</code> paths with the same mtimes, so rsync skips
them; this pull then only adds the arm log and the timelines <code>--run</code> needs. <code>systemctl --user disable --now minipc-box-pull.timer</code>
retires it.</p>

<h2>History to live in one recording (hero)</h2>
<figure><video src="{MEDIA}/05_hero.mp4" autoplay muted loop playsinline controls poster="{MEDIA}/05_hero.png"><img src="{MEDIA}/05_hero.gif" alt="hero"></video>
<figcaption>Real capture, 24 s. <code>robot-view bam-arm --at "2026-12-04T13:50" --span 40m</code>: the cursor steps through Dec 4's arm
motion (13:35, 13:45, 13:55 local), jumps to <b>live</b> (OBSBOT frame now, plots following), and back to Dec 4. Same window, same
recording; nothing reopens. GIF fallback: <a href="{MEDIA}/05_hero.gif">05_hero.gif</a>.</figcaption></figure>

<h2>The views</h2>{figure_html}

<h2>Find: the catalog</h2>
<p><code>robot-view</code> with no robot:</p><pre>{html.escape(robots_text)}</pre>
<p>"What happened between T0 and T1 on robot X" (<code>--find</code>, no viewer):</p><pre>{html.escape(find_text)}</pre>
<p>The last fault:</p><pre>{html.escape(fault_text)}</pre>
<p>All {len(dumps)} dumps of the workstation recorder, as the catalog sees them (span = the ring before the write):</p>
<div class="wrap"><table><tr><th>written</th><th>ring</th><th>trigger</th><th>reason</th></tr>{dump_rows}</table></div>

<h2>Stock parts reused</h2>
<div class="wrap"><table><tr><th>Need</th><th>Stock part</th><th>What this lane added</th></tr>
<tr><td>One timeline for files + live</td><td>Rerun merges every source with the same recording id into one store; <code>rerun rrd route --recording-id</code> rewrites ids without decoding</td><td>picks the live recording's id (discovery doc, else read from the proxy's first message)</td></tr>
<tr><td>Live stream</td><td><code>data-recorder.service</code>'s gRPC proxy on :9877 (unchanged, not restarted)</td><td>discovery doc gains <code>recording_id</code> (adds-only, from its next start)</td></tr>
<tr><td>Kept history</td><td>recorder dumps + <code>index.jsonl</code>, low-rate <code>.rrd</code>, run/1.x folders (<code>runs.read_messages</code>)</td><td>run topics drawn through the live sink's own mapping (<code>live.log_tree</code>, refactored out, behaviour unchanged)</td></tr>
<tr><td>Trimming a 3-day segment</td><td><code>rrd split --timeline wall</code>, <code>rrd filter</code>, <code>rrd merge</code></td><td>hour pieces cached once (12 GiB cap)</td></tr>
<tr><td>Layout</td><td><code>data_recorder.blueprint</code> (the live view's own cell layout); robot_dashboards' Monitor proposal p3 "oscilloscope"; Rerun's cursor-relative <code>VisibleTimeRange</code></td><td>a <code>run</code> tab, run/dump lanes, plots that follow the cursor (-4 min / +1 min)</td></tr>
<tr><td>Cursor on the moment</td><td><code>rerun.experimental.ViewerClient.set_time</code></td><td>-</td></tr>
<tr><td>Find</td><td><i>none existed</i></td><td><code>catalog.py</code> (stdlib): robots, timeline, events, last_fault, one robot id</td></tr>
<tr><td>Proof</td><td>Xvfb + ffmpeg x11grab</td><td><code>docs/capture_robot_view.py</code></td></tr>
</table></div>

<h2>What Rerun 0.40 did that shaped it (measured today)</h2>
<ul>
<li><b>route panics on blueprint stores.</b> <code>rrd route --recording-id</code> also renames each file's blueprint store, then panics closing the stream and drops the last chunks (a dump lost its final 3 aftermath chunks). Fix: strip the blueprint entities first; route then exits 0 and every data chunk arrives (test: <code>test_cleaned_files_route_into_one_recording_with_every_data_chunk</code>, which reproduces the panic on raw input).</li>
<li><b>One store header per input.</b> A viewer already holding the live recording kept only the first input's data. <code>rrd merge</code> after route makes it one store.</li>
<li><b>Pipes stop early; paths change the app id.</b> Read from a pipe, the viewer stopped after the first input; given a path, it loads through its catalog under a new application id, which no longer merges with live. The same file on stdin does both right.</li>
<li><b>Ingest speed.</b> A busy low-rate hour (mostly camera frames) streams in at ~30 s of data per second, from stdin or a gRPC proxy alike, so the piece nearest the cursor goes first and a 3-day idle segment is cut to hours.</li>
</ul>

<h2>Decision surface</h2>
<p><b>Done and proved:</b> catalog over 13 dumps, the low-rate log, 214 run folders (real script runs map to <code>bam-arm</code>); live+history merge checked in the viewer's state (one recording, <code>wall</code> spanning Dec 3 to now); stills and hero above from the real archive; 12 tests.</p>
<p><b>Decided for you:</b> robot id <code>bam-arm</code> for the arm on both recorders (undo: edit <code>catalog.ROBOTS</code>); sims listed as <code>sim:&lt;robot&gt;</code>; default window 1 h; <code>recording_id</code> added to the discovery doc (shows after the service's next restart; until then robot-view reads it from the proxy in ~1 s); a 2-minute real demo run recorded (<code>20261207T164816Z-robot-view-demo-obsbot-cell-brightness-cf17</code>, kind dev, deletable).</p>
<p><b>Left:</b> the mini PC source fills when Lane A's pulls land (no code change if they keep the recorder's <code>dumps/</code> + <code>lowrate/</code> layout); its live stream is not reachable from here. The live recorder re-sends its own layout when a new series appears, which replaces robot-view's until reopened.</p>
<p><b>The real arm today (added later the same day):</b> SSH pull + timer (bam-cell-provisioning <code>workstation/minipc-box-pull.*</code>),
<code>box_sessions.py</code> (parser), sessions in the catalog, <code>--today</code>, <code>--run &lt;session&gt;</code>; 24 tests on real copied
files. Decided for you: sessions land in <code>runs/</code> (the HTTP pull's layout, not a new <code>sessions/</code> folder) so the two pulls
converge; "today" is local midnight (<code>--since</code> changes it); a no-attempt session's wall clock comes from its unclump rows
(about +-1 s; the repick importer had none for it); a no-attempt session's looks are drawn with their refusal. Not covered: the box's
live stream (no joints live, only what the pull brings, 2 min behind), sessions before the backfill (<code>--since</code> to reach further),
runs other than <code>pick_loop_*_real_*</code>.</p>
<p><b>Not done on purpose:</b> no viewer of our own; <code>robot_dashboards</code> untouched (its Monitor layout is still a proposal; this uses its p3 idea through the recorder's existing layout); the service was not restarted.</p>
<p class="mute">Builder: docs/build_robot_view_report.py · captures: docs/capture_robot_view.py</p>
</main></body></html>"""
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page)
    return OUT


if __name__ == "__main__":
    print(main())
