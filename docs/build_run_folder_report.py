"""Build reports/run-folder-<date>.html: run/1's record() door, proved on a real run under the default root.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/docs/build_run_folder_report.py [--tests <pytest output file>]

Everything shown is captured live: the CLI listing, the newest run's run.json and tree, and its first rows read back by
the stock `mcap` reader.
"""

from __future__ import annotations

import argparse
import html
import json
import subprocess
import sys
from datetime import date
from pathlib import Path

from mcap.reader import make_reader

HERE = Path(__file__).resolve().parent.parent
CLI = HERE / ".venv" / "bin" / "data-recorder"


def sh(*args: str) -> str:
    done = subprocess.run(args, capture_output=True, text=True, check=True)
    return done.stdout + done.stderr


def block(text: str) -> str:
    return f"<pre>{html.escape(text.rstrip())}</pre>"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--tests", default=None, help="a file holding the pytest summary to quote")
    args = parser.parse_args()
    listing = sh(str(CLI), "runs")
    newest = json.loads(sh(str(CLI), "runs", "--json", "--limit", "1").splitlines()[0])
    run_dir = Path(newest["path"])
    tree = "\n".join(f"{p.relative_to(run_dir)}  {p.stat().st_size:,} B" for p in sorted(run_dir.rglob("*")) if p.is_file())
    with open(run_dir / "run.mcap", "rb") as handle:
        reader = make_reader(handle)
        summary = reader.get_summary()
        rows = []
        for i, (_, channel, message) in enumerate(reader.iter_messages(log_time_order=True)):
            if i >= 6:
                break
            rows.append(f"{channel.topic:22} t={message.log_time / 1e9:8.3f}s  {message.data.decode()[:110]}")
    channels = ", ".join(f"{c.topic} ({c.message_encoding})" for c in summary.channels.values())
    tests = Path(args.tests).read_text().strip().splitlines()[-1] if args.tests else "see handoff"
    page = f"""<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Run Folder Recorder</title><style>
:root{{--bg:#fbfbfa;--fg:#1d1d1b;--mute:#6b6b66;--card:#fff;--line:#e4e3df;--ok:#1f7a4d}}
@media (prefers-color-scheme:dark){{:root{{--bg:#161615;--fg:#ecebe7;--mute:#9b9a94;--card:#1f1f1d;--line:#33332f;--ok:#5fc48f}}}}
body{{background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,sans-serif;max-width:980px;margin:0 auto;padding:24px 16px}}
h1{{font-size:22px;margin:0 0 4px}} h2{{font-size:16px;margin:28px 0 8px}} .mute{{color:var(--mute)}}
pre{{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:12px;overflow-x:auto;font-size:12.5px}}
.verdict{{border-left:4px solid var(--ok);padding:8px 12px;background:var(--card)}} code{{font-size:13px}}
</style></head><body>
<h1>Run folder recorder — <code>record()</code> for run/1</h1>
<p class="mute">data_recorder · {date.today()} · contract docs/RUN_FOLDER.md</p>
<p class="verdict"><b>Every run now has one door.</b> <code>with record(name, kind=…) as run: run.log(topic, value, t=…)</code>
makes <code>&lt;root&gt;/&lt;date&gt;/&lt;run_id&gt;/</code> with <code>run.json</code> + <code>run.mcap</code>; the catalog is rebuilt from disk.
Tests: <b>{html.escape(tests)}</b></p>
<h2>1 · The catalog, from disk (<code>data-recorder runs</code>)</h2>{block(listing)}
<h2>2 · The newest run's folder</h2>{block(tree)}
<h2>3 · Its run.json (written at open with ended_utc null, rewritten at close)</h2>{block(json.dumps(json.loads((run_dir / 'run.json').read_text()), indent=2))}
<h2>4 · Read back by the stock mcap reader</h2><p class="mute">{summary.statistics.message_count} messages · channels: {html.escape(channels)}</p>{block(chr(10).join(rows))}
<h2>5 · Live while it records (<code>record(live=…)</code>, 39b1d72)</h2>
<p>The same <code>run.log()</code> also streams to a viewer, and the MCAP stays the record. No viewer code goes in the script.</p>
<ul><li><b>auto</b> (default): into the always-on data-recorder viewer (127.0.0.1:9090), as its own recording named after the run; silently file-only if the service is down.</li>
<li><b>rerun</b>: the service, or else its own loopback server that stops with the run. <b>spawn</b>: Rerun's window. <b>foxglove</b>: ws://127.0.0.1:8765. <code>ROBOT_RUNS_LIVE</code> sets it per shell.</li>
<li><b>Never blocks the robot:</b> Rerun's <code>log</code> blocks once its 100 MiB queue fills, so each live sink runs on its own thread behind a bounded drop-oldest queue. A test logs 5,000 messages into a stuck viewer in under 2 s.</li>
<li><b>Proof:</b> Rerun's own <code>rerun --save</code> gRPC receiver gets all 40 rows as <code>position_deg</code>, read back by <code>rerun rrd</code>; a raw <code>foxglove.sdk.v1</code> WebSocket client receives the JSON at the right ns timestamp. Both tests go red when their sink is broken.</li>
<li><b>Two hangs found and fixed tonight:</b>
<ol><li>Two demo runs never closed, because Rerun 0.40's <code>flush()</code> waits forever by default. Flush is now bounded at 5 s and a sink's whole close at 8 s (<code>c270e01</code>).</li>
<li>The script then hung at exit in Rerun's atexit flush. That hook is now unregistered when a sink is abandoned (<code>9caeee7</code>).</li></ol>
Both have regression tests that hang or fail on the old code. A 10 s demo against the real service closes in 2 s. The two killed demo runs will show as <i>crashed</i>, which is correct.</li>
<li><b>NOT VERIFIED IN-APP:</b> the run appearing in the service's 9090 web viewer. The pane was hidden, and headless Chrome would not connect the WASM viewer to the proxy.</li></ul>
<h2>6 · Domain split (vault note)</h2>
<p><b>P1: three boxes over one folder.</b> The recorder writes and reads, the Storage Monitor retires by kind/keep, and the Uploader copies data off the machine with its own ledger. All three read the <code>robot_msgs.data</code> intent types (Retention, Replication, RecordingPolicy) and bind to ReductStore/B2 later. Sources and sinks live inside the recorder. The uploader is not a sink, because upload has to survive offline. Five options are scored in the vault note <i>Run Data — Recorder, Storage Monitor, Uploader as Sources and Sinks — Prior Art + Domain Split (2026-11-30)</i>.</p>
<h2>7 · Decided for you</h2><ul>
<li><b>Root is <code>/archive/datasets/runs</code>, not <code>/archive/runs</code></b> — <code>/archive</code> is root-owned (needs sudo); same ZFS drive. Undo: <code>ROBOT_RUNS_ROOT=/archive/runs</code> after <code>sudo install -d -o bam -g bam /archive/runs</code>, or edit <code>DEFAULT_ROOT</code>.</li>
<li><b>JSON-encoded MCAP</b> (jsonschema per type, robot_msgs <code>_type</code> kept) via Foxglove's stock <code>mcap</code> package — Foxglove opens it, no ROS typestore. CDR would be run/2.</li>
<li><b>Crash-safe while recording:</b> the MCAP is flushed every second, so a killed process loses at most the last second. Before, an open run was a 42-byte header and a crash lost everything (found by the dashboard session). A crashed run, with no footer, reads back up to its last whole chunk. Covered by a SIGKILL test that fails with the flush off.</li>
<li><b>Shards split on ~2 GiB of message payload</b> (pre-compression), since the writer buffers chunks.</li></ul>
<h2>8 · Next</h2><ul><li>Wire producers through it (real-play, rack runs, sims) — each one is a few lines.</li><li>Uploader track (rclone to B2 behind <code>Replication</code>) when a second machine needs the data.</li>
<li>Storage monitor retention by kind: running now as its own track.</li><li>Robot Dashboard (D1 shell, D4 home, D2 runs, D3 Ctrl+K, D5 Open in Rerun): being built in its own session.</li></ul>
</body></html>"""
    out = HERE / "reports" / f"run-folder-{date.today()}.html"
    out.parent.mkdir(exist_ok=True)
    out.write_text(page)
    print(out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
