"""Build reports/observability-finish-2026-12-08.html: the handoff for "finish the observability work" (2026-12-08).

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/docs/build_observability_finish_report.py

One self-contained page (text + one inline SVG, no media files). Everything in a terminal block is captured when the page is
built, read-only: `robot-view` from the main checkout (after), yesterday's code exported to a temp folder with its own
ROBOT_VIEW_CACHE (before), the recorder's discovery doc, and `rerun rrd stats` on low-rate segments. Numbers that were measured
by the lanes and their verifiers (not re-measured here) are written as constants below and labelled as such on the page.
Nothing is restarted, nothing is sent to the box.
"""

from __future__ import annotations

import datetime as dt
import html
import json
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "reports" / "observability-finish-2026-12-08.html"
BEFORE_SHA = "1b415d6"  # yesterday's tip
AFTER_SHA = "f8c2276"  # what the services were restarted from
ROBOT_VIEW = "/home/bam/.local/bin/robot-view"
PYTHON = str(REPO / ".venv/bin/python")
RERUN = str(REPO / ".venv/bin/rerun")
DISCOVERY = Path.home() / ".cache/data-recorder/rerun.json"
LOWRATE_DIR = Path("/archive/datasets/bam_rig/recorder/lowrate")
DUMPS_DIR = Path("/archive/datasets/bam_rig/recorder/dumps")
PLAN_LOGS = Path("/archive/datasets/bam_rig/minipc/runs")
FAULT_WINDOW = ("2026-12-08T11:26", "2026-12-08T11:35")  # the same nine minutes read by both versions of the code

# WHY constants: measured by the lanes / their verifiers earlier today, on inputs this builder cannot replay (worktrees, synthetic
# runs, the box's files at that minute). Where builder and verifier differed, the verifier's number is the one kept.
LANE = {
    "looks_other": "52 of 53 refused looks read 'other'; after: 0 of 53 (of 131 looks)",
    "sessions": "19 sessions counted; after: 43, of which 24 ended at planning",
    "arm_phase": (1378, 696),  # arm.phase rows, today 00:00 -> 11:10 MST, main vs lane (verifier's own script)
    "events_total": (10320, 9537),  # all events in today's window, main vs lane
    "dump_fold": (124, 70, 54),  # dump files, folded entries, workstation copies that carry the box's reason
    "tree_rows": 3969,  # tree rows of 52 sessions -> the same number of coded events
    "tracking": (1438, 1606, 52),  # moves with a tracking record, moves, run folders swept
    "lowrate_mb": (98.95, 15.27, 18.2),  # synthetic 10 min: unbatched, 30 s tick (verifier re-ran), 10 s tick (builder only)
    "kill_loss_s": (9.3, 20),  # worst SIGKILL loss while records arrive; bound when the tap is quiet (two ticks)
    "live_joints_dark_s": (93, 151),
    "plan_no_reason": (24, 31),
    "pause_dumps": (25, 26),
    "publish_cost_us": "median about 30-35, p99 about 76-98 microseconds per call",
    "hub_mutants": (14, 16),
}


LANE_SAYS = {
    "obs-front-door": "the --now screen, truthful --today, plan logs pulled",
    "obs-catalog-dedupe": "each event once, box dump pair folded, real faults preferred, session-end fix in the tap",
    "obs-mind-feed": "tree reload on a new pin, tracking error per move, tree rows as coded events",
    "obs-recorder-small": "low-rate log batched, sim Foxglove schema names",
    "obs-wiring-fixups": "plain words for attempt failures, phase duration, ellipsis on cut text, the pinned test",
    "obs-hub-fixes": "Foxglove upload fixes, low-rate tick 10 s",
    "obs-door-docs": "LAN door rule and allow list, README and CONTRACT",
}


def sh(argv: list[str], env: dict | None = None, timeout: float = 300) -> str:
    done = subprocess.run(argv, capture_output=True, text=True, timeout=timeout, env=env)
    return (done.stdout + (done.stderr if done.returncode else "")).rstrip()


def old_code(scratch: Path):
    """Yesterday's robot-view, from an export, with its own cache folder so the shared cache is never rewritten."""
    src = scratch / "old"
    src.mkdir()
    archive = subprocess.run(["git", "-C", str(REPO), "archive", BEFORE_SHA], capture_output=True, check=True).stdout
    subprocess.run(["tar", "-x", "-C", str(src)], input=archive, check=True)
    env = {**os.environ, "PYTHONPATH": str(src / "src"), "ROBOT_VIEW_CACHE": str(scratch / "cache")}
    return lambda *args: sh([PYTHON, "-m", "data_recorder.robot_view", *args], env=env)


def esc(text: str) -> str:
    return html.escape(text, quote=False)


def term(text: str, indent: int = 16, marked: set[str] | None = None, title: str = "") -> str:
    """A terminal block that wraps long lines under their value column instead of hiding them behind a scroll bar."""
    rows = []
    for line in text.splitlines():
        cls = ' class="chg"' if marked and line in marked else ""
        rows.append(f"<div{cls}>{esc(line) or '&nbsp;'}</div>")
    head = f'<div class="termhead">{esc(title)}</div>' if title else ""
    return f'<div class="term" style="--hang:{indent}ch">{head}{"".join(rows)}</div>'


def cut_block(text: str, start: str, note: str) -> str:
    """Drop the lines from the one starting with `start` to the next blank line, leaving an explicit note in their place."""
    out, skipping = [], False
    for line in text.splitlines():
        if line.strip().startswith(start):
            skipping = True
            out.append(f"  … {note} …")
        if skipping and not line.strip():
            skipping = False
        if not skipping:
            out.append(line)
    return "\n".join(out)


def pair(before: str, after: str, indent: int, before_title: str, after_title: str) -> str:
    b, a = set(before.splitlines()), set(after.splitlines())
    return ('<div class="pair">' + term(before, indent, b - a, before_title) + term(after, indent, a - b, after_title) + "</div>")


def found(pattern: str, text: str, group: int = 1, missing: str = "not printed") -> str:
    hit = re.search(pattern, text, re.M)
    return hit.group(group) if hit else missing


def stats(path: Path) -> dict:
    text = sh([RERUN, "rrd", "stats", str(path)], timeout=600)

    def number(key: str) -> float | None:
        hit = re.search(rf"^{key} = ([\d.,\s  ]+)", text, re.M)
        return float(re.sub(r"[^\d.]", "", hit.group(1))) if hit else None
    return {"chunks": number("num_chunks"), "rows": number("num_rows"), "rows_per_chunk": number("num_rows_avg")}


def segment_start(path: Path) -> dt.datetime:
    return dt.datetime.strptime(path.stem.split("_")[1], "%Y%m%dT%H%M%SZ").replace(tzinfo=dt.timezone.utc)


def lowrate_rows(restart: dt.datetime, scratch: Path) -> tuple[list[tuple], bool]:
    """(label, file, MB, seconds, stats) for the last segment closed before the restart, any closed after it, and the open one."""
    files = sorted(LOWRATE_DIR.glob("lowrate_*.rrd"))
    open_file, closed = files[-1], files[:-1]
    before = [f for f in closed if segment_start(f) < restart]
    after = [f for f in closed if segment_start(f) >= restart]
    rows = []

    def row(label: str, path: Path, read_from: Path) -> None:
        size = read_from.stat().st_size
        seconds = read_from.stat().st_mtime - segment_start(path).timestamp()
        rows.append((label, path.name, size / 1e6, seconds, stats(read_from)))
    if before:
        row("before the restart, closed (1 row per chunk code)", before[-1], before[-1])
    for path in after[-1:]:
        row("after the restart, closed (10 s tick)", path, path)
    if segment_start(open_file) >= restart:
        copy = scratch / "open_copy.rrd"  # a still-growing file is read from a copy so the numbers belong to one instant
        shutil.copy2(open_file, copy)
        row("after the restart, STILL OPEN (a snapshot, not a closed-segment measurement)", open_file, copy)
    return rows, bool(after)


CSS = """
:root{--bg:#fbfaf7;--ink:#1d1d1b;--mute:#66655f;--card:#fff;--rule:#e3e1db;--ok:#2e7d32;--warn:#a85f00;--warnbg:#fff3dc;--accent:#2f6fde;--chg:#e7f0ff;--term:#f4f3ef}
@media (prefers-color-scheme:dark){:root{--bg:#141517;--ink:#e8e6e1;--mute:#a09e95;--card:#1b1d20;--rule:#2f3238;--ok:#7bc67f;--warn:#f0b354;--warnbg:#3a2c12;--accent:#6ea6ff;--chg:#1d2c47;--term:#101113}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.55 system-ui,sans-serif}
main{max-width:1120px;margin:0 auto;padding:24px 16px 80px}h1{font-size:25px;line-height:1.3;margin:0 0 10px}h2{margin:40px 0 8px;font-size:20px}
h3{margin:26px 0 6px;font-size:16px}.lede{font-size:17px}.mute{color:var(--mute)}code{font:13px/1.45 ui-monospace,monospace;overflow-wrap:anywhere}
.term{background:var(--term);border:1px solid var(--rule);border-radius:8px;padding:10px 12px;font:12.5px/1.5 ui-monospace,SFMono-Regular,Menlo,monospace;margin:10px 0;min-width:0}
.term div{white-space:pre-wrap;overflow-wrap:anywhere;padding-left:var(--hang);text-indent:calc(-1*var(--hang))}
.term .termhead{font:600 12px system-ui,sans-serif;color:var(--mute);padding:0 0 6px;text-indent:0;letter-spacing:.02em;text-transform:uppercase}
.term .chg{background:var(--chg);box-shadow:-12px 0 0 var(--chg),12px 0 0 var(--chg)}
.pair{display:grid;grid-template-columns:1fr 1fr;gap:12px}@media (max-width:900px){.pair{grid-template-columns:1fr}}
table{border-collapse:collapse;width:100%;font-size:14px}td,th{border-bottom:1px solid var(--rule);padding:6px 8px;text-align:left;vertical-align:top}
th{color:var(--mute);font-weight:600}td.n{font-variant-numeric:tabular-nums;white-space:nowrap}.wrap{overflow-x:auto}
mark{background:var(--chg);color:inherit;padding:0 4px;border-radius:3px;font-weight:600}
.dark{background:var(--warnbg);border-left:4px solid var(--warn);padding:8px 12px;border-radius:0 8px 8px 0;margin:12px 0}
.card{background:var(--card);border:1px solid var(--rule);border-radius:10px;padding:12px 14px;margin:12px 0}
ul{padding-left:20px;margin:6px 0}li{margin:5px 0}
svg{width:100%;height:auto;display:block}svg text{font:12px system-ui,sans-serif;fill:var(--ink)}svg .s{font-size:10.5px;fill:var(--mute)}
svg .box{fill:var(--card);stroke:var(--mute);stroke-width:1}svg .new{stroke:var(--accent);stroke-width:2.2}svg .zone{fill:none;stroke:var(--rule);stroke-width:1.2;stroke-dasharray:5 4}
svg .e{stroke:var(--mute);stroke-width:1.3;fill:none}svg .en{stroke:var(--accent);stroke-width:2.2;fill:none}
svg .ed{stroke:var(--warn);stroke-width:2.6;fill:none;stroke-dasharray:6 4}svg .eb{stroke:var(--mute);stroke-width:1.3;fill:none;stroke-dasharray:2 4}
svg .wt{fill:var(--warn);font-weight:600}svg .at{fill:var(--accent)}
"""


def node(x: int, y: int, w: int, h: int, title: str, sub: str = "", new: bool = False) -> str:
    cls = "box new" if new else "box"
    sub_text = f'<text class="s" x="{x + w / 2}" y="{y + h / 2 + 15}" text-anchor="middle">{esc(sub)}</text>' if sub else ""
    ty = y + h / 2 + (0 if sub else 4)
    return f'<rect class="{cls}" x="{x}" y="{y}" width="{w}" height="{h}" rx="7"/><text x="{x + w / 2}" y="{ty}" text-anchor="middle">{esc(title)}</text>{sub_text}'


def diagram() -> str:
    """The data path as it runs now. Blue = a hop or part that changed today; amber = the one hop that goes dark during a pick."""
    dark_lo, dark_hi = LANE["live_joints_dark_s"]
    parts = [
        '<svg viewBox="0 0 1080 470" role="img" aria-label="data path from the pick program on the box to Rerun, Foxglove and robot-view">',
        '<defs><marker id="a" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0 0 10 5 0 10z" fill="context-stroke"/></marker></defs>',
        '<rect class="zone" x="10" y="28" width="330" height="372" rx="10"/><text class="s" x="20" y="22">the box: mini PC at the arm (192.168.1.67) - nothing here changed today</text>',
        '<rect class="zone" x="440" y="28" width="630" height="372" rx="10"/><text class="s" x="450" y="22">this workstation - both services restarted 12:40 MST from today\'s code</text>',
        node(30, 50, 150, 46, "pick program", "arm container"),
        node(200, 50, 130, 46, "run folders", "sessions, plan logs"),
        node(30, 170, 150, 46, "joints.json", "7 boards, live"),
        node(30, 300, 150, 52, "box recorder :8077", "status page, ring, files"),
        node(470, 50, 170, 46, "pulled copy", "/archive/…/minipc", True),
        node(470, 166, 170, 52, "workstation recorder", "data-recorder.service", True),
        node(470, 320, 170, 46, "mind feed", "tree steps, tracking error", True),
        node(880, 50, 170, 46, "robot-view", "--now, --today, --find", True),
        node(880, 136, 170, 46, "low-rate log + dumps", "10 s chunks", True),
        node(880, 222, 170, 40, "Rerun live :9877"),
        node(880, 300, 170, 46, "Foxglove :8765", "schema names match file", True),
        # box, inside
        '<path class="ed" d="M105 96 V168" marker-end="url(#a)"/>',
        f'<text class="wt" x="114" y="128">dark {dark_lo}–{dark_hi} s</text><text class="wt" x="114" y="143">in each pick session</text>',
        '<path class="e" d="M180 73 H198" marker-end="url(#a)"/>',
        '<path class="e" d="M105 216 V298" marker-end="url(#a)"/>',
        # box -> workstation
        '<path class="en" d="M330 73 H468" marker-end="url(#a)"/><text class="at" x="346" y="65">pull, every 2 min</text><text class="s" x="346" y="89">now brings plan logs</text>',
        '<path class="en" d="M180 190 H468" marker-end="url(#a)"/><text class="at" x="300" y="182">SSH tap</text><text class="s" x="300" y="205">session end counted once</text>',
        '<path class="en" d="M180 314 C300 314 330 208 468 208" marker-end="url(#a)"/><text class="at" x="336" y="284">LAN door :47801</text><text class="s" x="336" y="299">coded events only,</text><text class="s" x="336" y="313">from the box only</text>',
        '<path class="eb" d="M180 343 H468" marker-end="url(#a)"/><text class="s" x="200" y="360">look frame: built, but the box serves</text><text class="s" x="200" y="374">no looks/ files (blocked)</text>',
        # workstation, inside
        '<path class="en" d="M555 320 V220" marker-end="url(#a)"/><text class="s" x="563" y="274">local door :47800</text>',
        '<path class="en" d="M640 73 H878" marker-end="url(#a)"/>',
        '<path class="en" d="M640 180 C760 180 760 159 878 159" marker-end="url(#a)"/>',
        '<path class="e" d="M640 194 C760 194 760 242 878 242" marker-end="url(#a)"/>',
        '<path class="en" d="M640 208 C740 208 760 323 878 323" marker-end="url(#a)"/>',
        '<path class="e" d="M965 136 V98" marker-end="url(#a)"/><text class="s" x="973" y="121">catalog</text>',
        # legend
        '<path class="en" d="M20 432 H70"/><text x="78" y="436">changed today (code on main, service restarted)</text>',
        '<path class="ed" d="M380 432 H430"/><text x="438" y="436">still dark during a pick (fix waits on the box)</text>',
        '<path class="e" d="M730 432 H780"/><text x="788" y="436">unchanged</text>',
        '<path class="eb" d="M880 432 H930"/><text x="938" y="436">built, not served</text>',
        '<text class="s" x="20" y="460">A block diagram of who sends what to whom: positions carry no physical meaning beyond left = source, right = where you read it.</text>',
        "</svg>",
    ]
    return "".join(parts)


def main() -> Path:
    now_text = sh([ROBOT_VIEW, "bam-arm", "--now"])
    today_new = sh([ROBOT_VIEW, "bam-arm", "--today"])
    fault_new = sh([ROBOT_VIEW, "bam-arm", "--last-fault", "--find"])
    window_new = sh([ROBOT_VIEW, "bam-arm", "--between", *FAULT_WINDOW, "--find"])
    with tempfile.TemporaryDirectory(prefix="obs-finish-") as tmp:
        scratch = Path(tmp)
        old = old_code(scratch)
        today_old = old("bam-arm", "--today")
        fault_old = old("bam-arm", "--last-fault", "--find")
        window_old = old("bam-arm", "--between", *FAULT_WINDOW, "--find")
        restart_text = sh(["systemctl", "--user", "show", "data-recorder.service", "-p", "ActiveEnterTimestamp", "--value"])
        # systemd prints local time with a zone name strptime may not know ("MST"): read the clock part as local time
        restart = dt.datetime.strptime(" ".join(restart_text.split()[1:3]), "%Y-%m-%d %H:%M:%S").astimezone()
        mind_restart = sh(["systemctl", "--user", "show", "data-recorder-mind.service", "-p", "ActiveEnterTimestamp", "--value"])
        active = sh(["systemctl", "--user", "is-active", "data-recorder.service", "data-recorder-mind.service"]).split()
        segments, has_closed_after = lowrate_rows(restart, scratch)
    doors = json.loads(DISCOVERY.read_text()).get("doors", [])
    doors_age = dt.datetime.now().timestamp() - DISCOVERY.stat().st_mtime
    merges = [line.split(" ", 1) for line in sh(["git", "-C", str(REPO), "log", "--merges", "--format=%h %s", f"{BEFORE_SHA}..{AFTER_SHA}"]).splitlines()]
    commits = sh(["git", "-C", str(REPO), "rev-list", "--count", f"{BEFORE_SHA}..{AFTER_SHA}"])
    shortstat = sh(["git", "-C", str(REPO), "diff", "--shortstat", BEFORE_SHA, AFTER_SHA]).strip()
    dumps_gib = int(sh(["du", "-sb", str(DUMPS_DIR)]).split()[0]) / 2**30
    plan_logs = sum(1 for p in PLAN_LOGS.iterdir() if "_plan_" in p.name)
    built = dt.datetime.now().astimezone().strftime("%H:%M %Z")

    # --today, trimmed to what changed
    unchanged = "Control loop block: identical before and after, cut here"
    today_pair = pair(cut_block(today_old, "Control loop", unchanged), cut_block(today_new, "Control loop", unchanged), 16,
                      f"before · yesterday's code ({BEFORE_SHA}) on today's data", f"after · main ({AFTER_SHA})")
    numbers = [
        ("Sessions counted today", found(r"Today\s+(\d+) sessions", today_old), found(r"Today\s+(\d+) sessions", today_new)),
        ("of them, ended at planning (no pick tried, nothing admissible)", "not counted at all", found(r"^\s+(\d+)\s+ended at planning", today_new)),
        ("Sessions that ended without trying a pick", found(r"(\d+ of \d+ sessions \(\d+ %\)) ended without", today_old),
         found(r"(\d+ of \d+ sessions \(\d+ %\)) ended without", today_new)),
        ("Refused looks labelled only 'other' [OTHER]", found(r"^\s+(\d+)\s+other\s+\[OTHER\]", today_old, missing="0") + " of " +
         found(r"Why looks found nothing to pick \((\d+) of", today_old), found(r"^\s+(\d+)\s+other\s+\[OTHER\]", today_new, missing="0") + " of " +
         found(r"Why looks found nothing to pick \((\d+) of", today_new)),
        ("Looks read in total", "not printed", found(r"Why looks found nothing to pick \(\d+ of (\d+) looks", today_new)),
        ("Sessions stopped by an operator PAUSE", "shown as 'complete' (" + found(r"^\s+(\d+)\s+complete", today_old, missing="0") + ")",
         "named 'held by PAUSE before the first cycle' (" + found(r"^\s+(\d+)\s+held by PAUSE", today_new, missing="0") + ")"),
        ("Exit codes line", found(r"exit codes: (.*)$", today_old), found(r"exit codes: (.*)$", today_new)),
    ]
    number_rows = "".join(f"<tr><td>{esc(n)}</td><td>{esc(b)}</td><td><mark>{esc(a)}</mark></td></tr>" for n, b, a in numbers)

    # --last-fault, the head of each
    head = 12
    fault_pair = pair("\n".join(fault_old.splitlines()[:head]) + "\n  … rest cut …", "\n".join(fault_new.splitlines()[:head]) + "\n  … rest cut …", 4,
                      f"before · {BEFORE_SHA}", f"after · {AFTER_SHA}")
    moments = lambda text: found(r"moments \((\d+)\)", text)  # noqa: E731
    phase_rows = lambda text: str(sum(1 for line in text.splitlines() if "[arm.phase]" in line or "arm.phase" in line.split("  ")[-1][:40]))  # noqa: E731
    dump_rows = lambda text: str(sum(1 for line in text.splitlines() if line.startswith("  dump ")))  # noqa: E731

    door_rows = "".join(
        f"<tr><td class='n'>{esc(str(d.get('host')))}:{d.get('port')}</td><td>{'coded events only' if d.get('coded_events_only') else 'every stream (loopback)'}</td>"
        f"<td>{esc(', '.join(d.get('allow') or []) or 'anyone on that address')}</td><td class='n'>{d.get('datagrams')}</td>"
        f"<td class='n'>{d.get('refused')}</td><td class='n'>{d.get('refused_sender')}</td><td class='n'>{d.get('dropped')}</td></tr>" for d in doors)
    lan = next((d for d in doors if d.get("port") == 47801), {})

    def fmt(value: float | None, digits: int = 0) -> str:
        return "not read" if value is None else f"{value:,.{digits}f}"
    segment_rows = "".join(
        f"<tr><td>{esc(label)}</td><td><code>{esc(name)}</code></td><td class='n'>{size:.1f} MB</td><td class='n'>{seconds / 60:.1f} min</td>"
        f"<td class='n'>{size / (seconds / 60):.1f} MB/min</td><td class='n'>{fmt(st['rows'])}</td><td class='n'>{fmt(st['chunks'])}</td>"
        f"<td class='n'><mark>{fmt(st['rows_per_chunk'], 2)}</mark></td></tr>" for label, name, size, seconds, st in segments)
    closed_note = ("" if has_closed_after else
                   "<p class='dark'><b>Closed-segment size after the restart: not yet measured on the real recorder.</b> No low-rate segment has "
                   "closed since 12:40 (they close on the hour's :30 mark or at a restart). The still-open file is shown as a snapshot only: its "
                   "first minutes carry the one-time layout rows, and the arm was idle, so its MB/min is not the before/after size number.</p>")

    undo_rows = "".join(
        f"<tr><td>Landed lane <code>{esc(subject.replace('Merge branch ', '').strip(chr(39)))}</code>: {esc(LANE_SAYS.get(subject.split('/')[-1].strip(chr(39)), ''))}</td><td><code>git -C /home/bam/data_recorder revert -m 1 {esc(sha)}</code></td></tr>"
        for sha, subject in merges)

    a_phase, e_total, fold, track, low, kill = LANE["arm_phase"], LANE["events_total"], LANE["dump_fold"], LANE["tracking"], LANE["lowrate_mb"], LANE["kill_loss_s"]
    page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="color-scheme" content="light dark"><title>Observability finish · 2026-12-08</title><style>{CSS}</style></head><body><main>
<h1>"Why isn't the robot doing anything useful right now?" now has a one-screen, sourced answer, and today's history reads true</h1>
<p class="lede"><b>Landed on <code>data_recorder</code> <code>main</code> @ <code>{AFTER_SHA}</code>, pushed; both workstation services
restarted at 12:40 MST from it and {esc(" and ".join(active) if len(set(active)) > 1 else active[0] if active else "state not read")}.</b>
Nothing went to the rig: the arm's live joints still go dark for {LANE["live_joints_dark_s"][0]}–{LANE["live_joints_dark_s"][1]} s in each pick
session until the box owner pushes the branch prepared for it.</p>
<p class="mute">{commits} commits, {len(merges)} lane merges ({esc(shortstat)}), {BEFORE_SHA} → {AFTER_SHA}. Two waves of lanes; every lane
was re-run by a second agent, and where the two disagreed this page uses the second agent's number. Page built {built} from live data,
read-only.</p>

{term(now_text, 16, title="robot-view bam-arm --now · the real arm, captured when this page was built")}
<p class="mute">What the screen does (new today): <b>STATE</b> (what the arm is doing) is kept apart from <b>HEALTH</b> (is the equipment
answering); every line ends with where the fact came from and how old it is; a fact past its age limit is marked STALE; a fact the
box does not send reads "not reported by the box" instead of a guess. Text the box wrote itself (a phase, a refusal) is printed
uncut.</p>

<h2>What changed, before and after</h2>

<h3>1 · The day's summary (<code>--today</code>) tells the truth about idle sessions</h3>
<p>Same data, same minute, yesterday's code against today's. Yesterday's code did not count a session that ended at planning
(the look found nothing it was allowed to plan a pick for), filed nearly every refused look under "other", and called a session
an operator paused "complete".</p>
<div class="wrap"><table><tr><th>Number on the screen</th><th>before ({BEFORE_SHA})</th><th>after ({AFTER_SHA})</th></tr>{number_rows}</table></div>
<p class="mute">These are this build's live numbers. When the lane was checked earlier today the same change read:
{esc(LANE["looks_other"])}; {esc(LANE["sessions"])}. The rows under "How the sessions ended" now add up to the headline count.
Tinted lines below are the ones that differ.</p>
{today_pair}

<h3>2 · "The last fault" finds a real fault, and a box dump is listed once</h3>
<p>Before, the newest dump of any kind won, so <code>--last-fault</code> opened on a routine box dump. Now a dump caused by a real
fault (a coded error) is preferred over an "arm stopped" hold, the header says when the box itself wrote it, and the box's
copy and the workstation's copy of one dump are one row ("box ring + workstation ring") that still loads both files.</p>
{fault_pair}
<div class="wrap"><table><tr><th>Same nine minutes ({FAULT_WINDOW[0][-5:]}–{FAULT_WINDOW[1][-5:]} MST today), <code>--between … --find</code></th><th>before</th><th>after</th></tr>
<tr><td>Events ("moments") listed</td><td class="n">{moments(window_old)}</td><td class="n"><mark>{moments(window_new)}</mark></td></tr>
<tr><td>Dump rows listed</td><td class="n">{dump_rows(window_old)}</td><td class="n"><mark>{dump_rows(window_new)}</mark></td></tr>
<tr><td>Arm phase rows [arm.phase], today 00:00–11:10 <span class="mute">(lane verifier's count)</span></td><td class="n">{a_phase[0]}</td><td class="n"><mark>{a_phase[1]}</mark></td></tr>
<tr><td>All events, same window <span class="mute">(lane verifier's count)</span></td><td class="n">{e_total[0]:,}</td><td class="n"><mark>{e_total[1]:,}</mark></td></tr>
<tr><td>Dump files in the archive → entries listed <span class="mute">(lane verifier's count)</span></td><td class="n">{fold[0]}</td><td class="n"><mark>{fold[1]}</mark> ({fold[2]} are pairs)</td></tr>
</table></div>
<p class="mute">Why events were doubled: each arm phase arrived twice, once relayed by the workstation's SSH tap and once from the
box recorder's own log. The relayed twin is now dropped when the box's own row exists; a lone relay is kept. The tap also stopped
missing session ends when a new session reused a number [box_tap session.end].</p>

<h3>3 · The live "Mind" view follows the tree the arm is actually running</h3>
<ul>
<li>The mind feed (the small service that turns the box's behaviour-tree log into live lanes) re-reads the tree description when
the release pin changes. It had been drawing the tree of pin <code>next69</code>; it now resolves <code>next88</code>.</li>
<li>New series and view: <b>tracking error per move</b> (how far the arm was from its commanded path, per move of a cycle).
On today's {track[2]} run folders {track[0]:,} of {track[1]:,} moves carry a tracking record.</li>
<li>Tree rows now arrive as coded events: {LANE["tree_rows"]:,} rows → {LANE["tree_rows"]:,} events, one each, without triggering a
ring dump per failed node.</li>
<li><b>Overhead look frame in the live view: built, blocked.</b> The box's file server (:8077) serves no <code>looks/</code> files, so
the picture the robot decided on does not appear yet.</li>
</ul>
<p class="dark"><b>No picture of the live view on this page.</b> The tracking-error plots fill only when the arm finishes a pick cycle,
and none finished after the 12:40 restart: the capture above reads "{esc(found(r"Last 10 min\s+(.*?)\s{2}\(", now_text, missing="no attempts"))}".
An empty plot would prove nothing, so the headless capture (<code>docs/capture_live_tabs.py</code>) was not run.</p>

<h3>4 · The always-on low-rate log is written in 10-second chunks</h3>
<p>The low-rate log (2 Hz of everything, kept for history) wrote one row per chunk, which is mostly overhead. It now writes about
ten seconds of rows per chunk [<code>LOWRATE_FLUSH_S = 10.0</code> in <code>sinks.py</code>]. Measured on the same synthetic ten minutes:
<b>{low[0]} MB → about {low[2]} MB (about 5.5× smaller, the lane's figure)</b>; with a 30 s tick the second agent re-measured {low[1]} MB,
and 10 s was chosen because a hard kill loses less. Worst measured loss on SIGKILL: {kill[0]} s while records keep arriving, up to
{kill[1]} s when the tap has gone quiet.</p>
<div class="wrap"><table><tr><th>Real recorder, this build</th><th>segment</th><th>size</th><th>span</th><th>rate</th><th>rows</th><th>chunks</th><th>rows per chunk</th></tr>{segment_rows}</table></div>
{closed_note}

<h3>5 · The LAN door only takes coded events from the box</h3>
<p>The recorder's UDP door on the LAN (:47801), which the box uses to say "I just wrote a dump", used to accept any stream from
anyone. It now accepts coded events only, and only from the addresses listed in <code>rigs/bam_arm.toml</code>. This is a tidy door,
not authentication: a forged event from that address can still write a moment into history and ask for a ring dump.</p>
<div class="wrap"><table><tr><th>door</th><th>takes</th><th>from</th><th>datagrams</th><th>refused</th><th>refused sender</th><th>dropped</th></tr>{door_rows}</table></div>
<p class="mute">Read from <code>~/.cache/data-recorder/rerun.json</code> [doors], written {doors_age:.0f} s before this build.
{"The LAN door has seen " + str(lan.get("datagrams")) + " datagrams since the restart, so the allow list has not yet met a real box dump." if lan else "LAN door entry not found."}</p>

<h3>6 · Smaller fixes that landed with it</h3>
<ul>
<li>Attempt failures in plain words (the box's code in brackets), unknown codes printed verbatim; a phase's "for N s" never borrowed
from an older identical phase; cut text ends with an explicit ellipsis; a test that could not fail is now pinned (it goes red
under mutation).</li>
<li>Foxglove upload path (never yet run against the real service): no duplicate event after a server error, a run is dated from its
first record's clock, a one-frame low-rate chunk is uploaded, staged rows expire, an event's key no longer changes when its wording
does, a chunk still being written is skipped. {LANE["hub_mutants"][0]} of {LANE["hub_mutants"][1]} deliberate breakages were caught by the tests.</li>
<li>The sim's live Foxglove topics are advertised under the same schema names the recorded file carries.</li>
<li><code>README.md</code> and <code>docs/CONTRACT.md</code> describe <code>--now</code>, the dedupe rules, real faults, low-rate batching and the door rule.</li>
<li>The 2-minute pull now also brings the box's plan logs: {plan_logs} are in the pulled copy at this build.</li>
</ul>

<h2>The data path, and where it is still dark</h2>
<div class="card">{diagram()}</div>
<p class="dark"><b>The one dark hop.</b> While the pick program runs, it does not write the live joints file, so joints and boards go
stale for {LANE["live_joints_dark_s"][0]}–{LANE["live_joints_dark_s"][1]} s in each pick session, exactly when you most want to watch. The fix is
written and tested off-rig (the pick publishes joints every tick; measured cost on the workstation {esc(LANE["publish_cost_us"])};
switch <code>BAM_PICK_LIVE_JOINTS=0</code>) and waits on the box owner's next push.</p>

<h2>Decision surface</h2>

<h3>Done and proved</h3>
<ul>
<li><b><code>robot-view bam-arm --now</code></b> answers on the real arm (hero above): STATE apart from HEALTH, source and age on every line.</li>
<li><b><code>--today</code> is truthful</b>: table and side-by-side above, yesterday's code against today's on the same data.</li>
<li><b>History shows each event once; <code>--last-fault</code> prefers real faults</b>: capture above plus the verifier's counts.</li>
<li><b>Mind feed</b>: tree reload on pin change, tracking error per move, tree rows as coded events. Proved by tests and an offline replay of
a real session; the live tabs were not looked at (see Not verified).</li>
<li><b>Low-rate log batched</b>: synthetic size and kill loss measured; rows per chunk on the real recorder rose from
{fmt(segments[0][4]["rows_per_chunk"], 2) if segments else "not read"} to {fmt(segments[-1][4]["rows_per_chunk"], 2) if len(segments) > 1 else "not read"} in the first open segment.</li>
<li><b>LAN door</b>: the running recorder reports <code>coded_events_only</code> true and allow <code>{esc(json.dumps(lan.get("allow")))}</code>.</li>
<li><b>Services</b>: <code>data-recorder.service</code> active since {esc(restart_text)}; <code>data-recorder-mind.service</code> since {esc(mind_restart)}.</li>
</ul>

<h3>Decided for you</h3>
<div class="wrap"><table><tr><th>Call taken</th><th>Undo (run it yourself)</th></tr>
{undo_rows}
<tr><td>Low-rate tick 10 s (not 30 s): about 3 MB more per synthetic 10 min, a hard kill loses at most 20 s instead of 60 s</td><td>edit <code>LOWRATE_FLUSH_S</code> in <code>src/data_recorder/sinks.py</code>, then restart the recorder</td></tr>
<tr><td>LAN door allow list is the box's one address, <code>192.168.1.67</code></td><td>edit <code>allow</code> in <code>rigs/bam_arm.toml</code>, then restart the recorder</td></tr>
<tr><td>Both workstation services restarted at 12:40 MST from <code>{AFTER_SHA}</code> (a new low-rate segment started then)</td><td>after any revert: <code>systemctl --user restart data-recorder.service data-recorder-mind.service</code></td></tr>
<tr><td>A dump caused by a coded jitter report [control.jitter] counts as a real fault, so it can outrank a stop in <code>--last-fault</code></td><td>add the code to <code>NOT_A_FAULT_CODES</code> in <code>src/data_recorder/catalog.py</code></td></tr>
<tr><td>Two branches prepared for the box, not pushed to it: <code>origin/claude/pick-live-joints</code> (bam_ws) and <code>claude/recorder-truth</code> @ <code>1ffd2c7</code></td><td>nothing to undo: neither is merged, pinned or on the rig</td></tr>
</table></div>

<h3>Left</h3>
<ul>
<li><b>Live joints during a pick</b> (waits on the box owner session "Robot pick rate optimization"): <code>bam_ws</code>
<code>origin/claude/pick-live-joints</code> = <code>pin/next87</code> + <code>c861a50fb</code> + <code>4a400e8d4</code>.</li>
<li><b>Box recorder truth</b> (waits on the same push): clone <code>/archive/datasets/worktrees/provisioning-recorder-truth</code>, branch
<code>claude/recorder-truth</code> @ <code>1ffd2c7</code>: true refusal reasons; no ring dump when an operator presses PAUSE (a replay of today's index
drops {LANE["pause_dumps"][0]} of {LANE["pause_dumps"][1]} "arm stopped" dumps); a missed attempt logged at WARN; the heartbeat gains the pin name,
bus voltage and the time of the last look.</li>
<li><b>Overhead look frame in the live view</b> (blocked): waits on the box serving <code>looks/</code>.</li>
<li><b>Plan-only sessions with no reason</b> (blocked on the box): {LANE["plan_no_reason"][0]} of {LANE["plan_no_reason"][1]} plan logs print no refusal
line, so those sessions read "the box stated no reason".</li>
<li><b>Commanded vs actual, per tick</b> (next): needs the live-joints branch on the box, then a small change in <code>taps.py</code>.</li>
<li><b>Scan of the trajectory controller's log after each session</b> (next): not built.</li>
<li><b><code>--find --json</code> consumers</b> (next): a box dump pair is now one item carrying both file paths; any script that
counted two must be told.</li>
</ul>

<h3>Needs you</h3>
<ul>
<li><b>A Foxglove API key or device token</b>, only if you want uploads or remote access. Nothing has ever been uploaded.
Recommendation: leave it off until the box branches land, so the first upload carries clean events.</li>
<li><b>Pruning the workstation's dump folder.</b> It holds {dumps_gib:.1f} GiB of a 20 GiB ceiling at this build (8.1 GiB when measured earlier
today, then estimated at about 4 days of room at today's rate). Much of today's growth is "arm stopped" dumps, which stop once the box
branch lands. Deleting data is your call. Recommendation: land the box branch first, then prune dumps older than a week.</li>
<li><b>The box's own run folders</b> (box disk as printed by <code>--today</code>: {esc(found(r"Box disk\s+(.*)$", today_new))}). Same: your call.</li>
</ul>

<h3>Not verified</h3>
<ul>
<li><b>Nothing on the rig.</b> Both box branches are proved off-rig only; the live-joints cost is measured on the workstation, not the box CPU or a powered session.</li>
<li><b>The LAN door's allow list has not met a real box dump since the restart</b> ({lan.get("datagrams", "?")} datagrams, refused sender {lan.get("refused_sender", "?")}).
After the next box dump, <code>doors[].refused_sender</code> in <code>~/.cache/data-recorder/rerun.json</code> must stay 0; if it rises, the box sends from another address.</li>
<li><b>Foxglove against the real service</b>: every upload fix is proved on a mock; the event-listing call's parameters come from the docs only.</li>
<li><b>Low-rate size on the real recorder</b>: no closed segment since the restart yet. The 10 s tick's {low[2]} MB and the kill-loss table were measured by the building agent and not re-measured by the second.</li>
<li><b>The live Rerun tabs</b> were not opened after the restart, so the new tracking plots and the stage-lane wording are unseen.</li>
<li><b>Proven by test only, not on real data</b>: the "older than the pull window" wording for old plan logs (0 such rows today); the
arm-log fallback for a phase's duration; the wording for a non-404 answer from the box's file server; fetching look frames over SSH (never run against the box); that a sim's relative clock is never used as a date.</li>
<li><b>Whole test suite</b>: the second agents ran the test files of the touched modules one at a time; this page carries no single whole-suite run at <code>{AFTER_SHA}</code>.</li>
</ul>

<h3>Deliberately not done</h3>
<ul>
<li>No push to the box, no pin change, no arm image rebuild: the rig belongs to the pick-rate session.</li>
<li>No Foxglove upload and no key created: needs your credential.</li>
<li>No data deleted (dumps, run folders, already-doubled events in old files).</li>
<li>No viewer of our own: Rerun and Foxglove stay stock.</li>
<li>No headless capture of the live tabs for this page: the plots it was meant to show were empty (above).</li>
</ul>
<p class="mute">Builder: <code>docs/build_observability_finish_report.py</code> · lane reports: this session's task outputs (wave 1, wave 2, scouts).</p>
</main></body></html>"""
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page)
    return OUT


if __name__ == "__main__":
    out = main()
    print(out, f"{out.stat().st_size / 1024:.0f} KB")
