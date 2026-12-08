"""Pull the arm mini PC's real sessions and its arm container's log over the box's host-OS SSH, read-only, into the archive.

    python -m data_recorder.box_pull                                  # what the user timer runs every 2 min
    python -m data_recorder.box_pull --since "2026-12-07T00:00" -v    # backfill from a moment (local time)

What lands in `--dest` (default /archive/datasets/bam_rig/minipc), the layout `data-recorder pull` (remote_pull.py, HTTP) uses
for the same files, so the catalog reads one tree whichever pull filled it:

    runs/<session>/          every real session's files <= SMALL_BYTES (attempts.jsonl, summary.json, session.json, pick_loop.json,
                             the *_timeline.npz, looks/*.jpg|json, unclump.json); a session WITH attempts also gets its big files
                             (hover/*.npz, a long attempts.jsonl, profile.trace.json) - never looks/*.npz depth or profile/ raw spans
    runs/<session>.log       the session's own log
    runs/<plan run>.log      the small log (~4 KB) of a plan-only run: a session that ended "nothing admissible to plan" made no
                             folder, and this log is the only file that may say why (`... - REFUSED BELT_RESIDUAL: ...`). Its
                             folder (an 11 MB profile trace) is never pulled.
    arm_log/arm_<UTC day>.log   `balena-engine logs --timestamps` of the arm container: one line per session phase
                                ("session N: planning / seed / hand-over hold -> pick / rc 1 (<folder>)")
    box_status.json          the box's clock, its data partition's free and total bytes, this pull's counts, errors, last_ok
    .box_pull_state.json     this pull's own cursor: the container log's last timestamp, each session's state

WHY SSH (2026-12-07): the on-box recorder that serves these files over HTTP (release service `recorder`, :8077) could not be
deployed - the arm holds the update lock and the box's owner sessions were offline - while ~410 of 443 sessions that day
ended with 0 attempts, every look NOTHING ADMISSIBLE, and nobody could see it without SSH and grep. The host OS's SSH (port
22222, the key bin/push-local uses) was already open.

Read-only on the box, by construction: the only remote commands are `date`, `df`, `ls`, `cat` of nothing, `balena-engine ps`
/ `logs`, and rsync as the SENDER (`--rsync-path` = `nice -n 19 ionice -c3 rsync`: lowest CPU priority, idle I/O class, so the
arm's loop never waits on it). Nothing on the box is written or deleted; the arm container is never exec'ed into, only its
volume is read from the host (`/var/lib/docker/volumes/1_arm-data/_data` = the container's /data; its /home/bam/bam_rig_runs
is `root/home/bam/bam_rig_runs` there). `--bwlimit` caps the copy (default 4 MB/s).

Idempotent and resumable: rsync skips a file at the same size and mtime and keeps a cut copy in `.rsync-partial/`; a session is
re-synced every pull until it is final (its summary.json is here and the container log says its rc, or it is older than
FINAL_AFTER_S); concurrent pulls exclude each other with a lock.

Redundant once the on-box recorder runs: `data-recorder pull` (minipc-recorder-pull.timer) then fills the same runs/<session>/
paths (attempts.jsonl, summary.json, pick_loop.json, board_timeline.npz, unclump.json, <session>.log) with the same mtimes, so rsync
skips them; this pull still adds the arm container log and the files the box recorder does not serve (session.json, the joint
timelines, the looks) that `robot-view --run` needs. Retire it with `systemctl --user disable --now minipc-box-pull.timer`.
"""

from __future__ import annotations

import argparse
import contextlib
import fcntl
import json
import os
import re
import shlex
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

HOST = os.environ.get("MINIPC_HOST", "192.168.1.67")
SSH_KEY = os.environ.get("CELL_SSH_KEY", "/home/bam/.ssh/id_ed25519_cell")
SSH_OPTIONS = ["-o", "StrictHostKeyChecking=no", "-o", "UserKnownHostsFile=/dev/null", "-o", "BatchMode=yes", "-o", "LogLevel=ERROR",
               "-o", "ConnectTimeout=10", "-o", "ServerAliveInterval=15", "-i", SSH_KEY, "-p", "22222"]
ARM_VOLUME = "/var/lib/docker/volumes/1_arm-data/_data"  # the arm container's /data
BOX_RUNS = ARM_VOLUME + "/root/home/bam/bam_rig_runs"   # the container's /home/bam/bam_rig_runs
BOX_DATA = "/mnt/data"                                   # the box's data partition (runs, images, volumes)
ARM_CONTAINER = "arm_1_"                                 # balena names it <service>_<serviceId>_<releaseId>_<commit>
DEST = Path("/archive/datasets/bam_rig/minipc")
SESSION = re.compile(r"^(?P<name>pick_loop_[a-z0-9_]*_real_(?P<stamp>\d{8}T\d{6}Z))(?P<log>\.log)?$")
# WHY the .log only (2026-12-08): 24 of 43 sessions that day ended at planning; each leaves this log and a folder whose one
# file is an ~11 MB profile trace nobody reads for "why".
PLAN_LOG = re.compile(r"^pick_loop_[a-z0-9_]*_plan_(?P<stamp>\d{8}T\d{6}Z)\.log$")
PLAN_LOG_SETTLED_S = 600.0  # a plan-only run lasts about a minute: past this its log is whole and is not asked for again
SMALL_BYTES = 1_500_000  # WHY 1.5 MB: keeps session.json (0.2-1.6 MB) and every timeline; drops each look's 2.6 MB depth npz
NEVER = ("profile/", "looks/*.npz", ".rsync-partial/")  # raw span dumps (profile.trace.json holds them merged), look depth
FINAL_AFTER_S = 2 * 3600.0
DEFAULT_SINCE_S = 24 * 3600.0
BWLIMIT_KBPS = 4000
NICE = "nice -n 19 ionice -c3"


@dataclass
class Box:
    """Read-only commands on the box's host OS. `runner` is subprocess.run (a fake in tests)."""

    host: str = HOST
    runner: Callable[..., Any] = subprocess.run

    @property
    def ssh(self) -> list[str]:
        return ["ssh", *SSH_OPTIONS, f"root@{self.host}"]

    def run(self, command: str, timeout: float = 120.0) -> str:
        done = self.runner([*self.ssh, command], capture_output=True, timeout=timeout)
        if done.returncode != 0:
            raise OSError(f"ssh {self.host} exit {done.returncode}: {_text(done.stderr)[-300:]}")
        return _text(done.stdout)

    def rsync(self, names: list[str], dest: Path, *, max_size: int | None, bwlimit_kbps: int, timeout: float = 3600.0) -> list[str]:
        """rsync `names` (session folders `<n>/` and logs `<n>.log`, relative to BOX_RUNS) into `dest`; the paths it copied."""
        if not names:
            return []
        argv = ["rsync", "-rt", "--files-from=-", "--modify-window=1", "--partial-dir=.rsync-partial", "--timeout=120",
                f"--bwlimit={int(bwlimit_kbps)}", "--out-format=%n", f"--rsync-path={NICE} rsync",
                "-e", shlex.join(["ssh", *SSH_OPTIONS]), *[f"--exclude={pattern}" for pattern in NEVER]]
        if max_size is not None:
            argv.append(f"--max-size={int(max_size)}")
        argv += [f"root@{self.host}:{BOX_RUNS}/", str(dest) + "/"]
        dest.mkdir(parents=True, exist_ok=True)
        done = self.runner(argv, input="\n".join(names).encode() + b"\n", capture_output=True, timeout=timeout)
        # 23/24: some files vanished or could not be read mid-copy (a session still writing): the next pull completes them
        if done.returncode not in (0, 23, 24):
            raise OSError(f"rsync exit {done.returncode}: {_text(done.stderr)[-300:]}")
        return [line for line in _text(done.stdout).splitlines() if line and not line.endswith("/")]


def _text(data: bytes | str | None) -> str:
    return data.decode(errors="replace") if isinstance(data, bytes) else (data or "")


# ── one survey: the box's clock, its disk, the session names, the arm container's new log lines ─────────────────────


@dataclass
class Survey:
    box_time: float
    free_bytes: int | None
    size_bytes: int | None
    names: list[str]
    log_lines: list[str]
    plan_logs: list[str] = field(default_factory=list)  # plan-only runs' logs (PLAN_LOG), by name


def survey(box: Box, log_since: float) -> Survey:
    """One SSH round trip. `ls` (BusyBox: no find -newer) of the runs folder, filtered here by the name's UTC stamp."""
    mark = "@@BOX_PULL@@"
    command = "; ".join([
        "date +%s",
        f"echo {mark}", f"df -B1 {BOX_DATA} | tail -1",
        f"echo {mark}", f"{NICE} ls -1 {BOX_RUNS}",
        f"echo {mark}",
        f"C=$(balena-engine ps -q --filter name={ARM_CONTAINER} | head -1); "
        f"[ -n \"$C\" ] && {NICE} balena-engine logs --timestamps --since {int(log_since)} \"$C\" 2>&1",
        "true",
    ])
    parts = box.run(command).split(mark + "\n")
    if len(parts) < 4:
        raise OSError(f"unexpected survey output ({len(parts)} parts)")
    box_time = float(parts[0].strip() or time.time())
    free = size = None
    fields = parts[1].split()
    if len(fields) >= 4 and fields[1].isdigit() and fields[3].isdigit():  # Filesystem 1B-blocks Used Available Use% Mounted
        size, free = int(fields[1]), int(fields[3])
    listed = [line.strip() for line in parts[2].splitlines()]
    names = [name for name in listed if SESSION.match(name)]
    return Survey(box_time, free, size, names, parts[3].splitlines(), [name for name in listed if PLAN_LOG.match(name)])


# ── the arm container's log: appended per UTC day, deduplicated on its timestamp ───────────────────────────────────────

LOG_STAMP = re.compile(r"^(\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(?:\.\d+)?Z) ")


def log_time(stamp: str) -> float:
    """Epoch seconds of a `balena-engine logs --timestamps` stamp (nanosecond fraction, Z)."""
    whole, _, fraction = stamp.rstrip("Z").partition(".")
    base = datetime.strptime(whole, "%Y-%m-%dT%H:%M:%S").replace(tzinfo=timezone.utc).timestamp()
    return base + (float("0." + fraction) if fraction else 0.0)


def append_log(dest: Path, lines: list[str]) -> tuple[str | None, int]:
    """Append each line whose stamp is not already in its day's file to arm_log/arm_<UTC day>.log; (the newest stamp seen,
    lines added). WHY dedupe on the stamp against the file: `--since` takes whole seconds and a backfill re-reads hours this
    pull already has; a stamp is nanosecond-resolution, so one line has one stamp. A backfill appends out of order; readers sort."""
    folder = dest / "arm_log"
    added, newest = 0, None
    by_day: dict[str, list[tuple[str, str]]] = {}
    for line in lines:
        match = LOG_STAMP.match(line)
        if match:
            by_day.setdefault(match.group(1)[:10], []).append((match.group(1), line.rstrip("\n")))
            newest = max(newest or "", match.group(1))
    for day, rows in by_day.items():
        path = folder / f"arm_{day.replace('-', '')}.log"
        try:
            have = {line.split(" ", 1)[0] for line in path.read_text(errors="replace").splitlines()}
        except OSError:
            have = set()
        fresh = [line for stamp, line in rows if stamp not in have and not have.add(stamp)]
        if fresh:
            folder.mkdir(parents=True, exist_ok=True)
            with path.open("a") as handle:
                handle.write("\n".join(fresh) + "\n")
            added += len(fresh)
    return newest, added


# ── which sessions to (re)sync ─────────────────────────────────────────────────────────────────────────────────────────


def stamp_time(stamp: str) -> float:
    return datetime.strptime(stamp, "%Y%m%dT%H%M%SZ").replace(tzinfo=timezone.utc).timestamp()


def had_attempts(folder: Path) -> bool:
    """The session made at least one pick attempt: summary.json's `attempts`, else a cycle row in attempts.jsonl."""
    try:
        return int(json.loads((folder / "summary.json").read_text()).get("attempts") or 0) > 0
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    try:
        with (folder / "attempts.jsonl").open() as handle:
            return any('"cycle"' in line and '"plant_t_start_s"' in line for line in handle)
    except OSError:
        return False


def ended_folders(dest: Path) -> set[str]:
    """Session folders the container log has an `rc N (<folder>)` line for (box_sessions parses the same lines)."""
    from data_recorder.box_sessions import read_arm_log

    return {phase.folder for phase in read_arm_log(dest / "arm_log") if phase.kind == "rc" and phase.folder}


@dataclass
class PullResult:
    ok: bool = True
    unreachable: str | None = None
    listed: int = 0
    synced_sessions: int = 0
    big_sessions: int = 0
    plan_logs: int = 0  # plan-only runs' logs asked for in this pull
    files: int = 0
    log_lines: int = 0
    control_cycle_rows: int = 0
    errors: list[str] = field(default_factory=list)


def pull(dest: Path | str = DEST, *, box: Box | None = None, since: float | None = None, bwlimit_kbps: int = BWLIMIT_KBPS,
         small_bytes: int = SMALL_BYTES, big: bool = True, now: float | None = None,
         say: Callable[[str], None] = lambda _text: None, emit: Any = None) -> PullResult:
    """`emit`: control_cycle's event sender (main passes the recorder's tap); None records the control-cycle trend silently."""
    dest, box = Path(dest), box or Box()
    dest.mkdir(parents=True, exist_ok=True)
    result = PullResult()
    with (dest / ".box_pull.lock").open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            result.ok, result.errors = False, ["another box pull holds the lock"]
            return result
        state_path = dest / ".box_pull_state.json"
        try:
            state = json.loads(state_path.read_text())
        except (OSError, ValueError):
            state = {}
        now = time.time() if now is None else now
        floor = since if since is not None else float(state.get("since") or now - DEFAULT_SINCE_S)
        state["since"] = min(float(state.get("since") or floor), floor)  # how far back this archive's sessions reach
        log_cursor = state.get("log_last")
        log_since = log_time(log_cursor) - 1 if log_cursor and since is None else floor
        try:
            found = survey(box, log_since)
        except (OSError, subprocess.TimeoutExpired) as error:
            result.ok, result.unreachable = False, f"{type(error).__name__}: {error}"
            _write_status(dest, result, None)
            return result
        last, result.log_lines = append_log(dest, found.log_lines)
        if last:
            state["log_last"] = max(last, log_cursor or "")
        _save(state_path, state)
        say(f"box clock {datetime.fromtimestamp(found.box_time, timezone.utc):%H:%M:%SZ}, {len(found.log_lines)} log lines "
            f"({result.log_lines} new), {len(found.names)} session entries")

        sessions: dict[str, dict[str, Any]] = state.setdefault("sessions", {})
        runs = dest / "runs"
        ended = ended_folders(dest)
        wanted: list[str] = []
        for entry in found.names:
            match = SESSION.match(entry)
            name = match.group("name")
            if stamp_time(match.group("stamp")) < floor:
                continue
            known = sessions.get(name) or {}
            if known.get("final"):
                continue
            wanted.append(entry + ("" if match.group("log") else "/"))
        result.listed = len({w.rstrip("/").removesuffix(".log") for w in wanted})
        # the plan-only runs' logs ride in the same small-file rsync; kept apart from `wanted` so they are never counted
        # or finalised as sessions
        settled: dict[str, bool] = state.setdefault("plan_logs", {})
        plan_wanted = [name for name in found.plan_logs
                       if stamp_time(PLAN_LOG.match(name).group("stamp")) >= floor and not settled.get(name)]
        result.plan_logs = len(plan_wanted)
        try:
            copied = box.rsync(wanted + plan_wanted, runs, max_size=small_bytes, bwlimit_kbps=bwlimit_kbps)
            for name in plan_wanted:
                if found.box_time - stamp_time(PLAN_LOG.match(name).group("stamp")) > PLAN_LOG_SETTLED_S and (runs / name).exists():
                    settled[name] = True
            result.files += len(copied)
        except (OSError, subprocess.TimeoutExpired) as error:
            result.errors.append(f"small files: {error}")
            copied = []
        names = sorted({w.rstrip("/").removesuffix(".log") for w in wanted})
        result.synced_sessions = len(names)
        # the sessions that made attempts get their big files too (once final, so a growing trace is copied once)
        big_names = [n for n in names if big and had_attempts(runs / n) and not (sessions.get(n) or {}).get("big")]
        if big_names:
            try:
                result.files += len(box.rsync([n + "/" for n in big_names], runs, max_size=None, bwlimit_kbps=bwlimit_kbps))
                result.big_sessions = len(big_names)
            except (OSError, subprocess.TimeoutExpired) as error:
                result.errors.append(f"big files: {error}")
                big_names = []
        for name in names:
            stamp = stamp_time(SESSION.match(name).group("stamp"))
            folder = runs / name
            # WHY the age alone also closes it: a session killed before writing summary.json would be re-listed forever
            final = ((folder / "summary.json").exists() and name in ended) or found.box_time - stamp > FINAL_AFTER_S
            entry = sessions.setdefault(name, {})
            entry["final"] = bool(final)
            if name in big_names and final:
                entry["big"] = True
        _save(state_path, state)
        # every finished session's control-cycle record (tick period, late ticks, USB round trip) into control_cycle.jsonl
        try:
            from data_recorder import control_cycle

            recorded = control_cycle.update(dest, emit=emit, now=now)
            result.control_cycle_rows = len(recorded)
        except Exception as error:  # noqa: BLE001 - WHY: a diagnostic must never fail the pull that feeds everything else
            result.errors.append(f"control cycle: {type(error).__name__}: {error}")
        result.ok = not result.errors
        _write_status(dest, result, found)
        return result


def _save(path: Path, state: dict[str, Any]) -> None:
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(state))
    os.replace(temporary, path)


def _write_status(dest: Path, result: PullResult, found: Survey | None) -> None:
    path = dest / "box_status.json"
    try:
        previous = json.loads(path.read_text())
    except (OSError, ValueError):
        previous = {}
    document: dict[str, Any] = {"schema": "bam-box-pull/1", "time": time.time(), "host": HOST, **result.__dict__}
    if found is not None:
        document.update(box_time=found.box_time, free_bytes=found.free_bytes, size_bytes=found.size_bytes)
    else:
        for key in ("box_time", "free_bytes", "size_bytes"):
            document[key] = previous.get(key)
    document["last_ok"] = document["time"] if result.ok else previous.get("last_ok")
    _save(path, document)


def _control_cycle_emitter() -> Any:
    from data_recorder import control_cycle

    return control_cycle.tap_emitter(source="box_pull")


def main(argv: list[str] | None = None) -> int:
    """0 pulled (or nothing new), 1 some copies failed, 2 the box did not answer."""
    parser = argparse.ArgumentParser(prog="python -m data_recorder.box_pull", description=__doc__.split("\n\n")[0])
    parser.add_argument("--dest", default=str(DEST))
    parser.add_argument("--host", default=HOST)
    parser.add_argument("--since", default=None, help="backfill sessions from this moment (ISO local, epoch, '6h'); default: "
                                                      "where the last pull started, first time the last 24 h")
    parser.add_argument("--bwlimit", type=int, default=BWLIMIT_KBPS, help="KB/s for rsync (default %(default)s)")
    parser.add_argument("--no-big", action="store_true", help="small files only, even for sessions with attempts")
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args(argv)
    since = None
    if args.since:
        from data_recorder.catalog import parse_time

        since = parse_time(args.since)
    started = time.monotonic()
    result = pull(args.dest, box=Box(args.host), since=since, bwlimit_kbps=args.bwlimit, big=not args.no_big,
                  say=print if args.verbose else (lambda _text: None), emit=_control_cycle_emitter())
    if result.unreachable:
        print(f"box pull {args.host}: unreachable ({result.unreachable})", file=sys.stderr)
        return 2
    print(f"box pull {args.host}: {result.synced_sessions} sessions synced ({result.big_sessions} with their big files), "
          f"{result.files} files, {result.log_lines} new arm log lines, {result.control_cycle_rows} control-cycle records in {time.monotonic() - started:.0f} s"
          + (f"; errors: {result.errors[:3]}" if result.errors else ""))
    return 0 if result.ok else 1


if __name__ == "__main__":
    with contextlib.suppress(KeyboardInterrupt):
        raise SystemExit(main())
