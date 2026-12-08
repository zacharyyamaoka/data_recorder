"""The box joints tap: the arm's mini PC streams its latest joints into THIS recorder over one read-only SSH session.

    [[tap]]                                  # rigs/bam_arm.toml
    kind = "box-joint-state"
    box = "cell-3lf70284"
    host = "192.168.1.67"

WHY (2026-12-07): the arm moved to the mini PC on 12-04 and the workstation recorder, the one `robot-view bam-arm` attaches
live, has been blind since ("last sample 66 h ago" on every board). The on-box recorder (bam-cell-provisioning
release/recorder/box_recorder.py) could not be deployed yet; the box's host-OS SSH (port 22222) was already open. This tap gets
the real arm into the live view and the ring TODAY with nothing deployed on the box.

What runs on the box (`remote_loop`): ONE bash process, started as `nice -n 19 ionice -c3 bash -c '<loop>'` over ssh. It only
reads: the arm container's joints.json (its data volume, `bam-joint-state/1`), the supervisor heartbeat arm.json, and the homed
map. Every 1/rate_hz s it reads joints.json with the `read` builtin and prints it as one `J <json>` line if it changed; every
second a `K <box clock>` keepalive and the heartbeat if it changed (`A`); every 10 s the homed map if it changed (`H`); `M joints`
when the file is missing. It forks nothing in steady state (`read -t` on a private pipe is its sleep), writes nothing, never
touches the arm container, and dies with the session (its next print gets SIGPIPE). Measured 2026-12-07: 15 CPU ticks in 60 s
= 0.25 % of one core at nice 19, ~12 KB/s.

Here: each `J` document goes through `JointStateFileTap.log_document` (the local file tap's own parser), so samples land on the
SAME entity paths the recorder used when the arm was local (`/devices/can_NN/<field>/real`, `/positions_deg/<joint>/real` via the
homed map), stamped with the box's own `stamp_utc`. Staleness is shown, never filled in: the `box_link` lane reads `live`,
`joints stale` (no new sample for `stale_after_s`: the arm process is between sessions, or joints.json is missing) or `link
down`; a link silent for `link_timeout_s` is killed and reconnected with backoff. Heartbeat phase changes become coded events
(`arm.phase`, `session.start`, `session.end`) through the service's event path (events.jsonl moments, trigger rules).

Known gap (measured 2026-12-07, sessions 445-446): joints.json is written by arm_hold only. While a real pick session owns the bus
("hand-over hold -> pick" until "rc N", ~40-50 s of each ~2 min cycle) nothing on the box updates it, so the lane reads `joints
stale` and the plot has a gap; that motion reaches history when box_pull copies the session's board_timeline.npz.
"""

from __future__ import annotations

import json
import os
import re
import selectors
import shlex
import subprocess
import threading
import time
from collections.abc import Callable, Sequence
from typing import Any

from data_recorder.config import REMOTE_HEARTBEAT, REMOTE_HOMED, REMOTE_JOINTS  # noqa: F401 - the defaults, re-exported
from data_recorder.recorder import Recorder
from data_recorder.tap import level_name
from data_recorder.taps import JointStateFileTap
from data_recorder.triggers import Event

PROTOCOL = "box-tail/1"
SSH_OPTIONS = ("-o", "StrictHostKeyChecking=no", "-o", "UserKnownHostsFile=/dev/null", "-o", "BatchMode=yes", "-o", "LogLevel=ERROR",
               "-o", "ConnectTimeout=10", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3", "-T")
INFO, WARN = 20, 30
SESSION = re.compile(r"^session (?P<n>\d+): (?P<rest>.*)$")
RC = re.compile(r"^rc (?P<rc>-?\d+)(?: \((?P<folder>[^)]*)\))?")


def remote_loop(joints: str, heartbeat: str, homed: str, rate_hz: float = 10.0) -> str:
    """The bash loop the box runs (see the module doc). Read-only by construction; `tests/test_box_tap.py` runs it locally."""
    period = 1.0 / rate_hz
    every = max(1, round(rate_hz))  # heartbeat + keepalive once a second
    return f"""J={shlex.quote(joints)}; A={shlex.quote(heartbeat)}; H={shlex.quote(homed)}
P={period:.3f}; EVERY={every}; HOMED_EVERY={every * 10}
exec 3<> <(:)
printf 'V {PROTOCOL} %s %s\\n' "$$" "$EPOCHREALTIME"
lj=; la=; lh=; i=0
while :; do
  j=; IFS= read -r -d '' j < "$J" 2>/dev/null
  if [ -z "$j" ]; then printf 'M joints\\n'
  elif [ "$j" != "$lj" ]; then lj=$j; printf 'J %s\\n' "${{j//$'\\n'/}}"; fi
  if (( i % EVERY == 0 )); then
    printf 'K %s\\n' "$EPOCHREALTIME"
    a=; IFS= read -r -d '' a < "$A" 2>/dev/null
    if [ -n "$a" ] && [ "$a" != "$la" ]; then la=$a; printf 'A %s\\n' "${{a//$'\\n'/}}"; fi
  fi
  if (( i % HOMED_EVERY == 0 )); then
    h=; IFS= read -r -d '' h < "$H" 2>/dev/null
    if [ -n "$h" ] && [ "$h" != "$lh" ]; then lh=$h; printf 'H %s\\n' "${{h//$'\\n'/}}"; fi
  fi
  i=$((i + 1))
  read -t "$P" -u 3 _; [ $? -gt 128 ] || sleep "$P"
done
"""


def ssh_argv(host: str, script: str, *, port: int = 22222, key: str | None = None, user: str = "root") -> list[str]:
    """`ssh ... root@host 'exec nice -n 19 ionice -c3 bash -c <script>'`: one session, lowest CPU priority, idle I/O class."""
    argv = ["ssh", *SSH_OPTIONS, "-p", str(port)]
    if key:
        argv += ["-i", str(key)]
    return [*argv, f"{user}@{host}", f"exec nice -n 19 ionice -c3 bash -c {shlex.quote(script)}"]


def phase_kind(phase: str) -> str:
    """A heartbeat phase without its session number and details: "seed", "hand-over hold -> pick", "rc 1" (the arm_phase lane)."""
    match = SESSION.match(phase)
    rest = match["rest"] if match else phase
    rc = RC.match(rest)
    if rc:
        return f"rc {rc['rc']}"
    rest = rest.split(" (", 1)[0]
    words = []
    for word in rest.split():
        if words and (any(ch.isdigit() for ch in word) or word[:1].isupper()):  # "seed -0.17,..", "memory MemAvailable .."
            break
        words.append(word.rstrip(","))
    kind = " ".join(words)
    return kind if len(kind) <= 40 else kind[:40]


class _Lines:
    """Whole lines from a pipe fd, without blocking past the selector's timeout (a buffered readline could)."""

    def __init__(self, fd: int) -> None:
        self.fd = fd
        self.buffer = b""
        self.eof = False

    def read(self) -> list[bytes]:
        chunk = os.read(self.fd, 65536)
        if not chunk:
            self.eof = True
            return [self.buffer] if self.buffer else []
        self.buffer += chunk
        *lines, self.buffer = self.buffer.split(b"\n")
        return lines


class BoxJointTap:
    """Runs `argv` (the ssh session, or a fake box in tests), logs what it prints, and keeps it running."""

    def __init__(self, recorder: Recorder, *, argv: Sequence[str], box: str, host: str = "", stale_after_s: float = 3.0,
                 link_timeout_s: float = 10.0, backoff_s: tuple[float, float] = (1.0, 60.0),
                 on_event: Callable[[Event], None] | None = None) -> None:
        self.recorder = recorder
        self.argv = list(argv)
        self.box = box
        self.host = host
        self.stale_after_s = stale_after_s
        self.link_timeout_s = link_timeout_s
        self.backoff_s = backoff_s
        self.on_event = on_event
        self.source = f"box {box}" + (f" (ssh {host})" if host else "")
        # WHY the file tap's parser: the same entity paths, field split (moteus limiter flags are not faults) and homed math
        # as when the arm was local, so layouts, history and live line up (homed=None: the box's own map arrives as `H`).
        self.joints = JointStateFileTap(f"box:{box}", recorder, homed=None)
        self.stats: dict[str, int] = {"connects": 0, "lines": 0, "joint_docs": 0, "samples": 0, "heartbeats": 0, "homed": 0,
                                      "keepalives": 0, "missing": 0, "malformed": 0, "timeouts": 0, "errors": 0}
        self.state = "connecting"
        self.last_error = ""
        self.devices_seen: set[str] = set()
        self.box_clock_skew_s: float | None = None
        self.remote_pid: str | None = None
        self._last_line = 0.0
        self._last_joints: float | None = None
        self._phase: str | None = None
        self._session: str | None = None
        self._session_ended = False  # the session instance now in `_session` already had its session.end
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._proc: subprocess.Popen | None = None
        self._lock = threading.Lock()

    # ── lifecycle ────────────────────────────────────────────────────────────────────────────────────────────────

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="BoxJointTap", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._kill()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
            self._thread = None
        self.state = "stopped"

    def status(self) -> dict[str, Any]:
        """What `data-recorder status` shows for this link (via the discovery doc's `links`)."""
        now = time.time()
        return {"name": f"box {self.box}", "host": self.host, "state": self.state,
                "joints_age_s": None if self._last_joints is None else round(now - self._last_joints, 1),
                "line_age_s": None if not self._last_line else round(time.monotonic() - self._last_line, 1),
                "box_clock_skew_s": None if self.box_clock_skew_s is None else round(self.box_clock_skew_s, 3),
                "devices": sorted(self.devices_seen), "last_error": self.last_error, **self.stats}

    def _run(self) -> None:
        delay = self.backoff_s[0]
        while not self._stop.is_set():
            started = time.monotonic()
            got_data = self._connect_once()
            if self._stop.is_set():
                break
            self._set_state("link down")
            # WHY reset the backoff after a good session: a box that drops once an hour should be back in a second, one that
            # refuses every connection should be asked at most once a minute.
            delay = self.backoff_s[0] if got_data and time.monotonic() - started > 30.0 else delay
            if self._stop.wait(delay):
                break
            delay = min(delay * 2, self.backoff_s[1])

    def _connect_once(self) -> bool:
        """One session: run argv, log its lines until it ends, goes silent or we stop. True if it printed anything."""
        self.stats["connects"] += 1
        try:
            proc = subprocess.Popen(self.argv, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except OSError as error:
            self.last_error = f"start: {type(error).__name__}: {error}"
            self.stats["errors"] += 1
            return False
        with self._lock:
            self._proc = proc
        got_data = False
        self._last_line = time.monotonic()
        lines = _Lines(proc.stdout.fileno())  # type: ignore[union-attr]
        selector = selectors.DefaultSelector()
        selector.register(proc.stdout, selectors.EVENT_READ)  # type: ignore[arg-type]
        try:
            while not self._stop.is_set() and not lines.eof:
                if selector.select(timeout=0.25):
                    for raw in lines.read():
                        if raw.strip():
                            if not got_data:
                                got_data = True
                                self._link_event("box.link_up", INFO, f"streaming joints from {self.source}")
                            self._last_line = time.monotonic()
                            self.handle_line(raw.decode("utf-8", errors="replace"))
                silent = time.monotonic() - self._last_line
                if silent > self.link_timeout_s:
                    self.stats["timeouts"] += 1
                    self.last_error = f"link silent {silent:.0f} s: reconnecting"
                    break
                self._check_stale()
        finally:
            selector.close()
            self._kill()
            stderr = b""
            try:
                stderr = proc.stderr.read() or b""  # type: ignore[union-attr]
            except (OSError, ValueError):
                pass
            proc.wait()
            for stream in (proc.stdout, proc.stderr):
                if stream is not None:
                    stream.close()
            if not self._stop.is_set():
                if lines.eof:
                    tail = stderr.decode(errors="replace").strip().splitlines()[-1:] or [""]
                    self.last_error = f"session ended (exit {proc.returncode}) {tail[0]}".strip()
                if got_data:
                    self._link_event("box.link_down", WARN, f"lost {self.source}: {self.last_error}")
        return got_data

    def _kill(self) -> None:
        with self._lock:
            proc, self._proc = self._proc, None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()

    # ── lines ────────────────────────────────────────────────────────────────────────────────────────────────────

    def handle_line(self, line: str) -> None:
        """One protocol line (`<tag> <payload>`). A line that does not parse is counted and skipped; the stream goes on."""
        self.stats["lines"] += 1
        tag, _, payload = line.rstrip("\r\n").partition(" ")
        try:
            if tag == "J":
                document = json.loads(payload)
                self.stats["joint_docs"] += 1
                logged = self.joints.log_document(document)
                if logged:
                    self.stats["samples"] += logged
                    self._last_joints = time.time()
                    for can_id in document.get("boards", {}):
                        self.devices_seen.add(f"can_{can_id}")
                    self._set_state("live")
            elif tag == "K":
                self.stats["keepalives"] += 1
                self.box_clock_skew_s = float(payload) - time.time()
            elif tag == "A":
                self._heartbeat(json.loads(payload))
            elif tag == "H":
                self.joints.set_homed(json.loads(payload))
                self.stats["homed"] += 1
            elif tag == "M":
                self.stats["missing"] += 1
            elif tag == "V":
                parts = payload.split()
                self.remote_pid = parts[1] if len(parts) > 1 else None
            else:
                raise ValueError(f"unknown tag {tag[:10]!r}")
        except (ValueError, TypeError, AttributeError) as error:
            self.stats["malformed"] += 1
            self.last_error = f"malformed {tag[:1]!r} line: {type(error).__name__}"

    def _check_stale(self) -> None:
        if self.state == "live" and (self._last_joints is None or time.time() - self._last_joints > self.stale_after_s):
            self._set_state("joints stale")
        elif self.state == "connecting" and self.stats["missing"]:
            self._set_state("joints stale")

    def _set_state(self, state: str) -> None:
        if state == self.state:
            return
        self.state = state
        try:
            self.recorder.lane("box_link", state)
        except Exception:  # noqa: BLE001 - a recorder problem never stops the link
            self.stats["errors"] += 1

    # ── heartbeat → coded events ─────────────────────────────────────────────────────────────────────────────────

    def _heartbeat(self, heartbeat: Any) -> None:
        if not isinstance(heartbeat, dict):
            raise TypeError("heartbeat is not an object")
        self.stats["heartbeats"] += 1
        phase = str(heartbeat.get("phase") or "")
        if not phase or phase == self._phase:
            return
        first_sight = self._phase is None
        self._phase = phase
        stamp = heartbeat.get("time")
        stamp = float(stamp) if isinstance(stamp, (int, float)) and not isinstance(stamp, bool) else time.time()
        match = SESSION.match(phase)
        session = match["n"] if match else None
        kind = phase_kind(phase)
        args = {"phase": kind, **({"session": session} if session else {})}
        self._emit(Event("arm.phase", args, INFO, phase[:200], f"box:{self.box}", stamp), lane=kind)
        rc = RC.match(match["rest"]) if match else None
        # WHY a session instance, not its number (2026-12-08): the box supervisor restarts its counter at 1, so a number
        # comes round again. A once-only guard keyed on the number swallowed every later session.end (96 relayed vs 125 on
        # the box in a day). A new instance is another number, or the same number working again after its rc line.
        if session and (session != self._session or (self._session_ended and not rc)):
            self._session = session
            self._session_ended = False
            # WHY not on first sight: joining mid-session we did not see it start, and a start stamped now would be a lie
            if not first_sight:
                self._emit(Event("session.start", {"session": session}, INFO, f"session {session} started",
                                 f"box:{self.box}", stamp))
        if rc and not self._session_ended:
            self._session_ended = True  # a reworded rc line of the same session is not a second end
            folder = os.path.basename(rc["folder"] or "")
            code = int(rc["rc"])
            self._emit(Event("session.end", {"session": str(session), "rc": str(code), **({"folder": folder} if folder else {})},
                             INFO if code == 0 else WARN, f"session {session} ended rc {code}", f"box:{self.box}", stamp))

    def _emit(self, event: Event, lane: str | None = None) -> None:
        with self.recorder.at(wall=event.stamp):
            if lane is not None:
                self.recorder.lane("arm_phase", lane)
            self.recorder.event(event.describe(), level=level_name(event.level))
        if self.on_event is not None:
            self.on_event(event)

    def _link_event(self, code: str, level: int, text: str) -> None:
        try:
            self._emit(Event(code, {"box": self.box}, level, text, "data_recorder.box_tap", time.time()))
        except Exception:  # noqa: BLE001
            self.stats["errors"] += 1
