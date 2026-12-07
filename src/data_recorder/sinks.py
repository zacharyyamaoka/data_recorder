"""Sinks: where the recorder's records go. A Record is one thing to log; every sink owns its own RecordingStream.

    FileSink     every record to one .rrd
    LiveSink     serve_grpc + the web viewer, on loopback, for the live cell view
    RingSink     the last N seconds at full density, in memory, dumped to an .rrd on demand (the flight recorder)
    LowRateSink  always on: a decimated log in rotating segments, bounded by a byte budget
"""

from __future__ import annotations

import collections
import os
import shutil
import socket
import subprocess
import threading
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import rerun as rr

from data_recorder.schema import APPLICATION_ID, LOOPBACK, TIMELINE_STEP, TIMELINE_T, TIMELINE_WALL, viewer_url

GIB = 1024**3


@dataclass(frozen=True, slots=True)
class Record:
    """One thing to log. `kind` "log" is an archetype (or a tuple of them) at `entity`; "property" is a recording property
    named `entity`; "blueprint" is the default view. The last two are always static."""

    wall: float | None
    t: float
    step: int | None
    entity: str
    archetype: Any
    static: bool = False
    kind: str = "log"

    @property
    def clock(self) -> float:
        """The time a sink budgets by: wall on live data, else the sim's own `t`."""
        return self.t if self.wall is None else self.wall

    @property
    def static_key(self) -> str:
        """Statics replace each other under this key (the newest blueprint wins, a property is overwritten)."""
        return f"{self.kind}:{self.entity}"


class Sink:
    def write(self, record: Record) -> None:
        raise NotImplementedError

    def close(self) -> None:
        pass


class StreamWriter:
    """Plays Records into one RecordingStream, setting the timelines before each log."""

    def __init__(self, stream: rr.RecordingStream) -> None:
        self.stream = stream
        self._wall_on = False
        self._step_on = False

    def write(self, record: Record) -> None:
        stream = self.stream
        if record.kind == "property":
            stream.send_property(record.entity, record.archetype)
            return
        if record.kind == "blueprint":
            stream.send_blueprint(record.archetype)
            return
        if record.static:
            stream.log(record.entity, *_as_tuple(record.archetype), static=True)
            return
        stream.set_time(TIMELINE_T, duration=record.t)
        # WHY disable instead of leaving the last value: set_time is sticky, so a record without a wall would otherwise
        # inherit the previous record's wall and land at a time it never had.
        if record.wall is not None:
            stream.set_time(TIMELINE_WALL, timestamp=record.wall)
            self._wall_on = True
        elif self._wall_on:
            stream.disable_timeline(TIMELINE_WALL)
            self._wall_on = False
        if record.step is not None:
            stream.set_time(TIMELINE_STEP, sequence=record.step)
            self._step_on = True
        elif self._step_on:
            stream.disable_timeline(TIMELINE_STEP)
            self._step_on = False
        stream.log(record.entity, *_as_tuple(record.archetype))

    def close(self) -> None:
        self.stream.flush()
        self.stream.disconnect()


class StreamSink(Sink):
    """Every record into a RecordingStream someone else owns, at THAT stream's current time (added 2026-12-01, adds-only).

    WHY: a dashboard (robot_dashboards' pick_and_lift) is handed a stream whose caller has already set `t`; it draws its
    inputs through a Recorder so the paths are this schema's, and the records must land at the caller's time, not the
    Recorder's own clock. Statics, properties and blueprints are written as StreamWriter writes them; the stream is not
    closed here (its owner closes it)."""

    def __init__(self, stream: Any) -> None:
        self.stream = stream

    def write(self, record: Record) -> None:
        if record.kind == "property":
            self.stream.send_property(record.entity, record.archetype)
        elif record.kind == "blueprint":
            pass  # WHY: the owner's layout wins; a Recorder's default layout would replace it
        else:
            self.stream.log(record.entity, *_as_tuple(record.archetype), static=record.static)


def _as_tuple(archetype: Any) -> tuple:
    return tuple(archetype) if isinstance(archetype, (tuple, list)) else (archetype,)


def _new_stream(path: Path | None = None) -> rr.RecordingStream:
    stream = rr.RecordingStream(APPLICATION_ID, recording_id=str(uuid.uuid4()))
    if path is not None:
        path.parent.mkdir(parents=True, exist_ok=True)
        stream.save(path)
    return stream


def _temp_beside(path: Path) -> Path:
    """A hidden temp name in the same directory (same filesystem, so os.replace is atomic)."""
    return path.with_name(f".{path.name}.{os.getpid()}.tmp")


def _publish(temp: Path, path: Path) -> None:
    """fsync the finished temp file, then atomically put it at `path`.

    WHY (2026-11-13): a replay re-exported in place truncated wrist_ab.rrd while Zach had it open ("Data source finished
    without loading a recording"). A reader must only ever see the old complete file or the new complete one."""
    with temp.open("rb") as handle:
        os.fsync(handle.fileno())
    os.replace(temp, path)
    directory = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


class FileSink(Sink):
    """Every record to one .rrd (the offline sim adapter; `Recorder.to_file`), published atomically on close()."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._temp = _temp_beside(self.path)
        self._writer = StreamWriter(_new_stream(self._temp))

    @property
    def stream(self) -> rr.RecordingStream:
        """The file's RecordingStream, for a caller that must log what the schema has no record for (the replay's URDF)."""
        return self._writer.stream

    def write(self, record: Record) -> None:
        self._writer.write(record)

    def close(self) -> None:
        self._writer.close()
        if self._temp.exists():
            _publish(self._temp, self.path)


class LiveSink(Sink):
    """Rerun's gRPC proxy plus the web viewer, for the live cell view. Never opens a browser or a window.

    WHY a `rerun --serve-web --bind 127.0.0.1` child instead of the SDK's serve_grpc/serve_web_viewer: in Rerun 0.40
    those take no bind address and listen on 0.0.0.0, which puts the live rig on the LAN. The stock CLI binds loopback,
    and the SDK connects to it with connect_grpc. The child is ours: it dies with this process (PR_SET_PDEATHSIG) and on
    close(), so a crashed recorder never leaves a viewer server behind.
    """

    def __init__(self, grpc_port: int = 9877, web_port: int = 9090, memory_limit: str = "2GiB", *,
                 start_timeout_s: float = 15.0) -> None:
        self.grpc_port = grpc_port
        self.web_port = web_port
        self.viewer_url = viewer_url(grpc_port, web_port)
        self._server = _start_rerun_server(grpc_port, web_port, memory_limit, start_timeout_s)
        stream = _new_stream()
        stream.connect_grpc(f"rerun+http://{LOOPBACK}:{grpc_port}/proxy")
        self.recording_id = stream.get_recording_id()  # published in the discovery doc (robot-view joins it)
        self._writer = StreamWriter(stream)

    def write(self, record: Record) -> None:
        self._writer.write(record)

    def close(self) -> None:
        try:
            self._writer.close()
        finally:
            _stop(self._server)


def _rerun_cli() -> str:
    """The real rerun binary. WHY not `.venv/bin/rerun`: that is a Python launcher that spawns this binary as ITS child, so
    terminating the launcher orphaned the server (measured 2026-11-13: three leaked servers after the tests)."""
    try:
        import rerun_cli

        binary = Path(rerun_cli.__file__).parent / "rerun"
        if binary.exists():
            return str(binary)
    except ImportError:
        pass
    return shutil.which("rerun") or "rerun"


def _die_with_parent() -> None:  # pragma: no cover - runs in the child between fork and exec
    try:
        import ctypes
        import signal

        ctypes.CDLL("libc.so.6").prctl(1, signal.SIGTERM)  # 1 = PR_SET_PDEATHSIG
    except Exception:
        pass


def _start_rerun_server(grpc_port: int, web_port: int, memory_limit: str, timeout_s: float) -> subprocess.Popen:
    command = [_rerun_cli(), "--serve-web", "--bind", LOOPBACK, "--port", str(grpc_port), "--web-viewer-port", str(web_port),
               "--server-memory-limit", memory_limit]
    process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               preexec_fn=_die_with_parent)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise OSError(f"rerun --serve-web exited with {process.returncode} (ports {grpc_port}/{web_port} busy?)")
        if _listening(grpc_port) and _listening(web_port):
            return process
        time.sleep(0.05)
    _stop(process)
    raise OSError(f"rerun --serve-web did not listen on {grpc_port}/{web_port} within {timeout_s:.0f} s")


def _listening(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.settimeout(0.2)
        return probe.connect_ex((LOOPBACK, port)) == 0


def _stop(process: subprocess.Popen) -> None:
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)


class RingSink(Sink):
    """The flight recorder's memory: records whose clock is within `seconds` of the newest one, at full density."""

    def __init__(self, seconds: float = 300.0) -> None:
        self.seconds = float(seconds)
        self._records: collections.deque[Record] = collections.deque()
        self._statics: dict[str, Record] = {}  # WHY apart: a blueprint or property must survive however old it is
        self._newest = float("-inf")
        self._lock = threading.Lock()
        self.last_dump: dict[str, Any] = {}

    def write(self, record: Record) -> None:
        with self._lock:
            if record.static or record.kind != "log":
                self._statics[record.static_key] = record
                return
            self._records.append(record)
            self._newest = max(self._newest, record.clock)
            cutoff = self._newest - self.seconds
            while self._records and self._records[0].clock < cutoff:
                self._records.popleft()

    def span_seconds(self) -> float:
        with self._lock:
            return self._span(list(self._records))

    @staticmethod
    def _span(records: list[Record]) -> float:
        return max(r.clock for r in records) - min(r.clock for r in records) if records else 0.0

    def dump(self, path: str | Path, reason: str = "") -> Path:
        """Write the statics plus everything held, with their original timelines, to a new .rrd; return its path."""
        path = Path(path)
        with self._lock:  # copy, then log outside the lock so taps are never held up by a slow disk
            statics = list(self._statics.values())
            records = list(self._records)
        path.parent.mkdir(parents=True, exist_ok=True)
        temp = _temp_beside(path)
        writer = StreamWriter(_new_stream(temp))
        try:
            writer.stream.send_property("dump", rr.AnyValues(reason=reason, wall=time.time(), seconds=self._span(records)))
            for record in statics:
                writer.write(record)
            for record in records:
                writer.write(record)
        finally:
            writer.close()
        _publish(temp, path)
        self.last_dump = {"path": str(path), "seconds": self._span(records), "records": len(records)}
        return path


class LowRateSink(Sink):
    """The always-on log: at most `rate_hz` records per entity per second (`image_rate_hz` for images), every state change
    and text line kept, rotated every `rotate_s` of record time, the oldest of OUR segments deleted past `max_bytes`."""

    PATTERN = "lowrate_*.rrd"
    _EPS = 1e-6  # wall times near 1.7e9 s carry ~2e-7 s of float noise; an interval is never missed by it

    def __init__(self, directory: str | Path, rate_hz: float = 2.0, image_rate_hz: float = 0.2, rotate_s: float = 3600.0,
                 max_bytes: int = 5 * GIB) -> None:
        self.directory = Path(directory)
        self.rate_hz = float(rate_hz)
        self.image_rate_hz = float(image_rate_hz)
        self.rotate_s = float(rotate_s)
        self.max_bytes = int(max_bytes)
        self.directory.mkdir(parents=True, exist_ok=True)
        self._statics: dict[str, Record] = {}
        self._last_kept: dict[str, float] = {}
        self._writer: StreamWriter | None = None
        self._segment: Path | None = None
        self._segment_start = 0.0

    def write(self, record: Record) -> None:
        if record.static or record.kind != "log":
            self._statics[record.static_key] = record
            if self._writer is not None:
                self._writer.write(record)
            return
        if not self._keep(record):
            return
        if self._writer is None or record.clock - self._segment_start >= self.rotate_s:
            self._rotate(record.clock)
        assert self._writer is not None
        self._writer.write(record)

    def _keep(self, record: Record) -> bool:
        primary = _as_tuple(record.archetype)[0]
        if isinstance(primary, (rr.StateChange, rr.TextLog)):
            return True
        rate = self.image_rate_hz if isinstance(primary, (rr.EncodedImage, rr.Image)) else self.rate_hz
        last = self._last_kept.get(record.entity)
        if last is not None and record.clock - last < 1.0 / rate - self._EPS:
            return False
        self._last_kept[record.entity] = record.clock
        return True

    def _rotate(self, clock: float) -> None:
        if self._writer is not None:
            self._writer.close()
        self._segment = self._segment_path(clock)
        self._segment_start = clock
        self._writer = StreamWriter(_new_stream(self._segment))
        for static in self._statics.values():
            self._writer.write(static)
        self._trim()

    def _segment_path(self, clock: float) -> Path:
        stem = f"lowrate_{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime(clock))}"
        path = self.directory / f"{stem}.rrd"
        copy = 1
        while path.exists():
            copy += 1
            path = self.directory / f"{stem}_{copy}.rrd"
        return path

    def _trim(self) -> None:
        # WHY only our pattern, oldest first, never the open segment: this directory may sit beside files that are not ours
        # (dumps, someone's notes), and the budget must never cost the data being written now.
        segments = sorted(self.directory.rglob(self.PATTERN), key=lambda p: p.name)
        sizes = {p: p.stat().st_size for p in segments if p.exists()}
        total = sum(sizes.values())
        for path in segments:
            if total <= self.max_bytes:
                break
            if path == self._segment:
                continue
            total -= sizes.get(path, 0)
            path.unlink(missing_ok=True)

    def close(self) -> None:
        if self._writer is not None:
            self._writer.close()
            self._writer = None
