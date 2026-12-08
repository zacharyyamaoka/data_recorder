"""Sinks: where the recorder's records go. A Record is one thing to log; every sink owns its own RecordingStream.

    FileSink     every record to one .rrd
    LiveSink     serve_grpc + the web viewer, on loopback, for the live cell view
    RingSink     the last N seconds at full density, in memory, dumped to an .rrd on demand (the flight recorder)
    LowRateSink  always on: a decimated log in rotating segments, bounded by a byte budget
    LowRateRunSink  the same low tier as a run/1.x MCAP per rotation, on the live Foxglove topics (the device's timeline)
    FoxgloveSink the live Foxglove WebSocket backend (FoxgloveTopics: the one Record -> Foxglove topic mapping)
"""

from __future__ import annotations

import base64
import collections
import os
import re
import shutil
import socket
import subprocess
import threading
import time
import uuid
from collections.abc import Callable, Mapping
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


def _new_stream(path: Path | None = None, batcher_config: rr.ChunkBatcherConfig | None = None) -> rr.RecordingStream:
    """A sink's own stream. `batcher_config` None keeps Rerun's default batcher (0.2 s tick), which the live view needs."""
    stream = rr.RecordingStream(APPLICATION_ID, recording_id=str(uuid.uuid4()), batcher_config=batcher_config)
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
               "--server-memory-limit", memory_limit,
               # WHY --newest-first: without it every new viewer replays the server's backlog oldest-first and opens
               # ~10 min behind live (609 s measured Dec 7); Zach wants "connect to the robot and see it now".
               "--newest-first"]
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


LOWRATE_FLUSH_S = 10.0  # seconds of low-rate rows per chunk (about 20 rows per entity at 2 Hz) and the most a kill loses; WHY: LowRateSink

_RATE_EPS = 1e-6  # wall times near 1.7e9 s carry ~2e-7 s of float noise; an interval is never missed by it


def keep_at_rate(last_kept: dict[str, float], record: Record, rate_hz: float, image_rate_hz: float) -> bool:
    """The low tier's thinning, per entity: every state change and text line; else at most `rate_hz` records per second
    (`image_rate_hz` for images; 0 drops them). Notes what it keeps in `last_kept`."""
    primary = _as_tuple(record.archetype)[0]
    if isinstance(primary, (rr.StateChange, rr.TextLog)):
        return True
    rate = image_rate_hz if isinstance(primary, (rr.EncodedImage, rr.Image)) else rate_hz
    if rate <= 0:
        return False
    last = last_kept.get(record.entity)
    if last is not None and record.clock - last < 1.0 / rate - _RATE_EPS:
        return False
    last_kept[record.entity] = record.clock
    return True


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
        self._flushed_at = 0.0  # time.monotonic() of the last flush to disk we asked for (or of the segment's opening)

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
        # WHY our own flush, one tick after the last (2026-12-08): a flight recorder must lose little when the power goes,
        # and Rerun's batcher alone writes for the first time TWO ticks after a stream opens (and two ticks after any flush
        # it did not make itself), so a kill in a segment's first two ticks lost all of it: 45.5 s at a 30 s tick. Asking
        # for the flush here every tick bounds the loss to one tick from the segment's first row on, and keeps the chunks
        # a tick long: the batcher's own tick then finds nothing old enough and stays the backstop for a tap gone quiet.
        # WHY not waited for (timeout 0): this runs on the recorder's write path; the flush took 0.3 ms when measured,
        # but a slow disk must never hold up the live view.
        now = time.monotonic()
        if now - self._flushed_at >= LOWRATE_FLUSH_S:
            self._flushed_at = now
            self._writer.stream.flush(timeout_sec=0.0)

    def _keep(self, record: Record) -> bool:
        return keep_at_rate(self._last_kept, record, self.rate_hz, self.image_rate_hz)

    def _rotate(self, clock: float) -> None:
        if self._writer is not None:
            self._writer.close()
        self._segment = self._segment_path(clock)
        self._segment_start = clock
        # WHY a long tick on THIS stream only: Rerun cuts a chunk per entity every batcher tick, and at the default 0.2 s a
        # 2 Hz tier never has two rows of one entity in a tick, so every row became its own ~2 KB chunk (330-720 MB an hour,
        # measured 2026-12-08). The live view, the ring and its dumps own other streams and keep the default.
        # The cost: this file's tail trails by up to LOWRATE_FLUSH_S, and a kill -9 or power cut loses that tail: at most
        # one tick (write() asks for a flush every tick; the batcher alone would lose two in a segment's first two).
        # WHY 10 s and not 30: the same 10 minutes measured 18.1 MB at 10 s against 15.3 MB at 30 s (unbatched: 99 MB),
        # so 20 more seconds of safety cost a fifth more bytes. close() and rotation flush everything; the ring dump and
        # the low-rate MCAP run are separate copies.
        batcher = rr.ChunkBatcherConfig.DEFAULT()
        batcher.flush_tick = LOWRATE_FLUSH_S
        self._writer = StreamWriter(_new_stream(self._segment, batcher))
        self._flushed_at = time.monotonic()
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


# ── Foxglove: the second streaming backend of the same recorder front end (added 2026-12-07, adds-only) ──────────────────

# WHY these topics: the run/1 MCAPs (runs.py) already use `/servo/state` for joints, `/events` (data_recorder/Event) for events
# and, since run/1.3, `/log` (foxglove.Log); the live backend and the low-rate MCAP publish exactly those, with the same
# schema names, so one Foxglove layout opens the live robot and its history unchanged. Everything else keeps the recorder's
# own entity path (`/devices/obsbot/image/real`), the same name Rerun shows, so both viewers say one thing.
JOINT_STATE_TOPIC = "/servo/state"
EVENTS_TOPIC = "/events"
LOG_TOPIC = "/log"
FOXGLOVE_LOG_LEVELS = {"TRACE": "Debug", "DEBUG": "Debug", "INFO": "Info", "WARN": "Warning", "WARNING": "Warning",
                       "ERROR": "Error", "CRITICAL": "Fatal", "FATAL": "Fatal"}
_JOINT_SAMPLE_QUIET_S = 0.02  # a joint sample with no new field for this long is complete and goes out
# a coded event's text starts with its code ("box.phase picking #3", "pick.attempt ..."): that is the Event's name
_CODE = re.compile(r"^([a-z][a-z0-9_]*(?:\.[a-z0-9_]+)+)(?=\s|:|$)")
_RERUN_LEVELS = {"TRACE": "DEBUG", "DEBUG": "DEBUG", "INFO": "INFO", "WARN": "WARN", "WARNING": "WARN", "ERROR": "ERROR",
                 "CRITICAL": "FATAL", "FATAL": "FATAL"}

JOINT_STATE_SCHEMA = {
    "type": "object",
    "title": "data_recorder/JointState",
    "description": "robot_msgs ServoState's shape (SI: rad, rad/s, N·m) plus the same values in degrees for people.",
    "properties": {
        "name": {"type": "array", "items": {"type": "string"}},
        "position": {"type": "array", "items": {"type": ["number", "null"]}},
        "velocity": {"type": "array", "items": {"type": ["number", "null"]}},
        "effort": {"type": "array", "items": {"type": ["number", "null"]}},
        "current": {"type": "array", "items": {"type": ["number", "null"]}},
        "tracking_error": {"type": "array", "items": {"type": ["number", "null"]}},
        "position_deg": {"type": "array", "items": {"type": ["number", "null"]}},
        "velocity_deg_s": {"type": "array", "items": {"type": ["number", "null"]}},
        "header": {"type": "object", "properties": {"stamp": {"type": "number"}}},
    },
}
_STATE_SCHEMA = {"type": "object", "title": "data_recorder/State", "properties": {"state": {"type": "string"}}}
_VALUE_SCHEMA = {"type": "object", "title": "data_recorder/Value", "properties": {"value": {"type": "number"}}}
_FIELDS_SCHEMA = {"type": "object", "title": "data_recorder/DeviceFields",
                  "description": "One device's latest fields, in the house display units its key names (position_deg ...)."}


def _first(batch: Any) -> Any:
    values = batch.as_arrow_array().to_pylist() if batch is not None else []
    return values[0] if values else None


@dataclass(frozen=True, slots=True)
class TopicMessage:
    """One message for a Foxglove-shaped backend. `kind` "json": `message` under `schema` (a JSON schema with a title);
    "image": {frame_id, data (bytes), format} as foxglove.CompressedImage; "event": {name, fields}, published as the
    data_recorder/Event on /events AND the foxglove.Log on /log (runs.event_message / runs.log_message)."""

    topic: str
    schema: Mapping[str, Any]
    message: Mapping[str, Any]
    stamp: float  # epoch s on live data (the record's wall), else the record's own t
    kind: str = "json"


def event_of_text(text: str, level: str, source: str) -> tuple[str, dict[str, Any]]:
    """A recorder TextLog as an event: its code (the text's first dotted word) or "log", with text, level and source."""
    match = _CODE.match(text)
    return (match.group(1) if match else "log"), {"text": text, "level": level, "source": source}


class FoxgloveTopics:
    """The recorder's Records mapped onto Foxglove topics, the ONE mapping both the live backend (FoxgloveSink) and the low-rate
    MCAP (LowRateRunSink) use. `emit` gets each TopicMessage. By what the Recorder wrote:

        /positions_deg/<joint>/<series> ... (Scalars)  ->  /servo/state  JSON, one message per joint sample (all joints)
                                                           /servo/target, /servo/command for the .target/.command series
        /devices/<camera>/image/<domain> (EncodedImage) ->  same topic, foxglove.CompressedImage (Image panel)
        /devices/<microphone>/audio/<domain> (kind "audio") -> same topic, foxglove.RawAudio pcm-s16 (Audio panel)
        TextLog anywhere (coded events, faults)         ->  /events data_recorder/Event + /log foxglove.Log
        /devices/<device>/<field>/<series> (Scalars)    ->  /devices/<device>  JSON {field: value} per sample
        StateChange (stage, flags, lanes)               ->  same topic, JSON {"state": ...}
        any other Scalars (metrics)                     ->  same topic, JSON {"value": ...}

    Statics, properties and blueprints are Rerun's and are skipped (Foxglove's layouts are the view). Joint values come back
    to SI here (the Recorder hands Rerun degrees), and the degree copies ride along: Zach reads angles in degrees.
    """

    def __init__(self, emit: Callable[[TopicMessage], None], *, stamp_now: bool = True) -> None:
        from data_recorder.schema import JOINT_FIELDS

        self._emit = emit
        self._stamp_now = stamp_now  # live: a record without a wall is stamped now; a file keeps the record's own t
        self._field_by_path = {path_name: field for field, path_name in JOINT_FIELDS.items()}
        self._lock = threading.RLock()
        self._pending: dict[str, dict[str, Any]] = {}  # joint topic or device topic -> the sample being gathered
        self.skipped = 0

    def _stamp(self, record: Record) -> float:
        if record.wall is not None:
            return record.wall
        return time.time() if self._stamp_now else record.t

    def write(self, record: Record) -> None:
        if record.kind == "audio":  # audio.AudioFrames: the microphone's samples as they are (Recorder.audio)
            self._emit(TopicMessage(record.entity, {}, {"frames": record.archetype}, self._stamp(record), "audio"))
            return
        if record.kind != "log" or record.static:
            return
        for archetype in _as_tuple(record.archetype):
            kind = type(archetype).__name__
            if kind == "Scalars":
                self._scalar(record, _first(archetype.scalars))
            elif kind == "EncodedImage":
                blob = _first(archetype.blob)
                if blob is not None:
                    parts = record.entity.strip("/").split("/")
                    self._emit(TopicMessage(record.entity, {}, {
                        "frame_id": parts[1] if len(parts) > 1 else "", "data": bytes(blob),
                        "format": str(_first(archetype.media_type) or "image/jpeg").split("/")[-1]}, self._stamp(record), "image"))
            elif kind == "TextLog":
                level = _RERUN_LEVELS.get(str(_first(archetype.level) or "INFO").upper(), "INFO")
                name, fields = event_of_text(str(_first(archetype.text) or ""), level, record.entity)
                self._emit(TopicMessage(EVENTS_TOPIC, {}, {"name": name, "fields": fields}, self._stamp(record), "event"))
            elif kind == "StateChange":
                self._emit(TopicMessage(record.entity, _STATE_SCHEMA, {"state": str(_first(archetype.state))}, self._stamp(record)))
            else:
                self.skipped += 1

    def _scalar(self, record: Record, value: Any) -> None:
        if value is None:
            return
        parts = record.entity.strip("/").split("/")
        field = self._field_by_path.get(parts[0]) if len(parts) == 3 else None
        if field is not None:
            from data_recorder.schema import JOINT_DISPLAY

            joint, series = parts[1], parts[2]
            kind = series.split(".", 1)[1] if "." in series else "state"
            scale = JOINT_DISPLAY[field][0]
            self._gather(f"/servo/{kind}", record, joint, field, float(value) / scale)
        elif len(parts) == 4 and parts[0] == "devices":
            device, path_name, series = parts[1], parts[2], parts[3]
            key = path_name if "." not in series else f"{path_name}.{series.split('.', 1)[1]}"
            self._gather(f"/devices/{device}", record, key, None, float(value))
        else:
            self._emit(TopicMessage(record.entity, _VALUE_SCHEMA, {"value": float(value)}, self._stamp(record)))

    def _gather(self, topic: str, record: Record, key: str, field: str | None, value: float) -> None:
        """Gather one sample's fields (a tap logs a whole joint document under one stamp) and send it when the stamp moves
        on, or when nothing new came for `quiet_s` (`flush`)."""
        with self._lock:
            pending = self._pending.get(topic)
            if pending is not None and pending["clock"] != record.clock:
                self._publish(topic, self._pending.pop(topic))
                pending = None
            if pending is None:
                pending = self._pending[topic] = {"clock": record.clock, "stamp": self._stamp(record), "values": {}}
            pending["values"][(key, field)] = value
            pending["touched"] = time.monotonic()

    def _publish(self, topic: str, pending: dict[str, Any]) -> None:
        values = pending["values"]
        stamp = pending["stamp"]
        if field_names := {field for _key, field in values if field is not None}:
            from data_recorder.schema import RAD_TO_DEG

            joints = list(dict.fromkeys(key for key, _field in values))
            message: dict[str, Any] = {"name": joints, "header": {"stamp": stamp}}
            singular = {"positions": "position", "velocities": "velocity", "efforts": "effort", "currents": "current",
                        "tracking_errors": "tracking_error"}
            for field in sorted(field_names):
                message[singular[field]] = [values.get((joint, field)) for joint in joints]
            # WHY degree copies: the message stays SI (robot_msgs' ServoState), Zach reads angles in degrees
            for si, shown in (("position", "position_deg"), ("velocity", "velocity_deg_s")):
                if si in message:
                    message[shown] = [None if v is None else v * RAD_TO_DEG for v in message[si]]
            self._emit(TopicMessage(topic, JOINT_STATE_SCHEMA, message, stamp))
        else:
            self._emit(TopicMessage(topic, _FIELDS_SCHEMA, {key: value for (key, _f), value in values.items()}, stamp))

    def flush(self, quiet_s: float = 0.0) -> None:
        now = time.monotonic()
        with self._lock:
            for topic in [t for t, p in self._pending.items() if now - p["touched"] >= quiet_s]:
                self._publish(topic, self._pending.pop(topic))


def _bind_server(foxglove: Any, *, name: str, host: str, port: int, context: Any, **options: Any) -> Any:
    """foxglove.start_server on `port`, else on a free port. WHY (as live.FoxgloveLive): a script holding 8765 must never cost
    the always-on robot its Foxglove backend; the discovery doc reports the port it really got. `options` go to start_server
    as given (live.client_publish_options)."""
    try:
        return foxglove.start_server(name=name, host=host, port=port, context=context, **options)
    except Exception:  # noqa: BLE001 - the port is taken (or refused): any free one
        with socket.socket() as probe:
            probe.bind((host if host not in ("", "0.0.0.0") else LOOPBACK, 0))
            free = probe.getsockname()[1]
        return foxglove.start_server(name=name, host=host, port=free, context=context, **options)


class FoxgloveSink(Sink):
    """The recorder's records as Foxglove channels (FoxgloveTopics) on a WebSocket server and, given a device token, Remote
    Access. One `foxglove.Context` per sink, so a script's own `record(live="foxglove")` in the same process never shares
    channels. If `port` is taken, a free one is used and `port` / the status say which.

    `on_client_message(topic, message, client_id)` (default None: off, as the always-on service runs it) turns on the
    protocol's client publish, JSON only, and hands each client message to the callback (live.client_publish_options)."""

    accepts_audio = True  # Recorder.audio's chunks: published as foxglove.RawAudio, which the Audio panel plays live

    def __init__(self, host: str = LOOPBACK, port: int = 8765, *, name: str = "data-recorder",
                 remote_access: bool = False, device_token: str | None = None, api_url: str | None = None,
                 on_client_message: Any = None) -> None:
        import foxglove

        from data_recorder.live import client_publish_options

        self._foxglove = foxglove
        self.context = foxglove.Context()
        self._channels: dict[str, Any] = {}
        self._lock = threading.RLock()  # WHY re-entrant: a flush sends, and a send may create its channel under the same lock
        self.stats = {"messages": 0, "skipped": 0}
        self.topics = FoxgloveTopics(self._send)
        self.requested_port = port
        options = client_publish_options(on_client_message)
        self.listener = options.get("server_listener")
        self.server = _bind_server(foxglove, name=name, host=host, port=port, context=self.context, **options)
        self.port = self.server.port
        self.url = f"ws://{host if host not in ('0.0.0.0', '') else LOOPBACK}:{self.port}"
        self.gateway = None
        self.remote_access = "off"
        if remote_access:
            self._start_gateway(name, device_token, api_url)
        self._stop = threading.Event()
        self._flusher = threading.Thread(target=self._flush_loop, name="foxglove-flush", daemon=True)
        self._flusher.start()

    def _start_gateway(self, name: str, device_token: str | None, api_url: str | None) -> None:
        """Foxglove Remote Access: the SDK's gateway dials out to Foxglove over WebRTC, so app.foxglove.dev reaches this
        Device with no port forwarding. WHY the stock gateway: it ships in foxglove-sdk 0.31 (`start_gateway`), so nothing
        is hand-rolled; it is one more sink on the same Context, so it carries exactly the channels the WebSocket does."""
        if device_token is None:
            from data_recorder.live import foxglove_device_token

            device_token = foxglove_device_token()
        if not device_token:
            self.remote_access = "off: no device token (FOXGLOVE_DEVICE_TOKEN or ~/.config/foxglove/device_token)"
            return
        try:
            options: dict[str, Any] = {"name": name, "device_token": device_token, "context": self.context}
            if api_url:
                options.update(foxglove_api_url=api_url, foxglove_api_timeout=5.0)
            self.gateway = self._foxglove.start_gateway(**options)
            self.remote_access = "starting"
        except Exception as error:  # noqa: BLE001 - the local server still serves; never the token in the message
            self.remote_access = f"off: gateway failed ({type(error).__name__})"

    def status(self) -> dict[str, Any]:
        remote = self.remote_access
        if self.gateway is not None:
            try:
                remote = str(self.gateway.connection_status()).rsplit(".", 1)[-1]
            except Exception:  # noqa: BLE001
                pass
        return {"url": self.url, "port": self.port, "requested_port": self.requested_port, "open": open_in_foxglove(self.url),
                "remote_access": remote, "channels": sorted(self._channels), **self.stats,
                "skipped": self.stats["skipped"] + self.topics.skipped}

    def write(self, record: Record) -> None:
        self.topics.write(record)

    def _flush_loop(self) -> None:
        while not self._stop.wait(_JOINT_SAMPLE_QUIET_S / 2):
            self.flush(quiet_s=_JOINT_SAMPLE_QUIET_S)

    def flush(self, quiet_s: float = 0.0) -> None:
        self.topics.flush(quiet_s)

    def _send(self, out: TopicMessage) -> None:
        from data_recorder.runs import EVENT_TYPE, KNOWN_SCHEMAS, LOG_TYPE, dumps_json, event_message, log_message

        log_time = int(out.stamp * 1e9)
        if out.kind == "image":
            from foxglove.messages import CompressedImage, Timestamp

            seconds = int(out.stamp)
            self._channel(out.topic, "image").log(
                CompressedImage(timestamp=Timestamp(sec=seconds, nsec=int((out.stamp - seconds) * 1e9)),
                                frame_id=out.message["frame_id"], data=out.message["data"], format=out.message["format"]),
                log_time=log_time)
            self.stats["messages"] += 1
            return
        if out.kind == "audio":
            from foxglove.messages import RawAudio, Timestamp

            from data_recorder.audio import PCM_FORMAT

            frames = out.message["frames"]
            seconds = int(out.stamp)
            # WHY the SDK's own protobuf channel, like the camera's: no base64, and the samples go out as they came in
            self._channel(out.topic, "audio").log(
                RawAudio(timestamp=Timestamp(sec=seconds, nsec=int((out.stamp - seconds) * 1e9)), data=frames.pcm,
                         format=PCM_FORMAT, sample_rate=frames.sample_rate, number_of_channels=frames.channels),
                log_time=log_time)
            self.stats["messages"] += 1
            return
        if out.kind == "event":
            name, fields = out.message["name"], out.message["fields"]
            pairs = ((EVENTS_TOPIC, KNOWN_SCHEMAS[EVENT_TYPE], event_message(name, out.stamp, out.stamp, fields)),
                     (LOG_TOPIC, KNOWN_SCHEMAS[LOG_TYPE], log_message(name, out.stamp, fields)))
        else:
            pairs = ((out.topic, out.schema, out.message),)
        for topic, schema, message in pairs:
            self._channel(topic, schema).log(dumps_json(message).encode(), log_time=log_time)
            self.stats["messages"] += 1

    def _channel(self, topic: str, schema: Any) -> Any:
        with self._lock:  # the flusher thread and the taps' threads create channels: one per topic, never two
            return self._channels.get(topic) or self._new_channel(topic, schema)

    def _new_channel(self, topic: str, schema: Any) -> Any:
        if schema == "image":
            from foxglove.channels import CompressedImageChannel

            channel = CompressedImageChannel(topic, context=self.context)
        elif schema == "audio":
            from foxglove.channels import RawAudioChannel

            channel = RawAudioChannel(topic, context=self.context)
        else:
            import json

            channel = self._foxglove.Channel(
                topic, schema=self._foxglove.Schema(name=schema["title"], encoding="jsonschema", data=json.dumps(schema).encode()),
                message_encoding="json", context=self.context)
        self._channels[topic] = channel
        return channel

    def close(self) -> None:
        self._stop.set()
        self._flusher.join(timeout=2.0)
        self.flush()
        if self.gateway is not None:
            try:
                self.gateway.stop()
            except Exception:  # noqa: BLE001
                pass
        self.server.stop()


# ── the low-rate tier as run/1.x MCAP (added 2026-12-07, adds-only) ───────────────────────────────────────────────────


@dataclass(frozen=True, slots=True)
class LowTier:
    """What runs.record(fidelity=...) reads: the low tier's per-entity rate (run.json fidelity {"tier": "low", rate_hz})."""

    rate_hz: float


class LowRateRunSink(Sink):
    """The always-on low-rate log ALSO as a run/1.x low-tier run, one per `rotate_s` of record time, on the live topics.

    WHY (Zach, 2026-12-07, "click the device, see all its history"): Foxglove indexes MCAP only, and the .rrd low-rate log
    cannot be converted with stock tools; so the recorder writes the same thinned stream as MCAP at the source. The topics
    and schema names are FoxgloveTopics', the live backend's, so one layout reads the live robot and its timeline:
    /servo/state, /servo/command, /servo/target, /devices/<device>, /events + /log, cameras. `robot` makes the catalog
    (catalog.robot_of_run) put it under the robot's device, where hub.sync uploads it as the continuous low tier.

    Thinning is per SOURCE entity before the mapping (each board, each camera, as LowRateSink thins): `rate_hz` for values,
    one frame per `image_every_s` per camera. WHY one picture a minute at most: images were ~97 % of the 0.2 Hz .rrd, and
    Foxglove Pro stores 1 TB in all; a frame a minute keeps a camera glance on the timeline for ~0.1 GB/day per camera.
    Events and state changes are never thinned. The .rrd LowRateSink is unchanged beside it.
    """

    def __init__(self, root: str | Path, *, robot: str, rig: str = "", backend: str = "real", kind: str = "dev",
                 rate_hz: float = 2.0, image_every_s: float = 60.0, rotate_s: float = 3600.0) -> None:
        self.root = Path(root)
        self.robot = robot
        self.rig = rig or robot
        self.backend = backend
        self.kind = kind
        self.rate_hz = float(rate_hz)
        self.image_rate_hz = 1.0 / float(image_every_s) if image_every_s > 0 else 0.0
        self.rotate_s = float(rotate_s)
        self.topics = FoxgloveTopics(self._log, stamp_now=False)
        self._last_kept: dict[str, float] = {}
        self._run: Any = None
        self._run_start = 0.0
        self.runs: list[Path] = []
        self._lock = threading.RLock()

    def write(self, record: Record) -> None:
        if record.kind != "log" or record.static:
            return
        with self._lock:
            if not keep_at_rate(self._last_kept, record, self.rate_hz, self.image_rate_hz):
                return
            if self._run is None or record.clock - self._run_start >= self.rotate_s:
                self._rotate(record.clock)
            self.topics.write(record)

    def _rotate(self, clock: float) -> None:
        from data_recorder import runs

        self._close_run()
        # WHY kind "dev" and tier low: retention follows fidelity.tier, and a low-tier chunk is never retired (RUN_FOLDER.md)
        self._run = runs.record(f"lowrate {self.rig}", kind=self.kind, robot=self.robot, backend=self.backend, root=self.root,
                                live=False, fidelity=LowTier(self.rate_hz), prethinned=True,
                                # WHY the first record's clock when it is a wall time: the run belongs to the day its data
                                # is from (a backfill, a lagging tap), not the day it was written; a sim's own t is not a date
                                started=clock if clock >= runs.RELATIVE_BELOW_S else None,
                                tags={"source": "data-recorder lowrate", "rig": self.rig,
                                      "image_every_s": f"{1.0 / self.image_rate_hz:g}" if self.image_rate_hz else "off"})
        self._run_start = clock
        self.runs.append(self._run.path)

    def _log(self, out: TopicMessage) -> None:
        from data_recorder import runs

        run = self._run
        if run is None:
            return
        if out.kind == "event":
            run.event(out.message["name"], t=out.stamp, **out.message["fields"])
        elif out.kind == "image":
            run.log(out.topic, {"timestamp": runs.foxglove_time(out.stamp), "frame_id": out.message["frame_id"],
                                "data": base64.b64encode(out.message["data"]).decode("ascii"), "format": out.message["format"]},
                    t=out.stamp, schema=runs.KNOWN_SCHEMAS[runs.IMAGE_TYPE])
        else:
            run.log(out.topic, dict(out.message), t=out.stamp, schema=out.schema)

    def _close_run(self) -> None:
        if self._run is not None:
            self.topics.flush()
            self._run.close()
            self._run = None

    def close(self) -> None:
        with self._lock:
            self._close_run()


def open_in_foxglove(websocket_url: str, layout_id: str | None = None) -> str:
    """The app.foxglove.dev link that opens `websocket_url` (docs.foxglove.dev "Shareable links": `/~/view` is the signed-in
    org, `ds=foxglove-websocket`, `ds.url` URL-encoded, optional `layoutId`). Opening it is the person's click: nothing here
    launches a browser."""
    from urllib.parse import quote

    link = f"https://app.foxglove.dev/~/view?ds=foxglove-websocket&ds.url={quote(websocket_url, safe='')}"
    return link + (f"&layoutId={quote(layout_id, safe='')}" if layout_id else "")
