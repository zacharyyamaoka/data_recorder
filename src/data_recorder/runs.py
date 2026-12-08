"""One folder per robot run under one root — the `run/1` contract (docs/RUN_FOLDER.md).

    from data_recorder.runs import record

    with record("real-play sine_07", kind="dev", deployment="pendulum_can11", backend="real") as run:
        run.log("/joints/revolute_5", {"position": 0.31}, t=0.01)    # a dict, a robot_msgs value or an array
        run.attach("arm.urdf")

The recorder picks the run id, the folder, the shards, the git sha and host, and writes `run.json` at open and at close.
`catalog()` rebuilds the list of runs from disk (no database), `update()` is the one edit anyone may make after close.

WHY JSON-encoded MCAP via the stock `mcap` package (Foxglove's): Zach picked R2, "mcap in the folder" (2026-11-30); JSON
with a jsonschema per channel opens in Foxglove and any MCAP reader without a ROS typestore, and robot_msgs values
already round-trip through `to_dict()`. A CDR/ROS encoding can come later as `run/2` if a consumer needs it.
"""

from __future__ import annotations

import dataclasses
import bisect
import functools
import heapq
import json
import math
import queue
import threading
import warnings
import os
import re
import secrets
import shutil
import socket
import subprocess
import time
from collections.abc import Iterator, Mapping
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np
from mcap.reader import make_reader
from mcap.records import Channel as McapChannel, Message as McapMessage
from mcap.stream_reader import StreamReader
from mcap.writer import CompressionType, Writer

SCHEMA = "run/1"
# run/1.1 (docs/peps/0001-run-1.1-time-chunks-and-events.md): additive, so the schema string stays "run/1" and
# storage-monitor's exact-match reader keeps retiring new runs; "minor": 1 marks the time chunks, events and tiers.
MINOR = 1
# WHY 60 s chunks of LOG time, aligned to floor(t / 60): rosbag2 splits by duration the same way; on the epoch clock
# chunk edges are whole UTC minutes, so chunks of different runs and robots line up for stitched reads and upload; an
# event ±2 s touches at most two files; a crash leaves only one footerless file. Log time, not wall time, so a sim that
# runs 10 min of sim time in 5 s still gets ten chunks. None = the run/1 writer (one shard until SPLIT_BYTES).
CHUNK_S: float | None = 60.0
EVENTS_TOPIC = "/events"
# run/1.2 (PEP 0001 §6): a producer t below this (s) is run-relative and stored as t0_epoch + t; 1e9 s is Sept 2001, so
# no real epoch stamp is below it and no run is that long. Readers apply the same rule to runs written before.
RELATIVE_BELOW_S = 1e9
EVENT_TYPE = "data_recorder/Event"
# run/1.3 (2026-12-07, additive like run/1.2, so `minor` stays 1): every run.event() is ALSO a foxglove.Log message on /log.
# WHY: one schema per topic, live and history alike (Zach, 2026-12-07: the same Foxglove layout on the live robot and on the
# device's history timeline). The Log panel needs foxglove.Log; /events keeps data_recorder/Event for the StateTransitions
# markers and every reader of run/1.1. The live FoxgloveSink publishes the same two messages, built by the same functions.
LOG_TOPIC = "/log"
LOG_TYPE = "foxglove.Log"
IMAGE_TYPE = "foxglove.CompressedImage"
# foxglove.Log levels (docs.foxglove.dev message-schemas/log-level): UNKNOWN 0, DEBUG 1, INFO 2, WARNING 3, ERROR 4, FATAL 5
LOG_LEVELS = {"TRACE": 1, "DEBUG": 1, "INFO": 2, "WARN": 3, "WARNING": 3, "ERROR": 4, "CRITICAL": 5, "FATAL": 5}
_TIME_SCHEMA = {"type": "object", "title": "time", "properties": {"sec": {"type": "integer", "minimum": 0},
                                                                  "nsec": {"type": "integer", "minimum": 0, "maximum": 999999999}}}
# The JSON schemas of the two Foxglove well-known types written as JSON (github.com/foxglove/foxglove-sdk schemas/jsonschema).
# WHY the real schema, not {"title", "type": "object"}: Foxglove picks a panel by schema NAME, and decodes `data` of a
# CompressedImage from base64 only when its schema says contentEncoding base64.
KNOWN_SCHEMAS: dict[str, dict[str, Any]] = {
    LOG_TYPE: {"title": LOG_TYPE, "description": "A log message", "type": "object", "properties": {
        "timestamp": _TIME_SCHEMA,
        "level": {"title": "foxglove.LogLevel", "description": "Log level",
                  "oneOf": [{"title": name, "const": value} for name, value in
                            (("UNKNOWN", 0), ("DEBUG", 1), ("INFO", 2), ("WARNING", 3), ("ERROR", 4), ("FATAL", 5))]},
        "message": {"type": "string"}, "name": {"type": "string"}, "file": {"type": "string"},
        "line": {"type": "integer", "minimum": 0}}},
    IMAGE_TYPE: {"title": IMAGE_TYPE, "description": "A compressed image", "type": "object", "properties": {
        "timestamp": _TIME_SCHEMA, "frame_id": {"type": "string"},
        "data": {"type": "string", "contentEncoding": "base64"}, "format": {"type": "string"}}},
    EVENT_TYPE: {"title": EVENT_TYPE, "description": "A run event (run/1.1): name, [start, end] in epoch s, fields",
                 "type": "object", "properties": {"name": {"type": "string"}, "start": {"type": "number"},
                                                  "end": {"type": "number"}, "fields": {"type": "object"}}},
}
EVENTS_FILE = "events.jsonl"
TIERS = ("full", "low")
# chunks.jsonl state -> robot_msgs Availability (run/1.2: "uploaded" by Upload/Download, "retired" by Storage Monitor;
# "deleted" is the Storage Monitor draft's first spelling of "retired", "at_edge" the downloader's never-uploaded).
CHUNK_STATE_AVAILABILITY = {"uploaded": "in_pool", "retired": "retired", "deleted": "retired", "at_edge": "at_edge"}
CHUNK_STATES_FILE = "chunks.jsonl"  # draft run/1.2: storage-monitor / uploader append {"path", "state": local|uploaded|deleted}
# WHY 128 KiB MCAP chunks inside each 60 s file (measured 2026-12-01, superseding the 1 MiB mcap default): a window read
# decodes every record of each MCAP chunk it touches in mcap's pure-Python parser, so smaller chunks waste less. Same
# 3-run corpus, query("grasp", fail, pad 2 s): 1 MiB 150 ms, 256 KiB 120 ms, 128 KiB 83 ms, for +1.4 % on disk; and
# shorter compression bursts on the writer thread.
MCAP_CHUNK_BYTES = 128 * 1024
# WHY /archive/datasets/runs, not /archive/runs: /archive itself is root-owned (a sudo step for every machine), datasets/ is
# the user's, on the same ZFS bulk drive, next to the existing recorder output (bam_rig/recorder). Amended 2026-11-30.
DEFAULT_ROOT = "/archive/datasets/runs"
KINDS = ("dev", "fault", "evidence", "calibration", "sim")
EDITABLE = ("kind", "keep", "tags")
CRASHED_AFTER_S = 10 * 60
SPLIT_BYTES = 2 * 1024**3  # contract: split past ~2 GiB of message payload (before zstd, so shards land under it)
PRODUCER = "data_recorder 0.1"
# WHY flush every second: mcap buffers a 1 MiB chunk in memory, so an open run's file was a 42-byte header and a crash
# lost everything (found by the robot-dashboard session, 2026-11-30). One second of data is the most a crash can lose.
FLUSH_EVERY_S = 1.0
# WHY a small queue that WAITS when full (ruler v2, S006, 2026-11-30): a sim logging faster than the writer built a
# ~146 s backlog with a 200k queue, and a SIGKILL lost all of it. A 1 kHz robot loop never fills 10k; a faster producer
# is slowed to the writer's pace (run.json backpressure_s) and a crash loses at most what the queue holds (< 1 s).
QUEUE_MAX = 5_000  # messages waiting for the writer thread (S007: 10k of camera-heavy messages took > 1 s to drain)
# WHY flush on idle: after a burst the backlog drained but sat unflushed until the 1 s tick, and a crash in between lost
# up to 8.8 s of a sim's log time (ruler v2, S007). The writer flushes once nothing new has come for IDLE_FLUSH_S.
IDLE_FLUSH_S = 0.1
# WHY the policy follows the backend (2026-11-30): a robot's log() must never wait (Zach's top concern), so on a real
# backend a full queue drops, counts (run.json dropped_messages) and records the dropped span as a `missing` gap; a sim
# is not a robot and its record must be complete (ruler v2 checks every message), so there a full queue waits.
# None = by backend; "drop" or "block" forces one for every run.
QUEUE_FULL: str | None = None
# A real robot's queue is large: it is the buffer that rides out a disk hiccup without dropping (a 1 kHz robot never
# fills it otherwise); a sim's is small: it waits, and a crash loses at most what the queue holds.
DROP_QUEUE_MAX = 100_000
WAITING_BACKENDS = ("sim", "mujoco", "kin", "twin")
YIELD_EVERY_S = 0.0002  # the writer hands the GIL back after this much work (a 100 us caller budget, not per message)
OPEN_CHUNKS = 2  # the newest chunks kept open for out-of-order messages
OPEN_WALL_S = 2.0  # and any chunk written to in the last 2 s of wall time
CLOSE_BUDGET_S = 2.0  # close(): what live views get, together, whatever a viewer does
MCAP_MAGIC = b"\x89MCAP0\r\n"


# ---------------------------------------------------------------- where


def roots() -> list[Path]:
    """Every root, the writer's first: `$ROBOT_RUNS_ROOT` (default /archive/datasets/runs), then `~/.config/robot-runs/roots`."""
    first = Path(os.environ.get("ROBOT_RUNS_ROOT", DEFAULT_ROOT)).expanduser()
    found = [first]
    listed = Path(os.environ.get("ROBOT_RUNS_ROOTS_FILE", "~/.config/robot-runs/roots")).expanduser()
    if listed.is_file():
        for line in listed.read_text().splitlines():
            line = line.strip()
            if line and not line.startswith("#"):
                path = Path(line).expanduser()
                if path not in found:
                    found.append(path)
    return found


def slug(name: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-")[:40].strip("-") or "run"


def _ns_of(seconds: float) -> int:
    return int(round(float(seconds) * 1e9))


def _utc_iso(stamp: float) -> str:
    return datetime.fromtimestamp(stamp, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.") + f"{int(stamp % 1 * 1000):03d}Z"


def _git(cwd: Path) -> dict[str, Any] | None:
    def run(*args: str) -> str:
        return subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True, timeout=5, check=True).stdout.strip()

    try:
        top = Path(run("rev-parse", "--show-toplevel"))
        return {"repo": top.name, "sha": run("rev-parse", "--short=9", "HEAD"),
                "dirty": bool(run("status", "--porcelain", "--untracked-files=no"))}
    except (OSError, subprocess.SubprocessError):
        return None


# ---------------------------------------------------------------- encoding


def _plain(value: Any) -> Any:
    """A JSON-ready tree: robot_msgs values via to_dict(), dataclasses, numpy arrays and scalars as lists and numbers."""
    if hasattr(value, "to_dict") and callable(value.to_dict):
        return _plain(value.to_dict())
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return _plain(dataclasses.asdict(value))
    if isinstance(value, Mapping):
        return {str(k): _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


def _json_safe(tree: Any) -> Any:
    """`tree` with every NaN / +-Infinity float replaced by None. WHY: json.dumps writes bare `NaN`, which is not JSON; a
    strict reader (Foxglove's) rejects the whole message (measured 2026-12-07: every /servo/state of the newest five-bar sim
    run held one, for a joint not sampled that tick). null keeps the array's shape and reads back as NaN in a float array."""
    if isinstance(tree, float):
        return tree if math.isfinite(tree) else None
    if isinstance(tree, Mapping):
        return {key: _json_safe(value) for key, value in tree.items()}
    if isinstance(tree, (list, tuple)):
        return [_json_safe(value) for value in tree]
    return tree


def dumps_json(tree: Any, **options: Any) -> str:
    """Strict JSON (allow_nan=False): non-finite floats become null. The fast path costs nothing when there are none."""
    try:
        return json.dumps(tree, allow_nan=False, **options)
    except ValueError:
        return json.dumps(_json_safe(tree), allow_nan=False, **options)


def foxglove_time(stamp: float) -> dict[str, int]:
    seconds = math.floor(stamp)
    nanos = min(int(round((stamp - seconds) * 1e9)), 999_999_999)
    return {"sec": int(seconds), "nsec": nanos}


def event_message(name: str, start: float, end: float, fields: Mapping[str, Any]) -> dict[str, Any]:
    """The /events message (data_recorder/Event), the one shape for a run's MCAP and the live Foxglove backend."""
    return {"_type": EVENT_TYPE, "name": str(name), "start": start, "end": end, "fields": dict(fields)}


def log_message(name: str, stamp: float, fields: Mapping[str, Any]) -> dict[str, Any]:
    """The /log message (foxglove.Log) for an event: `fields["text"]` (else the name and its fields) at `fields["level"]`."""
    text = fields.get("text")
    if text is None:
        rest = ", ".join(f"{key}={value}" for key, value in fields.items() if key not in ("level", "source"))
        text = f"{name}: {rest}" if rest else str(name)
    level = LOG_LEVELS.get(str(fields.get("level", "INFO")).upper(), 2)
    return {"_type": LOG_TYPE, "timestamp": foxglove_time(stamp), "level": level, "message": str(text), "name": str(name),
            "file": str(fields.get("source", "")), "line": 0}


def _type_name(value: Any) -> str:
    if isinstance(value, Mapping):
        return str(value.get("_type", "json"))
    return type(value).__name__


# ---------------------------------------------------------------- writing


class _Shard:
    """One open MCAP file of a run, owned by the writer thread."""

    def __init__(self, path: Path, chunk: int | None) -> None:
        self.path = path
        self.chunk = chunk
        self.handle = open(path, "wb")
        self.writer = Writer(self.handle, compression=CompressionType.ZSTD, chunk_size=MCAP_CHUNK_BYTES)
        self.writer.start(profile="", library=PRODUCER)
        self.schemas: dict[str, int] = {}
        self.channels: dict[str, int] = {}
        self.bytes = 0
        self.span: list[float] | None = None  # [t_start, t_end]: the ACTUAL min / max log time written (absolute s)
        self.topics: dict[str, int] = {}
        self.events: dict[str, int] = {}
        self.last_write = time.monotonic()
        self.dirty = False  # written since the last flush

    def add(self, topic: str, tree: Any, type_name: str, stamp_ns: int, sequence: int, schema_text: str | None = None) -> int:
        key = f"{topic}\0{type_name}"
        if key not in self.channels:
            if type_name not in self.schemas:
                schema = schema_text or json.dumps({"title": type_name, "type": "object" if isinstance(tree, Mapping)
                                                    else ["array", "number", "string", "boolean", "null"]})
                self.schemas[type_name] = self.writer.register_schema(name=type_name, encoding="jsonschema",
                                                                      data=schema.encode())
            self.channels[key] = self.writer.register_channel(topic=topic, message_encoding="json",
                                                              schema_id=self.schemas[type_name])
        data = dumps_json(tree, separators=(",", ":")).encode()  # WHY strict: never a bare NaN in a JSON message
        self.writer.add_message(channel_id=self.channels[key], log_time=stamp_ns, publish_time=stamp_ns, data=data,
                                sequence=sequence)
        seconds = stamp_ns / 1e9
        self.span = [seconds, seconds] if self.span is None else [min(self.span[0], seconds), max(self.span[1], seconds)]
        self.topics[topic] = self.topics.get(topic, 0) + 1
        self.bytes += len(data)
        self.last_write = time.monotonic()
        self.dirty = True
        return len(data)

    def flush(self) -> None:
        """Make what was written readable after a crash. Nothing to flush, nothing touched (an idle run's files keep
        their mtime, so a dead process still reads as crashed)."""
        if self.dirty:
            self.writer.flush()
            self.handle.flush()
            self.dirty = False

    def finish(self) -> dict[str, Any]:
        """Footer, close, and the run.json files[] entry (run/1.1 chunk summary, actual t range)."""
        self.writer.finish()
        self.handle.close()
        entry: dict[str, Any] = {"path": self.path.name, "bytes": self.path.stat().st_size, "format": "mcap"}
        if self.span is not None:
            entry["t_start"], entry["t_end"] = self.span
            entry["topics"] = dict(self.topics)
            entry["events"] = dict(self.events)
        return entry


_STOP = object()


class Run:
    """An open run. `log()` / `event()` from one thread; close it with the `with` block (or `close()`).

    WHY a writer thread (ruler v2's log_stall gate, 2026-11-30): `log()` used to encode, flush the MCAP every second and
    close shards on the caller, measured at p99.9 2.4 ms and 81 ms worst case under a slow disk and a stalled viewer,
    against a 100 us / 5 ms budget for a robot's control loop. Now the caller only snapshots the value and enqueues
    (never blocks: past QUEUE_MAX it drops and counts); the writer thread owns encoding, chunk routing, the 1 s flush,
    shard close, the sidecar and live fan-out, and yields the GIL after every message.

    WHY route by each message's own t (dashboard-session bug, 2026-11-30): with "chunks only move forward", one
    future-t event moved the writer to the last chunk and the t=0 samples after it piled in there. Each message now goes
    to the chunk of its own t; the newest OPEN_CHUNKS chunks (and any written to in the last OPEN_WALL_S) stay open; a
    chunk closes once the high-water mark is a chunk past it. A message for a chunk already closed is late: it goes into
    the oldest open chunk, is counted in run.json `late_messages`, and files[] t_start / t_end (the file's actual
    range) keep it findable by time.
    """

    def __init__(self, name: str, *, kind: str, deployment: str | None, robot: str | None, backend: str,
                 tags: Mapping[str, str] | None, keep: bool, root: Path | None, live: Any = None,
                 fidelity: Any = None, description: Mapping[str, str] | None = None, announce_live: bool = True,
                 prethinned: bool = False, started: float | None = None) -> None:
        if description is not None and not str(description.get("ref", "")).strip():
            raise ValueError(f"description needs a 'ref' (a robot_descriptions id or package path), got {description!r}")
        # WHY `started` (2026-12-08): a producer replaying records (a backfill, a lagging tap) opens the run later than
        # its data; the id, the date folder, started_utc and t0 must be the data's, or the catalog files it under today.
        self._started_given = started is not None
        self.started = time.time() if started is None else float(started)
        stamp = datetime.fromtimestamp(self.started, timezone.utc)
        self.run_id = f"{stamp:%Y%m%dT%H%M%SZ}-{slug(name)}-{secrets.token_hex(2)}"
        self.path = Path(root or roots()[0]) / f"{stamp:%Y-%m-%d}" / self.run_id
        self.path.mkdir(parents=True, exist_ok=False)
        self.manifest: dict[str, Any] = {
            "schema": SCHEMA, "run_id": self.run_id, "name": name, "kind": kind, "deployment": deployment,
            "robot": robot, "backend": backend, "started_utc": _utc_iso(self.started), "ended_utc": None,
            "git": _git(Path.cwd()), "host": socket.gethostname(), "producer": PRODUCER, "files": [],
            "bytes_total": 0, "keep": bool(keep), "tags": {str(k): str(v) for k, v in (tags or {}).items()},
            "minor": MINOR,
            # run/1.2: MCAP log_time is absolute epoch ns. A producer t below RELATIVE_BELOW_S is seconds from t0_epoch.
            "t0_epoch": self.started, "clock": None,
            # WHY a Fidelity means "low": the always-on log thins each topic to rate_hz; record() without one keeps all.
            "fidelity": {"tier": "low", "rate_hz": float(fidelity.rate_hz)} if fidelity is not None
            else {"tier": "full", "rate_hz": None},
        }
        if description is not None:  # run/1.1, optional: the hardware tree this run used (robot_model_viz levels)
            self.manifest["description"] = {"ref": str(description["ref"]),
                                            **({"version": str(description["version"])} if description.get("version") else {})}
        # WHY `prethinned`: the always-on recorder thins per SOURCE entity (each joint board, each camera) before it maps
        # them onto shared topics; thinning /servo/state again here would drop every board but one (sinks.LowRateRunSink).
        self._period = 1.0 / fidelity.rate_hz if fidelity is not None and fidelity.rate_hz > 0 and not prethinned else None
        self._drop_all = fidelity is not None and fidelity.rate_hz == 0 and not prethinned
        self._schemas: dict[str, str] = {name: json.dumps(schema) for name, schema in KNOWN_SCHEMAS.items()}
        self._last_kept: dict[str, float] = {}
        self._t0_ns = _ns_of(self.started)
        self._closed = False
        self._dropped = 0  # caller side: refused past QUEUE_MAX ("drop")
        self._backpressure_ns = 0  # caller side: time log() waited for room ("block")
        self._drops: list[list[float]] = []  # caller side: [t_start, t_end, messages] of dropped stretches (absolute s)
        # writer-thread state
        self._chunk_s = CHUNK_S
        self._open: dict[int | None, _Shard] = {}
        self._finished: list[dict[str, Any]] = []
        self._next_file = 1
        self._high_water: int | None = None
        self._closed_high: int | None = None  # the newest chunk index already closed
        self._late = 0
        self._warned_late = False
        self._sequence = 0
        self._last_flush = time.monotonic()
        self._failed: BaseException | None = None
        self._manifest_lock = threading.Lock()
        self._last_write = time.monotonic()
        # events.jsonl lines whose event is not flushed to its MCAP yet: (file name, line). WHY: written straight away,
        # a crash left the sidecar naming a chunk whose MCAP had lost the event (ruler v2 E1/chunk, S007).
        self._pending_lines: list[tuple[str, str]] = []
        self._flush_manifest()
        from data_recorder import live as live_sinks

        self.live = live_sinks.open_sinks(live_sinks.requested(live), run_id=self.run_id, name=name, announce=announce_live)
        self._queue: queue.SimpleQueue = queue.SimpleQueue()
        self._thread = threading.Thread(target=self._writer_loop, name=f"run-writer-{self.run_id}", daemon=True)
        self._thread.start()

    # ── the caller's side: snapshot, enqueue, return ─────────────────────────────────────────────

    def _enqueue(self, item: tuple, *, droppable: bool = True, seconds: float | None = None) -> None:
        if self._failed is not None:
            raise RuntimeError(f"run {self.run_id}: the writer failed: {type(self._failed).__name__}: {self._failed}")
        policy = QUEUE_FULL or ("block" if self.manifest["backend"] in WAITING_BACKENDS else "drop")
        if droppable and self._queue.qsize() >= (QUEUE_MAX if policy == "block" else DROP_QUEUE_MAX):
            if policy == "drop":
                self._dropped += 1
                at = self._absolute_ns(seconds) / 1e9 if seconds is not None else time.time()
                if self._drops and at - self._drops[-1][1] <= 1.0:
                    self._drops[-1][1] = max(self._drops[-1][1], at)
                    self._drops[-1][0] = min(self._drops[-1][0], at)
                    self._drops[-1][2] += 1
                else:
                    self._drops.append([at, at, 1])
                return
            began = time.perf_counter_ns()
            while self._queue.qsize() >= QUEUE_MAX and self._failed is None and self._thread.is_alive():
                time.sleep(0.0002)
            self._backpressure_ns += time.perf_counter_ns() - began
        self._queue.put(item)

    def backlog(self) -> int:
        """Messages handed to `log()` that the writer thread has not taken yet (added 2026-12-08). WHY public: a producer
        of large messages (audio.AudioRunSink) keeps its own small drop-oldest ring and feeds the run only while this is
        short, so a stalled disk cannot grow the run's queue by megabytes a second."""
        return self._queue.qsize()

    def log(self, topic: str, value: Any, *, t: float | None = None, schema: Mapping[str, Any] | None = None) -> None:
        """Write one message on `topic`. `t` is seconds (run-relative or epoch, the producer's clock); default wall time.
        `schema` (optional, a JSON schema with a `title`) names the message type and is registered as its MCAP schema, so a
        producer can write the very schema a live backend publishes (sinks.LowRateRunSink).

        Returns at once: the value is snapshotted here (a numpy array the caller then changes is not seen changed) and
        written by the writer thread. A low-fidelity run keeps at most `rate_hz` messages per second per topic."""
        if self._closed:
            raise RuntimeError(f"run {self.run_id} is closed")
        seconds = time.time() if t is None else float(t)
        if self._drop_all:
            return
        if self._period is not None:
            last = self._last_kept.get(topic)
            if last is not None and seconds - last < self._period - 1e-9:
                return
            self._last_kept[topic] = seconds
        tree = _plain(value)
        if schema is not None:
            type_name = str(schema["title"])
            if type_name not in self._schemas:
                self._schemas[type_name] = json.dumps(schema)
        else:
            type_name = _type_name(tree) if isinstance(tree, Mapping) else _type_name(value)
        self._enqueue(("m", topic, tree, type_name, seconds), seconds=seconds)

    def event(self, name: str, *, t: float | None = None, end: float | None = None, **fields: Any) -> RunEvent:
        """Mark that `name` happened at `t` (to `end`, default `t`), with `fields`: in the MCAP on /events and in
        `events.jsonl`, so `events()` and `query()` find it without reading the streams. Never thinned by fidelity.
        Returns at once; the returned RunEvent's `chunk` is None (the writer picks it; `events()` has it)."""
        if self._closed:
            raise RuntimeError(f"run {self.run_id} is closed")
        reserved = sorted(set(fields) & {"start", "chunk"})
        if reserved:
            raise ValueError(f"event field name(s) {reserved} are reserved (name, start, end, chunk)")
        start = time.time() if t is None else float(t)
        stop = start if end is None else float(end)
        if stop < start:
            raise ValueError(f"event {name!r}: end ({stop}) is before start ({start})")
        plain = _plain(dict(fields))
        start_ns, stop_ns = self._absolute_ns(start), self._absolute_ns(stop)
        # stored and returned as absolute epoch (run/1.2); an epoch t is kept as the very float the producer passed
        start_abs = start if start >= RELATIVE_BELOW_S else start_ns / 1e9
        stop_abs = stop if stop >= RELATIVE_BELOW_S else stop_ns / 1e9
        self._enqueue(("e", str(name), plain, start, start_abs, stop_abs), droppable=False)  # events never drop
        return RunEvent(self.run_id, self.path, str(name), start_abs, stop_abs, plain, None)

    def _absolute_ns(self, seconds: float) -> int:
        """run/1.2: a producer t below RELATIVE_BELOW_S is seconds since the run's t0; stored as absolute epoch ns.
        WHY integer addition: (t0 + t) in float loses ~0.25 us at epoch scale; t0_ns + round(t * 1e9) is exact, so a
        reader gives back exactly the t the producer passed."""
        return self._t0_ns + int(round(seconds * 1e9)) if seconds < RELATIVE_BELOW_S else int(round(seconds * 1e9))

    # ── the writer thread ─────────────────────────────────────────────────────────────────────────

    def _writer_loop(self) -> None:
        wait = max(FLUSH_EVERY_S / 4, 0.01)
        while True:
            try:
                item = self._queue.get(timeout=wait)
            except queue.Empty:
                item = None
            try:
                # WHY batches: a GIL hand-back per message cost a syscall each and capped the writer near 5k msg/s
                # (S006); now it writes for YIELD_EVERY_S, then yields, so the caller still waits at most that long.
                deadline = time.perf_counter() + YIELD_EVERY_S
                while item is not None:
                    if item is _STOP:
                        return
                    self._write_now(*item)
                    if time.perf_counter() >= deadline:
                        break
                    try:
                        item = self._queue.get_nowait()
                    except queue.Empty:
                        item = None
                now = time.monotonic()
                if now - self._last_flush >= FLUSH_EVERY_S:
                    self._flush_all()
                    self._close_idle()
                elif item is None and now - self._last_write >= IDLE_FLUSH_S and \
                        any(shard.dirty for shard in self._open.values()):
                    self._flush_all()  # gone idle: what came is on disk now, not at the next tick
            except BaseException as error:  # reported to the caller on its next log(); the run keeps what it wrote
                self._failed = error
                return
            # WHY yield: a Python writer thread holds the GIL up to the 5 ms switch interval, which alone would break the
            # caller's 100 us budget; sleep(0) hands it back at once.
            time.sleep(0)

    def _flush_all(self) -> None:
        for shard in list(self._open.values()):
            shard.flush()
        self._write_lines(None)
        self._last_flush = time.monotonic()

    def _write_lines(self, only: str | None) -> None:
        """Append the pending events.jsonl lines (all, or those of file `only`) once their MCAP is on disk."""
        ready = [line for name, line in self._pending_lines if only is None or name == only]
        if not ready:
            return
        self._pending_lines = [(name, line) for name, line in self._pending_lines if only is not None and name != only]
        with open(self.path / EVENTS_FILE, "a") as handle:
            handle.write("".join(line + "\n" for line in ready))

    def _write_now(self, kind: str, *payload: Any) -> None:
        if kind == "m":
            topic, tree, type_name, seconds = payload
            self._note_clock(seconds)
            self._put(topic, tree, type_name, self._absolute_ns(seconds), seconds)
        else:
            name, plain, producer_start, start_abs, stop_abs = payload
            self._note_clock(producer_start)
            record = event_message(name, start_abs, stop_abs, plain)
            shard = self._put(EVENTS_TOPIC, record, EVENT_TYPE, self._absolute_ns(producer_start), producer_start)
            shard.events[name] = shard.events.get(name, 0) + 1
            line = {"name": name, "start": start_abs, "end": stop_abs, "fields": plain, "chunk": shard.path.name}
            # the sidecar is the query index: it is written with the flush that makes its event durable, never before
            self._pending_lines.append((shard.path.name, dumps_json(line, separators=(",", ":"))))
            self._put(LOG_TOPIC, log_message(name, start_abs, plain), LOG_TYPE, self._absolute_ns(producer_start), producer_start)

    def _put(self, topic: str, tree: Any, type_name: str, stamp_ns: int, producer_seconds: float) -> _Shard:
        shard = self._route(stamp_ns / 1e9)
        shard.add(topic, tree, type_name, stamp_ns, self._sequence, self._schemas.get(type_name))
        self._last_write = time.monotonic()
        self._sequence += 1
        for sink in list(self.live):
            try:
                sink.log(topic, producer_seconds, tree, tree)
            except Exception as error:  # WHY: a live view is best-effort; the MCAP is the record and keeps going
                self.live.remove(sink)
                warnings.warn(f"live sink {type(sink).__name__} dropped: {type(error).__name__}: {error}", stacklevel=2)
        return shard

    def _route(self, seconds: float) -> _Shard:
        """The open shard for a message at `seconds` (absolute): its own chunk; the oldest open one if it is late."""
        chunk = math.floor(seconds / self._chunk_s) if self._chunk_s is not None else None
        shard = self._open.get(chunk)
        if shard is not None:
            if shard.bytes > SPLIT_BYTES:  # WHY payload bytes: the writer buffers chunks, tell() lags
                self._finish(chunk)
                return self._start(chunk)
            return shard
        if chunk is not None and self._closed_high is not None and chunk <= self._closed_high and self._open:
            self._late += 1
            if not self._warned_late:
                self._warned_late = True
                warnings.warn(f"run {self.run_id}: a message for t={seconds:.3f} arrived after its chunk closed (late);"
                              f" it is kept in the oldest open chunk and counted in run.json late_messages", stacklevel=2)
            return self._open[min(self._open)]
        return self._start(chunk)

    def _start(self, chunk: int | None) -> _Shard:
        if self._chunk_s is None and not self._finished and not self._open and self._next_file == 1:
            path = self.path / "run.mcap"  # the run/1 writer: one shard until SPLIT_BYTES
        else:
            path = self.path / f"run.{self._next_file:04d}.mcap"
            if self._chunk_s is None and (self.path / "run.mcap").exists() and self._next_file == 1:
                (self.path / "run.mcap").rename(path)  # run/1: renamed run.0001.mcap once a second shard is needed
                self._finished = [{**f, "path": path.name} if f["path"] == "run.mcap" else f for f in self._finished]
                self._next_file += 1
                path = self.path / f"run.{self._next_file:04d}.mcap"
        self._next_file += 1
        shard = _Shard(path, chunk)
        self._open[chunk] = shard
        if chunk is not None:
            self._high_water = chunk if self._high_water is None else max(self._high_water, chunk)
            self._close_idle()
        return shard

    def _finish(self, chunk: int | None) -> None:
        shard = self._open.pop(chunk)
        self._finished.append(shard.finish())
        self._write_lines(shard.path.name)  # its MCAP is closed and footered: its events are durable
        if chunk is not None:
            self._closed_high = chunk if self._closed_high is None else max(self._closed_high, chunk)
        self.manifest["files"] = sorted(self._finished, key=lambda f: f["path"])
        self._flush_manifest()  # a closed chunk is listed at once: uploadable, retirable

    def _close_idle(self) -> None:
        if self._high_water is None:
            return
        now = time.monotonic()
        for chunk in sorted(k for k in self._open if k is not None):
            if chunk <= self._high_water - OPEN_CHUNKS and now - self._open[chunk].last_write >= OPEN_WALL_S:
                self._finish(chunk)

    def _note_clock(self, seconds: float) -> None:
        clock = "relative" if seconds < RELATIVE_BELOW_S else "epoch"
        previous = self.manifest.get("clock")
        if previous != clock and previous != "mixed":
            self.manifest["clock"] = clock if previous is None else "mixed"
            self._flush_manifest()  # rare (once, or twice for a mixed run): a crashed run must know its clock

    # ── after-close edits and close ───────────────────────────────────────────────────────────────

    def attach(self, source: str | os.PathLike[str], name: str | None = None) -> Path:
        """Copy a file the run used (config, URDF, calibration) into `attachments/`."""
        target = self.path / "attachments" / (name or Path(source).name)
        target.parent.mkdir(exist_ok=True)
        shutil.copy2(source, target)
        return target

    def tag(self, key: str, value: str) -> None:
        self.manifest["tags"][str(key)] = str(value)

    def keep(self) -> None:
        self.manifest["keep"] = True

    def _flush_manifest(self) -> None:
        with self._manifest_lock:  # the writer thread and the caller both rewrite it
            _write_json(self.path / "run.json", self.manifest)

    def close(self, error: BaseException | None = None) -> None:
        """Write everything queued, close every chunk, write run.json. Live views get at most CLOSE_BUDGET_S between
        them, whatever a viewer does; the record never waits on one."""
        if self._closed:
            return
        self._closed = True
        self._queue.put(_STOP)
        self._thread.join()  # the final flush: what was logged is written (bounded by the backlog, never by a viewer)
        for chunk in list(self._open):
            self._finish(chunk)
        self._write_lines(None)
        self._close_live()
        if error is not None:
            self.manifest["tags"]["error"] = f"{type(error).__name__}: {error}"
        if self._failed is not None:
            self.manifest["tags"]["writer_error"] = f"{type(self._failed).__name__}: {self._failed}"
        files = sorted(self._finished, key=lambda f: f["path"])
        for extra in sorted(self.path.rglob("*")):
            if extra.is_file() and extra.suffix != ".mcap" and not extra.name.startswith("run.json"):
                files.append({"path": str(extra.relative_to(self.path)), "bytes": extra.stat().st_size,
                              "format": extra.suffix.lstrip(".") or "bin"})
        self.manifest["files"] = files
        self.manifest["bytes_total"] = sum(f["bytes"] for f in files)
        self.manifest["late_messages"] = self._late
        self.manifest["dropped_messages"] = self._dropped
        self.manifest["backpressure_s"] = round(self._backpressure_ns / 1e9, 6)
        if self._drops:  # what log() refused, so gaps() can say so (reason "missing")
            self.manifest["dropped"] = [{"t_start": a, "t_end": b, "messages": int(n)} for a, b, n in self._drops]
        # WHY not always now: a run stamped from its records (`started`) ends on that clock too, at its last message
        ended = max((float(f["t_end"]) for f in files if "t_end" in f), default=self.started) if self._started_given else time.time()
        self.manifest["ended_utc"] = _utc_iso(ended)
        self._flush_manifest()

    def _close_live(self) -> None:
        if not self.live:
            return
        closers = [threading.Thread(target=self._close_sink, args=(sink,), daemon=True) for sink in self.live]
        for closer in closers:
            closer.start()
        # WHY the sinks get CLOSE_BUDGET_S - 0.25 and we wait CLOSE_BUDGET_S + 0.25: a sink that gives up on a stalled
        # viewer must finish abandoning it (unhook Rerun's exit-time flush) before close() returns; with equal deadlines
        # close() sometimes returned first, the script exited, and Rerun's atexit flush hung on the viewer forever (1 run
        # in 4, 2026-11-30).
        deadline = time.monotonic() + CLOSE_BUDGET_S + 0.25
        for closer in closers:
            closer.join(max(0.0, deadline - time.monotonic()))

    @staticmethod
    def _close_sink(sink: Any) -> None:
        try:
            sink.close(timeout_s=CLOSE_BUDGET_S - 0.25)
        except TypeError:
            sink.close()
        except Exception:
            pass

    def __enter__(self) -> Run:
        return self

    def __exit__(self, kind, error, trace) -> None:
        self.close(error)


def record(name: str, *, kind: str = "dev", deployment: str | None = None, robot: str | None = None,
           backend: str = "real", tags: Mapping[str, str] | None = None, keep: bool = False,
           root: str | os.PathLike[str] | None = None, live: Any = None, fidelity: Any = None,
           description: Mapping[str, str] | None = None, announce_live: bool = True, prethinned: bool = False,
           started: float | None = None) -> Run:
    """Open a new run folder. `kind` decides retention and upload (dev, fault, evidence, calibration, sim).

    `live` streams the same log calls to a viewer while the run records (data_recorder.live): None = `$ROBOT_RUNS_LIVE`
    or "auto" (into the running data-recorder's Rerun viewer, silently nothing if it is down); "rerun", "spawn",
    "foxglove", a list of them, or False for file only.

    `fidelity` (a robot_msgs.data.Fidelity) makes this a low-tier run: each topic thinned to `rate_hz`, events kept.
    `description` = {"ref": <robot_descriptions id or package path>, "version": <sha or semver>} names the hardware tree
    the run used, so a per-level robot viewer can open it.
    `announce_live=False` keeps the live URLs off stderr (the caller prints them once itself); `prethinned=True` marks a
    low tier whose producer already thinned to `fidelity.rate_hz` (run.json says "low", log() keeps every message).
    `started` (epoch s) stamps the run from its data instead of now: its id, date folder, started_utc, t0 and, at close,
    ended_utc (its last message). For a producer whose records carry their own clock (the always-on low tier, a backfill).
    """
    return Run(name, kind=kind, deployment=deployment, robot=robot, backend=backend, tags=tags, keep=keep,
               root=Path(root) if root else None, live=live, fidelity=fidelity, description=description,
               announce_live=announce_live, prethinned=prethinned, started=started)


def _write_json(target: Path, payload: Mapping[str, Any]) -> None:
    # WHY a temp name per writer (2026-12-01): one shared run.json.tmp let two writers at once (the writer thread and
    # the caller; two processes calling update()) rename each other's temp away. Each rename is still atomic.
    tmp = target.with_name(f"{target.name}.{os.getpid()}.{threading.get_ident()}.tmp")
    tmp.write_text(dumps_json(payload, indent=2) + "\n")
    os.replace(tmp, target)


# ---------------------------------------------------------------- reading


@dataclasses.dataclass(frozen=True)
class Entry:
    """A run as the catalog sees it: its manifest plus what the disk says now."""

    path: Path
    manifest: Mapping[str, Any]
    bytes_on_disk: int
    last_change: float

    @classmethod
    def load(cls, path: Path) -> Entry:
        manifest = json.loads((path / "run.json").read_text())
        if manifest.get("schema") != SCHEMA:
            raise ValueError(f"{path}: not {SCHEMA}")
        # WHY stat each file once and skip what vanished: a recording run rewrites run.json through a temp file, and a
        # listing that caught the temp crashed catalog() when it was gone a moment later (2026-12-01).
        sizes, mtimes = 0, []
        for item in path.rglob("*"):
            try:
                stat = item.stat()
            except FileNotFoundError:
                continue
            if item.is_file() and not item.name.endswith(".tmp"):
                sizes += stat.st_size
                mtimes.append(stat.st_mtime)
        return cls(path, manifest, sizes, max(mtimes) if mtimes else (path / "run.json").stat().st_mtime)

    @property
    def run_id(self) -> str:
        return self.manifest["run_id"]

    @property
    def description(self) -> Mapping[str, str] | None:
        """The robot description the run used (run/1.1, optional), or None."""
        return self.manifest.get("description")

    @property
    def kind(self) -> str:
        return self.manifest["kind"]

    @property
    def handling_kind(self) -> str:
        """Unknown kinds are handled as evidence (kept)."""
        return self.kind if self.kind in KINDS else "evidence"

    @property
    def status(self) -> str:
        if self.manifest.get("ended_utc"):
            return "done"
        return "crashed" if time.time() - self.last_change > CRASHED_AFTER_S else "recording"


def catalog(search: Any = None) -> Iterator[Entry]:
    """Every run under every root, newest first; rebuilt from disk each call. A folder without a run/1 run.json is skipped.

    `search` is a list of roots to scan (default `roots()`), or a robot_msgs `Query`: then only the runs whose run-level
    fields it selects (robot, deployment, kind, tags, time, a run-level `where`)."""
    if _is_query(search):
        yield from (entry for entry in catalog() if search.matches(entry.manifest))
        return
    found: dict[str, Entry] = {}
    for base in search or roots():
        for manifest in sorted(Path(base).glob("*/*/run.json")):
            try:
                entry = Entry.load(manifest.parent)
            except (OSError, ValueError, KeyError):
                continue
            found.setdefault(entry.run_id, entry)
    yield from sorted(found.values(), key=lambda e: e.manifest["started_utc"], reverse=True)


def read_messages(path: str | os.PathLike[str]) -> Iterator[tuple[str, float, Any]]:
    """`(topic, t_seconds, value)` for every message of a run, across shards, in log-time order per shard.

    THE ONE EXCEPTION to "readers speak epoch" (PEP 0001 §6): `t` here is the producer's own clock, run-relative if it
    logged run-relative t (run.json clock "relative"; add run.json t0_epoch for epoch), epoch if it logged epoch. Every
    other reader (load, query, events, chunks, gaps, Message.t) is epoch seconds."""
    path = Path(path)
    manifest = json.loads((path / "run.json").read_text())
    # in time order (a planned future event may have opened run.0001.mcap for a later minute); retired ones skipped
    shards = [chunk.path for chunk in chunks(path)]
    minus_ns = _t0_ns(manifest) if manifest.get("clock") == "relative" else 0
    for shard in shards:
        if shard.exists():  # a chunk retired after close is a gap, not an error
            yield from _shard_messages(shard, minus_ns)


def _shard_messages(shard: Path, minus_ns: int = 0) -> Iterator[tuple[str, float, Any]]:
    """A closed shard in log-time order; a crashed one (no footer) in write order, up to its last whole chunk."""
    with open(shard, "rb") as handle:
        handle.seek(max(0, shard.stat().st_size - len(MCAP_MAGIC)))
        closed = handle.read() == MCAP_MAGIC and shard.stat().st_size > 2 * len(MCAP_MAGIC)
        handle.seek(0)
        if closed:
            for _, channel, message in make_reader(handle).iter_messages(log_time_order=True):
                yield channel.topic, (message.log_time - minus_ns) / 1e9, json.loads(message.data)
            return
        channels: dict[int, str] = {}
        try:
            for record in StreamReader(handle, skip_magic=False).records:
                if isinstance(record, McapChannel):
                    channels[record.id] = record.topic
                elif isinstance(record, McapMessage):
                    yield channels[record.channel_id], (record.log_time - minus_ns) / 1e9, json.loads(record.data)
        except Exception:  # the crash cut the file mid-record: what came before is all there is
            return


def update(path: str | os.PathLike[str], *, kind: str | None = None, keep: bool | None = None,
           tags: Mapping[str, str] | None = None) -> dict[str, Any]:
    """The one edit anyone may make after close: kind, keep, and tags (merged), by atomic rewrite."""
    target = Path(path) / "run.json"
    manifest = json.loads(target.read_text())
    if kind is not None:
        manifest["kind"] = kind
    if keep is not None:
        manifest["keep"] = bool(keep)
    if tags:
        manifest["tags"].update({str(k): str(v) for k, v in tags.items()})
    _write_json(target, manifest)
    return manifest


# ---------------------------------------------------------------- run/1.1: chunks, events, stitched reads (PEP 0001)


@dataclasses.dataclass(frozen=True)
class RunEvent:
    """One `run.event()`: `name` from `start` to `end` (s, the run's log clock) with its `fields`, and the chunk file
    that holds it."""

    run_id: str
    path: Path
    name: str
    start: float
    end: float
    fields: Mapping[str, Any]
    chunk: str | None

    def to_event(self):
        """As a `robot_msgs.data.Event`: trigger_id = name, number fields -> `values`, the rest -> `labels` as text.

        WHY a view, never a rename (robot_msgs PEP 0001): `fields` stays what the producer passed; numbers stay
        numbers so `values['force_n'] > 10` works in every box."""
        from robot_msgs.data import Event

        labels, values = [], []
        for key, value in self.fields.items():
            if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
                values.append((str(key), float(value)))
            else:
                labels.append((str(key), str(value)))
        return Event(trigger_id=self.name, start=self.start, end=self.end, labels=tuple(labels), values=tuple(values))


@dataclasses.dataclass(frozen=True)
class Chunk:
    """One MCAP file of a run and the log-time span it holds (s). `closed` = it has its footer (a crash leaves the
    last chunk open)."""

    path: Path
    t_start: float
    t_end: float
    closed: bool
    run_id: str = ""
    tier: str = "full"
    present: bool = True  # False: listed in run.json but not on disk (retired, offsite, or not in this cache)
    offset_ns: int = 0  # added to the file's log_time to make it absolute (non-zero only for pre-run/1.2 relative data)
    producer_t0_ns: int | None = None  # the producer logged run-relative t: Message.t = (t_ns - this) / 1e9
    topics: Mapping[str, int] | None = None  # messages per topic, from run.json (run/1.1, closed runs)
    events: Mapping[str, int] | None = None  # events per name, likewise


@dataclasses.dataclass(frozen=True)
class Gap:
    """Part of an asked-for window with no data here. `reason` is a robot_msgs `Availability` word (PEP 0001):
    "unrecorded" (no run covers it), "missing" (a listed chunk is not on disk and chunks.jsonl says nothing),
    "retired" (retention deleted it), "in_pool" (uploaded, not on this machine), "at_edge" (never left the robot: ask
    the robot for it). Before 2026-11-30 "in_pool" was spelled "offsite"."""

    start: float
    end: float
    reason: str
    run_id: str | None = None
    chunk: str | None = None

    @property
    def availability(self) -> str:
        return self.reason

    @property
    def range(self):
        """As a `robot_msgs.data.TimeRange`."""
        from robot_msgs.data import TimeRange

        return TimeRange(self.start, self.end)


class GapWarning(UserWarning):
    """`load()` read a window that is not all here; the message lists every `Gap`."""


class GapError(LookupError):
    """`load(on_gap="raise")` met a window that is not all here."""


class Message(tuple):
    """`(run_id, topic, t, value, tier)` plus `t_ns`, the exact MCAP log time (ns). `t` is epoch seconds, like every
    reader here except `read_messages()` (the clock boundary, PEP 0001 §6)."""

    __slots__ = ()

    def __new__(cls, run_id: str, topic: str, t_ns: int, value: Any, tier: str, t: float | None = None) -> Message:
        """`t_ns` is absolute epoch ns; `t` epoch seconds (pass `t` only to override, e.g. from a cache)."""
        return tuple.__new__(cls, (run_id, topic, t_ns / 1e9 if t is None else t, value, tier, t_ns))

    run_id = property(lambda self: self[0])
    topic = property(lambda self: self[1])
    t = property(lambda self: self[2])
    value = property(lambda self: self[3])
    tier = property(lambda self: self[4])
    t_ns = property(lambda self: self[5])

    def __repr__(self) -> str:
        return f"Message(run_id={self.run_id!r}, topic={self.topic!r}, t={self.t!r}, tier={self.tier!r}, value={self.value!r})"


@dataclasses.dataclass(frozen=True)
class Clip:
    """What `query()` returns per event: the event, the padded span, and the messages in it."""

    event: RunEvent
    start: float
    end: float
    messages: list[Message]
    gaps: list[Gap] = dataclasses.field(default_factory=list)


def _manifest(path: Path) -> dict[str, Any]:
    try:
        return json.loads((path / "run.json").read_text())
    except (OSError, ValueError):
        return {}


def _t0_ns(manifest: Mapping[str, Any]) -> int:
    """The run's t0 (epoch ns): run.json t0_epoch (run/1.2), else its started_utc (runs written before)."""
    if manifest.get("t0_epoch") is not None:
        return _ns_of(manifest["t0_epoch"])
    text = manifest.get("started_utc")
    if not text:
        return 0
    return _ns_of(datetime.fromisoformat(str(text).replace("Z", "+00:00")).timestamp())


def _producer_t0_ns(manifest: Mapping[str, Any], relative_data: bool) -> int | None:
    """Where the producer's t=0 sits (epoch ns) when it logged run-relative t, else None (it logged epoch)."""
    if manifest.get("clock") == "relative" or (relative_data and "t0_epoch" not in manifest):
        return _t0_ns(manifest)
    return None


def _shard_paths(path: Path, manifest: Mapping[str, Any]) -> list[Path]:
    """Every chunk run.json lists (present or not) and every MCAP on disk (an open run lists only its closed chunks)."""
    listed = [path / f["path"] for f in manifest.get("files", []) if f.get("format") == "mcap"]
    on_disk = [p for p in sorted(path.glob("run*.mcap")) if p not in listed]
    return sorted(listed + on_disk, key=lambda p: p.name)


def _is_closed(shard: Path) -> bool:
    size = shard.stat().st_size
    if size <= 2 * len(MCAP_MAGIC):
        return False
    with open(shard, "rb") as handle:
        handle.seek(size - len(MCAP_MAGIC))
        return handle.read() == MCAP_MAGIC


def _records(shard: Path) -> tuple[tuple[str, int, bytes], ...]:
    """A footerless chunk's records, scanned once per (path, size, mtime): an unchanged file is never re-read.

    WHY (G1 profile, 2026-12-01): one query called chunks() 26 times (gaps() per clip) and each streamed a crashed
    run's footerless chunk end to end, 0.63 s of a 1.6 s query. A growing (recording) file changes size, so it is
    re-scanned; a crashed one never changes. The cache holds 4 files at most."""
    stat = Path(shard).stat()
    return _records_cached(str(shard), stat.st_size, stat.st_mtime_ns)


@functools.lru_cache(maxsize=4)
def _records_cached(shard: str, size: int, mtime_ns: int) -> tuple[tuple[str, int, bytes], ...]:
    return tuple(_stream_records(Path(shard)))


def _stream_records(shard: Path) -> Iterator[tuple[str, int, bytes]]:
    """`(topic, log_time_ns, data)` of a footerless chunk in write order, up to the last whole record."""
    channels: dict[int, str] = {}
    with open(shard, "rb") as handle:
        try:
            for record in StreamReader(handle, skip_magic=False).records:
                if isinstance(record, McapChannel):
                    channels[record.id] = record.topic
                elif isinstance(record, McapMessage):
                    yield channels[record.channel_id], record.log_time, record.data
        except Exception:  # the crash cut the file mid-record: what came before is all there is
            return


def chunks(path: str | os.PathLike[str], include_missing: bool = False) -> list[Chunk]:
    """The run's MCAP files in order, each with the log-time span it holds (absolute epoch s, run/1.2). Spans come
    from run.json (closed runs), else the file's footer statistics, else (the crashed last chunk) a scan of it. Empty
    files are left out. A run written before run/1.2 with run-relative log times is offset by its start.

    A chunk run.json lists but the disk lacks (retired, offsite, a partial cache) is left out too, unless
    `include_missing`: then it is listed with `present=False` when run.json gives its span."""
    path = Path(path)
    manifest = _manifest(path)
    listed = {f["path"]: f for f in manifest.get("files", []) if f.get("format") == "mcap"}
    run_id = manifest.get("run_id", path.name)
    tier = (manifest.get("fidelity") or {}).get("tier", "full")
    t0_ns = _t0_ns(manifest)

    def make(shard: Path, raw_start_ns: int, raw_end_ns: int, closed: bool, **extra: Any) -> Chunk:
        relative = raw_end_ns < RELATIVE_BELOW_S * 1e9  # data from before run/1.2, stamped from the run's start
        offset = t0_ns if relative else 0
        return Chunk(shard, (raw_start_ns + offset) / 1e9, (raw_end_ns + offset) / 1e9, closed, run_id, tier,
                     offset_ns=offset, producer_t0_ns=_producer_t0_ns(manifest, relative), **extra)

    found = []
    for shard in _shard_paths(path, manifest):
        entry = listed.get(shard.name, {})
        spanned = "t_start" in entry and "t_end" in entry
        summary = {"topics": entry.get("topics"), "events": entry.get("events")}
        if not shard.exists():  # retired after close (draft run/1.2), offsite, or not in this cache: a gap
            if include_missing and spanned:
                found.append(make(shard, _ns_of(entry["t_start"]), _ns_of(entry["t_end"]), True, present=False,
                                  **summary))
            continue
        if spanned:
            found.append(make(shard, _ns_of(entry["t_start"]), _ns_of(entry["t_end"]), True, **summary))
            continue
        if _is_closed(shard):
            with open(shard, "rb") as handle:
                summary_record = make_reader(handle).get_summary()
            stats = summary_record.statistics if summary_record else None
            if stats is None or not stats.message_count:
                continue
            found.append(make(shard, stats.message_start_time, stats.message_end_time, True))
        else:
            times = [log_time for _, log_time, _ in _records(shard)]
            if times:
                found.append(make(shard, min(times), max(times), False))
    # time order, not file-number order: routing by each message's own t numbers files in creation order
    return sorted(found, key=lambda c: (c.t_start, c.path.name))


# WHY a 1 us slack: at epoch scale a float second has ~238 ns resolution, and an edge computed in floats (an event's
# absolute start minus a pad, a run-relative t plus t0) takes up to three roundings (~360 ns) away from the ns the
# writer stamped. It applies to choosing chunks as well as messages: a window starting 238 ns after a chunk's last
# message skipped that chunk and lost its edge message (1 run in 4, 2026-11-30). Edges are inclusive to within 1 us;
# real samples are never that close to an edge without being on it.
EDGE_SLACK_NS = 1000


def _ns(seconds: float) -> float:
    """A time edge in the writer's own nanoseconds. WHY: an edge at t means the message the writer stamped
    round(t * 1e9); comparing in seconds after log_time / 1e9 drops it 1 ulp early at epoch scale (1.8e9 s), so a clip
    lost the message sitting exactly on its padded edge (found by the Data Save/Load ruler v1, idea I-017)."""
    return seconds if math.isinf(seconds) else int(round(seconds * 1e9))


class _ChunkReader:
    """Reads one chunk's messages in a span; a closed chunk seeks with its MCAP chunk index, an open one is streamed."""

    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self.offset_ns = 0  # set by the caller from Chunk.offset_ns: file log_time + offset = absolute epoch ns

    def messages(self, start: float, end: float, topics: set[str] | None,
                 keep: Any = None) -> Iterator[tuple[str, int, Any]]:
        """`(topic, absolute log_time ns, value)` with start <= t <= end (absolute s). `keep(log_time)`, if given, is
        asked before a message is decoded (decoding is most of a read's cost)."""
        offset = self.offset_ns
        if _is_closed(self.path):
            lo = None if math.isinf(start) else max(0, _ns(start) - offset - EDGE_SLACK_NS)
            hi = None if math.isinf(end) else _ns(end) - offset + EDGE_SLACK_NS
            if hi is not None and hi < 0:
                return
            with open(self.path, "rb") as handle:
                for _, channel, message in make_reader(handle).iter_messages(
                        topics=sorted(topics) if topics is not None else None, starting_at=lo, ending_at=hi,
                        log_time_order=True):
                    if _ns(start) - EDGE_SLACK_NS <= message.log_time + offset <= _ns(end) + EDGE_SLACK_NS and \
                            (keep is None or keep(message.log_time + offset)):
                        yield channel.topic, message.log_time + offset, json.loads(message.data)
            return
        rows = [(topic, log_time + offset, data) for topic, log_time, data in _records(self.path)
                if (topics is None or topic in topics)
                and _ns(start) - EDGE_SLACK_NS <= log_time + offset <= _ns(end) + EDGE_SLACK_NS
                and (keep is None or keep(log_time + offset))]
        rows.sort(key=lambda row: row[1])  # write order is not log order; one chunk is at most a minute, sort it
        for topic, log_time, data in rows:
            yield topic, log_time, json.loads(data)


def _open_chunk(path: str | os.PathLike[str]) -> _ChunkReader:
    return _ChunkReader(Path(path))


def _select(selection: Any) -> list[Path]:
    """`runs=` as run folders: None = every run in the catalog; else run ids, folder paths or Entry values."""
    if selection is None:
        return [entry.path for entry in catalog()]
    if isinstance(selection, (str, os.PathLike, Entry)):
        selection = [selection]
    by_id: dict[str, Path] | None = None
    found: list[Path] = []
    for item in selection:
        if isinstance(item, Entry):
            found.append(item.path)
            continue
        candidate = Path(item)
        if (candidate / "run.json").is_file():
            found.append(candidate)
            continue
        if by_id is None:
            by_id = {entry.run_id: entry.path for entry in catalog()}
        if str(item) not in by_id:
            raise KeyError(f"no run {item!r} under {[str(r) for r in roots()]}")
        found.append(by_id[str(item)])
    return found


def _matches(fields: Mapping[str, Any], where: Mapping[str, Any] | None) -> bool:
    for key, wanted in (where or {}).items():
        if key not in fields:
            return False
        value = fields[key]
        if callable(wanted):
            try:
                if not wanted(value):
                    return False
            except Exception:
                return False
        elif value != wanted:
            return False
    return True


def _run_events(path: Path) -> list[RunEvent]:
    manifest = _manifest(path)
    run_id = manifest.get("run_id", path.name)
    sidecar = path / EVENTS_FILE
    t0 = _t0_ns(manifest) / 1e9

    def absolute(seconds: Any) -> float:  # events.jsonl from before run/1.2 may hold run-relative seconds
        seconds = float(seconds)
        return seconds + t0 if seconds < RELATIVE_BELOW_S else seconds

    found = []
    if sidecar.is_file():
        for line in sidecar.read_text().splitlines():
            try:
                row = json.loads(line)
            except ValueError:  # a crash mid-line: the lines before it stand
                continue
            found.append(RunEvent(run_id, path, row["name"], absolute(row["start"]), absolute(row["end"]),
                                  row.get("fields", {}), row.get("chunk")))
        return found
    for chunk in chunks(path):  # no sidecar (copied or trimmed folder): rebuild from the /events topic
        reader = _open_chunk(chunk.path)
        reader.offset_ns = chunk.offset_ns
        for _, _, value in reader.messages(float("-inf"), float("inf"), {EVENTS_TOPIC}):
            if isinstance(value, Mapping) and value.get("_type") == EVENT_TYPE:
                found.append(RunEvent(run_id, path, value["name"], absolute(value["start"]), absolute(value["end"]),
                                      value.get("fields", {}), chunk.path.name))
    return found


def events(name: str | None = None, where: Mapping[str, Any] | None = None, runs: Any = None) -> list[RunEvent]:
    """Every event named `name` (any if None) whose fields match `where` (equality, or a callable on the value), across
    `runs` (None = the whole catalog), in time order. Reads only `events.jsonl` sidecars. start / end are epoch s."""
    found = [event for path in _select(runs) for event in _run_events(path)
             if (name is None or event.name == name) and _matches(event.fields, where)]
    return sorted(found, key=lambda e: (e.start, e.run_id))


def _on_run_clock(window: Any, selected: list[Path]) -> tuple[float, float]:
    """`window` as absolute epoch s. A window of run-relative numbers (both ends below RELATIVE_BELOW_S) given for
    exactly one run is read on that run's clock, so a script that logged t from 0 can still ask for (10, 12)."""
    start, end = _span(window)
    if len(selected) == 1 and not math.isinf(start) and not math.isinf(end) and end < RELATIVE_BELOW_S:
        t0 = _t0_ns(_manifest(selected[0])) / 1e9
        return start + t0, end + t0
    return start, end


def _span(window: Any) -> tuple[float, float]:
    if window is None:
        return float("-inf"), float("inf")
    if hasattr(window, "start") and hasattr(window, "end"):
        return float(window.start), float(window.end)
    start, end = window
    return float(start), float(end)


def _merge_intervals(spans: list[tuple[float, float]]) -> list[tuple[float, float]]:
    merged: list[list[float]] = []
    for start, end in sorted(spans):
        if merged and start <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], end)
        else:
            merged.append([start, end])
    return [(a, b) for a, b in merged]


def _covered(log_time: int, spans: list[tuple[float, float]]) -> bool:
    return any(_ns(a) - EDGE_SLACK_NS <= log_time <= _ns(b) + EDGE_SLACK_NS for a, b in spans)


def load(window: Any = None, topics: Any = None, runs: Any = None, fidelity: str = "best",
         on_gap: str = "warn", by_clip: bool = False) -> Iterator[Any]:
    """Every message in `window` (`(start, end)` s inclusive, a RecordingRef, or None for all) on `topics` (None = all)
    — or, the outer API (robot_msgs PEP 0001), `window` is a robot_msgs `Query` (its clips' messages, or its `time`
    over the runs it selects; its topics and fidelity) or a robot_msgs `Clip` (that clip's span of its run), or a list
    of Clips. Many windows of a run are read in ONE pass: each chunk file once per call, not once per window.
    `by_clip=True` (a Query or Clips) yields `(clip, [messages])` pairs in clip order instead of one stream; a message
    inside two overlapping clips is in both.
    across `runs` (None = the catalog), as one stream in `t` order: stitched across chunks and runs, crashed runs
    included, opening only the chunks the window touches.

    Times are epoch seconds in and out (`window`, `Message.t`, `Message.t_ns` in ns): one clock across runs. A window
    of small numbers (both ends below 1e9) for exactly one run is read on that run's clock as a convenience.

    `fidelity`: "full" or "low" reads that tier only; "best" reads full-tier runs and fills in from low-tier runs only
    where no full-tier run covers that topic at that time (a full run covers its first-to-last message span).

    `on_gap`: a window that is not all here (`gaps()`) is never an empty success. "warn" (default) emits one
    GapWarning listing the gaps and yields what is here; "raise" raises GapError before yielding; "ignore" is silent.
    Nothing is ever invented for a gap.
    """
    if _is_query(window):
        if by_clip:
            clips = _query_clips(window, runs)
            yield from _load_clips(clips, topics if topics is not None else (list(window.topics) or None),
                                   window.fidelity, on_gap, by_clip=True, runs=runs)
            return
        yield from _load_query(window, runs, on_gap, topics)
        return
    if isinstance(window, (list, tuple)) and window and all(_is_clip(c) for c in window):
        yield from _load_clips(list(window), topics, fidelity, on_gap, by_clip=by_clip, runs=runs)
        return
    if _is_clip(window):  # its own run only, found within runs= when given
        yield from _load_clips([window], topics, fidelity, on_gap, by_clip=False, runs=runs)
        return
    if fidelity not in ("best", *TIERS):
        raise ValueError(f"fidelity must be 'best', 'full' or 'low', got {fidelity!r}")
    if on_gap not in ("warn", "raise", "ignore"):
        raise ValueError(f"on_gap must be 'warn', 'raise' or 'ignore', got {on_gap!r}")
    selected = _select(runs)
    start, end = _on_run_clock(window, selected)
    if on_gap != "ignore":
        holes = gaps((start, end) if window is not None else None, runs=selected, fidelity=fidelity)
        if holes:
            text = "; ".join(f"{g.reason} {g.start:.3f}-{g.end:.3f}" + (f" ({g.run_id} {g.chunk})" if g.chunk else "")
                             for g in holes)
            if on_gap == "raise":
                raise GapError(f"window not all here: {text}")
            import warnings

            warnings.warn(f"window not all here: {text}", GapWarning, stacklevel=2)
    yield from _load(start, end, topics, selected, fidelity)


def _load(start: float, end: float, topics: Any, selected: list[Path], fidelity: str) -> Iterator[Message]:
    wanted = None if topics is None else ({topics} if isinstance(topics, str) else set(topics))
    picked: list[Chunk] = []
    coverage: dict[str, list[tuple[float, float]]] = {}  # full-tier run spans per topic, for "best"
    full_runs: list[list[Chunk]] = []
    for path in selected:
        run_chunks = chunks(path)
        if not run_chunks:
            continue
        tier = run_chunks[0].tier
        if fidelity != "best" and tier != fidelity:
            continue
        if fidelity == "best" and tier == "full":
            full_runs.append(run_chunks)
        picked += [c for c in run_chunks
                   if _ns(c.t_end) + EDGE_SLACK_NS >= _ns(start) and _ns(c.t_start) - EDGE_SLACK_NS <= _ns(end)]
    low_in_play = fidelity == "best" and any(c.tier == "low" for c in picked)
    if low_in_play:
        for run_chunks in full_runs:
            span = (run_chunks[0].t_start, max(c.t_end for c in run_chunks))
            for topic in _run_topics(run_chunks):
                coverage.setdefault(topic, []).append(span)
        coverage = {topic: _merge_intervals(spans) for topic, spans in coverage.items()}

    def stream(chunk: Chunk) -> Iterator[Message]:
        reader = _open_chunk(chunk.path)
        reader.offset_ns = chunk.offset_ns
        for topic, log_time, value in reader.messages(start, end, wanted):
            if chunk.tier == "low" and low_in_play and _covered(log_time, coverage.get(topic, [])):
                continue  # a full-tier run has this stretch of this topic
            yield Message(chunk.run_id, topic, log_time, value, chunk.tier)

    # WHY a lazy k-way merge: open a chunk only once the merged stream reaches its t_start, so a long window over many
    # runs never holds every file open, and overlapping runs (or out-of-order writes) still come out in t order.
    pending = sorted(picked, key=lambda c: (c.t_start, c.run_id, c.path.name))
    heap: list[tuple[int, str, int, Message, Iterator[Message]]] = []
    order = 0
    while pending or heap:
        while pending and (not heap or _ns(pending[0].t_start) <= heap[0][0]):
            iterator = stream(pending.pop(0))
            first = next(iterator, None)
            if first is not None:
                heapq.heappush(heap, (first.t_ns, first.run_id, order, first, iterator))
                order += 1
        if not heap:
            continue
        _, _, _, message, iterator = heapq.heappop(heap)
        yield message
        following = next(iterator, None)
        if following is not None:
            heapq.heappush(heap, (following.t_ns, following.run_id, order, following, iterator))
            order += 1


def _run_topics(run_chunks: list[Chunk]) -> set[str]:
    found: set[str] = set()
    for chunk in run_chunks:
        if chunk.closed and _is_closed(chunk.path):
            with open(chunk.path, "rb") as handle:
                summary = make_reader(handle).get_summary()
            if summary is not None:
                found |= {channel.topic for channel in summary.channels.values()}
                continue
        found |= {topic for topic, _, _ in _records(chunk.path)}
    return found


def query(name: Any, where: Mapping[str, Any] | None = None, pad_s: Any = 0.0, topics: Any = None, runs: Any = None,
          fidelity: str = "best") -> list:
    """The outer API: `query(Query)` -> robot_msgs `Clip`s, one per selected event (or one per selected run for a
    query with no event condition), each with its `availability` and `gaps`; no messages (`load(clip)` reads them).

    Sugar, kept: `query("grasp", where={"outcome": "fail"}, pad_s=2)` -> local `Clip`s with their messages, one per
    event named `name` whose fields match `where`, its span widened by `pad_s` (s both sides, or a Window)."""
    if _is_query(name):
        return _query_clips(name, runs)
    if hasattr(pad_s, "before_s") and hasattr(pad_s, "after_s"):
        before, after = float(pad_s.before_s), float(pad_s.after_s)
    else:
        before = after = float(pad_s)
    found = events(name, where, runs)
    spans = [(event.path, event.start - before, event.end + after) for event in found]
    grouped = _read_windows(spans, topics, fidelity)  # one pass per chunk file, not per event
    return [Clip(event, start, end, messages, gaps((start, end), runs=[event.path], fidelity=fidelity))
            for event, (_, start, end), messages in zip(found, spans, grouped)]


def _chunk_states(path: Path) -> dict[str, str]:
    """The last state per chunk in `chunks.jsonl` (draft run/1.2; written by storage-monitor and the uploader)."""
    states: dict[str, str] = {}
    sidecar = path / CHUNK_STATES_FILE
    if sidecar.is_file():
        for line in sidecar.read_text().splitlines():
            try:
                row = json.loads(line)
                states[str(row["path"])] = str(row["state"])
            except (ValueError, KeyError, TypeError):
                continue
    return states


def gaps(window: Any, runs: Any = None, fidelity: str = "best") -> list[Gap]:
    if _is_query(window):
        return _query_gaps(window, runs)
    return _gaps(window, runs, fidelity)


def _gaps(window: Any, runs: Any = None, fidelity: str = "best") -> list[Gap]:
    """The parts of `window` with no data here, in time order: chunks run.json lists but the disk lacks (reason
    "missing", or "retired"/"offsite" from chunks.jsonl) and stretches no run covers ("unrecorded", only for a bounded
    window). Inside one run, chunk edges are not gaps: each chunk is taken to run until the next one starts.
    A missing chunk that another present run (or the low tier, for "best") covers is not a gap."""
    selected = _select(runs)
    start, end = _on_run_clock(window, selected)
    present: list[tuple[float, float]] = []
    missing: list[Gap] = []
    for path in selected:
        run_chunks = chunks(path, include_missing=True)
        if not run_chunks or (fidelity != "best" and run_chunks[0].tier != fidelity):
            continue
        states = _chunk_states(path)
        for index, chunk in enumerate(run_chunks):
            # WHY tile a run: a 50 Hz stream ends one chunk at 59.98 s and starts the next at 60.00 s; that is no gap.
            stop = run_chunks[index + 1].t_start if index + 1 < len(run_chunks) else chunk.t_end
            stop = max(stop, chunk.t_end)
            if chunk.present:
                present.append((chunk.t_start, stop))
            else:
                state = states.get(chunk.path.name)
                reason = CHUNK_STATE_AVAILABILITY.get(state or "", "missing")
                missing.append(Gap(chunk.t_start, stop, reason, chunk.run_id, chunk.path.name))
    covered = _merge_intervals(present)
    found: list[Gap] = []
    for path in selected:  # stretches log() dropped on a full queue: here in time, missing in content
        manifest = _manifest(path)
        for drop in manifest.get("dropped") or []:
            a, b = max(float(drop["t_start"]), start), min(float(drop["t_end"]), end)
            if b >= a:
                found.append(Gap(a, b, "missing", manifest.get("run_id", path.name), None))
    for gap in missing:
        for a, b in _subtract([(max(gap.start, start), min(gap.end, end))], covered):
            found.append(dataclasses.replace(gap, start=a, end=b))
    if not (math.isinf(start) or math.isinf(end)):
        known = _merge_intervals(present + [(g.start, g.end) for g in missing])
        found += [Gap(a, b, "unrecorded") for a, b in _subtract([(start, end)], known)]
    return sorted(found, key=lambda g: (g.start, g.run_id or ""))


def _subtract(spans: list[tuple[float, float]], holes: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """`spans` minus `holes` (both closed intervals); zero-length leftovers are dropped."""
    result = [(a, b) for a, b in spans if b > a]
    for h0, h1 in holes:
        next_result = []
        for a, b in result:
            if h1 <= a or h0 >= b:
                next_result.append((a, b))
                continue
            if a < h0:
                next_result.append((a, h0))
            if h1 < b:
                next_result.append((h1, b))
        result = next_result
    return result


# ---------------------------------------------------------------- the outer API (robot_msgs PEP 0001): Query in, Clip out


def _is_query(value: Any) -> bool:
    return type(value).__name__ == "Query" and hasattr(value, "matches") and hasattr(value, "sampled")


def _is_clip(value: Any) -> bool:
    return type(value).__name__ == "Clip" and hasattr(value, "run_id") and hasattr(value, "availability")


def _is_event_query(q: Any) -> bool:
    from robot_msgs.data import predicate

    return q.event is not None or q.region is not None or predicate.compile(q.where).uses_events


def _matching_runs(q: Any, runs: Any) -> list[tuple[Path, dict[str, Any]]]:
    found = []
    for path in _select(runs):
        manifest = _manifest(path)
        if q.matches(_on_log_clock(path, manifest)):
            found.append((path, manifest))
    return found


def _on_log_clock(path: Path, manifest: dict[str, Any]) -> dict[str, Any]:
    """`manifest` with started_utc / ended_utc replaced by the run's log-time span (from its chunks).

    WHY: a Query's `time` is on the log clock, the clock every window and event here uses; run.json's started_utc is
    the wall clock at open, which differs for a sim, a replay or a producer that logs its own clock."""
    spans = chunks(path, include_missing=True)
    if not spans:
        return manifest
    start, end = spans[0].t_start, max(c.t_end for c in spans)
    return {**manifest, "started_utc": _utc_iso(start).replace("Z", "+00:00"),
            "ended_utc": _utc_iso(end + 0.001).replace("Z", "+00:00")}


def _availability(span: tuple[float, float], holes: list[Gap]) -> str:
    """`here` when nothing is missing, else the availability that covers the most of the missing time."""
    if not holes:
        return "here"
    weight: dict[str, float] = {}
    for hole in holes:
        weight[hole.reason] = weight.get(hole.reason, 0.0) + max(0.0, hole.end - hole.start)
    return max(sorted(weight), key=lambda reason: weight[reason])


def _clip(run_id: str, path: Path, start: float, end: float, event: Any, fidelity: str):
    from robot_msgs.data import Clip as ClipMsg

    holes = _gaps((start, end), runs=[path], fidelity=fidelity)
    return ClipMsg(run_id=run_id, start=start, end=end, event=event, availability=_availability((start, end), holes),
                   gaps=tuple((hole.range, hole.reason) for hole in holes))


def _query_clips(q: Any, runs: Any) -> list:
    clips = []
    for path, manifest in _matching_runs(q, runs):
        run_id = manifest.get("run_id", path.name)
        if _is_event_query(q):
            for row in _run_events(path):
                event = row.to_event()
                if not q.matches(manifest, event) or not q.sampled(f"{run_id}:{event.start!r}"):
                    continue
                span = q.span(event)
                clips.append(_clip(run_id, path, span.start, span.end, event, q.fidelity))
            continue
        spans = chunks(path, include_missing=True)
        if not spans or not q.sampled(run_id):
            continue
        start, end = spans[0].t_start, max(c.t_end for c in spans)
        if q.time is not None:
            start, end = max(start, q.time.start), min(end, q.time.end)
            if end < start:
                continue
        clips.append(_clip(run_id, path, start, end, None, q.fidelity))
    return sorted(clips, key=lambda c: (c.start, c.run_id))


def _load_query(q: Any, runs: Any, on_gap: str, topics: Any = None) -> Iterator[Message]:
    topics = topics if topics is not None else (list(q.topics) or None)
    if not _is_event_query(q):
        selected = [path for path, _ in _matching_runs(q, runs)]
        window = (q.time.start, q.time.end) if q.time is not None else None
        yield from load(window, topics, selected, q.fidelity, on_gap)
        return
    yield from _load_clips(_query_clips(q, runs), topics, q.fidelity, on_gap, by_clip=False, runs=runs)


def _query_gaps(q: Any, runs: Any) -> list[Gap]:
    if _is_event_query(q):
        found = []
        for clip in _query_clips(q, runs):
            found += [Gap(span.start, span.end, where, clip.run_id) for span, where in clip.gaps]
        return sorted(found, key=lambda g: (g.start, g.run_id or ""))
    selected = [path for path, _ in _matching_runs(q, runs)]
    window = (q.time.start, q.time.end) if q.time is not None else None
    return _gaps(window, runs=selected, fidelity=q.fidelity)


# ---------------------------------------------------------------- many windows, one pass (I-004)


def _merge_streams(pending: list[tuple[int, str, str, Iterator[Message]]]) -> Iterator[Message]:
    """Lazy k-way merge by t_ns of streams that each start at a known t_ns: open a stream only when the merged output
    reaches its start (so a long read never holds every file open at once)."""
    pending = sorted(pending, key=lambda p: (p[0], p[1], p[2]))
    heap: list = []
    order = 0
    while pending or heap:
        while pending and (not heap or pending[0][0] <= heap[0][0]):
            _, _, _, iterator = pending.pop(0)
            first = next(iterator, None)
            if first is not None:
                heapq.heappush(heap, (first.t_ns, first.run_id, order, first, iterator))
                order += 1
        if not heap:
            continue
        _, _, _, message, iterator = heapq.heappop(heap)
        yield message
        following = next(iterator, None)
        if following is not None:
            heapq.heappush(heap, (following.t_ns, following.run_id, order, following, iterator))
            order += 1


def _read_spans(path: Path, spans: list[tuple[float, float]], topics: Any, fidelity: str) -> Iterator[Message]:
    """Every message of run `path` inside any of `spans` (absolute s, inclusive within EDGE_SLACK_NS), in t order,
    reading each chunk file ONCE over the stretch its spans cover. WHY (Upload/Download's S2b, 2026-11-30): ~700
    windows of a run were 700 load() calls, and each re-decompressed the same MCAP chunks (84 chunk decodes for 40
    windows); a training-set read is hundreds of windows per run."""
    merged = _merge_intervals([(a, b) for a, b in spans])
    if not merged:
        return iter(())
    wanted = None if topics is None else ({topics} if isinstance(topics, str) else set(topics))
    lo_ns = [_ns(a) - EDGE_SLACK_NS for a, _ in merged]
    hi_ns = [_ns(b) + EDGE_SLACK_NS for _, b in merged]
    pending = []
    for chunk in chunks(path):
        if fidelity in TIERS and chunk.tier != fidelity:
            continue
        c_lo, c_hi = _ns(chunk.t_start) - EDGE_SLACK_NS, _ns(chunk.t_end) + EDGE_SLACK_NS
        first = bisect.bisect_left(hi_ns, c_lo)  # the first span that ends at or after the chunk starts
        if first >= len(merged) or lo_ns[first] > c_hi:
            continue
        last = bisect.bisect_right(lo_ns, c_hi) - 1  # the last span that starts at or before the chunk ends
        start, end = max(merged[first][0], chunk.t_start), min(merged[last][1], chunk.t_end)

        def stream(chunk: Chunk = chunk, start: float = start, end: float = end) -> Iterator[Message]:
            reader = _open_chunk(chunk.path)
            reader.offset_ns = chunk.offset_ns
            def inside(log_time: int) -> bool:  # in a span, not in a hole between two (asked before decoding)
                k = bisect.bisect_right(lo_ns, log_time) - 1
                return k >= 0 and log_time <= hi_ns[k]

            for topic, log_time, value in reader.messages(start, end, wanted, keep=inside):
                yield Message(chunk.run_id, topic, log_time, value, chunk.tier)

        pending.append((_ns(chunk.t_start), chunk.run_id, chunk.path.name, stream()))
    return _merge_streams(pending)


def _read_windows(windows: list[tuple[Path, float, float]], topics: Any, fidelity: str) -> list[list[Message]]:
    """For each `(run path, start, end)` window, its messages; each run read in one pass (`_read_spans`)."""
    by_run: dict[Path, list[int]] = {}
    for index, (path, _, _) in enumerate(windows):
        by_run.setdefault(Path(path), []).append(index)
    found: list[list[Message]] = [[] for _ in windows]
    for path, indexes in by_run.items():
        order = sorted(indexes, key=lambda i: windows[i][1])
        starts = [_ns(windows[i][1]) - EDGE_SLACK_NS for i in order]
        longest = max(_ns(windows[i][2]) - _ns(windows[i][1]) for i in order) + 2 * EDGE_SLACK_NS
        for message in _read_spans(path, [(windows[i][1], windows[i][2]) for i in order], topics, fidelity):
            k = bisect.bisect_right(starts, message.t_ns) - 1
            while k >= 0 and message.t_ns - starts[k] <= longest:  # every window that holds it (overlaps share)
                i = order[k]
                if message.t_ns <= _ns(windows[i][2]) + EDGE_SLACK_NS:
                    found[i].append(message)
                k -= 1
    for messages in found:
        messages.sort(key=lambda m: (m.t_ns, m.topic))
    return found


def _load_clips(clips: list, topics: Any, fidelity: str, on_gap: str, *, by_clip: bool,
                runs: Any = None) -> Iterator[Any]:
    """robot_msgs Clips -> their messages, each run in one pass; one stream, or (clip, messages) pairs."""
    if on_gap not in ("warn", "raise", "ignore"):
        raise ValueError(f"on_gap must be 'warn', 'raise' or 'ignore', got {on_gap!r}")
    holes = [(clip.run_id, span, where) for clip in clips for span, where in clip.gaps]
    if holes and on_gap != "ignore":
        text = "; ".join(f"{where} {span.start:.3f}-{span.end:.3f} ({run_id})" for run_id, span, where in holes)
        if on_gap == "raise":
            raise GapError(f"window not all here: {text}")
        warnings.warn(f"window not all here: {text}", GapWarning, stacklevel=3)
    # WHY resolve within runs= when it is given (Upload/Download, 2026-12-01): through the catalog, a downloaded cache
    # outside $ROBOT_RUNS_ROOT raised KeyError, and a run id in both silently read the robot's copy, not the cache's.
    wanted = sorted({c.run_id for c in clips})
    if runs is not None:
        given = {_manifest(path).get("run_id", path.name): path for path in _select(runs)}
        absent = [run_id for run_id in wanted if run_id not in given]
        if absent:
            raise KeyError(f"clip run(s) {absent} are not among runs= ({sorted(given)})")
        paths = {run_id: given[run_id] for run_id in wanted}
    else:
        paths = dict(zip(wanted, _select(wanted)))
    if by_clip:
        grouped = _read_windows([(paths[c.run_id], c.start, c.end) for c in clips], topics, fidelity)
        yield from zip(clips, grouped)
        return
    pending = []
    by_run: dict[str, list[tuple[float, float]]] = {}
    for clip in clips:
        by_run.setdefault(clip.run_id, []).append((clip.start, clip.end))
    for run_id, spans in by_run.items():
        stream = _read_spans(paths[run_id], spans, topics, fidelity)
        pending.append((0, run_id, "", stream))
    yield from heapq.merge(*(p[3] for p in pending), key=lambda m: (m.t_ns, m.run_id, m.topic))
