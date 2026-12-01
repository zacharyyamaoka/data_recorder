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
import json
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


def _type_name(value: Any) -> str:
    if isinstance(value, Mapping):
        return str(value.get("_type", "json"))
    return type(value).__name__


# ---------------------------------------------------------------- writing


class Run:
    """An open run. `log()` from one thread; close it with the `with` block (or `close()`)."""

    def __init__(self, name: str, *, kind: str, deployment: str | None, robot: str | None, backend: str,
                 tags: Mapping[str, str] | None, keep: bool, root: Path | None, live: Any = None) -> None:
        self.started = time.time()
        stamp = datetime.fromtimestamp(self.started, timezone.utc)
        self.run_id = f"{stamp:%Y%m%dT%H%M%SZ}-{slug(name)}-{secrets.token_hex(2)}"
        self.path = Path(root or roots()[0]) / f"{stamp:%Y-%m-%d}" / self.run_id
        self.path.mkdir(parents=True, exist_ok=False)
        self.manifest: dict[str, Any] = {
            "schema": SCHEMA, "run_id": self.run_id, "name": name, "kind": kind, "deployment": deployment,
            "robot": robot, "backend": backend, "started_utc": _utc_iso(self.started), "ended_utc": None,
            "git": _git(Path.cwd()), "host": socket.gethostname(), "producer": PRODUCER, "files": [],
            "bytes_total": 0, "keep": bool(keep), "tags": {str(k): str(v) for k, v in (tags or {}).items()},
        }
        self._shards: list[Path] = []
        self._handle = None
        self._writer: Writer | None = None
        self._schemas: dict[str, int] = {}
        self._channels: dict[str, int] = {}
        self._sequence = 0
        self._shard_bytes = 0
        self._last_flush = time.monotonic()
        self._closed = False
        self._flush_manifest()
        from data_recorder import live as live_sinks

        self.live = live_sinks.open_sinks(live_sinks.requested(live), run_id=self.run_id, name=name)

    # -- shards: run.mcap, renamed run.0001.mcap once a second shard is needed (contract wording)
    def _open_shard(self) -> None:
        if self._shards:
            self._close_shard()
            if len(self._shards) == 1 and self._shards[0].name == "run.mcap":
                renamed = self.path / "run.0001.mcap"
                self._shards[0].rename(renamed)
                self._shards[0] = renamed
            shard = self.path / f"run.{len(self._shards) + 1:04d}.mcap"
        else:
            shard = self.path / "run.mcap"
        self._shards.append(shard)
        self._handle = open(shard, "wb")
        self._writer = Writer(self._handle, compression=CompressionType.ZSTD)
        self._writer.start(profile="", library=PRODUCER)
        self._schemas, self._channels = {}, {}
        self._shard_bytes = 0

    def _close_shard(self) -> None:
        if self._writer is not None:
            self._writer.finish()
            self._handle.close()
            self._writer = self._handle = None

    def log(self, topic: str, value: Any, *, t: float | None = None) -> None:
        """Write one message on `topic`. `t` is seconds (run-relative or epoch, the producer's clock); default wall time."""
        if self._closed:
            raise RuntimeError(f"run {self.run_id} is closed")
        if self._writer is None or self._shard_bytes > SPLIT_BYTES:  # WHY payload bytes: the writer buffers chunks, tell() lags
            self._open_shard()
        tree = _plain(value)
        type_name = _type_name(tree) if isinstance(tree, Mapping) else _type_name(value)
        key = f"{topic}\0{type_name}"
        if key not in self._channels:
            if type_name not in self._schemas:
                schema = json.dumps({"title": type_name, "type": "object" if isinstance(tree, Mapping) else ["array", "number", "string", "boolean", "null"]})
                self._schemas[type_name] = self._writer.register_schema(name=type_name, encoding="jsonschema", data=schema.encode())
            self._channels[key] = self._writer.register_channel(topic=topic, message_encoding="json",
                                                                schema_id=self._schemas[type_name])
        seconds = time.time() if t is None else float(t)
        stamp_ns = int(round(seconds * 1e9))
        data = json.dumps(tree, separators=(",", ":")).encode()
        self._writer.add_message(channel_id=self._channels[key], log_time=stamp_ns, publish_time=stamp_ns,
                                 data=data, sequence=self._sequence)
        self._shard_bytes += len(data)
        if time.monotonic() - self._last_flush >= FLUSH_EVERY_S:
            self._writer.flush()
            self._last_flush = time.monotonic()
        for sink in list(self.live):
            try:
                sink.log(topic, seconds, tree, value)
            except Exception as error:  # WHY: a live view is best-effort; the MCAP is the record and keeps going
                self.live.remove(sink)
                import warnings

                warnings.warn(f"live sink {type(sink).__name__} dropped: {type(error).__name__}: {error}", stacklevel=2)
        self._sequence += 1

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
        _write_json(self.path / "run.json", self.manifest)

    def close(self, error: BaseException | None = None) -> None:
        if self._closed:
            return
        self._close_shard()
        self._closed = True
        for sink in self.live:
            try:
                sink.close()
            except Exception:
                pass
        if error is not None:
            self.manifest["tags"]["error"] = f"{type(error).__name__}: {error}"
        files = [{"path": p.name, "bytes": p.stat().st_size, "format": "mcap"} for p in self._shards]
        for extra in sorted(self.path.rglob("*")):
            if extra.is_file() and extra.suffix != ".mcap" and extra.name not in ("run.json", "run.json.tmp"):
                files.append({"path": str(extra.relative_to(self.path)), "bytes": extra.stat().st_size,
                              "format": extra.suffix.lstrip(".") or "bin"})
        self.manifest["files"] = files
        self.manifest["bytes_total"] = sum(f["bytes"] for f in files)
        self.manifest["ended_utc"] = _utc_iso(time.time())
        self._flush_manifest()

    def __enter__(self) -> Run:
        return self

    def __exit__(self, kind, error, trace) -> None:
        self.close(error)


def record(name: str, *, kind: str = "dev", deployment: str | None = None, robot: str | None = None,
           backend: str = "real", tags: Mapping[str, str] | None = None, keep: bool = False,
           root: str | os.PathLike[str] | None = None, live: Any = None) -> Run:
    """Open a new run folder. `kind` decides retention and upload (dev, fault, evidence, calibration, sim).

    `live` streams the same log calls to a viewer while the run records (data_recorder.live): None = `$ROBOT_RUNS_LIVE`
    or "auto" (into the running data-recorder's Rerun viewer, silently nothing if it is down); "rerun", "spawn",
    "foxglove", a list of them, or False for file only.
    """
    return Run(name, kind=kind, deployment=deployment, robot=robot, backend=backend, tags=tags, keep=keep,
               root=Path(root) if root else None, live=live)


def _write_json(target: Path, payload: Mapping[str, Any]) -> None:
    tmp = target.with_name(target.name + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2) + "\n")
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
        files = [p for p in path.rglob("*") if p.is_file()]
        return cls(path, manifest, sum(p.stat().st_size for p in files), max(p.stat().st_mtime for p in files))

    @property
    def run_id(self) -> str:
        return self.manifest["run_id"]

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


def catalog(search: list[Path] | None = None) -> Iterator[Entry]:
    """Every run under every root, newest first; rebuilt from disk each call. A folder without a run/1 run.json is skipped."""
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
    """`(topic, t_seconds, value)` for every message of a run, across shards, in log-time order per shard."""
    path = Path(path)
    shards = [path / f["path"] for f in json.loads((path / "run.json").read_text()).get("files", [])
              if f.get("format") == "mcap"] or sorted(path.glob("run*.mcap"))
    for shard in shards:
        yield from _shard_messages(shard)


def _shard_messages(shard: Path) -> Iterator[tuple[str, float, Any]]:
    """A closed shard in log-time order; a crashed one (no footer) in write order, up to its last whole chunk."""
    with open(shard, "rb") as handle:
        handle.seek(max(0, shard.stat().st_size - len(MCAP_MAGIC)))
        closed = handle.read() == MCAP_MAGIC and shard.stat().st_size > 2 * len(MCAP_MAGIC)
        handle.seek(0)
        if closed:
            for _, channel, message in make_reader(handle).iter_messages(log_time_order=True):
                yield channel.topic, message.log_time / 1e9, json.loads(message.data)
            return
        channels: dict[int, str] = {}
        try:
            for record in StreamReader(handle, skip_magic=False).records:
                if isinstance(record, McapChannel):
                    channels[record.id] = record.topic
                elif isinstance(record, McapMessage):
                    yield channels[record.channel_id], record.log_time / 1e9, json.loads(record.data)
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
