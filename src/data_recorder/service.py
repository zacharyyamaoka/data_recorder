"""Service: taps -> Recorder(sinks=[LiveSink, RingSink, LowRateSink]) -> discovery doc, plus the dump logic (docs/CONTRACT.md)."""

from __future__ import annotations

import json
import re
import sys
import threading
import time
from pathlib import Path
from typing import Any

from data_recorder.config import Config
from data_recorder.discovery import WRITE_PERIOD_S, build_discovery, write_discovery
from data_recorder.recorder import Recorder
from data_recorder.sinks import LiveSink, LowRateSink, RingSink
from data_recorder.taps import JointStateFileTap, JpegFileTap, UdpTap


class Service:
    def __init__(self, config: Config) -> None:
        self.config = config
        self.recorder: Recorder | None = None
        self.ring: RingSink | None = None
        self.live: LiveSink | None = None
        self.stats = {"dumps": 0, "dump_errors": 0, "discovery_errors": 0}
        self.last_error = ""
        self._taps: list[Any] = []
        self._cond = threading.Condition()
        self._pending: list[str] = []
        self._deadline = 0.0
        self._last_dump_mono = float("-inf")
        self._stopping = False
        self._threads: list[threading.Thread] = []
        self._stop_discovery = threading.Event()

    def start(self) -> None:
        config = self.config
        self.ring = RingSink(config.ring.seconds)
        sinks: list[Any] = []
        if config.live.enabled:
            try:
                self.live = LiveSink(config.live.grpc_port, config.live.web_port, config.live.memory_limit)
                sinks.append(self.live)
            except Exception as error:  # noqa: BLE001
                # WHY carry on: a port clash on the live view must not cost the flight recorder, which is the point.
                self.last_error = f"live viewer unavailable: {error}"
                print(f"data-recorder: {self.last_error}", file=sys.stderr)
        sinks.append(self.ring)
        if config.lowrate.enabled:
            sinks.append(LowRateSink(config.output.dir / "lowrate", config.lowrate.rate_hz, config.lowrate.image_rate_hz,
                                     config.lowrate.rotate_s, config.lowrate.max_bytes))
        self.recorder = Recorder(domain=config.domain, sinks=sinks, source=config.rig)
        self.recorder.on_trigger(self.request_dump)
        try:
            for tap in config.taps:
                if tap.kind == "bam-joint-state":
                    self._taps.append(JointStateFileTap(tap.path, self.recorder, homed=tap.homed))
                elif tap.kind == "udp":
                    self._taps.append(UdpTap(tap.port, self.recorder, on_control=self._on_control))
                elif tap.kind == "jpeg-file":
                    self._taps.append(JpegFileTap(tap.path, tap.camera, self.recorder))
            for tap in self._taps:
                tap.start()
        except BaseException:
            self._shutdown_taps()
            self.recorder.close()
            raise
        self._write_discovery()
        for name, target in (("dumper", self._dump_loop), ("discovery", self._discovery_loop)):
            thread = threading.Thread(target=target, name=f"data-recorder-{name}", daemon=True)
            thread.start()
            self._threads.append(thread)

    def stop(self) -> None:
        self._shutdown_taps()
        with self._cond:
            self._stopping = True
            self._cond.notify_all()
        self._stop_discovery.set()
        for thread in self._threads:
            thread.join(timeout=30.0)
        self._threads.clear()
        if self.recorder is not None:
            self.recorder.close()

    # ── dumps ─────────────────────────────────────────────────────────────────────────────────────

    def request_dump(self, reason: str) -> None:
        """Dump the ring after `after_s`; requests inside that window coalesce into one dump."""
        with self._cond:
            if not self._pending:
                ring = self.config.ring
                self._deadline = max(time.monotonic() + ring.after_s, self._last_dump_mono + ring.min_interval_s)
            self._pending.append(reason)
            self._cond.notify_all()

    def _on_control(self, message: dict) -> None:
        if message.get("op") == "dump":
            self.request_dump(str(message.get("reason") or "manual"))

    def _dump_loop(self) -> None:
        while True:
            with self._cond:
                while not self._pending and not self._stopping:
                    self._cond.wait()
                if not self._pending:
                    return
                # WHY wait for the aftermath, and not when stopping: a fault's cause is in the ring but its consequence is
                # still arriving; a stop must not lose the dump it was holding.
                while not self._stopping and (remaining := self._deadline - time.monotonic()) > 0:
                    self._cond.wait(remaining)
                reasons, self._pending = self._pending, []
            self._write_dump(reasons)

    def _write_dump(self, reasons: list[str]) -> None:
        assert self.ring is not None
        self._last_dump_mono = time.monotonic()
        used = dumps_bytes(self.config.dumps_dir)
        if used >= self.config.ring.max_dump_bytes:
            self.stats["dumps_refused"] = self.stats.get("dumps_refused", 0) + 1
            self.last_error = (f"dump refused: {self.config.dumps_dir} holds {used / 1024**3:.1f} GiB, over the "
                               f"{self.config.ring.max_dump_bytes / 1024**3:.0f} GiB ceiling ({'; '.join(reasons)[:120]})")
            print(f"data-recorder: {self.last_error}", file=sys.stderr)
            try:
                self.recorder.event(self.last_error, level="ERROR")
            except Exception:  # noqa: BLE001
                pass
            return
        try:
            wall = time.time()
            local = time.localtime(wall)
            unique = list(dict.fromkeys(reasons))
            reason = "; ".join(unique[:3]) + (f" (+{len(unique) - 3} more)" if len(unique) > 3 else "")
            slug = re.sub(r"[^A-Za-z0-9]+", "-", unique[0]).strip("-")[:40] or "dump"
            folder = self.config.dumps_dir / time.strftime("%Y-%m-%d", local)
            stem = f"dump_{time.strftime('%H%M%S', local)}_{slug}"
            path, copy = folder / f"{stem}.rrd", 1
            while path.exists():
                copy += 1
                path = folder / f"{stem}_{copy}.rrd"
            self.ring.dump(path, reason=reason)
            entry = {"path": str(path), "reason": reason, "wall": wall, "seconds": self.ring.last_dump.get("seconds", 0.0)}
            with (self.config.dumps_dir / "index.jsonl").open("a") as index:
                index.write(json.dumps(entry) + "\n")
            self.stats["dumps"] += 1
        except Exception as error:  # noqa: BLE001 - a failed dump is counted and reported, never fatal
            self.stats["dump_errors"] += 1
            self.last_error = f"dump failed: {type(error).__name__}: {error}"
            print(f"data-recorder: {self.last_error}", file=sys.stderr)

    # ── discovery + taps ──────────────────────────────────────────────────────────────────────────

    def _write_discovery(self) -> None:
        assert self.recorder is not None
        try:
            write_discovery(build_discovery(self.config, self.recorder.last_seen, time.time(),
                                            getattr(self.live, "recording_id", None)), self.config.output.discovery)
        except Exception as error:  # noqa: BLE001
            self.stats["discovery_errors"] += 1
            self.last_error = f"discovery: {type(error).__name__}: {error}"

    def _discovery_loop(self) -> None:
        while not self._stop_discovery.wait(WRITE_PERIOD_S):
            self._write_discovery()

    def _shutdown_taps(self) -> None:
        for tap in self._taps:
            try:
                tap.stop()
            except Exception:  # noqa: BLE001
                pass
        self._taps.clear()


def dumps_bytes(dumps_dir: Path) -> int:
    """Bytes held by dump files (`*.rrd`) under `dumps_dir`."""
    total = 0
    for path in Path(dumps_dir).rglob("*.rrd"):
        try:
            total += path.stat().st_size
        except OSError:
            pass
    return total


def dumps_index(dumps_dir: Path, limit: int = 5) -> list[dict]:
    """The last `limit` entries of `<dumps_dir>/index.jsonl` (what `data-recorder status` lists)."""
    try:
        lines = (dumps_dir / "index.jsonl").read_text().splitlines()
    except OSError:
        return []
    entries = []
    for line in lines[-limit:]:
        try:
            entries.append(json.loads(line))
        except ValueError:
            continue
    return entries
