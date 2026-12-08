"""Service: taps -> Recorder(sinks=[LiveSink, FoxgloveSink, RingSink, LowRateSink, LowRateRunSink]) -> discovery doc, plus the dump logic (docs/CONTRACT.md)."""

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
from data_recorder.sinks import FoxgloveSink, LiveSink, LowRateRunSink, LowRateSink, RingSink
from data_recorder.tap import level_name
from data_recorder.taps import JointStateFileTap, JpegFileTap, UdpTap
from data_recorder.triggers import Event, first_match, trigger_reason

# WHY bounded: a chattering emitter must not grow a file forever; past this, events.jsonl rolls to events.1.jsonl (the
# previous one is replaced). Coded events are rare news, so 64 MiB is months of them.
EVENTS_MAX_BYTES = 64 * 1024**2


class Service:
    def __init__(self, config: Config) -> None:
        self.config = config
        self.recorder: Recorder | None = None
        self.ring: RingSink | None = None
        self.live: LiveSink | None = None
        self.foxglove: FoxgloveSink | None = None
        self.lowrate_runs: LowRateRunSink | None = None
        self.audio_runs: Any = None  # audio.AudioRunSink when [audio] run = true
        self.stats = {"dumps": 0, "dump_errors": 0, "discovery_errors": 0}
        self.last_error = ""
        self._taps: list[Any] = []
        self._cond = threading.Condition()
        self._pending: list[str] = []
        self._pending_fault = False
        self._events_lock = threading.Lock()
        self._deadline = 0.0
        self._last_dump_mono = float("-inf")
        self._stopping = False
        self._threads: list[threading.Thread] = []
        self._stop_discovery = threading.Event()

    def start(self) -> None:
        config = self.config
        self.ring = RingSink(config.ring.seconds)
        sinks: list[Any] = []
        if config.live.enabled and "rerun" in config.live.backends:
            try:
                self.live = LiveSink(config.live.grpc_port, config.live.web_port, config.live.memory_limit)
                sinks.append(self.live)
            except Exception as error:  # noqa: BLE001
                # WHY carry on: a port clash on the live view must not cost the flight recorder, which is the point.
                self.last_error = f"live viewer unavailable: {error}"
                print(f"data-recorder: {self.last_error}", file=sys.stderr)
        # WHY a second sink on the same Recorder, not a second recorder: one front end, swappable backends (Zach, 12-07:
        # "its just about enabling a different streaming backend... our data recorder front end is the same").
        if config.live.enabled and "foxglove" in config.live.backends:
            try:
                self.foxglove = FoxgloveSink(config.live.foxglove_host, config.live.foxglove_port, name=config.rig,
                                             remote_access=config.live.foxglove_remote_access)
                sinks.append(self.foxglove)
                print(f"data-recorder: Foxglove live on {self.foxglove.url} (remote access: {self.foxglove.remote_access})",
                      file=sys.stderr)
            except Exception as error:  # noqa: BLE001 - same reasoning as the Rerun view
                self.last_error = f"foxglove live unavailable: {type(error).__name__}: {error}"
                print(f"data-recorder: {self.last_error}", file=sys.stderr)
        sinks.append(self.ring)
        if config.lowrate.enabled:
            sinks.append(LowRateSink(config.output.dir / "lowrate", config.lowrate.rate_hz, config.lowrate.image_rate_hz,
                                     config.lowrate.rotate_s, config.lowrate.max_bytes))
        if config.lowrate.enabled and config.lowrate.mcap:
            # WHY beside the .rrd, not instead: Rerun keeps its low-rate log; this is the same tier for Foxglove's timeline
            from data_recorder import runs

            lowrate = config.lowrate
            self.lowrate_runs = LowRateRunSink(
                Path(lowrate.mcap_root).expanduser() if lowrate.mcap_root else runs.roots()[0],
                robot=lowrate.mcap_robot or config.rig, rig=config.rig, backend=config.domain, rate_hz=lowrate.rate_hz,
                image_every_s=lowrate.mcap_image_every_s, rotate_s=lowrate.rotate_s)
            sinks.append(self.lowrate_runs)
        if config.audio.run:
            from data_recorder import runs
            from data_recorder.audio import AudioRunSink

            audio = config.audio
            # WHY a sink of its own: sound is full rate or nothing, and its bytes must stay retirable (audio.py says more)
            self.audio_runs = AudioRunSink(Path(audio.run_root).expanduser() if audio.run_root else runs.roots()[0],
                                           robot=audio.run_robot or config.rig, rig=config.rig, backend=config.domain,
                                           rotate_s=audio.rotate_s)
            sinks.append(self.audio_runs)
        blueprint: Any = True
        if config.live.layout == "live_tabs":
            from data_recorder.rerun_layouts import live_tabs_layout

            blueprint = live_tabs_layout(config)
        self.recorder = Recorder(domain=config.domain, sinks=sinks, source=config.rig, blueprint=blueprint)
        self.recorder.audio_level_rate_hz = config.audio.level_rate_hz
        self.recorder.on_trigger(self.request_dump)
        try:
            for tap in config.taps:
                if tap.kind == "bam-joint-state":
                    self._taps.append(JointStateFileTap(tap.path, self.recorder, homed=tap.homed))
                elif tap.kind == "udp":
                    self._taps.append(UdpTap(tap.port, self.recorder, on_control=self._on_control,
                                              host=tap.host or "127.0.0.1", on_event=self._on_event, allow=tap.allow))
                elif tap.kind == "jpeg-file":
                    self._taps.append(JpegFileTap(tap.path, tap.camera, self.recorder))
                elif tap.kind == "box-joint-state" and tap.enabled:
                    from data_recorder.box_tap import BoxJointTap, remote_loop, ssh_argv

                    script = remote_loop(tap.remote_joints, tap.remote_heartbeat, tap.remote_homed, tap.rate_hz)
                    self._taps.append(BoxJointTap(
                        self.recorder, argv=ssh_argv(tap.host, script, port=tap.ssh_port, key=tap.ssh_key and str(tap.ssh_key)),
                        box=tap.box, host=tap.host, stale_after_s=tap.stale_after_s, link_timeout_s=tap.link_timeout_s,
                        on_event=self._on_event))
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

    def request_dump(self, reason: str, fault: bool = True) -> None:
        """Dump the ring after `after_s`; requests inside that window coalesce into one dump. `fault`: a fault edge or a
        trigger rule asked (the index row says so, and `robot-view --last-fault` finds it); a manual dump passes False."""
        with self._cond:
            if not self._pending:
                ring = self.config.ring
                self._deadline = max(time.monotonic() + ring.after_s, self._last_dump_mono + ring.min_interval_s)
                self._pending_fault = False
            if reason not in self._pending:  # WHY: a flapping emitter inside the cooldown is one reason, not thousands
                self._pending.append(reason)
            self._pending_fault = self._pending_fault or fault
            self._cond.notify_all()

    def _on_control(self, message: dict) -> None:
        if message.get("op") == "dump":
            self.request_dump(str(message.get("reason") or "manual"), fault=False)

    def _on_event(self, event: Event) -> None:
        """A coded event from the UDP door (already in the ring): keep it as a moment, and dump if a rule matches."""
        self._keep_event(event)
        rule = first_match(self.config.triggers, event.code, event.level)
        if rule is not None:
            self.request_dump(trigger_reason(rule, event))

    def _keep_event(self, event: Event) -> None:
        """One line in `<output>/events.jsonl` (what catalog.py reads as moments; the ring and low-rate log hold the text)."""
        row = {"wall": event.stamp if event.stamp is not None else time.time(), "code": event.code,
               "level": level_name(event.level), "text": event.text, "source": event.path, "args": dict(event.args)}
        path = self.config.output.dir / "events.jsonl"
        try:
            with self._events_lock:
                path.parent.mkdir(parents=True, exist_ok=True)
                try:
                    if path.stat().st_size >= EVENTS_MAX_BYTES:
                        path.replace(path.with_name("events.1.jsonl"))
                except FileNotFoundError:
                    pass
                with path.open("a") as handle:
                    handle.write(json.dumps(row) + "\n")
        except OSError as error:
            self.stats["event_errors"] = self.stats.get("event_errors", 0) + 1
            self.last_error = f"events.jsonl: {type(error).__name__}: {error}"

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
                reasons, self._pending, fault = self._pending, [], self._pending_fault
            self._write_dump(reasons, fault)

    def _write_dump(self, reasons: list[str], fault: bool = True) -> None:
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
            entry = {"path": str(path), "reason": reason, "wall": wall, "seconds": self.ring.last_dump.get("seconds", 0.0),
                     "fault": fault}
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
            # WHY sources + links: a board fed from the box must say so, and a box link that is down must read as down, not
            # as a board that went "silent 66 h" (the workstation's own CAN taps have had nothing since the arm moved, 12-04)
            sources, links = {}, []
            for tap in list(self._taps):
                if hasattr(tap, "devices_seen"):
                    sources.update({device: tap.source for device in tap.devices_seen})
                    links.append(tap.status())
            document = build_discovery(self.config, self.recorder.last_seen, time.time(),
                                       getattr(self.live, "recording_id", None), sources=sources, links=links)
            if self.foxglove is not None:  # robot-view --foxglove prints this; app.foxglove.dev opens `open`
                document["foxglove"] = self.foxglove.status()
            # each UDP door: who may send, what it takes, and how many datagrams it turned away (a refused count that
            # nobody can read would hide a box whose address changed, or a stray sender on the LAN)
            document["doors"] = [tap.status() for tap in list(self._taps) if isinstance(tap, UdpTap)]
            microphones = self.recorder.audio_stats()
            if microphones:  # what each microphone's stream lost before it got here, and what the audio run dropped
                document["audio"] = {"microphones": microphones,
                                     "run": dict(self.audio_runs.stats) if self.audio_runs is not None else None}
            write_discovery(document, self.config.output.discovery)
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
