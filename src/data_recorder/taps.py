"""Taps: passive inputs. Each reads what a producer already publishes and logs it into a Recorder; none writes it back.

WHY passive (docs/CONTRACT.md): the recorder never opens the CAN bus or a camera a run is using, and commands nothing. It reads
files producers already write atomically, and datagrams they fire and forget.
"""

from __future__ import annotations

import base64
import collections
import contextlib
import ipaddress
import json
import math
import socket
import threading
import time
from collections.abc import Callable
from datetime import datetime
from pathlib import Path
from typing import Any

import numpy as np

from data_recorder import moteus
from data_recorder.recorder import Recorder
from data_recorder.tap import level_name
from data_recorder.triggers import Event, event_of_wire

JOINT_STATE_SCHEMA = "bam-joint-state/1"
HOMED_SCHEMA = "bam-homed/1"


class _PollingTap:
    """A thread that calls `poll_once` every `interval_s`; a poll that raises is counted, never fatal."""

    def __init__(self, interval_s: float) -> None:
        self.interval_s = interval_s
        self.stats: dict[str, int] = {"polls": 0, "errors": 0, "samples": 0}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def poll_once(self) -> int:
        raise NotImplementedError

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name=type(self).__name__, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.stats["samples"] += self.poll_once()
            except Exception:  # noqa: BLE001 - a tap never raises out of its thread
                self.stats["errors"] += 1
            self._stop.wait(self.interval_s)


def _parse_utc(text: Any) -> float | None:
    try:
        return datetime.fromisoformat(str(text).replace("Z", "+00:00")).timestamp()
    except ValueError:
        return None


def _number(value: Any) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


class JointStateFileTap(_PollingTap):
    """Polls `bam-joint-state/1` (bam_live_viewer/docs/SEAM.md) and logs each board whose `stamp_utc` changed.

    Parsed here, never through bam_live_viewer or bam_rack_twin: leaves do not import each other. With a `bam-homed/1` file it
    also logs the URDF joint: `sign * (board_rad - zero_board_rad) + joint_at_zero_rad`.
    """

    def __init__(self, path: str | Path, recorder: Recorder, homed: str | Path | None = None, interval_s: float = 0.02,
                 stale_after_s: float = 5.0) -> None:
        super().__init__(interval_s)
        self.path = Path(path)
        self.homed = Path(homed) if homed else None
        self.recorder = recorder
        self.stale_after_s = stale_after_s
        self._stamps: dict[str, str] = {}
        self._homed_key: tuple[int, int] | None = None
        self._homed_by_can: dict[int, list[tuple[str, float, float, float]]] = {}
        self.stats.update({"missing": 0, "invalid": 0, "stale_skipped": 0})

    def poll_once(self) -> int:
        """Log every board that has a new stamp; return how many."""
        self.stats["polls"] += 1
        document = self._read_json(self.path)
        if document is None:
            return 0
        self._load_homed()
        return self.log_document(document)

    def log_document(self, document: Any) -> int:
        """Log one `bam-joint-state/1` document, however it arrived (this file, or a box's stream: box_tap.py); return how
        many boards had a new stamp."""
        boards = document.get("boards") if isinstance(document, dict) and document.get("schema") == JOINT_STATE_SCHEMA else None
        if not isinstance(boards, dict):
            self.stats["invalid"] += 1
            return 0
        logged = 0
        for can_id, board in boards.items():
            if not isinstance(board, dict):
                self.stats["invalid"] += 1
                continue
            stamp = board.get("stamp_utc")
            first_sight = can_id not in self._stamps
            if stamp is None or self._stamps.get(can_id) == stamp:
                continue
            self._stamps[can_id] = stamp
            wall = _parse_utc(stamp)
            position = _number(board.get("board_rad"))
            if wall is None or position is None:
                self.stats["invalid"] += 1
                continue
            # WHY skip a stale first sight: the publisher keeps every board it ever wrote, so a rig that is idle shows hours-old
            # angles. Logging them would invent a sample at a time nothing was running.
            if first_sight and time.time() - wall > self.stale_after_s:
                self.stats["stale_skipped"] += 1
                continue
            velocity = _number(board.get("qd"))
            mode = _number(board.get("mode"))
            # WHY split: moteus' fault register also carries limiter flags (96-105, e.g. 102 kLimitMaxTorque on every seek);
            # only a real fault may fire a dump (data_recorder/moteus.py).
            fault, limit = moteus.split_fault(_number(board.get("fault")), mode)
            with self.recorder.at(wall=wall):
                self.recorder.device(f"can_{can_id}", position=position, velocity=velocity, voltage=_number(board.get("voltage")),
                                     temp_c=_number(board.get("temp_c")), fault=fault, limit=limit, mode=mode)
                try:
                    can = int(can_id)
                except ValueError:
                    can = None
                for joint, sign, zero, at_zero in self._homed_by_can.get(can, []):  # type: ignore[arg-type]
                    self.recorder.joints({joint: sign * (position - zero) + at_zero},
                                         velocities={joint: None if velocity is None else sign * velocity})
            logged += 1
        return logged

    def _read_json(self, path: Path) -> Any:
        try:
            return json.loads(path.read_text())
        except FileNotFoundError:
            self.stats["missing"] += 1
        except (OSError, ValueError):
            self.stats["invalid"] += 1
        return None

    def _load_homed(self) -> None:
        if self.homed is None:
            return
        try:
            info = self.homed.stat()
        except OSError:
            self._homed_key, self._homed_by_can = None, {}
            return
        key = (info.st_mtime_ns, info.st_size)
        if key == self._homed_key:
            return
        self._homed_key = key
        self.set_homed(self._read_json(self.homed))

    def set_homed(self, document: Any) -> None:
        """Use a `bam-homed/1` document for the URDF joints (anything else clears them)."""
        by_can: dict[int, list[tuple[str, float, float, float]]] = {}
        entries = document.get("joints") if isinstance(document, dict) and document.get("schema") == HOMED_SCHEMA else None
        for joint, entry in (entries or {}).items():
            if not isinstance(entry, dict):
                continue
            zero, at_zero, sign = _number(entry.get("zero_board_rad")), _number(entry.get("joint_at_zero_rad")), _number(entry.get("sign"))
            can = entry.get("can_id")
            if zero is None or at_zero is None or sign not in (1.0, -1.0) or not isinstance(can, int):
                continue
            by_can.setdefault(can, []).append((joint, sign, zero, at_zero))
        self._homed_by_can = by_can


class JpegFileTap(_PollingTap):
    """Polls a latest-frame file its producer writes atomically; a new mtime logs the frame as `image(camera, bytes)`."""

    def __init__(self, path: str | Path, camera: str, recorder: Recorder, interval_s: float = 0.1) -> None:
        super().__init__(interval_s)
        self.path = Path(path)
        self.camera = camera
        self.recorder = recorder
        self._mtime_ns: int | None = None
        self.stats.update({"missing": 0, "invalid": 0})

    def poll_once(self) -> int:
        self.stats["polls"] += 1
        try:
            mtime_ns = self.path.stat().st_mtime_ns
        except OSError:
            self.stats["missing"] += 1
            return 0
        if mtime_ns == self._mtime_ns:
            return 0
        try:
            data = self.path.read_bytes()
        except OSError:
            self.stats["missing"] += 1
            return 0
        self._mtime_ns = mtime_ns
        # WHY check the markers: a frame read while its producer is mid-write would log a torn image into the ring.
        is_jpeg = data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9"
        is_png = data[:8] == b"\x89PNG\r\n\x1a\n"
        if not (is_jpeg or is_png):
            self.stats["invalid"] += 1
            return 0
        with self.recorder.at(wall=mtime_ns / 1e9):
            self.recorder.image(self.camera, data)
        return 1


def is_loopback(host: str) -> bool:
    """True when only this machine can reach a socket bound to `host` (127.x.x.x, ::1, "localhost")."""
    if host == "localhost":
        return True
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:  # a host name: where it binds is not known here, so it is treated as reachable from outside
        return False


class UdpTap:
    """Receives wire `data-recorder-tap/1` on <host>:<port> (default 127.0.0.1) and logs it. A `control` datagram goes to
    `on_control`.

    A door that other machines can reach (`host` is not a loopback address, e.g. "0.0.0.0") takes coded events only
    (`coded_events_only`): every other datagram is counted in stats["refused"] and nothing of it is logged. `allow` lists the
    sender addresses a door listens to; empty means any sender. Loopback doors are unchanged: every stream, any local sender.

    WHY (2026-12-08): the LAN door's one job is the arm box's `box.dump` event, yet it ran the loopback handler, so any LAN
    host could write measured joints, board faults and Mind lanes into the live recording and the ring.
    WHY this is not authentication: UDP has no handshake, so a LAN host can put the box's address in the source field of
    its own datagram, and the sender list would let it through. The list and the events-only rule keep honest mistakes and
    stray senders out, and bound what a forged datagram can do to one coded event (at most a rate-limited dump). Real
    authentication would need a shared secret on the box.
    """

    QUEUE_BYTES = 2 * 1024 * 1024  # datagrams received and not yet logged: ~190 audio chunks (7.6 s), ~10,000 joint samples

    def __init__(self, port: int, recorder: Recorder, on_control: Callable[[dict], None] | None = None,
                 host: str = "127.0.0.1", on_event: Callable[[Event], None] | None = None, allow: tuple[str, ...] = ()) -> None:
        self.address = (host, port)
        self.coded_events_only = not is_loopback(host)
        self.allow = frozenset(str(ipaddress.ip_address(sender)) for sender in allow)  # a typo raises here, at start-up
        self.recorder = recorder
        self.on_control = on_control
        self.on_event = on_event  # each coded event (an `event` datagram with a `code`), after it is in the ring
        self.stats: dict[str, int] = {"datagrams": 0, "bad": 0, "unknown_stream": 0, "errors": 0, "dropped": 0,
                                      "refused": 0,  # not let in: not a coded event on a coded-events-only door, or the sender below
                                      "refused_sender": 0}  # of those: the sender is not on `allow`
        self._stop = threading.Event()
        self._socket: socket.socket | None = None
        self._thread: threading.Thread | None = None
        # Received datagrams waiting for the recorder (added 2026-12-08). WHY a queue between the socket and the recorder:
        # the kernel's socket buffer is small (net.core.rmem_max 212992 here: ~20 audio datagrams) and drops the NEWEST,
        # silently, whenever handle() is slow; this one holds QUEUE_BYTES, drops the OLDEST and counts it (stats["dropped"]).
        self._waiting: collections.deque[bytes] = collections.deque()
        self._waiting_bytes = 0
        self._ready = threading.Condition()
        self._worker: threading.Thread | None = None

    def start(self) -> None:
        """Bind now (a port already in use is a configuration error, and raises here), then receive on a thread."""
        if self._thread is not None:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
            sock.bind(self.address)
        except OSError:
            sock.close()
            raise
        sock.settimeout(0.2)
        self._socket = sock
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="UdpTap", daemon=True)
        self._worker = threading.Thread(target=self._work, name="UdpTap-handle", daemon=True)
        self._thread.start()
        self._worker.start()

    def stop(self) -> None:
        self._stop.set()
        with self._ready:
            self._ready.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._worker is not None:
            self._worker.join(timeout=2.0)  # it handles what was already received, then ends
            self._worker = None
        if self._socket is not None:
            self._socket.close()
            self._socket = None

    def status(self) -> dict[str, Any]:
        """What this door is and what it turned away, for the discovery doc (`doors`)."""
        return {"host": self.address[0], "port": self.address[1], "coded_events_only": self.coded_events_only,
                "allow": sorted(self.allow), "datagrams": self.stats["datagrams"], "refused": self.stats["refused"],
                "refused_sender": self.stats["refused_sender"], "dropped": self.stats["dropped"]}

    def _run(self) -> None:
        """Receive only: take each datagram off the socket at once and queue it for `_work`."""
        assert self._socket is not None
        while not self._stop.is_set():
            try:
                payload, sender = self._socket.recvfrom(65535)
            except TimeoutError:
                continue
            except OSError:
                break
            if self.allow and sender[0] not in self.allow:  # refused here, before the queue: a stray sender never crowds out the box
                self.stats["refused"] += 1
                self.stats["refused_sender"] += 1
                continue
            with self._ready:
                self._waiting.append(payload)
                self._waiting_bytes += len(payload)
                while self._waiting_bytes > self.QUEUE_BYTES and len(self._waiting) > 1:
                    self._waiting_bytes -= len(self._waiting.popleft())
                    self.stats["dropped"] += 1
                self._ready.notify()

    def _work(self) -> None:
        while True:
            with self._ready:
                while not self._waiting and not self._stop.is_set():
                    self._ready.wait(timeout=0.2)
                if not self._waiting:
                    return
                payload = self._waiting.popleft()
                self._waiting_bytes -= len(payload)
            try:
                self.handle(payload)
            except Exception:  # noqa: BLE001 - one bad datagram never stops the tap
                self.stats["errors"] += 1

    def handle(self, payload: bytes) -> None:
        self.stats["datagrams"] += 1
        try:
            message = json.loads(payload)
        except ValueError:
            message = None
        if not isinstance(message, dict) or message.get("v") != 1:
            self.stats["bad"] += 1
            return
        stream = message.get("stream")
        rec = self.recorder
        coded = None
        if self.coded_events_only and (stream != "event" or event_of_wire(message) is None):
            self.stats["refused"] += 1
            return
        if stream == "control":
            if self.on_control is not None:
                self.on_control(message)
            return
        wall = _number(message.get("wall"))
        with rec.at(wall=wall) if wall is not None else contextlib.nullcontext():
            if stream == "joints":
                rec.joints(message.get("positions"), kind=str(message.get("kind") or "measured"),
                           velocities=message.get("velocities"), efforts=message.get("efforts"), currents=message.get("currents"))
            elif stream == "device":
                fields = dict(message.get("fields") or {})
                # WHY: a moteus producer sends the raw fault register; 96-105 in an active mode are limiter flags, not faults
                # (the wrist_ab runner's UDP tap fired false dumps on code 102 at 12:43-12:44). Only fault + mode together
                # are read as moteus; a producer that sends a fault without a mode means a fault.
                if "fault" in fields and fields.get("mode") is not None and "limit" not in fields:
                    fields["fault"], fields["limit"] = moteus.split_fault(fields["fault"], fields["mode"])
                rec.device(str(message["device"]), kind=str(message.get("kind") or "measured"), **fields)
            elif stream == "audio":
                # a microphone's chunk (added 2026-12-08): base64 of interleaved S16_LE, `wall` = its first sample
                rec.audio(str(message["device"]), base64.b64decode(message["pcm_b64"]),
                          sample_rate=int(message["sample_rate"]), channels=int(message["channels"]),
                          sample_index=None if message.get("sample_index") is None else int(message["sample_index"]),
                          stream_id=str(message.get("stream_id") or ""))
            elif stream == "stage":
                rec.stage(str(message["name"]))
            elif stream == "flag":
                rec.flag(str(message["name"]), bool(message.get("value")))
            elif stream == "event":
                coded = event_of_wire(message)
                if coded is None:  # a plain line (every sender before 2026-12-07): text only, never a trigger
                    rec.event(str(message.get("text", "")), level=str(message.get("level") or "INFO"))
                else:
                    rec.event(coded.describe(), level=level_name(coded.level))
            elif stream == "fault":
                rec.fault(str(message["device"]), message.get("code", 0), str(message.get("message") or ""))
            elif stream == "lane":
                rec.lane(str(message["component"]), str(message["state"]))
            elif stream == "note":
                rec.note(str(message["name"]), str(message.get("markdown", "")))
            elif stream == "grasp":
                rec.grasp(str(message["name"]), np.asarray(message["matrix"], dtype=float), float(message["width"]))
            else:
                self.stats["unknown_stream"] += 1
        if stream == "event" and coded is not None and self.on_event is not None:
            self.on_event(coded)

