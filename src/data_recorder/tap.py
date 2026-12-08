"""The producer side of wire `data-recorder-tap/1`: fire-and-forget JSON datagrams to a running recorder.

    from data_recorder.tap import Publisher
    publisher = Publisher()                                   # 127.0.0.1:47800
    publisher.joints({"revolute_5": 0.31}, kind="command")
    publisher.device("can_17", position=0.31, i_q=0.2, fault=0)

A coded event from any script (no like_keras; the trigger rules dump the ring on it, robot-view lists it as a moment):

    from data_recorder.tap import emit; emit("observability.selftest", "self test", level="ERROR", source="my_script", run=7)

WHY stdlib only, never raises, never blocks, drops when nobody listens (docs/CONTRACT.md): this runs inside a robot's real-time
loop. The recorder is optional there; it must cost one non-blocking sendto and never be able to stop the robot.
Importing this module never imports rerun.
"""

from __future__ import annotations

import json
import socket
import time
from typing import Any

DEFAULT_PORT = 47800
MAX_DATAGRAM = 60_000  # a UDP datagram holds 65507 bytes; stay well under it


def level_name(level: str | int) -> str:
    """INFO / WARN / ERROR (the recorder's three) from a name or a stdlib logging number."""
    if isinstance(level, int) and not isinstance(level, bool):
        return "ERROR" if level >= 40 else "WARN" if level >= 30 else "INFO"
    name = str(level).upper()
    return {"WARNING": "WARN", "CRITICAL": "ERROR", "FATAL": "ERROR", "DEBUG": "INFO"}.get(name, name)


_DEFAULT: dict[int, Publisher] = {}


def emit(code: str, text: str = "", level: str | int = "INFO", source: str = "", port: int = DEFAULT_PORT, **args: Any) -> None:
    """One coded event to the recorder on 127.0.0.1:`port`, from any script; never raises, never blocks."""
    publisher = _DEFAULT.get(port)
    if publisher is None:
        publisher = _DEFAULT[port] = Publisher(port)
    publisher.emit(code, text, level, source, **args)


class Publisher:
    def __init__(self, port: int = DEFAULT_PORT, host: str = "127.0.0.1") -> None:
        self.address = (host, port)
        self.stats = {"sent": 0, "dropped": 0}
        try:
            self._socket: socket.socket | None = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._socket.setblocking(False)
        except OSError:
            self._socket = None

    def joints(self, positions: dict[str, float] | None = None, kind: str = "measured", velocities: dict[str, float] | None = None,
               efforts: dict[str, float] | None = None, currents: dict[str, float] | None = None, wall: float | None = None) -> None:
        self._send({"stream": "joints", "kind": kind, "positions": positions, "velocities": velocities, "efforts": efforts,
                    "currents": currents}, wall)

    def device(self, device: str, wall: float | None = None, kind: str = "measured", **fields: float | None) -> None:
        """`kind` "command" / "target" for what was sent or asked (added 2026-12-01; omitted on the wire when measured)."""
        message: dict[str, Any] = {"stream": "device", "device": device, "fields": fields}
        if kind != "measured":
            message["kind"] = kind
        self._send(message, wall)

    # added 2026-12-01 (adds-only) for a pick loop: a lane per component, a markdown card, the grasp the pick takes
    def lane(self, component: str, state: str, wall: float | None = None) -> None:
        self._send({"stream": "lane", "component": component, "state": state}, wall)

    def note(self, name: str, markdown: str, wall: float | None = None) -> None:
        self._send({"stream": "note", "name": name, "markdown": markdown}, wall)

    def grasp(self, name: str, T_base_grasp: Any, width_m: float, wall: float | None = None) -> None:
        """`T_base_grasp`: 4x4 nested lists (or anything with tolist()) in base_link, m."""
        matrix = T_base_grasp.tolist() if hasattr(T_base_grasp, "tolist") else T_base_grasp
        self._send({"stream": "grasp", "name": name, "matrix": matrix, "width": width_m}, wall)

    def audio(self, device: str, pcm: bytes, *, sample_rate: int, channels: int, wall: float | None = None,
              sample_index: int | None = None, stream_id: str = "") -> None:
        """A chunk of a microphone's sound: interleaved S16_LE samples, `wall` = the time of the FIRST sample. Keep a chunk
        under ~40 kB of samples (0.2 s of 48 kHz stereo): base64 in one datagram. `sample_index` (the first frame's count
        since the stream started) lets the recorder count what a drop lost."""
        import base64

        self._send({"stream": "audio", "device": device, "sample_rate": int(sample_rate), "channels": int(channels),
                    "sample_index": sample_index, "stream_id": stream_id,
                    "pcm_b64": base64.b64encode(pcm).decode("ascii")}, wall)

    def stage(self, name: str, wall: float | None = None) -> None:
        self._send({"stream": "stage", "name": name}, wall)

    def flag(self, name: str, value: bool, wall: float | None = None) -> None:
        self._send({"stream": "flag", "name": name, "value": bool(value)}, wall)

    def event(self, text: str, level: str | int = "INFO", wall: float | None = None, *, code: str = "", source: str = "",
              args: dict[str, Any] | None = None) -> None:
        """A log line; with `code` a coded event (added 2026-12-07, adds-only: `code`, `args`, `source` are left off the
        wire when empty, so an old recorder reads it as before)."""
        message: dict[str, Any] = {"stream": "event", "text": text, "level": level_name(level)}
        if code:
            message["code"] = code
            message["args"] = {str(name): str(value) for name, value in (args or {}).items()}
        if source:
            message["source"] = source
        self._send(message, wall)

    def emit(self, code: str, text: str = "", level: str | int = "INFO", source: str = "", wall: float | None = None,
             **args: Any) -> None:
        """A coded event, spelled like like_keras' ``self.log.event(code, text, level=, **args)``; `text` defaults to the code."""
        self.event(text or code, level, wall, code=code, source=source, args=args)

    def fault(self, device: str, code: float, message: str = "", wall: float | None = None) -> None:
        self._send({"stream": "fault", "device": device, "code": code, "message": message}, wall)

    def dump(self, reason: str = "manual") -> None:
        """Ask the recorder to dump its ring now."""
        self._send({"stream": "control", "op": "dump", "reason": reason}, None)

    def close(self) -> None:
        if self._socket is not None:
            try:
                self._socket.close()
            except OSError:
                pass
            self._socket = None

    def _send(self, message: dict[str, Any], wall: float | None) -> None:
        try:
            if self._socket is None:
                raise OSError("no socket")
            message["v"] = 1
            if message["stream"] != "control":
                message["wall"] = time.time() if wall is None else wall
            payload = json.dumps(message, separators=(",", ":")).encode()
            if len(payload) > MAX_DATAGRAM:
                raise OSError("datagram too large")
            self._socket.sendto(payload, self.address)
            self.stats["sent"] += 1
        except Exception:  # noqa: BLE001 - WHY everything: a producer must never be stopped by its recorder
            self.stats["dropped"] += 1
