"""The producer side of wire `data-recorder-tap/1`: fire-and-forget JSON datagrams to a running recorder.

    from data_recorder.tap import Publisher
    publisher = Publisher()                                   # 127.0.0.1:47800
    publisher.joints({"revolute_5": 0.31}, kind="command")
    publisher.device("can_17", position=0.31, i_q=0.2, fault=0)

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

    def stage(self, name: str, wall: float | None = None) -> None:
        self._send({"stream": "stage", "name": name}, wall)

    def flag(self, name: str, value: bool, wall: float | None = None) -> None:
        self._send({"stream": "flag", "name": name, "value": bool(value)}, wall)

    def event(self, text: str, level: str = "INFO", wall: float | None = None) -> None:
        self._send({"stream": "event", "text": text, "level": level}, wall)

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
