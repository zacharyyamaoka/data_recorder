"""Attach to a live robot as one more client of its Foxglove WebSocket server: read its topics, and publish commands back.

    from data_recorder.attach import Attach

    with Attach("ws://127.0.0.1:8765", name="my-dashboard") as robot:
        robot.subscribe("/servo/state")
        for message in robot.messages(timeout_s=5):
            print(message.topic, message.data["position"])          # decoded JSON, SI units

    with Attach("ws://127.0.0.1:8771", name="phone") as robot:        # a server started with client publish on
        robot.advertise("/teleop/command", schema_name="data_recorder/TeleopCommand")
        robot.publish("/teleop/command", {"source": "phone", "kind": "stop"})

WHY the Foxglove WebSocket protocol is the one live door (Zach, 2026-12-07, "# Teleoperation": "it is just data and then you
can have different viewers ... multiple things can connect to the robot live at the same time"): the recorder's Foxglove
server already fans every topic out to any number of clients, and the protocol has a client-publish half. So Rerun stays a
watch-only backend, the Foxglove app is one client, and anything else (the Viser viewer, a customer dashboard, a phone, a
test) attaches here as a plain protocol client. Nothing in this file is Foxglove-app specific and nothing is ours on the
wire: it is the published spec (github.com/foxglove/foxglove-sdk, ws-protocol), checked against foxglove-sdk 0.31's server.

Wire facts this client relies on (measured against foxglove-sdk 0.31, 2026-12-07, tests/test_attach.py):

* subprotocol: the SDK server speaks `foxglove.sdk.v1` (the renamed `foxglove.websocket.v1`, same ops) and refuses a client
  offering only the old name; we offer both, as the Foxglove app does.
* server -> client text ops: serverInfo (capabilities, supportedEncodings), advertise / unadvertise (channels with id, topic,
  encoding, schemaName, schema), status. Binary op 0x01 Message Data: u8 op | u32 LE subscription id | u64 LE log time ns |
  payload.
* client -> server: {"op": "subscribe", "subscriptions": [{"id", "channelId"}]}, {"op": "unsubscribe", "subscriptionIds"},
  {"op": "advertise", "channels": [{"id", "topic", "encoding", "schemaName", ...}]} (needs the server's `clientPublish`
  capability and the encoding in its supportedEncodings), binary 0x01 Client Message Data: u8 op | u32 LE client channel id |
  payload.

Transport: websocket-client if installed (the data_recorder venv), else the `websockets` package's sync client (the
bam_live_viewer venv has only that). Importing this module needs neither; connecting needs one of them.

Reconnects: a dropped connection is retried with backoff for as long as the Attach is open; on reconnect every topic is
re-subscribed and every client channel re-advertised (channel ids are the server's and change across its restarts, so they
are looked up by topic again). `connected` and `reconnects` say what happened; nothing is replayed or invented across a gap.
"""

from __future__ import annotations

import json
import queue
import threading
import time
from collections.abc import Iterator
from dataclasses import dataclass, field
from typing import Any

SUBPROTOCOLS = ("foxglove.sdk.v1", "foxglove.websocket.v1")
MESSAGE_DATA = 0x01  # server -> client Message Data, and client -> server Client Message Data (same opcode, other direction)
QUEUE_MESSAGES = 10_000  # past this the OLDEST is dropped (`dropped` counts it): a slow reader never stalls the socket
RECONNECT_BACKOFF_S = (0.2, 0.5, 1.0, 2.0, 5.0)


class AttachError(RuntimeError):
    """The server refused something (no client publish, an unknown topic) or no transport is installed."""


@dataclass(frozen=True)
class Channel:
    """A topic the server advertises."""

    id: int
    topic: str
    encoding: str
    schema_name: str
    schema: str = ""


@dataclass(frozen=True)
class Message:
    """One message on a subscribed topic. `data` is the decoded JSON for a json channel, else None (`raw` has the bytes)."""

    topic: str
    log_time_ns: int
    data: Any
    raw: bytes
    received: float  # time.time() when it arrived here

    @property
    def log_time(self) -> float:
        return self.log_time_ns / 1e9


# ---------------------------------------------------------------- transports


class _Transport:
    subprotocol: str | None = None

    def send_text(self, text: str) -> None:  # pragma: no cover - interface
        raise NotImplementedError

    def send_binary(self, data: bytes) -> None:  # pragma: no cover - interface
        raise NotImplementedError

    def recv(self, timeout_s: float) -> str | bytes | None:  # pragma: no cover - interface
        """A frame, or None on a timeout; raises ConnectionError when the connection is gone."""
        raise NotImplementedError

    def close(self) -> None:  # pragma: no cover - interface
        raise NotImplementedError


class _WebsocketClient(_Transport):
    def __init__(self, url: str, timeout_s: float) -> None:
        import websocket  # websocket-client

        self._websocket = websocket
        self._socket = websocket.create_connection(url, subprotocols=list(SUBPROTOCOLS), timeout=timeout_s)
        self.subprotocol = self._socket.getsubprotocol()

    def send_text(self, text: str) -> None:
        self._socket.send(text)

    def send_binary(self, data: bytes) -> None:
        self._socket.send_binary(data)

    def recv(self, timeout_s: float) -> str | bytes | None:
        self._socket.settimeout(timeout_s)
        try:
            frame = self._socket.recv()
        except self._websocket.WebSocketTimeoutException:
            return None
        except (self._websocket.WebSocketConnectionClosedException, OSError) as error:
            raise ConnectionError(str(error)) from error
        if frame == "" or frame is None:  # websocket-client returns "" on a close frame
            raise ConnectionError("closed by the server")
        return frame

    def close(self) -> None:
        try:
            self._socket.close()
        except Exception:  # noqa: BLE001
            pass


class _Websockets(_Transport):
    def __init__(self, url: str, timeout_s: float) -> None:
        from websockets.sync.client import connect

        # WHY compression=None and max_size=None: the SDK server does not negotiate permessage-deflate, and a camera frame
        # can exceed websockets' 1 MiB default message cap
        self._socket = connect(url, subprotocols=list(SUBPROTOCOLS), open_timeout=timeout_s, compression=None, max_size=None)
        self.subprotocol = self._socket.subprotocol

    def send_text(self, text: str) -> None:
        self._socket.send(text)

    def send_binary(self, data: bytes) -> None:
        self._socket.send(data)

    def recv(self, timeout_s: float) -> str | bytes | None:
        from websockets.exceptions import ConnectionClosed

        try:
            return self._socket.recv(timeout=timeout_s)
        except TimeoutError:
            return None
        except ConnectionClosed as error:
            raise ConnectionError(str(error)) from error

    def close(self) -> None:
        try:
            self._socket.close()
        except Exception:  # noqa: BLE001
            pass


def _connect(url: str, timeout_s: float) -> _Transport:
    try:
        import websocket  # noqa: F401

        return _WebsocketClient(url, timeout_s)
    except ImportError:
        pass
    try:
        import websockets.sync.client  # noqa: F401
    except ImportError as error:
        raise AttachError("attach needs a WebSocket client: install `websocket-client` (or `websockets` >= 12)") from error
    return _Websockets(url, timeout_s)


# ---------------------------------------------------------------- the client


@dataclass
class _Advertised:
    id: int
    topic: str
    encoding: str
    schema_name: str
    schema: str | None = None
    schema_encoding: str | None = None

    def wire(self) -> dict[str, Any]:
        channel: dict[str, Any] = {"id": self.id, "topic": self.topic, "encoding": self.encoding, "schemaName": self.schema_name}
        if self.schema is not None:
            channel["schema"] = self.schema
            channel["schemaEncoding"] = self.schema_encoding or "jsonschema"
        return channel


@dataclass
class _State:
    channels: dict[int, Channel] = field(default_factory=dict)  # server channel id -> channel
    subscriptions: dict[int, int] = field(default_factory=dict)  # subscription id -> server channel id
    server_info: dict[str, Any] = field(default_factory=dict)


class Attach:
    """One client of a Foxglove WebSocket server, on its own reader thread. See the module doc."""

    def __init__(self, url: str, *, name: str = "attach", connect_timeout_s: float = 5.0, reconnect: bool = True,
                 wait: bool = True) -> None:
        self.url = url
        self.name = name
        self.connect_timeout_s = connect_timeout_s
        self.reconnect = reconnect
        self.connected = threading.Event()
        self.reconnects = 0
        self.dropped = 0
        self.last_error: str | None = None
        self.counts: dict[str, int] = {}  # topic -> messages received
        self._wanted: set[str] = set()  # topics to (re)subscribe
        self._advertised: dict[str, _Advertised] = {}
        self._next_subscription = 1
        self._next_client_channel = 1
        self._state = _State()
        self._lock = threading.RLock()
        self._send_lock = threading.Lock()
        self._advertise_seen = threading.Condition(self._lock)
        self._queue: queue.Queue[Message] = queue.Queue(maxsize=QUEUE_MESSAGES)
        self._transport: _Transport | None = None
        self._closing = threading.Event()
        self._thread = threading.Thread(target=self._run, name=f"attach-{name}", daemon=True)
        self._first_error: BaseException | None = None
        self._thread.start()
        if wait and not self.connected.wait(connect_timeout_s + 1.0):
            error = self._first_error
            self.close()
            raise AttachError(f"could not attach to {url}: {self.last_error or error or 'timed out'}")

    # ---- what the server offers
    @property
    def server_info(self) -> dict[str, Any]:
        return dict(self._state.server_info)

    @property
    def capabilities(self) -> list[str]:
        return list(self._state.server_info.get("capabilities") or [])

    @property
    def subprotocol(self) -> str | None:
        transport = self._transport
        return transport.subprotocol if transport is not None else None

    def channels(self, wait_for: tuple[str, ...] | list[str] = (), timeout_s: float = 3.0) -> dict[str, Channel]:
        """The advertised channels by topic; with `wait_for`, wait up to `timeout_s` for those topics to appear."""
        deadline = time.monotonic() + timeout_s
        with self._advertise_seen:
            while True:
                by_topic = {channel.topic: channel for channel in self._state.channels.values()}
                missing = [topic for topic in wait_for if topic not in by_topic]
                left = deadline - time.monotonic()
                if not missing or left <= 0:
                    return by_topic
                self._advertise_seen.wait(min(left, 0.2))

    # ---- reading
    def subscribe(self, *topics: str) -> None:
        """Subscribe to these topics now if advertised, and whenever they are (re)advertised later."""
        with self._lock:
            self._wanted.update(topics)
            self._subscribe_wanted()

    def messages(self, timeout_s: float | None = None) -> Iterator[Message]:
        """Messages from subscribed topics as they arrive; stops after `timeout_s` with nothing new (None = forever)."""
        while not self._closing.is_set():
            try:
                yield self._queue.get(timeout=timeout_s if timeout_s is not None else 0.5)
            except queue.Empty:
                if timeout_s is not None:
                    return

    def next(self, topic: str | None = None, timeout_s: float = 5.0) -> Message | None:
        """The next message (on `topic`, if given) within `timeout_s`, else None."""
        deadline = time.monotonic() + timeout_s
        while (left := deadline - time.monotonic()) > 0:
            try:
                message = self._queue.get(timeout=left)
            except queue.Empty:
                return None
            if topic is None or message.topic == topic:
                return message
        return None

    # ---- writing
    def advertise(self, topic: str, *, schema_name: str = "", schema: dict[str, Any] | str | None = None,
                  encoding: str = "json") -> None:
        """Advertise a client channel (the server must offer `clientPublish` and support `encoding`)."""
        with self._lock:
            if topic in self._advertised:
                return
            text = json.dumps(schema) if isinstance(schema, dict) else schema
            channel = _Advertised(self._next_client_channel, topic, encoding, schema_name, text, "jsonschema" if text else None)
            self._next_client_channel += 1
            self._advertised[topic] = channel
            if self.connected.is_set():
                self._require_client_publish(encoding)
                self._send_text({"op": "advertise", "channels": [channel.wire()]})

    def publish(self, topic: str, message: Any) -> bool:
        """Send one message on an advertised topic (a dict/list is JSON-encoded). False when not connected (it is not
        queued: a command that arrives late is worse than one that never arrives)."""
        channel = self._advertised.get(topic)
        if channel is None:
            raise AttachError(f"advertise({topic!r}) first")
        payload = message if isinstance(message, (bytes, bytearray)) else json.dumps(message, separators=(",", ":")).encode()
        if not self.connected.is_set():
            return False
        try:
            with self._send_lock:
                assert self._transport is not None
                self._transport.send_binary(bytes([MESSAGE_DATA]) + channel.id.to_bytes(4, "little") + bytes(payload))
            return True
        except Exception as error:  # noqa: BLE001 - the reader thread notices the drop and reconnects
            self.last_error = f"publish: {type(error).__name__}: {error}"
            return False

    # ---- lifecycle
    def close(self) -> None:
        self._closing.set()
        transport = self._transport
        if transport is not None:
            transport.close()
        if self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=3.0)

    def __enter__(self) -> Attach:
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    # ---- internals
    def _require_client_publish(self, encoding: str) -> None:
        if "clientPublish" not in self.capabilities:
            raise AttachError(f"{self.url} does not accept client messages (no clientPublish capability; "
                              "the server must be started with on_client_message=...)")
        supported = self._state.server_info.get("supportedEncodings") or []
        if encoding not in supported:
            raise AttachError(f"{self.url} does not accept {encoding!r} client messages (supports {supported})")

    def _send_text(self, document: dict[str, Any]) -> None:
        with self._send_lock:
            if self._transport is not None:
                self._transport.send_text(json.dumps(document))

    def _subscribe_wanted(self) -> None:
        if not self.connected.is_set():
            return
        subscribed = set(self._state.subscriptions.values())
        new = []
        for channel in self._state.channels.values():
            if channel.topic in self._wanted and channel.id not in subscribed:
                subscription = self._next_subscription
                self._next_subscription += 1
                self._state.subscriptions[subscription] = channel.id
                new.append({"id": subscription, "channelId": channel.id})
        if new:
            self._send_text({"op": "subscribe", "subscriptions": new})

    def _run(self) -> None:
        attempt = 0
        while not self._closing.is_set():
            try:
                self._transport = _connect(self.url, self.connect_timeout_s)
            except AttachError as error:
                self._first_error = error
                self.last_error = str(error)
                return
            except Exception as error:  # noqa: BLE001 - refused, timed out: back off and retry
                self._first_error = self._first_error or error
                self.last_error = f"{type(error).__name__}: {error}"
                if not self.reconnect:
                    return
                self._closing.wait(RECONNECT_BACKOFF_S[min(attempt, len(RECONNECT_BACKOFF_S) - 1)])
                attempt += 1
                continue
            with self._lock:
                self._state = _State()
            attempt = 0
            try:
                self._read(self._transport)
            except ConnectionError as error:
                self.last_error = f"connection lost: {error}"
            finally:
                self.connected.clear()
                self._transport.close()
            if not self.reconnect or self._closing.is_set():
                return
            self.reconnects += 1
            self._closing.wait(RECONNECT_BACKOFF_S[0])

    def _read(self, transport: _Transport) -> None:
        while not self._closing.is_set():
            frame = transport.recv(0.5)
            if frame is None:
                continue
            if isinstance(frame, (bytes, bytearray)):
                self._data(bytes(frame))
                continue
            message = json.loads(frame)
            op = message.get("op")
            if op == "serverInfo":
                with self._lock:
                    self._state.server_info = message
                    self.connected.set()
                    # WHY re-advertise on every serverInfo: a reconnect is a new session; the server forgot our channels
                    channels = list(self._advertised.values())
                    if channels:
                        if "clientPublish" in (message.get("capabilities") or []):
                            self._send_text({"op": "advertise", "channels": [channel.wire() for channel in channels]})
                        else:
                            self.last_error = "server has no clientPublish capability: client channels not advertised"
                    self._subscribe_wanted()
            elif op == "advertise":
                with self._advertise_seen:
                    for channel in message.get("channels", []):
                        self._state.channels[int(channel["id"])] = Channel(
                            int(channel["id"]), channel["topic"], channel.get("encoding", ""), channel.get("schemaName", ""),
                            channel.get("schema", "") or "")
                    self._subscribe_wanted()
                    self._advertise_seen.notify_all()
            elif op == "unadvertise":
                with self._lock:
                    for channel_id in message.get("channelIds", []):
                        self._state.channels.pop(int(channel_id), None)
                        for subscription, subscribed in list(self._state.subscriptions.items()):
                            if subscribed == int(channel_id):
                                self._state.subscriptions.pop(subscription)
            elif op == "status" and int(message.get("level", 0)) >= 2:
                self.last_error = f"server status: {message.get('message')}"

    def _data(self, frame: bytes) -> None:
        if len(frame) < 13 or frame[0] != MESSAGE_DATA:
            return  # other binary ops (time, service responses) are not ours
        subscription = int.from_bytes(frame[1:5], "little")
        log_time_ns = int.from_bytes(frame[5:13], "little")
        payload = frame[13:]
        channel = self._state.channels.get(self._state.subscriptions.get(subscription, -1))
        if channel is None:
            return
        data = None
        if channel.encoding == "json":
            try:
                data = json.loads(payload)
            except ValueError:
                data = None
        self.counts[channel.topic] = self.counts.get(channel.topic, 0) + 1
        message = Message(channel.topic, log_time_ns, data, payload, time.time())
        while True:
            try:
                self._queue.put_nowait(message)
                return
            except queue.Full:
                try:
                    self._queue.get_nowait()
                    self.dropped += 1
                except queue.Empty:
                    pass
