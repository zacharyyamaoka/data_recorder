"""Live sinks for a run/1 `record()`: the same `run.log()` call that writes the MCAP also streams to a live viewer.

    record("sine", live="auto")       # default: stream into the always-on data-recorder's Rerun viewer if it is running
    record("sine", live="rerun")      # that viewer, or our own loopback Rerun server if the service is down (prints the URL)
    record("sine", live="spawn")      # pop Rerun's native viewer window (asked for, so it may take focus)
    record("sine", live="foxglove")   # a Foxglove WebSocket server on 127.0.0.1:8765 — open it in Foxglove
    record("sine", live=("rerun", "foxglove"))   # several at once
    record("sine", live=None)         # file only

`ROBOT_RUNS_LIVE` (comma list, or "off") replaces the default for every script without touching code.

WHY sources-and-sinks (Zach, 2026-11-30): "while the robot is running, even if a script, a rerun viewer would come up and
show the logs live". Rerun's and Foxglove's SDKs both fan one log call out to several sinks (Rerun: `set_sinks(GrpcSink,
FileSink)`; Foxglove: a context with a WebSocket server and an MCAP writer). Here the MCAP file is the record and always
on; a live sink is a view of it and best-effort: if it fails it is dropped with one warning, and the run keeps recording.

WHY "auto" streams into the service instead of opening a window: his standing rule is that nothing an agent or script
starts takes focus. The data-recorder service already serves the live web viewer (127.0.0.1:9090) and a gRPC proxy on
loopback; a run streamed there shows up as its own recording beside the live cell. "spawn" is the explicit opt-in to a window.
"""

from __future__ import annotations

import json
import os
import queue
import socket
import sys
import threading
import time
import warnings
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

from data_recorder.schema import DEFAULT_GRPC_PORT, DEFAULT_WEB_PORT, LOOPBACK, TIMELINE_T, TIMELINE_WALL, device_field, viewer_url

DISCOVERY = Path("~/.cache/data-recorder/rerun.json")
SERVICE_FRESH_S = 30.0  # the service rewrites its discovery doc every few seconds while it runs
FOXGLOVE_PORT = 8765
MODES = ("auto", "rerun", "spawn", "foxglove")
FLUSH_TIMEOUT_S = 5.0
CLOSE_TIMEOUT_S = 8.0  # a live sink's whole close; past it the run closes anyway and the sink is abandoned
QUEUE_MESSAGES = 10_000  # per live sink; past this the oldest are dropped (the MCAP still has them)


class LiveSink:
    """One live destination. `log` must never raise into the run, and never block it for long."""

    url: str | None = None

    def log(self, topic: str, seconds: float, tree: Any, value: Any) -> None:  # pragma: no cover - interface
        raise NotImplementedError

    def close(self) -> None:
        pass


# ---------------------------------------------------------------- choosing


def requested(live: str | Iterable[str] | None | bool) -> list[str]:
    """The live modes to open: the argument, else `$ROBOT_RUNS_LIVE`, else "auto"."""
    if live is False:
        return []
    if live is None or live is True:
        env = os.environ.get("ROBOT_RUNS_LIVE")
        if env is None:
            return ["auto"] if live is None else ["rerun"]
        live = env
    if isinstance(live, str):
        live = [part.strip() for part in live.split(",")]
    modes = [m for m in live if m and m not in ("off", "none", "0")]
    unknown = [m for m in modes if m not in MODES]
    if unknown:
        raise ValueError(f"live must be among {MODES} (or None/off), got {unknown}")
    return modes


def service_proxy(discovery: Path | None = None) -> tuple[str, str] | None:
    """(gRPC proxy, viewer URL) of the running data-recorder service, or None if it is not running."""
    try:
        doc = json.loads(Path(discovery or DISCOVERY).expanduser().read_text())
    except (OSError, ValueError):
        return None
    if time.time() - float(doc.get("updated", 0)) > SERVICE_FRESH_S:
        return None
    view_cmd = str(doc.get("view_cmd", ""))
    proxy = view_cmd.split("--url", 1)[1].strip().split()[0] if "--url" in view_cmd else \
        f"rerun+http://{LOOPBACK}:{DEFAULT_GRPC_PORT}/proxy"
    host = proxy.split("://", 1)[-1].split("/", 1)[0].split(":")[0]
    port = int(proxy.rsplit(":", 1)[1].split("/")[0])
    try:  # the doc is fresh but make sure the proxy really answers
        with socket.create_connection((host, port), timeout=0.3):
            pass
    except OSError:
        return None
    return proxy, str(doc.get("viewer_url") or viewer_url(port, DEFAULT_WEB_PORT))


def open_sinks(modes: list[str], *, run_id: str, name: str, announce: bool = True) -> list[LiveSink]:
    sinks: list[LiveSink] = []
    for mode in modes:
        try:
            sink = _open(mode, run_id=run_id, name=name)
        except Exception as error:  # a live view is never worth failing the run
            if mode != "auto":
                warnings.warn(f"live {mode!r} not opened: {type(error).__name__}: {error}", stacklevel=3)
            continue
        if sink is None:
            continue
        sink = Background(sink)
        sinks.append(sink)
        if announce and sink.url:
            print(f"[run] {name}: live in {sink.url}", file=sys.stderr)
    return sinks


def _open(mode: str, *, run_id: str, name: str) -> LiveSink | None:
    if mode == "foxglove":
        return FoxgloveLive(run_id=run_id, name=name)
    if mode == "spawn":
        return RerunLive(run_id=run_id, name=name, spawn=True)
    service = service_proxy()
    if service is not None:
        return RerunLive(run_id=run_id, name=name, proxy=service[0], url=service[1])
    if mode == "auto":
        return None  # no service, nothing asked for explicitly: file only, silently
    return RerunLive(run_id=run_id, name=name, own_server=True)


class Background(LiveSink):
    """Runs a live sink on its own thread behind a bounded queue that drops the OLDEST message when full.

    WHY: Rerun's `log` blocks once its 100 MiB queue is full (a viewer that died mid-run), and a robot's control loop must
    never wait on a viewer. `run.log()` only ever does a `put_nowait`. `dropped` counts what the view lost.
    """

    def __init__(self, inner: LiveSink, size: int | None = None) -> None:
        self.inner = inner
        self.url = inner.url
        self.dropped = 0
        self.failed: BaseException | None = None
        self._queue: queue.Queue = queue.Queue(maxsize=size or QUEUE_MESSAGES)
        self._thread = threading.Thread(target=self._drain, name=f"live-{type(inner).__name__}", daemon=True)
        self._thread.start()

    def log(self, topic: str, seconds: float, tree: Any, value: Any) -> None:
        if self.failed is not None:
            raise RuntimeError(f"{type(self.inner).__name__} failed: {self.failed}")
        item = (topic, seconds, tree, value)
        while True:
            try:
                self._queue.put_nowait(item)
                return
            except queue.Full:
                try:
                    self._queue.get_nowait()
                    self.dropped += 1
                except queue.Empty:
                    pass

    def _drain(self) -> None:
        while True:
            item = self._queue.get()
            if item is None:
                return
            if self.failed is None:
                try:
                    self.inner.log(*item)
                except BaseException as error:  # reported on the next log() and dropped there by the run
                    self.failed = error

    def close(self, timeout_s: float = 10.0) -> None:
        """Stop the view within `timeout_s` in all, whatever the viewer does (a stalled one is abandoned)."""
        deadline = time.monotonic() + min(timeout_s, CLOSE_TIMEOUT_S)
        while True:  # never block: make room by dropping the oldest, as log() does
            try:
                self._queue.put_nowait(None)
                break
            except queue.Full:
                try:
                    self._queue.get_nowait()
                    self.dropped += 1
                except queue.Empty:
                    pass
        self._thread.join(max(0.0, deadline - time.monotonic()))
        if self.dropped:
            warnings.warn(f"live {type(self.inner).__name__}: {self.dropped} messages dropped (the MCAP has them all)")
        closer = threading.Thread(target=self._close_inner, name="live-close", daemon=True)
        closer.start()
        closer.join(max(0.0, deadline - time.monotonic()))
        if closer.is_alive() or self._thread.is_alive():
            warnings.warn(f"live {type(self.inner).__name__}: close timed out after {min(timeout_s, CLOSE_TIMEOUT_S):.1f} s;"
                          " abandoned")
            if isinstance(self.inner, RerunLive):
                # WHY: Rerun's atexit hook flushes every stream with no timeout, so an abandoned stream to a stalled viewer
                # kept the script from ever exiting (measured 2026-11-30). Its data is in the MCAP; let the process go.
                import rerun

                rerun.unregister_shutdown()

    def _close_inner(self) -> None:
        try:
            self.inner.close()
        except Exception as error:
            warnings.warn(f"live {type(self.inner).__name__}: close failed: {type(error).__name__}: {error}")


# ---------------------------------------------------------------- Rerun


def _leaves(tree: Any, prefix: str = "") -> Iterable[tuple[str, Any]]:
    if isinstance(tree, Mapping):
        for key, value in tree.items():
            if key != "_type":
                yield from _leaves(value, f"{prefix}/{key}" if prefix else str(key))
    elif isinstance(tree, list) and tree and all(isinstance(v, (int, float, bool)) for v in tree):
        for index, value in enumerate(tree):
            yield f"{prefix}/{index}" if prefix else str(index), value
    else:
        yield prefix, tree


def log_tree(stream: Any, root: str, tree: Any, *, max_text: int | None = None) -> None:
    """A JSON tree into `stream` at `root`: numbers as Scalars at `<root>/<field>` in the house display units (rad -> deg,
    m -> mm: `schema.device_field`), strings as a TextLog. Shared by the live sink and robot-view's run replay (2026-12-07),
    so a run looks the same live and afterwards. `max_text` skips longer strings (an encoded image is not a log line)."""
    import rerun as rr

    for path, leaf in _leaves(tree):
        field = path.rsplit("/", 1)[-1] if path else ""
        name, scale, _unit = device_field(field)
        target = root + ("/" + path.rsplit("/", 1)[0] + "/" + name if "/" in path else ("/" + name if name else ""))
        if isinstance(leaf, bool):
            stream.log(target, rr.Scalars(float(leaf)))
        elif isinstance(leaf, (int, float)):
            stream.log(target, rr.Scalars(float(leaf) * scale))
        elif isinstance(leaf, str) and (max_text is None or len(leaf) <= max_text):
            stream.log(target or root, rr.TextLog(leaf))


class RerunLive(LiveSink):
    """A Rerun recording named after the run (recording id = run id), streamed over gRPC.

    Numbers become Scalars at `<topic>/<field>`, with the house display units (rad -> deg for position and velocity,
    metres -> mm for linear_position: `schema.device_field`); strings become a TextLog; robot_msgs values go through
    `robot_msgs.viz.rerun.log`, so a Pose draws as a frame exactly as everywhere else.
    """

    def __init__(self, *, run_id: str, name: str, proxy: str | None = None, url: str | None = None,
                 spawn: bool = False, own_server: bool = False) -> None:
        import rerun as rr

        from data_recorder.schema import APPLICATION_ID

        self._rr = rr
        self._server = None
        self.stream = rr.RecordingStream(APPLICATION_ID, recording_id=run_id)
        self.stream.send_recording_name(name) if hasattr(self.stream, "send_recording_name") else None
        if spawn:
            from data_recorder.sinks import _rerun_cli

            # WHY prepend the real binary's folder: Rerun 0.40's spawn() runs `rerun` from PATH and a Run button's shell has
            # no venv on PATH (spawn has no executable_path parameter in 0.40)
            binary = Path(_rerun_cli())
            if binary.is_absolute():
                os.environ["PATH"] = f"{binary.parent}{os.pathsep}{os.environ.get('PATH', '')}"
            self.stream.spawn(connect=True)
            self.url = "Rerun viewer window"
        else:
            if own_server:
                from data_recorder.sinks import _start_rerun_server

                grpc_port, web_port = _free_port(), _free_port()
                self._server = _start_rerun_server(grpc_port, web_port, "1GiB", 15.0)
                proxy, url = f"rerun+http://{LOOPBACK}:{grpc_port}/proxy", viewer_url(grpc_port, web_port)
            self.stream.connect_grpc(proxy)
            self.url = url
        try:
            from robot_msgs.viz import rerun as robot_viz

            self._robot_viz = robot_viz
        except ImportError:  # pragma: no cover - robot_msgs[rerun] is a dependency
            self._robot_viz = None

    def log(self, topic: str, seconds: float, tree: Any, value: Any) -> None:
        rr = self._rr
        stream = self.stream
        stream.set_time(TIMELINE_T, duration=seconds)
        stream.set_time(TIMELINE_WALL, timestamp=time.time())
        root = "/" + topic.strip("/")
        if self._robot_viz is not None and type(value) in self._robot_viz.log.registry and type(value) is not object:
            self._robot_viz.log(value, root.strip("/").replace("/", "_"), recording=stream)
            return
        log_tree(stream, root, tree)

    def close(self) -> None:
        try:
            # WHY a timeout: Rerun 0.40's flush() waits forever by default (timeout_sec=1e38); a viewer that went away
            # hung two demo runs at close (2026-11-30). Five seconds, then the view gives up — the MCAP already has it all.
            try:
                self.stream.flush(timeout_sec=FLUSH_TIMEOUT_S)
            except Exception:
                pass
            self.stream.disconnect()
        finally:
            if self._server is not None:
                from data_recorder.sinks import _stop

                # WHY stop our own server at close: a script's viewer server must not outlive it (leaked servers took
                # the desktop down, 2026-10-05). The always-on service's viewer keeps everything that went there.
                _stop(self._server)


def _free_port() -> int:
    with socket.socket() as probe:
        probe.bind((LOOPBACK, 0))
        return probe.getsockname()[1]


# ---------------------------------------------------------------- Foxglove


class ClientMessages:
    """A foxglove.websocket.ServerListener that hands every client-published message to `callback(topic, message, client_id)`.

    `message` is the decoded JSON for a json channel (the only encoding the server then advertises), else the raw bytes; a
    payload that is not valid JSON arrives as bytes too, so the callback can refuse it by name. The callback runs on the
    SDK's thread: keep it short (put the message on a queue). An exception in it is counted in `errors`, never raised into
    the server. Added 2026-12-07 (teleop, docs/TELEOP.md): the protocol's client-publish half, opt in per server.
    """

    def __init__(self, callback: Any) -> None:
        self.callback = callback
        self.channels: dict[tuple[int, int], Any] = {}  # (client id, client channel id) -> foxglove ClientChannel
        self.received = 0
        self.errors = 0
        self.last_error: str | None = None

    # WHY explicit no-ops: foxglove-sdk 0.31 calls every ServerListener method the object lacks and logs "Callback failed:
    # AttributeError" per call (measured 2026-12-07); subscribe/unsubscribe come with every client, the rest only with
    # capabilities this listener never turns on.
    def on_subscribe(self, client: Any, channel: Any) -> None:
        return None

    def on_unsubscribe(self, client: Any, channel: Any) -> None:
        return None

    def on_client_advertise(self, client: Any, channel: Any) -> None:
        self.channels[(client.id, channel.id)] = channel

    def on_client_unadvertise(self, client: Any, client_channel_id: int) -> None:
        self.channels.pop((client.id, client_channel_id), None)

    def on_message_data(self, client: Any, client_channel_id: int, data: bytes) -> None:
        channel = self.channels.get((client.id, client_channel_id))
        if channel is None:
            return
        self.received += 1
        payload: Any = bytes(data)
        if channel.encoding == "json":
            try:
                payload = json.loads(payload)
            except ValueError:
                pass
        try:
            self.callback(channel.topic, payload, client.id)
        except Exception as error:  # noqa: BLE001 - a bad command must never take the server down
            self.errors += 1
            self.last_error = f"{type(error).__name__}: {error}"


def client_publish_options(on_client_message: Any) -> dict[str, Any]:
    """foxglove.start_server keyword arguments that turn on client publish (JSON only) and route it to `on_client_message`;
    {} for None, so a server started without it behaves exactly as before.

    WHY JSON only: every command a person or a dashboard sends is small, and the Foxglove app's Publish panel sends JSON on a
    foxglove-websocket connection; one encoding is one parser to trust."""
    if on_client_message is None:
        return {}
    from foxglove.websocket import Capability

    return {"capabilities": [Capability.ClientPublish], "supported_encodings": ["json"],
            "server_listener": ClientMessages(on_client_message)}


def schema_in_the_run_file(tree: Any) -> tuple[str, str] | None:
    """(schema name, JSON schema text) the run's MCAP registers for the message `tree`, or None when the live message is
    not the file's (a bare number or list is sent live wrapped as {"value": ...}).

    WHY one helper: Foxglove picks panels and layouts by schema NAME, so a live topic must be advertised under the name
    its file carries: a well-known type (foxglove.Log, data_recorder/Event) with its full schema, a robot_msgs message
    (`/servo/state`) as "control/ServoState", exactly what runs._Shard.add writes. Without it the SDK invented a name
    ("schema-f5wrpOiP") and a layout made on the live sim did not match the same run opened from disk.
    """
    from data_recorder.runs import KNOWN_SCHEMAS, _type_name

    if not isinstance(tree, Mapping):
        return None
    name = _type_name(tree)
    known = KNOWN_SCHEMAS.get(name)
    return name, json.dumps(known if known else {"title": name, "type": "object"})


class FoxgloveLive(LiveSink):
    """A Foxglove WebSocket server on loopback (port 8765, the next free one if taken), one JSON channel per topic.

    Its own `foxglove.Context` so two runs in one process never share channels. Needs the `foxglove` extra.
    `on_client_message(topic, message, client_id)` (default off) also accepts messages clients publish (client_publish_options).
    """

    def __init__(self, *, run_id: str, name: str, port: int = FOXGLOVE_PORT, on_client_message: Any = None) -> None:
        import foxglove

        self._foxglove = foxglove
        self._context = foxglove.Context()
        self._channels: dict[str, Any] = {}
        options = client_publish_options(on_client_message)
        self.listener = options.get("server_listener")
        try:
            self._server = foxglove.start_server(name=name, host=LOOPBACK, port=port, context=self._context, session_id=run_id,
                                                 **options)
        except Exception:
            self._server = foxglove.start_server(name=name, host=LOOPBACK, port=_free_port(), context=self._context,
                                                 session_id=run_id, **options)
        self.port = self._server.port
        from data_recorder.sinks import open_in_foxglove

        websocket_url = f"ws://{LOOPBACK}:{self.port}"
        # WHY the link in the one announced line: it is this run's OWN server (never the always-on robot's), and the
        # person needs exactly one place that says where to open it.
        self.url = f"{websocket_url} (Foxglove: Open connection > Foxglove WebSocket, or {open_in_foxglove(websocket_url)})"

    def log(self, topic: str, seconds: float, tree: Any, value: Any) -> None:
        from data_recorder.runs import dumps_json

        if topic not in self._channels:
            named = schema_in_the_run_file(tree)
            schema = (self._foxglove.Schema(name=named[0], encoding="jsonschema", data=named[1].encode())
                      if named else None)
            self._channels[topic] = self._foxglove.Channel(topic, schema=schema, message_encoding="json", context=self._context)
        payload = tree if isinstance(tree, Mapping) else {"value": tree}
        self._channels[topic].log(dumps_json(payload).encode(), log_time=int(round(seconds * 1e9)))

    def close(self) -> None:
        self._server.stop()


# ---------------------------------------------------------------- Foxglove credentials

DEVICE_TOKEN_FILE = Path("~/.config/foxglove/device_token")


def foxglove_device_token(path: Path | None = None) -> str | None:
    """The Foxglove device token for Remote Access: `$FOXGLOVE_DEVICE_TOKEN`, else `~/.config/foxglove/device_token`.

    A file readable by group or others is refused with a warning (it is a credential: `chmod 600` it). The token is only ever
    handed to foxglove.start_gateway; nothing here prints, logs or writes it. None when there is none (Remote Access off)."""
    token = os.environ.get("FOXGLOVE_DEVICE_TOKEN", "").strip()
    if token:
        return token
    file = (path or DEVICE_TOKEN_FILE).expanduser()
    try:
        mode = file.stat().st_mode
    except OSError:
        return None
    if mode & 0o077:
        warnings.warn(f"{file} is readable by others (mode {mode & 0o777:o}); chmod 600 it. Remote Access stays off.")
        return None
    try:
        return file.read_text().strip() or None
    except OSError:
        return None
