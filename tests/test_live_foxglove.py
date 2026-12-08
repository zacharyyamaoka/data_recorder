"""The always-on service's Foxglove backend (2026-12-07): the same recorder front end the Rerun view uses, served as a Foxglove
WebSocket, read back by an independent raw client speaking the foxglove.websocket.v1 subprotocol (websocket-client, never our
own code; the SDK names it foxglove.sdk.v1). A fake tap feeds joints, a camera and coded events; the live data-recorder.service is never touched (own port)."""

from __future__ import annotations

import http.server
import json
import os
import socket
import threading
import time
from pathlib import Path

import pytest

from data_recorder import live
from data_recorder.config import Config, ConfigError, LiveConfig, LowRateConfig, OutputConfig, load_config
from data_recorder.service import Service
from data_recorder.sinks import JOINT_STATE_TOPIC, FoxgloveSink, open_in_foxglove

websocket = pytest.importorskip("websocket")  # websocket-client: an independent raw protocol client

JPEG = bytes.fromhex("ffd8ffe000104a46494600010100000100010000ffd9")  # a minimal JPEG envelope: the bytes must arrive verbatim
CAMERA_TOPIC = "/devices/obsbot/image/real"


def _port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


class FakeTap:
    """Stands in for the box tap + OBSBOT tap: a joint sample, a camera frame and a coded event every 50 ms."""

    def __init__(self, recorder) -> None:
        self.recorder = recorder
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.devices_seen: set[str] = set()
        self.source = "fake tap"

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(5)

    def status(self) -> dict:
        return {"tap": "fake", "state": "live"}

    def _run(self) -> None:
        step = 0
        while not self._stop.wait(0.05):
            with self.recorder.at(wall=time.time()):
                self.recorder.joints({"revolute_5": 0.5, "revolute_11": -0.25}, velocities={"revolute_5": 0.1})
                self.recorder.image("obsbot", JPEG)
                self.recorder.event(f"box.phase picking #{step}", level="WARN")
            step += 1


def _service(tmp_path: Path, port: int, backends=("foxglove",)) -> Service:
    config = Config(rig="fake-arm", live=LiveConfig(backends=tuple(backends), foxglove_port=port, foxglove_remote_access=False),
                    lowrate=LowRateConfig(enabled=False),
                    output=OutputConfig(dir=tmp_path / "out", discovery=tmp_path / "discovery.json"))
    return Service(config)


def _read(client, until, timeout_s: float = 10.0) -> None:
    end = time.time() + timeout_s
    while time.time() < end:
        try:
            frame = client.recv()
        except websocket.WebSocketTimeoutException:
            continue
        if until(frame):
            return
    raise TimeoutError("no matching frame")


def test_service_serves_joints_camera_and_events_to_a_foxglove_client(tmp_path: Path):
    port = _port()
    service = _service(tmp_path, port)
    service.start()
    tap = FakeTap(service.recorder)
    service._taps.append(tap)
    tap.start()
    client = None
    try:
        assert service.live is None and service.foxglove is not None and service.foxglove.port == port
        # WHY offer both: foxglove-sdk 0.31's server speaks `foxglove.sdk.v1` (the renamed foxglove.websocket.v1, same ops and
        # binary framing) and refuses a client offering only the old name; the Foxglove app offers both, as here.
        client = websocket.create_connection(f"ws://127.0.0.1:{port}", subprotocols=["foxglove.websocket.v1", "foxglove.sdk.v1"],
                                             timeout=2)
        assert client.getsubprotocol() == "foxglove.sdk.v1"
        channels: dict[str, dict] = {}
        server_info: dict = {}

        def advertised(frame) -> bool:
            if isinstance(frame, str):
                message = json.loads(frame)
                if message.get("op") == "serverInfo":
                    server_info.update(message)
                if message.get("op") == "advertise":
                    channels.update({channel["topic"]: channel for channel in message["channels"]})
            return {JOINT_STATE_TOPIC, CAMERA_TOPIC, "/events", "/log"} <= set(channels)

        _read(client, advertised)
        assert server_info.get("name") == "fake-arm"
        assert channels[JOINT_STATE_TOPIC]["encoding"] == "json"
        assert json.loads(channels[JOINT_STATE_TOPIC]["schema"])["title"] == "data_recorder/JointState"
        assert channels[CAMERA_TOPIC]["schemaName"] == "foxglove.CompressedImage"
        # one schema per topic, live and history alike: the run/1 MCAPs carry the same two (runs.event_message / log_message)
        assert channels["/events"]["schemaName"] == "data_recorder/Event"
        assert channels["/log"]["schemaName"] == "foxglove.Log" and channels["/log"]["encoding"] == "json"

        by_id = {}
        subscriptions = []
        for number, topic in enumerate((JOINT_STATE_TOPIC, CAMERA_TOPIC, "/events", "/log"), start=1):
            by_id[number] = topic
            subscriptions.append({"id": number, "channelId": channels[topic]["id"]})
        client.send(json.dumps({"op": "subscribe", "subscriptions": subscriptions}))
        received: dict[str, tuple[int, bytes]] = {}

        def data(frame) -> bool:
            if isinstance(frame, bytes) and frame[0] == 0x01:
                topic = by_id[int.from_bytes(frame[1:5], "little")]
                received.setdefault(topic, (int.from_bytes(frame[5:13], "little"), frame[13:]))
            return len(received) == 4

        _read(client, data)
    finally:
        if client is not None:
            client.close()
        service.stop()

    stamp_ns, payload = received[JOINT_STATE_TOPIC]
    joints = json.loads(payload)
    assert abs(stamp_ns / 1e9 - time.time()) < 30  # wall-clock log time, like the run MCAPs
    assert joints["name"] == ["revolute_5", "revolute_11"]
    assert joints["position"] == pytest.approx([0.5, -0.25])  # SI back out of the recorder's degree scalars
    assert joints["position_deg"] == pytest.approx([28.6478897565, -14.3239448783])
    assert joints["velocity"][0] == pytest.approx(0.1) and joints["velocity"][1] is None  # unmeasured stays None
    assert JPEG in received[CAMERA_TOPIC][1]  # protobuf foxglove.CompressedImage carrying the frame verbatim
    event = json.loads(received["/events"][1])
    assert event["_type"] == "data_recorder/Event" and event["name"] == "box.phase"
    assert event["fields"]["text"].startswith("box.phase picking") and event["fields"]["level"] == "WARN"
    log_line = json.loads(received["/log"][1])
    assert log_line["message"].startswith("box.phase picking") and log_line["level"] == 3 and log_line["name"] == "box.phase"
    assert set(log_line["timestamp"]) == {"sec", "nsec"}


def test_a_taken_port_falls_back_to_a_free_one_and_the_discovery_doc_says_which(tmp_path: Path):
    """A script holding 8765 must never cost the always-on robot its Foxglove backend."""
    with socket.socket() as squatter:
        squatter.bind(("127.0.0.1", 0))
        squatter.listen()
        taken = squatter.getsockname()[1]
        service = _service(tmp_path, taken)
        service.start()
        try:
            assert service.foxglove is not None, service.last_error
            assert service.foxglove.port != taken and service.foxglove.requested_port == taken
            service._write_discovery()
            fox = json.loads((tmp_path / "discovery.json").read_text())["foxglove"]
            with socket.create_connection(("127.0.0.1", service.foxglove.port), timeout=1):
                pass
        finally:
            service.stop()
    assert fox["url"] == f"ws://127.0.0.1:{fox['port']}" and fox["port"] != taken and fox["requested_port"] == taken


def test_discovery_doc_names_the_foxglove_url_and_link(tmp_path: Path):
    port = _port()
    service = _service(tmp_path, port)
    service.start()
    try:
        service._write_discovery()
        document = json.loads((tmp_path / "discovery.json").read_text())
    finally:
        service.stop()
    fox = document["foxglove"]
    assert fox["url"] == f"ws://127.0.0.1:{port}"
    assert fox["open"] == open_in_foxglove(fox["url"])
    assert fox["open"].startswith("https://app.foxglove.dev/~/view?ds=foxglove-websocket&ds.url=ws%3A%2F%2F127.0.0.1%3A")
    assert fox["remote_access"] == "off"


def test_both_backends_from_the_rig_toml(tmp_path: Path):
    rig = tmp_path / "rig.toml"
    rig.write_text('[live]\nbackends = ["rerun", "foxglove"]\nfoxglove_port = 9999\n')
    live_config = load_config(rig).live
    assert live_config.backends == ("rerun", "foxglove") and live_config.foxglove_port == 9999
    assert load_config(Path(__file__).parents[1] / "rigs" / "bam_arm.toml").live.backends == ("rerun", "foxglove")
    rig.write_text("[live]\nenabled = true\n")
    assert load_config(rig).live.backends == ("rerun",)  # a rig that says nothing keeps what it had
    rig.write_text('[live]\nbackends = ["tv"]\n')
    with pytest.raises(ConfigError, match="tv"):
        load_config(rig)


def test_device_token_is_read_only_from_env_or_a_private_file(tmp_path: Path, monkeypatch):
    monkeypatch.delenv("FOXGLOVE_DEVICE_TOKEN", raising=False)
    file = tmp_path / "device_token"
    assert live.foxglove_device_token(file) is None
    file.write_text("fox_dt-test\n")
    os.chmod(file, 0o644)
    with pytest.warns(UserWarning, match="chmod 600"):
        assert live.foxglove_device_token(file) is None
    os.chmod(file, 0o600)
    assert live.foxglove_device_token(file) == "fox_dt-test"
    monkeypatch.setenv("FOXGLOVE_DEVICE_TOKEN", "fox_dt-env")
    assert live.foxglove_device_token(file) == "fox_dt-env"


def test_remote_access_gateway_presents_the_device_token_to_the_foxglove_api(tmp_path: Path):
    """The stock SDK gateway (foxglove.start_gateway) against a local mock of the Foxglove API: it asks for the device's info
    with the token in its Authorization header, and a refused token leaves the local WebSocket serving. No real token, no network."""
    seen: list[tuple[str, str, bool]] = []

    class MockApi(http.server.BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            seen.append((self.command, self.path, "fox_dt-test" in (self.headers.get("authorization") or "")))
            self.send_response(401)
            self.send_header("content-type", "application/json")
            self.end_headers()
            self.wfile.write(b'{"error": "mock refuses every token"}')

        def log_message(self, *_args):
            pass

    api = http.server.ThreadingHTTPServer(("127.0.0.1", 0), MockApi)
    threading.Thread(target=api.serve_forever, daemon=True).start()
    sink = FoxgloveSink(port=_port(), name="fake-arm", remote_access=True, device_token="fox_dt-test",
                        api_url=f"http://127.0.0.1:{api.server_address[1]}")
    try:
        end = time.time() + 10
        while not seen and time.time() < end:
            time.sleep(0.05)
        while sink.status()["remote_access"] not in ("Shutdown", "ShuttingDown") and time.time() < end:
            time.sleep(0.05)
        status = sink.status()
        with socket.create_connection(("127.0.0.1", sink.port), timeout=1):
            pass  # the local server is still up
    finally:
        sink.close()
        api.shutdown()
        api.server_close()
    assert seen and seen[0][:2] == ("GET", "/internal/platform/v1/device-info") and seen[0][2], seen
    assert status["remote_access"] in ("Shutdown", "ShuttingDown")
    assert "fox_dt-test" not in json.dumps(status)


def test_remote_access_without_a_token_stays_off(monkeypatch, tmp_path: Path):
    monkeypatch.delenv("FOXGLOVE_DEVICE_TOKEN", raising=False)
    monkeypatch.setattr(live, "DEVICE_TOKEN_FILE", tmp_path / "none")
    sink = FoxgloveSink(port=_port(), remote_access=True)
    try:
        assert sink.gateway is None and sink.status()["remote_access"].startswith("off: no device token")
    finally:
        sink.close()


def test_robot_view_prints_the_live_foxglove_connection(tmp_path: Path, capsys):
    from data_recorder import robot_view

    port = _port()
    service = _service(tmp_path, port)
    service.start()
    try:
        service.recorder.joints({"revolute_5": 0.5})
        service.foxglove.flush()
        service._write_discovery()
        assert robot_view._print_foxglove("bam-arm", discovery=tmp_path / "discovery.json") == 0
    finally:
        service.stop()
    out = capsys.readouterr().out
    assert f"bam-arm live in Foxglove: ws://127.0.0.1:{port}" in out and "/servo/state" in out
    assert "https://app.foxglove.dev/~/view?ds=foxglove-websocket" in out
    assert robot_view._print_foxglove("bam-arm", discovery=tmp_path / "missing.json") == 1


def test_foxglove_app_command_is_the_desktop_deep_link(tmp_path: Path):
    from data_recorder import robot_view

    assert robot_view.foxglove_app_command("ws://127.0.0.1:8770", app="/snap/bin/foxglove-studio") == [
        "/snap/bin/foxglove-studio", "foxglove://open?ds=foxglove-websocket&ds.url=ws://127.0.0.1:8770"]
    # recorder down: --open opens nothing and says why (exit 1), like plain --foxglove
    assert robot_view._open_foxglove("bam-arm", discovery=tmp_path / "missing.json") == 1


def test_a_runs_live_topics_are_advertised_under_the_schema_names_its_mcap_carries(tmp_path: Path):
    """A script's own live server (runs.record(live="foxglove"), what the sim uses): /servo/state and /servo/command are
    advertised under the schema names the run's MCAP gives them, so one Foxglove layout reads the live run and its file."""
    import numpy as np
    from mcap.reader import make_reader
    from robot_msgs.control import ServoCommand, ServoState

    from data_recorder import runs

    run = runs.record("schema-names", kind="sim", live=("foxglove",), root=tmp_path, announce_live=False)
    client = None
    channels: dict[str, dict] = {}
    try:
        (foxglove_live,) = run.live
        client = websocket.create_connection(f"ws://127.0.0.1:{foxglove_live.inner.port}", timeout=2,
                                             subprotocols=["foxglove.websocket.v1", "foxglove.sdk.v1"])
        joints = ("revolute_5", "revolute_11")
        run.log("/servo/state", ServoState(name=joints, position=np.array([0.5, -0.25])))
        run.log("/servo/command", ServoCommand(name=joints, position=np.array([0.5, -0.25])))
        run.log("/notes", {"text": "a plain dict with no _type"})

        def advertised(frame) -> bool:
            if isinstance(frame, str):
                message = json.loads(frame)
                if message.get("op") == "advertise":
                    channels.update({channel["topic"]: channel for channel in message["channels"]})
            return {"/servo/state", "/servo/command", "/notes"} <= set(channels)

        _read(client, advertised)
    finally:
        if client is not None:
            client.close()
        run.close()

    in_the_file: dict[str, tuple[str, dict]] = {}
    for shard in sorted(Path(run.path).glob("*.mcap")):
        with open(shard, "rb") as handle:
            summary = make_reader(handle).get_summary()
            for channel in summary.channels.values():
                schema = summary.schemas[channel.schema_id]
                in_the_file[channel.topic] = (schema.name, json.loads(schema.data))
    assert in_the_file["/servo/state"][0] == "control/ServoState" and in_the_file["/servo/command"][0] == "control/ServoCommand"
    for topic in ("/servo/state", "/servo/command", "/notes"):
        file_name, file_schema = in_the_file[topic]
        assert channels[topic]["schemaName"] == file_name, f"{topic}: live says {channels[topic]['schemaName']!r}, the file {file_name!r}"
        assert json.loads(channels[topic]["schema"]) == file_schema
