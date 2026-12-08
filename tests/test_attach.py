"""data_recorder.attach against a REAL FoxgloveSink on a free port (never the service's 8765): what the recorder writes reaches a
subscribed client, and what a client publishes reaches the server's on_client_message callback. Plus the raw wire form the
Foxglove app's Publish panel uses, spoken by websocket-client directly (no attach code), so attach is not its own oracle."""

from __future__ import annotations

import json
import queue
import socket
import time

import pytest

from data_recorder.attach import Attach, AttachError
from data_recorder.recorder import Recorder
from data_recorder.sinks import JOINT_STATE_TOPIC, FoxgloveSink
from data_recorder import teleop

websocket = pytest.importorskip("websocket")


def _port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def _sink(**kwargs) -> FoxgloveSink:
    return FoxgloveSink(port=_port(), name="attach-test", **kwargs)


def _first_joint_message(client, recorder, sink, value):
    """Write a joint sample until one reaches the client (the channel is created by the first write, then advertised and
    subscribed: the first samples can go out before the subscription lands)."""
    deadline = time.time() + 10
    while time.time() < deadline:
        recorder.joints({"revolute_3": value})
        sink.flush()
        message = client.next(JOINT_STATE_TOPIC, timeout_s=0.3)
        if message is not None:
            return message
    return None


def test_subscribe_gets_what_the_recorder_wrote():
    sink = _sink()
    recorder = Recorder(sinks=[sink])
    try:
        with Attach(sink.url, name="test") as client:
            assert client.subprotocol == "foxglove.sdk.v1"
            assert client.server_info["name"] == "attach-test"
            client.subscribe(JOINT_STATE_TOPIC)
            message = None
            deadline = time.time() + 10
            while message is None and time.time() < deadline:
                with recorder.at(wall=time.time()):
                    recorder.joints({"revolute_3": 0.25, "revolute_5": -0.5})
                sink.flush()
                message = client.next(JOINT_STATE_TOPIC, timeout_s=0.3)
            assert message is not None, "no /servo/state reached the client"
            assert message.data["name"] == ["revolute_3", "revolute_5"]
            assert message.data["position"] == pytest.approx([0.25, -0.5])
            assert abs(message.log_time - time.time()) < 30
            assert client.counts[JOINT_STATE_TOPIC] >= 1
    finally:
        recorder.close()


def test_publish_reaches_the_callback_with_topic_message_and_client_id():
    got: queue.Queue = queue.Queue()
    sink = _sink(on_client_message=lambda topic, message, client: got.put((topic, message, client)))
    try:
        with Attach(sink.url, name="commander") as client:
            assert "clientPublish" in client.capabilities
            client.advertise(teleop.COMMAND_TOPIC, schema_name=teleop.SCHEMA_NAME, schema=teleop.SCHEMA)
            command = {"source": "pytest", "kind": "jog", "joint": "revolute_3", "velocity": 0.1}
            deadline = time.time() + 5
            received = None
            while received is None and time.time() < deadline:  # the advertise must land before the first message
                client.publish(teleop.COMMAND_TOPIC, command)
                try:
                    received = got.get(timeout=0.2)
                except queue.Empty:
                    pass
        assert received is not None
        topic, message, client_id = received
        assert topic == teleop.COMMAND_TOPIC and message == command and isinstance(client_id, int)
        assert sink.listener.received >= 1 and sink.listener.errors == 0
    finally:
        sink.close()


def test_a_server_without_client_publish_refuses_advertise_by_name():
    sink = _sink()  # the service's default: on_client_message None
    try:
        with Attach(sink.url) as client:
            assert "clientPublish" not in client.capabilities
            with pytest.raises(AttachError, match="clientPublish"):
                client.advertise(teleop.COMMAND_TOPIC)
    finally:
        sink.close()


def test_the_foxglove_publish_panel_wire_form_reaches_the_callback():
    """Exactly what the Foxglove app sends for a Publish panel on a foxglove-websocket connection: a client `advertise` with
    the topic, encoding json and a schema name, then binary 0x01 | u32 LE channel id | JSON payload."""
    got: queue.Queue = queue.Queue()
    sink = _sink(on_client_message=lambda topic, message, client: got.put((topic, message, client)))
    raw = websocket.create_connection(sink.url, subprotocols=["foxglove.websocket.v1", "foxglove.sdk.v1"], timeout=2)
    try:
        info = json.loads(raw.recv())
        assert info["op"] == "serverInfo" and "clientPublish" in info["capabilities"] and "json" in info["supportedEncodings"]
        raw.send(json.dumps({"op": "advertise", "channels": [{"id": 1, "topic": teleop.COMMAND_TOPIC, "encoding": "json",
                                                              "schemaName": teleop.SCHEMA_NAME}]}))
        time.sleep(0.2)
        raw.send_binary(b"\x01" + (1).to_bytes(4, "little") + json.dumps({"source": "foxglove", "kind": "stop"}).encode())
        topic, message, _client = got.get(timeout=5)
        raw.send_binary(b"\x01" + (1).to_bytes(4, "little") + b"not json")
        _topic, garbage, _client = got.get(timeout=5)
    finally:
        raw.close()
        sink.close()
    assert topic == teleop.COMMAND_TOPIC and message == {"source": "foxglove", "kind": "stop"}
    assert garbage == b"not json"  # handed over as bytes so the arbiter can refuse it by name


def test_attach_reconnects_and_resubscribes_after_the_server_restarts():
    port = _port()
    first = FoxgloveSink(port=port, name="first")
    recorder = Recorder(sinks=[first])
    client = Attach(first.url, name="survivor")
    try:
        client.subscribe(JOINT_STATE_TOPIC)
        assert _first_joint_message(client, recorder, first, 0.1) is not None
        recorder.close()  # closes the sink: the server goes away
        deadline = time.time() + 5
        while client.connected.is_set() and time.time() < deadline:
            time.sleep(0.05)
        assert not client.connected.is_set()
        second = FoxgloveSink(port=port, name="second")
        recorder = Recorder(sinks=[second])
        assert client.connected.wait(10), client.last_error
        message = _first_joint_message(client, recorder, second, 0.2)
        assert message is not None and message.data["position"] == pytest.approx([0.2])
        assert client.reconnects >= 1 and client.server_info["name"] == "second"
    finally:
        client.close()
        recorder.close()


def test_attach_to_nothing_fails_fast_with_the_url():
    with pytest.raises(AttachError, match="could not attach"):
        Attach(f"ws://127.0.0.1:{_port()}", reconnect=False, connect_timeout_s=1)
