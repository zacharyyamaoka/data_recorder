"""examples/sim_device.py: a simulated robot appears as a Foxglove device, live and in history, beside the real arm.

The sim is real: sim2real's MjcfConfig MuJoCo backend of bam_fb_v2, run in the sim2real venv inside no_device_run.py (the
device-free sandbox). Oracles, none of them the code under test: the stock `mcap` reader for the file, an independent raw
WebSocket client (websocket-client) for the live server, and lane C's in-memory mock of Foxglove's REST endpoints
(test_hub.FoxgloveMock) for the upload.
"""

from __future__ import annotations

import importlib.util
import io
import json
import sys
import threading
import time
from pathlib import Path

import pytest
from mcap.reader import make_reader

from data_recorder import hub, layouts
from test_hub import KEY, FoxgloveMock

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "sim_device.py"
spec = importlib.util.spec_from_file_location("sim_device", EXAMPLE)
sim_device = importlib.util.module_from_spec(spec)
sys.modules["sim_device"] = sim_device  # dataclasses look their module up there
spec.loader.exec_module(sim_device)

needs_sim = pytest.mark.skipif(not (sim_device.SIM_PYTHON.exists() and sim_device.MODEL.exists() and sim_device.NO_DEVICE_RUN.exists()),
                               reason="the sim2real venv, the bam_fb_v2 model or no_device_run.py is not on this machine")


@pytest.fixture(scope="module")
def five_seconds(tmp_path_factory):
    """One 5 s sim run (not paced: ~1 s of wall time), recorded with no live view."""
    root = tmp_path_factory.mktemp("runs")
    return sim_device.record_sim(5.0, realtime=False, live=False, root=root, announce=None)


def _messages(run_path: Path):
    out = []
    for mcap in sorted(run_path.glob("run.*.mcap")):
        with open(mcap, "rb") as handle:
            for schema, channel, message in make_reader(handle).iter_messages():
                out.append((channel.topic, json.loads(message.data)))
    return out


@needs_sim
def test_the_sim_runs_sandboxed_and_records_the_real_arms_topics_and_joint_names(five_seconds):
    run = five_seconds
    assert run.sandboxed, "the sim must run inside no_device_run.py"
    assert run.robot == "sim:bam_fb_v2" and run.device == "sim-bam_fb_v2"
    assert run.sim_seconds == pytest.approx(5.0, abs=0.05)
    manifest = json.loads((run.path / "run.json").read_text())
    assert (manifest["kind"], manifest["backend"], manifest["robot"]) == ("sim", "mujoco", "bam_fb_v2")
    messages = _messages(run.path)
    topics = {topic for topic, _ in messages}
    profile = layouts.REAL_ARM
    # the same layouts open on it: the real arm's state, command and event topics, and its joint names
    assert {profile.joint_state_topic, profile.joint_command_topic, profile.events_topic} <= topics
    states = [body for topic, body in messages if topic == profile.joint_state_topic]
    assert len(states) == run.states >= 240  # 50 Hz for 5 s
    assert tuple(states[-1]["name"]) == profile.joints
    positions = states[-1]["position"]["data"] if isinstance(states[-1]["position"], dict) else states[-1]["position"]
    assert all(isinstance(value, float) for value in positions)  # finite numbers, no NaN (strict JSON for Foxglove)


@needs_sim
def test_the_cycle_stages_are_events_in_the_mcap_and_in_events_jsonl(five_seconds):
    run = five_seconds
    in_mcap = [body["name"] for topic, body in _messages(run.path) if topic == "/events"]
    for stage in ("sim.start", "cycle.approach", "cycle.open", "cycle.descend", "cycle.close", "cycle.lift", "cycle.return",
                  "cycle.done", "sim.end"):
        assert stage in in_mcap, stage
    sidecar = [json.loads(line)["name"] for line in (run.path / "events.jsonl").read_text().splitlines()]
    assert sorted(sidecar) == sorted(in_mcap)
    done = [json.loads(line) for line in (run.path / "events.jsonl").read_text().splitlines()
            if json.loads(line)["name"] == "cycle.done"][0]
    # the physics is real: the PD tracks the commanded cycle, but not perfectly
    assert 0.0 < done["fields"]["worst_tracking_deg"] < 15.0


@needs_sim
def test_upload_sends_the_recording_and_its_events_to_the_sim_device(five_seconds, tmp_path):
    run = five_seconds
    mock = FoxgloveMock()
    try:
        connection = hub.Hub(mock.url, KEY)
        result = sim_device.upload_run(run.path, connection=connection, dry_run=False, ledger_dir=tmp_path)
        assert not result.dry_run and result.device == "sim-bam_fb_v2"
        assert list(mock.devices) == ["sim-bam_fb_v2"]
        # no device properties the org never defined (Foxglove drops unknown keys): the org here defines none, so none go
        created = [call[3] for call in mock.calls if call[:2] == ("POST", "/v1/devices")]
        assert created == [{"name": "sim-bam_fb_v2"}]
        device_id = mock.devices["sim-bam_fb_v2"]["id"]
        chunks = sorted(run.path.glob("run.*.mcap"))
        assert len(mock.uploads) == len(chunks) >= 1
        for token, body in mock.uploads.items():
            assert body["deviceId"] == device_id and body["key"].startswith(run.run_id + "/") and body["filename"].endswith(".mcap")
            assert mock.received[token] == (run.path / body["key"].split("/", 1)[1]).read_bytes()
        assert result.events_posted == len(mock.events) == len(result.events)
        assert all(event["deviceId"] == device_id for event in mock.events)
        texts = [event["metadata"]["text"] for event in mock.events]
        assert any(text.startswith("cycle.close") for text in texts)
        assert any(text.startswith("run start:") for text in texts)
        # a second upload sends nothing: the ledger and Foxglove's upload key
        again = sim_device.upload_run(run.path, connection=connection, dry_run=False, ledger_dir=tmp_path)
        assert again.plan.uploads == () and again.events_posted == 0
        assert len(mock.uploads) == len(chunks)
    finally:
        mock.close()


@needs_sim
def test_without_a_key_the_upload_is_a_dry_run_that_names_where_the_key_goes(five_seconds, tmp_path, monkeypatch):
    monkeypatch.delenv("FOXGLOVE_API_KEY", raising=False)
    monkeypatch.setattr(hub, "KEY_FILE", tmp_path / "no_key_here")
    result = sim_device.upload_run(five_seconds.path, ledger_dir=tmp_path)
    assert result.dry_run and "no Foxglove API key" in result.reason and "no_key_here" in result.reason
    assert [upload.reason for upload in result.plan.uploads] == ["sim run"] * len(result.plan.uploads)
    assert not list(tmp_path.glob("*.jsonl"))  # a dry run writes no ledger


@needs_sim
def test_live_the_sim_is_a_foxglove_websocket_source_with_the_arms_topics(tmp_path):
    websocket = pytest.importorskip("websocket")
    announced = io.StringIO()  # record_sim prints the live ws:// URL here, as it does on stderr for a person
    found: dict = {}
    worker = threading.Thread(target=lambda: found.update(run=sim_device.record_sim(4.0, realtime=True, live=("foxglove",),
                                                                                      root=tmp_path, announce=announced)))
    worker.start()
    client = None
    try:
        deadline = time.time() + 15
        while "ws://" not in announced.getvalue() and time.time() < deadline:
            time.sleep(0.05)
        url = next(word for word in announced.getvalue().split() if word.startswith("ws://"))
        client = websocket.create_connection(url, timeout=1, subprotocols=["foxglove.websocket.v1", "foxglove.sdk.v1"])
        channels: dict = {}
        server: dict = {}
        end = time.time() + 10
        while time.time() < end and not {"/servo/state", "/servo/command", "/events"} <= set(channels):
            try:
                frame = client.recv()
            except websocket.WebSocketTimeoutException:
                continue
            if isinstance(frame, str):
                message = json.loads(frame)
                if message.get("op") == "serverInfo":
                    server.update(message)
                if message.get("op") == "advertise":
                    channels.update({channel["topic"]: channel for channel in message["channels"]})
        assert {"/servo/state", "/servo/command", "/events"} <= set(channels)
        assert server.get("name", "").startswith("sim-bam_fb_v2")
    finally:
        if client is not None:
            client.close()
        worker.join(timeout=30)
    assert found["run"].live_url == url
