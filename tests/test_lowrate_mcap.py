"""The continuous timeline (2026-12-07): the always-on recorder's low-rate tier is ALSO a run/1.x low-tier MCAP per rotation,
on the live Foxglove topics and schemas, under the robot's catalog id, so hub.sync uploads it as the device's history. A fake
tap feeds a real Service for a few seconds; the stock mcap reader, the catalog and the hub's cost policy read the result."""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path

import pytest
from mcap.reader import make_reader

from data_recorder import catalog, hub, layouts, runs
from data_recorder.config import Config, LiveConfig, LowRateConfig, OutputConfig, load_config
from data_recorder.service import Service

JPEG = bytes.fromhex("ffd8ffe000104a46494600010100000100010000ffd9")
ROBOT_SPECS = (catalog.RobotSpec(id="bam-arm", label="test arm", runs=({"robot": "bam-arm", "backend": "real"},)),)


class FakeTap:
    """The box tap + OBSBOT + coded events: measured and commanded joints, a frame and an event every 50 ms."""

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
                self.recorder.joints({"revolute_5": 0.5, "revolute_11": -0.25})
                self.recorder.joints({"revolute_5": 0.55, "revolute_11": -0.2}, kind="command")
                self.recorder.device("obsbot", temperature=31.0)
                self.recorder.image("obsbot", JPEG)
                self.recorder.audio("obsbot_mic", bytes(4 * 2400), sample_rate=48000, channels=2)  # 50 ms of silence
                if step % 10 == 0:
                    self.recorder.event(f"box.phase picking #{step}", level="WARN")
            step += 1


def _messages(run_path: Path) -> list[tuple[str, str, float, dict]]:
    out = []
    for shard in sorted(run_path.glob("run.*.mcap")):
        with shard.open("rb") as handle:
            for schema, channel, message in make_reader(handle).iter_messages(log_time_order=True):
                out.append((channel.topic, schema.name, message.log_time / 1e9, json.loads(message.data)))
    return out


@pytest.fixture(scope="module")
def recorded(tmp_path_factory):
    tmp_path = tmp_path_factory.mktemp("lowrate")
    root = tmp_path / "runs"
    config = Config(rig="bam-arm", live=LiveConfig(enabled=False),
                    lowrate=LowRateConfig(rate_hz=2.0, mcap=True, mcap_root=str(root), mcap_image_every_s=60.0),
                    output=OutputConfig(dir=tmp_path / "out", discovery=tmp_path / "discovery.json"))
    service = Service(config)
    service.start()
    tap = FakeTap(service.recorder)
    service._taps.append(tap)
    tap.start()
    started = time.time()
    time.sleep(3.0)
    service.stop()
    return root, service, started, time.time()


def test_a_low_tier_run_exists_with_the_live_topics(recorded):
    root, service, started, ended = recorded
    manifests = sorted(root.glob("*/*/run.json"))
    assert len(manifests) == 1
    manifest = json.loads(manifests[0].read_text())
    assert manifest["schema"] == "run/1" and manifest["robot"] == "bam-arm" and manifest["backend"] == "real"
    assert manifest["fidelity"] == {"tier": "low", "rate_hz": 2.0} and manifest["ended_utc"]
    messages = _messages(manifests[0].parent)
    schemas = {topic: schema for topic, schema, _t, _m in messages}
    assert schemas == {"/servo/state": "data_recorder/JointState", "/servo/command": "data_recorder/JointState",
                       "/devices/obsbot": "data_recorder/DeviceFields", "/devices/obsbot/image/real": "foxglove.CompressedImage",
                       "/events": "data_recorder/Event", "/log": "foxglove.Log",
                       # the microphone's level scalars; its PCM (/devices/obsbot_mic/audio/real) is never in the low tier
                       "/devices/obsbot_mic": "data_recorder/DeviceFields"}
    state = [m for topic, _s, _t, m in messages if topic == "/servo/state"]
    assert state[0]["name"] == ["revolute_5", "revolute_11"] and state[0]["position"] == pytest.approx([0.5, -0.25])
    assert state[0]["position_deg"] == pytest.approx([28.6478897565, -14.3239448783])
    # thinned per source entity to 2 Hz: ~3 s gives at most 7 samples, never the tap's 20 Hz
    assert 2 <= len(state) <= 8
    # one camera frame a minute at most: ONE in 3 s, the bytes intact (base64 in JSON foxglove.CompressedImage)
    import base64

    frames = [m for topic, _s, _t, m in messages if topic == "/devices/obsbot/image/real"]
    assert len(frames) == 1 and base64.b64decode(frames[0]["data"]) == JPEG and frames[0]["format"] == "jpeg"
    # events are never thinned, and carry the absolute wall time
    logs = [(t, m) for topic, _s, t, m in messages if topic == "/log"]
    assert len(logs) >= 3 and all(started - 1 <= t <= ended + 1 for t, _m in logs)
    assert logs[0][1]["message"].startswith("box.phase picking") and logs[0][1]["level"] == 3


def test_the_same_layouts_read_it(recorded):
    """The live arm's layouts open the device's history: every topic a Live arm / Fault review panel reads is in the run."""
    root = recorded[0]
    topics = {topic for topic, *_ in _messages(next(root.glob("*/*")))}
    for layout in (layouts.live_arm(), layouts.fault_review()):
        # WHY minus the microphone's PCM (2026-12-08): the low tier carries its LEVEL (/devices/obsbot_mic, asserted here);
        # the sound itself is full rate or nothing and lives in the audio run on the same timeline (tests/test_audio.py)
        assert layouts.REAL_ARM.audio_topic not in topics
        wanted = layout.topics - {layouts.REAL_ARM.audio_topic}
        assert wanted <= topics, (layout.name, sorted(wanted - topics))


def test_the_catalog_and_the_hub_plan_take_it_as_the_device_timeline(recorded, monkeypatch):
    root, _service, started, ended = recorded
    monkeypatch.setenv("ROBOT_RUNS_ROOT", str(root))
    monkeypatch.setenv("ROBOT_RUNS_ROOTS_FILE", str(root / "no-roots-file"))
    summaries = catalog.run_summaries([root], cache=root.parent / "cache")
    items = catalog.timeline("bam-arm", started - 60, ended + 60, specs=ROBOT_SPECS, runs=summaries)
    assert [(item.kind, item.robot) for item in items] == [("run", "bam-arm")]
    monkeypatch.setattr(catalog, "timeline", lambda robot, since, until: items)
    found = hub.recordings("bam-arm", started - 60, ended + 60)
    assert found and all(r.tier == "low" and r.kind == "run" and r.format == "mcap" for r in found)
    plan = hub.plan_uploads(found, [])
    assert [u.reason for u in plan.uploads] == ["low tier"] * len(found) and not plan.skipped


def test_the_arm_rig_turns_it_on_and_a_silent_rig_keeps_what_it_had(tmp_path):
    arm = load_config(Path(__file__).parents[1] / "rigs" / "bam_arm.toml")
    assert arm.lowrate.mcap and arm.lowrate.mcap_image_every_s == 60.0 and arm.rig == "bam-arm"
    rig = tmp_path / "rig.toml"
    rig.write_text("[lowrate]\nenabled = true\n")
    assert not load_config(rig).lowrate.mcap


def test_a_low_tier_run_is_stamped_from_its_first_record_not_from_the_wall_clock(tmp_path):
    """A backfill or a lagging tap writes records whose clock is not now: the run's folder, id, start, t0 and end follow the
    records, so the catalog files it under the day the data is from."""
    from datetime import datetime, timezone

    from data_recorder import Recorder
    from data_recorder.sinks import LowRateRunSink

    first = datetime(2026, 11, 1, 12, 0, 0, tzinfo=timezone.utc).timestamp()
    sink = LowRateRunSink(tmp_path, robot="bam-arm", rate_hz=1000.0)
    recorder = Recorder(domain="real", sinks=[sink])
    for index in range(5):
        recorder.set_time(wall=first + index * 0.5)
        recorder.joints({"revolute_5": 0.1 * index})
    recorder.close()
    (run,) = sink.runs
    assert run.parent.name == "2026-11-01" and run.name.startswith("20261101T120000Z-lowrate-bam-arm-")
    manifest = json.loads((run / "run.json").read_text())
    assert manifest["started_utc"] == "2026-11-01T12:00:00.000Z" and manifest["t0_epoch"] == first
    assert manifest["ended_utc"] == "2026-11-01T12:00:02.000Z"  # its last record, not the moment the backfill finished
    assert [t for _topic, _schema, t, _m in _messages(run)] == pytest.approx([first + index * 0.5 for index in range(5)])
    # a run opened without a start is stamped now, as before
    with runs.record("plain", root=tmp_path / "plain", live=False) as plain:
        assert abs(plain.started - time.time()) < 5.0
    assert abs(datetime.fromisoformat(json.loads((plain.path / "run.json").read_text())["ended_utc"].replace("Z", "+00:00")).timestamp()
               - time.time()) < 5.0
