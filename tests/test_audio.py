"""Sound as a recorder stream (2026-12-08): a microphone's chunks come in on the standard UDP tap, are played live as
foxglove.RawAudio, written sample-exact into a full-tier run/1.x MCAP, and measured as level scalars every sink can show.

The oracles are independent of the code under test: the MCAP is read with the stock `mcap` reader, the live stream with a
raw websocket client, and the samples are compared with the bytes that were sent (and, where the cell's own recording
from 2026-12-08 is on this machine, with that .wav).
"""

from __future__ import annotations

import base64
import json
import socket
import threading
import time
import wave
from pathlib import Path

import numpy as np
import pytest
from mcap.reader import make_reader

from data_recorder import audio, hub, runs
from data_recorder.config import AudioConfig, Config, ConfigError, LiveConfig, LowRateConfig, OutputConfig, TapConfig, load_config
from data_recorder.recorder import Recorder
from data_recorder.service import Service
from data_recorder.sinks import Record, RingSink, Sink
from data_recorder.tap import Publisher

RATE_HZ = 48000
CHANNELS = 2
CHUNK_FRAMES = 1920  # 40 ms, the OBSBOT microphone node's chunk
MIC = "test_mic"
TOPIC = f"/devices/{MIC}/audio/real"
CELL_WAV = Path("/home/bam/bam_ws/reports/media/w3-noise-2026-12-08/rung1_squeeze10.wav")


def _port(kind=socket.SOCK_STREAM) -> int:
    with socket.socket(socket.AF_INET, kind) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def _noise(chunks: int, seed: int = 7) -> np.ndarray:
    """(chunks * CHUNK_FRAMES, 2) int16 of every value there is: any changed, moved or lost sample shows."""
    return np.random.default_rng(seed).integers(-32768, 32767, size=(chunks * CHUNK_FRAMES, CHANNELS), dtype=np.int16)


def _chunks(samples: np.ndarray):
    for index in range(len(samples) // CHUNK_FRAMES):
        yield index, samples[index * CHUNK_FRAMES:(index + 1) * CHUNK_FRAMES].astype("<i2").tobytes()


def _audio_messages(root: Path, topic: str = TOPIC) -> list[tuple[int, dict, str]]:
    """(log time ns, message, schema name) of every audio message under `root`, in log-time order, by the stock reader."""
    found = []
    for shard in sorted(root.glob("*/*/run.*.mcap")):
        with shard.open("rb") as handle:
            for schema, channel, message in make_reader(handle).iter_messages(topics=[topic], log_time_order=True):
                found.append((message.log_time, json.loads(message.data), schema.name))
    return sorted(found, key=lambda row: row[0])


def _events(root: Path) -> list[dict]:
    lines = []
    for sidecar in sorted(root.glob("*/*/events.jsonl")):
        lines += [json.loads(line) for line in sidecar.read_text().splitlines() if line.strip()]
    return lines


# ---------------------------------------------------------------- the level


def test_sound_levels_of_a_known_tone():
    """A 2 kHz sine at half scale: RMS -9.03 dBFS, peak -6.02 dBFS, all of it in the 1-3 kHz band."""
    t = np.arange(4800) / RATE_HZ
    tone = np.round(0.5 * 32767 * np.sin(2 * np.pi * 2000 * t)).astype(np.int16)
    levels = audio.sound_levels(np.stack([tone, tone], axis=1), RATE_HZ)
    assert levels["sound_dbfs"] == pytest.approx(-9.03, abs=0.05)
    assert levels["sound_peak_dbfs"] == pytest.approx(-6.02, abs=0.05)
    assert levels["band_1_3khz_dbfs"] == pytest.approx(-9.03, abs=0.3)
    for other in ("band_20_300hz_dbfs", "band_300_1000hz_dbfs", "band_3_8khz_dbfs"):
        assert levels[other] < -60
    silence = audio.sound_levels(np.zeros((4800, 2), dtype=np.int16), RATE_HZ)
    assert set(silence.values()) == {audio.SILENCE_DBFS}


def test_the_meter_stamps_each_window_at_its_middle_and_never_spans_a_gap():
    meter = audio.SoundLevelMeter(rate_hz=10.0)  # 4800-frame windows
    samples = _noise(10)
    out = []
    for index, pcm in _chunks(samples):
        out += meter.add(audio.AudioFrames(pcm, RATE_HZ, CHANNELS, index * CHUNK_FRAMES), 1000.0 + index * 0.04)
    assert [round(wall, 6) for wall, _levels in out] == [1000.05, 1000.15, 1000.25, 1000.35]
    meter.reset()  # what Recorder.audio does at a gap
    assert meter.add(audio.AudioFrames(samples[:CHUNK_FRAMES].tobytes(), RATE_HZ, CHANNELS), 2000.0) == []


# ---------------------------------------------------------------- the recorder: who sees sound


class Collect(Sink):
    def __init__(self, accepts_audio: bool) -> None:
        self.accepts_audio = accepts_audio
        self.records: list[Record] = []

    def write(self, record: Record) -> None:
        self.records.append(record)


def test_pcm_goes_only_to_sinks_that_take_sound_levels_go_to_every_sink():
    """WHY: 300 s of PCM in the RAM ring is 58 MiB the arm's box does not have, and an .rrd cannot play it."""
    plain, sound, ring = Collect(False), Collect(True), RingSink(300.0)
    recorder = Recorder(domain="real", sinks=[plain, sound, ring], blueprint=False)
    samples = _noise(25)
    for index, pcm in _chunks(samples):
        with recorder.at(wall=1_800_000_000.0 + index * 0.04):
            recorder.audio(MIC, pcm, sample_rate=RATE_HZ, channels=CHANNELS, sample_index=index * CHUNK_FRAMES, stream_id="a")
    assert [r for r in plain.records if r.kind == "audio"] == []
    heard = [r for r in sound.records if r.kind == "audio"]
    assert len(heard) == 25 and heard[0].entity == TOPIC and heard[0].wall == 1_800_000_000.0
    assert b"".join(r.archetype.pcm for r in heard) == samples.tobytes()
    level_entities = {r.entity for r in plain.records if r.kind == "log" and "/devices/" in r.entity}
    assert f"/devices/{MIC}/sound_dbfs/real" in level_entities and f"/devices/{MIC}/band_3_8khz_dbfs/real" in level_entities
    levels = [r for r in plain.records if r.entity == f"/devices/{MIC}/sound_dbfs/real"]
    assert len(levels) == 10 and levels[0].wall == pytest.approx(1_800_000_000.05)  # 1 s of sound, 10 windows a second
    assert recorder.audio_stats()[MIC] == {"chunks": 25, "frames": 25 * CHUNK_FRAMES, "gaps": 0, "dropped_frames": 0,
                                           "repeats": 0, "restarts": 0}
    assert recorder.stats["sink_errors"] == 0  # the ring was never handed a record it cannot log
    recorder.close()


def test_a_lost_chunk_is_counted_by_its_frames_and_a_repeat_is_dropped():
    sound = Collect(True)
    recorder = Recorder(domain="real", sinks=[sound], blueprint=False)
    pcm = bytes(4 * CHUNK_FRAMES)
    for index in (0, 1, 2, 5, 5, 6):  # chunks 3 and 4 never arrive; 5 arrives twice
        with recorder.at(wall=1_800_000_000.0 + index * 0.04):
            recorder.audio(MIC, pcm, sample_rate=RATE_HZ, channels=CHANNELS, sample_index=index * CHUNK_FRAMES, stream_id="a")
    with recorder.at(wall=1_800_000_100.0):  # the node restarted: a new count, never joined to the old one
        recorder.audio(MIC, pcm, sample_rate=RATE_HZ, channels=CHANNELS, sample_index=0, stream_id="b")
    stats = recorder.audio_stats()[MIC]
    assert (stats["gaps"], stats["dropped_frames"], stats["repeats"], stats["restarts"]) == (1, 2 * CHUNK_FRAMES, 1, 1)
    assert len([r for r in sound.records if r.kind == "audio"]) == 6
    recorder.audio(MIC, b"\x00\x00\x00", sample_rate=RATE_HZ, channels=CHANNELS)  # not whole frames: refused, counted
    assert recorder.stats["skipped_invalid"] == 1
    recorder.close()


# ---------------------------------------------------------------- the whole recorder path: UDP tap -> live + MCAP


def _service(tmp_path: Path, *, foxglove_port: int | None, udp_port: int) -> Service:
    live = (LiveConfig(backends=("foxglove",), foxglove_port=foxglove_port, foxglove_remote_access=False)
            if foxglove_port else LiveConfig(enabled=False))
    config = Config(rig="fake-arm", live=live, lowrate=LowRateConfig(enabled=False),
                    audio=AudioConfig(run=True, run_root=str(tmp_path / "runs")),
                    taps=(TapConfig("udp", port=udp_port, host="127.0.0.1"),),
                    output=OutputConfig(dir=tmp_path / "out", discovery=tmp_path / "discovery.json"))
    return Service(config)


def test_tap_to_live_foxglove_and_a_sample_exact_mcap(tmp_path: Path):
    websocket = pytest.importorskip("websocket")
    foxglove_port, udp_port = _port(), _port(socket.SOCK_DGRAM)
    service = _service(tmp_path, foxglove_port=foxglove_port, udp_port=udp_port)
    service.start()
    samples = _noise(100)  # 4 s
    start_wall = 1_800_000_000.25
    publisher = Publisher(port=udp_port)
    client = None
    live_payloads: list[bytes] = []
    channel: dict = {}
    try:
        def send(first: int, last: int) -> None:
            for index, pcm in list(_chunks(samples))[first:last]:
                publisher.audio(MIC, pcm, sample_rate=RATE_HZ, channels=CHANNELS, wall=start_wall + index * 0.04,
                                sample_index=index * CHUNK_FRAMES, stream_id="s1")
                time.sleep(0.002)

        send(0, 10)
        client = websocket.create_connection(f"ws://127.0.0.1:{service.foxglove.port}",
                                             subprotocols=["foxglove.websocket.v1", "foxglove.sdk.v1"], timeout=2)
        end = time.time() + 10
        while TOPIC not in channel and time.time() < end:
            frame = client.recv()
            if isinstance(frame, str) and json.loads(frame).get("op") == "advertise":
                channel.update({c["topic"]: c for c in json.loads(frame)["channels"]})
        client.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": 1, "channelId": channel[TOPIC]["id"]}]}))
        time.sleep(0.3)
        sender = threading.Thread(target=send, args=(10, 100))
        sender.start()
        end = time.time() + 10
        while len(live_payloads) < 60 and time.time() < end:
            try:
                frame = client.recv()
            except websocket.WebSocketTimeoutException:
                continue
            if isinstance(frame, bytes) and frame[0] == 0x01:
                live_payloads.append(frame[13:])
        sender.join()
        deadline = time.time() + 5
        while service.recorder.audio_stats().get(MIC, {}).get("chunks", 0) < 100 and time.time() < deadline:
            time.sleep(0.05)
        stats = service.recorder.audio_stats()[MIC]
        service._write_discovery()
        discovery = json.loads((tmp_path / "discovery.json").read_text())
    finally:
        if client is not None:
            client.close()
        publisher.close()
        service.stop()
        service.audio_runs.close()

    # live: the Audio panel's schema, and the microphone's own bytes inside the protobuf message
    assert channel[TOPIC]["schemaName"] == "foxglove.RawAudio" and channel[TOPIC]["encoding"] == "protobuf"
    sent = {pcm for _index, pcm in _chunks(samples)}
    assert len(live_payloads) >= 60 and all(any(pcm in payload for pcm in sent) for payload in live_payloads[:5])
    assert b"pcm-s16" in live_payloads[0]

    # nothing lost on the way in, nothing dropped by the writer (normal load)
    assert stats == {"chunks": 100, "frames": 100 * CHUNK_FRAMES, "gaps": 0, "dropped_frames": 0, "repeats": 0, "restarts": 0}
    assert service.audio_runs.stats["dropped_chunks"] == 0 and service.audio_runs.stats["chunks"] == 100
    assert discovery["audio"]["microphones"][MIC]["chunks"] == 100 and discovery["audio"]["run"]["dropped_chunks"] == 0

    # the MCAP: Foxglove's schema by name, base64 marked in it, every sample as sent, stamps exactly 40 ms apart
    messages = _audio_messages(tmp_path / "runs")
    assert len(messages) == 100 and {name for _t, _m, name in messages} == {"foxglove.RawAudio"}
    recorded = np.concatenate([audio.pcm_of_message(message) for _t, message, _n in messages])
    assert recorded.dtype == np.dtype("<i2") and np.array_equal(recorded, samples)
    first = messages[0][1]
    assert (first["format"], first["sample_rate"], first["number_of_channels"]) == ("pcm-s16", RATE_HZ, CHANNELS)
    stamps = np.array([t for t, _m, _n in messages]) / 1e9
    assert stamps[0] == pytest.approx(start_wall, abs=1e-6)
    assert np.allclose(np.diff(stamps), 0.04, atol=1e-6)  # no gap, no overlap: each block starts where the last ended
    assert first["timestamp"]["sec"] == int(start_wall)  # the message's own timestamp is the block's start too
    manifest = json.loads(next((tmp_path / "runs").glob("*/*/run.json")).read_text())
    assert manifest["robot"] == "fake-arm" and manifest["kind"] == "dev" and manifest["fidelity"]["tier"] == "full"
    assert manifest["tags"]["source"] == "data-recorder audio" and manifest.get("dropped_messages", 0) == 0
    with next((tmp_path / "runs").glob("*/*/run.*.mcap")).open("rb") as handle:
        schema = next(s for s in make_reader(handle).get_summary().schemas.values() if s.name == "foxglove.RawAudio")
    assert json.loads(schema.data)["properties"]["data"]["contentEncoding"] == "base64"


def test_the_recorded_json_message_is_foxgloves_own_raw_audio_schema():
    """Foxglove's schema is the oracle, not ours: the SDK's protobuf descriptor of foxglove.RawAudio must parse the JSON
    message the audio run writes (every field name and type, `data` as base64 bytes) and give the samples back.
    Needs `protobuf` (not a dependency: `uv run --with protobuf pytest tests/test_audio.py -k own_raw_audio`)."""
    protobuf = pytest.importorskip("google.protobuf")
    del protobuf
    from foxglove.messages import RawAudio
    from google.protobuf import descriptor_pb2, descriptor_pool, json_format, message_factory

    official = RawAudio.get_schema()
    assert official.name == audio.RAW_AUDIO_TYPE
    pool = descriptor_pool.DescriptorPool()
    for file in descriptor_pb2.FileDescriptorSet.FromString(official.data).file:
        pool.Add(file)
    message_class = message_factory.GetMessageClass(pool.FindMessageTypeByName("foxglove.RawAudio"))
    official_fields = {field.name for field in message_class.DESCRIPTOR.fields}
    assert set(audio.RAW_AUDIO_SCHEMA["properties"]) == official_fields  # our JSON schema names exactly Foxglove's fields
    samples = _noise(1)
    document = audio.raw_audio_message(audio.AudioFrames(samples.tobytes(), RATE_HZ, CHANNELS), 1_800_000_000.25)
    plain = json.loads(json.dumps(document))
    # WHY the timestamp apart: protobuf's own JSON spells a Timestamp as an RFC 3339 string; Foxglove's JSON schemas spell
    # it {sec, nsec}, as every foxglove.Log and CompressedImage this recorder already writes does (runs.foxglove_time)
    assert plain.pop("timestamp") == runs.foxglove_time(1_800_000_000.25) == {"sec": 1_800_000_000, "nsec": 250_000_000}
    parsed = json_format.ParseDict(plain, message_class())  # raises on an unknown or mistyped field
    assert parsed.data == samples.tobytes() and parsed.format == "pcm-s16"
    assert (parsed.sample_rate, parsed.number_of_channels) == (RATE_HZ, CHANNELS)


def test_a_stalled_writer_drops_the_oldest_and_never_blocks(tmp_path: Path, monkeypatch):
    """The disk stalls (the MCAP writer thread stops taking messages): write() still returns at once, at most
    `max_pending` chunks wait in RAM, the OLDEST waiting sound is what goes, and the hole is on the timeline as an event."""
    sink = audio.AudioRunSink(tmp_path / "runs", robot="fake-arm", max_pending=10, writer_backlog=4)
    start_wall = 1_800_000_000.0

    def record_of(index: int) -> Record:
        pcm = np.full((CHUNK_FRAMES, CHANNELS), index, dtype="<i2").tobytes()  # every sample of chunk i is i
        return Record(start_wall + index * 0.04, index * 0.04, None, TOPIC,
                      audio.AudioFrames(pcm, RATE_HZ, CHANNELS, index * CHUNK_FRAMES, "s"), False, "audio")

    for index in range(5):
        sink.write(record_of(index))
    sink.flush()
    assert sink.stats["dropped_chunks"] == 0

    gate = threading.Event()
    real_add = runs._Shard.add

    def stalled_add(self, *args, **kwargs):
        gate.wait()
        return real_add(self, *args, **kwargs)

    deadline = time.time() + 5
    while sink._run.backlog() and time.time() < deadline:  # the five chunks before the stall are with the writer
        time.sleep(0.01)
    monkeypatch.setattr(runs._Shard, "add", stalled_add)
    slowest = 0.0
    for index in range(5, 105):  # 4 s of sound arrive while nothing can be written
        began = time.perf_counter()
        sink.write(record_of(index))
        slowest = max(slowest, time.perf_counter() - began)
        time.sleep(0.001)
    assert slowest < 0.05, f"write() waited {slowest * 1e3:.1f} ms on a stalled writer"
    assert len(sink._pending) <= 10 and sink.stats["max_pending"] <= 10  # bounded: 10 chunks, 77 KiB
    assert sink._run.backlog() <= 4 + 1  # and the run's own queue was not grown instead
    dropped_during_stall = sink.stats["dropped_chunks"]
    assert dropped_during_stall >= 80
    gate.set()  # the disk is back
    sink.close()

    kept = [int(audio.pcm_of_message(message)[0, 0]) for _t, message, _n in _audio_messages(tmp_path / "runs")]
    assert kept == sorted(kept) and kept[:5] == [0, 1, 2, 3, 4]
    assert kept[-10:] == list(range(95, 105)), "the newest ten chunks must survive a stall"
    lost = sorted(set(range(105)) - set(kept))
    assert lost == list(range(lost[0], lost[-1] + 1)), "the loss is one stretch of the OLDEST waiting chunks"
    assert len(lost) == dropped_during_stall == sink.stats["dropped_chunks"]
    assert sink.stats["dropped_frames"] == len(lost) * CHUNK_FRAMES
    events = [event for event in _events(tmp_path / "runs") if event["name"] == "audio.dropped"]
    assert sum(event["fields"]["chunks"] for event in events) == len(lost)
    assert events[0]["fields"]["level"] == "WARN" and events[0]["start"] == pytest.approx(start_wall + lost[0] * 0.04)


def test_a_slow_recorder_makes_the_tap_drop_its_oldest_datagrams_and_count_them(monkeypatch):
    """The recorder is busy for a while (handle() blocked): the tap keeps taking datagrams off the socket into a 2 MiB
    queue, the OLDEST go past that, the count says how many, and what is logged afterwards is the newest sound."""
    from data_recorder.taps import UdpTap

    sound = Collect(True)
    recorder = Recorder(domain="real", sinks=[sound], blueprint=False)
    udp_port = _port(socket.SOCK_DGRAM)
    tap = UdpTap(udp_port, recorder)
    gate = threading.Event()
    real_handle = UdpTap.handle

    def blocked(self, payload):
        gate.wait()
        real_handle(self, payload)

    monkeypatch.setattr(UdpTap, "handle", blocked)
    tap.start()
    publisher = Publisher(port=udp_port)
    total = 400  # 16 s of sound, 4.1 MB of datagrams, against a 2 MiB queue
    pcm = bytes(4 * CHUNK_FRAMES)
    for index in range(total):
        publisher.audio(MIC, pcm, sample_rate=RATE_HZ, channels=CHANNELS, wall=1_800_000_000.0 + index * 0.04,
                        sample_index=index * CHUNK_FRAMES, stream_id="s")
        time.sleep(0.0005)  # the receive thread keeps up; nothing is lost in the kernel
    deadline = time.time() + 5
    while tap.stats["dropped"] + len(tap._waiting) < total - 1 and time.time() < deadline:
        time.sleep(0.01)
    assert tap._waiting_bytes <= UdpTap.QUEUE_BYTES and tap.stats["dropped"] > 150
    gate.set()
    deadline = time.time() + 10
    while len([r for r in sound.records if r.kind == "audio"]) + tap.stats["dropped"] < total and time.time() < deadline:
        time.sleep(0.01)
    tap.stop()
    publisher.close()
    kept = [r.archetype.sample_index // CHUNK_FRAMES for r in sound.records if r.kind == "audio"]
    assert len(kept) + tap.stats["dropped"] == total and tap.stats["errors"] == 0
    assert kept[-1] == total - 1 and kept[1:] == list(range(kept[1], total)), "the newest chunks are the ones kept"
    stats = recorder.audio_stats()[MIC]
    assert stats["dropped_frames"] == (total - len(kept)) * CHUNK_FRAMES  # the same loss, seen from the sample indexes
    recorder.close()


# ---------------------------------------------------------------- the cell's own recording through the recorder


@pytest.mark.skipif(not CELL_WAV.exists(), reason="the cell's 2026-12-08 recording is not on this machine")
def test_the_cells_recording_comes_back_exact_with_its_bursts_where_they_were(tmp_path: Path):
    """Seconds 1015-1070 of rung1_squeeze10.wav (the claw squeeze at 1023-1033 and the next at 1056-1064) through
    Publisher -> UDP tap -> Recorder -> AudioRunSink: every sample back, and the level scalars put the bursts there."""
    first_second, seconds = 1015, 55
    with wave.open(str(CELL_WAV)) as recording:
        recording.setpos(first_second * RATE_HZ)
        samples = np.frombuffer(recording.readframes(seconds * RATE_HZ), dtype="<i2").reshape(-1, CHANNELS)
    udp_port = _port(socket.SOCK_DGRAM)
    service = _service(tmp_path, foxglove_port=None, udp_port=udp_port)
    levels = Collect(False)
    service.start()
    service.recorder.sinks.append(levels)
    publisher = Publisher(port=udp_port)
    audio_start = 1_796_746_502.179386  # the recording's own start on the box clock (rung1_squeeze10.start)
    try:
        for index, pcm in _chunks(samples):
            publisher.audio("obsbot_mic", pcm, sample_rate=RATE_HZ, channels=CHANNELS, sample_index=index * CHUNK_FRAMES,
                            stream_id="replay", wall=audio_start + first_second + index * 0.04)
            if index % 20 == 0:
                time.sleep(0.005)  # ~100x real time: far above the microphone's rate, under the tap's socket buffer
        deadline = time.time() + 20
        wanted = len(samples) // CHUNK_FRAMES
        while service.recorder.audio_stats().get("obsbot_mic", {}).get("chunks", 0) < wanted and time.time() < deadline:
            time.sleep(0.05)
        stats = service.recorder.audio_stats()["obsbot_mic"]
    finally:
        publisher.close()
        service.stop()
        service.audio_runs.close()
    assert stats["chunks"] == wanted and stats["gaps"] == 0 and service.audio_runs.stats["dropped_chunks"] == 0
    messages = _audio_messages(tmp_path / "runs", "/devices/obsbot_mic/audio/real")
    recorded = np.concatenate([audio.pcm_of_message(message) for _t, message, _n in messages])
    assert np.array_equal(recorded, samples[:wanted * CHUNK_FRAMES])
    stamps = np.array([t for t, _m, _n in messages]) / 1e9
    assert np.allclose(np.diff(stamps), 0.04, atol=1e-6)
    assert len(list((tmp_path / "runs").glob("*/*/run.*.mcap"))) >= 1  # cut in 60 s files on the epoch clock, like every run
    loud = sorted(round(r.wall - audio_start, 2) for r in levels.records
                  if r.entity == "/devices/obsbot_mic/sound_dbfs/real" and float(r.archetype.scalars.as_arrow_array().to_pylist()[0]) > -25)
    in_first = [t for t in loud if 1022.5 <= t <= 1033.5]
    in_second = [t for t in loud if 1055.5 <= t <= 1064.5]
    assert len(in_first) > 80 and len(in_second) > 60  # 10 windows a second: the squeezes are loud nearly throughout
    quiet_between = [t for t in loud if 1034 <= t <= 1045]
    assert quiet_between == []


def test_robot_view_does_not_read_the_audio_run_into_rerun(tmp_path: Path):
    """`robot-view bam-arm` loads the robot's runs into Rerun; the audio run is 0.6 GB/h that Rerun cannot play."""
    import types

    from data_recorder import robot_view

    class Stream:
        def __init__(self) -> None:
            self.logged: list[str] = []

        def set_time(self, *_args, **_kwargs) -> None:
            pass

        def log(self, entity, *_args, **_kwargs) -> None:
            self.logged.append(entity)

    sink = audio.AudioRunSink(tmp_path / "audio", robot="bam-arm")
    sink.write(Record(1_800_000_000.0, 0.0, None, TOPIC, audio.AudioFrames(bytes(4 * CHUNK_FRAMES), RATE_HZ, CHANNELS, 0, "s"), False, "audio"))
    sink.close()
    with runs.record("pick session", root=tmp_path / "plain", robot="bam-arm", live=False) as plain:
        plain.log("/servo/state", {"position": [0.1]}, t=1_800_000_000.0)
    seen = {}
    for name in ("audio", "plain"):
        stream = Stream()
        item = types.SimpleNamespace(path=next((tmp_path / name).glob("*/*/run.json")).parent, start=1_800_000_000.0, id=name)
        robot_view._log_run(stream, item, 0.0, 2e9)
        seen[name] = stream.logged
    assert seen["audio"] == [] and seen["plain"], seen  # the ordinary run is still read: the skip is the audio run's alone


# ---------------------------------------------------------------- cost: the hub's policy, the config switch


def _chunk(tmp_path: Path, name: str, start: float, *, keep: bool = False, topics=None, size: int = 9_000_000) -> hub.Recording:
    path = tmp_path / f"{name}.mcap"
    path.write_bytes(b"")
    return hub.Recording(robot="bam-arm", path=path, key=f"run/{name}", start=start, end=start + 60, bytes=size, tier="full",
                         kind="run", format="mcap", keep=keep, topics=topics or {"/devices/obsbot_mic/audio/real": 1500})


def _event(at: float, *, level: str = "INFO", code: str = "", text: str = "x") -> hub.HubEvent:
    return hub.HubEvent(device="bam-arm", start=at, end=at, metadata={"level": level, "code": code, "text": text}, key=f"e{at}")


def test_hub_uploads_raw_sound_only_near_a_warning_or_from_a_kept_run(tmp_path: Path):
    """A minute of raw sound is ~9 MB. Picks happen every minute or two, so the pick rule would upload all of it."""
    routine = _chunk(tmp_path, "routine", 100)
    fault = _chunk(tmp_path, "fault", 1000)
    kept = _chunk(tmp_path, "kept", 2000, keep=True)
    joints = _chunk(tmp_path, "joints", 100, topics={"/servo/state": 3000}, size=500_000)
    assert routine.has_raw_audio and not routine.has_camera  # "obsbot" in the topic must not read as raw camera
    assert not joints.has_raw_audio
    plan = hub.plan_uploads([routine, fault, kept, joints],
                            [_event(130.0, code="pick.attempt", text="pick 3"), _event(1030.0, level="ERROR", text="fault can_12")])
    assert {u.recording.key: u.reason for u in plan.uploads} == {
        fault.key: "sound near fault can_12", kept.key: "keep run", joints.key: "near pick 3"}
    assert [(s.recording.key, s.reason) for s in plan.skipped] == [(routine.key, "raw audio, no warning or fault near")]


def test_audio_config_is_off_unless_the_rig_says_so_and_refuses_unknown_keys(tmp_path: Path):
    assert Config().audio == AudioConfig(run=False, level_rate_hz=10.0)
    rig = tmp_path / "rig.toml"
    rig.write_text('rig = "x"\n[audio]\nrun = true\nrotate_s = 600\nlevel_rate_hz = 0.0\n')
    assert load_config(rig).audio == AudioConfig(run=True, rotate_s=600.0, level_rate_hz=0.0)
    rig.write_text('[audio]\ncodec = "opus"\n')
    with pytest.raises(ConfigError):
        load_config(rig)
    real_rig = load_config(Path(__file__).resolve().parents[1] / "rigs" / "bam_arm.toml")
    assert real_rig.audio.run is True


def test_the_tap_datagram_of_a_40_ms_chunk_fits_one_udp_packet():
    captured: list[bytes] = []
    listener = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    listener.bind(("127.0.0.1", 0))
    listener.settimeout(2)
    publisher = Publisher(port=listener.getsockname()[1])
    pcm = _noise(1).tobytes()
    publisher.audio(MIC, pcm, sample_rate=RATE_HZ, channels=CHANNELS, wall=5.0, sample_index=1920, stream_id="s")
    captured.append(listener.recv(65535))
    listener.close()
    publisher.close()
    message = json.loads(captured[0])
    assert len(captured[0]) < 11_000 and publisher.stats == {"sent": 1, "dropped": 0}
    assert message == {"v": 1, "stream": "audio", "device": MIC, "sample_rate": RATE_HZ, "channels": CHANNELS, "wall": 5.0,
                       "sample_index": 1920, "stream_id": "s", "pcm_b64": base64.b64encode(pcm).decode()}
