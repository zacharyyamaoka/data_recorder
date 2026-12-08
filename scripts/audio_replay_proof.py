#!/usr/bin/env python3
"""Proof without the box: a real recording of the cell played as the microphone, through the real path, read back.

    .venv/bin/python scripts/audio_replay_proof.py --obsbot-src <obsbot_ptz_camera>/src --out /tmp/proof [--speed 20]
    .venv/bin/python scripts/audio_replay_proof.py --gateway unix:/path/obsbot.sock --out /tmp/proof     # the node + gateway run under dora

The path (each piece the code that ships, nothing stubbed):

    rung1_squeeze10.wav -> obsbot_ptz_camera.microphone_node.MicrophoneService   (the dora node's service: stamps, ring)
      -> obsbot_net.gateway.CameraGateway on a real socket                       (relays to "audio" subscribers)
      -> obsbot_net.tap_bridge.run() + AudioForward                              (the workstation bridge, as `obsbot-net tap` runs it)
      -> UDP `data-recorder-tap/1` "audio" datagrams -> data_recorder Service    (UdpTap, Recorder, FoxgloveSink live, AudioRunSink)
      -> run/1.x MCAP, read back here with the stock `mcap` reader and compared with the .wav, sample by sample.

In the default mode only the dora hop between the node and the gateway is a direct call (as in obsbot's own test
harness). With --gateway, the node and gateway already run in a real dora dataflow and this script is the bridge + recorder.

The recording keeps its own timeline: its first sample is stamped at the time the box's arecord started it
(<wav>.start), so the MCAP it writes lines up with that session's joint traces.
Prints one JSON result (also <out>/result.json); exit 1 if any check fails.
"""

from __future__ import annotations

import argparse
import json
import os
import resource
import socket
import sys
import threading
import time
import wave
from pathlib import Path

import numpy as np
from mcap.reader import make_reader

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))

from data_recorder import audio  # noqa: E402
from data_recorder.config import AudioConfig, Config, LiveConfig, LowRateConfig, OutputConfig, TapConfig  # noqa: E402
from data_recorder.service import Service  # noqa: E402
from data_recorder.sinks import Sink  # noqa: E402

DEFAULT_WAV = Path("/home/bam/bam_ws/reports/media/w3-noise-2026-12-08/rung1_squeeze10.wav")
MIC = "obsbot_mic"
TOPIC = f"/devices/{MIC}/audio/real"
# The claw squeezes heard in the recording, seconds from its start (bam_ws reports/media/w3-noise-2026-12-08)
KNOWN_BURSTS_S = ((1023, 1033), (1056, 1064), (1106, 1115))
BURST_DBFS = -25.0  # the squeezes hold about -18.5 dBFS; the cell between them is about -51


class LevelLog(Sink):
    """Collects the sound-level scalars the recorder logs to every sink (what Rerun and the low-rate log get)."""

    def __init__(self) -> None:
        self.levels: list[tuple[float, float]] = []

    def write(self, record) -> None:
        if record.kind == "log" and record.entity == f"/devices/{MIC}/sound_dbfs/real":
            self.levels.append((record.wall, float(record.archetype.scalars.as_arrow_array().to_pylist()[0])))


def free_port(kind: int) -> int:
    with socket.socket(socket.AF_INET, kind) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def read_back(runs_root: Path):
    """Every audio message of the run(s), in log-time order, by the stock reader: (stamps s, samples, schema names, files)."""
    stamps, parts, names, files = [], [], set(), []
    for shard in sorted(runs_root.glob("*/*/run.*.mcap")):
        files.append(shard)
        with shard.open("rb") as handle:
            for schema, _channel, message in make_reader(handle).iter_messages(topics=[TOPIC], log_time_order=True):
                document = json.loads(message.data)
                stamps.append(message.log_time)
                parts.append(audio.pcm_of_message(document))
                names.add(schema.name)
    order = np.argsort(np.array(stamps), kind="stable")
    return np.array(stamps)[order] / 1e9, [parts[i] for i in order], names, files


def loud_stretches(levels: list[tuple[float, float]], start_wall: float, min_s: float = 5.0) -> list[tuple[float, float]]:
    """[first s, last s] (from the recording's start) of every stretch that stays above BURST_DBFS for `min_s` or more."""
    found, begin, last = [], None, None
    for wall, dbfs in sorted(levels):
        at = wall - start_wall
        if dbfs > BURST_DBFS:
            if begin is None or at - last > 0.35:
                if begin is not None and last - begin >= min_s:
                    found.append((round(begin, 2), round(last, 2)))
                begin = at
            last = at
    if begin is not None and last - begin >= min_s:
        found.append((round(begin, 2), round(last, 2)))
    return found


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--wav", type=Path, default=DEFAULT_WAV)
    parser.add_argument("--obsbot-src", type=Path, required=True, help="obsbot_ptz_camera's src directory (node, gateway, bridge)")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--speed", type=float, default=20.0, help="replay speed (1 = as the microphone delivers it)")
    parser.add_argument("--seconds", type=float, default=0.0, help="stop after this much of the recording (0: all)")
    parser.add_argument("--gateway", default="", help="unix:<socket> of a gateway already running under dora, fed by the "
                        "microphone node replaying --wav from OBSBOT_MIC_REPLAY_START_WALL = <wav>.start")
    arguments = parser.parse_args()
    sys.path.insert(0, str(arguments.obsbot_src))
    from obsbot_net import tap_bridge
    from obsbot_net.gateway import CameraGateway
    from obsbot_net.tap_bridge import AudioForward
    from obsbot_ptz_camera import microphone_node as mic

    out = arguments.out
    out.mkdir(parents=True, exist_ok=True)
    start_file = arguments.wav.with_suffix(".start")
    start_wall = float(start_file.read_text().strip()) if start_file.exists() else 1_800_000_000.0
    with wave.open(str(arguments.wav)) as recording:
        wav_frames = recording.getnframes()
        if arguments.seconds:
            wav_frames = min(wav_frames, int(arguments.seconds * mic.SAMPLE_RATE_HZ))
        original = np.frombuffer(recording.readframes(wav_frames), dtype="<i2").reshape(-1, mic.CHANNELS)

    # the recorder: the real Service on its own ports and its own runs root (the live data-recorder.service is not touched)
    udp_port, foxglove_port = free_port(socket.SOCK_DGRAM), free_port(socket.SOCK_STREAM)
    config = Config(rig="bam-arm", live=LiveConfig(backends=("foxglove",), foxglove_port=foxglove_port, foxglove_remote_access=False),
                    lowrate=LowRateConfig(enabled=False), audio=AudioConfig(run=True, run_root=str(out / "runs")),
                    taps=(TapConfig("udp", port=udp_port, host="127.0.0.1"),),
                    output=OutputConfig(dir=out / "recorder", discovery=out / "discovery.json"))
    service = Service(config)
    service.start()
    level_log = LevelLog()
    service.recorder.sinks.append(level_log)

    forward = AudioForward(("127.0.0.1", udp_port))
    microphone = gateway = None
    began = time.monotonic()
    cpu_before = sum(os.times()[:2])
    if arguments.gateway:
        address = ("unix", Path(arguments.gateway.removeprefix("unix:")))
        expected_chunks = None
    else:
        address = ("unix", out / "obsbot.sock")
        gateway = CameraGateway(address, log=lambda _text: None)
        gateway.listen()
        limit = iter(range(wav_frames // mic.CHUNK_FRAMES))

        def source():
            replay = mic.WavReplaySource(arguments.wav, speed=arguments.speed, start_wall=start_wall)
            if arguments.seconds:
                read = replay.read
                replay.read = lambda count: read(count) if next(limit, None) is not None else None
            return replay

        microphone = mic.MicrophoneService(mic.MicrophoneConfig(), source_factory=source, log=lambda _text: None)
    # the workstation bridge itself: tap_bridge.run() (what `obsbot-net tap` runs), reconnecting like the service does
    bridge_log: list[str] = []
    bridge_thread = threading.Thread(
        target=tap_bridge.run, args=(address, tap_bridge.TapBridge(out / "tap", always=True)),
        kwargs={"log": bridge_log.append, "audio": forward}, daemon=True)
    bridge_thread.start()
    time.sleep(0.5)  # subscribed
    if microphone is not None:
        microphone.start()
        while not (microphone.finished.is_set() and not microphone.pending()):
            for chunk in microphone.take():  # microphone_node.run(), minus Arrow: each chunk onto the `audio` port
                gateway.on_event("audio", chunk.pcm, chunk.metadata())
            time.sleep(0.001)
        node_health = microphone.health()
        expected_chunks = node_health["chunks"]
    else:
        idle_since = time.monotonic()
        seen = 0
        while time.monotonic() - idle_since < 15.0:  # the dora-run node replays once; done when nothing new for 15 s
            if forward.sent != seen:
                seen, idle_since = forward.sent, time.monotonic()
            time.sleep(0.1)
        from obsbot_net.client import CameraClient

        status = CameraClient("audio-replay-proof", address)  # the node's own health, as `obsbot-net status` reads it
        for _ in range(30):
            status.pump(0.1)
        node_health = status.microphone or {}
        status.close()
        expected_chunks = node_health.get("chunks")
    deadline = time.monotonic() + 30
    while service.recorder.audio_stats().get(MIC, {}).get("chunks", 0) < forward.sent and time.monotonic() < deadline:
        time.sleep(0.05)
    stream_stats = service.recorder.audio_stats().get(MIC, {})
    service._write_discovery()
    link_losses = sum("link lost" in line for line in bridge_log)
    if gateway is not None:
        gateway.close()
    if microphone is not None:
        microphone.close()
    tap_stats = dict(service._taps[0].stats)
    live_channels = service.foxglove.status()["channels"] if service.foxglove else []
    service.stop()
    service.audio_runs.close()
    elapsed = time.monotonic() - began
    cpu_s = sum(os.times()[:2]) - cpu_before
    run_stats = dict(service.audio_runs.stats)

    # ---- read it back ----
    stamps, parts, schema_names, files = read_back(out / "runs")
    recorded = np.concatenate(parts) if parts else np.zeros((0, 2), dtype="<i2")
    settle_frames = int(mic.SETTLE_S * mic.SAMPLE_RATE_HZ) // mic.CHUNK_FRAMES * mic.CHUNK_FRAMES
    # WHY from the first block's own stamp: under dora the node starts replaying before this bridge has subscribed, so the
    # recording starts a little into the file; what is checked is that from there to the end nothing is missing or moved
    first_frame = int(round((stamps[0] - start_wall) * mic.SAMPLE_RATE_HZ)) if len(stamps) else settle_frames
    expected = original[first_frame:first_frame + len(recorded)]
    lengths = np.array([len(part) for part in parts])
    seams = stamps[1:] - (stamps[:-1] + lengths[:-1] / mic.SAMPLE_RATE_HZ) if len(stamps) > 1 else np.zeros(0)
    truth = start_wall + (first_frame + np.cumsum(np.concatenate([[0], lengths[:-1]]))) / mic.SAMPLE_RATE_HZ
    stretches = loud_stretches(level_log.levels, start_wall)
    audio_seconds = len(recorded) / mic.SAMPLE_RATE_HZ
    disk_bytes = sum(path.stat().st_size for path in files)
    manifests = [json.loads(path.read_text()) for path in sorted((out / "runs").glob("*/*/run.json"))]

    def burst_found(first: float, last: float) -> bool:
        return any(begin <= first + 1.5 and end >= last - 2.5 for begin, end in stretches)

    checks = {
        "every chunk the bridge got reached the recorder": stream_stats.get("chunks") == forward.sent > 0,
        "every chunk the node published reached the recorder (in-process mode: the bridge is subscribed from the start)":
            bool(arguments.gateway) or (stream_stats.get("chunks") == expected_chunks and first_frame == settle_frames),
        "no gap, repeat or restart counted from the sample indexes": (stream_stats.get("gaps"), stream_stats.get("repeats"), stream_stats.get("restarts")) == (0, 0, 0),
        "the node's ring dropped nothing": node_health.get("dropped_chunks") == 0,
        "the audio run's writer dropped nothing": run_stats["dropped_chunks"] == 0 and all(m.get("dropped_messages", 0) == 0 for m in manifests),
        "the tap took every datagram without an error": tap_stats["errors"] == 0 and tap_stats["bad"] == 0 and tap_stats["datagrams"] == forward.sent,
        "schema is foxglove.RawAudio on the audio topic": schema_names == {"foxglove.RawAudio"},
        "live Foxglove channel advertised": TOPIC in live_channels,
        "sample-exact against the .wav": len(recorded) > 0 and np.array_equal(recorded, expected),
        "recorded through to the end of the file (minus a last partial chunk)":
            first_frame + len(recorded) == settle_frames + (wav_frames - settle_frames) // mic.CHUNK_FRAMES * mic.CHUNK_FRAMES,
        "stamps strictly increasing": bool(np.all(np.diff(stamps) > 0)),
        "no gap or overlap of a whole sample between consecutive blocks": bool(np.max(np.abs(seams)) < 1.0 / mic.SAMPLE_RATE_HZ) if len(seams) else False,
        "every block within 0.1 ms of its place on the recording's own timeline": bool(np.max(np.abs(stamps - truth)) < 1e-4) if len(stamps) else False,
        "the known bursts are where they were": all(burst_found(first, last) for first, last in KNOWN_BURSTS_S if last < wav_frames / mic.SAMPLE_RATE_HZ),
    }
    result = {
        "wav": str(arguments.wav), "mode": "node + gateway under dora" if arguments.gateway else "in-process (dora hop is a direct call)",
        "audio_seconds": round(audio_seconds, 2), "first_recorded_s_into_file": round(first_frame / mic.SAMPLE_RATE_HZ, 3), "replay_speed": arguments.speed, "elapsed_s": round(elapsed, 1),
        "chunks": {"node_published": expected_chunks, "bridge_sent": forward.sent, "bridge_not_sent": forward.not_sent,
                   "recorder": stream_stats, "audio_run": run_stats, "tap": tap_stats},
        "node_health": node_health, "bridge_link_losses": link_losses,
        "mcap": {"files": len(files), "bytes": disk_bytes, "bytes_per_hour": round(disk_bytes / audio_seconds * 3600) if audio_seconds else None,
                 "raw_pcm_bytes_per_hour": mic.SAMPLE_RATE_HZ * mic.BYTES_PER_FRAME * 3600, "messages": len(stamps),
                 "first_stamp": float(stamps[0]) if len(stamps) else None, "last_stamp": float(stamps[-1]) if len(stamps) else None},
        "timing": {"worst_seam_us": round(float(np.max(np.abs(seams))) * 1e6, 3) if len(seams) else None,
                   "worst_stamp_error_ms": round(float(np.max(np.abs(stamps - truth))) * 1e3, 4) if len(stamps) else None},
        "loud_stretches_s": stretches, "known_bursts_s": KNOWN_BURSTS_S, "level_samples": len(level_log.levels),
        "this_process": {"cpu_s": round(cpu_s, 1), "cpu_s_per_audio_hour": round(cpu_s / audio_seconds * 3600, 1) if audio_seconds else None,
                         "rss_peak_mib": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1)},
        "checks": checks, "passed": all(checks.values()),
        "runs": [str(path.parent) for path in sorted((out / "runs").glob("*/*/run.json"))],
    }
    (out / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
