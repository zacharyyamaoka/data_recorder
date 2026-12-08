"""Sound as a recorder stream: a microphone's PCM chunks, their level, and the full-rate audio run (added 2026-12-08).

    recorder.audio("obsbot_mic", pcm, sample_rate=48000, channels=2, sample_index=n)     # inside recorder.at(wall=...)

What the recorder does with each chunk (docs/CONTRACT.md "Audio"):
  * live Foxglove: `foxglove.RawAudio` on `/devices/<microphone>/audio/<domain>` (the Audio panel plays it);
  * the audio run (`AudioRunSink`): the same message into a run/1.x full-tier MCAP, cut in 60 s chunks like every run,
    so a robot run opened in Foxglove has sound on the same timeline as its joints and camera;
  * a sound level at `level_rate_hz` (overall, peak and four bands, dB re full scale) as ordinary device scalars on
    `/devices/<microphone>/...`: the one form of sound Rerun, the ring, the low-rate log and any plot can show.

WHY raw PCM, not Opus (measured on rung1_squeeze10.wav, 25 min of the real cell, scripts/audio_replay_proof.py):
raw is 691 MB/h of samples, 0.58 GB/h in the MCAP after its zstd, against ~29 MB/h for Opus at 64 kb/s; analysis (band
levels, a breakaway's click) needs the exact samples, and raw costs no encoder dependency and no CPU on the box. The cost is handled by WHERE it is kept: the audio run is kind "dev" full
tier, so the storage monitor retires its 60 s chunks like any other dev chunk, and hub.plan_uploads sends audio chunks
only near a WARN/ERROR/dump or when the run is kept (never for routine pick events: rule 2b there).

WHY the PCM never enters the Rerun sinks or the ring: Rerun cannot play sound, and 300 s of PCM in the RAM ring is
58 MiB the arm's box does not have. Sinks opt in with `accepts_audio = True`; every other sink never sees a chunk.
"""

from __future__ import annotations

import base64
import collections
import threading
import time
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from data_recorder.sinks import Record, Sink

RAW_AUDIO_TYPE = "foxglove.RawAudio"
PCM_FORMAT = "pcm-s16"  # Foxglove's name for interleaved little-endian signed 16-bit samples
# The JSON schema of foxglove.RawAudio (github.com/foxglove/foxglove-sdk schemas/jsonschema/RawAudio.json).
# WHY the real schema: Foxglove picks the Audio panel by schema NAME and decodes `data` from base64 only when the schema says so.
RAW_AUDIO_SCHEMA: dict[str, Any] = {
    "title": RAW_AUDIO_TYPE, "description": "A single block of an audio bitstream", "type": "object", "properties": {
        "timestamp": {"type": "object", "title": "time", "properties": {
            "sec": {"type": "integer", "minimum": 0}, "nsec": {"type": "integer", "minimum": 0, "maximum": 999999999}}},
        "data": {"type": "string", "contentEncoding": "base64"}, "format": {"type": "string"},
        "sample_rate": {"type": "integer", "minimum": 0}, "number_of_channels": {"type": "integer", "minimum": 0}}}
# The bands the cell's noise work reads (bam_ws reports/media/w3-noise-2026-12-08/map_loud_moments.py BANDS_HZ):
# motor whir low, gear mesh and belt mid, stick-slip clicks and squeal high.
BANDS_HZ: dict[str, tuple[float, float]] = {"band_20_300hz_dbfs": (20.0, 300.0), "band_300_1000hz_dbfs": (300.0, 1000.0),
                                            "band_1_3khz_dbfs": (1000.0, 3000.0), "band_3_8khz_dbfs": (3000.0, 8000.0)}
SILENCE_DBFS = -120.0  # what digital silence reads: finite, so a plot can draw it
FULL_SCALE = 32768.0


@dataclass(frozen=True, slots=True)
class AudioFrames:
    """The payload of a Record of kind "audio": interleaved S16_LE samples as they left the microphone.
    Internal to the recorder (a Record's `archetype`, as a Rerun archetype is); on disk and on the wire it is
    foxglove.RawAudio, never this."""

    pcm: bytes
    sample_rate: int
    channels: int
    sample_index: int | None = None  # the first frame's count since the stream started (None: the producer does not count)
    stream_id: str = ""

    @property
    def frames(self) -> int:
        return len(self.pcm) // (2 * self.channels)

    @property
    def seconds(self) -> float:
        return self.frames / self.sample_rate


def raw_audio_message(frames: AudioFrames, stamp: float) -> dict[str, Any]:
    """foxglove.RawAudio as JSON: `timestamp` is the start of the block (epoch s), `data` base64 of the samples."""
    whole = int(stamp)
    return {"timestamp": {"sec": whole, "nsec": int((stamp - whole) * 1e9)}, "data": base64.b64encode(frames.pcm).decode("ascii"),
            "format": PCM_FORMAT, "sample_rate": frames.sample_rate, "number_of_channels": frames.channels}


def pcm_of_message(message: Mapping[str, Any]) -> np.ndarray:
    """The samples of a recorded foxglove.RawAudio JSON message, (frames, channels) int16: what an analysis script reads."""
    samples = np.frombuffer(base64.b64decode(message["data"]), dtype="<i2")
    return samples.reshape(-1, int(message["number_of_channels"]))


def _dbfs(mean_square: float) -> float:
    return max(SILENCE_DBFS, 10.0 * float(np.log10(mean_square))) if mean_square > 0 else SILENCE_DBFS


def sound_levels(samples: np.ndarray, sample_rate: int) -> dict[str, float]:
    """One window's level, dB re full scale: `sound_dbfs` (RMS of the mono mix), `sound_peak_dbfs` (largest sample of any
    channel) and each of BANDS_HZ (the mono mix's power in that band; Hann window, scaled so the bands of a steady
    signal add up to its RMS). `samples` is (frames, channels) int16."""
    mono = samples.astype(np.float64).mean(axis=1) / FULL_SCALE
    levels = {"sound_dbfs": _dbfs(float(np.mean(mono * mono))) if len(mono) else SILENCE_DBFS,
              "sound_peak_dbfs": _dbfs(float(np.max(np.abs(samples.astype(np.float64))) / FULL_SCALE) ** 2) if samples.size else SILENCE_DBFS}
    if len(mono) < 16:
        return levels | {name: SILENCE_DBFS for name in BANDS_HZ}
    window = np.hanning(len(mono))
    power = np.abs(np.fft.rfft(mono * window)) ** 2 * (2.0 / (len(mono) * float(np.sum(window * window))))
    frequency_hz = np.fft.rfftfreq(len(mono), 1.0 / sample_rate)
    for name, (low_hz, high_hz) in BANDS_HZ.items():
        levels[name] = _dbfs(float(power[(frequency_hz >= low_hz) & (frequency_hz < high_hz)].sum()))
    return levels


class SoundLevelMeter:
    """Cuts a microphone's chunks into fixed windows (1 / rate_hz) and gives each finished window's levels with the wall
    time of its middle. A gap in the stream (its sample index or stream id jumps) starts a new window: a level never
    spans sound that was not recorded."""

    def __init__(self, rate_hz: float = 10.0) -> None:
        self.rate_hz = float(rate_hz)
        self._parts: list[np.ndarray] = []
        self._frames = 0
        self._start_wall = 0.0

    def reset(self) -> None:
        self._parts, self._frames = [], 0

    def add(self, frames: AudioFrames, wall: float) -> list[tuple[float, dict[str, float]]]:
        if self.rate_hz <= 0:
            return []
        window_frames = max(16, int(round(frames.sample_rate / self.rate_hz)))
        samples = np.frombuffer(frames.pcm, dtype="<i2").reshape(-1, frames.channels)
        finished: list[tuple[float, dict[str, float]]] = []
        position = 0
        while position < len(samples):
            if self._frames == 0:
                self._start_wall = wall + position / frames.sample_rate
            take = min(window_frames - self._frames, len(samples) - position)
            self._parts.append(samples[position:position + take])
            self._frames += take
            position += take
            if self._frames == window_frames:
                window = np.concatenate(self._parts)
                finished.append((self._start_wall + 0.5 * window_frames / frames.sample_rate,
                                 sound_levels(window, frames.sample_rate)))
                self.reset()
        return finished


class StreamContinuity:
    """Counts what a microphone stream lost on its way here, from each chunk's `sample_index` (its first frame's count):
    consecutive chunks are exactly their own length apart, so a larger step is frames that never arrived, and a smaller
    one is a repeat. A new `stream_id` is a new count (the producer restarted)."""

    def __init__(self) -> None:
        self.next_index: int | None = None
        self.stream_id = ""
        self.stats = {"chunks": 0, "frames": 0, "gaps": 0, "dropped_frames": 0, "repeats": 0, "restarts": 0}

    def check(self, frames: AudioFrames) -> str:
        """"ok", "gap" (frames were lost before this chunk; it is kept), "repeat" (drop it) or "restart"."""
        verdict = "ok"
        if frames.sample_index is not None:
            if frames.stream_id != self.stream_id and self.next_index is not None:
                self.stats["restarts"] += 1
                verdict = "restart"
            elif self.next_index is not None and frames.sample_index > self.next_index:
                self.stats["gaps"] += 1
                self.stats["dropped_frames"] += frames.sample_index - self.next_index
                verdict = "gap"
            elif self.next_index is not None and frames.sample_index < self.next_index:
                self.stats["repeats"] += 1
                return "repeat"
            self.next_index = frames.sample_index + frames.frames
            self.stream_id = frames.stream_id
        self.stats["chunks"] += 1
        self.stats["frames"] += frames.frames
        return verdict


class AudioRunSink(Sink):
    """Every audio chunk into a run/1.x FULL-tier run ("audio <rig>"), one run per `rotate_s`, as foxglove.RawAudio on the
    chunk's own topic: the sound of the robot's timeline, playable in Foxglove and exact for analysis.

    WHY its own run, not the low-rate run: that one is the low tier (2 Hz, never retired, always uploaded); sound cannot be
    thinned, and 691 MB/h must stay retirable (kind "dev", full tier: the storage monitor's to retire, chunk by chunk).
    WHY a small ring in front of the run writer (the box's rule: nothing may hold audio in RAM): a real run's own queue
    holds 100,000 messages before it drops, which is 1 GiB of audio if the disk stalls. Here at most `max_pending` chunks
    (10 s, 2.6 MiB) wait; past that the OLDEST goes, is counted, and the stretch is written as an `audio.dropped` WARN
    event once the writer is back. `write()` never waits.
    """

    accepts_audio = True

    def __init__(self, root: str | Path, *, robot: str, rig: str = "", backend: str = "real", kind: str = "dev",
                 rotate_s: float = 3600.0, max_pending: int = 250, writer_backlog: int = 64) -> None:
        self.root = Path(root)
        self.robot = robot
        self.rig = rig or robot
        self.backend = backend
        self.kind = kind
        self.rotate_s = float(rotate_s)
        self.writer_backlog = int(writer_backlog)
        self._pending: collections.deque[Record] = collections.deque()
        self._max_pending = int(max_pending)
        self._wake = threading.Condition()
        self._closing = False
        self._run: Any = None
        self._run_start = 0.0
        self._dropped_stretch: list[float] | None = None  # [first stamp, last stamp end, chunks, frames]
        self.runs: list[Path] = []
        self.stats = {"chunks": 0, "frames": 0, "dropped_chunks": 0, "dropped_frames": 0, "max_pending": 0}
        self._thread = threading.Thread(target=self._write_loop, name="audio-run-writer", daemon=True)
        self._thread.start()

    # ── the recorder's side: never waits ─────────────────────────────────────────────────────────

    def write(self, record: Record) -> None:
        if record.kind != "audio":
            return
        with self._wake:
            if len(self._pending) >= self._max_pending:
                oldest = self._pending.popleft()
                self._count_drop(oldest)
            self._pending.append(record)
            self.stats["max_pending"] = max(self.stats["max_pending"], len(self._pending))
            self._wake.notify()

    def _count_drop(self, record: Record) -> None:
        frames: AudioFrames = record.archetype
        self.stats["dropped_chunks"] += 1
        self.stats["dropped_frames"] += frames.frames
        end = record.clock + frames.seconds
        if self._dropped_stretch is None:
            self._dropped_stretch = [record.clock, end, 1, frames.frames]
        else:
            stretch = self._dropped_stretch
            stretch[1], stretch[2], stretch[3] = max(stretch[1], end), stretch[2] + 1, stretch[3] + frames.frames

    # ── the writer's side ────────────────────────────────────────────────────────────────────────

    def _write_loop(self) -> None:
        while True:
            with self._wake:
                while not self._pending and not self._closing:
                    self._wake.wait(timeout=0.5)
                if not self._pending and self._closing:
                    return
                # WHY wait on the RUN's backlog here, holding nothing: while the MCAP writer is behind (a slow disk), chunks
                # stay in OUR bounded ring, where the oldest is dropped, instead of growing the run's unbounded-for-audio queue
                if self._run is not None and self._run.backlog() >= self.writer_backlog and not self._closing:
                    self._wake.wait(timeout=0.01)
                    continue
                record = self._pending.popleft()
                stretch, self._dropped_stretch = self._dropped_stretch, None
            try:
                self._log(record, stretch)
            except Exception:  # noqa: BLE001 - a failed write never stops the stream; the next chunk tries again
                self.stats["dropped_chunks"] += 1

    def _log(self, record: Record, stretch: list[float] | None) -> None:
        from data_recorder import runs

        frames: AudioFrames = record.archetype
        if self._run is None or record.clock - self._run_start >= self.rotate_s:
            self._close_run()
            self._run = runs.record(f"audio {self.rig}", kind=self.kind, robot=self.robot, backend=self.backend, root=self.root,
                                    live=False, tags={"source": "data-recorder audio", "rig": self.rig, "format": PCM_FORMAT,
                                                      "sample_rate": str(frames.sample_rate), "channels": str(frames.channels)})
            self._run_start = record.clock
            self.runs.append(self._run.path)
        if stretch is not None:
            # events are never dropped by a run: the hole in the sound is on the timeline and in events.jsonl
            self._run.event("audio.dropped", t=stretch[0], end=stretch[1], level="WARN", source="data_recorder.audio",
                            text=f"audio.dropped {int(stretch[2])} chunks ({stretch[1] - stretch[0]:.2f} s): the writer was behind",
                            chunks=int(stretch[2]), frames=int(stretch[3]), topic=record.entity)
        self._run.log(record.entity, raw_audio_message(frames, record.clock), t=record.clock, schema=RAW_AUDIO_SCHEMA)
        self.stats["chunks"] += 1
        self.stats["frames"] += frames.frames

    def _close_run(self) -> None:
        if self._run is not None:
            self._run.close()
            self._run = None

    def flush(self, timeout_s: float = 10.0) -> None:
        """Wait until everything handed to `write()` is in the run's writer (tests, and close)."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._wake:
                if not self._pending:
                    return
            time.sleep(0.005)

    def close(self) -> None:
        self.flush()
        with self._wake:
            self._closing = True
            self._wake.notify_all()
        self._thread.join(timeout=5.0)
        self._close_run()
