"""Recorder: builds data-recorder/1 records from joint, device, image, stage, flag, event, fault and pose calls, fans them
out to its sinks, and fires a trigger on a fault's rising edge. docs/CONTRACT.md is the spec."""

from __future__ import annotations

import contextlib
import math
import threading
import time
from collections.abc import Callable, Iterator, Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np
import rerun as rr

from data_recorder import moteus, schema
from data_recorder.robots import joint_label
from data_recorder.blueprint import default_blueprint
from data_recorder.sinks import FileSink, Record, Sink

_LEVELS = {"INFO": rr.TextLogLevel.INFO, "WARN": rr.TextLogLevel.WARN, "ERROR": rr.TextLogLevel.ERROR}
_BLUEPRINT_MIN_PERIOD_S = 1.0


class Recorder:
    def __init__(self, domain: str = "real", episode: str | None = None, sinks: Sequence[Sink] = (), *,
                 source: str | None = None, blueprint: bool | Callable[..., Any] = True) -> None:
        self.domain = domain
        self.episode = episode
        self.source = source or "data_recorder"
        self.sinks = list(sinks)
        # WHY a re-entrant lock: taps run on their own threads and fan out through one Recorder; `at()` holds it across a
        # set_time + log so two taps cannot interleave their timestamps.
        self._lock = threading.RLock()
        self._pinned: tuple[float, float | None, int | None] | None = None
        self._first_wall: float | None = None
        self._triggers: list[Callable[[str], None]] = []
        self._fired: list[str] = []
        self._fault_state: dict[str, float] = {}
        self._limit_state: dict[str, float] = {}
        self._names: dict[str, str] = {}  # entity -> legend text with its unit
        self._last_seen: dict[str, float] = {}
        self._joints: dict[str, None] = {}
        self._devices: dict[str, dict[str, None]] = {}
        self._cameras: dict[str, None] = {}
        self._videos: dict[str, None] = {}
        # WHY a callable is allowed: a review replay lays its view out differently from the live cell; it gets the same
        # (joints, devices, cameras, videos) the default layout does.
        self._blueprint_on = bool(blueprint)
        self._blueprint_layout = blueprint if callable(blueprint) else default_blueprint
        self._blueprint_dirty = False
        self._blueprint_sent = float("-inf")
        self._closed = False
        # WHY counters, never raises: a robot's tap must keep running whatever one sample or one sink does.
        self.stats = {"records": 0, "skipped_non_finite": 0, "skipped_invalid": 0, "sink_errors": 0, "triggers": 0}
        self.last_error = ""
        properties = rr.AnyValues(schema=schema.SCHEMA, domain=domain, episode=episode or "", source=self.source)
        self._fan_out(Record(None, 0.0, None, "data_recorder", properties, True, "property"))

    @classmethod
    def to_file(cls, path: str | Path, domain: str = "real", episode: str | None = None, **options: Any) -> Recorder:
        """The offline adapter: one call, one .rrd (what a sim runner uses)."""
        return cls(domain=domain, episode=episode, sinks=[FileSink(path)], **options)

    def __enter__(self) -> Recorder:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    # ── time ──────────────────────────────────────────────────────────────────────────────────────

    def set_time(self, t_s: float | None = None, step: int | None = None, wall: float | None = None) -> None:
        """Pin the time of the records that follow. Only `wall`: t = wall - the first wall seen. Neither: the clock."""
        with self._lock:
            self._pinned = self._resolve(t_s, wall, step)

    @contextlib.contextmanager
    def at(self, wall: float | None = None, t_s: float | None = None, step: int | None = None) -> Iterator[None]:
        """Pin the time for a block, then put back whatever was pinned (how a tap stamps a sample with its own time)."""
        with self._lock:
            before = self._pinned
            self._pinned = self._resolve(t_s, wall, step)
            try:
                yield
            finally:
                self._pinned = before

    def _resolve(self, t_s: float | None, wall: float | None, step: int | None) -> tuple[float, float | None, int | None]:
        if t_s is None and wall is None:
            wall = time.time()
        if wall is not None and self._first_wall is None:
            self._first_wall = wall - (t_s or 0.0)
        if t_s is None:
            t_s = wall - self._first_wall  # type: ignore[operator]
        return float(t_s), None if wall is None else float(wall), step

    # ── the public calls ──────────────────────────────────────────────────────────────────────────

    def joints(self, positions: Mapping[str, float | None] | None = None, kind: str = "measured",
               velocities: Mapping[str, float | None] | None = None, efforts: Mapping[str, float | None] | None = None,
               currents: Mapping[str, float | None] | None = None,
               tracking_errors: Mapping[str, float | None] | None = None, domain: str | None = None) -> None:
        """`tracking_errors` is target - measured (rad), logged at `/tracking_errors/<joint>/<series>` like the other fields.
        `domain` overrides the recorder's own for this call (a sim's joint values beside the real ones: `/positions/<joint>/sim`)."""
        with self._lock:
            for field, values in (("positions", positions), ("velocities", velocities), ("efforts", efforts),
                                  ("currents", currents), ("tracking_errors", tracking_errors)):
                scale, unit = schema.JOINT_DISPLAY[field]
                for joint, value in (values or {}).items():
                    entity = schema.joint_path(field, joint, domain or self.domain, kind)
                    name = f"{joint_label(joint)} {schema.series(domain or self.domain, kind)} [{unit}]"
                    if self._scalar(entity, value, scale=scale, name=name) and field == "positions":
                        self._note(self._joints, joint)
            self._finish()

    def device(self, name: str, /, *, kind: str = "measured", domain: str | None = None, **fields: float | None) -> None:
        """A device's raw fields. `kind` picks the series like a joint's: `real`, `real.target` (the reference), `real.command`.
        `domain` overrides the recorder's own for this call, as in `joints`."""
        if kind not in schema.KINDS:
            raise ValueError(f"device kind must be one of {schema.KINDS}, not {kind!r}")
        domain = domain or self.domain
        with self._lock:
            self._touch(name)
            for field, value in fields.items():
                path_name, scale, unit = schema.device_field(field)
                label = f"{name} {field} {schema.series(domain, kind)}" + (f" [{unit}]" if unit else "")
                if self._scalar(schema.device_path(name, field, domain, kind), value, scale=scale, name=label):
                    self._note(self._devices.setdefault(name, {}), path_name)
                # WHY measured only: a fault trigger is a reading from the board, not a number someone sent or asked for.
                if field == "fault" and kind == "measured" and self._watch_fault(name, value):
                    self._emit(schema.events_path(domain),
                               rr.TextLog(f"fault {name} code {float(value):g}", level=rr.TextLogLevel.ERROR))
                # WHY a limiter is a WARN and never a trigger: the board is still running, riding a cap (moteus.py).
                if field == "limit" and kind == "measured" and self._watch_limit(name, value):
                    label = moteus.limit_name(value)
                    self._emit(schema.events_path(domain),
                               rr.TextLog(f"limit {name} code {float(value):g}" + (f" {label}" if label else ""),
                                          level=rr.TextLogLevel.WARN))
            self._finish()

    def image(self, camera: str, data: bytes | bytearray | memoryview | np.ndarray) -> None:
        """JPEG/PNG bytes, or an H x W x 3 uint8 RGB array."""
        with self._lock:
            if isinstance(data, (bytes, bytearray, memoryview)):
                blob = bytes(data)
                # WHY the media type by magic bytes: Rerun refuses `contents` without one when it cannot sniff the format.
                media_type = "image/png" if blob[:4] == b"\x89PNG" else "image/jpeg"
                archetype: Any = rr.EncodedImage(contents=blob, media_type=media_type)
            else:
                archetype = rr.Image(np.asarray(data), color_model="RGB")
            self._touch(camera)
            self._note(self._cameras, camera)
            self._emit(schema.image_path(camera, self.domain), archetype)
            self._finish()

    def video(self, camera: str, mp4_path: str | Path, frame_walls: Sequence[float] = (), *,
              frame_times: Sequence[float] | None = None, domain: str | None = None) -> None:
        """An MP4 as one static `AssetVideo` plus one `VideoFrameReference` per frame at that frame's wall time.

        `frame_walls[i]` (unix seconds) is the wall time of the i-th frame; the in-video timestamps come from the file itself.
        `frame_times` instead places each frame on `t` (seconds), for a recording with no wall clock (a sim's render).
        Frames beyond the shorter of the two are dropped, and a WARN event at the first frame says so."""
        asset = rr.AssetVideo(path=str(mp4_path))
        in_video_nanos = asset.read_frame_timestamps_nanos()
        times = list(frame_walls if frame_times is None else frame_times)
        count = min(len(in_video_nanos), len(times))

        def at(when: float) -> contextlib.AbstractContextManager[None]:
            return self.at(wall=when) if frame_times is None else self.at(t_s=when)

        with self._lock:
            self._note(self._videos, camera)
            entity = schema.video_path(camera, domain or self.domain)
            self._emit(entity, asset, static=True)
            for nanos, when in zip(in_video_nanos[:count], times[:count]):
                if not _finite(when):
                    self.stats["skipped_non_finite"] += 1
                    continue
                with at(float(when)):
                    self._emit(entity, rr.VideoFrameReference(nanoseconds=int(nanos)))
            if count and (count != len(in_video_nanos) or count != len(times)):
                # WHY at the first frame: an unpinned event would be stamped with the clock, far from the recording's own time.
                with at(float(times[0])):
                    self.event(f"video {camera}: {len(in_video_nanos)} frames in the file, {len(times)} frame times; "
                               f"paired the first {count}", level="WARN", domain=domain)
            self._finish()

    def metric(self, name: str, value: float | None, domain: str | None = None) -> None:
        """A named scalar for the run or a move (a cost J, an RMS error): `/metrics/<name>/<domain>`."""
        with self._lock:
            self._scalar(schema.metric_path(name, domain or self.domain), value)
            self._finish()

    # WHY `domain` on the lanes too: one recording can hold two worlds of the same episode side by side (a pick-worlds case's
    # kinematic and MuJoCo runs), each on its own stage, flag and event lane, as `joints(domain=...)` already allows for joints.
    def stage(self, name: str, domain: str | None = None) -> None:
        with self._lock:
            self._emit(schema.stage_path(domain or self.domain), rr.StateChange(state=name))
            self._finish()

    def flag(self, name: str, value: bool, domain: str | None = None) -> None:
        with self._lock:
            self._emit(schema.flag_path(name, domain or self.domain), rr.StateChange(state=name if value else f"no {name}"))
            self._finish()

    def event(self, text: str, level: str = "INFO", domain: str | None = None) -> None:
        with self._lock:
            self._emit(schema.events_path(domain or self.domain),
                       rr.TextLog(text, level=_LEVELS.get(level.upper(), rr.TextLogLevel.INFO)))
            self._finish()

    def fault(self, device: str, code: float, message: str = "") -> None:
        """Logs the device's fault field and, for a non-zero code, an ERROR event; a rising edge fires the triggers."""
        with self._lock:
            self._touch(device)
            if self._scalar(schema.device_path(device, "fault", self.domain), code):
                self._note(self._devices.setdefault(device, {}), "fault")
            self._watch_fault(device, code)
            if code:
                text = f"fault {device} code {code}" + (f": {message}" if message else "")
                self._emit(schema.events_path(self.domain), rr.TextLog(text, level=rr.TextLogLevel.ERROR))
            self._finish()

    def pose(self, name: str, xyz: Sequence[float], quat_xyzw: Sequence[float] = (0.0, 0.0, 0.0, 1.0)) -> None:
        with self._lock:
            values = [*xyz, *quat_xyzw]
            if not all(_finite(v) for v in values):
                self.stats["skipped_non_finite"] += 1
            else:
                self._emit(schema.pose_path(name, self.domain), (
                    rr.Transform3D(translation=list(xyz), quaternion=list(quat_xyzw)), rr.TransformAxes3D(schema.AXIS_LENGTH)))
            self._finish()

    def on_trigger(self, callback: Callable[[str], None]) -> None:
        """`callback(reason)` on every fault rising edge, e.g. "fault can_17 code 33". Keep it quick: it runs on the tap's thread."""
        self._triggers.append(callback)

    @property
    def last_seen(self) -> dict[str, float]:
        """Unix time of the newest sample per device or camera (what the discovery doc's `live` is built from)."""
        with self._lock:
            return dict(self._last_seen)

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._send_blueprint(force=True)
            for sink in self.sinks:
                try:
                    sink.close()
                except Exception as error:  # noqa: BLE001 - one sink failing to close must not strand the others
                    self._sink_failed(error)

    # ── internals ─────────────────────────────────────────────────────────────────────────────────

    def _touch(self, name: str) -> None:
        pinned = self._pinned
        self._last_seen[name] = pinned[1] if pinned and pinned[1] is not None else time.time()

    def _note(self, seen: dict[str, None], name: str) -> None:
        if name not in seen:
            seen[name] = None
            self._blueprint_dirty = True

    def _scalar(self, entity: str, value: Any, *, scale: float = 1.0, name: str | None = None) -> bool:
        """`value` in SI; `scale` converts it to the display unit (rad -> deg). `name` is the legend text (blueprint)."""
        if value is None:
            return False
        try:
            number = float(value)
        except (TypeError, ValueError):
            self.stats["skipped_invalid"] += 1
            return False
        if not math.isfinite(number):
            self.stats["skipped_non_finite"] += 1
            return False
        # WHY the legend name goes in the blueprint, not the data: it is display config, and a static legend row would add a
        # row to every series (Rerun's reader counts it); the blueprint is re-sent when a new series appears.
        if name is not None and self._names.get(entity) != name:
            self._names[entity] = name
            self._blueprint_dirty = True
        self._emit(entity, rr.Scalars(number * scale))
        return True

    def _watch_fault(self, device: str, code: Any) -> bool:
        """True on a rising edge (and the triggers fire)."""
        if code is None or not _finite(code):
            return False
        # WHY a rising edge from 0/None, and None never resets it: a held fault must fire once, not on every sample, and a
        # missing reading is not a recovery.
        rising = code != 0 and not self._fault_state.get(device)
        if rising:
            self._fired.append(f"fault {device} code {code:g}")
        self._fault_state[device] = code
        return rising

    def _watch_limit(self, device: str, code: Any) -> bool:
        if code is None or not _finite(code):
            return False
        rising = code != 0 and not self._limit_state.get(device)
        self._limit_state[device] = code
        return rising

    def _emit(self, entity: str, archetype: Any, static: bool = False) -> None:
        pinned = self._pinned
        if pinned is None:
            pinned = self._resolve(None, None, None)
        t_s, wall, step = pinned
        self.stats["records"] += 1
        self._fan_out(Record(wall, t_s, step, entity, archetype, static))

    def _fan_out(self, record: Record) -> None:
        for sink in self.sinks:
            try:
                sink.write(record)
            except Exception as error:  # noqa: BLE001 - see _sink_failed
                self._sink_failed(error)

    def _sink_failed(self, error: Exception) -> None:
        # WHY swallow: the ring's dump after a fault is the point of this program; a dead live viewer must not cost it.
        self.stats["sink_errors"] += 1
        self.last_error = f"{type(error).__name__}: {error}"

    def _finish(self) -> None:
        """After each public call: the blueprint if the layout grew, then the triggers, outside any sink's work."""
        self._send_blueprint()
        fired, self._fired = self._fired, []
        for reason in fired:
            self.stats["triggers"] += 1
            for callback in list(self._triggers):
                try:
                    callback(reason)
                except Exception as error:  # noqa: BLE001
                    self.last_error = f"trigger callback: {type(error).__name__}: {error}"

    def _send_blueprint(self, force: bool = False) -> None:
        if not self._blueprint_on or not self._blueprint_dirty:
            return
        now = time.monotonic()
        # WHY rate-limited: a rig names its joints and fields over the first second; one re-sent blueprint per second keeps
        # the live viewer from re-laying itself out twenty times. close() always sends the final one.
        if not force and now - self._blueprint_sent < _BLUEPRINT_MIN_PERIOD_S:
            return
        self._blueprint_sent = now
        self._blueprint_dirty = False
        try:
            layout = self._blueprint_layout(self._joints, self._devices, self._cameras, self._videos, names=dict(self._names))
        except TypeError:  # a caller's own layout that takes no legend names
            layout = self._blueprint_layout(self._joints, self._devices, self._cameras, self._videos)
        pinned = self._pinned or (0.0, None, None)
        self._fan_out(Record(pinned[1], pinned[0], None, "blueprint", layout, True, "blueprint"))


def _finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False
