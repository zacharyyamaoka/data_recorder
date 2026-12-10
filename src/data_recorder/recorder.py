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
        self._microphones: dict[str, tuple[Any, Any]] = {}  # name -> (StreamContinuity, SoundLevelMeter)
        self._parts: dict[str, tuple[Any, Any]] = {}  # part -> (layout key, its page's container): `part()`
        self.audio_level_rate_hz = 10.0  # sound-level scalars per second per microphone (0: none); the service sets it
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

    def audio(self, microphone: str, pcm: bytes | bytearray | memoryview, *, sample_rate: int, channels: int,
              sample_index: int | None = None, stream_id: str = "") -> None:
        """A chunk of a microphone's sound: interleaved S16_LE samples whose FIRST sample is at the pinned wall time
        (`with recorder.at(wall=...)`). `sample_index` (the first frame's count since the stream started) lets the recorder
        count what was lost on the way and drop a repeat; `stream_id` changes when that count restarts.

        The samples go only to the sinks that play or store sound (`accepts_audio`: the Foxglove backend, the audio run),
        never to an .rrd or the RAM ring; its level (audio.sound_levels, `audio_level_rate_hz` windows a second) goes to
        every sink as this device's ordinary scalars, stamped at the middle of the window it measures."""
        from data_recorder.audio import AudioFrames, SoundLevelMeter, StreamContinuity

        frames = AudioFrames(bytes(pcm), int(sample_rate), int(channels), sample_index, str(stream_id))
        if frames.frames == 0 or len(frames.pcm) % (2 * frames.channels):
            self.stats["skipped_invalid"] += 1
            return
        with self._lock:
            pinned = self._pinned if self._pinned is not None else self._resolve(None, None, None)
            t_s, wall, step = pinned
            if microphone not in self._microphones:
                self._microphones[microphone] = (StreamContinuity(), SoundLevelMeter(self.audio_level_rate_hz))
            continuity, meter = self._microphones[microphone]
            verdict = continuity.check(frames)
            if verdict == "repeat":
                return
            if verdict != "ok":
                meter.reset()
            self._touch(microphone)
            self.stats["records"] += 1
            record = Record(wall, t_s, step, schema.audio_path(microphone, self.domain), frames, False, "audio")
            for sink in self.sinks:
                if getattr(sink, "accepts_audio", False):
                    try:
                        sink.write(record)
                    except Exception as error:  # noqa: BLE001 - see _sink_failed
                        self._sink_failed(error)
            for middle, levels in meter.add(frames, wall if wall is not None else t_s):
                with self.at(wall=middle) if wall is not None else self.at(t_s=middle):
                    self.device(microphone, **levels)

    def audio_stats(self) -> dict[str, dict[str, int]]:
        """Per microphone: chunks and frames taken, and what the stream lost before it got here (gaps, dropped_frames,
        repeats, restarts), counted from the chunks' sample indexes."""
        with self._lock:
            return {name: dict(continuity.stats) for name, (continuity, _meter) in self._microphones.items()}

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

    # ── a pick loop's extras (added 2026-12-01, adds-only; schema.lane_path ... arm_joint_path) ──────────────────────────
    def lane(self, component: str, state: str, domain: str | None = None) -> None:
        """One component's state (`/lanes/<component>/<domain>`): the arm, claw, camera, planner and loop each get a lane.
        Each lane's states get fixed calm colours as they appear (`lane_colour`)."""
        with self._lock:
            entity = schema.lane_path(component, domain or self.domain)
            seen = self.__dict__.setdefault("_lane_states", {}).setdefault(entity, [])
            if str(state) not in seen:
                seen.append(str(state))
                self._emit(entity, rr.StateConfiguration(values=list(seen), colors=[lane_colour(v, k) for k, v in enumerate(seen)]),
                           static=True)
            self._emit(entity, rr.StateChange(state=str(state)))
            self._finish()

    def _base_frame(self) -> str:
        """The frame points, grasps and frusta are in: the arm's root link once `arm()` loaded it, else base_link."""
        tree = getattr(self, "_tree", None)
        return tree.root_link().name if tree is not None else schema.BASE_FRAME

    def depth(self, camera: str, depth_m: np.ndarray, domain: str | None = None) -> None:
        """A depth image in metres (H x W float; 0 or NaN = no return): `/devices/<camera>/depth/<domain>`."""
        with self._lock:
            self._touch(camera)
            data = np.nan_to_num(np.asarray(depth_m, dtype=np.float32), nan=0.0, posinf=0.0, neginf=0.0)
            self._emit(schema.depth_path(camera, domain or self.domain), rr.DepthImage(data, meter=1.0))
            self._finish()

    def points(self, camera: str, xyz_base: np.ndarray, rgb: np.ndarray | None = None, domain: str | None = None,
               radius_m: float = 0.0015) -> None:
        """A camera's cloud already in base_link (N x 3, m): `/devices/<camera>/points/<domain>`, drawn over the arm."""
        with self._lock:
            xyz = np.asarray(xyz_base, dtype=np.float32).reshape(-1, 3)
            keep = np.isfinite(xyz).all(axis=1)
            colours = None if rgb is None else np.asarray(rgb, dtype=np.uint8).reshape(-1, 3)[keep]
            self._emit(schema.points_path(camera, domain or self.domain),
                       (rr.CoordinateFrame(self._base_frame()), rr.Points3D(xyz[keep], colors=colours, radii=radius_m)))
            self._finish()

    def frustum(self, camera: str, fx: float, fy: float, cx: float, cy: float, width: int, height: int,
                T_base_camera: np.ndarray, domain: str | None = None, reach_m: float = 0.3) -> None:
        """The camera's field of view as lines in base_link, `reach_m` deep along its optical axis (z forward)."""
        corners = np.array([[(u - cx) / fx * reach_m, (v - cy) / fy * reach_m, reach_m]
                            for u, v in ((0, 0), (width, 0), (width, height), (0, height))])
        pose = np.asarray(T_base_camera, dtype=float)
        centre, ends = pose[:3, 3], corners @ pose[:3, :3].T + pose[:3, 3]
        strips = [[centre, end] for end in ends] + [[*ends, ends[0]]]
        with self._lock:
            self._emit(schema.frustum_path(camera, domain or self.domain),
                       (rr.CoordinateFrame(self._base_frame()), rr.LineStrips3D(strips, colors=[(120, 160, 210)], radii=0.0015)))
            self._finish()

    def grasp(self, name: str, T_base_grasp: np.ndarray, width_m: float, domain: str | None = None,
              depth_m: float = 0.04, colour: Sequence[int] = (235, 185, 40)) -> None:
        """A parallel-jaw grasp in base_link (`/world/<domain>/<name>`): the jaws `width_m` apart along the grasp's x, fingers
        `depth_m` long back along its z (the approach), the palm, and the approach line above it (robot_msg_viz's glyph)."""
        pose = np.asarray(T_base_grasp, dtype=float)
        w, d = float(width_m) / 2.0, float(depth_m)
        local = [[[-w, 0, 0], [-w, 0, -d], [w, 0, -d], [w, 0, 0]], [[0, 0, -d], [0, 0, -3 * d]]]
        strips = [np.asarray(strip) @ pose[:3, :3].T + pose[:3, 3] for strip in local]
        with self._lock:
            self._emit(schema.grasp_path(name, domain or self.domain),
                       (rr.CoordinateFrame(self._base_frame()), rr.LineStrips3D(strips, colors=[tuple(colour)], radii=0.002)))
            self._finish()

    def part(self, name: str, contract: Any, /, *, state: Any = None, command: Any = None, settings: Any = None,
             page: Any = None, domain: str | None = None) -> None:
        """One reading of a robot_models part (`contract`: SERVO, CAMERA_RGBD, COMPUTE, ...) at `/parts/<name>/...`, laid out
        as the contract's page (`contract.page`, or a part's own `page`) in a tab of the blueprint. Any of the three messages
        may be None. Needs the `pages` extra (robot_models). See `data_recorder.contract_pages`."""
        from data_recorder import contract_pages  # WHY lazy: robot_models is an extra; a recorder without parts never needs it

        plan = contract_pages.page_plan(name, contract, state=state, command=command, settings=settings, page=page,
                                        domain=domain or self.domain)
        with self._lock:
            for entity, archetype, static in plan.records:
                self._emit(entity, archetype, static=static)
            known = self._parts.get(name)
            if known is None or known[0] != plan.layout_key:
                self._parts[name] = (plan.layout_key, plan.container)
                self._blueprint_dirty = True
            self._touch(name)
            self._finish()

    def note(self, name: str, markdown: str, domain: str | None = None) -> None:
        """A markdown card at `/notes/<name>/<domain>` (latest-at: the card for the time under the cursor)."""
        with self._lock:
            self._emit(schema.note_path(name, domain or self.domain), rr.TextDocument(markdown, media_type="text/markdown"))
            self._finish()

    def arm(self, urdf_path: str | Path, collision: bool = False) -> Any:
        """The URDF's geometry at `/robot` once (static, z up), without its collision boxes unless asked; returns the tree that
        `arm_pose` drives. WHY here and not per adapter: replay, pointcloud and every pick run draw the same arm the same way."""
        with self._lock:
            tree = rr.urdf.UrdfTree.from_file_path(Path(urdf_path), entity_path_prefix=schema.URDF_ENTITY)
            chunks = tree.stream()
            if not collision:
                chunks = chunks.filter(content=["+ /**", f"- /{schema.URDF_ENTITY}/{tree.name}/collision_geometries/**"])
            for sink in self.sinks:
                stream = getattr(sink, "stream", None)
                if stream is not None:
                    stream.flush()  # WHY: replay's Rerun 0.40 batcher deadlock (meshes behind buffered scalars)
                    stream.send_chunks(chunks)
            self._emit(schema.URDF_ENTITY, rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
            self._tree = tree
            return tree

    def arm_pose(self, positions: Mapping[str, float | None]) -> None:
        """Every given joint's transform (rad or m) at the pinned time; joints the URDF lacks or non-finite values are skipped.
        WHY clamp=False: the arm is drawn where the board says it is, not where the URDF's limits would like it."""
        tree = getattr(self, "_tree", None)
        if tree is None:
            raise RuntimeError("Recorder.arm(urdf) first")
        with self._lock:
            for name, value in positions.items():
                joint = tree.get_joint_by_name(name)
                if joint is None or value is None or not _finite(value):
                    continue
                self._emit(schema.arm_joint_path(name), joint.compute_transform(float(value), clamp=False))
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
        if self._parts:
            from data_recorder.contract_pages import parts_blueprint  # noqa: PLC0415

            # WHY the cell layout only when the cell logged something: a parts-only recording opens straight on its pages.
            cell = layout if (self._joints or self._devices or self._cameras or self._videos) else None
            layout = parts_blueprint([container for _, container in self._parts.values()], cell)
        pinned = self._pinned or (0.0, None, None)
        self._fan_out(Record(pinned[1], pinned[0], None, "blueprint", layout, True, "blueprint"))


# WHY fixed colours (Zach's calm-UI rule): Rerun's automatic palette paints ordinary states red or amber; here grey is idle,
# amber and red mean a problem, and every other state gets a calm hue in the order it first appears.
_NEUTRAL, _WARN, _ERROR = (150, 155, 165), (230, 160, 40), (215, 60, 60)
_CALM = ((90, 140, 200), (120, 170, 120), (170, 150, 210), (110, 170, 180), (200, 170, 110), (140, 160, 120), (180, 140, 160),
         (120, 130, 200))


def lane_colour(state: str, index: int) -> tuple[int, int, int]:
    word = state.lower()
    if word.startswith(("idle", "between", "waiting", "start", "end")):
        return _NEUTRAL
    if any(bad in word for bad in ("fail", "missed", "error", "refused", "dropped", "trip", "fault")):
        return _ERROR
    if any(odd in word for odd in ("suspect", "warn", "empty", "outside")):
        return _WARN
    return _CALM[index % len(_CALM)]


def _finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False
