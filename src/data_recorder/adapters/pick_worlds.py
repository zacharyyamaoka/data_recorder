"""Adapter for bam_pick_worlds runs: each case's kinematic and MuJoCo episode logs, side by side, in one recording per seed.

Files read (a run dir under bam_ws/reports/media/pick-worlds-<date>/<run>/; read here as files, never by importing bam_pick_worlds):
  - `seed<N>/kinematic/case_NNNN.json` and `seed<N>/mujoco/case_NNNN.json` (schema `bam-pick-worlds-episode-log/1`, one per world
    per case): `samples` (t, q, qd, q_target, ...; SI, rows aligned on t = seconds from the tape's start), `events`, `contacts`,
    `outcome`, `scene` (`scene.mount.hand`), `robot`;
  - `seed<N>/trajectories/case_NNNN.json` (the tape both worlds ran): `joint_names` (the columns of q, the run's own URDF names) and
    `waypoint_names` / `t_waypoint` (the stage lane);
  - `seed<N>/model_cache/**/*.urdf` when the run kept its model: which joints are prismatic;
  - `summary.json` / `episodes.jsonl`: neither is needed (every number above is in the case files); a run still being written has
    neither.

Grouping: one `.rrd` per seed (`<run name>_seed<N>.rrd`), its cases back to back on `t` (case k starts GAP_S after the longer world of
case k-1 ends), each case's two worlds on the same `t`: domain `kin` (the kinematic world) and `mujoco`. So one plot per joint overlays
kin, mujoco and mujoco.target for every case. WHY per seed: a five-bar run is 3 x 32 cases of ~4300 kinematic rows each (one seed
measured 100 MB in 101 s); a whole run would be a ~300 MB file, a seed is a file the viewer opens quickly.

Per world per case:
  - revolute joints: `joints({name: q}, velocities=qd)`; `q_target` as kind `target` when it differs from q (the kinematic world
    executes the tape exactly, so its target is its measurement), and `tracking_errors` = target - measured;
  - prismatic joints (rail, cartesian x/y/z, gripper width; metres): `device(<joint>, linear_position=q)` at
    `/devices/<joint>/linear_position_mm/<world>`, never under `/positions_deg`, and its target likewise;
  - `/stage/<world>`: the tape's phase (waypoint names with their `_NN` / `_fN` / `_joint_line` / `-<next>-N` suffixes dropped);
  - `/flags/collision/<world>`: "no collision" at the case's start, "collision" from the first REJECTED contact on (see `_log_world`);
  - `/events/<world>`: the world's own events, every contact (rejected: WARN), the outcome at the world's last sample (ERROR when it
    failed), and at the case's start one line naming the case.

Video (Zach, 2026-11-13: "I cannot see any video of what is going on"): unless `video=False`, the seed's cases are rendered first by
`pick_worlds_render.py` under bam_pick_worlds' own environment (it drives that package's renderer; read its docstring), into
`<out>/<name>_videos/`: one H.264 MP4 per (camera, world) - `overhead_d435`, `three_quarter` x kinematic, MuJoCo - with a CSV
saying which case and tape t each frame shows. Each lands at `/devices/<camera>/video/<world>` (`Recorder.video(frame_times=...)`)
on the same `t` as the lanes, and is checked first: every frame's t must be one of that world's own sample times for its case
(a frame shows the log, so it is exactly one), and the MP4's frame count must equal its CSV's (`Recorder.video` warns otherwise).
A render that is already there for the same cases is reused. No run folder read so far has per-case MP4s of its own (only some
have one `hero.mp4`, a single case with both worlds tiled), so nothing is taken from the run itself.

A five-bar run made before the left-hand fix (bam_ws cf718545f, 2026-11-13: "Robot3's single arm is the real arm's hand, the left
one") planned and ran the MIRROR image of the real arm. Its case files carry no `scene.mount.hand`; the fixed runner writes -1. Such a
recording says `MIRROR_LABEL` in its recording name, its file name, its joint tabs, a WARN event at t = 0 and every case's first line.
"""

from __future__ import annotations

import csv
import json
import os
import re
import subprocess
import sys
import warnings
from collections.abc import Callable, Iterable
from pathlib import Path
from typing import Any
from xml.etree import ElementTree

from data_recorder.blueprint import worlds_blueprint
from data_recorder.recorder import Recorder

WORLDS = (("kinematic", "kin"), ("mujoco", "mujoco"))  # case folder -> domain
GAP_S = 1.0  # between one case's end and the next case's start
MIRROR_LABEL = "mirror-image arm (pre left-hand fix)"
# WHY a name table and not a guess from the values: a case file carries no joint types. The run's own URDF (model_cache) decides
# when there is one; without it, these are the prismatic joints bam_pick_worlds' robots name (cartesian_linear's axes and hand, the
# five-bar's rail, the claw and humanoid apertures).
LINEAR_JOINTS = frozenset({"x_joint", "y_joint", "z_joint", "rail_joint", "grasp_width_joint"})
LINEAR_SUFFIXES = ("_width", "_aperture")
SWITCH_PREFIXES = ("suction_",)  # 0 / 1 commands: neither an angle nor a length, logged as a plain `value`
# bam_pick_worlds' environment, for the renderer; its installed bam_controllers lags the workspace's source (no goal_status), so the
# source goes first on the path, as the workspace resolves it
PICK_WORLDS_PYTHON = Path(os.environ.get("BAM_PICK_WORLDS_PYTHON", "/home/bam/bam_ws/src/dev/bam_pick_worlds/.venv/bin/python"))
PICK_WORLDS_PYTHONPATH = os.environ.get("BAM_PICK_WORLDS_PYTHONPATH",
                                        "/home/bam/bam_ws/src/core/mdp/agent/controllers/bam_controllers/src")
RENDER_SCRIPT = Path(__file__).with_name("pick_worlds_render.py")
VIDEO_CAMERAS = ("overhead_d435", "three_quarter")


def convert(run_dir: str | Path, out: str | Path | None = None, *, seeds: Iterable[int] | None = None,
            cases: Iterable[int] | None = None, video: bool = True, progress: Callable[[str], None] | None = None) -> list[Path]:
    """One `.rrd` per seed of a pick-worlds run, in `out` (a directory; default: the run dir). `seeds` / `cases` pick a subset;
    `video=False` skips the render. Returns the written paths."""
    run_dir = Path(run_dir)
    out_dir = Path(out) if out is not None else run_dir
    wanted_seeds = None if seeds is None else {int(seed) for seed in seeds}
    wanted_cases = None if cases is None else {int(case) for case in cases}
    linear = _linear_joints(run_dir)
    written = []
    for seed_dir in sorted(run_dir.glob("seed*")):
        seed = seed_dir.name.removeprefix("seed")
        if not seed.isdigit() or (wanted_seeds is not None and int(seed) not in wanted_seeds):
            continue
        numbers = sorted({int(path.stem.removeprefix("case_")) for world, _ in WORLDS for path in (seed_dir / world).glob("case_*.json")
                          if path.stem.removeprefix("case_").isdigit()})
        numbers = [number for number in numbers if wanted_cases is None or number in wanted_cases]
        if not numbers:
            continue
        written.append(convert_seed(seed_dir, out_dir, numbers, linear=linear, video=video, progress=progress))
    if not written:
        raise FileNotFoundError(f"no seed<N>/{{kinematic,mujoco}}/case_NNNN.json under {run_dir}"
                                + (" for the seeds / cases asked" if seeds is not None or cases is not None else ""))
    return written


def convert_seed(seed_dir: Path, out_dir: Path, cases: list[int], *, linear: frozenset[str] | None = None, video: bool = True,
                 progress: Callable[[str], None] | None = None) -> Path:
    from data_recorder.sinks import FileSink

    run_name, seed = seed_dir.parent.name, seed_dir.name.removeprefix("seed")
    linear = _linear_joints(seed_dir.parent) if linear is None else linear
    # WHY the label is decided before the recording opens: it goes in the file name, the recording name and the blueprint.
    mirror = next((mirror_image_arm(doc) for case in cases for _, doc in _worlds(seed_dir, case)), False)
    label = MIRROR_LABEL if mirror else ""
    name = f"{run_name}_seed{seed}" + ("_mirror-image-arm" if mirror else "")
    out = Path(out_dir) / f"{name}.rrd"
    clips, why_none = render(seed_dir, Path(out_dir) / f"{name}_videos", cases, progress) if video else ({}, "video=False")
    sink = FileSink(out)
    recording = f"{run_name} · seed {seed}" + (f" · {label}" if label else "")
    sink.stream.send_recording_name(recording)  # type: ignore[attr-defined]
    rec = Recorder("kin+mujoco", episode=recording, sinks=[sink], source=f"pick-worlds:{seed_dir}",
                   blueprint=worlds_blueprint(label, streams=sorted(clips)))
    try:
        offset = 0.0
        offsets: dict[int, float] = {}
        sample_times: dict[tuple[int, str], set[float]] = {}
        if mirror:
            rec.set_time(0.0)
            for _, domain in WORLDS:
                rec.event(f"{MIRROR_LABEL}: this run planned and ran the mirror image of the real five-bar (its case files carry no "
                          "scene.mount.hand; runs after bam_ws cf718545f write -1). Not the real hand.", level="WARN", domain=domain)
        for case in cases:
            worlds = list(_worlds(seed_dir, case))
            if not worlds:
                continue
            tape = _read(seed_dir / "trajectories" / f"case_{case:04d}.json")
            case_label = label if any(mirror_image_arm(doc) for _, doc in worlds) else ""
            duration = _log_case(rec, seed, case, worlds, tape, offset, linear, case_label)
            offsets[case] = offset
            for domain, doc in worlds:
                sample_times[(case, domain)] = {float(t) for t in (doc.get("samples") or {}).get("t") or []}
            offset += duration + GAP_S
            if progress:
                progress(f"{run_name} seed {seed} case {case:04d}: {', '.join(domain for domain, _ in worlds)}")
        rec.set_time(0.0)
        if not clips:
            for _, domain in WORLDS:
                rec.event(f"no video: {why_none}", level="WARN", domain=domain)
        for (camera, domain), (mp4, rows) in sorted(clips.items()):
            _log_clip(rec, camera, domain, mp4, rows, offsets, sample_times)
    finally:
        rec.close()
    return out


def render(seed_dir: Path, video_dir: Path, cases: list[int], progress: Callable[[str], None] | None = None,
           ) -> tuple[dict[tuple[str, str], tuple[Path, list[tuple[int, float]]]], str]:
    """(camera, domain) -> (its MP4, its frames' (case, tape t)), rendering the seed's `cases` into `video_dir` unless a render of
    exactly those cases is already there; ({}, why) when there is no video."""
    wanted = [str(case) for case in cases]
    record = video_dir / "render.json"
    try:
        done = sorted(json.loads(record.read_text()).get("cases") or {}, key=int) == sorted(wanted, key=int)
    except (OSError, ValueError):
        done = False
    if not done:
        if not PICK_WORLDS_PYTHON.exists():
            return {}, f"bam_pick_worlds' environment ({PICK_WORLDS_PYTHON}) is not on this machine"
        command = [str(PICK_WORLDS_PYTHON), "-B", str(RENDER_SCRIPT), str(seed_dir.parent), "--seed", seed_dir.name.removeprefix("seed"),
                   "-o", str(video_dir)] + [arg for case in cases for arg in ("--case", str(case))]
        env = {**os.environ, "MUJOCO_GL": "egl", "PYTHONPATH": os.pathsep.join(filter(None, [PICK_WORLDS_PYTHONPATH,
                                                                                               os.environ.get("PYTHONPATH")]))}
        env.pop("VIRTUAL_ENV", None)
        if progress:
            progress(f"rendering {len(cases)} case(s) into {video_dir}")
        done_process = subprocess.run(command, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        if progress:
            for line in done_process.stdout.splitlines():
                progress(f"  render: {line}")
        if done_process.returncode != 0 or not record.exists():
            tail = " | ".join(line for line in done_process.stderr.splitlines()[-3:] if line.strip())
            warnings.warn(f"pick_worlds: the render failed (exit {done_process.returncode}): {tail}")
            print(done_process.stderr[-4000:], file=sys.stderr)
            return {}, f"the render failed (exit {done_process.returncode}): {tail}"
    clips = {}
    for folder, domain in WORLDS:
        for camera in VIDEO_CAMERAS:
            mp4, table = video_dir / f"{camera}_{folder}.mp4", video_dir / f"{camera}_{folder}.csv"
            if mp4.exists() and table.exists():
                with table.open(newline="") as handle:
                    rows = [(int(row["case"]), float(row["t"])) for row in csv.DictReader(handle)]
                clips[(camera, domain)] = (mp4, rows)
    return clips, "" if clips else f"the render wrote no MP4 into {video_dir}"


def _log_clip(rec: Recorder, camera: str, domain: str, mp4: Path, rows: list[tuple[int, float]], offsets: dict[int, float],
              sample_times: dict[tuple[int, str], set[float]]) -> None:
    """One rendered stream at `/devices/<camera>/video/<domain>`, each frame at its case's offset + its tape t, after the timing check:
    a frame must show one of that world's own samples of its case, inside the case."""
    off = [(case, t) for case, t in rows if case not in offsets or t not in sample_times.get((case, domain), ())]
    if off:
        rec.event(f"video {camera} {domain}: {len(off)} of {len(rows)} frames are not at one of the world's own sample times "
                  f"(first: case {off[0][0]}, t = {off[0][1]:.4f} s); not logged", level="ERROR", domain=domain)
        return
    rec.video(camera, mp4, frame_times=[offsets[case] + t for case, t in rows], domain=domain)
    rec.event(f"video {camera} {domain}: {len(rows)} frames over {len({case for case, _ in rows})} case(s), every frame at one of "
              f"the world's own sample times", domain=domain)


def mirror_image_arm(case: dict[str, Any]) -> bool:
    """True for a five-bar case planned before the left-hand fix: the mirror image of the real arm (module docstring)."""
    if not str(case.get("robot", "")).startswith("bam_fb"):
        return False
    mount = (case.get("scene") or {}).get("mount") or {}
    return mount.get("hand") != -1


# ── one case ───────────────────────────────────────────────────────────────────────────────────────────────────────────────


def _log_case(rec: Recorder, seed: str, case: int, worlds: list[tuple[str, dict[str, Any]]], tape: dict[str, Any] | None,
              offset: float, linear: frozenset[str], label: str) -> float:
    """Both worlds of one case from `offset` on `t`. Returns the case's duration (the longer world's last sample)."""
    width = max((len(doc["samples"]["q"][0]) for _, doc in worlds if _rows(doc)), default=0)
    names = [str(name) for name in (tape or {}).get("joint_names") or []]
    unnamed = width > 0 and len(names) != width
    if unnamed:
        names = [f"q{index}" for index in range(width)]
    scene = worlds[0][1].get("scene") or {}
    head = (f"case {seed}/{case:04d} · {scene.get('object_type', '?')} -> {scene.get('destination_bin', '?')} · "
            + " · ".join(f"{domain} {'PASS' if (doc.get('outcome') or {}).get('passed') else 'FAIL'}" for domain, doc in worlds)
            + (f" · {label}" if label else ""))
    phases = _phases(tape)
    steps: list[tuple[float, int, Callable[[], None]]] = []
    duration = 0.0
    for domain, doc in worlds:
        steps.append((0.0, 0, lambda domain=domain: rec.event(head, domain=domain)))
        if unnamed:
            steps.append((0.0, 0, lambda domain=domain: rec.event(
                f"the tape names {len((tape or {}).get('joint_names') or [])} joints, q has {width} columns: logged as q0..q{width - 1}",
                level="WARN", domain=domain)))
        for t, phase in phases:
            steps.append((t, 0, lambda phase=phase, domain=domain: rec.stage(phase, domain=domain)))
        duration = max(duration, _log_world(steps, rec, domain, doc, names, linear))
    steps.sort(key=lambda step: (step[0], step[1]))  # stable: equal times keep the order they were added in
    for t, _, action in steps:
        rec.set_time(offset + t)
        action()
    return duration


def _log_world(steps: list[tuple[float, int, Callable[[], None]]], rec: Recorder, domain: str, doc: dict[str, Any], names: list[str],
               linear: frozenset[str]) -> float:
    """Queue one world's samples, flags and events into `steps`. Returns its last sample's t."""
    samples = doc.get("samples") or {}
    times = [float(t) for t in samples.get("t") or []]
    q, qd, target = samples.get("q") or [], samples.get("qd") or [], samples.get("q_target") or []
    # WHY a target only when it differs: the kinematic world executes the tape, so its q_target IS its q (0.0 apart on every
    # case read); logging it again would double the file and draw one line twice.
    with_target = bool(target) and any(a != b for row, want in zip(q, target) for a, b in zip(row, want))
    for index, t in enumerate(times):
        steps.append((t, 1, lambda i=index: _log_sample(rec, domain, names, linear, q[i], qd[i] if i < len(qd) else None,
                                                        target[i] if with_target and i < len(target) else None)))
    # WHY latched from the first rejected contact: both worlds keep only the FIRST sample of each (kind, phase, robot body, scene
    # body) contact (bam_pick_worlds episode_log.ContactRecord), never when it ends, so a per-step lane cannot be rebuilt from the
    # file. "no collision" until the first rejected contact is exact; after it, the lane says the episode has collided.
    steps.append((0.0, 1, lambda: rec.flag("collision", False, domain=domain)))
    rejected = sorted(float(c["time_s"]) for c in doc.get("contacts") or [] if not c.get("accepted") and _finite(c.get("time_s")))
    if rejected:
        steps.append((rejected[0], 1, lambda: rec.flag("collision", True, domain=domain)))
    for contact in doc.get("contacts") or []:
        if not _finite(contact.get("time_s")):
            continue
        what = "collision" if not contact.get("accepted") else "contact (accepted)"
        text = (f"{what}: {contact.get('robot_body')} x {contact.get('scene_body')} ({contact.get('kind')}, "
                f"phase {contact.get('phase')})")
        steps.append((float(contact["time_s"]), 2, lambda text=text, accepted=bool(contact.get("accepted")): rec.event(
            text, level="INFO" if accepted else "WARN", domain=domain)))
    for event in doc.get("events") or []:
        if _finite(event.get("time_s")):
            text = f"{event.get('name')}" + (f": {event['detail']}" if event.get("detail") else "")
            steps.append((float(event["time_s"]), 2, lambda text=text: rec.event(text, domain=domain)))
    end = times[-1] if times else 0.0
    outcome = doc.get("outcome") or {}
    steps.append((end, 3, lambda: rec.event(_outcome_text(outcome, doc), level="INFO" if outcome.get("passed") else "ERROR",
                                            domain=domain)))
    return end


def _log_sample(rec: Recorder, domain: str, names: list[str], linear: frozenset[str], q: list[float], qd: list[float] | None,
                target: list[float] | None) -> None:
    angles, rates, wants, errors = {}, {}, {}, {}
    for index, joint in enumerate(names):
        value = q[index] if index < len(q) else None
        want = target[index] if target is not None and index < len(target) else None
        if _is_linear(joint, linear):
            rec.device(joint, linear_position=value, domain=domain)
            if want is not None:
                rec.device(joint, kind="target", linear_position=want, domain=domain)
        elif joint.startswith(SWITCH_PREFIXES):
            rec.device(joint, value=value, domain=domain)
        else:
            angles[joint] = value
            rates[joint] = qd[index] if qd is not None and index < len(qd) else None
            if want is not None:
                wants[joint] = want
                errors[joint] = None if value is None else want - value
    rec.joints(angles, velocities=rates, domain=domain)
    if wants:
        rec.joints(wants, kind="target", domain=domain)
        rec.joints(tracking_errors=errors, domain=domain)


def _outcome_text(outcome: dict[str, Any], doc: dict[str, Any]) -> str:
    wanted = (doc.get("scene") or {}).get("destination_bin")
    parts = [f"outcome {'PASS' if outcome.get('passed') else 'FAIL'}: placed {outcome.get('placed_bin')} (wanted {wanted})"]
    if outcome.get("failure_codes"):
        parts.append("failure codes " + ", ".join(map(str, outcome["failure_codes"])))
    if outcome.get("cause"):
        parts.append(str(outcome["cause"]))
    if outcome.get("warnings"):
        parts.append("warnings " + ", ".join(map(str, outcome["warnings"])))
    return "; ".join(parts)


def _phases(tape: dict[str, Any] | None) -> list[tuple[float, str]]:
    """(t, phase) at each change of the tape's phase: `start_grasp-closed_grasp-3` -> start_grasp, `lift_f2` -> lift,
    `carry_transit_joint_line` -> carry_transit, `start_joint_line_07` -> start."""
    phases: list[tuple[float, str]] = []
    for name, t in zip((tape or {}).get("waypoint_names") or [], (tape or {}).get("t_waypoint") or []):
        phase = re.sub(r"(_joint_line)?(_\d+|_f\d+)?$", "", str(name).split("-")[0])
        if not phases or phases[-1][1] != phase:
            phases.append((float(t), phase))
    return phases


# ── files ──────────────────────────────────────────────────────────────────────────────────────────────────────────────────


def _worlds(seed_dir: Path, case: int) -> Iterable[tuple[str, dict[str, Any]]]:
    for folder, domain in WORLDS:
        doc = _read(seed_dir / folder / f"case_{case:04d}.json")
        if doc is not None:
            yield domain, doc


def _read(path: Path) -> dict[str, Any] | None:
    try:
        doc = json.loads(path.read_text())
    except FileNotFoundError:
        return None
    except ValueError as error:  # a case being written while it is read: skip it, never the seed
        warnings.warn(f"pick_worlds: {path} is not JSON yet ({error}); skipped")
        return None
    return doc if isinstance(doc, dict) else None


def _rows(doc: dict[str, Any]) -> bool:
    return bool((doc.get("samples") or {}).get("q"))


def _linear_joints(run_dir: Path) -> frozenset[str]:
    """Prismatic joints of the run's own URDF (the first `seed*/model_cache/**/*.urdf`), empty when the run kept none."""
    for urdf in sorted(Path(run_dir).glob("seed*/model_cache/**/*.urdf")):
        try:
            root = ElementTree.parse(urdf).getroot()
        except (OSError, ElementTree.ParseError):
            continue
        return frozenset(joint.get("name", "") for joint in root.iter("joint") if joint.get("type") == "prismatic")
    return frozenset()


def _is_linear(joint: str, linear: frozenset[str]) -> bool:
    return joint in linear or joint in LINEAR_JOINTS or joint.endswith(LINEAR_SUFFIXES)


def _finite(value: Any) -> bool:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return False
    return number == number and abs(number) != float("inf")
