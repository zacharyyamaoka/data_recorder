# data_recorder — contract (frozen 2026-11-13)

A drop-in black box that records a robot's live streams, ROS-bag style, into **Rerun**, so the same
viewer shows the live robot, a replay of a fault, and a sim run. Read this before changing anything
that another process reads or writes. `tests/test_acceptance.py` pins it; builders never edit that file.

## Why it is shaped like this

- **Rerun is the viewer, never ours.** Zach, 2026-11-11: "a great stock viewer we should use and avoid
  reinventing the wheel". Rerun was picked for inspection in the Oct 24 bake-off. Viser stays the live 3D cockpit,
  and Rerun is replay and analysis. The pin is `rerun-sdk==0.40.0`, the same as robot_msgs and bam-trackio, because an
  `.rrd` needs a viewer at least as new as the SDK that wrote it.
- **Flight recorder, not a start/stop recorder.** DP-164, Zach: "You can only save data retrospectively
  if you have already recorded it!" A full-density ring buffer holds the last N seconds. A fault or a
  `dump` writes it to an `.rrd`, and a low-rate log runs always on.
- **Passive.** The recorder never opens the CAN bus. It never opens a camera that a run uses, and never commands
  anything. It reads what producers publish (files they already write, or fire-and-forget datagrams).
- **One schema, one adapter per producer.** Real, kinematic sim and MuJoCo runs log the same entity paths
  under their own `domain`, so they overlay in one plot per joint. Never a second schema.

## Entity schema `data-recorder/1`

Paths follow robot_msgs.viz.rerun's `/<field>/<column>/<name>` layout, so a recording overlays with
`robot_msgs` `.show()` / traj_compare dashboards. `<series>` is `<domain>` for measured values and
`<domain>.<kind>` for `target` / `command`. For example, `real`, `real.command`, `mujoco` and `kin.target`.
Every name segment goes through `robot_msgs.viz.rerun.path_part`.

| What | Entity path | Archetype |
|---|---|---|
| joint position / velocity / effort / current | `/positions/<joint>/<series>`, `/velocities/…`, `/efforts/…`, `/currents/…` | `Scalars` |
| a joint's tracking error (target − measured, rad) | `/tracking_errors/<joint>/<series>` | `Scalars` |
| a device's raw field (board angle, i_q, V, °C, fault code, mode) | `/devices/<device>/<field>/<series>` (`real` measured, `real.target` the reference, `real.command` what was sent) | `Scalars` |
| a named run or move metric (cost J, RMS error) | `/metrics/<name>/<domain>` | `Scalars` |
| a camera frame | `/devices/<camera>/image/<domain>` | `EncodedImage` (JPEG/PNG bytes) or `Image` (H×W×3 uint8 RGB) |
| a camera's recorded video | `/devices/<camera>/video/<domain>` | static `AssetVideo` plus one `VideoFrameReference` per frame at that frame's wall time |
| a camera's twin overlay (the twin blended over its frames) | `/devices/<camera>/overlay/<domain>` | `EncodedImage` (JPEG) per frame at that frame's wall time |
| a stage / state transition | `/stage/<domain>` | `StateChange(state=name)` |
| a per-step boolean (collision, contact, grasped) | `/flags/<name>/<domain>` | `StateChange(state=name or "no <name>")` |
| notes, warnings, faults | `/events/<domain>` | `TextLog` (fault → level ERROR) |
| a pose (tool, object) | `/world/<domain>/<name>` | `Transform3D` + axes |
| a sim's prismatic joint (rail, cartesian axis, gripper width; m) | `/devices/<joint>/linear_position_mm/<series>` | `Scalars` (mm) |
| a gripper's jaw gap (m) | `/devices/<device>/gap_mm/<series>` | `Scalars` (mm) |
| a component's state lane (arm, claw, camera, planner, loop) | `/lanes/<component>/<domain>` | `StateChange(state=name)` |
| a depth image (m) | `/devices/<camera>/depth/<domain>` | `DepthImage(meter=1)` |
| a camera's cloud / field of view, in base_link | `/devices/<camera>/points/<domain>`, `/devices/<camera>/frustum/<domain>` | `CoordinateFrame("base_link")` + `Points3D` / `LineStrips3D` |
| a grasp (parallel jaws + approach), in base_link | `/world/<domain>/<name>` | `CoordinateFrame("base_link")` + `LineStrips3D` |
| a markdown card (a cycle's outcome and why) | `/notes/<name>/<domain>` | `TextDocument` (markdown) |
| the robot (URDF) and its joints | `/robot` (geometry, `ViewCoordinates` z up), `/robot/joint_transforms/<joint>` | rerun.urdf's own archetypes |

The last seven rows were added 2026-12-01 (adds-only, for a pick loop: robot_dashboards' `pick_and_lift` layout reads them).

Added 2026-12-10 (adds-only): **a robot_models part's page** (`rec.part`, robot_models PEP 0007). `/parts/<part>/<source>/<field
path>[/<element>]/<domain>`, `<source>` one of `state`, `command`, `settings`: `Scalars` for numbers (in the display unit:
deg, deg/s, GiB, MiB/s, GHz, Mbit/s), `AnyValues` `text` / `flag` / `names` for the rest, `AnyValues` `missing` ("not
measured" / "not set") when the message holds None; `Image` / `DepthImage` / `Tensor` + `BarChart` for streams; a page's
markdown cards at `/parts/<part>/pages/<section>/<panel>/<domain>` (`TextDocument`). The rules: `data_recorder.contract_pages`.

A computer's own parts are parts (robot_models `interfaces.computer_parts`: CPU, MEMORY, GPU, FAN, DISK, NETWORK_INTERFACE,
2026-12-10): each is logged with its own `rec.part(name, contract, ...)` and is its own tab at `/parts/<its name>/`, never
nested under the computer's (COMPUTE holds only the machine: host, board, uptime, load average, clock, filesystems). An
array field's `<element>` is named by a same-length tuple of names on its message: the plural of its stem first
(`filesystem_used/<mount point>` by `filesystems`), then `name` (a servo's joints), else the index (`load_average/0..2`,
a CPU's `load/<core>`). A tuple of str (`filesystems`, a disk's `mountpoints`) is one `AnyValues` `names` entity.

Joints use URDF joint names (bam_fb_v2: `revolute_3` J1, `revolute_6` J2, `revolute_7` C1, wrist
`revolute_11/14/17`, claw `revolute_5`). Devices use rig names from the config (`can_17`, `overhead_d435`,
`obsbot`). Units are SI: rad, rad/s, N·m, A, V, °C. Degrees exist only on screen.

**Timelines:** `t` is a duration in seconds since the recording started, the same as robot_msgs' `t`. `wall` is a
timestamp (unix seconds) on live data. `step` is a sequence for sims that have one. Recording properties
carry `schema`, `domain`, `episode` and `source`. Application id: `data_recorder`.

## Library API (`from data_recorder import Recorder`)

```python
rec = Recorder(domain="real", episode=None, sinks=[...])      # live service builds this from a config
rec = Recorder.to_file("run.rrd", domain="mujoco", episode="pick-0007")   # offline adapter: one call
rec.set_time(t_s, step=None, wall=None)       # optional; default t = now - start, wall = now
rec.joints({"revolute_5": 0.31}, kind="measured", velocities=None, efforts=None, currents=None, tracking_errors=None)
rec.device("can_17", position=0.31, velocity=0.0, voltage=36.5, temp_c=31.0, fault=0, mode=10, i_q=0.2)
rec.device("can_17", kind="command", position=0.30)       # kind: "measured" | "target" | "command" -> real, real.target, real.command
rec.metric("J", 1.2)                                      # /metrics/J/<domain>
rec.joints({"revolute_11": 0.3}, domain="sim")            # one-call domain override: lands at /positions/revolute_11/sim
rec.stage("lift", domain="mujoco")                        # the same override on device / metric / stage / flag / event
rec.image("obsbot", jpeg_bytes_or_rgb_array)
rec.video("side_d435", "side.mp4", frame_walls)           # frame_walls[i] = unix wall time of the i-th frame (from the camera's CSV)
rec.video("three_quarter", "r.mp4", frame_times=ts, domain="mujoco")  # or on t (s): a sim's render, no wall clock
rec.stage("homing:touch")
rec.flag("collision", True)
rec.event("text", level="INFO")               # INFO | WARN | ERROR
rec.fault("can_17", code=33, message="")      # also logs the device's fault field and an ERROR event
rec.pose("tool", xyz=(x, y, z), quat_xyzw=(0, 0, 0, 1))
# added 2026-12-01 (adds-only): a pick loop's lanes, look and arm
rec.lane("arm", "descend")                    # /lanes/arm/<domain>; also claw / camera / planner / loop
rec.depth("overhead_d435", depth_m)           # H x W metres
rec.points("overhead_d435", xyz_base, rgb)    # N x 3 in base_link
rec.frustum("overhead_d435", fx, fy, cx, cy, width, height, T_base_camera)
rec.grasp("grasp", T_base_grasp, width_m)     # the jaws along the grasp's x, the approach along its z
rec.note("cycle", markdown)                   # /notes/cycle/<domain>
rec.arm(urdf_path); rec.arm_pose({"revolute_11": 0.3, ...})   # the URDF at /robot, posed at the pinned time
# added 2026-12-10 (adds-only, the `pages` extra): a robot_models part, laid out as its contract's page in a tab of the blueprint
rec.part("hinge", SERVO, state=servo.read(), command=command, settings=servo.settings())   # any message may be None
rec.close()                                   # also a context manager
```

- `set_time` with only `wall` sets `t = wall - (first wall seen)`; with neither, both come from the clock.
- `tracking_errors` is `target - measured` in rad, a measured-kind field: `rec.joints(tracking_errors={"revolute_11": 0.002})` lands at
  `/tracking_errors/revolute_11/real`. It is logged beside the target and measured positions, never computed by the recorder.
- `video` reads the in-video frame timestamps from the MP4 (`AssetVideo.read_frame_timestamps_nanos()`) and pairs them with
  `frame_walls` by index; a count mismatch pairs the overlap and logs a WARN event. The blueprint gets a 2D view per video camera.
- A device `fault` raises a trigger only for `kind="measured"`.
- `None` values are skipped, never logged as NaN. A non-finite number is skipped and counted.
- **A fault trigger fires on a rising edge**: `fault(...)` with a non-zero code, or `device(..., fault=k)`
  with `k != 0` where that device's previous fault was `0`/`None`. Listeners registered with
  `rec.on_trigger(callback)` get `callback(reason: str)`, for example `"fault can_17 code 33"`.

## Sinks

- `FileSink(path)` writes every record to one `.rrd`.
- `LiveSink(grpc_port=9877, web_port=9090, memory_limit="2GiB")` runs `serve_grpc` plus `serve_web_viewer(open_browser=False)`
  on 127.0.0.1. The viewer URL is `http://127.0.0.1:9090/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A9877%2Fproxy`.
  It never opens a browser or window.
- `RingSink(seconds=300)` holds full-density records whose `wall` is within `seconds` of the newest one.
  Static records (blueprint, properties) are kept apart and never evicted. `dump(path, reason)` writes
  the static records plus everything held, with the original timelines, to a new `.rrd` and returns the path.
- `LowRateSink(dir, rate_hz=2.0, image_rate_hz=0.2, rotate_s=3600, max_bytes=5 GiB)` is always on. It keeps
  at most `rate_hz` records per entity per second (`image_rate_hz` for images). `StateChange` and `TextLog` records are
  always kept. It rotates to a new file every `rotate_s`. When the directory passes `max_bytes`, it deletes the oldest of
  **its own** segment files (pattern `lowrate_*.rrd`) and nothing else. Its rows are **batched** (2026-12-08): the file
  gets one chunk per entity every `sinks.LOWRATE_FLUSH_S` seconds, not one per row (one per row made a segment 330-720 MB an
  hour). The cost: the file on disk trails the arm by up to that long, and a `kill -9` or power cut loses that tail (up to
  two ticks in a segment's first minute). `close()` and rotation write everything; the live view, the ring and its dumps are
  separate streams and are not batched.
- `LowRateRunSink(root, robot=, rig=, backend="real", rate_hz=2.0, image_every_s=60, rotate_s=3600)` (added 2026-12-07,
  adds-only; on when `[lowrate] mcap = true`) writes the same low tier as a **run/1.x low-tier run** (`run.json`
  `fidelity = {"tier": "low", "rate_hz": 2.0}`, `robot` = the rig), one run per `rotate_s` of record time, under the runs
  root. Thinning is per source entity, as `LowRateSink` (state changes and text lines always), with at most one camera
  frame per `image_every_s` per camera. Topics and schema names are the live Foxglove backend's (`FoxgloveTopics`, below), so
  one Foxglove layout reads the live robot and its history: `/servo/state` and `/servo/command` (`data_recorder/JointState`),
  `/devices/<device>` (`data_recorder/DeviceFields`), `/devices/<camera>/image/<domain>` (`foxglove.CompressedImage`, JSON
  with base64 `data`), `/events` (`data_recorder/Event`) and `/log` (`foxglove.Log`). `catalog.robot_of_run` puts it under the
  robot (`bam-arm` + backend `real`), so `hub.sync` uploads it first, as the device's continuous timeline. The `.rrd` log
  is unchanged beside it.
- `FoxgloveSink(host="127.0.0.1", port=8765, name=, remote_access=False)` (added 2026-12-07) serves the records as Foxglove
  channels over a WebSocket (and Remote Access with a device token). `FoxgloveTopics` is its record-to-topic mapping, shared with
  `LowRateRunSink`. A TextLog (coded event, fault) becomes BOTH a `data_recorder/Event` on `/events` (name = the text's
  leading dotted code, else `log`; fields `text`, `level`, `source`) and a `foxglove.Log` on `/log`, built by
  `runs.event_message` / `runs.log_message`, the very functions `run.event()` uses. If `port` is taken it serves on a free
  port; `status()` (the discovery doc's `foxglove` block) gives `url`, `port`, `requested_port`, `open`, `remote_access`.

## Offline adapters (files in, one `.rrd` out)

- `data-recorder import rack-run <json> [-o OUT] [--homed PATH]` (`data_recorder.adapters.rack_run.convert`): the Sim to Real Agent's
  rack-run evidence JSONs. Every `rows` list with `q` becomes `device("can_<id>", ...)` on the run's domain (`q_target` as
  `kind="command"`, `q_ref` as `kind="target"`); a board mapped to a URDF joint (the run's own `sign`/`zero_board_rad`/
  `joint_at_zero_rad`, else `bam-homed/1`) also logs `joints` and `tracking_errors`. Optional top-level `moves` with `t_wall_start`
  become the stage lane and `/metrics/J`; `joints/<joint>/sim_rows` (`sim_board_rows` in the board frame) land as domain `sim`.
- `data-recorder import pick-loop <dir> [-o OUT]` (`adapters.pick_loop.convert`): the PnP agent's full-arm twin run on domain `twin`,
  on plant time `t`: J2/C1 commanded and measured at revolute_6 / revolute_7, the wrist measured and target, one stage per move, one
  event per attempt outcome.
- `python -m data_recorder.replay <evidence.json> [--videos DIR] [--homed PATH] [--urdf PATH | --no-urdf] [-o OUT]`: rack_run plus
  each `<name>.mp4` with its `<name>.csv` (`frame_index,t_wall`) via `rec.video`, plus the bam_fb_v2 URDF under `/robot` animated by
  every mapped joint (`/robot/joint_transforms/<joint>`), with the "A->B review" blueprint.
  `--overlay <camera>` (off by default; `[overlay]` extra) adds `/devices/<camera>/overlay/<domain>`, that camera's device fields
  `anchor_reproj_px`, `anchor_shift_mm`, `oracle_reproj_px` per frame, and `<evidence stem>_overlay_<camera>.mp4` beside the evidence
  (`data_recorder.overlay`; `data-recorder overlay <json> --videos DIR [-o MP4]` writes only the MP4). `--overlay-anchor MODE` and
  `--overlay-mp4 PATH` pick the anchor's constraint and the MP4's name; below the marker check's bar the view title and a WARN event
  at t = 0 carry `EXPERIMENTAL (±N mm, ...)`. Added 2026-11-13 (Zach via the
  Sprint Agent): adds-only, no existing path changes.
  A homing run (a `joints/<joint>` entry with a `seek`, a `homed_t_wall` or a row with `homed: true`; `rack_run.RackRun.homing`)
  logs each such joint's child-link visual geometry at t = 0 on the timelines (not static: a static mesh shadows every temporal
  albedo in Rerun 0.40), its albedo `GHOST_RGBA` at t = 0 and its own colour at the moment the joint was homed: `homed_t_wall`, else
  the first `homed: true` row, else (`homed: true`) the last `seek*` row. A joint tried and never homed stays ghosted; a joint the run
  did not home keeps static, normal geometry. The five-bar's static blueprint ghost stays for joints with no rows in the run.
  Added 2026-11-13: adds-only.
- `data-recorder import pick-worlds <run dir> [-o DIR] [--seed N] [--case N]` (`adapters.pick_worlds.convert`): a bam_pick_worlds
  run, one `.rrd` per seed (`<run>_seed<N>.rrd`), cases back to back on `t` (`GAP_S` = 1 s apart), each case's kinematic and MuJoCo
  episode logs on domains `kin` and `mujoco` at the same `t`. Joints under the tape's `joint_names` (revolute in degrees; prismatic at
  `/devices/<joint>/linear_position_mm`), `q_target` as kind `target` where it differs from `q`, `/stage/<domain>` the tape's phase,
  `/flags/collision/<domain>` "no collision" at each case's start and "collision" at its first rejected contact, `/events/<domain>`
  the world's events, contacts and outcome. Recording property `domain` is `kin+mujoco`. A five-bar case without
  `scene.mount.hand == -1` (planned before bam_ws cf718545f) is labelled `mirror-image arm (pre left-hand fix)` in the file name,
  the recording name, the joint tabs and a WARN event at t = 0. Added 2026-11-13: adds-only.
  Video (unless `--no-video`): `/devices/overhead_d435/video/<domain>` and `/devices/three_quarter/video/<domain>`, one static
  `AssetVideo` per stream (the seed's cases in order) plus one `VideoFrameReference` per frame at the case's offset + the tape t of
  the log sample the frame shows (`Recorder.video(frame_times=...)`), rendered by `adapters/pick_worlds_render.py` under
  bam_pick_worlds' environment into `<out>/<name>_videos/` (`<camera>_<world>.mp4` + `.csv` `frame_index,case,t`, `render.json`).
  A stream whose frames are not all at its world's own sample times is not logged (ERROR event). Added 2026-11-13: adds-only.

- `data-recorder import repick <dir> [-o OUT] [--no-urdf] [--no-profile]` (`adapters.repick.convert`): a REAL five-bar repick /
  lift-drop session (`pick_loop_v1 --robot full_arm --mode repick`) on domain `real`, plant `t` plus `wall` (the first cycle's
  wall_start - plant_t_start_s). The 7 joints measured / commanded (`real`, `real.command`) and each cycle's plan
  (`real.target`, its legs placed on the executed moves) in URDF angles - J1 from j1.npz, J2 / C1 from the bench's Craig angles by
  pick_loop's offsets, W1-W3 by pick_loop.json `maps.wrist`, the claw by the homed map whose stamp is the session's; the boards'
  torque, temperature and the claw's gap on `can_12`..`can_17`; the lanes arm / claw / camera / planner / loop; `/stage` = the
  arm's move; each cycle's card (`/notes/cycle`) and outcome (`/events`); the look's JPEG and the hover's colour, depth and
  cloud (`overhead_d435`), the frustum and the plan's grasp; the arm at `/robot` at 10 Hz, the five-bar's passive hinges closed
  by bam_cad_descriptions' FullArm in its own venv (`adapters/bam_fb_v2_fk.py`, cached under ~/.cache/data-recorder/repick).
  Beside the `.rrd`, `profile.json`: pick_loop_agent's `outputs.profile` (`sppm-time-profile/1`) over the same lanes. Added
  2026-12-01: adds-only.

## `StreamSink(stream)` (added 2026-12-01)

Every record into a RecordingStream someone else owns, at that stream's current time (no set_time; blueprints dropped, the
stream left open). For a dashboard that draws its inputs through a Recorder into a recording whose caller sets `t`
(robot_dashboards' `pick_and_lift`).

## Service (`data-recorder run --config rigs/bam_arm.toml`)

Taps → `Recorder(domain=…, sinks=[LiveSink, RingSink, LowRateSink])` → discovery doc. On a trigger, the
service waits `after_s` (default 5 s) so the dump includes the aftermath, then dumps. Triggers in that window
coalesce into one dump. Dumps land in `<output.dir>/dumps/<YYYY-MM-DD>/dump_<HHMMSS>_<slug>.rrd`, and one JSON line
per dump is appended to `<output.dir>/dumps/index.jsonl` (`{"path", "reason", "wall", "seconds", "fault"}`; `fault` added
2026-12-07: true when a fault edge or a trigger rule asked, false for a manual / SIGUSR1 dump; older rows lack it and
`catalog.py` reads a reason starting "fault" as one).

**Triggers** (2026-12-07): a moteus fault rising edge, and every coded event (an `event` datagram with a `code`, below) that
matches a trigger rule (`data_recorder.triggers`). The rules are the rig TOML's `[[trigger]]` tables (`name`, `code` = an
fnmatch pattern, `min_level` = a number or "error"); with none, `triggers.DEFAULT_RULES`: any coded ERROR, `procedure.fail`,
`jtc.collision`, `bt.node_failure`. The dump's reason names the event: `"<rule name>: <code> <source>"`, e.g.
`"any coded error: observability.selftest selftest"`. A plain event line (no `code`) never triggers, whatever its level or text.
Every coded event is also logged into the ring and low-rate log as `[code] source: text (arg=value ...)` at its level, and
appended to `<output.dir>/events.jsonl` (`{"wall", "code", "level", "text", "source", "args"}`; past 64 MiB it rolls to
`events.1.jsonl`), which `catalog.events()` / `robot-view --find` list as moments.

### History lists each thing once (`catalog.py`, 2026-12-08)

The real arm has two recorders: the box's own (pulled into `/archive/datasets/bam_rig/minipc`) and the workstation's, whose
SSH tap relays what it reads off the box (source `box:<host>`). Both keep writing; the read side (`catalog.events()`,
`robot-view --find` / `--today`, the hub's event upload) removes the copies:

- **The box recorder's copy wins.** A relayed `arm.phase`, `session.start` or `session.end` is dropped when the box's own
  recorder logged the same one (`catalog.drop_relayed`; same phase text within `catalog.TWIN_WINDOW_S`, same session
  folder, or same session number). The box's row carries the level, the why, rc and attempts. A relay with no twin stays
  (the box recorder was down, or sampled past a short phase).
- **A pulled session folder is the one record of its own start and end**: a coded `session.start` / `session.end` that
  names the folder is dropped.
- **A box dump pair is listed once.** The box's dump and the ring the workstation kept for the same moment are two files
  of one event: `catalog.fold_box_dump_pairs` lists them as one entry (`<reason> (box ring + workstation ring)`, both
  files in `extra["files"]`) and `events()` gives one moment. `timeline()` still returns both items, because the viewer
  and the hub load each file.
- **Which dumps count as real faults** (`catalog.real_fault`, on each dump as `extra["real_fault"]`): `True` for a board's
  fault code or a coded event that is not on `catalog.NOT_A_FAULT_CODES` (a trip, any coded ERROR); `False` for a dump the
  recorder did not flag (an operator asked for it) or whose every cause is on that list (`arm.phase` = the arm stopped,
  `session.empty_streak_start`, `session.empty_streak`); `None` (unknown, shown as unknown) for a workstation copy whose
  `box.dump` event is gone. Only a real fault is an ERROR moment; `last_fault` prefers real ones, then unknown ones.

### Coded tree events from the mind feed (`mind_feed.py`, `mind_state.TreeSteps`, 2026-12-08)

`data-recorder-mind.service` reads the pick tree's rows off the box and sends each one to the loopback door as a coded
event, so `robot-view bam-arm --find` lists the steps of a real session under the same codes as the sim loop:

| code | when | level |
|---|---|---|
| `pick.step.left` | a leaf call returned, or a controller play ended (step, result, took_s, error) | INFO, WARN on fail |
| `pick.step.entered` | a controller play started. A leaf call has no "entered" row on the box, and none is invented | INFO |
| `pick.decision` | a grasp check (plan, point, grasp, result) | INFO, WARN on fail |
| `pick.loop.event` | a loop event with no leaf (e.g. a wrist trip retaken) | WARN |
| `pick.loop.stop`, `pick.loop.finished` | the loop stopped or finished (reason, picks) | INFO |
| `pick.tree.error` | the tree reported an error | WARN |

None of these fires a ring dump: a failed node is `pick.step.left` at WARN, never the stock `bt.node_failure` (on the real
arm every missed grasp fails a node; `mind_state.TreeSteps` has the measured count). The feed also draws each finished
move's tracking error in Rerun under `/tracking_errors/<max_mm|end_mm|j1_deg>/<move>/real`.

### Taps (inputs; each reads, none writes what it reads)

- `bam-joint-state`: polls `~/.local/state/bam_viewer/joints.json` (`bam-joint-state/1`, bam_live_viewer/docs/SEAM.md)
  at 50 Hz. For each board whose `stamp_utc` changed, it logs `device("can_<id>", position=board_rad, velocity=qd,
  voltage, temp_c, fault, mode)` at `wall = board stamp`. If `bam-homed/1` (`homed` path) has an entry for that CAN id with a
  zero, it also logs `joints({urdf_joint: sign*(board_rad - zero_board_rad) + joint_at_zero_rad}, velocities=sign*qd)`.
  A missing or invalid file is counted and skipped, never raised.
- `udp`: binds `<host>:<port>` (default `127.0.0.1:47800`) and receives wire `data-recorder-tap/1` (below). A rig can have
  several. **The door rule** (2026-12-08, `taps.UdpTap`, pinned by `tests/test_box_dump_door.py`):
  - a door on a loopback address takes every stream from any local sender, as before;
  - a door other machines can reach (`host` is not loopback, e.g. `0.0.0.0`) takes **coded events only** (an `event`
    datagram with a `code`). Joints, devices, faults, lanes, notes, audio, control and plain event lines are refused: nothing
    is logged, and the door's `refused` count goes up;
  - `allow = ["<ip>", ...]` lists the sender addresses a door listens to (IP addresses, not host names; empty or absent =
    any sender). A datagram from anyone else is refused before it is read (`refused` and `refused_sender`).
  - the discovery doc lists each door under `doors`: `host`, `port`, `coded_events_only`, `allow`, `datagrams`, `refused`,
    `refused_sender`, `dropped`.

  `rigs/bam_arm.toml` has two: `127.0.0.1:47800` (every local producer, the microphone bridge included) and the LAN door
  `0.0.0.0:47801` with `allow = ["192.168.1.67"]`, where the arm's mini PC sends one `box.dump` event per dump it writes.
  This is a tidy door, not authentication: a UDP source address can be forged by any host on the LAN, so a forged
  `box.dump` can still ask for a ring dump (rate limited by `[ring] min_interval_s`); any other forged coded event is written to `events.jsonl` like a real one, so it would show in history. Nothing else gets in.
- `jpeg-file`: polls a latest-frame file (`path`, written atomically by its producer). When its mtime changes it logs
  `image(camera, bytes)`.
- `box-joint-state` (box_tap.py, 2026-12-07): the arm's mini PC streams the same `bam-joint-state/1` document over ONE
  read-only SSH session (`host`, `ssh_port` 22222, `ssh_key`): a bash loop on the box's host OS at `nice -n 19 ionice -c3`
  reads the arm container's joints.json (`remote_joints`) at most `rate_hz` (default 10, max 20) times a second and prints it
  when it changed, plus the supervisor heartbeat (`remote_heartbeat`, 1 Hz) and the homed map (`remote_homed`, 0.1 Hz). It
  forks nothing in steady state, writes nothing, never touches the arm container (measured: 0.25 % of one box core, ~12 KB/s).
  Each document goes through the `bam-joint-state` parser above, so it lands on the SAME entity paths at the box's own
  `stamp_utc`. Lane `/lanes/box_link/real`: `live`, `joints stale` (no new sample for `stale_after_s`, default 3; nothing
  is repeated to fill a gap) or `link down`; a link silent for `link_timeout_s` (10) is killed and reconnected with backoff
  1 s -> 60 s. Heartbeat phase changes are coded events through the service's event path: `arm.phase` (args phase, session;
  also lane `/lanes/arm_phase/real`), `session.start` (not for the session it joined mid-way), `session.end` (session, rc,
  folder; WARN when rc != 0, never ERROR, so the stock rules do not dump on every failed session); `box.link_up` /
  `box.link_down`. The discovery doc names each fed device's `source` ("box cell-3lf70284 (ssh 192.168.1.67)") and lists
  the link under `links`; `data-recorder status` prints both. `enabled = false` turns it off in one line.

### Wire `data-recorder-tap/1` (producer → recorder, one JSON object per UDP datagram)

```json
{"v":1,"stream":"joints","wall":1763060000.12,"kind":"command","positions":{"revolute_5":0.1},"velocities":null,"efforts":null}
{"v":1,"stream":"device","wall":1763060000.12,"device":"can_17","fields":{"position":0.3,"i_q":0.2,"fault":0}}
{"v":1,"stream":"stage","wall":1763060000.12,"name":"homing:touch"}
{"v":1,"stream":"flag","wall":1763060000.12,"name":"collision","value":true}
{"v":1,"stream":"event","wall":1763060000.12,"text":"…","level":"WARN"}
{"v":1,"stream":"event","wall":1763060000.12,"text":"self test","level":"ERROR","code":"observability.selftest","source":"selftest","args":{"run":"7"}}
{"v":1,"stream":"fault","wall":1763060000.12,"device":"can_17","code":33,"message":"…"}
{"v":1,"stream":"device","wall":1763060000.12,"device":"can_17","kind":"command","fields":{"gap":0.018}}
{"v":1,"stream":"lane","wall":1763060000.12,"component":"arm","state":"descend"}
{"v":1,"stream":"note","wall":1763060000.12,"name":"cycle","markdown":"**Cycle 3 · missed** · dropped during the hold"}
{"v":1,"stream":"grasp","wall":1763060000.12,"name":"grasp","matrix":[[1,0,0,0.1],[0,1,0,0],[0,0,1,-0.6],[0,0,0,1]],"width":0.05}
{"v":1,"stream":"audio","wall":1763060000.12,"device":"obsbot_mic","sample_rate":48000,"channels":2,"sample_index":1920,"stream_id":"19b0c2","pcm_b64":"…"}
{"v":1,"stream":"control","op":"dump","reason":"manual"}
```

`device`'s optional `kind` and the `lane`, `note` and `grasp` streams were added 2026-12-01 (adds-only; `Publisher.device(kind=)`,
`.lane`, `.note`, `.grasp`). A producer sends this with `data_recorder.tap.Publisher(port=47800)`, which is stdlib only. Importing it never imports rerun. It
never raises, never blocks, and drops a datagram when nobody listens. A producer that would rather not depend on
data_recorder sends the same JSON with five lines of `socket`. Unknown `stream` values are counted and skipped.

A coded event (`code`, `source`, `args` on the `event` stream) was added 2026-12-07 (adds-only: a sender without `code` is
read as before). `code` is lowercase and dotted like robot_msgs `LogRecord.event` / like_keras `self.log.event`; `level` is
INFO | WARN | ERROR; `args` values are strings. From any script, without like_keras, one line:

```python
from data_recorder.tap import emit; emit("observability.selftest", "self test", level="ERROR", source="my_script", run=7)
```

(`Publisher.emit(code, text="", level="INFO", source="", **args)` is the same on a Publisher you keep; `level` also takes a
stdlib logging number.)

### Discovery doc for RobotDx (agreed with RobotDx Agent 2026-11-13)

`~/.cache/data-recorder/rerun.json`, written atomically every 2 s while the service runs:

```json
{"schema":"rerun-discovery/1","updated":1763060000.0,"viewer_url":"http://127.0.0.1:9090/?url=…","cell_url":"…",
 "start_cmd":"data-recorder run --config /home/bam/data_recorder/rigs/bam_arm.toml","rrd_dir":"…/dumps",
 "devices":[{"key":"moteus:FDA81D29/can:17","label":"claw (CAN 17)","entity_root":"/devices/can_17","url":"…","live":true,"last_t":1763060000.0}]}
```

`live` means a sample for that device arrived within 2 s, and `last_t` is the unix time of the last sample (null if none). `url` is opaque
to RobotDx. It is the device-focused link if the 0.40 web viewer supports one, else `cell_url`.

`recording_id` (added 2026-12-07, adds-only; `null` before the live sink is up, absent from a service started before it) is the live
recording's Rerun id. `robot-view` routes kept history (low-rate segments, dumps, runs) into that id, so the viewer shows history and the
live stream as ONE recording on the `wall` timeline. Without it, `robot-view` reads the id from the proxy's first message.

### CLI

- `data-recorder run --config <toml>` runs the service in the foreground (Ctrl-C to stop).
- `data-recorder dump [--reason TEXT] [--port 47800]` asks a running service to dump now (control datagram).
- `data-recorder status` prints the discovery doc's freshness, the devices, and the last dumps.

### Config (`rigs/<rig>.toml`)

```toml
domain = "real"
rig = "bam-arm"                       # the discovery doc's rig:<name>
[live]    enabled = true, grpc_port = 9877, web_port = 9090, memory_limit = "2GiB", backends = ["rerun"], foxglove_host = "127.0.0.1", foxglove_port = 8765, foxglove_remote_access = true
[ring]    seconds = 300, after_s = 5.0
[lowrate] enabled = true, rate_hz = 2.0, image_rate_hz = 0.2, rotate_s = 3600, max_bytes = 5368709120, mcap = false, mcap_root = "", mcap_robot = "", mcap_image_every_s = 60.0
[output]  dir = "/archive/datasets/bam_rig/recorder", discovery = "~/.cache/data-recorder/rerun.json"
[[tap]]   kind = "bam-joint-state", path = "~/.local/state/bam_viewer/joints.json", homed = "/archive/datasets/bam_rig/full_arm/homed/latest.json"
[[tap]]   kind = "udp", port = 47800
[[tap]]   kind = "udp", host = "0.0.0.0", port = 47801, allow = ["192.168.1.67"]   # a LAN door: coded events only (Taps, above)
[[tap]]   kind = "jpeg-file", camera = "obsbot", path = "~/.local/state/data-recorder/cameras/obsbot.jpg"
[[tap]]   kind = "box-joint-state", box = "cell-3lf70284", host = "192.168.1.67", ssh_port = 22222, ssh_key = "~/.ssh/id_ed25519_cell", rate_hz = 10.0, stale_after_s = 3.0, link_timeout_s = 10.0, enabled = true
[[device]] name = "can_17", key = "moteus:FDA81D29/can:17", label = "claw (CAN 17)"
[audio]   run = false, run_root = "", run_robot = "", rotate_s = 3600, level_rate_hz = 10.0
[control_cycle] late_factor = 1.25, min_ticks = 50, yellow_late_percent = 3.0, red_late_percent = 5.0, yellow_tick_p999_ms = 60.0, red_tick_p999_ms = 80.0, yellow_exchange_p99_ms = 10.0, red_exchange_p99_ms = 20.0
```

(Written one table per line here for brevity; the real file is normal multi-line TOML.) `~` expands. Every key
has the default shown; an unknown key is refused with its name (a typo should fail loudly).

`[live]` keys added 2026-12-07 (adds-only; a rig that says nothing keeps Rerun only):

| Key | Default | Meaning |
|---|---|---|
| `backends` | `["rerun"]` | Streaming backends of the one recorder front end: `"rerun"` (the web viewer above), `"foxglove"` (`FoxgloveSink`). Any other name is refused. |
| `foxglove_host` | `"127.0.0.1"` | Where the Foxglove WebSocket server binds. Loopback: the LAN never sees the live robot. |
| `foxglove_port` | `8765` | The port Foxglove's "Open connection > Foxglove WebSocket" prefills. Taken (a script's own server), the service takes a free port and the discovery doc says which. |
| `foxglove_remote_access` | `true` | Foxglove Remote Access through the SDK's gateway; starts only when a device token exists (`FOXGLOVE_DEVICE_TOKEN` or `~/.config/foxglove/device_token`, mode 600). |

`[lowrate]` keys added 2026-12-07 (adds-only): `mcap` (default `false`; `rigs/bam_arm.toml` sets `true`) adds
`LowRateRunSink`; `mcap_root` (`""` = the runs root, `$ROBOT_RUNS_ROOT` or `/archive/datasets/runs`); `mcap_robot` (`""` =
`rig`, the run.json `robot` the catalog maps to the device); `mcap_image_every_s` (60: at most one frame per camera per
minute, WHY: Foxglove Pro stores 1 TB in all).

## Remote files `data-recorder-remote/1` (added 2026-12-07, adds-only)

A recorder on another computer (the arm's mini PC) serves its output read-only over HTTP and the workstation pulls it
(`data_recorder.remote_pull`, stdlib only). Box: `python -m data_recorder.remote_pull serve --tree recorder=/recorder --port 8077
--ledger <dir>/served.jsonl`. Workstation: `data-recorder pull --url http://<box>:8077 --dest /archive/datasets/bam_rig/<box>`.

- `GET /manifest.json` → `{"schema", "host", "time", "trees": {tree: [{"path", "size", "mtime"}]}}`; a tree is `name=/root[:glob,glob][@Nh]`.
- `GET /files/<tree>/<path>` → bytes, `Range` honoured (206); dot-files, `*.part` and paths outside the root are 404.
- `GET /status.json` → per-tree file count, bytes and the root's free bytes, the served count, plus the box's own fields.
- When a response reaches EOF the server appends `{"tree", "path", "size", "mtime", "wall"}` to the ledger. A disk ring on the
  box deletes only files the ledger holds at their current size and mtime (never what has not been pulled).
- `pull` copies each new or changed `(size, mtime)` to `<dest>/<tree>/<path>` (`--root-tree recorder`: that tree straight into
  `<dest>/<path>`, so the archive reads like a local recorder folder: `dumps/index.jsonl`, `lowrate/`) through `<file>.part` (resumed by `Range`), keeps
  `<dest>/.pull_state.json`, excludes concurrent runs with a lock, and writes `<dest>/pull_status.json` (`ok`, `last_ok`, counts,
  errors) and `<dest>/remote_status.json`. Exit 0 ok, 1 some files failed, 2 the box did not answer.

## Control-cycle health `data-recorder/control-cycle/1` (added 2026-12-07, adds-only)

Is the real arm's 20 ms control loop being blocked? `data_recorder.control_cycle` (functional core numpy only; shell reads the
pulled session folder). Per pulled box session, from `board_timeline.npz` (`t_s` = each control tick, `exchange_s` = that tick's
CAN round trip through the fdcanusb) and pick_loop.json `exchange_budget.tick_ms` (else 20, said in `note`):

- `measure(tick_times_s, exchange_s, tick_ms)` → frozen `ControlCycle`: tick period p50/p99/p99.9/max, late ticks (period >
  `late_factor` x tick_ms) and their fraction of tick periods, the longest run of consecutive late ticks, exchange p50/p99/p99.9/max
  (ms), tick count. Under `min_ticks` ticks (or no timeline) it is `measured = false`: graded `unknown`, never green.
- `grade(cycle, gates)` → green / yellow / red per gate (`late_ticks` %, `tick_tail` p99.9 ms, `usb_round_trip` p99 ms) from the rig
  TOML's `[control_cycle]`, overall the worst; `sentence()` the one plain line.
- Trend: `<dest>/control_cycle.jsonl` (`/archive/datasets/bam_rig/minipc`), one row per session (`schema`, `session`, `start`, `end`,
  `recorded`, the record's fields), append-only and idempotent: `update(dest)` adds only finished sessions (board_timeline.npz +
  summary.json, or older than 2 h) not already in it. `box_pull` calls it after every pull; `python -m data_recorder.control_cycle`
  backfills (no events).
- Coded event `control.jitter` (one per session, from the run that appends its row, only for a session that ended in the last
  15 min; `wall` = the session's end): INFO green, WARN yellow or no data, ERROR red; args `session`, `verdict`, `ticks`,
  `late_percent`, `longest_late_run`, `tick_p999_ms`, `tick_max_ms`, `exchange_p99_ms`, `exchange_max_ms`. No trigger rule of its
  own; the rig's "any coded error" rule dumps the ring on a red one.
- `robot-view bam-arm --today`: a `Control loop` line over the day's sessions (late ticks pooled exactly; p99.9 and USB p99 the
  median session's; worst maxima) plus the worst non-green sessions. `--run <session>` and `--find` on it: that session's record per gate.

## Audio (added 2026-12-08, adds-only)

A microphone is a stream like any other: a producer sends its chunks to the UDP tap, and the recorder plays, stores and
measures them. Zach, 2026-12-08: "this should just be a standard stream via all our regular data recorder stuff".
`audio.py` holds the code and its WHY; `tests/test_audio.py` pins it; `scripts/audio_replay_proof.py` replays a real
recording of the cell through the whole path and reads it back.

- **Wire** (`"stream": "audio"`, above): `pcm_b64` is base64 of interleaved little-endian signed 16-bit samples; `wall` is
  the time of the chunk's **first** sample on the producer's clock; `sample_index` is that sample's count since the stream
  started and `stream_id` changes when the count restarts. Keep a chunk under 0.2 s (one datagram). `tap.Publisher.audio()`
  sends it. The first producer is the OBSBOT's microphone (bam_ws obsbot_ptz_camera: the `obsbot_microphone` dora node,
  relayed by `obsbot-net tap`), 40 ms chunks, device name `obsbot_mic`.
- **Library**: `recorder.audio(microphone, pcm, sample_rate=, channels=, sample_index=None, stream_id="")` inside
  `recorder.at(wall=<first sample>)`. `recorder.audio_stats()` gives, per microphone, chunks, frames and what the stream
  lost before it arrived (`gaps`, `dropped_frames`, `repeats`, `restarts`), counted from the sample indexes; a repeat is dropped.
- **Where the samples go**: only to sinks with `accepts_audio = True`. Never into an `.rrd`, the RAM ring or the low tier
  (Rerun plays no sound; 300 s of PCM in the ring is 58 MiB).
  - `FoxgloveSink`: `foxglove.RawAudio` (`pcm-s16`, protobuf, the SDK's channel) on `/devices/<microphone>/audio/<domain>`.
    The Audio panel of the generated layouts plays it live.
  - `AudioRunSink` (`[audio] run = true`): the same message as JSON (`data` base64, the real `foxglove.RawAudio` schema) in a
    **full-tier run/1.x run** named `audio <rig>`, `robot` = the rig, kind `dev`, one run per `rotate_s`, 60 s MCAP chunks.
    Its stamps are the producer's: MCAP `log_time` and the message's `timestamp` are the block's first sample.
    At most 250 chunks (10 s) wait in RAM; past that the **oldest** is dropped, counted (`stats`, discovery doc `audio.run`)
    and written as an `audio.dropped` WARN event with its `[start, end]`. `write()` never waits.
- **The level** (every sink, so Rerun, the ring, the low tier and plots have it): `level_rate_hz` windows a second, each
  stamped at its middle, as device scalars `/devices/<microphone>/<field>/<domain>` (Foxglove: topic `/devices/<microphone>`):
  `sound_dbfs` (RMS of the mono mix), `sound_peak_dbfs`, `band_20_300hz_dbfs`, `band_300_1000hz_dbfs`, `band_1_3khz_dbfs`,
  `band_3_8khz_dbfs`; dB re full scale, silence reads -120. A window never spans a gap.
- **Raw, not Opus** (measured on `rung1_squeeze10.wav`, 25 min of the cell, 48 kHz stereo): raw is 691 MB/h of samples,
  0.58 GB/h in the MCAP after its zstd (240 MB for 24.9 min; base64 costs a third, zstd takes it back); Opus at 64 kb/s
  would be 29 MB/h. Recording it costs ~90 CPU-seconds per hour of sound on the workstation (2.5 % of one core, the whole
  path from the gateway to the file). Raw was chosen because the analysis that
  started this (band levels, a stick-slip click against a 20 ms control tick) needs the exact samples, and raw adds no
  encoder dependency and no CPU where the microphone is. The bytes are handled by retention instead:
  - the audio run is kind `dev`, full tier: the storage monitor retires it like any other dev run (its policy today: 14
    days by age, so at most ~195 GB on `/archive` if the microphone ran 24 h a day);
  - `hub.plan_uploads` rule 2b: a chunk with raw audio goes to Foxglove only from a kept run or within `pad_s` of a WARN,
    an ERROR or a dump, never for routine `pick.*` / `session.*` events (that would be ~0.6 GB for every hour picked);
  - to keep a stretch of sound, keep its run (`data-recorder runs --keep <run_id>`).
  If sound for the whole timeline on the hub is wanted later, the place is a `CompressedAudio` (Opus) copy in the low tier;
  it is not built.
- **Loss is counted, never hidden**: nothing on the path waits. The producer's ring (2 s), the tap's queue and the audio
  run's ring (10 s) each drop their **oldest** and count it; every loss also shows as a sample-index gap in `audio_stats()`
  (the discovery doc's `audio`) or as an `audio.dropped` event, and Foxglove's Audio panel shows the hole.
- **The UDP tap queues what it receives** (2026-12-08, all streams): one thread only takes datagrams off the socket, a
  second logs them; between them at most `UdpTap.QUEUE_BYTES` (2 MiB: ~190 audio chunks, 7.6 s) wait, the oldest dropped
  past that and counted in the tap's `stats["dropped"]`. WHY: the kernel's socket buffer is capped by `net.core.rmem_max`
  (212992 bytes on the workstation: ~20 audio datagrams) and drops the newest, silently, whenever logging is slow.

`[audio]` keys: `run` (default `false`; `rigs/bam_arm.toml` sets `true`), `run_root` (`""` = the runs root), `run_robot`
(`""` = `rig`), `rotate_s` (3600), `level_rate_hz` (10; 0 = no level scalars).
