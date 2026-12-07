# data_recorder

A drop-in flight recorder for robot streams, logged into **Rerun**, so one stock viewer shows the live robot, a replay of a
fault, and a sim run. It is passive: it reads files producers already write and datagrams they fire and forget, and never
opens the CAN bus or a camera. Read [docs/CONTRACT.md](docs/CONTRACT.md) before changing anything another process reads or writes.

- **Live**: Rerun's web viewer at `http://127.0.0.1:9090/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A9877%2Fproxy`.
- **Ring**: the last 300 s at full density, in memory. A fault (rising edge) or `dump` writes it, plus 5 s of aftermath, to
  `<output.dir>/dumps/<date>/dump_<HHMMSS>_<reason>.rrd` and one line to `dumps/index.jsonl`.
- **Low-rate log**: always on, 2 Hz per entity (0.2 Hz images), rotated hourly, capped at 5 GiB of its own `lowrate_*.rrd` files.
- **One schema** (`data-recorder/1`): real, kinematic sim and MuJoCo runs log the same entity paths under their own `domain`, so
  they overlay in one plot per joint. Entity names go through `robot_msgs.viz.rerun.path_part`.

## Start it

```bash
/home/bam/data_recorder/.venv/bin/data-recorder run --config /home/bam/data_recorder/rigs/bam_arm.toml
```

(First time: `uv sync --extra test` in this directory.) Ctrl-C stops it; a pending dump is written first.
`data-recorder status` shows the discovery doc (`~/.cache/data-recorder/rerun.json`, read by RobotDx), the devices and the last dumps.

## Send it data (stdlib only)

`data_recorder.tap.Publisher` never raises, never blocks, drops when nobody listens, and never imports rerun:

```python
from data_recorder.tap import Publisher

publisher = Publisher()                                    # 127.0.0.1:47800
publisher.joints({"revolute_5": 0.31}, kind="command")     # series real.command
publisher.device("can_17", position=0.31, i_q=0.2, fault=0)
publisher.stage("homing:touch")
```

A producer that would rather not depend on this package sends the same JSON itself:

```python
import json, socket, time
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
msg = {"v": 1, "stream": "device", "wall": time.time(), "device": "can_17", "fields": {"position": 0.3, "fault": 0}}
sock.sendto(json.dumps(msg).encode(), ("127.0.0.1", 47800))
```

A coded event from any script (no like_keras): the running service dumps its 300 s ring when it matches a trigger rule
(any coded ERROR, `procedure.fail`, `jtc.collision`, `bt.node_failure`; rig TOML `[[trigger]]` tables replace them), and
`robot-view bam-arm --find` lists it as a moment:

```python
from data_recorder.tap import emit; emit("observability.selftest", "self test", level="ERROR", source="my_script", run=7)
```

The other streams (`joints`, `stage`, `flag`, `event`, `fault`, `control`) are listed in the contract.

## See a robot: live and its whole history, one timeline (`robot-view`)

```bash
/home/bam/.local/bin/robot-view bam-arm
```

Opens Rerun with the robot live (the recorder's stream) AND its kept history under it, in ONE recording on the `wall` timeline:
scroll left into history, the cursor's right end is live. `robot-view` alone lists the robots the catalog knows.

- `--at "2026-12-04 13:45"` (or `"2h ago"`), `--run <run id or part>`, `--last-fault`, `--between T0 T1`; `--span 30m` sets the window;
  `--no-live` leaves the live stream out; `--find` prints what the window holds (items and moments) and opens nothing.
- **Find** (`data_recorder/catalog.py`, stdlib): one index over every robot source: each recorder's `dumps/index.jsonl` and
  `lowrate/lowrate_<UTC>.rrd`, its live proxy (discovery doc), and run/1.x folders whose run.json names the robot. One robot id (`bam-arm`)
  covers the workstation recorder (to Dec 4), the mini PC recorder's pulls (`/archive/datasets/bam_rig/minipc`) and real script runs;
  sim runs are listed as `sim:<robot>`. `catalog.robots()`, `timeline(robot, t0, t1)`, `events(...)`, `last_fault(robot)`.
- **The real arm, live, from its mini PC** (`box_tap.py`, rig tap `box-joint-state`, on by default): the workstation recorder holds
  ONE read-only SSH session to `cell-3lf70284` and streams the arm's joints.json (10 Hz cap, nice 19 + idle I/O on the box, ~0.25 % of
  one box core) onto the same entity paths the local CAN taps used, so live lines up with the Dec 3/4 history. `data-recorder status`
  says `via box cell-3lf70284` per board and prints the link (`live` / `joints stale` / `link down`). Arm phases arrive as coded events
  `arm.phase`, `session.start`, `session.end`. Off: `enabled = false` in that tap's table.
- **How the one timeline works** (`data_recorder/robot_view.py` says why each step): the window's files have their blueprint and
  per-file `t` stripped, then `rerun rrd route --recording-id <the live recording's id>` and `rrd merge` make them one store, which the
  viewer reads on stdin while it also connects to the live proxy. Same recording id = Rerun merges them. Then the view's layout (the
  recorder's cell layout + a `run` tab, plots that follow the cursor) is made active and the cursor is put on the moment.
- A busy low-rate hour (~400 MB, mostly camera frames) streams into the viewer at ~30 s of data per second; the hour nearest the
  cursor is loaded first. Long idle segments are cut into hours once and cached under `~/.cache/robot-view/clean` (12 GiB cap).

## Record a run (run/1.1: one folder per run)

Every run — real, sim, a script, a calibration — goes through one door. It picks the id, the folder, the shards, the git sha
and the host, and writes `run.json` at open and close. Contract: [docs/RUN_FOLDER.md](docs/RUN_FOLDER.md).

```python
from data_recorder.runs import record

with record("real-play sine_07", kind="dev", deployment="pendulum_can11", backend="real", tags={"target": "sine_07"}) as run:
    run.log("/joints/revolute_5", {"position": 0.31}, t=0.01)   # dict, robot_msgs value or numpy array -> JSON in MCAP
    run.attach("rigs/bam_arm.toml")
```

It lands in `/archive/datasets/runs/<date>/<run_id>/` (`$ROBOT_RUNS_ROOT` to change). `kind` (dev, fault, evidence,
calibration, sim) and `keep` decide retention and upload, never the folder. List and pin from the shell:

```bash
/home/bam/data_recorder/.venv/bin/data-recorder runs
```

`data-recorder runs --keep <run_id>` pins one; `--tag`, `--set-kind` and `--json` too. Foxglove opens every `run.NNNN.mcap` as is.

**Chunks, events, any window (run/1.1, [PEP 0001](docs/peps/0001-run-1.1-time-chunks-and-events.md)).** Log everything
continuously; the MCAP is cut into 60 s chunks of log time (`run.0001.mcap …`, aligned to whole minutes on the epoch
clock). Mark what happened with `run.event()`; read any window back stitched across chunks and runs, crashed runs included:

```python
import time
from data_recorder import runs

with runs.record("pick cell", kind="dev") as run:
    run.log("/joints/q", {"position": [0.1, 0.2]})                    # t defaults to epoch wall time
    run.event("grasp", outcome="fail", object="bottle", force_n=3.2)  # in the MCAP (/events) and in events.jsonl

runs.events("grasp", where={"outcome": "fail"})                        # every failed grasp, from the sidecars only
runs.query("grasp", where={"outcome": "fail"}, pad_s=2)               # one Clip per failed grasp, ± 2 s of messages
runs.load(window=(time.time() - 60, time.time()), topics=["/joints/q"])  # Messages in t order, any window, any runs
```

`record(fidelity=Fidelity(rate_hz=2.0, image_rate_hz=0.2))` makes a low-tier run (each topic thinned to 2 Hz, events
kept); `load(fidelity="best")` reads full-tier runs and fills from low-tier ones only where no full-tier run covers.
A window that is not all here is never an empty success: `runs.gaps(window)` names each hole (`missing`, `retired`,
`offsite`, `unrecorded`), `load()` warns with a `GapWarning` (or `on_gap="raise"`), and every `Clip` carries its `gaps`.

**Live while it records.** The same `run.log()` also streams to a viewer (`data_recorder/live.py`): by default (`live="auto"`)
into the running data-recorder's web viewer, as its own recording named after the run; nothing happens if the service is down.
`live="rerun"` starts a loopback viewer if the service is down, `"spawn"` opens Rerun's window, `"foxglove"` serves
`ws://127.0.0.1:8765` (extra `foxglove`). `ROBOT_RUNS_LIVE=off` (or a mode list) sets it for every script. A live view never
blocks or fails the run: each sink runs on its own thread behind a bounded queue that drops the oldest, and the MCAP keeps everything.

```bash
/home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/scripts/live_run_demo.py --live spawn
```

## A sim writes the same schema

```python
from data_recorder import Recorder

with Recorder.to_file("run.rrd", domain="mujoco", episode="pick-0007") as rec:
    for step in range(100):
        rec.set_time(step * 0.01, step=step)
        rec.joints({"revolute_5": 0.01 * step})
        rec.flag("collision", False)
    rec.stage("grasp")
```

Open it with `data-recorder view run.rrd`, next to a real dump.

## Replays from files

Producers' own files become one `.rrd` with the same schema, so a rack run, a twin run and a live dump open in the same viewer
(`/home/bam/data_recorder/.venv/bin/data-recorder view <file.rrd>`).

```bash
/home/bam/data_recorder/.venv/bin/data-recorder import rack-run /archive/datasets/bam_rig/rack_2026-11-13/wrist_home_v1/wrist_home_v1_182448.json -o /tmp/wrist_home.rrd
```

```bash
/home/bam/data_recorder/.venv/bin/data-recorder import pick-loop /archive/datasets/bam_rig/rack_2026-11-10/fivebar_real/pick_loop_full_arm_twin_1113_5983a8220_173543 -o /tmp/pick_loop.rrd
```

```bash
/home/bam/data_recorder/.venv/bin/data-recorder import repick /archive/datasets/bam_rig/rack_2026-11-10/fivebar_real/pick_loop_full_arm_repick_real_222549
```

```bash
/home/bam/data_recorder/.venv/bin/python -m data_recorder.replay /archive/datasets/bam_rig/rack_2026-11-13/wrist_home_v1/wrist_home_v1_182448.json --videos /path/to/videos -o /tmp/wrist_ab.rrd
```

```bash
/home/bam/data_recorder/.venv/bin/data-recorder import pick-worlds /home/bam/bam_ws/reports/media/pick-worlds-2026-11-13/Robot3.FiveBar_CrabClaw-Obj0.Rectangles-Belt0.Static-lefthand -o /tmp/pick_worlds --seed 20260731
```

- **`import rack-run`** reads claw_jog / wrist_home_v1 / wrist_bringup / wrist_burnin / wrist_ab evidence JSONs: every `rows` list with
  `q`, per board (`/devices/can_<id>/...`), plus the URDF joints (measured, target, command, tracking error) when the run's own
  `sign`/`zero_board_rad` or the `bam-homed/1` file (`--homed`) maps the board. A run with no `t_wall` gets its wall times from the file's
  mtime (the module docstring says how), so copy such a file with its mtime. Optional `moves` (with `t_wall_start`) become the stage
  lane and `/metrics/J`; `joints/<joint>/sim_rows` land as domain `sim` beside the real series.
- **`import repick`** reads a REAL five-bar repick / lift-drop session folder on the `real` domain: every joint measured,
  commanded and planned, the boards, one state lane per component (arm, claw, camera, planner, loop), each cycle's card and
  outcome, the look and hover frames with depth and cloud, the grasp, and the arm in 3D; `profile.json` beside it
  (pick_loop_agent's `sppm-time-profile/1`). robot_dashboards' `pick_and_lift` is its layout
  (`python -m robot_dashboards.repick_runs <dir>`). A 26 min session: ~2 min, ~200 MB (the arm's CAD meshes ~50 MB of it).
- **`import pick-loop`** reads a full-arm twin run directory on the `twin` domain (plant seconds, no wall).
- **`import pick-worlds`** reads a bam_pick_worlds run (`seed<N>/{kinematic,mujoco,trajectories}/case_NNNN.json`) and writes **one
  `.rrd` per seed** (`<run>_seed<N>.rrd` in `-o`, default the run dir; `--seed` / `--case` pick a subset). Its cases sit back to back
  on `t`, 1 s apart, and each case's two worlds share that `t`: domain `kin` and `mujoco`, so one plot per joint overlays kin, mujoco
  and mujoco.target. Joints keep the run's own URDF names (`joint_names` of the tape); prismatic ones (rail, cartesian x/y/z, gripper
  width) are millimetres under `/devices/<joint>/linear_position_mm`, never degrees. The stage lane is the tape's phase; the
  `collision` lane is "no collision" until the case's first rejected contact (the files keep only each contact's first sample, so
  it stays "collision" after it); the events are each world's own, every contact, and the outcome. A five-bar run from before the
  left-hand fix (no `scene.mount.hand` in its case files) models the **mirror-image arm**: its file, recording name, joint tabs and
  events say `mirror-image arm (pre left-hand fix)`. A seed of 32 five-bar cases took 101 s and wrote 100 MB (Belt0.Static-lefthand seed 20260731, 2026-11-13, host loaded).
  **Video**: each world of each case is rendered first (MuJoCo offscreen, `MUJOCO_GL=egl`) by bam_pick_worlds' own renderer, in its
  own environment (`adapters/pick_worlds_render.py` drives `failures._load_episode`, `render.CellRenderer` and `pose_from_log`;
  the kinematic world is drawn in the same cell from its log, as bam_pick_worlds' hero clips draw it), from two fixed cameras:
  `overhead_d435` (the D435's field of view and tilt over the pick; not its calibrated position, which has no map into the
  sim cell) and `three_quarter`. Four H.264 streams land at `/devices/<camera>/video/{kin,mujoco}` on the lanes' `t`, shown on top
  of the layout, each frame checked to be one of its world's own samples. The render goes to `<out>/<name>_videos/` and is reused
  when it covers the same cases; `--no-video` skips it.
- **`python -m data_recorder.replay`** is the A->B review: `rack_run` + every `<name>.mp4` in `--videos` with its
  `<name>.csv` (`frame_index,t_wall`) + the bam_fb_v2 URDF animated at every row (`--urdf PATH` to pick another, `--no-urdf` to skip;
  the URDF is found through the description registry's record; its CAD meshes make the `.rrd` about 40 MB). Output defaults to the
  evidence path with `.rrd`. Opening it is the command it prints. A homing run (wrist_home_v1, and any run whose `joints/<joint>`
  entries carry a `seek` or a `homed_t_wall`) draws each homed joint's child link ghosted until that joint is homed (the end of its
  seek), then in its own colour; a joint the run never homed stays ghosted, one homed before the run (the claw) is drawn normal.
- **`--overlay side_d435`** (off by default; `uv sync --extra overlay`) blends the twin's wrist and claw at ~50 % over that camera's
  frames, only where the robot is: `/devices/side_d435/overlay/real` beside the raw video, the view "side_d435 · twin overlay (anchored
  on L2 strip)", and `<stem>_overlay_side_d435.mp4` beside the evidence (`--overlay-mp4` to name it). The camera pose comes from L2's
  ChArUco strip (#8-19) with its roll tied to the planar five-bar through the L1 strip (#0-7), starting from the 2026-11-10 camera
  prior (`--overlay-anchor`, default `mechanism+camera`; `overlay.ANCHOR_MODES` says what each mode trusts). Each frame's anchor fit
  and the independent check on the claw's marker #20 are plotted under the `twin overlay` tab; an overlay whose check misses the bar
  is titled `EXPERIMENTAL (±N mm, ...)` with a WARN event at t = 0. `data-recorder overlay <json> --videos <dir> [-o OUT.mp4]` writes only the MP4. `data_recorder/overlay.py`
  says how; `tests/test_overlay.py` holds the check's limits.

```bash
/home/bam/data_recorder/.venv/bin/python -m data_recorder.replay /archive/datasets/bam_rig/rack_2026-11-13/wrist_ab/wrist_ab_194839/wrist_ab.json --videos /archive/datasets/bam_rig/rack_2026-11-13/wrist_ab/wrist_ab_194839/videos --hide-camera overhead_d435 --overlay side_d435
```

- **`python -m data_recorder.pointcloud`** (the `[overlay]` extra) checks a camera pose against the arm in 3D: each saved RGBD frame
  (bam-hand-eye-capture/1: colour + depth aligned to it) back-projected into base_link through `bam-camera-pose/1`, against the
  URDF's forearm / wrist / claw meshes at that frame's joints (`--joints`, written by `scripts/hand_eye_capture_joints.py` under
  bam_rack_twin's environment with the hand-eye fit's own board -> URDF map). Per frame: point-to-mesh, line of sight and the
  translation that puts each part on the cloud (`--report`), and an `.rrd` with the cloud at `/devices/overhead_d435/points/real`
  over the arm (its eye icon toggles it). `tests/test_pointcloud.py` holds the synthetic oracle and the bars.

```bash
/home/bam/data_recorder/.venv/bin/python -m data_recorder.pointcloud /archive/datasets/bam_rig/calibration/hand_eye/run_021955/captures/h02.json --joints /home/bam/data_recorder/tests/data/hand_eye_1114_joints.json -o /tmp/hand_eye_cloud.rrd
```

- **`data-recorder handeye-view <run dir> [...]`** is the hand-eye check to look at: per saved capture (one step of the `capture`
  timeline), the overhead D435's frame with the FK robot as a translucent ghost and every arm marker found (green) vs predicted
  (magenta); beside it the same robot in 3D with the RGBD cloud in base_link; and the numbers as text (marker px / mm, each flagged in
  the fit or independent, ghost outline -> image edge px, cloud -> surface mm). Each layer's eye icon toggles it. `--pose` picks the
  pose file; its joints file must carry that pose's joint offsets (refused otherwise), so a new pose is a second `.rrd` to open beside
  the first. `data_recorder/handeye_view.py` says what each number measures.

```bash
/home/bam/data_recorder/.venv/bin/data-recorder handeye-view /archive/datasets/bam_rig/calibration/hand_eye/run_021220 /archive/datasets/bam_rig/calibration/hand_eye/run_021955 /archive/datasets/bam_rig/calibration/hand_eye/run_034036 --joints /home/bam/data_recorder/tests/data/hand_eye_1114_joints.json -o /tmp/handeye_view.rrd
```

## Dump now

```bash
/home/bam/data_recorder/.venv/bin/data-recorder dump --reason "look here"
```

It sends a control datagram (port 47800 by default; `--port` to change). From a shell on the recorder's machine, `kill -USR1 <pid>` does the same.

## Opening the native viewer

Always through `data-recorder view` (live, no files) or `data-recorder view <file.rrd> ...`, never a bare `rerun ...`. The native
viewer starts its own gRPC server: bare, it binds `0.0.0.0` (on the LAN), and without `--connect` it takes port 9876, the live
recorder's port. The wrapper passes `--bind 127.0.0.1 --port auto` (`src/data_recorder/viewer.py`; `tests/test_viewer.py` runs the
real viewer on an invisible display and checks where it listens).

## Known limitations

- **Loopback only, by owning the server.** Rerun 0.40's SDK `serve_grpc` / `serve_web_viewer` take no bind address and listen on
  `0.0.0.0`, so the live sink runs the stock CLI instead (`rerun --serve-web --bind 127.0.0.1`) as a child that dies with the
  recorder, and the SDK connects to it. `tests/test_units.py::test_live_sink_listens_on_loopback_only` pins it. The UDP tap binds
  `127.0.0.1` too.
- The discovery doc's per-device `url` is the cell url: 0.40's web viewer has no stable link that selects an entity.
- `[[device]] key = "moteus:UNKNOWN/can:<id>"` in `rigs/bam_arm.toml` are placeholders until the fdcanusb serials are filled in.

## Tests

```bash
/home/bam/data_recorder/.venv/bin/python -m pytest -q
```

`tests/test_acceptance.py` and `tests/rrd_oracle.py` are frozen (they read every `.rrd` with Rerun's own `rerun rrd print`); add your own tests in other files.
