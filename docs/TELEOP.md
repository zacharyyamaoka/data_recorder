# Teleop: one live door, many viewers, commands back

Zach, 2026-12-07 ("# Teleoperation"): "it is just data and then you can have different viewers, whether that is foxglove,
rerun, viser, a customer's web dashboard, a phone ... It would be nice if multiple things can connect to the robot live at the
same time". Teleop levels: start/stop the robot; control its end effector; move the camera around.

## The shape

```
            robot side (one process)                                   clients (any number, at once)
 ┌──────────────────────────────────────────────┐
 │ runs.record(...) / Recorder                  │ ── Rerun gRPC ──────▶ Rerun web viewer (watch only)
 │   live sinks: Rerun, Foxglove WebSocket      │
 │   Foxglove server: every topic, to every     │ ◀─ Foxglove WS ─────▶ Foxglove app (watch; Publish panel = command)
 │   client; client publish ON only where a     │ ◀─ Foxglove WS ─────▶ Viser (examples/teleop_viser.py, via attach)
 │   command path exists                        │ ◀─ Foxglove WS ─────▶ a script, a dashboard, a phone (attach.py)
 │ teleop.Arbiter on /teleop/command            │
 └──────────────────────────────────────────────┘
```

* **The Foxglove WebSocket protocol is the one live door, both directions.** The recorder's Foxglove server already serves
  any number of clients. Rerun stays a watch-only backend. Everything else attaches as a plain protocol client:
  `data_recorder.attach.Attach` (websocket-client, or the `websockets` package's sync client; nothing else).
* **Commands are opt in per server.** `FoxgloveSink(..., on_client_message=callback)` and
  `live.FoxgloveLive(..., on_client_message=callback)` turn on the protocol's `clientPublish` capability (JSON only) and hand
  each client message to `callback(topic, message, client_id)`. The default is off: the always-on `data-recorder.service`
  (the REAL arm) runs without it, so it has **no command path** and every attach to it is view only.
* **The real arm is view only.** Commands are proven on the simulated bam_fb_v2 (`examples/teleop_sim.py`), on its own ports.

## Launch (each one line)

The simulated arm AND Viser with its Teleop panel, together (prints the sim's Rerun URL and the Viser URL; Ctrl-C stops both):

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/bam_ws/src/dev/bam_live_viewer --no-sync python /home/bam/data_recorder/examples/teleop_viser.py --start-sim
```

The simulated arm alone, with its own Rerun and Foxglove doors (prints both URLs):

```bash
/home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/examples/teleop_sim.py
```

Viser on that sim, with the Teleop panel (put the sim's printed `ws://` URL in place of `ws://127.0.0.1:PORT`):

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/bam_ws/src/dev/bam_live_viewer --no-sync python /home/bam/data_recorder/examples/teleop_viser.py --url ws://127.0.0.1:PORT
```

Viser on the REAL arm through the always-on recorder, view only (Rerun at http://127.0.0.1:9090 and Foxglove on
ws://127.0.0.1:8765 keep running unchanged beside it):

```bash
env -u VIRTUAL_ENV uv run --directory /home/bam/bam_ws/src/dev/bam_live_viewer --no-sync python /home/bam/data_recorder/examples/teleop_viser.py --url ws://127.0.0.1:8765 --view-only --camera
```

The whole proof (sim, then real), recorded into `reports/media/teleop-three-viewers-2026-12-07/`:

```bash
/home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/scripts/teleop_proof.py sim --seconds 80
```

```bash
/home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/scripts/teleop_proof.py real --seconds 60
```

The sim's Rerun view carries the joint angles in degrees, the arbiter's state and the events; the rad copies, efforts and
the plant's command go to the run's MCAP and Foxglove only (`examples/teleop_sim.py` RERUN_KEEP: every JSON leaf is its own
Rerun entity, and at 50 Hz the full set crashed the Rerun web viewer's tab after ~5 min).

Proof captures run Chrome on a private Xvfb display (never on screen): the Rerun 0.40 web viewer does not render under
`--headless` Chrome (WebGPU panics, SwiftShader WebGL never finishes a frame). The always-on service's 9090 web viewer
crashed its Chrome tab ("Aw, Snap! 9") on that software GL with its full live buffer; the real arm's Rerun capture uses
the native viewer on Xvfb instead (`docs/capture_live_tabs.py`).

## Attaching from code

```python
from data_recorder.attach import Attach

with Attach("ws://127.0.0.1:8765", name="dashboard") as robot:
    robot.subscribe("/servo/state")
    for message in robot.messages(timeout_s=5):
        print(message.topic, message.data["position_deg"])
```

`Attach` lists channels, subscribes by topic, yields decoded JSON (`message.data`; `message.raw` for other encodings),
advertises client channels and publishes JSON. It reconnects with backoff and re-subscribes / re-advertises by topic after a
server restart; it never replays or invents what was missed. Wire facts it relies on (checked against foxglove-sdk 0.31 in
`tests/test_attach.py`): subprotocol `foxglove.sdk.v1` (offer `foxglove.websocket.v1` too), binary Message Data
`0x01 | u32 LE subscription | u64 LE log time ns | payload`, Client Message Data `0x01 | u32 LE client channel | payload`.

## The command envelope (topic `/teleop/command`, schema `data_recorder/TeleopCommand`, JSON, SI units)

| kind | fields | what it does |
|:--|:--|:--|
| `enable` | `source` | arms the robot; it starts holding where it is |
| `stop` | `source` | always wins: drops every jog and target, holds where the robot is (a robot_msgs `hold`, never the board's driver-off `stop`: a five-bar arm would fall) |
| `jog` | `source`, `joint`, `velocity` (rad/s) | moves one joint; expires 0.5 s after its last refresh (deadman) |
| `joint_target` | `source`, `positions` {joint: rad}, optional `speed` (rad/s, default 45 deg/s) | ramps to the target, clamped to the joint's range from the robot's own model |

```json
{"source": "phone", "kind": "jog", "joint": "revolute_3", "velocity": 0.35}
```

Every accepted motion command is also written as the robot_msgs `JointCommand` it is (`velocity`, `position`, `hold`), with
the drive's `max_effort` from the model, in the record's `joint_commands`.

**ee_target (a claw pose) is not in the envelope.** The sim's robot side has no inverse kinematics for bam_fb_v2 (it lives in
robot_reach / bam_cad_descriptions, outside the recorder's venv), so a pose command could only be faked. A client with an IK
can solve the pose and send a `joint_target`. "Move the camera around" is each viewer's own camera (Rerun, Foxglove and
Viser each orbit locally); the PTZ camera is not wired to this door.

## The arbiter (teleop.Arbiter, robot side)

* **stop always wins**, from any source, in any state.
* **nothing moves until someone sends `enable`**; a jog or target while disabled is refused with "not enabled".
* **last writer wins** otherwise: a `joint_target` replaces every jog and the old goal; a `jog` replaces that joint's jog and
  cancels a goal.
* **deadman**: a jog stops 0.5 s after its last refresh (the cmd_vel timeout rule). The Viser panel re-sends every 0.1 s
  while its 1 s jog lasts; a client that dies mid-jog stops the joint by itself.
* every command, accepted or refused, is a coded event `teleop.<kind>` (fields: source, client id, accepted, reason, joint,
  `velocity_deg_s`, `target_deg`) AND a record on `/teleop/command`; jog expiries are `teleop.jog_expired`. The arbiter's
  status streams on `/teleop/state` at 10 Hz (enabled, last writer, active jogs, setpoint in degrees). So every viewer,
  watch-only Rerun included, sees who commanded what.

## Foxglove app as a commander (Publish panel)

On the sim's connection (Open connection > Foxglove WebSocket > the sim's `ws://` URL), add a **Publish** panel:

* Topic: `/teleop/command`
* Schema (message type): `data_recorder/TeleopCommand`
* Message, then "Publish": first `{"source": "foxglove-app", "kind": "enable"}`, then for example
  `{"source": "foxglove-app", "kind": "joint_target", "positions": {"revolute_3": 0.26}}` (15 deg), and
  `{"source": "foxglove-app", "kind": "stop"}`.

A jog from the Publish panel stops after 0.5 s (one click is one refresh), which is the deadman doing its job; use
`joint_target` from a panel. The stock **Teleop** panel publishes a Twist (linear / angular velocity of a mobile base) and
has no field for `source` or `kind`; mapping its arrows onto joints would be an invented convention, so it is not wired.

The app path is NOT VERIFIED in the Foxglove app itself (that needs a sign-in and a window); the exact frames the app sends
(client `advertise` with topic, `json` encoding and schema name, then binary Client Message Data) are what
`tests/test_attach.py::test_the_foxglove_publish_panel_wire_form_reaches_the_callback` and `scripts/teleop_proof.py`'s raw
client send.

## The real arm in Viser: what maps (data_recorder/joint_state_feed.py)

`/servo/state` on 8765 carries URDF joint angles (the box's homed map applied upstream), so the viewer's `bam-joint-state/1`
`board_rad` is filled with the joint angle and an identity `bam-homed/1` is written beside it, both into a private state dir
(never `~/.local/state/bam_viewer`). Not mapped: the box map's own `homed` flag and stops (not republished on 8765; a joint on
`/servo/state` is shown homed), moteus limiter flags (`limit` on `/devices/can_NN`; the schema has no field), the board's raw
angle (not used for the pose). The real feed is silent for ~45 s of every pick (box_tap's known gap) and while the arm idles:
the viewer's age column grows and marks the joints stale; nothing is filled in.
