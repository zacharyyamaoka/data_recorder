"""Teleoperation over the live door: one JSON command envelope on `/teleop/command`, and the arbiter that decides what moves.

Any client of a robot's Foxglove WebSocket server (data_recorder.attach, the Foxglove app's Publish panel, the Viser teleop
viewer, a phone) publishes the SAME envelope; the robot side runs one `Arbiter`. Stdlib only (no robot_msgs needed to
parse), so every venv that attaches can import it. docs/TELEOP.md is the prose form.

The envelope (JSON; SI on the wire: rad, rad/s):

    {"source": "viser",  "kind": "enable"}
    {"source": "phone",  "kind": "stop"}
    {"source": "viser",  "kind": "jog", "joint": "revolute_3", "velocity": 0.35}          # refresh within DEADMAN_S
    {"source": "fox-1",  "kind": "joint_target", "positions": {"revolute_3": 0.2}, "speed": 0.5}
    {"source": "viser",  "kind": "joint_target", "positions": {"revolute_3": -0.1, "revolute_6": 0.6, ...}, "speed": 1.0,
     "follow": true, "claw_pose": {"position": [-0.35, -0.07, -0.53], "wxyz": [0, 1, 0, 0]}}             # a dragged claw

`source` says who sent it (free text; the server also stamps the WebSocket client id). Each accepted motion command is also
written as the robot_msgs `JointCommand` it is (mode velocity / position / hold), so the record speaks the house types.

The arbiter's rules (WHY each is the standard one):

* stop always wins: accepted in every state, from every source; it drops every jog and goal and holds where the robot is.
  A stop is a HOLD (robot_msgs JointCommand mode "hold"), not the board's driver-off "stop": driver-off would let a five-bar
  arm fall.
* nothing moves until someone enables: jog / joint_target while disabled are refused ("not enabled") and logged.
* last writer wins otherwise: a joint_target replaces every jog and the previous goal; a jog replaces that joint's jog and
  cancels a goal. Who wrote last is on every record.
* deadman: a jog expires DEADMAN_S after its last refresh (the cmd_vel timeout rule): a client that crashes, loses its
  link or its person lets go stops the joint within half a second, without anyone sending stop.
* positions are clamped to the robot's own joint range (`limits`, read from its model, never picked here).
* a `follow` target (a hold-to-move stream: the cockpit's dragged claw, re-solved to joints at ~10 Hz) is refused when any
  joint would move more than `max_follow_step` from the current setpoint in that one command ("step too large", logged like
  every refusal). WHY: a streamed target is a small step by construction; a big one is an IK branch flip, a wrist passing a
  singularity or a dragged-away gizmo, and those must not become a fast sweep. A one-shot joint_target (no `follow`) still
  ramps at its speed from anywhere, as before.

`joint_target` has always carried several joints (`positions` is {joint: rad}), so a solved claw pose is ONE command; the
additive fields are `follow` (bool) and `claw_pose` (what the sender asked for: grasp centre `position` m and `wxyz` in the
robot's base frame; the robot never acts on it, it is recorded so every viewer can plot asked vs actual).

ee_target (a claw pose to be solved robot-side) is NOT in the envelope: the robot side of the sim has no inverse kinematics
(bam_fb_v2's IK lives in bam_ws docs/robot_reach_bam_fb_v2, outside this venv). The cockpit solves the pose (the stock Viser
pattern: gizmo -> IK -> joint targets) and sends a `follow` joint_target carrying its `claw_pose` (examples/teleop_claw.py).
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

COMMAND_TOPIC = "/teleop/command"
STATE_TOPIC = "/teleop/state"
SCHEMA_NAME = "data_recorder/TeleopCommand"
KINDS = ("enable", "stop", "jog", "joint_target")
DEADMAN_S = 0.5  # WHY 0.5 s: the usual cmd_vel / teleop_twist timeout; a held jog button re-sends every 0.1-0.2 s
DEFAULT_SPEED_RAD_S = math.radians(45.0)  # a joint_target without "speed": the sim's follow speed, not a robot limit

# The envelope as JSON Schema, advertised with the client channel (Foxglove's Publish panel shows the schema name).
SCHEMA: dict[str, Any] = {
    "title": SCHEMA_NAME,
    "type": "object",
    "required": ["source", "kind"],
    "properties": {
        "source": {"type": "string", "description": "who sent it"},
        "kind": {"type": "string", "enum": list(KINDS)},
        "joint": {"type": "string", "description": "jog: the URDF joint"},
        "velocity": {"type": "number", "description": "jog: rad/s"},
        "positions": {"type": "object", "additionalProperties": {"type": "number"}, "description": "joint_target: joint -> rad"},
        "speed": {"type": "number", "description": "joint_target: rad/s (default 45 deg/s)"},
        "follow": {"type": "boolean", "description": "joint_target: a hold-to-move stream (refused past the per-command step limit)"},
        "claw_pose": {"type": "object", "description": "joint_target: what the sender asked for, recorded only: position (m), wxyz",
                      "properties": {"position": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                                     "wxyz": {"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4}}},
    },
}

# What the robot side writes on /teleop/command for each command it got (accepted or refused).
RECORD_SCHEMA: dict[str, Any] = {
    "title": "data_recorder/TeleopRecord",
    "type": "object",
    "properties": {
        "source": {"type": "string"}, "client_id": {"type": "integer"}, "kind": {"type": "string"},
        "accepted": {"type": "boolean"}, "reason": {"type": "string"}, "enabled": {"type": "boolean"},
        "command": {"type": "object"}, "joint_commands": {"type": "array"},
    },
}
STATE_SCHEMA: dict[str, Any] = {
    "title": "data_recorder/TeleopState",
    "type": "object",
    "properties": {"enabled": {"type": "boolean"}, "last_source": {"type": "string"}, "last_kind": {"type": "string"},
                   "jogs": {"type": "object"}, "goal_deg": {"type": "object"}, "setpoint_deg": {"type": "object"}},
}


class CommandError(ValueError):
    """The envelope is malformed; the message says what is wrong, in words."""


@dataclass(frozen=True)
class Command:
    """A parsed envelope. Angles SI."""

    source: str
    kind: str
    joint: str | None = None
    velocity: float | None = None
    positions: Mapping[str, float] = field(default_factory=dict)
    speed: float | None = None
    follow: bool = False
    claw_pose: Mapping[str, tuple[float, ...]] | None = None  # recorded only: {"position": (x, y, z) m, "wxyz": (...)}


def _finite(value: Any, where: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise CommandError(f"{where} must be a finite number, got {value!r}")
    return float(value)


def _claw_pose(value: Any) -> dict[str, tuple[float, ...]] | None:
    if value is None:
        return None
    if not isinstance(value, Mapping):
        raise CommandError("claw_pose must be an object {position: [x, y, z] m, wxyz: [w, x, y, z]}")
    out: dict[str, tuple[float, ...]] = {}
    for key, size in (("position", 3), ("wxyz", 4)):
        items = value.get(key)
        if items is None and key == "wxyz":
            continue
        if not isinstance(items, (list, tuple)) or len(items) != size:
            raise CommandError(f"claw_pose.{key} must be {size} numbers")
        out[key] = tuple(_finite(item, f"claw_pose.{key}") for item in items)
    return out


def parse(document: Any, joints: tuple[str, ...] | list[str] | None = None) -> Command:
    """An envelope -> Command, or CommandError naming the problem. `joints` (the robot's) refuses an unknown joint."""
    if isinstance(document, (bytes, bytearray)):
        raise CommandError("not JSON")
    if not isinstance(document, Mapping):
        raise CommandError(f"must be a JSON object, got {type(document).__name__}")
    source = document.get("source")
    if not isinstance(source, str) or not source.strip():
        raise CommandError("source (who sent it) is required")
    kind = document.get("kind")
    if kind not in KINDS:
        raise CommandError(f"kind must be one of {list(KINDS)}, got {kind!r}")
    known = set(joints) if joints is not None else None
    if kind == "jog":
        joint = document.get("joint")
        if not isinstance(joint, str) or (known is not None and joint not in known):
            raise CommandError(f"jog needs a known joint, got {joint!r}")
        return Command(source, kind, joint=joint, velocity=_finite(document.get("velocity"), "velocity"))
    if kind == "joint_target":
        positions = document.get("positions")
        if not isinstance(positions, Mapping) or not positions:
            raise CommandError("joint_target needs positions {joint: rad}")
        unknown = sorted(joint for joint in positions if known is not None and joint not in known)
        if unknown:
            raise CommandError(f"unknown joints {unknown}")
        speed = document.get("speed")
        speed = None if speed is None else _finite(speed, "speed")
        if speed is not None and speed <= 0:
            raise CommandError("speed must be > 0")
        follow = document.get("follow", False)
        if not isinstance(follow, bool):
            raise CommandError(f"follow must be true or false, got {follow!r}")
        return Command(source, kind, positions={str(j): _finite(v, f"positions.{j}") for j, v in positions.items()}, speed=speed,
                       follow=follow, claw_pose=_claw_pose(document.get("claw_pose")))
    return Command(source, kind)


@dataclass(frozen=True)
class Decision:
    """What the arbiter did with one command: `code` is the coded event name (teleop.<kind>)."""

    accepted: bool
    code: str
    reason: str
    command: Command | None
    joint_commands: tuple[dict[str, Any], ...] = ()


@dataclass
class Jog:
    velocity: float
    expires: float
    source: str


class Arbiter:
    """The robot side's one arbiter (module doc). Pure: the caller passes `now` and the measured positions.

    `setpoint` is what the robot is told to hold (rad per joint); `tick(now)` moves it by the active jogs and toward the goal.
    """

    def __init__(self, joints: tuple[str, ...] | list[str], *, limits: Mapping[str, tuple[float, float]] | None = None,
                 max_effort: Mapping[str, float] | None = None, deadman_s: float = DEADMAN_S,
                 max_follow_step: float | None = None) -> None:
        self.joints = tuple(joints)
        self.max_follow_step = max_follow_step  # rad per follow command; None = no step check
        self.limits = dict(limits or {})
        self.max_effort = dict(max_effort or {})
        self.deadman_s = deadman_s
        self.enabled = False
        self.setpoint: dict[str, float] = {}
        self.goal: dict[str, float] = {}
        self.goal_speed = DEFAULT_SPEED_RAD_S
        self.jogs: dict[str, Jog] = {}
        self.last_source = ""
        self.last_kind = ""
        self._last_tick: float | None = None

    def _clamp(self, joint: str, value: float) -> float:
        low, high = self.limits.get(joint, (-math.inf, math.inf))
        return min(max(value, low), high)

    def _hold_here(self, measured: Mapping[str, float]) -> None:
        for joint in self.joints:
            if joint in measured:
                self.setpoint[joint] = float(measured[joint])

    def _joint_command(self, joint: str, mode: str, **values: float) -> dict[str, Any]:
        """The command as a robot_msgs JointCommand dict (to_dict's shape, the fields that are set)."""
        out: dict[str, Any] = {"_type": "control/JointCommand", "joint": joint, "mode": mode}
        effort = self.max_effort.get(joint)
        if effort is not None:
            out["max_effort"] = effort
        out.update(values)
        return out

    def handle(self, document: Any, now: float, measured: Mapping[str, float]) -> Decision:
        """Apply one envelope. `measured` = the latest joint positions (rad), for stop / enable to hold where the robot IS."""
        try:
            command = parse(document, self.joints)
        except CommandError as error:
            kind = document.get("kind") if isinstance(document, Mapping) and document.get("kind") in KINDS else "invalid"
            return Decision(False, f"teleop.{kind}", str(error), None)
        code = f"teleop.{command.kind}"
        if command.kind == "stop":
            self.enabled = False
            self.jogs.clear()
            self.goal.clear()
            self._hold_here(measured)
            self._wrote(command)
            return Decision(True, code, "stop wins: holding here", command,
                            tuple(self._joint_command(joint, "hold") for joint in self.joints))
        if command.kind == "enable":
            if not self.enabled:
                self._hold_here(measured)  # WHY: enable starts from where the robot is, never from a stale setpoint
            self.enabled = True
            self._wrote(command)
            return Decision(True, code, "enabled", command)
        if not self.enabled:
            return Decision(False, code, "not enabled (send enable first)", command)
        if command.kind == "jog":
            assert command.joint is not None and command.velocity is not None
            self.goal.clear()
            self.jogs[command.joint] = Jog(command.velocity, now + self.deadman_s, command.source)
            self._wrote(command)
            return Decision(True, code, f"jog until {self.deadman_s:g} s after the last refresh", command,
                            (self._joint_command(command.joint, "velocity", velocity=command.velocity),))
        # joint_target
        goal = {joint: self._clamp(joint, value) for joint, value in command.positions.items()}
        if command.follow and self.max_follow_step is not None:
            # WHY against the setpoint (what the robot is told now), not the old goal: a refused step must stay refused until
            # the sender comes back near where the arm actually is, however many commands it sends meanwhile
            over = {joint: abs(value - self.setpoint[joint]) for joint, value in goal.items()
                    if joint in self.setpoint and abs(value - self.setpoint[joint]) > self.max_follow_step}
            if over:
                worst = max(over, key=over.get)
                return Decision(False, code, f"step too large: {worst} would move {math.degrees(over[worst]):.1f} deg in one follow "
                                f"command (limit {math.degrees(self.max_follow_step):.1f} deg); nothing moved", command)
        self.jogs.clear()
        self.goal = goal
        self.goal_speed = command.speed or DEFAULT_SPEED_RAD_S
        clamped = sorted(joint for joint, value in command.positions.items() if self.goal[joint] != value)
        self._wrote(command)
        reason = "target set" + (f" (clamped to the joint range: {', '.join(clamped)})" if clamped else "")
        return Decision(True, code, reason, command,
                        tuple(self._joint_command(joint, "position", position=value, speed=self.goal_speed)
                              for joint, value in self.goal.items()))

    def _wrote(self, command: Command) -> None:
        self.last_source, self.last_kind = command.source, command.kind

    def tick(self, now: float) -> list[Decision]:
        """Advance the setpoint to `now` (jogs integrate, the goal is approached at its speed); returns one Decision per jog
        the deadman expired (code teleop.jog_expired), for the caller to log."""
        dt = 0.0 if self._last_tick is None else max(0.0, now - self._last_tick)
        self._last_tick = now
        expired = []
        for joint, jog in list(self.jogs.items()):
            if now >= jog.expires:
                del self.jogs[joint]
                expired.append(Decision(True, "teleop.jog_expired", f"no refresh within {self.deadman_s:g} s: {joint} stops",
                                        Command(jog.source, "jog", joint=joint, velocity=0.0)))
        if not self.enabled:
            return expired
        for joint, jog in self.jogs.items():
            if joint in self.setpoint:
                self.setpoint[joint] = self._clamp(joint, self.setpoint[joint] + jog.velocity * dt)
        for joint, goal in list(self.goal.items()):
            if joint not in self.setpoint:
                self.setpoint[joint] = goal
                continue
            step = self.goal_speed * dt
            here = self.setpoint[joint]
            self.setpoint[joint] = goal if abs(goal - here) <= step else here + math.copysign(step, goal - here)
        return expired

    def state(self) -> dict[str, Any]:
        """The arbiter's status as a JSON document (/teleop/state); angles shown to people get degree copies."""
        return {"enabled": self.enabled, "last_source": self.last_source, "last_kind": self.last_kind,
                "jogs": {joint: {"velocity": jog.velocity, "velocity_deg_s": math.degrees(jog.velocity), "source": jog.source}
                         for joint, jog in self.jogs.items()},
                "goal_deg": {joint: math.degrees(value) for joint, value in self.goal.items()},
                "setpoint_deg": {joint: math.degrees(value) for joint, value in self.setpoint.items()}}


def record(decision: Decision, *, document: Any, client_id: int | None, enabled: bool) -> dict[str, Any]:
    """The /teleop/command record for one command: what came in, who sent it, what the arbiter decided."""
    command = decision.command
    out: dict[str, Any] = {"source": command.source if command else str(document.get("source", "?")) if isinstance(document, Mapping)
                           else "?", "client_id": -1 if client_id is None else int(client_id),
                           "kind": decision.code.removeprefix("teleop."), "accepted": decision.accepted, "reason": decision.reason,
                           "enabled": enabled, "command": dict(document) if isinstance(document, Mapping) else {"raw": repr(document)[:200]},
                           "joint_commands": list(decision.joint_commands)}
    return out


def event_fields(decision: Decision, client_id: int | None) -> dict[str, Any]:
    """The coded event's fields: who, what, accepted or not; angles in degrees (people read events)."""
    command = decision.command
    fields: dict[str, Any] = {"accepted": decision.accepted, "reason": decision.reason,
                              "source": command.source if command else "?", "client_id": -1 if client_id is None else int(client_id)}
    if command is not None and command.joint is not None:
        fields["joint"] = command.joint
    if command is not None and command.velocity is not None:
        fields["velocity_deg_s"] = round(math.degrees(command.velocity), 3)
    if command is not None and command.positions:
        fields["target_deg"] = ", ".join(f"{joint}={math.degrees(value):+.1f}" for joint, value in command.positions.items())
    if command is not None and command.follow:
        fields["follow"] = True
    if command is not None and command.claw_pose and "position" in command.claw_pose:
        fields["claw_target_mm"] = ", ".join(f"{1000 * value:+.1f}" for value in command.claw_pose["position"])
    return fields
