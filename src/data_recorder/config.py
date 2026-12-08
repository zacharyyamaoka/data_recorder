"""Config: `rigs/<rig>.toml` loaded into frozen dataclasses. Every key has the default shown in docs/CONTRACT.md; an unknown
key is refused by name (a typo should fail loudly), and `~` expands in every path.

Deliberately imports nothing from rerun, so `data-recorder status` and `dump` stay light.
"""

from __future__ import annotations

import ipaddress
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from data_recorder.triggers import DEFAULT_RULES, Rule, rules_from_tables

DEFAULT_JOINTS_FILE = "~/.local/state/bam_viewer/joints.json"
DEFAULT_HOMED_FILE = "/archive/datasets/bam_rig/full_arm/homed/latest.json"
DEFAULT_DISCOVERY = "~/.cache/data-recorder/rerun.json"
DEFAULT_OUTPUT_DIR = "/archive/datasets/bam_rig/recorder"
# box-joint-state defaults: files on the arm mini PC's host OS (balenaOS), read over SSH by box_tap.py
ARM_VOLUME = "/var/lib/docker/volumes/1_arm-data/_data"  # the arm container's /data; its /home/bam is root/home/bam there
REMOTE_JOINTS = ARM_VOLUME + "/root/home/bam/.local/state/bam_viewer/joints.json"
REMOTE_HEARTBEAT = "/var/lib/docker/volumes/1_bam-state/_data/arm.json"  # the release's supervisor heartbeat
REMOTE_HOMED = ARM_VOLUME + "/root/archive/datasets/bam_rig/full_arm/homed/latest.json"


LIVE_BACKENDS = ("rerun", "foxglove")
LIVE_LAYOUTS = ("default", "live_tabs")


class ConfigError(ValueError):
    """The config file is wrong; the message names the key."""


@dataclass(frozen=True)
class LiveConfig:
    enabled: bool = True
    # WHY not 9876 (Rerun's default): any bare `rerun file.rrd` finds a server on 9876, says "another viewer is already
    # running" and streams into it invisibly. That happened to Zach at 20:58Z: a replay went into the live server.
    grpc_port: int = 9877
    web_port: int = 9090
    memory_limit: str = "2GiB"
    # Streaming backends of the one recorder front end (added 2026-12-07, adds-only). WHY a list in the rig TOML: Zach, 12-07:
    # "could I stream to both? I guess its just about enabling a different streaming backend... our data recorder front end is
    # the same". "rerun" is the web viewer above; "foxglove" a Foxglove WebSocket server (sinks.FoxgloveSink). Default rerun
    # only, so a rig that says nothing keeps what it had.
    backends: tuple[str, ...] = ("rerun",)
    # WHY 8765: the port Foxglove's "Open connection -> Foxglove WebSocket" dialog prefills, so the live cell is the default
    # answer. A script's record(live="foxglove") takes the next free port when the service holds it (live.FoxgloveLive).
    foxglove_host: str = "127.0.0.1"
    foxglove_port: int = 8765
    # Foxglove Remote Access (Pro: 300 min per device per month): on only when a device token exists
    # (FOXGLOVE_DEVICE_TOKEN or ~/.config/foxglove/device_token, mode 600); false keeps it off even then.
    foxglove_remote_access: bool = True
    # The live view's layout (added 2026-12-07, adds-only): "default" is blueprint.default_blueprint; "live_tabs" is
    # rerun_layouts.live_tabs (Body · Mind · Hardware · System). WHY the recorder sends it itself: Rerun 0.40 keeps one active
    # blueprint per app id and the recorder re-sends its own whenever a new series appears, so a sidecar's layout lost that fight.
    layout: str = "default"


@dataclass(frozen=True)
class RingConfig:
    seconds: float = 300.0
    after_s: float = 5.0
    # WHY a ceiling that REFUSES rather than deletes: dumps are the evidence of faults; a fault storm must not fill the
    # disk, and the recorder must never delete a dump (W1 / Zach, 2026-11-13: disk use bounded, a stated GB ceiling).
    max_dump_bytes: int = 20 * 1024**3
    # WHY a cooldown: a flapping fault would otherwise write a 300 s dump every after_s; requests inside the cooldown
    # coalesce into the next dump instead.
    min_interval_s: float = 30.0


@dataclass(frozen=True)
class LowRateConfig:
    enabled: bool = True
    rate_hz: float = 2.0
    image_rate_hz: float = 0.2
    rotate_s: float = 3600.0
    max_bytes: int = 5368709120
    # The same low tier as a run/1.x MCAP per rotation (sinks.LowRateRunSink, added 2026-12-07, adds-only): the device's
    # continuous timeline on Foxglove (hub.sync uploads the low tier first). WHY off by default: a rig that says nothing keeps
    # what it had (and a test's Service never writes into the real runs root); rigs/bam_arm.toml turns it on.
    mcap: bool = False
    mcap_root: str = ""  # "" = the runs root (runs.roots()[0], $ROBOT_RUNS_ROOT or /archive/datasets/runs)
    mcap_robot: str = ""  # run.json `robot`; "" = the rig name (catalog.robot_of_run maps "bam-arm" + real to bam-arm)
    mcap_image_every_s: float = 60.0  # at most one frame per camera per this many seconds (storage: Pro stores 1 TB in all)


@dataclass(frozen=True)
class AudioConfig:
    """`[audio]` (added 2026-12-08, adds-only): what the recorder does with microphone chunks (tap stream "audio",
    audio.py). The live Foxglove backend always plays them; the sound-level scalars always go to every sink.

    WHY `run` is off by default: a rig that says nothing keeps what it had (and a test's Service never writes into the
    real runs root); rigs/bam_arm.toml turns it on."""

    run: bool = False  # the full-rate audio run: foxglove.RawAudio in a run/1.x full-tier MCAP (audio.AudioRunSink)
    run_root: str = ""  # "" = the runs root (runs.roots()[0])
    run_robot: str = ""  # run.json `robot`; "" = the rig name
    rotate_s: float = 3600.0  # one audio run per this much record time
    level_rate_hz: float = 10.0  # sound-level windows a second (overall, peak, four bands); 0 = none


@dataclass(frozen=True)
class OutputConfig:
    dir: Path = Path(DEFAULT_OUTPUT_DIR)
    discovery: Path = Path(DEFAULT_DISCOVERY).expanduser()


@dataclass(frozen=True)
class TapConfig:
    kind: str
    path: Path | None = None  # bam-joint-state, jpeg-file
    homed: Path | None = None  # bam-joint-state
    port: int = 47800  # udp
    camera: str = ""  # jpeg-file
    # udp: the address it binds (added 2026-12-07, adds-only; the parser defaults it to "127.0.0.1"). WHY: the workstation's LAN
    # door ("0.0.0.0") takes the arm box's `box.dump` events; the stock door stays loopback-only. box-joint-state: the box's address.
    host: str = ""
    # udp: the sender addresses this door listens to (added 2026-12-08, adds-only; empty = any sender). A tidy-door measure,
    # not authentication: a UDP source address can be forged on the LAN (taps.UdpTap says what that leaves open).
    allow: tuple[str, ...] = ()
    # box-joint-state (box_tap.py): the arm's mini PC streams its joints over one read-only SSH session
    box: str = ""
    ssh_port: int = 22222
    ssh_key: Path | None = None
    rate_hz: float = 10.0
    stale_after_s: float = 3.0
    link_timeout_s: float = 10.0
    remote_joints: str = ""
    remote_heartbeat: str = ""
    remote_homed: str = ""
    enabled: bool = True


@dataclass(frozen=True)
class ControlCycleConfig:
    """The real arm's control-cycle gates (control_cycle.py; `robot-view --today`, coded event `control.jitter`). Added 2026-12-07.

    WHY these defaults (Zach can change any of them in the rig TOML's `[control_cycle]`): 89 healthy sessions on 2026-12-07
    (115,919 ticks of the 20 ms loop) measured late ticks 2.25 %, tick period p99.9 48 ms, USB (fdcanusb) round trip p99 7.8 ms,
    p99.9 16 ms, max 34 ms. Yellow and red sit above that. The tick p99.9 yellow band (60 ms) and the round trip red band (20 ms)
    were picked by the builder, not by Zach: every gate needed both bands.
    """

    late_factor: float = 1.25          # a tick is late when its period is over late_factor x tick_ms (25 ms at 20 ms)
    min_ticks: int = 50                # fewer ticks than this is "no data", never healthy
    yellow_late_percent: float = 3.0
    red_late_percent: float = 5.0
    yellow_tick_p999_ms: float = 60.0
    red_tick_p999_ms: float = 80.0
    yellow_exchange_p99_ms: float = 10.0
    red_exchange_p99_ms: float = 20.0


@dataclass(frozen=True)
class DeviceConfig:
    name: str
    key: str
    label: str


@dataclass(frozen=True)
class Config:
    domain: str = "real"
    rig: str = "rig"
    live: LiveConfig = field(default_factory=LiveConfig)
    ring: RingConfig = field(default_factory=RingConfig)
    lowrate: LowRateConfig = field(default_factory=LowRateConfig)
    output: OutputConfig = field(default_factory=OutputConfig)
    taps: tuple[TapConfig, ...] = ()
    devices: tuple[DeviceConfig, ...] = ()
    # WHY in the rig TOML: the running service dumps on these; `[[trigger]]` tables replace the defaults (triggers.py)
    triggers: tuple[Rule, ...] = DEFAULT_RULES
    control_cycle: ControlCycleConfig = field(default_factory=ControlCycleConfig)  # added 2026-12-07, adds-only
    audio: AudioConfig = field(default_factory=AudioConfig)  # added 2026-12-08, adds-only
    source_path: Path | None = None

    @property
    def dumps_dir(self) -> Path:
        return self.output.dir / "dumps"


def _table(raw: Any, where: str, allowed: set[str]) -> dict[str, Any]:
    if not isinstance(raw, dict):
        raise ConfigError(f"{where}: expected a table, got {type(raw).__name__}")
    unknown = sorted(set(raw) - allowed)
    if unknown:
        raise ConfigError(f"{where}: unknown key {', '.join(repr(k) for k in unknown)} (allowed: {', '.join(sorted(allowed))})")
    return raw


def _path(value: Any) -> Path:
    return Path(str(value)).expanduser()


def _sender_addresses(value: Any, where: str) -> tuple[str, ...]:
    """The udp tap's `allow` list as IP addresses. WHY no host names: the tap compares each datagram's source address and
    must never wait on DNS; a name that stops resolving would silently shut the door on the box."""
    if not isinstance(value, list):
        raise ConfigError(f"{where}.allow: expected a list of IP addresses, got {value!r}")
    senders = []
    for sender in value:
        try:
            senders.append(str(ipaddress.ip_address(sender)))
        except ValueError:
            raise ConfigError(f"{where}.allow: {sender!r} is not an IP address (host names are not looked up)") from None
    return tuple(senders)


def _typed(raw: dict[str, Any], key: str, kind: type, where: str, default: Any) -> Any:
    value = raw.get(key, default)
    is_bool = isinstance(value, bool)
    if kind is float and isinstance(value, (int, float)) and not is_bool:
        return float(value)
    if (kind is bool and is_bool) or (kind is not bool and isinstance(value, kind) and not is_bool):
        return value
    raise ConfigError(f"{where}.{key}: expected {kind.__name__}, got {value!r}")


def _section(raw: dict[str, Any], name: str, cls: type) -> Any:
    section = _table(raw.get(name, {}), f"[{name}]", set(cls.__dataclass_fields__))
    defaults = cls()
    values = {}
    for key in cls.__dataclass_fields__:
        default = getattr(defaults, key)
        if key in section:
            values[key] = _typed(section, key, type(default), f"[{name}]", default)
    return cls(**values)


def _live(raw: dict[str, Any]) -> LiveConfig:
    """`[live]`: the scalar keys as every section, plus `backends`, a list of LIVE_BACKENDS names."""
    section = dict(_table(raw.get("live", {}), "[live]", set(LiveConfig.__dataclass_fields__)))
    backends = section.pop("backends", None)
    live = _section({"live": section}, "live", LiveConfig)
    if live.layout not in LIVE_LAYOUTS:
        raise ConfigError(f"[live].layout: {live.layout!r} (allowed: {', '.join(LIVE_LAYOUTS)})")
    if backends is None:
        return live
    if not isinstance(backends, list) or not all(isinstance(name, str) for name in backends):
        raise ConfigError(f"[live].backends: expected a list of names, got {backends!r}")
    unknown = [name for name in backends if name not in LIVE_BACKENDS]
    if unknown:
        raise ConfigError(f"[live].backends: unknown {unknown} (allowed: {', '.join(LIVE_BACKENDS)})")
    from dataclasses import replace

    return replace(live, backends=tuple(dict.fromkeys(backends)))


def _tap(raw: Any, index: int) -> TapConfig:
    where = f"[[tap]] #{index + 1}"
    if not isinstance(raw, dict) or "kind" not in raw:
        raise ConfigError(f"{where}: needs a 'kind'")
    kind = raw["kind"]
    if kind == "bam-joint-state":
        table = _table(raw, where, {"kind", "path", "homed"})
        return TapConfig(kind, path=_path(table.get("path", DEFAULT_JOINTS_FILE)), homed=_path(table.get("homed", DEFAULT_HOMED_FILE)))
    if kind == "udp":
        table = _table(raw, where, {"kind", "port", "host", "allow"})
        return TapConfig(kind, port=_typed(table, "port", int, where, 47800), host=str(table.get("host", "127.0.0.1")),
                         allow=_sender_addresses(table.get("allow", []), where))
    if kind == "jpeg-file":
        table = _table(raw, where, {"kind", "camera", "path"})
        if "camera" not in table:
            raise ConfigError(f"{where}: jpeg-file needs 'camera'")
        camera = str(table["camera"])
        return TapConfig(kind, camera=camera, path=_path(table.get("path", f"~/.local/state/data-recorder/cameras/{camera}.jpg")))
    if kind == "box-joint-state":
        return _box_tap(raw, where)
    raise ConfigError(f"{where}: unknown tap kind {kind!r} (bam-joint-state, udp, jpeg-file, box-joint-state)")


def _box_tap(raw: dict[str, Any], where: str) -> TapConfig:
    table = _table(raw, where, {"kind", "box", "host", "ssh_port", "ssh_key", "rate_hz", "stale_after_s", "link_timeout_s",
                                "remote_joints", "remote_heartbeat", "remote_homed", "enabled"})
    if not table.get("host"):
        raise ConfigError(f"{where}: box-joint-state needs 'host'")
    rate_hz = _typed(table, "rate_hz", float, where, 10.0)
    # WHY a cap: the box's joints.json changes at ~16 Hz; past 20 Hz the loop only re-reads the same file (box CPU for nothing)
    if not 0.2 <= rate_hz <= 20.0:
        raise ConfigError(f"{where}.rate_hz: {rate_hz} is outside 0.2-20 Hz")
    host = str(table["host"])
    return TapConfig("box-joint-state", box=str(table.get("box", host)), host=host,
                     ssh_port=_typed(table, "ssh_port", int, where, 22222),
                     ssh_key=_path(table.get("ssh_key", "~/.ssh/id_ed25519_cell")), rate_hz=rate_hz,
                     stale_after_s=_typed(table, "stale_after_s", float, where, 3.0),
                     link_timeout_s=_typed(table, "link_timeout_s", float, where, 10.0),
                     remote_joints=str(table.get("remote_joints", REMOTE_JOINTS)),
                     remote_heartbeat=str(table.get("remote_heartbeat", REMOTE_HEARTBEAT)),
                     remote_homed=str(table.get("remote_homed", REMOTE_HOMED)),
                     enabled=_typed(table, "enabled", bool, where, True))


def _device(raw: Any, index: int) -> DeviceConfig:
    where = f"[[device]] #{index + 1}"
    table = _table(raw, where, {"name", "key", "label"})
    for key in ("name", "key"):
        if key not in table:
            raise ConfigError(f"{where}: needs '{key}'")
    return DeviceConfig(name=str(table["name"]), key=str(table["key"]), label=str(table.get("label", table["name"])))


def load_config(path: str | Path) -> Config:
    path = Path(path).expanduser()
    with path.open("rb") as handle:
        raw = tomllib.load(handle)
    _table(raw, str(path), {"domain", "rig", "live", "ring", "lowrate", "output", "tap", "device", "trigger",
                                    "control_cycle", "audio"})
    try:
        triggers = rules_from_tables(raw["trigger"], str(path)) if "trigger" in raw else DEFAULT_RULES
    except (ValueError, KeyError, TypeError) as error:
        raise ConfigError(str(error)) from error
    output = _table(raw.get("output", {}), "[output]", {"dir", "discovery"})
    return Config(
        domain=str(raw.get("domain", "real")),
        rig=str(raw.get("rig", "rig")),
        live=_live(raw),
        ring=_section(raw, "ring", RingConfig),
        lowrate=_section(raw, "lowrate", LowRateConfig),
        output=OutputConfig(dir=_path(output.get("dir", DEFAULT_OUTPUT_DIR)), discovery=_path(output.get("discovery", DEFAULT_DISCOVERY))),
        taps=tuple(_tap(tap, i) for i, tap in enumerate(raw.get("tap", []))),
        devices=tuple(_device(dev, i) for i, dev in enumerate(raw.get("device", []))),
        triggers=triggers,
        control_cycle=_section(raw, "control_cycle", ControlCycleConfig),
        audio=_section(raw, "audio", AudioConfig),
        source_path=path.resolve(),
    )
