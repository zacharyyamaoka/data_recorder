"""Triggers: rules over coded events that fire the flight recorder's ring dump, as data.

An event is a log record with a code (`code` + `args` + text; robot_msgs `LogRecord.event`, like_keras
`self.log.event`). Events trigger dumps; plain log lines never do (vault: "C - Logs, Events, Diagnostics,
Procedures"). Until 2026-12-07 the only trigger was a moteus fault edge (`Recorder.fault` -> `on_trigger`); a rule here
is the same kind of trigger for any component:

    Rule("any coded error", min_level=logging.ERROR)     # every ERROR-level event
    Rule("jtc collision", code="jtc.collision")          # one code, any level; `code` is an fnmatch pattern ("jtc.*")

`FlightRecorder` is where the like_keras DataRecorder meets this package's ring: a DataRecorder backend (the four calls
open / write / frame / close; nothing here imports like_keras) that keeps every message of a deployment in a RingSink
and, when an event matches a rule, writes the ring plus `after_s` of aftermath with the service's own dump logic
(`Service.request_dump`: coalescing, cooldown, the disk ceiling, `dumps/index.jsonl`):

    from like_keras.data_recorder import DataRecorder
    from data_recorder.triggers import FlightRecorder

    deployment = lk.Deployment(cell, recorder=DataRecorder(FlightRecorder("/archive/flight/sim", domain="sim")))

Sources that already produce these events get a pure adapter each (`bt_row_event` for robot_bt's `on_row` trace rows,
robot_diagnostics' `stock.jtc.coded_event` for `JtcMonitor.events`), so the host forwards them through `self.log.event`.
"""

from __future__ import annotations

import collections
import dataclasses
import fnmatch
import logging
import math
import threading
import tomllib
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

ERROR = logging.ERROR


@dataclasses.dataclass(frozen=True)
class Rule:
    """Fire on an event whose code matches `code` (an fnmatch pattern; "" = any code) at `min_level` or louder."""

    name: str
    code: str = ""
    min_level: int = 0

    def matches(self, code: str, level: int) -> bool:
        # WHY `code` is required even for a level rule: a plain ERROR log line is a log, not an event; it never dumps
        return bool(code) and level >= self.min_level and (not self.code or fnmatch.fnmatchcase(code, self.code))


DEFAULT_RULES: tuple[Rule, ...] = (
    Rule("any coded error", min_level=ERROR),
    Rule("procedure failed", code="procedure.fail"),
    Rule("jtc collision", code="jtc.collision"),
    Rule("bt node failure", code="bt.node_failure"),
)


def load_rules(path: str | Path) -> tuple[Rule, ...]:
    """Rules from TOML, one ``[[trigger]]`` table each: ``name``, ``code`` (pattern), ``min_level`` (a number or a
    stdlib name such as "error")."""
    where = str(path)
    try:
        document = tomllib.loads(Path(path).read_text())
    except tomllib.TOMLDecodeError as error:
        raise ValueError(f"{where}: not valid TOML: {error}") from None
    return rules_from_tables(document.get("trigger", []), where)


def rules_from_tables(tables: Iterable[Mapping[str, Any]], where: str = "") -> tuple[Rule, ...]:
    """``[[trigger]]`` tables (a triggers file's, or the rig TOML's: `data-recorder run` reads them there) as Rules."""
    rules = []
    for number, table in enumerate(tables, 1):
        unknown = set(table) - {"name", "code", "min_level"}
        if unknown:
            raise ValueError(f"{where}: [[trigger]] #{number} has unknown keys {sorted(unknown)}")
        if "name" not in table:
            raise ValueError(f"{where}: [[trigger]] #{number} needs a 'name'")
        name = str(table["name"])
        level = table.get("min_level", 0)
        if isinstance(level, str):
            named = logging.getLevelNamesMapping()
            if level.upper() not in named:
                raise ValueError(f"{where}: [[trigger]] {name!r} has min_level {level!r}, which is not a logging level "
                                 f"name; use one of {', '.join(n.lower() for n in named)} or a number")
            level = named[level.upper()]
        if isinstance(level, bool) or not isinstance(level, int):
            raise ValueError(f"{where}: [[trigger]] {name!r} has min_level {level!r}; it is a number or a level name")
        code = str(table.get("code", ""))
        if not code and level <= 0:
            raise ValueError(f"{where}: [[trigger]] {name!r} has neither a 'code' nor a 'min_level', so it would dump "
                             f"on every event; give it one")
        rules.append(Rule(name, code, level))
    return tuple(rules)


def first_match(rules: Iterable[Rule], code: str, level: int) -> Rule | None:
    return next((rule for rule in rules if rule.matches(code, level)), None)


@dataclasses.dataclass(frozen=True)
class Event:
    """What a trigger reads from a log record: its code, args, level, text and who sent it."""

    code: str
    args: Mapping[str, str]
    level: int
    text: str
    path: str = ""
    stamp: float | None = None

    def describe(self) -> str:
        args = " ".join(f"{name}={value}" for name, value in self.args.items())
        return " ".join(part for part in (f"[{self.code}]" if self.code else "", f"{self.path}:" if self.path else "",
                                          self.text, f"({args})" if args else "") if part)


def trigger_reason(rule: Rule, event: Event) -> str:
    """The dump reason a rule writes into dumps/index.jsonl: the rule, the code and who sent it."""
    return f"{rule.name}: {event.code} {event.path}".strip()


WIRE_LEVELS = {"DEBUG": logging.DEBUG, "INFO": logging.INFO, "WARN": logging.WARNING, "WARNING": logging.WARNING,
               "ERROR": logging.ERROR, "CRITICAL": logging.CRITICAL}


def event_of_wire(message: Mapping[str, Any]) -> Event | None:
    """The Event in a tap `event` datagram (`data_recorder.tap.Publisher.emit`); None for a plain line (no `code`)."""
    code = message.get("code")
    if not code or not isinstance(code, str):
        return None
    level = message.get("level")
    level = level if isinstance(level, int) and not isinstance(level, bool) else WIRE_LEVELS.get(str(level).upper(), logging.INFO)
    args = message.get("args") if isinstance(message.get("args"), Mapping) else {}
    wall = message.get("wall")
    return Event(code, {str(k): str(v) for k, v in args.items()}, level, str(message.get("text") or code),
                 str(message.get("source") or ""), float(wall) if isinstance(wall, int | float) else None)


def event_of(value: Any) -> Event | None:
    """The Event in a std/LogRecord-shaped value (robot_msgs' or like_keras' fallback copy); None for anything else.
    A plain log line comes back with ``code == ""``. Read from header.meta, where the event travels."""
    if not all(hasattr(value, name) for name in ("level", "message", "path")):
        return None
    if not isinstance(value.level, int) or isinstance(value.level, bool):
        return None  # a DiagnosticRecord ("ok", "warn"): health stays out of the log; only a level change is an event
    from robot_msgs.std.log_record import EVENT_ARG_PREFIX, EVENT_CODE_KEY  # WHY here: config imports this module

    header = getattr(value, "header", None)
    meta = getattr(header, "meta", None) or {}
    args = {key[len(EVENT_ARG_PREFIX):]: str(text) for key, text in meta.items()
            if isinstance(key, str) and key.startswith(EVENT_ARG_PREFIX)}
    code = meta.get(EVENT_CODE_KEY, "")
    # WHY ignore a non-str code: this runs inside FlightRecorder.write, in someone else's process; a malformed record
    # must read as a plain log line, never raise out of the recorder
    return Event(code if isinstance(code, str) else "", args, value.level, str(value.message), str(value.path),
                 getattr(header, "stamp", None))


# ── sources: pure adapters from what already reports failures to (code, level, text, args) ─────────────────────────────

def bt_row_event(row: Mapping[str, Any], kinds: tuple[str, ...] = ("action", "subtree")) -> tuple[str, int, str, dict] | None:
    """robot_bt's trace row (`BehaviorTree(on_row=...)`, `{"type": "tick", "node", "path", "kind", "status"}`) as a
    ``bt.node_failure`` event when a node of `kinds` turns FAILURE; None otherwise. The node's place in the tree is the
    arg ``node_path`` (WHY: ``path`` is who sent the record, and an arg of that name collides with `LogRecord.event`).
    WHY not conditions or controls by default: a condition failing is how a fallback branches (it fails every tick of a
    healthy tree), and a control's FAILURE repeats its failed child's; an action or a subtree failing is the news."""
    if row.get("type") != "tick" or row.get("status") != "FAILURE" or row.get("kind") not in kinds:
        return None
    node = str(row.get("node", ""))
    return "bt.node_failure", logging.WARNING, f"{node} failed", {"node": node, "node_path": str(row.get("path", "")),
                                                                    "kind": str(row.get("kind", ""))}


# ── the backend ───────────────────────────────────────────────────────────────────────────────────────────────────────

class FlightRecorder:
    """A like_keras DataRecorder backend: the deployment's messages in a ring, dumped when an event matches a rule.

    `output_dir` is the service's `[output] dir`: dumps land in ``<output_dir>/dumps/<date>/dump_<HHMMSS>_<reason>.rrd``
    with one line each in ``dumps/index.jsonl``. Numbers reach the ring as metrics (`/metrics/<topic>[.<field>]`),
    joint messages (name + position) as joints, every log line as an event text at its level."""

    def __init__(self, output_dir: str | Path, *, rules: Iterable[Rule] = DEFAULT_RULES, domain: str = "sim",
                 ring_s: float = 300.0, after_s: float = 5.0, min_interval_s: float = 30.0,
                 max_dump_bytes: int = 20 * 1024**3) -> None:
        from data_recorder.config import Config, LiveConfig, LowRateConfig, OutputConfig, RingConfig

        self.rules = tuple(rules)
        output = Path(output_dir)
        # WHY no live view, no low-rate log and a discovery path beside the dumps: this runs inside someone else's
        # process; the rig's own service owns the ports and ~/.cache/data-recorder/rerun.json (it never writes it here)
        self.config = Config(domain=domain, rig="like_keras", live=LiveConfig(enabled=False),
                             ring=RingConfig(seconds=ring_s, after_s=after_s, max_dump_bytes=max_dump_bytes,
                                             min_interval_s=min_interval_s),
                             lowrate=LowRateConfig(enabled=False),
                             output=OutputConfig(dir=output, discovery=output / "discovery.json"))
        self.service = None
        self.fired: collections.deque[str] = collections.deque(maxlen=1000)  # the latest reasons a dump was asked for

    @property
    def dumps_dir(self) -> Path:
        return self.config.dumps_dir

    def open(self, graph: Any) -> None:
        from data_recorder.recorder import Recorder
        from data_recorder.service import Service
        from data_recorder.sinks import RingSink

        self.close()
        service = Service(self.config)
        service.ring = RingSink(self.config.ring.seconds)
        service.recorder = Recorder(domain=self.config.domain, sinks=[service.ring], source=self.config.rig)
        service.recorder.on_trigger(service.request_dump)  # a device fault logged into this recorder fires as on the rig
        dumper = threading.Thread(target=service._dump_loop, name="flight-recorder-dumper", daemon=True)
        dumper.start()
        service._threads.append(dumper)  # Service.stop() joins it, writing a held dump first
        self.service = service

    def write(self, topic: str, value: Any, t: float) -> None:
        service = self.service
        if service is None:
            return
        recorder = service.recorder
        # WHY by size: like_keras sends the run's clock, wall seconds in real time and logical seconds under lockstep
        clock = {"wall": t} if t > 1e9 else {"t_s": t}
        event = event_of(value)
        with recorder.at(**clock):
            if event is not None:
                level = "ERROR" if event.level >= ERROR else "WARN" if event.level >= logging.WARNING else "INFO"
                recorder.event(event.describe(), level=level)
            else:
                _numbers(recorder, topic, value)
        rule = None if event is None else first_match(self.rules, event.code, event.level)
        if rule is not None:
            reason = trigger_reason(rule, event)
            self.fired.append(reason)
            service.request_dump(reason)

    def frame(self, t: float, stats: Any) -> None:
        pass

    def close(self) -> None:
        service, self.service = self.service, None
        if service is not None:
            service.stop()


def _numbers(recorder: Any, topic: str, value: Any) -> None:
    """A message's numbers into the ring: a joint message as joints, a Metrics as named metrics, a number or a
    dataclass's numeric fields as metrics. Anything else is left out (the MCAP backend keeps every message whole)."""
    if isinstance(value, bool | int | float):
        recorder.metric(topic, float(value))
        return
    names, position = getattr(value, "name", None), getattr(value, "position", None)
    if isinstance(names, tuple) and position is not None:
        recorder.joints(dict(zip(names, (float(x) for x in position))))
        return
    if isinstance(getattr(value, "names", None), tuple) and getattr(value, "values", None) is not None:
        for name, number in zip(value.names, value.values):
            recorder.metric(f"{topic}.{name}", float(number))
        return
    if dataclasses.is_dataclass(value):
        for field in dataclasses.fields(value):
            number = getattr(value, field.name)
            if isinstance(number, int | float) and not isinstance(number, bool) and math.isfinite(number):
                recorder.metric(f"{topic}.{field.name}", float(number))
