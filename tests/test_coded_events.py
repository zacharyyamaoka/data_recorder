"""Coded events through the running service's UDP door (2026-12-07): a script's coded event fires the ring dump by the
trigger rules, lands in the ring as text, and is a moment in the catalog. Old senders (no code) still work and never dump.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/data_recorder --extra test pytest -q tests/test_coded_events.py

Mutation check: make `Service._on_event` skip `first_match` (or drop "any coded error" from DEFAULT_RULES) and
`test_a_scripts_coded_error_dumps_the_ring_and_is_a_moment` goes red (no dump).
"""

from __future__ import annotations

import json
import socket
import time
from pathlib import Path

import pytest

from data_recorder import catalog
from data_recorder.catalog import RecorderSource, RobotSpec
from data_recorder.config import ConfigError, load_config
from data_recorder.tap import Publisher, emit
from data_recorder.triggers import DEFAULT_RULES, Rule
from test_acceptance import _config_text, _free_udp_port, _wait_for


def _service(tmp_path: Path, port: int, extra: str = "", **ring: str):
    from data_recorder.service import Service

    text = _config_text(tmp_path, joints=tmp_path / "joints.json", udp_port=port)
    text = text.replace("after_s = 0.5\n", "after_s = 0.2\n" + "".join(f"{k} = {v}\n" for k, v in ring.items()))
    (tmp_path / "rig.toml").write_text(text + extra)
    return Service(load_config(tmp_path / "rig.toml"))


def _index(tmp_path: Path) -> list[dict]:
    path = tmp_path / "out" / "dumps" / "index.jsonl"
    return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


# ── the wire ───────────────────────────────────────────────────────────────────────────────────────────────────────────

def test_emit_sends_one_coded_event_datagram():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener:
        listener.bind(("127.0.0.1", 0))
        listener.settimeout(2.0)
        port = listener.getsockname()[1]
        emit("observability.selftest", "self test", level="ERROR", source="selftest", port=port, run=7, ok=False)
        message = json.loads(listener.recv(65535))
        Publisher(port=port).event("plain line", level="WARN")  # the old call is unchanged on the wire
        plain = json.loads(listener.recv(65535))
    assert message["stream"] == "event" and message["v"] == 1 and isinstance(message["wall"], float)
    assert (message["code"], message["text"], message["level"], message["source"]) == (
        "observability.selftest", "self test", "ERROR", "selftest")
    assert message["args"] == {"run": "7", "ok": "False"}
    assert "code" not in plain and plain["text"] == "plain line" and plain["level"] == "WARN"


def test_emit_takes_a_stdlib_level_number_and_never_raises():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener:
        listener.bind(("127.0.0.1", 0))
        listener.settimeout(2.0)
        Publisher(port=listener.getsockname()[1]).emit("jtc.collision", level=30)
        message = json.loads(listener.recv(65535))
    assert message["level"] == "WARN" and message["text"] == "jtc.collision"
    emit("x.y", "nobody listens", port=_free_udp_port())  # no recorder: dropped, never raised


# ── the service ────────────────────────────────────────────────────────────────────────────────────────────────────────

def test_a_scripts_coded_error_dumps_the_ring_and_is_a_moment(tmp_path: Path):
    port = _free_udp_port()
    service = _service(tmp_path, port)
    service.start()
    try:
        service.recorder.device("can_17", position=0.1)
        emit("observability.selftest", "self test from a script", level="ERROR", source="selftest", port=port, n=1)
        assert _wait_for(lambda: service.stats["dumps"] == 1, timeout_s=10.0), (service.stats, service.last_error)
    finally:
        service.stop()
    [entry] = _index(tmp_path)
    assert entry["reason"] == "any coded error: observability.selftest selftest"
    assert entry["fault"] is True  # a trigger rule asked for it: `--last-fault` lists it
    assert Path(entry["path"]).exists()
    [row] = [json.loads(line) for line in (tmp_path / "out" / "events.jsonl").read_text().splitlines()]
    assert (row["code"], row["level"], row["text"], row["source"], row["args"]) == (
        "observability.selftest", "ERROR", "self test from a script", "selftest", {"n": "1"})

    source = RecorderSource("bench", tmp_path / "out")
    spec = RobotSpec("arm", "test arm", (source,))
    moments = catalog.events("arm", specs=(spec,), items=catalog.timeline("arm", specs=(spec,), runs=[]))
    texts = [(m.text, m.level) for m in moments]
    assert ("[observability.selftest] selftest: self test from a script (n=1)", "ERROR") in texts, texts
    assert catalog.last_fault("arm", (spec,)).label == entry["reason"]


@pytest.mark.parametrize("level", ["ERROR", "WARN", "INFO"])
def test_plain_event_text_never_triggers_and_is_not_a_coded_moment(tmp_path: Path, level: str):
    port = _free_udp_port()
    service = _service(tmp_path, port)
    service.start()
    try:
        Publisher(port=port).event("fault can_17 code 33 ERROR jtc.collision", level=level)  # an old sender
        udp = next(tap for tap in service._taps if hasattr(tap, "handle"))
        assert _wait_for(lambda: udp.stats["datagrams"] == 1, timeout_s=5.0)
        time.sleep(0.5)  # longer than after_s: a dump would have been written
    finally:
        service.stop()
    assert service.stats["dumps"] == 0 and _index(tmp_path) == []
    assert not (tmp_path / "out" / "events.jsonl").exists()


def test_coded_events_coalesce_and_respect_the_cooldown(tmp_path: Path):
    port = _free_udp_port()
    service = _service(tmp_path, port, min_interval_s="1.5")
    service.start()
    try:
        publisher = Publisher(port=port)
        publisher.emit("rig.a", level="ERROR", source="s")
        publisher.emit("rig.b", level="ERROR", source="s")  # inside after_s: the same dump
        assert _wait_for(lambda: service.stats["dumps"] == 1, timeout_s=10.0)
        started = time.monotonic()
        for _ in range(20):  # a flapping emitter inside the cooldown: one more dump, not twenty
            publisher.emit("rig.c", level="ERROR", source="s")
        udp = next(tap for tap in service._taps if hasattr(tap, "handle"))
        assert _wait_for(lambda: udp.stats["datagrams"] == 22, timeout_s=5.0)
        assert service._pending == ["any coded error: rig.c s"]  # held as one reason, not twenty
        assert _wait_for(lambda: service.stats["dumps"] == 2, timeout_s=10.0)
        assert time.monotonic() - started >= 1.0
        time.sleep(0.3)
    finally:
        service.stop()
    entries = _index(tmp_path)
    assert len(entries) == 2, entries
    assert "rig.a" in entries[0]["reason"] and "rig.b" in entries[0]["reason"]
    assert entries[1]["reason"] == "any coded error: rig.c s"  # twenty requests, one reason


def test_a_manual_dump_is_not_a_fault(tmp_path: Path):
    port = _free_udp_port()
    service = _service(tmp_path, port)
    service.start()
    try:
        Publisher(port=port).dump("look here")
        assert _wait_for(lambda: service.stats["dumps"] == 1, timeout_s=10.0)
    finally:
        service.stop()
    [entry] = _index(tmp_path)
    assert entry["reason"] == "look here" and entry["fault"] is False


# ── rules from the rig TOML ────────────────────────────────────────────────────────────────────────────────────────────

def test_rig_toml_rules_replace_the_defaults(tmp_path: Path):
    port = _free_udp_port()
    service = _service(tmp_path, port, extra='\n[[trigger]]\nname = "any jtc"\ncode = "jtc.*"\n')
    assert service.config.triggers == (Rule("any jtc", "jtc.*", 0),)
    service.start()
    try:
        publisher = Publisher(port=port)
        publisher.emit("observability.selftest", level="ERROR")  # no rule for it here
        publisher.emit("jtc.collision", level="WARN", source="jtc")
        assert _wait_for(lambda: service.stats["dumps"] == 1, timeout_s=10.0)
    finally:
        service.stop()
    [entry] = _index(tmp_path)
    assert entry["reason"] == "any jtc: jtc.collision jtc"
    assert len((tmp_path / "out" / "events.jsonl").read_text().splitlines()) == 2  # both are moments; one dumped


def test_without_trigger_tables_the_defaults_hold_and_a_bad_key_is_refused(tmp_path: Path):
    (tmp_path / "rig.toml").write_text(_config_text(tmp_path, joints=tmp_path / "j.json", udp_port=1))
    assert load_config(tmp_path / "rig.toml").triggers == DEFAULT_RULES
    (tmp_path / "bad.toml").write_text('[[trigger]]\nname = "x"\ncodee = "jtc.*"\n')
    with pytest.raises(ConfigError, match="codee"):
        load_config(tmp_path / "bad.toml")


def test_the_events_log_is_bounded(tmp_path: Path, monkeypatch):
    from data_recorder import service as service_module

    monkeypatch.setattr(service_module, "EVENTS_MAX_BYTES", 2000)
    port = _free_udp_port()
    service = _service(tmp_path, port, extra='\n[[trigger]]\nname = "never"\ncode = "never.*"\n')
    service.start()
    try:
        publisher = Publisher(port=port)
        for index in range(100):
            publisher.emit("rig.chatter", "x" * 50, source="s", i=index)
        udp = next(tap for tap in service._taps if hasattr(tap, "handle"))
        assert _wait_for(lambda: udp.stats["datagrams"] == 100, timeout_s=5.0)
    finally:
        service.stop()
    current, previous = tmp_path / "out" / "events.jsonl", tmp_path / "out" / "events.1.jsonl"
    assert previous.exists() and current.stat().st_size <= 2000 + 400 and previous.stat().st_size <= 2000 + 400
    newest = json.loads(current.read_text().splitlines()[-1])
    assert newest["args"] == {"i": "99"}
