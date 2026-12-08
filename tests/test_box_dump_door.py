"""The workstation keeps its own ring (the OBSBOT side view) for a moment the arm's box dumped (2026-12-07).

The box (bam-cell-provisioning release/recorder/box_recorder.py, RECORDER_WORKSTATION_TAP) sends one `box.dump` coded event per
dump to the workstation's LAN door: a second UDP tap with `host` (adds-only key; default 127.0.0.1 as before). The workstation
rig's `box.dump` rule dumps the ring; the stock rules stay.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/data_recorder --extra test pytest -q tests/test_box_dump_door.py
"""

from __future__ import annotations

import json
import logging
import socket
from pathlib import Path

from data_recorder.config import load_config
from data_recorder.tap import Publisher
from data_recorder.triggers import DEFAULT_RULES, first_match
from test_acceptance import _free_udp_port, _wait_for
from test_coded_events import _index, _service

ROOT = Path(__file__).resolve().parents[1]


def test_a_udp_tap_on_another_address_receives_a_box_dump_and_its_rule_dumps_the_ring(tmp_path: Path):
    loopback, door = _free_udp_port(), _free_udp_port()
    # WHY 127.0.0.2: a socket bound to 127.0.0.1 never receives a datagram sent to 127.0.0.2, so this fails unless `host` is used
    extra = f'\n[[tap]]\nkind = "udp"\nhost = "127.0.0.2"\nport = {door}\n\n[[trigger]]\nname = "box dump"\ncode = "box.dump"\n'
    service = _service(tmp_path, loopback, extra)
    assert [(tap.host, tap.port) for tap in service.config.taps if tap.kind == "udp"] == [("127.0.0.1", loopback), ("127.0.0.2", door)]
    service.start()
    try:
        Publisher(port=door, host="127.0.0.2").emit("box.dump", "the arm's box dumped its ring: fault can_12 code 33", level="WARN",
                                                     source="box:minipc", reason="fault can_12 code 33")
        assert _wait_for(lambda: service.stats["dumps"] == 1, timeout_s=10.0), (service.stats, service.last_error)
    finally:
        service.stop()
    [entry] = _index(tmp_path)
    assert entry["reason"] == "box dump: box.dump box:minipc"


def test_the_workstation_rig_opens_the_lan_door_and_keeps_the_stock_rules():
    config = load_config(ROOT / "rigs" / "bam_arm.toml")
    udp = [(tap.host, tap.port) for tap in config.taps if tap.kind == "udp"]
    assert ("127.0.0.1", 47800) in udp and ("0.0.0.0", 47801) in udp
    assert set(DEFAULT_RULES) <= set(config.triggers)
    assert first_match(config.triggers, "box.dump", logging.WARNING) is not None
    assert first_match(config.triggers, "look.nothing_admissible", logging.WARNING) is None


# ── the LAN door takes coded events only, from the senders the rig lists (2026-12-08) ─────────────────────────────────────

class _Kept:
    """A sink that keeps what the recorder logged, to see what a door let in."""

    accepts_audio = True

    def __init__(self) -> None:
        self.records: list = []

    def write(self, record) -> None:
        self.records.append(record)

    def close(self) -> None:
        pass


def _wire(**message) -> bytes:
    return json.dumps({"v": 1, "wall": 1796750000.0, **message}).encode()


BOX_DUMP = {"stream": "event", "code": "box.dump", "level": "WARN", "text": "the arm's box dumped its ring", "source": "box:minipc"}
NOT_CODED_EVENTS = [
    {"stream": "joints", "kind": "measured", "positions": {"revolute_5": 1.0}},
    {"stream": "device", "device": "can_17", "kind": "measured", "fields": {"position": 0.3}},
    {"stream": "fault", "device": "can_17", "code": 33, "message": "made up"},
    {"stream": "lane", "component": "mind", "state": "picking"},
    {"stream": "audio", "device": "obsbot_mic", "sample_rate": 48000, "channels": 1, "pcm_b64": "AAAA"},
    {"stream": "event", "text": "a plain line, no code", "level": "INFO"},
]


def test_a_door_open_to_the_lan_logs_coded_events_and_refuses_everything_else():
    from data_recorder import Recorder
    from data_recorder.taps import UdpTap

    kept, controls, coded = _Kept(), [], []
    recorder = Recorder(domain="real", sinks=[kept], blueprint=False)
    door = UdpTap(port=0, recorder=recorder, host="0.0.0.0", on_control=controls.append, on_event=coded.append)
    recorder.stage("the recorder's own records exist before the door takes anything")
    own = len(kept.records)  # the recorder's start-up property + that stage: none of it came through the door
    for message in NOT_CODED_EVENTS:
        door.handle(_wire(**message))
    door.handle(json.dumps({"v": 1, "stream": "control", "op": "dump", "reason": "from the LAN"}).encode())
    assert len(kept.records) == own and controls == [] and coded == []
    assert door.stats["refused"] == len(NOT_CODED_EVENTS) + 1
    door.handle(_wire(**BOX_DUMP))
    recorder.close()
    assert [event.code for event in coded] == ["box.dump"]
    assert len(kept.records) == own + 1 and door.stats["refused"] == len(NOT_CODED_EVENTS) + 1


def test_the_loopback_door_still_takes_every_stream():
    from data_recorder import Recorder
    from data_recorder.taps import UdpTap

    kept, controls = _Kept(), []
    recorder = Recorder(domain="real", sinks=[kept], blueprint=False)
    door = UdpTap(port=0, recorder=recorder, on_control=controls.append)
    for message in NOT_CODED_EVENTS:
        door.handle(_wire(**message))
    door.handle(json.dumps({"v": 1, "stream": "control", "op": "dump", "reason": "local"}).encode())
    recorder.close()
    assert door.stats.get("refused", 0) == 0 and door.stats["errors"] == 0 and len(controls) == 1
    assert len(kept.records) >= len(NOT_CODED_EVENTS)


def _send_from(source_address: str, port: int, payload: bytes) -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        sender.bind((source_address, 0))
        sender.sendto(payload, ("127.0.0.1", port))


def test_a_door_with_a_sender_list_refuses_a_box_dump_from_any_other_address():
    """Stand-ins on one machine: 127.0.0.2 plays the arm's box (on the list), 127.0.0.1 plays any other LAN host."""
    from data_recorder import Recorder
    from data_recorder.taps import UdpTap

    coded: list = []
    recorder = Recorder(domain="real", sinks=[], blueprint=False)
    port = _free_udp_port()
    door = UdpTap(port, recorder, host="0.0.0.0", on_event=coded.append, allow=("127.0.0.2",))
    door.start()
    try:
        _send_from("127.0.0.1", port, _wire(**BOX_DUMP))
        assert _wait_for(lambda: door.stats["refused"] == 1, timeout_s=5.0), door.stats
        _send_from("127.0.0.2", port, _wire(**BOX_DUMP))
        assert _wait_for(lambda: len(coded) == 1, timeout_s=5.0), door.stats
    finally:
        door.stop()
        recorder.close()
    assert door.stats["refused"] == 1 and door.stats["refused_sender"] == 1 and [event.code for event in coded] == ["box.dump"]


def test_the_workstation_rig_lists_the_arm_box_as_the_lan_doors_only_sender():
    config = load_config(ROOT / "rigs" / "bam_arm.toml")
    senders = {(tap.host, tap.port): tap.allow for tap in config.taps if tap.kind == "udp"}
    assert senders == {("127.0.0.1", 47800): (), ("0.0.0.0", 47801): ("192.168.1.67",)}


def test_a_sender_list_must_hold_ip_addresses(tmp_path: Path):
    import pytest

    from data_recorder.config import ConfigError

    (tmp_path / "rig.toml").write_text('rig = "x"\n[[tap]]\nkind = "udp"\nhost = "0.0.0.0"\nport = 47801\nallow = ["the-box.local"]\n')
    with pytest.raises(ConfigError, match="not an IP address"):
        load_config(tmp_path / "rig.toml")


def test_the_service_gives_the_rigs_sender_list_to_the_door_and_reports_what_it_refused(tmp_path: Path):
    loopback, door = _free_udp_port(), _free_udp_port()
    extra = (f'\n[[tap]]\nkind = "udp"\nhost = "0.0.0.0"\nport = {door}\nallow = ["127.0.0.2"]\n'
             '\n[[trigger]]\nname = "box dump"\ncode = "box.dump"\n')
    service = _service(tmp_path, loopback, extra)
    service.start()
    try:
        _send_from("127.0.0.1", door, _wire(**BOX_DUMP))                                             # not on the list
        _send_from("127.0.0.2", door, _wire(stream="joints", kind="measured", positions={"revolute_5": 1.0}))  # not a coded event
        _send_from("127.0.0.2", door, _wire(**BOX_DUMP))
        assert _wait_for(lambda: service.stats["dumps"] == 1, timeout_s=10.0), (service.stats, service.last_error)
        service._write_discovery()
        document = json.loads(service.config.output.discovery.read_text())
    finally:
        service.stop()
    assert len(_index(tmp_path)) == 1
    [lan_door] = [d for d in document["doors"] if d["port"] == door]
    assert lan_door["coded_events_only"] is True and lan_door["allow"] == ["127.0.0.2"]
    assert lan_door["refused"] == 2 and lan_door["refused_sender"] == 1
    [local_door] = [d for d in document["doors"] if d["port"] == loopback]
    assert local_door["coded_events_only"] is False and local_door["allow"] == [] and local_door["refused"] == 0
