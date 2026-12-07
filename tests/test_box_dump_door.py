"""The workstation keeps its own ring (the OBSBOT side view) for a moment the arm's box dumped (2026-12-07).

The box (bam-cell-provisioning release/recorder/box_recorder.py, RECORDER_WORKSTATION_TAP) sends one `box.dump` coded event per
dump to the workstation's LAN door: a second UDP tap with `host` (adds-only key; default 127.0.0.1 as before). The workstation
rig's `box.dump` rule dumps the ring; the stock rules stay.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/data_recorder --extra test pytest -q tests/test_box_dump_door.py
"""

from __future__ import annotations

import logging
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
