"""The dump ceiling and cooldown (W1 / Zach, 2026-11-13: disk use bounded with a stated ceiling; never delete evidence)."""

from __future__ import annotations

import json
import socket
import time
from pathlib import Path

from test_acceptance import _config_text, _free_udp_port, _wait_for


def _service(tmp_path: Path, **ring: str):
    from data_recorder.config import load_config
    from data_recorder.service import Service

    text = _config_text(tmp_path, joints=tmp_path / "joints.json", udp_port=_free_udp_port())
    extra = "".join(f"{key} = {value}\n" for key, value in ring.items())
    text = text.replace("after_s = 0.5\n", "after_s = 0.2\n" + extra)
    (tmp_path / "rig.toml").write_text(text)
    return Service(load_config(tmp_path / "rig.toml"))


def test_dumps_are_refused_not_deleted_over_the_ceiling(tmp_path: Path):
    service = _service(tmp_path, max_dump_bytes="1000", min_interval_s="0.0")
    old = tmp_path / "out" / "dumps" / "2026-01-01" / "dump_000000_old.rrd"
    old.parent.mkdir(parents=True)
    old.write_bytes(b"x" * 5000)  # already over the 1000-byte ceiling
    service.start()
    try:
        service.request_dump("manual")
        assert _wait_for(lambda: service.stats.get("dumps_refused"), timeout_s=10.0)
    finally:
        service.stop()
    assert old.exists() and old.stat().st_size == 5000  # evidence is never deleted
    assert service.stats["dumps"] == 0
    assert "ceiling" in service.last_error


def test_requests_inside_the_cooldown_coalesce_into_the_next_dump(tmp_path: Path):
    service = _service(tmp_path, min_interval_s="1.5")
    service.start()
    try:
        service.recorder.device("can_17", position=0.1)
        service.request_dump("first")
        assert _wait_for(lambda: service.stats["dumps"] == 1, timeout_s=10.0)
        started = time.monotonic()
        service.request_dump("second")
        service.request_dump("third")
        assert _wait_for(lambda: service.stats["dumps"] == 2, timeout_s=10.0)
        assert time.monotonic() - started >= 1.0  # held for the cooldown, not after_s (0.2 s)
    finally:
        service.stop()
    lines = [json.loads(line) for line in (tmp_path / "out" / "dumps" / "index.jsonl").read_text().splitlines()]
    assert len(lines) == 2 and "second" in lines[1]["reason"] and "third" in lines[1]["reason"]
