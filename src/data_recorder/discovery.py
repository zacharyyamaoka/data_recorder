"""The discovery doc RobotDx reads (`rerun-discovery/1`, agreed 2026-11-13): where the viewer is, which devices are live."""

from __future__ import annotations

import sys

import json
import os
import tempfile
from pathlib import Path
from typing import Any

from data_recorder.config import Config
from data_recorder.schema import device_root, viewer_url

LIVE_WITHIN_S = 2.0
WRITE_PERIOD_S = 2.0


def build_discovery(config: Config, last_seen: dict[str, float], now: float, recording_id: str | None = None, *,
                    sources: dict[str, str] | None = None, links: list[dict[str, Any]] | None = None) -> dict[str, Any]:
    """`last_seen` maps a device name to the unix time of its newest sample; `live` is a sample within LIVE_WITHIN_S of `now`.
    `recording_id` is the live recording's id (added 2026-12-07, adds-only): `robot-view` routes kept history into it so
    history and live share one timeline in one recording. `sources` (device name -> where its samples come from, e.g.
    "box cell-3lf70284 (ssh 192.168.1.67)") and `links` (each remote tap's status) were added 2026-12-07, adds-only."""
    cell_url = viewer_url(config.live.grpc_port, config.live.web_port)
    config_arg = config.source_path or "<config.toml>"
    devices = []
    for device in config.devices:
        last = last_seen.get(device.name)
        devices.append({
            "key": device.key,
            "label": device.label,
            "entity_root": device_root(device.name),
            # WHY the cell url: Rerun 0.40's web viewer has no stable link that selects an entity; `url` is opaque to RobotDx.
            "url": cell_url,
            "live": last is not None and now - last <= LIVE_WITHIN_S,
            "last_t": last,
            "source": (sources or {}).get(device.name),
        })
    return {
        "schema": "rerun-discovery/1",
        "updated": now,
        "viewer_url": cell_url,
        "cell_url": cell_url,
        # WHY absolute: RobotDx shows this as the fix for "Recorder not running", pasted into any shell; `data-recorder` is
        # only on PATH inside the venv, so the bare name would fail exactly when someone needs it.
        "start_cmd": f"{Path(sys.executable).with_name('data-recorder')} run --config {config_arg}",
        "rrd_dir": str(config.dumps_dir),
        # WHY: a native viewer opened any other way binds its own server to 0.0.0.0 (data_recorder/viewer.py); this one is loopback.
        "view_cmd": f"{Path(sys.executable).with_name('data-recorder')} view --url rerun+http://127.0.0.1:{config.live.grpc_port}/proxy",
        "devices": devices,
        "recording_id": recording_id,
        "links": list(links or []),
    }


def write_discovery(doc: dict[str, Any], path: str | Path) -> None:
    """Atomically: a temp file beside the target, then os.replace, so a reader never sees half a document."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temp = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.", suffix=".tmp")
    try:
        with os.fdopen(handle, "w") as stream:
            json.dump(doc, stream)
        os.replace(temp, path)
    except BaseException:
        Path(temp).unlink(missing_ok=True)
        raise
