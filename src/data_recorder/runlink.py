"""W&B run -> its Rerun replay in one click: register a run's .rrd and get the links to put in the run's summary.

    from data_recorder.runlink import log_to_wandb
    log_to_wandb(wandb.run, "/archive/.../run.rrd")      # at run end; never raises

    # another venv, without data_recorder installed:
    /home/bam/data_recorder/.venv/bin/data-recorder link /archive/.../run.rrd --json

The summary gets `replay_rrd` (the path), `replay_open` (the `data-recorder view` command; native viewer bound to
127.0.0.1 on its own port) and `replay_url` (http://127.0.0.1:8771/f/<token>/<id>: bam-trackio's replay launcher, the
one W&B link that opens an app, since W&B strips custom URL schemes). The URL carries an opaque id, never a path: the
launcher looks the id up in this index, so a web page cannot make it open an arbitrary file.

WHY one helper for every producer (Zach, 2026-11-13): "go into W&B, see the attempts, click any run to drill into its
Rerun replay", for the 7-DOF workspace routine and the tracking curriculum alike. Stdlib only, so importing it is free.
"""

from __future__ import annotations

import hashlib
import json
import os
import tempfile
from pathlib import Path
from typing import Any

INDEX = Path(os.environ.get("DATA_RECORDER_RUNLINKS") or Path.home() / ".local" / "state" / "data-recorder" / "replays.json")
LAUNCHER_CONFIG = Path(os.environ.get("BAM_REPLAY_LINK_CONFIG")
                       or Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "bam-trackio" / "replay-link.json")
LOOPBACK = "127.0.0.1"


def view_command() -> str:
    """The absolute `data-recorder` of this repo's venv (callers live in other venvs), else the bare name."""
    beside = Path(__file__).resolve().parents[2] / ".venv" / "bin" / "data-recorder"
    return str(beside) if beside.exists() else "data-recorder"


def replay_id(path: str | Path) -> str:
    return hashlib.sha256(str(Path(path).resolve()).encode()).hexdigest()[:16]


def _read_index() -> dict[str, str]:
    try:
        index = json.loads(INDEX.read_text())
        return index if isinstance(index, dict) else {}
    except (OSError, ValueError):
        return {}


def register(path: str | Path) -> str:
    """Add the .rrd to the index (atomic write) and return its id."""
    resolved = Path(path).resolve()
    if resolved.suffix != ".rrd":
        raise ValueError(f"not an .rrd: {resolved}")
    index = _read_index()
    key = replay_id(resolved)
    index[key] = str(resolved)
    INDEX.parent.mkdir(parents=True, exist_ok=True)
    handle, temp = tempfile.mkstemp(prefix=f".{INDEX.name}.", suffix=".tmp", dir=INDEX.parent)
    with os.fdopen(handle, "w") as stream:
        json.dump(index, stream, indent=1, sort_keys=True)
    os.replace(temp, INDEX)
    return key


def resolve(key: str) -> Path | None:
    """The registered .rrd for `key`, or None (unknown id, or the file is gone)."""
    value = _read_index().get(key)
    path = Path(value) if value else None
    return path if path is not None and path.suffix == ".rrd" and path.exists() else None


def links(path: str | Path) -> dict[str, str]:
    """{replay_rrd, replay_open, replay_url}; replay_url is "" when the launcher is not installed on this machine."""
    resolved = Path(path).resolve()
    key = register(resolved)
    url = ""
    try:
        config = json.loads(LAUNCHER_CONFIG.read_text())
        url = f"http://{LOOPBACK}:{int(config['port'])}/f/{config['token']}/{key}"
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return {"replay_rrd": str(resolved), "replay_open": f"{view_command()} view {resolved}", "replay_url": url}


def log_to_wandb(run: Any, path: str | Path) -> dict[str, str]:
    """Put the replay links in a W&B run's summary. Never raises: a missing link must never fail a run (returns {} then)."""
    try:
        values = links(path)
        if run is not None:
            for key, value in values.items():
                run.summary[key] = value
        return values
    except Exception:  # noqa: BLE001 - a side channel, like every tap
        return {}
