"""W&B -> Rerun: a run registers its .rrd, its summary gets the path, the view command and a launcher URL with an opaque id."""

from __future__ import annotations

import importlib
import json
import subprocess
import sys
from pathlib import Path


def _fresh(monkeypatch, tmp_path: Path, launcher: bool = True):
    monkeypatch.setenv("DATA_RECORDER_RUNLINKS", str(tmp_path / "replays.json"))
    config = tmp_path / "replay-link.json"
    if launcher:
        config.write_text(json.dumps({"port": 8771, "token": "t0ken"}))
    monkeypatch.setenv("BAM_REPLAY_LINK_CONFIG", str(config))
    import data_recorder.runlink as runlink

    return importlib.reload(runlink)


def test_links_register_an_opaque_id_and_resolve_it(tmp_path: Path, monkeypatch):
    runlink = _fresh(monkeypatch, tmp_path)
    rrd = tmp_path / "run.rrd"
    rrd.write_bytes(b"x")
    values = runlink.links(rrd)
    assert values["replay_rrd"] == str(rrd.resolve())
    assert values["replay_open"].endswith(f"data-recorder view {rrd.resolve()}")
    key = values["replay_url"].rsplit("/", 1)[1]
    assert values["replay_url"] == f"http://127.0.0.1:8771/f/t0ken/{key}"
    assert str(tmp_path) not in values["replay_url"]  # never a path in the URL
    assert runlink.resolve(key) == rrd.resolve()
    assert runlink.resolve("0" * 16) is None


def test_no_launcher_means_no_url_but_still_a_command(tmp_path: Path, monkeypatch):
    runlink = _fresh(monkeypatch, tmp_path, launcher=False)
    rrd = tmp_path / "run.rrd"
    rrd.write_bytes(b"x")
    values = runlink.links(rrd)
    assert values["replay_url"] == "" and "view" in values["replay_open"]


def test_log_to_wandb_fills_the_summary_and_never_raises(tmp_path: Path, monkeypatch):
    runlink = _fresh(monkeypatch, tmp_path)
    rrd = tmp_path / "run.rrd"
    rrd.write_bytes(b"x")

    class Run:
        summary: dict = {}

    run = Run()
    runlink.log_to_wandb(run, rrd)
    assert set(run.summary) == {"replay_rrd", "replay_open", "replay_url"}
    assert runlink.log_to_wandb(run, tmp_path / "not-an-rrd.txt") == {}  # bad input: nothing, no exception


def test_the_cli_prints_json_for_other_venvs(tmp_path: Path):
    rrd = tmp_path / "run.rrd"
    rrd.write_bytes(b"x")
    env = {"DATA_RECORDER_RUNLINKS": str(tmp_path / "replays.json"), "BAM_REPLAY_LINK_CONFIG": str(tmp_path / "none.json"),
           "PATH": "/usr/bin:/bin", "HOME": str(tmp_path)}
    out = subprocess.run([sys.executable, "-m", "data_recorder", "link", str(rrd), "--json"], capture_output=True, text=True,
                         env=env, check=True, timeout=60).stdout
    assert json.loads(out)["replay_rrd"] == str(rrd.resolve())
