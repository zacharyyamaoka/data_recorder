"""run/1 acceptance (docs/RUN_FOLDER.md): record() makes one folder per run under one root, run.json at open and close,
MCAP that a stock reader opens, the catalog rebuilt from disk, and only kind/keep/tags editable after close."""

from __future__ import annotations

import json
import os
import re
import time
from pathlib import Path

import numpy as np
import pytest
from mcap.reader import make_reader

from data_recorder import runs
from robot_msgs.geometry import Pose

RUN_ID = re.compile(r"^\d{8}T\d{6}Z-[a-z0-9-]{1,40}-[0-9a-f]{4}$")


@pytest.fixture
def root(tmp_path: Path, monkeypatch) -> Path:
    monkeypatch.setenv("ROBOT_RUNS_ROOT", str(tmp_path / "runs"))
    monkeypatch.setenv("ROBOT_RUNS_ROOTS_FILE", str(tmp_path / "no-roots"))
    monkeypatch.setenv("ROBOT_RUNS_LIVE", "off")  # never stream test runs into the live cell viewer
    return tmp_path / "runs"


def test_one_folder_per_run_with_manifest_at_open_and_close(root: Path):
    with runs.record("real-play sine_07", kind="dev", deployment="pendulum_can11", robot="bam_pendulum_1",
                     backend="real", tags={"target": "sine_07"}) as run:
        assert RUN_ID.match(run.run_id), run.run_id
        assert run.run_id.split("-", 1)[1].startswith("real-play-sine-07-")
        assert run.path.parent.parent == root
        assert run.path.parent.name == run.run_id[:4] + "-" + run.run_id[4:6] + "-" + run.run_id[6:8]
        opened = json.loads((run.path / "run.json").read_text())
        assert opened["schema"] == "run/1" and opened["ended_utc"] is None
        for step in range(50):
            run.log("/joints/revolute_5", {"position": 0.01 * step}, t=step * 0.01)
        run.log("/tcp", Pose.identity() if hasattr(Pose, "identity") else Pose(), t=0.5)
        run.log("/array", np.arange(3.0), t=0.6)
    manifest = json.loads((run.path / "run.json").read_text())
    assert manifest["ended_utc"] is not None and manifest["kind"] == "dev"
    assert manifest["deployment"] == "pendulum_can11" and manifest["tags"] == {"target": "sine_07"}
    assert manifest["files"][0]["path"] == "run.0001.mcap" and manifest["files"][0]["format"] == "mcap"  # run/1.1 names
    assert manifest["bytes_total"] == sum(f["bytes"] for f in manifest["files"]) > 0
    assert set(manifest) >= {"run_id", "name", "robot", "backend", "started_utc", "git", "host", "producer", "keep"}


def test_mcap_opens_in_a_stock_reader_in_log_order(root: Path):
    with runs.record("mcap check", backend="sim", kind="sim") as run:
        for step in range(10):
            run.log("/q", {"position": float(step)}, t=1.0 + step)
    rows = []
    for shard in sorted(run.path.glob("run.*.mcap")):  # run/1.2: 10 s of relative t may straddle a UTC minute
        with open(shard, "rb") as handle:
            reader = make_reader(handle)
            rows += [(channel.topic, message.log_time, json.loads(message.data))
                     for _, channel, message in reader.iter_messages(log_time_order=True)]
    assert [r[2]["position"] for r in rows] == [float(s) for s in range(10)]
    assert {r[0] for r in rows} == {"/q"}
    assert list(runs.read_messages(run.path))[3] == ("/q", 4.0, {"position": 3.0})


def test_catalog_is_rebuilt_from_disk_across_roots(root: Path, tmp_path: Path, monkeypatch):
    with runs.record("a", kind="dev") as first:
        first.log("/x", {"v": 1}, t=0.0)
    other = tmp_path / "other_root"
    roots_file = tmp_path / "roots"
    roots_file.write_text(f"{other}\n")
    monkeypatch.setenv("ROBOT_RUNS_ROOTS_FILE", str(roots_file))
    monkeypatch.setenv("ROBOT_RUNS_ROOT", str(other))
    with runs.record("b", kind="calibration") as second:
        second.log("/x", {"v": 2}, t=0.0)
    (other / "junk").mkdir()  # not a run: no run.json
    monkeypatch.setenv("ROBOT_RUNS_ROOT", str(root))
    found = {entry.run_id: entry for entry in runs.catalog()}
    assert set(found) == {first.run_id, second.run_id}
    assert found[second.run_id].kind == "calibration" and found[first.run_id].status == "done"


def test_open_run_is_recording_then_crashed_when_stale(root: Path):
    run = runs.record("dies", kind="dev").__enter__()
    run.log("/x", {"v": 1}, t=0.0)
    run._flush_manifest()
    assert runs.Entry.load(run.path).status == "recording"
    time.sleep(0.5)  # let the writer thread finish its idle flush; a crashed process has none left to touch the files
    old = time.time() - 11 * 60
    for path in run.path.rglob("*"):
        os.utime(path, (old, old))
    assert runs.Entry.load(run.path).status == "crashed"
    run.__exit__(None, None, None)


def test_only_kind_keep_tags_editable_and_atomically(root: Path):
    with runs.record("edit me") as run:
        run.log("/x", {"v": 1}, t=0.0)
    runs.update(run.path, keep=True, tags={"suite": "heldout-v1"}, kind="evidence")
    manifest = json.loads((run.path / "run.json").read_text())
    assert manifest["keep"] is True and manifest["kind"] == "evidence" and manifest["tags"]["suite"] == "heldout-v1"
    assert not (run.path / "run.json.tmp").exists()
    with pytest.raises(TypeError):
        runs.update(run.path, name="renamed")  # nothing else is edited after close


def test_unknown_kind_is_kept_like_evidence(root: Path):
    with runs.record("odd", kind="wobble") as run:
        run.log("/x", {"v": 1}, t=0.0)
    assert runs.Entry.load(run.path).handling_kind == "evidence"


def test_split_past_the_size_limit(root: Path, monkeypatch):
    monkeypatch.setattr(runs, "SPLIT_BYTES", 20_000)
    with runs.record("big", kind="sim") as run:
        for step in range(400):
            run.log("/blob", {"payload": "x" * 200, "i": step}, t=float(step))
    manifest = json.loads((run.path / "run.json").read_text())
    names = [f["path"] for f in manifest["files"]]
    assert len(names) > 1 and names[0] == "run.0001.mcap" and names[1] == "run.0002.mcap"
    assert [m[2]["i"] for m in runs.read_messages(run.path)] == list(range(400))


def test_an_exception_still_closes_the_run(root: Path):
    with pytest.raises(RuntimeError):
        with runs.record("boom") as run:
            run.log("/x", {"v": 1}, t=0.0)
            raise RuntimeError("robot faulted")
    manifest = json.loads((run.path / "run.json").read_text())
    assert manifest["ended_utc"] is not None and manifest["tags"].get("error") == "RuntimeError: robot faulted"


def test_attachments_are_copied_in(root: Path, tmp_path: Path):
    urdf = tmp_path / "arm.urdf"
    urdf.write_text("<robot/>")
    with runs.record("attach") as run:
        run.attach(urdf)
    assert (run.path / "attachments" / "arm.urdf").read_text() == "<robot/>"


def test_a_killed_process_keeps_all_but_the_last_second(root: Path):
    """Regression (dashboard session, 2026-11-30): an open run's MCAP was a 42-byte header, so a crash lost everything."""
    import signal
    import subprocess
    import sys

    child = f"""
import os, time
os.environ['ROBOT_RUNS_ROOT'] = {str(root)!r}; os.environ['ROBOT_RUNS_LIVE'] = 'off'
from data_recorder.runs import record
run = record('dies hard')
print(run.path, flush=True)
start = time.time()
i = 0
while True:
    run.log('/x', {{'i': i}}, t=time.time() - start)
    i += 1
    time.sleep(0.005)
"""
    proc = subprocess.Popen([sys.executable, "-c", child], stdout=subprocess.PIPE, text=True)
    path = Path(proc.stdout.readline().strip())
    time.sleep(3.0)
    proc.send_signal(signal.SIGKILL)
    proc.wait(10)
    entry = runs.Entry.load(path)
    assert entry.manifest["ended_utc"] is None
    got = [m[2]["i"] for m in runs.read_messages(path)]
    assert len(got) > 200, len(got)          # ~2+ s of the ~3 s at ~190 Hz survived
    assert got == list(range(len(got)))       # in order, nothing invented


def test_run_names_the_robot_description_it_used(root: Path):
    """run/1.1, optional: which robot description (hardware tree) the run used, so a per-level viewer can open it."""
    with runs.record("described", description={"ref": "robot_descriptions/bam_arm_v3", "version": "a1b2c3d"}) as run:
        run.log("/x", {"v": 1}, t=0.0)
    manifest = json.loads((run.path / "run.json").read_text())
    assert manifest["description"] == {"ref": "robot_descriptions/bam_arm_v3", "version": "a1b2c3d"}
    assert runs.Entry.load(run.path).description == {"ref": "robot_descriptions/bam_arm_v3", "version": "a1b2c3d"}
    with runs.record("bare") as bare:
        bare.log("/x", {"v": 1}, t=0.0)
    assert "description" not in json.loads((bare.path / "run.json").read_text())
    assert runs.Entry.load(bare.path).description is None
    with pytest.raises(ValueError):
        runs.record("bad", description={"version": "x"})  # a description without a ref names nothing


def test_run_json_survives_concurrent_rewrites(root: Path):
    """Regression (2026-12-01): every rewrite used one temp name, run.json.tmp, so two writers at once (the writer
    thread noting the clock while the caller tags; two processes calling update()) renamed each other's temp away."""
    import threading

    with runs.record("contended") as run:
        run.log("/x", {"v": 1}, t=0.0)
    errors = []

    def hammer(key: str):
        try:
            for i in range(300):
                runs.update(run.path, tags={key: str(i)})
        except Exception as error:  # noqa: BLE001 - the test collects any failure
            errors.append(error)

    def read():  # catalog() / Entry.load() on a run being rewritten (a recording run, a dashboard Keep click)
        try:
            for _ in range(300):
                runs.Entry.load(run.path)
        except Exception as error:  # noqa: BLE001
            errors.append(error)

    workers = [threading.Thread(target=hammer, args=(f"k{n}",)) for n in range(4)]
    workers += [threading.Thread(target=read) for _ in range(2)]
    for worker in workers:
        worker.start()
    for worker in workers:
        worker.join()
    assert errors == []
    assert json.loads((run.path / "run.json").read_text())["schema"] == "run/1"
    assert not list(run.path.glob("run.json*.tmp"))
