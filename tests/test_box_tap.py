"""The box joints tap (box_tap.py, 2026-12-07): the arm's mini PC streams its joints.json over ONE read-only SSH session into the
workstation recorder, on the entity paths the local file tap used, with reconnect, honest staleness and phase events.

    env -u VIRTUAL_ENV uv run --frozen --directory /home/bam/data_recorder --extra test pytest -q tests/test_box_tap.py

The fake box is a tiny Python process printing the remote loop's line protocol (`V`/`J`/`K`/`A`/`H`/`M`), started through the
same subprocess path as `ssh`; the remote bash loop itself runs locally against temp files in `test_the_remote_loop_*`.

Mutation checks: drop the reconnect loop in `BoxJointTap._run` (return after one connection) and
`test_reconnects_after_the_stream_ends` goes red; make `_check_stale` a no-op and `test_joints_go_stale_*` goes red.
"""

from __future__ import annotations

import json
import subprocess
import sys
import textwrap
import time
from pathlib import Path

import pytest

from data_recorder.box_tap import BoxJointTap, phase_kind, remote_loop
from data_recorder.config import ConfigError, load_config
from data_recorder.recorder import Recorder
from data_recorder.sinks import Record, Sink
from data_recorder.taps import JointStateFileTap
from data_recorder.triggers import Event


class Capture(Sink):
    def __init__(self) -> None:
        self.records: list[Record] = []

    def write(self, record: Record) -> None:
        self.records.append(record)

    def entities(self) -> set[str]:
        return {r.entity for r in self.records if r.kind == "log"}

    def texts(self, entity_prefix: str) -> list[str]:
        out = []
        for r in self.records:
            if r.kind == "log" and r.entity.startswith(entity_prefix):
                body = getattr(r.archetype, "text", None) or getattr(r.archetype, "state", None)
                out.append(str(body.as_arrow_array()[0]) if body is not None else repr(r.archetype))
        return out


HOMED = {"schema": "bam-homed/1", "joints": {
    "revolute_3": {"can_id": 11, "zero_board_rad": 0.1, "joint_at_zero_rad": 0.0, "sign": 1},
    "revolute_5": {"can_id": 17, "zero_board_rad": 0.0, "joint_at_zero_rad": 0.2, "sign": -1}}}


def _utc(wall: float) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(wall)) + f".{int(wall % 1 * 1000):03d}Z"


def joints_doc(wall: float, offset: float = 0.0) -> dict:
    stamp = _utc(wall)
    board = lambda rad: {"board_rad": rad + offset, "qd": 0.01, "mode": 10, "fault": 104, "voltage": 36.5, "temp_c": 30.0,
                         "stamp_utc": stamp}
    return {"schema": "bam-joint-state/1", "stamp_utc": stamp, "source": "arm_hold", "boards": {"11": board(-0.3), "17": board(0.4)}}


def fake_box(tmp_path: Path, body: str) -> list[str]:
    """argv of a fake box: `body` runs with `emit(tag, obj_or_text)`, `joints_doc`, `HOMED` and `time` in scope."""
    script = tmp_path / f"fake_box_{abs(hash(body))}.py"
    script.write_text(textwrap.dedent(f"""
        import json, sys, time
        HOMED = {HOMED!r}
        def _utc(wall):
            return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(wall)) + f".{{int(wall % 1 * 1000):03d}}Z"
        def joints_doc(wall, offset=0.0):
            stamp = _utc(wall)
            board = lambda rad: {{"board_rad": rad + offset, "qd": 0.01, "mode": 10, "fault": 104, "voltage": 36.5,
                                  "temp_c": 30.0, "stamp_utc": stamp}}
            return {{"schema": "bam-joint-state/1", "stamp_utc": stamp, "source": "arm_hold", "boards": {{"11": board(-0.3), "17": board(0.4)}}}}
        def emit(tag, obj):
            print(tag, obj if isinstance(obj, str) else json.dumps(obj), flush=True)
        emit("V", "box-tail/1 1 %f" % time.time())
    """) + textwrap.dedent(body))
    return [sys.executable, str(script)]


def _wait(predicate, timeout: float = 8.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


def _tap(argv, capture: Capture, **options) -> tuple[BoxJointTap, list[Event]]:
    events: list[Event] = []
    options = {"stale_after_s": 1.0, "link_timeout_s": 3.0, "backoff_s": (0.05, 0.2), **options}
    rec = Recorder(domain="real", sinks=[capture], blueprint=False)
    return BoxJointTap(rec, argv=argv, box="cell-test", on_event=events.append, **options), events


# ── same entities as the local file tap ────────────────────────────────────────────────────────────────────────────────

def test_a_box_stream_logs_the_same_entities_as_the_local_file_tap(tmp_path: Path):
    now = time.time()
    local = Capture()
    (tmp_path / "joints.json").write_text(json.dumps(joints_doc(now)))
    (tmp_path / "homed.json").write_text(json.dumps(HOMED))
    JointStateFileTap(tmp_path / "joints.json", Recorder(sinks=[local], blueprint=False), homed=tmp_path / "homed.json").poll_once()

    boxed = Capture()
    tap, _ = _tap(fake_box(tmp_path, """
        emit("H", HOMED)
        emit("J", joints_doc(time.time()))
        time.sleep(30)
    """), boxed)
    tap.start()
    try:
        assert _wait(lambda: tap.stats["joint_docs"] >= 1)
    finally:
        tap.stop()
    joint_entities = lambda c: {e for e in c.entities() if e.startswith(("/positions", "/velocities", "/devices/"))}
    assert joint_entities(local), "the local tap logged nothing: the fixture is wrong"
    assert joint_entities(boxed) == joint_entities(local)
    assert "/positions_deg/revolute_3/real" in joint_entities(boxed) and "/devices/can_11/position_deg/real" in joint_entities(boxed)
    assert tap.devices_seen == {"can_11", "can_17"}
    assert tap.state == "stopped"


def test_samples_keep_the_boxs_own_stamp(tmp_path: Path):
    capture = Capture()
    stamp = round(time.time() - 0.5, 3)
    tap, _ = _tap(fake_box(tmp_path, f"""
        emit("J", joints_doc({stamp}))
        time.sleep(30)
    """), capture)
    tap.start()
    try:
        assert _wait(lambda: tap.stats["joint_docs"] >= 1)
    finally:
        tap.stop()
    walls = {r.wall for r in capture.records if r.entity == "/devices/can_11/position_deg/real"}
    assert len(walls) == 1 and walls.pop() == pytest.approx(stamp, abs=1e-3)


# ── reconnect, stale, malformed ────────────────────────────────────────────────────────────────────────────────────────

def test_reconnects_after_the_stream_ends(tmp_path: Path):
    capture = Capture()
    tap, events = _tap(fake_box(tmp_path, """
        emit("J", joints_doc(time.time()))
        time.sleep(0.1)
    """), capture)
    tap.start()
    try:
        assert _wait(lambda: tap.stats["connects"] >= 3 and tap.stats["joint_docs"] >= 3), tap.stats
    finally:
        tap.stop()
    codes = [e.code for e in events]
    assert "box.link_down" in codes and "box.link_up" in codes


def test_a_silent_link_is_killed_and_reconnected(tmp_path: Path):
    capture = Capture()
    tap, _ = _tap(fake_box(tmp_path, """
        time.sleep(60)
    """), capture, link_timeout_s=0.4)
    tap.start()
    try:
        assert _wait(lambda: tap.stats["connects"] >= 2 and tap.stats["timeouts"] >= 1), tap.stats
    finally:
        tap.stop()
    assert "silent" in tap.last_error


def test_joints_go_stale_after_n_seconds_without_a_new_sample(tmp_path: Path):
    capture = Capture()
    tap, _ = _tap(fake_box(tmp_path, """
        emit("J", joints_doc(time.time()))
        for _ in range(300):
            emit("K", "%f" % time.time())
            time.sleep(0.05)
    """), capture, stale_after_s=0.4)
    tap.start()
    try:
        assert _wait(lambda: tap.state == "live")
        assert _wait(lambda: tap.state == "joints stale", timeout=3.0), tap.state
        logged = tap.stats["joint_docs"]
        time.sleep(0.3)
        assert tap.stats["joint_docs"] == logged  # a gap is a gap: nothing is repeated to fill it
    finally:
        tap.stop()
    lanes = capture.texts("/lanes/box_link")
    assert "live" in lanes and "joints stale" in lanes
    assert tap.status()["joints_age_s"] >= 0.4


def test_a_missing_joints_file_reads_as_stale(tmp_path: Path):
    capture = Capture()
    tap, _ = _tap(fake_box(tmp_path, """
        for _ in range(300):
            emit("M", "joints")
            emit("K", "%f" % time.time())
            time.sleep(0.05)
    """), capture, stale_after_s=0.3)
    tap.start()
    try:
        assert _wait(lambda: tap.state == "joints stale", timeout=3.0), tap.state
    finally:
        tap.stop()
    assert tap.stats["missing"] >= 1


def test_a_malformed_line_is_counted_and_the_stream_goes_on(tmp_path: Path):
    capture = Capture()
    tap, _ = _tap(fake_box(tmp_path, """
        emit("J", '{"schema": "bam-joint-state/1", "boards": {')
        emit("Z", "what is this")
        print("", flush=True)
        emit("A", "[1, 2")
        emit("J", joints_doc(time.time()))
        time.sleep(30)
    """), capture)
    tap.start()
    try:
        assert _wait(lambda: tap.stats["joint_docs"] >= 1)
    finally:
        tap.stop()
    assert tap.stats["malformed"] == 3  # the cut J, the unknown tag, the cut A; a blank line is nothing
    assert tap.stats["connects"] == 1
    assert "/devices/can_11/position_deg/real" in capture.entities()


# ── phases ─────────────────────────────────────────────────────────────────────────────────────────────────────────────

def test_phase_changes_are_coded_events(tmp_path: Path):
    capture = Capture()
    tap, events = _tap(fake_box(tmp_path, """
        t = time.time()
        for i, phase in enumerate(["session 5: seed -0.17,0.02 (graspable x)", "session 5: seed -0.17,0.02 (graspable x)",
                                   "session 5: rc 1 (/home/bam/bam_rig_runs/pick_loop_full_arm_repick_real_20261207T171012Z)",
                                   "session 6: planning", "session 6: rc 0 (/x/y)"]):
            emit("A", {"time": t + i, "mode": "run", "phase": phase})
        time.sleep(30)
    """), capture)
    tap.start()
    try:
        assert _wait(lambda: sum(e.code == "session.end" for e in events) >= 2)
    finally:
        tap.stop()
    codes = [e.code for e in events if not e.code.startswith("box.")]
    assert codes == ["arm.phase", "arm.phase", "session.end", "arm.phase", "session.start", "arm.phase", "session.end"]
    end1, start6, end6 = [e for e in events if e.code.startswith("session.")]
    assert dict(end1.args) == {"session": "5", "rc": "1", "folder": "pick_loop_full_arm_repick_real_20261207T171012Z"}
    assert end1.level == 30 and end6.level == 20  # a non-zero rc is a WARN, never an ERROR: it must not dump on every session
    assert dict(start6.args)["session"] == "6" and start6.path == "box:cell-test"
    assert all(e.stamp is not None for e in events)
    assert "seed" in capture.texts("/lanes/arm_phase") and "rc 1" in capture.texts("/lanes/arm_phase")


def _phases(phases: list[str]) -> list[Event]:
    """The coded events a tap makes of these supervisor heartbeat phases, one second apart (no ssh, no thread)."""
    tap, events = _tap(["true"], Capture())
    for second, phase in enumerate(phases):
        tap.handle_line("A " + json.dumps({"time": 1_796_000_000.0 + second, "mode": "run", "phase": phase}))
    assert tap.stats["malformed"] == 0
    return events


def test_a_session_number_used_again_after_a_supervisor_restart_still_ends():
    """The box supervisor restarts its session counter at 1: the second "session 1" is another session, and it ends too."""
    events = _phases(["session 1: planning", "session 1: rc 0 (/x/pick_a)", "session 2: planning",
                      "session 1: planning", "session 1: rc 1 (/x/pick_b)"])
    ends = [dict(e.args) for e in events if e.code == "session.end"]
    assert ends == [{"session": "1", "rc": "0", "folder": "pick_a"}, {"session": "1", "rc": "1", "folder": "pick_b"}]
    assert [dict(e.args)["session"] for e in events if e.code == "session.start"] == ["2", "1"]


def test_a_restart_straight_back_into_the_same_number_is_a_new_session():
    """Session 1 ended, the supervisor restarted, and its first session is 1 again: a start and an end for each."""
    events = _phases(["session 3: planning", "session 1: planning", "session 1: rc 0 (/x/pick_a)",
                      "session 1: planning", "session 1: seed 0.1,0.2 (graspable x)", "session 1: rc 1 (/x/pick_b)"])
    assert [(e.code, dict(e.args)["session"]) for e in events if e.code.startswith("session.")] == [
        ("session.start", "1"), ("session.end", "1"), ("session.start", "1"), ("session.end", "1")]


def test_one_session_ends_once_however_its_rc_line_is_reworded():
    events = _phases(["session 3: planning", "session 3: rc 1 (/x/pick_a)", "session 3: rc 1, 0 attempts - nothing admissible"])
    assert [e.code for e in events if e.code.startswith("session.")] == ["session.end"]


def test_phase_kind():
    assert phase_kind("session 5: seed -0.17,0.02 (graspable x)") == "seed"
    assert phase_kind("session 5: hand-over hold -> pick (rated25)") == "hand-over hold -> pick"
    assert phase_kind("session 5: rc 1 (/a/b)") == "rc 1"
    assert phase_kind("session 9: memory MemAvailable 4284 MiB, swap used 655 MiB") == "memory"
    assert phase_kind("ready") == "ready"


# ── the remote loop itself, run locally ────────────────────────────────────────────────────────────────────────────────

def test_the_remote_loop_never_writes():
    script = remote_loop("/j.json", "/a.json", "/h.json", rate_hz=10.0)
    # the only two redirections: stderr of a read to /dev/null, and fd 3 on a private anonymous pipe (the fork-free sleep)
    assert script.count("2>/dev/null") == 3 and script.count("exec 3<> <(:)") == 1
    reads_only = script.replace("2>/dev/null", "").replace("exec 3<> <(:)", "")
    for word in (">", "rm ", "mv ", "touch ", "tee ", "mkdir", "mkfifo", "docker", "balena", "kill", "cp "):
        assert word not in reads_only, word


def test_the_remote_loop_emits_changes_capped_at_its_rate(tmp_path: Path):
    joints, beat, homed = tmp_path / "joints.json", tmp_path / "arm.json", tmp_path / "homed.json"
    homed.write_text(json.dumps(HOMED, indent=1))  # multi-line on the box too: one line on the wire
    beat.write_text(json.dumps({"time": 1.0, "phase": "session 1: planning"}))
    writer = subprocess.Popen([sys.executable, "-c", textwrap.dedent(f"""
        import json, os, time
        end = time.time() + 2.0
        i = 0
        while time.time() < end:
            tmp = {str(joints)!r} + ".tmp"
            open(tmp, "w").write(json.dumps({{"schema": "bam-joint-state/1", "i": i}}))
            os.replace(tmp, {str(joints)!r})
            i += 1
            time.sleep(0.01)
    """)])
    try:
        time.sleep(0.2)
        done = subprocess.run(["timeout", "1.5", "bash", "-c", remote_loop(str(joints), str(beat), str(homed), rate_hz=10.0)],
                              capture_output=True, text=True)
    finally:
        writer.wait()
    lines = done.stdout.splitlines()
    tags = [line[:1] for line in lines]
    assert tags[0] == "V" and tags.count("H") == 1 and tags.count("A") == 1 and tags.count("K") >= 1
    assert all("\n" not in line for line in lines)
    assert json.loads(next(line for line in lines if line.startswith("H "))[2:]) == HOMED
    # ~100 writes/s on the file, at most 10/s on the wire (+1 for a boundary)
    assert 8 <= tags.count("J") <= 16, tags.count("J")
    assert done.stderr == ""


# ── config ─────────────────────────────────────────────────────────────────────────────────────────────────────────────

def _rig(tmp_path: Path, tap: str) -> Path:
    path = tmp_path / "rig.toml"
    path.write_text(f'rig = "t"\n[output]\ndir = "{tmp_path}"\n[[tap]]\n{tap}\n')
    return path


def test_config_box_joint_state_defaults(tmp_path: Path):
    tap = load_config(_rig(tmp_path, 'kind = "box-joint-state"\nbox = "cell-3lf70284"\nhost = "192.168.1.67"')).taps[0]
    assert (tap.kind, tap.box, tap.host, tap.ssh_port, tap.rate_hz, tap.enabled) == (
        "box-joint-state", "cell-3lf70284", "192.168.1.67", 22222, 10.0, True)
    assert tap.remote_joints.endswith("/root/home/bam/.local/state/bam_viewer/joints.json")
    assert tap.remote_heartbeat == "/var/lib/docker/volumes/1_bam-state/_data/arm.json"
    assert str(tap.ssh_key) == str(Path("~/.ssh/id_ed25519_cell").expanduser())


def test_config_box_joint_state_refuses_unknown_keys_and_a_missing_host(tmp_path: Path):
    with pytest.raises(ConfigError, match="hots"):
        load_config(_rig(tmp_path, 'kind = "box-joint-state"\nhots = "x"'))
    with pytest.raises(ConfigError, match="host"):
        load_config(_rig(tmp_path, 'kind = "box-joint-state"'))
    with pytest.raises(ConfigError, match="rate_hz"):
        load_config(_rig(tmp_path, 'kind = "box-joint-state"\nhost = "h"\nrate_hz = 50.0'))


def test_the_rig_toml_streams_the_box_by_default():
    config = load_config(Path(__file__).resolve().parents[1] / "rigs" / "bam_arm.toml")
    kinds = [tap.kind for tap in config.taps]
    assert "box-joint-state" in kinds and "bam-joint-state" not in kinds  # one source per entity path
    box = next(tap for tap in config.taps if tap.kind == "box-joint-state")
    assert box.enabled and box.host == "192.168.1.67"


def test_discovery_names_each_devices_source():
    from data_recorder.discovery import build_discovery

    config = load_config(Path(__file__).resolve().parents[1] / "rigs" / "bam_arm.toml")
    doc = build_discovery(config, {"can_11": 99.5}, 100.0, sources={"can_11": "box cell-3lf70284 (ssh 192.168.1.67)"},
                          links=[{"name": "box cell-3lf70284", "state": "live"}])
    can11 = next(d for d in doc["devices"] if d["key"].endswith("can:11"))
    can12 = next(d for d in doc["devices"] if d["key"].endswith("can:12"))
    assert can11["live"] and can11["source"] == "box cell-3lf70284 (ssh 192.168.1.67)"
    assert can12["source"] is None
    assert doc["links"] == [{"name": "box cell-3lf70284", "state": "live"}]
