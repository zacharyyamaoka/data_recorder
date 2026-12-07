"""The mini PC's real sessions in the catalog: the arm container's log, a session's outcome, the SSH pull, `robot-view --today`.

Fixtures (tests/fixtures/box/) are real files copied from the box on 2026-12-07: two sessions' summary.json + log (one that
found nothing admissible in 6 looks, one that tried once and closed on air), one attempts.jsonl, and 15 lines of the arm
container's log around them. Stdlib + pytest only: no rerun, no network, no box."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

from data_recorder import box_pull, box_sessions, catalog, robot_view

FIXTURES = Path(__file__).parent / "fixtures" / "box"
EMPTY = "pick_loop_full_arm_repick_real_20261207T073600Z"   # session 143: 6 looks, nothing admissible, rc 1
TRIED = "pick_loop_full_arm_repick_real_20261207T090011Z"   # session 184: 1 attempt, the claw closed on air, rc 1


@pytest.fixture
def box_dir(tmp_path: Path) -> Path:
    dest = tmp_path / "minipc"
    shutil.copytree(FIXTURES, dest)
    return dest


@pytest.fixture
def specs(box_dir: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> tuple[catalog.RobotSpec, ...]:
    monkeypatch.setenv("ROBOT_VIEW_CACHE", str(tmp_path / "cache"))
    return (catalog.RobotSpec("bam-arm", "BAM five-bar arm", (catalog.RecorderSource("minipc", box_dir),)),)


# ── the arm container's log ───────────────────────────────────────────────────────────────────────────────────────


def test_arm_log_lines_parse_into_phases():
    phases = box_sessions.read_arm_log(FIXTURES / "arm_log")
    assert len(phases) == 15
    rc = next(p for p in phases if p.number == 143 and p.kind == "rc")
    assert (rc.rc, rc.folder) == (1, EMPTY)
    hold = next(p for p in phases if p.number == 143 and p.kind == "hold")
    assert hold.folder == EMPTY and "devices=" not in hold.text and hold.text == "hand-over hold -> pick (rated25)"
    assert [p.kind for p in phases if p.number == 143] == ["planning", "seed", "memory", "hold", "rc"]
    assert rc.t == pytest.approx(box_sessions.stamp_time("2026-12-07T07:38:00.717798000Z"))


def test_phases_group_by_the_folder_a_session_names_and_survive_a_counter_restart():
    line = '2026-12-07T{}Z arm[run] session {}: {}'
    rows = [line.format("10:00:00.0", 1, "planning"),
            line.format("10:01:00.0", 1, 'hand-over hold -> pick (rated25) {"out": "/home/bam/bam_rig_runs/A"}'),
            line.format("10:02:00.0", 1, "rc 1 (/home/bam/bam_rig_runs/A)"),
            line.format("11:00:00.0", 1, "planning"),  # the container restarted: session 1 again, a new folder
            line.format("11:02:00.0", 1, "rc 0 (/home/bam/bam_rig_runs/B)")]
    grouped = box_sessions.phases_by_folder(box_sessions.parse_arm_line(row) for row in rows)
    assert [p.kind for p in grouped["A"]] == ["planning", "hold", "rc"]
    assert [p.kind for p in grouped["B"]] == ["planning", "rc"] and grouped["B"][-1].rc == 0


# ── one session's outcome ─────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("text, code", [
    ("cluster 1 (1104 cells): NOTHING ADMISSIBLE: 0 planned; #1 at (-0.061, -0.120): the sighting: TOO_WIDE: the sighting is 67.7 mm", "TOO_WIDE"),
    ("NOTHING ADMISSIBLE: 0 planned; #1 at (-0.045, -0.122): the sighting: TOP_OUT_OF_REACH: it lies 72.6 mm tall", "TOP_OUT_OF_REACH"),
    ("NOTHING ADMISSIBLE: 0 planned; #1 at (-0.034, -0.116): OWN_TOP: its own item stands 21.8 mm", "OWN_TOP"),
    ("NOTHING ADMISSIBLE: 8 planned; #1 at (+0.200, -0.070): no yaw / family solves: -88.8 deg fam +1", "NO_SOLUTION"),
    ("NOTHING ADMISSIBLE; #1 at (-0.032, -0.112): pads on the object: at the claw's 31.9 mm opening", "PADS_ON_OBJECT"),
    ("NOTHING ADMISSIBLE in 0 item cluster(s)", "OTHER"),
])
def test_look_reason_is_the_first_candidates_code(text: str, code: str):
    assert box_sessions.look_reason(text) == code


def test_a_session_that_found_nothing_admissible(box_dir: Path):
    phases = box_sessions.phases_by_folder(box_sessions.read_arm_log(box_dir / "arm_log"))
    session = box_sessions.summarise(box_dir / "runs" / EMPTY, phases)
    assert (session.number, session.rc, session.attempts, session.successes) == (143, 1, 0, 0)
    assert session.looks == 6 and session.nothing_admissible == 6
    assert session.refusals == {"TOO_WIDE": 4, "TOP_OUT_OF_REACH": 1, "OWN_TOP": 1}
    assert session.reason == "TOO_WIDE" and session.outcome == "nothing admissible (TOO_WIDE)"
    assert session.start == box_sessions.stamp_time("20261207T073600Z")
    assert session.end == pytest.approx(box_sessions.stamp_time("2026-12-07T07:38:00.717798000Z"))


def test_without_its_log_the_reasons_come_from_attempts_jsonl(box_dir: Path):
    (box_dir / "runs" / f"{EMPTY}.log").unlink()
    session = box_sessions.summarise(box_dir / "runs" / EMPTY)
    assert session.looks == 6 and session.reason == "TOO_WIDE" and session.rc is None  # no container log given: rc unknown


def test_a_session_that_tried_and_closed_on_air(box_dir: Path):
    phases = box_sessions.phases_by_folder(box_sessions.read_arm_log(box_dir / "arm_log"))
    session = box_sessions.summarise(box_dir / "runs" / TRIED, phases)
    assert (session.number, session.rc, session.attempts, session.successes) == (184, 1, 1, 0)
    assert session.failures == {"CLAW_CLOSED_ON_AIR": 1}
    assert session.outcome == "attempted, nothing held (CLAW_CLOSED_ON_AIR)"
    codes = [m["code"] for m in box_sessions.session_moments(session)]
    assert codes[0] == "session.start" and codes[-1] == "session.end" and "pick.attempts" in codes


def test_moments_say_it_in_plain_words_with_the_code_in_brackets(box_dir: Path):
    phases = box_sessions.phases_by_folder(box_sessions.read_arm_log(box_dir / "arm_log"))
    moments = box_sessions.session_moments(box_sessions.summarise(box_dir / "runs" / EMPTY, phases))
    refused = next(m for m in moments if m["code"] == "pick.nothing_admissible")
    assert refused["args"]["reason"] == "TOO_WIDE" and refused["args"]["looks"] == 6 and refused["level"] == "WARN"
    assert refused["text"].startswith("nothing it could pick in 6 of 6 looks, mostly item wider than the open jaws")
    assert refused["text"].endswith("[pick.nothing_admissible: TOO_WIDE]")
    end = moments[-1]
    assert end["code"] == "session.end" and end["level"] == "WARN" and end["args"]["rc"] == 1


def test_sessions_are_cached_and_a_changed_file_is_read_again(box_dir: Path, tmp_path: Path):
    cache = tmp_path / "cache"
    first = box_sessions.sessions(box_dir, cache)
    assert [s.name for s in first] == [EMPTY, TRIED]
    assert box_sessions.sessions(box_dir, cache) == first
    summary = box_dir / "runs" / EMPTY / "summary.json"
    doc = json.loads(summary.read_text())
    doc.update(attempts=2, successes=1)
    summary.write_text(json.dumps(doc))
    again = {s.name: s for s in box_sessions.sessions(box_dir, cache)}
    assert again[EMPTY].attempts == 2 and again[EMPTY].outcome == "picked"


# ── the catalog ──────────────────────────────────────────────────────────────────────────────────────────────────


def test_box_sessions_are_runs_of_the_robot_on_the_wall_clock(specs):
    t0, t1 = catalog.parse_time("2026-12-07T07:30:00Z"), catalog.parse_time("2026-12-07T09:30:00Z")
    items = catalog.timeline("bam-arm", t0, t1, specs=specs, runs=[])
    sessions = [item for item in items if item.kind == "session"]
    assert [item.id for item in sessions] == [EMPTY, TRIED]
    assert sessions[0].label == "session 143: nothing admissible (TOO_WIDE)"
    moments = catalog.events("bam-arm", t0, t1, items=items, specs=specs)
    codes = [(m.code, m.args.get("reason")) for m in moments if m.ref == EMPTY]
    assert codes == [("session.start", None), ("pick.nothing_admissible", "TOO_WIDE"), ("pick.attempts", None), ("session.end", None)]
    assert not catalog.timeline("bam-arm", t1, t1 + 3600, specs=specs, runs=[])


def test_find_session_by_stamp_or_part(specs):
    assert catalog.find_session("20261207T090011Z", specs).id == TRIED
    assert catalog.find_session("073600", specs).id == EMPTY
    assert catalog.find_session("nope", specs) is None


def test_robot_view_run_plans_a_box_session(specs):
    view = robot_view.plan("bam-arm", run="20261207T073600Z", live=False, specs=specs, runs=[])
    assert view.mode == "run" and view.title.endswith(f"session {EMPTY}")
    assert view.focus == (box_sessions.stamp_time("20261207T073600Z"), pytest.approx(box_sessions.stamp_time("2026-12-07T07:38:00.717798000Z")))
    assert [item.id for item in view.sessions] == [EMPTY]
    text = robot_view.describe(view)
    assert "pick.nothing_admissible: TOO_WIDE" in text


# ── robot-view --today ───────────────────────────────────────────────────────────────────────────────────────────


def test_today_answers_in_one_glance(specs, box_dir: Path):
    (box_dir / "box_status.json").write_text(json.dumps({"ok": True, "last_ok": catalog.parse_time("2026-12-07T09:10:00Z"),
                                                         "free_bytes": 92e9, "size_bytes": 248e9}))
    status = {"arm": {"phase": "session 185: planning", "mode": "run", "age_seconds": 3, "stale": False},
              "update_lock": {"phase": "picking (update lock held)"}}
    text = robot_view.today("bam-arm", since=catalog.parse_time("2026-12-07T07:00:00Z"),
                            now=catalog.parse_time("2026-12-07T09:12:00Z"), status=status, specs=specs)
    assert "session 185: planning" in text and "picking (update lock held)" in text
    assert "2 sessions since" in text and "1 pick attempts in 1 of them, 0 picked" in text
    assert "1 of 2 sessions (50 %) ended without trying a pick" in text
    assert "nothing it could pick, mostly item wider than the open jaws  [pick.nothing_admissible: TOO_WIDE]" in text
    assert "rc 1 x2" in text
    assert "92 GB free of 248 GB" in text and "last good pull 2 min ago" in text


def test_today_without_the_status_page_falls_back_to_the_pulled_log(specs):
    text = robot_view.today("bam-arm", since=0, now=catalog.parse_time("2026-12-07T09:03:00Z"), status=None, specs=specs)
    assert "did not answer" in text and "session 185: planning" in text


# ── the SSH pull (a fake box: the commands it would run, never a real one) ───────────────────────────────────────


class FakeBox:
    """Answers the survey from the fixtures and 'rsyncs' by copying them; records every argv so the test can read them."""

    def __init__(self, source: Path, log_lines: list[str]):
        self.source, self.log_lines, self.calls = source, log_lines, []

    def __call__(self, argv, input=None, capture_output=True, timeout=None):
        self.calls.append(list(argv))
        if argv[0] == "ssh":
            names = sorted(p.name for p in (self.source / "runs").iterdir())
            mark = "@@BOX_PULL@@\n"
            out = "1796634000\n" + mark + "/dev/nvme0n1p5 247910334464 150000000000 97657540608 39% /mnt/data\n" + mark
            out += "\n".join(names + ["box_plan_20261207T073600Z", "arm_hold.log"]) + "\n" + mark + "\n".join(self.log_lines) + "\n"
            return subprocess.CompletedProcess(argv, 0, out.encode(), b"")
        assert argv[0] == "rsync"
        dest = Path(argv[-1])
        copied = []
        for entry in input.decode().split():
            source = self.source / "runs" / entry.rstrip("/")
            target = dest / entry.rstrip("/")
            if source.is_dir():
                shutil.copytree(source, target, dirs_exist_ok=True)
            else:
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, target)
            copied.append(entry)
        return subprocess.CompletedProcess(argv, 0, "\n".join(copied).encode(), b"")


def test_pull_is_read_only_low_priority_and_idempotent(tmp_path: Path):
    lines = (FIXTURES / "arm_log" / "arm_20261207.log").read_text().splitlines()
    fake = FakeBox(FIXTURES, lines)
    dest = tmp_path / "minipc"
    result = box_pull.pull(dest, box=box_pull.Box("box", runner=fake), since=box_sessions.stamp_time("20261207T070000Z"))
    assert result.ok and result.synced_sessions == 2 and result.log_lines == 15
    assert (dest / "runs" / EMPTY / "summary.json").exists() and (dest / "runs" / f"{EMPTY}.log").exists()
    assert (dest / "arm_log" / "arm_20261207.log").read_text().splitlines() == lines
    status = json.loads((dest / "box_status.json").read_text())
    assert status["free_bytes"] == 97657540608 and status["size_bytes"] == 247910334464 and status["last_ok"]
    survey, small, big = fake.calls
    remote = survey[-1]
    # read-only on the box: no command that writes, moves or deletes, and everything at the lowest priority
    for word in ("rm ", "mv ", "touch ", "> ", "tee ", "exec ", "restart", "kill", "stop"):
        assert word not in remote
    assert "nice -n 19 ionice -c3 ls" in remote and "balena-engine logs --timestamps" in remote
    for rsync in (small, big):
        assert "--rsync-path=nice -n 19 ionice -c3 rsync" in rsync and any(a.startswith("--bwlimit=") for a in rsync)
        assert not any(a.startswith(("--remove-source-files", "--delete")) for a in rsync)
        assert rsync[-2].startswith("root@box:") and rsync[-2].endswith("/bam_rig_runs/")
    assert "--max-size=1500000" in small and not any(a.startswith("--max-size") for a in big)
    assert "--exclude=looks/*.npz" in big and "--exclude=profile/" in big
    # only the session that made an attempt gets its big files
    assert big[big.index("--files-from=-")] and fake.calls  # (input checked below)

    # a second pull: both sessions final (summary + rc line), so nothing is re-synced and no log line is added twice
    again = box_pull.pull(dest, box=box_pull.Box("box", runner=fake))
    assert again.ok and again.synced_sessions == 0 and again.log_lines == 0
    assert (dest / "arm_log" / "arm_20261207.log").read_text().splitlines() == lines


def test_pull_big_files_only_for_sessions_with_attempts(tmp_path: Path):
    fake = FakeBox(FIXTURES, [])
    inputs = []
    original = fake.__call__

    def spy(argv, input=None, **kwargs):
        if argv[0] == "rsync":
            inputs.append(("--max-size=1500000" in argv, input.decode().split()))
        return original(argv, input=input, **kwargs)

    box_pull.pull(tmp_path / "minipc", box=box_pull.Box("box", runner=spy), since=0)
    small, big = inputs
    assert small[0] and sorted(small[1]) == sorted([f"{EMPTY}/", f"{EMPTY}.log", f"{TRIED}/", f"{TRIED}.log"])
    assert not big[0] and big[1] == [f"{TRIED}/"]


def test_unreachable_box_is_exit_2_and_keeps_the_last_good_status(tmp_path: Path):
    def refuse(argv, **kwargs):
        return subprocess.CompletedProcess(argv, 255, b"", b"ssh: connect to host box port 22222: No route to host")

    dest = tmp_path / "minipc"
    result = box_pull.pull(dest, box=box_pull.Box("box", runner=refuse))
    assert result.unreachable and "No route" in result.unreachable
    assert json.loads((dest / "box_status.json").read_text())["last_ok"] is None


def test_append_log_dedupes_on_the_stamp(tmp_path: Path):
    lines = (FIXTURES / "arm_log" / "arm_20261207.log").read_text().splitlines()
    assert box_pull.append_log(tmp_path, lines[:10])[1] == 10
    newest, added = box_pull.append_log(tmp_path, lines)  # a --since in whole seconds hands back what we have
    assert added == 5 and newest == lines[-1].split(" ", 1)[0]
    assert (tmp_path / "arm_log" / "arm_20261207.log").read_text().splitlines() == lines


# ── the repick importer's wall clock for a session that never attempted ──────────────────────────────────────────


def test_utc_offset_from_the_unclump_rows():
    from data_recorder.adapters.repick import utc_offset

    rows = [json.loads(line) for line in (FIXTURES / "runs" / EMPTY / "attempts.jsonl").read_text().splitlines()]
    offset = utc_offset(rows)
    stamped = [(box_sessions.stamp_time(r["utc"].replace("-", "").replace(":", "")), r["plant_t_s"]) for r in rows if "utc" in r]
    assert stamped, "the fixture has unclump rows"
    for utc, t in stamped:  # never later than any row allows, and within 3 s of the tightest row
        assert t + offset <= utc + 1.0
    assert min(utc + 1.0 - t for utc, t in stamped) - offset == pytest.approx(0.5)
    assert utc_offset([{"event": "empty", "plant_t_s": 1.0}]) is None


def test_empty_looks_of_a_session_without_cycles(box_dir: Path):
    from data_recorder.adapters import repick

    run = repick.read(box_dir / "runs" / EMPTY)
    assert run.cycles == [] and run.wall_offset is not None  # placed on the wall clock by its unclump rows
    looks = repick.empty_looks(run)
    assert [number for _, number, _ in looks] == [1, 2, 3, 4, 5, 6]
    assert all(text.startswith(f"look {n}: NOTHING ADMISSIBLE") for _, n, text in looks)
    assert [t for t, _, _ in looks] == sorted(t for t, _, _ in looks)
