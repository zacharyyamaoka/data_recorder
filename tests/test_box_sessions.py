"""The mini PC's real sessions in the catalog: the arm container's log, a session's outcome, the SSH pull, `robot-view --today`.

Fixtures (tests/fixtures/box/) are real files copied from the box on 2026-12-07: two sessions' summary.json + log (one that
found nothing admissible in 6 looks, one that tried once and closed on air), one attempts.jsonl, and 15 lines of the arm
container's log around them. Stdlib + pytest only: no rerun, no network, no box."""

from __future__ import annotations

import dataclasses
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


# ── 2026-12-08: the clutter chooser numbers its candidates (#204 ...), PAUSE-stopped sessions, sessions that end at planning ──

# one verbatim `[repick look]` line per first-candidate wording seen on the box 2026-12-05..08, with the code it must get
REAL_LOOKS = [tuple(row.split("\t", 1)) for row in (FIXTURES / "refused_looks_real.tsv").read_text().splitlines() if row]
ARM = "2026-12-08T{}Z arm[run] session {}: {}"
PAUSE_RC = ("2026-12-08T16:23:56.508485000Z arm[run] session 13: rc 1, never flew (REFUSED: --session-stop-file: /data/runs/PAUSE exists at "
            "the cycle boundary after 0 cycles (0 held at the lift top): the session ends here)")
WORDY_RC = ("2026-12-08T01:29:17.659022000Z arm[run] session 5: rc 1, 0 attempts - nothing admissible: the view holds only items it cannot "
            "grasp (6 looks, 6 NOTHING ADMISSIBLE, 0 cycles refused before a close; last: J1: NOTHING ADMISSIBLE in 3 item cluster(s) of 3: "
            "cluster 1 (1160 cells, 19.7 mm) at (+0.006, -0.080): NOTHING ADMISSIBLE: 8 planned, 16 refused before planning; #2) "
            "(/home/bam/bam_rig_runs/pick_loop_full_arm_repick_real_20261208T012712Z)")
PLAN_END = ("2026-12-08T17:46:20.455909000Z arm[run] session 8: nothing admissible to plan "
            "(/home/bam/bam_rig_runs/pick_loop_full_arm_repick_plan_20261208T174519Z.log) - ARM_BELT=off")
LOOK_REFUSED = ("2026-12-08T16:15:21.650184000Z arm[run] session 1: nothing admissible to plan (look: look refused (belt): "
                "/home/bam/bam_rig_runs/pick_loop_full_arm_background_20261208T161503Z/background.npz: 561.6 mm under C1 at (420, 10) mm, "
                "tilted 1.13 deg; 1.40 deg from the hand) - no belt step on a refused look")
PLAN_LOG = "pick_loop_full_arm_repick_plan_20261208T174519Z.log"
# verbatim from a plan-only run's log (2026-12-08T17:05Z), cut at 300 characters
PLAN_LOG_REFUSED = ("first grasp, the sighting: sighting belt_items_unknown: 26.0 x 144.7 mm, top 34.02 mm over the measured belt (20.7 over "
                    "its own; belt residual +13.32 mm), lying [top from its depth, confidence 0.716: no see-through signature: its top 1 % "
                    "22.4 mm stands 1.7 mm over its depth top (under 6)] - REFUSED BELT_RESIDUAL: the belt at its footprint stands +13.32 mm")


@pytest.mark.parametrize("code, line", REAL_LOOKS, ids=[f"{n}-{code}" for n, (code, _line) in enumerate(REAL_LOOKS)])
def test_a_real_refused_look_gets_its_first_listed_candidates_code(code: str, line: str):
    assert box_sessions.look_reason(line) == code


def test_the_fixture_of_real_looks_covers_the_shapes_seen_on_the_box():
    assert len(REAL_LOOKS) >= 18 and {"CLUTTER_NOT_AN_ITEM", "EXCLUDED_AFTER_AIR_CLOSES", "J1_RANGE", "SELF_COLLISION"} <= {c for c, _ in REAL_LOOKS}


@pytest.mark.parametrize("text, code", [
    ("NOTHING ADMISSIBLE: 4 planned, 9 refused before planning; #186 at (+0.074, -0.187): no yaw / family solves: -90.0 deg fam +1: "
     "the five-bar does not reach the grasp ; #96 at (+0.086, -0.191): no yaw / ", "OUT_OF_REACH"),
    ("NOTHING ADMISSIBLE: 4 planned, 9 refused before planning; #103 at (-0.1, -0.2): no yaw / family solves: -0.0 deg fam +1: J1 24.03 deg "
     "outside [-40, 20] (grasp c; #7 at (0.0, 0.0): OWN_TOP: its own", "J1_RANGE"),
    # a wording nobody coded yet stays OTHER: never folded into a neighbouring reason
    ("NOTHING ADMISSIBLE: 1 planned, 2 refused before planning; #7 at (-0.1, -0.2): a brand new sentence from the planner; #8 at (0.0, 0.0): OWN_TOP: x", "OTHER"),
    ("NOTHING ADMISSIBLE: 1 planned; #7 at (-0.1, -0.2): no yaw / family solves: 5.0 deg fam +1: a brand new sub-reason", "NO_SOLUTION"),
])
def test_look_reason_for_wordings_without_a_first_candidate_fixture(text: str, code: str):
    assert box_sessions.look_reason(text) == code


def test_every_code_a_real_look_gets_has_plain_words_of_its_own():
    for code in sorted({code for code, _line in REAL_LOOKS} | {"OUT_OF_REACH", "BELT_RESIDUAL", "LOOK_REFUSED_BELT", "PLAN_LOG_NOT_PULLED",
                                                              "NO_REASON_STATED"}):
        assert box_sessions.reason_words(code) != code.replace("_", " ").lower(), code


def test_the_session_cache_was_invalidated_with_the_new_codes():
    assert box_sessions.CACHE_SCHEMA >= 4  # schema 3 rows hold OTHER for every #204-style look


def _session_folder(dest: Path, name: str, *, log: str = "", attempts: list[dict] | None = None, summary: dict | None = None) -> Path:
    folder = dest / "runs" / name
    folder.mkdir(parents=True)
    (folder / "summary.json").write_text(json.dumps({"schema": "bam-rack-twin/pick-loop-v1-summary", "result": "complete", "attempts": 0,
                                                     "successes": 0, **(summary or {})}))
    if attempts is not None:
        (folder / "attempts.jsonl").write_text("".join(json.dumps(row) + "\n" for row in attempts))
    (dest / "runs" / f"{name}.log").write_text(log)
    return folder


def test_looks_count_every_look_not_only_the_refused_ones(tmp_path: Path):
    # WHY: since next8x the session log writes a `[repick look]` line only for a NOTHING ADMISSIBLE look, so "53 of 53 looks"
    # was always 100 %; a look that led to a cycle is a row in attempts.jsonl
    name = "pick_loop_full_arm_repick_real_20261208T174137Z"
    folder = _session_folder(tmp_path, name, log=REAL_LOOKS[0][1] + "\n", summary={"attempts": 2, "successes": 1},
                             attempts=[{"cycle": 1, "look_number": 1, "outcome": "missed"}, {"event": "j1_tracking"},
                                       {"event": "empty", "refused": "NOTHING ADMISSIBLE: 18 planned, 5 refused before planning; #"},
                                       {"cycle": 2, "look_number": 3, "outcome": "success"}])
    session = box_sessions.summarise(folder)
    assert (session.looks, session.nothing_admissible) == (3, 1) and session.refusals == {REAL_LOOKS[0][0]: 1}


def test_an_rc_line_with_the_boxs_words_is_still_an_rc_line():
    paused = box_sessions.parse_arm_line(PAUSE_RC)
    assert (paused.kind, paused.rc, paused.folder) == ("rc", 1, None)
    assert paused.note.startswith("never flew (REFUSED: --session-stop-file: /data/runs/PAUSE exists")
    wordy = box_sessions.parse_arm_line(WORDY_RC)
    assert (wordy.kind, wordy.rc, wordy.folder) == ("rc", 1, "pick_loop_full_arm_repick_real_20261208T012712Z")
    assert wordy.note.startswith("0 attempts - nothing admissible: the view holds only items it cannot grasp")
    plain = box_sessions.parse_arm_line(ARM.format("17:48:00.0", 9, "rc 0 (/home/bam/bam_rig_runs/pick_loop_full_arm_repick_real_20261208T174625Z)"))
    assert (plain.kind, plain.rc, plain.folder, plain.note) == ("rc", 0, "pick_loop_full_arm_repick_real_20261208T174625Z", None)


def test_a_session_stopped_by_the_pause_file_says_so(tmp_path: Path):
    name = "pick_loop_full_arm_repick_real_20261208T162204Z"
    folder = _session_folder(tmp_path, name, attempts=[])
    lines = [ARM.format("16:22:04.0", 13, "planning"),
             ARM.format("16:22:40.0", 13, 'hand-over hold -> pick (rated25) {"out": "/home/bam/bam_rig_runs/%s"}' % name), PAUSE_RC]
    phases = box_sessions.phases_by_folder(box_sessions.parse_arm_line(line) for line in lines)
    session = box_sessions.summarise(folder, phases)
    assert session.rc == 1 and session.outcome == "held by PAUSE before the first cycle"
    assert "REFUSED: --session-stop-file: /data/runs/PAUSE exists" in session.end_note  # the box's own words, kept whole
    end = box_sessions.session_moments(session)[-1]
    assert "held by PAUSE before the first cycle (rc 1)" in end["text"]
    # a session PAUSE stopped after it picked is still a session that picked
    picked = dataclasses.replace(session, attempts=3, successes=1)
    assert picked.outcome == "picked"


def test_a_session_that_ends_at_planning_is_parsed_with_its_plan_log():
    ended = box_sessions.parse_arm_line(PLAN_END)
    assert (ended.kind, ended.number, ended.plan_log, ended.folder) == ("nothing_to_plan", 8, PLAN_LOG, None)
    refused = box_sessions.parse_arm_line(LOOK_REFUSED)
    assert (refused.kind, refused.number, refused.plan_log) == ("nothing_to_plan", 1, None)


def _planning_dest(tmp_path: Path) -> Path:
    """An arm log with five starts: session 1's look is refused, 7 flies (folder + rc), 8 ends at planning, 9 ends at planning
    with no reason in its plan log, 10 only starts."""
    dest = tmp_path / "minipc"
    flew = "pick_loop_full_arm_repick_real_20261208T174137Z"
    _session_folder(dest, flew, summary={"attempts": 2, "successes": 1})
    lines = [ARM.format("16:15:03.0", 1, "planning"), LOOK_REFUSED,
             ARM.format("17:41:37.0", 7, "planning"),
             ARM.format("17:42:10.0", 7, 'hand-over hold -> pick (rated25) {"out": "/home/bam/bam_rig_runs/%s"}' % flew),
             ARM.format("17:45:10.0", 7, f"rc 0 (/home/bam/bam_rig_runs/{flew})"),
             ARM.format("17:45:19.0", 8, "planning"), PLAN_END,
             ARM.format("17:47:00.0", 9, "planning"),
             ARM.format("17:47:50.0", 9, "nothing admissible to plan (/home/bam/bam_rig_runs/pick_loop_full_arm_repick_plan_20261208T174700Z.log) - ARM_BELT=off"),
             ARM.format("17:48:30.0", 10, "planning")]
    (dest / "arm_log").mkdir()
    (dest / "arm_log" / "arm_20261208.log").write_text("\n".join(lines) + "\n")
    return dest


def test_every_start_in_the_arm_log_is_a_session_with_how_it_ended(tmp_path: Path):
    dest = _planning_dest(tmp_path)
    starts = box_sessions.session_starts(box_sessions.read_arm_log(dest / "arm_log"))
    assert [(start.number, start.ended) for start in starts] == [(1, "nothing_to_plan"), (7, "folder"), (8, "nothing_to_plan"),
                                                               (9, "nothing_to_plan"), (10, None)]
    assert starts[1].folder == "pick_loop_full_arm_repick_real_20261208T174137Z"
    assert starts[2].t == box_sessions.stamp_time("2026-12-08T17:45:19.0Z") and starts[2].end == box_sessions.stamp_time("2026-12-08T17:46:20.455909000Z")


def test_a_planning_end_reads_its_reason_from_the_box_and_never_guesses_one(tmp_path: Path):
    dest = _planning_dest(tmp_path)
    ends = box_sessions.planning_ends(dest)
    assert [(end.number, end.reason) for end in ends] == [(1, "LOOK_REFUSED_BELT"), (8, "PLAN_LOG_NOT_PULLED"), (9, "PLAN_LOG_NOT_PULLED")]
    assert "look refused (belt)" in ends[0].words and ends[1].words.endswith("ARM_BELT=off")
    # once the pull brings the plan logs: the reason the log states, or that it states none
    (dest / "runs" / PLAN_LOG).write_text("[look] robot mask before the session\n" + PLAN_LOG_REFUSED + "\n")
    (dest / "runs" / "pick_loop_full_arm_repick_plan_20261208T174700Z.log").write_text('first grasp, the sighting: x - COMPUTED: y\n{\n "result": "plan only"\n}\n')
    assert [end.reason for end in box_sessions.planning_ends(dest)] == ["LOOK_REFUSED_BELT", "BELT_RESIDUAL", "NO_REASON_STATED"]


# ── the pull also brings the small plan logs ─────────────────────────────────────────────────────────────────────


def test_the_plan_log_pattern_takes_the_log_and_never_the_plan_folder():
    assert box_pull.PLAN_LOG.match(PLAN_LOG)
    for name in (PLAN_LOG.removesuffix(".log"),  # the plan run's folder holds an 11 MB profile trace: never pulled
                 "box_plan_20261207T073600Z", "arm_hold.log", f"{EMPTY}.log", "look_20261208T161503Z.log"):
        assert not box_pull.PLAN_LOG.match(name), name


def test_pull_brings_plan_logs_as_small_files_and_stops_asking_once_they_settled(tmp_path: Path):
    source = tmp_path / "box"
    shutil.copytree(FIXTURES, source)
    recent, old = "pick_loop_full_arm_repick_plan_20261207T083000Z.log", "pick_loop_full_arm_repick_plan_20261206T010000Z.log"
    for name in (recent, old):
        (source / "runs" / name).write_text(PLAN_LOG_REFUSED + "\n")
    (source / "runs" / recent.removesuffix(".log")).mkdir()  # its folder is listed too and must be left on the box
    fake = FakeBox(source, [])
    inputs = []

    def spy(argv, input=None, **kwargs):
        if argv[0] == "rsync":
            inputs.append(("--max-size=1500000" in argv, input.decode().split()))
        return fake(argv, input=input, **kwargs)

    dest = tmp_path / "minipc"
    result = box_pull.pull(dest, box=box_pull.Box("box", runner=spy), since=box_sessions.stamp_time("20261207T070000Z"))
    assert result.ok and result.synced_sessions == 2 and result.plan_logs == 1  # sessions are counted as before
    small = inputs[0]
    assert small[0] and recent in small[1] and old not in small[1] and recent.removesuffix(".log") + "/" not in small[1]
    assert (dest / "runs" / recent).read_text().startswith("first grasp") and not (dest / "runs" / recent.removesuffix(".log")).exists()
    # FakeBox's clock (1796634000 = 09:00Z) is 30 min after the log's stamp: it has settled, so the next pull does not ask for it again
    inputs.clear()
    box_pull.pull(dest, box=box_pull.Box("box", runner=spy))
    assert not any(recent in names for _small, names in inputs)


# ── wave 2: attempt failures in plain words, and a plan log that will never be pulled ────────────────────────────

# every failure detail the pulled sessions' summary.json carried by 2026-12-08 (2116 session entries; numbers vary, shapes do not):
# 6160 closed on air, 36 dropped at the lift, 33 plant trips, 3 with no cause named, 1 first-grasp stop
REAL_FAILURES = [
    ("grasp: full close: the claw stopped at 10.6 mm - claw/closed on air (jaw 0.002 of the span from its target)", "CLAW_CLOSED_ON_AIR"),
    ("grasp: dropped during the lift (no hold)", "DROPPED_DURING_THE_LIFT_NO_HOLD"),
    ("tracking: plant trip", "PLANT_TRIP"),
    ("grasp: None", "NONE"),
    ("tracking: FirstGraspStopped at first grasp", "FIRSTGRASPSTOPPED_AT_FIRST_GRASP"),
]


@pytest.mark.parametrize("detail,code", REAL_FAILURES)
def test_every_attempt_failure_seen_on_the_box_has_plain_words_of_its_own(detail: str, code: str):
    summary = {"failures": {"details": {detail: 2, "grasp: no item": 5}}}
    assert box_sessions.attempt_failures(summary) == {code: 2}  # the codes are unchanged; a `no item` look is not an attempt
    words = box_sessions.failure_words(code, box_sessions.attempt_failure_said(summary).get(code))
    assert words != code.replace("_", " ").lower() and not words.isupper()  # a phrase somebody wrote, not the code spelled out


def test_an_attempt_failure_nobody_worded_is_printed_as_the_box_wrote_it(tmp_path: Path):
    summary = {"attempts": 3, "successes": 0,
               "failures": {"details": {"grasp: wedged under the guard (J2 stalled)": 2, "grasp: dropped during the lift (no hold)": 1}}}
    assert box_sessions.attempt_failure_said(summary) == {"WEDGED_UNDER_THE_GUARD_J2_STALLED": "wedged under the guard (J2 stalled)",
                                                          "DROPPED_DURING_THE_LIFT_NO_HOLD": "dropped during the lift (no hold)"}
    assert box_sessions.failure_words("WEDGED_UNDER_THE_GUARD_J2_STALLED", "wedged under the guard (J2 stalled)") == "wedged under the guard (J2 stalled)"
    assert box_sessions.failure_words("WEDGED_UNDER_THE_GUARD_J2_STALLED") == "WEDGED_UNDER_THE_GUARD_J2_STALLED"  # no words kept: the code, unchanged
    assert box_sessions.failure_words("DROPPED_DURING_THE_LIFT_NO_HOLD", "dropped during the lift (no hold)") == "the claw was empty after the lift (nothing held)"
    # the session carries the box's words, through the cache and into its moment
    name = "pick_loop_full_arm_repick_real_20261208T172831Z"
    _session_folder(tmp_path, name, summary=summary)
    session = box_sessions.sessions(tmp_path, cache=tmp_path / "cache")[0]
    again = box_sessions.sessions(tmp_path, cache=tmp_path / "cache")[0]  # read back from the cache
    assert session == again and session.failure_said["WEDGED_UNDER_THE_GUARD_J2_STALLED"] == "wedged under the guard (J2 stalled)"
    tried = next(row for row in box_sessions.session_moments(session) if row["code"] == "pick.attempts")
    assert "2 x wedged under the guard (J2 stalled)" in tried["text"] and "1 x the claw was empty after the lift (nothing held)" in tried["text"]
    assert "no hold" not in tried["text"]
    assert box_sessions.CACHE_SCHEMA >= 5  # schema 4 rows carry no failure_said


def test_a_plan_log_older_than_the_pull_window_is_not_called_not_pulled_yet(tmp_path: Path):
    dest = _planning_dest(tmp_path)
    # the pull never asks for anything stamped before its floor (box_pull's state `since`): 17:46:00Z here, between the two plan logs
    (dest / ".box_pull_state.json").write_text(json.dumps({"since": box_sessions.stamp_time("2026-12-08T17:46:00.0Z")}))
    ends = box_sessions.planning_ends(dest)
    assert [(end.number, end.reason) for end in ends] == [(1, "LOOK_REFUSED_BELT"), (8, "PLAN_LOG_BEFORE_PULL_WINDOW"), (9, "PLAN_LOG_NOT_PULLED")]
    assert box_sessions.reason_words("PLAN_LOG_BEFORE_PULL_WINDOW") == "reason not read: its plan log is not pulled (older than the pull window)"
    assert "yet" in box_sessions.reason_words("PLAN_LOG_NOT_PULLED")  # inside the window it may still arrive
    # a log that IS here is read whatever its age
    (dest / "runs" / PLAN_LOG).write_text(PLAN_LOG_REFUSED + "\n")
    assert [end.reason for end in box_sessions.planning_ends(dest)][1] == "BELT_RESIDUAL"
    # no pull state at all (a hand-copied folder): the floor is not known, so nothing is claimed about a window
    (dest / "runs" / PLAN_LOG).unlink()
    (dest / ".box_pull_state.json").unlink()
    assert [end.reason for end in box_sessions.planning_ends(dest)][1] == "PLAN_LOG_NOT_PULLED"
