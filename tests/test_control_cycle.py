"""control_cycle: the real arm's control-loop health per session, from synthetic board timelines (no archive, no box)."""

from __future__ import annotations

import json
import os
import shutil
from pathlib import Path

import numpy as np
import pytest

from data_recorder import catalog, control_cycle, robot_view
from data_recorder.config import ControlCycleConfig, ConfigError, load_config

COLUMNS = ["t_s", "J2_mode", "C1_mode", "exchange_s"]
GATES = ControlCycleConfig()


def steady_ticks(count: int, tick_ms: float = 20.0) -> np.ndarray:
    return np.arange(count) * tick_ms / 1000.0


def with_stalls(count: int, stall_at: list[int], stall_ms: float) -> np.ndarray:
    """Steady 20 ms ticks, each index in `stall_at` arriving `stall_ms` late (and every tick after it shifted)."""
    periods = np.full(count - 1, 20.0)
    for index in stall_at:
        periods[index] = stall_ms
    return np.concatenate([[0.0], np.cumsum(periods)]) / 1000.0


# ── the functional core ────────────────────────────────────────────────────────────────────────────────────────────


def test_a_steady_loop_is_green():
    cycle = control_cycle.measure(steady_ticks(1000), np.full(1000, 0.005), 20.0)
    assert cycle.measured and cycle.ticks == 1000
    assert cycle.late_ticks == 0 and cycle.late_fraction == 0.0 and cycle.longest_late_run == 0
    assert cycle.tick_period_p50_ms == pytest.approx(20.0) and cycle.tick_period_max_ms == pytest.approx(20.0)
    assert cycle.exchange_p99_ms == pytest.approx(5.0) and cycle.late_threshold_ms == 25.0
    verdict = control_cycle.grade(cycle, GATES)
    assert verdict.level == "green" and verdict.event_level == "INFO"
    assert "0.0 % of ticks late (>25 ms)" in control_cycle.sentence(cycle, verdict) and "normal" in control_cycle.sentence(cycle, verdict)


def test_late_fraction_and_the_longest_run_of_late_ticks():
    # 1001 ticks = 1000 periods: 40 late, 6 of them back to back
    stalls = [100, 101, 102, 103, 104, 105] + list(range(200, 900, 21))[:34]
    cycle = control_cycle.measure(with_stalls(1001, stalls, 30.0), None, 20.0)
    assert cycle.late_ticks == 40 and cycle.late_fraction == pytest.approx(0.04)
    assert cycle.longest_late_run == 6
    assert cycle.exchange_p99_ms is None and "no exchange_s column" in cycle.note
    verdict = control_cycle.grade(cycle, GATES)
    gates = {gate.name: gate.level for gate in verdict.gates}
    assert gates == {"late_ticks": "yellow", "tick_tail": "green", "usb_round_trip": "unknown"}
    assert verdict.level == "yellow" and verdict.event_level == "WARN"


def test_a_blocked_loop_is_red_on_its_tail():
    # one 120 ms stall in 2000 ticks: hardly any late ticks, but a p99.9 over 80 ms only if the stalls repeat
    cycle = control_cycle.measure(with_stalls(2000, [500, 900, 1300], 120.0), np.full(2000, 0.005), 20.0)
    assert cycle.tick_period_max_ms == pytest.approx(120.0)
    assert cycle.tick_period_p999_ms > 80.0
    verdict = control_cycle.grade(cycle, GATES)
    assert verdict.level == "red" and verdict.event_level == "ERROR"
    assert "BLOCKED (tick period p99.9)" in control_cycle.sentence(cycle, verdict)


def test_a_slow_usb_round_trip_is_its_own_gate():
    exchange = np.full(1000, 0.005)
    exchange[::50] = 0.012  # 2 % of exchanges at 12 ms -> p99 12 ms
    cycle = control_cycle.measure(steady_ticks(1000), exchange, 20.0)
    verdict = control_cycle.grade(cycle, GATES)
    assert {gate.name: gate.level for gate in verdict.gates}["usb_round_trip"] == "yellow" and verdict.level == "yellow"


@pytest.mark.parametrize("ticks", [np.array([]), np.array([0.0]), steady_ticks(49)])
def test_an_empty_or_short_session_never_reads_as_healthy(ticks):
    cycle = control_cycle.measure(ticks, np.full(ticks.size, 0.005), 20.0)
    assert not cycle.measured and cycle.late_fraction is None and f"only {ticks.size} ticks" in cycle.note
    verdict = control_cycle.grade(cycle, GATES)
    assert verdict.level == "unknown" and verdict.event_level == "WARN"
    assert all(gate.level == "unknown" for gate in verdict.gates)
    assert "not known to be healthy" in control_cycle.sentence(cycle, verdict)


def test_board_timeline_columns_and_a_missing_time_column():
    trace = np.column_stack([steady_ticks(200), np.full(200, 10.0), np.full(200, 10.0), np.full(200, 0.006)])
    cycle = control_cycle.measure_board_timeline(trace, COLUMNS, 20.0)
    assert cycle.measured and cycle.exchange_p50_ms == pytest.approx(6.0)
    assert not control_cycle.measure_board_timeline(trace[:, 1:], COLUMNS[1:], 20.0).measured


def test_combine_pools_late_ticks_and_skips_unmeasured_sessions():
    clean = control_cycle.measure(steady_ticks(1001), np.full(1001, 0.005), 20.0)
    late = control_cycle.measure(with_stalls(1001, list(range(0, 1000, 10)), 30.0), np.full(1001, 0.005), 20.0)  # 10 % late
    empty = control_cycle.measure([], None, 20.0)
    day = control_cycle.combine([clean, late, empty])
    assert day.sessions == 2 and day.ticks == 2002 and day.late_ticks == 100 and day.late_fraction == pytest.approx(0.05)
    assert not control_cycle.combine([empty]).measured


# ── the gates come from the rig TOML ─────────────────────────────────────────────────────────────────────────────────


def test_rig_toml_control_cycle_table(tmp_path: Path):
    rig = tmp_path / "rig.toml"
    rig.write_text("[control_cycle]\nred_late_percent = 4\nmin_ticks = 10\n")
    gates = load_config(rig).control_cycle
    assert gates.red_late_percent == 4.0 and gates.min_ticks == 10 and gates.yellow_late_percent == 3.0
    rig.write_text("[control_cycle]\nred_late_pct = 4\n")
    with pytest.raises(ConfigError, match="red_late_pct"):
        load_config(rig)
    assert load_config(Path(__file__).parents[1] / "rigs" / "bam_arm.toml").control_cycle == ControlCycleConfig()


# ── the I/O shell: a pulled session folder, the trend, the event ──────────────────────────────────────────────────────

FIXTURES = Path(__file__).parent / "fixtures" / "box"
NOW = 1796669999.0  # 2026-12-07T19:59:59Z


def make_session(runs: Path, stamp: str, ticks: np.ndarray | None, end: float) -> Path:
    folder = runs / f"pick_loop_full_arm_repick_real_{stamp}"
    folder.mkdir(parents=True)
    (folder / "summary.json").write_text(json.dumps({"attempts": 0}))
    (folder / "pick_loop.json").write_text(json.dumps({"exchange_budget": {"tick_ms": 20.0}}))
    if ticks is not None:
        trace = np.column_stack([ticks, np.full(ticks.size, 10.0), np.full(ticks.size, 10.0), np.full(ticks.size, 0.005)])
        np.savez(folder / "board_timeline.npz", trace=trace, columns=np.array(COLUMNS))
    for path in folder.iterdir():
        os.utime(path, (end, end))
    return folder


def test_update_appends_once_per_session_and_emits_only_recent_ones(tmp_path: Path):
    dest = tmp_path / "minipc"
    runs = dest / "runs"
    make_session(runs, "20261207T100000Z", steady_ticks(500), NOW - 3 * 3600)                       # old, green
    make_session(runs, "20261207T195500Z", with_stalls(1001, list(range(0, 1000, 10)), 30.0), NOW - 60)  # recent, 10 % late: red
    make_session(runs, "20261207T195700Z", steady_ticks(10), NOW - 30)                               # recent, too short
    sent = []
    added = control_cycle.update(dest, gates=GATES, emit=lambda *event: sent.append(event), now=NOW)
    assert [row["session"][-16:] for row in added] == ["20261207T100000Z", "20261207T195500Z", "20261207T195700Z"]
    assert [(code, level) for code, _text, level, _wall, _args in sent] == [("control.jitter", "ERROR"), ("control.jitter", "WARN")]
    code, text, level, wall, args = sent[0]
    assert wall == pytest.approx(NOW - 60) and args["verdict"] == "red" and args["late_percent"] == 10.0
    assert "10.0 % of ticks late" in text
    # idempotent: a second run (a re-pull) adds no row and sends no event
    assert control_cycle.update(dest, gates=GATES, emit=lambda *event: sent.append(event), now=NOW + 1) == []
    assert len(sent) == 2 and len((dest / control_cycle.TREND_FILE).read_text().splitlines()) == 3
    trend = control_cycle.read_trend(dest)
    assert control_cycle.cycle_of(trend["pick_loop_full_arm_repick_real_20261207T195700Z"]).measured is False


def test_a_running_session_waits_and_an_old_one_without_a_timeline_is_recorded_as_no_data(tmp_path: Path):
    dest = tmp_path / "minipc"
    running = make_session(dest / "runs", "20261207T195800Z", None, NOW - 10)
    (running / "summary.json").unlink()
    make_session(dest / "runs", "20261207T120000Z", None, NOW - 7 * 3600)
    added = control_cycle.update(dest, gates=GATES, now=NOW)
    assert [row["session"][-16:] for row in added] == ["20261207T120000Z"]
    assert not added[0]["measured"] and "no board_timeline.npz" in added[0]["note"]


@pytest.fixture
def specs(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> tuple[catalog.RobotSpec, ...]:
    monkeypatch.setenv("ROBOT_VIEW_CACHE", str(tmp_path / "cache"))
    dest = tmp_path / "minipc"
    shutil.copytree(FIXTURES, dest)
    return (catalog.RobotSpec("bam-arm", "BAM five-bar arm", (catalog.RecorderSource("minipc", dest),)),)


def test_today_prints_one_control_loop_line(specs):
    dest = specs[0].recorders[0].dir
    runs = dest / "runs"
    for name, ticks in (("pick_loop_full_arm_repick_real_20261207T073600Z", steady_ticks(1000)),
                        ("pick_loop_full_arm_repick_real_20261207T090011Z", with_stalls(1001, list(range(0, 1000, 25)), 30.0))):
        trace = np.column_stack([ticks, np.full(ticks.size, 10.0), np.full(ticks.size, 10.0), np.full(ticks.size, 0.007)])
        np.savez(runs / name / "board_timeline.npz", trace=trace, columns=np.array(COLUMNS))
        (runs / name / "pick_loop.json").write_text(json.dumps({"exchange_budget": {"tick_ms": 20.0}}))
    assert len(control_cycle.update(dest, now=NOW)) == 2
    text = robot_view.today("bam-arm", since=catalog.parse_time("2026-12-07T07:00:00Z"),
                            now=catalog.parse_time("2026-12-07T09:12:00Z"), status=None, specs=specs)
    line = next(line for line in text.splitlines() if "Control loop" in line)
    # 40 late of 1999 periods pooled = 2.0 %: under the 3 % yellow band
    assert "2.0 % of ticks late (>25 ms)" in line and "USB round trip p99 7.0 ms - normal" in line
    assert line.startswith("  Control loop  2.0 % of ticks late")
    assert "over 2 sessions (1 green, 1 yellow)" in text
    worst = next(line for line in text.splitlines() if "20261207T090011Z: " in line)
    assert worst.strip().startswith("yellow") and "4.0 % of ticks late (>25 ms)" in worst and "degraded (ticks late (>25 ms))" in worst


def test_run_shows_the_sessions_record(specs):
    dest = specs[0].recorders[0].dir
    folder = dest / "runs" / "pick_loop_full_arm_repick_real_20261207T073600Z"
    ticks = steady_ticks(300)
    trace = np.column_stack([ticks, np.full(300, 10.0), np.full(300, 10.0), np.full(300, 0.005)])
    np.savez(folder / "board_timeline.npz", trace=trace, columns=np.array(COLUMNS))
    view = robot_view.plan("bam-arm", run="20261207T073600Z", live=False, specs=specs)
    text = robot_view.describe(view, moments=False)
    assert "control control loop: 0.0 % of ticks late (>25 ms)" in text and "[control.jitter: green]" in text
    assert "300 ticks at 20 ms" in text  # measured now (not in the trend yet), assumed tick_ms said
