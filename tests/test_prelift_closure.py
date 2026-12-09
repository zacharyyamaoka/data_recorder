"""A lift-start boundary must not leak any lift measurements into the close metric."""
import json

import numpy as np
import pytest

from data_recorder.cli import main


def evaluate(tmp_path, capsys, *, change=None, post=3.0):
    row = {"cycle": 1, "close": {"torque_cap_nm": 1.0},
           "legs": [{"name": "grasp->lift", "t0": 10.0, "t1": 10.3}],
           "session": {"measured_held_at_lift_top": True}}
    (tmp_path / "attempts.jsonl").write_text(json.dumps(row))
    # The -20 ms reply repeats a stale value. The exact lift-start sample belongs to the lift.
    times = np.array([-140, -120, -80, -60, -40, -20, 0, 60, 120, 180]) / 1000 + 10
    fields = dict(t_s=times, gap_mm=[41., 25., 19., 18.9, 18.8, 11., post, post, post, post],
                  torque_nm=np.full(10, -.8), mode=np.full(10, 10), fault=np.full(10, 102),
                  cmd_position_board_rad=np.full(10, -.2), reply_late=[0, 0, 0, 0, 0, 1, 0, 0, 0, 0])
    if change:
        field, index, value = change
        fields[field][index] = value
    np.savez(tmp_path / "claw_timeline.npz", columns=list(fields), trace=np.column_stack(list(fields.values())))
    assert main(["lift-slip", str(tmp_path)]) == 0
    lift, = json.loads(capsys.readouterr().out)["lifts"]
    assert lift["held"] and not lift["flagged"]
    return lift["pre_lift"]


def test_only_final_three_fresh_loaded_samples_before_lift(tmp_path, capsys):
    result = evaluate(tmp_path, capsys)
    assert result == evaluate(tmp_path, capsys, post=37.)
    assert result["closing_mm_s"] == pytest.approx(5)
    assert result["span_ms"] == pytest.approx(40)
    assert result["last_age_ms"] == pytest.approx(40)
    assert evaluate(tmp_path, capsys, change=("gap_mm", 4, 19.1))["closing_mm_s"] == pytest.approx(-2.5)


@pytest.mark.parametrize("change", [
    ("reply_late", 4, 1), ("mode", 3, 1), ("fault", 3, 34), ("cmd_position_board_rad", 4, 0.1),
    ("gap_mm", 3, np.nan), ("torque_nm", 3, -.799), ("t_s", 3, 9.92),
])
def test_missing_or_invalid_samples_are_unscored(tmp_path, capsys, change):
    result = evaluate(tmp_path, capsys, change=change)
    assert result["closing_mm_s"] is None and result["reason"]
