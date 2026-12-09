"""End-to-end checks of the offline rule on a recorded lift, with no device dependencies."""
import json

import numpy as np
import pytest

from data_recorder.cli import main


def write_run(folder, *, drop=2.1, torque=-0.8, at_ms=160, held=False, last_ms=200):
    attempt = {
        "cycle": 6,
        "close": {"torque_cap_nm": 1.0},
        "session": {"measured_held_at_lift_top": held},
        "legs": [{"name": "grasp->lift (slow)", "t0": 10.0, "t1": 10.4}],
    }
    (folder / "attempts.jsonl").write_text(json.dumps({"event": "tracking"}) + "\n" + json.dumps(attempt))
    elapsed = np.arange(-20, last_ms + 1, 20)
    gaps = np.where(elapsed < at_ms, 20.0, 20.0 - drop)
    gaps[0] = 40.0  # pre-lift motion must never become the gap baseline
    samples = np.column_stack((gaps, 10 + elapsed / 1000, np.full_like(gaps, torque)))
    np.savez(folder / "claw_timeline.npz", trace=samples, columns=["gap_mm", "t_s", "torque_nm"])


@pytest.mark.parametrize(("drop", "torque", "at_ms", "flagged"), [
    (2.1, -0.8, 160, True),
    (2, -1, 160, False),
    (2.1, -0.79, 160, False),
    (2.1, 1, 160, False),
    (2.1, -1, 180, False),
])
def test_signal_uses_measured_closure_and_signed_torque(tmp_path, capsys, drop, torque, at_ms, flagged):
    write_run(tmp_path, drop=drop, torque=torque, at_ms=at_ms, held=True)
    assert main(["lift-slip", str(tmp_path)]) == 0
    report = json.loads(capsys.readouterr().out)
    lift, = report["lifts"]
    assert lift["held"] is True
    assert lift["flagged"] is flagged
    assert lift["first_ms"] == (160 if flagged else None)


@pytest.mark.parametrize("missing", ["absent", "short", "nan", "missing_column"])
def test_missing_telemetry_never_counts_as_a_clean_lift(tmp_path, capsys, missing):
    write_run(tmp_path, last_ms=140 if missing == "short" else 200)
    path = tmp_path / "claw_timeline.npz"
    if missing == "absent":
        path.unlink()
    elif missing in ("nan", "missing_column"):
        with np.load(path) as data:
            trace, columns = data["trace"], data["columns"]
        if missing == "nan":
            trace[2, 0] = np.nan
        else:
            columns[2] = "unused"
        np.savez(path, trace=trace, columns=columns)
    assert main(["lift-slip", str(tmp_path)]) == 1
    report = json.loads(capsys.readouterr().out)
    assert report["scored"] == 0
    assert report["lifts"][0]["flagged"] is None
    assert report["lifts"][0]["reason"]
