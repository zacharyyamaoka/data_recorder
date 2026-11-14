"""Own tests for data_recorder.handeye_view: the ghost overlay, its edge check, and (when /archive is here) one real run end to end,
read back with Rerun's own reader (rrd_oracle) and checked against the markers the hand-eye fit never used."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2", reason="needs the [overlay] extra")
pytest.importorskip("moderngl", reason="needs the [overlay] extra")

from data_recorder import handeye_view as hv  # noqa: E402
from data_recorder import pointcloud as pc  # noqa: E402

RUN = Path("/archive/datasets/bam_rig/calibration/hand_eye/run_021955")
JOINTS = Path(__file__).parent / "data" / "hand_eye_1114_joints.json"
needs_archive = pytest.mark.skipif(not pc.POSE.exists() or not RUN.exists(), reason="/archive is not here")

# WHY 5 px (~1.2 mm at 0.33 m, fx 1367): the L2 strip's 14 mm markers are never in the fit, so this is the independent bar; it is
# the overlay check's own corner noise (test_overlay: 2 px for a marker that size) plus the five-bar's closure error. Set before the
# full run's numbers were read; one capture (h02) had been seen at 1.5-2.9 px.
INDEPENDENT_MEDIAN_PX = 5.0


def test_ghost_is_translucent_inside_and_opaque_on_its_outline():
    mask = np.zeros((40, 60), bool)
    mask[10:30, 15:45] = True
    rgba = hv.ghost_rgba(np.full((40, 60, 3), 200, np.uint8), mask, alpha=0.4)
    assert rgba[20, 30, 3] == round(0.4 * 255) and rgba[10, 30, 3] == 255 and rgba[0, 0, 3] == 0


@pytest.mark.parametrize("shift", [0, 3, 6])
def test_edge_offset_measures_a_known_shift(shift):
    """A white band on black, full height (so only its two vertical edges exist), and a ghost of the same band `shift` px to the
    right: every outline pixel is `shift` px (+-1 for where Canny puts an edge between two pixels) from the image's edge."""
    image = np.zeros((200, 300, 3), np.uint8)
    image[:, 80:220] = 255
    mask = np.zeros((200, 300), bool)
    mask[:, 80 + shift:220 + shift] = True
    measured = hv.edge_offset(image, mask)
    assert measured["n"] >= 400
    assert abs(measured["median_px"] - shift) <= 1.0 and measured["p95_px"] <= shift + 1.5, measured


def test_find_captures_refuses_an_empty_run(tmp_path):
    with pytest.raises(FileNotFoundError):
        hv.find_captures([tmp_path])


@needs_archive
def test_a_real_run_builds_and_its_independent_markers_land(tmp_path):
    from rrd_oracle import rrd_columns

    out, entries = hv.build([RUN], JOINTS, tmp_path / "he.rrd", cloud_metrics=False, progress=lambda text: None)
    columns = rrd_columns(out)
    for entity in (hv.IMAGE_ENTITY, hv.GHOST_ENTITY, pc.POINTS_ENTITY, hv.REPORT_ENTITY, hv.SUMMARY_ENTITY):
        assert any(path == entity for path in columns), f"{entity} missing from {sorted(columns)[:20]}"
    independent = [m["rms_px"] for entry in entries for m in entry["markers"] if not m["in_fit"]]
    assert len(independent) >= 3, "the L2 strip should be seen in this run"
    assert np.median(independent) < INDEPENDENT_MEDIAN_PX, independent
    json.dumps(entries)  # the report is plain JSON
