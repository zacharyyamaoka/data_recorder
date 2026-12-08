"""Cut a real attempts.jsonl down to what the mind feed reads, so the fixture stays small (968 KB -> ~30 KB).

    python tests/fixtures/mind/reduce_attempts.py <run folder>/attempts.jsonl > tests/fixtures/mind/<run folder name>/attempts.jsonl

Every line is kept, in order. Event lines (j1_tracking, empty, unclump, belt_step, ...) are kept whole. A cycle record keeps its
plain values (cycle, outcome, stage_failed, bucket, why, the wall and plant clocks), `legs`, `marks`, `marks_wall`, and of each
move only kind / seconds / the end errors / `tracking`; its big sub-objects (plan, first_grasp, close, open, session, ...) and
each move's torque traces are dropped. No number is changed.
"""

from __future__ import annotations

import json
import sys

MOVE_KEYS = ("kind", "seconds", "j4_end_error_mm", "j1_end_error_deg", "end_error_mm", "tracking")
KEPT_OBJECTS = ("legs", "marks", "marks_wall")


def reduce_line(record: dict) -> dict:
    if record.get("event") is not None or "moves" not in record:
        return record
    kept = {key: value for key, value in record.items() if not isinstance(value, (dict, list)) or key in KEPT_OBJECTS}
    kept["moves"] = {leg: {key: move[key] for key in MOVE_KEYS if key in move} if isinstance(move, dict) else move
                     for leg, move in record["moves"].items()}
    return kept


if __name__ == "__main__":
    for line in open(sys.argv[1]):
        if line.strip():
            print(json.dumps(reduce_line(json.loads(line))))
