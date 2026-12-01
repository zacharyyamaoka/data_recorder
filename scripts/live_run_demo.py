"""See a run live while it records: a 60 s two-joint sine through record(), no viewer code.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/scripts/live_run_demo.py [--live auto|rerun|spawn|foxglove] [--seconds 60]

auto (default) streams into the running data-recorder's web viewer and prints its URL; spawn opens Rerun's native window;
foxglove serves ws://127.0.0.1:8765 for Foxglove's "Open connection". The run lands in /archive/datasets/runs as kind dev.
"""

from __future__ import annotations

import argparse
import math
import time

from data_recorder.runs import record


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--live", default=None, help="auto | rerun | spawn | foxglove | rerun,foxglove | off")
    parser.add_argument("--seconds", type=float, default=60.0)
    args = parser.parse_args()
    with record("live demo sine", kind="dev", deployment="bench", robot="bam_arm", backend="kin",
                tags={"made_by": "scripts/live_run_demo.py"}, live=args.live) as run:
        start = time.time()
        while (t := time.time() - start) < args.seconds:
            run.log("/joints/revolute_5", {"position": 0.6 * math.sin(2 * t), "velocity": 1.2 * math.cos(2 * t)}, t=t)
            run.log("/joints/revolute_11", {"position": 0.3 * math.sin(3 * t + 1)}, t=t)
            time.sleep(0.02)
    print(run.path)


if __name__ == "__main__":
    main()
