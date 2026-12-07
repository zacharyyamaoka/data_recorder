"""A real script run on the bam-arm cell, for `robot-view`'s proof: the OBSBOT's live frame (the file the always-on recorder
also reads) measured at 2 Hz for `--seconds`, written as a run/1.x folder under the bam-arm robot id.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/scripts/robot_view_demo_run.py --seconds 120

Per frame: mean brightness per channel (0-255), the JPEG's size (more detail in view = bigger) and the frame's age. An
event every 30 s. Real data only: the arm itself runs from the mini PC since Dec 4, so the cell camera is what this
workstation sees live.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

from PIL import Image, ImageStat

from data_recorder.runs import record

FRAME = Path("/run/user/1000/data-recorder/cameras/obsbot.jpg")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=120.0)
    parser.add_argument("--rate", type=float, default=2.0)
    args = parser.parse_args()
    with record("robot-view demo: OBSBOT cell brightness", kind="dev", robot="bam-arm", deployment="bam_fb_v2", backend="real",
                tags={"purpose": "robot-view proof", "camera": "obsbot"}, live=False) as run:
        print(run.path)
        start = time.time()
        next_event = start
        while (now := time.time()) - start < args.seconds:
            try:
                stat = FRAME.stat()
                with Image.open(FRAME) as image:
                    red, green, blue = ImageStat.Stat(image.convert("RGB")).mean
            except (OSError, ValueError):
                time.sleep(1.0 / args.rate)
                continue
            run.log("/obsbot/frame", {"brightness": (red + green + blue) / 3, "red": red, "green": green, "blue": blue,
                                      "jpeg_kb": stat.st_size / 1024, "age_s": now - stat.st_mtime})
            if now >= next_event:
                run.event("checkpoint", brightness=round((red + green + blue) / 3, 1), elapsed_s=round(now - start))
                next_event += 30.0
            time.sleep(max(0.0, 1.0 / args.rate - (time.time() - now)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
