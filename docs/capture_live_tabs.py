"""Screenshots of the live view's tabs (Body · Mind · Hardware · System) on an invisible display (Xvfb), never on Zach's.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/docs/capture_live_tabs.py OUT_DIR \
        [--rrd FILE] [--wait 25] [--click NAME=X,Y ...]

A native Rerun viewer is opened on the live recording (`viewer.viewer_command`, loopback only) or on an .rrd, left `--wait` s
to load, captured as `initial.png`, then each `--click` clicks a point (a tab's title) and captures `<NAME>.png`. Every process
it starts (Xvfb, the viewer) is stopped by its recorded PID before it returns (capture_robot_view.py's rule).
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from capture_robot_view import SIZE, _xdotool, free_display, stop  # noqa: E402

from data_recorder.viewer import live_url, viewer_command  # noqa: E402


def grab(display: str, path: Path) -> None:
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "x11grab", "-video_size", f"{SIZE[0]}x{SIZE[1]}", "-i", display,
                    "-frames:v", "1", str(path)], check=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("--rrd", type=Path, default=None, help="open this file instead of the live recording")
    parser.add_argument("--wait", type=float, default=25.0)
    parser.add_argument("--settle", type=float, default=4.0, help="seconds after each click before the capture")
    parser.add_argument("--click", action="append", default=[], help="NAME=X,Y: click there (or NAME=key:End: press a key), then capture NAME.png")
    parser.add_argument("--prefix", default="")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    display = f":{free_display()}"
    xvfb = subprocess.Popen(["Xvfb", display, "-screen", "0", f"{SIZE[0]}x{SIZE[1]}x24", "-nolisten", "tcp"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    viewer = None
    try:
        time.sleep(1.0)
        command = viewer_command([args.rrd] if args.rrd else (), live_url=live_url())
        command += ["--window-size", f"{SIZE[0]}x{SIZE[1]}"]
        env = {**os.environ, "DISPLAY": display}
        env.pop("WAYLAND_DISPLAY", None)
        viewer = subprocess.Popen(command, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        print(f"Xvfb {xvfb.pid} on {display}, viewer {viewer.pid}: {' '.join(map(str, command))}")
        time.sleep(args.wait)
        _xdotool(display, "search --name . windowmove 0 0")
        time.sleep(1.0)
        grab(display, args.out / f"{args.prefix}initial.png")
        for item in args.click:
            name, _, where = item.partition("=")
            if where.startswith("key:"):  # a key press (e.g. key:End: the time cursor to the newest data)
                _xdotool(display, f"key {where[4:]}")
            else:
                x, y = (int(v) for v in where.split(","))
                _xdotool(display, f"mousemove {x} {y}")
                _xdotool(display, "click 1")
            time.sleep(args.settle)
            grab(display, args.out / f"{args.prefix}{name}.png")
            print(f"{name}: {args.out / f'{args.prefix}{name}.png'}")
        return 0
    finally:
        stop(viewer, group=True)
        stop(xvfb)


if __name__ == "__main__":
    sys.exit(main())
