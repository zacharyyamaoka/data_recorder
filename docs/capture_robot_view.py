"""Capture `robot-view` views on an invisible display (Xvfb) for the report: a still, or a short video while driving the
time panel with xdotool. Every process it starts (Xvfb, the viewer, its pipeline, ffmpeg) is stopped before it returns.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/docs/capture_robot_view.py OUT_DIR NAME -- [robot-view args]
    ... --video 12 --wait 20        # wait 20 s for the history to load, then record 12 s

Stills are 1600x1000 PNGs; the video is H.264 at 10 fps.
"""

from __future__ import annotations

import argparse
import os
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path

from data_recorder import robot_view

SIZE = (1600, 1000)


def free_display() -> int:
    for number in range(140, 200):
        if not Path(f"/tmp/.X11-unix/X{number}").exists() and not Path(f"/tmp/.X{number}-lock").exists():
            return number
    raise RuntimeError("no free X display")


def stop(process: subprocess.Popen | None, group: bool = False) -> None:
    if process is None or process.poll() is not None:
        return
    try:
        if group:
            os.killpg(process.pid, signal.SIGTERM)
        else:
            process.terminate()
        process.wait(timeout=5)
    except (subprocess.TimeoutExpired, ProcessLookupError):
        try:
            os.killpg(process.pid, signal.SIGKILL) if group else process.kill()
        except ProcessLookupError:
            pass


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("name")
    parser.add_argument("--wait", type=float, default=15.0, help="seconds to let the history load before capturing")
    parser.add_argument("--video", type=float, default=0.0, help="also record this many seconds of video")
    parser.add_argument("--keys", default="", help="xdotool steps during the video, ';'-separated, e.g. 'key Home;sleep 2;key End'")
    parser.add_argument("--jumps", default="", help="during the video, move the time cursor: ';'-separated times "
                        "(robot-view's time syntax, or 'live'), each held --hold s")
    parser.add_argument("--hold", type=float, default=3.0)
    parser.add_argument("view", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    view_args = args.view[1:] if args.view[:1] == ["--"] else args.view
    args.out.mkdir(parents=True, exist_ok=True)
    number = free_display()
    display = f":{number}"
    xvfb = subprocess.Popen(["Xvfb", display, "-screen", "0", f"{SIZE[0]}x{SIZE[1]}x24", "-nolisten", "tcp"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    opened = None
    grab = None
    try:
        time.sleep(1.0)
        os.environ["DISPLAY"] = display
        parsed = robot_view.argparse_view(view_args)
        print(robot_view.describe(parsed, moments=False))
        opened = robot_view.open_view(parsed, extra_args=["--window-size", f"{SIZE[0]}x{SIZE[1]}"])
        print(f"viewer pid {opened.viewer.pid} server {opened.server} recording {opened.recording_id}")
        time.sleep(args.wait)
        _xdotool(display, "search --name . windowmove 0 0")
        still = args.out / f"{args.name}.png"
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "x11grab", "-video_size", f"{SIZE[0]}x{SIZE[1]}", "-i", display,
                        "-frames:v", "1", str(still)], check=True)
        print(f"still {still}")
        if args.video:
            video = args.out / f"{args.name}.mp4"
            grab = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "x11grab", "-framerate", "10",
                                     "-video_size", f"{SIZE[0]}x{SIZE[1]}", "-i", display, "-t", str(args.video),
                                     "-vf", "scale=1280:-2", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                                     str(video)], stdin=subprocess.DEVNULL)
            started = time.monotonic()
            from rerun.experimental import ViewerClient

            from data_recorder.catalog import parse_time

            client = ViewerClient.connect(f"rerun+http://{opened.server}/proxy")
            for jump in filter(None, (s.strip() for s in args.jumps.split(";"))):
                if jump == "live":
                    client.set_time("wall", timestamp=time.time(), play=True)
                else:
                    client.set_time("wall", timestamp=parse_time(jump), play=False)
                print(f"cursor -> {jump}")
                time.sleep(args.hold)
            for step in filter(None, (s.strip() for s in args.keys.split(";"))):
                if step.startswith("sleep "):
                    time.sleep(float(step.split()[1]))
                else:
                    _xdotool(display, step)
            grab.wait(timeout=args.video + 30 - (time.monotonic() - started) + 30)
            end_still = args.out / f"{args.name}_end.png"
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "x11grab", "-video_size", f"{SIZE[0]}x{SIZE[1]}", "-i", display,
                            "-frames:v", "1", str(end_still)], check=True)
            print(f"video {video}")
        return 0
    finally:
        stop(grab)
        if opened is not None:
            for process in [opened.viewer, *opened.pipeline]:
                stop(process, group=True)
        stop(xvfb)


def _xdotool(display: str, step: str) -> None:
    subprocess.run(["xdotool", *shlex.split(step)], env={**os.environ, "DISPLAY": display}, capture_output=True, timeout=10)


if __name__ == "__main__":
    sys.exit(main())
