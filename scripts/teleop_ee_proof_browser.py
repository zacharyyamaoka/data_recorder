#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["playwright==1.55.0"]
# ///
"""Chrome on a private Xvfb display: real pointer drags on the Viser cockpit's claw gizmo, recorded beside the sim's Rerun.

    uv run --script /home/bam/data_recorder/scripts/teleop_ee_proof_browser.py --viser http://127.0.0.1:P --rerun 'http://...' --proof-log FILE --plan PLAN.json --out DIR

Never a visible window: Xvfb is started and stopped here by PID (scripts/teleop_proof_browser.py has the WHY of Xvfb over
--headless). How a drag finds the gizmo on screen: the cockpit runs with --proof-camera (a known camera pose on every client)
and writes the camera it set and the gizmo's pose (10 Hz, "drawn" rows) into --proof-log; this script projects the gizmo's
axis arrow through that camera onto the 3D canvas's box, presses the mouse on the arrow's cone, moves it along the arrow's
projected direction in small steps, and releases (page.mouse: real pointer events into the WebGL canvas, the same events a
person's mouse makes). PLAN is a JSON list of {"axis": 0|1|2 (the gizmo's own x/y/z), "metres": signed, "seconds": drag time}.

Writes into --out: viser-ee-native.png (1440x1000 alone), ee-side-by-side.mp4 (both windows, muted H.264 10 fps),
ee-step-<n>.png after each drag (1920x1200, native), ee-gizmo-zoom-<n>.png (the press point, before the drag), and
ee-browser-timeline.json (wall time of every press / release and the pixels used).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import time
from pathlib import Path

from playwright.sync_api import sync_playwright

WIDTH, HEIGHT = 1920, 1200
SHAFT_AT = 0.93  # where on the arrow (fraction of the gizmo's scale) the press lands: its cone, clear of the rotation arcs


def free_display() -> int:
    for number in range(160, 220):
        if not Path(f"/tmp/.X11-unix/X{number}").exists() and not Path(f"/tmp/.X{number}-lock").exists():
            return number
    raise RuntimeError("no free X display")


def rows(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()] if path.exists() else []


def latest(path: Path, kind: str, key: str | None = None) -> dict | None:
    for row in reversed(rows(path)):
        if row.get("kind") == kind and (key is None or key in row):
            return row
    return None


def rotation(wxyz) -> list[list[float]]:
    w, x, y, z = wxyz
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def unit(vector):
    norm = math.sqrt(sum(v * v for v in vector))
    return [v / norm for v in vector]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def project(point, camera: dict, box: dict) -> tuple[float, float]:
    """A base_link point -> page pixels, through viser's look-at camera (vertical fov) onto the canvas box."""
    position, look_at, up = camera["position"], camera["look_at"], camera["up"]
    forward = unit([look_at[i] - position[i] for i in range(3)])
    right = unit(cross(forward, up))
    true_up = cross(right, forward)
    offset = [point[i] - position[i] for i in range(3)]
    depth = sum(offset[i] * forward[i] for i in range(3))
    half = math.tan(camera["fov_rad"] / 2.0)
    aspect = box["width"] / box["height"]
    ndc_x = sum(offset[i] * right[i] for i in range(3)) / (depth * half * aspect)
    ndc_y = sum(offset[i] * true_up[i] for i in range(3)) / (depth * half)
    return box["x"] + (ndc_x + 1.0) / 2.0 * box["width"], box["y"] + (1.0 - ndc_y) / 2.0 * box["height"]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--viser", required=True)
    parser.add_argument("--rerun", required=True)
    parser.add_argument("--proof-log", type=Path, required=True)
    parser.add_argument("--plan", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--scale", type=float, default=0.15, help="the gizmo's scale (m), as the cockpit's GIZMO_SCALE_M")
    parser.add_argument("--load-s", type=float, default=14.0)
    parser.add_argument("--settle-s", type=float, default=3.0)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if "renderer=" not in args.rerun:
        args.rerun += ("&" if "?" in args.rerun else "?") + "renderer=webgl"
    display = f":{free_display()}"
    xvfb = subprocess.Popen(["Xvfb", display, "-screen", "0", f"{WIDTH}x{HEIGHT}x24", "-nolisten", "tcp", "-nocursor"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    print(f"[browser] xvfb pid {xvfb.pid} on {display}", flush=True)
    try:
        return drive(args, display)
    finally:
        xvfb.terminate()
        xvfb.wait(timeout=10)


def drive(args: argparse.Namespace, display: str) -> int:
    timeline: list[dict] = []
    plan = json.loads(args.plan.read_text())

    def mark(step: str, **extra) -> None:
        timeline.append({"step": step, "wall": time.time(), **extra})
        print(f"[browser] {step}", flush=True)

    def grab(path: Path, crop: tuple[int, int, int, int] | None = None) -> None:
        command = ["ffmpeg", "-y", "-loglevel", "error", "-f", "x11grab", "-draw_mouse", "0", "-video_size", f"{WIDTH}x{HEIGHT}",
                   "-i", display, "-frames:v", "1"]
        if crop:
            w, h, x, y = crop
            command += ["-vf", f"crop={w}:{h}:{x}:{y},scale={w * 3}:{h * 3}:flags=neighbor"]
        subprocess.run(command + [str(path)], check=True)

    env = {**os.environ, "DISPLAY": display}
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(channel="chrome", headless=False, env=env,
                                             args=["--ignore-gpu-blocklist", "--no-first-run", "--window-position=0,0",
                                                   f"--window-size={WIDTH},{HEIGHT}"])
        try:  # the cockpit alone at native resolution
            page = browser.new_page(viewport={"width": 1440, "height": 1000})
            page.goto(args.viser, wait_until="commit")
            page.wait_for_timeout(int(args.load_s * 1000))
            page.screenshot(path=str(args.out / "viser-ee-native.png"), timeout=20_000)
            mark("viser-ee-native.png")
            page.close()
        finally:
            browser.close()
        windows = []
        for x, url in ((0, args.viser), (960, args.rerun)):
            window = playwright.chromium.launch(channel="chrome", headless=False, env=env,
                                                args=["--ignore-gpu-blocklist", "--no-first-run", f"--window-position={x},0",
                                                      "--window-size=960,1200"])
            page = window.new_page(viewport={"width": 960, "height": 1110})
            page.goto(url, wait_until="commit")
            windows.append((window, page))
        viser_page = windows[0][1]
        recorder = None
        try:
            viser_page.wait_for_timeout(int(args.load_s * 1000))
            # the 3D canvas's box inside the Viser window, in page pixels; the window's content starts at screen (0, chrome bar)
            canvas = viser_page.locator("canvas").first
            box = canvas.bounding_box()
            chrome_top = viser_page.evaluate("window.outerHeight - window.innerHeight")
            mark("canvas", box=box, chrome_top=chrome_top)
            video = args.out / "ee-side-by-side.mp4"
            recorder = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "x11grab", "-draw_mouse", "0", "-framerate", "10",
                                         "-video_size", f"{WIDTH}x{HEIGHT}", "-i", display, "-an", "-c:v", "libx264", "-pix_fmt",
                                         "yuv420p", "-preset", "veryfast", "-crf", "24", str(video)], stdin=subprocess.PIPE)
            mark("recording started")
            try:  # the "Software WebGL rendering detected" toast would cover the 3D view in every frame
                viser_page.locator("[class*=Notification] button").first.click(timeout=3000)
                mark("dismissed the software-WebGL notice")
            except Exception:  # noqa: BLE001 - not shown: nothing to dismiss
                pass
            viser_page.get_by_role("button", name="Enable", exact=True).click()
            mark("click Enable")
            viser_page.wait_for_timeout(1500)
            for index, step in enumerate(plan, start=1):
                camera = latest(args.proof_log, "camera")
                drawn = latest(args.proof_log, "drawn", "gizmo")
                if camera is None or drawn is None:
                    raise RuntimeError("the cockpit wrote no camera / gizmo rows into the proof log (is --proof-camera set?)")
                origin = drawn["gizmo"]
                axis = [row[step["axis"]] for row in rotation(drawn["gizmo_wxyz"])]
                press_world = [origin[i] + SHAFT_AT * args.scale * axis[i] for i in range(3)]
                ahead_world = [press_world[i] + 0.1 * axis[i] for i in range(3)]
                press = project(press_world, camera, box)
                ahead = project(ahead_world, camera, box)
                pixels_per_metre = math.dist(press, ahead) / 0.1
                direction = [(ahead[0] - press[0]) / math.dist(press, ahead), (ahead[1] - press[1]) / math.dist(press, ahead)]
                travel = step["metres"] * pixels_per_metre
                zoom = (80, 80, int(press[0]) - 40, int(press[1] + chrome_top) - 40)
                grab(args.out / f"ee-gizmo-zoom-{index}.png", crop=zoom)
                steps = max(10, int(step.get("seconds", 2.0) * 20))
                viser_page.mouse.move(*press)
                viser_page.wait_for_timeout(150)
                viser_page.mouse.down()
                mark(f"press {index}", axis=step["axis"], metres=step["metres"], press_px=press, gizmo=origin,
                     pixels_per_metre=pixels_per_metre)
                for k in range(1, steps + 1):
                    viser_page.mouse.move(press[0] + direction[0] * travel * k / steps, press[1] + direction[1] * travel * k / steps)
                    viser_page.wait_for_timeout(int(1000 * step.get("seconds", 2.0) / steps))
                viser_page.mouse.up()
                mark(f"release {index}")
                viser_page.wait_for_timeout(int(args.settle_s * 1000))
                grab(args.out / f"ee-step-{index}.png")
                mark(f"ee-step-{index}.png")
            viser_page.get_by_role("button", name="Stop", exact=True).click()
            mark("click Stop")
            viser_page.wait_for_timeout(1500)
            grab(args.out / "ee-step-stopped.png")
            mark("ee-step-stopped.png")
        finally:
            if recorder is not None:
                recorder.communicate(b"q", timeout=30)
                mark("video saved")
            for window, _page in windows:
                window.close()
    (args.out / "ee-browser-timeline.json").write_text(json.dumps(timeline, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
