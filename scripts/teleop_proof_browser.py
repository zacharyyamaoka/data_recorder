#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["playwright==1.55.0"]
# ///
"""Headless Chrome for the teleop proof: drive the Viser Teleop panel, capture Viser and Rerun, record the two side by side.

    uv run --script /home/bam/data_recorder/scripts/teleop_proof_browser.py --viser http://127.0.0.1:P --rerun 'http://127.0.0.1:W/?url=...' --out DIR

Never a visible window: Chrome runs on a private, invisible X display (Xvfb, started and stopped here by PID), loopback only.
WHY Xvfb and not --headless (measured 2026-12-07): the Rerun 0.40 web viewer under headless Chrome either crashed (WebGPU) or
never finished a frame (SwiftShader WebGL), so its screenshot hung; on Xvfb, Chrome's own GL renders it ("Software
rasterizer"), and Viser too. Writes into --out:
  viser-native.png, rerun-native.png       each page alone at 1440x1000 (native resolution)
  side-by-side-<step>.png                  the composite (Viser left, Rerun right) after each step
  side-by-side.mp4                         the two windows recorded by x11grab (muted H.264, 10 fps)
  browser-timeline.json                    wall time of every click, and when the recording started
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import time
from pathlib import Path

from playwright.sync_api import sync_playwright

ARGS = ["--ignore-gpu-blocklist", "--window-position=0,0", "--window-size=1920,1200", "--no-first-run"]


def free_display() -> int:
    for number in range(160, 220):
        if not Path(f"/tmp/.X11-unix/X{number}").exists() and not Path(f"/tmp/.X{number}-lock").exists():
            return number
    raise RuntimeError("no free X display")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--viser", required=True)
    parser.add_argument("--rerun", required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--joint", default="J1 · revolute_3", help="the Teleop panel's Joint option to drive")
    parser.add_argument("--load-s", type=float, default=12.0)
    parser.add_argument("--shots-only", action="store_true", help="only the two native screenshots (the real arm: view only)")
    parser.add_argument("--prefix", default="")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if "renderer=" not in args.rerun:
        args.rerun += ("&" if "?" in args.rerun else "?") + "renderer=webgl"
    display = f":{free_display()}"
    xvfb = subprocess.Popen(["Xvfb", display, "-screen", "0", "1920x1200x24", "-nolisten", "tcp", "-nocursor"],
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

    def mark(step: str, **extra) -> None:
        timeline.append({"step": step, "wall": time.time(), **extra})
        print(f"[browser] {step}", flush=True)

    def grab(path: Path) -> None:
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "x11grab", "-draw_mouse", "0", "-video_size", "1920x1200",
                        "-i", display, "-frames:v", "1", str(path)], check=True)

    with sync_playwright() as playwright:
        env = {**os.environ, "DISPLAY": display}
        browser = playwright.chromium.launch(channel="chrome", headless=False, args=ARGS, env=env)
        try:
            # each viewer alone first, at native resolution
            for name, url in (("viser", args.viser), ("rerun", args.rerun)):
                page = browser.new_page(viewport={"width": 1440, "height": 1000})
                page.goto(url, wait_until="commit")
                page.wait_for_timeout(int(args.load_s * 1000))
                try:
                    page.screenshot(path=str(args.out / f"{args.prefix}{name}-native.png"), timeout=20_000)
                except Exception as error:  # noqa: BLE001 - a busy WebGL page can stall CDP: grab the display instead
                    print(f"[browser] {name}: page screenshot failed ({type(error).__name__}); x11grab instead", flush=True)
                    grab(args.out / f"{args.prefix}{name}-native.png")
                mark(f"{args.prefix}{name}-native.png")
                page.close()
            if args.shots_only:
                (args.out / f"{args.prefix}browser-timeline.json").write_text(json.dumps(timeline, indent=1))
                return 0
        finally:
            browser.close()
        # Side by side: two Chrome windows on the invisible display, Viser left, Rerun right, recorded by x11grab.
        # WHY two windows and not one page of two iframes: Viser's websocket stayed closed inside an iframe of a file://
        # page ("Inactive", measured 2026-12-07), so its panel could not be clicked.
        windows = []
        for x, url in ((0, args.viser), (960, args.rerun)):
            window = playwright.chromium.launch(channel="chrome", headless=False, env=env,
                                                args=["--ignore-gpu-blocklist", "--no-first-run", f"--window-position={x},0",
                                                      "--window-size=960,1200"])
            page = window.new_page(viewport={"width": 960, "height": 1110})
            page.goto(url, wait_until="commit")
            windows.append((window, page))
        viser_page = windows[0][1]
        try:
            viser_page.wait_for_timeout(int(args.load_s * 1000))
            video = args.out / "side-by-side.mp4"
            recorder = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "x11grab", "-draw_mouse", "0", "-framerate", "10",
                                         "-video_size", "1920x1200", "-i", display, "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                                         "-preset", "veryfast", "-crf", "24", str(video)], stdin=subprocess.PIPE)
            mark("recording started")
            viser_page.wait_for_timeout(1000)
            grab(args.out / "side-by-side-0-loaded.png")
            mark("loaded")

            def click(label: str) -> None:
                viser_page.get_by_role("button", name=label, exact=True).click()
                mark(f"click {label}")

            click("Enable")
            viser_page.wait_for_timeout(800)
            viser_page.get_by_label("Joint", exact=True).click()
            viser_page.get_by_role("option", name=args.joint, exact=True).click()
            mark(f"select {args.joint}")
            for _ in range(2):
                click("Jog + (1 s)")
                viser_page.wait_for_timeout(1600)
            grab(args.out / "side-by-side-1-jogged.png")
            mark("side-by-side-1-jogged.png")
            target = viser_page.get_by_label("Target (deg)", exact=True)
            target.fill("-20")
            target.press("Enter")
            mark("target -20")
            click("Go to target")
            viser_page.wait_for_timeout(3500)
            grab(args.out / "side-by-side-2-target.png")
            mark("side-by-side-2-target.png")
            click("Stop")
            viser_page.wait_for_timeout(2500)
            grab(args.out / "side-by-side-3-stopped.png")
            mark("side-by-side-3-stopped.png")
            recorder.communicate(b"q", timeout=20)
            mark("video saved")
            try:
                viser_page.screenshot(path=str(args.out / "viser-after.png"), timeout=20_000)
            except Exception:  # noqa: BLE001
                grab(args.out / "viser-after.png")
            mark("viser-after.png")
        finally:
            for window, _page in windows:
                window.close()
    (args.out / "browser-timeline.json").write_text(json.dumps(timeline, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
