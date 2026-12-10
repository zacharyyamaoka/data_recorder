"""Screenshot an .rrd in Rerun's web viewer, in headless Chrome, invisibly: serve it, load it, click the named places, capture.

    /home/bam/data_recorder/.venv/bin/python /home/bam/data_recorder/docs/capture_contract_pages.py FILE.rrd OUT_PREFIX \\
        --shot overview --click 300,80 --shot cpu

`--shot NAME` saves OUT_PREFIX-NAME.png; `--click X,Y` clicks there (CSS px of a 1600x1000 window); `--wait S` pauses.
Steps run in the order given. Every process it starts (the rerun server, Chrome) is stopped by PID before it returns;
nothing is fronted and the user's browser is never opened (headless Chrome with its own throwaway profile).
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import urllib.parse
import urllib.request
from pathlib import Path

import websocket  # websocket-client: the test extra

SIZE = (1600, 1000)
CHROME = shutil.which("google-chrome") or "/usr/bin/google-chrome"


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def stop(process: subprocess.Popen | None) -> None:
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=5)
    except (subprocess.TimeoutExpired, ProcessLookupError):
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def wait_http(url: str, timeout: float = 30.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            urllib.request.urlopen(url, timeout=1).read(64)
            return
        except OSError:
            time.sleep(0.3)
    raise RuntimeError(f"{url} did not answer in {timeout:.0f} s")


class Page:
    def __init__(self, ws_url: str) -> None:
        self.ws = websocket.create_connection(ws_url, timeout=60)
        self.next_id = 0

    def call(self, method: str, **params: object) -> dict:
        self.next_id += 1
        self.ws.send(json.dumps({"id": self.next_id, "method": method, "params": params}))
        while True:
            message = json.loads(self.ws.recv())
            if message.get("id") == self.next_id:
                if "error" in message:
                    raise RuntimeError(f"{method}: {message['error']}")
                return message.get("result", {})

    def click(self, x: float, y: float) -> None:
        for kind in ("mouseMoved", "mousePressed", "mouseReleased"):
            self.call("Input.dispatchMouseEvent", type=kind, x=x, y=y, button="left", clickCount=1)
            time.sleep(0.05)

    def shot(self, path: Path) -> None:
        data = self.call("Page.captureScreenshot", format="png")["data"]
        path.write_bytes(base64.b64decode(data))
        print(path)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("rrd", type=Path)
    parser.add_argument("out_prefix", type=Path)
    parser.add_argument("--load", type=float, default=20.0, help="seconds for the viewer to load the recording")
    args, steps = parser.parse_known_args()

    rerun = Path(sys.executable).with_name("rerun")
    grpc_port, web_port = free_port(), free_port()
    server = chrome = None
    profile = Path(tempfile.mkdtemp(prefix="rerun-shot-"))
    try:
        server = subprocess.Popen([str(rerun), "--serve-web", "--bind", "127.0.0.1", "--port", str(grpc_port),
                                   "--web-viewer-port", str(web_port), "--hide-welcome-screen", str(args.rrd)],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        wait_http(f"http://127.0.0.1:{web_port}/")
        source = urllib.parse.quote(f"rerun+http://127.0.0.1:{grpc_port}/proxy", safe="")
        url = f"http://127.0.0.1:{web_port}/?url={source}"
        chrome = subprocess.Popen([CHROME, "--headless=new", f"--user-data-dir={profile}", "--remote-debugging-port=0",
                                   f"--window-size={SIZE[0]},{SIZE[1]}", "--use-angle=swiftshader", "--enable-unsafe-swiftshader",
                                   "--no-first-run", "--no-default-browser-check", "about:blank"],
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        port_file = profile / "DevToolsActivePort"
        deadline = time.monotonic() + 20
        while not port_file.exists() and time.monotonic() < deadline:
            time.sleep(0.2)
        devtools_port = int(port_file.read_text().split()[0])
        targets = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{devtools_port}/json", timeout=5).read())
        page = Page(next(t for t in targets if t["type"] == "page")["webSocketDebuggerUrl"])
        page.call("Emulation.setDeviceMetricsOverride", width=SIZE[0], height=SIZE[1], deviceScaleFactor=1, mobile=False)
        page.call("Page.navigate", url=url)
        time.sleep(args.load)
        i = 0
        while i < len(steps):
            step, value = steps[i], steps[i + 1]
            if step == "--shot":
                page.shot(Path(f"{args.out_prefix}-{value}.png"))
            elif step == "--click":
                x, y = (float(v) for v in value.split(","))
                page.click(x, y)
                time.sleep(2.0)
            elif step == "--wait":
                time.sleep(float(value))
            else:
                raise SystemExit(f"unknown step {step}")
            i += 2
        return 0
    finally:
        stop(chrome)
        stop(server)
        shutil.rmtree(profile, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
