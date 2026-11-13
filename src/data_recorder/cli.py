"""`data-recorder run | dump | status`. `dump` and `status` import neither rerun nor the service, so they answer at once."""

from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
import time
from pathlib import Path

DEFAULT_DISCOVERY = "~/.cache/data-recorder/rerun.json"
STALE_AFTER_S = 10.0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="data-recorder", description="Flight recorder for robot streams, into Rerun.")
    commands = parser.add_subparsers(dest="command", required=True)
    run = commands.add_parser("run", help="run the service in the foreground (Ctrl-C to stop)")
    run.add_argument("--config", required=True, help="rig TOML, e.g. rigs/bam_arm.toml")
    dump = commands.add_parser("dump", help="ask a running service to dump its ring now")
    dump.add_argument("--reason", default="manual")
    dump.add_argument("--port", type=int, default=47800)
    status = commands.add_parser("status", help="discovery doc freshness, devices and the last dumps")
    status.add_argument("--discovery", default=DEFAULT_DISCOVERY)
    args = parser.parse_args(argv)
    return {"run": _run, "dump": _dump, "status": _status}[args.command](args)


def _run(args: argparse.Namespace) -> int:
    from data_recorder.config import load_config
    from data_recorder.service import Service

    config = load_config(args.config)
    service = Service(config)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    # WHY SIGUSR1: `kill -USR1 <pid>` is a dump button that needs no port, for a shell on the recorder's machine.
    signal.signal(signal.SIGUSR1, lambda *_: service.request_dump("SIGUSR1"))
    service.start()
    if service.live is not None:
        print(f"viewer:    {service.live.viewer_url}")
    print(f"discovery: {config.output.discovery}")
    print(f"dumps:     {config.dumps_dir}")
    print("recording; Ctrl-C to stop")
    while not stop.wait(0.5):
        pass
    print("stopping (pending dumps are written first)")
    service.stop()
    return 0


def _dump(args: argparse.Namespace) -> int:
    from data_recorder.tap import Publisher

    publisher = Publisher(port=args.port)
    publisher.dump(args.reason)
    publisher.close()
    if publisher.stats["sent"] == 0:
        print(f"data-recorder: could not send to 127.0.0.1:{args.port}", file=sys.stderr)
        return 1
    print(f"dump requested on 127.0.0.1:{args.port} (UDP, fire and forget): `data-recorder status` lists it once written")
    return 0


def _status(args: argparse.Namespace) -> int:
    path = Path(args.discovery).expanduser()
    try:
        doc = json.loads(path.read_text())
    except (OSError, ValueError) as error:
        print(f"no discovery doc at {path} ({type(error).__name__}): the service is not running")
        return 1
    age = time.time() - float(doc.get("updated", 0))
    print(f"discovery: {path}  updated {age:.1f} s ago  {'FRESH' if age <= STALE_AFTER_S else 'STALE (service stopped?)'}")
    print(f"viewer:    {doc.get('viewer_url')}")
    print("devices:")
    for device in doc.get("devices", []):
        last = device.get("last_t")
        seen = "never" if last is None else f"{time.time() - last:.1f} s ago"
        print(f"  {'live' if device.get('live') else 'idle':4}  {device.get('label')}  [{device.get('key')}]  last sample {seen}")
    from data_recorder.service import dumps_index

    dumps = dumps_index(Path(doc.get("rrd_dir", "")))
    print(f"last dumps ({doc.get('rrd_dir')}):" if dumps else f"no dumps yet ({doc.get('rrd_dir')})")
    for entry in dumps:
        print(f"  {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(entry.get('wall', 0)))}  {entry.get('reason')}  -> {entry.get('path')}")
    return 0
