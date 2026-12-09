"""`data-recorder run | runs | lift-slip | hub | dump | status | view | import | overlay | handeye-view`. `dump` and `status` import neither rerun nor the service, so they answer at once."""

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
    view = commands.add_parser("view", help="open Rerun's native viewer, bound to localhost: live (no files) or on .rrd files")
    view.add_argument("files", nargs="*", help=".rrd files to open (none: the live recorder)")
    view.add_argument("--url", default=None, help="live gRPC proxy (default: read from the discovery doc)")
    link = commands.add_parser("link", help="register an .rrd and print its W&B replay links (replay_rrd, replay_open, replay_url)")
    link.add_argument("path", help="the run's .rrd")
    link.add_argument("--json", action="store_true", help="one JSON object (for a producer in another venv)")
    imports = commands.add_parser("import", help="turn a producer's files into one .rrd (see README: Replays from files)")
    sources = imports.add_subparsers(dest="source", required=True)
    rack = sources.add_parser("rack-run", help="a Sim to Real rack-run evidence JSON")
    rack.add_argument("path", help="claw_jog / wrist_home_v1 / wrist_bringup / wrist_burnin / wrist_ab JSON")
    rack.add_argument("-o", "--out", help="output .rrd (default: beside the JSON)")
    rack.add_argument("--homed", default=None, help="bam-homed/1 file (default: the latest homed record under /archive)")
    pick = sources.add_parser("pick-loop", help="a full-arm twin pick-loop run directory")
    pick.add_argument("path", help="the run directory (commands.npz, timeline.npz, wrist.npz, attempts.jsonl)")
    pick.add_argument("-o", "--out", help="output .rrd (default: <dir>/<dir name>.rrd)")
    repick = sources.add_parser("repick", help="a REAL five-bar repick / lift-drop session folder (domain real, lanes, looks, plans)")
    repick.add_argument("path", help="the run folder (attempts.jsonl, timeline.npz, j1.npz, wrist/claw/board_timeline.npz, plans/)")
    repick.add_argument("-o", "--out", help="output .rrd (default: <dir>/run.rrd); profile.json is written beside it")
    repick.add_argument("--no-urdf", action="store_true", help="skip the 3D arm (bam_cad_descriptions' venv closes the five-bar)")
    repick.add_argument("--no-profile", action="store_true", help="skip profile.json (pick_loop_agent's sppm-time-profile/1)")
    worlds = sources.add_parser("pick-worlds", help="a bam_pick_worlds run: each case's kinematic + MuJoCo episodes, one .rrd per seed")
    worlds.add_argument("path", help="the run directory (seed<N>/{kinematic,mujoco,trajectories}/case_NNNN.json)")
    worlds.add_argument("-o", "--out", help="output directory (default: the run directory); files <run>_seed<N>.rrd")
    worlds.add_argument("--seed", type=int, action="append", default=None, help="only this seed (repeatable)")
    worlds.add_argument("--case", type=int, action="append", default=None, help="only this case number (repeatable)")
    worlds.add_argument("--no-video", action="store_true", help="skip the MuJoCo / kinematic renders (bam_pick_worlds' renderer)")
    overlay = commands.add_parser("overlay", help="the twin's wrist blended over a camera's video of a rack run, as an MP4")
    overlay.add_argument("evidence", help="a rack-run evidence JSON (wrist_ab)")
    overlay.add_argument("--videos", required=True, help="the run's folder of <camera>.mp4 + <camera>.csv")
    overlay.add_argument("--camera", default="side_d435")
    overlay.add_argument("-o", "--out", help="output .mp4 (default: <evidence stem>_overlay_<camera>.mp4 beside the JSON)")
    overlay.add_argument("--alpha", type=float, default=0.5, help="the twin's opacity where it covers the frame")
    overlay.add_argument("--anchor", default="mechanism+camera", help="what the camera anchor may move (overlay.ANCHOR_MODES)")
    overlay.add_argument("--link", action="append", default=None, help="a URDF link that blends (repeatable; default: below L2)")
    overlay.add_argument("--homed", default=None, help="bam-homed/1 file (default: the latest homed record under /archive)")
    overlay.add_argument("--urdf", default=None, help="the URDF (default: bam_fb_v2 from the description registry)")
    handeye = commands.add_parser("handeye-view", help="hand-eye check: the FK ghost over the camera's saved frames + the robot and the "
                                                       "RGBD cloud in 3D, one .rrd (data_recorder/handeye_view.py)")
    handeye.add_argument("runs", nargs="+", help="hand-eye run folders (their captures/*.json), in the order to show them")
    handeye.add_argument("--joints", required=True, help="bam-capture-joints/1 for these captures and this pose "
                                                         "(scripts/hand_eye_capture_joints.py)")
    handeye.add_argument("--pose", default=None, help="bam-camera-pose/1 (default: the overhead D435's latest.json)")
    handeye.add_argument("-o", "--out", required=True, help="output .rrd")
    handeye.add_argument("--report", default=None, help="the per-capture numbers as JSON")
    handeye.add_argument("--stride", type=int, default=3, help="cloud pixel stride in the recording (the numbers use every pixel)")
    handeye.add_argument("--fit-markers", default="20", help="comma-separated marker ids the pose's fit used (default: 20)")
    handeye.add_argument("--no-cloud-metrics", action="store_true", help="log the clouds but skip their (slow) error numbers")
    runs = commands.add_parser("runs", help="run/1 folders under every root (docs/RUN_FOLDER.md): list, or keep/tag/kind one")
    runs.add_argument("--kind", default=None, help="list only this kind")
    runs.add_argument("--json", action="store_true", help="one JSON object per line")
    runs.add_argument("--limit", type=int, default=30)
    runs.add_argument("--keep", metavar="RUN_ID", default=None, help="pin this run so nothing retires it")
    runs.add_argument("--set-kind", nargs=2, metavar=("RUN_ID", "KIND"), default=None, help="change a run's kind")
    runs.add_argument("--tag", nargs=3, metavar=("RUN_ID", "KEY", "VALUE"), default=None, help="set one tag on a run")
    from data_recorder.remote_pull import add_pull_arguments  # stdlib only: no rerun import
    add_pull_arguments(commands.add_parser("pull", help="copy a remote box's recorder files into an archive (remote_pull.py, CONTRACT.md)"))
    _add_hub_arguments(commands.add_parser("hub", help="the robot's history on Foxglove (hub.py, docs/FOXGLOVE_HUB.md): "
                                                       "devices, sync, status, foxlet"))
    slip = commands.add_parser("lift-slip", help="score early jaw closure in a recorded repick run and print JSON")
    slip.add_argument("path", type=Path, help="folder containing attempts.jsonl and claw_timeline.npz")
    args = parser.parse_args(argv)
    if args.command == "lift-slip":
        from data_recorder.lift_slip import analyze

        try:
            report = analyze(args.path)
        except (OSError, ValueError) as error:
            parser.error(str(error))
        print(json.dumps(report, allow_nan=False))
        return 0 if report["scored"] else 1
    return {"hub": _hub, "pull": _pull, "runs": _runs, "run": _run, "dump": _dump, "status": _status, "view": _view, "link": _link, "import": _import, "overlay": _overlay,
            "handeye-view": _handeye_view}[args.command](args)


def _pull(args: argparse.Namespace) -> int:
    from data_recorder.remote_pull import pull_main

    return pull_main(args)


def _runs(args: argparse.Namespace) -> int:
    from data_recorder import runs

    entries = list(runs.catalog())
    target = args.keep or (args.set_kind or args.tag or [None])[0]
    if target:
        match = [e for e in entries if e.run_id == target or e.run_id.startswith(target)]
        if len(match) != 1:
            print(f"{target}: {len(match)} runs match", file=sys.stderr)
            return 2
        manifest = runs.update(match[0].path, keep=True if args.keep else None,
                               kind=args.set_kind[1] if args.set_kind else None,
                               tags={args.tag[1]: args.tag[2]} if args.tag else None)
        print(json.dumps({k: manifest[k] for k in ("run_id", "kind", "keep", "tags")}))
        return 0
    shown = [e for e in entries if args.kind in (None, e.kind)][: args.limit]
    for e in shown:
        m = e.manifest
        if args.json:
            print(json.dumps({**m, "path": str(e.path), "status": e.status, "bytes_on_disk": e.bytes_on_disk}))
        else:
            pin = "keep" if m.get("keep") else ""
            print(f"{m['started_utc'][:19]}  {e.status:9} {m['kind']:11} {m['backend']:7} {e.bytes_on_disk / 1e6:9.1f} MB {pin:4}  "
                  f"{e.run_id}  {e.path}")
    if not args.json:
        print(f"{len(shown)} of {len(entries)} runs under {', '.join(str(r) for r in runs.roots())}", file=sys.stderr)
    return 0


def _handeye_view(args: argparse.Namespace) -> int:
    from data_recorder import handeye_view, pointcloud

    out, entries = handeye_view.build(args.runs, args.joints, args.out, pose_path=args.pose or pointcloud.POSE, stride=args.stride,
                                      fit_markers=[int(v) for v in args.fit_markers.split(",") if v.strip()],
                                      cloud_metrics=not args.no_cloud_metrics)
    if args.report:
        pointcloud._write_json(Path(args.report), {"schema": "bam-handeye-view/1", "pose": str(args.pose or pointcloud.POSE),
                                                    "joints": args.joints, "captures": entries})
    print(f"\nwrote {out}\nopen: {Path(sys.argv[0]).resolve().parent / 'data-recorder'} view {Path(out).resolve()}")
    return 0


def _link(args: argparse.Namespace) -> int:
    from data_recorder.runlink import links

    try:
        values = links(args.path)
    except (OSError, ValueError) as error:
        print(f"data-recorder: {error}", file=sys.stderr)
        return 1
    print(json.dumps(values) if args.json else "\n".join(f"{key}: {value}" for key, value in values.items()))
    return 0


def _overlay(args: argparse.Namespace) -> int:
    from data_recorder import replay
    from data_recorder.adapters import rack_run
    from data_recorder.overlay import OverlayConfig

    config = OverlayConfig(camera=args.camera, alpha=args.alpha, links=tuple(args.link) if args.link else None, anchor=args.anchor)
    result = replay.overlay(Path(args.evidence), Path(args.videos), args.camera, Path(args.out) if args.out else None,
                            homed=Path(args.homed) if args.homed else rack_run.DEFAULT_HOMED,
                            urdf=Path(args.urdf) if args.urdf else None, config=config, progress=print)
    print(json.dumps({key: value for key, value in result.summary.items()}, indent=1))
    return 0


def _view(args: argparse.Namespace) -> int:
    from data_recorder.viewer import live_url, open_viewer

    url = args.url or live_url()
    try:
        process, server = open_viewer(args.files, live_url=url)
    except (FileNotFoundError, RuntimeError) as error:
        print(f"data-recorder: {error}", file=sys.stderr)
        return 1
    what = ", ".join(args.files) if args.files else f"the live recorder ({url})"
    print(f"viewer window opened on {what}: pid {process.pid}, its own server on {server}")
    return 0


def _run(args: argparse.Namespace) -> int:
    from data_recorder.config import load_config
    from data_recorder.service import Service

    config = load_config(args.config)
    service = Service(config)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    # WHY SIGUSR1: `kill -USR1 <pid>` is a dump button that needs no port, for a shell on the recorder's machine.
    signal.signal(signal.SIGUSR1, lambda *_: service.request_dump("SIGUSR1", fault=False))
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


def _import(args: argparse.Namespace) -> int:
    if args.source == "rack-run":
        from data_recorder.adapters import rack_run

        out = rack_run.convert(args.path, args.out, **({"homed": args.homed} if args.homed else {}))
    elif args.source == "repick":
        from data_recorder.adapters import repick

        out = repick.convert(args.path, args.out, urdf=not args.no_urdf, profile=not args.no_profile, progress=print)
    elif args.source == "pick-worlds":
        from data_recorder.adapters import pick_worlds

        for out in pick_worlds.convert(args.path, args.out, seeds=args.seed, cases=args.case, video=not args.no_video, progress=print):
            print(f"wrote {out}")
        return 0
    else:
        from data_recorder.adapters import pick_loop

        out = pick_loop.convert(args.path, args.out)
    print(f"wrote {out}")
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
        via = f"  via {device['source']}" if device.get("source") else ""
        print(f"  {'live' if device.get('live') else 'idle':4}  {device.get('label')}  [{device.get('key')}]  last sample {seen}{via}")
    for link in doc.get("links") or []:
        age = link.get("joints_age_s")
        print(f"link:      {link.get('name')} {link.get('host', '')}  {link.get('state')}  "
              f"joints {'never' if age is None else f'{age:.1f} s ago'}  connects {link.get('connects')}  "
              f"samples {link.get('samples')}  malformed {link.get('malformed')}  box clock {link.get('box_clock_skew_s')} s"
              + (f"  last error: {link['last_error']}" if link.get("last_error") else ""))
    from data_recorder.service import dumps_index

    dumps = dumps_index(Path(doc.get("rrd_dir", "")))
    print(f"last dumps ({doc.get('rrd_dir')}):" if dumps else f"no dumps yet ({doc.get('rrd_dir')})")
    for entry in dumps:
        print(f"  {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(entry.get('wall', 0)))}  {entry.get('reason')}  -> {entry.get('path')}")
    return 0


def _add_hub_arguments(hub: argparse.ArgumentParser) -> None:
    verbs = hub.add_subparsers(dest="hub_command", required=True)
    verbs.add_parser("devices", help="the org's Foxglove devices (needs the API key)")
    sync = verbs.add_parser("sync", help="plan (and with no --dry-run, send) a robot's history to its Foxglove device")
    sync.add_argument("--device", required=True, help="catalog robot id: bam-arm, sim:bam_fb_v2")
    sync.add_argument("--since", default="30d", help="how far back: 7d, 12h, an ISO time (default 30d)")
    sync.add_argument("--via", choices=("foxlet", "api"), default="foxlet",
                      help="foxlet: stage MCAPs into Foxlet's watched folder (default); api: upload over REST (backfill, sims)")
    sync.add_argument("--dry-run", action="store_true", help="list what would go up, with sizes; reads only local files")
    sync.add_argument("--budget-gb", type=float, default=None, help="cap this sync at this many GB (default: Pro's 1 TB)")
    sync.add_argument("--outbox", default=None, help="Foxlet's watched root (default /archive/datasets/foxglove_outbox)")
    sync.add_argument("--all", action="store_true", help="list every skipped file, not a summary per reason")
    status = verbs.add_parser("status", help="what this machine sent (ledger) and, with a key, what Foxglove holds")
    status.add_argument("--device", required=True)
    status.add_argument("--since", default="30d")
    foxlet = verbs.add_parser("foxlet", help="print the Foxlet envfile for a device (token left for you to paste)")
    foxlet.add_argument("--device", required=True)
    foxlet.add_argument("--outbox", default=None)


def _hub(args: argparse.Namespace) -> int:
    from data_recorder import catalog, hub

    try:
        if args.hub_command == "devices":
            for device in hub.devices(hub.connect()):
                print(f"{device.name}  {device.id or ''}")
            return 0
        if args.hub_command == "foxlet":
            print(hub.foxlet_env(hub.device_name(args.device), Path(args.outbox) if args.outbox else hub.OUTBOX), end="")
            return 0
        since = catalog.parse_time(args.since)
        name = hub.device_name(args.device)
        if args.hub_command == "status":
            # WHY: one wording for the ledger everywhere (staged, expired, uploaded) - hub.ledger_status owns it.
            print(hub.ledger_status(name))
            key = hub.api_key()
            if not key:
                print(hub.no_key_message())
                return 0
            spans = hub.coverage(hub.connect(key=key), name, since, time.time())
            print(f"Foxglove coverage since {catalog.iso(since)}: {len(spans)} span(s)")
            for span in spans:
                print(f"  {span.get('start')} -> {span.get('end')}  {span.get('importStatus') or ''}")
            return 0
        # WHY seeded from the ledger: a dry run must show the room really left (bytes already up), not a fresh 1 TB
        budget = hub.ledger_budget(hub.Budget(**({"storage_bytes": args.budget_gb * 1e9, "monthly_indexing_bytes": args.budget_gb * 1e9}
                                                 if args.budget_gb is not None else {})))
        key = hub.api_key()
        connection = hub.connect(key=key) if key and not args.dry_run else None
        if not args.dry_run and args.via == "api" and connection is None:
            print(hub.no_key_message(), file=sys.stderr)
            return 2
        result = hub.sync(args.device, since, budget=budget, via=args.via, dry_run=args.dry_run, hub=connection,
                          outbox=Path(args.outbox) if args.outbox else hub.OUTBOX)
    except hub.HubError as error:
        print(f"data-recorder hub: {error}", file=sys.stderr)
        return 2
    _print_sync(result, args.all)
    if not args.dry_run and connection is None:
        print(f"events not posted: {hub.no_key_message()}")
    return 0


def _print_sync(result, show_all: bool) -> None:
    from data_recorder import catalog
    from data_recorder.hub import worth_full_rate

    plan = result.plan
    verb = "would upload" if result.dry_run else ("staged for Foxlet" if result.staged or not result.uploaded else "uploaded")
    print(f"device {result.device}: {verb} {len(plan.uploads)} file(s), {plan.bytes / 1e6:.1f} MB "
          f"(budget left {plan.budget.remaining_bytes / 1e9:.0f} GB; already up per ledger: {plan.budget.stored_bytes / 1e9:.2f} GB "
          f"stored, {plan.budget.indexed_this_month_bytes / 1e9:.2f} GB indexed this month)")
    for chosen in plan.uploads:
        recording = chosen.recording
        print(f"  {catalog.iso(recording.start)[:19]}  {recording.bytes / 1e6:9.2f} MB  {recording.tier:4}  {chosen.reason:28.28}  "
              f"{recording.path}")
    reasons: dict[str, list] = {}
    for skip in plan.skipped:
        reasons.setdefault(skip.reason, []).append(skip.recording)
    print(f"skipped {len(plan.skipped)} file(s):")
    for reason, files in sorted(reasons.items(), key=lambda row: -sum(r.bytes for r in row[1])):
        print(f"  {reason:30}  {len(files):5} file(s)  {sum(r.bytes for r in files) / 1e9:8.2f} GB")
        for recording in files if show_all else ():
            print(f"      {catalog.iso(recording.start)[:19]}  {recording.bytes / 1e6:9.2f} MB  {recording.path}")
    important = sum(worth_full_rate(event) for event in result.events)
    print(f"events: {len(result.events)} ({important} worth a full-rate window)"
          + ("" if result.dry_run else f", {result.events_posted} posted"))
