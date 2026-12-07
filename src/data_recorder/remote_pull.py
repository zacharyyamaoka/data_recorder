"""Remote recorder files: a box serves its recorder output over read-only HTTP, a workstation pulls new files into its archive.

    # on the box (stdlib only, never imports rerun):
    python -m data_recorder.remote_pull serve --tree recorder=/recorder --tree 'runs=/runs:run_*/attempts.jsonl,run_*.log@48h' --port 8077
    # on the workstation (a user timer runs this every 10 min):
    data-recorder pull --url http://192.168.1.67:8077 --dest /archive/datasets/bam_rig/minipc

Wire `data-recorder-remote/1` (all GET, nothing on the box is ever written by a request except the served ledger):
  /manifest.json            {"schema", "host", "time", "trees": {tree: [{"path", "size", "mtime"}]}}
  /files/<tree>/<path>      the file's bytes; `Range: bytes=a-b` honoured (206), so an interrupted pull resumes
  /status.json              {"schema", "host", "time", "trees": {tree: {"files", "bytes", "free_bytes"}}, "served": n, ...extra}

WHY a pull over HTTP, not a push or rsync (2026-12-07, Lane A of observability day): the arm's mini PC (balenaOS) has no SSH for
its containers and the workstation is the side with the big archive. The box only answers GETs on the LAN; the workstation decides
when to copy, so a down workstation costs the box nothing and a down box costs the workstation one failed timer run.
WHY a served ledger: the box's disk ring may delete a file only once a pull has fetched it to the end (P3: never delete what
is not uploaded yet). The server appends `{"tree", "path", "size", "mtime"}` to `served.jsonl` when a response reaches EOF.
WHY a bandwidth cap on the server: the box's disk also carries the arm's run folders; a pull must never be the reason the arm
waits on the disk (12-03: HDD writes stalled the arm for 42 s). Reads go out in 64 KiB chunks at <= `rate_bytes_s`.
"""

from __future__ import annotations

import argparse
import contextlib
import fcntl
import fnmatch
import json
import os
import shutil
import socket
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable

SCHEMA = "data-recorder-remote/1"
DEFAULT_PORT = 8077
CHUNK = 64 * 1024
PART = ".part"


# ── the box side: trees, manifest, server ────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Tree:
    """A served directory. `include` globs match the path relative to `root` one component at a time (`*` stays inside one
    folder name, so `run_*/attempts.jsonl` never matches `run_1/cycles/attempts.jsonl`); empty = every file. Dot-files and
    `*.part` are never served. `max_age_s`: only files, and only folders, modified within it.

    WHY component-wise with folder pruning: the arm's run tree holds ~7,700 entries and 116 GB (2026-12-07); a manifest must
    descend only into folders an include pattern can reach, or every pull would walk the whole disk the arm writes to."""

    name: str
    root: Path
    include: tuple[str, ...] = ()
    max_age_s: float | None = None

    def admits(self, relative: str) -> bool:
        parts = relative.split("/")
        if any(part.startswith(".") for part in parts) or relative.endswith(PART):
            return False
        return not self.include or any(_match(parts, pattern.split("/"), whole=True) for pattern in self.include)

    def may_contain(self, relative_dir: str) -> bool:
        parts = relative_dir.split("/")
        if any(part.startswith(".") for part in parts):
            return False
        return not self.include or any(_match(parts, pattern.split("/"), whole=False) for pattern in self.include)

    def resolve(self, relative: str) -> Path | None:
        """The file under root for a request path, or None (outside root, not admitted, not a file)."""
        root = self.root.resolve()
        try:
            path = (root / relative).resolve()
            path.relative_to(root)
        except (ValueError, OSError):
            return None
        if not self.admits(relative) or not path.is_file():
            return None
        return path


def _match(parts: list[str], pattern: list[str], whole: bool) -> bool:
    if (len(parts) != len(pattern)) if whole else (len(parts) >= len(pattern)):
        return False
    return all(fnmatch.fnmatchcase(part, glob) for part, glob in zip(parts, pattern))


def parse_tree(spec: str) -> Tree:
    """`name=/root` or `name=/root:glob,glob` or `name=/root:glob@<max_age_hours>h`."""
    name, _, rest = spec.partition("=")
    if not name or not rest:
        raise ValueError(f"tree spec {spec!r}: expected name=/root[:glob,glob][@Nh]")
    max_age_s = None
    if "@" in rest:
        rest, _, age = rest.rpartition("@")
        max_age_s = float(age.rstrip("h")) * 3600.0
    root, _, globs = rest.partition(":")
    return Tree(name, Path(root), tuple(g for g in globs.split(",") if g), max_age_s)


def _scan(tree: Tree, now: float) -> list[dict[str, Any]]:
    entries = []
    root = tree.root
    if not root.is_dir():
        return entries
    for directory, dirs, files in os.walk(root):
        here = Path(directory)
        kept = []
        for name in sorted(dirs):
            relative = (here / name).relative_to(root).as_posix()
            if not tree.may_contain(relative):
                continue
            if tree.max_age_s is not None:
                try:
                    if now - (here / name).stat().st_mtime > tree.max_age_s:
                        continue
                except OSError:
                    continue
            kept.append(name)
        dirs[:] = kept
        for name in sorted(files):
            path = Path(directory) / name
            relative = path.relative_to(root).as_posix()
            if not tree.admits(relative):
                continue
            try:
                stat = path.stat()
            except OSError:
                continue
            if tree.max_age_s is not None and now - stat.st_mtime > tree.max_age_s:
                continue
            entries.append({"path": relative, "size": stat.st_size, "mtime": stat.st_mtime})
    return entries


def manifest(trees: list[Tree], now: float | None = None) -> dict[str, Any]:
    now = time.time() if now is None else now
    return {"schema": SCHEMA, "host": socket.gethostname(), "time": now, "trees": {tree.name: _scan(tree, now) for tree in trees}}


def read_ledger(path: Path | str) -> set[tuple[str, str, int, float]]:
    """Every (tree, path, size, mtime) the server sent to EOF."""
    served = set()
    try:
        lines = Path(path).read_text().splitlines()
    except OSError:
        return served
    for line in lines:
        try:
            entry = json.loads(line)
            served.add((entry["tree"], entry["path"], int(entry["size"]), float(entry["mtime"])))
        except (ValueError, KeyError, TypeError):
            continue
    return served


class RemoteServer:
    """A read-only HTTP view of `trees`. `extra_status()` (optional) adds fields to /status.json."""

    def __init__(self, trees: list[Tree], port: int = DEFAULT_PORT, host: str = "0.0.0.0", ledger: Path | str | None = None,
                 rate_bytes_s: float = 20e6, extra_status: Callable[[], dict] | None = None, manifest_cache_s: float = 5.0) -> None:
        self.trees = {tree.name: tree for tree in trees}
        self.ledger = Path(ledger) if ledger else None
        self.rate_bytes_s = rate_bytes_s
        self.extra_status = extra_status
        self.manifest_cache_s = manifest_cache_s
        self.stats = {"requests": 0, "files_served": 0, "bytes_sent": 0, "refused": 0}
        self._lock = threading.Lock()
        self._manifest: tuple[float, dict] | None = None
        self.httpd = ThreadingHTTPServer((host, port), self._handler())
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        self._thread: threading.Thread | None = None

    def start(self) -> "RemoteServer":
        self._thread = threading.Thread(target=self.httpd.serve_forever, name="remote-files", daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()

    def manifest(self) -> dict:
        # WHY a short cache: a manifest walks every tree; two pulls (or a pull and a status page) a second apart share one walk.
        with self._lock:
            now = time.monotonic()
            if self._manifest is None or now - self._manifest[0] > self.manifest_cache_s:
                self._manifest = (now, manifest(list(self.trees.values())))
            return self._manifest[1]

    def status(self) -> dict:
        document = {"schema": SCHEMA, "host": socket.gethostname(), "time": time.time(), "trees": {}, "server": dict(self.stats)}
        listing = self.manifest()["trees"]
        for name, tree in self.trees.items():
            entries = listing.get(name, [])
            try:
                free = shutil.disk_usage(tree.root).free
            except OSError:
                free = None
            document["trees"][name] = {"files": len(entries), "bytes": sum(e["size"] for e in entries), "free_bytes": free}
        document["served"] = len(read_ledger(self.ledger)) if self.ledger else None
        if self.extra_status is not None:
            try:
                document.update(self.extra_status())
            except Exception as error:  # noqa: BLE001 - a status provider never takes the server down
                document["extra_error"] = f"{type(error).__name__}: {error}"
        return document

    def _record_served(self, tree: str, relative: str, size: int, mtime: float) -> None:
        if self.ledger is None:
            return
        line = json.dumps({"tree": tree, "path": relative, "size": size, "mtime": mtime, "wall": time.time()}) + "\n"
        with self._lock, self.ledger.open("a") as handle:
            handle.write(line)

    def _handler(self) -> type[BaseHTTPRequestHandler]:
        server = self

        class Handler(BaseHTTPRequestHandler):
            server_version = "data-recorder-remote/1"

            def log_message(self, *args: Any) -> None:  # quiet: a pull every 10 min is not news
                pass

            def _json(self, document: dict, code: int = 200) -> None:
                body = json.dumps(document).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self) -> None:  # noqa: N802
                server.stats["requests"] += 1
                path = urllib.parse.unquote(urllib.parse.urlsplit(self.path).path)
                if path in ("/", "/status.json"):
                    return self._json(server.status())
                if path == "/manifest.json":
                    return self._json(server.manifest())
                if path.startswith("/files/"):
                    tree_name, _, relative = path[len("/files/"):].partition("/")
                    tree = server.trees.get(tree_name)
                    file = tree.resolve(relative) if tree else None
                    if file is None:
                        server.stats["refused"] += 1
                        return self._json({"error": "not found"}, 404)
                    return self._send_file(tree_name, relative, file)
                server.stats["refused"] += 1
                return self._json({"error": "not found"}, 404)

            def _send_file(self, tree_name: str, relative: str, file: Path) -> None:
                stat = file.stat()
                size, start, end = stat.st_size, 0, stat.st_size - 1
                ranged = self.headers.get("Range", "")
                if ranged.startswith("bytes="):
                    first, _, last = ranged[6:].partition("-")
                    try:
                        start = int(first) if first else 0
                        end = min(int(last), size - 1) if last else size - 1
                    except ValueError:
                        start, end = 0, size - 1
                    if start > end or start >= size:
                        self.send_response(416)
                        self.send_header("Content-Range", f"bytes */{size}")
                        self.end_headers()
                        return
                    self.send_response(206)
                    self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
                else:
                    self.send_response(200)
                length = end - start + 1 if size else 0
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Length", str(length))
                self.send_header("Last-Modified", self.date_time_string(stat.st_mtime))
                self.send_header("X-Mtime", repr(stat.st_mtime))
                self.send_header("X-Size", str(size))
                self.end_headers()
                sent, began = 0, time.monotonic()
                with file.open("rb") as handle:
                    handle.seek(start)
                    while sent < length:
                        chunk = handle.read(min(CHUNK, length - sent))
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        sent += len(chunk)
                        if server.rate_bytes_s:
                            ahead = sent / server.rate_bytes_s - (time.monotonic() - began)
                            if ahead > 0:
                                time.sleep(ahead)
                server.stats["bytes_sent"] += sent
                if start + sent >= size:  # reached EOF: a whole copy now exists on the other side (with any earlier ranges)
                    server.stats["files_served"] += 1
                    server._record_served(tree_name, relative, size, stat.st_mtime)

        return Handler


# ── the workstation side: pull ───────────────────────────────────────────────────────────────────


@dataclass
class PullResult:
    url: str
    ok: bool = True
    fetched: list[str] = field(default_factory=list)
    bytes: int = 0
    skipped: int = 0
    errors: list[str] = field(default_factory=list)
    unreachable: str = ""

    def as_dict(self) -> dict:
        return {"url": self.url, "ok": self.ok, "fetched": len(self.fetched), "fetched_paths": self.fetched[-50:], "bytes": self.bytes,
                "skipped": self.skipped, "errors": self.errors[-20:], "unreachable": self.unreachable}


def _get(url: str, timeout: float, headers: dict[str, str] | None = None):
    return urllib.request.urlopen(urllib.request.Request(url, headers=headers or {}), timeout=timeout)  # noqa: S310 - LAN URL given by the caller


def _fetch(url: str, target: Path, size: int, mtime: float, timeout: float) -> int:
    """Copy exactly `size` bytes of `url` to `target` via `target.part`, resuming a part left by an earlier run of the same
    version (its sidecar names size + mtime). Returns the bytes transferred."""
    part, sidecar = target.with_name(target.name + PART), target.with_name(target.name + PART + ".json")
    version = {"size": size, "mtime": mtime}
    have = 0
    if part.exists():
        try:
            have = part.stat().st_size if json.loads(sidecar.read_text()) == version else 0
        except (OSError, ValueError):
            have = 0
        if have == 0 or have > size:
            part.unlink(missing_ok=True)
            have = 0
    target.parent.mkdir(parents=True, exist_ok=True)
    sidecar.write_text(json.dumps(version))
    moved = 0
    if have < size:
        # WHY a closed range: a growing file (the low-rate log's open segment) is copied as the manifest saw it; the next pull
        # sees the new size and copies it again.
        with _get(url, timeout, {"Range": f"bytes={have}-{size - 1}"}) as response, part.open("ab") as handle:
            if response.status == 200 and have:  # the server ignored the range: start over
                handle.truncate(0)
                have = 0
            while have + moved < size and (chunk := response.read(CHUNK)):
                keep = chunk[: size - have - moved]
                handle.write(keep)
                moved += len(keep)
    else:
        part.touch()
    got = part.stat().st_size
    if got != size:
        raise OSError(f"short copy: {got} of {size} bytes")
    os.utime(part, (mtime, mtime))
    os.replace(part, target)
    sidecar.unlink(missing_ok=True)
    return moved


def pull(url: str, dest: Path | str, trees: list[str] | None = None, timeout: float = 30.0, root_tree: str | None = None) -> PullResult:
    """Copy every new or changed file the box lists into `dest/<tree>/<path>` (`root_tree`'s files straight into `dest/<path>`,
    so a pulled recorder folder reads like a local one: `dest/dumps/index.jsonl`, `dest/lowrate/`). Idempotent (a file already here at the listed
    size and mtime is skipped), resumable (an interrupted copy resumes from its .part), and concurrent runs exclude each other.
    Writes `dest/pull_status.json` and the box's /status.json as `dest/remote_status.json`."""
    dest = Path(dest)
    dest.mkdir(parents=True, exist_ok=True)
    base = url.rstrip("/")
    result = PullResult(url=base)
    with (dest / ".pull.lock").open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            result.ok, result.errors = False, ["another pull holds the lock"]
            return result
        state_path = dest / ".pull_state.json"
        try:
            state = json.loads(state_path.read_text())
        except (OSError, ValueError):
            state = {}
        try:
            with _get(f"{base}/manifest.json", timeout) as response:
                listing = json.load(response)
        except (urllib.error.URLError, OSError, ValueError) as error:
            result.ok, result.unreachable = False, f"{type(error).__name__}: {error}"
            _write_status(dest, result)
            return result
        if listing.get("schema") != SCHEMA:
            result.ok = False
            result.errors.append(f"unexpected schema {listing.get('schema')!r}")
            _write_status(dest, result)
            return result
        for tree, entries in sorted(listing.get("trees", {}).items()):
            if trees and tree not in trees:
                continue
            for entry in entries:
                relative = str(entry["path"])
                if relative.startswith("/") or ".." in relative.split("/"):
                    result.errors.append(f"refused path {tree}/{relative}")
                    continue
                key = f"{tree}/{relative}"
                size, mtime = int(entry["size"]), float(entry["mtime"])
                target = dest / relative if tree == root_tree else dest / tree / relative
                if state.get(key) == [size, mtime] and target.exists() and target.stat().st_size == size:
                    result.skipped += 1
                    continue
                file_url = f"{base}/files/{urllib.parse.quote(tree)}/{urllib.parse.quote(relative)}"
                try:
                    result.bytes += _fetch(file_url, target, size, mtime, timeout)
                except (urllib.error.URLError, OSError) as error:
                    result.errors.append(f"{key}: {type(error).__name__}: {error}")
                    continue
                state[key] = [size, mtime]
                result.fetched.append(key)
                # WHY save per file: a pull killed half-way keeps what it finished
                _atomic_write(state_path, json.dumps(state))
        with contextlib.suppress(urllib.error.URLError, OSError, ValueError):
            with _get(f"{base}/status.json", timeout) as response:
                _atomic_write(dest / "remote_status.json", json.dumps(json.load(response), indent=1))
        result.ok = not result.errors
        _write_status(dest, result)
        return result


def _atomic_write(path: Path, text: str) -> None:
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(text)
    os.replace(temporary, path)


def _write_status(dest: Path, result: PullResult) -> None:
    document = {"time": time.time(), **result.as_dict()}
    try:
        previous = json.loads((dest / "pull_status.json").read_text())
    except (OSError, ValueError):
        previous = {}
    document["last_ok"] = document["time"] if result.ok else previous.get("last_ok")
    _atomic_write(dest / "pull_status.json", json.dumps(document, indent=1))


def pull_main(args: argparse.Namespace) -> int:
    """`data-recorder pull`: 0 copied (or nothing new), 1 some files failed, 2 the box did not answer."""
    result = pull(args.url, args.dest, trees=args.tree or None, timeout=args.timeout, root_tree=args.root_tree)
    if result.unreachable:
        print(f"pull {result.url}: unreachable ({result.unreachable})", file=sys.stderr)
        return 2
    print(f"pull {result.url}: {len(result.fetched)} fetched ({result.bytes / 1e6:.1f} MB), {result.skipped} unchanged"
          + (f", {len(result.errors)} errors: {result.errors[:3]}" if result.errors else ""))
    return 0 if result.ok else 1


def add_pull_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--url", required=True, help="the box's remote-files server, e.g. http://192.168.1.67:8077")
    parser.add_argument("--dest", required=True, help="the archive directory, e.g. /archive/datasets/bam_rig/minipc")
    parser.add_argument("--tree", action="append", default=None, help="only this tree (repeatable; default: every tree the box lists)")
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--root-tree", default=None, help="this tree's files go straight into --dest (e.g. recorder: dest/dumps, dest/lowrate)")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m data_recorder.remote_pull", description=__doc__.split("\n\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    serve = commands.add_parser("serve", help="serve trees read-only over HTTP (the box side)")
    serve.add_argument("--tree", action="append", required=True, help="name=/root[:glob,glob][@Nh] (repeatable)")
    serve.add_argument("--port", type=int, default=DEFAULT_PORT)
    serve.add_argument("--host", default="0.0.0.0")
    serve.add_argument("--ledger", default=None, help="served.jsonl: what reached EOF (the disk ring deletes only those)")
    serve.add_argument("--rate", type=float, default=20e6, help="bytes/s per response (default 20 MB/s)")
    add_pull_arguments(commands.add_parser("pull", help="copy new files into an archive (the workstation side)"))
    args = parser.parse_args(argv)
    if args.command == "pull":
        return pull_main(args)
    server = RemoteServer([parse_tree(spec) for spec in args.tree], port=args.port, host=args.host, ledger=args.ledger,
                          rate_bytes_s=args.rate).start()
    print(f"serving {', '.join(server.trees)} on {args.host}:{server.port}", flush=True)
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    server.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
