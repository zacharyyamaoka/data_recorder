"""Hub: a robot's history on Foxglove's Data Platform, so clicking the device in Foxglove shows its timeline.

Our domain, Foxglove's nouns (docs/FOXGLOVE_HUB.md):

    Device       a catalog robot id ("bam-arm", "sim:bam_fb_v2") -> one Foxglove device (`device_name`)
    Recording    one local file that holds part of a device's history: a run/1.x MCAP chunk (uploadable), or a
                 low-rate / dump .rrd or a pulled box session folder (listed, not uploadable: Foxglove indexes MCAP/bag)
    HubEvent     a catalog Moment (coded event, dump, run start/end, session outcome) -> a Foxglove Event
                 (start, end, metadata) on that device
    Upload       one Recording chosen to go up, and why (`plan_uploads`)
    Budget       what the Pro plan gives (1 TB stored, 1 TB/month indexed, 100 GB/month egress) and the window pad

Verbs are plain functions over those values:

    recordings("bam-arm", since)              every local Recording of the robot (MCAP chunks, .rrd, sessions)
    hub_events("bam-arm", since)              its catalog moments as HubEvents (events_of: keyed by what each event is)
    plan_uploads(recordings, events, budget)  PURE: which recordings go up (low tier always; full rate only near events
                                              or in keep runs; never raw camera at full rate; within the budget)
    stage(plan, outbox)                       hand the plan to Foxlet: hard-link each MCAP into its watched folder
    upload(hub, recording, device)            the REST path (signed URL): backfill, sims, no Foxlet
    upload_events(hub, events, device)        POST /v1/events, each once (a local ledger + a stable metadata key, and Foxglove
                                              asked what it already holds), retried on 429/5xx with backoff (no batch endpoint)
    note_upload(device, key, bytes)           the ledger's one CONFIRMED-upload row; "staged" (Foxlet's outbox) never counts
    staged_keys / expired_staged_keys         files waiting on Foxlet, and those whose wait ran out (staged again next sync)
    ledger_status(device)                     the one line `hub status` prints about the ledger
    ledger_budget(base)                       the Budget less what the ledgers say is already up (stored, this month)
    device_properties(hub, wanted)            only the keys the org defined as device custom properties
    devices(hub) / ensure_device(hub, name)   GET/POST /v1/devices (ensure is idempotent)
    sync(robot, since, ...)                   all of the above for one robot; `dry_run` reads only local files

WHY functions over frozen dataclasses, no Uploader/Replication class (Zach, 2026-12-07): types flow, verbs are module
functions, and the Foxglove nouns are kept so it maps 1:1 onto their hub.

WHY Foxlet first (stock first): Foxglove's own daemon (formerly "Foxglove Agent") watches a folder, uploads every closed
MCAP to its device with a device token, retries, dedupes and can auto-delete. It runs on the workstation over the
pulled /archive folders (the mini PC is balenaOS: nothing installs there). Our part is choosing WHICH files go into its
folder (the cost policy) and posting events, which Foxlet does not do. The REST upload is kept for what Foxlet does
not cover: one-off backfill and sim devices (one Foxlet per device token).

Credentials: FOXGLOVE_API_KEY from the environment, else ~/.config/foxglove/api_key (mode 600). The key is never
printed, logged or written. Stdlib only (urllib).
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import logging
import os
import re
import shutil
import stat
import time
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Iterable, Mapping, Sequence
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

API_URL = os.environ.get("FOXGLOVE_API_URL", "https://api.foxglove.dev")
KEY_FILE = Path("~/.config/foxglove/api_key").expanduser()
LEDGER_DIR = Path(os.environ.get("DATA_RECORDER_HUB_STATE", "~/.local/state/data-recorder/hub")).expanduser()
# WHY on /archive: one ZFS filesystem with the runs, so staging is a hard link (no copy, no second GB on disk)
OUTBOX = Path(os.environ.get("DATA_RECORDER_HUB_OUTBOX", "/archive/datasets/foxglove_outbox"))

UPLOADABLE = (".mcap", ".bag")  # what Foxglove indexes (docs: Foxlet WATCH_INCLUDE_SUFFIXES, data/upload filename)
# a topic that carries pictures, and the byte rate above which a chunk with one counts as RAW camera (cost policy).
# WHY a byte rate, not the topic name alone: the sppm runs carry /camera/look (a look's result, ~11 kB/s) beside the
# joints; the name rule alone dropped 910 of their chunks. 50 kB/s is ~4.3 GB/day, a 640x480 JPEG at ~1 Hz.
CAMERA_TOPIC = re.compile(r"camera|image|jpe?g|rgb|depth|video|frame|cloud|obsbot|d4[0-9]5", re.IGNORECASE)
RAW_CAMERA_BYTES_PER_S = 50_000
# WHY the low tier's picture rate is taken over a minute at least: the always-on low tier keeps one frame a minute per camera
# (sinks.LowRateRunSink image_every_s = 60), and each frame lands alone in a zero-length chunk; over the old 1 s floor a
# 0.3 MB frame read as 300 kB/s of raw camera, so 80 of 80 such chunks in two days were skipped (measured 2026-12-08) and
# the camera glance never reached the device timeline. A "low" chunk that really streams pictures still exceeds the rate.
LOW_TIER_FRAME_EVERY_S = 60.0
# A microphone's PCM topic (schema.audio_path: /devices/<microphone>/audio/<domain>). 48 kHz stereo S16 is 192 kB/s raw.
RAW_AUDIO_TOPIC = re.compile(r"/audio(/|$)")
RAW_AUDIO_BYTES_PER_S = 50_000
GB = 1e9
TB = 1e12
LOG = logging.getLogger("data_recorder.hub")
# Foxglove's device name rule (docs.foxglove.dev/api POST /v1/devices, 2026-12-07): ^[A-Za-z0-9_.-]+$, at most 100 characters
DEVICE_NAME_MAX = 100
# WHY retries: the API answers 429 when rate-limited and asks for backoff (docs.foxglove.dev/api "Rate limits"); a 5xx is
# transient. Events have no batch endpoint (POST /v1/events creates one), so each is retried on its own, and the ledger
# notes each success at once: an interrupted run resumes where it stopped.
RETRY_CODES = frozenset({429, 500, 502, 503, 504})
RETRY_ATTEMPTS = 5
RETRY_BASE_S = 1.0
RETRY_MAX_S = 60.0
# Foxlet (formerly "Foxglove Agent"): its binary and its envfile (docs.foxglove.dev/docs/fleet/foxlet/installation)
FOXLET_BINARIES = ("foxlet", "foxglove-agent")
FOXLET_ENVFILES = (Path("/etc/foxglove/agent/envfile"), Path("/etc/foxlet/envfile"))


def no_key_message() -> str:
    """The one line a missing key prints: where to put it."""
    return (f"no Foxglove API key: put it in {KEY_FILE} (chmod 600) or export FOXGLOVE_API_KEY "
            "(create one at app.foxglove.dev > Settings > API keys)")

# Foxglove Pro, 2026-12-07 (foxglove.dev/pricing, docs.foxglove.dev/docs/pricing): first overage tier, $ per TB
PRO_STORAGE_INCLUDED = 1 * TB  # average hourly stored bytes over the month
PRO_INDEXING_INCLUDED = 1 * TB  # per month: every uploaded byte
PRO_EGRESS_INCLUDED = 100 * GB  # per month: every byte streamed or downloaded OUT of Foxglove (viewing), not uploads
PRO_DEVICES_INCLUDED = 5  # monthly ACTIVE devices
STORAGE_PER_TB_MONTH = 50.0
INDEXING_PER_TB = 35.0
EGRESS_PER_TB = 150.0
DEVICE_PER_MONTH = 20.0


# ---------------------------------------------------------------- types


@dataclasses.dataclass(frozen=True)
class Hub:
    """Where the API is and the key to it. `repr` never shows the key."""

    url: str = API_URL
    key: str = dataclasses.field(default="", repr=False)


@dataclasses.dataclass(frozen=True)
class Device:
    name: str
    id: str | None = None
    robot: str = ""  # the catalog robot id it stands for
    properties: Mapping[str, Any] = dataclasses.field(default_factory=dict)


@dataclasses.dataclass(frozen=True)
class Recording:
    """One local file (or folder) holding part of a robot's history, and the facts the cost policy needs."""

    robot: str
    path: Path
    key: str  # stable across machines and re-runs: "<run_id>/<file>"; Foxglove dedupes uploads by it
    start: float  # epoch s
    end: float
    bytes: int
    tier: str  # "full" | "low" (run/1.x fidelity tier, or the recorder's low-rate log)
    kind: str  # "run" | "lowrate" | "dump" | "session"
    format: str  # "mcap" | "rrd" | "session"
    keep: bool = False  # run.json keep: always goes up
    topics: Mapping[str, int] = dataclasses.field(default_factory=dict)
    being_written: bool = False  # an MCAP chunk without its footer whose file changed lately: its recorder is not done

    @property
    def uploadable(self) -> bool:
        return self.path.suffix in UPLOADABLE

    @property
    def has_raw_audio(self) -> bool:
        """A microphone's PCM topic (`.../audio/<domain>`, foxglove.RawAudio) at a sound-sized byte rate."""
        seconds = max(self.end - self.start, 1.0)
        return any(RAW_AUDIO_TOPIC.search(topic) for topic in self.topics) and self.bytes / seconds > RAW_AUDIO_BYTES_PER_S

    @property
    def has_camera(self) -> bool:
        """A picture topic AND a picture-sized byte rate: raw camera, not a look's result or the low tier's glance."""
        seconds = max(self.end - self.start, LOW_TIER_FRAME_EVERY_S if self.tier == "low" else 1.0)
        # WHY not an audio topic: the OBSBOT's microphone is /devices/obsbot_mic/audio/..., camera-named but sound (rule 2b)
        return (any(CAMERA_TOPIC.search(topic) and not RAW_AUDIO_TOPIC.search(topic) for topic in self.topics)
                and self.bytes / seconds > RAW_CAMERA_BYTES_PER_S)


@dataclasses.dataclass(frozen=True)
class HubEvent:
    """A Foxglove Event: [start, end] on a device with string metadata. `key` makes posting it idempotent."""

    device: str
    start: float
    end: float
    metadata: Mapping[str, str]
    key: str

    def body(self, device_id: str | None = None) -> dict[str, Any]:
        """The POST /v1/events body (foxglove-client create_event): deviceId or deviceName, RFC3339 start/end."""
        target = {"deviceId": device_id} if device_id else {"deviceName": self.device}
        return {**target, "start": rfc3339(self.start), "end": rfc3339(self.end), "metadata": dict(self.metadata)}


@dataclasses.dataclass(frozen=True)
class Budget:
    """What one sync may add. `stored_bytes` is what the org already holds (coverage, or the ledger's sum)."""

    storage_bytes: float = PRO_STORAGE_INCLUDED
    stored_bytes: float = 0.0
    monthly_indexing_bytes: float = PRO_INDEXING_INCLUDED
    indexed_this_month_bytes: float = 0.0
    pad_s: float = 30.0  # full-rate data kept on each side of an event worth it

    @property
    def remaining_bytes(self) -> float:
        return max(0.0, min(self.storage_bytes - self.stored_bytes, self.monthly_indexing_bytes - self.indexed_this_month_bytes))


@dataclasses.dataclass(frozen=True)
class Upload:
    recording: Recording
    reason: str  # "low tier" | "keep run" | "near <event text>"


@dataclasses.dataclass(frozen=True)
class Skip:
    recording: Recording
    reason: str  # "not MCAP (.rrd)" | "raw camera at full rate" | "full rate, no event near" | "over budget" | "already up" | "still being written"


@dataclasses.dataclass(frozen=True)
class Plan:
    uploads: tuple[Upload, ...]
    skipped: tuple[Skip, ...]
    budget: Budget

    @property
    def bytes(self) -> int:
        return sum(upload.recording.bytes for upload in self.uploads)


class HubError(RuntimeError):
    pass


class MissingKey(HubError):
    def __init__(self) -> None:
        super().__init__(no_key_message())


# ---------------------------------------------------------------- naming, time, credentials


def device_name(robot: str) -> str:
    """The Foxglove device for a catalog robot id. WHY one-to-one and readable: clicking "bam-arm" in Foxglove is the
    same robot as `robot-view bam-arm`. A sim keeps its robot in the name ("sim:bam_fb_v2" -> "sim-bam_fb_v2"): ':'
    is a separator in Foxglove's search syntax, so it is avoided. Always within Foxglove's rule (POST /v1/devices):
    ^[A-Za-z0-9_.-]+$, at most DEVICE_NAME_MAX characters."""
    name = re.sub(r"[^A-Za-z0-9_.-]+", "-", robot).strip("-") or "unknown"
    if len(name) > DEVICE_NAME_MAX:  # keep it unique: a short hash of the full id replaces the tail
        name = name[:DEVICE_NAME_MAX - 9] + "-" + hashlib.sha1(robot.encode()).hexdigest()[:8]
    return name


def rfc3339(epoch: float) -> str:
    """RFC3339 UTC with nanoseconds, the API's timestamp format."""
    seconds = int(epoch // 1)
    nanos = int(round((epoch - seconds) * 1e9))
    if nanos >= 1_000_000_000:
        seconds, nanos = seconds + 1, nanos - 1_000_000_000
    return datetime.fromtimestamp(seconds, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S") + f".{nanos:09d}Z"


def api_key(environ: Mapping[str, str] | None = None, key_file: Path | None = None) -> str | None:
    """The key from FOXGLOVE_API_KEY, else the key file. A key file others can read is refused (it would leak)."""
    environ = os.environ if environ is None else environ
    if environ.get("FOXGLOVE_API_KEY", "").strip():
        return environ["FOXGLOVE_API_KEY"].strip()
    key_file = KEY_FILE if key_file is None else key_file
    try:
        mode = key_file.stat().st_mode
    except OSError:
        return None
    if mode & (stat.S_IRWXG | stat.S_IRWXO):
        raise HubError(f"{key_file} is readable by others: chmod 600 {key_file}")
    text = key_file.read_text().strip()
    return text or None


def connect(url: str | None = None, key: str | None = None) -> Hub:
    """A Hub for the API, or MissingKey with the one line that says where the key goes."""
    key = key if key is not None else api_key()
    if not key:
        raise MissingKey()
    return Hub(url or API_URL, key)


# ---------------------------------------------------------------- HTTP


def request(hub: Hub, method: str, path: str, body: Any = None, params: Mapping[str, Any] | None = None) -> Any:
    """One JSON call. Errors carry the API's own `error` text, never the key."""
    query = urllib.parse.urlencode({k: v for k, v in (params or {}).items() if v is not None})
    url = hub.url.rstrip("/") + path + (f"?{query}" if query else "")
    data = None if body is None else json.dumps(body).encode()
    call = urllib.request.Request(url, data=data, method=method,
                                  headers={"Authorization": f"Bearer {hub.key}", "Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(call, timeout=60) as response:
            raw = response.read()
    except urllib.error.HTTPError as error:
        try:
            message = json.loads(error.read() or b"{}").get("error", "")
        except ValueError:
            message = ""
        raise HubHTTPError(error.code, f"{method} {path}: HTTP {error.code} {message}".rstrip(),
                           _retry_after(error.headers.get("Retry-After") if error.headers else None)) from None
    return json.loads(raw) if raw else None


def _retry_after(value: str | None) -> float | None:
    try:
        return max(0.0, float(value)) if value is not None else None
    except ValueError:
        return None


def retrying(call: Any, *, attempts: int = RETRY_ATTEMPTS, base_s: float = RETRY_BASE_S, sleep: Any = time.sleep) -> Any:
    """`call()`, retried on 429 and 5xx with exponential backoff (1, 2, 4 ... s, capped), honouring Retry-After. Any other
    error, or the last attempt's, is raised."""
    for attempt in range(attempts):
        try:
            return call()
        except HubHTTPError as error:
            if error.code not in RETRY_CODES or attempt == attempts - 1:
                raise
            wait = error.retry_after if error.retry_after is not None else base_s * 2**attempt
            LOG.warning("%s; retry %d of %d in %.1f s", error, attempt + 1, attempts - 1, min(wait, RETRY_MAX_S))
            sleep(min(wait, RETRY_MAX_S))
    raise AssertionError("unreachable")


class HubHTTPError(HubError):
    def __init__(self, code: int, message: str, retry_after: float | None = None) -> None:
        super().__init__(message)
        self.code = code
        self.retry_after = retry_after


def _device(row: Mapping[str, Any], robot: str = "") -> Device:
    return Device(row["name"], row.get("id"), robot, row.get("properties") or {})


def devices(hub: Hub) -> list[Device]:
    """GET /v1/devices."""
    return [_device(row) for row in request(hub, "GET", "/v1/devices") or []]


def device_properties(hub: Hub, wanted: Mapping[str, Any]) -> dict[str, Any]:
    """The subset of `wanted` the org has defined as DEVICE custom properties (GET /v1/custom-properties?resourceType=device).
    WHY: the API ignores keys that are not defined custom properties, so sending them is silent data loss; and defining one
    is an org admin's call. Nothing is sent if the list cannot be read (a project-limited key, an older API)."""
    if not wanted:
        return {}
    try:
        defined = request(hub, "GET", "/v1/custom-properties", params={"resourceType": "device"}) or []
    except HubHTTPError:
        return {}
    keys = {row.get("key") for row in defined if row.get("resourceType", "device") == "device"}
    return {key: value for key, value in wanted.items() if key in keys}


def ensure_device(hub: Hub, name: str, properties: Mapping[str, Any] | None = None) -> Device:
    """The device named `name`, created on first use. Idempotent: GET /v1/devices/{name}, POST /v1/devices on 404.
    `properties` are sent only as given: pass them through `device_properties` first (only defined keys are kept)."""
    try:
        return _device(request(hub, "GET", f"/v1/devices/{urllib.parse.quote(name, safe='')}"))
    except HubHTTPError as error:
        if error.code != 404:
            raise
    body = {"name": name, **({"properties": dict(properties)} if properties else {})}
    return _device(request(hub, "POST", "/v1/devices", body))


def upload(hub: Hub, recording: Recording, device: Device) -> dict[str, Any]:
    """The signed-URL upload: POST /v1/data/upload {deviceId|deviceName, filename, key} -> {link}; PUT the bytes to
    `link` (no Authorization header: the link is pre-signed for the storage bucket). `key` dedupes re-uploads."""
    target = {"deviceId": device.id} if device.id else {"deviceName": device.name}
    filename = recording.key.replace("/", "__")  # Foxglove infers the format from the extension; the key keeps it unique
    answer = retrying(lambda: request(hub, "POST", "/v1/data/upload", {**target, "filename": filename, "key": recording.key}))
    link = answer["link"]
    with open(recording.path, "rb") as handle:
        put = urllib.request.Request(link, data=handle, method="PUT",
                                     headers={"Content-Type": "application/octet-stream",
                                              "Content-Length": str(recording.bytes)})
        try:
            with urllib.request.urlopen(put, timeout=600) as response:
                code = response.status
        except urllib.error.HTTPError as error:
            raise HubHTTPError(error.code, f"PUT signed link for {recording.key}: HTTP {error.code}") from None
    return {"key": recording.key, "request_id": answer.get("requestId"), "code": code, "bytes": recording.bytes}


def coverage(hub: Hub, device: str, start: float, end: float) -> list[dict[str, Any]]:
    """GET /v1/data/coverage: the spans Foxglove holds for the device (what its timeline shows)."""
    return request(hub, "GET", "/v1/data/coverage", params={"deviceName": device, "start": rfc3339(start), "end": rfc3339(end)}) or []


# ---------------------------------------------------------------- ledger (what already went up, from here)


def ledger_path(device: str, directory: Path | None = None) -> Path:
    return (LEDGER_DIR if directory is None else directory) / f"{device}.jsonl"


def ledger(device: str, directory: Path | None = None) -> list[dict[str, Any]]:
    try:
        lines = ledger_path(device, directory).read_text().splitlines()
    except OSError:
        return []
    rows = []
    for line in lines:
        try:
            rows.append(json.loads(line))
        except ValueError:
            continue
    return rows


# What a ledger row's `kind` means. WHY "staged" is apart: a file hard-linked into Foxlet's outbox is NOT on Foxglove yet
# (Foxlet may be stopped, its token wrong, the import may fail); counting it as up would skip it forever.
CONFIRMED_KINDS = ("upload", "event")


def done_keys(device: str, directory: Path | None = None) -> frozenset[str]:
    """Keys Foxglove has confirmed (a REST upload answered, an event created). Never a merely staged file."""
    return frozenset(row["key"] for row in ledger(device, directory) if row.get("key") and row.get("kind") in CONFIRMED_KINDS)


# WHY a staged row expires (2026-12-08): nothing here learns that Foxlet uploaded a file (that needs Foxlet's import status
# or a per-file coverage check, worth building only once Foxlet is adopted), so a "staged" row used to hold its file back
# from every later Foxlet sync for good. A day is far longer than Foxlet takes with a file it can upload; after it the
# file is handed over again: the hard link is idempotent and Foxglove dedupes an upload by its key.
STAGED_EXPIRY_S = 24 * 3600.0


def _staged(device: str, directory: Path | None, now: float | None) -> tuple[frozenset[str], frozenset[str]]:
    """(waiting, expired) keys handed to Foxlet and never confirmed, by the age of each key's NEWEST staged row."""
    now = time.time() if now is None else now
    newest: dict[str, float] = {}
    for row in ledger(device, directory):
        if row.get("key") and row.get("kind") == "staged":
            # a row without its wall time cannot be aged: it counts as expired, so its file is offered again, not held
            newest[row["key"]] = max(newest.get(row["key"], float("-inf")), float(row.get("wall") or float("-inf")))
    done = done_keys(device, directory)
    waiting = {key for key, wall in newest.items() if key not in done and now - wall < STAGED_EXPIRY_S}
    return frozenset(waiting), frozenset(set(newest) - done - waiting)


def staged_keys(device: str, directory: Path | None = None, now: float | None = None) -> frozenset[str]:
    """Keys handed to Foxlet in the last STAGED_EXPIRY_S and not (yet) confirmed uploaded: what a Foxlet sync holds back."""
    return _staged(device, directory, now)[0]


def expired_staged_keys(device: str, directory: Path | None = None, now: float | None = None) -> frozenset[str]:
    """Keys handed to Foxlet over STAGED_EXPIRY_S ago and never confirmed: the next Foxlet sync stages them again."""
    return _staged(device, directory, now)[1]


def ledger_status(device: str, directory: Path | None = None, now: float | None = None) -> str:
    """The one line `hub status` prints about this machine's ledger: files waiting on Foxlet, files whose wait expired,
    confirmed uploads and their bytes, events posted. Files are counted once however often they were staged."""
    rows = ledger(device, directory)
    waiting, expired = _staged(device, directory, now)
    uploads = [row for row in rows if row.get("kind") == "upload"]
    events = sum(row.get("kind") == "event" for row in rows)
    sent = sum(int(row.get("bytes") or 0) for row in uploads)
    hours = STAGED_EXPIRY_S / 3600
    late = (f" + {len(expired)} more expired (staged over {hours:g} h ago, never confirmed: the next Foxlet sync stages "
            f"{'it' if len(expired) == 1 else 'them'} again)") if expired else ""
    return (f"device {device}: ledger {ledger_path(device, directory)}: {len(waiting)} staged for Foxlet, not confirmed{late}, "
            f"{len(uploads)} uploaded ({sent / 1e9:.2f} GB), {events} event{'' if events == 1 else 's'} posted")


def _note(device: str, row: Mapping[str, Any], directory: Path | None = None) -> None:
    path = ledger_path(device, directory)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "a") as handle:
        handle.write(json.dumps({"wall": time.time(), **row}) + "\n")


def note_upload(device: str, key: str, size: int, *, request_id: str | None = None, via: str = "api",
                directory: Path | None = None) -> None:
    """Record one CONFIRMED upload of `key` (`size` bytes) to `device` in the ledger: what done_keys and the budget read."""
    _note(device, {"kind": "upload", "key": key, "bytes": int(size), "request_id": request_id, "via": via}, directory)


def ledger_budget(base: Budget | None = None, directory: Path | None = None, now: float | None = None) -> Budget:
    """`base` with what the ledgers say is already on Foxglove: `stored_bytes` = every confirmed upload from this machine (all
    devices: the 1 TB is the org's), `indexed_this_month_bytes` = those in the current UTC month. WHY: a dry run must show
    the room that is really left, not a fresh 1 TB every time. Retention or deletes on Foxglove are not seen here."""
    base = base or Budget()
    folder = LEDGER_DIR if directory is None else directory
    month = datetime.fromtimestamp(time.time() if now is None else now, timezone.utc).strftime("%Y-%m")
    stored = indexed = 0.0
    for path in sorted(folder.glob("*.jsonl")) if folder.is_dir() else ():
        for row in ledger(path.stem, folder):
            if row.get("kind") != "upload":
                continue
            size = float(row.get("bytes") or 0)
            stored += size
            if datetime.fromtimestamp(float(row.get("wall") or 0), timezone.utc).strftime("%Y-%m") == month:
                indexed += size
    return dataclasses.replace(base, stored_bytes=base.stored_bytes + stored,
                               indexed_this_month_bytes=base.indexed_this_month_bytes + indexed)


# ---------------------------------------------------------------- events


def event_of(moment: Any, device: str, dump: str = "") -> HubEvent:
    """A catalog Moment as a Foxglove Event. Metadata values are strings (the API's type); a coded event's args
    become `arg.<name>`. `dump` is the dump's identity (`dump_identity`) when the moment is a dump's.

    `key` makes posting it idempotent, so it is built from what the event IS, never from how it reads:
        a dump          robot + the dump's identity (its file's name and day)
        a coded event   robot + code + source + its own time, to the millisecond
        a run's event   robot + the run (ref) + the event's name (the word before the colon) + its time, to the ms
    WHY not the display text (2026-12-08): the key used to be sha1(robot | time | text); that day's catalog work reworded
    dump moments, moved them to the box's write time and put args into coded text, and each such change would have
    posted the device's whole event history a second time. Nothing had been uploaded yet (no key, no ledger), so the
    rule changed with nothing to migrate. Known limit: an event the catalog first shows from one origin and later from
    another (the workstation's relay, then the box's own row or the pulled session folder: another source, another
    stamp) is a new key; sync a window the box's pull has already covered."""
    end = moment.end if moment.end is not None and moment.end >= moment.t else moment.t
    metadata = {"text": str(moment.text)[:1000], "level": str(moment.level), "robot": str(moment.robot), "source": "data_recorder"}
    if moment.code:
        metadata["code"] = str(moment.code)
    if moment.ref:
        metadata["ref"] = str(moment.ref)
    for name, value in (moment.args or {}).items():
        metadata[f"arg.{name}"] = value if isinstance(value, str) else json.dumps(value)
    millisecond = int(round(float(moment.t) * 1000))
    if dump:
        metadata["kind"], metadata["dump"] = "dump", dump
        identity = f"{moment.robot}|dump|{dump}"
    elif moment.code:
        identity = f"{moment.robot}|{moment.code}|{getattr(moment, 'source', '')}|{millisecond}"
    else:
        identity = f"{moment.robot}|{moment.ref}|{str(moment.text).partition(':')[0]}|{millisecond}"
    key = hashlib.sha1(identity.encode()).hexdigest()[:20]
    metadata["key"] = key
    return HubEvent(device, float(moment.t), float(end), metadata, key)


def dump_identity(item: Any) -> str:
    """A dump's name for good: `<UTC day>/<file stem>` of the ORIGINAL dump (the box's own, for the workstation's copy
    of a box ring), the same whether only the copy is here yet or both.
    WHY the day is worked out: a dump's file is named by its time of day only (dump_153904_<why>), so the same name comes
    round again; the day is the one that puts that time of day nearest the dump's end (a copy ends seconds after the
    box wrote its own; a workstation names its dumps in local time, hours off, never near twelve)."""
    name = str(item.extra.get("box_dump") or item.id)
    written = float(item.extra.get("written", item.end))
    day = written - written % 86400
    stamp = re.match(r"dump_(\d{2})(\d{2})(\d{2})", name)
    if stamp:
        hours, minutes, seconds = (int(part) for part in stamp.groups())
        time_of_day = hours * 3600 + minutes * 60 + seconds
        day = min((day - 86400, day, day + 86400), key=lambda candidate: abs(candidate + time_of_day - written))
    return f"{datetime.fromtimestamp(day, timezone.utc):%Y-%m-%d}/{name}"


def events_of(moments: Iterable[Any], device: str, items: Iterable[Any] = ()) -> list[HubEvent]:
    """Catalog moments as HubEvents, each with its own key. `items` are the catalog items of the same window: they say
    which moments are dumps (by the item, not by the moment's wording). Events that would share a key (the same code
    from the same source in one millisecond) keep their order: the first has the plain key, the next ones a numbered one,
    so a row added later never renames the rows before it."""
    dumps: dict[str, list[Any]] = {}
    for item in items:
        if item.kind == "dump":
            dumps.setdefault(item.id, []).append(item)
    events: list[HubEvent] = []
    taken: dict[str, int] = {}
    for moment in moments:
        same_name = dumps.get(moment.ref, ()) if not moment.code else ()
        # the id carries no date: of the dumps with this name, the one written when the moment says
        dump = min(same_name, key=lambda item: abs(float(item.extra.get("written", item.end)) - moment.t), default=None)
        event = event_of(moment, device, dump_identity(dump) if dump is not None else "")
        count = taken.get(event.key, 0)
        taken[event.key] = count + 1
        if count:
            key = hashlib.sha1(f"{event.key}|{count}".encode()).hexdigest()[:20]
            event = dataclasses.replace(event, key=key, metadata={**event.metadata, "key": key})
        events.append(event)
    return events


def hub_events(robot: str, since: float, until: float | None = None) -> list[HubEvent]:
    """The robot's catalog moments in [since, until] as HubEvents on its device."""
    from data_recorder import catalog

    until = time.time() if until is None else until
    items = catalog.timeline(robot, since, until)
    return events_of(catalog.events(robot, since, until, items=items), device_name(robot), items)


def upload_events(hub: Hub, events: Iterable[HubEvent], device: Device, directory: Path | None = None, *,
                  sleep: Any = time.sleep) -> list[dict[str, Any]]:
    """POST /v1/events for each event neither the ledger nor Foxglove has (the API has no batch create). Returns what
    this call created. Each success is noted at once, so a re-run, or one resumed after a failure, posts nothing twice.

    WHY Foxglove is asked too (2026-12-08): the ledger is this machine's memory, and it can be behind the truth: a POST
    that answered 5xx or lost its connection AFTER the event was stored, a kill between a POST and its ledger line, a
    wiped state dir, a second machine. Every event carries our key in its metadata, so one listing of the window before
    posting, and a look-up after each failed POST, find what is already there; it is then noted (`found`), not posted."""
    seen = set(done_keys(device.name, directory))
    unseen = []
    for event in events:
        if f"event:{event.key}" not in seen:
            seen.add(f"event:{event.key}")
            unseen.append(event)
    if not unseen:
        return []
    there = events_on_hub(hub, device, min(event.start for event in unseen), max(event.end for event in unseen))
    created = []
    for event in unseen:
        row = there.get(event.key)
        if row is None:
            row = _post_event(hub, event, device, sleep)
            created.append(row)
        _note(device.name, {"kind": "event", "key": f"event:{event.key}", "id": (row or {}).get("id"),
                            **({"found": True} if event.key in there else {})}, directory)
    return created


EVENTS_PER_PAGE = 1000


def events_on_hub(hub: Hub, device: Device, start: float, end: float, key: str | None = None) -> dict[str, dict[str, Any]]:
    """GET /v1/events: the device's events in [start, end] that carry OUR metadata key, by that key (`key` asks for one).
    WHY the key is compared here and the query is only a hint: the call's filter syntax was read from the docs
    (docs.foxglove.dev/api, 2026-12-07) and never run against the real service; a looser match must not make another
    event stand in for ours. WHY an error is an empty answer: without the listing the ledger still guards a re-run."""
    target = {"deviceId": device.id} if device.id else {"deviceName": device.name}
    # WHY a second each side: start and end are printed to the nanosecond from floats; the window must not round inward
    asked = {**target, "start": rfc3339(start - 1.0), "end": rfc3339(end + 1.0), "query": f"key:{key}" if key else None,
             "limit": EVENTS_PER_PAGE}
    found: dict[str, dict[str, Any]] = {}
    offset = 0
    while True:
        try:
            page = request(hub, "GET", "/v1/events", params={**asked, "offset": offset}) or []
        except (HubHTTPError, OSError) as error:
            LOG.warning("cannot list the events on %s (%s); going by the ledger alone", device.name, error)
            return found
        for row in page:
            theirs = (row.get("metadata") or {}).get("key")
            if theirs and (key is None or theirs == key):
                found.setdefault(theirs, row)
        if len(page) < EVENTS_PER_PAGE:
            return found
        offset += len(page)


def _post_event(hub: Hub, event: HubEvent, device: Device, sleep: Any) -> dict[str, Any]:
    """One event created once: POST, retried on 429/5xx and on a lost connection with `retrying`'s backoff. After a 5xx
    or a lost connection the event may exist already, so it is looked up by its key before posting again (a 429 is a
    refusal: nothing was created)."""
    for attempt in range(RETRY_ATTEMPTS):
        try:
            return request(hub, "POST", "/v1/events", event.body(device.id))
        except HubHTTPError as error:
            if error.code not in RETRY_CODES:
                raise
            failure: HubError = error
            wait, may_exist = error.retry_after, error.code != 429
        except OSError as error:  # URLError, a timeout, a reset: the request may have arrived
            failure = HubError(f"POST /v1/events: {type(error).__name__}: {error}")
            wait, may_exist = None, True
        last = attempt == RETRY_ATTEMPTS - 1
        if not last:
            wait = min(RETRY_BASE_S * 2**attempt if wait is None else wait, RETRY_MAX_S)
            LOG.warning("%s; retry %d of %d in %.1f s", failure, attempt + 1, RETRY_ATTEMPTS - 1, wait)
            sleep(wait)
        if may_exist:
            row = events_on_hub(hub, device, event.start, event.end, event.key).get(event.key)
            if row is not None:
                return row
        if last:
            raise failure
    raise AssertionError("unreachable")


def _is_dump(event: HubEvent) -> bool:
    # WHY the text too: a bare Moment (no catalog item beside it) still says "dump:"; events_of marks the kind itself
    return event.metadata.get("kind") == "dump" or event.metadata.get("text", "").lower().startswith("dump:")


def worth_raw_audio(event: HubEvent) -> bool:
    """An event whose SOUND is worth its bytes: a warning, an error or a dump. WHY narrower than worth_full_rate
    (2026-12-08): raw sound is ~11 MB a minute, against ~0.5 MB for a minute of joints; a pick happens every minute or
    two of a working day, so the wider rule would upload ~0.7 GB/h, half the day's whole budget each hour."""
    return event.metadata.get("level", "INFO") in ("WARN", "WARNING", "ERROR", "FATAL") or _is_dump(event)


# The code families whose every event opens a full-rate window, whatever its level.
FULL_RATE_CODES = ("pick", "fault")


def worth_full_rate(event: HubEvent) -> bool:
    """An event whose surroundings are kept at full rate: a pick or a fault (by its code, or a run event named so), any
    warning or error, a dump.

    WHY these, and not `session.*` or `arm.phase` (Zach, 2026-12-07: "full-rate only for windows around events (faults,
    picks)"): a pick and a fault are what gets replayed; anything that went wrong already says so in its level (a bad
    session end, nothing to pick, a jittery loop are WARN or worse), and a dump means a ring was worth keeping. A session
    opening or ending well and a phase change are bookkeeping: the picks inside them open their own windows. Measured on
    bam-arm, 2026-12-08 00:00-12:00: once coded events carried their code the old rule (pick, fault, session) took 284
    events / 4542 s of padded windows; this rule takes 233 / 3889 s (session.start alone was 46 windows)."""
    return (event.metadata.get("level", "INFO") in ("WARN", "WARNING", "ERROR", "FATAL")
            or event.metadata.get("code", "").split(".")[0] in FULL_RATE_CODES
            or event.metadata.get("text", "").lower().startswith(("pick", "fault")) or _is_dump(event))


# ---------------------------------------------------------------- local recordings


def recordings(robot: str, since: float = float("-inf"), until: float = float("inf")) -> list[Recording]:
    """Every local file holding part of the robot's history in [since, until]: each run/1.x MCAP chunk (uploadable),
    each low-rate log and dump (.rrd) and each pulled box session (listed so the gap shows, not uploadable)."""
    from data_recorder import catalog, runs

    found: list[Recording] = []
    for item in catalog.timeline(robot, since, until):
        if item.kind == "run" and item.path is not None:
            try:
                manifest = json.loads((item.path / "run.json").read_text())
                chunk_list = runs.chunks(item.path)
            except (OSError, ValueError, KeyError):
                continue
            sizes = {entry["path"]: entry.get("bytes") for entry in manifest.get("files", [])}
            for chunk in chunk_list:
                size = sizes.get(chunk.path.name) or _size(chunk.path)
                # WHY the file's age too: a crashed recorder never closes its last chunk; once the file has been still
                # for as long as the catalog waits to call a run crashed, it is all there will ever be
                being_written = not chunk.closed and time.time() - _changed(chunk.path) < runs.CRASHED_AFTER_S
                found.append(Recording(robot, chunk.path, f"{item.id}/{chunk.path.name}", chunk.t_start, chunk.t_end, int(size),
                                       chunk.tier, "run", "mcap", bool(manifest.get("keep")), dict(chunk.topics or {}),
                                       being_written))
        elif item.kind in ("lowrate", "dump") and item.path is not None:
            found.append(Recording(robot, item.path, f"{item.source}/{item.path.name}", item.start, item.end, _size(item.path),
                                   "low" if item.kind == "lowrate" else "full", item.kind, item.path.suffix.lstrip(".")))
        elif item.kind == "session" and item.path is not None:
            found.append(Recording(robot, item.path, f"{item.source}/{item.id}", item.start, item.end, _tree_size(item.path),
                                   "full", "session", "session"))
    return sorted(found, key=lambda recording: recording.start)


def _size(path: Path) -> int:
    try:
        return path.stat().st_size
    except OSError:
        return 0


def _changed(path: Path) -> float:
    try:
        return path.stat().st_mtime
    except OSError:
        return 0.0


def _tree_size(path: Path) -> int:
    total = 0
    for root, _, files in os.walk(path):
        for name in files:
            total += _size(Path(root) / name)
    return total


# ---------------------------------------------------------------- the cost policy (pure)


def plan_uploads(recordings: Sequence[Recording], events: Sequence[HubEvent], budget: Budget = Budget(),
                 already: Iterable[str] = (), staged: Iterable[str] = ()) -> Plan:
    """Which recordings go up, in priority order, within the budget. Pure: same inputs, same plan.

    1. never what Foxglove cannot index (.rrd, session folders), what is already up (`already` keys), what waits in
       Foxlet's outbox (`staged` keys: not up, but handed over; staging it again would change nothing) or a chunk its
       recorder is still writing (it goes up whole next time);
    2. never raw camera at full rate (a full-tier chunk with a camera topic);
    2b. raw audio (a full-tier chunk with a microphone's PCM, ~0.7 GB/h) only from a kept run or near a warning, a fault
       or a dump: never for routine pick or session events, which would send nearly every minute of a working day;
    3. the low tier, always (newest first), its one camera frame a minute included; a "low" chunk that still streams
       pictures (over RAW_CAMERA_BYTES_PER_S across a minute or more) only near an event;
    4. runs marked keep, and sim runs whole (a sim device shows nothing otherwise; they are small);
    5. full rate only when the chunk overlaps an event worth it, padded by `budget.pad_s`;
    then greedily, in that order, while it fits `budget.remaining_bytes`; the rest is "over budget".

    WHY (Zach, 2026-12-07, storage costs): the low tier makes the device's timeline continuous for little; full rate
    is paid for only where something happened; cameras at full rate would dominate everything (measured: images are
    ~97 % of the 2 Hz low-rate log even at 0.2 Hz)."""
    already = frozenset(already)
    staged = frozenset(staged) - already
    windows = [(event.start - budget.pad_s, event.end + budget.pad_s, event) for event in events if worth_full_rate(event)]
    windows.sort(key=lambda window: window[0])
    serious = [window for window in windows if worth_raw_audio(window[2])]
    wanted: list[tuple[int, float, Upload]] = []
    skipped: list[Skip] = []
    for recording in recordings:
        if recording.key in already:
            skipped.append(Skip(recording, "already up"))
        elif recording.key in staged:
            skipped.append(Skip(recording, "staged, Foxlet not confirmed"))
        elif not recording.uploadable:
            skipped.append(Skip(recording, f"not MCAP ({recording.format})"))
        elif recording.being_written:
            # WHY (2026-12-08): an upload is remembered by its key for good, so a chunk sent before its recorder closed
            # it would stay on Foxglove cut short; it goes up whole on the next sync
            skipped.append(Skip(recording, "still being written"))
        elif recording.tier == "low" and not recording.has_camera:
            wanted.append((0, -recording.start, Upload(recording, "low tier")))
        elif recording.has_camera and not recording.tier == "low":
            skipped.append(Skip(recording, "raw camera at full rate"))
        elif recording.has_raw_audio and recording.tier != "low" and not recording.keep:
            near = _near(recording, serious)
            if near is None:
                skipped.append(Skip(recording, "raw audio, no warning or fault near"))
            else:
                wanted.append((2, -recording.start, Upload(recording, f"sound near {near.metadata.get('text', '')[:60]}")))
        elif recording.tier == "low":  # a low tier with pictures: only when something happened near it
            near = _near(recording, windows)
            if near is None:
                skipped.append(Skip(recording, "low-tier camera, no event near"))
            else:
                wanted.append((2, -recording.start, Upload(recording, f"near {near.metadata.get('text', '')[:60]}")))
        elif recording.keep:
            wanted.append((1, -recording.start, Upload(recording, "keep run")))
        elif recording.robot.startswith("sim:"):
            # WHY whole sim runs (Zach, 2026-12-07: "as the robots are working in simulation I can see what they are doing
            # ... all in one unified platform"): a sim device is only worth having if its runs are there, and they are
            # small (all 93 sim:bam_fb_v2 chunks on /archive are 10 MB). Raw camera is still never sent (rule 2).
            wanted.append((1, -recording.start, Upload(recording, "sim run")))
        else:
            near = _near(recording, windows)
            if near is None:
                skipped.append(Skip(recording, "full rate, no event near"))
            else:
                wanted.append((2, -recording.start, Upload(recording, f"near {near.metadata.get('text', '')[:60]}")))
    wanted.sort(key=lambda row: (row[0], row[1]))
    room = budget.remaining_bytes
    chosen: list[Upload] = []
    for _, _, candidate in wanted:
        if candidate.recording.bytes <= room:
            chosen.append(candidate)
            room -= candidate.recording.bytes
        else:
            skipped.append(Skip(candidate.recording, "over budget"))
    chosen.sort(key=lambda upload_: upload_.recording.start)
    return Plan(tuple(chosen), tuple(skipped), budget)


def _near(recording: Recording, windows: Sequence[tuple[float, float, HubEvent]]) -> HubEvent | None:
    for start, end, event in windows:
        if start <= recording.end and end >= recording.start:
            return event
    return None


# ---------------------------------------------------------------- sizing and cost


def daily_bytes(recordings: Sequence[Recording]) -> dict[str, dict[str, int]]:
    """Bytes per UTC day per kind ("run", "lowrate", "dump", "session"): what the robot writes."""
    days: dict[str, dict[str, int]] = {}
    for recording in recordings:
        day = datetime.fromtimestamp(recording.start, timezone.utc).strftime("%Y-%m-%d")
        days.setdefault(day, {})
        days[day][recording.kind] = days[day].get(recording.kind, 0) + recording.bytes
    return dict(sorted(days.items()))


def monthly_cost(stored_bytes: float, indexed_bytes: float, egress_bytes: float, active_devices: int) -> dict[str, float]:
    """Pro plan $/month over the base: each line's overage at the first tier (docs.foxglove.dev/docs/pricing, 2026-12-07)."""
    storage = max(0.0, stored_bytes - PRO_STORAGE_INCLUDED) / TB * STORAGE_PER_TB_MONTH
    indexing = max(0.0, indexed_bytes - PRO_INDEXING_INCLUDED) / TB * INDEXING_PER_TB
    egress = max(0.0, egress_bytes - PRO_EGRESS_INCLUDED) / TB * EGRESS_PER_TB
    device_cost = max(0, active_devices - PRO_DEVICES_INCLUDED) * DEVICE_PER_MONTH
    return {"storage": round(storage, 2), "indexing": round(indexing, 2), "egress": round(egress, 2),
            "devices": round(device_cost, 2), "total": round(storage + indexing + egress + device_cost, 2)}


# ---------------------------------------------------------------- Foxlet (stock uploader) and sync


def stage(plan: Plan, outbox: Path, device: str) -> list[Path]:
    """Hand the plan to Foxlet: each upload hard-linked (copied across filesystems) to <outbox>/<device>/<key>.
    Foxlet watches <outbox>/<device> and uploads every closed MCAP there; its recording name keeps the subfolder."""
    staged = []
    for chosen in plan.uploads:
        target = outbox / device / chosen.recording.key
        if target.exists():
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_name(target.name + ".active")  # Foxlet ignores *.active until the rename
        try:
            os.link(chosen.recording.path, temporary)
        except OSError as error:
            # WHY say so: the outbox is meant to share the runs' filesystem (a link costs no disk); a copy doubles the bytes
            LOG.warning("stage: cannot hard-link %s (%s); copying %.1f MB into %s", chosen.recording.path,
                        type(error).__name__, chosen.recording.bytes / 1e6, target.parent)
            shutil.copyfile(chosen.recording.path, temporary)
        os.replace(temporary, target)
        staged.append(target)
    return staged


def foxlet_installed() -> bool:
    """Foxlet's binary on PATH, or its envfile in place. WHY a check: staging into a folder nothing watches would look done
    and upload nothing."""
    return any(shutil.which(binary) for binary in FOXLET_BINARIES) or any(path.exists() for path in FOXLET_ENVFILES)


def foxlet_env(device: str, outbox: Path = OUTBOX) -> str:
    """The Foxlet envfile for one device, token left for Zach to paste (/etc/foxglove/agent/envfile)."""
    return "\n".join((
        "# Foxlet (Foxglove Agent) for one device; docs.foxglove.dev/docs/fleet/foxlet/installation",
        "FOXGLOVE_DEVICE_TOKEN=<paste the device token for " + device + " here>",
        f"STORAGE_ROOT={outbox / device}",
        "WATCH_INCLUDE_SUFFIXES=.mcap",
        "WATCH_AUTO_IMPORT_PATTERN=**/*.mcap",
        "FOXGLOVE_LOG_OUTPUT=journald",
        "",
    ))


@dataclasses.dataclass(frozen=True)
class SyncResult:
    device: str
    plan: Plan
    events: tuple[HubEvent, ...]
    staged: tuple[Path, ...] = ()
    uploaded: tuple[Mapping[str, Any], ...] = ()
    events_posted: int = 0
    dry_run: bool = True


def sync(robot: str, since: float, *, until: float | None = None, budget: Budget | None = None, via: str = "foxlet",
         dry_run: bool = True, hub: Hub | None = None, outbox: Path = OUTBOX, ledger_dir: Path | None = None,
         foxlet: bool | None = None) -> SyncResult:
    """One robot's history to its device: plan from local files, then (not dry_run) stage MCAPs for Foxlet or upload
    them over REST (`via="api"`), and post its events. A dry run reads only local files and needs no key.
    `budget` None = Pro's allowance less what the ledgers say is already up (`ledger_budget`). Staging for Foxlet when
    Foxlet is not installed (`foxlet` None = `foxlet_installed()`) is refused with one line: nothing staged, nothing noted."""
    if via not in ("foxlet", "api"):
        raise ValueError(f"via must be foxlet or api, not {via!r}")
    if not dry_run and via == "foxlet" and not (foxlet_installed() if foxlet is None else foxlet):
        raise HubError("Foxlet is not installed here (no foxlet/foxglove-agent binary, no /etc/foxglove/agent/envfile): "
                       "install it (docs.foxglove.dev/docs/fleet/foxlet/installation) or use --via api")
    budget = ledger_budget(None, ledger_dir) if budget is None else budget
    name = device_name(robot)
    until = time.time() if until is None else until
    local = recordings(robot, since, until)
    events = hub_events(robot, since, until)
    # WHY staged only blocks a Foxlet sync: a REST (--via api) upload is the backfill for whatever Foxlet never confirmed,
    # so a file merely hard-linked into the outbox must not be skipped forever (verifier, Dec 7).
    staged = staged_keys(name, ledger_dir) if via == "foxlet" else frozenset()
    plan = plan_uploads(local, events, budget, done_keys(name, ledger_dir), staged)
    if dry_run:
        return SyncResult(name, plan, tuple(events))
    if hub is None and via == "api":
        hub = connect()
    staged: list[Path] = []
    uploaded: list[Mapping[str, Any]] = []
    if via == "foxlet":
        staged = stage(plan, outbox, name)
        for chosen in plan.uploads:
            _note(name, {"kind": "staged", "key": chosen.recording.key, "bytes": chosen.recording.bytes}, ledger_dir)
    posted = 0
    if hub is not None:
        device = ensure_device(hub, name, None)
        if via == "api":
            for chosen in plan.uploads:
                result = upload(hub, chosen.recording, device)
                note_upload(name, chosen.recording.key, chosen.recording.bytes, request_id=result.get("request_id"),
                            directory=ledger_dir)
                uploaded.append(result)
        posted = len(upload_events(hub, events, device, ledger_dir))
    return SyncResult(name, plan, tuple(events), tuple(staged), tuple(uploaded), posted, False)
