"""hub.py against a local mock of Foxglove's documented REST endpoints (foxglove-client api.py, 2026-12-07):
GET/POST /v1/devices, GET /v1/devices/{name}, POST /v1/data/upload -> {link} + PUT link, POST /v1/events,
GET /v1/data/coverage, GET /v1/events (deviceId|deviceName, start, end, query "key:value", limit, offset).
No key and no network needed."""

from __future__ import annotations

import dataclasses
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

import pytest

from data_recorder import cli, hub
from data_recorder.catalog import Item, Moment

KEY = "fox_sk_test_not_a_real_key"


class FoxgloveMock:
    """The documented endpoints, in memory. Records every call so tests can check bodies and headers."""

    def __init__(self) -> None:
        self.devices: dict[str, dict] = {}
        self.events: list[dict] = []
        self.uploads: dict[str, dict] = {}  # token -> upload request body
        self.received: dict[str, bytes] = {}  # token -> PUT bytes
        self.calls: list[tuple[str, str, dict, dict]] = []  # method, path, headers, body
        self.fail_events: list[tuple[int, str | None]] = []  # the next POST /v1/events answers (code, Retry-After) first
        self.custom_properties: list[dict] | None = None  # GET /v1/custom-properties; None = 404 (an API without it)
        # the next POST /v1/events CREATES the event and then answers this code ("drop" = hangs up without an answer)
        self.create_event_then: list[int | str] = []
        self.ignores_event_query = False  # a server that matches looser than `query` asks: returns every event in the window
        mock = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):  # quiet
                pass

            def _reply(self, code: int, payload, headers: dict | None = None) -> None:
                raw = json.dumps(payload).encode()
                self.send_response(code)
                for name, value in (headers or {}).items():
                    self.send_header(name, value)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def _body(self) -> bytes:
                return self.rfile.read(int(self.headers.get("Content-Length") or 0))

            def _authorized(self) -> bool:
                if self.headers.get("Authorization") != f"Bearer {KEY}":
                    self._reply(401, {"error": "unauthorized"})
                    return False
                return True

            def do_GET(self):
                url = urlparse(self.path)
                mock.calls.append(("GET", url.path, dict(self.headers), parse_qs(url.query)))
                if not self._authorized():
                    return
                if url.path == "/v1/devices":
                    return self._reply(200, list(mock.devices.values()))
                if url.path.startswith("/v1/devices/"):
                    name = unquote(url.path.removeprefix("/v1/devices/"))
                    found = mock.devices.get(name) or next((d for d in mock.devices.values() if d["id"] == name), None)
                    return self._reply(200, found) if found else self._reply(404, {"error": "device not found"})
                if url.path == "/v1/custom-properties" and mock.custom_properties is not None:
                    wanted = parse_qs(url.query).get("resourceType", [None])[0]
                    return self._reply(200, [row for row in mock.custom_properties if wanted in (None, row["resourceType"])])
                if url.path == "/v1/events":
                    asked = {name: values[0] for name, values in parse_qs(url.query).items()}
                    device = next((d for d in mock.devices.values() if asked.get("deviceId") == d["id"]
                                   or asked.get("deviceName") == d["name"]), None)
                    rows = [event for event in mock.events
                            if device is not None and (event.get("deviceId") == device["id"] or event.get("deviceName") == device["name"])
                            and event["end"] >= asked.get("start", "") and event["start"] <= asked.get("end", "9")]
                    if asked.get("query") and not mock.ignores_event_query:
                        name, _, value = asked["query"].partition(":")
                        rows = [event for event in rows if event.get("metadata", {}).get(name) == value.strip('"')]
                    offset = int(asked.get("offset", 0))
                    return self._reply(200, rows[offset:offset + int(asked.get("limit", 2000))])
                if url.path == "/v1/data/coverage":
                    return self._reply(200, [{"deviceId": "dev_1", "start": "2026-12-07T00:00:00Z", "end": "2026-12-07T01:00:00Z"}])
                self._reply(404, {"error": "no route"})

            def do_POST(self):
                body = json.loads(self._body() or b"{}")
                mock.calls.append(("POST", self.path, dict(self.headers), body))
                if not self._authorized():
                    return
                if self.path == "/v1/devices":
                    if body["name"] in mock.devices:
                        return self._reply(409, {"error": "device exists"})
                    device = {"id": f"dev_{len(mock.devices) + 1}", "name": body["name"], "properties": body.get("properties", {})}
                    mock.devices[body["name"]] = device
                    return self._reply(200, device)
                if self.path == "/v1/data/upload":
                    if "filename" not in body or not (body.get("deviceId") or body.get("deviceName")):
                        return self._reply(400, {"error": "filename and a device are required"})
                    token = f"t{len(mock.uploads) + 1}"
                    mock.uploads[token] = body
                    host, port = self.server.server_address[:2]
                    return self._reply(200, {"link": f"http://{host}:{port}/signed/{token}", "requestId": f"req_{token}"})
                if self.path == "/v1/events" and mock.fail_events:
                    code, retry_after = mock.fail_events.pop(0)
                    return self._reply(code, {"error": "slow down"}, {"Retry-After": retry_after} if retry_after else None)
                if self.path == "/v1/events":
                    if not (body.get("deviceId") or body.get("deviceName")) or "start" not in body or "end" not in body:
                        return self._reply(400, {"error": "device, start and end are required"})
                    if not all(isinstance(value, str) for value in body.get("metadata", {}).values()):
                        return self._reply(400, {"error": "metadata values must be strings"})
                    event = {"id": f"evt_{len(mock.events) + 1}", **body, "createdAt": body["start"], "updatedAt": body["start"]}
                    mock.events.append(event)
                    if mock.create_event_then:
                        after = mock.create_event_then.pop(0)
                        if after == "drop":  # the event exists, the answer never arrives
                            self.close_connection = True
                            return None
                        return self._reply(after, {"error": "created, then the gateway failed"})
                    return self._reply(200, event)
                self._reply(404, {"error": "no route"})

            def do_PUT(self):
                data = self._body()
                mock.calls.append(("PUT", self.path, dict(self.headers), {}))
                token = self.path.removeprefix("/signed/")
                if token not in mock.uploads:
                    self.send_response(403)
                    self.end_headers()
                    return
                mock.received[token] = data
                self.send_response(200)
                self.send_header("Content-Length", "0")
                self.end_headers()

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture
def mock():
    server = FoxgloveMock()
    yield server
    server.close()


@pytest.fixture
def connection(mock):
    return hub.Hub(mock.url, KEY)


def _recording(tmp_path: Path, name: str, start: float, end: float, *, size: int = 1000, tier: str = "full", keep: bool = False,
               topics=None, suffix: str = ".mcap", kind: str = "run") -> hub.Recording:
    path = tmp_path / f"{name}{suffix}"
    path.write_bytes(b"\x89MCAP0\r\n" + b"x" * max(0, size - 8))
    return hub.Recording("bam-arm", path, f"run-{name}/{path.name}", start, end, size, tier, kind, suffix.lstrip("."), keep,
                         topics or {"/servo/state": 10})


def _event(start: float, end: float | None = None, *, level: str = "INFO", code: str = "", text: str = "x") -> hub.HubEvent:
    return hub.event_of(Moment("bam-arm", start, text, level, end, "ref", code, {}), "bam-arm")


# ---------------------------------------------------------------- devices


def test_ensure_device_is_idempotent(connection, mock):
    first = hub.ensure_device(connection, "bam-arm")
    second = hub.ensure_device(connection, "bam-arm")
    assert first == second and first.id == "dev_1"
    assert len(mock.devices) == 1
    assert [call[:2] for call in mock.calls if call[0] == "POST"] == [("POST", "/v1/devices")]
    assert [device.name for device in hub.devices(connection)] == ["bam-arm"]


def test_sim_robot_maps_to_its_own_device(connection, mock):
    assert hub.device_name("sim:bam_fb_v2") == "sim-bam_fb_v2"
    assert hub.device_name("bam-arm") == "bam-arm"
    device = hub.ensure_device(connection, hub.device_name("sim:Robot1.UR5e_2F85"))
    assert device.name == "sim-Robot1.UR5e_2F85"


def test_every_call_sends_the_bearer_key(connection, mock):
    hub.devices(connection)
    assert mock.calls[-1][2]["Authorization"] == f"Bearer {KEY}"
    assert KEY not in repr(connection)


# ---------------------------------------------------------------- upload (signed URL flow)


def test_upload_requests_a_link_then_puts_the_bytes_without_the_key(tmp_path, connection, mock):
    device = hub.ensure_device(connection, "bam-arm")
    recording = _recording(tmp_path, "run.0001", 1796662097.0, 1796662139.0, size=4096)
    result = hub.upload(connection, recording, device)
    (token, body), = mock.uploads.items()
    assert body == {"deviceId": "dev_1", "filename": "run-run.0001__run.0001.mcap", "key": "run-run.0001/run.0001.mcap"}
    assert body["filename"].endswith(".mcap")  # Foxglove infers the format from the extension
    assert mock.received[token] == recording.path.read_bytes()
    put = [call for call in mock.calls if call[0] == "PUT"][0]
    assert "Authorization" not in put[2]  # the link is pre-signed; the key never goes to the bucket
    assert put[2]["Content-Type"] == "application/octet-stream"
    assert result == {"key": recording.key, "request_id": f"req_{token}", "code": 200, "bytes": 4096}


def test_upload_by_name_when_the_device_has_no_id(tmp_path, connection, mock):
    recording = _recording(tmp_path, "run.0002", 0.0, 1.0)
    hub.upload(connection, recording, hub.Device("bam-arm"))
    assert next(iter(mock.uploads.values()))["deviceName"] == "bam-arm"


# ---------------------------------------------------------------- events


def test_event_maps_start_end_and_string_metadata():
    moment = Moment("bam-arm", 1796673478.790874, "[session.end] box: 3 picks", "WARN", 1796673500.5, "sess_1",
                    "session.end", {"attempts": 3, "outcome": "ok", "refusals": {"reach": 2}})
    event = hub.event_of(moment, "bam-arm")
    body = event.body("dev_1")
    assert body["deviceId"] == "dev_1" and "deviceName" not in body
    assert body["start"] == "2026-12-07T19:57:58.790874004Z"  # RFC3339 UTC with nanoseconds (`date -u -d @1796673478`)
    assert hub.rfc3339(1796673500.5) == body["end"]
    meta = body["metadata"]
    assert meta["code"] == "session.end" and meta["level"] == "WARN" and meta["ref"] == "sess_1"
    assert meta["arg.attempts"] == "3" and meta["arg.outcome"] == "ok" and meta["arg.refusals"] == '{"reach": 2}'
    assert all(isinstance(value, str) for value in meta.values())
    instant = hub.event_of(Moment("bam-arm", 100.0, "dump: fault", "ERROR"), "bam-arm")
    assert instant.start == instant.end == 100.0  # a point event: end == start, as the API defaults it
    assert hub.event_of(moment, "bam-arm").key == event.key  # stable: the same moment is the same event


def test_upload_events_posts_each_once(tmp_path, connection, mock):
    device = hub.ensure_device(connection, "bam-arm")
    events = [_event(1796673478.0, 1796673480.0, code="pick.attempt", text="pick 1"), _event(1796673490.0, text="note")]
    assert len(hub.upload_events(connection, events, device, tmp_path)) == 2
    assert len(hub.upload_events(connection, events, device, tmp_path)) == 0  # the ledger remembers
    assert [event["metadata"]["text"] for event in mock.events] == ["pick 1", "note"]
    assert mock.events[0]["deviceId"] == "dev_1"
    assert mock.events[0]["start"] == hub.rfc3339(1796673478.0) and mock.events[0]["end"] == hub.rfc3339(1796673480.0)


def test_rfc3339_carries_nanoseconds_and_rolls_over():
    assert hub.rfc3339(0.0) == "1970-01-01T00:00:00.000000000Z"
    assert hub.rfc3339(1.9999999999) == "1970-01-01T00:00:02.000000000Z"


# ---------------------------------------------------------------- the cost policy


def test_plan_low_tier_always_full_rate_only_near_events(tmp_path):
    low = _recording(tmp_path, "low", 0, 3600, tier="low", size=10_000)
    near = _recording(tmp_path, "near", 100, 160, size=5_000)
    far = _recording(tmp_path, "far", 2000, 2060, size=5_000)
    kept = _recording(tmp_path, "kept", 3000, 3060, keep=True, size=5_000)
    plan = hub.plan_uploads([low, near, far, kept], [_event(170.0, level="ERROR", text="fault can_12")], hub.Budget(pad_s=30))
    assert {u.recording.key: u.reason for u in plan.uploads} == {low.key: "low tier", near.key: "near fault can_12",
                                                                 kept.key: "keep run"}
    assert [(s.recording.key, s.reason) for s in plan.skipped] == [(far.key, "full rate, no event near")]
    assert plan.bytes == 20_000


def test_plan_info_events_do_not_open_a_window(tmp_path):
    chunk = _recording(tmp_path, "chunk", 100, 160)
    plan = hub.plan_uploads([chunk], [_event(130.0, text="checkpoint")])
    assert not plan.uploads
    plan = hub.plan_uploads([chunk], [_event(130.0, code="pick.attempt", text="pick 3")])
    assert plan.uploads[0].reason == "near pick 3"


def test_plan_never_raw_camera_at_full_rate(tmp_path):
    # 60 s, 6 MB on a camera topic = 100 kB/s: raw camera, even in a keep run and next to a fault
    camera = _recording(tmp_path, "camera", 100, 160, size=6_000_000, keep=True, topics={"/overhead_d435/image": 60})
    # a look's result beside the joints: camera-named but ~1 kB/s, so it is not raw camera
    look = _recording(tmp_path, "look", 100, 160, size=60_000, topics={"/camera/look": 2, "/servo/state": 600})
    plan = hub.plan_uploads([camera, look], [_event(130.0, level="ERROR", text="fault")])
    assert [u.recording.key for u in plan.uploads] == [look.key]
    assert [(s.recording.key, s.reason) for s in plan.skipped] == [(camera.key, "raw camera at full rate")]


def test_plan_respects_the_budget_low_tier_first(tmp_path):
    low_old = _recording(tmp_path, "low_old", 0, 100, tier="low", size=400)
    low_new = _recording(tmp_path, "low_new", 100, 200, tier="low", size=400)
    kept = _recording(tmp_path, "kept", 50, 60, keep=True, size=300)
    plan = hub.plan_uploads([low_old, low_new, kept], [], hub.Budget(storage_bytes=1000, stored_bytes=100))
    assert plan.budget.remaining_bytes == 900
    assert [u.recording.key for u in plan.uploads] == [low_old.key, low_new.key]  # both low tiers fit; keep does not
    assert [(s.recording.key, s.reason) for s in plan.skipped] == [(kept.key, "over budget")]
    assert plan.bytes <= plan.budget.remaining_bytes
    tight = hub.plan_uploads([low_old, low_new], [], hub.Budget(storage_bytes=500))
    assert [u.recording.key for u in tight.uploads] == [low_new.key]  # the newest low tier first
    month = hub.plan_uploads([low_old], [], hub.Budget(monthly_indexing_bytes=1000, indexed_this_month_bytes=700))
    assert not month.uploads  # the monthly indexing allowance caps it too


def test_plan_skips_what_foxglove_cannot_index_and_what_is_already_up(tmp_path):
    rrd = _recording(tmp_path, "lowrate_20261207T183711Z", 0, 3600, tier="low", suffix=".rrd", kind="lowrate")
    up = _recording(tmp_path, "up", 0, 10, tier="low")
    plan = hub.plan_uploads([rrd, up], [], already={up.key})
    assert not plan.uploads
    assert sorted(s.reason for s in plan.skipped) == ["already up", "not MCAP (rrd)"]


def test_plan_is_pure(tmp_path):
    items = [_recording(tmp_path, f"c{i}", i * 60, i * 60 + 60, size=100 + i) for i in range(5)]
    events = [_event(130.0, level="ERROR")]
    assert hub.plan_uploads(items, events, hub.Budget(storage_bytes=300)) == hub.plan_uploads(items, events, hub.Budget(storage_bytes=300))


def test_monthly_cost_is_zero_inside_pro_and_first_tier_over():
    assert hub.monthly_cost(500e9, 400e9, 50e9, 4)["total"] == 0.0
    over = hub.monthly_cost(2e12, 1.5e12, 200e9, 7)
    assert over == {"storage": 50.0, "indexing": 17.5, "egress": 15.0, "devices": 40.0, "total": 122.5}


# ---------------------------------------------------------------- staging for Foxlet, credentials, CLI


def test_stage_links_mcaps_into_the_watched_folder(tmp_path):
    chunk = _recording(tmp_path, "run.0001", 0, 60)
    plan = hub.Plan((hub.Upload(chunk, "low tier"),), (), hub.Budget())
    staged = hub.stage(plan, tmp_path / "outbox", "bam-arm")
    assert staged == [tmp_path / "outbox" / "bam-arm" / chunk.key]
    assert staged[0].read_bytes() == chunk.path.read_bytes()
    assert os.stat(staged[0]).st_ino == os.stat(chunk.path).st_ino  # a hard link: no second copy on disk
    assert hub.stage(plan, tmp_path / "outbox", "bam-arm") == []  # idempotent
    assert not list((tmp_path / "outbox").rglob("*.active"))


def test_api_key_from_env_then_file_and_refuses_a_readable_file(tmp_path):
    key_file = tmp_path / "api_key"
    assert hub.api_key({}, key_file) is None
    key_file.write_text(KEY + "\n")
    key_file.chmod(0o600)
    assert hub.api_key({}, key_file) == KEY
    assert hub.api_key({"FOXGLOVE_API_KEY": "fox_sk_env"}, key_file) == "fox_sk_env"
    key_file.chmod(0o644)
    with pytest.raises(hub.HubError, match="chmod 600"):
        hub.api_key({}, key_file)


def test_no_key_is_one_clear_line(monkeypatch, capsys, tmp_path):
    monkeypatch.delenv("FOXGLOVE_API_KEY", raising=False)
    monkeypatch.setattr(hub, "KEY_FILE", tmp_path / "missing")
    assert cli.main(["hub", "devices"]) == 2
    error = capsys.readouterr().err.strip()
    assert error.count("\n") == 0 and str(tmp_path / "missing") in error and "FOXGLOVE_API_KEY" in error
    assert cli.main(["hub", "sync", "--device", "bam-arm", "--via", "api"]) == 2  # a real upload without a key: same line
    assert "no Foxglove API key" in capsys.readouterr().err


def test_sync_via_api_uploads_plan_and_events_to_the_mock(tmp_path, connection, mock, monkeypatch):
    low = _recording(tmp_path, "low", 0, 3600, tier="low", size=2000)
    far = _recording(tmp_path, "far", 9000, 9060)
    monkeypatch.setattr(hub, "recordings", lambda robot, since, until: [low, far])
    monkeypatch.setattr(hub, "hub_events", lambda robot, since, until: [_event(10.0, code="pick.attempt", text="pick 1")])
    dry = hub.sync("bam-arm", 0.0, until=10_000.0, dry_run=True, ledger_dir=tmp_path / "ledger")
    assert [u.recording.key for u in dry.plan.uploads] == [low.key] and not mock.calls
    result = hub.sync("bam-arm", 0.0, until=10_000.0, via="api", dry_run=False, hub=connection, ledger_dir=tmp_path / "ledger")
    assert len(result.uploaded) == 1 and result.events_posted == 1 and len(mock.events) == 1
    assert list(mock.received.values()) == [low.path.read_bytes()]
    again = hub.sync("bam-arm", 0.0, until=10_000.0, via="api", dry_run=False, hub=connection, ledger_dir=tmp_path / "ledger")
    assert not again.uploaded and again.events_posted == 0  # nothing twice
    assert ("already up" in {s.reason for s in again.plan.skipped})


def test_coverage_reads_the_device_spans(connection, mock):
    spans = hub.coverage(connection, "bam-arm", 0.0, 3600.0)
    assert spans[0]["start"] == "2026-12-07T00:00:00Z"
    query = [call for call in mock.calls if call[1] == "/v1/data/coverage"][0][3]
    assert query["deviceName"] == ["bam-arm"] and query["start"] == [hub.rfc3339(0.0)]


def test_plan_sends_sim_runs_whole_but_never_their_raw_camera(tmp_path):
    chunk = dataclasses.replace(_recording(tmp_path, "sim", 0, 60), robot="sim:bam_fb_v2")
    camera = dataclasses.replace(_recording(tmp_path, "simcam", 0, 60, size=6_000_000, topics={"/camera/rgb": 60}),
                                 robot="sim:bam_fb_v2")
    plan = hub.plan_uploads([chunk, camera], [])
    assert [(u.recording.key, u.reason) for u in plan.uploads] == [(chunk.key, "sim run")]
    assert [s.reason for s in plan.skipped] == ["raw camera at full rate"]


def test_plan_takes_a_one_frame_low_tier_chunk_as_low_tier(tmp_path):
    """The always-on low tier's camera glance (one frame a minute) lands alone in a zero-length chunk; it is the low tier,
    not raw camera. Measured 2026-12-08: 80 of 80 such chunks in two days were skipped 'low-tier camera, no event near'."""
    glance = _recording(tmp_path, "glance", 1000.0, 1000.0, tier="low", size=298_567, topics={"/devices/obsbot/image/real": 1})
    plan = hub.plan_uploads([glance], [])
    assert [(u.recording.key, u.reason) for u in plan.uploads] == [(glance.key, "low tier")] and not plan.skipped
    # still guarded: a "low" chunk that streams pictures (6 MB in its minute = 100 kB/s) goes up only near an event,
    # and the same bytes at full tier never do
    stream = _recording(tmp_path, "stream", 2000.0, 2060.0, tier="low", size=6_000_000, topics={"/devices/obsbot/image/real": 120})
    burst = _recording(tmp_path, "burst", 3000.0, 3000.0, tier="low", size=6_000_000, topics={"/devices/obsbot/image/real": 1})
    raw = _recording(tmp_path, "raw", 4000.0, 4000.0, size=298_567, topics={"/devices/obsbot/image/real": 1})
    plan = hub.plan_uploads([stream, burst, raw], [])
    assert not plan.uploads
    assert [(s.recording.key, s.reason) for s in plan.skipped] == [
        (stream.key, "low-tier camera, no event near"), (burst.key, "low-tier camera, no event near"),
        (raw.key, "raw camera at full rate")]


# ---------------------------------------------------------------- an event's key: what it IS, never how it reads


def test_an_events_key_survives_a_change_of_wording():
    """Wave 1 of 2026-12-08 reworded moments and filled their code and args; the old key hashed the display text, so
    every such change would have posted the device's whole event history a second time."""
    coded = Moment("bam-arm", 1796673478.790874, "[pick.attempt] box_recorder: pick 3 ok (n=3)", "INFO", None, "events.jsonl",
                   "pick.attempt", {"n": 3}, "box_recorder", "pick 3 ok")
    key = hub.event_of(coded, "bam-arm").key
    reworded = dataclasses.replace(coded, text="[pick.attempt] box_recorder: attempt 3 succeeded", said="attempt 3 succeeded",
                                   level="WARN", args={"attempt": 3, "outcome": "ok"}, ref="events.1.jsonl")  # and the file rolled
    assert hub.event_of(reworded, "bam-arm").key == key
    assert hub.event_of(dataclasses.replace(coded, code="pick.refusal"), "bam-arm").key != key
    assert hub.event_of(dataclasses.replace(coded, source="box:cell-3lf70284"), "bam-arm").key != key
    assert hub.event_of(dataclasses.replace(coded, t=coded.t + 1.0), "bam-arm").key != key
    assert hub.event_of(dataclasses.replace(coded, robot="sim:bam_fb_v2"), "bam-arm").key != key
    # a run's own event has no code: its run, its name (the word before the colon) and its time
    grasp = Moment("bam-arm", 120.5, "grasp: ok", "INFO", 121.0, "20261208T063051Z-pick-a1b2")
    key = hub.event_of(grasp, "bam-arm").key
    assert hub.event_of(dataclasses.replace(grasp, text="grasp: succeeded, force_n=12"), "bam-arm").key == key
    assert hub.event_of(dataclasses.replace(grasp, text="place: ok"), "bam-arm").key != key
    assert hub.event_of(dataclasses.replace(grasp, ref="20261208T073052Z-pick-c3d4"), "bam-arm").key != key


BOX_DUMP = Item("bam-arm", "dump", "dump_153904_arm-stopped-arm-phase-box-recorder", 1796744043.7, 1796744344.74,
                "arm stopped: arm.phase box_recorder",
                Path("/archive/minipc/dumps/2026-12-08/dump_153904_arm-stopped-arm-phase-box-recorder.rrd"), "minipc", {"fault": True})
WORKSTATION_COPY = Item("bam-arm", "dump", "dump_083910_box-dump-box-dump-box-cell-3lf70284", 1796744050.8, 1796744350.7,
                        "box dump: box.dump box:cell-3lf70284",
                        Path("/archive/recorder/dumps/2026-12-08/dump_083910_box-dump-box-dump-box-cell-3lf70284.rrd"), "workstation",
                        {"fault": True, "box_dump": BOX_DUMP.id})


def test_a_dumps_key_is_the_dump_not_its_label_or_the_time_it_is_shown_at():
    """One dump is one event whether only the workstation's copy of the box's ring is here yet (labelled, timed at the
    copy's end) or the box's own file too (another label, the box's write time), and whatever the label says."""
    copy_only = Moment("bam-arm", WORKSTATION_COPY.end, "dump: box dump: box.dump box:cell-3lf70284", "ERROR", None, WORKSTATION_COPY.id)
    (alone,) = hub.events_of([copy_only], "bam-arm", [WORKSTATION_COPY])
    paired = Moment("bam-arm", BOX_DUMP.end, "dump: arm stopped: arm.phase box_recorder (box ring + workstation ring)", "INFO", None,
                    BOX_DUMP.id)
    (together,) = hub.events_of([paired], "bam-arm", [BOX_DUMP, WORKSTATION_COPY])
    assert alone.key == together.key
    assert together.metadata["kind"] == "dump" and together.metadata["dump"] == "2026-12-08/" + BOX_DUMP.id
    # the file name carries no date: the same name a day later is another dump
    tomorrow = dataclasses.replace(BOX_DUMP, start=BOX_DUMP.start + 86400, end=BOX_DUMP.end + 86400)
    (later,) = hub.events_of([dataclasses.replace(paired, t=tomorrow.end)], "bam-arm", [BOX_DUMP, tomorrow])
    assert later.key != together.key and later.metadata["dump"] == "2026-12-09/" + BOX_DUMP.id
    # a dump is worth its surroundings however its label reads, and its sound too
    relabelled = dataclasses.replace(paired, text="ring kept: operator pause")
    (event,) = hub.events_of([relabelled], "bam-arm", [BOX_DUMP])
    assert event.key == together.key and hub.worth_full_rate(event) and hub.worth_raw_audio(event)


def test_events_in_one_millisecond_keep_separate_keys_that_do_not_move():
    burst = [Moment("bam-arm", 100.0001 + index * 1e-5, f"[pick.refusal] planner: target {index}", "INFO", None, "events.jsonl",
                    "pick.refusal", {"target": index}, "planner", f"target {index}") for index in range(3)]
    keys = [event.key for event in hub.events_of(burst, "bam-arm")]
    assert len(set(keys)) == 3
    assert [event.key for event in hub.events_of(burst, "bam-arm")] == keys
    assert keys[0] == hub.event_of(burst[0], "bam-arm").key  # the first keeps the plain key
    assert [event.key for event in hub.events_of(burst[:2], "bam-arm")] == keys[:2]  # one more row never renames the others


def test_hub_events_reads_the_catalog_once_and_knows_its_dumps(monkeypatch):
    from data_recorder import catalog

    paired = Moment("bam-arm", BOX_DUMP.end, "dump: arm stopped", "INFO", None, BOX_DUMP.id)
    timelines = []
    monkeypatch.setattr(catalog, "timeline", lambda robot, since, until: timelines.append(robot) or [BOX_DUMP, WORKSTATION_COPY])
    monkeypatch.setattr(catalog, "events", lambda robot, since, until, items=None: [paired] if items else [])
    (event,) = hub.hub_events("bam-arm", 0.0, 2e9)
    assert event.device == "bam-arm" and event.metadata["kind"] == "dump" and timelines == ["bam-arm"]


def test_full_rate_is_for_picks_faults_warnings_and_dumps_not_for_bookkeeping():
    def worth(code: str, level: str = "INFO") -> bool:
        return hub.worth_full_rate(_event(10.0, code=code, level=level, text=f"[{code}] something"))

    assert worth("pick.attempt") and worth("pick.attempts") and worth("fault.can_12") and worth("pick.trip_recovery", "ERROR")
    # a warning or worse is worth it whatever its code: a bad session end, nothing to pick, a jittery loop
    assert worth("session.end", "WARN") and worth("look.nothing_admissible", "WARN") and worth("control.jitter", "ERROR")
    # bookkeeping is not: a session opening or ending well, the arm changing phase, a routine reading
    assert not worth("session.start") and not worth("session.end") and not worth("arm.phase") and not worth("control.jitter")


def test_a_chunk_still_being_written_waits_for_the_next_sync(tmp_path, monkeypatch):
    """An upload is remembered by its key for good, so a chunk sent while the recorder is still writing it would stay on
    Foxglove cut short. Seen 2026-12-08: the open low-tier run's two newest chunks were in every plan."""
    import time

    from data_recorder import catalog, runs

    run = runs.record("lowrate bam-arm", robot="bam-arm", root=tmp_path, live=False)
    run.log("/servo/state", {"position": [0.1]}, t=time.time())
    deadline = time.time() + 10.0
    while not runs.chunks(run.path) and time.time() < deadline:  # the writer thread flushes within a second
        time.sleep(0.05)
    item = Item("bam-arm", "run", run.run_id, run.started, time.time(), "lowrate bam-arm", run.path, "runs", {})
    monkeypatch.setattr(catalog, "timeline", lambda robot, since, until: [item])
    (open_chunk,) = hub.recordings("bam-arm", 0.0, 2e9)
    assert open_chunk.being_written
    plan = hub.plan_uploads([dataclasses.replace(open_chunk, tier="low")], [])
    assert not plan.uploads and [skip.reason for skip in plan.skipped] == ["still being written"]
    run.close()
    (closed_chunk,) = hub.recordings("bam-arm", 0.0, 2e9)
    assert not closed_chunk.being_written and closed_chunk.key == open_chunk.key
    assert [u.reason for u in hub.plan_uploads([dataclasses.replace(closed_chunk, tier="low")], []).uploads] == ["low tier"]
    # a chunk a crashed recorder never closed is not held back for ever: once the file has been still long enough it goes up
    stale = time.time() - runs.CRASHED_AFTER_S - 60
    os.utime(closed_chunk.path, (stale, stale))
    monkeypatch.setattr(runs, "chunks", lambda path: [dataclasses.replace(chunk, closed=False) for chunk in runs_chunks(path)])
    assert not hub.recordings("bam-arm", 0.0, 2e9)[0].being_written


from data_recorder.runs import chunks as runs_chunks  # noqa: E402  (the real reader, for the test above)
