"""hub.py fixes of 2026-12-07: a staged file is never "uploaded", Foxlet missing is refused, the copy fallback says so,
events retry on 429/5xx and resume from the ledger, the budget starts from the ledger, device properties only when the org
defined them, device names inside Foxglove's rule. Against test_hub's mock of the documented endpoints; no key, no network."""

from __future__ import annotations

import logging
import os
import re
import time
from pathlib import Path

import pytest

from data_recorder import cli, hub
from test_hub import KEY, FoxgloveMock, _event, _recording


@pytest.fixture
def mock():
    server = FoxgloveMock()
    yield server
    server.close()


@pytest.fixture
def connection(mock):
    return hub.Hub(mock.url, KEY)


def _one_low(tmp_path: Path, monkeypatch) -> hub.Recording:
    low = _recording(tmp_path, "low", 0, 3600, tier="low", size=2000)
    monkeypatch.setattr(hub, "recordings", lambda robot, since, until: [low])
    monkeypatch.setattr(hub, "hub_events", lambda robot, since, until: [])
    return low


# ---------------------------------------------------------------- staged is not uploaded


def test_a_staged_file_never_counts_as_uploaded(tmp_path, monkeypatch):
    low = _one_low(tmp_path, monkeypatch)
    ledger = tmp_path / "ledger"
    result = hub.sync("bam-arm", 0.0, until=10_000.0, via="foxlet", dry_run=False, outbox=tmp_path / "outbox",
                      ledger_dir=ledger, foxlet=True)
    assert [path.name for path in result.staged] == [low.path.name]
    assert hub.done_keys("bam-arm", ledger) == frozenset()  # handed to Foxlet is not on Foxglove
    assert hub.staged_keys("bam-arm", ledger) == {low.key}
    assert hub.ledger_budget(None, ledger).stored_bytes == 0.0
    again = hub.sync("bam-arm", 0.0, until=10_000.0, dry_run=True, ledger_dir=ledger)
    assert [(skip.recording.key, skip.reason) for skip in again.plan.skipped] == [(low.key, "staged, Foxlet not confirmed")]
    hub.note_upload("bam-arm", low.key, low.bytes, via="foxlet", directory=ledger)  # confirmed (Foxglove's coverage, Foxlet)
    assert hub.done_keys("bam-arm", ledger) == {low.key} and hub.staged_keys("bam-arm", ledger) == frozenset()
    assert [s.reason for s in hub.sync("bam-arm", 0.0, until=10_000.0, dry_run=True, ledger_dir=ledger).plan.skipped] == ["already up"]


def test_sync_via_foxlet_without_foxlet_refuses_in_one_line_and_stages_nothing(tmp_path, monkeypatch, capsys):
    _one_low(tmp_path, monkeypatch)
    ledger = tmp_path / "ledger"
    with pytest.raises(hub.HubError, match="Foxlet is not installed") as refused:
        hub.sync("bam-arm", 0.0, until=10_000.0, via="foxlet", dry_run=False, outbox=tmp_path / "outbox", ledger_dir=ledger,
                 foxlet=False)
    assert "\n" not in str(refused.value) and "--via api" in str(refused.value)
    assert not (tmp_path / "outbox").exists() and hub.ledger("bam-arm", ledger) == []
    monkeypatch.setattr(hub, "foxlet_installed", lambda: False)
    monkeypatch.setattr(hub, "OUTBOX", tmp_path / "outbox")
    monkeypatch.setattr(hub, "LEDGER_DIR", ledger)
    monkeypatch.delenv("FOXGLOVE_API_KEY", raising=False)
    monkeypatch.setattr(hub, "KEY_FILE", tmp_path / "no_key")
    assert cli.main(["hub", "sync", "--device", "bam-arm", "--outbox", str(tmp_path / "outbox")]) == 2
    error = capsys.readouterr().err.strip()
    assert error.count("\n") == 0 and "Foxlet is not installed" in error
    assert not (tmp_path / "outbox").exists() and not ledger.exists()


def test_stage_logs_the_copy_and_its_size_when_it_cannot_hard_link(tmp_path, monkeypatch, caplog):
    chunk = _recording(tmp_path, "run.0001", 0, 60, size=2_500_000)
    plan = hub.Plan((hub.Upload(chunk, "low tier"),), (), hub.Budget())

    def no_link(*_args):
        raise OSError(18, "Invalid cross-device link")

    monkeypatch.setattr(hub.os, "link", no_link)
    with caplog.at_level(logging.WARNING, logger="data_recorder.hub"):
        staged = hub.stage(plan, tmp_path / "outbox", "bam-arm")
    assert staged[0].read_bytes() == chunk.path.read_bytes()
    assert os.stat(staged[0]).st_ino != os.stat(chunk.path).st_ino  # a real copy
    assert any("copying 2.5 MB" in record.getMessage() and str(chunk.path) in record.getMessage() for record in caplog.records)


# ---------------------------------------------------------------- events: retry, backoff, resume


def test_upload_events_retries_429_and_5xx_with_backoff_honouring_retry_after(connection, mock, tmp_path):
    device = hub.ensure_device(connection, "bam-arm")
    mock.fail_events = [(429, "3"), (503, None), (500, None)]
    sleeps: list[float] = []
    posted = hub.upload_events(connection, [_event(10.0, text="one")], device, tmp_path, sleep=sleeps.append)
    assert len(posted) == 1 and len(mock.events) == 1
    assert sleeps == [3.0, 2.0, 4.0]  # Retry-After first, then exponential (attempt 1 -> 2 s, attempt 2 -> 4 s)


def test_upload_events_never_retries_a_client_error(connection, mock, tmp_path):
    device = hub.ensure_device(connection, "bam-arm")
    mock.fail_events = [(400, None)]
    sleeps: list[float] = []
    with pytest.raises(hub.HubHTTPError) as error:
        hub.upload_events(connection, [_event(10.0)], device, tmp_path, sleep=sleeps.append)
    assert error.value.code == 400 and sleeps == []


def test_upload_events_resumes_from_the_ledger_after_giving_up(connection, mock, tmp_path):
    device = hub.ensure_device(connection, "bam-arm")
    events = [_event(float(t), text=f"e{t}") for t in range(4)]
    # the 3rd event meets a 503 that outlasts every retry: the first two are posted and noted, then it gives up
    original = hub.request
    calls = {"n": 0}

    def flaky(hub_, method, path, body=None, params=None):
        if method == "POST" and path == "/v1/events":  # the create; GET /v1/events (a look-up) goes through
            calls["n"] += 1
            if body["metadata"]["text"] == "e2" and calls["n"] < 3 + hub.RETRY_ATTEMPTS:
                raise hub.HubHTTPError(503, "POST /v1/events: HTTP 503")
        return original(hub_, method, path, body, params)

    hub.request = flaky
    try:
        with pytest.raises(hub.HubHTTPError):
            hub.upload_events(connection, events, device, tmp_path, sleep=lambda _s: None)
        assert [event["metadata"]["text"] for event in mock.events] == ["e0", "e1"]
        posted = hub.upload_events(connection, events, device, tmp_path, sleep=lambda _s: None)
    finally:
        hub.request = original
    assert len(posted) == 2 and [event["metadata"]["text"] for event in mock.events] == ["e0", "e1", "e2", "e3"]


# ---------------------------------------------------------------- events: never twice on Foxglove


def test_an_event_created_by_a_post_that_answered_503_is_not_posted_again(connection, mock, tmp_path):
    """A gateway error AFTER Foxglove stored the event: a blind re-POST would put it on the timeline twice."""
    device = hub.ensure_device(connection, "bam-arm")
    event = _event(1796673478.0, 1796673480.0, code="pick.attempt", text="pick 1")
    mock.create_event_then = [503]
    posted = hub.upload_events(connection, [event], device, tmp_path, sleep=lambda _s: None)
    assert [row["metadata"]["key"] for row in mock.events] == [event.key]  # exactly one
    assert len(posted) == 1 and posted[0]["id"] == mock.events[0]["id"]
    rows = [row for row in hub.ledger("bam-arm", tmp_path) if row["kind"] == "event"]
    assert [(row["key"], row["id"]) for row in rows] == [(f"event:{event.key}", mock.events[0]["id"])]
    assert hub.upload_events(connection, [event], device, tmp_path) == [] and len(mock.events) == 1


def test_an_event_created_by_a_post_whose_answer_never_arrived_is_not_posted_again(connection, mock, tmp_path):
    """The sibling of the 5xx: the connection drops (a timeout, a reset) after Foxglove stored the event."""
    device = hub.ensure_device(connection, "bam-arm")
    event = _event(1796673478.0, text="fault can_12", level="ERROR")
    mock.create_event_then = ["drop"]
    posted = hub.upload_events(connection, [event], device, tmp_path, sleep=lambda _s: None)
    assert len(mock.events) == 1 and len(posted) == 1
    assert [row["id"] for row in hub.ledger("bam-arm", tmp_path) if row["kind"] == "event"] == [mock.events[0]["id"]]


def test_a_503_that_created_nothing_is_posted_again_and_a_neighbour_is_never_adopted(connection, mock, tmp_path):
    """The look-up trusts only OUR key: a server that answers looser than the query (every event in the window) must not make
    another event stand in for this one."""
    device = hub.ensure_device(connection, "bam-arm")
    first, second = _event(100.0, text="one"), _event(100.0, code="pick.attempt", text="two")
    assert first.key != second.key
    hub.upload_events(connection, [first], device, tmp_path)
    mock.ignores_event_query = True
    mock.fail_events = [(503, None)]  # not created
    posted = hub.upload_events(connection, [second], device, tmp_path, sleep=lambda _s: None)
    assert [row["metadata"]["key"] for row in mock.events] == [first.key, second.key]
    assert len(posted) == 1 and posted[0]["metadata"]["key"] == second.key


def test_events_already_on_foxglove_are_not_posted_again_when_the_ledger_is_gone(connection, mock, tmp_path):
    """The ledger is one machine's memory; Foxglove is the truth. A lost ledger (a new machine, a wiped state dir, a kill
    between the POST and its ledger line) must not double every event."""
    device = hub.ensure_device(connection, "bam-arm")
    events = [_event(float(t), text=f"e{t}") for t in range(3)]
    hub.upload_events(connection, events[:2], device, tmp_path / "first")
    posted = hub.upload_events(connection, events, device, tmp_path / "second")  # another ledger: knows nothing
    assert [row["metadata"]["text"] for row in mock.events] == ["e0", "e1", "e2"]
    assert [row["metadata"]["text"] for row in posted] == ["e2"]  # only what was really created now
    noted = {row["key"]: row["id"] for row in hub.ledger("bam-arm", tmp_path / "second") if row["kind"] == "event"}
    assert noted == {f"event:{event.key}": row["id"] for event, row in zip(events, mock.events)}


def test_events_still_post_from_the_ledger_alone_when_foxglove_cannot_list_them(connection, mock, tmp_path, monkeypatch):
    """The list call was read from the docs, never run against the real service: if it is refused, posting goes on."""
    device = hub.ensure_device(connection, "bam-arm")
    original = hub.request

    def no_listing(hub_, method, path, body=None, params=None):
        if method == "GET" and path == "/v1/events":
            raise hub.HubHTTPError(400, "GET /v1/events: HTTP 400 unknown parameter")
        return original(hub_, method, path, body, params)

    monkeypatch.setattr(hub, "request", no_listing)
    assert len(hub.upload_events(connection, [_event(5.0, text="one")], device, tmp_path)) == 1 and len(mock.events) == 1


# ---------------------------------------------------------------- the budget from the ledger


def test_budget_is_seeded_from_the_ledger_so_a_dry_run_shows_the_room_left(tmp_path, monkeypatch):
    ledger = tmp_path / "ledger"
    now = time.time()
    hub.note_upload("bam-arm", "old/run.0001.mcap", 300_000_000_000, directory=ledger)
    hub.note_upload("sim-bam_fb_v2", "sim/run.0001.mcap", 100_000_000_000, directory=ledger)
    # an upload from a month ago: stored, but not indexed this month
    with open(hub.ledger_path("bam-arm", ledger), "a") as handle:
        handle.write('{"wall": %f, "kind": "upload", "key": "older/run.0001.mcap", "bytes": 50000000000}\n' % (now - 40 * 86400))
    hub._note("bam-arm", {"kind": "staged", "key": "staged/run.0001.mcap", "bytes": 999_000_000_000}, ledger)
    budget = hub.ledger_budget(None, ledger, now=now)
    assert budget.stored_bytes == 450e9 and budget.indexed_this_month_bytes == 400e9
    assert budget.remaining_bytes == pytest.approx(hub.PRO_STORAGE_INCLUDED - 450e9)
    _one_low(tmp_path, monkeypatch)
    dry = hub.sync("bam-arm", 0.0, until=10_000.0, dry_run=True, ledger_dir=ledger)
    assert dry.plan.budget.stored_bytes == 450e9


# ---------------------------------------------------------------- devices: properties and names


def test_device_properties_only_sends_keys_the_org_defined(connection, mock):
    wanted = {"robot": "bam_fb_v2", "backend": "mujoco", "kind": "sim"}
    assert hub.device_properties(connection, wanted) == {}  # the endpoint is not there: send none
    mock.custom_properties = [{"id": "p1", "key": "backend", "label": "Backend", "resourceType": "device", "valueType": "string"},
                              {"id": "p2", "key": "kind", "label": "Kind", "resourceType": "event", "valueType": "string"}]
    assert hub.device_properties(connection, wanted) == {"backend": "mujoco"}
    query = [call for call in mock.calls if call[1] == "/v1/custom-properties"][-1][3]
    assert query["resourceType"] == ["device"]


def test_device_names_follow_foxglove_rule():
    rule = re.compile(r"^[A-Za-z0-9_.-]+$")
    for robot in ("bam-arm", "sim:bam_fb_v2", "sim:Robot3.FiveBar_CrabClaw", "a b/c", ":::", "x" * 300, "sim:" + "y" * 200):
        name = hub.device_name(robot)
        assert rule.match(name) and len(name) <= hub.DEVICE_NAME_MAX, (robot, name)
    assert hub.device_name("sim:bam_fb_v2") == "sim-bam_fb_v2"
    assert hub.device_name("x" * 300) != hub.device_name("x" * 299)  # truncation keeps names apart


def test_note_upload_is_public_and_the_sim_example_uses_it():
    example = (Path(__file__).resolve().parents[1] / "examples" / "sim_device.py").read_text()
    assert "hub._note" not in example and "hub.note_upload(" in example
    assert "hub.device_properties(" in example


def test_a_staged_file_still_uploads_via_api(tmp_path, monkeypatch):
    """A Foxlet-staged key blocks another Foxlet sync, never a REST backfill (verifier finding, Dec 7)."""
    from data_recorder import hub

    hub._note("bam-arm", {"kind": "staged", "key": "k1", "bytes": 10}, tmp_path)
    monkeypatch.setattr(hub, "plan_uploads", lambda local, events, budget, done, staged: staged)
    monkeypatch.setattr(hub, "recordings", lambda *a: [])
    monkeypatch.setattr(hub, "hub_events", lambda *a: [])
    assert "k1" in hub.sync("bam-arm", 0.0, via="foxlet", dry_run=True, ledger_dir=tmp_path).plan
    assert "k1" not in hub.sync("bam-arm", 0.0, via="api", dry_run=True, ledger_dir=tmp_path).plan


# ---------------------------------------------------------------- staged rows expire


def test_a_staged_row_expires_so_a_foxlet_sync_stages_it_again(tmp_path, monkeypatch):
    """Nothing here learns that Foxlet uploaded a file, so 'staged' used to block it forever. A row older than
    STAGED_EXPIRY_S no longer counts: the next Foxlet sync hands the file over again (the hard link is idempotent)."""
    low = _one_low(tmp_path, monkeypatch)
    ledger, outbox, now = tmp_path / "ledger", tmp_path / "outbox", time.time()
    hub._note("bam-arm", {"kind": "staged", "key": low.key, "bytes": low.bytes, "wall": now - 25 * 3600}, ledger)
    assert hub.staged_keys("bam-arm", ledger) == frozenset()
    dry = hub.sync("bam-arm", 0.0, until=10_000.0, via="foxlet", dry_run=True, ledger_dir=ledger)
    assert [u.recording.key for u in dry.plan.uploads] == [low.key] and not dry.plan.skipped
    assert hub.STAGED_EXPIRY_S == 24 * 3600 and hub.expired_staged_keys("bam-arm", ledger) == {low.key}
    hub.sync("bam-arm", 0.0, until=10_000.0, via="foxlet", dry_run=False, outbox=outbox, ledger_dir=ledger, foxlet=True)
    assert (outbox / "bam-arm" / low.key).exists()
    # staged afresh: waiting again, no longer expired, and skipped until it expires or is confirmed
    assert hub.staged_keys("bam-arm", ledger) == {low.key} and hub.expired_staged_keys("bam-arm", ledger) == frozenset()
    again = hub.sync("bam-arm", 0.0, until=10_000.0, via="foxlet", dry_run=True, ledger_dir=ledger)
    assert [(skip.recording.key, skip.reason) for skip in again.plan.skipped] == [(low.key, "staged, Foxlet not confirmed")]


def test_a_staged_row_an_hour_old_still_waits_and_a_confirmed_one_is_never_expired(tmp_path, monkeypatch):
    low = _one_low(tmp_path, monkeypatch)
    ledger, now = tmp_path / "ledger", time.time()
    hub._note("bam-arm", {"kind": "staged", "key": low.key, "bytes": low.bytes, "wall": now - 3600}, ledger)
    hub._note("bam-arm", {"kind": "staged", "key": "old/run.0001.mcap", "bytes": 5, "wall": now - 10 * 86400}, ledger)
    hub.note_upload("bam-arm", "old/run.0001.mcap", 5, via="foxlet", directory=ledger)
    assert hub.staged_keys("bam-arm", ledger) == {low.key}
    assert hub.expired_staged_keys("bam-arm", ledger) == frozenset()  # confirmed: neither waiting nor expired
    dry = hub.sync("bam-arm", 0.0, until=10_000.0, via="foxlet", dry_run=True, ledger_dir=ledger)
    assert [skip.reason for skip in dry.plan.skipped] == ["staged, Foxlet not confirmed"]


def test_ledger_status_says_how_many_staged_files_wait_and_how_many_expired(tmp_path):
    now = time.time()
    hub._note("bam-arm", {"kind": "staged", "key": "a/run.0001.mcap", "bytes": 10, "wall": now - 60}, tmp_path)
    hub._note("bam-arm", {"kind": "staged", "key": "a/run.0001.mcap", "bytes": 10, "wall": now - 30}, tmp_path)  # staged twice: one file
    hub._note("bam-arm", {"kind": "staged", "key": "b/run.0001.mcap", "bytes": 10, "wall": now - 3 * 86400}, tmp_path)
    hub._note("bam-arm", {"kind": "staged", "key": "c/run.0001.mcap", "bytes": 999_000_000_000, "wall": now - 60}, tmp_path)
    hub.note_upload("bam-arm", "c/run.0001.mcap", 1_000_000_000, directory=tmp_path)  # staged, then confirmed: uploaded only
    hub._note("bam-arm", {"kind": "event", "key": "event:k", "id": "evt_1"}, tmp_path)
    line = hub.ledger_status("bam-arm", tmp_path, now=now)
    assert "\n" not in line and line.startswith(f"device bam-arm: ledger {hub.ledger_path('bam-arm', tmp_path)}: ")
    assert "1 staged for Foxlet, not confirmed" in line
    assert "1 more expired (staged over 24 h ago, never confirmed: the next Foxlet sync stages it again)" in line
    assert "1 uploaded (1.00 GB)" in line and "1 event posted" in line
    empty = hub.ledger_status("sim-x", tmp_path, now=now)
    assert "0 staged for Foxlet" in empty and "expired" not in empty  # nothing expired: the line stays short
