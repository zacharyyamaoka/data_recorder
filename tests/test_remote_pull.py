"""data-recorder-remote/1: a box serves its recorder files read-only, a workstation pulls them (docs/CONTRACT.md, Remote files)."""

from __future__ import annotations

import json
import os
import urllib.error
import urllib.request
from pathlib import Path

import pytest

from data_recorder import cli
from data_recorder.remote_pull import RemoteServer, Tree, parse_tree, pull, read_ledger


@pytest.fixture
def box(tmp_path: Path):
    recorder = tmp_path / "box" / "recorder"
    (recorder / "dumps" / "2026-12-07").mkdir(parents=True)
    (recorder / "lowrate").mkdir()
    (recorder / "dumps" / "2026-12-07" / "dump_101500_fault-can-12-code-33.rrd").write_bytes(os.urandom(300_000))
    (recorder / "dumps" / "index.jsonl").write_text('{"path": "x", "reason": "fault can_12 code 33"}\n')
    (recorder / "lowrate" / "lowrate_20261207T100000Z.rrd").write_bytes(b"L" * 1000)
    (recorder / ".secret").write_text("never served")
    runs = tmp_path / "box" / "runs"
    (runs / "pick_real_1").mkdir(parents=True)
    (runs / "pick_real_1" / "attempts.jsonl").write_text('{"event": "empty"}\n')
    (runs / "pick_real_1" / "profile.trace.json").write_bytes(b"x" * 5000)  # not in the include list
    server = RemoteServer([Tree("recorder", recorder), parse_tree(f"runs={runs}:*/attempts.jsonl@48h")], port=0, host="127.0.0.1",
                          ledger=tmp_path / "box" / "served.jsonl", rate_bytes_s=0, manifest_cache_s=0).start()
    yield server, recorder, runs, tmp_path / "archive"
    server.stop()


def url(server: RemoteServer) -> str:
    return f"http://127.0.0.1:{server.port}"


def test_pull_copies_every_admitted_file_and_nothing_else(box):
    server, recorder, _, archive = box
    result = pull(url(server), archive)
    assert result.ok and not result.unreachable
    copied = sorted(p.relative_to(archive).as_posix() for p in archive.rglob("*") if p.is_file() and not p.name.startswith(("."))
                    and p.name not in ("pull_status.json", "remote_status.json"))
    assert copied == ["recorder/dumps/2026-12-07/dump_101500_fault-can-12-code-33.rrd", "recorder/dumps/index.jsonl",
                      "recorder/lowrate/lowrate_20261207T100000Z.rrd", "runs/pick_real_1/attempts.jsonl"]
    dump = "dumps/2026-12-07/dump_101500_fault-can-12-code-33.rrd"
    assert (archive / "recorder" / dump).read_bytes() == (recorder / dump).read_bytes()
    assert (archive / "recorder" / dump).stat().st_mtime == pytest.approx((recorder / dump).stat().st_mtime)
    status = json.loads((archive / "pull_status.json").read_text())
    assert status["ok"] and status["fetched"] == 4 and status["last_ok"]
    remote = json.loads((archive / "remote_status.json").read_text())
    assert remote["trees"]["recorder"]["files"] == 3


def test_second_pull_is_idempotent_and_a_changed_file_is_copied_again(box):
    server, recorder, _, archive = box
    pull(url(server), archive)
    again = pull(url(server), archive)
    assert again.fetched == [] and again.skipped == 4
    segment = recorder / "lowrate" / "lowrate_20261207T100000Z.rrd"
    with segment.open("ab") as handle:  # the open low-rate segment grows
        handle.write(b"M" * 500)
    third = pull(url(server), archive)
    assert third.fetched == ["recorder/lowrate/lowrate_20261207T100000Z.rrd"]
    assert (archive / "recorder" / "lowrate" / segment.name).read_bytes() == b"L" * 1000 + b"M" * 500


def test_an_interrupted_copy_resumes_from_its_part(box):
    server, recorder, _, archive = box
    dump = recorder / "dumps" / "2026-12-07" / "dump_101500_fault-can-12-code-33.rrd"
    stat = dump.stat()
    target = archive / "recorder" / "dumps" / "2026-12-07" / dump.name
    target.parent.mkdir(parents=True)
    head = dump.read_bytes()[:100_000]
    target.with_name(target.name + ".part").write_bytes(head)
    target.with_name(target.name + ".part.json").write_text(json.dumps({"size": stat.st_size, "mtime": stat.st_mtime}))
    result = pull(url(server), archive, trees=["recorder"])
    assert result.ok
    assert target.read_bytes() == dump.read_bytes()
    assert result.bytes == (stat.st_size - 100_000) + 1000 + len((recorder / "dumps" / "index.jsonl").read_bytes())
    assert not target.with_name(target.name + ".part").exists()


def test_the_ledger_holds_only_files_sent_to_eof(box, tmp_path):
    server, recorder, _, archive = box
    with urllib.request.urlopen(urllib.request.Request(f"{url(server)}/files/recorder/lowrate/lowrate_20261207T100000Z.rrd",
                                                       headers={"Range": "bytes=0-99"})) as response:
        assert response.status == 206 and len(response.read()) == 100
    assert read_ledger(tmp_path / "box" / "served.jsonl") == set()
    pull(url(server), archive)
    served = {(tree, path) for tree, path, _, _ in read_ledger(tmp_path / "box" / "served.jsonl")}
    assert ("recorder", "dumps/2026-12-07/dump_101500_fault-can-12-code-33.rrd") in served and len(served) == 4


@pytest.mark.parametrize("path", ["/files/recorder/.secret", "/files/recorder/../runs/pick_real_1/attempts.jsonl",
                                  "/files/runs/pick_real_1/profile.trace.json", "/files/nope/x", "/etc/passwd"])
def test_the_server_refuses_what_it_does_not_serve(box, path):
    server = box[0]
    with pytest.raises(urllib.error.HTTPError) as error:
        urllib.request.urlopen(f"{url(server)}{path}")
    assert error.value.code == 404


def test_max_age_hides_old_runs(box):
    server, _, runs, archive = box
    old = runs / "pick_real_1" / "attempts.jsonl"
    os.utime(old, (old.stat().st_atime, old.stat().st_mtime - 49 * 3600))
    assert server.manifest()["trees"]["runs"] == []


def test_cli_pull_exit_codes(box, tmp_path, capsys):
    server, _, _, archive = box
    assert cli.main(["pull", "--url", url(server), "--dest", str(archive)]) == 0
    assert "4 fetched" in capsys.readouterr().out
    assert cli.main(["pull", "--url", "http://127.0.0.1:9", "--dest", str(tmp_path / "other"), "--timeout", "2"]) == 2
    assert json.loads((tmp_path / "other" / "pull_status.json").read_text())["ok"] is False


def test_globs_match_one_folder_level_and_the_walk_skips_unreachable_folders(tmp_path):
    root = tmp_path / "runs"
    (root / "real_1" / "cycles").mkdir(parents=True)
    (root / "real_1" / "attempts.jsonl").write_text("{}\n")
    (root / "real_1" / "cycles" / "attempts.jsonl").write_text("{}\n")
    (root / "plan_1").mkdir()
    (root / "plan_1" / "attempts.jsonl").write_text("{}\n")
    (root / "real_1.log").write_text("log\n")
    tree = parse_tree(f"runs={root}:real_*/attempts.jsonl,real_*.log")
    assert tree.may_contain("real_1") and not tree.may_contain("real_1/cycles") and not tree.may_contain("plan_1")
    from data_recorder.remote_pull import manifest
    assert sorted(e["path"] for e in manifest([tree])["trees"]["runs"]) == ["real_1.log", "real_1/attempts.jsonl"]


def test_root_tree_lands_like_a_local_recorder_folder(box):
    server, recorder, _, archive = box
    assert pull(url(server), archive, root_tree="recorder").ok
    assert (archive / "dumps" / "index.jsonl").exists() and (archive / "lowrate" / "lowrate_20261207T100000Z.rrd").exists()
    assert (archive / "runs" / "pick_real_1" / "attempts.jsonl").exists() and not (archive / "recorder").exists()
    assert pull(url(server), archive, root_tree="recorder").skipped == 4
