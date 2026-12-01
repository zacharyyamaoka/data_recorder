"""Live sinks for record(): the same run.log() reaches a viewer while the MCAP records — checked with independent receivers
(Rerun's own `rerun --save` gRPC server read back by `rerun rrd`, and a raw Foxglove WebSocket client), never our own code."""

from __future__ import annotations

import json
import socket
import subprocess
import time
from pathlib import Path

import pytest

from data_recorder import live, runs
from data_recorder.sinks import _rerun_cli  # WHY the real binary: the venv launcher orphans it on terminate (leaked 14 receivers)
from rrd_oracle import rrd_rows


@pytest.fixture
def root(tmp_path: Path, monkeypatch) -> Path:
    monkeypatch.setenv("ROBOT_RUNS_ROOT", str(tmp_path / "runs"))
    monkeypatch.setenv("ROBOT_RUNS_ROOTS_FILE", str(tmp_path / "no-roots"))
    monkeypatch.delenv("ROBOT_RUNS_LIVE", raising=False)
    monkeypatch.setattr(live, "DISCOVERY", tmp_path / "no-service.json")
    return tmp_path / "runs"


def _port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def _wait_port(port: int, timeout: float = 15.0) -> None:
    end = time.time() + timeout
    while time.time() < end:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                return
        except OSError:
            time.sleep(0.1)
    raise TimeoutError(port)


def test_modes_parse_and_env_overrides(monkeypatch):
    monkeypatch.delenv("ROBOT_RUNS_LIVE", raising=False)
    assert live.requested(None) == ["auto"] and live.requested(False) == []
    assert live.requested(("rerun", "foxglove")) == ["rerun", "foxglove"]
    monkeypatch.setenv("ROBOT_RUNS_LIVE", "off")
    assert live.requested(None) == []
    monkeypatch.setenv("ROBOT_RUNS_LIVE", "foxglove,rerun")
    assert live.requested(None) == ["foxglove", "rerun"]
    with pytest.raises(ValueError):
        live.requested("tv")


def test_auto_without_a_service_is_file_only_and_silent(root: Path, capsys):
    with runs.record("quiet") as run:
        run.log("/x", {"v": 1}, t=0.0)
    assert run.live == [] and "live in" not in capsys.readouterr().err
    assert list(runs.read_messages(run.path)) == [("/x", 0.0, {"v": 1})]


def test_auto_streams_into_the_running_service_over_grpc(root: Path, tmp_path: Path, monkeypatch):
    port = _port()
    saved = tmp_path / "received.rrd"
    receiver = subprocess.Popen([_rerun_cli(), "--save", str(saved), "--bind", "127.0.0.1", "--port", str(port)],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        _wait_port(port)
        doc = tmp_path / "service.json"
        doc.write_text(json.dumps({"updated": time.time(), "viewer_url": "http://viewer",
                                   "view_cmd": f"data-recorder view --url rerun+http://127.0.0.1:{port}/proxy"}))
        monkeypatch.setattr(live, "DISCOVERY", doc)
        with runs.record("streamed") as run:
            assert [s.url for s in run.live] == ["http://viewer"]
            for step in range(40):
                run.log("/joints/revolute_5", {"position": 0.01 * step, "note": "ok" if step == 0 else None}, t=step * 0.01)
        time.sleep(1.0)
    finally:
        receiver.terminate()
        receiver.wait(10)
    rows = rrd_rows(saved)
    # position (rad) arrives as position_deg, the house display unit; the MCAP keeps SI
    assert rows.get("/joints/revolute_5/position_deg", 0) == 40, rows
    assert len(list(runs.read_messages(run.path))) == 40


def test_rerun_mode_without_service_starts_and_stops_its_own_loopback_server(root: Path, capsys):
    with runs.record("own server", live="rerun") as run:
        sink = run.live[0]
        assert sink.url.startswith("http://127.0.0.1:")
        server = sink.inner._server
        assert server.poll() is None
        run.log("/x", {"v": 1.0}, t=0.0)
    assert "live in http://127.0.0.1:" in capsys.readouterr().err
    assert server.wait(10) is not None  # no viewer server outlives the run


def test_foxglove_websocket_serves_each_topic(root: Path):
    websocket = pytest.importorskip("websocket")  # websocket-client: an independent raw protocol client
    with runs.record("fox", live="foxglove") as run:
        port = run.live[0].inner.port
        client = websocket.create_connection(f"ws://127.0.0.1:{port}", subprotocols=["foxglove.sdk.v1"], timeout=5)
        run.log("/joints/revolute_5", {"position": 0.5}, t=1.0)
        channels = {}
        end = time.time() + 5
        while "/joints/revolute_5" not in channels and time.time() < end:
            frame = client.recv()
            if isinstance(frame, str):
                msg = json.loads(frame)
                if msg.get("op") == "advertise":
                    channels.update({c["topic"]: c for c in msg["channels"]})
        channel = channels["/joints/revolute_5"]
        assert channel["encoding"] == "json"
        client.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": 7, "channelId": channel["id"]}]}))
        time.sleep(0.3)
        run.log("/joints/revolute_5", {"position": 0.75}, t=2.0)
        payload = None
        while payload is None and time.time() < end + 5:
            frame = client.recv()
            if isinstance(frame, bytes) and frame[0] == 0x01:
                assert int.from_bytes(frame[1:5], "little") == 7
                assert int.from_bytes(frame[5:13], "little") == 2_000_000_000
                payload = json.loads(frame[13:])
        client.close()
    assert payload == {"position": 0.75}


def test_a_failing_live_sink_never_stops_the_record(root: Path, monkeypatch):
    class Broken(live.LiveSink):
        url = None

        def log(self, *args):
            raise RuntimeError("viewer gone")

    monkeypatch.setattr(live, "_open", lambda mode, **kw: Broken())
    with pytest.warns(UserWarning, match="dropped"):
        with runs.record("survives", live="rerun") as run:
            for step in range(20):
                run.log("/x", {"v": step}, t=float(step))
                time.sleep(0.005)
    assert run.live == [] and len(list(runs.read_messages(run.path))) == 20


def test_a_stuck_viewer_never_blocks_log(root: Path, monkeypatch):
    gate = __import__("threading").Event()

    class Stuck(live.LiveSink):
        url = None

        def log(self, *args):
            gate.wait()

    monkeypatch.setattr(live, "_open", lambda mode, **kw: Stuck())
    monkeypatch.setattr(live, "QUEUE_MESSAGES", 50)
    with runs.record("stuck", live="rerun") as run:
        start = time.perf_counter()
        for step in range(5000):
            run.log("/x", {"v": step}, t=float(step))
        assert time.perf_counter() - start < 2.0
        deadline = time.monotonic() + 10.0  # the writer thread fans out to the view after log() returned
        while run.live[0].dropped <= 4000 and time.monotonic() < deadline:
            time.sleep(0.01)
        assert run.live[0].dropped > 4000
        gate.set()
    assert len(list(runs.read_messages(run.path))) == 5000


def test_a_stalled_viewer_never_hangs_close(root: Path, tmp_path: Path, monkeypatch):
    """Regression (2026-11-30): two demo runs hung forever at close. Rerun 0.40's flush() waits forever by default, and
    a peer that accepts the connection but never reads (a stalled proxy or viewer) never lets it finish."""
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(8)
    port = server.getsockname()[1]
    held = []
    stop = __import__("threading").Event()

    def accept_and_ignore():
        server.settimeout(0.2)
        while not stop.is_set():
            try:
                held.append(server.accept()[0])
            except OSError:
                pass

    __import__("threading").Thread(target=accept_and_ignore, daemon=True).start()
    doc = tmp_path / "service.json"
    doc.write_text(json.dumps({"updated": time.time(), "viewer_url": "http://viewer",
                               "view_cmd": f"data-recorder view --url rerun+http://127.0.0.1:{port}/proxy"}))
    monkeypatch.setattr(live, "DISCOVERY", doc)
    monkeypatch.setattr(live, "CLOSE_TIMEOUT_S", 4.0)
    monkeypatch.setattr(live, "FLUSH_TIMEOUT_S", 2.0)
    try:
        run = runs.record("viewer stalls")
        assert run.live, "the stalled peer must look like a live service"
        for step in range(3000):
            run.log("/x", {"position": float(step), "pad": "y" * 500}, t=step * 0.01)
        start = time.perf_counter()
        run.close()
        took = time.perf_counter() - start
    finally:
        stop.set()
        for conn in held:
            conn.close()
        server.close()
    assert took < 4.0 + 2.0 + 3.0, took
    assert json.loads((run.path / "run.json").read_text())["ended_utc"] is not None
    assert len(list(runs.read_messages(run.path))) == 3000


def test_a_script_exits_even_when_its_viewer_stalls(tmp_path: Path):
    """Regression (2026-11-30): after an abandoned close, Rerun's atexit flush kept the process alive forever."""
    import sys

    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(8)
    port = server.getsockname()[1]
    held = []
    __import__("threading").Thread(target=lambda: [held.append(server.accept()[0]) for _ in range(100)], daemon=True).start()
    doc = tmp_path / "svc.json"
    doc.write_text(json.dumps({"updated": time.time(), "viewer_url": "http://viewer",
                               "view_cmd": f"x --url rerun+http://127.0.0.1:{port}/proxy"}))
    child = f"""
import pathlib, data_recorder.live as live
live.DISCOVERY = pathlib.Path({str(doc)!r}); live.CLOSE_TIMEOUT_S = 3.0; live.FLUSH_TIMEOUT_S = 1.0
from data_recorder.runs import record
with record('exit check', root={str(tmp_path / 'runs')!r}, live='auto') as run:
    for i in range(3000):
        run.log('/x', {{'position': float(i), 'pad': 'y' * 500}}, t=i * 0.01)
"""
    # WHY five times: with the writer thread, close() and the sink's abandon raced, and the script hung at exit 1 run in
    # 4 (2026-11-30); one try passes by luck. Each try must exit on its own, well inside the budget.
    try:
        for attempt in range(5):
            start = time.time()
            done = subprocess.run([sys.executable, "-c", child], timeout=40, capture_output=True, text=True,
                                  env={**__import__("os").environ, "ROBOT_RUNS_LIVE": "auto"})
            assert done.returncode == 0, (attempt, done.stderr[-2000:])
            assert time.time() - start < 30, attempt
    finally:
        for conn in held:
            conn.close()
        server.close()
