"""Foxglove layouts generated from code (layouts.py): valid documents, topics that recordings really carry, byte-stable JSON,
a user script that really turns radians into degrees by joint name, and a push that is idempotent against a mock API."""

from __future__ import annotations

import glob
import json
import math
import shutil
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest
from mcap.reader import make_reader

from data_recorder import hub, layouts, runs

ARCHIVE_RUNS = Path("/archive/datasets/runs")
TSC = next(iter(sorted(glob.glob("/home/bam/*/node_modules/typescript/bin/tsc"))), None)


# ---------------------------------------------------------------- fixture: a tiny recording of every topic, real shapes


def _record_fixture(root: Path, profile: layouts.Profile, *, ndarray: bool) -> Path:
    """One run through runs.record with each topic the profile's producers write, in their message shapes: the live
    sink's flat arrays with ONE board per message (ndarray=False), or run/1's {dtype, shape, data} (ndarray=True)."""
    def array(values: list[float]):
        return {"dtype": "<f8", "shape": [len(values)], "data": values} if ndarray else values

    with runs.record(f"layouts fixture {profile.name}", root=root, live=False, robot=profile.name, kind="dev") as run:
        for step in range(5):
            t = 1.0 + 0.1 * step
            if ndarray:
                run.log(profile.joint_state_topic, {"name": list(profile.joints), "position": array([0.1 * step] * len(profile.joints))}, t=t)
            else:
                for index, joint in enumerate(profile.joints):  # one board per message, as FoxgloveSink sends it live
                    run.log(profile.joint_state_topic, {"name": [joint], "position": array([0.01 * index + 0.1 * step])}, t=t)
            run.log(profile.joint_command_topic, {"name": list(profile.joints), "position": array([0.2] * len(profile.joints))}, t=t)
            if profile.image_topic:  # as sinks.LowRateRunSink writes a camera frame: JSON foxglove.CompressedImage
                run.log(profile.image_topic, {"timestamp": runs.foxglove_time(t), "format": "jpeg", "frame_id": "obsbot", "data": ""},
                        t=t, schema=runs.KNOWN_SCHEMAS[runs.IMAGE_TYPE])
            if profile.audio_topic:  # as audio.AudioRunSink writes a microphone chunk: JSON foxglove.RawAudio
                from data_recorder import audio

                chunk = audio.AudioFrames(bytes(4 * 480), 48000, 2)
                run.log(profile.audio_topic, audio.raw_audio_message(chunk, t), t=t, schema=audio.RAW_AUDIO_SCHEMA)
            if profile.sound_level_topic:  # as sinks.FoxgloveTopics writes a device's scalars: {field: value}
                run.log(profile.sound_level_topic, {"sound_dbfs": -40.0, "band_1_3khz_dbfs": -50.0, "band_3_8khz_dbfs": -55.0}, t=t)
            for topic in profile.extra_topics:
                run.log(topic, {"step": step}, t=t)
        if ndarray:  # the sims send NaN for joints they did not sample (seen in every sppm five-bar message, 2026-12-03)
            run.log(profile.joint_state_topic, {"name": list(profile.joints), "position": array([float("nan")] * len(profile.joints))}, t=1.6)
        run.event("checkpoint", t=1.2)
        path = run.path
    return path


def _schemas(run_path: Path) -> dict[str, set[str]]:
    """topic -> the schema names it was recorded with (the stock mcap reader)."""
    found: dict[str, set[str]] = {}
    for shard in sorted(run_path.glob("run.*.mcap")):
        with shard.open("rb") as handle:
            summary = make_reader(handle).get_summary()
            for channel in summary.channels.values():
                found.setdefault(channel.topic, set()).add(summary.schemas[channel.schema_id].name)
    return found


# What a panel type needs to draw anything (Foxglove picks by schema name); a panel on another schema is a dead panel.
PANEL_NEEDS = {"Log": {"foxglove.Log"}, "Image": {"foxglove.CompressedImage", "foxglove.RawImage"},
               "Audio": {"foxglove.RawAudio", "foxglove.CompressedAudio"}}


def _channels(run_path: Path) -> set[str]:
    found: set[str] = set()
    for shard in sorted(run_path.glob("run.*.mcap")):
        with shard.open("rb") as handle:
            summary = make_reader(handle).get_summary()
            found |= {channel.topic for channel in summary.channels.values()}
    return found


@pytest.fixture(scope="module")
def fixture_runs(tmp_path_factory) -> dict[str, Path]:
    root = tmp_path_factory.mktemp("layout-runs")
    return {"real": _record_fixture(root, layouts.REAL_ARM, ndarray=False),
            "sim": _record_fixture(root, layouts.SIM_FIVEBAR, ndarray=True)}


# ---------------------------------------------------------------- the documents


def test_at_least_the_four_layouts_zach_asked_for():
    assert [layout.name for layout in layouts.all_layouts()] == ["Live arm", "Fault review", "Joint tracking", "Sim device"]


@pytest.mark.parametrize("layout", layouts.all_layouts(), ids=lambda layout: layout.slug)
def test_every_generated_layout_parses_and_is_a_foxglove_layout(layout):
    text = (layouts.OUTPUT_DIR / f"{layout.slug}.json").read_text()
    data = json.loads(text)
    assert layouts.problems(layouts.Layout(layout.name, data)) == []
    assert layouts.script_output(data) == layouts.SCRIPT_TOPIC
    for config in data["configById"].values():  # every plotted series names a topic and is labelled
        for series in config.get("paths", []):
            assert layouts.path_topic(series["value"]) and series["label"]


def test_layout_shape_matches_the_prototyped_foxglove_kit_layouts():
    """The robot_dashboards prototype (2026-11-30) is a layout Foxglove exported/accepted: same top-level keys, same
    per-panel keys for the panel types both use."""
    kit = Path("/home/bam/bam_ws/src/core/robot_dashboards/reports/media/fox-rerun-2026-11-30/foxglove-kit/site/layouts/bam-runs.json")
    if not kit.exists():
        pytest.skip("robot_dashboards foxglove-kit not on this machine")
    reference = json.loads(kit.read_text())
    ours = layouts.live_arm().data
    assert set(ours) == set(reference)
    reference_by_type = {panel_id.split("!")[0]: config for panel_id, config in reference["configById"].items()}
    for panel_id, config in ours["configById"].items():
        kind = panel_id.split("!")[0]
        if kind in reference_by_type and kind in ("Plot", "StateTransitions"):
            assert set(reference_by_type[kind]) - {"foxglovePanelTitle"} <= set(config) | {"followingViewWidth"}
            assert set(config["paths"][0]) <= set(reference_by_type[kind]["paths"][0]) | {"enabled"}


def test_problems_catches_a_broken_layout():
    data = json.loads(layouts.render(layouts.live_arm()))
    data["configById"]["Plot!orphan"] = layouts.plot("orphan", [])
    data["configById"]["Banana!x"] = {}
    found = layouts.problems(layouts.Layout("broken", data))
    assert any("mosaic leaves" in line for line in found) and any("Banana!x" in line for line in found)


def test_json_on_disk_is_byte_identical_to_a_fresh_generation(tmp_path):
    assert layouts.check() == [], "run: python -m data_recorder.layouts write"
    layouts.write(directory=tmp_path)
    for path in tmp_path.glob("*.json"):
        assert path.read_bytes() == (layouts.OUTPUT_DIR / path.name).read_bytes()
    (tmp_path / "live-arm.json").write_text("{}\n")
    assert layouts.check(tmp_path) == ["live-arm.json"]


def test_angles_are_shown_in_degrees():
    for layout in layouts.all_layouts():
        for config in layout.data["configById"].values():
            # every plot of joints (2026-12-08: the sound-level plot is dBFS, not an angle, and reads its own topic)
            if "paths" in config and config.get("xAxisVal") and "Sound level" not in config["foxglovePanelTitle"]:
                assert "(deg)" in config["foxglovePanelTitle"]
                assert all(series["value"].startswith(layouts.SCRIPT_TOPIC + ".") for series in config["paths"])


# ---------------------------------------------------------------- topics exist in recordings


@pytest.mark.parametrize("layout", layouts.all_layouts(), ids=lambda layout: layout.slug)
def test_every_panel_topic_exists_in_a_recorded_mcap(layout, fixture_runs):
    run = fixture_runs["sim" if layout.profile == layouts.SIM_FIVEBAR.name else "real"]
    channels = _channels(run)
    assert layout.topics, layout.name
    assert layout.topics <= channels, f"{layout.name}: not recorded {sorted(layout.topics - channels)}"


@pytest.mark.parametrize("layout", layouts.all_layouts(), ids=lambda layout: layout.slug)
def test_no_dead_panel_every_panel_reads_the_schema_it_needs(layout, fixture_runs):
    """A Log panel on /events (data_recorder/Event) drew nothing: Log panels need foxglove.Log, now on /log everywhere."""
    schemas = _schemas(fixture_runs["sim" if layout.profile == layouts.SIM_FIVEBAR.name else "real"])
    for panel_id, config in layout.data["configById"].items():
        needs = PANEL_NEEDS.get(panel_id.split("!", 1)[0])
        topic = config.get("topicToRender") or (config.get("imageMode") or {}).get("imageTopic") or config.get("topic")
        if needs:
            assert schemas.get(topic, set()) & needs, f"{layout.name} {panel_id}: {topic} recorded as {schemas.get(topic)}"


def test_sim_device_topics_exist_in_a_real_archived_sim_run():
    """Not just our fixture: the sppm five-bar sims on /archive carry every topic the Sim device layout reads."""
    manifests = sorted(glob.glob(str(ARCHIVE_RUNS / "2026-12-0*/*sppm-robot3-fivebar*/run.json")))  # the newest three
    if not manifests:
        pytest.skip("no archived five-bar sim run on this machine")
    recorded: set[str] = set()
    for manifest in manifests[-3:]:
        for file in json.loads(Path(manifest).read_text()).get("files", []):
            recorded |= set(file.get("topics") or {})
    # WHY minus /log: /log (foxglove.Log per event) starts with run/1.3 on 2026-12-07; the archived sims predate it, and the
    # fixture test above checks it on runs written now
    wanted = layouts.sim_device().topics - {layouts.SIM_FIVEBAR.log_topic}
    assert wanted <= recorded, sorted(wanted - recorded)


def test_real_arm_topics_are_what_the_recorders_foxglove_backend_publishes():
    from data_recorder import schema, sinks

    if not hasattr(sinks, "JOINT_STATE_TOPIC"):
        pytest.skip("sinks.FoxgloveSink not in this tree")
    assert layouts.REAL_ARM.joint_state_topic == sinks.JOINT_STATE_TOPIC
    assert layouts.REAL_ARM.events_topic == sinks.EVENTS_TOPIC
    assert layouts.REAL_ARM.log_topic == sinks.LOG_TOPIC == runs.LOG_TOPIC
    assert layouts.REAL_ARM.image_topic == schema.image_path("obsbot", "real")
    assert layouts.REAL_ARM.audio_topic == schema.audio_path("obsbot_mic", "real")
    assert layouts.REAL_ARM.sound_level_topic == "/devices/obsbot_mic"


# ---------------------------------------------------------------- the user script, executed


def _nan_as_text(tree):
    if isinstance(tree, float) and math.isnan(tree):
        return "NaN"
    if isinstance(tree, dict):
        return {key: _nan_as_text(value) for key, value in tree.items()}
    if isinstance(tree, list):
        return [_nan_as_text(value) for value in tree]
    return tree


def _run_script(tmp_path: Path, profile: layouts.Profile, events: list[dict]) -> list[dict]:
    node = shutil.which("node")
    if node is None:
        pytest.skip("node not installed")
    (tmp_path / "types.ts").write_text("export type Input<T extends string> = { topic: T; message: unknown };\n")
    (tmp_path / "script.ts").write_text(layouts.joints_script(profile))
    # JSON has no NaN: carry it as the string "NaN" and revive it in JS, so the script sees the NaN the sims send
    (tmp_path / "events.json").write_text(json.dumps(_nan_as_text(events)))
    (tmp_path / "run.ts").write_text(
        'import script from "./script.ts";\nimport { readFileSync } from "node:fs";\n'
        'const revive = (_key: string, value: unknown) => (value === "NaN" ? NaN : value);\n'
        'for (const event of JSON.parse(readFileSync(process.argv[2], "utf8"), revive)) console.log(JSON.stringify(script(event)));\n')
    script = (tmp_path / "script.ts").read_text().replace('import { Input } from "./types"', 'import type { Input } from "./types.ts"')
    (tmp_path / "script.ts").write_text(script)
    done = subprocess.run([node, "--experimental-strip-types", "--no-warnings", str(tmp_path / "run.ts"), str(tmp_path / "events.json")],
                          capture_output=True, text=True, timeout=60)
    assert done.returncode == 0, done.stderr
    return [json.loads(line) for line in done.stdout.splitlines()]


@pytest.mark.parametrize("which", ["real", "sim"])
def test_user_script_gives_degrees_by_joint_name_from_recorded_messages(which, fixture_runs, tmp_path):
    profile = layouts.REAL_ARM if which == "real" else layouts.SIM_FIVEBAR
    messages = [(topic, value) for topic, _t, value in runs.read_messages(fixture_runs[which])
                if topic in (profile.joint_state_topic, profile.joint_command_topic)]
    outputs = _run_script(tmp_path, profile, [{"topic": topic, "message": value} for topic, value in messages])
    last = outputs[-1]
    # the last state messages: real = one board each, step 4 (0.01 * index + 0.4 rad); sim = all joints, 0.4 rad, then an
    # all-NaN message that must not erase them
    for index, joint in enumerate(profile.joints):
        expected = 0.01 * index + 0.4 if which == "real" else 0.4
        assert last["measured_deg"][joint] == pytest.approx(math.degrees(expected))
        assert last["command_deg"][joint] == pytest.approx(math.degrees(0.2))
        assert last["error_deg"][joint] == pytest.approx(math.degrees(0.2 - expected))
    assert outputs[0]["measured_deg"][profile.joints[-1]] is None or which == "sim"  # NaN (unseen) -> null in JSON


def test_user_script_on_a_real_archived_sim_run(tmp_path):
    runs_found = sorted(glob.glob(str(ARCHIVE_RUNS / "2026-12-0*/*sppm-robot3-fivebar*")))
    if not runs_found:
        pytest.skip("no archived five-bar sim run on this machine")
    profile, events = layouts.SIM_FIVEBAR, []
    for topic, _t, value in runs.read_messages(runs_found[-1]):
        if topic == profile.joint_state_topic:
            events.append({"topic": topic, "message": value})
            if len(events) == 50:
                break
    outputs = _run_script(tmp_path, profile, events)
    latest: dict[str, float] = {}
    for event in events:
        for joint, radians in zip(event["message"]["name"], event["message"]["position"]["data"], strict=True):
            if math.isfinite(radians):
                latest[joint] = radians
    assert latest, "the archived run's first state messages carry no finite joint angle"
    for joint in profile.joints:
        shown = outputs[-1]["measured_deg"][joint]
        assert shown == pytest.approx(math.degrees(latest[joint])) if joint in latest else shown is None


@pytest.mark.skipif(TSC is None, reason="no local TypeScript compiler")
@pytest.mark.parametrize("profile", [layouts.REAL_ARM, layouts.SIM_FIVEBAR], ids=lambda profile: profile.name)
def test_user_script_type_checks_strict(profile, tmp_path):
    """Foxglove compiles user scripts as TypeScript; ours passes `tsc --strict` against a types.ts stub."""
    (tmp_path / "types.ts").write_text(
        "export type Input<T extends string> = { topic: T; receiveTime: { sec: number; nsec: number }; message: unknown };\n")
    (tmp_path / "script.ts").write_text(layouts.joints_script(profile))
    done = subprocess.run(["node", TSC, "--strict", "--noEmit", "--target", "es2020", "--lib", "es2020", "--moduleResolution", "node",
                           str(tmp_path / "script.ts")], capture_output=True, text=True, timeout=120)
    assert done.returncode == 0, done.stdout + done.stderr


# ---------------------------------------------------------------- push, against a mock of the documented REST API


class _MockLayouts(BaseHTTPRequestHandler):
    """GET/POST /v1/layouts and PATCH /v1/layouts/{id}, as docs.foxglove.dev/api/layouts documents them."""

    store: dict[str, dict] = {}
    calls: list[tuple[str, str, str]] = []

    def _reply(self, code: int, body) -> None:
        payload = json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def _body(self) -> dict:
        return json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")

    def _authorised(self) -> bool:
        self.calls.append((self.command, self.path, self.headers.get("Authorization", "")))
        if self.headers.get("Authorization") != "Bearer test-key":
            self._reply(401, {"error": "unauthorised"})
            return False
        return True

    def do_GET(self):  # noqa: N802
        if self._authorised():
            self._reply(200, list(self.store.values()))

    def do_POST(self):  # noqa: N802
        if not self._authorised():
            return
        body = self._body()
        assert {"name", "permission", "data"} <= set(body) and body["permission"] in ("CREATOR_WRITE", "ORG_READ", "ORG_WRITE")
        row = {"id": f"layout-{len(self.store) + 1}", "createdAt": "2026-12-07T00:00:00Z", "updatedAt": "2026-12-07T00:00:00Z", **body}
        self.store[row["id"]] = row
        self._reply(200, row)

    def do_PATCH(self):  # noqa: N802
        if not self._authorised():
            return
        layout_id = self.path.rsplit("/", 1)[-1]
        if layout_id not in self.store:
            self._reply(404, {"error": "not found"})
            return
        self.store[layout_id].update(self._body())
        self._reply(200, self.store[layout_id])

    def log_message(self, *args):
        pass


@pytest.fixture()
def mock_api():
    _MockLayouts.store, _MockLayouts.calls = {}, []
    server = ThreadingHTTPServer(("127.0.0.1", 0), _MockLayouts)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield hub.Hub(f"http://127.0.0.1:{server.server_port}", "test-key"), _MockLayouts
    server.shutdown()
    server.server_close()
    thread.join(5)


def test_push_creates_then_is_idempotent_then_updates_in_place(mock_api):
    api, mock = mock_api
    first = layouts.push(layouts.all_layouts(), api)
    assert [result.action for result in first] == ["create"] * 4
    assert {row["folderName"] for row in mock.store.values()} == {layouts.HUB_FOLDER}
    assert all(row["permission"] == "ORG_READ" for row in mock.store.values())
    assert mock.store[first[0].id]["data"] == json.loads((layouts.OUTPUT_DIR / "live-arm.json").read_text())

    again = layouts.push(layouts.all_layouts(), api)
    assert [result.action for result in again] == ["unchanged"] * 4 and len(mock.store) == 4

    changed = layouts.live_arm(layouts.REAL_ARM)
    changed = layouts.Layout(changed.name, {**changed.data, "playbackConfig": {"speed": 2}}, changed.profile)
    updated = layouts.push([changed], api)
    assert updated == [layouts.Push("Live arm", "update", first[0].id)] and len(mock.store) == 4
    assert mock.store[first[0].id]["data"]["playbackConfig"] == {"speed": 2}


def test_push_dry_run_reads_but_never_writes(mock_api):
    api, mock = mock_api
    planned = layouts.push(layouts.all_layouts(), api, dry_run=True)
    assert [result.action for result in planned] == ["create"] * 4
    assert [method for method, _path, _auth in mock.calls] == ["GET"] and mock.store == {}


def test_without_a_key_dry_run_plans_and_a_real_push_says_where_the_key_goes(monkeypatch, tmp_path, capsys):
    monkeypatch.delenv("FOXGLOVE_API_KEY", raising=False)
    monkeypatch.setattr(hub, "KEY_FILE", tmp_path / "missing_api_key")
    assert layouts.main(["push", "--dry-run"]) == 0
    assert "would create: data_recorder/Live arm" in capsys.readouterr().out
    with pytest.raises(hub.MissingKey):
        layouts.push(layouts.all_layouts())
    assert layouts.main(["push"]) == 2
    assert "api_key" in capsys.readouterr().err


def test_the_key_is_never_printed(mock_api, monkeypatch, capsys):
    api, _mock = mock_api
    monkeypatch.setenv("FOXGLOVE_API_KEY", "test-key")
    monkeypatch.setattr(hub, "API_URL", api.url)
    monkeypatch.setattr(hub, "connect", lambda url=None, key=None: hub.Hub(api.url, key or "test-key"))
    assert layouts.main(["push"]) == 0
    output = capsys.readouterr()
    assert "test-key" not in output.out + output.err
    assert "create: data_recorder/Sim device" in output.out
