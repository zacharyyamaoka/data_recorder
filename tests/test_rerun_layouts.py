"""The live four-tab blueprint: its tabs, and zero dead views - every view names an entity the feed (or the recorder's own
taps) logs. The feed's side is exercised through its real publishing code with a capturing outlet and stream.

Run it in data_recorder's own venv (the Body tab's fallback) AND in robot_dashboards' venv (the composed layout):
    /home/bam/bam_ws/src/core/robot_dashboards/.venv/bin/python -m pytest /home/bam/data_recorder/tests/test_rerun_layouts.py
"""

from __future__ import annotations

import json
import time
from pathlib import Path

import pytest

from data_recorder import cell_state, mind_feed, mind_state, rerun_layouts
from data_recorder.robots import JOINT_LABELS
from data_recorder.schema import events_path, joint_path, lane_path, note_path

FIXTURES = Path(__file__).parent / "fixtures" / "mind"
LIGHT_URDF = mind_feed.LIGHT_URDF
BOARDS = [f"can_{n}" for n in range(11, 18)]
CAMERAS = ["obsbot"]
SERVICES = ["arm", "status", "recorder", "namer"]


class CaptureOutlet:
    """What the tap would carry, as the entity paths the recorder's UdpTap logs it at."""

    def __init__(self) -> None:
        self.entities: set[str] = set()

    def lane(self, component: str, state: str, wall: float) -> None:
        self.entities.add(lane_path(component, "real"))

    def note(self, name: str, markdown: str, wall: float) -> None:
        self.entities.add(note_path(name, "real"))

    def event(self, text: str, level: str, wall: float) -> None:
        self.entities.add(events_path("real"))

    def coded_event(self, code: str, text: str, level: int, wall: float, args: dict) -> None:
        self.entities.add(events_path("real"))


class CaptureStream:
    """A RecordingStream that only remembers where things were logged."""

    def __init__(self) -> None:
        self.entities: set[str] = set()

    def log(self, entity: str, *_: object, **__: object) -> None:
        self.entities.add(entity if entity.startswith("/") else "/" + entity)

    def set_time(self, *_: object, **__: object) -> None:
        pass

    def send_chunks(self, *_: object) -> None:
        pass


def recorder_entities() -> set[str]:
    """What data-recorder.service logs itself on this rig (box tap, jpeg taps): the views may show those too."""
    out = {events_path("real"), lane_path("arm_phase", "real"), lane_path("box_link", "real")}
    out |= {f"/devices/{board}/{field}/real" for board in BOARDS for field in ("temp_c", "voltage", "position_deg")}
    out |= {f"/devices/{camera}/image/real" for camera in CAMERAS}
    out |= {joint_path("positions", joint, "real") for joint in JOINT_LABELS}
    return out


def feed_entities(body: rerun_layouts.BodyParts, trees: dict) -> set[str]:
    outlet, stream = CaptureOutlet(), CaptureStream()
    now = time.time()
    publisher = mind_feed.MindPublisher(outlet, trees)
    lines = mind_feed.folder_observations(FIXTURES / "pick_loop_full_arm_repick_real_20261207T175311Z")
    publisher.publish(mind_feed.derive("v1", trees, lines, []), now_wall=now, feed_age_s=0.5, stream=stream)
    if "bt" in trees:
        bt_lines = mind_feed.folder_observations(FIXTURES / "pick_loop_full_arm_repick_real_20261205T052530Z")
        publisher.publish(mind_feed.derive("bt", trees, bt_lines, []), now_wall=now, feed_age_s=0.5, stream=stream)
    mind_feed.draw_log(stream, "INFO", "x", now)
    today = mind_feed.folder_observations(FIXTURES / "pick_loop_full_arm_repick_real_20261208T174137Z")
    mind_feed.draw_tracking(stream, [row for line in today for row in mind_state.tracking_rows(line)])
    rows = cell_state.hardware_health(discovery(now), now, control=("green", "ok"), mind_feed=(now, "ssh"))
    for row in rows:
        outlet.lane(rerun_layouts.hardware_lane(row.name), row.lane, now)
    outlet.note(rerun_layouts.HARDWARE_NOTE, cell_state.hardware_markdown(rows, now), now)
    for service in SERVICES:
        outlet.lane(rerun_layouts.system_lane(service), "running", now)
    outlet.note(rerun_layouts.LAUNCHED_NOTE, "x", now)
    mind_feed.draw_system(stream, cell_state.system_graph(None, discovery(now), {}, now=now), now)
    arm = mind_feed.ArmDrawer(body, None)
    arm.draw(stream, [(now, joint, 0.1, 0.01) for joint in JOINT_LABELS], {joint: 0.1 for joint in JOINT_LABELS})
    stream.entities.add(rerun_layouts.WORLD_ROOT)  # ArmDrawer.start_stream draws the URDF under it (needs a real stream)
    return outlet.entities | stream.entities


def discovery(now: float) -> dict:
    devices = [{"key": f"moteus:X/can:{b[4:]}", "label": b, "entity_root": f"/devices/{b}", "live": True, "last_t": now, "source": "box"}
               for b in BOARDS]
    devices.append({"key": "usb:3564:fef4@1-2", "label": "OBSBOT", "entity_root": "/devices/obsbot", "live": True, "last_t": now})
    return {"updated": now, "devices": devices, "links": [{"name": "box", "host": "h", "state": "live", "joints_age_s": 0.1}]}


def hardware_names(now: float) -> list[str]:
    return [row.name for row in cell_state.hardware_health(discovery(now), now, control=("green", "ok"), mind_feed=(now, "ssh"))]


def covered(entity: str, logged: set[str]) -> bool:
    return any(path == entity or path.startswith(entity.rstrip("/") + "/") for path in logged)


@pytest.fixture(scope="module")
def trees() -> dict:
    tree = mind_state.tree_from_description(json.loads((FIXTURES / "PickLoopSequential.describe.json").read_text()))
    return {"v1": mind_state.V1_TREE, "bt": tree}


def blueprint_for(body: rerun_layouts.BodyParts, trees: dict, program: str):
    now = time.time()
    return rerun_layouts.live_tabs(devices={b: () for b in BOARDS} | {c: () for c in CAMERAS}, cameras=CAMERAS, body=body,
                                   trees={program: trees[program]}, hardware=hardware_names(now), services=SERVICES)


def test_four_tabs_in_order(trees):
    blueprint = blueprint_for(rerun_layouts.BodyParts(reason="test"), trees, "v1")
    assert rerun_layouts.tab_names(blueprint) == list(rerun_layouts.TAB_NAMES) == ["Body", "Mind", "Hardware", "System"]


@pytest.mark.parametrize("program", ["v1", "bt"])
def test_zero_dead_views_with_the_fallback_body(trees, program):
    body = rerun_layouts.BodyParts(reason="robot_dashboards not importable here")
    logged = feed_entities(body, trees) | recorder_entities()
    views = list(rerun_layouts.walk_views(blueprint_for(body, trees, program)))
    assert len(views) >= 15
    dead = [(view.name, entity) for view in views for entity in rerun_layouts.view_entities(view) if not covered(entity, logged)]
    assert dead == []


@pytest.mark.parametrize("program", ["v1", "bt"])
def test_zero_dead_views_with_the_composed_robot_layout(trees, program):
    if not LIGHT_URDF.exists():
        pytest.skip(f"no URDF at {LIGHT_URDF}")
    body = rerun_layouts.body_parts(LIGHT_URDF)
    assert body.tree is not None, body.reason
    # the five-bar's passive hinges (revolute_8, revolute_34) have no reading: no view for them
    assert set(body.joint_paths) == set(JOINT_LABELS)
    logged = feed_entities(body, trees) | recorder_entities()
    views = list(rerun_layouts.walk_views(blueprint_for(body, trees, program)))
    titles = [str(view.name) for view in views]
    assert any(t.startswith("J2 · position") for t in titles) and any(t.startswith("claw · velocity") for t in titles)
    dead = [(view.name, entity) for view in views for entity in rerun_layouts.view_entities(view) if not covered(entity, logged)]
    assert dead == []


def test_mind_lanes_follow_tree_order(trees):
    lanes = rerun_layouts.mind_lanes({"v1": trees["v1"]})
    assert lanes[:4] == ["bt.program", "bt.now", "bt.v1.00_look", "bt.v1.01_choose"]
    assert lanes[-1] == "bt.v1.06_drop"


def test_the_blueprint_serialises(tmp_path, trees):
    blueprint = blueprint_for(rerun_layouts.BodyParts(reason="test"), trees, "bt")
    blueprint.save("data_recorder", str(tmp_path / "live.rbl"))
    assert (tmp_path / "live.rbl").stat().st_size > 1000


def test_the_dead_view_check_can_fail(trees):
    """The ruler itself: drop the hardware lanes from what the feed logs and the Hardware tab's lanes are caught as dead."""
    body = rerun_layouts.BodyParts(reason="test")
    logged = {e for e in feed_entities(body, trees) | recorder_entities() if not e.startswith("/lanes/hw.")}
    views = list(rerun_layouts.walk_views(blueprint_for(body, trees, "v1")))
    dead = {entity for view in views for entity in rerun_layouts.view_entities(view) if not covered(entity, logged)}
    assert dead and all(entity.startswith("/lanes/hw.") for entity in dead)


# ── the recorder sends the four tabs itself ([live] layout = "live_tabs") ──────────────────────────────────────────────


def test_the_live_layout_option_is_checked():
    from data_recorder.config import ConfigError, load_config

    assert load_config(Path(__file__).parents[1] / "rigs" / "bam_arm.toml").live.layout == "live_tabs"
    import tomllib

    text = (Path(__file__).parents[1] / "rigs" / "bam_arm.toml").read_text().replace('layout = "live_tabs"', 'layout = "fancy"')
    path = Path(__file__).parent / "fixtures" / "_bad_layout.toml"
    try:
        path.write_text(text)
        with pytest.raises(ConfigError, match=r"\[live\].layout"):
            load_config(path)
    finally:
        path.unlink(missing_ok=True)
    assert tomllib.loads(text)["live"]["layout"] == "fancy"


def test_the_recorder_itself_sends_the_four_tabs(tmp_path):
    """With layout = "live_tabs" the service's Recorder lays every (re)sent blueprint out as the four tabs: a new series
    re-sends the SAME layout, so there is no other blueprint left to fight."""
    from test_acceptance import _config_text, _free_udp_port

    from data_recorder.config import load_config
    from data_recorder.service import Service

    text = _config_text(tmp_path, joints=tmp_path / "joints.json", udp_port=_free_udp_port())
    (tmp_path / "rig.toml").write_text(text.replace("[live]\n", '[live]\nlayout = "live_tabs"\n'))
    service = Service(load_config(tmp_path / "rig.toml"))
    service.start()
    try:
        layout = service.recorder._blueprint_layout
        sent = layout({"revolute_3"}, {"can_11": {"position_deg"}}, {"obsbot"}, (), names={})
        assert rerun_layouts.tab_names(sent) == ["Body", "Mind", "Hardware", "System"]
        grown = layout({"revolute_3", "revolute_6"}, {"can_11": {"position_deg"}, "can_12": {"temp_c"}}, {"obsbot"}, (), names={})
        assert rerun_layouts.tab_names(grown) == ["Body", "Mind", "Hardware", "System"]
    finally:
        service.stop()


def test_robot_view_live_mode_sends_the_recorders_tabs():
    from data_recorder import catalog, robot_view

    blueprint = robot_view._live_tabs(catalog.spec("bam-arm"))
    assert blueprint is not None and rerun_layouts.tab_names(blueprint) == ["Body", "Mind", "Hardware", "System"]


def test_body_names_its_parts_in_plain_words_and_shows_every_joint():
    if not LIGHT_URDF.exists():
        pytest.skip(f"no URDF at {LIGHT_URDF}")
    body = rerun_layouts.body_parts(LIGHT_URDF)
    assert body.tree is not None, body.reason
    tabs = rerun_layouts.live_tabs(body=body).root_container.contents[0].contents[1]
    names = [str(tab.name) for tab in tabs.contents]
    assert names == ["all 7 joints · position °", "pan joint J1 [bam_fb_v2]", "upper arm J2 + wrist W1-W3 + claw [l1]",
                     "five-bar crank C1 [c1]"]
    overview = [str(view.name) for view in rerun_layouts.walk_views(tabs.contents[0])]
    assert sorted(name.split(" ")[0] for name in overview) == sorted(JOINT_LABELS.values())


# ── tracking error per move (2026-12-08) ────────────────────────────────────────────────────────────────────────────────


def test_the_mind_tab_has_the_tracking_error_per_move_views_and_the_feed_logs_them(trees):
    blueprint = blueprint_for(rerun_layouts.BodyParts(reason="test"), trees, "bt")
    mind = blueprint.root_container.contents[1]
    views = [view for view in rerun_layouts.walk_views(mind) if "tracking error per move" in str(view.name)]
    assert [str(view.origin) for view in views] == ["/tracking_errors/max_mm", "/tracking_errors/end_mm", "/tracking_errors/j1_deg"]
    assert "[mm]" in str(views[0].name) and "[mm]" in str(views[1].name) and "[°]" in str(views[2].name)  # the unit is in the title
    logged = feed_entities(rerun_layouts.BodyParts(reason="test"), trees)
    for view in views:
        assert covered(str(view.origin), logged), view.origin
    # the ruler: without the feed's tracking series these three views would be dead
    without = {entity for entity in logged if not entity.startswith("/tracking_errors/")}
    assert not any(covered(str(view.origin), without) for view in views)
