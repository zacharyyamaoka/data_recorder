"""The mind feed: tree status derivation replayed over REAL run folders, the box loop run locally, the health and system
models' truthfulness, and the replay path end to end.

Fixtures (tests/fixtures/mind, copied unchanged from the rig):
- pick_loop_full_arm_repick_real_20261205T052530Z/tree_events.jsonl: a real bt session (PickLoopSequential, python engine,
  10 cycles, 0 picks, every attempt missed), from /home/bam/bam_rig_runs/box.
- pick_loop_full_arm_repick_real_20261207T175311Z/attempts.jsonl: a real v1 session (looks refused NOTHING ADMISSIBLE, one
  attempt that missed at the close), from /archive/datasets/bam_rig/minipc/runs.
- PickLoopSequential.describe.json: robot_bt's describe() of the tree from the armhold-next69 pin (robot_skills f0118e8).
"""

from __future__ import annotations

import json
import subprocess
import time
from pathlib import Path

import pytest

from data_recorder import cell_state, mind_feed, mind_state
from data_recorder.mind_state import FAILURE, IDLE, RUNNING, SUCCESS, Observation

FIXTURES = Path(__file__).parent / "fixtures" / "mind"
BT_FOLDER = FIXTURES / "pick_loop_full_arm_repick_real_20261205T052530Z"
V1_FOLDER = FIXTURES / "pick_loop_full_arm_repick_real_20261207T175311Z"


@pytest.fixture(scope="module")
def bt_tree() -> mind_state.TreeNode:
    return mind_state.tree_from_description(json.loads((FIXTURES / "PickLoopSequential.describe.json").read_text()))


@pytest.fixture(scope="module")
def bt_observations() -> list[Observation]:
    return mind_feed.folder_observations(BT_FOLDER)


def by_label(snapshot: mind_state.MindSnapshot) -> dict[str, str]:
    """Lane node label -> status (the labels are unique among the lane nodes of both trees)."""
    return {node.label: snapshot.statuses[node.node_id] for _, node in mind_state.lane_nodes(snapshot.tree)}


def first_index(observations: list[Observation], predicate) -> int:
    return next(i for i, o in enumerate(observations) if predicate(o.record))


# ── the bt tree ─────────────────────────────────────────────────────────────────────────────────────────────────────────


def test_the_real_tree_collapses_to_a_readable_size(bt_tree):
    nodes = list(bt_tree.walk())
    assert bt_tree.label == "PickLoopSequential"
    assert 60 <= len(nodes) <= 120  # 511 expanded
    lanes = [node.label for _, node in mind_state.lane_nodes(bt_tree)]
    assert lanes[:5] == ["GetGrasp", "GoToReady", "RefreshProposals", "SearchBelt", "ChooseGrasp"]
    assert {"PlanGraspMotion", "BuildWaypoints", "GenerateJointTrajectory", "PlanContingencies", "ExecuteGraspMotion",
            "Recover", "WindDown"} <= set(lanes)
    refresh = next(node for _, node in mind_state.lane_nodes(bt_tree) if node.label == "RefreshProposals")
    assert "DetectGrasps" in refresh.hidden  # a collapsed subtree answers to the leaves below it


def test_bt_statuses_replayed_over_the_real_052530Z_session(bt_tree, bt_observations):
    events = bt_observations
    contingencies = first_index(events, lambda r: (r.get("fields") or {}).get("leaf") == "PlanContingencies")
    snapshot = mind_feed.derive("bt", {"bt": bt_tree}, events[: contingencies + 1], [])
    status = by_label(snapshot)
    # every leaf that reported is done, their subtrees too; what has not run yet is idle, never green
    assert status["GoToReady"] == status["RefreshProposals"] == status["ChooseGrasp"] == SUCCESS
    assert status["BuildWaypoints"] == status["GenerateJointTrajectory"] == status["PlanContingencies"] == SUCCESS
    assert status["GetGrasp"] == SUCCESS and status["PlanGraspMotion"] == RUNNING
    assert status["ExecuteGraspMotion"] == status["Recover"] == status["WindDown"] == status["SearchBelt"] == IDLE
    assert snapshot.statuses[bt_tree.node_id] == RUNNING  # the root runs while any leaf reports
    assert snapshot.label(snapshot.next_id) == "ExecuteGraspMotion" and not snapshot.now_running
    assert "next in the tree: ExecuteGraspMotion" in mind_state.headline(snapshot, snapshot.since_wall + 3)

    activated = first_index(events, lambda r: r.get("kind") == "jtc" and str(r.get("name")).startswith("pick")
                            and r.get("event") == "activated")
    snapshot = mind_feed.derive("bt", {"bt": bt_tree}, events[: activated + 1], [])
    assert by_label(snapshot)["ExecuteGraspMotion"] == RUNNING and snapshot.now_running
    assert by_label(snapshot)["PlanGraspMotion"] == SUCCESS  # the tree moved past it

    missed = first_index(events, lambda r: r.get("kind") == "decision" and r.get("result") == "fail")
    snapshot = mind_feed.derive("bt", {"bt": bt_tree}, events[: missed + 1], [])
    assert by_label(snapshot)["ExecuteGraspMotion"] == FAILURE
    assert "decision fail" in snapshot.reason and "pick 182-look1" in snapshot.reason

    # cycle 2: the loop comes round to PlanReady; everything after it in tree order is idle again
    second_ready = [i for i, o in enumerate(events) if (o.record.get("fields") or {}).get("leaf") == "PlanReady"][1]
    snapshot = mind_feed.derive("bt", {"bt": bt_tree}, events[: second_ready + 1], [])
    status = by_label(snapshot)
    assert status["GoToReady"] == SUCCESS and snapshot.cycle == 2
    for later in ("ChooseGrasp", "PlanGraspMotion", "BuildWaypoints", "PlanContingencies", "ExecuteGraspMotion"):
        assert status[later] == IDLE, later


def test_bt_whole_session_ends_as_the_loop_reported(bt_tree, bt_observations):
    snapshot = mind_feed.derive("bt", {"bt": bt_tree}, bt_observations, [])
    assert snapshot.cycle == 10  # tree_route.json: 10 attempts
    assert snapshot.statuses[bt_tree.node_id] == FAILURE  # ended by a stop ("10 cycles") with 0 picks: not SUCCESS
    assert snapshot.reason == "loop finished: 10 cycles, 0 picks"
    assert RUNNING not in by_label(snapshot).values()  # a finished loop leaves nothing running
    assert by_label(snapshot)["Recover"] == IDLE  # no fault in this session: Recover never ran


def test_a_node_is_never_green_before_its_own_event(bt_tree, bt_observations):
    """Replay line by line: a lane node is SUCCESS only once an event named it (or a leaf below it) at or before then."""
    lanes = {node.node_id: node for _, node in mind_state.lane_nodes(bt_tree)}
    named: set[str] = set()
    for index, observation in enumerate(bt_observations):
        record = observation.record
        named |= {str((record.get("fields") or {}).get("leaf") or ""), str(record.get("name") or "").split("-")[0]}
        snapshot = mind_feed.derive("bt", {"bt": bt_tree}, bt_observations[: index + 1], [])
        for node_id, node in lanes.items():
            if snapshot.statuses[node_id] == SUCCESS:
                below = {n.tag for n in node.walk()} | {n.label for n in node.walk()} | set(node.hidden)
                plays = {"ready": "GoToReady", "pick": "ExecuteGraspMotion"}
                assert below & ({*named} | {plays[p] for p in named if p in plays}), (index, node.label)


def test_no_lines_means_nothing_reported(bt_tree):
    snapshot = mind_feed.derive("bt", {"bt": bt_tree}, [], [])
    assert set(snapshot.statuses.values()) == {IDLE} and snapshot.now_id is None
    assert "no step reported yet" in mind_state.headline(snapshot, time.time())


# ── v1 ──────────────────────────────────────────────────────────────────────────────────────────────────────────────────


def v1_observations() -> list[Observation]:
    return mind_feed.folder_observations(V1_FOLDER)


def test_v1_steps_replayed_over_a_real_session():
    observations = v1_observations()
    assert set(mind_state.derive_v1([]).statuses.values()) == {IDLE}

    first_look = 0  # the folder's first line: j1_tracking at the look
    assert observations[first_look].record.get("event") == "j1_tracking"
    snapshot = mind_state.derive_v1(observations[: first_look + 1], session=V1_FOLDER.name)
    assert snapshot.statuses["look"] == RUNNING and snapshot.now_running and snapshot.cycle == 1
    assert snapshot.session == V1_FOLDER.name

    refused = mind_state.derive_v1(observations[: first_look + 2])
    assert refused.statuses["look"] == SUCCESS and refused.statuses["choose"] == FAILURE
    assert refused.reason.startswith("nothing admissible: ") and refused.reason.endswith("]")
    assert "choose a grasp: failed" in mind_state.headline(refused, refused.since_wall + 2)

    attempt = next(i for i, o in enumerate(observations) if "stage_failed" in o.record)
    snapshot = mind_state.derive_v1(observations[: attempt + 1])
    assert observations[attempt].record["stage_failed"] == "close"
    assert [snapshot.statuses[s] for s in ("choose", "hover", "descend", "close", "lift", "drop")] == \
        [SUCCESS, SUCCESS, SUCCESS, FAILURE, IDLE, IDLE]
    assert snapshot.reason.startswith("missed at close the claw: full close") and "[stage_failed=close]" in snapshot.reason

    whole = mind_state.derive_v1(observations)
    assert whole.cycle == sum(1 for o in observations if o.record.get("event") == "j1_tracking")


def test_a_new_look_starts_the_cycle_again():
    observations = v1_observations()
    looks = [i for i, o in enumerate(observations) if o.record.get("event") == "j1_tracking"]
    snapshot = mind_state.derive_v1(observations[: looks[1] + 1])
    assert snapshot.cycle == 2 and snapshot.statuses["look"] == RUNNING
    assert all(snapshot.statuses[s] == IDLE for s in ("choose", "hover", "close", "drop"))


def test_one_place_decides_behaviour_the_running_now_card_reads_only_the_tree(bt_tree):
    """Zach: the behaviour tree is the one central place that says what the robot is doing. For v1 and bt alike, the
    running-now card and every Mind status lane come from the program's own records (attempts.jsonl / tree_events.jsonl and
    the tree description); whatever the arm heartbeat's phase text says, the same node is shown running."""
    trees = {"v1": mind_state.V1_TREE, "bt": bt_tree}
    phase_texts = ([], [Observation(0.0, "phase", {"phase": "session 1: planning"})],
                   [Observation(9e9, "phase", {"phase": "session 999: rc 1 (/x)"})],
                   [Observation(9e9, "phase", {"phase": "session 7: hand-over hold -> pick (rated25)"}),
                    Observation(9e9 + 1, "phase", {"phase": "nothing admissible to plan - ARM_BELT=off"})])

    class Lanes:
        def __init__(self) -> None:
            self.lanes: dict[str, str] = {}
            self.cards: list[str] = []

        def lane(self, component, state, wall):
            self.lanes[component] = state

        def note(self, name, markdown, wall):
            self.cards.append(markdown)

        def event(self, *_):
            pass

    for program, folder in (("v1", V1_FOLDER), ("bt", BT_FOLDER)):
        lines = mind_feed.folder_observations(folder)
        for cut in (3, len(lines) // 2, len(lines)):
            seen = []
            for phases in phase_texts:
                snapshot = mind_feed.derive(program, trees, lines[:cut], phases, session=folder.name)
                outlet = Lanes()
                mind_feed.MindPublisher(outlet, trees).publish(snapshot, now_wall=lines[cut - 1].wall + 1, feed_age_s=1.0,
                                                               run=folder.name)
                seen.append((snapshot.now_id, snapshot.now_running, dict(snapshot.statuses), outlet.lanes, outlet.cards))
            assert all(entry == seen[0] for entry in seen), (program, cut)
            assert all("planning" not in card and "rc 1" not in card for card in seen[0][4])


def test_refusals_in_plain_words():
    wide = ("NOTHING ADMISSIBLE in 1 item cluster(s) of 1: cluster 1 (2094 cells, 23.8 mm) at (+0.014, -0.080): NOTHING "
            "ADMISSIBLE: 0 planned, 13 refused before planning; #1 at (-0.068, -0.118): the sighting: TOO_WIDE: the sighting "
            "is 67.7 mm wide across the jaws, over 58.4 ; #2")
    assert mind_state.refusal_in_words(wide) == ("nothing admissible: the item is wider than the claw opens (67.7 mm across, "
                                                 "the claw opens 58.4 mm) [TOO_WIDE]")
    tall = "NOTHING ADMISSIBLE: 4 planned; #1 at (-0.069, -0.117): the sighting: TOP_OUT_OF_REACH: it lies 60.2 mm tall: its"
    assert mind_state.refusal_in_words(tall).endswith("out of the claw's reach (it stands 60.2 mm tall) [TOP_OUT_OF_REACH]")
    assert mind_state.refusal_in_words("no item") == "nothing in view (no item)"
    assert "[IK]" in mind_state.refusal_in_words("NOTHING ADMISSIBLE: #4 at (-0.03, -0.02): no yaw / family solves: 74.6 deg")


def test_a_refusal_nobody_worded_is_cut_with_an_ellipsis_never_silently():
    # verbatim shape (2026-12-08): a wording with no code of ours, longer than the card's line
    long = ("NOTHING ADMISSIBLE: 2 planned, 0 refused before planning; #7 at (-0.212, -0.118): the cycle bound in the walk: 9.1 s over 8.0 s; "
            "#8 at (-0.230, -0.101): excluded after 2 refusals / stops / overruns there (clutter.ITEM_7)")
    said = mind_state.refusal_in_words(long)
    shown = said.removeprefix("nothing admissible: ")
    assert shown.endswith("…") and long.startswith(shown[:-1]) and len(shown) <= mind_state.REFUSAL_SHOWN + 1
    short = "NOTHING ADMISSIBLE: 1 planned; #1 at (0.0, 0.0): a new wording"
    assert mind_state.refusal_in_words(short) == f"nothing admissible: {short}"  # one that fits is whole, with no ellipsis


def test_record_walls_use_the_records_own_clock():
    records = [json.loads(line) for line in (V1_FOLDER / "attempts.jsonl").read_text().splitlines()]
    walls = mind_state.record_walls(records, mind_state.folder_start(V1_FOLDER.name))
    unclump = next(i for i, r in enumerate(records) if r.get("event") == "unclump")
    empty = unclump - 1
    # the look's `empty` (plant clock only) lands within a second of the `unclump` the loop stamped in UTC right after it
    assert abs(walls[empty] - walls[unclump]) < 1.5
    attempt = next(i for i, r in enumerate(records) if "stage_failed" in r)
    assert walls[attempt] == records[attempt]["wall_end"]


def test_now_card_says_stale_and_no_data_plainly():
    snapshot = mind_state.derive_v1(v1_observations()[:5])
    now = snapshot.since_wall + 100
    assert "MIND FEED: NO DATA" in mind_state.now_card(snapshot, now_wall=now, feed_age_s=None)
    stale = mind_state.now_card(snapshot, now_wall=now, feed_age_s=95.0)
    assert "MIND FEED STALE: last line from the box 95 s ago" in stale
    assert "mind feed live" in mind_state.now_card(snapshot, now_wall=now, feed_age_s=0.4)


# ── the box loop, run locally on a fake box ─────────────────────────────────────────────────────────────────────────────


def test_the_remote_loop_never_writes():
    script = mind_feed.remote_loop("/runs", "/j.json", "/h.json")
    allowed = ("2>/dev/null", "exec 3<> <(:)")
    reads_only = script
    for text in allowed:
        reads_only = reads_only.replace(text, "")
    assert ">" not in reads_only  # every other redirection reads (<, <&4, <&-)
    for word in ("rm ", "mv ", "touch ", "tee ", "mkdir", "mkfifo", "docker", "balena", "kill", "cp ", "truncate"):
        assert word not in script, word
    assert mind_feed.ssh_argv("h", script)[-1].startswith("exec nice -n 19 ionice -c3 bash -c ")


def test_the_remote_loop_tails_whole_lines_of_the_newest_folder(tmp_path: Path):
    runs = tmp_path / "runs"
    old = runs / "pick_loop_full_arm_repick_real_20261207T100000Z"
    new = runs / "pick_loop_full_arm_repick_real_20261207T110000Z"
    plan = runs / "pick_loop_full_arm_repick_plan_20261207T120000Z"  # newer, but not a real session: never followed
    for folder in (old, new, plan):
        folder.mkdir(parents=True)
    (old / "attempts.jsonl").write_text('{"event": "old"}\n')
    (new / "attempts.jsonl").write_text('{"event": "a"}\n{"event": "b"}\n{"event": "half')  # the last line half-written
    joints = tmp_path / "joints.json"
    joints.write_text(json.dumps({"schema": "bam-joint-state/1", "boards": {}}))
    script = mind_feed.remote_loop(str(runs), str(joints), str(tmp_path / "missing_homed.json"), joints_hz=10.0)
    process = subprocess.Popen(["bash", "-c", script], stdout=subprocess.PIPE, text=True)
    try:
        time.sleep(0.8)
        with (new / "attempts.jsonl").open("a") as handle:
            handle.write('-done"}\n')
        (new / "tree_events.jsonl").write_text('{"kind": "event", "fields": {"leaf": "DetectGrasps"}}\n')
        time.sleep(0.8)
    finally:
        process.terminate()
        output, _ = process.communicate(timeout=5)
    lines = output.splitlines()
    assert lines[0].startswith(f"V {mind_feed.PROTOCOL} ")
    assert [line for line in lines if line.startswith("F ")] == [f"F {new.name}"]
    tails = [line for line in lines if line.startswith("T ")]
    assert tails == ['T attempts {"event": "a"}', 'T attempts {"event": "b"}', 'T attempts {"event": "half-done"}',
                     'T tree {"kind": "event", "fields": {"leaf": "DetectGrasps"}}']
    assert sum(1 for line in lines if line.startswith("J ")) == 1  # unchanged joints are sent once
    assert any(line.startswith("K ") for line in lines)


def test_handle_line_turns_box_lines_into_observations(tmp_path: Path):
    feed = mind_feed.MindFeed.__new__(mind_feed.MindFeed)  # the line handler alone, no threads, no network
    feed.state, feed.lock = mind_feed.FeedState(), __import__("threading").Lock()
    feed._stream_lock, feed._stream = __import__("threading").Lock(), None
    feed.joints = mind_feed._JointCapture()
    from data_recorder.taps import JointStateFileTap

    feed._joint_tap, feed._latest = JointStateFileTap("t", feed.joints, homed=None), {}
    feed.handle_line(f"F {V1_FOLDER.name}")
    for line in (V1_FOLDER / "attempts.jsonl").read_text().splitlines()[:5]:
        feed.handle_line(f"T attempts {line}")
    feed.handle_line("T attempts {not json")
    assert feed.state.folder == V1_FOLDER.name and len(feed.state.lines) == 5
    assert feed.state.stats["malformed"] == 1 and feed.state.link_state == "live"
    assert all(o.wall <= time.time() for o in feed.state.lines)


# ── replay: the same path into an .rrd ──────────────────────────────────────────────────────────────────────────────────


def test_replay_writes_the_bt_mind_tab(tmp_path: Path, bt_tree, monkeypatch):
    monkeypatch.setattr(mind_feed, "load_trees", lambda *_a, **_k: ({"v1": mind_state.V1_TREE, "bt": bt_tree}, "fixture"))
    out = mind_feed.replay(BT_FOLDER, tmp_path / "bt.rrd")
    assert out.stat().st_size > 10_000
    from data_recorder.viewer import rerun_binary

    printed = subprocess.run([rerun_binary(), "rrd", "print", str(out)], capture_output=True, text=True).stdout
    for entity in ("/mind/tree", "/mind/log", "/notes/bt.now/real", "/lanes/bt.now/real", "/lanes/bt.bt.04_ChooseGrasp/real",
                   "/lanes/bt.bt.10_ExecuteGraspMotion/real", "/events/real"):
        assert entity in printed, entity


# ── hardware and system: truthful states ────────────────────────────────────────────────────────────────────────────────


def discovery(now: float) -> dict:
    return {"updated": now - 0.5, "start_cmd": "data-recorder run", "recording_id": "r",
            "devices": [{"key": "moteus:X/can:11", "label": "CAN 11", "entity_root": "/devices/can_11", "live": True, "last_t": now - 0.2,
                         "source": "box cell (ssh h)"},
                        {"key": "moteus:X/can:12", "label": "CAN 12", "entity_root": "/devices/can_12", "live": False, "last_t": now - 40,
                         "source": "box cell (ssh h)"},
                        {"key": "usb:8086:0b07:042222070792", "label": "D435 overhead", "entity_root": "/devices/overhead_d435",
                         "live": False, "last_t": None, "source": None},
                        {"key": "usb:3564:fef4@1-2", "label": "OBSBOT", "entity_root": "/devices/obsbot", "live": True, "last_t": now - 0.1,
                         "source": None}],
            "links": [{"name": "box cell", "host": "h", "state": "joints stale", "joints_age_s": 40.0, "last_error": ""}]}


def test_no_data_is_never_live_and_stale_says_its_age():
    now = 1_000_000.0
    rows = {row.name: row for row in cell_state.hardware_health(discovery(now), now, box_status={"arm": {"devices": {"d435": "042222070792"}}})}
    assert rows["can_11"].state == cell_state.LIVE
    assert rows["can_12"].state == cell_state.STALE and rows["can_12"].age_s == pytest.approx(40.0)
    assert cell_state.JOINTS_GAP_NOTE in rows["can_12"].note
    assert rows["overhead_d435"].state == cell_state.NO_DATA and "mini PC" in rows["overhead_d435"].note
    assert rows["box_link"].state == cell_state.STALE
    table = cell_state.hardware_markdown(list(rows.values()), now)
    assert "| CAN 12 (can_12) | **STALE** | 40.0 s ago |" in table and "| D435 overhead (overhead_d435) | no data | never |" in table
    assert rows["overhead_d435"].lane == "waiting (no data)" and rows["can_12"].lane == "stale (warn)"


def test_a_recorder_that_stopped_reads_down_and_none_reads_no_data():
    now = 1_000_000.0
    stopped = cell_state.hardware_health(discovery(now - 60), now)
    assert stopped[0].name == "recorder" and stopped[0].state == cell_state.DOWN
    assert all(row.state != cell_state.LIVE for row in stopped)  # a minute-old doc proves nothing live
    missing = cell_state.hardware_health(None, now)
    assert [(row.name, row.state) for row in missing] == [("recorder", cell_state.NO_DATA)]


def test_lane_words_colour_as_their_state():
    from data_recorder.recorder import lane_colour

    assert lane_colour(cell_state.LANE_WORDS[cell_state.NO_DATA], 0) == (150, 155, 165)  # grey
    assert lane_colour(cell_state.LANE_WORDS[cell_state.STALE], 0) == (230, 160, 40)  # amber
    assert lane_colour(cell_state.LANE_WORDS[cell_state.DOWN], 0) == (215, 60, 60)  # red
    assert lane_colour(mind_state.FAILURE, 0) == (215, 60, 60) and lane_colour(mind_state.IDLE, 0) == (150, 155, 165)


STATUS = {"name": "cell-x", "supervisor": {"services": [
    {"app": "bam-cell", "service": "arm", "status": "Downloaded", "release_id": 9},
    {"app": "amd64-supervisor", "service": "core", "status": "Running", "release_id": 4},
    {"app": "localapp", "service": "arm", "status": "Running", "release_id": 1},
    {"app": "localapp", "service": "status", "status": "Running", "release_id": 1},
    {"app": "localapp", "service": "recorder", "status": "Running", "release_id": 1},
    {"app": "localapp", "service": "namer", "status": "exited", "release_id": 1}]},
    "arm": {"program": "v1", "mode": "run", "phase": "session 5: planning", "devices": {"d435": "042222070792"}}}
RIG = {"live": {"grpc_port": 9877, "web_port": 9090, "backends": ["rerun", "foxglove"], "foxglove_port": 8765},
       "tap": [{"kind": "box-joint-state", "host": "192.168.1.67"}, {"kind": "udp", "port": 47800},
               {"kind": "udp", "host": "0.0.0.0", "port": 47801}, {"kind": "jpeg-file", "camera": "obsbot", "path": "/run/x.jpg"}]}


def test_the_system_graph_is_built_from_what_runs():
    now = 1_000_000.0
    health = cell_state.hardware_health(discovery(now), now)
    graph = cell_state.system_graph(STATUS, discovery(now), RIG, now=now, listening={9877, 9090}, processes={"obsbot tap": True},
                                    mind_feed=(now - 1, "ssh"), health=health)
    ids = {node.node_id for node in graph.nodes}
    assert all(edge.source in ids and edge.target in ids for edge in graph.edges)  # no edge to nowhere
    labels = {node.node_id: (node.label, node.state) for node in graph.nodes}
    assert labels["box:arm"] == ("arm (Running · v1 run)", cell_state.LIVE)
    assert labels["box:namer"][1] == cell_state.NO_DATA
    assert labels["box:app:bam-cell"] == ("release bam-cell #9: downloaded, not running", cell_state.NO_DATA)
    assert "box:core" not in ids  # the supervisor's own app is not the cell's
    assert labels["ws:foxglove"][1] == cell_state.DOWN and "not listening" in labels["ws:foxglove"][0]
    assert labels["ws:tap:box"][1] == cell_state.STALE  # the box link says joints stale
    assert ("ws:mind", "ws:tap:udp47800") in {(e.source, e.target) for e in graph.edges}
    no_box = cell_state.system_graph(None, None, RIG, now=now)
    assert ("box", "arm mini PC: /api/status unreachable", cell_state.DOWN, 0) in \
        {(n.node_id, n.label, n.state, n.column) for n in no_box.nodes}


COMPOSE = """version: '2.4'
volumes:
  bam-state: {}   # comment
services:
  status:
    build: ./status
    restart: always
    ports:
      - "80:80"
  arm:
    build:
      context: .
    privileged: true
    network_mode: host
    cpu_shares: 262144
    environment:
      - ARM_MODE=off
      - ARM_BELT=step     # in-line comment
  recorder:
    network_mode: host
    environment:
      RECORDER_WORKSTATION_TAP: "192.168.1.65:47801"
"""


def test_compose_services_reads_the_launch_file():
    services = {s.name: s for s in cell_state.compose_services(COMPOSE)}
    assert list(services) == ["status", "arm", "recorder"]
    assert services["status"].settings["ports"] == "80:80"
    assert services["arm"].settings["network_mode"] == "host" and services["arm"].environment == ("ARM_MODE=off", "ARM_BELT=step")
    assert services["recorder"].environment == ("RECORDER_WORKSTATION_TAP=192.168.1.65:47801",)
    text = cell_state.launched_markdown(STATUS, RIG, tuple(services.values()), "repo@abc:release/docker-compose.yml",
                                        discovery(1.0), mind_command="python -m data_recorder.mind_feed")
    assert "| arm | Running | 1 |" in text and "bam-cell #9 (downloaded)" in text
    assert "`arm` environment: `ARM_MODE=off` · `ARM_BELT=step`" in text and "tap **box-joint-state**: 192.168.1.67" in text


def test_tree_events_share_the_attempt_records_clock(tmp_path: Path):
    """tree_events' t_s runs from the loop's start; aligned on the pick plays, each play ends when its attempt record says."""
    folder = tmp_path / BT_FOLDER.name
    folder.mkdir()
    (folder / "tree_events.jsonl").write_text((BT_FOLDER / "tree_events.jsonl").read_text())
    plays = [json.loads(line) for line in (BT_FOLDER / "tree_events.jsonl").read_text().splitlines()]
    finished = [r["t_s"] for r in plays if r.get("kind") == "jtc" and r.get("event") == "finished" and r["name"].startswith("pick")]
    ends = [1_796_500_000.0 + t + 3.0 for t in finished]  # attempt records 3 s of clock offset away
    (folder / "attempts.jsonl").write_text("".join(json.dumps({"cycle": i, "stage_failed": "close", "outcome": "missed",
                                                                "wall_end": end}) + "\n" for i, end in enumerate(ends)))
    observations = mind_feed.folder_observations(folder)
    tree_finish = [o.wall for o in observations if o.source == "tree" and o.record.get("kind") == "jtc"
                   and o.record.get("event") == "finished" and o.record["name"].startswith("pick")]
    assert tree_finish == pytest.approx(ends)


def test_the_light_five_bar_closes_the_loop_like_the_heavy_path():
    """five_bar_hinges (stdlib five_bar core) against bam_cad_descriptions' FullArm + forward_pose, captured once offline
    (docs/five_bar_hinge_oracle.py): same poses close, the passive hinges agree to 0.01 deg."""
    import math

    from data_recorder.five_bar_hinges import passive_hinges

    rows = json.loads((FIXTURES / "five_bar_hinges_oracle.json").read_text())["rows"]
    assert len(rows) > 200 and any(r["q"] is None for r in rows) and any(r["q"] for r in rows)
    for row in rows:
        got = passive_hinges(row["j2"], row["c1"])
        assert (got is None) == (row["q"] is None), row
        for name, value in (got or {}).items():
            assert abs(math.degrees(math.remainder(value - row["q"][name], 2 * math.pi))) < 0.01, (row, name)


# ── 2026-12-08: the tree pin is re-read, per-move tracking error, the look frame, tree rows as coded events ─────────────
#
# Fixtures added (tests/fixtures/mind):
# - pick_loop_full_arm_repick_real_20261208T174137Z: a real bt session of 2026-12-08 (10 cycles, 0 picks). tree_events.jsonl
#   unchanged; attempts.jsonl cut down by reduce_attempts.py (every line kept, no number changed, big sub-objects dropped).
# - pick_loop_full_arm_repick_real_20261208T022133Z/tree_events.jsonl: unchanged; a pick play aborted on a trip, the hold
#   after it refused, and a `wrist_trip_retaken` loop event (an event row with no leaf).

TODAY_FOLDER = FIXTURES / "pick_loop_full_arm_repick_real_20261208T174137Z"
TRIP_FOLDER = FIXTURES / "pick_loop_full_arm_repick_real_20261208T022133Z"
RIG_TOML = Path(__file__).parents[1] / "rigs" / "bam_arm.toml"
JPEG = b"\xff\xd8" + b"look frame bytes" + b"\xff\xd9"


class Captured:
    """An outlet and a stream in one: what the feed would send, kept in order."""

    def __init__(self) -> None:
        self.lanes: list[tuple[str, str]] = []
        self.plain: list[tuple[str, str]] = []  # (level, text) of plain event lines
        self.coded: list[tuple[str, int, str, dict, float]] = []  # (code, level, text, args, wall)
        self.logged: list[tuple[str, float | None]] = []  # (entity, the wall time set before it)
        self._wall: float | None = None

    def lane(self, component: str, state: str, wall: float) -> None:
        self.lanes.append((component, state))

    def note(self, name: str, markdown: str, wall: float) -> None:
        pass

    def event(self, text: str, level: str, wall: float) -> None:
        self.plain.append((level, text))

    def coded_event(self, code: str, text: str, level: int, wall: float, args: dict) -> None:
        self.coded.append((code, level, text, dict(args), wall))

    def set_time(self, _timeline: str, *, timestamp: float) -> None:
        self._wall = timestamp

    def log(self, entity: str, *_: object, static: bool = False, **__: object) -> None:
        self.logged.append((entity, None if static else self._wall))


def tree_description(stack: Path, _root: str = "PickLoopSequential", **_: object) -> dict:
    """A fake robot_bt describe(): the pin's own file (so two pins can describe two trees with no robot_bt here)."""
    return json.loads((stack / "describe.json").read_text())


def make_pin(runtime: Path, number: int, leaves: list[str]) -> Path:
    stack = runtime / f"armhold-next{number}" / "tree_stack"
    (stack / "robot_bt" / "src").mkdir(parents=True)
    children = [{"tag": leaf, "kind": "action", "label": leaf, "name": leaf, "path": f"0/{i}", "children": []}
                for i, leaf in enumerate(leaves)]
    (stack / "describe.json").write_text(json.dumps(
        {"tag": "Sequence", "kind": "control", "label": "PickLoopSequential", "name": "root", "path": "0", "children": children}))
    return stack


def quiet_feed(tmp_path: Path, monkeypatch, **config) -> tuple[mind_feed.MindFeed, Captured]:
    """A real MindFeed with no box, no recorder and nothing on the recorder's UDP door: its tap goes to a port nobody
    listens on and its outlet is swapped for a capture."""
    import socket

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(("127.0.0.1", 0))
        free_port = probe.getsockname()[1]
    monkeypatch.setattr(mind_feed, "describe_tree", tree_description)
    monkeypatch.setattr(mind_feed, "compose_file", lambda *_a, **_k: ("", "test"))
    feed = mind_feed.MindFeed(mind_feed.FeedConfig(
        udp_port=free_port, discovery=tmp_path / "no-discovery.json", urdf=None, control_cycle=tmp_path / "none.jsonl",
        pull_status=tmp_path / "none.json", **config), argv=["true"], status_url="http://127.0.0.1:9/none", send_blueprint=False)
    captured = Captured()
    feed.outlet = feed.mind.outlet = captured
    return feed, captured


# (1) the tree description follows the newest pin


def test_the_feed_reloads_the_tree_when_a_newer_pin_appears(tmp_path: Path, monkeypatch):
    runtime = tmp_path / "runtime"
    make_pin(runtime, 1, ["PlanReady", "DetectGrasps"])
    feed, captured = quiet_feed(tmp_path, monkeypatch, runtime=runtime)
    assert "armhold-next1" in feed.tree_note
    feed.handle_line("F pick_loop_full_arm_repick_real_20261208T174137Z")
    feed.handle_line('T tree {"kind": "event", "fields": {"leaf": "PlanReady", "error": ""}}')
    feed.publish_once()
    assert ("bt.bt.00_PlanReady", "success") in captured.lanes
    assert not any("ChooseGrasp" in component for component, _ in captured.lanes)

    make_pin(runtime, 2, ["PlanReady", "DetectGrasps", "ChooseGrasp"])  # the next pin adds a node
    feed.publish_once()
    assert "armhold-next1" in feed.tree_note  # inside the recheck interval: nothing is re-read
    monkeypatch.setattr(mind_feed, "TREE_RECHECK_S", 0.0)
    feed.handle_line('T tree {"kind": "event", "fields": {"leaf": "ChooseGrasp", "error": ""}}')
    feed.publish_once()
    assert "armhold-next2" in feed.tree_note and "armhold-next1" not in feed.tree_note
    assert ("bt.bt.02_ChooseGrasp", "success") in captured.lanes  # the new node's lane lights


def test_a_newer_pin_that_cannot_be_described_keeps_the_tree_that_works(tmp_path: Path, monkeypatch):
    runtime = tmp_path / "runtime"
    make_pin(runtime, 1, ["PlanReady"])
    feed, _ = quiet_feed(tmp_path, monkeypatch, runtime=runtime)
    monkeypatch.setattr(mind_feed, "TREE_RECHECK_S", 0.0)
    broken = make_pin(runtime, 2, ["PlanReady"])
    (broken / "describe.json").write_text("{half a file")  # a pin still being copied in
    feed.publish_once()
    assert "bt" in feed.trees and "armhold-next1" in feed.tree_note  # still drawing the tree it has
    assert "armhold-next2" in feed.tree_note and "could not be read" in feed.tree_note  # and says the newer one failed
    (broken / "describe.json").write_text((runtime / "armhold-next1/tree_stack/describe.json").read_text())
    feed.publish_once()
    assert "could not be read" not in feed.tree_note and "armhold-next2" in feed.tree_note  # tried again, and took it


def test_a_tree_stack_given_by_hand_is_never_replaced(tmp_path: Path, monkeypatch):
    runtime = tmp_path / "runtime"
    pinned = make_pin(runtime, 1, ["PlanReady"])
    feed, _ = quiet_feed(tmp_path, monkeypatch, runtime=runtime, tree_stack=pinned)
    monkeypatch.setattr(mind_feed, "TREE_RECHECK_S", 0.0)
    make_pin(runtime, 2, ["PlanReady", "DetectGrasps"])
    feed.publish_once()
    assert "armhold-next1" in feed.tree_note and "armhold-next2" not in feed.tree_note


# (2) tracking error per move


def test_tracking_rows_read_each_move_of_a_finished_cycle():
    observations = mind_feed.folder_observations(TODAY_FOLDER)
    rows = [row for o in observations for row in mind_state.tracking_rows(o)]
    first_cycle = {(row.move, row.quantity): row for row in rows if row.cycle == 1}
    assert first_cycle[("park->hover", "max_mm")].value == pytest.approx(10.23232752561942)
    assert first_cycle[("park->hover", "end_mm")].value == pytest.approx(0.2782015824551106)
    assert first_cycle[("park->hover", "j1_deg")].value == pytest.approx(0.4216631464335874)
    assert first_cycle[("lift->park", "max_mm")].value == pytest.approx(6.613966739592461)
    assert ("hover settle.hold", "j1_deg") not in first_cycle  # a hold reports no J1 error: nothing is made up for it
    # each move sits at the moment IT ended (the record's own leg clock), not all at the cycle's end
    record = next(o.record for o in observations if o.record.get("cycle") == 1)
    # (the plant clock is tied to unix time at the cycle's END: wall_end - plant_t_end_s is the same to 0.5 ms in all 10
    # cycles of this session, 1796751777.238; wall_start - plant_t_start_s wanders by seconds)
    assert {round(o.record["wall_end"] - o.record["plant_t_end_s"], 2) for o in observations if "legs" in o.record} == {1796751777.24}
    hover_end = record["wall_end"] - (record["plant_t_end_s"] - record["legs"][0]["t1"])
    # WHY abs: the default tolerance is relative (1e-6 of a unix time is +-1800 s), which passed with every move stamped
    # at the cycle's end; and the order is checked row against row, not against the test's own arithmetic
    hover, lift_park = first_cycle[("park->hover", "max_mm")], first_cycle[("lift->park", "max_mm")]
    assert hover.wall == pytest.approx(hover_end, abs=1e-3)
    assert record["wall_start"] < hover.wall < lift_park.wall <= record["wall_end"]
    assert record["wall_end"] - hover.wall > 1.0  # the hover ended seconds before the cycle did
    looks = [row for row in rows if row.move == "look" and row.quantity == "j1_deg"]
    assert len(looks) == 13 and looks[0].value == pytest.approx(0.32307795029709113)  # the 13 j1_tracking lines


def test_tracking_rows_skip_what_a_record_does_not_carry():
    def rows(record: dict) -> list:
        return mind_state.tracking_rows(Observation(100.0, "attempts", record))

    assert rows({"event": "empty"}) == [] and rows({"cycle": 1, "outcome": "missed"}) == []
    assert mind_state.tracking_rows(Observation(100.0, "tree", {"kind": "jtc"})) == []
    # a move with no tracking (a refused leg), a non-number and a NaN: skipped, never drawn as 0
    cycle = {"cycle": 3, "moves": {"lift_hold": {"kind": "no hold"}, "hover->park (refused)": {"tracking": None},
                                   "descend": {"tracking": {"name": "hover->grasp (slow)", "max_mm": "?", "end_mm": float("nan")}},
                                   "lift": {"tracking": {"name": "grasp->lift (slow)", "max_mm": 3.5}}}}
    assert [(row.move, row.quantity, row.value, row.wall) for row in rows(cycle)] == [("grasp->lift (slow)", "max_mm", 3.5, 100.0)]
    assert rows({"event": "j1_tracking", "stage": "look", "error_deg": None}) == []


def test_tracking_rows_are_drawn_as_series_at_their_own_time():
    observations = mind_feed.folder_observations(TODAY_FOLDER)
    rows = [row for o in observations for row in mind_state.tracking_rows(o)]
    stream = Captured()
    mind_feed.draw_tracking(stream, rows)
    timed = {entity: wall for entity, wall in stream.logged if wall is not None}
    assert "/tracking_errors/max_mm/park-_hover/real" in timed and "/tracking_errors/end_mm/lift-_park/real" in timed
    assert "/tracking_errors/j1_deg/look/real" in timed
    assert all(entity.startswith("/tracking_errors/") for entity, _ in stream.logged)
    last_hover = max(row.wall for row in rows if row.move == "park->hover" and row.quantity == "max_mm")
    assert timed["/tracking_errors/max_mm/park-_hover/real"] == pytest.approx(last_hover)


def test_describe_has_a_sentence_for_j1_tracking_and_for_an_event_with_no_leaf():
    observations = mind_feed.folder_observations(TODAY_FOLDER)
    tracking = next(o for o in observations if o.record.get("event") == "j1_tracking")
    assert mind_state.describe(tracking) == ("INFO", "J1 at the look: 0.32° off where it is held")
    refused = Observation(0.0, "attempts", {"event": "j1_tracking", "stage": "look", "error_deg": 3.4, "why": "J1 is 3.4 deg off"})
    assert mind_state.describe(refused) == ("WARN", "J1 at the look: 3.40° off where it is held: J1 is 3.4 deg off")
    retaken = next(o for o in mind_feed.folder_observations(TRIP_FOLDER) if o.record.get("state") == "wrist_trip_retaken")
    level, text = mind_state.describe(retaken)
    assert "None" not in text and "wrist trip retaken" in text and "wrist_tracking" in text  # was "tree: None done"
    undescribed = [o.record.get("event") for o in observations if mind_state.describe(o) is None]
    assert undescribed == []  # every line of this real session reads as a sentence


# (3) the overhead camera's look frame


def test_the_remote_loop_names_each_new_look_frame(tmp_path: Path):
    runs = tmp_path / "runs"
    folder = runs / "pick_loop_full_arm_repick_real_20261208T110000Z"
    (folder / "looks").mkdir(parents=True)
    (folder / "looks" / "look_0001.jpg").write_bytes(JPEG)
    (folder / "looks" / "look_0001.json").write_text("{}")
    script = mind_feed.remote_loop(str(runs), str(tmp_path / "no_joints.json"), str(tmp_path / "no_homed.json"), joints_hz=10.0)
    process = subprocess.Popen(["bash", "-c", script], stdout=subprocess.PIPE, text=True)
    try:
        time.sleep(0.8)
        (folder / "looks" / "look_0002.jpg").write_bytes(JPEG)
        time.sleep(1.6)
    finally:
        process.terminate()
        output, _ = process.communicate(timeout=5)
    assert [line for line in output.splitlines() if line.startswith("L ")] == ["L look_0001.jpg", "L look_0002.jpg"]


def look_feed(tmp_path: Path, monkeypatch, fetch) -> mind_feed.MindFeed:
    runtime = tmp_path / "runtime"
    make_pin(runtime, 1, ["PlanReady"])
    feed, _ = quiet_feed(tmp_path, monkeypatch, runtime=runtime, look_file=tmp_path / "cameras" / "overhead_d435.jpg")
    feed.fetch_look = fetch
    return feed


def test_a_new_look_frame_lands_in_the_recorders_camera_file(tmp_path: Path, monkeypatch):
    asked: list[tuple[str, str]] = []

    def fetch(folder: str, name: str) -> tuple[bytes, float | None]:
        asked.append((folder, name))
        return JPEG, time.time() - 2.0  # written on the box two seconds ago

    feed = look_feed(tmp_path, monkeypatch, fetch)
    replaced: list[tuple[str, str]] = []
    real_replace = mind_feed.os.replace
    monkeypatch.setattr(mind_feed.os, "replace", lambda a, b: (replaced.append((str(a), str(b))), real_replace(a, b))[1])
    feed.handle_line("F pick_loop_full_arm_repick_real_20261208T174137Z")
    feed.handle_line(f"K {time.time()}")  # the box's clock: the same as ours here
    feed.handle_line("L look_0003.jpg")
    assert feed.deliver_look() is True
    target = tmp_path / "cameras" / "overhead_d435.jpg"
    assert target.read_bytes() == JPEG and asked == [("pick_loop_full_arm_repick_real_20261208T174137Z", "look_0003.jpg")]
    # written beside the target and renamed over it: the recorder's tap never reads half a frame
    assert len(replaced) == 1 and replaced[0][1] == str(target) and Path(replaced[0][0]).parent == target.parent
    assert sorted(p.name for p in target.parent.iterdir()) == ["overhead_d435.jpg"]
    assert time.time() - target.stat().st_mtime == pytest.approx(2.0, abs=1.0)  # stamped when the picture was taken
    # the tap that data-recorder.service already runs reads it as a frame
    from data_recorder.taps import JpegFileTap

    class Images:
        def __init__(self) -> None:
            self.images: list[tuple[str, bytes]] = []

        def at(self, **_):
            import contextlib
            return contextlib.nullcontext()

        def image(self, camera: str, data: bytes) -> None:
            self.images.append((camera, data))

    images = Images()
    assert JpegFileTap(target, "overhead_d435", images).poll_once() == 1 and images.images == [("overhead_d435", JPEG)]
    # the same frame named again (the tail reconnected) is not sent twice
    feed.handle_line("L look_0003.jpg")
    assert feed.deliver_look() is False and len(asked) == 1


def test_a_look_frame_that_is_old_torn_or_refused_is_never_shown_as_live(tmp_path: Path, monkeypatch):
    import urllib.error

    answers: list = []
    feed = look_feed(tmp_path, monkeypatch, lambda folder, name: answers.pop(0)())
    target = tmp_path / "cameras" / "overhead_d435.jpg"
    feed.handle_line("F pick_loop_full_arm_repick_real_20261208T174137Z")
    feed.handle_line(f"K {time.time()}")

    answers.append(lambda: (JPEG, time.time() - 3 * 3600.0))  # the last look of a session that ended hours ago
    feed.handle_line("L look_0001.jpg")
    assert feed.deliver_look() is False and not target.exists()
    assert "look_0001.jpg" in feed.state.look_note and "3.0 h old" in feed.state.look_note

    answers.append(lambda: (JPEG[:-2], time.time()))  # read while the box was still writing it
    feed.handle_line("L look_0002.jpg")
    assert feed.deliver_look() is False and not target.exists() and "not a whole JPEG" in feed.state.look_note

    def refused():
        raise urllib.error.HTTPError("http://box:8077/files/runs/x/looks/look_0003.jpg", 404, "Not Found", None, None)

    answers.append(refused)
    feed.handle_line("L look_0003.jpg")
    assert feed.deliver_look() is False and not target.exists()
    assert "HTTP 404" in feed.state.look_note and "look_0003.jpg" in feed.state.look_note
    assert "a file it does not serve" in feed.state.look_note
    # WHY no second ask straight away: each refused GET bumps the box server's `refused` counter
    feed.handle_line("L look_0004.jpg")
    assert feed.deliver_look() is False and answers == []  # the fetcher was not called again
    assert feed.state.stats["looks_written"] == 0


def test_a_look_fetch_error_that_is_not_404_says_its_own_code_and_reason(tmp_path: Path, monkeypatch):
    import urllib.error

    def broken(folder, name):
        raise urllib.error.HTTPError("http://box:8077/files/runs/x/looks/look_0001.jpg", 503, "Service Unavailable", None, None)

    feed = look_feed(tmp_path, monkeypatch, broken)
    feed.handle_line("F pick_loop_full_arm_repick_real_20261208T174137Z")
    feed.handle_line(f"K {time.time()}")
    feed.handle_line("L look_0001.jpg")
    assert feed.deliver_look() is False
    note = feed.state.look_note
    assert "HTTP 503 Service Unavailable" in note and "look_0001.jpg" in note
    assert "does not serve" not in note  # only a 404 means the file is not served


def test_no_look_file_configured_means_no_fetch(tmp_path: Path, monkeypatch):
    runtime = tmp_path / "runtime"
    make_pin(runtime, 1, ["PlanReady"])
    feed, _ = quiet_feed(tmp_path, monkeypatch, runtime=runtime)
    feed.fetch_look = lambda *_: pytest.fail("fetched with nowhere to put it")
    feed.handle_line("F pick_loop_full_arm_repick_real_20261208T174137Z")
    feed.handle_line("L look_0001.jpg")
    assert feed.deliver_look() is False


def test_the_look_file_and_the_box_file_server_come_from_the_rig():
    config = mind_feed.config_from_rig(RIG_TOML)
    assert config.look_file == Path("/run/user/1000/data-recorder/cameras/overhead_d435.jpg")
    assert mind_feed.look_url(config, "pick_loop_x_real_20261208T174137Z", "look_0003.jpg") == \
        f"http://{config.host}:8077/files/runs/pick_loop_x_real_20261208T174137Z/looks/look_0003.jpg"
    for folder, name in (("../etc", "look_0001.jpg"), ("pick_loop_x", "passwd"), ("pick_loop_x", "look_1.jpg; rm -rf x")):
        with pytest.raises(ValueError):
            mind_feed.look_url(config, folder, name)


def test_the_ssh_way_to_a_look_frame_only_reads(tmp_path: Path):
    """--looks-over-ssh (for a box whose file server does not serve looks/): one `cat` at the tail's priority, nothing else."""
    config = mind_feed.FeedConfig(host="box", ssh_key=None)
    argv = mind_feed.ssh_look_argv(config, "pick_loop_x_real_20261208T174137Z", "look_0003.jpg")
    assert argv[0] == "ssh" and argv[-2] == "root@box"
    from data_recorder.box_pull import BOX_RUNS  # the host path of the arm container's run folders

    assert argv[-1] == f"exec nice -n 19 ionice -c3 cat {BOX_RUNS}/pick_loop_x_real_20261208T174137Z/looks/look_0003.jpg"
    with pytest.raises(ValueError):
        mind_feed.ssh_look_argv(config, "pick_loop_x", "look_1.jpg; reboot")
    frame = tmp_path / "look_0003.jpg"
    frame.write_bytes(JPEG)
    assert mind_feed.ssh_look(["cat", str(frame)]) == (JPEG, None)  # no clock comes with it
    with pytest.raises(OSError):
        mind_feed.ssh_look(["cat", str(tmp_path / "missing.jpg")])


# (4) the tree's rows as coded events


def tree_fixture(bt_tree, folder: Path) -> list[tuple[Observation, list]]:
    steps = mind_state.TreeSteps(bt_tree)
    return [(o, steps.events(o)) for o in mind_feed.folder_observations(folder)]


def test_tree_rows_become_step_events(bt_tree):
    import logging

    events = [event for _, coded in tree_fixture(bt_tree, TODAY_FOLDER) for event in coded]
    codes = [code for code, *_ in events]
    assert codes.count("pick.step.entered") == 21  # one per controller play that started: 10 ready, 10 pick, 1 place
    left = [(args["step"], args["result"]) for code, _, _, args in events if code == "pick.step.left"]
    assert left.count(("ExecuteGraspMotion", "ok")) == 10
    # 9 ready plays on the pick path and the one after the loop said stop, which is WindDown's (derive_bt's rule)
    assert left.count(("GoToReady", "ok")) == 9 and left.count(("WindDown", "ok")) == 1
    # the place play: the tree description names no node for it, so the event keeps the play's name and invents no step
    assert [args["play"].split("-")[0] for code, _, _, args in events if code == "pick.step.left" and args["step"] == ""] == ["place"]
    assert left.count(("DetectGrasps", "ok")) == 13 and left.count(("ChooseGrasp", "ok")) == 13  # each leaf call that returned
    decisions = [(level, args) for code, level, _, args in events if code == "pick.decision"]
    assert len(decisions) == 21 and all(args["result"] in ("fail", "pending", "success") for _, args in decisions)
    assert all(level == (logging.WARNING if args["result"] == "fail" else logging.INFO) for level, args in decisions)
    # the loop says stop, winds down (the last decisions, a ready play), then says finished
    assert codes.count("pick.loop.stop") == 1 and codes[-1] == "pick.loop.finished"
    assert codes.index("pick.loop.stop") < len(codes) - 1
    # where in the tree: every step names its node; only a failure carries the node's full path (it is ~250 characters)
    assert all(args.get("node") for code, _, _, args in events if code.startswith("pick.step.") and args["step"])
    assert all(("node_path" in args) == (args.get("result") == "fail") for _, _, _, args in events)
    assert max(len(text) + sum(len(str(k)) + len(str(v)) + 2 for k, v in args.items()) for code, _, text, args in events
               if code.startswith("pick.step.") and args.get("result") != "fail") < 160  # an ordinary step stays one short line


def test_a_failed_play_is_one_warning_event_that_names_its_node(bt_tree):
    import logging

    rows = tree_fixture(bt_tree, TRIP_FOLDER)
    aborted = next(coded for o, coded in rows if o.record.get("event") == "aborted")
    assert len(aborted) == 1
    code, level, text, args = aborted[0]
    assert (code, level) == ("pick.step.left", logging.WARNING)
    assert args["step"] == "ExecuteGraspMotion" and args["result"] == "fail" and args["play"] == "pick-33553"
    assert args["node"] == "ExecuteGraspMotion" and args["kind"] == "subtree" and args["detail"] == "trip"
    assert "pick-33553" in text and "aborted" in text and "trip" in text
    refused = next(coded for o, coded in rows if o.record.get("event") == "refused")
    code, level, text, args = refused[0]
    # a play the tree description has no node for: said as the box said it, no node invented for it
    assert (code, level, args["result"], args["play"]) == ("pick.step.left", logging.WARNING, "fail", "hold-47392")
    assert args["step"] == "" and "node" not in args and "not_admitted" in args["detail"]
    retaken = next(coded for o, coded in rows if o.record.get("state") == "wrist_trip_retaken")
    assert [(code, level) for code, level, *_ in retaken] == [("pick.loop.event", logging.WARNING)]
    assert retaken[0][3]["state"] == "wrist_trip_retaken" and retaken[0][3]["reason"] == "wrist_tracking"


def test_no_tree_event_can_fire_a_dump_but_the_stock_failure_code_would(bt_tree):
    """The trigger rules of the real rig, read from its TOML: nothing the feed sends for a tree row matches one, while the
    stock `bt.node_failure` for the very same failed node does (so this check can fail)."""
    import tomllib

    from data_recorder import triggers

    rules = triggers.rules_from_tables(tomllib.loads(RIG_TOML.read_text())["trigger"], str(RIG_TOML))
    sent = [event for folder in (TODAY_FOLDER, TRIP_FOLDER) for _, coded in tree_fixture(bt_tree, folder) for event in coded]
    assert len(sent) > 150
    assert [(code, level) for code, level, _, _ in sent if triggers.first_match(rules, code, level) is not None] == []
    failed = [args for code, _, _, args in sent if args.get("result") == "fail" and "node" in args]
    assert len(failed) > 20
    stock = triggers.bt_row_event({"type": "tick", "node": failed[0]["node"], "path": failed[0]["node_path"],
                                   "kind": failed[0]["kind"], "status": "FAILURE"})
    assert stock is not None and triggers.first_match(rules, stock[0], stock[1]).name == "bt node failure"


def test_a_line_is_published_once_as_its_coded_event_or_else_as_a_plain_line(bt_tree):
    out = Captured()
    steps = mind_state.TreeSteps(bt_tree)
    for observation in mind_feed.folder_observations(TODAY_FOLDER):
        mind_feed.publish_line(out, out, observation, steps, run=TODAY_FOLDER.name)
    assert len(out.coded) == 131  # every tree row of the session, once
    assert all(args["run"] == TODAY_FOLDER.name for _, _, _, args, _ in out.coded)
    assert len(out.plain) == 31 and all(text.startswith("mind: ") for _, text in out.plain)  # the attempts lines
    assert not any("tree:" in text for _, text in out.plain)  # a tree row is never sent twice
    assert sum(1 for entity, _ in out.logged if entity == "/mind/log") == 162  # the Mind tab's own log shows every line
    assert any(entity.startswith("/tracking_errors/max_mm/") for entity, _ in out.logged)
    # history (lines that were already on the box when the feed joined): shown, never re-sent as coded events
    out = Captured()
    steps = mind_state.TreeSteps(bt_tree)
    for observation in mind_feed.folder_observations(TODAY_FOLDER)[:20]:
        mind_feed.publish_line(out, out, observation, steps, run=TODAY_FOLDER.name, coded=False)
    assert out.coded == [] and len(out.plain) == 20


def test_coded_events_leave_through_the_recorders_own_tap(bt_tree):
    """One datagram per event on wire data-recorder-tap/1, with its code, level, args and the row's own time."""
    import socket

    from data_recorder import triggers

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as door:
        door.bind(("127.0.0.1", 0))
        door.settimeout(2.0)
        outlet = mind_feed.TapOutlet(door.getsockname()[1])
        observation, coded = next((o, c) for o, c in tree_fixture(bt_tree, TRIP_FOLDER) if o.record.get("event") == "aborted")
        mind_feed.publish_line(outlet, None, observation, _Fixed(coded), run=TRIP_FOLDER.name)
        message = json.loads(door.recvfrom(65535)[0])
        door.settimeout(0.2)
        with pytest.raises(TimeoutError):
            door.recvfrom(65535)  # one row, one datagram
    assert message["stream"] == "event" and message["code"] == "pick.step.left" and message["level"] == "WARN"
    assert message["source"] == "mind_feed" and message["wall"] == pytest.approx(observation.wall)
    assert message["args"]["result"] == "fail" and message["args"]["run"] == TRIP_FOLDER.name
    event = triggers.event_of_wire(message)
    assert event is not None and "[pick.step.left]" in event.describe()


class _Fixed:
    def __init__(self, coded: list) -> None:
        self.coded = coded

    def events(self, _observation: Observation) -> list:
        return self.coded


def test_lines_already_on_the_box_when_the_feed_joins_are_history(tmp_path: Path, monkeypatch):
    runtime = tmp_path / "runtime"
    make_pin(runtime, 1, ["PlanReady", "DetectGrasps"])
    feed, captured = quiet_feed(tmp_path, monkeypatch, runtime=runtime)
    row = 'T tree {"kind": "event", "fields": {"leaf": "%s", "error": ""}}'
    feed.handle_line(f"V {mind_feed.PROTOCOL} 1 0.0")
    feed.handle_line("F pick_loop_full_arm_repick_real_20261208T174137Z")
    feed.handle_line(row % "PlanReady")  # written before the feed started: the box prints it in the same burst as F
    feed.handle_line("K 1796751801.0")
    feed.handle_line(row % "DetectGrasps")  # written while the feed watches
    feed.publish_once()
    assert [(code, args["step"]) for code, _, _, args, _ in captured.coded] == [("pick.step.left", "DetectGrasps")]
    assert any("1 earlier line" in text for _, text in captured.plain)  # and it says what it did not re-send
    # the tail reconnects and prints the folder again from its start: nothing is sent a second time
    feed.handle_line(f"V {mind_feed.PROTOCOL} 2 0.0")
    feed.handle_line("F pick_loop_full_arm_repick_real_20261208T174137Z")
    feed.handle_line(row % "PlanReady")
    feed.publish_once()  # mid-burst: fewer lines than were already sent
    feed.handle_line(row % "DetectGrasps")
    feed.handle_line("K 1796751802.0")
    feed.handle_line(row % "PlanReady")  # a new row after the reconnect
    feed.publish_once()
    assert [args["step"] for _, _, _, args, _ in captured.coded] == ["DetectGrasps", "PlanReady"]


def test_replay_writes_tracking_look_frames_and_step_events_to_a_file_only(tmp_path: Path, bt_tree, monkeypatch):
    import shutil

    monkeypatch.setattr(mind_feed, "load_trees", lambda *_a, **_k: ({"v1": mind_state.V1_TREE, "bt": bt_tree}, "fixture"))
    monkeypatch.setattr(mind_feed, "TapOutlet", lambda *_a, **_k: pytest.fail("a replay must never open the live tap"))
    folder = tmp_path / TODAY_FOLDER.name
    shutil.copytree(TODAY_FOLDER, folder)
    (folder / "looks").mkdir()
    (folder / "looks" / "look_0001.jpg").write_bytes(JPEG)
    out = mind_feed.replay(folder, tmp_path / "today.rrd")
    from data_recorder.viewer import rerun_binary

    printed = subprocess.run([rerun_binary(), "rrd", "print", str(out)], capture_output=True, text=True).stdout
    for entity in ("/tracking_errors/max_mm/park-_hover/real", "/tracking_errors/end_mm/lift-_park/real",
                   "/tracking_errors/j1_deg/look/real", "/devices/overhead_d435/image/real", "/events/real", "/mind/log"):
        assert entity in printed, entity
