"""The arm's "mind": which step of its pick program it is in, derived from what its run folder says. Pure functions only.

    tree = tree_from_description(robot_bt_describe_dict)        # the real PickLoopSequential, big subtrees collapsed
    snapshot = derive_bt(tree, observations)                     # tree_events.jsonl lines  -> node statuses + "now"
    snapshot = derive_v1(observations)                           # attempts.jsonl -> the v1 cycle as a tree
    card = now_card(snapshot, now_wall=time.time(), feed_age_s=0.4)
    rows = tracking_rows(observation)                            # a finished cycle's per-move tracking error (mm, deg)
    events = TreeSteps(tree).events(observation)                 # a tree_events.jsonl line -> coded step events

Two programs run on the box (`arm.program` in its /api/status):

- **v1** (`repick_loop`, what runs on 2026-12-07): no behaviour tree. Its cycle is a fixed sequence (plan a seed -> hand over
  -> look -> choose a grasp -> hover -> descend -> close -> lift -> drop -> session end), so it is drawn as that small tree
  (`V1_TREE`) and fed from `attempts.jsonl` alone (one `empty` line per look that found nothing it
  may pick, with the refusal; one attempt record per cycle, written when the cycle ends, naming the stage that failed).
- **bt** (`PickLoopSequential` on robot_bt's python engine): `tree_events.jsonl` names each leaf call as it finishes
  (`DetectGrasps`, `ChooseGrasp`, ...) and each controller play (`jtc` activated/finished, `ready-*` / `pick-*`). The box pin
  keeps no per-node status rows, so a leaf's ancestors are RUNNING while it reports, and every node after it in tree order
  that is not its ancestor is IDLE again (a Sequence that restarts has not ticked its later children yet).

WHY pure: the status derivation is the part that can be wrong in a way nobody sees (a node shown green that never ran); here it
is replayed over real run folders in tests/test_mind_feed.py. The shell (mind_feed.py) only reads lines and publishes.
"""

from __future__ import annotations

import logging
import math
import re
from collections.abc import Collection, Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any

from data_recorder.triggers import bt_row_event  # WHY here: a pure adapter (stdlib only), it lives with the rules that read it

IDLE, RUNNING, SUCCESS, FAILURE = "idle", "running", "success", "failure"
STATUSES = (IDLE, RUNNING, SUCCESS, FAILURE)
# WHY robot_bt's colours (rerun_view.STATUS_COLOURS): grey idle, blue working, green done, red only for a real failure; the
# same tree looks the same in robot_bt's offline replay and here.
STATUS_COLOURS = {IDLE: (150, 150, 150, 255), RUNNING: (66, 133, 244, 255), SUCCESS: (52, 168, 83, 255),
                  FAILURE: (219, 68, 55, 255)}
# The subtrees of PickLoopSequential drawn open: where the leaf events land. ExecuteGraspMotion (70 nodes of reaction table),
# Recover and WindDown stay one node each - they are reported by controller plays, not leaf calls.
EXPANDED_SUBTREES = ("GetGrasp", "PlanGraspMotion")
# The leaf calls tree_loop.py wires (its `functions` dict: detect, rank, build_waypoints, ...): the only leaves that report.
BT_EVENT_LEAVES = ("PlanReady", "DetectGrasps", "ChooseGrasp", "BuildWaypoints", "GenerateJointTrajectory", "ViewClearTime",
                   "PlanContingencies", "Clear", "PlanPlace")
# a controller play's name -> the subtree that plays it
BT_PLAY_SUBTREES = {"ready": "GoToReady", "pick": "ExecuteGraspMotion", "attempt": "ExecuteGraspMotion"}
# the parts of the tree that only run off the pick path: an event matches them only once the loop is stopping / recovering
BT_OFF_PATH = ("Recover", "WindDown")


# ── the tree ─────────────────────────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class TreeNode:
    """One node as drawn. `node_id` is unique (robot_bt's path); `hidden` are the action tags below a collapsed subtree."""

    node_id: str
    label: str
    kind: str  # control | decorator | action | condition | subtree | step
    tag: str = ""
    children: tuple[TreeNode, ...] = ()
    hidden: frozenset[str] = frozenset()

    def walk(self) -> Iterator[TreeNode]:
        """Depth first, parents before children (tree order: the order a Sequence ticks them)."""
        yield self
        for child in self.children:
            yield from child.walk()

    def names(self) -> frozenset[str]:
        """What an event may call this node: its tag and label, plus the action tags hidden below it."""
        return frozenset({self.tag, self.label}) | self.hidden


def _actions_below(description: Mapping[str, Any]) -> set[str]:
    """The action tags and subtree names below a node: what a collapsed subtree answers to."""
    found: set[str] = set()
    for child in description.get("children") or ():
        if child.get("kind") == "action":
            found.add(str(child.get("tag")))
        elif child.get("kind") == "subtree":
            found.add(str(child.get("label") or child.get("tag")))
        found |= _actions_below(child)
    return found


def tree_from_description(description: Mapping[str, Any], expand: Collection[str] = EXPANDED_SUBTREES) -> TreeNode:
    """robot_bt's `TreeBuilder(...).build(root).describe()` dict -> TreeNode, with every SubTree collapsed into one node except
    the ones named in `expand` (and only at the top level: a subtree inside an expanded one stays collapsed).

    WHY collapse: PickLoopSequential expands to 511 nodes; a top-level picture of "where is it now" needs ~80."""

    def convert(node: Mapping[str, Any], subtree_depth: int) -> TreeNode:
        kind, tag = str(node.get("kind")), str(node.get("tag"))
        label = str(node.get("label") or node.get("name") or tag)
        children = node.get("children") or ()
        if kind == "subtree":
            if subtree_depth >= 1 or label not in expand:
                return TreeNode(str(node["path"]), label, kind, tag, (), frozenset(_actions_below(node)))
            subtree_depth += 1
        return TreeNode(str(node["path"]), label, kind, tag, tuple(convert(child, subtree_depth) for child in children))

    return convert(description, 0)


def _step(code: str, label: str, *children: TreeNode, kind: str = "step") -> TreeNode:
    return TreeNode(code, label, kind, code, tuple(children))


# The v1 cycle (repick_loop) as a tree: code ids are what this module and the lanes call them, labels are plain words.
V1_TREE = _step("session", "pick session (v1 repick loop)",
                _step("cycle", "pick cycle (repeats)",
                      _step("look", "look (overhead camera)"),
                      _step("choose", "choose a grasp"),
                      _step("hover", "hover over it"),
                      _step("descend", "descend"),
                      _step("close", "close the claw"),
                      _step("lift", "lift"),
                      _step("drop", "drop / put back"),
                      kind="control"),
                kind="control")
# WHY no plan / hand-over / session-end steps: only the arm heartbeat's phase text reports those, and the tree is decided by the
# program's own records alone (derive_v1's WHY); the heartbeat phase stays visible on its own lane (box_tap's arm_phase).
V1_STAGES = ("hover", "descend", "close", "lift", "drop")  # an attempt's motion, in order
V1_STAGE_FAILED = {"hover": "hover", "descend": "descend", "close": "close", "first grasp": "close", "lift": "lift",
                   "drop": "drop", "place": "drop"}


def plain_words(code: str) -> str:
    """`DetectGrasps` -> "detect grasps", `hand_over` -> "hand over" (a label for a code id)."""
    spaced = re.sub(r"(?<=[a-z0-9])(?=[A-Z])", " ", code).replace("_", " ")
    return spaced[:1].lower() + spaced[1:].lower() if spaced else spaced


def lane_nodes(tree: TreeNode) -> list[tuple[str, TreeNode]]:
    """(lane name, node) for the nodes that get a status lane, in tree order, numbered so a lane list sorts like the tree.

    v1: every step. bt: the subtrees and the actions that report (BT_EVENT_LEAVES) - controls, decorators and conditions are
    structure, never reported, so a lane for them would only ever say idle (a dead view)."""
    picked = []
    for node in tree.walk():
        if node.kind == "step" or node.kind == "subtree" or (node.kind == "action" and node.tag in BT_EVENT_LEAVES):
            picked.append(node)
    return [(f"{index:02d}_{_lane_part(node)}", node) for index, node in enumerate(picked)]


def _lane_part(node: TreeNode) -> str:
    return re.sub(r"[^A-Za-z0-9_]+", "_", node.label if node.kind != "step" else node.tag)


def tree_edges(tree: TreeNode) -> list[tuple[str, str]]:
    return [(node.node_id, child.node_id) for node in tree.walk() for child in node.children]


def tree_layout(tree: TreeNode, depth_gap: float = 175.0, row_gap: float = 30.0) -> dict[str, tuple[float, float]]:
    """robot_bt.rerun_view.tree_layout's rule (depth across, each leaf the next row, a parent centred on its children) on a
    TreeNode. WHY sideways: leaf names are long and leaves outnumber levels (robot_bt's WHY)."""
    positions: dict[str, tuple[float, float]] = {}
    row = [0]

    def place(node: TreeNode, depth: int) -> float:
        if not node.children:
            y = row[0] * row_gap
            row[0] += 1
        else:
            ys = [place(child, depth + 1) for child in node.children]
            y = (ys[0] + ys[-1]) / 2
        positions[node.node_id] = (depth * depth_gap, y)
        return y

    place(tree, 0)
    return positions


class _Index:
    """Tree order and parents, for marking statuses."""

    def __init__(self, tree: TreeNode) -> None:
        self.tree = tree
        self.order: list[TreeNode] = list(tree.walk())
        self.position = {node.node_id: index for index, node in enumerate(self.order)}
        self.parent: dict[str, str] = {}
        for node in self.order:
            for child in node.children:
                self.parent[child.node_id] = node.node_id
        self.by_id = {node.node_id: node for node in self.order}

    def ancestors(self, node_id: str) -> list[str]:
        out = []
        while node_id in self.parent:
            node_id = self.parent[node_id]
            out.append(node_id)
        return out

    def under(self, node_id: str, labels: Collection[str]) -> bool:
        return any(self.by_id[a].label in labels for a in [node_id, *self.ancestors(node_id)])

    def mark(self, statuses: dict[str, str], node_id: str, status: str) -> None:
        """`node_id` takes `status`; its ancestors are running; an earlier node still running that is not its ancestor has
        finished (the tree moved past it); every later node that is not its ancestor is idle again."""
        ancestors = set(self.ancestors(node_id))
        for node in self.order[:self.position[node_id]]:
            if node.node_id not in ancestors and statuses.get(node.node_id) == RUNNING:
                statuses[node.node_id] = SUCCESS
        for node in self.order[self.position[node_id] + 1:]:
            statuses[node.node_id] = IDLE  # later in tree order is never an ancestor
        for ancestor in ancestors:
            statuses[ancestor] = RUNNING
        statuses[node_id] = status

    def next_after(self, node_id: str, lanes: Collection[str]) -> TreeNode | None:
        """The next lane node in tree order after `node_id` that is not below it (what the tree ticks next on success)."""
        below = {n.node_id for n in self.by_id[node_id].walk()}
        for node in self.order[self.position[node_id] + 1:]:
            if node.node_id in lanes and node.node_id not in below:
                return node
        return None


# ── observations and snapshots ───────────────────────────────────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Observation:
    """One line the box wrote: `source` "attempts" | "tree" | "phase", its parsed `record`, and when it happened (unix s)."""

    wall: float
    source: str
    record: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class MindSnapshot:
    program: str  # "v1" | "bt"
    tree: TreeNode
    statuses: Mapping[str, str]
    now_id: str | None = None  # the node the program last reported
    now_running: bool = False  # True: in it now; False: it ended and the next step has not reported yet
    next_id: str | None = None  # bt: what the tree ticks next after a finished leaf
    since_wall: float | None = None  # when `now_id` was reported
    session: str = ""
    cycle: int = 0
    reason: str = ""  # the newest refusal or failure, in plain words with its code in brackets

    def label(self, node_id: str | None) -> str:
        if node_id is None:
            return ""
        for node in self.tree.walk():
            if node.node_id == node_id:
                return node.label
        return node_id


def _empty_statuses(tree: TreeNode) -> dict[str, str]:
    return {node.node_id: IDLE for node in tree.walk()}


SESSION = re.compile(r"^session (?P<n>\d+): (?P<rest>.*)$")
RC = re.compile(r"^rc (?P<rc>-?\d+)")


def derive_v1(observations: Iterable[Observation], *, session: str = "") -> MindSnapshot:
    """The v1 cycle's node statuses from the run folder's attempts.jsonl lines alone, in time order (the module doc's rules).
    WHY the program's own records only (Zach: the behaviour tree is the one place that says what the robot is doing): the
    arm heartbeat's phase text is another writer's prose; it is shown beside the tree (the arm_phase lane), never decides it.
    Anything else passed in (a "phase" observation) is ignored."""
    tree = V1_TREE
    index = _Index(tree)
    statuses = _empty_statuses(tree)
    now_id: str | None = None
    running = False
    since: float | None = None
    cycle, reason = 0, ""

    def mark(node: str, status: str, wall: float) -> None:
        nonlocal now_id, running, since
        index.mark(statuses, node, status)
        now_id, running, since = node, status == RUNNING, wall

    for observation in sorted(observations, key=lambda o: o.wall):
        record, wall = observation.record, observation.wall
        if observation.source != "attempts":
            continue
        event = record.get("event")
        if event == "j1_tracking" and record.get("stage") == "look":
            cycle += 1
            mark("look", RUNNING, wall)
        elif event == "empty":
            index.mark(statuses, "look", SUCCESS)
            reason = refusal_in_words(str(record.get("refused") or record.get("bucket_detail") or "nothing found"))
            mark("choose", FAILURE, wall)
        elif event == "trip_recovery":
            reason = f"trip at {record.get('stage') or 'a stage'}, recovered {record.get('recovered')}: " + \
                     _cut(str(record.get("trip") or ""), 160)
        elif event is None and ("outcome" in record or "stage_failed" in record):
            index.mark(statuses, "look", SUCCESS)
            index.mark(statuses, "choose", SUCCESS)
            outcome = str(record.get("outcome") or "")
            failed = V1_STAGE_FAILED.get(str(record.get("stage_failed") or ""))
            if outcome == "success" or failed is None:
                for stage in V1_STAGES:
                    index.mark(statuses, stage, SUCCESS)
                mark("drop", SUCCESS if outcome == "success" else FAILURE, wall)
                reason = "" if outcome == "success" else f"{outcome or 'no outcome'} (cycle {record.get('cycle')})"
            else:
                for stage in V1_STAGES[:V1_STAGES.index(failed)]:
                    index.mark(statuses, stage, SUCCESS)
                mark(failed, FAILURE, wall)
                detail = str(record.get("bucket_detail") or record.get("why") or "")
                reason = f"{outcome} at {index.by_id[failed].label}" + (f": {detail}" if detail else "") + \
                         f" [stage_failed={record.get('stage_failed')}]"
    return MindSnapshot("v1", tree, dict(statuses), now_id, running, None, since, session, cycle, reason)


def _parse_play(name: str) -> str:
    return name.split("-", 1)[0]


def _find_node(index: _Index, lanes: Collection[str], name: str, stopping: bool) -> str | None:
    """The node an event names: the first in tree order that answers to it, on the pick path unless the loop stops."""
    candidates = [n.node_id for n in index.order if name in n.names() and n.node_id in lanes]
    if not candidates:
        return None
    if stopping:
        preferred = [c for c in candidates if index.under(c, ("WindDown",))]
    else:
        preferred = [c for c in candidates if not index.under(c, BT_OFF_PATH)]
    return (preferred or candidates)[0]


def derive_bt(tree: TreeNode, observations: Iterable[Observation], *, session: str = "") -> MindSnapshot:
    """PickLoopSequential's node statuses from tree_events.jsonl lines (the module doc's rules), in time order."""
    index = _Index(tree)
    statuses = _empty_statuses(tree)
    lanes = {node.node_id for _, node in lane_nodes(tree)}
    stopping = False
    now_id: str | None = None
    running = False
    since: float | None = None
    cycle, reason, last_position = 0, "", -1

    def find(name: str) -> str | None:
        return _find_node(index, lanes, name, stopping)

    def mark(node: str, status: str, wall: float) -> None:
        nonlocal now_id, running, since, last_position, cycle
        position = index.position[node]
        if position < last_position and not stopping:
            cycle += 1  # the loop came round: an earlier step reported again
        last_position = position
        index.mark(statuses, node, status)
        now_id, running, since = node, status == RUNNING, wall

    for observation in sorted(observations, key=lambda o: o.wall):
        if observation.source != "tree":
            continue
        record, wall = observation.record, observation.wall
        kind = record.get("kind") or record.get("type")
        if kind == "event":
            fields = record.get("fields") or {}
            node = find(str(fields.get("leaf") or ""))
            if node is None:
                continue
            error = str(fields.get("error") or "")
            if error:
                reason = f"{fields.get('leaf')} failed: {_cut(error, 200)}"
            mark(node, FAILURE if error else SUCCESS, wall)
        elif kind == "jtc":
            node = find(BT_PLAY_SUBTREES.get(_parse_play(str(record.get("name") or "")), ""))
            if node is None:
                continue
            event = str(record.get("event") or "")
            if event == "activated":
                mark(node, RUNNING, wall)
            elif event in ("finished", "done"):
                mark(node, SUCCESS, wall)
            elif event in ("aborted", "refused", "failed"):
                reason = f"{record.get('name')} {event}: {record.get('detail') or ''}".strip()
                mark(node, FAILURE, wall)
        elif kind == "decision":
            if record.get("result") == "fail":
                node = find("ExecuteGraspMotion")
                reason = f"pick {record.get('plan')}: {record.get('grasp') or 'no grasp'} at the {record.get('point')} " \
                         f"(decision {record.get('result')})"
                if node is not None:
                    index.mark(statuses, node, FAILURE)
                    now_id, running, since = node, False, wall
        elif kind == "loop":
            state = str(record.get("state") or "")
            if state == "stop":
                stopping = True
                reason = f"loop stopping: {(record.get('fields') or {}).get('reason') or ''}".strip()
            elif state == "finished":
                picks = (record.get("fields") or {}).get("picks_done")
                statuses[tree.node_id] = SUCCESS if picks else FAILURE
                for node in index.order[1:]:
                    if statuses[node.node_id] == RUNNING:
                        statuses[node.node_id] = SUCCESS
                reason = f"loop finished: {(record.get('fields') or {}).get('reason') or ''}, {picks or 0} picks"
                now_id, running, since = tree.node_id, False, wall
        elif kind == "error":
            reason = f"tree error: {_cut(str(record.get('error') or record.get('fields') or ''), 200)}"
    next_node = index.next_after(now_id, lanes) if now_id is not None and not running and now_id != tree.node_id else None
    return MindSnapshot("bt", tree, dict(statuses), now_id, running, next_node.node_id if next_node else None, since, session,
                        cycle + (1 if last_position >= 0 else 0), reason)


# ── a finished cycle's tracking error, move by move ──────────────────────────────────────────────────────────────────────

# what the box measured -> the unit shown (the code id is the box's own field name, so the series reads back to the record)
TRACKING_QUANTITIES = {"max_mm": "mm", "end_mm": "mm", "j1_deg": "°"}


@dataclass(frozen=True)
class TrackingRow:
    """One number the box reported for one move: how far the arm was from where it was told to be.

    `quantity`: "max_mm" / "end_mm" = the move's `tracking.max_mm` / `.end_mm` (largest error during the move, error when it
    ended; mm, the five-bar's end point: the record's `j4_end_error_mm` is the same number as `tracking.end_mm`); "j1_deg" =
    the pan joint's error in degrees (a move's `j1_end_error_deg`, or a `j1_tracking` line's `error_deg` at the look)."""

    wall: float  # when the move ended (unix s)
    move: str  # the box's own name for the move: "park->hover", "hover->grasp (slow)"; "look" for a j1_tracking line
    quantity: str
    value: float
    cycle: int | None = None


def _finite(value: Any) -> float | None:
    number = _number(value)
    return number if number is not None and math.isfinite(number) else None


def tracking_rows(observation: Observation) -> list[TrackingRow]:
    """The tracking errors one attempts.jsonl line carries (a `j1_tracking` line, or a finished cycle's `moves`); [] for
    every other line. A number the record does not carry (a refused leg has `tracking: null`, a hold has no J1 error) gives
    no row: nothing is drawn as 0.

    WHY each move at its own end: the record arrives once, when the cycle ends, but its `legs` give every move's plant-clock
    window, so the hover's error is plotted at the hover, not ten seconds later with the park's. A move with no leg window
    falls back to the line's own time.
    WHY `wall_end` - `plant_t_end_s` ties the plant clock to unix time, never `wall_start` - `plant_t_start_s`: over the 10
    cycles of session 20261208T174137Z the end pair agrees to 0.5 ms, while the start pair wanders by 0.2 to 7 s
    (`plant_t_start_s` is the look, `wall_start` is taken once the plan is in hand)."""
    record = observation.record
    if observation.source != "attempts":
        return []
    if record.get("event") == "j1_tracking":
        error = _finite(record.get("error_deg"))
        return [] if error is None else [TrackingRow(observation.wall, str(record.get("stage") or "look"), "j1_deg", error)]
    moves = record.get("moves")
    if record.get("event") is not None or not isinstance(moves, Mapping):
        return []
    cycle = record.get("cycle") if isinstance(record.get("cycle"), int) else None
    wall_end, plant_end = _finite(record.get("wall_end")), _finite(record.get("plant_t_end_s"))
    leg_ends: dict[str, list[float]] = {}
    for leg in record.get("legs") or ():
        end = _finite(leg.get("t1")) if isinstance(leg, Mapping) else None
        if end is not None and wall_end is not None and plant_end is not None:
            leg_ends.setdefault(str(leg.get("name")), []).append(wall_end - (plant_end - end))
    rows: list[TrackingRow] = []
    for move in moves.values():
        tracking = move.get("tracking") if isinstance(move, Mapping) else None
        if not isinstance(tracking, Mapping) or not tracking.get("name"):
            continue
        name = str(tracking["name"])
        ends = leg_ends.get(name) or []
        wall = ends.pop(0) if ends else observation.wall  # a name used twice in a cycle: its windows in order
        values = {"max_mm": tracking.get("max_mm"), "end_mm": tracking.get("end_mm"), "j1_deg": move.get("j1_end_error_deg")}
        for quantity, value in values.items():
            number = _finite(value)
            if number is not None:
                rows.append(TrackingRow(wall, name, quantity, number, cycle))
    return rows


# ── the tree's rows as coded events ──────────────────────────────────────────────────────────────────────────────────────

CodedEvent = tuple[str, int, str, dict]  # code, level (a logging number), text, args: data_recorder.triggers' adapters' shape
# WHY the sim loop's codes (pick_loop_agent pick20/coded_events.py): one vocabulary, so `robot-view --find pick.step` reads
# the same on the real arm and in sim.
STEP_ENTERED, STEP_LEFT = "pick.step.entered", "pick.step.left"
DECISION, LOOP_STOP, LOOP_FINISHED, LOOP_EVENT, TREE_ERROR = "pick.decision", "pick.loop.stop", "pick.loop.finished", \
    "pick.loop.event", "pick.tree.error"
PLAY_FAILED = ("aborted", "refused", "failed")


class TreeSteps:
    """tree_events.jsonl lines, in order, as coded events: which step was entered or left, with what result.

        steps = TreeSteps(tree)
        for observation in lines: events = steps.events(observation)

    | the box's row | event | level |
    |---|---|---|
    | a leaf call returned (`kind: event` with `fields.leaf`) | `pick.step.left` (step, result ok / fail, took_s, error) | INFO, WARN on fail |
    | a controller play started (`jtc` activated) | `pick.step.entered` (step = the subtree that plays it, play) | INFO |
    | a play ended (`jtc` finished / aborted / refused / failed) | `pick.step.left` (step, play, result, detail) | INFO, WARN on fail |
    | a grasp check (`decision`) | `pick.decision` (plan, point, grasp, result) | INFO, WARN on fail |
    | a loop event with no leaf (`wrist_trip_retaken`) | `pick.loop.event` (state + the row's own fields) | WARN |
    | `loop` stop / finished | `pick.loop.stop` / `pick.loop.finished` (reason, picks) | INFO |
    | `error` | `pick.tree.error` | WARN |

    A leaf call is reported once, when it returns, so it has no "entered" event: none is invented for it.

    WHY a failed node is `pick.step.left` at WARN and NOT the stock `bt.node_failure` (triggers.bt_row_event, which this
    still runs to name the node: node, node_path, kind): the rig dumps its ring on that code at any level, and on the real
    arm every missed grasp fails ExecuteGraspMotion. Measured over the 52 real sessions of 2026-12-08 (1.76 h of running):
    468 failed-node rows, which under the service's 30 s coalescing would have been 135 ring dumps (77 per hour of running,
    ~145 MB each: the 20 GiB dump ceiling in a day). tests/test_mind_feed.py holds these events to the rig's own rules: none
    may match.
    WHY a class: which node an event names depends on whether the loop is stopping (derive_bt's rule), so rows are read in order."""

    def __init__(self, tree: TreeNode) -> None:
        self._index = _Index(tree)
        self._lanes = {node.node_id for _, node in lane_nodes(tree)}
        self._stopping = False

    def _node(self, name: str) -> TreeNode | None:
        node_id = _find_node(self._index, self._lanes, name, self._stopping)
        return None if node_id is None else self._index.by_id[node_id]

    @staticmethod
    def _where(node: TreeNode | None, failed: bool) -> dict:
        """Where in the tree. A failed node: the stock adapter's own args (node, node_path, kind), from robot_bt's row shape.
        WHY only the node's name otherwise: its path is ~250 characters and the recorder prints an event's args on its line;
        87 of a session's 131 rows are steps that went fine, and their lines must stay readable."""
        if node is None:
            return {}
        if not failed:
            return {"node": node.label}
        stock = bt_row_event({"type": "tick", "node": node.label, "path": node.node_id, "kind": node.kind, "status": "FAILURE"},
                             kinds=(node.kind,))
        return dict(stock[3]) if stock is not None else {"node": node.label}

    def events(self, observation: Observation) -> list[CodedEvent]:
        if observation.source != "tree":
            return []
        record = observation.record
        kind = record.get("kind") or record.get("type")
        said = describe(observation)
        text = said[1] if said is not None else str(kind)
        if kind == "event":
            fields = record.get("fields") or {}
            leaf = str(fields.get("leaf") or "")
            if not leaf:
                args = {"state": str(record.get("state") or "")} | {str(k): _cut(str(v), 300) for k, v in fields.items()}
                return [(LOOP_EVENT, logging.WARNING, text, args)]
            error = str(fields.get("error") or "")
            args = {"step": leaf, "result": "fail" if error else "ok"} | self._where(self._node(leaf), bool(error))
            if _finite(fields.get("took_s")) is not None:
                args["took_s"] = round(float(fields["took_s"]), 3)
            if error:
                args["error"] = _cut(error, 300)
            return [(STEP_LEFT, logging.WARNING if error else logging.INFO, text, args)]
        if kind == "jtc":
            play, event = str(record.get("name") or ""), str(record.get("event") or "")
            node = self._node(BT_PLAY_SUBTREES.get(_parse_play(play), ""))
            failed = event in PLAY_FAILED
            # WHY step "" for a play no node plays (hold-<n>): the box named a play, not a step; the play's name is kept
            args = {"step": node.label if node is not None else "", "play": play} | self._where(node, failed)
            if event == "activated":
                return [(STEP_ENTERED, logging.INFO, text, args)]
            args["result"] = "fail" if failed else "ok" if event in ("finished", "done") else event
            if record.get("detail"):
                args["detail"] = _cut(str(record["detail"]), 300)
            return [(STEP_LEFT, logging.WARNING if failed else logging.INFO, text, args)]
        if kind == "decision":
            failed = record.get("result") == "fail"
            args = {key: str(record.get(key)) for key in ("plan", "point", "grasp", "result")}
            if failed:
                args |= self._where(self._node("ExecuteGraspMotion"), True)
            return [(DECISION, logging.WARNING if failed else logging.INFO, text, args)]
        if kind == "loop":
            state, fields = str(record.get("state") or ""), record.get("fields") or {}
            if state == "stop":
                self._stopping = True
            args = {"state": state} | {str(k): _cut(str(v), 300) for k, v in fields.items()}
            return [({"stop": LOOP_STOP, "finished": LOOP_FINISHED}.get(state, LOOP_EVENT), logging.INFO, text, args)]
        if kind == "error":
            return [(TREE_ERROR, logging.WARNING, text, {"error": _cut(str(record.get("error") or record.get("fields") or ""), 300)})]
        return []


# ── words ─────────────────────────────────────────────────────────────────────────────────────────────────────────────────

# a refusal code -> plain words (bam_rack_twin first_grasp.bind_before_motion's verdicts and heightmap_pick's)
REFUSAL_WORDS = {
    "TOO_WIDE": "the item is wider than the claw opens",
    "TOP_OUT_OF_REACH": "the item's top is out of the claw's reach",
    "OWN_TOP": "the item's own top is in the way of the grasp",
    "TOO_FLAT": "the item is too flat to grasp",
    "AT_FRAME_EDGE": "the item is at the camera frame's edge",
    "BELT_RESIDUAL": "what was seen is the belt, not an item",
}
_WIDE = re.compile(r"TOO_WIDE: the sighting is (?P<wide>[\d.]+) mm wide across the jaws, over (?P<open>[\d.]+)")
_TALL = re.compile(r"TOP_OUT_OF_REACH: it lies (?P<tall>[\d.]+) mm tall")


REFUSAL_SHOWN = 140  # characters of the box's own refusal text on the card's line; the whole text is in attempts.jsonl


def _cut(text: str, limit: int) -> str:
    """`text`, or its first `limit` characters and an ellipsis: a cut is always shown, never silent."""
    return text if len(text) <= limit else text[:limit] + "…"


def refusal_in_words(text: str) -> str:
    """A v1 look's `refused` text -> one plain sentence with its code in brackets, e.g.
    "nothing admissible: the item is wider than the claw opens (67.7 mm across, the claw opens 58.4 mm) [TOO_WIDE]"."""
    text = text.strip()
    if not text:
        return ""
    codes = [code for code in REFUSAL_WORDS if code in text]
    first = min(codes, key=text.index) if codes else None
    head = "nothing admissible" if "NOTHING ADMISSIBLE" in text else "refused"
    if first is None:
        if "no yaw / family solves" in text or "over every yaw" in text:
            return f"{head}: no arm pose reaches the item [IK]"
        if "pads on the object" in text:
            return f"{head}: the claw's pads would land on the item [PADS]"
        return f"{head}: {_cut(text, REFUSAL_SHOWN)}" if text != "no item" else "nothing in view (no item)"
    words = REFUSAL_WORDS[first]
    detail = ""
    if first == "TOO_WIDE" and (match := _WIDE.search(text)):
        detail = f" ({match['wide']} mm across, the claw opens {match['open']} mm)"
    elif first == "TOP_OUT_OF_REACH" and (match := _TALL.search(text)):
        detail = f" (it stands {match['tall']} mm tall)"
    return f"{head}: {words}{detail} [{first}]"


def describe(observation: Observation) -> tuple[str, str] | None:
    """One log line (level, text) for an observation worth reading; None for the ones that are only bookkeeping."""
    record = observation.record
    if observation.source == "phase":
        return "INFO", f"arm: {record.get('phase')}"
    if observation.source == "attempts":
        event = record.get("event")
        if event == "empty":
            return "INFO", "look: " + refusal_in_words(str(record.get("refused") or record.get("bucket_detail") or ""))
        if event == "trip_recovery":
            return "WARN", f"trip at {record.get('stage')}: recovered {record.get('recovered')}"
        if event == "belt_step":
            return "INFO", f"belt step: {'moved' if record.get('moved') else 'not moved'} ({record.get('trigger') or ''})"
        if event == "j1_tracking":
            error, why = _number(record.get("error_deg")), str(record.get("why") or "")
            off = "error not reported" if error is None else f"{error:.2f}° off where it is held"
            return ("WARN" if why else "INFO"), f"J1 at the {record.get('stage') or 'look'}: {off}" + (f": {_cut(why, 200)}" if why else "")
        if event == "j1_gate":
            return "WARN", f"J1 refused at the {record.get('stage') or 'look'}: {_cut(str(record.get('why') or ''), 200)}"
        if event == "unclump":
            skipped = str(record.get("skipped") or "")
            return "INFO", f"unclump push {record.get('push')}: {'pushed' if record.get('pushed') else 'not pushed'}" \
                + (f" ({_cut(skipped, 160)})" if skipped else "")
        if event == "look_trip":
            return "WARN", f"trip at the look (cycle {record.get('cycle')}): {_cut(str(record.get('why') or ''), 240)}"
        if event is None and "outcome" in record:
            detail = str(record.get("bucket_detail") or "")
            return ("INFO" if record.get("outcome") == "success" else "WARN",
                    f"cycle {record.get('cycle')}: {record.get('outcome')} at {record.get('stage_failed') or 'the end'}"
                    + (f": {_cut(detail, 160)}" if detail else ""))
        return None
    if observation.source == "tree":
        kind = record.get("kind")
        if kind == "event":
            fields = record.get("fields") or {}
            if not fields.get("leaf"):
                # WHY its own sentence: a loop event (wrist_trip_retaken) names no leaf; it read "tree: None done"
                said = ": ".join(_cut(str(fields[key]), 200) for key in ("reason", "detail") if fields.get(key))
                return "WARN", f"tree: {plain_words(str(record.get('state') or 'event'))}" + (f" ({said})" if said else "")
            return ("WARN" if fields.get("error") else "INFO", f"tree: {fields.get('leaf')} "
                    + (f"failed: {fields.get('error')}" if fields.get("error") else "done"))
        if kind == "jtc":
            detail = str(record.get("detail") or "")
            failed = record.get("event") in PLAY_FAILED
            return ("WARN" if failed else "INFO"), f"tree: play {record.get('name')} {record.get('event')}" \
                + (f": {_cut(detail, 200)}" if detail else "")
        if kind == "decision":
            return "INFO", f"tree: {record.get('plan')} at the {record.get('point')}: {record.get('grasp')} -> {record.get('result')}"
        if kind == "loop":
            return "INFO", f"tree: loop {record.get('state')} ({(record.get('fields') or {}).get('reason') or ''})"
        if kind == "error":
            return "WARN", f"tree error: {_cut(str(record), 200)}"
    return None


def _age(seconds: float | None) -> str:
    if seconds is None:
        return "?"
    seconds = max(0.0, seconds)
    return f"{seconds:.0f} s" if seconds < 120 else f"{seconds / 60:.0f} min" if seconds < 7200 else f"{seconds / 3600:.1f} h"


def headline(snapshot: MindSnapshot, now_wall: float) -> str:
    """One line: what the program is doing now, in plain words."""
    if snapshot.now_id is None:
        return f"{snapshot.program}: no step reported yet"
    label = snapshot.label(snapshot.now_id)
    status = snapshot.statuses.get(snapshot.now_id, IDLE)
    since = "" if snapshot.since_wall is None else f" · {_age(now_wall - snapshot.since_wall)}"
    if snapshot.now_running:
        line = f"in: {label}{since}"
    elif status == FAILURE:
        line = f"{label}: failed{since} ago"
    else:
        line = f"{label}: done{since} ago"
        if snapshot.next_id:
            line += f" · next in the tree: {snapshot.label(snapshot.next_id)}"
    return line


def now_card(snapshot: MindSnapshot, *, now_wall: float, feed_age_s: float | None, stale_after_s: float = 30.0,
             run: str = "") -> str:
    """The big "running now" card (markdown). WHY the feed's age up front: a feed that stopped must read as stale with its
    age, never as the arm still doing its last step."""
    program = {"v1": "v1 · repick loop (no behaviour tree)", "bt": "bt · PickLoopSequential"}.get(snapshot.program, snapshot.program)
    if feed_age_s is None:
        state = "**MIND FEED: NO DATA** - nothing read from the box yet"
    elif feed_age_s > stale_after_s:
        state = f"**MIND FEED STALE: last line from the box {_age(feed_age_s)} ago** - what follows is as of then"
    else:
        state = f"mind feed live (last line {_age(feed_age_s)} ago)"
    lines = [f"# {headline(snapshot, now_wall)}", "",
             f"**{program}** · session {snapshot.session or '?'} · cycle {snapshot.cycle or '-'}" + (f" · run `{run}`" if run else ""),
             ""]
    if snapshot.reason:
        lines += [f"**Last refusal or failure:** {snapshot.reason}", ""]
    lines.append(state)
    return "\n".join(lines)


# ── run folders ──────────────────────────────────────────────────────────────────────────────────────────────────────────

_STAMP = re.compile(r"(\d{8}T\d{6}Z)")


def folder_start(name: str) -> float | None:
    """`pick_loop_full_arm_repick_real_20261205T052530Z` -> its stamp as unix seconds."""
    match = _STAMP.search(name)
    if not match:
        return None
    return datetime.strptime(match[1], "%Y%m%dT%H%M%SZ").replace(tzinfo=timezone.utc).timestamp()


def record_walls(records: Sequence[Mapping[str, Any]], start_wall: float | None) -> list[float | None]:
    """Each attempts.jsonl / tree_events.jsonl record's unix time, from what it carries: `wall_end` / `wall_start`, a `utc`
    stamp, else its plant/tree clock (`plant_t_s`, `t_s`) shifted by the offset the records with both clocks give (else by
    the folder's start). WHY: plant time starts when the session takes the arm, not when the folder was made (~70 s apart
    on 2026-12-07), so the folder stamp alone puts looks a minute early."""
    offsets = []
    for record in records:
        clock = _number(record.get("plant_t_s") if record.get("plant_t_s") is not None else record.get("plant_t_start_s"))
        wall = _number(record.get("wall_start")) if record.get("plant_t_start_s") is not None else _utc(record.get("utc"))
        if clock is not None and wall is not None:
            offsets.append(wall - clock)
    offset = sorted(offsets)[len(offsets) // 2] if offsets else start_wall
    out: list[float | None] = []
    for record in records:
        wall = _number(record.get("wall_end")) or _utc(record.get("utc"))
        if wall is None:
            clock = _number(record.get("plant_t_s")) if record.get("plant_t_s") is not None else _number(record.get("t_s"))
            wall = None if clock is None or offset is None else offset + clock
        out.append(wall)
    return out


def _number(value: Any) -> float | None:
    if isinstance(value, bool):
        return None
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _utc(value: Any) -> float | None:
    if not isinstance(value, str):
        return None
    try:
        return datetime.strptime(value.replace("Z", "+0000"), "%Y-%m-%dT%H:%M:%S%z").timestamp()
    except ValueError:
        return None
