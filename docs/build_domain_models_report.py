"""Build reports/observability-domain-models-2026-12-07.html: a domain-model atlas of robot-observability prior art.

    python3 /home/bam/data_recorder/docs/build_domain_models_report.py
    python3 /home/bam/data_recorder/docs/build_domain_models_report.py --note "/path/to/vault note.md"

Stdlib only; self-contained HTML (inline CSS + SVG, no network). For each of 24 stacks it holds the domain model
(types + functions, as Python pseudocode with the vendor's exact names), how it defines recording / episode / chunk /
clip / timeline, a block diagram, and 34 feature cells, each cited. Synthesis on top: families, a weighted ranking,
the stack to copy, and a features x stacks grid with a "BAM today" column.

WHY data first: every card, table row, grid cell and diagram is drawn from the plain values below (STACKS at the
bottom, the synthesis just under this docstring), and the vault note "Robot Observability — Domain Models Compared
(2026-12-07)" is generated from the same values with --note, so the two never disagree (Zach: views are projections
of data). WHY the pseudocode is ast-checked at build time: Zach asked for syntactically valid Python, and a block that
stops parsing should fail the build, not ship.

Per-stack evidence was gathered on 2026-12-07 by six parallel research agents reading vendor SDK source (PyPI wheels,
GitHub) and docs; each stack's own source list is kept, and numbers are renumbered into one global index here.
"""

from __future__ import annotations

import argparse
import ast
import html
import re
import textwrap
from pathlib import Path

OUT = Path("/home/bam/data_recorder/reports/observability-domain-models-2026-12-07.html")
NOTE_TITLE = "Robot Observability — Domain Models Compared (2026-12-07)"
PRIOR_ART = "Robot Observability — Prior Art (Research, 2026-12-07)"

# ------------------------------------------------------------------------------------------------------------ features
GROUPS = ("Record", "Keep", "Find", "Look", "Replay", "Fleet")
FEATURES: list[tuple[str, str, str]] = [
    ("Record", "typed_schemas", "Typed, self-describing message schemas"),
    ("Record", "multi_timelines", "More than one time axis per record"),
    ("Record", "python_sdk", "Official Python write SDK"),
    ("Record", "events_spans", "Events / annotations as typed time spans"),
    ("Record", "run_metadata", "Run / device header (who, what, version)"),
    ("Record", "attachments", "Files / config snapshot inside a recording"),
    ("Keep", "ring_buffer", "Ring / snapshot buffer (last N s)"),
    ("Keep", "event_capture", "Event-triggered capture with pre/post window"),
    ("Keep", "trigger_language", "Expression language for triggers / rules"),
    ("Keep", "per_stream_rate", "Per-stream rate / fidelity control"),
    ("Keep", "upload_on_demand", "Upload on demand (stays on edge until asked)"),
    ("Keep", "retention", "Retention policy (TTL / size)"),
    ("Keep", "chunked_index", "Chunked + indexed storage"),
    ("Keep", "open_format", "Open, documented file / storage format"),
    ("Find", "device_timeline", "Device timeline / coverage view"),
    ("Find", "signal_stats", "Per-signal stats or index at ingest"),
    ("Find", "query_language", "Search / query language"),
    ("Find", "tag_search", "Filter by tags / metadata"),
    ("Find", "cross_session_timeline", "One timeline across many recordings"),
    ("Find", "clip_export", "Export a time range as a new file / dataset"),
    ("Look", "viewer", "Built-in viewer"),
    ("Look", "layouts_as_data", "Layouts / blueprints as data or code"),
    ("Look", "live_and_history", "Live + recorded data in one view"),
    ("Look", "multimodal", "3D + images + plots together"),
    ("Replay", "playback", "Play recorded data back into the system"),
    ("Replay", "recompute", "Re-run code on logged inputs / resim"),
    ("Replay", "determinism", "Determinism support (sim clock, ordering)"),
    ("Replay", "derived_layers", "Derived / recomputed outputs kept beside originals"),
    ("Replay", "episodes", "Episodes first-class"),
    ("Fleet", "edge_agent", "On-robot agent"),
    ("Fleet", "fleet_registry", "Device / fleet registry"),
    ("Fleet", "alerts", "Alerts / notifications on rules"),
    ("Fleet", "self_hostable", "Self-hostable"),
    ("Fleet", "open_source_core", "Open-source core"),
]
# The rows that separate the field most sharply; shown first in the verdict and the note.
TELLING = ("determinism", "recompute", "event_capture", "device_timeline", "episodes")
TELLING_NOTE = {
    "recompute": "all three re-run rules or containers over stored data, not the robot's own code on its logged inputs",
    "event_capture": "both closed (Heex) or closed to new customers (FleetWise): BAM's own ring + trigger is ahead of the open field",
    "device_timeline": "the Find front door is vendor-held everywhere; Foxglove's get_coverage is the one with a public API",
    "determinism": "replay/recompute is the one slice nobody sells",
    "episodes": "the two learning formats plus Foxglove's new Datasets and Rerun's catalog segments",
}

# What BAM has today (read from code 2026-12-07: data_recorder 1e841cb, robot_msgs data/, like_keras).
BAM_TODAY: dict[str, tuple[str, str]] = {
    "typed_schemas": ("yes", "robot_msgs types written as jsonschema into each run/1.x MCAP (runs.py)"),
    "multi_timelines": ("yes", "t, wall and step timelines (data_recorder CONTRACT.md)"),
    "python_sdk": ("yes", "Recorder, runs.record, like_keras DataRecorder"),
    "events_spans": ("yes", "robot_msgs.data.Event + coded LogRecord (tap.emit, self.log.event)"),
    "run_metadata": ("partial", "run.json has robot, host, git sha; not in MCAP Metadata"),
    "attachments": ("yes", "Run.attach copies config / URDF into attachments/ (runs.py:524)"),
    "ring_buffer": ("yes", "RingSink (sinks.py:264)"),
    "event_capture": ("yes", "TOML trigger rules + Window(before_s, after_s) dump the ring"),
    "trigger_language": ("partial", "predicate grammar; Trigger.when is free text"),
    "per_stream_rate": ("partial", "full-rate ring + fixed 2 Hz thin log (Fidelity)"),
    "upload_on_demand": ("partial", "fleet_pool upload/download exist; no bucket yet"),
    "retention": ("partial", "Retention type + storage-monitor; not enforced per run"),
    "chunked_index": ("yes", "60 s MCAP chunk files (run/1.1)"),
    "open_format": ("partial", "runs are MCAP; fault dumps and thin log still .rrd"),
    "device_timeline": ("partial", "catalog.timeline(robot, start, end), workstation-side"),
    "signal_stats": ("no", "catalog reads run.json only; no per-signal stats"),
    "query_language": ("partial", "robot_msgs Query + predicate, no text language"),
    "tag_search": ("partial", "Query filters by run, robot, kind"),
    "cross_session_timeline": ("partial", "catalog merges dumps + thin log + runs for one robot"),
    "clip_export": ("yes", "runs.query -> Clip; runs.load(window)"),
    "viewer": ("yes", "borrowed: robot-view (Rerun)"),
    "layouts_as_data": ("partial", "blueprint.py builds Rerun blueprints; no viewer-neutral Layout"),
    "live_and_history": ("yes", "robot-view bam-arm: live + history on one Rerun timeline"),
    "multimodal": ("yes", "via Rerun: images, depth, points, URDF"),
    "playback": ("partial", "replay.py turns evidence into .rrd for review, not back into the system"),
    "recompute": ("no", "not built: the main gap"),
    "determinism": ("no", "like_keras forward is pure, but no fixed order / injected clock guarantee yet"),
    "derived_layers": ("no", "nothing stores recomputed outputs beside originals"),
    "episodes": ("partial", "an `episode` recording property only"),
    "edge_agent": ("partial", "data_recorder service + box tap over SSH"),
    "fleet_registry": ("partial", "catalog.RobotSpec list"),
    "alerts": ("partial", "triggers dump the ring; no notifications"),
    "self_hostable": ("yes", "all local"),
    "open_source_core": ("partial", "own code, private repos"),
}

# -------------------------------------------------------------------------------------------------------- ranking
# WHY these weights: Zach, Dec 7: "Cohesiveness is very very important. And you can get that for free if you just
# copy entirely one stack", so cohesion + copy-whole lead (35); his own types+verbs shape next (20); then whether it
# covers Record -> Keep -> Find -> Look -> Replay and fits what BAM already runs (15 each).
CRITERIA: list[tuple[str, str, int, str]] = [
    ("cohesion", "Cohesion", 20, "One set of nouns runs edge -> file -> catalog -> viewer, no vocabulary switch"),
    ("whole", "Copy it whole", 15, "You can run the whole stack yourself today, end to end"),
    ("shape", "His shape", 20, "Recording, stream, message, chunk, clip, timeline; log/save/load/upload/download/find/view"),
    ("open", "Open, no lock-in", 10, "Licence, open format, still alive"),
    ("cover", "Covers R-K-F-L-R", 15, "Record, Keep, Find, Look, Replay"),
    ("mature", "Maturity", 5, "Adoption, age, version stability"),
    ("fit", "Fits BAM today", 15, "robot_msgs, like_keras, data_recorder already on MCAP + Rerun"),
]
# slug: (cohesion, whole, shape, open, cover, mature, fit), each 1-5, plus the one-line reason.
SCORES: dict[str, tuple[tuple[int, ...], str]] = {
    "foxglove": ((4, 3, 5, 3, 4, 4, 5), "Only vendor whose file (MCAP) and hub nouns (Device, Recording, Event, Episode, coverage) are one model; platform closed, Lichtblick open"),
    "mcap": ((5, 4, 3, 5, 2, 5, 5), "Perfectly cohesive and open, already BAM's kept file, but stops at the file: no clip, timeline, find or upload"),
    "lerobot": ((4, 5, 3, 5, 3, 4, 3), "Fully open, runs record -> hub -> viz; episode-first with a per-dataset fps clock, no wall timeline or clip"),
    "rerun": ((4, 4, 3, 4, 3, 3, 4), "Best viewer model and open catalog; entity-path vocabulary, no span/clip noun, no Keep"),
    "reductstore": ((4, 4, 3, 4, 3, 3, 4), "Open edge-to-cloud blob store with ring quotas, pre/post-window queries and replication; no recording noun, no viewer"),
    "rosbag2": ((4, 4, 3, 5, 3, 5, 2), "Bag = recording, snapshot ring, player; ROS-bound and no catalog"),
    "flowstate": ((5, 1, 5, 2, 4, 2, 3), "Closest to his sentence (one timeline, recordings cut from it after the fact), but the servers are closed"),
    "roboto": ((4, 1, 4, 2, 4, 3, 3), "Best Find (per-signal stats, RoboQL, sessions); hosted only"),
    "thingsboard": ((4, 5, 2, 5, 2, 5, 1), "Open and runnable end to end, but generic IoT key-values: no recordings, images or 3D"),
    "otel": ((4, 4, 2, 5, 2, 5, 2), "Gold-standard record model (Resource + LogRecord + Span) but no store or viewer of its own"),
    "prometheus": ((5, 5, 1, 5, 2, 5, 1), "Most cohesive model in the set, numbers only"),
    "groot2": ((4, 3, 2, 3, 3, 3, 3), "BT transitions; one viewer, node-capped free tier"),
    "transitive": ((4, 4, 2, 4, 2, 3, 2), "One synced state tree + opt-in ClickHouse history; no recordings"),
    "viam": ((3, 2, 3, 3, 4, 4, 2), "Capture-per-method + Sequence clips; edge open (AGPL), cloud closed"),
    "rlds": ((4, 4, 2, 3, 2, 3, 2), "Episode/Step tuples, no timestamps; repo archived 2024"),
    "nominal": ((4, 1, 3, 2, 3, 3, 3), "Asset/Run/Dataset/Channel + checklists; hosted only"),
    "sift": ((4, 1, 3, 2, 3, 3, 2), "Asset/Channel/Run + CEL rules live and over history; hosted only"),
    "openrmf": ((3, 5, 1, 5, 2, 3, 1), "Open fleet/task state + text logs; no sensor data"),
    "orbit": ((4, 1, 3, 1, 2, 3, 2), "Plan vs run split (SiteWalk vs Run/RunEvent/RunCapture); Spot-only, closed"),
    "formant": ((3, 1, 2, 1, 4, 4, 2), "Broad fleet coverage, three span nouns, closed SaaS"),
    "inorbit": ((2, 2, 2, 3, 3, 4, 2), "Three vocabularies for one value; ORO open but has no history store yet"),
    "heex": ((3, 1, 3, 1, 2, 2, 3), "Edge trigger -> recorder slices (MCAP); closed, docs offline"),
    "fleetwise": ((4, 1, 2, 1, 2, 2, 2), "Best campaign schema; closed to new customers 2026-04-30"),
    "freedom": ((3, 1, 2, 1, 1, 1, 1), "Defunct; model survives only in docs"),
}


def total(slug: str) -> float:
    """Weighted score on a 1-5 scale."""
    marks, _ = SCORES[slug]
    return sum(m * w for m, (_, _, w, _) in zip(marks, CRITERIA)) / 100.0


def ranked() -> list[str]:
    return sorted(SCORES, key=lambda s: (-total(s), s))


# -------------------------------------------------------------------------------------------------------- families
FAMILIES: list[dict] = [
    dict(
        id="hub", name="Device timeline over recordings", meta="device x time, spans on top",
        test="Recordings (files) are uploaded and laid on one per-device time axis; typed time spans (events, sessions, "
             "episodes) sit on that axis; any range can be cut out as a new file.",
        members=["foxglove", "roboto", "flowstate", "heex"],
        why="The only family with your clip and timeline as first-class things. Foxglove is the member that is also its own file format.",
        canonical='''from dataclasses import dataclass


@dataclass(frozen=True)
class Device:  # foxglove-client /v1/devices
    id: str
    name: str
    properties: dict


@dataclass(frozen=True)
class Recording:  # one MCAP file on a device
    id: str
    device_id: str
    start: str
    end: str
    path: str
    session_id: str


@dataclass(frozen=True)
class Event:  # typed time span on a device = the clip
    id: str
    device_id: str
    start: str
    end: str
    event_type_id: str
    properties: dict


@dataclass(frozen=True)
class Episode:  # versioned window over a device's recordings
    id: str
    start_time: str
    end_time: str
    version: int


def open_mcap(path): ...                                      # record
def log(topic, message, log_time=None): ...                   # log
def upload_data(device_id, filename, data): ...               # upload
def get_coverage(device_id, start, end): ...                  # find: the timeline
def get_events(device_id, start, end, query): ...             # find: the clips
def download_data(device_id, start, end, topics): ...         # download a clip as a new MCAP
'''),
    dict(
        id="file", name="File of typed channels", meta="a file of typed messages",
        test="One self-describing file you can hand over: schema -> channel -> timestamped message, in chunks with an "
             "index; readable with no server.",
        members=["mcap", "rosbag2"],
        why="The converged kept file; already what run/1.x writes. Stops at the file boundary.",
        canonical='''from dataclasses import dataclass


@dataclass(frozen=True)
class Schema:
    id: int
    name: str
    encoding: str  # jsonschema | ros2msg | protobuf
    data: bytes


@dataclass(frozen=True)
class Channel:  # = your stream
    id: int
    topic: str
    message_encoding: str
    schema_id: int
    metadata: dict


@dataclass(frozen=True)
class Message:
    channel_id: int
    log_time: int  # ns
    publish_time: int  # ns
    sequence: int
    data: bytes


@dataclass(frozen=True)
class Chunk:  # compressed batch + MessageIndex
    message_start_time: int
    message_end_time: int
    compression: str
    data: bytes


def Writer_start(writer): ...                                         # record
def Writer_add_message(writer, channel_id, log_time, data, publish_time): ...  # log
def Writer_finish(writer): ...                                        # save
def McapReader_iter_messages(reader, topics, start_time, end_time): ...  # load a time range
'''),
    dict(
        id="ecs", name="Entity x component x timelines", meta="a file of typed messages",
        test="Data is addressed by an entity path holding typed components; every row is stamped on several named "
             "timelines; the viewer is the main consumer.",
        members=["rerun"],
        why="Best Look model (blueprints, many timelines) and an open catalog with layers; owns its schema (archetypes).",
        canonical='''from dataclasses import dataclass


@dataclass(frozen=True)
class RecordingStream:
    application_id: str
    recording_id: str


@dataclass(frozen=True)
class Chunk:  # Arrow batch: one entity path, all timelines as index columns
    id: str
    entity_path: str
    num_rows: int
    is_static: bool


@dataclass(frozen=True)
class Segment:  # catalog: one registered recording, made of immutable layers
    id: str
    url: str
    layers: frozenset  # "base", later e.g. "recompute@<sha>"


def init(application_id, recording_id=None): ...              # record
def set_time(timeline, sequence=None, duration=None, timestamp=None): ...  # many timelines
def log(entity_path, entity): ...                              # log
def save(path): ...                                            # save
def DatasetEntry_register(dataset, recording_uri, layer_name="base"): ...  # upload
def DatasetEntry_reader(dataset, index): ...                   # find (DataFusion)
'''),
    dict(
        id="episode", name="Episode dataset (learning)", meta="a file of typed messages",
        test="The episode is the unit; time is a step index or a fixed fps; the consumer is a trainer.",
        members=["lerobot", "rlds"],
        why="The training export. Fully open, but no wall-clock timeline and no clip.",
        canonical='''from dataclasses import dataclass


@dataclass(frozen=True)
class DatasetInfo:  # meta/info.json
    fps: int
    features: dict
    total_episodes: int
    data_path: str  # data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet


@dataclass(frozen=True)
class Episode:  # one meta/episodes row
    episode_index: int
    length: int
    dataset_from_index: int
    dataset_to_index: int


@dataclass(frozen=True)
class Frame:
    episode_index: int
    frame_index: int
    timestamp: float
    observation: dict
    action: object


def LeRobotDataset_create(repo_id, fps, features): ...         # record
def LeRobotDataset_add_frame(dataset, frame): ...              # log
def LeRobotDataset_save_episode(dataset): ...                  # save
def LeRobotDataset_push_to_hub(dataset): ...                   # upload
def LeRobotDataset(repo_id, episodes=None): ...                # download + load
'''),
    dict(
        id="blob", name="Time-indexed blob store", meta="a file of typed messages",
        test="Opaque blobs keyed by (stream, timestamp) with labels; the store never reads the content.",
        members=["reductstore"],
        why="Storage substrate for Keep (FIFO quota, pre/post-window query, replication), not a domain model.",
        canonical='''from dataclasses import dataclass


@dataclass(frozen=True)
class BucketSettings:
    quota_type: str  # FIFO | HARD
    quota_size: int


@dataclass(frozen=True)
class Record:
    timestamp: int  # us
    entry: str      # named stream
    content_type: str
    labels: dict


def Bucket_write(entry_name, data, timestamp, labels): ...     # write
def Bucket_query(entries, start, stop, when): ...              # find; when supports #ctx_before / #ctx_after
def Client_create_replication(replication_name, settings): ...  # upload
'''),
    dict(
        id="stream", name="Device x signal stream (fleet telemetry)", meta="device x time, spans on top",
        test="No recording noun: each device emits named, typed streams continuously; spans (events, annotations, "
             "alarms, runs) are drawn on top later.",
        members=["formant", "sift", "nominal", "viam", "inorbit", "fleetwise", "thingsboard", "transitive", "freedom"],
        why="The fleet-SaaS shape. Rich Keep/Fleet features, but no recording, so replay has nothing to hold on to.",
        canonical='''from dataclasses import dataclass


@dataclass(frozen=True)
class Device:
    id: str
    tags: dict


@dataclass(frozen=True)
class Datapoint:  # Formant; Sift says Flow, ThingsBoard TsKvEntry
    stream: str
    timestamp: int
    tags: dict
    value: object


@dataclass(frozen=True)
class Annotation:  # the span; Sift Annotation, ThingsBoard Alarm
    device_id: str
    time: str
    end_time: str
    message: str


def Client_post_numeric(stream, value, tags=None, timestamp=None): ...  # log
def Client_create_event(message, tags=None, timestamp=None, end_timestamp=None): ...  # log a span
def Client_query(params): ...                                  # find
def Client_demand_device_data(device_id, start, end): ...      # upload a window on demand
'''),
    dict(
        id="ops", name="Service telemetry (resource + log / span / metric)", meta="device x time, spans on top",
        test="Built for software services: identity is a resource or label set; records are logs, spans or metric "
             "samples; storage and viewer are someone else's.",
        members=["otel", "prometheus"],
        why="Donates two parts, not a whole model: a Resource header per recording, and event = coded log record.",
        canonical='''from dataclasses import dataclass


@dataclass(frozen=True)
class Resource:  # who: service.name, host.name, service.version
    attributes: dict


@dataclass(frozen=True)
class LogRecord:
    timestamp: int
    observed_timestamp: int
    severity_number: int
    body: object
    attributes: dict
    event_name: str  # set -> it is an Event
    trace_id: int
    span_id: int


@dataclass(frozen=True)
class Span:  # a timed operation
    name: str
    start_time: int
    end_time: int
    attributes: dict


def Logger_emit(timestamp=None, body=None, attributes=None, event_name=None): ...  # log
def Tracer_start_as_current_span(name, attributes=None): ...    # record a span
def BatchLogRecordProcessor(exporter): ...                      # upload
'''),
    dict(
        id="exec", name="Execution log (plan vs run)", meta="plan x execution",
        test="The unit is a planned execution (mission, task, tree); records are per-step events with captures attached.",
        members=["orbit", "openrmf", "groot2"],
        why="Right for procedures and BT traces as one event type inside the main timeline, not as the core model.",
        canonical='''from dataclasses import dataclass


@dataclass(frozen=True)
class SiteWalk:  # the plan
    uuid: str
    name: str


@dataclass(frozen=True)
class Run:  # one execution
    uuid: str
    missionName: str
    startTime: str
    endTime: str


@dataclass(frozen=True)
class RunEvent:  # one action's outputs
    uuid: str
    actionName: str
    createdAt: str


@dataclass(frozen=True)
class RunCapture:  # one datum of that action
    uuid: str
    runEventUuid: str
    channelName: str
    dataUrl: str


def Client_get_runs(**kwargs): ...                              # find
def Client_get_run_events(**kwargs): ...                        # find
def Client_get_image(url): ...                                  # download
'''),
]
FAMILY_OF = {slug: f["id"] for f in FAMILIES for slug in f["members"]}


def family_score(fam: dict) -> float:
    """A family scores as its best member: the one you would copy."""
    return max(total(s) for s in fam["members"])


# ----------------------------------------------------------------------------------- Rosetta: his words, their names
ROSETTA_COLS = ["foxglove", "rosbag2", "rerun", "lerobot", "flowstate", "reductstore", "roboto", "sift", "formant", "otel", "BAM today"]
ROSETTA: list[tuple[str, list[str]]] = [
    ("recording (record .. stop)", ["Recording = one MCAP (open_mcap .. close)", "bag (record .. ~/stop)", "RecordingStream (rr.init .. save)", "LeRobotDataset (create .. finalize)", "Bag cut after the fact: CreateLocalRecording(start, end, sources)", "none (label convention)", "Dataset (upload)", "Run (runs.create .. runs.stop)", "none (continuous)", "none (trace / Resource)", "Run (runs.record .. close)"]),
    ("stream", ["Channel(topic, schema)", "TopicMetadata", "entity path", "feature key", "event_source", "Entry", "Topic / MessagePath", "Channel", "Stream", "Logger / instrument", "Channel(name, schema)"]),
    ("message", ["Message(log_time, publish_time, sequence)", "serialized msg + timestamps", "row of components", "Frame", "LogItem", "Record (blob + labels)", "message", "Flow", "Datapoint", "LogRecord", "runs.Message"]),
    ("chunk", ["MCAP Chunk + index", "split file", "Arrow Chunk", "chunk-xxx/file-xxx.parquet", "rotated log batch", "Record (an MCAP slice)", "internal", "internal", "internal ring", "export batch", "60 s chunk file"]),
    ("clip (section of the timeline)", ["Event(start, end) / download_data(device, start, end, topics)", "bag_rewrite start/end", "query filter, new .rrd", "none (delta_timestamps)", "the recording itself", "query(start, stop, #ctx_before/after)", "Event / Session", "Annotation", "Annotation / Event", "Span", "robot_msgs Clip (per run)"]),
    ("timeline", ["per-device coverage: get_coverage", "per bag", "many per row; TimelineInfo across segments", "fps per dataset", "one workcell clock", "per-entry time index", "Session + TimelineSource", "per-asset axis", "per-device", "one wall clock", "catalog.timeline(robot)"]),
    ("episode", ["Episode in a Dataset (a window)", "none", "Segment", "episode (the unit)", "Context ids", "label", "Session", "Run", "TaskSummary", "root span", "`episode` property"]),
    ("log", ["log / Channel.log", "SequentialWriter.write", "rr.log", "add_frame", "DataLogger.Log", "Bucket.write", "(files arrive)", "send(flow)", "post_numeric", "Logger.emit", "Run.log, self.log.event"]),
    ("save / load", ["MCAPWriter.close / make_reader", "close / SequentialReader", "rr.save / log_file_from_path", "save_episode, finalize / LeRobotDataset()", "GenerateBag / GetLogItems", "write / read", "none", "none", "none", "none", "Run.close / runs.load"]),
    ("upload / download", ["upload_data, import_recording_from_edge / download_data", "none", "DatasetEntry.register", "push_to_hub / LeRobotDataset(repo_id)", "PutLogItems / GetBag", "create_replication / create_query_link", "upload_files / download_files", "import_from_path / export", "demand_device_data", "exporter", "fleet_pool.upload / download"]),
    ("find", ["get_coverage, get_events, get_recordings", "reader filter", "DatasetEntry.reader, filter_segments", "filter_episodes", "GetLogItems, ListLocalRecordings", "query(when)", "RoboQL find_*", "runs.find, rules", "query", "backend's", "runs.query, catalog"]),
    ("view", ["app / start_server", "RViz, Foxglove", "spawn / connect_grpc", "lerobot-dataset-viz (Rerun)", "Replay.VisualizeRecording", "subscribe", "visualizer", "Explore", "web app", "Grafana, Jaeger", "robot-view (Rerun)"]),
]

# ------------------------------------------------------------------------------------------------------------ verdict
HEADLINE = ("There are 8 domain-model families, and really 3 shapes. Copy the Foxglove stack whole: MCAP for the file "
            "plus the Foxglove Data Platform's nouns (Device, Recording, Event, Session, Episode, coverage) and its "
            "verbs (open_mcap, log, upload_data, get_coverage, get_events, download_data). It scores 4.10/5, first of 24.")
VERDICT_POINTS = [
    ("Three shapes underneath the eight families",
     "a file of typed messages (MCAP, rosbag2, Rerun, LeRobot, ReductStore); device x time with spans on top "
     "(Foxglove's platform, Roboto, Flowstate, every fleet SaaS, OpenTelemetry); and plan x execution (Orbit, Open-RMF, Groot2)."),
    ("Foxglove is the one vendor that ships both main shapes as one vocabulary",
     "Channel -> MCAP -> Recording -> Device timeline -> Event -> download_data, so its nouns run from the robot to the viewer "
     "without a switch. Its SDK now also has versioned Datasets of Episodes (windows over a device's recordings), "
     "which is your 'a recording may contain episodes'."),
    ("Your sentence maps one to one",
     "recording = Recording (one MCAP); stream = Channel; message = Message; chunk = MCAP Chunk; "
     "clip = Event, or download_data(device, start, end, topics); timeline = get_coverage(device, start, end). "
     "Timeline is a function, not a stored type: no stack stores a cross-recording timeline; they all compute it."),
    ("What copying it whole does not give you",
     "(1) Replay/recompute: 0 of 24 stacks guarantee determinism, and none re-runs robot code on logged inputs. "
     "(2) Self-hosted fleet Find: Foxglove's coverage/events index lives in its closed Data Platform. "
     "(3) An edge ring with a pre/post trigger window: Foxglove's agent uploads on demand but has no ring. "
     "Fill each gap under Foxglove's nouns, not new ones (see below)."),
]
CHALLENGES = [
    ("Recompute is a Recording, not a new noun",
     "A recompute run writes another Recording on the same Device, with Metadata `derived_from` (recording id) and "
     "`code_sha`; mismatches against the original become Events of type `recompute.mismatch`. Rerun calls the same "
     "idea a segment layer (`base` + `recompute@sha`) [R], and Zoox's patent adds the verdict (match / behaviour "
     "change / non-deterministic) [Z]. That keeps one vocabulary."),
    ("Fleet Find is yours to host, with Foxglove's verb names",
     "data_recorder's catalog already computes `timeline(robot, start, end)`. Rename and widen it to "
     "`get_coverage(device_id, start, end)`, `get_events(...)`, `get_recordings(...)`, `download_data(device_id, start, end, topics)`, "
     "so a later switch to Foxglove's hosted platform (or its self-managed site) is a backend change, not a rename."),
    ("Keep borrows fields, not nouns",
     "The ring and trigger window come from rosbag2's snapshot (bytes and seconds bounds) and FleetWise's campaign "
     "fields (rising edge, minimum re-trigger interval, post-trigger duration, priority, expiry). They stay fields of "
     "robot_msgs' RecordingPolicy, the policy that decides when Foxglove-style Recordings get written."),
    ("Flowstate is the purest version of your timeline sentence",
     "Intrinsic logs one continuous stream per event source and cuts a recording after the fact with "
     "`CreateLocalRecording(start_time, end_time, event_sources_to_record)`. That is the same verb as Foxglove's "
     "`download_data(device_id, start, end, topics)`, which is why copying Foxglove does not lose it."),
    ("LeRobot is the export, not the core",
     "It is the most open stack and episode-first, but its clock is a fixed fps per dataset and it has no clip. "
     "Keep it as the training export: a Foxglove Episode (window) becomes a LeRobot episode."),
]


# =============================================================================================================== build
def esc(text: object) -> str:
    return html.escape(str(text), quote=True)


def global_sources(order: list[str]) -> tuple[dict[str, dict[int, int]], list[tuple[str, str]]]:
    """Renumber each stack's local [n] into one global index, deduplicated by URL."""
    index: dict[str, int] = {}
    listing: list[tuple[str, str]] = []
    remap: dict[str, dict[int, int]] = {}
    for slug in order:
        remap[slug] = {}
        for src in STACKS[slug]["sources"]:
            url = src["url"]
            if url not in index:
                listing.append((src["title"], url))
                index[url] = len(listing)
            remap[slug][src["n"]] = index[url]
    for title, url in EXTRA_SOURCES:
        if url not in index:
            listing.append((title, url))
            index[url] = len(listing)
    return remap, listing


EXTRA_SOURCES = [
    ("Zoox patent US12024192 (reproducibility check)", "https://patents.google.com/patent/US12024192"),
    ("Rerun — catalog object model (layers)", "https://rerun.com/docs/concepts/query-and-transform/catalog-object-model"),
]


def renumber(text: str, mapping: dict[int, int]) -> str:
    return re.sub(r"\[(\d+)\]", lambda m: f"[{mapping.get(int(m.group(1)), m.group(1))}]", text)


def check_python(label: str, code: str) -> None:
    try:
        ast.parse(code)
    except SyntaxError as err:  # fail the build: Zach asked for valid Python
        raise SystemExit(f"pseudocode for {label} does not parse: {err}") from err


def stack_pseudocode(slug: str, remap: dict[str, dict[int, int]]) -> str:
    return renumber(STACKS[slug]["pseudocode"].rstrip() + "\n", remap[slug])


# ------------------------------------------------------------------------------------------------------- svg: stack
KIND_FILL = {"edge": "var(--k-edge)", "process": "var(--k-proc)", "store": "var(--k-store)", "cloud": "var(--k-cloud)", "viewer": "var(--k-view)"}


def wrap(text: str, width: int) -> list[str]:
    return textwrap.wrap(text, width=width, break_long_words=True, break_on_hyphens=False) or [""]


def svg_stack(slug: str) -> str:
    """Left-to-right block diagram: boxes = stores/processes, arrows = the vendor's functions."""
    diagram = STACKS[slug]["diagram"]
    nodes = diagram["nodes"]
    pos = {n["id"]: i for i, n in enumerate(nodes)}
    box_w, box_h, gap, top = 132, 64, 92, 34
    width = len(nodes) * box_w + (len(nodes) - 1) * gap + 20
    skips = [e for e in diagram["edges"] if not (e["from"] in pos and e["to"] in pos and pos[e["to"]] == pos[e["from"]] + 1)]
    height = top + box_h + 30 + 34 * len(skips) + 10
    out = [f'<svg viewBox="0 0 {width} {height}" class="dia" role="img" aria-label="block diagram of {esc(STACKS[slug]["name"])}">',
           '<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
           '<path d="M0,0 L10,5 L0,10 z" fill="var(--mut)"/></marker></defs>']
    xs = {}
    for i, node in enumerate(nodes):
        x = 10 + i * (box_w + gap)
        xs[node["id"]] = x
        fill = KIND_FILL.get(node.get("kind", "process"), "var(--k-proc)")
        out.append(f'<rect x="{x}" y="{top}" width="{box_w}" height="{box_h}" rx="7" fill="{fill}" stroke="var(--line)"/>')
        lines = wrap(node["label"], 19)[:4]
        y0 = top + box_h / 2 - (len(lines) - 1) * 6.5
        for k, line in enumerate(lines):
            out.append(f'<text x="{x + box_w / 2}" y="{y0 + k * 13 + 4}" text-anchor="middle" class="nl">{esc(line)}</text>')
        out.append(f'<text x="{x + box_w / 2}" y="{top - 6}" text-anchor="middle" class="kl">{esc(node.get("kind", ""))}</text>')
    depth = 0
    for edge in diagram["edges"]:
        a, b = edge["from"], edge["to"]
        if a not in xs or b not in xs:
            continue
        if pos[b] == pos[a] + 1:
            x1, x2, y = xs[a] + box_w, xs[b], top + box_h / 2
            out.append(f'<line x1="{x1 + 2}" y1="{y + 10}" x2="{x2 - 2}" y2="{y + 10}" stroke="var(--mut)" marker-end="url(#ah)"/>')
            lines = wrap(edge["label"], 17)[:4]
            for k, line in enumerate(lines):
                out.append(f'<text x="{(x1 + x2) / 2}" y="{y + 2 - (len(lines) - 1 - k) * 11}" text-anchor="middle" class="el">{esc(line)}</text>')
        else:
            depth += 1
            xa, xb = xs[a] + box_w / 2, xs[b] + box_w / 2
            y_base = top + box_h
            y_low = y_base + 6 + 34 * depth
            out.append(f'<path d="M{xa},{y_base} C{xa},{y_low} {xb},{y_low} {xb},{y_base + 2}" fill="none" stroke="var(--mut)" '
                       f'stroke-dasharray="4 3" marker-end="url(#ah)"/>')
            out.append(f'<text x="{(xa + xb) / 2}" y="{y_low - 8}" text-anchor="middle" class="el">{esc(edge["label"][:70])}</text>')
    out.append("</svg>")
    return "".join(out)


# ------------------------------------------------------------------------------------------------------ svg: families
def svg_family_map() -> str:
    """Three columns (the three shapes), one box per family; relations are listed under the map, not drawn."""
    cols = [("a file of typed messages", ["file", "ecs", "episode", "blob"]),
            ("device x time, spans on top", ["hub", "stream", "ops"]),
            ("plan x execution", ["exec"])]
    fam = {f["id"]: f for f in FAMILIES}
    col_w, box_w, box_h, gap_y = 330, 290, 100, 14
    width, height = col_w * 2 + box_w + 20, 44 + 4 * (box_h + gap_y)
    out = [f'<svg viewBox="0 0 {width} {height}" class="fmap" role="img" aria-label="family map">']
    best = max(FAMILIES, key=family_score)["id"]
    for c, (title, ids) in enumerate(cols):
        x = 10 + c * col_w
        out.append(f'<text x="{x + box_w / 2}" y="22" text-anchor="middle" class="ct">{esc(title)}</text>')
        for r, fid in enumerate(ids):
            f = fam[fid]
            y = 36 + r * (box_h + gap_y)
            hot = fid in (best, "file")
            out.append(f'<rect x="{x}" y="{y}" width="{box_w}" height="{box_h}" rx="9" fill="var(--card)" '
                       f'stroke="{"var(--acc)" if hot else "var(--line)"}" stroke-width="{2.2 if hot else 1}"/>')
            out.append(f'<text x="{x + box_w - 12}" y="{y + 21}" text-anchor="end" class="fs">{family_score(f):.2f}</text>')
            name_lines = wrap(f["name"], 30)[:2]
            for k, line in enumerate(name_lines):
                out.append(f'<text x="{x + 12}" y="{y + 21 + k * 17}" class="ft">{esc(line)}</text>')
            names = ", ".join(STACKS[s]["short"] for s in f["members"])
            y_m = y + 21 + len(name_lines) * 17 + 4
            for k, line in enumerate(wrap(names, 42)[:3]):
                out.append(f'<text x="{x + 12}" y="{y_m + k * 15}" class="fm">{esc(line)}</text>')
    out.append("</svg>")
    return "".join(out)


FAMILY_LINKS = [("File of typed channels", "Device timeline over recordings", "files are uploaded into it"),
                ("Entity x component x timelines", "File of typed channels", "imports MCAP"),
                ("Device timeline over recordings", "Episode dataset (learning)", "episodes are exported to it"),
                ("Time-indexed blob store", "File of typed channels", "stores MCAP slices"),
                ("Service telemetry", "File of typed channels", "donates the Resource header and event = coded log")]


# ------------------------------------------------------------------------------------------------------------ html
SYM = {"yes": "✓", "partial": "◐", "no": "✗", "unknown": "?"}
CSS = """
:root{--bg:#fbfaf7;--fg:#1f2328;--mut:#5f6670;--card:#fff;--line:#e3e0d8;--acc:#2f6f5e;--soft:#eef5f1;--bam:#fff4d6;
--yes:#2f6f5e;--par:#a06a00;--no:#b4b0a8;--unk:#8a7fb5;--k-edge:#e9f1ec;--k-proc:#f3f1ec;--k-store:#eef0f6;--k-cloud:#f3ecf5;--k-view:#fbf1e2}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){--bg:#15171a;--fg:#e6e6e3;--mut:#a0a6ad;--card:#1d2024;--line:#33373d;
--acc:#7cc4ad;--soft:#1f2e29;--bam:#3a3320;--yes:#7cc4ad;--par:#e0b25a;--no:#5a5f66;--unk:#a99ee0;--k-edge:#1f2e29;--k-proc:#24272c;--k-store:#22263a;--k-cloud:#2e2433;--k-view:#352c1e}}
:root[data-theme="dark"]{--bg:#15171a;--fg:#e6e6e3;--mut:#a0a6ad;--card:#1d2024;--line:#33373d;--acc:#7cc4ad;--soft:#1f2e29;--bam:#3a3320;
--yes:#7cc4ad;--par:#e0b25a;--no:#5a5f66;--unk:#a99ee0;--k-edge:#1f2e29;--k-proc:#24272c;--k-store:#22263a;--k-cloud:#2e2433;--k-view:#352c1e}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.55 -apple-system,BlinkMacSystemFont,"Segoe UI",Inter,Roboto,sans-serif}
main{max-width:1180px;margin:0 auto;padding:28px 16px 80px}
h1{font-size:26px;margin:0 0 6px;letter-spacing:-.01em} h2{font-size:20px;margin:42px 0 10px;padding-top:8px;border-top:1px solid var(--line)}
h3{font-size:16px;margin:18px 0 6px} .sub{color:var(--mut);margin:0 0 18px}
a{color:var(--acc)} code,pre{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:12.5px}
.verdict{background:var(--card);border:1px solid var(--line);border-left:4px solid var(--acc);border-radius:10px;padding:16px 18px;margin:8px 0 14px}
.verdict p.h{font-size:17px;font-weight:650;margin:0 0 10px}
.verdict ul{margin:0;padding-left:20px} .verdict li{margin:5px 0}
.kpis{display:flex;flex-wrap:wrap;gap:10px;margin:12px 0}
.kpi{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:10px 14px;min-width:150px;flex:1}
.kpi b{display:block;font-size:22px} .kpi span{color:var(--mut);font-size:13px}
.scroll{overflow-x:auto;-webkit-overflow-scrolling:touch;max-width:100%}
table{border-collapse:collapse;width:100%;font-size:13.5px}
th,td{border-bottom:1px solid var(--line);padding:6px 8px;text-align:left;vertical-align:top}
th{font-weight:600;color:var(--mut);font-size:12.5px;background:var(--bg)}
td.n{text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap} tr.top td{background:var(--soft)}
.chip{display:inline-block;border:1px solid var(--line);border-radius:99px;padding:0 8px;font-size:12px;color:var(--mut);white-space:nowrap}
.fam{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px 16px;margin:12px 0}
.fam .t{color:var(--mut);margin:4px 0 8px} .fam h3{margin:0}
pre{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:10px 12px;overflow-x:auto;line-height:1.45;margin:8px 0}
details.card{background:var(--card);border:1px solid var(--line);border-radius:10px;margin:10px 0}
details.card>summary{cursor:pointer;padding:12px 16px;list-style:none;display:flex;flex-wrap:wrap;gap:8px 12px;align-items:baseline}
details.card>summary::-webkit-details-marker{display:none}
details.card>summary::before{content:"▸";color:var(--mut)} details.card[open]>summary::before{content:"▾"}
details.card .body{padding:0 16px 14px} .card .nm{font-weight:650} .card .sc{font-variant-numeric:tabular-nums;color:var(--acc);font-weight:650}
.card .ol{color:var(--mut);flex-basis:100%;font-size:13.5px;margin-left:18px}
details.win{border:2px solid var(--acc)}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:6px 18px} @media (max-width:760px){.grid2{grid-template-columns:1fr}}
dl{margin:6px 0} dt{font-weight:600;font-size:13px;color:var(--mut)} dd{margin:0 0 6px}
svg.dia{min-width:600px;width:100%;height:auto} svg.fmap{min-width:720px;width:100%;height:auto}
svg text{fill:var(--fg)} .nl{font-size:11.5px} .kl{font-size:9.5px;fill:var(--mut)!important;text-transform:uppercase;letter-spacing:.06em}
.el{font-size:9.5px;fill:var(--mut)!important;font-family:ui-monospace,Menlo,monospace} .ct{font-size:13px;fill:var(--mut)!important;font-weight:600}
.ft{font-size:13.5px;font-weight:650} .fs{font-size:13.5px;font-weight:650;fill:var(--acc)!important} .fm{font-size:12px;fill:var(--mut)!important} .lk{font-size:10.5px;fill:var(--acc)!important}
.fgwrap{overflow:auto;max-height:82vh;border:1px solid var(--line);border-radius:10px;background:var(--card)}
table.fg{font-size:12.5px;width:auto;border-collapse:separate;border-spacing:0}
table.fg th,table.fg td{border-bottom:1px solid var(--line);padding:4px 6px;text-align:center;white-space:nowrap}
table.fg thead th{position:sticky;top:0;z-index:2;background:var(--card);writing-mode:vertical-rl;transform:rotate(180deg);height:132px;text-align:left;font-size:12px;padding:8px 4px}
table.fg th.f,table.fg td.f{position:sticky;left:0;z-index:1;background:var(--card);text-align:left;white-space:normal;min-width:210px;max-width:250px}
table.fg thead th.f{z-index:3;writing-mode:horizontal-tb;transform:none;vertical-align:bottom}
table.fg td.bam,table.fg th.bam{background:var(--bam)} table.fg tr.g td{background:var(--soft);font-weight:650;text-align:left;position:sticky;left:0}
table.fg tr.tell td.f{font-weight:650} table.fg td.cnt{color:var(--mut);font-variant-numeric:tabular-nums}
.yes{color:var(--yes);font-weight:700} .partial{color:var(--par)} .no{color:var(--no)} .unknown{color:var(--unk)}
.legend{color:var(--mut);font-size:13px;margin:6px 0} .src{font-size:12.5px;color:var(--mut)} .src li{margin:2px 0;word-break:break-word}
.foot{color:var(--mut);font-size:12.5px;margin-top:40px}
"""


def cell(v: str, note: str, srcs: list[int], listing: list[tuple[str, str]]) -> str:
    cites = "; ".join(f"[{n}] {listing[n - 1][0]}" for n in srcs if 0 < n <= len(listing))
    tip = f"{v}: {note}" + (f" — {cites}" if cites else "")
    return f'<td class="{v}" title="{esc(tip)}">{SYM.get(v, "?")}</td>'


def render_html() -> str:
    order = ranked()
    remap, listing = global_sources(order)
    for f in FAMILIES:
        check_python(f"family {f['id']}", f["canonical"])
    for slug in order:
        check_python(slug, STACKS[slug]["pseudocode"])
    winner = order[0]
    zoox = next(i for i, (_, u) in enumerate(listing, 1) if "US12024192" in u)
    layers = next(i for i, (_, u) in enumerate(listing, 1) if "catalog-object-model" in u)
    parts: list[str] = []
    a = parts.append
    a('<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">')
    a(f'<title>Observability Domain Models</title><style>{CSS}</style></head><body><main>')
    a('<h1>Robot observability: domain models compared</h1>')
    a('<p class="sub">24 stacks, each read from its SDK source or spec on 2026-12-07: types and functions as Python pseudocode, '
      'grouped into families, ranked for BAM, and a features x stacks grid. Companion to the '
      f'<code>observability-prior-art-2026-12-07.html</code> report and the vault note <i>{esc(NOTE_TITLE)}</i>.</p>')
    # verdict
    a('<section class="verdict">')
    a(f'<p class="h">{esc(HEADLINE)}</p><ul>')
    for head, body in VERDICT_POINTS:
        a(f'<li><b>{esc(head)}.</b> {esc(body)}</li>')
    a('</ul></section>')
    n_yes = {k: sum(STACKS[s]["features"][k]["v"] == "yes" for s in order) for _, k, _ in FEATURES}
    a('<div class="kpis">')
    for big, small in [(str(len(order)), "stacks read from source"), (str(len(FAMILIES)), "families, 3 shapes underneath"),
                       (f"{total(winner):.2f}", f"{STACKS[winner]['short']}: top weighted score"),
                       (f"{n_yes['determinism']} / {len(order)}", "guarantee deterministic replay"),
                       (f"{n_yes['device_timeline']} / {len(order)}", "ship a device timeline")]:
        a(f'<div class="kpi"><b>{esc(big)}</b><span>{esc(small)}</span></div>')
    a('</div>')
    # family map
    a('<h2 id="families">Families: how many distinct models exist</h2>')
    a('<p>Each family is defined by one test. The score is its best member\'s (the one you would copy). How families feed each other is listed '
      'under the map; the two outlined families are the Foxglove stack.</p>')
    a(f'<div class="scroll">{svg_family_map()}</div>')
    a('<p class="legend">How they feed each other: ' + "; ".join(f"<b>{esc(x)}</b> → {esc(y)}: {esc(z)}" for x, y, z in FAMILY_LINKS) + '.</p>')
    for f in sorted(FAMILIES, key=lambda f: -family_score(f)):
        members = " ".join(f'<span class="chip">{esc(STACKS[s]["short"])} {total(s):.2f}</span>' for s in sorted(f["members"], key=lambda s: -total(s)))
        a(f'<div class="fam"><h3>{esc(f["name"])} <span class="chip">{family_score(f):.2f}</span> <span class="chip">{esc(f["meta"])}</span></h3>')
        a(f'<p class="t"><b>Test:</b> {esc(f["test"])} <b>For BAM:</b> {esc(f["why"])}</p><div>{members}</div>')
        a(f'<details><summary class="legend">canonical pseudocode</summary><pre>{esc(f["canonical"])}</pre></details></div>')
    # ranking
    a('<h2 id="ranking">Ranking</h2>')
    a('<p>Criteria and weights first (set for BAM\'s situation), then each stack scored 1-5 per criterion. Weighted total on a 1-5 scale.</p>')
    a('<div class="scroll"><table><thead><tr><th>Criterion</th><th>Weight</th><th>What it asks</th></tr></thead><tbody>')
    for _, label, w, why in CRITERIA:
        a(f'<tr><td>{esc(label)}</td><td class="n">{w}</td><td>{esc(why)}</td></tr>')
    a('</tbody></table></div><div class="scroll" style="margin-top:14px"><table><thead><tr><th>#</th><th>Stack</th><th>Family</th>')
    for _, label, w, _ in CRITERIA:
        a(f'<th>{esc(label)} <span class="chip">{w}</span></th>')
    a('<th>Total</th><th>Why</th></tr></thead><tbody>')
    fam_name = {f["id"]: f["name"] for f in FAMILIES}
    for i, slug in enumerate(order, 1):
        marks, why = SCORES[slug]
        cls = ' class="top"' if i <= 3 else ""
        a(f'<tr{cls}><td class="n">{i}</td><td><a href="#s-{slug}">{esc(STACKS[slug]["short"])}</a></td><td>{esc(fam_name[FAMILY_OF[slug]])}</td>')
        a("".join(f'<td class="n">{m}</td>' for m in marks))
        a(f'<td class="n"><b>{total(slug):.2f}</b></td><td>{esc(why)}</td></tr>')
    a('</tbody></table></div>')
    # challenges
    a('<h2 id="copy">The stack to copy, and what it leaves out</h2>')
    a(f'<p><b>Copy {esc(STACKS[winner]["name"])} whole</b>, MCAP included. The smallest cohesive combination is: MCAP '
      '(file) + Foxglove SDK verbs (open_mcap, Channel.log, MCAPWriter.close) + Foxglove Data Platform nouns and verbs '
      '(Device, Recording, Session, Event, EventType, Episode; upload_data, get_coverage, get_events, download_data) + '
      'Foxglove or Lichtblick as the viewer. Rerun stays a viewer backend, behind the data recorder. Where it falls short:</p><ul>')
    for head, body in CHALLENGES:
        body = body.replace("[R]", f"[{layers}]").replace("[Z]", f"[{zoox}]")
        a(f'<li><b>{esc(head)}.</b> {esc(body)}</li>')
    a('</ul>')
    # rosetta
    a('<h3>Your words, their names</h3><div class="scroll"><table><thead><tr><th>Yours</th>')
    a("".join(f'<th>{esc(STACKS[c]["short"] if c in STACKS else c)}</th>' for c in ROSETTA_COLS) + '</tr></thead><tbody>')
    for word, row in ROSETTA:
        a(f'<tr><td><b>{esc(word)}</b></td>' + "".join(f'<td>{esc(x)}</td>' for x in row) + '</tr>')
    a('</tbody></table></div>')
    # grid
    a('<h2 id="grid">Feature grid</h2>')
    a('<p class="legend">Features as rows, stacks as columns (ranked order), BAM today first. ✓ yes · ◐ partial · ✗ no · ? unknown. '
      'Hover a cell for the reason and its source. Bold rows are the five that separate the field most sharply.</p>')
    a('<div class="fgwrap"><table class="fg"><thead><tr><th class="f">Feature</th><th class="bam">BAM today</th>')
    a("".join(f'<th>{esc(STACKS[s]["short"])}</th>' for s in order) + '<th>✓ count</th></tr></thead><tbody>')
    for group in GROUPS:
        a(f'<tr class="g"><td colspan="{len(order) + 3}">{esc(group)}</td></tr>')
        for g, key, label in FEATURES:
            if g != group:
                continue
            tell = ' class="tell"' if key in TELLING else ""
            bv, bn = BAM_TODAY[key]
            a(f'<tr{tell}><td class="f">{esc(label)}</td>')
            a(f'<td class="bam {bv}" title="{esc(bv + ": " + bn)}">{SYM[bv]}</td>')
            for s in order:
                c = STACKS[s]["features"][key]
                a(cell(c["v"], c["note"], [remap[s].get(n, 0) for n in c.get("src", [])], listing))
            a(f'<td class="cnt">{n_yes[key]}</td></tr>')
    a('</tbody></table></div>')
    # cards
    a('<h2 id="stacks">Per stack</h2><p>Ranked order. The winner is open; every other card opens on click. '
      'Pseudocode uses the vendor\'s exact names; numbers in comments point to the source index at the bottom.</p>')
    for i, slug in enumerate(order, 1):
        d = STACKS[slug]
        opened = " open" if slug == winner else ""
        win = " win" if slug == winner else ""
        a(f'<details class="card{win}" id="s-{slug}"{opened}><summary><span class="nm">{i}. {esc(d["name"])}</span>'
          f'<span class="sc">{total(slug):.2f}</span><span class="chip">{esc(fam_name[FAMILY_OF[slug]])}</span>'
          f'<span class="chip">{esc(d["open_source"])} open · copy whole: {esc(d["copyable_whole"])}</span>'
          f'<span class="ol">{esc(d["one_line"])}</span></summary><div class="body">')
        a(f'<p><b>Model:</b> {esc(d["model_shape"])}<br><b>Status:</b> {esc(d["status"])}<br><b>Licence:</b> {esc(d["licence"])}</p>')
        a(f'<div class="scroll">{svg_stack(slug)}</div>')
        a('<div class="grid2"><dl>')
        for k in ("recording", "episode", "chunk", "clip", "timeline"):
            a(f'<dt>{k}</dt><dd>{esc(renumber(d["concepts"][k], remap[slug]))}</dd>')
        a('</dl><dl>')
        a(f'<dt>cohesion {d["cohesion"]["score"]}/5</dt><dd>{esc(d["cohesion"]["note"])}</dd>')
        a(f'<dt>copy it whole: {esc(d["copyable_whole"])}</dt><dd>{esc(d["copyable_note"])}</dd>')
        a(f'<dt>maturity {d["maturity"]["score"]}/5</dt><dd>{esc(d["maturity"]["note"])}</dd>')
        a(f'<dt>uncertain</dt><dd>{esc(d["uncertainties"])}</dd></dl></div>')
        a('<h3>Types</h3><div class="scroll"><table><tbody>')
        for t in d["types"]:
            a(f'<tr><td><code>{esc(t["name"])}</code></td><td>{esc(t["role"])}</td></tr>')
        a('</tbody></table></div><h3>Functions, mapped to your verbs</h3><div class="scroll"><table><tbody>')
        for fn in d["functions"]:
            a(f'<tr><td><code>{esc(fn["vendor"])}</code></td><td><span class="chip">{esc(fn["his_verb"])}</span></td></tr>')
        a('</tbody></table></div>')
        a(f'<details><summary class="legend">pseudocode ({len(d["pseudocode"].splitlines())} lines, parses)</summary>'
          f'<pre>{esc(stack_pseudocode(slug, remap))}</pre></details>')
        a('</div></details>')
    # sources
    a('<h2 id="sources">Source index</h2><ol class="src">')
    for title, url in listing:
        a(f'<li><a href="{esc(url)}">{esc(title)}</a> <span>{esc(url)}</span></li>')
    a('</ol>')
    a(f'<p class="foot">Built by <code>data_recorder/docs/build_domain_models_report.py</code> on 2026-12-07 (Claude Code, Opus 5.5). '
      f'Evidence from vendor SDK source and docs read that day; unverified points are listed per card.</p>')
    a('</main></body></html>')
    return "".join(parts)


# ------------------------------------------------------------------------------------------------------------ note
def md_cell(v: str) -> str:
    return SYM.get(v, "?")


def md_escape(text: str) -> str:
    return text.replace("|", "\\|").replace("\n", " ")


def link(n: int, listing: list[tuple[str, str]]) -> str:
    return f"[{n}]({listing[n - 1][1]})"


def render_note() -> str:
    order = ranked()
    remap, listing = global_sources(order)
    winner = order[0]
    zoox = next(i for i, (_, u) in enumerate(listing, 1) if "US12024192" in u)
    layers = next(i for i, (_, u) in enumerate(listing, 1) if "catalog-object-model" in u)
    fam_name = {f["id"]: f["name"] for f in FAMILIES}
    n_yes = {k: sum(STACKS[s]["features"][k]["v"] == "yes" for s in order) for _, k, _ in FEATURES}
    out: list[str] = []
    w = out.append
    w("---\ndate created: 2026-12-07\nfamiliarity: Created by AI\ntype: research\n"
      "tags: [robotics, observability, data-recorder, domain-model, prior-art, research, BAM]\n"
      "agent: Claude Code\nai model: Opus 5.5 (claude-opus-5-5)\n"
      f'report: "{OUT}"\n'
      'builder: "/home/bam/data_recorder/docs/build_domain_models_report.py"\n---\n')
    w(f"> [!note]- AI: domain-model atlas of robot-observability prior art, asked for in [[Daily Note - Dec 7 2026]] "
      "(\"for each of the prior arts… a summary of their domain model… group… rank… a feature list\"). Claude Code, Opus 5.5, Dec 7\n"
      f"> - **Verdict:** {len(FAMILIES)} families, 3 shapes underneath; copy the **Foxglove stack** (MCAP + Data Platform nouns) whole, {total(winner):.2f}/5, first of {len(order)}.\n"
      f"> - **How it was built:** six parallel research agents read each stack's SDK source (PyPI wheels, GitHub) and docs on Dec 7 and wrote one pseudocode file + one cited JSON per stack; I grouped, scored and wrote this. Every pseudocode block parses (`ast.parse`, checked at build time). This note and the HTML report are generated from the same data by `data_recorder/docs/build_domain_models_report.py --note`.\n"
      f"> - **Report:** `{OUT}` (family map, ranking, collapsible per-stack cards with block diagrams, sticky feature grid with a cited tooltip per cell).\n"
      f"> - **Builds on:** [[{PRIOR_ART}]] (entry list), [[Robot Data — Core Types and Functions, Three Proposals (2026-12-07)]] (which reached the same pick from the report alone; this note adds the source-level evidence), [[Robot Data — Pipeline Stages and Their Domain Models (2026-12-07)]], [[Robot Data — Three Ways to Slice the Domain (2026-12-07)]].\n"
      "> - **Prior-art note re-read at finalising (12:15):** its second pass (Freedom guides, Actuate talks, ReductStore, ThingsBoard, LeRobot/RLDS, Open-RMF) had not landed yet; all of those with a public API are covered here from source; Actuate's talks expose no API, so they are not a column.\n"
      "> - **Verify:** scores are my judgement against the weights shown; cells marked ? had no evidence; per-stack uncertainties are listed under each stack.\n\n")
    w(f"# {NOTE_TITLE}\n\n")
    w(f"**{HEADLINE}**\n\n")
    for head, body in VERDICT_POINTS:
        w(f"- **{head}.** {body}\n")
    w("\n**Five rows of the feature grid that say the most** (✓ count out of 24):\n")
    for key in TELLING:
        label = next(l for _, k, l in FEATURES if k == key)
        yes = [STACKS[s]["short"] for s in order if STACKS[s]["features"][key]["v"] == "yes"]
        w(f"- **{label}:** {n_yes[key]} ({', '.join(yes) or 'none'}): {TELLING_NOTE[key]}. BAM today {md_cell(BAM_TODAY[key][0])} — {BAM_TODAY[key][1]}.\n")
    w("\n---\n\n## Ranking\n\n**Criteria first** (weights for BAM's situation; your Dec 7 \"cohesion… for free if you just copy entirely one stack\" puts cohesion + copy-whole at 35):\n\n")
    w("| Criterion | Weight | What it asks |\n|---|---|---|\n")
    for _, label, wt, why in CRITERIA:
        w(f"| {label} | {wt} | {why} |\n")
    w("\n| # | Stack | Family | " + " | ".join(f"{l} ({wt})" for _, l, wt, _ in CRITERIA) + " | **Total** | Why |\n")
    w("|---|---|---|" + "---|" * len(CRITERIA) + "---|---|\n")
    for i, slug in enumerate(order, 1):
        marks, why = SCORES[slug]
        name = f"**{STACKS[slug]['short']}**" if i <= 3 else STACKS[slug]["short"]
        w(f"| {i} | {name} | {fam_name[FAMILY_OF[slug]]} | " + " | ".join(str(m) for m in marks) + f" | **{total(slug):.2f}** | {md_escape(why)} |\n")
    w("\n**Families ranked** (a family scores as its best member):\n\n| # | Family | Shape | Score | Members |\n|---|---|---|---|---|\n")
    for i, f in enumerate(sorted(FAMILIES, key=lambda f: -family_score(f)), 1):
        mem = ", ".join(f"{STACKS[s]['short']} {total(s):.2f}" for s in sorted(f["members"], key=lambda s: -total(s)))
        w(f"| {i} | {f['name']} | {f['meta']} | {family_score(f):.2f} | {mem} |\n")
    w("\n## The stack to copy, and what it leaves out\n\n")
    w(f"**Copy {STACKS[winner]['name']} whole, MCAP included.** Smallest cohesive combination: MCAP (file) + Foxglove SDK verbs "
      "(`open_mcap`, `Channel.log`, `MCAPWriter.close`) + Foxglove Data Platform nouns and verbs (`Device`, `Recording`, `Session`, `Event`, "
      "`EventType`, `Episode`; `upload_data`, `get_coverage`, `get_events`, `download_data`) + Foxglove or [[Lichtblick (SOFTWARE)|Lichtblick]] as the viewer. "
      "[[Rerun.io (SOFTWARE)|Rerun]] stays a viewer backend behind the data recorder (Dec 4 rule: no `rr.log` in main code). "
      "**Challenging the brief:** copying one stack whole does not cover everything you want:\n\n")
    for head, body in CHALLENGES:
        body = body.replace("[R]", link(layers, listing)).replace("[Z]", link(zoox, listing))
        w(f"- **{head}.** {body}\n")
    w("\n### Your words, their names\n\n| Yours | " + " | ".join(STACKS[c]["short"] if c in STACKS else c for c in ROSETTA_COLS) + " |\n")
    w("|---|" + "---|" * len(ROSETTA_COLS) + "\n")
    for word, row in ROSETTA:
        w(f"| **{word}** | " + " | ".join(md_escape(x) for x in row) + " |\n")
    w("\n---\n\n## Families\n\n")
    w("```mermaid\nflowchart LR\n")
    for f in FAMILIES:
        mem = ", ".join(STACKS[s]["short"] for s in f["members"])
        w(f'  {f["id"]}["{f["name"]} ({family_score(f):.2f})<br/>{mem}"]\n')
    w('  file -- "files uploaded into" --> hub\n  ecs -- "imports MCAP" --> file\n  hub -- "episodes exported" --> episode\n'
      '  blob -- "stores MCAP slices" --> file\n  ops -- "Resource header, coded events" --> file\n```\n\n')
    for f in sorted(FAMILIES, key=lambda f: -family_score(f)):
        mem = ", ".join(f"[[#{STACKS[s]['short']}]]" for s in sorted(f["members"], key=lambda s: -total(s)))
        w(f"### {f['name']} ({family_score(f):.2f})\n\n- **Test:** {f['test']}\n- **Shape:** {f['meta']}\n- **For BAM:** {f['why']}\n- **Members:** {mem}\n\n")
        w(f"```python\n{f['canonical'].rstrip()}\n```\n\n")
    w("---\n\n## Per stack\n\nRanked order. Pseudocode keeps each vendor's exact type, field and verb names; `# -> his verb:` maps each verb to yours; `[n]` points to the [[#Source Index]].\n\n")
    wiki = {"foxglove": "[[Foxglove (SOFTWARE) (ORG)]]", "rerun": "[[Rerun.io (SOFTWARE)]]", "reductstore": "[[ReductStore - Evaluation for BAM Data Strategy]]",
            "formant": "[[Formant (ORG)]]", "inorbit": "[[InOrbit (ORG)]]", "viam": "[[Viam (SOFTWARE)]]", "transitive": "[[Transitive Robotics (ORG)]]",
            "flowstate": "[[Intrinsic Flowstate (SOFTWARE)]]", "groot2": "[[Groot2 (SOFTWARE)]], [[BehaviorTree.CPP (SOFTWARE)]]",
            "thingsboard": "[[ThingsBoard (SOFTWARE)]]", "otel": "[[C - OpenTelemetry (GenAI Tracing)]]", "freedom": "[[MOC - Freedom Robotics Guides]]"}
    for i, slug in enumerate(order, 1):
        d = STACKS[slug]
        cites = ", ".join(link(remap[slug][s["n"]], listing) for s in d["sources"])
        w(f"### {d['short']}\n\n**{i}. {d['name']}** — {total(slug):.2f}/5 · {fam_name[FAMILY_OF[slug]]}"
          + (f" · vault: {wiki[slug]}" if slug in wiki else "") + "\n\n")
        w(f"- **Model:** {d['model_shape']}\n- **Status / licence:** {d['status']}; {d['licence']}\n"
          f"- **Copy it whole:** {d['copyable_whole']} — {d['copyable_note']}\n- **Cohesion {d['cohesion']['score']}/5:** {d['cohesion']['note']}\n")
        for k in ("recording", "episode", "chunk", "clip", "timeline"):
            w(f"- **{k}:** {renumber(d['concepts'][k], remap[slug])}\n")
        w(f"- **Uncertain:** {d['uncertainties']}\n- **Sources:** {cites}\n\n")
        w("| Function | Your verb |\n|---|---|\n")
        for fn in d["functions"]:
            w(f"| `{md_escape(fn['vendor'])}` | {fn['his_verb']} |\n")
        w(f"\n```python\n{stack_pseudocode(slug, remap).rstrip()}\n```\n\n")
    w("---\n\n## Feature grid\n\n✓ yes · ◐ partial · ✗ no · ? unknown. Columns in ranked order; the HTML report has a cited tooltip on every cell.\n\n")
    w("| Feature | BAM today | " + " | ".join(STACKS[s]["short"] for s in order) + " | ✓ |\n")
    w("|---|---|" + "---|" * len(order) + "---|\n")
    for group in GROUPS:
        w(f"| **{group}** |" + " |" * (len(order) + 2) + "\n")
        for g, key, label in FEATURES:
            if g != group:
                continue
            lab = f"**{label}**" if key in TELLING else label
            w(f"| {lab} | {md_cell(BAM_TODAY[key][0])} | " + " | ".join(md_cell(STACKS[s]["features"][key]["v"]) for s in order) + f" | {n_yes[key]} |\n")
    w("\n## Related\n\n- **This round:** [[Daily Note - Dec 7 2026]] · [[" + PRIOR_ART + "]] · [[Robot Data — Core Types and Functions, Three Proposals (2026-12-07)]] · "
      "[[Robot Data — Pipeline Stages and Their Domain Models (2026-12-07)]] · [[Robot Data — Three Ways to Slice the Domain (2026-12-07)]] · "
      "[[First-Class Observability — Where It Stands (2026-12-07)]] · [[MOC - Data Recorder]]\n"
      "- **Earlier decisions:** [[Foxglove vs Rerun — Logging Boundary and Backend Decision (Deep Research, 2026-07-21)]] · [[Activity Log — One Stream, Two Channels (2026-10-23)]]\n"
      "- **Concepts:** [[C - Domain Driven Design]] · [[C - Functional Core Imperative Shell]] · [[C - Event Sourcing]] · [[C - Deterministic Replay (Input Log, Lockstep, Checksums)]] · "
      "[[C - Omniscient Debugging (Record Once, Step Backwards)]] · [[C - Flight Recorder Debugging (Save the Last 30 Seconds, Not the Next)]] · [[C - Ring Buffer (FIFO) Data Retention]]\n\n")
    w("# Source Index\n\n")
    for n, (title, url) in enumerate(listing, 1):
        w(f"{n}. [{md_escape(title)}]({url})\n")
    return "".join(out)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--note", type=Path, help="also write the vault note (markdown) to this path")
    args = parser.parse_args()
    page = render_html()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(page, encoding="utf-8")
    print(f"wrote {args.out} ({len(page.encode()) / 1024:.0f} KB)")
    if args.note:
        args.note.write_text(render_note(), encoding="utf-8")
        print(f"wrote {args.note}")


# ===================================================================================================================== data
# One entry per stack, as written by the research agents on 2026-12-07 (JSON fields + the pseudocode file).
STACKS: dict[str, dict] = {'fleetwise': {'slug': 'fleetwise',
               'name': 'AWS IoT FleetWise',
               'url': 'https://aws.amazon.com/iot-fleetwise/',
               'one_line': 'AWS managed service that defines a vehicle signal schema, decodes CAN/OBD/ROS2 on an edge '
                           "agent, and runs server-pushed 'campaigns' that collect chosen signals on time- or "
                           'condition-based triggers into S3/Timestream/MQTT.',
               'model_shape': 'signal catalog -> model manifest -> decoder manifest -> vehicle/fleet; Campaign = '
                              '(signals x collection scheme x spool partitions x destination)',
               'status': 'closed to new customers (2026-04-30); existing customers continue, security fixes only, no '
                         'new features',
               'licence': 'Edge Agent (aws-iot-fleetwise-edge, C++) Apache-2.0; cloud service proprietary AWS',
               'open_source': 'partial',
               'copyable_whole': 'no',
               'copyable_note': 'The edge agent is open source but takes its collection schemes from the cloud control '
                                'plane; catalog/campaign service is AWS-only and closed to new accounts. The campaign '
                                'schema itself is fully documented and copyable as a data model.',
               'cohesion': {'score': 4,
                            'note': 'fullyQualifiedName signal names run catalog -> decoder -> campaign -> delivered '
                                    'rows; after delivery the vocabulary becomes S3 objects / Timestream tables.'},
               'maturity': {'score': 3,
                            'note': 'GA 2022, API 2021-06-17 stable; now closed to new customers, frozen features.'},
               'family_guess': 'device-signal fleet telemetry with server-pushed edge collection policies (campaigns)',
               'types': [{'name': 'SignalCatalog / Node (Branch, Sensor, Actuator, Attribute, CustomStruct)',
                          'role': 'VSS-style tree of typed signals by fullyQualifiedName, dataType, unit, min/max',
                          'src': [1]},
                         {'name': 'ModelManifest', 'role': 'subset of catalog nodes for one vehicle model', 'src': [1]},
                         {'name': 'DecoderManifest / SignalDecoder / NetworkInterface',
                          'role': 'maps bus data (CAN_SIGNAL, OBD_SIGNAL, MESSAGE_SIGNAL=ROS2 topic, CUSTOM) to '
                                  'catalog signals',
                          'src': [1]},
                         {'name': 'Vehicle',
                          'role': 'one device: vehicleName, model + decoder manifest, attributes',
                          'src': [1]},
                         {'name': 'Fleet', 'role': 'group of vehicles on one signal catalog', 'src': [1]},
                         {'name': 'Campaign',
                          'role': 'collection policy: target, start/expiry, signalsToCollect, collectionScheme, '
                                  'postTriggerCollectionDuration, spoolingMode, priority, compression, dataPartitions, '
                                  'dataDestinationConfigs',
                          'src': [1, 2]},
                         {'name': 'ConditionBasedCollectionScheme',
                          'role': 'trigger: expression, minimumTriggerIntervalMs, triggerMode ALWAYS|RISING_EDGE, '
                                  'conditionLanguageVersion',
                          'src': [1]},
                         {'name': 'SignalInformation',
                          'role': 'per-signal cap: maxSampleCount, minimumSamplingIntervalMs, dataPartitionId',
                          'src': [1]},
                         {'name': 'DataPartition',
                          'role': 'edge spool partition: maximumSize, minimumTimeToLive, storageLocation, upload '
                                  'expression',
                          'src': [1]},
                         {'name': 'StateTemplate',
                          'role': 'last-known-state signal set (Get/Create/UpdateStateTemplate)',
                          'src': [1]}],
               'functions': [{'vendor': 'CreateSignalCatalog(name, nodes)', 'his_verb': 'other', 'src': [1]},
                             {'vendor': 'CreateModelManifest(name, nodes, signalCatalogArn)',
                              'his_verb': 'other',
                              'src': [1]},
                             {'vendor': 'CreateDecoderManifest(name, modelManifestArn, signalDecoders, '
                                        'networkInterfaces)',
                              'his_verb': 'other',
                              'src': [1]},
                             {'vendor': 'CreateVehicle / CreateFleet / AssociateVehicleFleet',
                              'his_verb': 'other',
                              'src': [1]},
                             {'vendor': 'CreateCampaign(...collectionScheme, signalsToCollect, dataPartitions, '
                                        'dataDestinationConfigs)',
                              'his_verb': 'record',
                              'src': [1, 2]},
                             {'vendor': 'UpdateCampaign(name, action=APPROVE|SUSPEND|RESUME|UPDATE)',
                              'his_verb': 'record',
                              'src': [1]},
                             {'vendor': 'edge agent spool TO_DISK + DataPartition.uploadOptions.expression',
                              'his_verb': 'upload',
                              'src': [1, 2]},
                             {'vendor': 'dataDestinationConfigs s3Config (JSON|PARQUET) / timestreamConfig / '
                                        'mqttTopicConfig',
                              'his_verb': 'save',
                              'src': [1]},
                             {'vendor': 'GetVehicleStatus / ListCampaigns / ListVehiclesInFleet',
                              'his_verb': 'find',
                              'src': [1]}],
               'concepts': {'recording': 'none as an object; a Campaign is a standing collection policy with '
                                         'startTime..expiryTime that yields triggered collection events [1][2]',
                            'episode': 'none [1]',
                            'chunk': 'edge spool files per DataPartition (size cap + minimum TTL); delivered as S3 '
                                     'objects (JSON/Parquet) or Timestream rows [1]',
                            'clip': 'the triggered collection window: condition fires (rising edge, min re-trigger '
                                    'interval) and collection continues postTriggerCollectionDuration ms; no '
                                    'pre-trigger window field in the API [1][2]',
                            'timeline': 'per-vehicle wall-clock signal time series in Timestream/S3; no cross-vehicle '
                                        'or per-run timeline object [1]'},
               'diagram': {'nodes': [{'id': 'bus', 'label': 'CAN / OBD / ROS2 topics', 'kind': 'edge'},
                                     {'id': 'agent',
                                      'label': 'FleetWise Edge Agent (decoder + campaign engine + spool)',
                                      'kind': 'process'},
                                     {'id': 'cloud',
                                      'label': 'FleetWise control plane (catalog, manifests, campaigns)',
                                      'kind': 'cloud'},
                                     {'id': 'dest', 'label': 'S3 (JSON/Parquet) / Timestream / MQTT', 'kind': 'store'},
                                     {'id': 'view', 'label': 'Grafana / Athena / own tools', 'kind': 'viewer'}],
                           'edges': [{'from': 'bus', 'to': 'agent', 'label': 'SignalDecoder (CreateDecoderManifest)'},
                                     {'from': 'cloud',
                                      'to': 'agent',
                                      'label': 'CreateCampaign / UpdateCampaign APPROVE'},
                                     {'from': 'agent',
                                      'to': 'dest',
                                      'label': 'collectionScheme trigger -> dataDestinationConfigs'},
                                     {'from': 'dest', 'to': 'view', 'label': 'query (outside FleetWise)'}]},
               'features': {'typed_schemas': {'v': 'yes',
                                              'note': 'signal catalog nodes with dataType, unit, min/max, structs',
                                              'src': [1]},
                            'multi_timelines': {'v': 'no',
                                                'note': 'single signal timestamp; no second time axis in API',
                                                'src': [1]},
                            'python_sdk': {'v': 'partial',
                                           'note': 'boto3 control-plane only; edge writes are C++ agent',
                                           'src': [1, 4]},
                            'events_spans': {'v': 'no',
                                             'note': 'triggers produce collections, no typed event span object',
                                             'src': [1]},
                            'run_metadata': {'v': 'partial',
                                             'note': 'vehicle attributes, campaign tags, dataExtraDimensions',
                                             'src': [1]},
                            'attachments': {'v': 'no',
                                            'note': 'no file/config attachment in campaign output',
                                            'src': [1]},
                            'ring_buffer': {'v': 'partial',
                                            'note': 'edge keeps signal history buffers; spool TO_DISK with TTL',
                                            'src': [1, 2]},
                            'event_capture': {'v': 'yes',
                                              'note': 'conditionBasedCollectionScheme + postTriggerCollectionDuration',
                                              'src': [1]},
                            'trigger_language': {'v': 'yes',
                                                 'note': 'event expressions with conditionLanguageVersion, also for '
                                                         'upload/fetch',
                                                 'src': [1, 2]},
                            'per_stream_rate': {'v': 'yes',
                                                'note': 'minimumSamplingIntervalMs and maxSampleCount per signal',
                                                'src': [1]},
                            'upload_on_demand': {'v': 'yes',
                                                 'note': 'DataPartition uploadOptions.expression holds data on edge '
                                                         'until true',
                                                 'src': [1]},
                            'retention': {'v': 'yes',
                                          'note': 'partition maximumSize + minimumTimeToLive; campaign expiryTime',
                                          'src': [1]},
                            'chunked_index': {'v': 'partial',
                                              'note': 'spool partitions on edge; indexing left to S3/Timestream',
                                              'src': [1]},
                            'open_format': {'v': 'partial',
                                            'note': 'delivered as JSON or Parquet; edge spool format internal',
                                            'src': [1]},
                            'device_timeline': {'v': 'no', 'note': 'no coverage view in service', 'src': []},
                            'signal_stats': {'v': 'no', 'note': 'none in API', 'src': [1]},
                            'query_language': {'v': 'partial',
                                               'note': 'via Timestream SQL / Athena, not FleetWise itself',
                                               'src': [1]},
                            'tag_search': {'v': 'partial',
                                           'note': 'resource tags + ListTagsForResource; no data search',
                                           'src': [1]},
                            'cross_session_timeline': {'v': 'no', 'note': 'no session concept', 'src': []},
                            'clip_export': {'v': 'no', 'note': 'no export-range API', 'src': [1]},
                            'viewer': {'v': 'no', 'note': 'no built-in data viewer in the API', 'src': [1]},
                            'layouts_as_data': {'v': 'no', 'note': 'n/a', 'src': []},
                            'live_and_history': {'v': 'no', 'note': 'n/a', 'src': []},
                            'multimodal': {'v': 'no',
                                           'note': 'signals only (vision-system ROS2 data was preview)',
                                           'src': [1]},
                            'playback': {'v': 'no', 'note': 'none', 'src': []},
                            'recompute': {'v': 'no', 'note': 'none', 'src': []},
                            'determinism': {'v': 'no', 'note': 'none', 'src': []},
                            'derived_layers': {'v': 'partial',
                                               'note': 'custom decoding / signal fetch actions compute on edge',
                                               'src': [1]},
                            'episodes': {'v': 'no', 'note': 'none', 'src': []},
                            'edge_agent': {'v': 'yes', 'note': 'aws-iot-fleetwise-edge C++ agent', 'src': [4]},
                            'fleet_registry': {'v': 'yes',
                                               'note': 'Vehicle, Fleet, AssociateVehicleFleet, vehicle attributes',
                                               'src': [1]},
                            'alerts': {'v': 'partial',
                                       'note': 'mqttTopicConfig delivery can drive IoT rules; no native alerts',
                                       'src': [1]},
                            'self_hostable': {'v': 'no', 'note': 'control plane AWS-only', 'src': [3]},
                            'open_source_core': {'v': 'partial', 'note': 'edge agent Apache-2.0 only', 'src': [4]}},
               'sources': [{'n': 1,
                            'title': 'botocore iotfleetwise service-2.json (API 2021-06-17, botocore 1.44.19)',
                            'url': 'https://github.com/boto/botocore/tree/develop/botocore/data/iotfleetwise/2021-06-17'},
                           {'n': 2,
                            'title': 'AWS IoT FleetWise developer guide - campaigns',
                            'url': 'https://docs.aws.amazon.com/iot-fleetwise/latest/developerguide/campaigns.html'},
                           {'n': 3,
                            'title': 'AWS IoT FleetWise availability change',
                            'url': 'https://docs.aws.amazon.com/iot-fleetwise/latest/developerguide/iotfleetwise-availability-change.html'},
                           {'n': 4,
                            'title': 'aws/aws-iot-fleetwise-edge (Apache-2.0)',
                            'url': 'https://github.com/aws/aws-iot-fleetwise-edge'}],
               'uncertainties': 'The availability page I read does not print the 2026-04-30 date; it comes from the '
                                'brief / vault note. Edge spool file format, pre-trigger history buffering and the '
                                "exact expression grammar were not read. 'Grafana/Athena' viewer node is the usual AWS "
                                'pattern, not part of the FleetWise API.',
               'short': 'FleetWise',
               'pseudocode': '"""AWS IoT FleetWise (closed to new customers 2026-04-30; existing customers continue, '
                             'no new features).\n'
                             '\n'
                             'Model shape: a signal catalog (VSS-style tree of fully-qualified signal names) -> model '
                             'manifest\n'
                             '(subset per vehicle model) -> decoder manifest (bus/ROS2 topic -> signal) -> vehicle -> '
                             'fleet;\n'
                             'a Campaign pushed to the edge agent says which signals to collect, on what time- or\n'
                             'condition-based scheme, how to spool/partition on disk, and where to deliver '
                             '(S3/Timestream/MQTT).\n'
                             '\n'
                             '[1] '
                             'https://github.com/boto/botocore/tree/develop/botocore/data/iotfleetwise/2021-06-17/service-2.json '
                             '(read from botocore 1.44.19)\n'
                             '[2] https://docs.aws.amazon.com/iot-fleetwise/latest/developerguide/campaigns.html\n'
                             '[3] '
                             'https://docs.aws.amazon.com/iot-fleetwise/latest/developerguide/iotfleetwise-availability-change.html\n'
                             '"""\n'
                             'from dataclasses import dataclass\n'
                             'from datetime import datetime\n'
                             'from typing import Any, List, Optional\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class Sensor:  # Node.sensor in a signal catalog [1]\n'
                             '    fullyQualifiedName: str   # e.g. "Vehicle.Arm.J1.Torque"\n'
                             '    dataType: str\n'
                             '    unit: str\n'
                             '    min: float\n'
                             '    max: float\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class SignalDecoder:  # decoder manifest entry: bus bytes -> catalog signal [1]\n'
                             '    fullyQualifiedName: str\n'
                             '    type: str                 # CAN_SIGNAL | OBD_SIGNAL | MESSAGE_SIGNAL (ROS2) | '
                             'CUSTOM_DECODING_SIGNAL\n'
                             '    interfaceId: str\n'
                             '    canSignal: Any            # messageId, startBit, length, factor, offset ...\n'
                             '    messageSignal: Any        # topicName, structuredMessage (ROS2)\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class SignalInformation:  # one entry of Campaign.signalsToCollect [1]\n'
                             '    name: str                 # wildcard signal name\n'
                             '    maxSampleCount: int\n'
                             '    minimumSamplingIntervalMs: int\n'
                             '    dataPartitionId: str\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class ConditionBasedCollectionScheme:  # [1]\n'
                             '    expression: str           # e.g. "$variable.`Vehicle.Speed` > 50.0"\n'
                             '    minimumTriggerIntervalMs: int\n'
                             '    triggerMode: str          # ALWAYS | RISING_EDGE\n'
                             '    conditionLanguageVersion: int\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class DataPartition:  # on-edge spool partition [1]\n'
                             '    id: str\n'
                             '    storageOptions: Any       # maximumSize{unit,value}, storageLocation, '
                             'minimumTimeToLive{unit,value}\n'
                             '    uploadOptions: Any        # expression, conditionLanguageVersion -> upload when '
                             'true\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class Campaign:  # CreateCampaignRequest [1]\n'
                             '    name: str\n'
                             '    signalCatalogArn: str\n'
                             '    targetArn: str            # vehicle or fleet\n'
                             '    startTime: datetime\n'
                             '    expiryTime: datetime\n'
                             '    postTriggerCollectionDuration: int   # ms after trigger\n'
                             '    spoolingMode: str         # OFF | TO_DISK\n'
                             '    priority: int\n'
                             '    signalsToCollect: List["SignalInformation"]\n'
                             '    collectionScheme: Any     # timeBasedCollectionScheme{periodMs} | '
                             'conditionBasedCollectionScheme\n'
                             '    dataDestinationConfigs: List[Any]    # s3Config{dataFormat JSON|PARQUET} | '
                             'timestreamConfig | mqttTopicConfig\n'
                             '    dataPartitions: List["DataPartition"]\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class Vehicle:  # CreateVehicleRequest [1]\n'
                             '    vehicleName: str\n'
                             '    modelManifestArn: str\n'
                             '    decoderManifestArn: str\n'
                             '    attributes: dict\n'
                             '\n'
                             '\n'
                             'def CreateSignalCatalog(name: str, nodes: list, description: Optional[str] = None, tags: '
                             'Optional[list] = None): ...  # -> his verb: other (declare schema)  [1]\n'
                             'def CreateModelManifest(name: str, nodes: List[str], signalCatalogArn: str): ...  # -> '
                             'his verb: other (schema subset)  [1]\n'
                             'def CreateDecoderManifest(name: str, modelManifestArn: str, signalDecoders: list, '
                             'networkInterfaces: list): ...  # -> his verb: other (decode)  [1]\n'
                             'def CreateVehicle(vehicleName: str, modelManifestArn: str, decoderManifestArn: str, '
                             'attributes: Optional[dict] = None): ...  # -> his verb: other (register)  [1]\n'
                             'def CreateFleet(fleetId: str, signalCatalogArn: str): ...  # -> his verb: other '
                             '(register)  [1]\n'
                             'def AssociateVehicleFleet(vehicleName: str, fleetId: str): ...  # -> his verb: other  '
                             '[1]\n'
                             'def CreateCampaign(name: str, signalCatalogArn: str, targetArn: str, collectionScheme: '
                             'Any, signalsToCollect: list, spoolingMode: str, postTriggerCollectionDuration: int, '
                             'dataDestinationConfigs: list, dataPartitions: list): ...  # -> his verb: record '
                             '(policy)  [1]\n'
                             'def UpdateCampaign(name: str, action: str): ...  # action APPROVE | SUSPEND | RESUME | '
                             'UPDATE -> his verb: record  [1]\n'
                             'def GetVehicleStatus(vehicleName: str): ...  # campaigns per vehicle -> his verb: find  '
                             '[1]\n'},
 'flowstate': {'slug': 'flowstate',
               'name': 'Intrinsic Flowstate structured logging',
               'url': 'https://flowstate.intrinsic.ai/docs/operate/store_transmit_and_access_data/structured_logging/producing_structured_logs/',
               'one_line': "Flowstate's on-prem DataLogger takes protobuf LogItems per event source, applies "
                           "per-source sync/retention/budget policies, and cuts time-window 'local recordings' (bags) "
                           'that upload to the cloud and open in a Replay visualizer.',
               'model_shape': 'event_source x protobuf LogItem (metadata + execution Context ids + payload), '
                              'per-source LogOptions by regex; recording = Bag (time window x event sources)',
               'status': 'active (Flowstate platform by Intrinsic/Alphabet; SDK repo pushed 2026-12-07)',
               'licence': 'SDK protos/clients Apache-2.0 (intrinsic-ai/sdk); DataLogger, BagPackager, Replay services '
                          'and Flowstate cloud are closed',
               'open_source': 'partial',
               'copyable_whole': 'no',
               'copyable_note': 'The full API surface (protos, C++ StructuredLoggingClient, Python StructuredLogs) is '
                                'open, but the logger server, bag packager, cloud dispatcher and Replay viewer run '
                                'only inside Flowstate. The data model is directly copyable.',
               'cohesion': {'score': 5,
                            'note': 'event_source + LogItem run unchanged from Log() to GetLogItems, bag '
                                    'EventSourceMetadata, cloud dispatcher and Replay filters.'},
               'maturity': {'score': 3,
                            'note': 'SDK public since 2023-08; platform in limited/commercial access; protos still '
                                    'adding fields (reserved churn visible).'},
               'family_guess': 'typed source-keyed log stream + policy + retroactive bag (file-of-channels with '
                               'server-side ring)',
               'types': [{'name': 'LogItem',
                          'role': 'one typed record: Metadata + Context + payload (oneof incl. google.protobuf.Any) + '
                                  'optional blob_payload',
                          'src': [1]},
                         {'name': 'LogItem.Metadata',
                          'role': 'uid, acquisition_time, name, event_source (stream key), workcell_name',
                          'src': [1]},
                         {'name': 'Context',
                          'role': 'execution ids: executive_session_id, executive_plan_id, executive_plan_action_id, '
                                  'skill_id, icon_session_id, labels',
                          'src': [7]},
                         {'name': 'LogOptions',
                          'role': 'policy per event_source regex: sync_active, max_buffer_byte_size, logging_budget '
                                  '(TokenBucketOptions), priority, retain_on_disk(+duration), retain_buffer_on_disk, '
                                  'precedence',
                          'src': [2]},
                         {'name': 'BagMetadata',
                          'role': 'a recording: bag_id, status, start_time, end_time, workcell_name, event_sources[], '
                                  'description, totals',
                          'src': [3]},
                         {'name': 'EventSourceMetadata',
                          'role': 'per-stream stats in a bag: type hints (intrinsic_typename, ros_typename), status, '
                                  'first/last_log_time, num_log_items, num_bytes',
                          'src': [3]},
                         {'name': 'BagRecord / BagFileReference',
                          'role': 'packaged bag file: file_path, file_byte_size, completion_time, expiry_time',
                          'src': [3, 4]},
                         {'name': 'DownsamplerOptions',
                          'role': 'read-time sampling_interval_time / sampling_interval_count',
                          'src': [2]},
                         {'name': 'FilterOptions (replay)',
                          'role': 'time_range, event_sources allow/deny regexes, downsamplers for visualization',
                          'src': [5]}],
               'functions': [{'vendor': 'DataLogger.Log(LogRequest{item}) / StructuredLoggingClient::Log, LogAsync / '
                                        'StructuredLogs.log',
                              'his_verb': 'log',
                              'src': [2, 6]},
                             {'vendor': 'DataLogger.SetLogOptions({regex: LogOptions}) / GetLogOptions',
                              'his_verb': 'record',
                              'src': [2]},
                             {'vendor': 'DataLogger.SyncAndRotateLogs(event_sources, sync_all, wait_for_flush)',
                              'his_verb': 'upload',
                              'src': [2]},
                             {'vendor': 'DataLogger.ListLogSources / GetMostRecentItem',
                              'his_verb': 'find',
                              'src': [2]},
                             {'vendor': 'DataLogger.GetLogItems(Query{event_source, start_time, end_time, '
                                        'downsampler_options, filter_labels}) / StructuredLogs.query, '
                                        'query_for_time_range, EventSourceReader.read',
                              'his_verb': 'find',
                              'src': [2, 6]},
                             {'vendor': 'DataLogger.CreateLocalRecording(start_time, end_time, description, '
                                        'event_sources_to_record)',
                              'his_verb': 'record',
                              'src': [2, 6]},
                             {'vendor': 'DataLogger.ListLocalRecordings / GetLocalRecording',
                              'his_verb': 'find',
                              'src': [2]},
                             {'vendor': 'BagPackager.GenerateBag(bag_id | cloud_log_items) / RegisterBag',
                              'his_verb': 'save',
                              'src': [4]},
                             {'vendor': 'BagPackager.GetBag(bag_id, with_signed_url)',
                              'his_verb': 'download',
                              'src': [4]},
                             {'vendor': 'LogDispatcher.PutLogItems / GetCloudLogItems / LoadCloudLogItems',
                              'his_verb': 'upload',
                              'src': [8]},
                             {'vendor': 'Replay.VisualizeRecording(recording_id, visualization_options) -> url',
                              'his_verb': 'view',
                              'src': [5]}],
               'concepts': {'recording': "Bag/'local recording': created retroactively by "
                                         'CreateLocalRecording(start_time, end_time, event_sources_to_record) over '
                                         'what the logger already holds; status UPLOAD_PENDING -> UPLOADING -> '
                                         'UPLOADED/COMPLETED [2][3]',
                            'episode': 'none as a type; Context carries executive_session_id / executive_plan_id / '
                                       'skill_id, which play the episode/step role [7]',
                            'chunk': 'LogItem batches rotated by SyncAndRotateLogs; dispatcher has ListLogBatches; bag '
                                     'files via BagFileReference [2][8][3]',
                            'clip': 'a time range is the recording itself (start_time..end_time over event sources); '
                                    'GetLogItems and replay FilterOptions also take time ranges [2][5]',
                            'timeline': 'one workcell wall-clock (acquisition_time) across all event sources; '
                                        'recordings are windows on it, and cloud bags can be generated from any cloud '
                                        'time range (CloudLogItemsReference) [1][4]'},
               'diagram': {'nodes': [{'id': 'src', 'label': 'skills / ICON / services (event sources)', 'kind': 'edge'},
                                     {'id': 'logger',
                                      'label': 'on-prem DataLogger (buffer, timescaledb retention)',
                                      'kind': 'process'},
                                     {'id': 'rec', 'label': 'local recording (BagMetadata)', 'kind': 'store'},
                                     {'id': 'cloud', 'label': 'LogDispatcher cloud + BagPackager', 'kind': 'cloud'},
                                     {'id': 'replay', 'label': 'Replay visualizer', 'kind': 'viewer'}],
                           'edges': [{'from': 'src', 'to': 'logger', 'label': 'Log(LogItem)'},
                                     {'from': 'logger',
                                      'to': 'rec',
                                      'label': 'CreateLocalRecording(start_time, end_time)'},
                                     {'from': 'logger', 'to': 'cloud', 'label': 'sync_active / SyncAndRotateLogs'},
                                     {'from': 'rec', 'to': 'cloud', 'label': 'upload -> GenerateBag'},
                                     {'from': 'cloud', 'to': 'replay', 'label': 'VisualizeRecording(recording_id)'}]},
               'features': {'typed_schemas': {'v': 'yes',
                                              'note': 'protobuf payload oneof + Any; bag type hints incl. ros_typename',
                                              'src': [1, 3]},
                            'multi_timelines': {'v': 'partial',
                                                'note': 'acquisition_time plus execution ids (session/plan/action) in '
                                                        'Context',
                                                'src': [1, 7]},
                            'python_sdk': {'v': 'yes',
                                           'note': 'intrinsic.solutions.structured_logging.StructuredLogs '
                                                   'log/query/recordings',
                                           'src': [6]},
                            'events_spans': {'v': 'partial',
                                             'note': 'Context ids group items per plan/action; no typed span object',
                                             'src': [7]},
                            'run_metadata': {'v': 'yes',
                                             'note': 'workcell_name, organization_id, solution_name, description, '
                                                     'labels',
                                             'src': [3, 7]},
                            'attachments': {'v': 'partial',
                                            'note': 'blob_payload / PutBlob for large binaries',
                                            'src': [1, 8]},
                            'ring_buffer': {'v': 'yes',
                                            'note': 'logger buffer max_buffer_byte_size; recordings cut retroactively '
                                                    'from it',
                                            'src': [2]},
                            'event_capture': {'v': 'partial',
                                              'note': 'time-window recording on request; no built-in trigger rule',
                                              'src': [2]},
                            'trigger_language': {'v': 'no',
                                                 'note': 'none seen; regexes select sources only',
                                                 'src': [2]},
                            'per_stream_rate': {'v': 'yes',
                                                'note': 'logging_budget token bucket per event_source; downsampler on '
                                                        'read',
                                                'src': [2]},
                            'upload_on_demand': {'v': 'yes',
                                                 'note': 'sync_active per source; recordings upload explicitly; '
                                                         'priority ordering',
                                                 'src': [2, 3]},
                            'retention': {'v': 'yes',
                                          'note': 'retain_on_disk_retention_duration; bag file expiry_time',
                                          'src': [2, 3]},
                            'chunked_index': {'v': 'partial',
                                              'note': 'timescaledb on disk, log batches in cloud',
                                              'src': [2, 8]},
                            'open_format': {'v': 'partial',
                                            'note': 'LogItem protos open; bag file format not documented in protos',
                                            'src': [1, 3]},
                            'device_timeline': {'v': 'unknown', 'note': 'not seen', 'src': []},
                            'signal_stats': {'v': 'partial',
                                             'note': 'per-source counts/bytes/first-last time in bag metadata',
                                             'src': [3]},
                            'query_language': {'v': 'no',
                                               'note': 'structured query: source, time, labels, downsampler',
                                               'src': [2]},
                            'tag_search': {'v': 'partial', 'note': 'filter_labels on Context.labels', 'src': [2, 7]},
                            'cross_session_timeline': {'v': 'partial',
                                                       'note': 'one workcell time; bags generable from any cloud time '
                                                               'range',
                                                       'src': [4]},
                            'clip_export': {'v': 'yes',
                                            'note': 'CreateLocalRecording / GenerateBag(cloud_log_items time range)',
                                            'src': [2, 4]},
                            'viewer': {'v': 'yes',
                                       'note': 'Replay.VisualizeRecording returns a viewer URL',
                                       'src': [5]},
                            'layouts_as_data': {'v': 'partial',
                                                'note': 'LayoutGenerationOptions in replay options',
                                                'src': [5]},
                            'live_and_history': {'v': 'unknown', 'note': 'not verified', 'src': []},
                            'multimodal': {'v': 'partial',
                                           'note': 'payloads include MarkerArray, joint state, wrench, raw/text '
                                                   'visualizers',
                                           'src': [1, 5]},
                            'playback': {'v': 'unknown',
                                         'note': 'Replay is visualization; replay-into-system not seen',
                                         'src': [5]},
                            'recompute': {'v': 'no', 'note': 'none seen', 'src': []},
                            'determinism': {'v': 'unknown', 'note': 'not seen', 'src': []},
                            'derived_layers': {'v': 'unknown', 'note': 'not seen', 'src': []},
                            'episodes': {'v': 'partial',
                                         'note': 'executive session/plan ids, not an episode type',
                                         'src': [7]},
                            'edge_agent': {'v': 'yes', 'note': 'on-prem DataLogger per workcell', 'src': [2]},
                            'fleet_registry': {'v': 'partial',
                                               'note': 'ListWorkcells in dispatcher; org/workcell',
                                               'src': [8]},
                            'alerts': {'v': 'unknown', 'note': 'critical_event_log.proto exists, not read', 'src': []},
                            'self_hostable': {'v': 'no', 'note': 'services ship inside Flowstate only', 'src': []},
                            'open_source_core': {'v': 'partial',
                                                 'note': 'API protos and clients Apache-2.0; servers closed',
                                                 'src': [1]}},
               'sources': [{'n': 1,
                            'title': 'intrinsic-ai/sdk log_item.proto',
                            'url': 'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/log_item.proto'},
                           {'n': 2,
                            'title': 'intrinsic-ai/sdk logger_service.proto (DataLogger, LogOptions)',
                            'url': 'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/logger_service.proto'},
                           {'n': 3,
                            'title': 'intrinsic-ai/sdk bag_metadata.proto',
                            'url': 'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/bag_metadata.proto'},
                           {'n': 4,
                            'title': 'intrinsic-ai/sdk bag_packager_service.proto',
                            'url': 'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/bag_packager_service.proto'},
                           {'n': 5,
                            'title': 'intrinsic-ai/sdk replay_service.proto + replay_service_options.proto',
                            'url': 'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/replay_service.proto'},
                           {'n': 6,
                            'title': 'intrinsic-ai/sdk solutions/structured_logging.py (StructuredLogs)',
                            'url': 'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/solutions/structured_logging.py'},
                           {'n': 7,
                            'title': 'intrinsic-ai/sdk context.proto',
                            'url': 'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/context.proto'},
                           {'n': 8,
                            'title': 'intrinsic-ai/sdk log_dispatcher_service.proto',
                            'url': 'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/log_dispatcher_service.proto'},
                           {'n': 9,
                            'title': 'Flowstate docs - producing structured logs (JS-rendered; not readable by fetch)',
                            'url': 'https://flowstate.intrinsic.ai/docs/operate/store_transmit_and_access_data/structured_logging/producing_structured_logs/'}],
               'uncertainties': 'Docs site is JS-rendered, so everything is from SDK protos/clients, not prose docs. '
                                "Bag on-disk file format (MCAP? own?) and the Replay viewer's engine are not stated in "
                                'the protos. Whether recordings can be cut after the buffer has aged out, alerts '
                                '(critical_event_log.proto) and playback-into-system were not checked.',
               'short': 'Flowstate',
               'pseudocode': '"""Intrinsic Flowstate structured logging (DataLogger service + BagPackager + Replay; '
                             'Python StructuredLogs).\n'
                             '\n'
                             'Model shape: protobuf LogItems keyed by an *event_source* string (one typed stream per '
                             'source),\n'
                             'written to an on-prem DataLogger; per-source LogOptions (matched by regex) decide cloud '
                             'sync,\n'
                             'on-disk retention, buffer, rate budget and upload priority; a *recording* is a Bag = a '
                             'time\n'
                             'window over chosen event sources, cut retroactively and uploaded/packaged; Replay '
                             'visualizes it.\n'
                             '\n'
                             '[1] '
                             'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/log_item.proto\n'
                             '[2] '
                             'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/logger_service.proto\n'
                             '[3] '
                             'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/bag_metadata.proto\n'
                             '[4] '
                             'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/bag_packager_service.proto\n'
                             '[5] '
                             'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/replay_service.proto\n'
                             '[6] '
                             'https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/solutions/structured_logging.py\n'
                             '[7] https://github.com/intrinsic-ai/sdk/blob/main/intrinsic/logging/proto/context.proto\n'
                             '"""\n'
                             'from dataclasses import dataclass\n'
                             'from datetime import datetime, timedelta\n'
                             'from typing import Any, Dict, List, Optional\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class Metadata:  # LogItem.Metadata [1]\n'
                             '    uid: int\n'
                             '    acquisition_time: datetime\n'
                             '    name: str\n'
                             '    event_source: str         # the stream key, e.g. "robot_status"\n'
                             '    workcell_name: str\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class Context:  # execution ids carried on every item [7]\n'
                             '    executive_session_id: int\n'
                             '    executive_plan_id: int\n'
                             '    executive_plan_action_id: int\n'
                             '    skill_id: int\n'
                             '    icon_session_id: int\n'
                             '    labels: Dict[str, str]\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class LogItem:  # [1]\n'
                             '    metadata: "Metadata"\n'
                             '    context: "Context"\n'
                             '    payload: Any              # oneof: google.protobuf.Any | JointState | '
                             'ExecutionSummary | MarkerArray ...\n'
                             '    blob_payload: Optional[Any]\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class LogOptions:  # per-source recording policy [2]\n'
                             '    event_source: str         # regex, e.g. "foo.*"\n'
                             '    log_options_precedence_value: int\n'
                             '    sync_active: bool         # sync to cloud\n'
                             '    max_buffer_byte_size: int\n'
                             '    logging_budget: Any       # TokenBucketOptions(refresh, burst)\n'
                             '    priority: int             # upload priority\n'
                             '    retain_on_disk: bool      # kept on prem (timescaledb)\n'
                             '    retain_on_disk_retention_duration: timedelta\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class EventSourceMetadata:  # per-stream stats inside a bag [3]\n'
                             '    event_source_with_type_hints: Any   # event_source, intrinsic_typename, '
                             'ros_typename\n'
                             '    status: Any               # UPLOAD_PENDING | UPLOADING | UPLOADED | ...\n'
                             '    first_log_time: datetime\n'
                             '    last_log_time: datetime\n'
                             '    num_log_items: int\n'
                             '    num_bytes: int\n'
                             '\n'
                             '\n'
                             '@dataclass(frozen=True)\n'
                             'class BagMetadata:  # a recording [3]\n'
                             '    bag_id: str\n'
                             '    status: Any\n'
                             '    start_time: datetime\n'
                             '    end_time: datetime\n'
                             '    workcell_name: str\n'
                             '    event_sources: List["EventSourceMetadata"]\n'
                             '    description: str\n'
                             '    total_bytes: int\n'
                             '\n'
                             '\n'
                             'def DataLogger_Log(item: LogItem): ...  # py: StructuredLogs.log(request) -> his verb: '
                             'log  [2][6]\n'
                             'def DataLogger_SetLogOptions(log_options: Dict[str, LogOptions]): ...  # -> his verb: '
                             'record (policy)  [2]\n'
                             'def DataLogger_ListLogSources(): ...  # -> his verb: find  [2]\n'
                             'def DataLogger_GetLogItems(event_source: str, start_time: datetime, end_time: datetime, '
                             'downsampler_options: Any = None, filter_labels: Dict[str, str] = None, max_num_items: '
                             'int = 10000): ...  # -> his verb: find  [2]\n'
                             'def DataLogger_GetMostRecentItem(event_source: str, only_metadata: bool = False): ...  # '
                             '-> his verb: find  [2]\n'
                             'def DataLogger_SyncAndRotateLogs(event_sources: List[str], sync_all: bool, '
                             'wait_for_flush: bool): ...  # -> his verb: upload  [2]\n'
                             'def DataLogger_CreateLocalRecording(start_time: datetime, end_time: datetime, '
                             'description: str, event_sources_to_record: List[str]) -> BagMetadata: ...  # -> his '
                             'verb: record (clip -> recording)  [2][6]\n'
                             'def DataLogger_ListLocalRecordings(start_time: datetime, end_time: datetime, '
                             'only_summary_metadata: bool, bag_ids: List[str]): ...  # -> his verb: find  [2]\n'
                             'def BagPackager_GenerateBag(bag_id: str = None, cloud_log_items: Any = None, '
                             'organization_id: str = ""): ...  # -> his verb: save  [4]\n'
                             'def BagPackager_GetBag(bag_id: str, with_signed_url: bool): ...  # -> his verb: '
                             'download  [4]\n'
                             'def Replay_VisualizeRecording(recording_id: str, visualization_options: Any = None): '
                             '...  # returns url -> his verb: view  [5]\n'},
 'formant': {'slug': 'formant',
             'name': 'Formant (agent SDK + cloud APIs)',
             'url': 'https://formant.io',
             'one_line': 'Closed fleet-observability/teleop SaaS: an on-robot agent posts typed datapoints to named '
                         'streams, the cloud stores, queries, alerts and plots them per device.',
             'model_shape': 'device (tags) x named typed stream x timestamped datapoint; assets by URL; '
                            'events/annotations as spans on the device timeline',
             'status': 'active; repositioned around an AI layer (F3, Jun 2025)',
             'licence': 'Python SDK on PyPI (proprietary-licensed client); agent binary and cloud closed',
             'open_source': 'no',
             'copyable_whole': 'no',
             'copyable_note': 'Only the thin client SDK is readable; agent, storage, query engine and viewer are '
                              'hosted SaaS you cannot run yourself.',
             'cohesion': {'score': 4,
                          'note': 'Stream/datapoint/tags run agent->query->module unchanged; vocabulary forks into '
                                  'Event vs Annotation vs TaskSummary for spans, and Realtime streams (WebRTC) vs '
                                  'Telemetry streams.'},
             'maturity': {'score': 4,
                          'note': 'Since ~2017, SDK at 1.378 (frequent releases), many production fleets; product '
                                  'focus shifting to AI agents.'},
             'family_guess': 'device-stream-datapoint fleet',
             'types': [{'name': 'Device',
                        'role': 'a robot with agent, fleet, tags, desired config/agent version',
                        'src': [2]},
                       {'name': 'Stream',
                        'role': 'named channel carrying one datapoint type (numeric, text, json, image, bitset, '
                                'location, battery, file...)',
                        'src': [2, 4]},
                       {'name': 'Datapoint',
                        'role': 'one timestamped value on a stream, with tags and per-point attributes',
                        'src': [1, 4]},
                       {'name': 'Asset',
                        'role': 'large file uploaded once and passed by URL (images, video, files, point clouds)',
                        'src': [4]},
                       {'name': 'StreamData',
                        'role': 'query result: one series per (device, stream, tags) with points',
                        'src': [3]},
                       {'name': 'Query',
                        'role': 'start/end window over device_ids, names, types, tags, aggregate',
                        'src': [3]},
                       {'name': 'Annotation',
                        'role': 'time span (time..end_time) on a device, from an annotation template, with tags',
                        'src': [2]},
                       {'name': 'EventTrigger',
                        'role': 'cloud rule (threshold/regex/bitset/json/presence...) that emits events, notifies, '
                                'runs commands',
                        'src': [2]},
                       {'name': 'TaskSummary',
                        'role': "a task's start/end + key-value report in a declared format",
                        'src': [1, 2]},
                       {'name': 'DeviceDiskConfiguration',
                        'role': 'agent ring-buffer sizes: buffer_size, on_demand_buffer_size',
                        'src': [2]}],
             'functions': [{'vendor': 'Client.post_numeric(stream, value, tags, timestamp, attributes)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'Client.post_image(stream, value|url, content_type, tags, timestamp)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'Client.post_file(stream, url, filename, tags, timestamp)',
                            'his_verb': 'upload',
                            'src': [1]},
                           {'vendor': 'Client.create_event(message, tags, timestamp, end_timestamp, notify, severity)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'Client.post_task_summary(task_summary_format_id, task_summary_report, message, '
                                      'task_id, start_time, end_time)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'cloud Client.query(params) / QueryAPI.queries.query(Query)',
                            'his_verb': 'find',
                            'src': [3]},
                           {'vendor': 'cloud Client.demand_device_data(device_id, start, end)',
                            'his_verb': 'upload',
                            'src': [3, 5]},
                           {'vendor': 'AdminAPI.annotations.post(annotation)', 'his_verb': 'log', 'src': [2]},
                           {'vendor': 'web app device timeline + modules', 'his_verb': 'view', 'src': [5]}],
             'concepts': {'recording': 'none: data is a continuous per-device stream; the closest is an on-demand '
                                       'retrieval window (start/end) [5]',
                          'episode': 'partial: TaskSummary marks a task with start_time/end_time and a report [1]',
                          'chunk': 'none exposed; agent keeps four disk ring buffers (datapoint, asset, and their '
                                   'on-demand twins) [6]',
                          'clip': 'Annotation / Event with time..end_time on a device timeline; Query start..end '
                                  '[2][3]',
                          'timeline': 'one timeline per device, continuous across sessions; on-demand availability '
                                      'drawn as a purple span above it [5]'},
             'diagram': {'nodes': [{'id': 'app', 'label': 'robot code (fclient)', 'kind': 'edge'},
                                   {'id': 'agent', 'label': 'Formant agent + ring buffers', 'kind': 'edge'},
                                   {'id': 'cloud', 'label': 'Formant cloud ingest/store', 'kind': 'cloud'},
                                   {'id': 'rules', 'label': 'EventTriggers / Annotations', 'kind': 'process'},
                                   {'id': 'query', 'label': 'Query API', 'kind': 'process'},
                                   {'id': 'ui', 'label': 'device timeline / views', 'kind': 'viewer'}],
                         'edges': [{'from': 'app', 'to': 'agent', 'label': 'post_numeric / post_image / create_event'},
                                   {'from': 'agent', 'to': 'cloud', 'label': 'ingest (throttled) / demand_device_data'},
                                   {'from': 'cloud', 'to': 'rules', 'label': 'event trigger conditions'},
                                   {'from': 'cloud', 'to': 'query', 'label': 'query(start,end,names,tags)'},
                                   {'from': 'query', 'to': 'ui', 'label': 'modules / timeline'}]},
             'features': {'typed_schemas': {'v': 'partial',
                                            'note': 'fixed vendor stream types; JSON stream has no schema',
                                            'src': [1, 4]},
                          'multi_timelines': {'v': 'no', 'note': 'single timestamp per datapoint', 'src': [1]},
                          'python_sdk': {'v': 'yes', 'note': 'formant.sdk.agent.v1.Client post_* methods', 'src': [1]},
                          'events_spans': {'v': 'yes',
                                           'note': 'create_event end_timestamp; Annotation time..end_time',
                                           'src': [1, 2]},
                          'run_metadata': {'v': 'partial',
                                           'note': 'device tags, agent/config versions; no per-run header',
                                           'src': [2]},
                          'attachments': {'v': 'partial',
                                          'note': 'file stream posts files as assets, not bundled in a recording',
                                          'src': [1]},
                          'ring_buffer': {'v': 'yes', 'note': 'four disk-persisted ring buffers in agent', 'src': [6]},
                          'event_capture': {'v': 'partial',
                                            'note': 'on-demand retrieval of a start..end window, manual not '
                                                    'trigger-driven',
                                            'src': [5]},
                          'trigger_language': {'v': 'partial',
                                               'note': 'typed trigger conditions (threshold, regex, json, bitset), not '
                                                       'a language',
                                               'src': [2]},
                          'per_stream_rate': {'v': 'yes',
                                              'note': 'Rate limit (Hz) per stream, overrides device rate',
                                              'src': [7]},
                          'upload_on_demand': {'v': 'yes',
                                               'note': 'On demand streams stay on device until retrieved',
                                               'src': [5]},
                          'retention': {'v': 'unknown',
                                        'note': 'no retention policy found in SDK/docs read',
                                        'src': []},
                          'chunked_index': {'v': 'unknown', 'note': 'storage internals not documented', 'src': []},
                          'open_format': {'v': 'no', 'note': 'proprietary protobuf ingest and cloud store', 'src': [1]},
                          'device_timeline': {'v': 'yes',
                                              'note': 'device timeline with data-presence and on-demand bars',
                                              'src': [5]},
                          'signal_stats': {'v': 'partial',
                                           'note': 'query aggregate levels and interval queries',
                                           'src': [3]},
                          'query_language': {'v': 'partial',
                                             'note': 'structured Query plus SqlQuery model in query API',
                                             'src': [3]},
                          'tag_search': {'v': 'yes', 'note': 'Query.tags / not_tags filters', 'src': [3]},
                          'cross_session_timeline': {'v': 'yes',
                                                     'note': 'continuous per-device timeline, no sessions to cross',
                                                     'src': [5]},
                          'clip_export': {'v': 'partial',
                                          'note': 'TelemetryExportSheetRequest exports to sheet; no file clip',
                                          'src': [3]},
                          'viewer': {'v': 'yes', 'note': 'web app views/modules', 'src': [2]},
                          'layouts_as_data': {'v': 'partial',
                                              'note': 'views are API objects (get_view/patch_view)',
                                              'src': [3]},
                          'live_and_history': {'v': 'yes', 'note': 'same timeline scrubs history and live', 'src': [5]},
                          'multimodal': {'v': 'yes',
                                         'note': 'images, video, point clouds, localization, plots',
                                         'src': [3]},
                          'playback': {'v': 'no', 'note': 'no replay into robot found', 'src': []},
                          'recompute': {'v': 'no', 'note': 'none found', 'src': []},
                          'determinism': {'v': 'no', 'note': 'none found', 'src': []},
                          'derived_layers': {'v': 'partial',
                                             'note': 'event triggers write events beside data',
                                             'src': [2]},
                          'episodes': {'v': 'partial', 'note': 'TaskSummary start/end report', 'src': [1]},
                          'edge_agent': {'v': 'yes', 'note': 'Formant agent on device', 'src': [4]},
                          'fleet_registry': {'v': 'yes', 'note': 'Device, fleet_id, tags, provisioning', 'src': [2]},
                          'alerts': {'v': 'yes', 'note': 'EventTrigger with notification and commands', 'src': [2]},
                          'self_hostable': {'v': 'no', 'note': 'SaaS only', 'src': []},
                          'open_source_core': {'v': 'no', 'note': 'only client SDK published', 'src': [1]}},
             'sources': [{'n': 1,
                          'title': 'formant PyPI 1.378.0, sdk/agent/v1/client.py',
                          'url': 'https://pypi.org/project/formant/'},
                         {'n': 2,
                          'title': 'formant 1.378.0 cloud v2 admin API models',
                          'url': 'https://pypi.org/project/formant/'},
                         {'n': 3,
                          'title': 'formant 1.378.0 cloud v1 client + query API models',
                          'url': 'https://pypi.org/project/formant/'},
                         {'n': 4, 'title': 'Formant docs: Streams', 'url': 'https://docs.formant.io/docs/streams'},
                         {'n': 5,
                          'title': 'Formant docs: On-demand streams',
                          'url': 'https://docs.formant.io/docs/on-demand-streams'},
                         {'n': 6,
                          'title': 'Formant docs: How telemetry streams work',
                          'url': 'https://docs.formant.io/docs/how-telemetry-streams-work'},
                         {'n': 7,
                          'title': 'Formant docs: Configure stream ingestion rate',
                          'url': 'https://docs.formant.io/docs/restrict-stream-rate'}],
             'uncertainties': 'Buffer facts ([6],[7]) came via search-result summaries, not a full page read; docs '
                              'conflict on max rate (5 vs 20 Hz). Datapoint is the agent protobuf message, field list '
                              'inferred from post_* parameters. Retention and storage layout unknown. Stream type list '
                              'from SDK post_* methods, not an enum read.',
             'short': 'Formant',
             'pseudocode': '"""Formant (agent SDK + cloud Admin/Query/Ingest APIs) - domain model.\n'
                           '\n'
                           'Shape: Device (tags, fleet) x named typed Stream x timestamped Datapoint; big media as '
                           'Assets by\n'
                           'URL; Event/Annotation are time spans on the device timeline. No recording noun: data is a\n'
                           'continuous per-device stream, cut by query start/end or on-demand retrieval windows.\n'
                           '\n'
                           '[1] https://pypi.org/project/formant/ (formant 1.378.0 wheel: sdk/agent/v1/client.py)\n'
                           '[2] formant 1.378.0 sdk/cloud/v2/formant_admin_api_client/models/*.py\n'
                           '[3] formant 1.378.0 sdk/cloud/v2/formant_query_api_client/models/*.py, '
                           'sdk/cloud/v1/client.py\n'
                           '[4] https://docs.formant.io/docs/streams\n'
                           '[5] https://docs.formant.io/docs/on-demand-streams\n'
                           '[6] https://docs.formant.io/docs/how-telemetry-streams-work\n'
                           '[7] https://docs.formant.io/docs/restrict-stream-rate\n'
                           '"""\n'
                           'from dataclasses import dataclass\n'
                           'from datetime import datetime\n'
                           'from typing import Dict, List, Optional\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Device:  # [2] models/device.py\n'
                           '    name: str\n'
                           '    id: str\n'
                           '    fleet_id: Optional[str]\n'
                           '    type: str\n'
                           '    desired_agent_version: Optional[str]\n'
                           '    desired_configuration_version: Optional[int]\n'
                           '    enabled: bool\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Stream:  # [2] models/stream.py - org-level stream definition\n'
                           '    stream_name: str\n'
                           '    stream_type: str  # numeric | numeric set | bitset | text | json | image | video | '
                           'point cloud | location | battery | file | localization ...\n'
                           '    description: Optional[str]\n'
                           '    alias: Optional[str]\n'
                           '    enabled: bool\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Datapoint:  # agent protobuf datapoint, as posted by Client.post_* [1]\n'
                           '    stream: str\n'
                           '    timestamp: int  # unix ms\n'
                           '    tags: Dict[str, str]\n'
                           '    attributes: Dict[str, str]  # per-point, not indexed\n'
                           '    value: object  # numeric | text | json | image(bytes|url) | bitset | ...\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Query:  # [3] models/query.py\n'
                           '    start: datetime\n'
                           '    end: datetime\n'
                           '    device_ids: List[str]\n'
                           '    names: List[str]\n'
                           '    types: List[str]\n'
                           '    tags: Dict[str, List[str]]\n'
                           '    aggregate: Optional[str]\n'
                           '    latest_only: bool\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Annotation:  # [2] models/annotation.py - a typed time span on a device timeline\n'
                           '    time: datetime\n'
                           '    end_time: Optional[datetime]\n'
                           '    device_id: Optional[str]\n'
                           '    annotation_template_id: Optional[str]\n'
                           '    message: str\n'
                           '    tags: Dict[str, str]\n'
                           '    stream_name: Optional[str]\n'
                           '    note: Optional[str]\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class EventTrigger:  # [2] models/event_trigger.py - cloud-side rule over datapoints\n'
                           '    event_type: str\n'
                           '    message: str\n'
                           '    interval: int\n'
                           '    severity: str  # info | warning | error | critical\n'
                           '    condition: object  # Threshold | Regex | Bitset | Json | Presence | Battery ... '
                           'condition\n'
                           '    commands: List[object]\n'
                           '    notification_enabled: bool\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class DeviceDiskConfiguration:  # [2] - agent ring buffers\n'
                           '    buffer_size: int\n'
                           '    on_demand_buffer_size: int\n'
                           '\n'
                           '\n'
                           '# --- agent SDK (fclient = formant.sdk.agent.v1.Client()) ---\n'
                           'def Client_post_numeric(stream, value, tags=None, timestamp=None, attributes=None): ...  # '
                           '-> his verb: log [1]\n'
                           'def Client_post_text(stream, value, tags=None, timestamp=None, attributes=None): ...  # -> '
                           'his verb: log [1]\n'
                           'def Client_post_json(stream, value, tags=None, timestamp=None, attributes=None): ...  # -> '
                           'his verb: log [1]\n'
                           'def Client_post_image(stream, value=None, url=None, content_type="image/jpg", tags=None, '
                           'timestamp=None, attributes=None): ...  # -> his verb: log [1]\n'
                           'def Client_post_file(stream, url=None, filename=None, tags=None, timestamp=None, '
                           'attributes=None): ...  # -> his verb: upload [1]\n'
                           'def Client_create_event(message, tags=None, timestamp=None, end_timestamp=None, '
                           'notify=False, severity="info"): ...  # -> his verb: log (span) [1]\n'
                           'def Client_post_task_summary(task_summary_format_id, task_summary_report, message, '
                           'task_id, start_time, end_time=None): ...  # -> his verb: log (task span ~ episode) [1]\n'
                           'def Client_get_buffer_metadata(): ...  # -> his verb: other [1]\n'
                           '# --- cloud (formant.sdk.cloud.v1.Client / v2 QueryAPI, AdminAPI) ---\n'
                           'def Client_query(params): ...  # -> his verb: find [3]\n'
                           'def Client_query_stream_current_value(params): ...  # -> his verb: find [3]\n'
                           'def Client_demand_device_data(device_id, start, end): ...  # -> his verb: upload '
                           '(on-demand window) [3][5]\n'
                           'def Client_upload_file(params): ...  # -> his verb: upload [3]\n'
                           'def Annotations_post(annotation): ...  # -> his verb: log (clip) [2]\n'},
 'foxglove': {'slug': 'foxglove',
              'name': 'Foxglove (SDK + Data Platform + Foxlet agent)',
              'url': 'https://foxglove.dev',
              'one_line': 'Robotics visualization app plus hosted Data Platform (devices, recordings, events, '
                          'coverage, datasets/episodes) fed by an open logging SDK and the Foxlet edge agent, all on '
                          'MCAP.',
              'model_shape': 'device x recording (MCAP) x topic, with typed Event time spans, sessions grouping one '
                             "device's recordings, versioned dataset episodes, and a coverage timeline per device",
              'status': 'active (foxglove-sdk 0.32.1, foxglove-client 0.24.0, Dec 2026); app closed-source since 2.0 '
                        '(Mar 2024)',
              'licence': 'SDK + MCAP MIT; app, Data Platform and Foxlet proprietary (Lichtblick = MPL-2.0 fork of '
                         'Studio 1.x)',
              'open_source': 'partial',
              'copyable_whole': 'partial',
              'copyable_note': 'SDK -> MCAP -> Lichtblick viewer is fully open and self-runnable; the '
                               'device/recording/event/coverage catalog, Foxlet agent and hosted layouts need '
                               "Foxglove's cloud (self-managed 'Primary/Edge Sites' keep data in your bucket but the "
                               'control plane is theirs).',
              'cohesion': {'score': 4,
                           'note': 'Channel/topic/schema/MCAP run SDK -> file -> app; the platform switches to '
                                   'device/recording/session/event/episode REST nouns.'},
              'maturity': {'score': 4,
                           'note': 'Since 2021 (Webviz fork); wide ROS adoption; SDK pre-1.0 and layout JSON '
                                   'explicitly unstable.'},
              'family_guess': 'file-of-channels + device-recording-event fleet catalog',
              'types': [{'name': 'Channel',
                         'role': 'SDK typed stream: topic, message_encoding, schema, metadata; fans out to MCAP and '
                                 'websocket sinks',
                         'src': [1]},
                        {'name': 'Schema',
                         'role': 'SDK schema (name, encoding, data); built-in foxglove.messages types',
                         'src': [1]},
                        {'name': 'Device',
                         'role': 'a robot; carries custom properties and Foxlet retention settings',
                         'src': [2, 3, 6]},
                        {'name': 'Recording',
                         'role': 'one MCAP/bag file, imported or indexed on edge (import_status), on a device',
                         'src': [2, 3, 6]},
                        {'name': 'Session',
                         'role': 'groups recordings from ONE device into a drive/mission/field test, with key + '
                                 'properties',
                         'src': [5]},
                        {'name': 'Event',
                         'role': 'typed time span (start, end, may be zero) on a device with properties/metadata',
                         'src': [2, 4]},
                        {'name': 'EventType',
                         'role': 'admin-defined category: name, color, ordered typed properties',
                         'src': [4]},
                        {'name': 'Episode',
                         'role': 'versioned time window over recordings (or snapshot of an Event) inside a dataset',
                         'src': [1, 2]},
                        {'name': 'Layout',
                         'role': 'viewer layout as Python dataclasses (content, variables, user_scripts)',
                         'src': [1, 8]}],
              'functions': [{'vendor': 'foxglove.open_mcap(path, allow_overwrite, channel_filter, writer_options) -> '
                                       'MCAPWriter',
                             'his_verb': 'record',
                             'src': [1]},
                            {'vendor': 'foxglove.log(topic, message, log_time) / Channel.log(msg, log_time)',
                             'his_verb': 'log',
                             'src': [1]},
                            {'vendor': 'MCAPWriter.write_metadata(name, metadata) / attach(log_time, create_time, '
                                       'name, media_type, data)',
                             'his_verb': 'write',
                             'src': [1]},
                            {'vendor': 'MCAPWriter.close()', 'his_verb': 'save', 'src': [1]},
                            {'vendor': 'foxglove.start_server(host, port=8765, playback_time_range)',
                             'his_verb': 'view',
                             'src': [1]},
                            {'vendor': 'foxglove.start_gateway(name, device_token, capabilities)',
                             'his_verb': 'view',
                             'src': [1]},
                            {'vendor': 'Client.upload_data(device_id, filename, data, session_id)',
                             'his_verb': 'upload',
                             'src': [2]},
                            {'vendor': 'Client.import_recording_from_edge(recording_id)',
                             'his_verb': 'upload',
                             'src': [2, 6]},
                            {'vendor': 'Client.get_recordings(device_id, start, end, metadata_query)',
                             'his_verb': 'find',
                             'src': [2]},
                            {'vendor': 'Client.get_coverage(start, end, device_id, tolerance, include_edge_recordings)',
                             'his_verb': 'find',
                             'src': [2, 7]},
                            {'vendor': 'Client.get_topics(device_id, start, end, include_schemas)',
                             'his_verb': 'find',
                             'src': [2]},
                            {'vendor': 'Client.create_event(device_id, start, end, properties, event_type_id)',
                             'his_verb': 'log',
                             'src': [2, 4]},
                            {'vendor': 'Client.get_events(device_id, start, end, query, event_type_id)',
                             'his_verb': 'find',
                             'src': [2, 4]},
                            {'vendor': 'Client.download_data(device_id, start, end, topics, output_format, '
                                       'recording_id, episode_id)',
                             'his_verb': 'download',
                             'src': [2]},
                            {'vendor': 'Client.create_episodes(project_id, episodes) / commit_dataset(dataset_id)',
                             'his_verb': 'other',
                             'src': [2]},
                            {'vendor': 'foxglove.datasets.torch.read_dataset(dataset_id, version, topics, '
                                       'read_episode, split)',
                             'his_verb': 'load',
                             'src': [1]}],
              'concepts': {'recording': 'Recording = one MCAP/bag file on a device; SDK open_mcap .. close is press '
                                        'record .. stop; Foxlet indexes files in STORAGE_ROOT as edge recordings until '
                                        'imported [1][2][6]',
                           'episode': "Episode inside a versioned Dataset: a time window over one device's recordings, "
                                      'or a snapshot of an Event; datasets commit versions and splits [1][2]',
                           'chunk': 'MCAP chunks inside the file; the platform does not expose chunks as a noun [1]',
                           'clip': 'Event = typed time span on a device; download_data(start, end, topics) exports any '
                                   'range as a new MCAP [2][4]',
                           'timeline': 'Yes per device: coverage/device timeline spans all recordings (and edge '
                                       "recordings) of a device on one absolute time axis; sessions group one device's "
                                       'recordings [2][5][7]'},
              'diagram': {'nodes': [{'id': 'sdk', 'label': 'SDK Channel / open_mcap', 'kind': 'edge'},
                                    {'id': 'foxlet', 'label': 'Foxlet agent (STORAGE_ROOT)', 'kind': 'process'},
                                    {'id': 'platform',
                                     'label': 'Data Platform: devices, recordings, events',
                                     'kind': 'cloud'},
                                    {'id': 'find', 'label': 'coverage / events / topics', 'kind': 'process'},
                                    {'id': 'app', 'label': 'Foxglove app + layouts', 'kind': 'viewer'}],
                          'edges': [{'from': 'sdk', 'to': 'foxlet', 'label': 'MCAPWriter.close (.mcap)'},
                                    {'from': 'foxlet',
                                     'to': 'platform',
                                     'label': 'WATCH_AUTO_IMPORT_PATTERN / import_recording_from_edge'},
                                    {'from': 'platform', 'to': 'find', 'label': 'get_coverage / get_events'},
                                    {'from': 'find', 'to': 'app', 'label': 'download_data / stream'},
                                    {'from': 'sdk', 'to': 'app', 'label': 'start_server (live websocket)'}]},
              'features': {'typed_schemas': {'v': 'yes',
                                             'note': 'MCAP schemas; foxglove.messages built-in types',
                                             'src': [1]},
                           'multi_timelines': {'v': 'partial', 'note': 'log_time + publish_time only', 'src': [1]},
                           'python_sdk': {'v': 'yes', 'note': 'foxglove-sdk + foxglove-client on PyPI', 'src': [1, 2]},
                           'events_spans': {'v': 'yes', 'note': 'Event with EventType typed properties', 'src': [4]},
                           'run_metadata': {'v': 'yes',
                                            'note': 'MCAP metadata, session/device custom properties',
                                            'src': [1, 5]},
                           'attachments': {'v': 'yes',
                                           'note': 'MCAPWriter.attach; recording-attachments API',
                                           'src': [1, 2]},
                           'ring_buffer': {'v': 'unknown', 'note': 'Not seen in Foxlet docs', 'src': [6]},
                           'event_capture': {'v': 'unknown', 'note': 'No pre/post window capture seen', 'src': [6]},
                           'trigger_language': {'v': 'partial',
                                                'note': 'Automations API exists; rule syntax not verified',
                                                'src': [3]},
                           'per_stream_rate': {'v': 'partial',
                                               'note': 'SDK channel_filter / QoS classifier; no rate decimation seen',
                                               'src': [1]},
                           'upload_on_demand': {'v': 'yes',
                                                'note': 'Foxlet indexes everything, imports on request or glob',
                                                'src': [6]},
                           'retention': {'v': 'yes',
                                         'note': 'retainRecordingsSeconds, autoDeleteAfterImport, protects pending '
                                                 'uploads',
                                         'src': [6]},
                           'chunked_index': {'v': 'yes', 'note': 'MCAP chunks + indexes', 'src': [1]},
                           'open_format': {'v': 'yes', 'note': 'MCAP', 'src': [1]},
                           'device_timeline': {'v': 'yes', 'note': 'Coverage API + device timeline', 'src': [2, 7]},
                           'signal_stats': {'v': 'partial',
                                            'note': 'Topics per range; no per-signal stats seen',
                                            'src': [2]},
                           'query_language': {'v': 'partial',
                                              'note': 'key:value property/metadata query strings',
                                              'src': [4]},
                           'tag_search': {'v': 'yes',
                                          'note': 'metadata_query, properties_query on recordings/events/episodes',
                                          'src': [2]},
                           'cross_session_timeline': {'v': 'yes',
                                                      'note': 'Per-device timeline across recordings',
                                                      'src': [7]},
                           'clip_export': {'v': 'yes', 'note': 'download_data(start, end, topics) -> MCAP', 'src': [2]},
                           'viewer': {'v': 'yes', 'note': 'Foxglove app (closed); Lichtblick open fork', 'src': [1]},
                           'layouts_as_data': {'v': 'yes',
                                               'note': 'Layout JSON + foxglove.layouts dataclasses',
                                               'src': [8]},
                           'live_and_history': {'v': 'yes',
                                                'note': 'Websocket live and MCAP/platform data in same app',
                                                'src': [1]},
                           'multimodal': {'v': 'yes', 'note': '3D, images, plots, maps panels', 'src': [8]},
                           'playback': {'v': 'partial',
                                        'note': 'Viewer playback; server PlaybackControlRequest; not re-publish to ROS',
                                        'src': [1]},
                           'recompute': {'v': 'no', 'note': 'None seen', 'src': [3]},
                           'determinism': {'v': 'no', 'note': 'None seen', 'src': [3]},
                           'derived_layers': {'v': 'no', 'note': 'None seen', 'src': [3]},
                           'episodes': {'v': 'yes',
                                        'note': 'Versioned datasets of episodes, splits, torch/ray readers',
                                        'src': [1, 2]},
                           'edge_agent': {'v': 'yes', 'note': 'Foxlet', 'src': [6]},
                           'fleet_registry': {'v': 'yes',
                                              'note': 'Devices, device tokens, projects, sites',
                                              'src': [2]},
                           'alerts': {'v': 'partial',
                                      'note': 'Automations + webhooks; specifics not verified',
                                      'src': [3]},
                           'self_hostable': {'v': 'partial',
                                             'note': 'Self-managed sites keep data; control plane is SaaS',
                                             'src': [3]},
                           'open_source_core': {'v': 'partial',
                                                'note': 'SDK + MCAP open; app/platform closed',
                                                'src': [1]}},
              'sources': [{'n': 1,
                           'title': 'foxglove-sdk 0.32.1 Python package source',
                           'url': 'https://pypi.org/project/foxglove-sdk/'},
                          {'n': 2,
                           'title': 'foxglove-client 0.24.0 (Data Platform REST client, api.py)',
                           'url': 'https://pypi.org/project/foxglove-client/'},
                          {'n': 3, 'title': 'Foxglove API reference', 'url': 'https://docs.foxglove.dev/api'},
                          {'n': 4, 'title': 'Foxglove — events', 'url': 'https://docs.foxglove.dev/docs/events'},
                          {'n': 5,
                           'title': 'Foxglove — sessions',
                           'url': 'https://docs.foxglove.dev/docs/data/sessions'},
                          {'n': 6,
                           'title': 'Foxglove Foxlet — manage data',
                           'url': 'https://docs.foxglove.dev/docs/fleet/foxlet/manage-data'},
                          {'n': 7,
                           'title': 'Foxglove — improved device timeline',
                           'url': 'https://foxglove.dev/blog/announcing-improved-device-timeline'},
                          {'n': 8,
                           'title': 'Foxglove — programmatic layouts',
                           'url': 'https://foxglove.dev/blog/announcing-programmatic-layouts-in-foxglove'},
                          {'n': 9,
                           'title': 'Foxglove 2.0 — open-source change',
                           'url': 'https://discourse.openrobotics.org/t/foxglove-2-0-integrated-ui-new-pricing-and-open-source-changes/36583'},
                          {'n': 10,
                           'title': 'Lichtblick (MPL-2.0 fork)',
                           'url': 'https://github.com/lichtblick-suite/lichtblick'}],
              'uncertainties': 'Recording/Device/Event dataclass fields are inferred from client request/response keys '
                               '(start, end, importStatus, path, key, sessionId, eventTypeId), not a published schema. '
                               'Automations (trigger rules/alerts) and site self-hosting not read in detail. Foxlet '
                               'ring buffer/event capture not found. Blogs 7-8 cited via vault note, not re-fetched.',
              'short': 'Foxglove',
              'pseudocode': '"""Foxglove (SDK + Data Platform + Foxlet agent) — domain model.\n'
                            '\n'
                            'Shape: device x recording (MCAP file) x topic, with typed Event time spans; sessions '
                            'group one\n'
                            "device's recordings; datasets hold versioned episodes (time windows over recordings); a\n"
                            'device-wide coverage timeline is the Find front door; layouts are data.\n'
                            '\n'
                            'Sources:\n'
                            '[1] https://pypi.org/project/foxglove-sdk/  (0.32.1 wheel: foxglove/__init__.py, '
                            'channel.py, _foxglove_py/*.pyi, layouts/, datasets/)\n'
                            '[2] https://pypi.org/project/foxglove-client/  (0.24.0 wheel: foxglove/client/api.py, '
                            'REST /v1/*)\n'
                            '[3] https://docs.foxglove.dev/api\n'
                            '[4] https://docs.foxglove.dev/docs/events\n'
                            '[5] https://docs.foxglove.dev/docs/data/sessions\n'
                            '[6] https://docs.foxglove.dev/docs/fleet/foxlet/manage-data\n'
                            '[7] https://foxglove.dev/blog/announcing-improved-device-timeline\n'
                            '[8] https://foxglove.dev/blog/announcing-programmatic-layouts-in-foxglove\n'
                            '"""\n'
                            'from dataclasses import dataclass\n'
                            'from typing import Dict, List, Optional\n'
                            '@dataclass(frozen=True)\n'
                            'class Channel:  # [1] foxglove.Channel — SDK typed stream (fans out to MCAP + websocket '
                            'sinks)\n'
                            '    topic: str\n'
                            '    message_encoding: str\n'
                            '    schema: Optional["Schema"]\n'
                            '    metadata: Dict[str, str]\n'
                            '@dataclass(frozen=True)\n'
                            'class Schema:  # [1] _foxglove_py.Schema\n'
                            '    name: str\n'
                            '    encoding: str\n'
                            '    data: bytes\n'
                            '@dataclass(frozen=True)\n'
                            'class Device:  # [2][3] /v1/devices\n'
                            '    id: str\n'
                            '    name: str\n'
                            '    project_id: str\n'
                            '    properties: Dict[str, object]  # custom properties; Foxlet retention settings live '
                            'here [6]\n'
                            '@dataclass(frozen=True)\n'
                            'class Recording:  # [2][3] /v1/recordings — one imported or edge-indexed file\n'
                            '    id: str\n'
                            '    key: Optional[str]\n'
                            '    path: str\n'
                            '    device_id: str\n'
                            '    start: str\n'
                            '    end: str\n'
                            '    import_status: str  # incl. edge recordings not yet imported [6]\n'
                            '    session_id: Optional[str]\n'
                            '@dataclass(frozen=True)\n'
                            'class Session:  # [5] groups recordings of ONE device (drive, mission, field test)\n'
                            '    id: str\n'
                            '    key: Optional[str]\n'
                            '    device_id: str\n'
                            '    properties: Dict[str, object]\n'
                            '@dataclass(frozen=True)\n'
                            'class Event:  # [2][4] typed time span on a device\n'
                            '    id: str\n'
                            '    device_id: str\n'
                            '    start: str\n'
                            '    end: Optional[str]  # zero-duration allowed\n'
                            '    event_type_id: Optional[str]\n'
                            '    properties: Dict[str, object]\n'
                            '    metadata: Dict[str, str]\n'
                            '@dataclass(frozen=True)\n'
                            'class EventType:  # [4] admin-defined: name, color, ordered typed properties\n'
                            '    id: str\n'
                            '    name: str\n'
                            '    color: str\n'
                            '    properties: List[Dict[str, str]]\n'
                            '@dataclass(frozen=True)\n'
                            'class Episode:  # [1] datasets/reader.py _Episode, [2] /v1/episodes — versioned time '
                            'window\n'
                            '    id: str\n'
                            '    start_time: str\n'
                            '    end_time: str\n'
                            '    version: int\n'
                            '    properties: Optional[Dict[str, object]]\n'
                            '@dataclass(frozen=True)\n'
                            'class Layout:  # [1] foxglove.layouts.Layout — panels as Python dataclasses [8]\n'
                            '    content: object\n'
                            '    variables: Optional[Dict[str, object]]\n'
                            '    user_scripts: Optional[object]\n'
                            '\n'
                            '# --- SDK verbs (foxglove.*) ---\n'
                            'def open_mcap(path, *, allow_overwrite=False, context=None, channel_filter=None, '
                            'writer_options=None): ...  # -> his verb: record  # [1]\n'
                            'def log(topic, message, *, log_time=None, sink_id=None): ...  # -> his verb: log  # [1]\n'
                            'def Channel_log(channel, msg, *, log_time=None, sink_id=None): ...  # -> his verb: log  # '
                            '[1]\n'
                            'def MCAPWriter_write_metadata(writer, name, metadata): ...  # -> his verb: write  # [1]\n'
                            'def MCAPWriter_attach(writer, *, log_time, create_time, name, media_type, data): ...  # '
                            '-> his verb: write  # [1]\n'
                            'def MCAPWriter_close(writer): ...  # -> his verb: save  # [1]\n'
                            'def start_server(*, name=None, host="127.0.0.1", port=8765, playback_time_range=None): '
                            '...  # -> his verb: view (live websocket)  # [1]\n'
                            'def start_gateway(*, name=None, device_token=None, capabilities=None): ...  # -> his '
                            'verb: view (remote access via cloud)  # [1]\n'
                            '# --- Data Platform verbs (foxglove.client.Client) ---\n'
                            'def Client_upload_data(client, *, device_id=None, filename, data, session_id=None): ...  '
                            '# -> his verb: upload  # [2]\n'
                            'def Client_import_recording_from_edge(client, *, recording_id): ...  # -> his verb: '
                            'upload (on demand from Foxlet)  # [2][6]\n'
                            'def Client_get_recordings(client, *, device_id=None, start=None, end=None, '
                            'metadata_query=None): ...  # -> his verb: find  # [2]\n'
                            'def Client_get_coverage(client, *, start=None, end=None, device_id=None, tolerance=None, '
                            'include_edge_recordings=None): ...  # -> his verb: find  # [2][7]\n'
                            'def Client_get_topics(client, *, device_id=None, start=None, end=None): ...  # -> his '
                            'verb: find  # [2]\n'
                            'def Client_create_event(client, *, device_id=None, start, end, properties=None, '
                            'event_type_id=None): ...  # -> his verb: log  # [2][4]\n'
                            'def Client_get_events(client, *, device_id=None, start=None, end=None, query=None, '
                            'event_type_id=None): ...  # -> his verb: find  # [2][4]\n'
                            'def Client_download_data(client, *, device_id=None, start=None, end=None, topics=None, '
                            'output_format="mcap", recording_id=None, episode_id=None): ...  # -> his verb: download '
                            '(clip export)  # [2]\n'
                            'def Client_create_episodes(client, *, project_id, episodes): ...  # -> his verb: other '
                            '(curate)  # [2]\n'
                            'def read_dataset(dataset_id, *, version, topics, read_episode, split=None): ...  # -> his '
                            'verb: load (torch/ray)  # [1]\n'},
 'freedom': {'slug': 'freedom',
             'name': 'Freedom Robotics (Agent + Link + REST)',
             'url': 'https://docs.freedomrobotics.ai',
             'one_line': 'Robot fleet monitoring/teleop SaaS: an on-device Agent uploads ROS-typed topic messages at '
                         'per-topic rates to a cloud you scrub, alert on and share time-range replays from.',
             'model_shape': 'account x device x ROS-typed topic x message, per-topic upload rate; alerts as spans; '
                            'zones as fleet tree',
             'status': 'dormant/defunct: app, api and marketing domains unreachable 2026-12-07; only the readme.io '
                       'docs site still answers',
             'licence': 'closed SaaS; Agent installed by curl|python, no public source found',
             'open_source': 'no',
             'copyable_whole': 'no',
             'copyable_note': "Nothing runnable is left: no public SDK repo (github 'freedomrobotics' is an unrelated "
                              'FTC team), cloud is down; only the docs describe the model.',
             'cohesion': {'score': 4,
                          'note': 'Topic+type+message runs from Link/ROS/REST through bandwidth settings to STREAM '
                                  'cards and alerts unchanged; it borrows ROS vocabulary throughout.'},
             'maturity': {'score': 1, 'note': 'Founded ~2018, docs last updated ~2022; service now offline.'},
             'family_guess': 'device-stream-datapoint fleet (ROS-topic flavoured)',
             'types': [{'name': 'Link',
                        'role': 'Python handle to the local Agent, named per node; receives commands by callback',
                        'src': [1]},
                       {'name': 'Message',
                        'role': '{platform, utc_time, topic, type, data} - one ROS-typed message',
                        'src': [2]},
                       {'name': 'Topic',
                        'role': 'name (starts with /) + type (ROS msg type), unique per device',
                        'src': [3]},
                       {'name': 'Bandwidth setting',
                        'role': 'per-topic upload Hz, include/exclude lists, /* default 1 Hz',
                        'src': [4]},
                       {'name': 'Device', 'role': 'robot running the Agent; account/device ids', 'src': [7]},
                       {'name': 'Fleet / Zone', 'role': 'fleet holds zones; zones hold zones or devices', 'src': [8]},
                       {'name': 'Alert',
                        'role': 'name, description, level, device, created_at; resolvable; csv export',
                        'src': [6]},
                       {'name': 'Replay (share link)',
                        'role': 'view-only URL of a dashboard over a chosen time range with a note',
                        'src': [5]}],
             'functions': [{'vendor': 'freedom.message(topic, topic_type, data)', 'his_verb': 'log', 'src': [1]},
                           {'vendor': 'freedom.log(level, message)', 'his_verb': 'log', 'src': [1]},
                           {'vendor': 'freedom.image(...)', 'his_verb': 'log', 'src': [1]},
                           {'vendor': 'PUT /accounts/{account}/devices/{device}/data',
                            'his_verb': 'upload',
                            'src': [2]},
                           {'vendor': 'GET /accounts/{account}/devices/{device}/data?utc_start=-5m',
                            'his_verb': 'find',
                            'src': [2]},
                           {'vendor': 'STREAM page time controls (pause, +/-5 min, back to live)',
                            'his_verb': 'replay',
                            'src': [5]},
                           {'vendor': 'Create Share Link (time range + note)', 'his_verb': 'view', 'src': [5]},
                           {'vendor': 'Fleet Alerts download (csv)', 'his_verb': 'download', 'src': [6]}],
             'concepts': {'recording': "none: continuous per-device upload; 'replay' is scrubbing cloud history [5]",
                          'episode': 'none found',
                          'chunk': 'none exposed; Agent keeps an upload queue per topic (queue length shown in SYSTEM) '
                                   '[4]',
                          'clip': 'share link over a time range; Alert has a created_at moment [5][6]',
                          'timeline': 'one per-device timeline at the bottom of STREAM; no cross-device timeline seen '
                                      '[5]'},
             'diagram': {'nodes': [{'id': 'code', 'label': 'robot code / ROS', 'kind': 'edge'},
                                   {'id': 'agent', 'label': 'Freedom Agent (upload queue)', 'kind': 'edge'},
                                   {'id': 'cloud', 'label': 'Freedom cloud data API', 'kind': 'cloud'},
                                   {'id': 'alerts', 'label': 'triggers / alerts', 'kind': 'process'},
                                   {'id': 'app', 'label': 'STREAM dashboards / replay links', 'kind': 'viewer'}],
                         'edges': [{'from': 'code', 'to': 'agent', 'label': 'freedom.message / ROS topics'},
                                   {'from': 'agent', 'to': 'cloud', 'label': 'PUT .../data at per-topic Hz'},
                                   {'from': 'cloud', 'to': 'alerts', 'label': 'topic data bounds'},
                                   {'from': 'cloud', 'to': 'app', 'label': 'GET .../data?utc_start'},
                                   {'from': 'alerts', 'to': 'app', 'label': 'Fleet Alerts'}]},
             'features': {'typed_schemas': {'v': 'partial',
                                            'note': 'messages carry ROS type names; no schema shipped',
                                            'src': [3]},
                          'multi_timelines': {'v': 'no', 'note': 'single utc_time', 'src': [2]},
                          'python_sdk': {'v': 'yes', 'note': 'freedomrobotics.link.Link message/log/image', 'src': [1]},
                          'events_spans': {'v': 'partial',
                                           'note': 'alerts with resolve state, no explicit end time seen',
                                           'src': [6]},
                          'run_metadata': {'v': 'no', 'note': 'none found', 'src': []},
                          'attachments': {'v': 'no', 'note': 'none found', 'src': []},
                          'ring_buffer': {'v': 'no', 'note': 'only an upload queue', 'src': [4]},
                          'event_capture': {'v': 'partial',
                                            'note': 'tutorial: server-side script saves images on trigger topic',
                                            'src': [9]},
                          'trigger_language': {'v': 'no', 'note': 'form-based topic data bounds', 'src': [10]},
                          'per_stream_rate': {'v': 'yes',
                                              'note': 'per-topic upload Hz, include/exclude wildcards',
                                              'src': [4]},
                          'upload_on_demand': {'v': 'no',
                                               'note': 'everything included uploads continuously',
                                               'src': [4]},
                          'retention': {'v': 'unknown', 'note': 'not in docs read', 'src': []},
                          'chunked_index': {'v': 'unknown', 'note': 'not documented', 'src': []},
                          'open_format': {'v': 'no', 'note': 'JSON over proprietary API', 'src': [2]},
                          'device_timeline': {'v': 'yes', 'note': 'STREAM time scrubber per device', 'src': [5]},
                          'signal_stats': {'v': 'partial',
                                           'note': 'Statistics (topic data bounds) and bandwidth stats',
                                           'src': [10, 4]},
                          'query_language': {'v': 'no', 'note': 'time-window GET only', 'src': [2]},
                          'tag_search': {'v': 'partial', 'note': 'zones group devices; no tags seen', 'src': [8]},
                          'cross_session_timeline': {'v': 'partial',
                                                     'note': 'continuous per-device history',
                                                     'src': [5]},
                          'clip_export': {'v': 'partial',
                                          'note': 'share link over time range; alerts csv',
                                          'src': [5, 6]},
                          'viewer': {'v': 'yes', 'note': 'STREAM dashboards with typed renderers', 'src': [3]},
                          'layouts_as_data': {'v': 'unknown', 'note': 'dashboards configurable in UI only', 'src': []},
                          'live_and_history': {'v': 'yes',
                                               'note': 'same STREAM page pauses, rewinds, returns to live',
                                               'src': [5]},
                          'multimodal': {'v': 'yes', 'note': 'maps, odometry, lidar, video, state cards', 'src': [3]},
                          'playback': {'v': 'no', 'note': 'replay is viewing only', 'src': [5]},
                          'recompute': {'v': 'no', 'note': 'none', 'src': []},
                          'determinism': {'v': 'no', 'note': 'none', 'src': []},
                          'derived_layers': {'v': 'no', 'note': 'none', 'src': []},
                          'episodes': {'v': 'no', 'note': 'none', 'src': []},
                          'edge_agent': {'v': 'yes', 'note': 'Freedom Agent Linux daemon', 'src': [7]},
                          'fleet_registry': {'v': 'yes', 'note': 'fleets, zones, devices', 'src': [8]},
                          'alerts': {'v': 'yes', 'note': 'smart notifications, severity escalation', 'src': [6]},
                          'self_hostable': {'v': 'no', 'note': 'SaaS', 'src': []},
                          'open_source_core': {'v': 'no', 'note': 'no public source', 'src': []}},
             'sources': [{'n': 1,
                          'title': 'Python Module (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/python-module-1'},
                         {'n': 2,
                          'title': 'Connect with REST API (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/connect-with-rest-api'},
                         {'n': 3,
                          'title': 'Configure Topics (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/topics'},
                         {'n': 4,
                          'title': 'Tune Bandwidth (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/bandwidth-tuning'},
                         {'n': 5,
                          'title': 'Create Replays (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/sharing-replays'},
                         {'n': 6,
                          'title': 'Fleet Alerts (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/alerts-overview'},
                         {'n': 7,
                          'title': 'Freedom Agent (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/install'},
                         {'n': 8,
                          'title': 'Fleets (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/zone-management'},
                         {'n': 9,
                          'title': 'Trigger remote data capture (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/capture-important-images-and-log-remotely-on-a-trigger'},
                         {'n': 10,
                          'title': 'Tutorial: Topic Data Bounds (vault clipping)',
                          'url': 'https://docs.freedomrobotics.ai/docs/tutorial-topic-data-bounds'}],
             'uncertainties': 'All from 2022-era docs clippings; no SDK source exists publicly. freedom.image argument '
                              'names not visible in the clipping (truncated). Alert fields inferred from Fleet Alerts '
                              'UI columns. Status: app/api/marketing hosts failed to connect on 2026-12-07, no '
                              'shutdown notice found.',
             'short': 'Freedom',
             'pseudocode': '"""Freedom Robotics (Agent + Link Python module + REST API) - domain model. Company '
                           'dormant.\n'
                           '\n'
                           'Shape: account x device x ROS-style topic (name + type) x message, uploaded per-topic at a '
                           'set\n'
                           'rate from the on-device Agent; the cloud STREAM page scrubs any past time range (replay = '
                           'a\n'
                           'shared time-range link). Alerts are the span noun. No file/recording noun.\n'
                           '\n'
                           '[1] https://docs.freedomrobotics.ai/docs/python-module-1 (clipping: Reference/Python '
                           'Module.md)\n'
                           '[2] https://docs.freedomrobotics.ai/docs/connect-with-rest-api (clipping)\n'
                           '[3] https://docs.freedomrobotics.ai/docs/topics (clipping: Configure Topics.md)\n'
                           '[4] https://docs.freedomrobotics.ai/docs/bandwidth-tuning (clipping: Tune Bandwidth.md)\n'
                           '[5] https://docs.freedomrobotics.ai/docs/sharing-replays (clipping: Create Replays.md)\n'
                           '[6] https://docs.freedomrobotics.ai/docs/alerts-overview (clipping: Fleet Alerts.md)\n'
                           '[7] https://docs.freedomrobotics.ai/docs/install (clipping: Freedom Agent.md)\n'
                           '[8] https://docs.freedomrobotics.ai/docs/zone-management (clipping: Fleets.md)\n'
                           '"""\n'
                           'from dataclasses import dataclass\n'
                           'from typing import Dict, List, Optional\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Link:  # [1] freedomrobotics.link.Link(name="core", command_callback=...)\n'
                           '    name: str\n'
                           '    command_callback: Optional[object]\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Message:  # [2] REST body of PUT .../devices/{device}/data\n'
                           '    platform: str  # "custom" | "ros"\n'
                           '    utc_time: float\n'
                           '    topic: str  # "/location"\n'
                           '    type: str  # ROS type string, e.g. "sensor_msgs/NavSatFix"\n'
                           '    data: dict\n'
                           '    expiration_secs: Optional[int]  # commands only\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Topic:  # [3] name + type, unique per device\n'
                           '    name: str\n'
                           '    type: str\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class BandwidthSetting:  # [4] SETTINGS -> BANDWIDTH, default "/*" at 1 Hz\n'
                           '    included_topics: Dict[str, float]  # topic (wildcard ok) -> upload Hz\n'
                           '    excluded_topics: List[str]\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Device:  # [7][8] one robot running the Agent, placed in a zone\n'
                           '    account: str\n'
                           '    device: str\n'
                           '    name: str\n'
                           '    zone: Optional[str]\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Zone:  # [8] fleets hold zones; zones hold zones or devices\n'
                           '    name: str\n'
                           '    parent: Optional[str]\n'
                           '    devices: List[str]\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Alert:  # [6] triggered on connectivity/data bounds/diagnostics; resolve-able\n'
                           '    name: str\n'
                           '    description: str\n'
                           '    level: str\n'
                           '    device: str\n'
                           '    created_at: float\n'
                           '    resolved: bool\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class ShareLink:  # [5] "replay": view-only URL over a dashboard + time range + note\n'
                           '    dashboard: str\n'
                           '    utc_start: float\n'
                           '    utc_end: float\n'
                           '    message: str\n'
                           '\n'
                           '\n'
                           '# --- Link python module (on robot) ---\n'
                           'def Link_message(topic, topic_type, data): ...  # freedom.message("/topic", "topic_type", '
                           '{...}) -> his verb: log [1]\n'
                           'def Link_log(level, message): ...  # freedom.log("info", "Low power") -> his verb: log '
                           '[1]\n'
                           'def Link_image(topic, image): ...  # freedom.image(...) (args guessed) -> his verb: log '
                           '[1]\n'
                           '# --- REST ---\n'
                           'def put_device_data(account, device, messages): ...  # PUT /accounts/{a}/devices/{d}/data '
                           '-> his verb: upload [2]\n'
                           'def get_device_data(account, device, utc_start="-5m", pagination=True): ...  # GET '
                           '.../data -> his verb: find [2]\n'
                           'def create_share_link(dashboard, time_range, message): ...  # UI "Create Share Link" -> '
                           'his verb: view [5]\n'},
 'groot2': {'slug': 'groot2',
            'name': 'Groot2 / BehaviorTree.CPP loggers',
            'url': 'https://www.behaviortree.dev/groot/',
            'one_line': "BehaviorTree.CPP's status-change loggers (.btlog, SQLite, Chrome trace, live ZMQ) and the "
                        'Groot2 editor/monitor/log-replay app.',
            'model_shape': 'static tree XML + append-only (timestamp, node_uid, status) transitions; SQLite adds a '
                           'session per run',
            'status': 'active (BT.CPP 4.11.1, pushed 2026-11-13; Groot2 commercial app maintained)',
            'licence': 'BT.CPP MIT; Groot2 closed-source freeware (≤20 nodes in monitor/log replay), PRO €590/yr',
            'open_source': 'partial',
            'copyable_whole': 'partial',
            'copyable_note': 'Loggers and file formats are open (MIT, documented in headers); the viewer/replayer '
                             'Groot2 is closed and node-capped on free tier.',
            'cohesion': {'score': 4,
                         'note': 'Tree + node_uid + NodeStatus transition is one vocabulary from callback to file to '
                                 'Groot2; SQLite adds session/duration/extra_data.'},
            'maturity': {'score': 4, 'note': 'BT.CPP widely used (Nav2, MoveIt); FileLogger2 format stable since v4.'},
            'family_guess': 'event log of state transitions over a static structure (trace-like)',
            'types': [{'name': 'StatusChangeLogger',
                       'role': 'abstract logger subscribed to a tree; callback(timestamp, node, prev_status, status)',
                       'src': [1]},
                      {'name': 'NodeStatus', 'role': 'IDLE, RUNNING, SUCCESS, FAILURE, SKIPPED', 'src': [1]},
                      {'name': 'FileLogger2::Transition',
                       'role': 'timestamp_usec, node_uid (uint16), status (uint8); 9 bytes on disk',
                       'src': [2]},
                      {'name': '.btlog file',
                       'role': '4-byte XML size + tree XML + 8-byte first timestamp + transitions',
                       'src': [2]},
                      {'name': 'SqliteLogger tables',
                       'role': 'Definitions(session_id, date, xml_tree), Nodes(session_id, fullpath, node_uid), '
                               'Transitions(timestamp, session_id, node_uid, duration, state, extra_data)',
                       'src': [3]},
                      {'name': 'Groot2Publisher',
                       'role': 'live ZMQ server on server_port and +1; tree, status, blackboard, hooks/breakpoints, '
                               'recording',
                       'src': [4, 5]}],
            'functions': [{'vendor': 'StatusChangeLogger::callback(timestamp, node, prev_status, status)',
                           'his_verb': 'log',
                           'src': [1]},
                          {'vendor': 'StatusChangeLogger::flush()', 'his_verb': 'save', 'src': [1]},
                          {'vendor': 'FileLogger2(tree, filepath)', 'his_verb': 'record', 'src': [2]},
                          {'vendor': 'SqliteLogger(tree, file, append)', 'his_verb': 'record', 'src': [3]},
                          {'vendor': 'SqliteLogger::setAdditionalCallback(func)', 'his_verb': 'log', 'src': [3]},
                          {'vendor': 'MinitraceLogger(tree, filename_json)', 'his_verb': 'record', 'src': [6]},
                          {'vendor': 'Groot2Publisher(tree, server_port=1667)', 'his_verb': 'view', 'src': [4]},
                          {'vendor': 'Groot2 protocol TOGGLE_RECORDING / GET_TRANSITIONS',
                           'his_verb': 'download',
                           'src': [5]},
                          {'vendor': 'Groot2 Log Replay (open .btlog)', 'his_verb': 'replay', 'src': [7]}],
            'concepts': {'recording': 'A .btlog file = one logger lifetime; SqliteLogger appends one Definitions '
                                      'session per run; Groot2 monitor can toggle recording [2][3][5].',
                         'episode': 'none (a tree tick-to-completion is not a stored unit) [1].',
                         'chunk': 'none; FileLogger2 writes transition batches from a writer thread [2].',
                         'clip': 'Implicit: RUNNING spans between transitions; SQLite stores duration; Groot2 filters '
                                 'by time range [3][7].',
                         'timeline': 'One per log (absolute or relative TimestampType); no cross-run timeline [1].'},
            'diagram': {'nodes': [{'id': 'tree', 'label': 'BT.CPP Tree (tickWhileRunning)', 'kind': 'edge'},
                                  {'id': 'logger', 'label': 'StatusChangeLogger subclasses', 'kind': 'process'},
                                  {'id': 'files', 'label': '.btlog / .db (SQLite) / trace .json', 'kind': 'store'},
                                  {'id': 'groot', 'label': 'Groot2 (monitor + log replay)', 'kind': 'viewer'}],
                        'edges': [{'from': 'tree',
                                   'to': 'logger',
                                   'label': 'callback(timestamp, node, prev_status, status)'},
                                  {'from': 'logger',
                                   'to': 'files',
                                   'label': 'FileLogger2 / SqliteLogger / MinitraceLogger'},
                                  {'from': 'logger', 'to': 'groot', 'label': 'Groot2Publisher (ZMQ, live)'},
                                  {'from': 'files', 'to': 'groot', 'label': 'open .btlog (Log Replay)'}]},
            'features': {'typed_schemas': {'v': 'partial',
                                           'note': 'fixed transition record; tree XML describes nodes and ports',
                                           'src': [2]},
                         'multi_timelines': {'v': 'no', 'note': 'one timestamp per transition', 'src': [2]},
                         'python_sdk': {'v': 'no', 'note': 'C++ only (py bindings are community)', 'src': [1]},
                         'events_spans': {'v': 'partial',
                                          'note': 'transitions imply RUNNING spans; SQLite stores duration',
                                          'src': [3]},
                         'run_metadata': {'v': 'partial',
                                          'note': 'SQLite Definitions: date + xml_tree per session',
                                          'src': [3]},
                         'attachments': {'v': 'partial', 'note': 'tree XML embedded in log', 'src': [2]},
                         'ring_buffer': {'v': 'unknown',
                                         'note': 'Groot2Publisher keeps transitions for GET_TRANSITIONS; buffer size '
                                                 'not checked',
                                         'src': [5]},
                         'event_capture': {'v': 'no', 'note': 'none', 'src': []},
                         'trigger_language': {'v': 'no', 'note': 'none', 'src': []},
                         'per_stream_rate': {'v': 'partial',
                                             'note': 'enableTransitionToIdle / setEnabled only',
                                             'src': [1]},
                         'upload_on_demand': {'v': 'partial',
                                              'note': 'GET_TRANSITIONS pulls from running executor on request',
                                              'src': [5]},
                         'retention': {'v': 'no', 'note': 'none', 'src': []},
                         'chunked_index': {'v': 'no', 'note': 'flat file / SQLite rows', 'src': [2, 3]},
                         'open_format': {'v': 'yes',
                                         'note': '.btlog layout and SQLite schema documented in headers',
                                         'src': [2, 3]},
                         'device_timeline': {'v': 'no', 'note': 'none', 'src': []},
                         'signal_stats': {'v': 'partial',
                                          'note': 'Groot2 shows RUNNING time and status counts per node',
                                          'src': [7]},
                         'query_language': {'v': 'partial', 'note': 'SQL over SqliteLogger db', 'src': [3]},
                         'tag_search': {'v': 'partial',
                                        'note': 'Groot2 filters transitions by node name/time',
                                        'src': [7]},
                         'cross_session_timeline': {'v': 'no', 'note': 'per-run logs', 'src': [3]},
                         'clip_export': {'v': 'no', 'note': 'none', 'src': []},
                         'viewer': {'v': 'yes', 'note': 'Groot2', 'src': [7]},
                         'layouts_as_data': {'v': 'no', 'note': 'none', 'src': []},
                         'live_and_history': {'v': 'yes', 'note': 'monitor live + log replay in same app', 'src': [7]},
                         'multimodal': {'v': 'no', 'note': 'tree only', 'src': [7]},
                         'playback': {'v': 'yes',
                                      'note': 'Groot2 log replay at varying speed (visual only)',
                                      'src': [7]},
                         'recompute': {'v': 'no', 'note': 'none', 'src': []},
                         'determinism': {'v': 'no', 'note': 'none', 'src': []},
                         'derived_layers': {'v': 'no', 'note': 'none', 'src': []},
                         'episodes': {'v': 'no', 'note': 'none', 'src': []},
                         'edge_agent': {'v': 'no', 'note': 'in-process loggers', 'src': [1]},
                         'fleet_registry': {'v': 'no', 'note': 'none', 'src': []},
                         'alerts': {'v': 'no', 'note': 'PRO breakpoints/fault injection, no alerts', 'src': [7]},
                         'self_hostable': {'v': 'yes', 'note': 'all local', 'src': [7]},
                         'open_source_core': {'v': 'partial', 'note': 'BT.CPP MIT; Groot2 closed', 'src': [7]}},
            'sources': [{'n': 1,
                         'title': 'abstract_logger.h',
                         'url': 'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/abstract_logger.h'},
                        {'n': 2,
                         'title': 'bt_file_logger_v2.h',
                         'url': 'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/bt_file_logger_v2.h'},
                        {'n': 3,
                         'title': 'bt_sqlite_logger.h',
                         'url': 'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/bt_sqlite_logger.h'},
                        {'n': 4,
                         'title': 'groot2_publisher.h',
                         'url': 'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/groot2_publisher.h'},
                        {'n': 5,
                         'title': 'groot2_protocol.h',
                         'url': 'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/groot2_protocol.h'},
                        {'n': 6,
                         'title': 'bt_minitrace_logger.h',
                         'url': 'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/bt_minitrace_logger.h'},
                        {'n': 7, 'title': 'Groot2 product page', 'url': 'https://www.behaviortree.dev/groot/'}],
            'uncertainties': 'Groot2 page does not name file formats; .btlog support is from BT.CPP docs/memory, '
                             'SQLite .db support in Groot2 unverified. The stored Transition has no prev_status (only '
                             'the callback has it). Groot2Publisher transition buffer size not checked.',
            'short': 'Groot2',
            'pseudocode': '"""Groot2 / BehaviorTree.CPP loggers (BT.CPP 4.11.1).\n'
                          '\n'
                          'Model shape: one tree XML (static) + an append-only list of status Transitions\n'
                          '(timestamp, node_uid, status) from a StatusChangeLogger callback; per-run session in '
                          'SQLite.\n'
                          'Sources:\n'
                          '[1] '
                          'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/abstract_logger.h\n'
                          '[2] '
                          'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/bt_file_logger_v2.h\n'
                          '[3] '
                          'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/bt_sqlite_logger.h\n'
                          '[4] '
                          'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/groot2_publisher.h\n'
                          '[5] '
                          'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/groot2_protocol.h\n'
                          '[6] '
                          'https://github.com/BehaviorTree/BehaviorTree.CPP/blob/master/include/behaviortree_cpp/loggers/bt_minitrace_logger.h\n'
                          '[7] https://www.behaviortree.dev/groot/\n'
                          '"""\n'
                          'from dataclasses import dataclass\n'
                          '\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class NodeStatus:  # enum: IDLE=0 RUNNING=1 SUCCESS=2 FAILURE=3 SKIPPED=4\n'
                          '    value: int\n'
                          '\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class Transition:  # FileLogger2::Transition, 9 bytes on disk (6-byte relative ts) [2]\n'
                          '    timestamp_usec: int\n'
                          '    node_uid: int  # uint16\n'
                          '    status: int  # uint8 NodeStatus; prev_status only in callback, not stored\n'
                          '\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class BtLogFile:  # .btlog layout [2]\n'
                          '    xml_size: int  # first 4 bytes\n'
                          '    xml_tree: str  # tree XML with node uids\n'
                          '    first_timestamp_usec: int  # 8 bytes, epoch\n'
                          '    transitions: list  # [Transition]\n'
                          '\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class Definitions:  # SqliteLogger table: one row per session (run) [3]\n'
                          '    session_id: int\n'
                          '    date: str\n'
                          '    xml_tree: str\n'
                          '\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class Nodes:  # SqliteLogger table [3]\n'
                          '    session_id: int\n'
                          '    fullpath: str\n'
                          '    node_uid: int\n'
                          '\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class Transitions:  # SqliteLogger table [3]\n'
                          '    timestamp: int\n'
                          '    session_id: int\n'
                          '    node_uid: int\n'
                          '    duration: int\n'
                          '    state: int\n'
                          '    extra_data: str  # from setAdditionalCallback\n'
                          '\n'
                          '\n'
                          '# StatusChangeLogger::callback(Duration timestamp, const TreeNode& node, NodeStatus '
                          'prev_status, NodeStatus status)\n'
                          'def StatusChangeLogger_callback(timestamp, node, prev_status, status): ...  # -> his verb: '
                          'log  # [1]\n'
                          'def StatusChangeLogger_flush(logger): ...  # -> his verb: save  # [1]\n'
                          'def StatusChangeLogger_setTimestampType(logger, type): ...  # absolute|relative -> his '
                          'verb: other  # [1]\n'
                          'def FileLogger2(tree, filepath): ...  # .btlog writer thread -> his verb: record  # [2]\n'
                          'def SqliteLogger(tree, file, append=False): ...  # -> his verb: record  # [3]\n'
                          'def SqliteLogger_setAdditionalCallback(logger, func): ...  # -> his verb: log  # [3]\n'
                          'def MinitraceLogger(tree, filename_json): ...  # Chrome trace JSON -> his verb: record  # '
                          '[6]\n'
                          'def Groot2Publisher(tree, server_port=1667): ...  # ZMQ on port, port+1 -> his verb: view  '
                          '# [4]\n'
                          "# Groot2 protocol requests: TOGGLE_RECORDING='r', GET_TRANSITIONS='t', FULLTREE='T', "
                          "STATUS='S', BLACKBOARD='B'\n"
                          'def Groot2Protocol_TOGGLE_RECORDING(): ...  # -> his verb: record  # [5]\n'
                          'def Groot2Protocol_GET_TRANSITIONS(): ...  # -> his verb: download  # [5]\n'
                          'def Groot2_log_replay(btlog_path): ...  # Groot2 app (closed), filter by name/time -> his '
                          'verb: replay  # [7]\n'},
 'heex': {'slug': 'heex',
          'name': 'Heex Technologies (Heex SDK + Smart-Data Platform)',
          'url': 'https://www.heex.io',
          'one_line': "Edge 'smart data' capture: an on-robot agent watches signals against cloud-configured triggers "
                      'and, when one fires, records only a time range around the event and ships it with labels to '
                      'Heex Cloud.',
          'model_shape': 'System x Trigger (signals + conditions -> recording ranges) -> Event + Recorder slices '
                         '(MCAP) + labels',
          'status': 'active (Python SDK doc 2025.9.3; doc.heex.io offline 2026-12-07)',
          'licence': 'closed (SDK binaries + cloud)',
          'open_source': 'no',
          'copyable_whole': 'no',
          'copyable_note': 'SDK is a closed pybind11/C++ library talking to the closed HeexKERNEL; cloud, trigger '
                           'editor and viewer hosted.',
          'cohesion': {'score': 4,
                       'note': 'Trigger/Signal/Event/Label hold from cloud config to edge to viewer; the SDK speaks '
                               'Monitor/Recorder/Implementation while the UI speaks Systems/Smart-Data.'},
          'maturity': {'score': 2, 'note': 'French startup (~2019); small public footprint; docs site currently down.'},
          'family_guess': 'edge event-triggered capture (trigger -> ring buffer -> clip)',
          'types': [{'name': 'Trigger',
                     'role': 'signals to monitor + conditions (if) + recording ranges (then); priority; pushed to '
                             'systems',
                     'src': [2]},
                    {'name': 'Monitor',
                     'role': "SDK node that feeds signal values to the Kernel's condition evaluator",
                     'src': [1, 2]},
                    {'name': 'Recorder',
                     'role': 'SDK node keeping a rolling buffer per signal and writing the event slice (MCAP)',
                     'src': [1, 2]},
                    {'name': 'MonitoringSignal',
                     'role': 'signal + condition (operator, value, unit, type)',
                     'src': [1]},
                    {'name': 'RecordingSignal',
                     'role': 'signal a recorder keeps, with start/end range around the event',
                     'src': [1]},
                    {'name': 'Event',
                     'role': 'fired trigger instance: eventId, triggerId, timestamp, system, labels',
                     'src': [1, 2]},
                    {'name': 'RecorderLabels', 'role': 'key/value labels (and GPS) attached to an event', 'src': [1]},
                    {'name': 'Implementation',
                     'role': 'binary built from the SDK implementing monitors/recorders inside an Agent',
                     'src': [2]},
                    {'name': 'System',
                     'role': 'a registered robot/device running an Agent; groups/labels',
                     'src': [2]}],
          'functions': [{'vendor': 'Monitor(uuid, serverIp, serverPort, implementationVersion)',
                         'his_verb': 'other',
                         'src': [1]},
                        {'vendor': 'Monitor.updateValue(value, timestamp) / updateValueBySignalName(value, timestamp, '
                                   'signalName)',
                         'his_verb': 'log',
                         'src': [1]},
                        {'vendor': 'Monitor.setConditionState(state, signalConditionId, timestamp)',
                         'his_verb': 'log',
                         'src': [1]},
                        {'vendor': 'Recorder.getSignalRecordingRange(triggerId, signalName)',
                         'his_verb': 'other',
                         'src': [1]},
                        {'vendor': 'Recorder.generateRequestedFilePaths(query: EventRecordingPartQuery, filepath)',
                         'his_verb': 'save',
                         'src': [1]},
                        {'vendor': 'Recorder.generateRequestedLabels(query: EventRecordingLabelsQuery, labels)',
                         'his_verb': 'log',
                         'src': [1]},
                        {'vendor': 'RecorderLabels.addLabel(key, value | HeexGps)', 'his_verb': 'log', 'src': [1]},
                        {'vendor': 'getAllTriggerInfos() / getTriggerInfo(uuid)', 'his_verb': 'find', 'src': [1]},
                        {'vendor': '(Recorder) transmits recordings to Heex Cloud', 'his_verb': 'upload', 'src': [2]}],
          'concepts': {'recording': 'No press-record; each Event yields per-recorder slice files (MCAP) over the '
                                    "trigger's range [1][2]",
                       'episode': 'none',
                       'chunk': "Recorder's rolling buffer per signal, trimmed outside the configured ranges [2]",
                       'clip': 'Event recording: signal range relative to the trigger, e.g. -30 s to +25 s [2]',
                       'timeline': 'Events listed per system/trigger in the cloud; no continuous timeline (only clips) '
                                   '[2]'},
          'diagram': {'nodes': [{'id': 'mon', 'label': 'Monitor (signals)', 'kind': 'edge'},
                                {'id': 'kernel', 'label': 'HeexKERNEL (condition evaluator)', 'kind': 'process'},
                                {'id': 'rec', 'label': 'Recorder rolling buffer', 'kind': 'edge'},
                                {'id': 'cloud', 'label': 'Heex Cloud Smart-Data', 'kind': 'cloud'},
                                {'id': 'ui', 'label': 'Events / Analytics UI', 'kind': 'viewer'}],
                      'edges': [{'from': 'mon', 'to': 'kernel', 'label': 'updateValue'},
                                {'from': 'kernel', 'to': 'rec', 'label': 'EventRecordingPartQuery'},
                                {'from': 'rec', 'to': 'kernel', 'label': 'generateRequestedFilePaths / Labels'},
                                {'from': 'kernel', 'to': 'cloud', 'label': 'event upload'},
                                {'from': 'cloud', 'to': 'ui', 'label': 'Smart-Data events'},
                                {'from': 'cloud', 'to': 'kernel', 'label': 'trigger config push'}]},
          'features': {'typed_schemas': {'v': 'partial',
                                         'note': 'signals typed (number/bool/string/zone) with units; ROS topic types',
                                         'src': [1]},
                       'multi_timelines': {'v': 'no', 'note': 'one UTC timestamp per update', 'src': [1]},
                       'python_sdk': {'v': 'yes', 'note': 'libHeexSdkPython (closed binary bindings)', 'src': [1]},
                       'events_spans': {'v': 'partial',
                                        'note': 'Event is a point + recording range; spans implicit',
                                        'src': [1, 2]},
                       'run_metadata': {'v': 'yes',
                                        'note': 'system labels, trigger labels, recorder labels',
                                        'src': [1]},
                       'attachments': {'v': 'partial', 'note': 'recorder slices are arbitrary files', 'src': [1]},
                       'ring_buffer': {'v': 'yes',
                                       'note': 'Recorder keeps rolling buffer per signal over configured ranges',
                                       'src': [2]},
                       'event_capture': {'v': 'yes', 'note': 'range like -30 s..+25 s around the trigger', 'src': [2]},
                       'trigger_language': {'v': 'partial',
                                            'note': 'structured conditions (operator/value per signal), no textual '
                                                    'language',
                                            'src': [1, 2]},
                       'per_stream_rate': {'v': 'unknown', 'note': 'not seen', 'src': [1]},
                       'upload_on_demand': {'v': 'partial', 'note': 'only triggered slices leave the edge', 'src': [3]},
                       'retention': {'v': 'unknown', 'note': 'not seen', 'src': [2]},
                       'chunked_index': {'v': 'no', 'note': 'clip files only', 'src': [2]},
                       'open_format': {'v': 'yes', 'note': 'recorder output MCAP', 'src': [2]},
                       'device_timeline': {'v': 'partial', 'note': 'per-system event list', 'src': [2]},
                       'signal_stats': {'v': 'no', 'note': 'none seen', 'src': [2]},
                       'query_language': {'v': 'no', 'note': 'filters by labels/groups/triggers', 'src': [2]},
                       'tag_search': {'v': 'yes', 'note': 'labels filter events', 'src': [2]},
                       'cross_session_timeline': {'v': 'no', 'note': 'clips only', 'src': [2]},
                       'clip_export': {'v': 'yes', 'note': 'every event is already a clip file', 'src': [2]},
                       'viewer': {'v': 'partial', 'note': 'event detail with thumbnails; analytics', 'src': [2]},
                       'layouts_as_data': {'v': 'no', 'note': 'none seen', 'src': [2]},
                       'live_and_history': {'v': 'unknown', 'note': 'not seen', 'src': [2]},
                       'multimodal': {'v': 'unknown', 'note': 'thumbnails/video seen; 3D unverified', 'src': [2]},
                       'playback': {'v': 'partial', 'note': "'Server Side Data Replay' listed", 'src': [3]},
                       'recompute': {'v': 'partial', 'note': 'same replay claim; details unknown', 'src': [3]},
                       'determinism': {'v': 'unknown', 'note': 'not seen', 'src': [3]},
                       'derived_layers': {'v': 'unknown', 'note': 'not seen', 'src': [2]},
                       'episodes': {'v': 'no', 'note': 'none', 'src': [2]},
                       'edge_agent': {'v': 'yes',
                                      'note': 'Agent + Kernel + Implementations on robot; ROS2 RDA nodes',
                                      'src': [2, 3]},
                       'fleet_registry': {'v': 'yes', 'note': 'Systems registered via CLI, groups/labels', 'src': [2]},
                       'alerts': {'v': 'yes', 'note': "'Incident Notifications' listed", 'src': [3]},
                       'self_hostable': {'v': 'unknown', 'note': 'not stated', 'src': [3]},
                       'open_source_core': {'v': 'no', 'note': 'closed', 'src': [3]}},
          'sources': [{'n': 1,
                       'title': 'Heex Python SDK docs (libHeexSdkPython 2025.9.3)',
                       'url': 'https://heex-public-bucket.s3.eu-central-1.amazonaws.com/heex-documentation/sdk-python-docs/sdk-python-doc-2025.9.3.html'},
                      {'n': 2,
                       'title': "Heex docs (doc.heex.io, offline 2026-12-07; read via Zach's 2025-07-26 screenshots in "
                                "vault 'Heex Documentaiton')",
                       'url': 'https://doc.heex.io/docs/getting-started/heex-overview'},
                      {'n': 3, 'title': 'Heex Technologies homepage', 'url': 'https://www.heex.io/'}],
          'uncertainties': 'doc.heex.io is down (Vercel DEPLOYMENT_NOT_FOUND / expired cert), so '
                           'Trigger/Agent/Implementation definitions, the -30s..+25s range and the MCAP rolling-buffer '
                           'Recorder come from 2025 screenshots in the vault; C++ SDK not read; Monitor/Recorder are '
                           'classes, Kernel/Smart Data Engine are closed processes; Event and System are UI nouns, not '
                           'SDK classes.',
          'short': 'Heex',
          'pseudocode': '"""Heex Technologies (heex.io) -- edge "smart data": capture only what a trigger asks for.\n'
                        '\n'
                        'Shape: on the robot an Agent runs Implementations built with the SDK: Monitors push signal '
                        'values to the\n'
                        "HeexKERNEL, which evaluates each Trigger's conditions; a fired Trigger makes an Event, and "
                        'the Kernel asks\n'
                        "every Recorder for its slice (a file over the trigger's recording range, e.g. -30 s..+25 s, "
                        'kept in a\n'
                        'rolling buffer) plus labels; the bundle ("Smart-Data") goes to Heex Cloud. Triggers are '
                        'pushed from the cloud.\n'
                        'Sources:\n'
                        '[1] '
                        'https://heex-public-bucket.s3.eu-central-1.amazonaws.com/heex-documentation/sdk-python-docs/sdk-python-doc-2025.9.3.html\n'
                        "[2] https://doc.heex.io/docs/getting-started/heex-overview  (offline 2026-12-07; Zach's "
                        '2025-07-26 screenshots in vault)\n'
                        '[3] https://www.heex.io/\n'
                        '"""\n'
                        'from dataclasses import dataclass\n'
                        'from typing import Optional\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class TriggerInfo:              # [1] full Trigger (signals + conditions + recording ranges) '
                        'lives in the cloud [2]\n'
                        '    uuid: str\n'
                        '    name: str\n'
                        '    description: str\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class MonitoringSignal:         # [1] a signal a Monitor feeds, with its condition\n'
                        '    id: str\n'
                        "    name: str                   # ROS form '/imu>angular_velocity>x'\n"
                        '    conditionId: str\n'
                        '    datasourceId: str\n'
                        '    signalType: int             # INTEGER | NUMBER | STRING | BOOLEAN | ZONE ...\n'
                        '    signalOperator: int         # IN | OUT | LESS_THAN ...\n'
                        '    value: str\n'
                        '    unit: int\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class RecordingSignal:          # [1] a signal a Recorder keeps; start/end = recording range '
                        'around the event\n'
                        '    id: str\n'
                        '    name: str\n'
                        '    datasourceId: str\n'
                        '    signalType: str\n'
                        '    start: float\n'
                        '    end: float\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class EventRecordingPartQuery:  # [1] Kernel -> Recorder: "give me your file for this event"\n'
                        '    eventId: str\n'
                        '    triggerId: str\n'
                        '    timestamp: str              # UTC ISO\n'
                        '    timestampedEventUuid: str\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class EventRecordingLabelsQuery:  # [1] Kernel -> Recorder: "give me your labels for this '
                        'event"\n'
                        '    eventId: str\n'
                        '    triggerId: str\n'
                        '    timestamp: str\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class RecorderLabels:           # [1] key/value labels attached to the event (addLabel, '
                        'HeexGps)\n'
                        '    labels: list\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class RecordingFilepath:        # [1] recorder -> file it produced for the event\n'
                        '    recorderUuid: str\n'
                        '    filepath: str\n'
                        '\n'
                        '# heex: Monitor(uuid, serverIp, serverPort, implementationVersion)\n'
                        'def Monitor(uuid, serverIp, serverPort, implementationVersion="1.0.0"): ...  # -> his verb: '
                        'other  # [1]\n'
                        '# heex: Monitor.updateValue\n'
                        'def Monitor_updateValue(monitor, value, timestamp=""): ...  # -> his verb: log  # [1]\n'
                        '# heex: Monitor.updateValueBySignalName\n'
                        'def Monitor_updateValueBySignalName(monitor, value, timestamp="", signalName=""): ...  # -> '
                        'his verb: log  # [1]\n'
                        '# heex: Monitor.setConditionState (custom signals)\n'
                        'def Monitor_setConditionState(monitor, state, signalConditionId, timestamp=""): ...  # -> his '
                        'verb: log  # [1]\n'
                        '# heex: Recorder.getSignalRecordingRange\n'
                        'def Recorder_getSignalRecordingRange(recorder, triggerId="", signalName=""): ...  # -> his '
                        'verb: other  # [1]\n'
                        '# heex: Recorder.generateRequestedFilePaths (override: write the slice, return its path)\n'
                        'def Recorder_generateRequestedFilePaths(recorder, query, filepath): ...  # -> his verb: save  '
                        '# [1]\n'
                        '# heex: Recorder.generateRequestedLabels (override: label the event)\n'
                        'def Recorder_generateRequestedLabels(recorder, query, labels): ...  # -> his verb: log  # '
                        '[1]\n'
                        '# heex: Monitor/Recorder.getAllTriggerInfos\n'
                        'def getAllTriggerInfos(implementation): ...  # -> his verb: find  # [1]\n'},
 'inorbit': {'slug': 'inorbit',
             'name': 'InOrbit (edge SDK + RobOps cloud) / OpenRobOps (ORO)',
             'url': 'https://www.inorbit.ai',
             'one_line': 'RobOps fleet platform: robots (or a fleet-manager connector) publish key-values, poses and '
                         'odometry over MQTT; config-as-code rules turn them into statuses, incidents and actions; ORO '
                         'is the Apache-2.0 open core.',
             'model_shape': 'robot x attribute (latest key-value per data source) -> status -> incident, with config '
                            'objects {kind, apiVersion, metadata.scope, spec}',
             'status': 'active; ORO open-sourced (announced Feb 2026, GA Sep 15 2026)',
             'licence': 'inorbit-edge SDK MIT; InOrbit cloud closed; ORO + oro-cli Apache-2.0',
             'open_source': 'partial',
             'copyable_whole': 'partial',
             'copyable_note': 'ORO (Meteor + MongoDB + Mosquitto + ingest) self-hosts edge->dashboard, but has no '
                              'time-series history yet; Time Capsule, analytics and history stay in the closed InOrbit '
                              'cloud.',
             'cohesion': {'score': 3,
                          'note': 'Edge says key_values/custom_field; config says '
                                  'DataSourceDefinition/StatusDefinition/IncidentDefinition; UI says attributes, '
                                  'incidents, Time Capsule. Three vocabularies for one value.'},
             'maturity': {'score': 4,
                          'note': 'Cloud since ~2018 with large AMR fleets; edge SDK 3.5; ORO new (2026), ISO 21423 '
                                  'reference implementation.'},
             'family_guess': 'device-attribute fleet ops (state + incident management), not a recorder',
             'types': [{'name': 'RobotSession', 'role': "one robot's MQTT connection from the edge SDK", 'src': [1]},
                       {'name': 'Attribute / key-value',
                        'role': 'latest value of a named data source per robot (custom data KV, pose, odometry, system '
                                'stats)',
                        'src': [1, 5]},
                       {'name': 'ConfigObject',
                        'role': '{kind, apiVersion, metadata{id, scope}, spec} scoped account/tag/robot',
                        'src': [2, 3]},
                       {'name': 'DataSourceDefinition',
                        'role': 'declares an attribute: label, type, unit, source, optional timeline storage',
                        'src': [2]},
                       {'name': 'StatusDefinition',
                        'role': 'rules (ABOVE/BELOW/EQUALS..., sustainedForSeconds) mapping a value to a status',
                        'src': [2]},
                       {'name': 'IncidentDefinition',
                        'role': 'per status: warning/error/ok blocks with severity, actions, notification channels',
                        'src': [2, 3]},
                       {'name': 'Incident',
                        'role': 'an open-to-resolved span on a robot with severity and status',
                        'src': [2]},
                       {'name': 'Mission',
                        'role': 'tracked mission: id, label, state, tasks, startTs/endTs, data',
                        'src': [1]},
                       {'name': 'Time Capsule',
                        'role': 'UI window around an incident: plots, map path, heat map, robot log',
                        'src': [4]}],
             'functions': [{'vendor': 'RobotSession.publish_key_values(key_values, custom_field, is_event)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'RobotSession.publish_pose(x, y, yaw, frame_id, ts)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'RobotSession.publish_odometry(ts_start, ts, linear_distance, ...)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'RobotSession.publish_map(file, map_id, ...)', 'his_verb': 'upload', 'src': [1]},
                           {'vendor': 'RobotSession.publish_camera_frame(camera_id, image, width, height, ts)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'Mission.report() -> publish_key_values(mission tracking)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'oro apply -f config.yaml', 'his_verb': 'other', 'src': [2, 6]},
                           {'vendor': 'REST: Robots / Attributes / Incidents / Mission Tracking / Audit Logs',
                            'his_verb': 'find',
                            'src': [5]},
                           {'vendor': 'Time Capsule (UI)', 'his_verb': 'view', 'src': [4]}],
             'concepts': {'recording': 'none: no record/stop or file; robots stream latest values [1][2]',
                          'episode': 'partial: Mission with startTs/endTs and tasks is the run-like unit [1]',
                          'chunk': 'none exposed [2]',
                          'clip': 'Incident (open..resolved) and Time Capsule (window around an incident) [2][4]',
                          'timeline': 'per-robot history timeline in the cloud via DataSourceDefinition.timeline; ORO '
                                      "marks timeline 'still not implemented (Time Series DB)' [2]"},
             'diagram': {'nodes': [{'id': 'edge', 'label': 'RobotSession / connector', 'kind': 'edge'},
                                   {'id': 'mqtt', 'label': 'MQTT broker (protobuf)', 'kind': 'process'},
                                   {'id': 'ingest', 'label': 'Ingest modules', 'kind': 'process'},
                                   {'id': 'db', 'label': 'MongoDB state (+cloud time series)', 'kind': 'store'},
                                   {'id': 'rules', 'label': 'Status/Incident definitions', 'kind': 'process'},
                                   {'id': 'ui', 'label': 'Dashboards / Time Capsule', 'kind': 'viewer'}],
                         'edges': [{'from': 'edge', 'to': 'mqtt', 'label': 'publish_key_values / publish_pose'},
                                   {'from': 'mqtt', 'to': 'ingest', 'label': 'subscribe'},
                                   {'from': 'ingest', 'to': 'db', 'label': 'attributes'},
                                   {'from': 'db', 'to': 'rules', 'label': 'StatusDefinition rules'},
                                   {'from': 'rules', 'to': 'ui', 'label': 'incidents / notifications'},
                                   {'from': 'db', 'to': 'ui', 'label': 'pub/sub, REST'}]},
             'features': {'typed_schemas': {'v': 'partial',
                                            'note': 'fixed protobuf messages; custom data is untyped key-values',
                                            'src': [1]},
                          'multi_timelines': {'v': 'no', 'note': 'one ts per message', 'src': [1]},
                          'python_sdk': {'v': 'yes', 'note': 'inorbit-edge RobotSession publish_*', 'src': [1]},
                          'events_spans': {'v': 'yes', 'note': 'Incident open..resolved with severity', 'src': [2]},
                          'run_metadata': {'v': 'partial',
                                           'note': 'robot tags/collections, mission data; no run header',
                                           'src': [1, 5]},
                          'attachments': {'v': 'partial', 'note': 'maps uploaded via publish_map', 'src': [1]},
                          'ring_buffer': {'v': 'no', 'note': 'no edge buffer in SDK', 'src': [1]},
                          'event_capture': {'v': 'partial',
                                            'note': 'Time Capsule windows existing cloud history, not edge capture',
                                            'src': [4]},
                          'trigger_language': {'v': 'partial',
                                               'note': 'status rules + calculated expression field',
                                               'src': [2]},
                          'per_stream_rate': {'v': 'partial',
                                              'note': 'SDK throttles per method/key; is_event bypasses',
                                              'src': [1]},
                          'upload_on_demand': {'v': 'no', 'note': 'everything is pushed live', 'src': [1]},
                          'retention': {'v': 'unknown', 'note': 'not documented in sources read', 'src': []},
                          'chunked_index': {'v': 'unknown', 'note': 'not documented', 'src': []},
                          'open_format': {'v': 'partial',
                                          'note': 'open protobuf over MQTT in ORO; no file format',
                                          'src': [2]},
                          'device_timeline': {'v': 'partial',
                                              'note': 'incident timeline widget; cloud timeline per data source',
                                              'src': [2]},
                          'signal_stats': {'v': 'partial',
                                           'note': 'Time Capsule heat maps/aggregates of pose',
                                           'src': [4]},
                          'query_language': {'v': 'no', 'note': 'REST filters only', 'src': [5]},
                          'tag_search': {'v': 'yes',
                                         'note': 'tags and collections scope robots and config',
                                         'src': [3, 5]},
                          'cross_session_timeline': {'v': 'partial',
                                                     'note': 'continuous per-robot history, no sessions',
                                                     'src': [4]},
                          'clip_export': {'v': 'unknown', 'note': 'no export seen', 'src': []},
                          'viewer': {'v': 'yes', 'note': 'dashboards, maps, incident timeline', 'src': [2]},
                          'layouts_as_data': {'v': 'yes', 'note': 'dashboards are config-as-code objects', 'src': [2]},
                          'live_and_history': {'v': 'partial',
                                               'note': 'live in ORO; history only in InOrbit cloud',
                                               'src': [2, 4]},
                          'multimodal': {'v': 'partial', 'note': 'map + pose + camera + plots; no 3D', 'src': [1, 2]},
                          'playback': {'v': 'no',
                                       'note': "Time Capsule is 'more than replay', not playback",
                                       'src': [4]},
                          'recompute': {'v': 'no', 'note': 'none', 'src': []},
                          'determinism': {'v': 'no', 'note': 'none', 'src': []},
                          'derived_layers': {'v': 'partial',
                                             'note': 'statuses/incidents computed beside attributes',
                                             'src': [2]},
                          'episodes': {'v': 'partial', 'note': 'Mission tracking', 'src': [1]},
                          'edge_agent': {'v': 'yes', 'note': 'InOrbit agent, or edge SDK/connector', 'src': [5]},
                          'fleet_registry': {'v': 'yes',
                                             'note': 'robots, tags, collections, admissions',
                                             'src': [2, 5]},
                          'alerts': {'v': 'yes',
                                     'note': 'IncidentDefinition notificationChannels, actions',
                                     'src': [2]},
                          'self_hostable': {'v': 'yes', 'note': 'ORO via Docker Compose', 'src': [2]},
                          'open_source_core': {'v': 'yes', 'note': 'ORO Apache-2.0', 'src': [2]}},
             'sources': [{'n': 1,
                          'title': 'inorbit-edge 3.5.0 (PyPI wheel source)',
                          'url': 'https://pypi.org/project/inorbit-edge/'},
                         {'n': 2,
                          'title': 'OpenRobOps/oro repo (README, configAPI)',
                          'url': 'https://github.com/OpenRobOps/oro'},
                         {'n': 3,
                          'title': 'InOrbit config as code',
                          'url': 'https://www.inorbit.ai/article/inorbit-config-as-code'},
                         {'n': 4,
                          'title': 'InOrbit Time Capsule blog',
                          'url': 'https://www.inorbit.ai/blog/time-capsule-gives-you-time-travel-powers'},
                         {'n': 5, 'title': 'InOrbit developer docs', 'url': 'https://developer.inorbit.ai/docs'},
                         {'n': 6, 'title': 'OpenRobOps/oro-cli', 'url': 'https://github.com/OpenRobOps/oro-cli'}],
             'uncertainties': 'Exact REST paths not read (spec at api.inorbit.ai). Time Capsule has no API type in '
                              'sources; the dataclass is a stand-in. Incident fields not enumerated (Mongo model loads '
                              'arbitrary doc). Cloud retention and history storage undocumented.',
             'short': 'InOrbit',
             'pseudocode': '"""InOrbit (edge SDK + RobOps cloud) and OpenRobOps (ORO, Apache-2.0) - domain model.\n'
                           '\n'
                           'Shape: Robot (tags/collections) x Attribute (latest key-value per data source) over '
                           'MQTT/protobuf;\n'
                           'config-as-code objects {kind, apiVersion, metadata{id, scope}, spec} turn attributes into\n'
                           'Status -> Incident (a span with severity). Mission is the run-like noun. No '
                           'recording/file.\n'
                           '\n'
                           '[1] https://pypi.org/project/inorbit-edge/ (inorbit_edge 3.5.0: robot.py, missions.py, '
                           'types.py)\n'
                           '[2] https://github.com/OpenRobOps/oro (README, app/imports/server/configAPI/*.js)\n'
                           '[3] https://www.inorbit.ai/article/inorbit-config-as-code\n'
                           '[4] https://www.inorbit.ai/blog/time-capsule-gives-you-time-travel-powers\n'
                           '[5] https://developer.inorbit.ai/docs\n'
                           '[6] https://github.com/OpenRobOps/oro-cli\n'
                           '"""\n'
                           'from dataclasses import dataclass\n'
                           'from typing import Dict, List, Optional\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class RobotSession:  # [1] one connected robot (MQTT client)\n'
                           '    robot_id: str\n'
                           '    robot_name: str\n'
                           '    api_key: Optional[str]\n'
                           '    robot_key: Optional[str]\n'
                           '    endpoint: str\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Pose:  # [1] types.py\n'
                           '    frame_id: str\n'
                           '    x: float\n'
                           '    y: float\n'
                           '    theta: float\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class ConfigObject:  # [3][2] config as code envelope\n'
                           '    kind: str  # DataSourceDefinition | StatusDefinition | IncidentDefinition | '
                           'ActionDefinition | RobotCamera | Dashboard ...\n'
                           '    apiVersion: str  # "v0.1"\n'
                           '    metadata: Dict[str, str]  # {id, scope: account | tag/<id> | robot/<id>}\n'
                           '    spec: dict\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class DataSourceDefinition:  # [2] spec of kind DataSourceDefinition: one named attribute\n'
                           '    label: str\n'
                           '    type: str\n'
                           '    unit: Optional[str]\n'
                           '    timeline: Optional[dict]  # {disabled, fieldType} - ORO: "timeline is still not '
                           'implemented"\n'
                           '    source: dict  # variants carry {key, topic} / {transform, filter} / {path} / '
                           '{namespace, key}\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class StatusDefinition:  # [2] rules: [{function: ABOVE|BELOW|EQUALS..., params, '
                           'sustainedForSeconds, status}]\n'
                           '    rules: List[dict]\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class IncidentDefinition:  # [2][3]\n'
                           '    statusId: str\n'
                           '    label: str\n'
                           '    warning: dict  # {severity, autoActions, manualActions, notificationChannels}\n'
                           '    error: dict\n'
                           '    ok: Optional[dict]\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Mission:  # [1] missions.py build_report(): mission tracking report\n'
                           '    missionId: str\n'
                           '    label: str\n'
                           '    state: str\n'
                           '    status: str\n'
                           '    startTs: int\n'
                           '    endTs: Optional[int]\n'
                           '    tasks: List[dict]\n'
                           '    data: dict\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class TimeCapsule:  # [4] UI concept, no API type seen: a time window around an incident\n'
                           '    robot_id: str\n'
                           '    start: int\n'
                           '    end: int\n'
                           '    data_sources: List[str]  # plots + map path + robot log\n'
                           '\n'
                           '\n'
                           '# --- edge SDK (inorbit_edge.robot.RobotSession) ---\n'
                           'def RobotSession_connect(): ...  # -> his verb: other [1]\n'
                           'def RobotSession_publish_key_values(key_values, custom_field="0", is_event=False): ...  # '
                           '-> his verb: log [1]\n'
                           'def RobotSession_publish_pose(x, y, yaw, frame_id="map", ts=None): ...  # -> his verb: log '
                           '[1]\n'
                           'def RobotSession_publish_odometry(ts_start=None, ts=None, linear_distance=None, '
                           'angular_distance=None, linear_speed=0, angular_speed=0): ...  # -> his verb: log [1]\n'
                           'def RobotSession_publish_system_stats(cpu_load_percentage=None, ram_usage_percentage=None, '
                           'hdd_usage_percentage=None, ts=None): ...  # -> his verb: log [1]\n'
                           'def RobotSession_publish_map(file, map_id="map", map_label=None, frame_id="map", x=0, y=0, '
                           'resolution=0.05, ts=None): ...  # -> his verb: upload [1]\n'
                           'def RobotSession_publish_camera_frame(camera_id, image, width, height, ts): ...  # -> his '
                           'verb: log [1]\n'
                           'def Mission_report(): ...  # -> his verb: log (mission tracking span) [1]\n'
                           '# --- config as code (oro / inorbit CLI) ---\n'
                           'def oro_apply(f): ...  # `oro apply -f config.yaml` -> his verb: other (save config) '
                           '[2][6]\n'},
 'lerobot': {'slug': 'lerobot',
             'name': 'LeRobot dataset (Hugging Face)',
             'url': 'https://github.com/huggingface/lerobot',
             'one_line': "Hugging Face's robot-learning library whose LeRobotDataset format (parquet frames + mp4 "
                         'video + meta) is the de-facto open format for teleop/policy datasets on the Hub.',
             'model_shape': 'dataset = info.json + episodes + tasks + stats; frames in chunked parquet, cameras in '
                            'chunked mp4; one fps-clock per dataset',
             'status': 'active (lerobot 0.7.1, codebase v3.0, pushed 2026-12-07)',
             'licence': "Apache-2.0 (library + format); Hub hosting is HF's service",
             'open_source': 'yes',
             'copyable_whole': 'yes',
             'copyable_note': 'record (lerobot-record) -> local dataset -> push_to_hub -> Rerun viz / HF dataset '
                              'visualizer Space all runnable; Hub itself is HF-hosted but any local dir or '
                              'HF-compatible store works.',
             'cohesion': {'score': 4,
                          'note': 'Dataset/episode/frame/feature run end to end from record to train; viewing switches '
                                  'to Rerun vocabulary (entity paths) in lerobot-dataset-viz.'},
             'maturity': {'score': 4,
                          'note': '~29k stars, wide adoption; format churned v1.6 -> v2.0 -> v2.1 -> v3.0 with '
                                  'converters, so not yet stable.'},
             'family_guess': 'dataset/episode ML (columnar frames + video, fixed-fps)',
             'types': [{'name': 'LeRobotDataset',
                        'role': 'torch Dataset over a repo_id; read mode or write mode with a DatasetWriter',
                        'src': [1]},
                       {'name': 'LeRobotDatasetMetadata',
                        'role': 'info + episodes + tasks + stats for a dataset',
                        'src': [3]},
                       {'name': 'DatasetInfo',
                        'role': 'typed meta/info.json: codebase_version, fps, features, totals, chunk/file path '
                                'templates, robot_type',
                        'src': [2]},
                       {'name': 'features',
                        'role': 'dict key -> {dtype, shape, names}; defines every column/video stream',
                        'src': [1, 2]},
                       {'name': 'episode (meta/episodes row)',
                        'role': 'episode_index, tasks, length, dataset_from_index/to_index, data/ and videos/ '
                                'chunk_index+file_index, per-episode stats',
                        'src': [3]},
                       {'name': 'frame',
                        'role': 'one row: index, episode_index, frame_index, timestamp, task_index + observation.* / '
                                'action',
                        'src': [1, 2]},
                       {'name': 'task',
                        'role': 'language task string <-> task_index in meta/tasks.parquet',
                        'src': [2, 3]}],
             'functions': [{'vendor': 'LeRobotDataset.create(repo_id, fps, features, root, robot_type, use_videos)',
                            'his_verb': 'record',
                            'src': [1]},
                           {'vendor': 'LeRobotDataset.add_frame(frame)', 'his_verb': 'log', 'src': [1]},
                           {'vendor': 'LeRobotDataset.save_episode()', 'his_verb': 'save', 'src': [1]},
                           {'vendor': 'LeRobotDataset.clear_episode_buffer()', 'his_verb': 'other', 'src': [1]},
                           {'vendor': 'LeRobotDataset.finalize()', 'his_verb': 'save', 'src': [1]},
                           {'vendor': 'LeRobotDataset.push_to_hub(branch, tags, private, push_videos)',
                            'his_verb': 'upload',
                            'src': [1]},
                           {'vendor': 'LeRobotDataset(repo_id, episodes=[...], delta_timestamps=...)',
                            'his_verb': 'download',
                            'src': [1]},
                           {'vendor': 'LeRobotDataset.resume(repo_id)', 'his_verb': 'load', 'src': [1]},
                           {'vendor': 'LeRobotDatasetMetadata.filter_episodes / episode_filter=',
                            'his_verb': 'find',
                            'src': [1, 3]},
                           {'vendor': 'lerobot-record', 'his_verb': 'record', 'src': [4]},
                           {'vendor': 'lerobot-replay', 'his_verb': 'replay', 'src': [4]},
                           {'vendor': 'lerobot-dataset-viz', 'his_verb': 'view', 'src': [4]},
                           {'vendor': 'lerobot-edit-dataset --operation.type delete_episodes|split|merge',
                            'his_verb': 'other',
                            'src': [5]}],
             'concepts': {'recording': 'A dataset is the recording container: LeRobotDataset.create starts it, '
                                       'finalize() closes it; lerobot-record runs N episodes into one dataset [1][4].',
                          'episode': 'First-class: frames buffered by add_frame, committed by save_episode; '
                                     'meta/episodes holds one row per episode with its global frame range [1][3].',
                          'chunk': 'Storage chunk: data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet, ≤1000 '
                                   'files per chunk, files ≤100 MB (data) / 200 MB (video); many episodes per file in '
                                   'v3.0 [2].',
                          'clip': 'none as a type; delta_timestamps gives windows around a frame for training, and '
                                  'lerobot-edit-dataset can split/delete whole episodes, not time ranges [1][5].',
                          'timeline': 'One per dataset: fixed fps, per-episode timestamp from 0 plus global index; no '
                                      'shared wall-clock timeline across datasets [2].'},
             'diagram': {'nodes': [{'id': 'robot', 'label': 'Robot + teleop (lerobot-record)', 'kind': 'edge'},
                                   {'id': 'writer',
                                    'label': 'LeRobotDataset (write mode) / DatasetWriter',
                                    'kind': 'process'},
                                   {'id': 'local', 'label': 'local dataset dir: meta/ data/ videos/', 'kind': 'store'},
                                   {'id': 'hub', 'label': 'Hugging Face Hub dataset repo', 'kind': 'cloud'},
                                   {'id': 'viz',
                                    'label': 'lerobot-dataset-viz (Rerun) / HF visualizer',
                                    'kind': 'viewer'}],
                         'edges': [{'from': 'robot', 'to': 'writer', 'label': 'add_frame'},
                                   {'from': 'writer', 'to': 'local', 'label': 'save_episode / finalize'},
                                   {'from': 'local', 'to': 'hub', 'label': 'push_to_hub'},
                                   {'from': 'hub',
                                    'to': 'viz',
                                    'label': 'LeRobotDataset(repo_id) / snapshot_download'}]},
             'features': {'typed_schemas': {'v': 'yes',
                                            'note': 'features dict: dtype, shape, names per key in info.json',
                                            'src': [1, 2]},
                          'multi_timelines': {'v': 'partial',
                                              'note': 'timestamp, frame_index, global index — all one fps clock',
                                              'src': [2]},
                          'python_sdk': {'v': 'yes',
                                         'note': 'LeRobotDataset.create/add_frame/save_episode',
                                         'src': [1]},
                          'events_spans': {'v': 'no',
                                           'note': 'no annotation/span type; only per-frame task_index',
                                           'src': [1]},
                          'run_metadata': {'v': 'partial',
                                           'note': 'robot_type, fps, codebase_version, Hub tags/card; no '
                                                   'operator/device header',
                                           'src': [2]},
                          'attachments': {'v': 'no',
                                          'note': 'no file attachments; only meta/ json and parquet',
                                          'src': [2]},
                          'ring_buffer': {'v': 'no',
                                          'note': 'episode buffer only, no rolling pre-trigger window',
                                          'src': [1]},
                          'event_capture': {'v': 'no',
                                            'note': 'episodes started/stopped by script or keyboard',
                                            'src': [4]},
                          'trigger_language': {'v': 'no', 'note': 'none', 'src': []},
                          'per_stream_rate': {'v': 'no', 'note': 'single dataset fps for all features', 'src': [2]},
                          'upload_on_demand': {'v': 'partial',
                                               'note': 'data stays local until push_to_hub is called',
                                               'src': [1]},
                          'retention': {'v': 'no', 'note': 'none', 'src': []},
                          'chunked_index': {'v': 'yes',
                                            'note': 'chunk/file parquet+mp4; episodes hold from/to index into files',
                                            'src': [2, 3]},
                          'open_format': {'v': 'yes', 'note': 'parquet + mp4 + json, documented layout', 'src': [2]},
                          'device_timeline': {'v': 'no', 'note': 'none', 'src': []},
                          'signal_stats': {'v': 'yes',
                                           'note': 'per-feature and per-episode min/max/mean/std computed on save',
                                           'src': [2, 3]},
                          'query_language': {'v': 'no', 'note': 'Python episode_filter callables only', 'src': [1]},
                          'tag_search': {'v': 'partial',
                                         'note': 'Hub dataset tags/search; no in-dataset tag index',
                                         'src': [1]},
                          'cross_session_timeline': {'v': 'no',
                                                     'note': 'each dataset/episode on its own clock',
                                                     'src': [2]},
                          'clip_export': {'v': 'partial',
                                          'note': 'edit-dataset split/delete/merge by episode, not time range',
                                          'src': [5]},
                          'viewer': {'v': 'yes',
                                     'note': 'lerobot-dataset-viz (Rerun) and HF visualize_dataset Space',
                                     'src': [4]},
                          'layouts_as_data': {'v': 'no', 'note': 'none', 'src': []},
                          'live_and_history': {'v': 'partial',
                                               'note': 'record can display live (Rerun); history via viz script '
                                                       'separately',
                                               'src': [4]},
                          'multimodal': {'v': 'yes', 'note': 'cameras + state/action plots via Rerun', 'src': [4]},
                          'playback': {'v': 'yes',
                                       'note': 'lerobot-replay sends recorded actions back to the robot',
                                       'src': [4]},
                          'recompute': {'v': 'partial',
                                        'note': 'lerobot-eval reruns policies in sim; not re-sim of logged inputs',
                                        'src': [4]},
                          'determinism': {'v': 'unknown', 'note': 'no replay-clock guarantees documented', 'src': []},
                          'derived_layers': {'v': 'partial',
                                             'note': 'lerobot-annotate adds language columns beside frames',
                                             'src': [4]},
                          'episodes': {'v': 'yes',
                                       'note': 'first-class episodes with metadata and stats',
                                       'src': [1, 3]},
                          'edge_agent': {'v': 'no', 'note': 'record is a script, not a resident agent', 'src': [4]},
                          'fleet_registry': {'v': 'no', 'note': 'none', 'src': []},
                          'alerts': {'v': 'no', 'note': 'none', 'src': []},
                          'self_hostable': {'v': 'yes', 'note': 'works fully local; Hub optional', 'src': [1]},
                          'open_source_core': {'v': 'yes', 'note': 'Apache-2.0', 'src': [1]}},
             'sources': [{'n': 1,
                          'title': 'lerobot_dataset.py',
                          'url': 'https://github.com/huggingface/lerobot/blob/main/src/lerobot/datasets/lerobot_dataset.py'},
                         {'n': 2,
                          'title': 'datasets/utils.py (DatasetInfo, path templates)',
                          'url': 'https://github.com/huggingface/lerobot/blob/main/src/lerobot/datasets/utils.py'},
                         {'n': 3,
                          'title': 'dataset_metadata.py (CODEBASE_VERSION v3.0)',
                          'url': 'https://github.com/huggingface/lerobot/blob/main/src/lerobot/datasets/dataset_metadata.py'},
                         {'n': 4,
                          'title': 'pyproject.toml (lerobot-* scripts, 0.7.1)',
                          'url': 'https://github.com/huggingface/lerobot/blob/main/pyproject.toml'},
                         {'n': 5,
                          'title': 'lerobot_edit_dataset.py',
                          'url': 'https://github.com/huggingface/lerobot/blob/main/src/lerobot/scripts/lerobot_edit_dataset.py'}],
             'uncertainties': 'Default feature names (index, episode_index, frame_index, timestamp, task_index) from '
                              'memory of v2/v3 docs, not re-read in this pass. Episode row keys are literally '
                              "'data/chunk_index' etc. (renamed with underscores in the .py). lerobot-dataset-viz "
                              'backend = Rerun from memory. storage_format field suggests a pluggable backend (lance) '
                              '— new, not explored.',
             'short': 'LeRobot',
             'pseudocode': '"""LeRobot dataset (huggingface/lerobot, codebase v3.0, package 0.7.1).\n'
                           '\n'
                           'Model shape: dataset (repo_id) = meta/info.json + episodes + tasks + stats over frames;\n'
                           'frames live in chunked parquet files, cameras in chunked mp4 files; episodes index into '
                           'them.\n'
                           'Sources:\n'
                           '[1] '
                           'https://github.com/huggingface/lerobot/blob/main/src/lerobot/datasets/lerobot_dataset.py\n'
                           '[2] https://github.com/huggingface/lerobot/blob/main/src/lerobot/datasets/utils.py\n'
                           '[3] '
                           'https://github.com/huggingface/lerobot/blob/main/src/lerobot/datasets/dataset_metadata.py\n'
                           '[4] https://github.com/huggingface/lerobot/blob/main/pyproject.toml  (lerobot-* scripts)\n'
                           '[5] '
                           'https://github.com/huggingface/lerobot/blob/main/src/lerobot/scripts/lerobot_edit_dataset.py\n'
                           '"""\n'
                           'from dataclasses import dataclass\n'
                           'from typing import Any, Optional\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class DatasetInfo:  # meta/info.json [2]\n'
                           '    codebase_version: str  # "v3.0"\n'
                           '    fps: int\n'
                           '    features: dict  # {key: {"dtype", "shape", "names"}}\n'
                           '    total_episodes: int\n'
                           '    total_frames: int\n'
                           '    total_tasks: int\n'
                           '    chunks_size: int  # DEFAULT_CHUNK_SIZE = 1000 files per chunk\n'
                           '    data_path: str  # "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"\n'
                           '    video_path: Optional[str]  # "videos/{video_key}/chunk-.../file-....mp4"\n'
                           '    robot_type: Optional[str]\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class LeRobotDatasetMetadata:  # info + episodes + tasks + stats [3]\n'
                           '    repo_id: str\n'
                           '    info: DatasetInfo\n'
                           '    episodes: Any  # meta/episodes/chunk-*/file-*.parquet rows\n'
                           '    tasks: Any  # meta/tasks.parquet (task string -> task_index)\n'
                           '    stats: dict  # meta/stats.json (per-feature min/max/mean/std)\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Episode:  # one row of meta/episodes [3]\n'
                           '    episode_index: int\n'
                           '    tasks: list\n'
                           '    length: int\n'
                           '    dataset_from_index: int  # global frame range into data files\n'
                           '    dataset_to_index: int\n'
                           '    data_chunk_index: int  # "data/chunk_index", "data/file_index"\n'
                           '    data_file_index: int\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Frame:  # one row of data/*.parquet; default features + user features [1]\n'
                           '    index: int\n'
                           '    episode_index: int\n'
                           '    frame_index: int\n'
                           '    timestamp: float\n'
                           '    task_index: int\n'
                           '    observation: dict  # "observation.state", "observation.images.<cam>"\n'
                           '    action: Any\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class LeRobotDataset:  # torch Dataset; read mode or write mode (DatasetWriter) [1]\n'
                           '    repo_id: str\n'
                           '    root: str\n'
                           '    meta: LeRobotDatasetMetadata\n'
                           '    episodes: Optional[list]\n'
                           '    delta_timestamps: Optional[dict]\n'
                           '    revision: Optional[str]\n'
                           '\n'
                           '\n'
                           '# LeRobotDataset.create (classmethod)\n'
                           'def LeRobotDataset_create(repo_id, fps, features, root=None, robot_type=None, '
                           'use_videos=True): ...  # -> his verb: record  # [1]\n'
                           '# LeRobotDataset.resume (classmethod)\n'
                           'def LeRobotDataset_resume(repo_id, root=None, revision=None): ...  # -> his verb: load  # '
                           '[1]\n'
                           'def LeRobotDataset_add_frame(dataset, frame: dict): ...  # -> his verb: log  # [1]\n'
                           'def LeRobotDataset_save_episode(dataset, episode_data=None, parallel_encoding=True): ...  '
                           '# -> his verb: save  # [1]\n'
                           'def LeRobotDataset_clear_episode_buffer(dataset, delete_images=True): ...  # -> his verb: '
                           'other  # [1]\n'
                           'def LeRobotDataset_finalize(dataset): ...  # -> his verb: save  # [1]\n'
                           'def LeRobotDataset_push_to_hub(dataset, branch=None, tags=None, private=None, '
                           'push_videos=True): ...  # -> his verb: upload  # [1]\n'
                           '# LeRobotDataset(repo_id, episodes=[...]) downloads via snapshot_download\n'
                           'def LeRobotDataset(repo_id, root=None, episodes=None, episode_filter=None, '
                           'delta_timestamps=None, revision=None): ...  # -> his verb: download  # [1]\n'
                           'def LeRobotDataset___getitem__(dataset, idx): ...  # -> his verb: load  # [1]\n'
                           'def LeRobotDatasetMetadata_filter_episodes(meta, *args): ...  # -> his verb: find  # [3]\n'
                           '# CLI scripts [4][5]\n'
                           'def lerobot_record(): ...  # `lerobot-record` -> his verb: record  # [4]\n'
                           'def lerobot_replay(): ...  # `lerobot-replay` (actions back onto robot) -> his verb: '
                           'replay  # [4]\n'
                           'def lerobot_dataset_viz(): ...  # `lerobot-dataset-viz` (Rerun) -> his verb: view  # [4]\n'
                           'def lerobot_edit_dataset(operation_type): ...  # delete_episodes | split | merge -> his '
                           'verb: other  # [5]\n'},
 'mcap': {'slug': 'mcap',
          'name': 'MCAP (file format + Python library)',
          'url': 'https://mcap.dev',
          'one_line': 'Open, self-describing, chunked and indexed container file for timestamped multi-channel pub/sub '
                      "data; ROS 2 default bag storage and Foxglove's native format.",
          'model_shape': 'file of typed channels: Schema -> Channel(topic) -> Message(log_time, publish_time, '
                         'sequence), in compressed indexed Chunks + Attachments + Metadata + Summary',
          'status': 'active (spec v1 stable; Python mcap 1.7.0)',
          'licence': 'spec + libraries MIT',
          'open_source': 'yes',
          'copyable_whole': 'partial',
          'copyable_note': 'Format + read/write libs fully open in many languages and the `mcap` CLI; it is a file '
                           'only - no viewer, catalog, upload or fleet layer (borrow '
                           'Foxglove/Lichtblick/Rerun/PlotJuggler).',
          'cohesion': {'score': 5,
                       'note': 'One vocabulary (schema/channel/message/chunk/attachment/metadata) from writer to '
                               'reader; stops at the file boundary.'},
          'maturity': {'score': 5,
                       'note': 'Spec v1 since 2022; ROS 2 default storage since Iron; read by Foxglove, Lichtblick, '
                               'PlotJuggler, Rerun.'},
          'family_guess': 'file-of-channels (self-describing container)',
          'types': [{'name': 'Header', 'role': 'first record: profile (e.g. ros2) + writing library', 'src': [1, 3]},
                    {'name': 'Schema',
                     'role': 'message type definition: id, name, encoding (jsonschema, ros2msg, protobuf...), data',
                     'src': [1, 2, 3]},
                    {'name': 'Channel',
                     'role': 'typed stream: id, topic, message_encoding, schema_id, metadata',
                     'src': [1, 3]},
                    {'name': 'Message',
                     'role': 'one sample: channel_id, log_time, publish_time, sequence, data',
                     'src': [1, 3]},
                    {'name': 'Chunk',
                     'role': 'compressed batch of records with message_start_time/end_time',
                     'src': [1, 3]},
                    {'name': 'MessageIndex',
                     'role': 'per-channel (log_time, offset) list after each chunk',
                     'src': [1, 3]},
                    {'name': 'ChunkIndex',
                     'role': 'summary pointer to a chunk with its time range and per-channel index offsets',
                     'src': [1, 3]},
                    {'name': 'Attachment',
                     'role': 'an arbitrary named file (media_type, data) inside the recording',
                     'src': [1, 3]},
                    {'name': 'Metadata', 'role': 'named string->string map (run/device info)', 'src': [1, 3]},
                    {'name': 'Statistics',
                     'role': 'summary counts + message_start/end_time + per-channel message counts',
                     'src': [1, 3]}],
          'functions': [{'vendor': 'Writer(output, chunk_size, compression, index_types).start(profile, library)',
                         'his_verb': 'record',
                         'src': [3]},
                        {'vendor': 'Writer.register_schema(name, encoding, data)', 'his_verb': 'write', 'src': [3]},
                        {'vendor': 'Writer.register_channel(topic, message_encoding, schema_id, metadata)',
                         'his_verb': 'write',
                         'src': [3]},
                        {'vendor': 'Writer.add_message(channel_id, log_time, data, publish_time, sequence)',
                         'his_verb': 'log',
                         'src': [3]},
                        {'vendor': 'Writer.add_attachment(create_time, log_time, name, media_type, data)',
                         'his_verb': 'write',
                         'src': [3]},
                        {'vendor': 'Writer.add_metadata(name, data)', 'his_verb': 'write', 'src': [3]},
                        {'vendor': 'Writer.finish()', 'his_verb': 'save', 'src': [3]},
                        {'vendor': 'make_reader(stream, validate_crcs, decoder_factories)',
                         'his_verb': 'load',
                         'src': [3]},
                        {'vendor': 'McapReader.iter_messages(topics, start_time, end_time, log_time_order, reverse)',
                         'his_verb': 'find',
                         'src': [3]},
                        {'vendor': 'McapReader.iter_decoded_messages(...)', 'his_verb': 'load', 'src': [3]},
                        {'vendor': 'McapReader.get_summary()', 'his_verb': 'find', 'src': [3]},
                        {'vendor': 'McapReader.iter_attachments() / iter_metadata()', 'his_verb': 'load', 'src': [3]}],
          'concepts': {'recording': 'The file itself: Writer.start writes Header (press record), Writer.finish writes '
                                    'DataEnd + Summary + Footer (press stop); no recording id field [1][3]',
                       'episode': 'none [1]',
                       'chunk': 'Chunk record: compressed (zstd/lz4) batch of messages, followed by MessageIndex '
                                "records and listed in the summary's ChunkIndex [1][3]",
                       'clip': 'No span type; a clip is iter_messages(start_time, end_time) re-written as a new file '
                               '(`mcap filter` CLI) [1][3]',
                       'timeline': 'Per-file log_time (+ publish_time) in ns; no cross-file timeline, though absolute '
                                   'ns timestamps let tools merge files onto one axis [1]'},
          'diagram': {'nodes': [{'id': 'writer', 'label': 'Writer', 'kind': 'edge'},
                                {'id': 'file', 'label': '.mcap file (chunks + summary)', 'kind': 'store'},
                                {'id': 'reader', 'label': 'make_reader / McapReader', 'kind': 'process'},
                                {'id': 'viewer',
                                 'label': 'any viewer (Foxglove, Lichtblick, Rerun...)',
                                 'kind': 'viewer'}],
                      'edges': [{'from': 'writer', 'to': 'file', 'label': 'add_message / add_attachment / finish'},
                                {'from': 'file', 'to': 'reader', 'label': 'get_summary / iter_messages'},
                                {'from': 'file', 'to': 'viewer', 'label': 'open file'}]},
          'features': {'typed_schemas': {'v': 'yes',
                                         'note': 'Schema record in file, many encodings registered',
                                         'src': [1, 2]},
                       'multi_timelines': {'v': 'partial',
                                           'note': 'log_time and publish_time per message only',
                                           'src': [1]},
                       'python_sdk': {'v': 'yes', 'note': 'mcap package on PyPI', 'src': [3]},
                       'events_spans': {'v': 'no', 'note': 'No span record; use a channel or Metadata', 'src': [1]},
                       'run_metadata': {'v': 'yes', 'note': 'Metadata records + Header profile/library', 'src': [1]},
                       'attachments': {'v': 'yes', 'note': 'Attachment record with media_type', 'src': [1]},
                       'ring_buffer': {'v': 'no', 'note': 'Format only; writers provide buffering', 'src': [1]},
                       'event_capture': {'v': 'no', 'note': 'Format only', 'src': [1]},
                       'trigger_language': {'v': 'no', 'note': 'Format only', 'src': [1]},
                       'per_stream_rate': {'v': 'no', 'note': 'Format only', 'src': [1]},
                       'upload_on_demand': {'v': 'no', 'note': 'Format only', 'src': [1]},
                       'retention': {'v': 'no', 'note': 'Format only', 'src': [1]},
                       'chunked_index': {'v': 'yes',
                                         'note': 'Chunk + MessageIndex + ChunkIndex + summary offsets',
                                         'src': [1]},
                       'open_format': {'v': 'yes', 'note': 'Public spec, MIT libraries', 'src': [1]},
                       'device_timeline': {'v': 'no', 'note': 'Single file', 'src': [1]},
                       'signal_stats': {'v': 'partial',
                                        'note': 'Statistics: per-channel message counts, start/end time',
                                        'src': [1, 3]},
                       'query_language': {'v': 'no', 'note': 'Topic + time-range iteration only', 'src': [3]},
                       'tag_search': {'v': 'no', 'note': 'No cross-file search', 'src': [1]},
                       'cross_session_timeline': {'v': 'no', 'note': 'Per file', 'src': [1]},
                       'clip_export': {'v': 'yes', 'note': 'Time/topic filter rewrite (mcap CLI filter)', 'src': [1]},
                       'viewer': {'v': 'no', 'note': 'None; read by Foxglove/Lichtblick/Rerun', 'src': [1]},
                       'layouts_as_data': {'v': 'no', 'note': 'n/a', 'src': [1]},
                       'live_and_history': {'v': 'no', 'note': 'n/a', 'src': [1]},
                       'multimodal': {'v': 'partial',
                                      'note': "Carries any schema; rendering is the viewer's",
                                      'src': [2]},
                       'playback': {'v': 'no', 'note': 'Readers iterate; playback is rosbag2/viewer', 'src': [3]},
                       'recompute': {'v': 'no', 'note': 'n/a', 'src': [1]},
                       'determinism': {'v': 'partial', 'note': 'log_time_order iteration + sequence field', 'src': [3]},
                       'derived_layers': {'v': 'no', 'note': 'n/a', 'src': [1]},
                       'episodes': {'v': 'no', 'note': 'n/a', 'src': [1]},
                       'edge_agent': {'v': 'no', 'note': 'n/a', 'src': [1]},
                       'fleet_registry': {'v': 'no', 'note': 'n/a', 'src': [1]},
                       'alerts': {'v': 'no', 'note': 'n/a', 'src': [1]},
                       'self_hostable': {'v': 'yes', 'note': 'Just files', 'src': [1]},
                       'open_source_core': {'v': 'yes', 'note': 'MIT', 'src': [3]}},
          'sources': [{'n': 1, 'title': 'MCAP specification', 'url': 'https://mcap.dev/spec'},
                      {'n': 2, 'title': 'MCAP well-known encodings registry', 'url': 'https://mcap.dev/spec/registry'},
                      {'n': 3,
                       'title': 'mcap 1.7.0 Python package source (records.py, writer.py, reader.py, summary.py)',
                       'url': 'https://github.com/foxglove/mcap/tree/main/python/mcap/mcap'}],
          'uncertainties': 'Type/verb names verified in the 1.7.0 wheel; spec page not re-fetched today (field list '
                           'matches records.py). `mcap filter` CLI named from memory of the Go CLI, not re-verified.',
          'short': 'MCAP',
          'pseudocode': '"""MCAP (spec + Python `mcap` library) — domain model.\n'
                        '\n'
                        'Shape: one file of typed channels: Schema -> Channel(topic) -> Message(log_time, '
                        'publish_time,\n'
                        'sequence), grouped into compressed Chunks with MessageIndex/ChunkIndex, plus Attachments,\n'
                        'Metadata and a Summary/Statistics section at the end.\n'
                        '\n'
                        'Sources:\n'
                        '[1] https://mcap.dev/spec\n'
                        '[2] https://mcap.dev/spec/registry\n'
                        '[3] https://github.com/foxglove/mcap/tree/main/python/mcap/mcap  (mcap 1.7.0 wheel: '
                        'records.py, writer.py, reader.py, summary.py)\n'
                        '"""\n'
                        'from dataclasses import dataclass\n'
                        'from typing import Dict, List, Tuple\n'
                        '@dataclass(frozen=True)\n'
                        'class Header:  # [1][3] first record\n'
                        '    profile: str  # e.g. "ros2", "" ; [2]\n'
                        '    library: str\n'
                        '@dataclass(frozen=True)\n'
                        'class Schema:  # [1][3]\n'
                        '    id: int\n'
                        '    name: str\n'
                        '    encoding: str  # jsonschema | ros2msg | protobuf | flatbuffer ... [2]\n'
                        '    data: bytes\n'
                        '@dataclass(frozen=True)\n'
                        'class Channel:  # [1][3] a typed stream\n'
                        '    id: int\n'
                        '    topic: str\n'
                        '    message_encoding: str  # json | cdr | protobuf ... [2]\n'
                        '    schema_id: int\n'
                        '    metadata: Dict[str, str]\n'
                        '@dataclass(frozen=True)\n'
                        'class Message:  # [1][3]\n'
                        '    channel_id: int\n'
                        '    log_time: int  # ns\n'
                        '    publish_time: int  # ns\n'
                        '    sequence: int\n'
                        '    data: bytes\n'
                        '@dataclass(frozen=True)\n'
                        'class Chunk:  # [1][3] compressed batch of Schema/Channel/Message records\n'
                        '    message_start_time: int\n'
                        '    message_end_time: int\n'
                        '    compression: str  # zstd | lz4 | ""\n'
                        '    uncompressed_size: int\n'
                        '    uncompressed_crc: int\n'
                        '    data: bytes\n'
                        '@dataclass(frozen=True)\n'
                        'class ChunkIndex:  # [1][3] summary-section pointer to a chunk\n'
                        '    chunk_start_offset: int\n'
                        '    chunk_length: int\n'
                        '    message_start_time: int\n'
                        '    message_end_time: int\n'
                        '    message_index_offsets: Dict[int, int]\n'
                        '    compression: str\n'
                        '@dataclass(frozen=True)\n'
                        'class MessageIndex:  # [1][3] per-channel (log_time, offset) list after a chunk\n'
                        '    channel_id: int\n'
                        '    records: List[Tuple[int, int]]\n'
                        '@dataclass(frozen=True)\n'
                        'class Attachment:  # [1][3] arbitrary file inside the recording\n'
                        '    log_time: int\n'
                        '    create_time: int\n'
                        '    name: str\n'
                        '    media_type: str\n'
                        '    data: bytes\n'
                        '@dataclass(frozen=True)\n'
                        'class Metadata:  # [1][3] named string map\n'
                        '    name: str\n'
                        '    metadata: Dict[str, str]\n'
                        '@dataclass(frozen=True)\n'
                        'class Statistics:  # [1][3] summary-section counts\n'
                        '    message_count: int\n'
                        '    schema_count: int\n'
                        '    channel_count: int\n'
                        '    attachment_count: int\n'
                        '    metadata_count: int\n'
                        '    chunk_count: int\n'
                        '    message_start_time: int\n'
                        '    message_end_time: int\n'
                        '    channel_message_counts: Dict[int, int]\n'
                        '\n'
                        '# --- verbs: mcap.writer.Writer(output, chunk_size=1MiB, compression=ZSTD, index_types=ALL, '
                        '...) ---\n'
                        'def Writer_start(writer, profile="", library="python mcap"): ...  # -> his verb: record  # '
                        '[3]\n'
                        'def Writer_register_schema(writer, name, encoding, data): ...  # -> his verb: write  # [3]\n'
                        'def Writer_register_channel(writer, topic, message_encoding, schema_id, metadata={}): ...  # '
                        '-> his verb: write  # [3]\n'
                        'def Writer_add_message(writer, channel_id, log_time, data, publish_time, sequence=0): ...  # '
                        '-> his verb: log  # [3]\n'
                        'def Writer_add_attachment(writer, create_time, log_time, name, media_type, data): ...  # -> '
                        'his verb: write  # [3]\n'
                        'def Writer_add_metadata(writer, name, data): ...  # -> his verb: write  # [3]\n'
                        'def Writer_finish(writer): ...  # -> his verb: save (writes Summary + Footer; "press stop")  '
                        '# [3]\n'
                        '# --- mcap.reader ---\n'
                        'def make_reader(stream, validate_crcs=False, decoder_factories=()): ...  # -> his verb: load  '
                        '# [3]\n'
                        'def McapReader_iter_messages(reader, topics=None, start_time=None, end_time=None, '
                        'log_time_order=True, reverse=False): ...  # -> his verb: find (time-range + topic filter)  # '
                        '[3]\n'
                        'def McapReader_iter_decoded_messages(reader, topics=None, start_time=None, end_time=None): '
                        '...  # -> his verb: load  # [3]\n'
                        'def McapReader_get_summary(reader): ...  # -> his verb: find (Statistics, ChunkIndex, '
                        'channels)  # [3]\n'
                        'def McapReader_iter_attachments(reader): ...  # -> his verb: load  # [3]\n'
                        'def McapReader_iter_metadata(reader): ...  # -> his verb: load  # [3]\n'},
 'nominal': {'slug': 'nominal',
             'name': 'Nominal (nominal-client + Nominal platform)',
             'url': 'https://nominal.io',
             'one_line': 'Hosted test-and-evaluation data platform: upload or stream channel data into datasets, '
                         'attach them to assets and runs by data-scope name, and run versioned checklists over runs or '
                         'live.',
             'model_shape': 'Asset/Run x data-scope name -> Dataset/Video x Channel (tagged series); Checklist -> '
                            'DataReview -> CheckViolation; Event spans',
             'status': 'active (nominal 1.188.0, Dec 2026)',
             'licence': 'Python client Apache-2.0; platform closed SaaS',
             'open_source': 'partial',
             'copyable_whole': 'no',
             'copyable_note': 'Client is open; storage, compute, checks engine and workbooks are hosted (Rust '
                              'streaming helper nominal-streaming optional).',
             'cohesion': {'score': 4,
                          'note': 'Asset/Run/Dataset/Channel hold from write to workbook; checks switch to '
                                  'Checklist/DataReview/CheckViolation vs Event for spans.'},
             'maturity': {'score': 3,
                          'note': 'Founded ~2022, defence/aerospace customers; client >1.0 with very frequent '
                                  'releases.'},
             'family_guess': 'asset-channel-run test telemetry',
             'types': [{'name': 'Asset',
                        'role': 'the machine; maps data-scope names to datasets/videos; typed by AssetType',
                        'src': [1]},
                       {'name': 'Run',
                        'role': 'time window (start/end ns, run_number) over assets with its own ref_name -> dataset '
                                'scopes',
                        'src': [1]},
                       {'name': 'Dataset',
                        'role': 'container of channels from uploaded files or write streams; bounds; retention policy',
                        'src': [1]},
                       {'name': 'Channel', 'role': 'one signal in a datasource; series split by tags', 'src': [1]},
                       {'name': 'Video', 'role': 'video with frame timestamps, attachable as a data scope', 'src': [1]},
                       {'name': 'Event',
                        'role': 'typed span (INFO/FLAG/ERROR/SUCCESS) on assets: start + duration',
                        'src': [1]},
                       {'name': 'Checklist', 'role': 'versioned set of checks bound to asset types', 'src': [1]},
                       {'name': 'DataReview / CheckViolation',
                        'role': 'one checklist execution over a run / span where a check failed',
                        'src': [1]},
                       {'name': 'Workbook', 'role': 'saved analysis view (from templates) on a run/asset', 'src': [1]},
                       {'name': 'RetentionPolicy',
                        'role': 'KeepForever | KeepUntilExpiry(expiry_days) + RetentionExemption ranges',
                        'src': [1]}],
             'functions': [{'vendor': 'NominalClient.create_asset(name, properties, labels, types)',
                            'his_verb': 'other',
                            'src': [1]},
                           {'vendor': 'NominalClient.create_run(name, start, end, properties, labels, attachments) / '
                                      'Asset.create_run',
                            'his_verb': 'record',
                            'src': [1]},
                           {'vendor': 'Asset.get_or_create_dataset(data_scope_name, name, labels)',
                            'his_verb': 'save',
                            'src': [1]},
                           {'vendor': 'Dataset.get_write_stream(batch_size, max_wait, file_fallback) -> '
                                      'DataStream.enqueue(channel_name, timestamp, value, tags)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'Dataset.add_mcap / add_tabular_data / add_video / add_journal_json',
                            'his_verb': 'upload',
                            'src': [1]},
                           {'vendor': 'Run.add_dataset(ref_name, dataset, series_tags, offset)',
                            'his_verb': 'other',
                            'src': [1]},
                           {'vendor': 'NominalClient.search_runs / search_events / search_datasets / search_assets',
                            'his_verb': 'find',
                            'src': [1]},
                           {'vendor': 'datasource_to_dataframe(datasource, channel_exact_match, start, end, tags)',
                            'his_verb': 'load',
                            'src': [1]},
                           {'vendor': 'Checklist.execute(run) / Checklist.execute_streaming(assets, notifications)',
                            'his_verb': 'replay',
                            'src': [1]},
                           {'vendor': 'NominalClient.create_event(name, type, start, duration, assets, labels)',
                            'his_verb': 'log',
                            'src': [1]},
                           {'vendor': 'Dataset.set_retention_policy / upsert_retention_exemption',
                            'his_verb': 'other',
                            'src': [1]}],
             'concepts': {'recording': 'Run (start..end) is the record window; data itself goes to Datasets that '
                                       'outlive runs [1]',
                          'episode': 'none [1]',
                          'chunk': 'DatasetFile (one uploaded file) and write-stream batches; storage chunks not '
                                   'exposed [1]',
                          'clip': 'Event (start+duration), CheckViolation (start..end), RetentionExemption '
                                  '(start..end) [1]',
                          'timeline': 'Asset holds data scopes continuously and runs are windows on it; '
                                      'Run.add_dataset has an offset to align clocks [1]'},
             'diagram': {'nodes': [{'id': 'edge', 'label': 'DataStream / file upload', 'kind': 'edge'},
                                   {'id': 'ds', 'label': 'Dataset (channels, retention)', 'kind': 'store'},
                                   {'id': 'scope', 'label': 'Asset / Run data scopes', 'kind': 'cloud'},
                                   {'id': 'checks', 'label': 'Checklist -> DataReview', 'kind': 'process'},
                                   {'id': 'wb', 'label': 'Workbooks', 'kind': 'viewer'}],
                         'edges': [{'from': 'edge', 'to': 'ds', 'label': 'enqueue / add_mcap'},
                                   {'from': 'ds', 'to': 'scope', 'label': 'Run.add_dataset(ref_name)'},
                                   {'from': 'scope', 'to': 'checks', 'label': 'Checklist.execute / execute_streaming'},
                                   {'from': 'checks', 'to': 'wb', 'label': 'CheckViolation / Event'},
                                   {'from': 'scope', 'to': 'wb', 'label': 'create_workbook'}]},
             'features': {'typed_schemas': {'v': 'partial',
                                            'note': 'Channel data_type + unit; MCAP schemas on import',
                                            'src': [1]},
                          'multi_timelines': {'v': 'no',
                                              'note': 'one timestamp per point; offset only per dataset scope',
                                              'src': [1]},
                          'python_sdk': {'v': 'yes', 'note': 'nominal on PyPI, Apache-2.0', 'src': [1]},
                          'events_spans': {'v': 'yes', 'note': 'Event start+duration, typed', 'src': [1]},
                          'run_metadata': {'v': 'yes',
                                           'note': 'properties + labels on asset/run/dataset; run attachments',
                                           'src': [1]},
                          'attachments': {'v': 'yes', 'note': 'Attachment on run/asset', 'src': [1]},
                          'ring_buffer': {'v': 'no', 'note': 'none seen', 'src': [1]},
                          'event_capture': {'v': 'no', 'note': 'stores everything', 'src': [1]},
                          'trigger_language': {'v': 'partial',
                                               'note': 'checks with conditions in checklists; no textual language in '
                                                       'client',
                                               'src': [1]},
                          'per_stream_rate': {'v': 'no', 'note': 'none seen', 'src': [1]},
                          'upload_on_demand': {'v': 'partial',
                                               'note': 'write stream file_fallback writes locally when offline',
                                               'src': [1]},
                          'retention': {'v': 'yes', 'note': 'RetentionPolicy KeepUntilExpiry + exemptions', 'src': [1]},
                          'chunked_index': {'v': 'unknown', 'note': 'storage internals hosted', 'src': [1]},
                          'open_format': {'v': 'partial',
                                          'note': 'ingests MCAP/CSV/Parquet/journal JSON; store closed',
                                          'src': [1]},
                          'device_timeline': {'v': 'partial',
                                              'note': 'asset data scopes across time; coverage view unverified',
                                              'src': [1]},
                          'signal_stats': {'v': 'partial',
                                           'note': 'decimated channel reads; Dataset bounds',
                                           'src': [1]},
                          'query_language': {'v': 'no', 'note': 'search_* keyword/filter methods only', 'src': [1]},
                          'tag_search': {'v': 'yes',
                                         'note': 'search by labels/properties; series tags on channels',
                                         'src': [1]},
                          'cross_session_timeline': {'v': 'yes',
                                                     'note': 'asset data scope spans many runs',
                                                     'src': [1]},
                          'clip_export': {'v': 'partial',
                                          'note': 'time-ranged dataframe export; no new-dataset clip verb',
                                          'src': [1]},
                          'viewer': {'v': 'yes', 'note': 'workbooks in web app', 'src': [1]},
                          'layouts_as_data': {'v': 'partial', 'note': 'WorkbookTemplate objects', 'src': [1]},
                          'live_and_history': {'v': 'yes',
                                               'note': 'streaming checklists live + execute over runs',
                                               'src': [1]},
                          'multimodal': {'v': 'partial', 'note': 'time series + video; 3D unverified', 'src': [1]},
                          'playback': {'v': 'no', 'note': 'none', 'src': [1]},
                          'recompute': {'v': 'yes',
                                        'note': 're-execute checklist commits over runs; containerized extractors',
                                        'src': [1]},
                          'determinism': {'v': 'no', 'note': 'n/a', 'src': [1]},
                          'derived_layers': {'v': 'partial',
                                             'note': 'DataReview/violations stored beside data',
                                             'src': [1]},
                          'episodes': {'v': 'no', 'note': 'none', 'src': [1]},
                          'edge_agent': {'v': 'no', 'note': 'client library only', 'src': [1]},
                          'fleet_registry': {'v': 'partial', 'note': 'Assets with AssetTypes', 'src': [1]},
                          'alerts': {'v': 'yes',
                                     'note': 'streaming checklists notify via webhook/OpsGenie/Teams/PagerDuty '
                                             'integrations',
                                     'src': [1]},
                          'self_hostable': {'v': 'unknown', 'note': 'not verified', 'src': [1]},
                          'open_source_core': {'v': 'no', 'note': 'client only', 'src': [1]}},
             'sources': [{'n': 1,
                          'title': 'nominal Python client 1.188.0 (PyPI wheel source, nominal/core)',
                          'url': 'https://pypi.org/project/nominal/'},
                         {'n': 2,
                          'title': 'nominal-client repository',
                          'url': 'https://github.com/nominal-io/nominal-client'},
                         {'n': 3,
                          'title': 'Nominal client reference — core',
                          'url': 'https://nominal-io.github.io/nominal-client/reference/core'}],
             'uncertainties': "'Connection' from the brief no longer exists in 1.188 (data sources are Dataset/Video); "
                              'docs site [3] only redirected, so all claims come from source; self-hosting and the web '
                              "viewer's 3D support not verified.",
             'short': 'Nominal',
             'pseudocode': '"""Nominal (nominal.io) -- hardware-test data review: assets, runs, datasets, checklists.\n'
                           '\n'
                           'Shape: Asset (the machine) and Run (a time window) each map data-scope names ("ref_name") '
                           'to Datasets /\n'
                           'Videos; a Dataset holds Channels (signals, tagged series) written by file upload or a '
                           'write stream;\n'
                           'Checklists of checks run over a Run (DataReview -> CheckViolations) or live over assets; '
                           'Events = spans.\n'
                           'Sources:\n'
                           '[1] https://pypi.org/project/nominal/  (1.188.0 wheel, Apache-2.0: nominal/core/*, '
                           'nominal/thirdparty/pandas)\n'
                           '[2] https://github.com/nominal-io/nominal-client\n'
                           '[3] https://nominal-io.github.io/nominal-client/reference/core\n'
                           '"""\n'
                           'from dataclasses import dataclass\n'
                           'from typing import Optional, Sequence\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Asset:                    # [1] core/asset.py; data scopes: name -> Dataset | Video\n'
                           '    rid: str\n'
                           '    name: str\n'
                           '    properties: dict\n'
                           '    labels: Sequence[str]\n'
                           '    type_rids: Sequence[str]\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Run:                      # [1] core/run.py; time window over assets, own data '
                           'scopes (ref_name)\n'
                           '    rid: str\n'
                           '    name: str\n'
                           '    start: int                  # IntegralNanosecondsUTC\n'
                           '    end: Optional[int]\n'
                           '    run_number: int\n'
                           '    assets: Sequence[str]\n'
                           '    properties: dict\n'
                           '    labels: Sequence[str]\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Dataset:                  # [1] core/dataset.py; container of channels from '
                           'files/streams\n'
                           '    rid: str\n'
                           '    name: str\n'
                           '    bounds: Optional["DatasetBounds"]\n'
                           '    labels: Sequence[str]\n'
                           '    retention_policy: "RetentionPolicy"   # KeepForever | KeepUntilExpiry(expiry_days)\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Channel:                  # [1] core/channel.py; one signal in a datasource\n'
                           '    name: str\n'
                           '    data_source: str\n'
                           '    data_type: Optional[str]\n'
                           '    unit: Optional[str]\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Event:                    # [1] core/event.py; typed span\n'
                           '    rid: str\n'
                           '    name: str\n'
                           '    type: str                   # EventType: INFO | FLAG | ERROR | SUCCESS | UNKNOWN\n'
                           '    start: int\n'
                           '    duration: int\n'
                           '    asset_rids: Sequence[str]\n'
                           '    labels: Sequence[str]\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class Checklist:                # [1] core/checklist.py; versioned set of checks\n'
                           '    rid: str\n'
                           '    name: str\n'
                           '    asset_type_rids: Sequence[str]\n'
                           '    commit_id: Optional[str]\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class DataReview:               # [1] core/data_review.py; one checklist run over one run\n'
                           '    rid: str\n'
                           '    run_rid: str\n'
                           '    checklist_rid: str\n'
                           '    completed: bool\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class CheckViolation:           # [1] span where a check failed\n'
                           '    check_rid: str\n'
                           '    name: str\n'
                           '    start: int\n'
                           '    end: Optional[int]\n'
                           '    priority: Optional[str]\n'
                           '\n'
                           '# nominal: NominalClient.create_asset\n'
                           'def create_asset(name, description=None, properties=None, labels=(), types=()): ...  # -> '
                           'his verb: other  # [1]\n'
                           '# nominal: NominalClient.create_run / Asset.create_run\n'
                           'def create_run(name, start, end, description=None, properties=None, labels=(), '
                           'attachments=()): ...  # -> his verb: record  # [1]\n'
                           '# nominal: Asset.get_or_create_dataset\n'
                           'def Asset_get_or_create_dataset(asset, data_scope_name, name=None, labels=()): ...  # -> '
                           'his verb: save  # [1]\n'
                           '# nominal: Dataset.get_write_stream -> DataStream.enqueue\n'
                           'def DataStream_enqueue(stream, channel_name, timestamp, value, tags=None): ...  # -> his '
                           'verb: log  # [1]\n'
                           '# nominal: Dataset.add_mcap (also add_tabular_data, add_video, add_journal_json)\n'
                           'def Dataset_add_mcap(dataset, path, include_topics=None, exclude_topics=None, tags=None): '
                           '...  # -> his verb: upload  # [1]\n'
                           '# nominal: Run.add_dataset\n'
                           'def Run_add_dataset(run, ref_name, dataset, series_tags=None, offset=None): ...  # -> his '
                           'verb: other  # [1]\n'
                           '# nominal: NominalClient.search_runs / search_events / search_datasets\n'
                           'def search_events(search_text=None, after=None, before=None, assets=None, labels=None, '
                           'properties=None): ...  # -> his verb: find  # [1]\n'
                           '# nominal: thirdparty.pandas.datasource_to_dataframe\n'
                           'def datasource_to_dataframe(datasource, channel_exact_match=None, start=None, end=None, '
                           'tags=None): ...  # -> his verb: load  # [1]\n'
                           '# nominal: Checklist.execute (over history) / Checklist.execute_streaming (live)\n'
                           'def Checklist_execute(checklist, run, commit=None): ...  # -> his verb: replay  # [1]\n'
                           '# nominal: NominalClient.create_event\n'
                           'def create_event(name, type, start, duration, description=None, assets=(), labels=()): '
                           '...  # -> his verb: log  # [1]\n'},
 'openrmf': {'slug': 'openrmf',
             'name': 'Open-RMF (fleet adapters + rmf-web api-server)',
             'url': 'https://www.open-rmf.org',
             'one_line': 'Open-source multi-fleet traffic and task coordination for ROS 2 buildings; rmf-web stores '
                         'fleet/task state and logs and serves a dashboard.',
             'model_shape': 'fleet -> robots (latest-state snapshots) + tasks (state, phases, events) with text '
                            'LogEntry streams; no sensor recording',
             'status': 'active (rmf_ros2 and rmf-web pushed 2026-12-03; OSRA project)',
             'licence': 'Apache-2.0 (rmf_ros2, rmf_api_msgs, rmf-web)',
             'open_source': 'yes',
             'copyable_whole': 'yes',
             'copyable_note': 'Fleet adapter -> api-server (FastAPI + Tortoise ORM on sqlite/Postgres) -> React '
                              'dashboard all open and self-hostable; but it observes tasks/fleet state only, not robot '
                              'sensor data.',
             'cohesion': {'score': 3,
                          'note': 'Fleet/robot/task nouns run end to end, but ROS msgs (rmf_fleet_msgs) and JSON '
                                  'schemas (rmf_api_msgs) are two parallel vocabularies; api-server adds its own ORM '
                                  'tables.'},
             'maturity': {'score': 4,
                          'note': 'Since ~2020, deployed in hospitals/buildings (SG); APIs stable-ish per ROS distro.'},
             'family_guess': 'fleet/task orchestration with state snapshots + text logs (not a data recorder)',
             'types': [{'name': 'RobotState',
                        'role': 'name, status enum, task_id, unix_millis_time, location, battery, issues, commission',
                        'src': [2]},
                       {'name': 'FleetState',
                        'role': 'fleet name + map of RobotState; api-server keeps latest only',
                        'src': [2, 3]},
                       {'name': 'LogEntry',
                        'role': 'seq, tier (info/warning/error), unix_millis_time, text',
                        'src': [2, 3]},
                       {'name': 'FleetLog', 'role': 'fleet-level log + per-robot logs of LogEntry', 'src': [2, 3]},
                       {'name': 'TaskState',
                        'role': 'booking, category, assigned_to, status, phases{events}, start/finish times, '
                                'interruptions',
                        'src': [2]},
                       {'name': 'TaskEventLog',
                        'role': 'task_id + log + per-phase per-event LogEntry lists',
                        'src': [2, 3]},
                       {'name': 'TaskLabel', 'role': 'label_name/label_value pairs on a task (searchable)', 'src': [3]},
                       {'name': 'AlertRequest / AlertResponse',
                        'role': 'alert raised (optionally tied to task) and operator response',
                        'src': [3]}],
             'functions': [{'vendor': 'update_handle.update(state, activity_identifier) (rmf_easy EasyFullControl)',
                            'his_verb': 'log',
                            'src': [6]},
                           {'vendor': 'fleet_handle.add_robot(name, state, configuration, callbacks)',
                            'his_verb': 'other',
                            'src': [6]},
                           {'vendor': 'POST /tasks/dispatch_task', 'his_verb': 'other', 'src': [5]},
                           {'vendor': 'GET /fleets/{name}/state', 'his_verb': 'load', 'src': [4]},
                           {'vendor': 'GET /fleets/{name}/log?between=', 'his_verb': 'load', 'src': [4]},
                           {'vendor': 'GET '
                                      '/tasks?task_id&category&assigned_to&request_time_between&start_time_between&status&requester',
                            'his_verb': 'find',
                            'src': [5]},
                           {'vendor': 'GET /tasks/{task_id}/log?between=', 'his_verb': 'load', 'src': [5]},
                           {'vendor': 'router.sub /fleets/{name}/state, /tasks/{task_id}/log (socket.io)',
                            'his_verb': 'view',
                            'src': [4, 5]}],
             'concepts': {'recording': 'none; state is continuous, overwritten in place; logs accumulate per '
                                       'fleet/robot/task [3].',
                          'episode': 'Closest analogue is a Task (booking -> phases -> events with start/finish times) '
                                     '[2].',
                          'chunk': 'none [3].',
                          'clip': "Task phase/event with unix_millis_start/finish_time; log queries take a 'between' "
                                  'time window [2][4].',
                          'timeline': 'Wall-clock unix_millis across all fleets and tasks, but only for logs/state, '
                                      'not sensor streams; dashboard has no unified timeline view (unverified) [2].'},
             'diagram': {'nodes': [{'id': 'robot', 'label': 'Robot vendor API', 'kind': 'edge'},
                                   {'id': 'adapter',
                                    'label': 'Fleet adapter (rmf_fleet_adapter / EasyFullControl)',
                                    'kind': 'process'},
                                   {'id': 'api', 'label': 'rmf-web api-server (FastAPI)', 'kind': 'process'},
                                   {'id': 'db', 'label': 'Tortoise ORM DB (sqlite/Postgres)', 'kind': 'store'},
                                   {'id': 'dash', 'label': 'rmf-web dashboard', 'kind': 'viewer'}],
                         'edges': [{'from': 'robot',
                                    'to': 'adapter',
                                    'label': 'RobotState(map, position, battery_soc)'},
                                   {'from': 'adapter',
                                    'to': 'api',
                                    'label': 'fleet_state_update / task_log_update (websocket server_uri)'},
                                   {'from': 'api', 'to': 'db', 'label': 'FleetState / TaskState / *LogLog rows'},
                                   {'from': 'db', 'to': 'dash', 'label': 'GET /tasks, sub /fleets/{name}/state'}]},
             'features': {'typed_schemas': {'v': 'yes', 'note': 'rmf_api_msgs JSON Schemas + ROS msgs', 'src': [1, 2]},
                          'multi_timelines': {'v': 'no', 'note': 'unix_millis_time only', 'src': [2]},
                          'python_sdk': {'v': 'partial',
                                         'note': 'rmf_adapter Python bindings for fleet adapters; no data-logging SDK',
                                         'src': [6]},
                          'events_spans': {'v': 'yes',
                                           'note': 'task phases/events with start/finish times and status',
                                           'src': [2]},
                          'run_metadata': {'v': 'partial',
                                           'note': 'task booking (requester, labels, priority); robot commission',
                                           'src': [2]},
                          'attachments': {'v': 'no', 'note': 'none', 'src': []},
                          'ring_buffer': {'v': 'no', 'note': 'none', 'src': []},
                          'event_capture': {'v': 'no', 'note': 'none', 'src': []},
                          'trigger_language': {'v': 'no', 'note': 'none', 'src': []},
                          'per_stream_rate': {'v': 'unknown',
                                              'note': 'fleet_state publish period configurable in adapter config '
                                                      '(unverified)',
                                              'src': []},
                          'upload_on_demand': {'v': 'no', 'note': 'state pushed continuously', 'src': [6]},
                          'retention': {'v': 'unknown', 'note': 'no retention policy found', 'src': []},
                          'chunked_index': {'v': 'no', 'note': 'ORM tables indexed by time, not chunks', 'src': [3]},
                          'open_format': {'v': 'yes', 'note': 'JSON schemas published', 'src': [2]},
                          'device_timeline': {'v': 'unknown',
                                              'note': 'dashboard has robot tables, no coverage timeline seen',
                                              'src': []},
                          'signal_stats': {'v': 'no', 'note': 'none', 'src': []},
                          'query_language': {'v': 'no', 'note': 'REST query params only', 'src': [5]},
                          'tag_search': {'v': 'yes',
                                         'note': 'task labels and filters by category/assignee/time',
                                         'src': [3, 5]},
                          'cross_session_timeline': {'v': 'partial',
                                                     'note': 'all logs on one unix_millis clock, no timeline UI '
                                                             'verified',
                                                     'src': [2]},
                          'clip_export': {'v': 'no', 'note': 'none', 'src': []},
                          'viewer': {'v': 'yes', 'note': 'rmf-web dashboard (map, robots, tasks, logs)', 'src': [3]},
                          'layouts_as_data': {'v': 'unknown', 'note': 'not checked', 'src': []},
                          'live_and_history': {'v': 'partial',
                                               'note': 'live subscriptions + task/fleet log history',
                                               'src': [4, 5]},
                          'multimodal': {'v': 'no', 'note': '2D map + tables only', 'src': []},
                          'playback': {'v': 'no', 'note': 'none', 'src': []},
                          'recompute': {'v': 'no', 'note': 'none', 'src': []},
                          'determinism': {'v': 'no', 'note': 'none', 'src': []},
                          'derived_layers': {'v': 'no', 'note': 'none', 'src': []},
                          'episodes': {'v': 'partial', 'note': 'tasks act as episodes of work', 'src': [2]},
                          'edge_agent': {'v': 'partial',
                                         'note': 'fleet adapter runs per fleet, not on robot',
                                         'src': [6]},
                          'fleet_registry': {'v': 'yes',
                                             'note': 'fleets and known_robots in config + FleetState',
                                             'src': [2, 6]},
                          'alerts': {'v': 'yes', 'note': 'AlertRequest/AlertResponse, delivery alerts', 'src': [3]},
                          'self_hostable': {'v': 'yes', 'note': 'all components open', 'src': [3]},
                          'open_source_core': {'v': 'yes', 'note': 'Apache-2.0', 'src': [3]}},
             'sources': [{'n': 1,
                          'title': 'rmf_fleet_msgs/RobotState.msg',
                          'url': 'https://github.com/open-rmf/rmf_internal_msgs/blob/main/rmf_fleet_msgs/msg/RobotState.msg'},
                         {'n': 2,
                          'title': 'rmf_api_msgs JSON schemas',
                          'url': 'https://github.com/open-rmf/rmf_api_msgs/tree/main/rmf_api_msgs/schemas'},
                         {'n': 3,
                          'title': 'rmf-web api-server tortoise models',
                          'url': 'https://github.com/open-rmf/rmf-web/tree/main/packages/api-server/api_server/models/tortoise_models'},
                         {'n': 4,
                          'title': 'rmf-web routes/fleets.py',
                          'url': 'https://github.com/open-rmf/rmf-web/blob/main/packages/api-server/api_server/routes/fleets.py'},
                         {'n': 5,
                          'title': 'rmf-web routes/tasks/tasks.py',
                          'url': 'https://github.com/open-rmf/rmf-web/blob/main/packages/api-server/api_server/routes/tasks/tasks.py'},
                         {'n': 6,
                          'title': 'fleet_adapter_template fleet_adapter.py',
                          'url': 'https://github.com/open-rmf/fleet_adapter_template/blob/main/fleet_adapter_template/fleet_adapter_template/fleet_adapter.py'}],
             'uncertainties': 'Thin as an observability stack: it tracks tasks and fleet state, not sensor data. Exact '
                              'websocket message names from adapter to api-server (fleet_state_update/task_log_update '
                              'are schema file names) not traced in code. Dashboard features (timeline, layouts) not '
                              'inspected. Retention and publish-period config unverified.',
             'short': 'Open-RMF',
             'pseudocode': '"""Open-RMF (rmf_ros2 fleet adapters + rmf_api_msgs + rmf-web api-server).\n'
                           '\n'
                           'Model shape: fleet -> robots (live state snapshots, overwritten) + tasks (state + '
                           'phase/event\n'
                           'logs of LogEntry{seq, tier, unix_millis_time, text}); no recording, no sensor data.\n'
                           'Sources:\n'
                           '[1] '
                           'https://github.com/open-rmf/rmf_internal_msgs/blob/main/rmf_fleet_msgs/msg/RobotState.msg\n'
                           '[2] https://github.com/open-rmf/rmf_api_msgs/tree/main/rmf_api_msgs/schemas  (robot_state, '
                           'fleet_log, task_state, task_log, log_entry)\n'
                           '[3] '
                           'https://github.com/open-rmf/rmf-web/tree/main/packages/api-server/api_server/models/tortoise_models\n'
                           '[4] '
                           'https://github.com/open-rmf/rmf-web/blob/main/packages/api-server/api_server/routes/fleets.py\n'
                           '[5] '
                           'https://github.com/open-rmf/rmf-web/blob/main/packages/api-server/api_server/routes/tasks/tasks.py\n'
                           '[6] '
                           'https://github.com/open-rmf/fleet_adapter_template/blob/main/fleet_adapter_template/fleet_adapter_template/fleet_adapter.py\n'
                           '"""\n'
                           'from dataclasses import dataclass\n'
                           'from typing import Any, Optional\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class RobotState:  # rmf_api_msgs robot_state.json [2] (ROS msg variant: '
                           'rmf_fleet_msgs/RobotState [1])\n'
                           '    name: str\n'
                           '    status: str  # uninitialized|offline|shutdown|idle|charging|working|error\n'
                           '    task_id: Optional[str]\n'
                           '    unix_millis_time: int\n'
                           '    location: Any  # location_2D {map, x, y, yaw}\n'
                           '    battery: float\n'
                           '    issues: list  # [{category, detail}]\n'
                           '    commission: Any\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class FleetState:  # fleet_state.json; api-server stores latest only (name pk, data JSON) '
                           '[2][3]\n'
                           '    name: str\n'
                           '    robots: dict  # {robot_name: RobotState}\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class LogEntry:  # log_entry.json; api-server LogMixin [2][3]\n'
                           '    seq: int\n'
                           '    tier: str  # uninitialized|info|warning|error\n'
                           '    unix_millis_time: int\n'
                           '    text: str\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class FleetLog:  # fleet_log.json [2]\n'
                           '    name: str\n'
                           '    log: list  # [LogEntry]\n'
                           '    robots: dict  # {robot_name: [LogEntry]}\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class TaskState:  # task_state.json [2]\n'
                           '    booking: Any  # {id, unix_millis_request_time, priority, labels, requester}\n'
                           '    category: str\n'
                           '    assigned_to: Any  # {group, name}\n'
                           '    status: str\n'
                           '    unix_millis_start_time: Optional[int]\n'
                           '    unix_millis_finish_time: Optional[int]\n'
                           '    phases: dict  # {phase_id: {category, events: {id: EventState}}}\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class TaskEventLog:  # task_log.json [2]; api-server '
                           'TaskEventLog/TaskEventLogLog/...Phases [3]\n'
                           '    task_id: str\n'
                           '    log: list  # [LogEntry]\n'
                           '    phases: dict  # {phase_id: {log, events: {event_id: [LogEntry]}}}\n'
                           '\n'
                           '\n'
                           '@dataclass(frozen=True)\n'
                           'class AlertRequest:  # api-server tortoise model [3]\n'
                           '    id: str\n'
                           '    request_time: Any\n'
                           '    response_expected: bool\n'
                           '    task_id: Optional[str]\n'
                           '    data: dict\n'
                           '\n'
                           '\n'
                           '# rmf_easy.RobotState(map, position, battery_soc); fleet_handle.add_robot(...); '
                           'update_handle.update(state, activity)\n'
                           'def EasyRobotUpdateHandle_update(update_handle, state, activity_identifier): ...  # -> his '
                           'verb: log  # [6]\n'
                           'def EasyFullControl_add_robot(fleet_handle, name, state, configuration, callbacks): ...  # '
                           '-> his verb: other  # [6]\n'
                           'def post_dispatch_task(request): ...  # POST /tasks/dispatch_task -> his verb: other  # '
                           '[5]\n'
                           'def get_fleet_state(name): ...  # GET /fleets/{name}/state -> his verb: load  # [4]\n'
                           'def sub_fleet_state(req, name): ...  # socket.io sub /fleets/{name}/state -> his verb: '
                           'view  # [4]\n'
                           'def get_fleet_log(name, between): ...  # GET /fleets/{name}/log -> his verb: load  # [4]\n'
                           'def query_task_states(task_id=None, category=None, assigned_to=None, '
                           'start_time_between=None, status=None): ...  # GET /tasks -> his verb: find  # [5]\n'
                           'def get_task_log(task_id, between): ...  # GET /tasks/{task_id}/log -> his verb: load  # '
                           '[5]\n'
                           'def sub_task_log(req, task_id): ...  # -> his verb: view  # [5]\n'},
 'orbit': {'slug': 'orbit',
           'name': 'Boston Dynamics Orbit',
           'url': 'https://dev.bostondynamics.com/docs/concepts/orbit/orbit_api',
           'one_line': "Boston Dynamics' fleet and site-inspection server for Spot (on-prem or cloud) that schedules "
                       "missions and archives each run's actions and data captures, with a REST API and a thin Python "
                       'client.',
           'model_shape': 'plan tree SiteWalk -> SiteElement vs execution tree Run -> RunEvent -> RunCapture (per '
                          'channelName, dataUrl), linked by uuid',
           'status': 'active',
           'licence': "bosdyn-orbit Python client: BD SDK licence (PyPI classifier 'Other/Proprietary'); Orbit server "
                      'proprietary, licensed with Spot',
           'open_source': 'no',
           'copyable_whole': 'no',
           'copyable_note': 'Client is source-visible but Orbit server, its storage and UI are proprietary and '
                            'Spot-only. The Run/RunEvent/RunCapture vs SiteWalk/SiteElement split is copyable as a '
                            'model.',
           'cohesion': {'score': 4,
                        'note': 'Mission vocabulary (site walk, element, run, run event, capture) is consistent '
                                'edge->server->UI; API docs alias them (Mission archive, Action archive, Data '
                                'archive).'},
           'maturity': {'score': 4,
                        'note': 'Shipped as Scout then Orbit since ~2021; client 5.2.0; v0 endpoints still tagged '
                                'alpha, v1 stable for site objects.'},
           'family_guess': 'mission/run-event-capture inspection archive (plan vs execution trees)',
           'types': [{'name': 'SiteWalk', 'role': 'a Mission: ordered SiteElements plus allowed SiteDocks', 'src': [3]},
                     {'name': 'SiteElement',
                      'role': 'an Action: what to do at a waypoint; reusable across walks',
                      'src': [3]},
                     {'name': 'SiteDock', 'role': 'charging dock the robot may pick at runtime', 'src': [3]},
                     {'name': 'Run',
                      'role': 'Mission archive: one period of operation; uuid, missionName, startTime, endTime, '
                              'actionCount, missionStatus',
                      'src': [3, 4]},
                     {'name': 'RunEvent',
                      'role': 'Action archive: output of one action; uuid, actionName, createdAt, dataCaptures[]',
                      'src': [2, 3]},
                     {'name': 'RunCapture',
                      'role': 'Data archive: one captured datum; runEventUuid, channelName, dataUrl',
                      'src': [2, 3]},
                     {'name': 'Anomaly',
                      'role': 'flagged reading/alert on inspection data; patch/close via API',
                      'src': [1]},
                     {'name': 'Webhook',
                      'role': 'url, enabled, events (ACTION_COMPLETED, ACTION_COMPLETED_WITH_ALERT), validateTlsCert, '
                              'secret',
                      'src': [4]}],
           'functions': [{'vendor': 'Spot mission runs Autowalk; robot uploads run data to Orbit',
                          'his_verb': 'record',
                          'src': [3]},
                         {'vendor': 'Client.get_runs / get_run_by_id', 'his_verb': 'find', 'src': [1]},
                         {'vendor': 'Client.get_run_events / get_run_captures', 'his_verb': 'find', 'src': [1]},
                         {'vendor': 'utils.data_capture_urls_from_run_events(client, run_events, '
                                    'list_of_channel_names)',
                          'his_verb': 'find',
                          'src': [2]},
                         {'vendor': 'Client.get_image(url) / get_run_log(uuid) / get_run_archives_by_id(uuid)',
                          'his_verb': 'download',
                          'src': [1, 4]},
                         {'vendor': 'Client.get_site_walks / get_site_elements / get_site_walk_archive_by_id',
                          'his_verb': 'find',
                          'src': [1]},
                         {'vendor': 'Client.get_anomalies / patch_anomaly_by_id / patch_bulk_close_anomalies',
                          'his_verb': 'other',
                          'src': [1]},
                         {'vendor': 'Client.post_webhook(json={url, events, secret})',
                          'his_verb': 'other',
                          'src': [1, 4]},
                         {'vendor': 'Client.post_dispatch_mission_to_robot / post_calendar_event',
                          'his_verb': 'other',
                          'src': [1]},
                         {'vendor': 'Client.get_run_statistics', 'his_verb': 'find', 'src': [1]}],
           'concepts': {'recording': 'Run: a period of robot operation (teleop or autonomous) with startTime/endTime; '
                                     'endTime unset while in progress [3]',
                        'episode': 'Run doubles as the episode; RunEvent is the step (one action) [3]',
                        'chunk': 'none exposed; RunCaptures are per-channel files fetched by dataUrl; runs export as '
                                 'archives [1][2]',
                        'clip': "RunEvent is a span-like unit (one action's outputs); Anomaly flags a capture; no free "
                                'time-range clip [1][3]',
                        'timeline': 'per-site history of runs queried by time params (orderBy -created_at); no '
                                    'continuous signal timeline across runs [2]'},
           'diagram': {'nodes': [{'id': 'spot', 'label': 'Spot running SiteWalk (Autowalk)', 'kind': 'edge'},
                                 {'id': 'orbit', 'label': 'Orbit server: Run / RunEvent / RunCapture', 'kind': 'store'},
                                 {'id': 'client', 'label': 'bosdyn-orbit Client (REST /api/v0)', 'kind': 'process'},
                                 {'id': 'hook', 'label': 'Webhook receiver', 'kind': 'process'},
                                 {'id': 'ui', 'label': 'Orbit web UI (site view, inspection data)', 'kind': 'viewer'}],
                       'edges': [{'from': 'spot', 'to': 'orbit', 'label': 'mission run upload'},
                                 {'from': 'orbit',
                                  'to': 'client',
                                  'label': 'get_runs / get_run_events / get_run_captures'},
                                 {'from': 'orbit', 'to': 'hook', 'label': 'ACTION_COMPLETED(_WITH_ALERT)'},
                                 {'from': 'orbit', 'to': 'ui', 'label': 'runs, anomalies'}]},
           'features': {'typed_schemas': {'v': 'no',
                                          'note': 'JSON resources; captures are opaque files by channelName',
                                          'src': [2]},
                        'multi_timelines': {'v': 'no', 'note': 'createdAt / start/end only', 'src': [2, 4]},
                        'python_sdk': {'v': 'partial',
                                       'note': 'Python client reads/manages; writes come from robot missions',
                                       'src': [1]},
                        'events_spans': {'v': 'partial',
                                         'note': 'RunEvent = one action span; anomalies typed',
                                         'src': [1, 3]},
                        'run_metadata': {'v': 'yes',
                                         'note': 'Run: missionName, status, times, actionCount, robot',
                                         'src': [3, 4]},
                        'attachments': {'v': 'partial',
                                        'note': 'run log and run archives; site walk archives',
                                        'src': [1]},
                        'ring_buffer': {'v': 'unknown', 'note': 'not in API', 'src': []},
                        'event_capture': {'v': 'partial',
                                          'note': 'captures are taken per mission action, not by signal trigger',
                                          'src': [3]},
                        'trigger_language': {'v': 'no', 'note': 'none seen', 'src': []},
                        'per_stream_rate': {'v': 'no', 'note': 'none seen', 'src': []},
                        'upload_on_demand': {'v': 'unknown', 'note': 'not in API', 'src': []},
                        'retention': {'v': 'partial',
                                      'note': 'backup tasks exist; no retention policy in API docs read',
                                      'src': [1]},
                        'chunked_index': {'v': 'unknown', 'note': 'server internal', 'src': []},
                        'open_format': {'v': 'no', 'note': 'proprietary archives', 'src': []},
                        'device_timeline': {'v': 'unknown', 'note': 'UI not inspected', 'src': []},
                        'signal_stats': {'v': 'partial', 'note': 'get_run_statistics, session summary', 'src': [1]},
                        'query_language': {'v': 'no',
                                           'note': 'REST query params only (limit, orderBy, ...)',
                                           'src': [2]},
                        'tag_search': {'v': 'partial',
                                       'note': 'filter by params, channel names; no tags seen',
                                       'src': [2]},
                        'cross_session_timeline': {'v': 'partial',
                                                   'note': 'runs listed over time per site; not a merged timeline',
                                                   'src': [2]},
                        'clip_export': {'v': 'partial',
                                        'note': 'export per run (get_run_archives_by_id), not time range',
                                        'src': [1, 4]},
                        'viewer': {'v': 'yes', 'note': 'Orbit web UI for missions, runs, inspection data', 'src': [3]},
                        'layouts_as_data': {'v': 'unknown', 'note': 'not checked', 'src': []},
                        'live_and_history': {'v': 'unknown', 'note': 'UI not inspected', 'src': []},
                        'multimodal': {'v': 'unknown', 'note': 'UI not inspected', 'src': []},
                        'playback': {'v': 'no', 'note': 'none in API', 'src': [1]},
                        'recompute': {'v': 'no', 'note': 'none in API', 'src': [1]},
                        'determinism': {'v': 'no', 'note': 'none', 'src': []},
                        'derived_layers': {'v': 'partial',
                                           'note': 'anomalies/alerts computed from captures',
                                           'src': [1]},
                        'episodes': {'v': 'partial', 'note': 'Run acts as episode', 'src': [3]},
                        'edge_agent': {'v': 'yes', 'note': 'Spot itself uploads mission data', 'src': [3]},
                        'fleet_registry': {'v': 'yes',
                                           'note': 'get_robots, post_robot, delete_robot, get_robot_info',
                                           'src': [1]},
                        'alerts': {'v': 'yes',
                                   'note': 'webhooks ACTION_COMPLETED_WITH_ALERT; anomalies',
                                   'src': [1, 4]},
                        'self_hostable': {'v': 'yes',
                                          'note': 'Orbit deploys on-prem (or BD cloud); proprietary',
                                          'src': [3]},
                        'open_source_core': {'v': 'no', 'note': 'proprietary server', 'src': []}},
           'sources': [{'n': 1,
                        'title': 'bosdyn-orbit client.py (5.2.0)',
                        'url': 'https://github.com/boston-dynamics/spot-sdk/blob/master/python/bosdyn-orbit/src/bosdyn/orbit/client.py'},
                       {'n': 2,
                        'title': 'bosdyn-orbit utils.py',
                        'url': 'https://github.com/boston-dynamics/spot-sdk/blob/master/python/bosdyn-orbit/src/bosdyn/orbit/utils.py'},
                       {'n': 3,
                        'title': 'Orbit API concepts',
                        'url': 'https://dev.bostondynamics.com/docs/concepts/orbit/orbit_api'},
                       {'n': 4,
                        'title': 'spot-sdk Orbit examples (export_run_archives, runs_response, '
                                 'webhook/hello_webhook.py)',
                        'url': 'https://github.com/boston-dynamics/spot-sdk/tree/master/python/examples/orbit'}],
           'uncertainties': 'Client returns raw JSON, so field names come only from example/utils code: Run(uuid, '
                            'missionName, startTime, actionCount, missionStatus, endTime), RunEvent(actionName, '
                            'createdAt, dataCaptures), RunCapture(channelName, dataUrl, runEventUuid). '
                            'SiteWalk/SiteElement field names beyond uuid are not verified (canonical schema is the '
                            "instance's Swagger at /api/v0/docs). Orbit UI, retention and storage internals not "
                            'inspected.',
           'short': 'BD Orbit',
           'pseudocode': '"""Boston Dynamics Orbit (bosdyn-orbit Python client over the Orbit REST API /api/v0, '
                         '/api/facilities/v1).\n'
                         '\n'
                         'Model shape: a PLAN tree (SiteWalk -> SiteElement, SiteDock) kept separate from an EXECUTION '
                         'tree\n'
                         '(Run -> RunEvent -> RunCapture), linked by uuid; captures are per-channel data files '
                         'fetched\n'
                         'by dataUrl; anomalies and webhooks hang off run events. Client returns raw JSON '
                         '(requests.Response).\n'
                         '\n'
                         '[1] '
                         'https://github.com/boston-dynamics/spot-sdk/blob/master/python/bosdyn-orbit/src/bosdyn/orbit/client.py '
                         '(read from bosdyn-orbit 5.2.0 wheel)\n'
                         '[2] '
                         'https://github.com/boston-dynamics/spot-sdk/blob/master/python/bosdyn-orbit/src/bosdyn/orbit/utils.py\n'
                         '[3] https://dev.bostondynamics.com/docs/concepts/orbit/orbit_api\n'
                         '[4] https://github.com/boston-dynamics/spot-sdk/tree/master/python/examples/orbit '
                         '(export_run_archives, runs_response, webhook)\n'
                         '"""\n'
                         'from dataclasses import dataclass\n'
                         'from typing import List, Optional\n'
                         '\n'
                         '\n'
                         '@dataclass(frozen=True)\n'
                         'class SiteWalk:  # "Mission": ordered SiteElements + SiteDocks [3]\n'
                         '    uuid: str\n'
                         '    name: str\n'
                         '    elements: List[str]       # SiteElement uuids (field name not verified)\n'
                         '    docks: List[str]\n'
                         '\n'
                         '\n'
                         '@dataclass(frozen=True)\n'
                         'class SiteElement:  # "Action": what to do where (waypoint) [3]\n'
                         '    uuid: str\n'
                         '    name: str\n'
                         '\n'
                         '\n'
                         '@dataclass(frozen=True)\n'
                         'class Run:  # "Mission archive": one period of operation, teleop or autonomous [3][4]\n'
                         '    uuid: str\n'
                         '    missionName: str\n'
                         '    startTime: str\n'
                         '    endTime: Optional[str]    # unset while in progress\n'
                         '    actionCount: int\n'
                         '    missionStatus: str\n'
                         '\n'
                         '\n'
                         '@dataclass(frozen=True)\n'
                         'class RunEvent:  # "Action archive": output of one action in a Run [2][3]\n'
                         '    uuid: str\n'
                         '    actionName: str\n'
                         '    createdAt: str\n'
                         '    dataCaptures: List["RunCapture"]\n'
                         '\n'
                         '\n'
                         '@dataclass(frozen=True)\n'
                         'class RunCapture:  # "Data archive": one captured datum of a RunEvent [2][3]\n'
                         '    uuid: str\n'
                         '    runEventUuid: str\n'
                         '    channelName: str\n'
                         '    dataUrl: str\n'
                         '\n'
                         '\n'
                         '@dataclass(frozen=True)\n'
                         'class Webhook:  # v0 only [3][4]\n'
                         '    uuid: str\n'
                         '    url: str\n'
                         '    enabled: bool\n'
                         '    events: List[str]         # ACTION_COMPLETED, ACTION_COMPLETED_WITH_ALERT (payload type '
                         'TEST)\n'
                         '    validateTlsCert: bool\n'
                         '    secret: str               # HMAC; utils.validate_webhook_payload\n'
                         '\n'
                         '\n'
                         'def Client_get_robots(**kwargs): ...  # -> his verb: find  [1]\n'
                         'def Client_get_site_walks(**kwargs): ...  # -> his verb: find  [1]\n'
                         'def Client_get_site_elements(**kwargs): ...  # -> his verb: find  [1]\n'
                         'def Client_get_runs(**kwargs): ...  # params e.g. limit, orderBy -> his verb: find  [1]\n'
                         'def Client_get_run_events(**kwargs): ...  # -> his verb: find  [1]\n'
                         'def Client_get_run_captures(**kwargs): ...  # -> his verb: find  [1]\n'
                         'def Client_get_run_log(uuid: str, **kwargs): ...  # -> his verb: download  [1]\n'
                         'def Client_get_run_archives_by_id(uuid: str, **kwargs): ...  # zip of a run -> his verb: '
                         'download  [1][4]\n'
                         'def Client_get_image(url: str, **kwargs): ...  # fetch a RunCapture dataUrl -> his verb: '
                         'download  [1]\n'
                         'def Client_get_anomalies(**kwargs): ...  # -> his verb: find  [1]\n'
                         'def Client_get_run_statistics(**kwargs): ...  # -> his verb: find  [1]\n'
                         'def Client_post_webhook(json: dict, **kwargs): ...  # -> his verb: other (alert)  [1]\n'
                         'def Client_post_dispatch_mission_to_robot(robot_nickname: str, driver_id: str, mission_uuid: '
                         'str = None, **kwargs): ...  # -> his verb: other  [1]\n'
                         'def utils_data_capture_urls_from_run_events(client, run_events, list_of_channel_names=None): '
                         '...  # -> his verb: find  [2]\n'},
 'otel': {'slug': 'otel',
          'name': 'OpenTelemetry (spec + Python SDK + Collector)',
          'url': 'https://opentelemetry.io',
          'one_line': 'Vendor-neutral spec, SDKs and Collector for emitting logs, traces and metrics as OTLP, with no '
                      'storage or viewer of its own.',
          'model_shape': 'Resource x InstrumentationScope x signal record (LogRecord | Span | metric DataPoint), '
                         'joined by TraceId/SpanId; OTLP batches through receiver->processor->exporter pipelines',
          'status': 'active (CNCF incubating/graduated-scale; python 1.46.1 2026-12-04, collector v0.166.0 2026-11-24)',
          'licence': 'Apache-2.0 (spec, SDKs, Collector)',
          'open_source': 'yes',
          'copyable_whole': 'partial',
          'copyable_note': 'Edge SDK + Collector are fully copyable; storage and viewer are out of scope (bring '
                           'Jaeger/Tempo/Prometheus/Loki/ClickHouse + Grafana).',
          'cohesion': {'score': 4,
                       'note': 'One Resource/Attributes/Context vocabulary across logs, traces, metrics from SDK to '
                               'Collector to OTLP; vocabulary ends at the exporter, backends rename everything.'},
          'maturity': {'score': 5,
                       'note': 'Industry standard since ~2019; traces+metrics stable; logs API in Python only moved '
                               'from _logs to public logs in 1.46.'},
          'family_guess': 'resource+log/span (telemetry signals pipeline)',
          'types': [{'name': 'Resource',
                     'role': 'who produced it: service.name, host, version; once per batch',
                     'src': [2, 6]},
                    {'name': 'InstrumentationScope', 'role': 'which library/module emitted the record', 'src': [1, 6]},
                    {'name': 'LogRecord',
                     'role': 'timestamped record with Timestamp+ObservedTimestamp, SeverityNumber, Body, Attributes, '
                             'EventName, TraceId/SpanId',
                     'src': [1, 6]},
                    {'name': 'Span',
                     'role': 'a named timed operation in a trace, with parent, attributes, links, status',
                     'src': [8]},
                    {'name': 'Link', 'role': 'causal pointer from a span to another span context', 'src': [8]},
                    {'name': 'NumberDataPoint',
                     'role': 'one Sum/Gauge sample with start/time and exemplars',
                     'src': [3, 6]},
                    {'name': 'Exemplar',
                     'role': 'raw measurement carrying trace_id/span_id, linking a metric point to its trace',
                     'src': [3, 6]}],
          'functions': [{'vendor': 'LoggerProvider.get_logger(name, version, schema_url, attributes)',
                         'his_verb': 'other',
                         'src': [6]},
                        {'vendor': 'Logger.emit(timestamp, observed_timestamp, severity_number, body, attributes, '
                                   'event_name, exception)',
                         'his_verb': 'log',
                         'src': [6]},
                        {'vendor': 'Tracer.start_as_current_span(name, attributes, links, start_time)',
                         'his_verb': 'record',
                         'src': [6]},
                        {'vendor': 'Span.add_link(context, attributes)', 'his_verb': 'log', 'src': [6]},
                        {'vendor': 'Span.add_event(name, attributes) — API deprecated 2026, use '
                                   'Logger.emit(event_name=)',
                         'his_verb': 'log',
                         'src': [4]},
                        {'vendor': 'Meter.create_counter(name, unit, description) / Counter.add(amount, attributes)',
                         'his_verb': 'log',
                         'src': [6]},
                        {'vendor': 'Histogram.record(amount, attributes)', 'his_verb': 'log', 'src': [6]},
                        {'vendor': 'BatchLogRecordProcessor / BatchSpanProcessor / PeriodicExportingMetricReader + '
                                   'OTLP exporter',
                         'his_verb': 'upload',
                         'src': [6]},
                        {'vendor': 'Collector service.pipelines.{traces,metrics,logs}: receivers -> processors -> '
                                   'exporters',
                         'his_verb': 'upload',
                         'src': [7]},
                        {'vendor': 'tail_sampling processor (decision_wait, num_traces, policies)',
                         'his_verb': 'save',
                         'src': [5]}],
          'concepts': {'recording': 'none; telemetry is a continuous stream. Closest is a trace (all spans sharing a '
                                    'TraceId) or a Resource instance (service.instance.id) [1][2]',
                       'episode': 'none; a root span is the usual stand-in [8]',
                       'chunk': 'an OTLP export batch (ResourceLogs/ScopeLogs/LogRecords), transport only, not a '
                                'stored unit [1][6]',
                       'clip': 'Span = a typed time span (start,end) on a trace; events are now LogRecords with '
                               'EventName correlated to a span [4][8]',
                       'timeline': 'one wall-clock (unix ns) across all signals and services; Timestamp vs '
                                   'ObservedTimestamp gives two time axes per log [1]'},
          'diagram': {'nodes': [{'id': 'sdk', 'label': 'SDK Logger/Tracer/Meter', 'kind': 'edge'},
                                {'id': 'proc', 'label': 'Batch processor + OTLP exporter', 'kind': 'edge'},
                                {'id': 'col',
                                 'label': 'Collector (receivers/processors incl. tail_sampling/exporters)',
                                 'kind': 'process'},
                                {'id': 'store',
                                 'label': 'Backend store (Tempo/Loki/Prometheus/ClickHouse, not OTel)',
                                 'kind': 'store'},
                                {'id': 'view', 'label': 'Grafana/Jaeger (not OTel)', 'kind': 'viewer'}],
                      'edges': [{'from': 'sdk',
                                 'to': 'proc',
                                 'label': 'Logger.emit / start_as_current_span / Counter.add'},
                                {'from': 'proc', 'to': 'col', 'label': 'OTLP export'},
                                {'from': 'col', 'to': 'store', 'label': 'exporters'},
                                {'from': 'store', 'to': 'view', 'label': 'backend query'}]},
          'features': {'typed_schemas': {'v': 'partial',
                                         'note': 'semantic conventions + schema_url; Body is AnyValue, no per-event '
                                                 'schema registry',
                                         'src': [1, 2]},
                       'multi_timelines': {'v': 'yes',
                                           'note': 'LogRecord has Timestamp and ObservedTimestamp',
                                           'src': [1]},
                       'python_sdk': {'v': 'yes', 'note': 'opentelemetry-api/sdk 1.46.1', 'src': [6]},
                       'events_spans': {'v': 'yes',
                                        'note': 'Spans are typed time spans; events = named LogRecords',
                                        'src': [4, 8]},
                       'run_metadata': {'v': 'yes',
                                        'note': 'Resource: service.name, version, host, instance id',
                                        'src': [2]},
                       'attachments': {'v': 'no', 'note': 'no file/blob attachment concept', 'src': [1]},
                       'ring_buffer': {'v': 'no',
                                       'note': 'batch processor queue only; no retained last-N-s buffer',
                                       'src': [6]},
                       'event_capture': {'v': 'partial',
                                         'note': 'tail_sampling keeps whole traces after outcome known; no pre/post '
                                                 'window on other signals',
                                         'src': [5]},
                       'trigger_language': {'v': 'yes',
                                            'note': 'OTTL conditions in tail_sampling/filter processors',
                                            'src': [5]},
                       'per_stream_rate': {'v': 'partial',
                                           'note': 'samplers, rate_limiting policy, export intervals per signal',
                                           'src': [5, 6]},
                       'upload_on_demand': {'v': 'no', 'note': 'push-on-export model', 'src': [7]},
                       'retention': {'v': 'no', 'note': 'left to backends', 'src': [7]},
                       'chunked_index': {'v': 'no', 'note': 'no storage layer', 'src': [7]},
                       'open_format': {'v': 'yes', 'note': 'OTLP protobuf/JSON is open and documented', 'src': [1]},
                       'device_timeline': {'v': 'no', 'note': 'no UI', 'src': [7]},
                       'signal_stats': {'v': 'partial',
                                        'note': 'metrics are aggregated in SDK; spanmetrics connector derives RED '
                                                'stats',
                                        'src': [3]},
                       'query_language': {'v': 'no',
                                          'note': 'OTTL is a transform/filter language, not a query language',
                                          'src': [5]},
                       'tag_search': {'v': 'no', 'note': "backend's job", 'src': [7]},
                       'cross_session_timeline': {'v': 'partial',
                                                  'note': 'shared unix-ns clock; trace context propagates across '
                                                          'services',
                                                  'src': [1]},
                       'clip_export': {'v': 'no', 'note': 'no storage', 'src': [7]},
                       'viewer': {'v': 'no', 'note': 'none built in', 'src': [7]},
                       'layouts_as_data': {'v': 'no', 'note': 'n/a', 'src': [7]},
                       'live_and_history': {'v': 'no', 'note': 'n/a', 'src': [7]},
                       'multimodal': {'v': 'no', 'note': 'text/numeric telemetry only', 'src': [1]},
                       'playback': {'v': 'no', 'note': 'no replay', 'src': [7]},
                       'recompute': {'v': 'no', 'note': 'no', 'src': [7]},
                       'determinism': {'v': 'no', 'note': 'no sim clock or ordering guarantee', 'src': [1]},
                       'derived_layers': {'v': 'partial',
                                          'note': 'connectors (e.g. spanmetrics) derive metrics from spans in the '
                                                  'Collector',
                                          'src': [7]},
                       'episodes': {'v': 'no', 'note': 'none', 'src': [1]},
                       'edge_agent': {'v': 'yes', 'note': 'Collector runs as agent on host/edge', 'src': [7]},
                       'fleet_registry': {'v': 'partial',
                                          'note': 'OpAMP manages Collector fleets; not a device registry',
                                          'src': [7]},
                       'alerts': {'v': 'no', 'note': "backend's job", 'src': [7]},
                       'self_hostable': {'v': 'yes', 'note': 'everything is self-hosted', 'src': [7]},
                       'open_source_core': {'v': 'yes', 'note': 'Apache-2.0', 'src': [6]}},
          'sources': [{'n': 1,
                       'title': 'OpenTelemetry — Logs data model',
                       'url': 'https://opentelemetry.io/docs/specs/otel/logs/data-model/'},
                      {'n': 2,
                       'title': 'OpenTelemetry — Resource semantic conventions',
                       'url': 'https://opentelemetry.io/docs/specs/semconv/resource/'},
                      {'n': 3,
                       'title': 'OpenTelemetry — Metrics data model, exemplars',
                       'url': 'https://opentelemetry.io/docs/specs/otel/metrics/data-model/#exemplars'},
                      {'n': 4,
                       'title': 'OpenTelemetry blog — Deprecating span events (2026)',
                       'url': 'https://opentelemetry.io/blog/2026/deprecating-span-events/'},
                      {'n': 5,
                       'title': 'Collector contrib — tailsamplingprocessor',
                       'url': 'https://github.com/open-telemetry/opentelemetry-collector-contrib/tree/main/processor/tailsamplingprocessor'},
                      {'n': 6,
                       'title': 'opentelemetry-api / opentelemetry-sdk 1.46.1 (PyPI source)',
                       'url': 'https://pypi.org/project/opentelemetry-sdk/'},
                      {'n': 7,
                       'title': 'OpenTelemetry Collector configuration',
                       'url': 'https://opentelemetry.io/docs/collector/configuration/'},
                      {'n': 8,
                       'title': 'OpenTelemetry — Trace API',
                       'url': 'https://opentelemetry.io/docs/specs/otel/trace/api/'}],
          'uncertainties': 'Span-events deprecation blog gives no exact date or removal timeline (OTEP 4430). '
                           'Collector page [7] and Trace API [8] not re-fetched this session; field names for '
                           'Span/Link taken from spec knowledge plus python API source. OpAMP / spanmetrics claims '
                           'from prior knowledge, not re-verified. Python 1.46 deprecates opentelemetry._logs in '
                           'favour of public opentelemetry.logs (seen in source).',
          'short': 'OpenTelemetry',
          'pseudocode': '"""OpenTelemetry (spec + Python API/SDK 1.46 + Collector).\n'
                        '\n'
                        'Model shape: Resource (who) x InstrumentationScope (which library) x signal record\n'
                        '(LogRecord | Span | metric DataPoint), correlated by TraceId/SpanId; exported as OTLP '
                        'batches\n'
                        'through Collector pipelines (receivers -> processors -> exporters). Events = LogRecords with '
                        'EventName.\n'
                        '\n'
                        'Sources:\n'
                        '[1] https://opentelemetry.io/docs/specs/otel/logs/data-model/\n'
                        '[2] https://opentelemetry.io/docs/specs/semconv/resource/\n'
                        '[3] https://opentelemetry.io/docs/specs/otel/metrics/data-model/#exemplars\n'
                        '[4] https://opentelemetry.io/blog/2026/deprecating-span-events/\n'
                        '[5] '
                        'https://github.com/open-telemetry/opentelemetry-collector-contrib/tree/main/processor/tailsamplingprocessor\n'
                        '[6] opentelemetry-api / opentelemetry-sdk 1.46.1 wheels (PyPI), read as source\n'
                        '[7] https://opentelemetry.io/docs/collector/configuration/\n'
                        '[8] https://opentelemetry.io/docs/specs/otel/trace/api/\n'
                        '"""\n'
                        'from dataclasses import dataclass\n'
                        'from typing import Any, Optional, Sequence\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Resource:  # the entity producing telemetry: service.name, host.name, service.version '
                        '... [2][6]\n'
                        '    attributes: dict\n'
                        '    schema_url: Optional[str] = None\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class InstrumentationScope:  # the library/module that emitted the record [1][6]\n'
                        '    name: str\n'
                        '    version: Optional[str] = None\n'
                        '    schema_url: Optional[str] = None\n'
                        '    attributes: Optional[dict] = None\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class LogRecord:  # spec field names (PascalCase in spec, snake_case in python) [1][6]\n'
                        '    timestamp: Optional[int]           # Timestamp: when the event occurred (ns)\n'
                        '    observed_timestamp: int            # ObservedTimestamp: when the collector/SDK saw it '
                        '(ns)\n'
                        '    trace_id: Optional[int]            # TraceId\n'
                        '    span_id: Optional[int]             # SpanId\n'
                        '    severity_number: Optional[int]     # SeverityNumber 1..24\n'
                        '    severity_text: Optional[str]\n'
                        '    body: Any                          # Body: AnyValue\n'
                        '    attributes: Optional[dict]\n'
                        '    event_name: Optional[str]          # EventName: makes it an Event (replaces span events) '
                        '[4]\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class SpanContext:\n'
                        '    trace_id: int\n'
                        '    span_id: int\n'
                        '    trace_flags: int\n'
                        '    trace_state: Any = None\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Link:  # causal link from a span to another span context [8]\n'
                        '    context: SpanContext\n'
                        '    attributes: Optional[dict] = None\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Span:  # a timed operation = a clip on the trace [8]\n'
                        '    name: str\n'
                        '    context: SpanContext\n'
                        '    parent: Optional[SpanContext]\n'
                        '    start_time: int\n'
                        '    end_time: int\n'
                        '    attributes: dict\n'
                        '    links: Sequence[Link]\n'
                        '    status: Any\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Exemplar:  # a raw measurement linking a metric point to the trace behind it [3][6]\n'
                        '    filtered_attributes: dict\n'
                        '    value: float\n'
                        '    time_unix_nano: int\n'
                        '    span_id: Optional[int]\n'
                        '    trace_id: Optional[int]\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class NumberDataPoint:  # one sample of a Sum/Gauge stream [3][6]\n'
                        '    attributes: dict\n'
                        '    start_time_unix_nano: int\n'
                        '    time_unix_nano: int\n'
                        '    value: float\n'
                        '    exemplars: Sequence[Exemplar] = ()\n'
                        '\n'
                        '\n'
                        '# Python API verbs (methods written as free functions)\n'
                        'def LoggerProvider_get_logger(name, version=None, schema_url=None, attributes=None): ...  # '
                        '-> his verb: other  # [6]\n'
                        'def Logger_emit(*, timestamp=None, observed_timestamp=None, context=None, '
                        'severity_number=None, severity_text=None, body=None, attributes=None, event_name=None, '
                        'exception=None): ...  # -> his verb: log  # [6]\n'
                        'def Tracer_start_as_current_span(name, context=None, kind=None, attributes=None, links=None, '
                        'start_time=None): ...  # -> his verb: record  # [6]\n'
                        'def Span_add_link(context, attributes=None): ...  # -> his verb: log  # [6]\n'
                        'def Span_add_event(name, attributes=None, timestamp=None): ...  # DEPRECATED API (2026) -> '
                        'use Logger_emit(event_name=...)  # -> his verb: log  # [4]\n'
                        'def Meter_create_counter(name, unit="", description=""): ...  # -> his verb: other  # [6]\n'
                        'def Counter_add(amount, attributes=None, context=None): ...  # -> his verb: log  # [6]\n'
                        'def Histogram_record(amount, attributes=None, context=None): ...  # -> his verb: log  # [6]\n'
                        'def BatchLogRecordProcessor(exporter, schedule_delay_millis=None, '
                        'max_export_batch_size=None): ...  # -> his verb: upload  # [6]\n'
                        'def PeriodicExportingMetricReader(exporter, export_interval_millis=None): ...  # -> his verb: '
                        'upload  # [6]\n'
                        '# Collector YAML: service.pipelines.<traces|metrics|logs>: {receivers, processors, '
                        'exporters}\n'
                        'def collector_pipeline(receivers, processors, exporters): ...  # -> his verb: upload  # [7]\n'
                        'def tail_sampling(decision_wait="30s", num_traces=50000, policies=()): ...  # keep/drop whole '
                        'trace after outcome known -> his verb: save  # [5]\n'},
 'prometheus': {'slug': 'prometheus',
                'name': 'Prometheus (+ Grafana Loki note)',
                'url': 'https://prometheus.io',
                'one_line': 'Pull-based metrics TSDB: every metric name + label set is a series of float samples, '
                            'queried with PromQL and alerted on via rules and Alertmanager.',
                'model_shape': 'series = metric name + labels; samples (ms timestamp, float64) + exemplars; '
                               'scrape/remote_write in, PromQL + rules out',
                'status': 'active (Prometheus v3.16.0 2026-11-05; Loki v3.7.11 2026-11-27; prometheus_client 0.26.0)',
                'licence': 'Apache-2.0 (Prometheus, client_python); Loki AGPL-3.0',
                'open_source': 'yes',
                'copyable_whole': 'yes',
                'copyable_note': 'Client -> scrape -> TSDB -> PromQL -> Alertmanager -> Grafana all self-hostable; '
                                 'numbers only, no blobs or 3D.',
                'cohesion': {'score': 5,
                             'note': 'Metric name + labels + sample is the only noun from client exposition to TSDB to '
                                     'PromQL to alert labels; Loki reuses the same label selectors for logs.'},
                'maturity': {'score': 5,
                             'note': 'Since 2012, CNCF graduated 2018, de facto metrics standard; v3 since Nov 2024.'},
                'family_guess': 'labelled time-series (metrics TSDB)',
                'types': [{'name': 'Series (metric name + label set)',
                           'role': 'identity; every unique label combination is a new series',
                           'src': [1]},
                          {'name': 'Sample',
                           'role': '(timestamp ms, float64 value) on a series; client Sample(name, labels, value, '
                                   'timestamp, exemplar)',
                           'src': [1, 2]},
                          {'name': 'Exemplar',
                           'role': 'labels (e.g. trace_id) + value + timestamp attached to a sample',
                           'src': [2]},
                          {'name': 'Metric (family)',
                           'role': 'name, documentation, type counter|gauge|histogram|summary|info|stateset, unit, '
                                   'samples',
                           'src': [2]},
                          {'name': 'RecordingRule',
                           'role': 'record: new series name, expr: PromQL, evaluated periodically',
                           'src': [4]},
                          {'name': 'AlertingRule', 'role': 'alert, expr, for, labels, annotations', 'src': [5]},
                          {'name': 'Alert',
                           'role': 'labelled firing alert sent to Alertmanager for grouping, inhibition, silences, '
                                   'routing',
                           'src': [6]}],
                'functions': [{'vendor': 'Counter(name, documentation, labelnames, namespace, subsystem, unit, '
                                         'registry)',
                               'his_verb': 'other',
                               'src': [2]},
                              {'vendor': 'Counter.inc(amount, exemplar)', 'his_verb': 'log', 'src': [2]},
                              {'vendor': 'Gauge.set(value)', 'his_verb': 'log', 'src': [2]},
                              {'vendor': 'Histogram.observe(amount, exemplar)', 'his_verb': 'log', 'src': [2]},
                              {'vendor': '.labels(*labelvalues, **labelkwargs)', 'his_verb': 'other', 'src': [2]},
                              {'vendor': 'start_http_server(port, addr, registry)', 'his_verb': 'upload', 'src': [2]},
                              {'vendor': 'push_to_gateway(gateway, job, registry, grouping_key)',
                               'his_verb': 'upload',
                               'src': [2]},
                              {'vendor': 'scrape_configs (job_name, targets, scrape_interval)',
                               'his_verb': 'record',
                               'src': [1]},
                              {'vendor': 'remote_write (url, queue_config)', 'his_verb': 'upload', 'src': [7]},
                              {'vendor': 'PromQL /api/v1/query, /api/v1/query_range', 'his_verb': 'find', 'src': [3]}],
                'concepts': {'recording': 'none; continuous series. A recording rule is a precomputed series, not a '
                                          'recording [4]',
                             'episode': 'none; a label (e.g. run) or a time range [1]',
                             'chunk': 'TSDB head + 2h blocks of compressed sample chunks (internal, not user-facing) '
                                      '[1]',
                             'clip': 'a range vector selector [5m] or query_range start/end/step; no stored annotation '
                                     'type (Grafana annotations live outside) [3]',
                             'timeline': 'one wall clock for all series from all targets; label selectors slice it '
                                         '[1]'},
                'diagram': {'nodes': [{'id': 'cli', 'label': 'prometheus_client /metrics', 'kind': 'edge'},
                                      {'id': 'prom', 'label': 'Prometheus scrape + TSDB', 'kind': 'store'},
                                      {'id': 'rules', 'label': 'Rules (recording/alerting)', 'kind': 'process'},
                                      {'id': 'am', 'label': 'Alertmanager', 'kind': 'process'},
                                      {'id': 'graf', 'label': 'Grafana', 'kind': 'viewer'}],
                            'edges': [{'from': 'cli',
                                       'to': 'prom',
                                       'label': 'start_http_server -> scrape (or push_to_gateway / remote_write)'},
                                      {'from': 'prom', 'to': 'rules', 'label': 'PromQL expr'},
                                      {'from': 'rules', 'to': 'am', 'label': 'firing alerts'},
                                      {'from': 'prom', 'to': 'graf', 'label': '/api/v1/query_range'}]},
                'features': {'typed_schemas': {'v': 'partial',
                                               'note': 'metric types + HELP/UNIT only; values are float64',
                                               'src': [2]},
                             'multi_timelines': {'v': 'no', 'note': 'one timestamp per sample', 'src': [1]},
                             'python_sdk': {'v': 'yes', 'note': 'prometheus_client', 'src': [2]},
                             'events_spans': {'v': 'no',
                                              'note': 'no event/span type; Grafana annotations are external',
                                              'src': [1]},
                             'run_metadata': {'v': 'partial',
                                              'note': 'target labels (job, instance) + info metrics',
                                              'src': [1, 2]},
                             'attachments': {'v': 'no', 'note': 'none', 'src': [1]},
                             'ring_buffer': {'v': 'no', 'note': 'TSDB retention only', 'src': [1]},
                             'event_capture': {'v': 'no', 'note': 'no capture windows', 'src': [1]},
                             'trigger_language': {'v': 'yes',
                                                  'note': 'alerting rules are PromQL expressions with for:',
                                                  'src': [5]},
                             'per_stream_rate': {'v': 'partial', 'note': 'per-job scrape_interval', 'src': [1]},
                             'upload_on_demand': {'v': 'no', 'note': 'pull is continuous', 'src': [1]},
                             'retention': {'v': 'yes', 'note': '--storage.tsdb.retention.time/size', 'src': [1]},
                             'chunked_index': {'v': 'yes', 'note': 'TSDB blocks with inverted label index', 'src': [1]},
                             'open_format': {'v': 'yes',
                                             'note': 'exposition/OpenMetrics + remote_write spec documented',
                                             'src': [7]},
                             'device_timeline': {'v': 'no', 'note': 'none built in; up{} series as proxy', 'src': [1]},
                             'signal_stats': {'v': 'yes',
                                              'note': 'recording rules precompute aggregates; histograms aggregate at '
                                                      'source',
                                              'src': [4]},
                             'query_language': {'v': 'yes', 'note': 'PromQL; LogQL for Loki', 'src': [3, 8]},
                             'tag_search': {'v': 'yes', 'note': 'label matchers', 'src': [3]},
                             'cross_session_timeline': {'v': 'yes', 'note': 'one clock for every series', 'src': [1]},
                             'clip_export': {'v': 'no', 'note': 'no export of a range as a file', 'src': [3]},
                             'viewer': {'v': 'partial',
                                        'note': 'basic expression browser; Grafana is the real viewer',
                                        'src': [3]},
                             'layouts_as_data': {'v': 'partial',
                                                 'note': 'Grafana dashboards are JSON (outside Prometheus)',
                                                 'src': [3]},
                             'live_and_history': {'v': 'yes',
                                                  'note': 'same series live and past in Grafana',
                                                  'src': [3]},
                             'multimodal': {'v': 'no', 'note': 'numbers only', 'src': [1]},
                             'playback': {'v': 'no', 'note': 'none', 'src': [1]},
                             'recompute': {'v': 'partial',
                                           'note': 'promtool can backfill recording rules over history',
                                           'src': [4]},
                             'determinism': {'v': 'no', 'note': 'none', 'src': [1]},
                             'derived_layers': {'v': 'yes',
                                                'note': 'recording rules write derived series beside raw',
                                                'src': [4]},
                             'episodes': {'v': 'no', 'note': 'none', 'src': [1]},
                             'edge_agent': {'v': 'partial',
                                            'note': 'exporters/agent mode with remote_write',
                                            'src': [7]},
                             'fleet_registry': {'v': 'partial',
                                                'note': 'service discovery lists targets, not devices',
                                                'src': [1]},
                             'alerts': {'v': 'yes', 'note': 'alerting rules + Alertmanager', 'src': [5, 6]},
                             'self_hostable': {'v': 'yes', 'note': 'single binary', 'src': [1]},
                             'open_source_core': {'v': 'yes', 'note': 'Apache-2.0', 'src': [1]}},
                'sources': [{'n': 1,
                             'title': 'Prometheus — Data model',
                             'url': 'https://prometheus.io/docs/concepts/data_model/'},
                            {'n': 2,
                             'title': 'prometheus_client 0.26.0 (PyPI source: metrics.py, samples.py, exposition.py)',
                             'url': 'https://github.com/prometheus/client_python'},
                            {'n': 3,
                             'title': 'Prometheus — Querying basics (PromQL)',
                             'url': 'https://prometheus.io/docs/prometheus/latest/querying/basics/'},
                            {'n': 4,
                             'title': 'Prometheus — Recording rules',
                             'url': 'https://prometheus.io/docs/prometheus/latest/configuration/recording_rules/'},
                            {'n': 5,
                             'title': 'Prometheus — Alerting rules',
                             'url': 'https://prometheus.io/docs/prometheus/latest/configuration/alerting_rules/'},
                            {'n': 6,
                             'title': 'Prometheus — Alertmanager',
                             'url': 'https://prometheus.io/docs/alerting/latest/alertmanager/'},
                            {'n': 7,
                             'title': 'Prometheus Remote-Write 2.0 spec',
                             'url': 'https://prometheus.io/docs/specs/prw/remote_write_spec_2_0/'},
                            {'n': 8,
                             'title': 'Grafana Loki — labels (indexes a few labels, greps the payload)',
                             'url': 'https://grafana.com/docs/loki/latest/get-started/labels/'}],
                'uncertainties': 'Docs pages [1],[3]-[8] not re-fetched this session; server facts (retention flags, '
                                 'TSDB blocks, promtool backfill, agent mode, native histograms) from prior knowledge. '
                                 'Client names verified in the 0.26.0 wheel. Loki licence AGPL-3.0 from prior '
                                 'knowledge. Version dates from GitHub releases API.',
                'short': 'Prometheus',
                'pseudocode': '"""Prometheus (server 3.x + prometheus_client 0.26) — with Grafana Loki noted in the '
                              'JSON.\n'
                              '\n'
                              'Model shape: series = metric name + label set; each series is a list of samples\n'
                              '(float64 value, ms timestamp) with optional exemplars; pulled by scrape (or pushed via\n'
                              'remote_write / Pushgateway); PromQL over series; recording + alerting rules; '
                              'Alertmanager routes.\n'
                              '\n'
                              'Sources:\n'
                              '[1] https://prometheus.io/docs/concepts/data_model/\n'
                              '[2] prometheus_client 0.26.0 wheel (PyPI): metrics.py, samples.py, exposition.py, '
                              'metrics_core.py\n'
                              '[3] https://prometheus.io/docs/prometheus/latest/querying/basics/\n'
                              '[4] https://prometheus.io/docs/prometheus/latest/configuration/recording_rules/\n'
                              '[5] https://prometheus.io/docs/prometheus/latest/configuration/alerting_rules/\n'
                              '[6] https://prometheus.io/docs/alerting/latest/alertmanager/\n'
                              '[7] https://prometheus.io/docs/specs/prw/remote_write_spec_2_0/\n'
                              '[8] https://grafana.com/docs/loki/latest/get-started/labels/\n'
                              '"""\n'
                              'from dataclasses import dataclass\n'
                              'from typing import Optional, Dict, List\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class Exemplar:  # one traced observation attached to a sample [2]\n'
                              '    labels: Dict[str, str]           # e.g. {"trace_id": "..."}\n'
                              '    value: float\n'
                              '    timestamp: Optional[float] = None\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class Sample:  # [1][2]\n'
                              '    name: str                        # metric name (+ _total/_bucket/_sum suffix)\n'
                              '    labels: Dict[str, str]\n'
                              '    value: float                     # float64\n'
                              '    timestamp: Optional[float] = None  # ms in TSDB; seconds in the client\n'
                              '    exemplar: Optional[Exemplar] = None\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class Metric:  # a metric family: name + type + its samples [2]\n'
                              '    name: str\n'
                              '    documentation: str\n'
                              '    type: str                        # counter | gauge | histogram | summary | info | '
                              'stateset\n'
                              '    unit: str\n'
                              '    samples: List[Sample]\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class RecordingRule:  # precompute an expression into a new series [4]\n'
                              '    record: str\n'
                              '    expr: str\n'
                              '    labels: Dict[str, str]\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class AlertingRule:  # [5]\n'
                              '    alert: str\n'
                              '    expr: str\n'
                              '    for_: str                        # YAML key `for`: pending duration\n'
                              '    labels: Dict[str, str]\n'
                              '    annotations: Dict[str, str]\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class Alert:  # what Alertmanager receives, groups, inhibits, silences, routes [6]\n'
                              '    labels: Dict[str, str]\n'
                              '    annotations: Dict[str, str]\n'
                              '    startsAt: str\n'
                              '    endsAt: str\n'
                              '    generatorURL: str\n'
                              '\n'
                              '\n'
                              '# prometheus_client verbs (methods as free functions)\n'
                              'def Counter(name, documentation, labelnames=(), namespace="", subsystem="", unit="", '
                              'registry=None): ...  # -> his verb: other  # [2]\n'
                              'def Counter_inc(amount=1, exemplar=None): ...  # -> his verb: log  # [2]\n'
                              'def Gauge_set(value): ...  # -> his verb: log  # [2]\n'
                              'def Histogram_observe(amount, exemplar=None): ...  # -> his verb: log  # [2]\n'
                              'def MetricWrapperBase_labels(*labelvalues, **labelkwargs): ...  # pick a child series '
                              '-> his verb: other  # [2]\n'
                              'def start_http_server(port, addr="0.0.0.0", registry=None): ...  # expose /metrics for '
                              'scrape -> his verb: upload (pull)  # [2]\n'
                              'def push_to_gateway(gateway, job, registry, grouping_key=None, timeout=30): ...  # -> '
                              'his verb: upload  # [2]\n'
                              '# server side\n'
                              'def scrape(job_name, targets, scrape_interval): ...  # prometheus.yml scrape_configs -> '
                              'his verb: record  # [1]\n'
                              'def remote_write(url, queue_config=None, write_relabel_configs=None): ...  # -> his '
                              'verb: upload  # [7]\n'
                              'def promql_query(query, time=None): ...  # GET /api/v1/query; query_range for a span -> '
                              'his verb: find  # [3]\n'},
 'reductstore': {'slug': 'reductstore',
                 'name': 'ReductStore (server + reduct-py)',
                 'url': 'https://www.reduct.store',
                 'one_line': 'A time-series blob store: timestamped binary records with labels in buckets/entries, '
                             'with FIFO quotas, label queries and edge-to-cloud replication.',
                 'model_shape': 'Bucket (quota) -> Entry (named stream) -> Record (timestamp_us, labels, content_type, '
                                'blob); JSON `when` query language; replication + lifecycle tasks',
                 'status': 'active (server v1.21.8, 2026-11-23; reduct-py 1.21.0)',
                 'licence': 'Core server Apache-2.0 since v1.19, 2026-04-08 (was BUSL-1.1 from 1.6); Pro edition '
                            'commercial; reduct-py MIT',
                 'open_source': 'partial',
                 'copyable_whole': 'partial',
                 'copyable_note': 'Store, client, replication and web console run self-hosted; no recorder/agent, no '
                                  'robotics viewer (you add MCAP slicing and Foxglove/your viewer); some '
                                  'formats/extensions are Pro.',
                 'cohesion': {'score': 4,
                              'note': 'Bucket/Entry/Record/labels/when is the one vocabulary from write to query to '
                                      'replication to lifecycle; it stops at the blob (content is opaque, e.g. MCAP).'},
                 'maturity': {'score': 3,
                              'note': 'Since ~2021, small vendor, steady releases; niche adoption in IIoT/robotics '
                                      '(INSAION).'},
                 'family_guess': 'time-series blob store',
                 'types': [{'name': 'Bucket / BucketSettings',
                            'role': 'container with quota_type NONE|FIFO|HARD, quota_size, max_block_size, '
                                    'max_block_records',
                            'src': [1]},
                           {'name': 'Entry (EntryInfo)',
                            'role': 'a named stream of records inside a bucket; block_count, record_count, '
                                    'oldest/latest',
                            'src': [1]},
                           {'name': 'Record',
                            'role': 'one blob: timestamp (us), labels, content_type, size',
                            'src': [1]},
                           {'name': 'ReplicationSettings',
                            'role': 'push task src_bucket -> dst_host/dst_bucket filtered by entries + when',
                            'src': [1]},
                           {'name': 'LifecycleSettings',
                            'role': 'retention/processing policy: older_than, entries, when, type DELETE',
                            'src': [1]},
                           {'name': 'QueryEntry',
                            'role': 'query request: entries, start, stop, when, continuous, only_metadata, ext',
                            'src': [1]}],
                 'functions': [{'vendor': 'Client.create_bucket(name, settings, exist_ok)',
                                'his_verb': 'other',
                                'src': [1]},
                               {'vendor': 'Bucket.write(entry_name, data, timestamp, labels=, content_type=)',
                                'his_verb': 'write',
                                'src': [1]},
                               {'vendor': 'Bucket.write_batch(entry_name, batch)', 'his_verb': 'write', 'src': [1]},
                               {'vendor': 'Bucket.read(entry_name, timestamp, head)', 'his_verb': 'load', 'src': [1]},
                               {'vendor': 'Bucket.query(entries, start, stop, ttl, when)',
                                'his_verb': 'find',
                                'src': [1, 3]},
                               {'vendor': 'Bucket.subscribe(entries, start, poll_interval, when)',
                                'his_verb': 'view',
                                'src': [1]},
                               {'vendor': 'Bucket.update(entry_name, timestamp, labels)',
                                'his_verb': 'write',
                                'src': [1]},
                               {'vendor': 'Bucket.create_query_link(entries, start, stop, when)',
                                'his_verb': 'download',
                                'src': [1]},
                               {'vendor': 'Bucket.write_attachments(entry_name, attachments)',
                                'his_verb': 'save',
                                'src': [1]},
                               {'vendor': 'Client.create_replication(replication_name, settings)',
                                'his_verb': 'upload',
                                'src': [1]},
                               {'vendor': 'Client.create_lifecycle(lifecycle_name, settings)',
                                'his_verb': 'other',
                                'src': [1]}],
                 'concepts': {'recording': 'none native; users label records (INSAION uses label recorder_uuid per '
                                           'recording session) [7]',
                              'episode': 'none native; a label convention [3]',
                              'chunk': 'Record = one blob (INSAION: one zstd MCAP slice per record, keyed by slice '
                                       'start ns); storage blocks (max_block_size/records) underneath [1][7]',
                              'clip': 'a time-range query (start/stop) plus #ctx_before/#ctx_after windows around '
                                      'matching records; create_query_link shares it [1][5]',
                              'timeline': 'per-entry time index in one bucket; query spans many entries (wildcards) on '
                                          'one clock; no cross-device timeline UI [1]'},
                 'diagram': {'nodes': [{'id': 'app',
                                        'label': 'Recorder/agent (yours, e.g. INSAION MCAP slicer)',
                                        'kind': 'edge'},
                                       {'id': 'edge', 'label': 'Edge ReductStore bucket (FIFO quota)', 'kind': 'store'},
                                       {'id': 'cloud', 'label': 'Cloud ReductStore bucket', 'kind': 'cloud'},
                                       {'id': 'q', 'label': 'Query / web console', 'kind': 'process'},
                                       {'id': 'view', 'label': 'Viewer (external, e.g. Foxglove)', 'kind': 'viewer'}],
                             'edges': [{'from': 'app', 'to': 'edge', 'label': 'Bucket.write(labels=)'},
                                       {'from': 'edge', 'to': 'cloud', 'label': 'create_replication(when=)'},
                                       {'from': 'cloud', 'to': 'q', 'label': 'Bucket.query(when=)'},
                                       {'from': 'q', 'to': 'view', 'label': 'create_query_link / read'}]},
                 'features': {'typed_schemas': {'v': 'no',
                                                'note': 'records are opaque blobs with content_type',
                                                'src': [1]},
                              'multi_timelines': {'v': 'no', 'note': 'one timestamp per record', 'src': [1]},
                              'python_sdk': {'v': 'yes', 'note': 'reduct-py async client', 'src': [1]},
                              'events_spans': {'v': 'no', 'note': 'no span type; labels only', 'src': [1]},
                              'run_metadata': {'v': 'partial',
                                               'note': 'labels per record, attachments per entry',
                                               'src': [1]},
                              'attachments': {'v': 'yes',
                                              'note': 'Bucket.write_attachments JSON docs per entry',
                                              'src': [1]},
                              'ring_buffer': {'v': 'yes',
                                              'note': 'quota_type FIFO evicts oldest to stay within quota_size',
                                              'src': [1, 7]},
                              'event_capture': {'v': 'partial',
                                                'note': '#ctx_before/#ctx_after and $gate give pre/post windows at '
                                                        'query/replication time',
                                                'src': [4, 5]},
                              'trigger_language': {'v': 'yes',
                                                   'note': 'JSON when language: &label, $gt, $each_t, $gate',
                                                   'src': [3, 4]},
                              'per_stream_rate': {'v': 'partial',
                                                  'note': '$each_n/$each_t downsample in query/replication',
                                                  'src': [4]},
                              'upload_on_demand': {'v': 'partial',
                                                   'note': 'data stays on edge; replication is continuous with when '
                                                           'filter; on-demand needs your agent (INSAION)',
                                                   'src': [1, 7]},
                              'retention': {'v': 'yes',
                                            'note': 'FIFO quota + lifecycle older_than policies',
                                            'src': [1]},
                              'chunked_index': {'v': 'yes',
                                                'note': 'records stored in blocks, time-indexed per entry',
                                                'src': [1, 2]},
                              'open_format': {'v': 'partial',
                                              'note': 'HTTP API documented; on-disk block format not a published spec',
                                              'src': [2]},
                              'device_timeline': {'v': 'unknown',
                                                  'note': 'web console shows buckets/entries; no coverage timeline '
                                                          'seen',
                                                  'src': [2]},
                              'signal_stats': {'v': 'partial',
                                               'note': 'per-entry record_count, size, oldest/latest only',
                                               'src': [1]},
                              'query_language': {'v': 'yes', 'note': 'conditional query language', 'src': [3]},
                              'tag_search': {'v': 'yes', 'note': 'label conditions', 'src': [3]},
                              'cross_session_timeline': {'v': 'partial',
                                                         'note': 'one clock across entries in a bucket',
                                                         'src': [1]},
                              'clip_export': {'v': 'partial',
                                              'note': 'query link downloads a range; no re-pack into a file',
                                              'src': [1]},
                              'viewer': {'v': 'partial',
                                         'note': 'web console for data browsing, not a robotics viewer',
                                         'src': [2]},
                              'layouts_as_data': {'v': 'no', 'note': 'none', 'src': [2]},
                              'live_and_history': {'v': 'partial',
                                                   'note': 'subscribe tails live records; no unified view',
                                                   'src': [1]},
                              'multimodal': {'v': 'no', 'note': 'stores any blob, renders none', 'src': [2]},
                              'playback': {'v': 'no', 'note': 'no replay into a system', 'src': [2]},
                              'recompute': {'v': 'partial',
                                            'note': 'extensions compute @labels at query time',
                                            'src': [3]},
                              'determinism': {'v': 'no', 'note': 'none', 'src': [2]},
                              'derived_layers': {'v': 'partial',
                                                 'note': 'computed labels via extensions, not stored beside originals',
                                                 'src': [3]},
                              'episodes': {'v': 'no', 'note': 'none', 'src': [1]},
                              'edge_agent': {'v': 'partial',
                                             'note': 'the store itself runs on the edge; no recorder agent',
                                             'src': [2, 7]},
                              'fleet_registry': {'v': 'no', 'note': 'none', 'src': [2]},
                              'alerts': {'v': 'no', 'note': 'none', 'src': [2]},
                              'self_hostable': {'v': 'yes', 'note': 'Docker or binary', 'src': [2]},
                              'open_source_core': {'v': 'yes', 'note': 'Core Apache-2.0 since v1.19', 'src': [6]}},
                 'sources': [{'n': 1,
                              'title': 'reduct-py 1.21.0 (PyPI source: client.py, bucket.py, record.py, msg/)',
                              'url': 'https://github.com/reductstore/reduct-py'},
                             {'n': 2,
                              'title': 'reductstore GitHub README + LICENSE',
                              'url': 'https://github.com/reductstore/reductstore'},
                             {'n': 3,
                              'title': 'ReductStore conditional query reference',
                              'url': 'https://www.reduct.store/docs/conditional-query'},
                             {'n': 4,
                              'title': 'ReductStore aggregation operators',
                              'url': 'https://www.reduct.store/docs/conditional-query/aggregation-operators'},
                             {'n': 5,
                              'title': 'ReductStore querying directives',
                              'url': 'https://www.reduct.store/docs/conditional-query/directives/querying'},
                             {'n': 6,
                              'title': 'ReductStore Core adopts Apache 2.0',
                              'url': 'https://dev.to/reductstore/reductstore-core-adopts-apache-20-license-2lec'},
                             {'n': 7,
                              'title': 'INSAION — ReductStore edge recording',
                              'url': 'https://www.insaion.com/blog/reductstore-edge-recording/'}],
                 'uncertainties': "Core vs Pro feature split not listed on the licence post (Pro covers 'robotics and "
                                  "IIoT data formats' — likely ROS/MCAP extensions, unverified). Web console "
                                  'capabilities not inspected. Apache switch confirmed by v1.19.0 release 2026-04-08 '
                                  '(announcement Mar 17). INSAION uses its own upload jobs to S3, not ReductStore '
                                  'replication.',
                 'short': 'ReductStore',
                 'pseudocode': '"""ReductStore (server 1.21 + reduct-py 1.21 client).\n'
                               '\n'
                               'Model shape: Bucket (quota + block settings) -> Entry (a named stream) -> Record '
                               '(timestamp_us,\n'
                               'labels, content_type, opaque blob); time-range + label queries in a JSON `when` '
                               'language;\n'
                               'replication tasks push filtered records bucket -> remote bucket; lifecycles age data '
                               'out.\n'
                               '\n'
                               'Sources:\n'
                               '[1] reduct-py 1.21.0 wheel (PyPI), reduct/client.py, bucket.py, record.py, msg/*.py, '
                               'read as source\n'
                               '[2] https://github.com/reductstore/reductstore (README, LICENSE Apache-2.0, v1.21.8 '
                               '2026-11-23)\n'
                               '[3] https://www.reduct.store/docs/conditional-query\n'
                               '[4] https://www.reduct.store/docs/conditional-query/aggregation-operators\n'
                               '[5] https://www.reduct.store/docs/conditional-query/directives/querying\n'
                               '[6] https://dev.to/reductstore/reductstore-core-adopts-apache-20-license-2lec\n'
                               '[7] https://www.insaion.com/blog/reductstore-edge-recording/\n'
                               '"""\n'
                               'from dataclasses import dataclass\n'
                               'from typing import Optional, List, Dict\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class BucketSettings:  # [1]\n'
                               '    max_block_size: Optional[int]\n'
                               '    max_block_records: Optional[int]\n'
                               '    quota_type: Optional[str]        # QuotaType: NONE | FIFO (evict oldest) | HARD '
                               '(refuse writes)\n'
                               '    quota_size: Optional[int]        # bytes\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class BucketInfo:  # [1]\n'
                               '    name: str\n'
                               '    entry_count: int\n'
                               '    size: int\n'
                               '    oldest_record: int\n'
                               '    latest_record: int\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class EntryInfo:  # one named stream inside a bucket [1]\n'
                               '    name: str\n'
                               '    size: int\n'
                               '    block_count: int\n'
                               '    record_count: int\n'
                               '    oldest_record: int\n'
                               '    latest_record: int\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class Record:  # one timestamped blob [1]\n'
                               '    timestamp: int                   # UNIX microseconds\n'
                               '    entry: Optional[str]\n'
                               '    size: int\n'
                               '    content_type: str\n'
                               '    labels: Dict[str, str]\n'
                               '    last: bool\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class ReplicationSettings:  # edge -> cloud push task [1]\n'
                               '    src_bucket: str\n'
                               '    dst_bucket: str\n'
                               '    dst_host: str\n'
                               '    dst_token: Optional[str]\n'
                               '    entries: List[str]\n'
                               '    when: Optional[dict]             # same conditional-query language as query()\n'
                               '    mode: str                        # ReplicationMode enabled|paused|disabled\n'
                               '    compression: str\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class LifecycleSettings:  # retention / processing policy [1]\n'
                               '    type: str                        # LifecycleType, default DELETE\n'
                               '    bucket: str\n'
                               '    entries: List[str]\n'
                               '    older_than: str\n'
                               '    when: Optional[dict]\n'
                               '\n'
                               '\n'
                               '# Client / Bucket methods as free functions (all async in reduct-py)\n'
                               'def Client_create_bucket(name, settings=None, exist_ok=False): ...  # -> his verb: '
                               'other  # [1]\n'
                               'def Bucket_write(entry_name, data, timestamp=None, content_length=None, labels=None, '
                               'content_type=None): ...  # -> his verb: write  # [1]\n'
                               'def Bucket_write_batch(entry_name, batch): ...  # -> his verb: write  # [1]\n'
                               'def Bucket_read(entry_name, timestamp=None, head=False): ...  # -> his verb: load  # '
                               '[1]\n'
                               'def Bucket_query(entries, start=None, stop=None, ttl=None, when=None): ...  # when: '
                               '{"&label": {"$gt": 10}, "$each_t": "5s", "#ctx_before": "10s"} -> his verb: find  # '
                               '[1][3][4][5]\n'
                               'def Bucket_subscribe(entries, start=None, poll_interval=1.0, when=None): ...  # live '
                               'tail -> his verb: view  # [1]\n'
                               'def Bucket_update(entry_name, timestamp, labels): ...  # relabel a stored record -> '
                               'his verb: write  # [1]\n'
                               'def Bucket_create_query_link(entries, start=None, stop=None, when=None): ...  # '
                               'shareable download URL for a range -> his verb: download  # [1]\n'
                               'def Bucket_write_attachments(entry_name, attachments): ...  # JSON side-docs on an '
                               'entry -> his verb: save  # [1]\n'
                               'def Bucket_remove_query(entries, start=None, stop=None, when=None): ...  # -> his '
                               'verb: other  # [1]\n'
                               'def Client_create_replication(replication_name, settings): ...  # -> his verb: upload  '
                               '# [1]\n'
                               'def Client_create_lifecycle(lifecycle_name, settings): ...  # -> his verb: other '
                               '(retention)  # [1]\n'},
 'rerun': {'slug': 'rerun',
           'name': 'Rerun (SDK + catalog)',
           'url': 'https://rerun.io',
           'one_line': 'Open logging SDK + multimodal viewer for robotics/vision data, with an Arrow-based catalog '
                       '(Rerun DB Local open, Rerun Hub/DB hosted) that stores recordings as dataset segments queried '
                       'through DataFusion.',
           'model_shape': 'entity path x component (archetypes) x many typed timelines, stored as Arrow chunks; '
                          'catalog = dataset -> segment (one per recording_id) -> immutable layers',
           'status': 'active (rerun-sdk 0.45.0 on PyPI, Dec 2026; Hub in private preview)',
           'licence': 'SDK + viewer + local server MIT/Apache-2.0; hosted Rerun Hub / Rerun DB closed, contact-us '
                      'pricing',
           'open_source': 'partial',
           'copyable_whole': 'partial',
           'copyable_note': 'SDK -> .rrd -> viewer -> local `rerun server` catalog all run self-hosted; the hosted '
                            'multi-user catalog (Rerun Hub/DB) and any fleet/edge agent, ring buffer or upload policy '
                            'are not in the open stack.',
           'cohesion': {'score': 4,
                        'note': 'Entity/component/timeline/chunk run SDK -> .rrd -> viewer -> catalog; catalog '
                                'switches to dataset/segment/layer and DataFusion tables.'},
           'maturity': {'score': 3,
                        'note': 'Widely adopted in robotics/ML since 2023; pre-1.0, .rrd migrate-not-break only since '
                                '0.23; catalog API young.'},
           'family_guess': 'entity-component-timeline (ECS log) + dataset/segment/layer catalog',
           'types': [{'name': 'RecordingStream',
                      'role': 'a live recording handle: application_id + recording_id, sinks attached',
                      'src': [6]},
                     {'name': 'RecordingInfo',
                      'role': 'archetype of recording properties (name, start_time)',
                      'src': [6]},
                     {'name': 'Chunk',
                      'role': 'Arrow batch of rows for one entity path, with index (timeline) columns + component '
                              'columns; static or temporal',
                      'src': [3, 6]},
                     {'name': 'Blueprint',
                      'role': 'viewer layout (containers, views) as ECS data, sent from code or saved as .rbl',
                      'src': [4, 6]},
                     {'name': 'DatasetEntry',
                      'role': 'catalog entry holding segments; schema-on-read union of segments',
                      'src': [5, 6]},
                     {'name': 'Segment',
                      'role': 'one registered recording (episode) in a dataset, id = recording_id by default',
                      'src': [5, 6]},
                     {'name': 'LayerInfo',
                      'role': "an immutable layer of a segment (default 'base'); more layers append to the segment",
                      'src': [5, 6]},
                     {'name': 'TimelineInfo',
                      'role': 'one timeline aggregated across segments: kind (sequence|duration|timestamp), min, max',
                      'src': [6]}],
           'functions': [{'vendor': 'rr.init(application_id, *, recording_id, spawn, default_blueprint)',
                          'his_verb': 'record',
                          'src': [6]},
                         {'vendor': 'rr.set_time(timeline, *, sequence|duration|timestamp)',
                          'his_verb': 'log',
                          'src': [2, 6]},
                         {'vendor': 'rr.log(entity_path, entity, *extra, static=False)',
                          'his_verb': 'log',
                          'src': [1, 6]},
                         {'vendor': 'rr.send_columns(entity_path, indexes, columns)', 'his_verb': 'log', 'src': [6]},
                         {'vendor': 'rr.save(path, default_blueprint, recording)', 'his_verb': 'save', 'src': [6]},
                         {'vendor': 'rr.connect_grpc(url) / rr.spawn(port=9876)', 'his_verb': 'view', 'src': [6]},
                         {'vendor': 'rr.send_blueprint(blueprint, make_active, make_default)',
                          'his_verb': 'view',
                          'src': [4, 6]},
                         {'vendor': 'rr.log_file_from_path(file_path, entity_path_prefix)',
                          'his_verb': 'load',
                          'src': [6, 7]},
                         {'vendor': 'CatalogClient(url).create_dataset(name)', 'his_verb': 'write', 'src': [5, 6]},
                         {'vendor': "DatasetEntry.register(recording_uri, layer_name='base', segment_id, on_duplicate)",
                          'his_verb': 'upload',
                          'src': [5, 6]},
                         {'vendor': 'DatasetEntry.filter_segments(segment_ids) / filter_contents(exprs)',
                          'his_verb': 'find',
                          'src': [6]},
                         {'vendor': 'DatasetEntry.reader(index, fill_latest_at, using_index_values) -> DataFusion '
                                    'DataFrame',
                          'his_verb': 'find',
                          'src': [6]},
                         {'vendor': 'Segment.delete_layer(name)', 'his_verb': 'other', 'src': [5, 6]},
                         {'vendor': 'LazyChunkStream.write_rrd(path, application_id, recording_id)',
                          'his_verb': 'save',
                          'src': [6]}],
           'concepts': {'recording': 'A RecordingStream identified by application_id + recording_id; rr.init starts '
                                     'it, the .rrd file (rr.save) or the gRPC stream carries it; no explicit stop verb '
                                     'beyond disconnect/flush [6]',
                        'episode': "Catalog 'segment' = one registered recording; docs call segments the episodes of a "
                                   'dataset [5]',
                        'chunk': 'Arrow Chunk: rows of one entity path, all timelines as index columns, compacted in '
                                 'the ChunkStore [3][6]',
                        'clip': 'No first-class span type; a time range is a reader/query filter on an index column '
                                '(DatasetEntry.reader + filter) or a LazyChunkStream filter written to a new .rrd [6]',
                        'timeline': 'Many named timelines per row (sequence/duration/timestamp); in the catalog '
                                    'TimelineInfo aggregates one timeline across all segments of a dataset, so one '
                                    'timeline spans many recordings [2][6]'},
           'diagram': {'nodes': [{'id': 'sdk', 'label': 'SDK RecordingStream', 'kind': 'edge'},
                                 {'id': 'rrd', 'label': '.rrd file (Arrow chunks)', 'kind': 'store'},
                                 {'id': 'catalog', 'label': 'Catalog dataset -> segments -> layers', 'kind': 'store'},
                                 {'id': 'query', 'label': 'DataFusion reader', 'kind': 'process'},
                                 {'id': 'viewer', 'label': 'Rerun Viewer + blueprint', 'kind': 'viewer'}],
                       'edges': [{'from': 'sdk', 'to': 'rrd', 'label': 'rr.log / rr.save'},
                                 {'from': 'sdk', 'to': 'viewer', 'label': 'rr.spawn / rr.connect_grpc'},
                                 {'from': 'rrd', 'to': 'catalog', 'label': 'DatasetEntry.register'},
                                 {'from': 'catalog', 'to': 'query', 'label': 'filter_segments / reader'},
                                 {'from': 'catalog', 'to': 'viewer', 'label': 'segment url'}]},
           'features': {'typed_schemas': {'v': 'yes',
                                          'note': 'Archetypes/components are typed Arrow; custom components allowed',
                                          'src': [1, 6]},
                        'multi_timelines': {'v': 'yes',
                                            'note': 'Any number of sequence/duration/timestamp timelines per row',
                                            'src': [2]},
                        'python_sdk': {'v': 'yes', 'note': 'rerun-sdk on PyPI', 'src': [6]},
                        'events_spans': {'v': 'no',
                                         'note': 'No typed time-span/annotation noun; TextLog is a point log',
                                         'src': [6]},
                        'run_metadata': {'v': 'partial',
                                         'note': 'RecordingInfo name/start_time + send_property; no device/fleet '
                                                 'header',
                                         'src': [6]},
                        'attachments': {'v': 'partial',
                                        'note': 'Catalog assets (URDF etc.) per dataset, static data in recording',
                                        'src': [5]},
                        'ring_buffer': {'v': 'partial',
                                        'note': 'Viewer memory_limit drops oldest data; no on-disk flight-recorder '
                                                'ring',
                                        'src': [6]},
                        'event_capture': {'v': 'no', 'note': 'No trigger/pre-post window capture', 'src': [6]},
                        'trigger_language': {'v': 'no', 'note': 'None found', 'src': [6]},
                        'per_stream_rate': {'v': 'no', 'note': 'No per-entity rate control in SDK', 'src': [6]},
                        'upload_on_demand': {'v': 'no',
                                             'note': 'register() pulls from object storage; no edge agent',
                                             'src': [5]},
                        'retention': {'v': 'unknown', 'note': 'No TTL policy seen in open catalog API', 'src': [6]},
                        'chunked_index': {'v': 'yes',
                                          'note': 'Arrow chunks + ChunkIndexingPolicy on datasets',
                                          'src': [3, 6]},
                        'open_format': {'v': 'partial',
                                        'note': '.rrd open-source but Rerun-only, stable since 0.23',
                                        'src': [9]},
                        'device_timeline': {'v': 'no', 'note': 'No device or coverage view', 'src': [5]},
                        'signal_stats': {'v': 'partial',
                                         'note': 'Dataset info/index ranges per segment; no per-signal stats',
                                         'src': [6]},
                        'query_language': {'v': 'yes',
                                           'note': 'DataFusion DataFrame/SQL over the catalog',
                                           'src': [6, 8]},
                        'tag_search': {'v': 'partial',
                                       'note': 'Join segment_table with metadata tables, filter in DataFusion',
                                       'src': [6]},
                        'cross_session_timeline': {'v': 'partial',
                                                   'note': 'TimelineInfo aggregates across segments; viewer shows one '
                                                           'recording at a time',
                                                   'src': [6]},
                        'clip_export': {'v': 'yes', 'note': 'Filter a chunk stream then write_rrd', 'src': [6]},
                        'viewer': {'v': 'yes', 'note': 'Native + web viewer', 'src': [4]},
                        'layouts_as_data': {'v': 'yes',
                                            'note': 'Blueprints are ECS data from code, .rbl files',
                                            'src': [4]},
                        'live_and_history': {'v': 'yes',
                                             'note': 'Live stream and recorded data share one time panel',
                                             'src': [2]},
                        'multimodal': {'v': 'yes', 'note': '3D, images, video, plots, text in one viewer', 'src': [1]},
                        'playback': {'v': 'partial',
                                     'note': 'Viewer time scrubbing only; no publish back into a robot system',
                                     'src': [4]},
                        'recompute': {'v': 'partial',
                                      'note': 'Read chunks, recompute, register as new layer (user code)',
                                      'src': [5, 6]},
                        'determinism': {'v': 'no',
                                        'note': 'No sim clock or ordering guarantees for replay',
                                        'src': [6]},
                        'derived_layers': {'v': 'yes',
                                           'note': "Segments hold immutable named layers beside 'base'; DeriveLens",
                                           'src': [5, 6]},
                        'episodes': {'v': 'yes', 'note': "Segments are a dataset's episodes", 'src': [5]},
                        'edge_agent': {'v': 'no', 'note': 'None', 'src': [6]},
                        'fleet_registry': {'v': 'no', 'note': 'None', 'src': [6]},
                        'alerts': {'v': 'no', 'note': 'None', 'src': [6]},
                        'self_hostable': {'v': 'yes', 'note': 'rerun server local catalog; Hub hosted', 'src': [6, 8]},
                        'open_source_core': {'v': 'yes',
                                             'note': 'SDK, viewer, local server MIT/Apache-2.0',
                                             'src': [6]}},
           'sources': [{'n': 1,
                        'title': 'Rerun — entities and components',
                        'url': 'https://rerun.io/docs/concepts/entity-component'},
                       {'n': 2, 'title': 'Rerun — timelines', 'url': 'https://rerun.io/docs/concepts/timelines'},
                       {'n': 3, 'title': 'Rerun — chunks', 'url': 'https://rerun.io/docs/concepts/chunks'},
                       {'n': 4, 'title': 'Rerun — blueprints', 'url': 'https://rerun.io/docs/concepts/blueprint'},
                       {'n': 5,
                        'title': 'Rerun — catalog object model',
                        'url': 'https://rerun.com/docs/concepts/query-and-transform/catalog-object-model'},
                       {'n': 6,
                        'title': 'rerun-sdk 0.45.0 Python source (rerun_py/rerun_sdk/rerun)',
                        'url': 'https://github.com/rerun-io/rerun/tree/main/rerun_py/rerun_sdk/rerun'},
                       {'n': 7, 'title': 'Rerun — MCAP reference', 'url': 'https://rerun.io/docs/reference/mcap'},
                       {'n': 8,
                        'title': 'Rerun — get data out (local server, DataFusion)',
                        'url': 'https://rerun.io/docs/howto/get-data-out'},
                       {'n': 9, 'title': 'Rerun 0.23 release', 'url': 'https://rerun.io/blog/release-0.23'}],
           'uncertainties': 'Names verified in the 0.45.0 wheel source; docs pages 1-4, 7-9 not re-fetched today '
                            '(cited via the vault note). Hub vs Rerun DB Local differences, retention and ring-buffer '
                            "behaviour in the hosted catalog not verified. 'partial' on run_metadata/attachments is a "
                            'judgement.',
           'short': 'Rerun',
           'pseudocode': '"""Rerun (SDK + catalog) — domain model.\n'
                         '\n'
                         'Shape: entity path x component (grouped as archetypes) x many timelines, stored as Arrow\n'
                         'Chunks; a recording = RecordingStream with a recording_id; the catalog stores recordings as\n'
                         'segments (one per recording_id) made of immutable layers inside datasets.\n'
                         '\n'
                         'Sources (names read from rerun-sdk 0.45.0 wheel source, PyPI, 2026-12-07):\n'
                         '[1] https://rerun.io/docs/concepts/entity-component\n'
                         '[2] https://rerun.io/docs/concepts/timelines\n'
                         '[3] https://rerun.io/docs/concepts/chunks\n'
                         '[4] https://rerun.io/docs/concepts/blueprint\n'
                         '[5] https://rerun.com/docs/concepts/query-and-transform/catalog-object-model\n'
                         '[6] https://github.com/rerun-io/rerun/tree/main/rerun_py/rerun_sdk/rerun  (rerun-sdk '
                         '0.45.0)\n'
                         '[7] https://rerun.io/docs/reference/mcap\n'
                         '"""\n'
                         'from dataclasses import dataclass\n'
                         'from typing import Optional\n'
                         '@dataclass(frozen=True)\n'
                         'class RecordingStream:  # [6] recording_stream.py\n'
                         '    application_id: str\n'
                         '    recording_id: Optional[str]\n'
                         '    make_default: bool\n'
                         '    send_properties: bool\n'
                         '@dataclass(frozen=True)\n'
                         'class RecordingInfo:  # archetype rerun.archetypes.RecordingInfo [6]\n'
                         '    name: Optional[str]\n'
                         '    start_time: Optional[int]\n'
                         '@dataclass(frozen=True)\n'
                         'class Chunk:  # [3][6] chunk/_chunk.py — Arrow batch for one entity, many timelines\n'
                         '    id: str\n'
                         '    entity_path: str\n'
                         '    num_rows: int\n'
                         '    num_columns: int\n'
                         '    is_static: bool\n'
                         '@dataclass(frozen=True)\n'
                         'class Blueprint:  # [4][6] blueprint/api.py — layout as data\n'
                         '    parts: tuple  # ContainerLike / ViewLike / panels\n'
                         '    auto_layout: Optional[bool]\n'
                         '    auto_views: Optional[bool]\n'
                         '    collapse_panels: bool\n'
                         '@dataclass(frozen=True)\n'
                         'class DatasetEntry:  # [5][6] catalog/_entry.py\n'
                         '    id: str\n'
                         '    name: str\n'
                         '    created_at: str\n'
                         '    updated_at: str\n'
                         '@dataclass(frozen=True)\n'
                         'class Segment:  # [5][6] catalog/_segment.py — one registered recording (episode)\n'
                         "    id: str  # defaults to the .rrd's recording_id\n"
                         '    dataset: "DatasetEntry"\n'
                         '    url: str\n'
                         '    layers: frozenset  # layer names, default "base"\n'
                         '@dataclass(frozen=True)\n'
                         'class LayerInfo:  # [6] catalog/_dataset_info.py — immutable layer of a segment\n'
                         '    name: str\n'
                         '    num_segments: int\n'
                         '@dataclass(frozen=True)\n'
                         'class TimelineInfo:  # [6] catalog/_dataset_info.py — timeline aggregated over segments\n'
                         '    name: str\n'
                         '    kind: str  # TimelineKind: sequence | duration | timestamp\n'
                         '    num_segments: int\n'
                         '    min: int\n'
                         '    max: int\n'
                         '\n'
                         '# --- verbs (rr.* free functions unless noted) ---\n'
                         'def init(application_id, *, recording_id=None, spawn=False, default_blueprint=None): ...  # '
                         '-> his verb: record  # [6]\n'
                         'def set_time(timeline, *, recording=None, sequence=None, duration=None, timestamp=None): '
                         '...  # -> his verb: log  # [2][6]\n'
                         'def log(entity_path, entity, *extra, static=False, recording=None): ...  # -> his verb: log  '
                         '# [1][6]\n'
                         'def send_columns(entity_path, indexes, columns, *, recording=None): ...  # -> his verb: log  '
                         '# [6]\n'
                         'def send_recording_name(name, recording=None): ...  # -> his verb: other  # [6]\n'
                         'def save(path, default_blueprint=None, recording=None, *, write_footer=True): ...  # -> his '
                         'verb: save  # [6]\n'
                         'def connect_grpc(url=None, *, default_blueprint=None, recording=None): ...  # -> his verb: '
                         'view  # [6]\n'
                         'def spawn(*, port=9876, connect=True, memory_limit="75%", default_blueprint=None): ...  # -> '
                         'his verb: view  # [6]\n'
                         'def send_blueprint(blueprint, *, make_active=True, make_default=True, recording=None): ...  '
                         '# -> his verb: view  # [4][6]\n'
                         'def log_file_from_path(file_path, *, entity_path_prefix=None, static=False): ...  # -> his '
                         'verb: load  # [6][7]\n'
                         '# rerun.catalog: CatalogClient(url, *, token=None)\n'
                         'def CatalogClient_create_dataset(client, name, *, exist_ok=False, '
                         'chunk_indexing_policy=None): ...  # -> his verb: write  # [5][6]\n'
                         '# DatasetEntry.register(recording_uri, *, layer_name="base", segment_id=None, '
                         'on_duplicate=...)\n'
                         'def DatasetEntry_register(dataset, recording_uri, *, layer_name="base", segment_id=None, '
                         'on_duplicate="error"): ...  # -> his verb: upload  # [5][6]\n'
                         'def DatasetEntry_filter_segments(dataset, segment_ids): ...  # -> his verb: find  # [6]\n'
                         'def DatasetEntry_filter_contents(dataset, exprs): ...  # -> his verb: find  # [6]\n'
                         'def DatasetEntry_reader(dataset, index, *, fill_latest_at=False, using_index_values=None): '
                         '...  # -> his verb: find (DataFusion DataFrame)  # [6]\n'
                         'def DatasetEntry_info(dataset): ...  # -> his verb: find  # [6]\n'
                         'def Segment_delete_layer(segment, name): ...  # -> his verb: other  # [5][6]\n'
                         'def LazyChunkStream_write_rrd(stream, path, *, application_id, recording_id): ...  # -> his '
                         'verb: save  # [6] chunk/_lazy_chunk_stream.py\n'},
 'rlds': {'slug': 'rlds',
          'name': 'RLDS / EnvLogger / Open X-Embodiment',
          'url': 'https://github.com/google-research/rlds',
          'one_line': "Google's episodic RL/robot dataset convention (Episode of Steps in TFDS), written by EnvLogger "
                      'and used by the Open X-Embodiment collection.',
          'model_shape': 'dataset of Episodes; Episode = {steps, metadata}; Step = (observation, action, reward, '
                         'discount, is_first, is_last, is_terminal); TFDS/Riegeli shards',
          'status': 'RLDS repo archived (read-only, last push 2024-09-26); EnvLogger + OXE repos still receive commits '
                    '(2026-12)',
          'licence': 'Apache-2.0 (rlds, envlogger, open_x_embodiment)',
          'open_source': 'yes',
          'copyable_whole': 'partial',
          'copyable_note': 'Write (EnvLogger) and read (tfds) are fully open; no viewer, no fleet or upload story — '
                           'OXE data sits on a public GCS bucket.',
          'cohesion': {'score': 4,
                       'note': 'Episode/Step nouns run from EnvLogger to tfds to transformations; EnvLogger uses '
                               'dm_env TimeStep and shifts alignment on load (o_i,a_{i-1} -> o_i,a_i).'},
          'maturity': {'score': 3, 'note': 'Widely used via OXE (2023) but core library archived; tied to TensorFlow.'},
          'family_guess': 'dataset/episode ML (RL step tuples, TFDS)',
          'types': [{'name': 'Step',
                     'role': 'dict: observation, action, reward, discount, is_first, is_last, is_terminal + extras',
                     'src': [1]},
                    {'name': 'Episode', 'role': 'dict: steps (nested tf.data.Dataset) + episode metadata', 'src': [1]},
                    {'name': 'EnvLogger',
                     'role': 'dm_env wrapper logging every TimeStep + action, with step_fn/episode_fn metadata',
                     'src': [3]},
                    {'name': 'StepData', 'role': 'EnvLogger record: timestep, action, custom_data', 'src': [7]},
                    {'name': 'BackendType / RiegeliBackendWriter',
                     'role': 'RIEGELI (default) or IN_MEMORY; Riegeli shards with max_episodes_per_file',
                     'src': [3, 4]},
                    {'name': 'EpisodeWriter', 'role': 'rlds.tfds writer to TFDS tfrecord shards per split', 'src': [5]},
                    {'name': 'Reader',
                     'role': 'envlogger.Reader: episodes, steps, metadata, episode_metadata, specs',
                     'src': [7]}],
          'functions': [{'vendor': 'envlogger.EnvLogger(env, data_directory=..., step_fn, episode_fn, metadata, '
                                   'backend)',
                         'his_verb': 'record',
                         'src': [2, 3]},
                        {'vendor': 'EnvLogger.step(action) / reset()', 'his_verb': 'log', 'src': [3]},
                        {'vendor': 'EnvLogger.close()', 'his_verb': 'save', 'src': [3]},
                        {'vendor': 'rlds.tfds.EpisodeWriter.add_episode(episode)', 'his_verb': 'write', 'src': [5]},
                        {'vendor': 'envlogger.Reader(data_directory).episodes', 'his_verb': 'load', 'src': [7]},
                        {'vendor': "tfds.builder_from_directory(path).as_dataset(split='all')",
                         'his_verb': 'load',
                         'src': [2]},
                        {'vendor': 'tfds.load(name)', 'his_verb': 'download', 'src': [2]},
                        {'vendor': 'rlds.transformations.truncate_after_condition', 'his_verb': 'find', 'src': [6]},
                        {'vendor': 'rlds.transformations.map_nested_steps / batch / mean_and_std',
                         'his_verb': 'other',
                         'src': [6]}],
          'concepts': {'recording': "none as a session object; an EnvLogger's data_directory accumulates episodes "
                                    'until close() [3].',
                       'episode': 'First-class: Episode with steps + metadata, boundaries by is_first/is_last; is_last '
                                  'without is_terminal = truncated [1][2].',
                       'chunk': 'Storage shards only: Riegeli files (max_episodes_per_file 10000) or TFDS tfrecord '
                                'shards (1000) [4][5].',
                       'clip': 'none; truncate_after_condition / batch(size, shift, stride) cut step windows '
                               'in-pipeline, not saved spans [6].',
                       'timeline': 'none: steps are ordered by index within an episode; no timestamps in the core Step '
                                   '[1].'},
          'diagram': {'nodes': [{'id': 'env', 'label': 'dm_env Environment + agent', 'kind': 'edge'},
                                {'id': 'logger', 'label': 'envlogger.EnvLogger', 'kind': 'process'},
                                {'id': 'shards', 'label': 'Riegeli / TFDS tfrecord shards', 'kind': 'store'},
                                {'id': 'gcs', 'label': 'TFDS catalog / OXE GCS bucket', 'kind': 'cloud'},
                                {'id': 'tfdata',
                                 'label': 'tf.data pipeline (rlds.transformations)',
                                 'kind': 'process'}],
                      'edges': [{'from': 'env', 'to': 'logger', 'label': 'step / reset'},
                                {'from': 'logger',
                                 'to': 'shards',
                                 'label': 'backend writer / EpisodeWriter.add_episode'},
                                {'from': 'shards', 'to': 'gcs', 'label': 'TFDS publish (manual)'},
                                {'from': 'gcs', 'to': 'tfdata', 'label': 'tfds.load / builder_from_directory'}]},
          'features': {'typed_schemas': {'v': 'yes',
                                         'note': 'TFDS FeaturesDict specs; EnvLogger stores environment_specs',
                                         'src': [3, 5]},
                       'multi_timelines': {'v': 'no', 'note': 'step index only', 'src': [1]},
                       'python_sdk': {'v': 'yes', 'note': 'envlogger + rlds Python', 'src': [2, 3]},
                       'events_spans': {'v': 'no', 'note': 'none', 'src': [1]},
                       'run_metadata': {'v': 'yes',
                                        'note': 'dataset metadata + episode_fn + step_fn custom data',
                                        'src': [3]},
                       'attachments': {'v': 'no', 'note': 'none', 'src': []},
                       'ring_buffer': {'v': 'no', 'note': 'none', 'src': []},
                       'event_capture': {'v': 'no', 'note': 'none', 'src': []},
                       'trigger_language': {'v': 'no', 'note': 'none', 'src': []},
                       'per_stream_rate': {'v': 'partial',
                                           'note': 'schedulers (NStep/Bernoulli/Time) subsample which steps or '
                                                   'episodes are logged',
                                           'src': [3]},
                       'upload_on_demand': {'v': 'no', 'note': 'no transport', 'src': []},
                       'retention': {'v': 'no', 'note': 'none', 'src': []},
                       'chunked_index': {'v': 'partial',
                                         'note': 'sharded Riegeli/tfrecord with episode index; not time-indexed',
                                         'src': [4, 5]},
                       'open_format': {'v': 'yes',
                                       'note': 'RLDS spec + TFDS/Riegeli are documented open formats',
                                       'src': [2]},
                       'device_timeline': {'v': 'no', 'note': 'none', 'src': []},
                       'signal_stats': {'v': 'partial',
                                        'note': 'mean_and_std transformation at read, not ingest',
                                        'src': [6]},
                       'query_language': {'v': 'no', 'note': 'tf.data code only', 'src': [6]},
                       'tag_search': {'v': 'no', 'note': 'none', 'src': []},
                       'cross_session_timeline': {'v': 'no', 'note': 'none', 'src': []},
                       'clip_export': {'v': 'partial',
                                       'note': 'TFDS split slicing by episode; no time-range export',
                                       'src': [2]},
                       'viewer': {'v': 'no', 'note': 'no viewer shipped', 'src': [2]},
                       'layouts_as_data': {'v': 'no', 'note': 'none', 'src': []},
                       'live_and_history': {'v': 'no', 'note': 'none', 'src': []},
                       'multimodal': {'v': 'no', 'note': 'no viewer', 'src': []},
                       'playback': {'v': 'no', 'note': 'no env replay tool', 'src': []},
                       'recompute': {'v': 'partial',
                                     'note': 'map_nested_steps reprocesses logged steps offline',
                                     'src': [6]},
                       'determinism': {'v': 'partial',
                                       'note': 'TFDS ReadConfig gives deterministic read order',
                                       'src': [2]},
                       'derived_layers': {'v': 'no',
                                          'note': 'transformations produce new datasets, not stored beside',
                                          'src': [6]},
                       'episodes': {'v': 'yes', 'note': 'core unit', 'src': [1]},
                       'edge_agent': {'v': 'no', 'note': 'EnvLogger is an in-process wrapper', 'src': [3]},
                       'fleet_registry': {'v': 'no', 'note': 'none', 'src': []},
                       'alerts': {'v': 'no', 'note': 'none', 'src': []},
                       'self_hostable': {'v': 'yes', 'note': 'all local files', 'src': [2]},
                       'open_source_core': {'v': 'yes', 'note': 'Apache-2.0', 'src': [2]}},
          'sources': [{'n': 1,
                       'title': 'rlds_types.py',
                       'url': 'https://github.com/google-research/rlds/blob/main/rlds/rlds_types.py'},
                      {'n': 2,
                       'title': 'RLDS README',
                       'url': 'https://github.com/google-research/rlds/blob/main/README.md'},
                      {'n': 3,
                       'title': 'envlogger/environment_logger.py',
                       'url': 'https://github.com/google-deepmind/envlogger/blob/main/envlogger/environment_logger.py'},
                      {'n': 4,
                       'title': 'riegeli_backend_writer.py',
                       'url': 'https://github.com/google-deepmind/envlogger/blob/main/envlogger/backends/riegeli_backend_writer.py'},
                      {'n': 5,
                       'title': 'rlds/tfds/episode_writer.py',
                       'url': 'https://github.com/google-research/rlds/blob/main/rlds/tfds/episode_writer.py'},
                      {'n': 6,
                       'title': 'RLDS transformations doc',
                       'url': 'https://github.com/google-research/rlds/blob/main/docs/transformations.md'},
                      {'n': 7,
                       'title': 'envlogger/reader.py + step_data.py',
                       'url': 'https://github.com/google-deepmind/envlogger/blob/main/envlogger/reader.py'},
                      {'n': 8,
                       'title': 'Open X-Embodiment repo',
                       'url': 'https://github.com/google-deepmind/open_x_embodiment'}],
          'uncertainties': 'OXE per-dataset step keys (language_instruction, observation.image etc.) vary per dataset '
                           'and were not re-read. Whether the TFDS envlogger backend still lives in envlogger (no '
                           'tfds_backend_writer.py in envlogger/backends now) vs only rlds.tfds — unclear. Schedulers '
                           'named from schedulers.py class list; exact kwarg to pass them not checked.',
          'short': 'RLDS',
          'pseudocode': '"""RLDS / EnvLogger / Open X-Embodiment.\n'
                        '\n'
                        'Model shape: dataset = tf.data of Episodes; Episode = {steps: tf.data of Step, metadata};\n'
                        'Step = (observation, action, reward, discount, is_first, is_last, is_terminal) + extras.\n'
                        'EnvLogger wraps a dm_env and writes Riegeli (or TFDS via rlds.tfds.EpisodeWriter); read with '
                        'tfds.\n'
                        'Sources:\n'
                        '[1] https://github.com/google-research/rlds/blob/main/rlds/rlds_types.py  (repo archived)\n'
                        '[2] https://github.com/google-research/rlds/blob/main/README.md\n'
                        '[3] https://github.com/google-deepmind/envlogger/blob/main/envlogger/environment_logger.py\n'
                        '[4] '
                        'https://github.com/google-deepmind/envlogger/blob/main/envlogger/backends/riegeli_backend_writer.py\n'
                        '[5] https://github.com/google-research/rlds/blob/main/rlds/tfds/episode_writer.py\n'
                        '[6] https://github.com/google-research/rlds/blob/main/docs/transformations.md\n'
                        '[7] https://github.com/google-deepmind/envlogger/blob/main/envlogger/reader.py\n'
                        '[8] https://github.com/google-deepmind/open_x_embodiment\n'
                        '"""\n'
                        'from dataclasses import dataclass\n'
                        'from typing import Any, Optional\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Step:  # rlds.build_step -> dict with these keys [1]\n'
                        '    observation: Any\n'
                        '    action: Any\n'
                        '    reward: Any\n'
                        '    discount: Any\n'
                        '    is_first: bool\n'
                        '    is_last: bool\n'
                        '    is_terminal: bool  # is_last and not is_terminal == truncated episode\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Episode:  # rlds.build_episode(steps, metadata) -> {"steps": ..., **metadata} [1]\n'
                        '    steps: Any  # tf.data.Dataset of Step\n'
                        '    metadata: dict  # per-episode metadata (episode_fn output, episode_id)\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class StepData:  # envlogger.step_data.StepData (NamedTuple) [7]\n'
                        '    timestep: Any  # dm_env.TimeStep\n'
                        '    action: Any\n'
                        '    custom_data: Any  # step_fn output\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class EnvLogger:  # envlogger.EnvLogger(environment_wrapper) [3]\n'
                        '    env: Any\n'
                        '    step_fn: Optional[Any]\n'
                        '    episode_fn: Optional[Any]\n'
                        "    metadata: Optional[dict]  # dataset-level; 'environment_specs' added\n"
                        '    backend: Any  # BackendType.RIEGELI | IN_MEMORY | BackendWriter\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class RiegeliBackendWriter:  # envlogger.backends.riegeli_backend_writer [4]\n'
                        '    data_directory: str\n'
                        '    max_episodes_per_file: int  # 10000\n'
                        "    writer_options: str  # 'transpose,brotli:6,chunk_size:1M'\n"
                        '    flush_scheduler: Optional[Any]\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class EpisodeWriter:  # rlds.tfds.EpisodeWriter -> TFDS tfrecord shards [5]\n'
                        '    data_directory: str\n'
                        '    ds_config: Any  # rlds.rlds_base.DatasetConfig (feature specs)\n'
                        '    max_episodes_per_file: int  # 1000\n'
                        "    split_name: str  # 'train'\n"
                        '    version: str\n'
                        "    file_format: str  # 'tfrecord'\n"
                        '\n'
                        '\n'
                        'def envlogger_EnvLogger(env, step_fn=None, episode_fn=None, metadata=None, backend=None, '
                        'data_directory=None): ...  # -> his verb: record  # [3]\n'
                        '# EnvLogger.step / reset: wraps dm_env, logs each TimeStep+action\n'
                        'def EnvLogger_step(logger, action): ...  # -> his verb: log  # [3]\n'
                        'def EnvLogger_close(logger): ...  # -> his verb: save  # [3]\n'
                        'def EpisodeWriter_add_episode(writer, episode): ...  # -> his verb: write  # [5]\n'
                        'def EpisodeWriter_close(writer): ...  # -> his verb: save  # [5]\n'
                        '# envlogger.Reader(data_directory).episodes / .steps / .metadata()\n'
                        'def Reader_episodes(reader): ...  # -> his verb: load  # [7]\n'
                        "def tfds_builder_from_directory(builder_dir): ...  # .as_dataset(split='all') -> his verb: "
                        'load  # [2]\n'
                        'def tfds_load(name, split=None): ...  # catalog datasets incl. OXE on GCS -> his verb: '
                        'download  # [2][8]\n'
                        'def rlds_transformations_truncate_after_condition(steps_dataset, truncate_condition): ...  # '
                        '-> his verb: find  # [6]\n'
                        'def rlds_transformations_map_nested_steps(episodes_dataset, transform_step): ...  # -> his '
                        'verb: other  # [6]\n'
                        'def rlds_transformations_mean_and_std(episodes_dataset, get_step_fields): ...  # -> his verb: '
                        'other  # [6]\n'
                        'def rlds_transformations_batch(dataset, size, shift, stride, drop_remainder): ...  # -> his '
                        'verb: other  # [6]\n'},
 'roboto': {'slug': 'roboto',
            'name': 'Roboto (SDK + hosted platform)',
            'url': 'https://www.roboto.ai',
            'one_line': 'Hosted platform that ingests robot log files (MCAP, ROS bags, PX4 ULog, CSV...), indexes '
                        'every signal with stats, and lets you search, plot and run containerised analysis over them.',
            'model_shape': 'Dataset > File > Topic > MessagePath (per-signal stats) + Event spans; Device x Session '
                           'windows; Trigger->Action->Invocation',
            'status': 'active (SDK 0.68.0, Dec 2026)',
            'licence': 'Python SDK MPL-2.0; platform, ingestion and visualizer closed SaaS',
            'open_source': 'partial',
            'copyable_whole': 'no',
            'copyable_note': "The SDK only talks to Roboto's hosted API; storage can be your own S3 bucket, but "
                             'ingestion, index, RoboQL engine and visualizer are not runnable yourself.',
            'cohesion': {'score': 4,
                         'note': 'Dataset/File/Topic/MessagePath/Event names run SDK->search->visualizer; Session '
                                 '(experimental) layers a second, device-time grouping over datasets.'},
            'maturity': {'score': 3,
                         'note': 'Founded ~2023, SDK pre-1.0 with frequent releases; Sessions and timeline sources '
                                 'still experimental.'},
            'family_guess': 'file-of-channels log catalog (hosted search over uploaded files)',
            'types': [{'name': 'Dataset',
                       'role': 'folder of uploaded files, usually one activity (flight, mission); tags + metadata',
                       'src': [1, 2]},
                      {'name': 'File',
                       'role': 'one uploaded/imported log file in a dataset; ingestion status',
                       'src': [1, 2]},
                      {'name': 'Topic',
                       'role': 'schema-typed time series extracted from a file; start/end, message_count',
                       'src': [1, 2]},
                      {'name': 'MessagePath',
                       'role': 'one signal (field) of a topic, with PreComputedStat min/max/mean/median/stddev/count',
                       'src': [1]},
                      {'name': 'Event',
                       'role': 'named time span anchored to datasets/files/topics/message paths',
                       'src': [1, 2]},
                      {'name': 'Device',
                       'role': 'robot or upload station; owns tokens, configurations, sessions',
                       'src': [1, 2]},
                      {'name': 'Session',
                       'role': 'one operational time window of 0..n devices, built over files from several datasets; '
                               'in_progress|complete',
                       'src': [1, 2]},
                      {'name': 'Trigger',
                       'role': 'rule that runs an Action per dataset/file on ingest or cron',
                       'src': [1, 4]},
                      {'name': 'Action / Invocation', 'role': 'Docker-image function and one run of it', 'src': [1, 4]},
                      {'name': 'Collection',
                       'role': 'versioned group of datasets/files/events/sessions',
                       'src': [1, 2]},
                      {'name': 'TimelineSource',
                       'role': "a schema's time axis: schema field, log time or publish time",
                       'src': [1]}],
            'functions': [{'vendor': 'Dataset.create(name, tags, metadata, device_id)',
                           'his_verb': 'record',
                           'src': [1]},
                          {'vendor': 'Dataset.upload_files(files, device_id)', 'his_verb': 'upload', 'src': [1]},
                          {'vendor': 'UploadAgent.process_uploads() (roboto upload-agent on the edge)',
                           'his_verb': 'upload',
                           'src': [1]},
                          {'vendor': 'Device.create_session(name, anchor, files) / Session.complete()',
                           'his_verb': 'record',
                           'src': [1]},
                          {'vendor': 'File.set_timeline_offset(offset, topic, timeline_source_name)',
                           'his_verb': 'other',
                           'src': [1]},
                          {'vendor': 'Topic.get_data(message_paths_include, start_time, end_time) / get_data_as_df',
                           'his_verb': 'load',
                           'src': [1]},
                          {'vendor': 'Event.create(name, start_time, end_time, dataset_ids|topic_ids|message_path_ids)',
                           'his_verb': 'log',
                           'src': [1]},
                          {'vendor': 'Event.get_data(...)  (data inside a span)', 'his_verb': 'load', 'src': [1]},
                          {'vendor': 'RobotoSearch.find_datasets/find_events/find_message_paths(query=RoboQL)',
                           'his_verb': 'find',
                           'src': [1, 3]},
                          {'vendor': 'Trigger.create(name, action_name, required_inputs, for_each, condition)',
                           'his_verb': 'other',
                           'src': [1, 4]},
                          {'vendor': 'Dataset.download_files(out_path, include_patterns)',
                           'his_verb': 'download',
                           'src': [1]},
                          {'vendor': 'Collection.create / add_dataset / add_event', 'his_verb': 'save', 'src': [1]}],
            'concepts': {'recording': 'A Dataset (one uploaded activity) is the nearest; record/stop happens outside '
                                      'Roboto, files arrive after [1][2]',
                         'episode': 'none as such; Session = one operational window (flight/drive/run) of a device, '
                                    'may cut a portion of a file [2]',
                         'chunk': 'Topic partitions/representations (parquet/mcap) internally; not a user noun [1]',
                         'clip': 'Event (start_time..end_time anchored to data), and Session as a time-cut window '
                                 '[1][2]',
                         'timeline': 'Sessions put files from many datasets on one device time window; TimelineSource '
                                     '+ unix_epoch_offset align clocks; no global cross-device timeline object [1]'},
            'diagram': {'nodes': [{'id': 'edge', 'label': 'Robot log files / UploadAgent', 'kind': 'edge'},
                                  {'id': 'ingest',
                                   'label': 'Ingestion Actions (stats per MessagePath)',
                                   'kind': 'process'},
                                  {'id': 'store', 'label': 'Dataset/File/Topic store (S3)', 'kind': 'store'},
                                  {'id': 'search', 'label': 'RoboQL search + Triggers', 'kind': 'cloud'},
                                  {'id': 'viz', 'label': 'Roboto visualizer', 'kind': 'viewer'}],
                        'edges': [{'from': 'edge', 'to': 'store', 'label': 'Dataset.upload_files'},
                                  {'from': 'store', 'to': 'ingest', 'label': 'Trigger -> Invocation'},
                                  {'from': 'ingest', 'to': 'store', 'label': 'File.add_topic / declare_topics'},
                                  {'from': 'store', 'to': 'search', 'label': 'RobotoSearch.find_*'},
                                  {'from': 'search', 'to': 'viz', 'label': 'Topic.get_data / Event'}]},
            'features': {'typed_schemas': {'v': 'yes',
                                           'note': 'Topics carry schema_name/schema_id; message paths have canonical '
                                                   'data types',
                                           'src': [1]},
                         'multi_timelines': {'v': 'yes',
                                             'note': 'TimelineSource: schema field, log time or publish time per '
                                                     'schema',
                                             'src': [1]},
                         'python_sdk': {'v': 'yes', 'note': 'roboto on PyPI, MPL-2.0', 'src': [1]},
                         'events_spans': {'v': 'yes',
                                          'note': 'Event with start/end anchored to dataset/file/topic/message path',
                                          'src': [1, 2]},
                         'run_metadata': {'v': 'yes',
                                          'note': 'tags, metadata, typed custom_fields on dataset/device/session',
                                          'src': [1, 2]},
                         'attachments': {'v': 'yes',
                                         'note': 'Dataset holds any file type alongside logs; Device.configurations',
                                         'src': [1, 2]},
                         'ring_buffer': {'v': 'no',
                                         'note': 'no edge recorder; files uploaded after the fact',
                                         'src': [2]},
                         'event_capture': {'v': 'no',
                                           'note': 'no pre/post capture; Events annotate already-uploaded data',
                                           'src': [2]},
                         'trigger_language': {'v': 'partial',
                                              'note': 'Trigger condition object + RoboQL, but triggers start actions, '
                                                      'not capture',
                                              'src': [1, 3]},
                         'per_stream_rate': {'v': 'no', 'note': 'no evidence of per-stream rate control', 'src': [1]},
                         'upload_on_demand': {'v': 'unknown',
                                              'note': 'upload agent pushes directories; no ask-the-edge pull seen',
                                              'src': [1]},
                         'retention': {'v': 'unknown', 'note': 'no TTL policy seen in SDK', 'src': [1]},
                         'chunked_index': {'v': 'yes',
                                           'note': 'topics stored as indexed representations (parquet/mcap) with time '
                                                   'bounds',
                                           'src': [1]},
                         'open_format': {'v': 'partial',
                                         'note': 'ingests open formats (MCAP, ULog, bag); internal store parquet but '
                                                 'hosted',
                                         'src': [1]},
                         'device_timeline': {'v': 'partial',
                                             'note': 'Device.list_sessions gives session windows; coverage view not '
                                                     'verified',
                                             'src': [1]},
                         'signal_stats': {'v': 'yes',
                                          'note': 'PreComputedStat min/max/mean/median/stddev/count per message path '
                                                  'at ingest',
                                          'src': [1]},
                         'query_language': {'v': 'yes', 'note': 'RoboQL', 'src': [3]},
                         'tag_search': {'v': 'yes',
                                        'note': 'RoboQL filters tags/metadata on every resource',
                                        'src': [3]},
                         'cross_session_timeline': {'v': 'partial',
                                                    'note': 'Session spans several datasets; no global fleet timeline',
                                                    'src': [2]},
                         'clip_export': {'v': 'partial',
                                         'note': 'Event.get_data / time-ranged get_data; no export-as-new-file verb '
                                                 'seen',
                                         'src': [1]},
                         'viewer': {'v': 'yes', 'note': 'web visualizer: plots, maps, images, dashboards', 'src': [2]},
                         'layouts_as_data': {'v': 'partial',
                                             'note': 'domain/layouts and dashboards exist in SDK',
                                             'src': [1]},
                         'live_and_history': {'v': 'no', 'note': 'post-upload only', 'src': [2]},
                         'multimodal': {'v': 'yes', 'note': 'plots, maps, images/video in one visualizer', 'src': [2]},
                         'playback': {'v': 'no', 'note': 'no replay into the robot system', 'src': [2]},
                         'recompute': {'v': 'yes',
                                       'note': 'Actions re-run containerised code over stored data',
                                       'src': [4]},
                         'determinism': {'v': 'no', 'note': 'no sim clock / ordering guarantees', 'src': [2]},
                         'derived_layers': {'v': 'yes',
                                            'note': 'Action outputs land beside inputs (new files/topics/events)',
                                            'src': [4]},
                         'episodes': {'v': 'partial',
                                      'note': 'Session = one flight/run window; no episode noun',
                                      'src': [2]},
                         'edge_agent': {'v': 'partial',
                                        'note': 'upload agent only (uploads tagged directories)',
                                        'src': [1]},
                         'fleet_registry': {'v': 'yes', 'note': 'Device + DeviceType registry', 'src': [1]},
                         'alerts': {'v': 'partial',
                                    'note': 'notifications module + trigger outputs; not threshold alerting',
                                    'src': [1]},
                         'self_hostable': {'v': 'no', 'note': 'hosted; bring-your-own bucket only', 'src': [2]},
                         'open_source_core': {'v': 'no', 'note': 'only SDK open', 'src': [1]}},
            'sources': [{'n': 1,
                         'title': 'roboto Python SDK 0.68.0 (PyPI wheel source)',
                         'url': 'https://pypi.org/project/roboto/'},
                        {'n': 2, 'title': 'Roboto docs — concepts', 'url': 'https://www.roboto.ai/docs/learn/concepts'},
                        {'n': 3, 'title': 'Roboto docs — RoboQL', 'url': 'https://www.roboto.ai/docs/roboql/overview'},
                        {'n': 4, 'title': 'Roboto docs — actions', 'url': 'https://www.roboto.ai/docs/learn/actions'}],
            'uncertainties': 'Retention, upload-on-demand and a device data-coverage view were not found in the SDK; '
                             "Session and TimelineSource are 'experimental'; visualizer layout-as-data inferred from "
                             'domain/layouts module only.',
            'short': 'Roboto',
            'pseudocode': '"""Roboto (roboto.ai) -- hosted search + processing over robot log files.\n'
                          '\n'
                          'Shape: Dataset (folder of Files) > File > Topic > MessagePath (one signal, stats at '
                          'ingest); Event = span\n'
                          'anchored to any of those; Device + Session (computed window over files); Trigger runs '
                          'Actions; RoboQL finds.\n'
                          'Sources:\n'
                          '[1] https://pypi.org/project/roboto/  (0.68.0 wheel: roboto/domain/*, '
                          'roboto/experimental/sessions/*)\n'
                          '[2] https://www.roboto.ai/docs/learn/concepts\n'
                          '[3] https://www.roboto.ai/docs/roboql/overview\n'
                          '[4] https://www.roboto.ai/docs/learn/actions\n'
                          '"""\n'
                          'from dataclasses import dataclass\n'
                          'from typing import Any, Optional\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class DatasetRecord:            # [1] usually one robot activity (flight, mission)\n'
                          '    dataset_id: str\n'
                          '    name: Optional[str]\n'
                          '    device_id: Optional[str]\n'
                          '    tags: list\n'
                          '    metadata: dict\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class FileRecord:               # [1]\n'
                          '    file_id: str\n'
                          '    association_id: str         # owning dataset\n'
                          '    relative_path: str\n'
                          '    ingestion_status: str\n'
                          '    device_id: Optional[str]\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class TopicRecord:              # [1]\n'
                          '    topic_id: str\n'
                          '    topic_name: str\n'
                          '    schema_name: Optional[str]\n'
                          '    start_time: Optional[int]   # ns\n'
                          '    end_time: Optional[int]\n'
                          '    message_count: Optional[int]\n'
                          '    message_paths: list         # list["MessagePathRecord"]\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class MessagePathRecord:        # [1] one signal; '
                          'MessagePath.min/max/mean/median/stddev/count = PreComputedStat\n'
                          '    message_path_id: str\n'
                          '    message_path: str\n'
                          '    canonical_data_type: str\n'
                          '    topic_id: str\n'
                          '    metadata: dict\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class EventRecord:              # [1] typed time span\n'
                          '    event_id: str\n'
                          '    name: str\n'
                          '    start_time: int\n'
                          '    end_time: int\n'
                          '    associations: list          # dataset | file | topic | message_path\n'
                          '    tags: list\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class SessionRecord:            # [1] experimental: one operational window of 0..n devices\n'
                          '    session_id: str\n'
                          '    name: Optional[str]\n'
                          '    status: str                 # in_progress | complete\n'
                          '    min_timestamp_ns: Optional[int]\n'
                          '    max_timestamp_ns: Optional[int]\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          'class TriggerRecord:            # [1] runs an Action per dataset/file on ingest or cron\n'
                          '    trigger_id: str\n'
                          '    action: Any                 # ActionReference\n'
                          '    for_each: str\n'
                          '    condition: Optional[Any]\n'
                          '    enabled: bool\n'
                          '\n'
                          '@dataclass(frozen=True)\n'
                          "class TimelineSourceRecord:     # [1] a schema's time axis: schema_field | log time | "
                          'publish time\n'
                          '    timeline_source_id: str\n'
                          '    schema_id: str\n'
                          '    source: str\n'
                          '    is_default: bool\n'
                          '\n'
                          '# roboto: Dataset.create\n'
                          'def Dataset_create(description=None, metadata=None, name=None, tags=None, device_id=None): '
                          '...  # -> his verb: record  # [1]\n'
                          '# roboto: Dataset.upload_files\n'
                          'def Dataset_upload_files(dataset, files, file_destination_paths={}, device_id=None): ...  # '
                          '-> his verb: upload  # [1]\n'
                          '# roboto: Device.create_session\n'
                          'def Device_create_session(device, name, tags=None, anchor=None, files=None): ...  # -> his '
                          'verb: record  # [1]\n'
                          '# roboto: File.set_timeline_offset\n'
                          'def File_set_timeline_offset(file, offset, topic=None, timeline_source_name=None): ...  # '
                          '-> his verb: other  # [1]\n'
                          '# roboto: Topic.get_data\n'
                          'def Topic_get_data(topic, message_paths_include=None, start_time=None, end_time=None): ...  '
                          '# -> his verb: load  # [1]\n'
                          '# roboto: Event.create\n'
                          'def Event_create(name, start_time, end_time=None, dataset_ids=None, message_path_ids=None, '
                          'tags=None): ...  # -> his verb: log  # [1]\n'
                          '# roboto: RobotoSearch.find_events (RoboQL string)\n'
                          'def RobotoSearch_find_events(search, query=None): ...  # -> his verb: find  # [1][3]\n'
                          '# roboto: Trigger.create\n'
                          'def Trigger_create(name, action_name, required_inputs, for_each, condition=None): ...  # -> '
                          'his verb: other  # [1][4]\n'
                          '# roboto: Dataset.download_files\n'
                          'def Dataset_download_files(dataset, out_path, include_patterns=None): ...  # -> his verb: '
                          'download  # [1]\n'},
 'rosbag2': {'slug': 'rosbag2',
             'name': 'ROS 2 rosbag2',
             'url': 'https://github.com/ros2/rosbag2',
             'one_line': "ROS 2's stock recorder/player: subscribes to topics (and, since Jazzy, services) and writes "
                         'bags to pluggable storage (MCAP default since Iron), with an in-memory snapshot ring and '
                         'open-loop playback.',
             'model_shape': 'bag = split storage files + metadata.yaml; TopicMetadata x serialized messages with '
                            'receive/send timestamps; Recorder/Player nodes',
             'status': 'active (Jazzy LTS, Kilted, Rolling)',
             'licence': 'Apache-2.0',
             'open_source': 'yes',
             'copyable_whole': 'partial',
             'copyable_note': 'Record, keep, convert, reindex and replay are fully open and self-run; no catalog, '
                              'search, upload, fleet or built-in viewer (use Foxglove/Lichtblick/RViz/PlotJuggler on '
                              'the MCAP).',
             'cohesion': {'score': 4,
                          'note': 'Topic/message/bag nouns run recorder -> storage -> player in one ROS graph; stops '
                                  'at a single bag, no catalog.'},
             'maturity': {'score': 5,
                          'note': 'ROS 2 core since 2018; standard across ROS 2 robots; APIs stable per distro.'},
             'family_guess': 'file-of-channels (pub/sub recorder + player)',
             'types': [{'name': 'StorageOptions',
                        'role': 'uri, storage_id (mcap|sqlite3), split size/duration, max_cache_size, snapshot_mode, '
                                'custom_data',
                        'src': [2]},
                       {'name': 'ConverterOptions', 'role': 'input/output serialization format (cdr)', 'src': [2]},
                       {'name': 'TopicMetadata',
                        'role': 'one typed stream: name, type, serialization_format, QoS, type_description_hash',
                        'src': [2]},
                       {'name': 'MessageDefinition',
                        'role': 'schema text for a topic type stored in the bag',
                        'src': [2]},
                       {'name': 'BagMetadata',
                        'role': 'metadata.yaml: files, starting_time, duration, message_count, per-topic counts, '
                                'custom_data, ros_distro',
                        'src': [2]},
                       {'name': 'FileInformation',
                        'role': 'one split storage file: path, starting_time, duration, message_count',
                        'src': [2]},
                       {'name': 'RecordOptions',
                        'role': 'what to record: topics/regex/all_topics, services/all_services, use_sim_time, '
                                'compression',
                        'src': [4]},
                       {'name': 'PlayOptions',
                        'role': 'how to replay: rate, start_offset, loop, topic filters, /clock publishing, service '
                                'requests',
                        'src': [4]}],
             'functions': [{'vendor': 'SequentialWriter.open(storage_options, converter_options)',
                            'his_verb': 'record',
                            'src': [3]},
                           {'vendor': 'SequentialWriter.create_topic(topic_metadata)', 'his_verb': 'write', 'src': [3]},
                           {'vendor': 'SequentialWriter.write(topic_name, data, timestamp[, send_timestamp])',
                            'his_verb': 'log',
                            'src': [3]},
                           {'vendor': 'SequentialWriter.split_bagfile() / take_snapshot() / close()',
                            'his_verb': 'save',
                            'src': [1, 3]},
                           {'vendor': 'SequentialReader.open(storage_options, converter_options) / read_next()',
                            'his_verb': 'load',
                            'src': [3]},
                           {'vendor': 'SequentialReader.set_filter(StorageFilter) / seek(timestamp)',
                            'his_verb': 'find',
                            'src': [2, 3]},
                           {'vendor': 'SequentialReader.get_metadata() / Info.read_metadata(uri, storage_id)',
                            'his_verb': 'find',
                            'src': [3]},
                           {'vendor': 'Recorder.record(storage_options, record_options) / ros2 bag record',
                            'his_verb': 'record',
                            'src': [1, 4]},
                           {'vendor': 'Player.play(storage_options, play_options) / burst(num_messages) / ros2 bag '
                                      'play',
                            'his_verb': 'replay',
                            'src': [1, 4]},
                           {'vendor': 'bag_rewrite(storage_options_list, output_options_yaml) / ros2 bag convert',
                            'his_verb': 'write',
                            'src': [1, 4]},
                           {'vendor': 'Reindexer.reindex(storage_options) / ros2 bag reindex',
                            'his_verb': 'other',
                            'src': [1, 5]},
                           {'vendor': '~/snapshot, ~/split_bagfile, ~/record, ~/stop, ~/pause, ~/resume services',
                            'his_verb': 'record',
                            'src': [1]}],
             'concepts': {'recording': 'A bag: `ros2 bag record` (or ~/record service) .. Ctrl-C / ~/stop service '
                                       'writes metadata.yaml; may split into many files [1]',
                          'episode': 'none [1]',
                          'chunk': 'Split files (FileInformation) at the bag level; MCAP storage plugin adds MCAP '
                                   'chunks inside each file [1][2]',
                          'clip': 'No span type; a clip is a convert/bag_rewrite with start/end time '
                                  '(StorageOptions.start_time_ns/end_time_ns) or a snapshot dump of the ring [1][2]',
                          'timeline': 'One receive-time axis per bag (sim time if use_sim_time); no cross-bag '
                                      'timeline, though Player accepts a list of StorageOptions to play several bags '
                                      'merged [1][4]'},
             'diagram': {'nodes': [{'id': 'graph', 'label': 'ROS 2 topics + services', 'kind': 'edge'},
                                   {'id': 'recorder', 'label': 'Recorder (snapshot ring optional)', 'kind': 'process'},
                                   {'id': 'bag', 'label': 'bag dir: .mcap files + metadata.yaml', 'kind': 'store'},
                                   {'id': 'player', 'label': 'Player', 'kind': 'process'},
                                   {'id': 'viewer', 'label': 'RViz / Foxglove / Lichtblick', 'kind': 'viewer'}],
                         'edges': [{'from': 'graph', 'to': 'recorder', 'label': 'ros2 bag record / Recorder.record'},
                                   {'from': 'recorder', 'to': 'bag', 'label': 'SequentialWriter.write / ~/snapshot'},
                                   {'from': 'bag', 'to': 'player', 'label': 'ros2 bag play / Player.play'},
                                   {'from': 'player', 'to': 'graph', 'label': 'republish + /clock'},
                                   {'from': 'bag', 'to': 'viewer', 'label': 'open .mcap'}]},
             'features': {'typed_schemas': {'v': 'yes',
                                            'note': 'Topic type + MessageDefinition stored in bag',
                                            'src': [2]},
                          'multi_timelines': {'v': 'partial',
                                              'note': 'Receive + send timestamps (Jazzy); sim time option',
                                              'src': [1, 3]},
                          'python_sdk': {'v': 'yes', 'note': 'rosbag2_py', 'src': [3]},
                          'events_spans': {'v': 'no', 'note': 'No event/annotation type', 'src': [1]},
                          'run_metadata': {'v': 'partial',
                                           'note': 'custom_data map + ros_distro in metadata.yaml',
                                           'src': [2]},
                          'attachments': {'v': 'no', 'note': 'No attachment API in rosbag2_py', 'src': [3]},
                          'ring_buffer': {'v': 'yes',
                                          'note': 'snapshot_mode keeps max_cache_size in memory',
                                          'src': [1]},
                          'event_capture': {'v': 'partial',
                                            'note': '~/snapshot dumps the ring on request; no post-window',
                                            'src': [1]},
                          'trigger_language': {'v': 'no', 'note': 'None', 'src': [1]},
                          'per_stream_rate': {'v': 'no', 'note': 'Topic include/exclude only', 'src': [4]},
                          'upload_on_demand': {'v': 'no', 'note': 'No upload', 'src': [1]},
                          'retention': {'v': 'partial', 'note': 'Split by size/duration; no TTL deletion', 'src': [1]},
                          'chunked_index': {'v': 'yes', 'note': 'Split files + MCAP chunk indexes', 'src': [1]},
                          'open_format': {'v': 'yes', 'note': 'MCAP default, sqlite3 alternative', 'src': [1]},
                          'device_timeline': {'v': 'no', 'note': 'None', 'src': [1]},
                          'signal_stats': {'v': 'partial', 'note': 'Per-topic message counts in metadata', 'src': [2]},
                          'query_language': {'v': 'partial', 'note': 'StorageFilter topics/regex only', 'src': [2]},
                          'tag_search': {'v': 'no', 'note': 'None', 'src': [1]},
                          'cross_session_timeline': {'v': 'partial',
                                                     'note': 'Play several bags merged; no catalog',
                                                     'src': [4]},
                          'clip_export': {'v': 'yes', 'note': 'ros2 bag convert with time/topic filters', 'src': [1]},
                          'viewer': {'v': 'no', 'note': 'None built in', 'src': [1]},
                          'layouts_as_data': {'v': 'no', 'note': 'n/a', 'src': [1]},
                          'live_and_history': {'v': 'no', 'note': 'n/a', 'src': [1]},
                          'multimodal': {'v': 'no', 'note': "n/a (viewer's job)", 'src': [1]},
                          'playback': {'v': 'yes',
                                       'note': 'Player republishes topics and service requests',
                                       'src': [1, 4]},
                          'recompute': {'v': 'partial',
                                        'note': 'Replay drives live nodes open-loop; no capture/compare',
                                        'src': [1]},
                          'determinism': {'v': 'partial',
                                          'note': '/clock publishing, burst; known drops on slow machines',
                                          'src': [1, 6]},
                          'derived_layers': {'v': 'no', 'note': 'None', 'src': [1]},
                          'episodes': {'v': 'no', 'note': 'None', 'src': [1]},
                          'edge_agent': {'v': 'partial',
                                         'note': 'Recorder node runs on robot; no fleet link',
                                         'src': [1]},
                          'fleet_registry': {'v': 'no', 'note': 'None', 'src': [1]},
                          'alerts': {'v': 'no', 'note': 'None', 'src': [1]},
                          'self_hostable': {'v': 'yes', 'note': 'Local only', 'src': [1]},
                          'open_source_core': {'v': 'yes', 'note': 'Apache-2.0', 'src': [1]}},
             'sources': [{'n': 1,
                          'title': 'rosbag2 README (jazzy)',
                          'url': 'https://github.com/ros2/rosbag2/blob/jazzy/README.md'},
                         {'n': 2,
                          'title': 'rosbag2_py _storage.pyi (jazzy)',
                          'url': 'https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_py/rosbag2_py/_storage.pyi'},
                         {'n': 3,
                          'title': 'rosbag2_py _writer.pyi / _reader.pyi / _info.pyi (jazzy)',
                          'url': 'https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_py/rosbag2_py/_writer.pyi'},
                         {'n': 4,
                          'title': 'rosbag2_py _transport.pyi (jazzy)',
                          'url': 'https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_py/rosbag2_py/_transport.pyi'},
                         {'n': 5,
                          'title': 'rosbag2_py _reindexer.pyi (jazzy)',
                          'url': 'https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_py/rosbag2_py/_reindexer.pyi'},
                         {'n': 6,
                          'title': 'Fast, accurate, robust replay in ROS 2 (discourse)',
                          'url': 'https://discourse.openrobotics.org/t/fast-accurate-robust-replay-in-ros2/30406'}],
             'uncertainties': 'pybind stubs name write() args arg0..arg3; topic_name/data/timestamp/send_timestamp are '
                              'inferred from tutorials. The jazzy-branch README now lists ~/record and ~/stop '
                              'services; whether these shipped in a Jazzy release (vs backported to the branch) not '
                              "checked. MCAP default 'since Iron' is from the vault note; README only says default is "
                              'mcap.',
             'short': 'rosbag2',
             'pseudocode': '"""ROS 2 rosbag2 (rosbag2_py + ros2 bag CLI) — domain model.\n'
                           '\n'
                           'Shape: a bag = directory of split storage files (MCAP by default since Iron, or sqlite3 '
                           '.db3)\n'
                           '+ metadata.yaml; topics (TopicMetadata) carry serialized messages with receive (and, '
                           'Jazzy,\n'
                           'send) timestamps; a Recorder subscribes live, a Player republishes; snapshot mode = '
                           'in-memory ring.\n'
                           '\n'
                           'Sources:\n'
                           '[1] https://github.com/ros2/rosbag2/blob/jazzy/README.md\n'
                           '[2] https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_py/rosbag2_py/_storage.pyi\n'
                           '[3] https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_py/rosbag2_py/_writer.pyi  (+ '
                           '_reader.pyi, _info.pyi)\n'
                           '[4] https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_py/rosbag2_py/_transport.pyi\n'
                           '[5] https://github.com/ros2/rosbag2/blob/jazzy/rosbag2_py/rosbag2_py/_reindexer.pyi\n'
                           '"""\n'
                           'from dataclasses import dataclass\n'
                           'from typing import Dict, List\n'
                           '@dataclass(frozen=True)\n'
                           'class StorageOptions:  # [2] where/how a bag is written\n'
                           '    uri: str\n'
                           '    storage_id: str  # "mcap" (default) | "sqlite3"\n'
                           '    max_bagfile_size: int\n'
                           '    max_bagfile_duration: int\n'
                           '    max_cache_size: int\n'
                           '    snapshot_mode: bool  # in-memory ring of max_cache_size [1]\n'
                           '    custom_data: Dict[str, str]\n'
                           '@dataclass(frozen=True)\n'
                           'class ConverterOptions:  # [2]\n'
                           '    input_serialization_format: str  # "cdr"\n'
                           '    output_serialization_format: str\n'
                           '@dataclass(frozen=True)\n'
                           'class TopicMetadata:  # [2] one typed stream\n'
                           '    id: int\n'
                           '    name: str\n'
                           '    type: str  # e.g. "sensor_msgs/msg/Image"\n'
                           '    serialization_format: str\n'
                           '    offered_qos_profiles: List[object]\n'
                           '    type_description_hash: str\n'
                           '@dataclass(frozen=True)\n'
                           'class MessageDefinition:  # [2] schema text stored in the bag\n'
                           '    topic_type: str\n'
                           '    encoding: str\n'
                           '    encoded_message_definition: str\n'
                           '    type_hash: str\n'
                           '@dataclass(frozen=True)\n'
                           'class FileInformation:  # [2] one split file of the bag\n'
                           '    path: str\n'
                           '    starting_time: object\n'
                           '    duration: object\n'
                           '    message_count: int\n'
                           '@dataclass(frozen=True)\n'
                           'class BagMetadata:  # [2] metadata.yaml\n'
                           '    version: int\n'
                           '    storage_identifier: str\n'
                           '    relative_file_paths: List[str]\n'
                           '    files: List["FileInformation"]\n'
                           '    starting_time: object\n'
                           '    duration: object\n'
                           '    message_count: int\n'
                           '    topics_with_message_count: List[object]  # TopicInformation(topic_metadata, '
                           'message_count)\n'
                           '    custom_data: Dict[str, str]\n'
                           '    ros_distro: str\n'
                           '@dataclass(frozen=True)\n'
                           'class RecordOptions:  # [4] what the Recorder subscribes to\n'
                           '    all_topics: bool\n'
                           '    topics: List[str]\n'
                           '    regex: str\n'
                           '    all_services: bool  # service request/response recording (Jazzy) [1]\n'
                           '    services: List[str]\n'
                           '    use_sim_time: bool\n'
                           '    compression_mode: str\n'
                           '@dataclass(frozen=True)\n'
                           'class PlayOptions:  # [4]\n'
                           '    rate: float\n'
                           '    start_offset: float\n'
                           '    loop: bool\n'
                           '    topics_to_filter: List[str]\n'
                           '    clock_publish_frequency: float\n'
                           '    publish_service_requests: bool\n'
                           '    start_paused: bool\n'
                           '\n'
                           '# --- rosbag2_py verbs ---\n'
                           'def SequentialWriter_open(writer, storage_options, converter_options): ...  # -> his verb: '
                           'record  # [3]\n'
                           'def SequentialWriter_create_topic(writer, topic_metadata): ...  # -> his verb: write  # '
                           '[3]\n'
                           'def SequentialWriter_write(writer, topic_name, data, recv_timestamp, send_timestamp=None): '
                           '...  # -> his verb: log  # [3] (pyi names args arg0..arg3)\n'
                           'def SequentialWriter_split_bagfile(writer): ...  # -> his verb: save  # [3]\n'
                           'def SequentialWriter_take_snapshot(writer): ...  # -> his verb: save (flush ring)  # '
                           '[1][3]\n'
                           'def SequentialWriter_close(writer): ...  # -> his verb: save  # [3]\n'
                           'def SequentialReader_open(reader, storage_options, converter_options): ...  # -> his verb: '
                           'load  # [3]\n'
                           'def SequentialReader_set_filter(reader, storage_filter): ...  # -> his verb: find  # '
                           '[2][3]\n'
                           'def SequentialReader_seek(reader, timestamp): ...  # -> his verb: find  # [3]\n'
                           'def SequentialReader_read_next(reader): ...  # -> his verb: load  (topic, data, '
                           'timestamp)  # [3]\n'
                           'def SequentialReader_get_metadata(reader): ...  # -> his verb: find  # [3]\n'
                           'def Info_read_metadata(info, uri, storage_id): ...  # -> his verb: find  # [3]\n'
                           'def Recorder_record(recorder, storage_options, record_options, '
                           'node_name="rosbag2_recorder"): ...  # -> his verb: record  # [4]\n'
                           'def Player_play(player, storage_options, play_options): ...  # -> his verb: replay  # [4]\n'
                           'def Player_burst(player, num_messages): ...  # -> his verb: replay  # [4]\n'
                           'def bag_rewrite(input_storage_options, output_options_yaml): ...  # -> his verb: write '
                           '(ros2 bag convert: merge/split/clip; pyi args arg0, arg1)  # [1][4]\n'
                           'def Reindexer_reindex(reindexer, storage_options): ...  # -> his verb: other (rebuild '
                           'metadata.yaml)  # [1][5]\n'
                           '# CLI: ros2 bag record | play | info | convert | reindex; services ~/snapshot '
                           '~/split_bagfile ~/record ~/stop [1]\n'},
 'sift': {'slug': 'sift',
          'name': 'Sift (sift-stack-py + Sift platform)',
          'url': 'https://www.siftstack.com',
          'one_line': 'Hosted telemetry platform for hardware testing: stream or import channel data per asset, review '
                      'it in Explore, and run CEL rules live and over runs to produce annotations and reports.',
          'model_shape': 'Asset x Channel time series, Runs as windows; Flows declared by IngestionConfig; CEL Rules '
                         '-> Annotations -> Reports',
          'status': 'active (sift-stack-py 0.28.0, Dec 2026)',
          'licence': 'Python client + sift_stream (Rust) MIT; platform closed SaaS',
          'open_source': 'partial',
          'copyable_whole': 'no',
          'copyable_note': 'Client and streaming buffer are MIT, but storage, rules engine and Explore viewer are '
                           'hosted only.',
          'cohesion': {'score': 4,
                       'note': 'Asset/Channel/Run hold from ingestion to Explore; spans switch to Annotation '
                               '(data_review|phase), checks to Rule/Report/Campaign.'},
          'maturity': {'score': 3,
                       'note': 'Founded ~2022 by ex-SpaceX; used by aerospace/defence; client pre-1.0 and API still '
                               'churning.'},
          'family_guess': 'asset-channel-run test telemetry',
          'types': [{'name': 'Asset',
                     'role': 'real or simulated system emitting telemetry; tags + metadata',
                     'src': [1, 2]},
                    {'name': 'Channel',
                     'role': 'one signal of an asset: data_type, unit, enum/bitfield',
                     'src': [1, 2]},
                    {'name': 'Run',
                     'role': 'bounded recording window over one or more assets; ad hoc runs cut from stored data',
                     'src': [1, 2]},
                    {'name': 'IngestionConfig', 'role': 'per-asset declaration of flows for streaming', 'src': [1, 2]},
                    {'name': 'FlowConfig / Flow',
                     'role': 'named group of channels sent together / one timestamped message of channel values',
                     'src': [1]},
                    {'name': 'Rule',
                     'role': 'CEL expression over channel references, live and/or on report; action = annotation or '
                             'webhook',
                     'src': [1, 4]},
                    {'name': 'Annotation',
                     'role': 'time span on asset/run, from a rule or a person; state open/failed/accepted',
                     'src': [1]},
                    {'name': 'Report', 'role': 'per-run summary of rule outcomes (num_open/failed/passed)', 'src': [1]},
                    {'name': 'CalculatedChannel',
                     'role': 'derived signal from an expression, originals untouched',
                     'src': [1, 2]},
                    {'name': 'Campaign', 'role': 'bundle of reports/annotations across runs', 'src': [1, 2]}],
          'functions': [{'vendor': 'ingestion.create_ingestion_config_streaming_client(ingestion_config, '
                                   'streaming_mode, run, disk_backup_policy)',
                         'his_verb': 'record',
                         'src': [1, 5]},
                        {'vendor': 'IngestionConfigStreamingClient.send(flow) / batch_send',
                         'his_verb': 'log',
                         'src': [1]},
                        {'vendor': 'IngestionConfigStreamingClient.attach_run / detach_run / finish',
                         'his_verb': 'record',
                         'src': [1]},
                        {'vendor': 'runs.create(create, assets) / runs.stop(run)', 'his_verb': 'record', 'src': [1]},
                        {'vendor': 'data_import.import_from_path(file_path, asset, run)',
                         'his_verb': 'upload',
                         'src': [1]},
                        {'vendor': 'channels.get_data(channels, run, start_time, end_time)',
                         'his_verb': 'load',
                         'src': [1]},
                        {'vendor': 'runs.find / assets.find / annotations.list_(...)', 'his_verb': 'find', 'src': [1]},
                        {'vendor': 'rules.create(RuleCreate(expression, channel_references, action, '
                                   'evaluate_on_live_data))',
                         'his_verb': 'other',
                         'src': [1, 3]},
                        {'vendor': 'reports.create_from_rules(name, run, rules, start_time, end_time)',
                         'his_verb': 'replay',
                         'src': [1, 4]},
                        {'vendor': 'annotations.create(AnnotationCreate)', 'his_verb': 'log', 'src': [1]},
                        {'vendor': 'data_export.export(output_format=CSV|PARQUET|SUN, runs, assets, start_time, '
                                   'stop_time, channels)',
                         'his_verb': 'download',
                         'src': [1]}],
          'concepts': {'recording': 'Run: started by runs.create / attach_run, ended by runs.stop; data with no run '
                                    'still lands on the asset [1]',
                       'episode': 'none [1]',
                       'chunk': 'Flow = one timestamped message of channel values; storage chunks not exposed [1]',
                       'clip': 'Annotation (start..end, data_review or phase); ad hoc Run cut from stored data; export '
                               'with start/stop [1][2]',
                       'timeline': "Yes per asset: channels live on the asset's continuous time axis and runs are "
                                   'windows on it, so several runs share one timeline [2]'},
          'diagram': {'nodes': [{'id': 'edge', 'label': 'sift_stream client (disk backup)', 'kind': 'edge'},
                                {'id': 'ingest', 'label': 'Sift ingest (IngestionConfig/Flows)', 'kind': 'cloud'},
                                {'id': 'store', 'label': 'Asset x Channel store, Runs', 'kind': 'store'},
                                {'id': 'rules', 'label': 'Rules (CEL) live + Reports', 'kind': 'process'},
                                {'id': 'explore', 'label': 'Explore', 'kind': 'viewer'}],
                      'edges': [{'from': 'edge', 'to': 'ingest', 'label': 'send(flow)'},
                                {'from': 'ingest', 'to': 'store', 'label': 'attach_run'},
                                {'from': 'ingest', 'to': 'rules', 'label': 'evaluate_on_live_data'},
                                {'from': 'store', 'to': 'rules', 'label': 'reports.create_from_rules'},
                                {'from': 'rules', 'to': 'explore', 'label': 'Annotation'},
                                {'from': 'store', 'to': 'explore', 'label': 'channels.get_data'}]},
          'features': {'typed_schemas': {'v': 'yes',
                                         'note': 'ChannelConfig data_type/unit/enum/bitfield declared in '
                                                 'IngestionConfig',
                                         'src': [1]},
                       'multi_timelines': {'v': 'no', 'note': 'one timestamp per flow', 'src': [1]},
                       'python_sdk': {'v': 'yes', 'note': 'sift-stack-py, MIT', 'src': [1]},
                       'events_spans': {'v': 'yes', 'note': 'Annotation start/end, type data_review|phase', 'src': [1]},
                       'run_metadata': {'v': 'yes', 'note': 'Run/Asset tags + metadata', 'src': [1]},
                       'attachments': {'v': 'yes', 'note': 'FileAttachmentsMixin on Asset and Run', 'src': [1]},
                       'ring_buffer': {'v': 'no',
                                       'note': 'disk backup is a send-retry buffer, not a last-N-seconds ring',
                                       'src': [1, 5]},
                       'event_capture': {'v': 'no', 'note': 'stores everything; no pre/post capture', 'src': [2]},
                       'trigger_language': {'v': 'yes', 'note': 'Rules in a CEL subset', 'src': [3]},
                       'per_stream_rate': {'v': 'no', 'note': 'no per-channel rate control seen', 'src': [1]},
                       'upload_on_demand': {'v': 'partial',
                                            'note': 'FILE_BACKUP mode writes locally and re-ingests later',
                                            'src': [1]},
                       'retention': {'v': 'unknown', 'note': 'no retention API found', 'src': [1]},
                       'chunked_index': {'v': 'unknown', 'note': 'storage internals not documented', 'src': [2]},
                       'open_format': {'v': 'no', 'note': 'proprietary store; export to CSV/Parquet', 'src': [1]},
                       'device_timeline': {'v': 'partial',
                                           'note': 'asset-level continuous data with runs as windows',
                                           'src': [2]},
                       'signal_stats': {'v': 'unknown', 'note': 'none seen in client', 'src': [1]},
                       'query_language': {'v': 'partial',
                                          'note': 'CEL for rules/calculated channels; resource find uses filters',
                                          'src': [1, 3]},
                       'tag_search': {'v': 'yes', 'note': 'find/list_ filter by tags and metadata', 'src': [1]},
                       'cross_session_timeline': {'v': 'yes',
                                                  'note': 'ad hoc runs and compare across runs on an asset',
                                                  'src': [2]},
                       'clip_export': {'v': 'yes',
                                       'note': 'data_export.export with start/stop and channel subset',
                                       'src': [1]},
                       'viewer': {'v': 'yes', 'note': 'Explore panels', 'src': [2]},
                       'layouts_as_data': {'v': 'partial',
                                           'note': 'Saved Exploration restores panels/layout; not code',
                                           'src': [2]},
                       'live_and_history': {'v': 'yes',
                                            'note': 'Explore shows live streams and runs; rules both',
                                            'src': [2, 4]},
                       'multimodal': {'v': 'partial',
                                      'note': 'time series + tables; images/3D not verified',
                                      'src': [2]},
                       'playback': {'v': 'no', 'note': 'no replay into the system', 'src': [2]},
                       'recompute': {'v': 'yes',
                                     'note': 'reports.rerun / create_from_rules re-evaluate rules over history',
                                     'src': [1]},
                       'determinism': {'v': 'no', 'note': 'n/a', 'src': [2]},
                       'derived_layers': {'v': 'yes',
                                          'note': 'Calculated channels and rule annotations stored beside raw',
                                          'src': [1, 2]},
                       'episodes': {'v': 'no', 'note': 'none', 'src': [1]},
                       'edge_agent': {'v': 'partial',
                                      'note': 'sift_stream client library, not a managed agent',
                                      'src': [5]},
                       'fleet_registry': {'v': 'partial', 'note': 'Asset list with tags', 'src': [1]},
                       'alerts': {'v': 'yes', 'note': 'Rule action WEBHOOK on live violation', 'src': [1, 4]},
                       'self_hostable': {'v': 'unknown',
                                         'note': 'on-prem offering not confirmed in sources read',
                                         'src': [2]},
                       'open_source_core': {'v': 'no', 'note': 'only clients open', 'src': [1]}},
          'sources': [{'n': 1,
                       'title': 'sift-stack-py 0.28.0 (PyPI wheel source, sift_client)',
                       'url': 'https://pypi.org/project/sift-stack-py/'},
                      {'n': 2,
                       'title': 'Sift docs — glossary',
                       'url': 'https://docs.siftstack.com/documentation/get-started/glossary'},
                      {'n': 3,
                       'title': 'Sift docs — expression syntax (CEL)',
                       'url': 'https://docs.siftstack.com/documentation/reference/expression-syntax'},
                      {'n': 4,
                       'title': 'Sift docs — rule settings (live vs report evaluation)',
                       'url': 'https://docs.siftstack.com/documentation/reference/rule-settings'},
                      {'n': 5, 'title': 'sift_stream crate', 'url': 'https://docs.rs/crate/sift_stream/'}],
          'uncertainties': 'Live-rule limits (≈1 kHz total) and live/report semantics come from search summaries of '
                           '[4], not read in full; self-hosting/on-prem not verified; storage chunking and per-signal '
                           'stats unknown.',
          'short': 'Sift',
          'pseudocode': '"""Sift (siftstack.com) -- hardware-test telemetry: stream, review, rule-check.\n'
                        '\n'
                        'Shape: Asset (the machine) x Channel (one signal) over time; Run = bounded window; data '
                        'arrives as Flows\n'
                        '(named groups of channel values) declared in an IngestionConfig; Rules (CEL subset) run live '
                        'and over a\n'
                        "Run's history and write Annotations (time spans); Reports summarise rules per Run.\n"
                        'Sources:\n'
                        '[1] https://pypi.org/project/sift-stack-py/  (0.28.0 wheel, MIT: sift_client/sift_types/*, '
                        'sift_client/resources/*)\n'
                        '[2] https://docs.siftstack.com/documentation/get-started/glossary\n'
                        '[3] https://docs.siftstack.com/documentation/reference/expression-syntax\n'
                        '[4] https://docs.siftstack.com/documentation/reference/rule-settings\n'
                        '[5] https://docs.rs/crate/sift_stream/\n'
                        '"""\n'
                        'from dataclasses import dataclass\n'
                        'from datetime import datetime\n'
                        'from typing import Any, Optional\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Asset:                    # [1] a real or simulated system emitting telemetry\n'
                        '    name: str\n'
                        '    tags: list\n'
                        '    metadata: dict\n'
                        '    is_archived: bool\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Channel:                  # [1] one signal of one asset\n'
                        '    name: str\n'
                        '    data_type: str              # ChannelDataType\n'
                        '    unit: str\n'
                        '    asset_id: str\n'
                        '    enum_types: dict\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Run:                      # [1] bounded recording window; can span several assets\n'
                        '    name: str\n'
                        '    start_time: Optional[datetime]\n'
                        '    stop_time: Optional[datetime]\n'
                        '    asset_ids: list\n'
                        '    is_adhoc: bool              # ad hoc run = window cut from data already stored [2]\n'
                        '    tags: list\n'
                        '    metadata: dict\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class FlowConfig:               # [1] declared group of channels sent together\n'
                        '    name: str\n'
                        '    channels: list              # list["ChannelConfig"]\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class IngestionConfig:          # [1] per-asset schema for streaming\n'
                        '    asset_id: str\n'
                        '    client_key: str\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Flow:                     # [1] one timestamped message of channel values\n'
                        '    flow: str\n'
                        '    timestamp: datetime\n'
                        '    channel_values: list        # list["ChannelValue"]\n'
                        '    run_id: Optional[str]\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Rule:                     # [1][4] CEL expression over channel references\n'
                        '    name: str\n'
                        '    expression: Optional[str]\n'
                        '    channel_references: Optional[list]\n'
                        '    action: Optional[Any]       # RuleAction: ANNOTATION | WEBHOOK\n'
                        '    evaluate_on_live_data: bool\n'
                        '    asset_ids: Optional[list]\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Annotation:               # [1] typed time span (data_review | phase), maybe from a '
                        'rule\n'
                        '    name: str\n'
                        '    start_time: datetime\n'
                        '    end_time: datetime\n'
                        '    annotation_type: str\n'
                        '    asset_ids: list\n'
                        '    run_id: Optional[str]\n'
                        '    state: Optional[str]        # open | failed | accepted\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Report:                   # [1] rule summaries for one run\n'
                        '    run_id: str\n'
                        '    name: str\n'
                        '    summaries: list             # list["ReportRuleSummary"]: num_open/num_failed/num_passed\n'
                        '\n'
                        '# sift_client: SiftClient.async_.ingestion.create_ingestion_config_streaming_client\n'
                        'def create_ingestion_config_streaming_client(ingestion_config, streaming_mode, run=None, '
                        'disk_backup_policy=None): ...  # -> his verb: record  # [1][5]\n'
                        '# sift_client: IngestionConfigStreamingClient.send\n'
                        'def send(flow): ...  # -> his verb: log  # [1]\n'
                        '# sift_client: client.runs.create / client.runs.stop\n'
                        'def runs_create(create, assets=None, associate_new_data=False): ...  # -> his verb: record  # '
                        '[1]\n'
                        '# sift_client: client.data_import.import_from_path\n'
                        'def data_import_import_from_path(file_path, asset=None, run=None, run_name=None): ...  # -> '
                        'his verb: upload  # [1]\n'
                        '# sift_client: client.channels.get_data\n'
                        'def channels_get_data(channels, run=None, start_time=None, end_time=None): ...  # -> his '
                        'verb: load  # [1]\n'
                        '# sift_client: client.runs.find / list_\n'
                        'def runs_find(**filters): ...  # -> his verb: find  # [1]\n'
                        '# sift_client: client.rules.create\n'
                        'def rules_create(create, override_expression_validation=True): ...  # -> his verb: other  # '
                        '[1][3]\n'
                        "# sift_client: client.reports.create_from_rules (evaluate rules over a run's history)\n"
                        'def reports_create_from_rules(name, run=None, rules=None, start_time=None, end_time=None): '
                        '...  # -> his verb: replay  # [1][4]\n'
                        '# sift_client: client.annotations.create\n'
                        'def annotations_create(create): ...  # -> his verb: log  # [1]\n'
                        '# sift_client: client.data_export.export\n'
                        'def data_export_export(output_format, runs=None, assets=None, start_time=None, '
                        'stop_time=None, channels=None): ...  # -> his verb: download  # [1]\n'},
 'thingsboard': {'slug': 'thingsboard',
                 'name': 'ThingsBoard CE (IoT platform)',
                 'url': 'https://thingsboard.io',
                 'one_line': 'Open-source IoT platform: devices push key-value telemetry and attributes over '
                             'MQTT/HTTP/CoAP; a rule engine turns messages into alarms and actions; JSON dashboards '
                             'plot it.',
                 'model_shape': 'entity (device/asset, profile) x key -> timeseries (ts, value) + scoped attributes; '
                                'rule chains -> alarms (originator+type span)',
                 'status': 'active (CE on GitHub master, frequent releases; PE commercial)',
                 'licence': 'CE Apache-2.0; Professional Edition and Cloud commercial; tb-mqtt-client Apache-2.0',
                 'open_source': 'yes',
                 'copyable_whole': 'yes',
                 'copyable_note': 'CE runs edge-to-dashboard self-hosted (Docker; PostgreSQL / Cassandra / '
                                  'TimescaleDB); no robot-specific pieces (no 3D, no images/video timeline, no bags).',
                 'cohesion': {'score': 4,
                              'note': 'Entity + key + ts runs from device MQTT through rule engine, storage, REST and '
                                      'widgets; alarms and attributes are separate but same entity ids.'},
                 'maturity': {'score': 5,
                              'note': 'Since 2016, large OSS install base, stable v1 device API, 18k+ GitHub stars.'},
                 'family_guess': 'device-key-timeseries IoT (entity-attribute-telemetry + rule engine)',
                 'types': [{'name': 'Device / Asset',
                            'role': 'entity with name, type, label, profile; assets group devices in relations',
                            'src': [3]},
                           {'name': 'TsKvEntry',
                            'role': 'one timeseries point: ts (ms) + key + value (string/bool/long/double/JSON)',
                            'src': [3, 4]},
                           {'name': 'AttributeKvEntry',
                            'role': 'latest key-value in CLIENT_SCOPE / SERVER_SCOPE / SHARED_SCOPE',
                            'src': [2]},
                           {'name': 'Alarm',
                            'role': 'type + originator, severity, acknowledged/cleared, startTs/endTs/ackTs/clearTs, '
                                    'details, propagate',
                            'src': [3, 5]},
                           {'name': 'RuleChain',
                            'role': 'graph of rule nodes processing every incoming message; root chain per '
                                    'tenant/profile',
                            'src': [3]},
                           {'name': 'RuleNode',
                            'role': 'filter/enrich/transform/action step with JSON configuration (TBEL/JS scripts)',
                            'src': [3]},
                           {'name': 'Dashboard',
                            'role': 'title + JSON configuration of widgets and layouts',
                            'src': [3]},
                           {'name': 'DeviceProfile',
                            'role': 'per device type: transport, alarm rules, default rule chain',
                            'src': [5]}],
                 'functions': [{'vendor': 'TBDeviceMqttClient.send_telemetry(telemetry, quality_of_service, timeout)',
                                'his_verb': 'log',
                                'src': [1]},
                               {'vendor': 'TBDeviceMqttClient.send_attributes(attributes)',
                                'his_verb': 'log',
                                'src': [1]},
                               {'vendor': 'TBGatewayMqttClient.gw_send_telemetry(device, telemetry)',
                                'his_verb': 'log',
                                'src': [1]},
                               {'vendor': 'POST '
                                          '/api/plugins/telemetry/{entityType}/{entityId}/timeseries/{scope}/{ttl}',
                                'his_verb': 'save',
                                'src': [2]},
                               {'vendor': 'GET '
                                          '/api/plugins/telemetry/{entityType}/{entityId}/values/timeseries?keys&startTs&endTs&interval&agg&limit&orderBy',
                                'his_verb': 'find',
                                'src': [2]},
                               {'vendor': 'DELETE /api/plugins/telemetry/{entityType}/{entityId}/timeseries/delete',
                                'his_verb': 'other',
                                'src': [2]},
                               {'vendor': 'POST /api/alarm, /api/alarm/{alarmId}/ack, /clear',
                                'his_verb': 'log',
                                'src': [6]},
                               {'vendor': 'dashboards / widgets', 'his_verb': 'view', 'src': [3]}],
                 'concepts': {'recording': 'none: telemetry is a continuous per-entity key series [4]',
                              'episode': 'none',
                              'chunk': 'storage-level only: TimescaleDB chunk_time_interval (default 7 days) or '
                                       'Cassandra partitions [7]',
                              'clip': 'Alarm startTs..endTs on an originator; startTs/endTs range in queries [3][2]',
                              'timeline': 'one time axis per entity/key, queryable across devices via entity queries; '
                                          'no sessions to merge [2]'},
                 'diagram': {'nodes': [{'id': 'dev', 'label': 'device / gateway (tb-mqtt-client)', 'kind': 'edge'},
                                       {'id': 'transport', 'label': 'MQTT/HTTP/CoAP transport', 'kind': 'process'},
                                       {'id': 'rules', 'label': 'Rule engine (rule chains)', 'kind': 'process'},
                                       {'id': 'db', 'label': 'ts_kv store (SQL/Cassandra/Timescale)', 'kind': 'store'},
                                       {'id': 'alarms', 'label': 'Alarms', 'kind': 'store'},
                                       {'id': 'ui', 'label': 'Dashboards / widgets', 'kind': 'viewer'}],
                             'edges': [{'from': 'dev', 'to': 'transport', 'label': 'send_telemetry / send_attributes'},
                                       {'from': 'transport', 'to': 'rules', 'label': 'POST_TELEMETRY_REQUEST msg'},
                                       {'from': 'rules', 'to': 'db', 'label': 'save timeseries node'},
                                       {'from': 'rules', 'to': 'alarms', 'label': 'create/clear alarm node'},
                                       {'from': 'db',
                                        'to': 'ui',
                                        'label': 'values/timeseries, websocket subscriptions'},
                                       {'from': 'alarms', 'to': 'ui', 'label': 'alarm widgets'}]},
                 'features': {'typed_schemas': {'v': 'partial',
                                                'note': 'primitive value types per key; no message schemas',
                                                'src': [4]},
                              'multi_timelines': {'v': 'no', 'note': 'single ts per point', 'src': [3]},
                              'python_sdk': {'v': 'yes',
                                             'note': 'tb-mqtt-client device + gateway clients; tb-rest-client',
                                             'src': [1]},
                              'events_spans': {'v': 'yes',
                                               'note': 'Alarm with startTs/endTs, ack/clear, comments',
                                               'src': [3, 5]},
                              'run_metadata': {'v': 'partial',
                                               'note': 'attributes and profile per device; no run header',
                                               'src': [2]},
                              'attachments': {'v': 'no',
                                              'note': 'OTA packages only, not recording attachments',
                                              'src': [3]},
                              'ring_buffer': {'v': 'no', 'note': 'client has a send queue only', 'src': [1]},
                              'event_capture': {'v': 'no', 'note': 'none', 'src': []},
                              'trigger_language': {'v': 'yes',
                                                   'note': 'rule chains with TBEL/JS script nodes; alarm rules in '
                                                           'profiles',
                                                   'src': [3, 5]},
                              'per_stream_rate': {'v': 'partial',
                                                  'note': 'rate limits per device/tenant, not per key fidelity',
                                                  'src': [1]},
                              'upload_on_demand': {'v': 'no', 'note': 'push only', 'src': [1]},
                              'retention': {'v': 'yes',
                                            'note': 'TS_KV_TTL global, per-save {ttl} endpoint',
                                            'src': [2, 7]},
                              'chunked_index': {'v': 'yes',
                                                'note': 'TimescaleDB chunks / Cassandra partitions',
                                                'src': [7]},
                              'open_format': {'v': 'partial', 'note': 'open DB schema, but no file format', 'src': [7]},
                              'device_timeline': {'v': 'partial',
                                                  'note': 'timeseries widgets per entity; no coverage view',
                                                  'src': [4]},
                              'signal_stats': {'v': 'partial',
                                               'note': 'query-time agg (AVG/MIN/MAX/SUM/COUNT) by interval',
                                               'src': [2]},
                              'query_language': {'v': 'partial',
                                                 'note': 'entity data query with key filters, not a text language',
                                                 'src': [2]},
                              'tag_search': {'v': 'partial',
                                             'note': 'filter entities by type/profile/attributes',
                                             'src': [2]},
                              'cross_session_timeline': {'v': 'yes',
                                                         'note': 'continuous per-entity series, no sessions',
                                                         'src': [4]},
                              'clip_export': {'v': 'partial',
                                              'note': 'widget CSV/XLS export of a time window',
                                              'src': []},
                              'viewer': {'v': 'yes', 'note': 'dashboards with widget library', 'src': [3]},
                              'layouts_as_data': {'v': 'yes',
                                                  'note': 'Dashboard.configuration JSON import/export',
                                                  'src': [3]},
                              'live_and_history': {'v': 'yes',
                                                   'note': 'same widgets switch realtime/history window',
                                                   'src': [4]},
                              'multimodal': {'v': 'partial',
                                             'note': 'charts, maps, images; no 3D/point clouds',
                                             'src': []},
                              'playback': {'v': 'no', 'note': 'none', 'src': []},
                              'recompute': {'v': 'partial',
                                            'note': 'calculated fields/rule nodes only on new data',
                                            'src': []},
                              'determinism': {'v': 'no', 'note': 'none', 'src': []},
                              'derived_layers': {'v': 'yes',
                                                 'note': 'rule nodes save derived timeseries beside raw keys',
                                                 'src': [3]},
                              'episodes': {'v': 'no', 'note': 'none', 'src': []},
                              'edge_agent': {'v': 'partial',
                                             'note': 'IoT Gateway and ThingsBoard Edge; no robot agent',
                                             'src': [1]},
                              'fleet_registry': {'v': 'yes',
                                                 'note': 'devices, assets, profiles, customers, relations',
                                                 'src': [3]},
                              'alerts': {'v': 'yes', 'note': 'alarm rules + notification center', 'src': [5]},
                              'self_hostable': {'v': 'yes', 'note': 'Docker/K8s self-host', 'src': [7]},
                              'open_source_core': {'v': 'yes', 'note': 'CE Apache-2.0', 'src': [3]}},
                 'sources': [{'n': 1,
                              'title': 'tb-mqtt-client 1.13.14 (PyPI wheel source)',
                              'url': 'https://pypi.org/project/tb-mqtt-client/'},
                             {'n': 2,
                              'title': 'ThingsBoard TelemetryController.java',
                              'url': 'https://github.com/thingsboard/thingsboard/blob/master/application/src/main/java/org/thingsboard/server/controller/TelemetryController.java'},
                             {'n': 3,
                              'title': 'ThingsBoard common/data entities (Alarm, Device, RuleChain, RuleNode, '
                                       'Dashboard)',
                              'url': 'https://github.com/thingsboard/thingsboard/tree/master/common/data/src/main/java/org/thingsboard/server/common/data'},
                             {'n': 4,
                              'title': 'ThingsBoard docs: Telemetry',
                              'url': 'https://thingsboard.io/docs/user-guide/telemetry/'},
                             {'n': 5,
                              'title': 'ThingsBoard docs: Alarms',
                              'url': 'https://thingsboard.io/docs/user-guide/alarms/'},
                             {'n': 6,
                              'title': 'ThingsBoard AlarmController.java',
                              'url': 'https://github.com/thingsboard/thingsboard/blob/master/application/src/main/java/org/thingsboard/server/controller/AlarmController.java'},
                             {'n': 7,
                              'title': 'ThingsBoard thingsboard.yml (DATABASE_TS_TYPE, TS_KV_TTL, timescale '
                                       'chunk_time_interval)',
                              'url': 'https://github.com/thingsboard/thingsboard/blob/master/application/src/main/resources/thingsboard.yml'}],
                 'uncertainties': 'Calculated fields, CSV export and multimodal widget claims come from general '
                                  'knowledge, not a page read this session (src left empty). DeviceProfile fields not '
                                  'read. Star count approximate. AttributeKvEntry field names (lastUpdateTs) not read '
                                  'from source.',
                 'short': 'ThingsBoard',
                 'pseudocode': '"""ThingsBoard CE (Apache-2.0 IoT platform) - domain model.\n'
                               '\n'
                               'Shape: entity (Device | Asset, typed by profile) x key -> timeseries of (ts, value) '
                               'plus attributes\n'
                               '(latest k/v in CLIENT/SERVER/SHARED scope); a rule chain of rule nodes turns incoming '
                               'messages into\n'
                               'Alarms (originator + type span: startTs..endTs, ack/clear) and actions; dashboards are '
                               'JSON.\n'
                               'No recording/episode/file noun.\n'
                               '\n'
                               '[1] https://pypi.org/project/tb-mqtt-client/ (1.13.14: tb_device_mqtt.py, '
                               'tb_gateway_mqtt.py)\n'
                               '[2] https://github.com/thingsboard/thingsboard '
                               'application/.../controller/TelemetryController.java\n'
                               '[3] https://github.com/thingsboard/thingsboard common/data/.../alarm/Alarm.java, '
                               'Device.java, rule/*.java, Dashboard.java\n'
                               '[4] https://thingsboard.io/docs/user-guide/telemetry/\n'
                               '[5] https://thingsboard.io/docs/user-guide/alarms/\n'
                               '"""\n'
                               'from dataclasses import dataclass\n'
                               'from typing import List, Optional, Union\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class Device:  # [3] Device.java (Asset has the same shape with assetProfileId)\n'
                               '    name: str\n'
                               '    type: str\n'
                               '    label: Optional[str]\n'
                               '    deviceProfileId: str\n'
                               '    customerId: Optional[str]\n'
                               '    firmwareId: Optional[str]\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class TsKvEntry:  # [3][4] one timeseries point: BasicTsKvEntry(ts, kv)\n'
                               '    ts: int  # epoch ms\n'
                               '    key: str\n'
                               '    value: Union[str, bool, int, float, dict]\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class AttributeKvEntry:  # [2][4] latest value, scope CLIENT_SCOPE | SERVER_SCOPE | '
                               'SHARED_SCOPE\n'
                               '    key: str\n'
                               '    value: Union[str, bool, int, float, dict]\n'
                               '    lastUpdateTs: int\n'
                               '    scope: str\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class Alarm:  # [3] Alarm.java - unique per (originator, type) while active\n'
                               '    type: str\n'
                               '    originator: str  # EntityId\n'
                               '    severity: str  # CRITICAL | MAJOR | MINOR | WARNING | INDETERMINATE\n'
                               '    acknowledged: bool\n'
                               '    cleared: bool\n'
                               '    startTs: int\n'
                               '    endTs: int\n'
                               '    ackTs: int\n'
                               '    clearTs: int\n'
                               '    details: dict\n'
                               '    propagate: bool\n'
                               '    assigneeId: Optional[str]\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class RuleChain:  # [3]\n'
                               '    name: str\n'
                               '    type: str\n'
                               '    firstRuleNodeId: str\n'
                               '    root: bool\n'
                               '    debugMode: bool\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class RuleNode:  # [3] filter/enrichment/transform/action node (scripts in TBEL or '
                               'JS)\n'
                               '    ruleChainId: str\n'
                               '    type: str\n'
                               '    name: str\n'
                               '    queueName: str\n'
                               '    configuration: dict\n'
                               '\n'
                               '\n'
                               '@dataclass(frozen=True)\n'
                               'class Dashboard:  # [3] layout + widgets as JSON configuration\n'
                               '    title: str\n'
                               '    configuration: dict\n'
                               '    assignedCustomers: List[str]\n'
                               '\n'
                               '\n'
                               '# --- device side (tb_device_mqtt.TBDeviceMqttClient) ---\n'
                               'def TBDeviceMqttClient_send_telemetry(telemetry, quality_of_service=None, timeout=5): '
                               '...  # {"ts", "values"} to v1/devices/me/telemetry -> his verb: log [1][4]\n'
                               'def TBDeviceMqttClient_send_attributes(attributes, quality_of_service=None, '
                               'timeout=5): ...  # -> his verb: log [1]\n'
                               'def TBDeviceMqttClient_request_attributes(client_keys=None, shared_keys=None, '
                               'callback=None): ...  # -> his verb: load [1]\n'
                               'def TBGatewayMqttClient_gw_send_telemetry(device, telemetry, quality_of_service=1): '
                               '...  # many devices via one gateway -> his verb: log [1]\n'
                               '# --- REST (/api/plugins/telemetry) ---\n'
                               'def get_timeseries(entityType, entityId, keys, startTs, endTs, interval=0, limit=100, '
                               'agg="NONE", orderBy="DESC"): ...  # GET .../values/timeseries -> his verb: find [2]\n'
                               'def save_timeseries_with_ttl(entityType, entityId, scope, ttl, body): ...  # POST '
                               '.../timeseries/{scope}/{ttl} -> his verb: save [2]\n'
                               'def delete_timeseries(entityType, entityId, keys, startTs=None, endTs=None, '
                               'deleteAllDataForKeys=False): ...  # -> his verb: other [2]\n'
                               'def save_alarm(alarm): ...  # POST /api/alarm (or Create Alarm rule node) -> his verb: '
                               'log (span) [5]\n'},
 'transitive': {'slug': 'transitive',
                'name': 'Transitive Robotics (MQTTSync + capabilities, v2.0)',
                'url': 'https://transitiverobotics.com',
                'one_line': 'Open-source full-stack robotics framework: a namespaced JSON state tree synced '
                            'robot<->cloud<->browser over MQTT retained topics, packaged as capabilities, with opt-in '
                            'ClickHouse history, Grafana and Alertmanager since 2.0.',
                'model_shape': 'one namespaced last-known-state JSON tree (org/device/capability/version/...) over '
                               'MQTT; opt-in per-topic history rows (Timestamp, TopicParts, Payload) in ClickHouse',
                'status': 'active (2.0 released Apr 2026; core repo pushed 2026-12-07)',
                'licence': 'core + transitive-utils Apache-2.0; several capabilities (WebRTC video, teleop) commercial',
                'open_source': 'partial',
                'copyable_whole': 'partial',
                'copyable_note': 'Self-host the whole core (Mosquitto, Mongo, ClickHouse, Grafana, portal, robot '
                                 'agent) via Docker; paid capabilities like video/teleop are not open.',
                'cohesion': {'score': 4,
                             'note': 'The topic path is the single noun from robot agent through MQTTSync, ClickHouse '
                                     'TopicParts and queryHistory; it switches to Grafana/Alertmanager vocab for '
                                     'dashboards and alerts.'},
                'maturity': {'score': 3,
                             'note': 'Small team, ~150 stars, steady since ~2020; 2.0 history layer is months old.'},
                'family_guess': 'synced state tree (last-known value) + opt-in time-series history',
                'types': [{'name': 'Topic',
                           'role': '/orgId/deviceId/capabilityScope/capabilityName/capabilityVersion/... path into the '
                                   'shared tree',
                           'src': [4]},
                          {'name': 'MqttSyncValue',
                           'role': 'any JSON value at a topic, stored as an MQTT retained message',
                           'src': [1, 4]},
                          {'name': 'MqttSync',
                           'role': 'sync client used identically on robot, cloud and web; owns data, publish queue, '
                                   'RPC',
                           'src': [1]},
                          {'name': 'DataCache',
                           'role': 'local mirror of the tree; update(key, value) dedups and publishes',
                           'src': [1, 4]},
                          {'name': 'MqttSyncMigration',
                           'role': 'transform state when a capability version changes',
                           'src': [1]},
                          {'name': 'MqttSyncHistoryQuery',
                           'role': 'topic, since/until, path, agg, bins, limit over stored history',
                           'src': [1]},
                          {'name': 'mqtt_history row',
                           'role': 'ClickHouse MergeTree: Timestamp DateTime64(6), TopicParts, OrgId, DeviceId, '
                                   'Payload',
                           'src': [2]},
                          {'name': 'Capability',
                           'role': 'full-stack package (robot + cloud + web component), versioned, sandboxed, '
                                   'OTA-updated',
                           'src': [5]}],
                'functions': [{'vendor': 'mqttSync.data.update(key, value)', 'his_verb': 'log', 'src': [1, 4]},
                              {'vendor': 'mqttSync.publish(topic, options)', 'his_verb': 'log', 'src': [1]},
                              {'vendor': 'mqttSync.subscribe(topic, callback)', 'his_verb': 'view', 'src': [1, 4]},
                              {'vendor': 'mqttSync.setThrottle(delay)', 'his_verb': 'other', 'src': [1]},
                              {'vendor': 'mqttSync.requestHistoryStorage(topic, ttl)',
                               'his_verb': 'record',
                               'src': [1, 3]},
                              {'vendor': 'mqttSync.queryHistory(MqttSyncHistoryQuery)', 'his_verb': 'find', 'src': [1]},
                              {'vendor': 'clickhouse.queryMQTTHistory({topicSelector, since})',
                               'his_verb': 'find',
                               'src': [2, 3]},
                              {'vendor': 'mqttSync.clear(prefixes)', 'his_verb': 'other', 'src': [1]}],
                'concepts': {'recording': 'none: state is continuous; requestHistoryStorage(topic, ttl) turns on '
                                          'history for a topic subtree, no start/stop [1][3]',
                             'episode': 'none',
                             'chunk': 'ClickHouse daily partitions (PARTITION BY toYYYYMMDD(Timestamp)) of one '
                                      'mqtt_history table [2]',
                             'clip': 'a since/until window in queryHistory; no stored span type [1]',
                             'timeline': 'yes in effect: one mqtt_history table ordered by (OrgId, Timestamp, '
                                         'TopicParts) across all devices and capabilities [2]'},
                'diagram': {'nodes': [{'id': 'robot', 'label': 'robot agent + capability (MqttSync)', 'kind': 'edge'},
                                      {'id': 'broker', 'label': 'Mosquitto retained store', 'kind': 'store'},
                                      {'id': 'm2c', 'label': 'MQTT2ClickHouse service', 'kind': 'process'},
                                      {'id': 'ch', 'label': 'ClickHouse mqtt_history', 'kind': 'store'},
                                      {'id': 'web', 'label': 'web components / portal', 'kind': 'viewer'},
                                      {'id': 'graf', 'label': 'Grafana + Alertmanager', 'kind': 'viewer'}],
                            'edges': [{'from': 'robot', 'to': 'broker', 'label': 'data.update / publish'},
                                      {'from': 'broker', 'to': 'web', 'label': 'subscribe (live state)'},
                                      {'from': 'broker', 'to': 'm2c', 'label': 'requestHistoryStorage(topic, ttl)'},
                                      {'from': 'm2c', 'to': 'ch', 'label': 'batch insert'},
                                      {'from': 'ch', 'to': 'graf', 'label': 'queryMQTTHistory / SQL'},
                                      {'from': 'ch', 'to': 'web', 'label': 'queryHistory'}]},
                'features': {'typed_schemas': {'v': 'no',
                                               'note': 'untyped JSON values; Payload stored as string',
                                               'src': [1, 2]},
                             'multi_timelines': {'v': 'no', 'note': 'one Timestamp column', 'src': [2]},
                             'python_sdk': {'v': 'no',
                                            'note': 'SDK is JavaScript (@transitive-sdk); robots can use any MQTT '
                                                    'client',
                                            'src': [1]},
                             'events_spans': {'v': 'no', 'note': 'no span type; alerts via Alertmanager', 'src': [6]},
                             'run_metadata': {'v': 'partial',
                                              'note': 'capability name/version in every topic path',
                                              'src': [4]},
                             'attachments': {'v': 'no', 'note': 'none', 'src': []},
                             'ring_buffer': {'v': 'no', 'note': 'none', 'src': []},
                             'event_capture': {'v': 'no', 'note': 'none', 'src': []},
                             'trigger_language': {'v': 'partial',
                                                  'note': 'Alertmanager/Grafana rules (PromQL-style), not native',
                                                  'src': [6]},
                             'per_stream_rate': {'v': 'partial',
                                                 'note': 'setThrottle is per MqttSync client, not per topic',
                                                 'src': [1]},
                             'upload_on_demand': {'v': 'no', 'note': 'state syncs live; no edge store', 'src': [4]},
                             'retention': {'v': 'yes',
                                           'note': 'TTL in days per topic selector, default 30',
                                           'src': [2, 3]},
                             'chunked_index': {'v': 'yes',
                                               'note': 'ClickHouse MergeTree, daily partitions, bloom indexes',
                                               'src': [2]},
                             'open_format': {'v': 'yes',
                                             'note': 'open MQTT topics + ClickHouse table schema in source',
                                             'src': [2, 4]},
                             'device_timeline': {'v': 'partial',
                                                 'note': 'Grafana panels over history; no coverage view',
                                                 'src': [6]},
                             'signal_stats': {'v': 'partial',
                                              'note': 'query-time agg/bins, not computed at ingest',
                                              'src': [1]},
                             'query_language': {'v': 'yes',
                                                'note': 'ClickHouse SQL plus topic-selector wildcards',
                                                'src': [2]},
                             'tag_search': {'v': 'no', 'note': 'topic path only', 'src': [4]},
                             'cross_session_timeline': {'v': 'yes',
                                                        'note': 'one table across devices and time',
                                                        'src': [2]},
                             'clip_export': {'v': 'no', 'note': 'none', 'src': []},
                             'viewer': {'v': 'yes', 'note': 'portal web components and Grafana', 'src': [5, 6]},
                             'layouts_as_data': {'v': 'partial',
                                                 'note': 'Grafana dashboard templates in repo',
                                                 'src': [5]},
                             'live_and_history': {'v': 'partial',
                                                  'note': 'live via MqttSync, history via Grafana; separate views',
                                                  'src': [4, 6]},
                             'multimodal': {'v': 'partial',
                                            'note': 'video via paid capability; plots in Grafana',
                                            'src': [6]},
                             'playback': {'v': 'no',
                                          'note': 'only a tiny separate mcap-play-ros script repo',
                                          'src': []},
                             'recompute': {'v': 'no', 'note': 'none', 'src': []},
                             'determinism': {'v': 'no', 'note': 'none', 'src': []},
                             'derived_layers': {'v': 'no', 'note': 'none', 'src': []},
                             'episodes': {'v': 'no', 'note': 'none', 'src': []},
                             'edge_agent': {'v': 'yes',
                                            'note': 'robot-agent with local MQTT bridge, sandboxed capabilities',
                                            'src': [5]},
                             'fleet_registry': {'v': 'yes', 'note': 'devices per org in portal/Mongo', 'src': [5]},
                             'alerts': {'v': 'yes', 'note': 'Alertmanager since 2.0', 'src': [6]},
                             'self_hostable': {'v': 'yes', 'note': 'Docker self-hosting documented', 'src': [5]},
                             'open_source_core': {'v': 'yes', 'note': 'Apache-2.0', 'src': [5]}},
                'sources': [{'n': 1,
                             'title': 'transitive-utils MqttSync.d.ts / DataCache.d.ts',
                             'url': 'https://github.com/transitiverobotics/transitive-utils/blob/main/common/MqttSync.d.ts'},
                            {'n': 2,
                             'title': 'transitive-utils clickhouse/index.js',
                             'url': 'https://github.com/transitiverobotics/transitive-utils/blob/main/clickhouse/index.js'},
                            {'n': 3,
                             'title': 'MQTT2ClickHouse service README',
                             'url': 'https://github.com/transitiverobotics/transitive/blob/main/cloud/clickhouse/service/README.md'},
                            {'n': 4,
                             'title': 'Transitive docs: MQTTSync',
                             'url': 'https://transitiverobotics.com/docs/learn/mqttsync/'},
                            {'n': 5,
                             'title': 'transitive repo README',
                             'url': 'https://github.com/transitiverobotics/transitive'},
                            {'n': 6,
                             'title': "What's new in Transitive 2.0 (ROS Discourse, Apr 2026)",
                             'url': 'https://discourse.openrobotics.org/t/whats-new-in-transitive-2-0-clickhouse-db-storage-grafana-visualizations-alerting/53995'}],
                'uncertainties': 'Alertmanager rule format and Grafana provisioning not read. Which capabilities are '
                                 'commercial vs open was not checked per capability. Python SDK absence based on '
                                 'transitive-utils being JS only. Branch name in source URLs assumed main (fetched '
                                 'HEAD).',
                'short': 'Transitive',
                'pseudocode': '"""Transitive Robotics (MQTTSync + capabilities + ClickHouse history, v2.0) - domain '
                              'model.\n'
                              '\n'
                              'Shape: one namespaced JSON state tree /orgId/deviceId/scope/capability/version/... kept '
                              'in sync\n'
                              'robot <-> cloud <-> browser as MQTT retained topics (last-known state). History is '
                              'opt-in per\n'
                              'topic: requestHistoryStorage(topic, ttl) copies changes into one ClickHouse '
                              'mqtt_history table.\n'
                              'No recording/episode noun; a capability (full-stack package) is the unit of code.\n'
                              '\n'
                              '[1] https://github.com/transitiverobotics/transitive-utils common/MqttSync.d.ts, '
                              'datacache/DataCache.d.ts\n'
                              '[2] https://github.com/transitiverobotics/transitive-utils clickhouse/index.js\n'
                              '[3] https://github.com/transitiverobotics/transitive '
                              'cloud/clickhouse/service/README.md\n'
                              '[4] https://transitiverobotics.com/docs/learn/mqttsync/\n'
                              '[5] https://github.com/transitiverobotics/transitive README.md\n'
                              '[6] '
                              'https://discourse.openrobotics.org/t/whats-new-in-transitive-2-0-clickhouse-db-storage-grafana-visualizations-alerting/53995\n'
                              '"""\n'
                              'from dataclasses import dataclass\n'
                              'from datetime import datetime\n'
                              'from typing import Callable, Dict, List, Optional, Union\n'
                              '\n'
                              'MqttSyncValue = Union[str, float, bool, None, list, dict]  # [1]\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class Topic:  # [4] '
                              '/orgId/deviceId/capabilityScope/capabilityName/capabilityVersion/<sub>\n'
                              '    orgId: str\n'
                              '    deviceId: str\n'
                              '    capabilityScope: str  # "@local" | "@transitive-robotics"\n'
                              '    capabilityName: str  # e.g. "health-monitoring", "webrtc-video"\n'
                              '    capabilityVersion: str  # "M" | "M.m" | "M.n.p"\n'
                              '    subtopic: List[str]\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class MqttSyncOptions:  # [1]\n'
                              '    mqttClient: object\n'
                              '    onChange: Optional[Callable]\n'
                              '    ignoreRetain: bool\n'
                              '    migrate: List["MqttSyncMigration"]\n'
                              '    sliceTopic: Optional[int]\n'
                              '    inclMeta: bool\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class MqttSyncMigration:  # [1] versioned state migration between capability versions\n'
                              '    topic: str\n'
                              '    newVersion: str\n'
                              '    flat: bool\n'
                              '    level: int\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class DataCache:  # [1][4] local mirror of the synced JSON tree\n'
                              '    data: Dict[str, MqttSyncValue]\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class MqttSyncHistoryQuery:  # [1]\n'
                              '    topic: str\n'
                              '    since: Optional[datetime]\n'
                              '    until: Optional[datetime]\n'
                              '    path: List[str]\n'
                              '    type: Optional[str]\n'
                              '    orderBy: Optional[str]\n'
                              '    limit: Optional[int]\n'
                              '    bins: Optional[int]\n'
                              '    agg: Optional[str]\n'
                              '    aggSeconds: Optional[int]\n'
                              '\n'
                              '\n'
                              '@dataclass(frozen=True)\n'
                              'class MqttHistoryRow:  # [2] ClickHouse default.mqtt_history, MergeTree, PARTITION BY '
                              'day\n'
                              '    Timestamp: datetime  # DateTime64(6)\n'
                              '    TopicParts: List[str]\n'
                              '    OrgId: str  # MATERIALIZED TopicParts[1]\n'
                              '    DeviceId: str  # MATERIALIZED TopicParts[2]\n'
                              '    Payload: str  # stringified value\n'
                              '\n'
                              '\n'
                              '# --- MqttSync (robot, cloud and web all use the same class) ---\n'
                              "def DataCache_update(key, value): ...  # mqttSync.data.update('/diagnostics/temp', v) "
                              '-> his verb: log [1][4]\n'
                              'def MqttSync_publish(topic, options=None): ...  # declare a sub-tree this participant '
                              'writes -> his verb: log [1]\n'
                              'def MqttSync_subscribe(topic, callback=None): ...  # current state + live changes -> '
                              'his verb: view [1]\n'
                              'def MqttSync_setThrottle(delay): ...  # -> his verb: other (rate) [1]\n'
                              'def MqttSync_requestHistoryStorage(topic, ttl=None): ...  # -> his verb: record (opt-in '
                              'history, TTL days) [1][3]\n'
                              'def MqttSync_queryHistory(params): ...  # MqttSyncHistoryQuery -> his verb: find [1]\n'
                              'def clickhouse_queryMQTTHistory(topicSelector, since=None): ...  # '
                              '@transitive-sdk/clickhouse -> his verb: find [2][3]\n'
                              'def MqttSync_clear(prefixes=None, callback=None, options=None): ...  # -> his verb: '
                              'other (delete) [1]\n'
                              'def MqttSync_call(command, args): ...  # RPC to robot/cloud -> his verb: other [1]\n'},
 'viam': {'slug': 'viam',
          'name': 'Viam data management',
          'url': 'https://docs.viam.com/data/',
          'one_line': 'Robot platform whose data manager captures each resource method at a set rate on the machine, '
                      "syncs it to Viam's cloud, and exposes it via a Python DataClient (filter/SQL/MQL queries, "
                      'datasets, sequences).',
          'model_shape': 'org > location > machine part > resource x capture method, per-method Hz, edge .capture '
                         'protobuf files synced to cloud tabular (MongoDB) + binary blobs',
          'status': 'active',
          'licence': 'viam-sdk Python Apache-2.0; viam-server (rdk) AGPL-3.0; Viam cloud app/data store closed SaaS',
          'open_source': 'partial',
          'copyable_whole': 'partial',
          'copyable_note': 'Edge capture (rdk data manager) is open source and writes local .capture files; sync '
                           'target, query (SQL/MQL), triggers, datasets and the Data tab viewer are Viam cloud only.',
          'cohesion': {'score': 4,
                       'note': 'Resource+method+tags carry from capture config to CaptureMetadata to Filter; '
                               'vocabulary forks at datasets/sequences (ML) and SQL/MQL rows.'},
          'maturity': {'score': 4,
                       'note': 'rdk since 2020, SDK 0.85 (pre-1.0, frequent adds e.g. sequences, pipelines, indexes); '
                               'commercial customers.'},
          'family_guess': 'device-resource-method capture fleet (device-stream-datapoint) with ML dataset layer',
          'types': [{'name': 'capture_methods[] entry',
                     'role': 'per-resource capture config: method, capture_frequency_hz, tags, additional_params, '
                             'queue/buffer sizes (JSON config, not a class)',
                     'src': [3]},
                    {'name': 'CaptureMetadata',
                     'role': 'who/what header on every datum: org, location, robot, part, component, method, params, '
                             'tags',
                     'src': [2]},
                    {'name': 'TabularData',
                     'role': 'one tabular reading: data dict + metadata + time_requested/time_received',
                     'src': [1]},
                    {'name': 'BinaryData / BinaryMetadata',
                     'role': 'one file/image blob with id, capture metadata, times, annotations, dataset_ids',
                     'src': [2]},
                    {'name': 'Filter',
                     'role': 'query predicate: component, method, part, location, mime_type, CaptureInterval, '
                             'TagsFilter, dataset_id, bbox_labels',
                     'src': [2]},
                    {'name': 'Sequence',
                     'role': "tagged time span (start_time..end_time) over a part's resources; can join datasets",
                     'src': [1, 2]},
                    {'name': 'Dataset',
                     'role': 'named collection of binary data or sequences for ML training',
                     'src': [1]},
                    {'name': 'DataPipeline',
                     'role': 'scheduled MQL aggregation over tabular data, optional backfill',
                     'src': [1]},
                    {'name': 'trigger',
                     'role': 'cloud rule: event type (part_data_ingested, conditional_data_ingested, '
                             'part_online/offline, conditional_logs_ingested) -> webhook/email',
                     'src': [4]}],
          'functions': [{'vendor': 'data manager capture_methods (method @ capture_frequency_hz)',
                         'his_verb': 'record',
                         'src': [3]},
                        {'vendor': 'data manager sync (sync_interval_mins, selective_syncer_name)',
                         'his_verb': 'upload',
                         'src': [3]},
                        {'vendor': 'DataClient.file_upload / binary_data_capture_upload / tabular_data_capture_upload',
                         'his_verb': 'upload',
                         'src': [1]},
                        {'vendor': 'DataClient.tabular_data_by_filter / tabular_data_by_sql / tabular_data_by_mql',
                         'his_verb': 'find',
                         'src': [1]},
                        {'vendor': 'DataClient.binary_data_by_filter(dest=...)', 'his_verb': 'download', 'src': [1]},
                        {'vendor': 'DataClient.export_tabular_data(part_id, resource_name, ..., start_time, end_time)',
                         'his_verb': 'download',
                         'src': [1]},
                        {'vendor': 'DataClient.get_latest_tabular_data', 'his_verb': 'find', 'src': [1]},
                        {'vendor': 'DataClient.add_tags_to_binary_data_by_filter / add_bounding_box_to_image_by_id',
                         'his_verb': 'other',
                         'src': [1]},
                        {'vendor': 'DataClient.create_sequence(part_id, resources, start_time, end_time, '
                                   'sequence_tags)',
                         'his_verb': 'other',
                         'src': [1]},
                        {'vendor': 'DataClient.create_dataset / add_binary_data_to_dataset_by_ids / '
                                   'start_sequence_dataset_export',
                         'his_verb': 'save',
                         'src': [1]},
                        {'vendor': 'DataClient.create_data_pipeline(mql_binary, schedule, enable_backfill)',
                         'his_verb': 'other',
                         'src': [1]}],
          'concepts': {'recording': 'none as a press-record/stop object; capture runs continuously per method while '
                                    'enabled; .capture files roll at maximum_capture_file_size_bytes (256 KB) [3]',
                       'episode': 'none first-class; Sequence (a tagged time span) is the closest, usable as dataset '
                                  'items [1]',
                       'chunk': '.capture file = length-delimited protobuf, first message metadata, rest data, rotated '
                                'by size; the unit of sync [3]',
                       'clip': 'Sequence: part_id + resources + start_time/end_time + sequence_tags; also created at '
                               "runtime by the capture control sensor's 'sequences' key; Filter.interval is a "
                               'query-time range [1][2][3]',
                       'timeline': 'one implicit wall-clock time (time_requested/time_received) across all parts; '
                                   'queries span all machines in an org; no per-recording timeline [1][2]'},
          'diagram': {'nodes': [{'id': 'res',
                                 'label': 'resource method (sensor.Readings, camera.GetImages)',
                                 'kind': 'edge'},
                                {'id': 'dm',
                                 'label': 'data manager -> .capture files in capture_dir',
                                 'kind': 'process'},
                                {'id': 'cloud',
                                 'label': 'Viam cloud: tabular (MongoDB) + binary store',
                                 'kind': 'cloud'},
                                {'id': 'dc', 'label': 'DataClient queries / datasets / sequences', 'kind': 'store'},
                                {'id': 'ui', 'label': 'Viam app DATA tab', 'kind': 'viewer'}],
                      'edges': [{'from': 'res', 'to': 'dm', 'label': 'capture_methods @ capture_frequency_hz'},
                                {'from': 'dm',
                                 'to': 'cloud',
                                 'label': 'sync (sync_interval_mins, selective_syncer_name)'},
                                {'from': 'cloud', 'to': 'dc', 'label': 'tabular_data_by_filter / _by_sql / _by_mql'},
                                {'from': 'cloud', 'to': 'ui', 'label': 'Filter'}]},
          'features': {'typed_schemas': {'v': 'partial',
                                         'note': 'proto for binary/metadata; tabular payload is schemaless dict/struct',
                                         'src': [1, 2]},
                       'multi_timelines': {'v': 'partial',
                                           'note': 'time_requested and time_received per datum; no frame-index '
                                                   'timelines',
                                           'src': [1]},
                       'python_sdk': {'v': 'yes',
                                      'note': 'viam-sdk DataClient upload + query; modules capture via Python '
                                              'resources',
                                      'src': [1]},
                       'events_spans': {'v': 'partial',
                                        'note': 'Sequence is a tagged time span; no typed event/annotation span '
                                                'otherwise',
                                        'src': [1, 2]},
                       'run_metadata': {'v': 'yes',
                                        'note': 'CaptureMetadata: org, location, robot, part, component, method, tags',
                                        'src': [2]},
                       'attachments': {'v': 'partial',
                                       'note': 'file_upload / additional_sync_paths ship arbitrary files, not bound to '
                                               'a run',
                                       'src': [1, 3]},
                       'ring_buffer': {'v': 'partial',
                                       'note': 'recent_data_store stored_hours; disk-full deletion; no pre-trigger '
                                               'ring dump',
                                       'src': [3]},
                       'event_capture': {'v': 'partial',
                                         'note': 'capture control sensor raises frequency/tags and emits sequences at '
                                                 'runtime; no pre-window',
                                         'src': [3]},
                       'trigger_language': {'v': 'partial',
                                            'note': 'conditional trigger = key/operator/value; MQL in pipelines; no '
                                                    'general expression language',
                                            'src': [4]},
                       'per_stream_rate': {'v': 'yes',
                                           'note': 'capture_frequency_hz per resource method, overridable at runtime',
                                           'src': [3]},
                       'upload_on_demand': {'v': 'partial',
                                            'note': 'selective_syncer_name sensor gates sync; default is periodic sync',
                                            'src': [3]},
                       'retention': {'v': 'yes',
                                     'note': 'retention_policy days/binary_limit_gb/tabular_limit_gb; part '
                                             'data_retention_policy',
                                     'src': [3]},
                       'chunked_index': {'v': 'partial',
                                         'note': 'size-rotated .capture files on edge; cloud indexes via create_index',
                                         'src': [1, 3]},
                       'open_format': {'v': 'partial',
                                       'note': '.capture = length-delimited proto, defined in open api repo',
                                       'src': [2, 3]},
                       'device_timeline': {'v': 'unknown', 'note': 'no data-coverage timeline API seen', 'src': []},
                       'signal_stats': {'v': 'no',
                                        'note': 'no per-signal stats at ingest seen; pipelines can compute',
                                        'src': [1]},
                       'query_language': {'v': 'yes',
                                          'note': 'tabular_data_by_sql and tabular_data_by_mql',
                                          'src': [1]},
                       'tag_search': {'v': 'yes',
                                      'note': 'Filter.tags_filter, tags_by_filter, bbox_labels',
                                      'src': [1, 2]},
                       'cross_session_timeline': {'v': 'partial',
                                                  'note': 'one org-wide wall-clock store; no session/recording notion '
                                                          'to align',
                                                  'src': [1]},
                       'clip_export': {'v': 'partial',
                                       'note': 'export_tabular_data time range; start_sequence_dataset_export for '
                                               'sequences',
                                       'src': [1]},
                       'viewer': {'v': 'partial',
                                  'note': 'Viam app DATA tab browses images/readings; not a timeline viewer',
                                  'src': [3]},
                       'layouts_as_data': {'v': 'unknown', 'note': 'not checked', 'src': []},
                       'live_and_history': {'v': 'unknown',
                                            'note': 'live control tab vs data tab are separate; not verified',
                                            'src': []},
                       'multimodal': {'v': 'unknown', 'note': 'no synced 3D+image+plot replay view seen', 'src': []},
                       'playback': {'v': 'no', 'note': 'no replay-into-machine API seen in DataClient', 'src': [1]},
                       'recompute': {'v': 'partial',
                                     'note': 'data pipelines rerun MQL with enable_backfill',
                                     'src': [1]},
                       'determinism': {'v': 'no', 'note': 'no sim clock or ordering guarantees documented', 'src': []},
                       'derived_layers': {'v': 'partial',
                                          'note': 'pipeline outputs stored as separate tabular source type',
                                          'src': [1]},
                       'episodes': {'v': 'partial',
                                    'note': 'sequences grouped into datasets; no episode type',
                                    'src': [1]},
                       'edge_agent': {'v': 'yes', 'note': 'viam-server data manager on the machine', 'src': [3]},
                       'fleet_registry': {'v': 'yes',
                                          'note': 'org/location/machine/part hierarchy; fragments reuse config',
                                          'src': [2, 6]},
                       'alerts': {'v': 'yes',
                                  'note': 'triggers -> webhook/email on ingest, online/offline, logs',
                                  'src': [4]},
                       'self_hostable': {'v': 'partial',
                                         'note': 'edge yes (rdk AGPL); cloud data store not self-hostable',
                                         'src': [5]},
                       'open_source_core': {'v': 'partial',
                                            'note': 'rdk AGPL-3.0, SDK Apache-2.0; cloud closed',
                                            'src': [5, 1]}},
          'sources': [{'n': 1,
                       'title': 'viam-python-sdk DataClient (src/viam/app/data_client.py, v0.85.2)',
                       'url': 'https://github.com/viamrobotics/viam-python-sdk/blob/main/src/viam/app/data_client.py'},
                      {'n': 2,
                       'title': 'viam api proto app/data/v1/data.proto (via data_pb2.pyi)',
                       'url': 'https://github.com/viamrobotics/api/blob/main/proto/viam/app/data/v1/data.proto'},
                      {'n': 3,
                       'title': 'Viam data management reference',
                       'url': 'https://docs.viam.com/data/reference/'},
                      {'n': 4, 'title': 'Viam trigger on data', 'url': 'https://docs.viam.com/data/trigger-on-data/'},
                      {'n': 5, 'title': 'viamrobotics/rdk (AGPL-3.0)', 'url': 'https://github.com/viamrobotics/rdk'},
                      {'n': 6, 'title': 'Viam fragments', 'url': 'https://docs.viam.com/fleet/reuse-configuration/'}],
          'uncertainties': 'capture_methods entry is JSON config, not an SDK class (name is mine). Exact JSON keys for '
                           'conditional trigger conditions not read. Viewer, live+history and layouts capabilities of '
                           "the Viam app not checked. 'recent_data_store' semantics (on-machine last-N-hours store) "
                           'taken from docs table only.',
          'short': 'Viam',
          'pseudocode': '"""Viam data management (viam-sdk Python DataClient + data manager service config).\n'
                        '\n'
                        'Model shape: machine part x resource x capture *method*, captured at a per-method Hz into\n'
                        'length-delimited protobuf .capture files on the edge, synced to a cloud store\n'
                        '(tabular in MongoDB, binary as blobs), found by Filter / SQL / MQL; Sequence = a tagged\n'
                        "time span over a part's resources (a clip).\n"
                        '\n'
                        '[1] https://github.com/viamrobotics/viam-python-sdk/blob/main/src/viam/app/data_client.py '
                        '(read from viam-sdk 0.85.2 wheel)\n'
                        '[2] https://github.com/viamrobotics/api/blob/main/proto/viam/app/data/v1/data.proto '
                        '(data_pb2.pyi in the same wheel)\n'
                        '[3] https://docs.viam.com/data/reference/\n'
                        '[4] https://docs.viam.com/data/trigger-on-data/\n'
                        '"""\n'
                        'from dataclasses import dataclass\n'
                        'from datetime import datetime\n'
                        'from typing import Any, List, Mapping, Optional, Tuple\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class CaptureMethod:  # config entry in attributes.capture_methods[] (JSON, not a class) [3]\n'
                        '    method: str                 # e.g. "Readings", "GetImages"\n'
                        '    capture_frequency_hz: float\n'
                        '    additional_params: Mapping[str, Any]\n'
                        '    disabled: bool\n'
                        '    tags: List[str]\n'
                        '    capture_queue_size: int     # default 250\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class CaptureMetadata:  # proto viam.app.data.v1.CaptureMetadata [2]\n'
                        '    organization_id: str\n'
                        '    robot_id: str\n'
                        '    part_id: str\n'
                        '    component_type: str\n'
                        '    component_name: str\n'
                        '    method_name: str\n'
                        '    method_parameters: Mapping[str, Any]\n'
                        '    tags: List[str]\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class TabularData:  # DataClient.TabularData [1]\n'
                        '    data: Mapping[str, Any]\n'
                        '    metadata: "CaptureMetadata"\n'
                        '    time_requested: datetime\n'
                        '    time_received: datetime\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class BinaryMetadata:  # proto [2]\n'
                        '    binary_data_id: str\n'
                        '    capture_metadata: "CaptureMetadata"\n'
                        '    time_requested: datetime\n'
                        '    file_name: str\n'
                        '    annotations: Any            # bounding boxes / classifications\n'
                        '    dataset_ids: List[str]\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class BinaryData:  # proto [2]\n'
                        '    binary: bytes\n'
                        '    metadata: "BinaryMetadata"\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Filter:  # proto [2]\n'
                        '    component_name: str\n'
                        '    component_type: str\n'
                        '    method: str\n'
                        '    part_id: str\n'
                        '    interval: Any               # CaptureInterval(start, end)\n'
                        '    tags_filter: Any            # TagsFilter(type, tags)\n'
                        '    dataset_id: str\n'
                        '\n'
                        '\n'
                        '@dataclass(frozen=True)\n'
                        'class Sequence:  # proto [2]; a tagged time span over resources = a clip\n'
                        '    id: str\n'
                        '    part_id: str\n'
                        '    sequence_tags: List[str]\n'
                        '    start_time: datetime\n'
                        '    end_time: datetime\n'
                        '    resources: List[Any]        # SequenceResourceFilter\n'
                        '    dataset_ids: List[str]\n'
                        '\n'
                        '\n'
                        'def tabular_data_by_filter(filter: Optional[Filter] = None, limit: Optional[int] = None, '
                        'sort_order=None, last: Optional[str] = None, count_only: bool = False, include_internal_data: '
                        'bool = False, dest: Optional[str] = None) -> Tuple[List[TabularData], int, str]: ...  # -> '
                        'his verb: find  [1]\n'
                        'def tabular_data_by_sql(organization_id: str, sql_query: str) -> List[dict]: ...  # -> his '
                        'verb: find  [1]\n'
                        'def tabular_data_by_mql(organization_id: str, query: List[dict]) -> List[dict]: ...  # -> his '
                        'verb: find  [1]\n'
                        'def binary_data_by_filter(filter: Optional[Filter] = None, limit: Optional[int] = None, '
                        'include_binary_data: bool = True, dest: Optional[str] = None) -> Tuple[List[BinaryData], int, '
                        'str]: ...  # -> his verb: find / download  [1]\n'
                        'def export_tabular_data(part_id: str, resource_name: str, resource_api: str, method_name: '
                        'str, start_time: Optional[datetime] = None, end_time: Optional[datetime] = None) -> list: '
                        '...  # -> his verb: download  [1]\n'
                        'def file_upload(part_id: str, data: bytes, component_type: Optional[str] = None, '
                        'component_name: Optional[str] = None, method_name: Optional[str] = None, file_name: '
                        'Optional[str] = None, tags: Optional[List[str]] = None, dataset_ids: Optional[List[str]] = '
                        'None) -> str: ...  # -> his verb: upload  [1]\n'
                        'def binary_data_capture_upload(binary_data: bytes, part_id: str, component_type: str, '
                        'component_name: str, method_name: str, file_extension: str, tags: Optional[List[str]] = None, '
                        'data_request_times: Optional[Tuple[datetime, datetime]] = None) -> str: ...  # -> his verb: '
                        'upload  [1]\n'
                        'def add_tags_to_binary_data_by_filter(tags: List[str], filter: Optional[Filter] = None) -> '
                        'None: ...  # -> his verb: other (annotate)  [1]\n'
                        'def create_sequence(part_id: str, resources: list, start_time: datetime, end_time: datetime, '
                        'sequence_tags: Optional[List[str]] = None) -> str: ...  # -> his verb: other (make clip)  '
                        '[1]\n'
                        'def create_dataset(name: str, organization_id: str, type=None) -> str: ...  # -> his verb: '
                        'save  [1]\n'
                        'def start_sequence_dataset_export(dataset_id: str) -> str: ...  # -> his verb: download (clip '
                        'export)  [1]\n'
                        'def create_data_pipeline(organization_id: str, name: str, mql_binary: List[dict], schedule: '
                        'str, enable_backfill: bool) -> str: ...  # -> his verb: other (derived layer)  [1]\n'}}


if __name__ == "__main__":
    main()
