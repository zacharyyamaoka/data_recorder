"""Build reports/observability-prior-art-2026-12-07.html: the robot-observability prior-art survey.

    python3 /home/bam/data_recorder/docs/build_observability_prior_art_report.py

Stdlib only, self-contained HTML (inline CSS + SVG, no scripts from the network). Source numbers match the vault note
"Robot Observability — Prior Art (Research, 2026-12-07)" so a [N] means the same page in both.

WHY data first: every card, matrix row and table row below is a plain Python value, so the report is regenerated from
one list when a product changes, instead of hand-editing HTML (Zach: layouts and views are projections of data).
"""

from __future__ import annotations

import html
from pathlib import Path

OUT = Path("/home/bam/data_recorder/reports/observability-prior-art-2026-12-07.html")

# ---------------------------------------------------------------------------------------------------------------- sources
SOURCES: dict[int, tuple[str, str]] = {
    1: ("Rerun — entities and components", "https://rerun.io/docs/concepts/entity-component"),
    2: ("Rerun — timelines", "https://rerun.io/docs/concepts/timelines"),
    3: ("Rerun — chunks", "https://rerun.io/docs/concepts/chunks"),
    4: ("Rerun — blueprints", "https://rerun.io/docs/concepts/blueprint"),
    5: ("Rerun — catalog object model", "https://rerun.com/docs/concepts/query-and-transform/catalog-object-model"),
    6: ("Rerun 0.23 release (.rrd migration)", "https://rerun.io/blog/release-0.23"),
    7: ("Rerun — MCAP reference", "https://rerun.io/docs/reference/mcap"),
    8: ("Rerun — data layer for robot learning (0.32, Hub)", "https://rerun.com/blog/data-layer-for-robot-learning"),
    9: ("MCAP specification", "https://mcap.dev/spec"),
    10: ("MCAP well-known encodings registry", "https://mcap.dev/spec/registry"),
    11: ("Foxglove — layouts", "https://docs.foxglove.dev/docs/visualization/layouts"),
    12: ("Foxglove — programmatic layouts (Feb 2026)", "https://foxglove.dev/blog/announcing-programmatic-layouts-in-foxglove"),
    13: ("Foxglove — events", "https://docs.foxglove.dev/docs/events"),
    14: ("Foxglove — device timeline", "https://foxglove.dev/blog/announcing-improved-device-timeline"),
    15: ("Foxglove Foxlet (agent) — manage data", "https://docs.foxglove.dev/docs/fleet/foxlet/manage-data"),
    16: ("Foxglove 2.0 — pricing and open-source change", "https://discourse.openrobotics.org/t/foxglove-2-0-integrated-ui-new-pricing-and-open-source-changes/36583"),
    17: ("Lichtblick (BMW fork of Foxglove Studio)", "https://github.com/lichtblick-suite/lichtblick"),
    18: ("rosbag2 README (snapshot mode, MCAP default)", "https://github.com/ros2/rosbag2/blob/jazzy/README.md"),
    19: ("PlotJuggler", "https://github.com/facontidavide/PlotJuggler"),
    20: ("Groot2", "https://www.behaviortree.dev/groot/"),
    21: ("Foxglove vs Webviz", "https://foxglove.dev/blog/foxglove-vs-webviz"),
    22: ("Formant — streams", "https://docs.formant.io/docs/streams"),
    23: ("Formant — events", "https://docs.formant.io/docs/create-an-event-and-configure-notifications"),
    24: ("Formant — on-demand streams", "https://docs.formant.io/docs/on-demand-streams"),
    25: ("Formant F3 launch (BusinessWire, 2025-06-30)", "https://www.businesswire.com/news/home/20250630008190/en"),
    26: ("InOrbit — configuration as code", "https://www.inorbit.ai/article/inorbit-config-as-code"),
    27: ("InOrbit — Time Capsule", "https://www.inorbit.ai/blog/time-capsule-gives-you-time-travel-powers"),
    28: ("OpenRobOps release (Robot Report)", "https://www.therobotreport.com/inorbit-ai-releases-openrobops-iso-21423-reference-implementation/"),
    29: ("Transitive Robotics repo", "https://github.com/transitiverobotics/transitive"),
    30: ("Transitive 2.0 (ClickHouse, Grafana, alerting)", "https://discourse.openrobotics.org/t/whats-new-in-transitive-2-0-clickhouse-db-storage-grafana-visualizations-alerting/53995"),
    31: ("Viam — data management reference", "https://docs.viam.com/data/reference/"),
    32: ("Viam — triggers", "https://docs.viam.com/data/trigger-on-data/"),
    33: ("AWS IoT FleetWise — campaigns", "https://docs.aws.amazon.com/iot-fleetwise/latest/developerguide/campaigns.html"),
    34: ("AWS IoT FleetWise — availability change", "https://docs.aws.amazon.com/iot-fleetwise/latest/developerguide/iotfleetwise-availability-change.html"),
    35: ("AWS RoboMaker — end of support", "https://docs.aws.amazon.com/robomaker/latest/dg/chapter-endpoints-quotas.html"),
    36: ("INSAION — rolling buffer on ReductStore", "https://www.insaion.com/blog/reductstore-edge-recording/"),
    37: ("Alloy Robotics seed (Robotics Tomorrow)", "https://www.roboticstomorrow.com/content.php?post=26949"),
    38: ("Woeden (YC launch)", "https://ycombinator.com/launches/HdJ-woeden-data-infra-for-robotics"),
    39: ("Boston Dynamics Orbit API", "https://dev.bostondynamics.com/docs/concepts/orbit/orbit_api"),
    40: ("Intrinsic Flowstate — structured logging", "https://flowstate.intrinsic.ai/docs/operate/store_transmit_and_access_data/structured_logging/producing_structured_logs/"),
    41: ("Roboto — concepts", "https://www.roboto.ai/docs/learn/concepts"),
    42: ("Roboto — RoboQL", "https://www.roboto.ai/docs/roboql/overview"),
    43: ("Roboto — actions", "https://www.roboto.ai/docs/learn/actions"),
    44: ("Heex Technologies", "https://www.heex.io/"),
    45: ("Heex Python SDK docs (2025.9.3)", "https://heex-public-bucket.s3.eu-central-1.amazonaws.com/heex-documentation/sdk-python-docs/sdk-python-doc-2025.9.3.html"),
    46: ("Sift — glossary", "https://docs.siftstack.com/documentation/get-started/glossary"),
    47: ("sift_stream (Rust, MIT)", "https://docs.rs/crate/sift_stream/"),
    48: ("Nominal Python client", "https://nominal-io.github.io/nominal-client/reference/core"),
    49: ("Applied Intuition — log management handbook pt 3", "https://www.appliedintuition.com/blog/log-management-handbook-part-3"),
    50: ("Applied Intuition — closed-loop log replay", "https://www.appliedintuition.com/blog/closed-loop-log-replay"),
    51: ("Applied Intuition — Action Graph determinism", "https://www.appliedintuition.com/engineering-blog/adas-validation-action-graph"),
    52: ("Applied Intuition — quality metrics cut resim failures", "https://appliedintuition.com/engineering-blog/quality-metrics-reduce-aeb-resimulation-failures"),
    53: ("Foretellix — OpenSCENARIO DSL", "https://www.foretellix.com/openscenario-2-0/"),
    54: ("Tesla patent EP3850549B1 (trigger classifier)", "https://patents.google.com/patent/EP3850549B1"),
    55: ("Karpathy CVPR 2021 summary (secondary)", "https://dynamically-typed.netlify.app/stories/2021/karpathy-autopilot-cvpr"),
    56: ("Waymo — SimulationCity", "https://waymo.com/blog/2021/07/simulation-city/"),
    57: ("Zoox patent US12024192 — verifying reproducibility", "https://patents.google.com/patent/US12024192"),
    58: ("Aurora — virtual testing", "https://blog.aurora.tech/blog/virtual-testing-the-invisible-accelerator"),
    59: ("Apex.AI — record/replay in Apex.Grace", "https://www.apex.ai/post/simulate-validate-repeat-how-apex-grace-streamlines-testing-with-record-replay-simulation"),
    60: ("ROS Discourse — fast, accurate, robust replay in ROS 2", "https://discourse.openrobotics.org/t/fast-accurate-robust-replay-in-ros2/30406"),
    61: ("Autoware — rosbag replay simulation", "https://docs.autoware.org/main/demos/rosbag-replay-simulation/"),
    62: ("Drake — System / Context", "https://drake.mit.edu/doxygen_cxx/classdrake_1_1systems_1_1_system.html"),
    63: ("rr: Engineering record and replay for deployability", "https://arxiv.org/abs/1705.05937"),
    64: ("Voxel51 — curation", "https://voxel51.com/landing/curation"),
    65: ("OpenTelemetry — logs data model", "https://opentelemetry.io/docs/specs/otel/logs/data-model/"),
    66: ("OpenTelemetry — deprecating span events (2026)", "https://opentelemetry.io/blog/2026/deprecating-span-events/"),
    67: ("OpenTelemetry — resource semantic conventions", "https://opentelemetry.io/docs/specs/semconv/resource/"),
    68: ("OTel Collector — tail sampling processor", "https://github.com/open-telemetry/opentelemetry-collector-contrib/tree/main/processor/tailsamplingprocessor"),
    69: ("OpenTelemetry — exemplars", "https://opentelemetry.io/docs/specs/otel/metrics/data-model/#exemplars"),
    70: ("Prometheus — data model", "https://prometheus.io/docs/concepts/data_model/"),
    71: ("Grafana Loki — labels", "https://grafana.com/docs/loki/latest/get-started/labels/"),
    72: ("Datadog — Flex Logs", "https://docs.datadoghq.com/logs/log_configuration/flex_logs/"),
    73: ("Datadog — rehydrating from archives", "https://docs.datadoghq.com/logs/archives/rehydrating/"),
    74: ("14 CFR 121.344 — digital flight data recorders", "https://www.ecfr.gov/current/title-14/chapter-I/subchapter-G/part-121/subpart-K/section-121.344"),
    75: ("FAA AC 120-82 — FOQA", "https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_120-82.pdf"),
    76: ("FAA 25-hour CVR final rule (2026-02-02)", "https://www.federalregister.gov/documents/2026/02/02/2026-02110/25-hour-cockpit-voice-recorder-cvr-requirement-new-aircraft-production"),
    77: ("AUTOSAR SWS Diagnostic Event Manager", "https://www.autosar.org/fileadmin/standards/R22-11/CP/AUTOSAR_SWS_DiagnosticEventManager.pdf"),
    78: ("COVESA dlt-daemon (DLT)", "https://github.com/COVESA/dlt-daemon"),
    79: ("49 CFR 563 EDR rule, Dec 2024 (20 s at 10 Hz)", "https://www.govinfo.gov/content/pkg/FR-2024-12-18/html/2024-29862.htm"),
    80: ("Fowler — Event Sourcing", "https://martinfowler.com/eaaDev/EventSourcing.html"),
    81: ("Kafka — log compaction", "https://kafka.apache.org/documentation/#compaction"),
    82: ("OPC UA Part 9 — Alarms and Conditions", "https://reference.opcfoundation.org/Core/Part9/"),
    83: ("LTTng — snapshot mode", "https://lttng.org/docs/v2.13/#doc-taking-a-snapshot"),
    84: ("Go — flight recorder (1.25)", "https://go.dev/blog/flight-recorder"),
    85: ("Java Flight Recorder API", "https://docs.oracle.com/en/java/javase/21/jfapi/"),
    86: ("Linux ftrace", "https://docs.kernel.org/trace/ftrace.html"),
    87: ("Viam — fragments (config reuse)", "https://docs.viam.com/fleet/reuse-configuration/"),
    88: ("Rerun — get data out (local catalog, DataFusion)", "https://rerun.io/docs/howto/get-data-out"),
}

SLICES = ("Record", "Keep", "Find", "Look", "Replay")

# ------------------------------------------------------------------------------------------------------------ the entries
# Each: name, lane, what, model (domain nouns), approach/features, posture, steal (list), sources, matrix {slice: (0-2, text)}
ENTRIES: list[dict] = [
    dict(name="Rerun", lane="Viewers & formats",
         what="Open-source SDK + viewer for time-indexed multimodal robot data; commercial Rerun Hub catalog on top.",
         model="Entity path (folder) × component (file) × archetype; any number of i64 timelines per row (sequence / timestamp / duration) plus static data; application_id groups recordings; recording_id merges processes; catalog = datasets → segments → immutable layers.",
         features="Arrow chunk store; blueprints are ECS data sent from code (.rbl); MCAP import via layers + lenses; local `rerun server` catalog with DataFusion/SQL queries; VideoStream for live H.264.",
         posture="SDK + viewer open source; Hub closed, contact-us pricing. .rrd promised to migrate, not break, since 0.23.",
         steal=["Segment <b>layers</b>: add a <code>recompute@&lt;sha&gt;</code> layer beside <code>base</code> and diff — a ready home for Replay/Recompute output.",
                "Multiple typed timelines per row (wall, tick, sim time) + static data — keep this shape in robot_msgs' Rerun projection."],
         src=[1, 2, 3, 4, 5, 6, 7, 8, 88],
         m={"Record": (2, "entities, timelines"), "Keep": (1, ".rrd; Hub closed"), "Find": (1, "catalog + SQL"), "Look": (2, "blueprints as data"), "Replay": (1, "layers; no recompute")}),
    dict(name="Foxglove + MCAP", lane="Viewers & formats",
         what="Web/desktop viewer + hosted Data Platform; MCAP is its open, self-describing log container (ROS 2 default since Iron).",
         model="MCAP: Schema · Channel · Message(log_time, publish_time, sequence) · Chunk · Attachment · Metadata; Platform: Device · Recording · Event(time range + device + typed properties) · Event Type · device timeline over a Coverage API.",
         features="Layouts as JSON (unstable) and, since Feb 2026, Python dataclasses; message-converter extensions; Foxlet edge agent indexes every file, uploads on glob or on demand, per-device retention that protects pending uploads, `.active` → rename write pattern.",
         posture="App closed since 2.0 (Mar 2024); MCAP + SDK (MIT) open; usage-priced tiers, Enterprise BYO bucket.",
         steal=["Foxlet's <b>index everything, upload on demand</b> + protect-pending retention — exactly BAM's Keep/Find seam.",
                "Device timeline with coverage + deep links — the Find front door BAM's robot-view is growing into."],
         src=[9, 10, 11, 12, 13, 14, 15, 16],
         m={"Record": (2, "MCAP schemas in file"), "Keep": (2, "Foxlet retention"), "Find": (2, "device timeline"), "Look": (2, "panels, layouts"), "Replay": (0, "playback only")}),
    dict(name="ROS 2 rosbag2", lane="Viewers & formats",
         what="ROS 2's recorder/player; storage plugins, MCAP default since Iron.",
         model="Bag · topic · message · storage plugin; snapshot mode = in-memory circular buffer bounded by bytes and/or seconds, flushed by a `~/snapshot` service.",
         features="Split by size/duration, zstd, `--clock` playback with seek/rate/burst, record service requests/responses (Jazzy) and replay them.",
         posture="Open source (Apache-2.0).",
         steal=["The snapshot API shape: size <i>and</i> age bounds, one trigger verb, split/pause/resume services.",
                "Record service <b>requests and responses</b>, not just topics, so replay can drive the pure functions."],
         src=[18],
         m={"Record": (1, "ROS msgs"), "Keep": (2, "snapshot ring"), "Find": (0, "none"), "Look": (0, "none"), "Replay": (1, "open-loop play")}),
    dict(name="PlotJuggler", lane="Viewers & formats",
         what="Fast Qt time-series plotter for files and live streams.",
         model="Flat named numeric series derived from field paths; one time axis per load; XML layouts that can be saved without the data source.",
         features="Loaders (MCAP, ULog, CSV, bags), streamers (ZMQ, MQTT, UDP, WebSocket), Lua derived series.",
         posture="Open source (MPL-2.0).",
         steal=["Layouts saved <b>without the data source</b>, so one layout opens any run.",
                "Derived series live in the layout — the cheapest form of 'recompute for plots'."],
         src=[19],
         m={"Record": (0, "—"), "Keep": (0, "—"), "Find": (0, "—"), "Look": (2, "plots, XML layouts"), "Replay": (0, "—")}),
    dict(name="Groot2", lane="Viewers & formats",
         what="Editor, live monitor and log replayer for BehaviorTree.CPP.",
         model="Static tree (XML) + a list of (timestamp, node uid, prev→new status) transitions in a .btlog.",
         features="Live monitor over ZeroMQ, replay with per-node RUNNING durations; PRO: breakpoints, fault injection.",
         posture="Free ≤20 nodes for monitor/replay; PRO €590/yr floating.",
         steal=["Structure static, transitions are the stream: emit BT transitions as one coded-event type into the main timeline; export .btlog only for Groot."],
         src=[20],
         m={"Record": (1, "transitions"), "Keep": (0, "—"), "Find": (0, "—"), "Look": (2, "BT replay"), "Replay": (1, "status replay")}),
    dict(name="Lichtblick / Webviz", lane="Viewers & formats",
         what="Webviz (Cruise, 2019) begat Foxglove; Lichtblick is BMW's MPL-2.0 fork of Foxglove Studio 1.x.",
         model="Panel = (type, config, topic bindings); layouts of panels; global variables.",
         features="Reads MCAP and bags in browser or desktop; the open fallback if Foxglove's terms bite.",
         posture="Open source (MPL-2.0).",
         steal=["A panel is just (type, config, bindings) — the minimum a BAM layout dataclass needs to compile to any viewer."],
         src=[17, 21],
         m={"Record": (0, "—"), "Keep": (0, "—"), "Find": (0, "—"), "Look": (2, "Foxglove-1.x panels"), "Replay": (0, "playback")}),
    dict(name="Formant", lane="Fleet / ops",
         what="Closed SaaS for robot fleet ops: agent → cloud dashboards, teleop, events; pivoted to an AI layer (F3, 2025).",
         model="Device (selected by tags) · typed Stream (numeric, bitset, text, location, health…) · Datapoint · Asset (big media, by URL) · Event (severity, datapoint/online/offline triggers, stateful) · Annotation (time span + template).",
         features="Per-stream rate caps (0–5 Hz); four agent buffers reported as their own stream; on-demand streams stay on robot until requested and show as a purple span on the timeline.",
         posture="Closed, per-device enterprise pricing.",
         steal=["<b>Mark uploaded/available spans on the timeline</b> — Keep made visible in Look.",
                "Report the ring's own fill level as a stream, so a full buffer is visible, not silent."],
         src=[22, 23, 24, 25],
         m={"Record": (1, "fixed stream types"), "Keep": (2, "on-demand buffers"), "Find": (1, "device timeline"), "Look": (1, "dashboards"), "Replay": (0, "—")}),
    dict(name="InOrbit / OpenRobOps", lane="Fleet / ops",
         what="Vendor-neutral RobOps cloud; open-sourced its fleet manager as OpenRobOps (Apache-2.0, 2026).",
         model="Robot · Collection/Tag · Attribute (key-value) · Incident · Mission · config objects {kind, apiVersion, metadata{scope}, spec} scoped account → tag → robot.",
         features="Config as code (IncidentDefinition), Time Capsule = frozen window around an incident, offline backfill.",
         posture="Cloud closed; ORO open; reference implementation of ISO 21423.",
         steal=["Trigger rules as <b>versioned, scoped objects in git</b> (account → tag → robot).",
                "The incident window as a first-class object (Time Capsule) = BAM's dump + its layout."],
         src=[26, 27, 28],
         m={"Record": (1, "key-values"), "Keep": (1, "backfill"), "Find": (1, "incidents"), "Look": (1, "time capsule"), "Replay": (0, "—")}),
    dict(name="Transitive Robotics", lane="Fleet / ops",
         what="Open-source (Apache-2.0) robot↔cloud↔web framework with paid 'capabilities'.",
         model="Robot · Capability · MQTTSync namespaced state tree (last-known state, diff-synced); v2 history in ClickHouse.",
         features="Health monitoring from /diagnostics, Grafana dashboards, Alertmanager alerts, self-host via Docker Compose.",
         posture="Open core; caps $5–20/robot/month.",
         steal=["Split <b>last-known state</b> (synced tree, fleet summary) from <b>history</b> (columnar store).",
                "ClickHouse + Grafana + Alertmanager as a stock Z0 fleet layer instead of a bespoke one."],
         src=[29, 30],
         m={"Record": (1, "state tree"), "Keep": (1, "ClickHouse"), "Find": (1, "Grafana"), "Look": (1, "web caps"), "Replay": (0, "—")}),
    dict(name="Viam data management", lane="Fleet / ops",
         what="Robot middleware (viam-server, AGPL) + closed cloud with data capture, sync and triggers.",
         model="Org → location → machine → part → resource; capture keyed by resource <i>method</i> with frequency + tags; fragments = reusable config; binary vs tabular data.",
         features="Capture control sensor rewrites frequency/tags at runtime; selective syncer decides upload; cloud retention by days/GB; cloud triggers on ingest/online/offline; SQL/MQL + pipelines.",
         posture="Middleware open (AGPL), cloud closed, usage-priced.",
         steal=["A <b>component that controls recording at runtime</b> (raise fidelity around an event without code changes).",
                "Capture keyed by component+method: the schema comes from the interface."],
         src=[31, 32, 87],
         m={"Record": (2, "per-method capture"), "Keep": (2, "conditional sync"), "Find": (1, "SQL/MQL"), "Look": (1, "dashboards"), "Replay": (0, "—")}),
    dict(name="AWS IoT FleetWise (+ RoboMaker)", lane="Fleet / ops",
         what="Vehicle data collection with open-source edge agent; closed to new customers 2026-04-30. RoboMaker ended 2025-09-10.",
         model="Signal catalog (VSS-style tree) · model manifest · decoder manifest (bus → signal) · vehicle · fleet · <b>campaign</b>.",
         features="Campaign = time- or condition-based expression, RISING_EDGE vs ALWAYS, minimum trigger interval, per-signal sample caps, post-trigger duration, spool-to-disk partitions with size cap + TTL + upload condition, priority, approval, expiry.",
         posture="Closed (AWS); deprecated — the schema outlives the service.",
         steal=["The <b>campaign schema</b> field by field as BAM's Trigger/RecordingPolicy (BAM already has window + budget; add rising-edge, min interval, priority, expiry, upload condition).",
                "Signal catalog vs decoder manifest = Record schema vs per-hardware adapters."],
         src=[33, 34, 35],
         m={"Record": (2, "signal catalog"), "Keep": (2, "campaigns"), "Find": (0, "S3/Timestream"), "Look": (0, "—"), "Replay": (0, "—")}),
    dict(name="INSAION (+ Alloy, Woeden)", lane="Fleet / ops",
         what="2025–26 startups; INSAION's rolling buffer is the closest working copy of BAM's Keep design. Candidates for Zach's 'Lightning'.",
         model="Pipeline (named topic group) → zstd MCAP slices in ReductStore on the robot; quota FIFO/HARD/NONE; alarm or timeline range → MQTT upload job → presigned S3 → stitched MCAP per pipeline.",
         features="Resumable offline-safe uploads; Alloy: AI root-cause agents over logs + video with an MCP server; Woeden: event-based capture + rolling buffers.",
         posture="Closed startups.",
         steal=["Upload is a <b>job</b> (a range, resumable), not a stream — and the backend stitches one MCAP per window."],
         src=[36, 37, 38],
         m={"Record": (1, "MCAP slices"), "Keep": (2, "rolling buffer"), "Find": (1, "timeline range"), "Look": (1, "web"), "Replay": (0, "—")}),
    dict(name="Boston Dynamics Orbit", lane="Fleet / ops",
         what="Spot fleet manager with a cleanly published mission data model.",
         model="Plan: SiteWalk → SiteElement / SiteDock. Execution: Run → RunEvent → RunCapture, linked by uuid; Anomaly, Schedule, Webhook, Work Order.",
         features="Autowalk missions, anomaly review, webhooks per action.",
         posture="Closed, sold with Spot.",
         steal=["Keep the <b>plan tree and the execution tree separate</b>; reference executions by uuid, never by name."],
         src=[39],
         m={"Record": (1, "Run/RunEvent"), "Keep": (1, "captures"), "Find": (1, "runs"), "Look": (1, "site map"), "Replay": (0, "—")}),
    dict(name="Intrinsic Flowstate logging", lane="Fleet / ops",
         what="Alphabet's robot platform; structured logging of protobuf LogItems per event source.",
         model="Event source (one schema each) · LogItem · LogOptions matched by regex (sync_active, retain_on_disk, budget, priority).",
         features="GetMostRecentItem; GetLogItems with downsampling.",
         posture="Closed, gated beta.",
         steal=["Per-source recording policy <b>matched by pattern</b>, with a budget and an on-disk vs upload switch."],
         src=[40],
         m={"Record": (2, "proto per source"), "Keep": (2, "per-source options"), "Find": (1, "item queries"), "Look": (0, "—"), "Replay": (0, "—")}),
    dict(name="Roboto", lane="Data platforms",
         what="Hosted search + analytics over robot logs (ROS bags, MCAP, ULog, Parquet).",
         model="Dataset · File · Topic · <b>Message path</b> · Event (time span anchored to dataset/file/topic/path) · Device · <b>Session</b> (computed window over files) · Action/Invocation · Trigger · Collection · tags + typed metadata.",
         features="Ingestion actions compute per-message-path stats; RoboQL filters on them (e.g. max speed > 20); triggers run containerised actions on ingest or cron; LLM agents + MCP.",
         posture="Platform closed; SDK/CLI public; free tier then sales.",
         steal=["<b>Per-signal summary stats at ingest</b> (min/max/mean per chunk), so 'runs where J2 torque max > X' is an index lookup.",
                "Session = a computed window over files, separate from the raw dataset."],
         src=[41, 42, 43],
         m={"Record": (1, "ingests any"), "Keep": (1, "cloud"), "Find": (2, "RoboQL + stats"), "Look": (1, "visualizer"), "Replay": (1, "actions re-run")}),
    dict(name="Heex Technologies", lane="Data platforms",
         what="Edge 'smart data' agent: records only around events, trigger rules pushed over the air.",
         model="Monitor (cheap, always-on condition evaluation) · Trigger (uuid, name) · MonitoringSignal · Recorder (returns slice file + labels per event) · system/trigger labels.",
         features="Trigger config edited on a server and pushed live; server-side data replay listed.",
         posture="Closed, trial only.",
         steal=["The <b>Monitor / Recorder split</b>: monitors evaluate conditions continuously, recorders answer 'give me your slice + labels for event E'."],
         src=[44, 45],
         m={"Record": (1, "signals"), "Keep": (2, "event slices"), "Find": (1, "labels"), "Look": (0, "—"), "Replay": (1, "server replay")}),
    dict(name="Sift + Nominal", lane="Data platforms",
         what="Telemetry review platforms for hardware tests (aerospace, defence).",
         model="Sift: Asset · Channel · Run (window over assets) · Flow · Ingestion config · <b>Rule (CEL)</b> · Report · Annotation. Nominal: Asset → data-scope names → Dataset/Connection/Video · Run · Checklist/Check.",
         features="Rules evaluated live <i>and</i> retroactively over history; sift_stream disk-backed buffer with re-ingest; Nominal checklists portable across assets via scope names.",
         posture="Platforms closed; sift_stream (MIT) and Nominal clients open.",
         steal=["<b>One rule language for live and history</b> (CEL): write a trigger once, backfill it over months, get coded events for free.",
                "Scope-name indirection so one check runs on any arm/rig."],
         src=[46, 47, 48],
         m={"Record": (1, "channels"), "Keep": (1, "disk-backed stream"), "Find": (2, "rules → annotations"), "Look": (1, "plots"), "Replay": (1, "retro rules")}),
    dict(name="Applied Intuition / Foretellix", lane="AV log & resim",
         what="AV tooling: log management, log replay vs re-simulation; scenario coverage.",
         model="Log · segment (30 s) with per-topic message count + max gap · workflow requirements · open-loop replay vs closed-loop resim; Foretellix: scenario detectors over logs and sim alike.",
         features="Determinism by design (Action Graph: declared connections, precomputed schedule, fixed order); ingest quality metrics cut resim failures from >70 % to <3 %.",
         posture="Closed, enterprise.",
         steal=["An <b>ingest-time replayability gate</b>: per-segment count + max gap per required topic, stored in the catalog, so replay only starts on windows that will succeed.",
                "Open-loop replay (pure functions) and closed-loop resim (needs the twin) are two tools."],
         src=[49, 50, 51, 52, 53],
         m={"Record": (1, "logs"), "Keep": (1, "segments"), "Find": (2, "quality index"), "Look": (1, "explorer"), "Replay": (2, "replay + resim")}),
    dict(name="Tesla data engine", lane="AV log & resim",
         what="Fleet-wide triggers + shadow mode to harvest edge cases.",
         model="Trigger (hand-written, later a classifier on an intermediate network layer) · campaign · clip · shadow-mode disagreement · frozen evaluation set.",
         features="221 triggers (CVPR 2021); shadow model runs silently and is compared with the live stack; each fixed failure becomes a unit test.",
         posture="Internal.",
         steal=["<b>Shadow mode</b>: run a candidate planner/grasp scorer beside the live one, log disagreements as coded events, use them as triggers.",
                "Every fixed failure becomes a frozen clip every future build replays."],
         src=[54, 55],
         m={"Record": (1, "clips"), "Keep": (2, "trigger campaigns"), "Find": (1, "eval sets"), "Look": (0, "—"), "Replay": (2, "shadow + regress")}),
    dict(name="Zoox reproducibility (+ Waymo, Aurora)", lane="AV log & resim",
         what="Zoox patent: re-run a component on its own logged inputs and compare to its logged outputs.",
         model="Component · logged inputs · logged outputs · threshold · interval · verdict {matches, behaviour change, non-deterministic} · keyframes (internal vars, clock, I/O) · RNG state.",
         features="Run twice: run1≠log but run2=run1 → behaviour change; run1≠run2 → non-determinism; keyframes let debugging restart mid-log. Waymo/Aurora: one incident fans out to N variant tests.",
         posture="Patent (US12024192); internal tooling.",
         steal=["The <b>three-way verdict + keyframe/RNG dump</b> — a worked-out design for BAM's 'replay and recompute, verify by comparing outputs'.",
                "Aurora's online→offline: one real incident → N variant tests in the twin."],
         src=[56, 57, 58],
         m={"Record": (1, "I/O + keyframes"), "Keep": (1, "keyframes"), "Find": (0, "—"), "Look": (0, "—"), "Replay": (2, "recompute + verify")}),
    dict(name="Apex.Grace / Autoware / Drake / rr", lane="AV log & resim",
         what="Deterministic replay infrastructure: fixed-order executors, log-replay simulators, pure-function systems, OS-level record/replay.",
         model="Apex: replay executors + coordinator + virtual time. Autoware: logging simulator (planning off) + driving_log_replayer pass/fail. Drake: System (structure) + Context (time, state, params, inputs) → outputs. rr: record every input crossing a boundary.",
         features="'If all inputs and nondeterminism are captured, the state inside the boundary will match' (rr). ROS 2 bag play is open-loop and drops on slow machines.",
         posture="Apex closed; Autoware, Drake, rr open.",
         steal=["Recompute needs: a recording boundary, pure functions, injected clock, fixed execution order, seeded/recorded RNG, code SHA + config hash on every record, a comparator.",
                "Replay driven by <b>completion, not wall clock</b> (Apex coordinator)."],
         src=[59, 60, 61, 62, 63],
         m={"Record": (1, "boundary I/O"), "Keep": (0, "—"), "Find": (0, "—"), "Look": (0, "—"), "Replay": (2, "deterministic")}),
    dict(name="OpenTelemetry", lane="Adjacent domains",
         what="CNCF standard for traces, metrics, logs (+ profiles alpha 2026) with OTLP and a Collector.",
         model="Resource (who: service.name, host, version…, once per batch) · LogRecord(Timestamp, ObservedTimestamp, Severity, Body, Attributes, TraceId) · <b>event = LogRecord + EventName</b> · span · metric + exemplars.",
         features="2025–26: Events API deprecated, span events being deprecated — events are logs with a name and a schema. Tail sampling decides after the outcome is known.",
         posture="Open standard.",
         steal=["<b>Resource vs record</b>: robot, cell, deployment, SHA, hardware rev written once per run, not per message.",
                "OTel's 2026 move confirms Zach's Oct 23 call: an event is a log record with a code."],
         src=[65, 66, 67, 68, 69],
         m={"Record": (2, "resource + events"), "Keep": (1, "tail sampling"), "Find": (1, "exemplars"), "Look": (0, "backends"), "Replay": (0, "—")}),
    dict(name="Prometheus · Grafana LGTM · Datadog", lane="Adjacent domains",
         what="Metrics/logs/traces stores with label discipline and hot/cold tiers.",
         model="Series = name + bounded labels; Loki indexes only a few labels, payload stays in chunks; Datadog env/service/version tags; Standard → Flex → Frozen → archive + rehydrate.",
         features="Logs-to-metrics before dropping raw; rehydrate an archive window into a historical view.",
         posture="Open (Prometheus, Grafana OSS) and SaaS.",
         steal=["A written <b>label-cardinality budget</b>: index robot, site, run, component, level; everything else is payload.",
                "Ingest ≠ index ≠ retain; derive KPIs at ingest so raw can age out."],
         src=[70, 71, 72, 73],
         m={"Record": (1, "labels"), "Keep": (2, "tiers + rehydrate"), "Find": (2, "label index"), "Look": (2, "Grafana"), "Replay": (0, "—")}),
    dict(name="Aviation FDR / QAR / FOQA", lane="Adjacent domains",
         what="Mandatory crash recorders + rich quick-access recorders feeding flight-data monitoring.",
         model="FDR: mandated parameter list, 25 h loop. FOQA: event definition = parameter + threshold per <b>flight phase</b> + duration + severity; exceedance; routine measurements on every flight; gatekeeper de-identification.",
         features="Definitions are versioned and history is reprocessed when they change; CVR 25 h rule finalised Feb 2026.",
         posture="Regulation (FAA / ICAO).",
         steal=["Events as <b>declarative definitions scoped by phase</b> (= BAM procedure step), re-run over history when changed.",
                "Two recorders, two contracts: small survivable loop vs rich analytic stream; record routine measurements, not just exceedances."],
         src=[74, 75, 76],
         m={"Record": (2, "mandated params"), "Keep": (2, "25 h loop"), "Find": (2, "exceedances"), "Look": (1, "FDM tools"), "Replay": (1, "reprocess")}),
    dict(name="AUTOSAR DEM / DLT / EDR", lane="Adjacent domains",
         what="In-ECU fault memory, structured trace bus, regulated crash recorder.",
         model="DEM: monitor → debounce → qualified event → DTC status byte; freeze frame; occurrence/aging counters; operation cycle. DLT: ECU/app/context IDs, non-verbose = message ID + args, text in external FIBEX/ARXML. EDR: pre-crash 20 s at 10 Hz (2024 rule), locked on deploy.",
         features="'Tested this cycle' scoping; ring segments locked against overwrite.",
         posture="Standards; COVESA dlt-daemon open.",
         steal=["Copy <b>DEM's lifecycle for diagnostics</b>: debounce, freeze frame at first/last, aging, per-cycle scoping.",
                "DLT non-verbose: hot path emits (code, args); text lives in a versioned dictionary shipped with the SHA."],
         src=[77, 78, 79],
         m={"Record": (2, "coded + dictionary"), "Keep": (2, "freeze frames, lock"), "Find": (1, "DTC read-out"), "Look": (1, "dlt-viewer"), "Replay": (0, "—")}),
    dict(name="Event sourcing · Kafka · historians · OPC UA", lane="Adjacent domains",
         what="Append-only truth with projections; compaction; per-signal deadband compression; alarm state machines.",
         model="Event · stream · projection (versioned fold) · snapshot · upcaster; Kafka compaction = latest per key; PI point + exception deadband + swinging-door; OPC UA Condition (active/acked/shelved) emitting events.",
         features="Fix a KPI by replaying from offset 0 into a new projection version.",
         posture="Open patterns; PI closed; OPC UA open standard.",
         steal=["Every derived view is a <b>projection with a version</b>, rebuildable from stored events/signals.",
                "Per-signal <b>deadband</b> for the always-on low-rate log instead of a fixed 2 Hz (from memory for PI's exact attribute names)."],
         src=[80, 81, 82],
         m={"Record": (1, "events"), "Keep": (2, "compaction, deadband"), "Find": (1, "projections"), "Look": (0, "—"), "Replay": (2, "rebuild by replay")}),
    dict(name="OS flight recorders (JFR, LTTng, ftrace, Go)", lane="Adjacent domains",
         what="Always-on, low-overhead in-memory rings, dumped on trigger.",
         model="JFR: typed event types with thresholds/periods, continuous recording with maxage/maxsize, dump on demand. LTTng snapshot sessions. ftrace per-CPU ring + format files + triggers. Go 1.25 FlightRecorder{MinAge, MaxBytes}.WriteTo.",
         features="Trigger from inside the program; per-event cheap filters switchable at runtime.",
         posture="Open / platform-bundled.",
         steal=["Size the ring by <b>age</b> ('always hold the last N s') as well as bytes, per record kind.",
                "Per-event thresholds switchable at runtime make 'minimal always-on' a config, not a code change."],
         src=[83, 84, 85, 86],
         m={"Record": (2, "typed events"), "Keep": (2, "ring + dump"), "Find": (0, "—"), "Look": (1, "JMC timeline"), "Replay": (0, "—")}),
]

BAM_ROW = {"Record": (2, "robot_msgs + coded events"), "Keep": (2, "ring, run/1.x, RecordingPolicy"),
           "Find": (1, "catalog.py, 2 machines"), "Look": (2, "Rerun robot-view"), "Replay": (0, "review replay only")}

# ------------------------------------------------------------------------------------------------- converged / diverged
CONVERGED = [
    ("MCAP is the kept container", "ROS 2 default, Foxglove-native, read by Lichtblick and PlotJuggler, imported by Rerun", [9, 18, 7]),
    ("One hub noun: a typed time span", "Foxglove Event, Roboto Event, Sift Annotation, Formant Annotation, FOQA exceedance, Heex event", [13, 41, 46, 22, 75]),
    ("Device × run/session × channel × event", "the core schema in nearly every platform", [41, 46, 13, 39]),
    ("Edge ring + trigger + window, then upload on demand", "rosbag2 snapshot, Foxlet, Formant on-demand, INSAION, Viam, FleetWise", [18, 15, 24, 36, 31, 33]),
    ("Events are log records with a code", "OTel 2025–26, DLT non-verbose, DEM, Zach's Oct 23 decision", [66, 78, 77]),
    ("Layouts are data, kept apart from the data source", "Rerun .rbl, Foxglove JSON/dataclasses, PlotJuggler XML", [4, 12, 19]),
    ("Low-cardinality identity, high-cardinality payload", "OTel Resource, Prometheus/Loki labels, Datadog tags", [67, 70, 71]),
]
DIVERGED = [
    ("Where triggers run", "edge, before upload (FleetWise, Heex, Tesla)", "cloud, after ingest (Formant, Roboto, Viam cloud)", "edge (data_recorder rules) — add retroactive runs"),
    ("Store everything vs filter at edge", "store all, search later (Roboto, Sift)", "filter at edge (Heex, Tesla)", "both: thin always + rich around events"),
    ("Who owns the schema", "vendor stream types (Formant, Rerun archetypes)", "your schema in the file (MCAP, FleetWise catalog)", "own it: robot_msgs"),
    ("Viewer- vs fleet-centric", "one recording deep (Rerun, PlotJuggler)", "many robots wide (Formant, InOrbit)", "robot-view deep; Z0 summary thin"),
    ("Replay", "open-loop playback (rosbag2, Foxglove)", "deterministic recompute / resim (Zoox, Applied, Apex)", "nothing yet — the main build"),
    ("Open vs closed", "open parts (MCAP, Rerun, Lichtblick, Transitive, ORO)", "closed platforms (Formant, Foxglove app, Roboto)", "open parts; market churn says so"),
]

# ------------------------------------------------------------------------------------------------------- stock-part table
STOCK = [
    ("Record", "Schema of record", "robot_msgs dataclasses → MCAP jsonschema; OTel-style Resource", "Resource header (robot, site, SHA, hw rev) once per run in MCAP Metadata", [9, 67]),
    ("Record", "Coded events", "LogRecord meta code/args (done Dec 7); DLT/OTel semconv dictionary", "A versioned event-code registry with a schema per code, linted", [66, 78]),
    ("Record", "Diagnostics lifecycle", "io-diagnostics DiagnosticRecord + AUTOSAR DEM semantics", "Debounce, freeze frame at first/last, aging, per-cycle scoping", [77]),
    ("Keep", "Kept container", "MCAP, 60 s chunks (run/1.x)", "Move recorder dumps + low-rate log off .rrd onto run/1.x MCAP (merge the two recorders)", [9, 18]),
    ("Keep", "Ring + trigger", "data_recorder RingSink + Trigger/Window/budget (exists)", "FleetWise fields: rising edge, min re-trigger interval, priority, expiry; lock dumped spans (EDR)", [33, 79]),
    ("Keep", "Always-on thin log", "historian deadband / swinging door", "Per-channel deadband in Fidelity instead of fixed 2 Hz", [80]),
    ("Keep", "Upload", "Foxlet pattern: index all, upload on demand, protect pending; INSAION jobs", "The uploader box (Nov 30 P1) — not built", [15, 36]),
    ("Find", "Catalog", "data_recorder catalog.py + Rerun local catalog / DataFusion", "Per-chunk card: per-signal stats (Roboto) + count/max-gap (Applied); reach every machine", [41, 52, 88]),
    ("Find", "Rules live + over history", "Sift CEL rules; FOQA reprocessing", "Give Trigger.when a real expression language (CEL) and a backfill verb", [46, 75]),
    ("Find", "Fleet summary (Z0)", "W&B summaries, robot_activity; Transitive's ClickHouse + Grafana", "Link each KPI point to its moment on the timeline (OTel exemplars)", [30, 69]),
    ("Look", "Viewers", "Rerun (blueprints) + Foxglove/Lichtblick on the same MCAP; Groot2 for BT; PlotJuggler", "One layout dataclass compiled to .rbl and Foxglove JSON", [4, 12, 17, 20]),
    ("Replay", "Recompute + verify", "like_keras pure forward; Drake Context pattern; Rerun segment layers", "Replay runner (fixed order, injected clock + RNG), comparator with Zoox three-way verdict, recompute@sha layer", [57, 62, 5]),
    ("Replay", "Replayability gate", "Applied's segment quality metrics", "Store count/max gap per required channel per chunk at ingest", [52]),
    ("Replay", "Shadow mode", "Tesla data engine", "Run candidate planner beside live, emit disagreement events as triggers", [54, 55]),
]

TOP5 = [
    ("Zoox's reproducibility check", "Replay logged inputs through the same SHA; verdict = matches / behaviour change / non-deterministic; dump keyframes + RNG on mismatch.", [57]),
    ("FleetWise's campaign schema", "Fill out RecordingPolicy/Trigger: rising edge, min re-trigger interval, post <i>and</i> pre window (BAM has both), sample caps, priority, expiry, upload condition.", [33]),
    ("Foxlet's 'index everything, upload on demand'", "Plus Formant's coloured span on the timeline for what is available where.", [15, 24]),
    ("Roboto + Applied's ingest cards", "Per-signal stats and per-topic count/max-gap per chunk: Find becomes an index lookup and replay only starts where it will succeed.", [41, 52]),
    ("Sift's one rule language for live and history", "Triggers written once in CEL, run on the edge and backfilled over months of logs.", [46]),
]


# ----------------------------------------------------------------------------------------------------------- rendering
def cite(ids: list[int]) -> str:
    return "".join(f'<a class="c" href="{html.escape(SOURCES[i][1])}" title="{html.escape(SOURCES[i][0])}">{i}</a>' for i in ids)


def matrix_html() -> str:
    head = "".join(f"<th>{s}</th>" for s in SLICES)
    rows = []
    for entry in ENTRIES + [dict(name="BAM today", m=BAM_ROW, lane="")]:
        cells = "".join(f'<td class="l{entry["m"][s][0]}">{html.escape(entry["m"][s][1])}</td>' for s in SLICES)
        cls = ' class="bam"' if entry["name"] == "BAM today" else ""
        rows.append(f'<tr{cls}><th scope="row">{html.escape(entry["name"])}</th>{cells}</tr>')
    return f'<div class="scroll"><table class="matrix"><thead><tr><th>Who</th>{head}</tr></thead><tbody>{"".join(rows)}</tbody></table></div>'


def cards_html() -> str:
    out, lane = [], None
    for entry in ENTRIES:
        if entry["lane"] != lane:
            lane = entry["lane"]
            out.append(f'<h3 class="lane">{lane}</h3>')
        steal = "".join(f"<li>{s}</li>" for s in entry["steal"])
        out.append(f"""<details class="card"><summary><b>{html.escape(entry['name'])}</b> <span class="what">{entry['what']}</span></summary>
<dl><dt>Domain model</dt><dd>{entry['model']}</dd><dt>Approach &amp; features</dt><dd>{entry['features']}</dd>
<dt>Open / pricing</dt><dd>{entry['posture']}</dd></dl>
<div class="steal"><span>Steal this</span><ul>{steal}</ul></div><div class="srcs">Sources {cite(entry['src'])}</div></details>""")
    return "\n".join(out)


def clip(text: str, n: int) -> str:
    """Explicit ellipsis when the SVG box is too short; the full text is in the lists under the diagram."""
    return text if len(text) <= n else text[: n - 1].rstrip() + "…"


def svg_diagram() -> str:
    # Left: converged pillars feeding one schema. Right: forks with two poles and BAM's position.
    w, row_h = 960, 52
    h = 70 + row_h * max(len(CONVERGED), len(DIVERGED))
    parts = [f'<svg viewBox="0 0 {w} {h}" role="img" aria-label="Converged versus diverged" class="diag">',
             '<text x="20" y="28" class="t">Converged — copy as is</text>',
             '<text x="420" y="28" class="t">Diverged — pick a side (● = BAM)</text>']
    for i, (title, detail, _) in enumerate(CONVERGED):
        y = 46 + i * row_h
        parts.append(f'<rect x="20" y="{y}" width="360" height="{row_h - 10}" rx="8" class="cv"/>')
        parts.append(f'<text x="32" y="{y + 18}" class="b">{html.escape(title)}</text>')
        parts.append(f'<text x="32" y="{y + 34}" class="s">{html.escape(clip(detail, 50))}</text>')
    for i, (fork, left, right, bam) in enumerate(DIVERGED):
        y = 46 + i * row_h
        parts.append(f'<text x="420" y="{y + 14}" class="b">{html.escape(fork)}</text>')
        parts.append(f'<line x1="420" y1="{y + 28}" x2="940" y2="{y + 28}" class="ax"/>')
        parts.append(f'<text x="420" y="{y + 42}" class="s">{html.escape(clip(left, 36))}</text>')
        parts.append(f'<text x="940" y="{y + 42}" class="s" text-anchor="end">{html.escape(clip(right, 36))}</text>')
        pos = {"Where triggers run": 0.3, "Store everything vs filter at edge": 0.5, "Who owns the schema": 0.9,
               "Viewer- vs fleet-centric": 0.3, "Replay": 0.05, "Open vs closed": 0.15}[fork]
        cx = 420 + pos * 520
        parts.append(f'<circle cx="{cx}" cy="{y + 28}" r="7" class="bamdot"><title>{html.escape(bam)}</title></circle>')
    parts.append("</svg>")
    return "".join(parts)


def stock_html() -> str:
    rows = "".join(f"<tr><td>{s}</td><td><b>{html.escape(need)}</b></td><td>{html.escape(stock)}</td><td>{html.escape(gap)}</td><td>{cite(src)}</td></tr>"
                   for s, need, stock, gap, src in STOCK)
    return f'<div class="scroll"><table class="stock"><thead><tr><th>Slice</th><th>BAM need</th><th>Stock part</th><th>Gap left to build</th><th>Src</th></tr></thead><tbody>{rows}</tbody></table></div>'


CSS = """
:root{--bg:#fbfaf7;--fg:#1f2328;--mut:#5f6670;--card:#fff;--line:#e3e0d8;--acc:#2f6f5e;--l0:#f3f1ec;--l1:#e3efe9;--l2:#bfe0d1;--bam:#fff4d6}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){--bg:#15171a;--fg:#e6e6e3;--mut:#a0a6ad;--card:#1d2024;--line:#33373d;--acc:#7cc4ad;--l0:#1d2024;--l1:#1f3a32;--l2:#285a4a;--bam:#3a3320}}
:root[data-theme="dark"]{--bg:#15171a;--fg:#e6e6e3;--mut:#a0a6ad;--card:#1d2024;--line:#33373d;--acc:#7cc4ad;--l0:#1d2024;--l1:#1f3a32;--l2:#285a4a;--bam:#3a3320}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.5 system-ui,-apple-system,Segoe UI,sans-serif}
main{max-width:1100px;margin:0 auto;padding:24px 16px 80px}h1{font-size:26px;margin:0 0 4px}h2{margin:36px 0 10px;font-size:20px}
h3.lane{margin:22px 0 8px;font-size:14px;text-transform:uppercase;letter-spacing:.06em;color:var(--mut)}
.sub{color:var(--mut);margin:0 0 18px}.verdict{background:var(--card);border:1px solid var(--line);border-left:4px solid var(--acc);border-radius:10px;padding:14px 18px}
.verdict p{margin:6px 0}.verdict ul{margin:6px 0 0 18px;padding:0}
.top5{display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:10px;margin-top:12px}
.top5 div{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:10px 12px;font-size:13.5px}.top5 b{display:block;margin-bottom:4px}
.scroll{overflow-x:auto;border:1px solid var(--line);border-radius:10px;background:var(--card)}
table{border-collapse:collapse;width:100%;font-size:13px}th,td{padding:6px 8px;border-bottom:1px solid var(--line);text-align:left;vertical-align:top}
thead th{position:sticky;top:0;background:var(--card);font-size:12px;color:var(--mut)}
.matrix td{min-width:110px}.matrix th[scope=row]{white-space:nowrap}.l0{background:var(--l0);color:var(--mut)}.l1{background:var(--l1)}.l2{background:var(--l2)}
tr.bam th,tr.bam td{outline:2px solid var(--acc);outline-offset:-2px}
.legend{font-size:12.5px;color:var(--mut);margin:6px 0}.legend span{display:inline-block;width:12px;height:12px;border-radius:3px;vertical-align:-2px;margin:0 4px 0 10px}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;margin:8px 0;padding:10px 14px}
.card summary{cursor:pointer}.card .what{color:var(--mut)}.card dl{margin:10px 0 0}.card dt{font-size:12px;color:var(--mut);margin-top:8px}.card dd{margin:2px 0 0}
.steal{margin-top:10px;border-left:3px solid var(--acc);padding-left:10px}.steal span{font-size:12px;font-weight:600;color:var(--acc);text-transform:uppercase;letter-spacing:.05em}
.steal ul{margin:4px 0 0 18px;padding:0}.srcs{font-size:12px;color:var(--mut);margin-top:8px}
a.c{font-size:11px;color:var(--acc);text-decoration:none;border:1px solid var(--line);border-radius:4px;padding:0 4px;margin-left:3px}
svg.diag{width:100%;height:auto;background:var(--card);border:1px solid var(--line);border-radius:10px}
svg .t{font:600 14px system-ui;fill:var(--fg)}svg .b{font:600 12.5px system-ui;fill:var(--fg)}svg .s{font:11.5px system-ui;fill:var(--mut)}
svg .cv{fill:var(--l1);stroke:var(--line)}svg .ax{stroke:var(--line);stroke-width:2}svg .bamdot{fill:var(--acc)}
.two{display:grid;grid-template-columns:1fr 1fr;gap:14px}@media (max-width:760px){.two{grid-template-columns:1fr}}
.box{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px 16px}.box ul{margin:6px 0 0 18px;padding:0}
ol.src{font-size:12.5px;color:var(--mut);columns:2;column-gap:28px}@media (max-width:760px){ol.src{columns:1}}ol.src a{color:var(--fg)}
code{font-size:12.5px;background:var(--l0);padding:0 4px;border-radius:4px}
"""


def build() -> str:
    top5 = "".join(f"<div><b>{i}. {t}</b>{d} {cite(s)}</div>" for i, (t, d, s) in enumerate(TOP5, 1))
    sources = "".join(f'<li value="{i}"><a href="{html.escape(u)}">{html.escape(t)}</a></li>' for i, (t, u) in SOURCES.items())
    conv_list = "".join(f"<li><b>{html.escape(t)}</b> — {html.escape(d)} {cite(s)}</li>" for t, d, s in CONVERGED)
    div_list = "".join(f"<li><b>{html.escape(f)}</b>: {html.escape(l)} <i>vs</i> {html.escape(r)}. <span style='color:var(--acc)'>BAM: {html.escape(b)}</span></li>" for f, l, r, b in DIVERGED)
    return f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot Observability Prior Art</title><style>{CSS}</style></head><body><main>
<h1>Robot observability — prior art</h1>
<p class="sub">{len(ENTRIES)} entries across viewers, fleet ops, data platforms, AV log/resim and four mature adjacent domains · 2026-12-07 · Claude Code (Opus 5.5) · vault note: <i>Robot Observability — Prior Art (Research, 2026-12-07)</i></p>

<section class="verdict">
<p><b>Verdict: copy the field for Record, Keep and Look — it has converged, and BAM is already on the converged path. Build only Replay/Recompute and a cross-machine Find; nobody sells either for a small fleet.</b></p>
<ul>
<li><b>Converged:</b> MCAP as the kept file, a typed time span (event) as the hub noun, device × run × channel × event, edge ring + trigger + window with upload on demand, events as coded log records, layouts as data.</li>
<li><b>Confirms Zach's calls:</b> own the schema, viewers on top; one stream at several fidelities; events ride the log stream (OpenTelemetry made the same move in 2025–26 {cite([66])}); one RecordingPolicy value (= FleetWise campaigns, InOrbit config as code).</li>
<li><b>Challenges:</b> the recorder still keeps dumps and the low-rate log as <code>.rrd</code> — the field keeps MCAP; <code>Trigger.when</code> is free text — Sift, FleetWise and FOQA all use a real expression language that runs live <i>and</i> over history; the fixed 2 Hz thin log — historians use per-signal deadbands.</li>
<li><b>Replay + recompute:</b> no product ships it. The design exists — Zoox's reproducibility patent {cite([57])}, Applied's determinism-by-design {cite([51])}, Apex's fixed-order replay {cite([59])} — and the AV lesson is that determinism must be built in (fixed order, injected clock and RNG), never patched on.</li>
<li><b>Market:</b> RoboMaker shut, FleetWise closed to new customers, Freedom dormant, Foxglove's app closed, Formant pivoted to AI — build on open parts (MCAP, Rerun, Lichtblick, Transitive/ORO), borrow closed products' domain models.</li>
</ul>
<div class="top5">{top5}</div>
</section>

<h2>Who covers what — Record · Keep · Find · Look · Replay</h2>
<p class="legend">Shade = how much each covers the slice:<span style="background:var(--l0)"></span>none<span style="background:var(--l1)"></span>partial<span style="background:var(--l2)"></span>strong · last row is BAM today (data_recorder + robot_msgs + like_keras, Dec 7).</p>
{matrix_html()}

<h2>Where the field converged, where it forks</h2>
{svg_diagram()}
<div class="two" style="margin-top:12px"><div class="box"><b>Converged</b><ul>{conv_list}</ul></div><div class="box"><b>Diverged</b><ul>{div_list}</ul></div></div>

<h2>Stock part per BAM need — and the gap left</h2>
{stock_html()}

<h2>Every entry — approach, domain model, what to steal</h2>
<p class="sub">Click to open. Each claim's source is linked at the bottom of its card.</p>
{cards_html()}

<h2>Uncertain</h2>
<div class="box"><ul>
<li><b>"Lightning robotics":</b> no robotics observability or fleet company by that name found. Closest fits: INSAION (rolling MCAP buffer + timeline-range upload) {cite([36])}, Alloy Robotics (AI root cause over fleet logs) {cite([37])}, Woeden (event-based capture) {cite([38])}. Lightwheel is sim data, Lightning eMotors is EV telematics.</li>
<li>Rerun Hub pricing/deployment; Foxglove Pro list price; Groot2 source licence; Heex's exact pre/post window semantics (inferred from method names); Cruise and Aurora internals (pages blocked, snippets only); PI attribute names (from memory).</li>
<li>Tesla figures come from secondary summaries of talks; the trigger-classifier mechanism is from the patent {cite([54])}.</li>
</ul></div>

<h2>Sources</h2>
<ol class="src">{sources}</ol>
</main></body></html>"""


if __name__ == "__main__":
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(build(), encoding="utf-8")
    print(OUT, OUT.stat().st_size, "bytes")
