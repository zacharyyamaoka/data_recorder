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
    # second pass (2026-12-07)
    89: ("Freedom Robotics — docs index (llms.txt)", "https://docs.freedomrobotics.ai/llms.txt"),
    90: ("Freedom Robotics — severity escalation", "https://docs.freedomrobotics.ai/docs/alerts-severity-escalation"),
    91: ("Freedom Robotics — expected available", "https://docs.freedomrobotics.ai/docs/expected-available-management"),
    92: ("Freedom Robotics — bandwidth tuning", "https://docs.freedomrobotics.ai/docs/bandwidth-tuning"),
    93: ("Freedom Robotics — changelog (ends Apr 2023)", "https://docs.freedomrobotics.ai/changelog"),
    94: ("DroneDeploy acquires Rocos (Robot Report)", "https://www.therobotreport.com/dronedeploy-acquires-robotics-software-startu-rocos/"),
    95: ("Open-RMF rmf_api_msgs (task_state, task_log, log_entry)", "https://github.com/open-rmf/rmf_api_msgs"),
    96: ("ReductStore — conditional query", "https://www.reduct.store/docs/conditional-query"),
    97: ("ReductStore — query directives (#ctx_before/#ctx_after)", "https://www.reduct.store/docs/conditional-query/directives/querying"),
    98: ("ReductStore — data replication", "https://www.reduct.store/docs/guides/data-replication"),
    99: ("ros2_tracing", "https://github.com/ros2/ros2_tracing"),
    100: ("CARET (TIER IV)", "https://github.com/tier4/caret"),
    101: ("TIER IV driving_log_replayer v2 — overview", "https://tier4.github.io/driving_log_replayer_v2/overview"),
    102: ("TIER IV driving_log_replayer — result format", "https://tier4.github.io/driving_log_replayer/result_format"),
    103: ("Isaac ROS Data Recorder — event recorder", "https://nvidia-isaac-ros.github.io/v/release-3.2/repositories_and_packages/isaac_ros_nova/isaac_ros_data_recorder/tutorials/tutorial_event_recorder_realsense.html"),
    104: ("LeRobotDataset v3", "https://huggingface.co/docs/lerobot/lerobot-dataset-v3"),
    105: ("RLDS (archived Nov 2025)", "https://github.com/google-research/rlds"),
    106: ("SwRI bag-database (archived)", "https://github.com/swri-robotics/bag-database"),
    107: ("Picnic — Intelligent Control Center", "https://jobs.picnic.app/blogs/our-vision-of-building-an-intelligent-control-center-for-fulfilment"),
    108: ("Ember Robotics (YC launch)", "https://www.ycombinator.com/launches/MlX-ember-robotics-datadog-for-robots"),
    109: ("OTTO Fleet Manager release (secondary)", "https://www.robotics247.com/article/otto_motors_releases_software_to_provide_new_visibility_into_mobile_robot_fleet_performance"),
    110: ("MiR Insights", "https://mobile-industrial-robots.com/products/software/mir-insights"),
    111: ("Brain Corp — BrainOS", "https://braincorp.com/brain-os"),
}

SLICES = ("Record", "Keep", "Find", "Look", "Replay")

# ------------------------------------------------------------------------------------------------------------ the entries
# Each: name, lane, what, model (domain nouns), approach/features, posture, steal (list), sources, matrix {slice: (0-2, text)}
# Optional: new=True (added in the second pass, badged), vault="..." (vault notes behind the entry, shown beside the web sources)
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
    dict(name="Foxglove SDK sinks", lane="Viewers & formats", new=True,
         what="The Foxglove SDK's own shape: Context → typed Channels → Sinks.",
         model="Context · Channel (typed, schema-bound) · Sink (MCAP file writer, local WebSocket server, remote-access gateway with a device token).",
         features="Sinks are added and removed at runtime; with no sink configured the message is dropped.",
         posture="SDK open (MIT).",
         steal=["The recorder is a <b>sink</b> and backends are swappable — Zach's Dec 4 call, already shipped by a vendor. Copy the shape, not the dependency."],
         src=[], vault="Foxglove SDK documentation (clipping)",
         m={"Record": (1, "typed channels"), "Keep": (1, "MCAP sink"), "Find": (0, "—"), "Look": (1, "WS sink"), "Replay": (0, "—")}),
    dict(name="Isaac ROS Data Recorder", lane="Viewers & formats", new=True,
         what="NVIDIA's MCAP recorder with an event recorder, a validator and a replayer.",
         model="Event = start/end (services) · look_back_window (default 60 s) · rolling MCAP splits (max_bag_duration ≤ look-back) · H.264 CompressedImage.",
         features="The look-back ring is rotating files on <b>disk</b>, not RAM; it keeps a matching window after the end; isaac_ros_data_validation checks drops/desync; isaac_ros_data_replayer plays back.",
         posture="Open source (licence unverified).",
         steal=["A <b>disk ring of split files</b> for video/depth beside the RAM ring for small signals.",
                "An event is a span (start/end); run a validator on every dump."],
         src=[103],
         m={"Record": (1, "MCAP + H.264"), "Keep": (2, "disk look-back"), "Find": (0, "—"), "Look": (0, "—"), "Replay": (1, "replayer")}),
    dict(name="Cell cameras (Frigate, tplot2)", lane="Viewers & formats", new=True,
         what="A camera on the cell as a recorder with a frame API; video on the telemetry scrubber.",
         model="Frigate: 24/7 recording · still at time t · clip t1..t2. tplot2: video synced to the plot timeline.",
         features="Zach 2024: \"Using a video of the robot! So smart. It's like being able to rewatch the past\"; Nov 2026: cameras \"allows me to do replay\".",
         posture="Frigate, go2rtc open.",
         steal=["The observability camera is a channel with a <b>frame-at-t</b> API, on the recorder's clock."],
         src=[], vault="Frigate (SOFTWARE); Observability Cameras (2026-10-18); Kaizen; Security Camera",
         m={"Record": (1, "video"), "Keep": (2, "24/7 NVR"), "Find": (1, "clip by range"), "Look": (1, "frames"), "Replay": (1, "rewatch")}),
    dict(name="Formant", lane="Fleet / ops",
         what="Closed SaaS for robot fleet ops: agent → cloud dashboards, teleop, events; pivoted to an AI layer (F3, 2025).",
         model="Device (selected by tags) · typed Stream (numeric, bitset, text, location, health…) · Datapoint · Asset (big media, by URL) · Event (severity, datapoint/online/offline triggers, stateful) · Annotation (time span + template).",
         features="Per-stream rate caps (0–5 Hz); four agent buffers reported as their own stream; on-demand streams stay on robot until requested and show as a purple span on the timeline.",
         posture="Closed, per-device enterprise pricing.",
         steal=["<b>Mark uploaded/available spans on the timeline</b> — Keep made visible in Look.",
                "Report the ring's own fill level as a stream, so a full buffer is visible, not silent.",
                "<i>2nd pass, from the vault's Formant docs mirror:</i> <b>task summaries</b> (a JSON Schema you upload, one summary per mission = a pick summary row); <b>intervention requests</b> recorded as data; event actions that <b>switch ingestion config</b>; stateful events with <code>jq</code>; immutable events; drops raise <code>Throttled</code> in the producer; <code>$.agent.health</code>; telemetry (stored) vs realtime (never stored); ClickHouse SQL analytics; 6-month default retention."],
         src=[22, 23, 24, 25], vault="Formant (DOCS) mirror; Format Documentation (Zach, Jul 2025)",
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
    dict(name="Freedom Robotics", lane="Fleet / ops", new=True,
         what="Closed fleet SaaS, dormant (changelog ends Apr 2023). Its full guide set is mirrored in the vault; Zach read it while live (Jul 2025).",
         model="Account → Fleet → Zone (nested) → Device → Topic (ROS-style name + type); Agent (ROS / Python / Protobuf / REST); Smart Alert; Statistic; Deployment → Service.",
         features="Alert types: data outside bounds, not connected, not active, system resources, topic bandwidth. <b>Severity escalates by duration</b>; notifications with min duration + dedup; <b>Investigate opens the replay at the alert</b>; resolve needs a comment. <b>Expected Available</b> (schedule / active / boolean / JSON-LISP expression over topic values) gates alerts and is the statistics denominator. Per-topic upload Hz with wildcards; upload-queue length as health; share-link for a time range; alert heatmap on the fleet map.",
         posture="Closed; dormant, no acquisition found.",
         steal=["An <b>availability denominator</b> written as an expression, used to gate alerts and compute uptime.",
                "Escalate by how long a problem lasts; min-duration + dedup before notifying; Investigate = open the replay at the alert.",
                "Zach, Jul 2025: \"logging polciies or application triggers … are all just policies ontop of the context\"."],
         src=[89, 90, 91, 92, 93], vault="MOC - Freedom Robotics Guides (79 pages); Freedom Robotics Docs (Zach)",
         m={"Record": (1, "topics"), "Keep": (1, "per-topic Hz"), "Find": (2, "alerts, availability"), "Look": (1, "stream, heatmap"), "Replay": (1, "replay at alert")}),
    dict(name="Open-RMF", lane="Fleet / ops", new=True,
         what="Open fleet manager; its task log is shaped like the task.",
         model="task_state (booking, assignee, status, phases, interruptions, cancellation) · task_log = phases{i: {log[], events{j: [log_entry]}}} · log_entry {seq (monotonic), tier info|warning|error, unix_millis_time, text}.",
         features="Fleet adapters push state over a websocket to rmf-web's api-server (Postgres).",
         posture="Open (Apache-2.0), alive.",
         steal=["A <b>task-shaped log</b>: pick → phase (approach, grasp, lift, place) → event → entries with a monotonic seq — Zach's Nov 13 procedure → step, standardised."],
         src=[95],
         m={"Record": (2, "task log tree"), "Keep": (0, "—"), "Find": (1, "by task"), "Look": (1, "rmf-web"), "Replay": (0, "—")}),
    dict(name="Dexory", lane="Fleet / ops", new=True,
         what="Warehouse-scanning fleet; ROSCon talk Zach took notes on (Jul 2025).",
         model="Rolling 10-minute rosbag buffer · auto-save on failure · release: freeze → endurance → a couple of robots → fleet.",
         features="500 GB bags are the pain; remote debug over Tailscale. Zach: \"They always have 10 minutes backwards of rosbags. if automtically trigger then perhaps it saves it?\"",
         posture="Internal.",
         steal=["A disk ring measured in minutes for heavy data; staged rollout gated on recorded KPIs."],
         src=[], vault="Dexory (ORG); Mobile Robotics Scale-up Leveraging ROS (PRESENTATION)",
         m={"Record": (1, "rosbags"), "Keep": (2, "10 min disk ring"), "Find": (0, "—"), "Look": (0, "—"), "Replay": (1, "sim + bag tests")}),
    dict(name="Picnic ICC · Ember · fleet BI", lane="Fleet / ops", new=True,
         what="Operator-verdict logging (Picnic), prioritised sync (Ember), and the business-outcome dashboards of Brain Corp, Locus, MiR, OTTO.",
         model="Picnic: alert = dbt SQL model over ClickHouse every 30–60 s → operator accept/reject, verdict logged with a reason. Ember: edge analysis + prioritised sync. BI vendors: area cleaned, picks/hour, OEE; OTTO replays fleet snapshots as video.",
         features="Always-accepted alerts get automated; always-rejected ones get fixed. Rocos went to DroneDeploy (2021). Balena / Mender / ThingsBoard / Miru are the control plane under a recorder (Zach's Dec 4 call: balenaOS).",
         posture="Closed (blogs, launch pages).",
         steal=["<b>Log your verdict on every trigger</b> as a coded event — the training signal for the rules themselves.",
                "An explicit upload priority: events before bulk."],
         src=[107, 108, 109, 110, 111, 94],
         m={"Record": (1, "verdicts"), "Keep": (1, "priority sync"), "Find": (1, "KPIs"), "Look": (2, "BI dashboards"), "Replay": (0, "—")}),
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
    dict(name="ReductStore", lane="Data platforms", new=True,
         what="Open time-series blob store for the edge; the store under INSAION. Evaluated by Zach Jul 2025 as the edge tier.",
         model="Bucket (FIFO quota drops oldest / HARD refuses writes) · Entry (one source) · Record (timestamp, content type, string labels) · Replication task (source → remote, entry globs, when, dst_prefix).",
         features="JSON conditional queries: <code>{\"&amp;code\": {\"$eq\": \"GRASP_SLIP\"}}</code> with directives <code>#ctx_before</code>/<code>#ctx_after</code> that pull the window around each match; replication backed by a transaction log, copies only new records.",
         posture="Open core, Rust, alive (licence details unverified).",
         steal=["A trigger as one <b>data-shaped condition that carries its own window</b>; the same condition picks what syncs edge → central. TOML-able, so it fits BAM's trigger rules.",
                "A FIFO-quota bucket is a disk ring for free."],
         src=[96, 97, 98, 36], vault="ReductStore - Evaluation for BAM Data Strategy; How to know it's right (Zach, Nov 2025)",
         m={"Record": (1, "labels"), "Keep": (2, "FIFO + replication"), "Find": (2, "conditions + ctx"), "Look": (0, "—"), "Replay": (0, "—")}),
    dict(name="LeRobotDataset v3 + RLDS", lane="Data platforms", new=True,
         what="The open episode formats for robot learning.",
         model="LeRobot v3: meta/info.json (schema, fps, path templates) · meta/stats.json · meta/episodes/ (offsets) · many episodes per Parquet/MP4 shard. RLDS: episode metadata + steps with is_first / is_last / is_terminal.",
         features="v2's one-file-per-episode broke at scale; episodes are rebuilt from offsets. RLDS: is_last without is_terminal = truncated (repo archived Nov 2025). Zach 2025: \"We should defintly be based around this...\"",
         posture="Open; LeRobot very active.",
         steal=["A pick is an <b>index row</b> (pick_id, start/end, outcome, offsets into shared chunks), never its own file.",
                "Terminal vs truncated, so an e-stopped pick is never read as finished."],
         src=[104, 105], vault="like_keras dataset notes (Zach, 2025); MOC - Run Data (Nov 17 2026)",
         m={"Record": (2, "episode schema"), "Keep": (2, "sharded"), "Find": (1, "episode index"), "Look": (1, "visualizer"), "Replay": (1, "dataset replay")}),
    dict(name="SwRI bag-database (cautionary)", lane="Data platforms", new=True,
         what="Web catalog over a directory of ROS 1 bags; archived Jun 2025.",
         model="Watched directory · bag metadata · search · REST · post-process scripts.",
         features="Died with its container format.",
         posture="Open, archived.",
         steal=["Index your own records (robot_msgs + coded events), not the file format."],
         src=[106],
         m={"Record": (0, "—"), "Keep": (1, "bags"), "Find": (2, "search"), "Look": (0, "—"), "Replay": (0, "—")}),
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
         steal=["<b>Shadow mode</b>: run a candidate planner/grasp scorer beside the live one, log disagreements as coded events, use them as triggers. BAM already has the tap: <code>live.shadow()</code> (like_keras 692fad6).",
                "Every fixed failure becomes a frozen clip every future build replays.",
                "<i>2nd pass, vault talk clippings (AI Day 2022, Autonomy Day 2019, ICCV25):</i> three trigger kinds — hand rules, small nets, and <b>predicted vs what happened</b>; retroactive labelling (\"rewind time\"); old failures replayed against every new network; curated eval sets (126 clips → 13,900 fixed training clips)."],
         src=[54, 55], vault="Tesla AI Day 2022; How AI Powers Self-Driving Tesla; Ashok Elluswamy ICCV25",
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
    dict(name="Mytra (Actuate 2025)", lane="AV log & resim", new=True,
         what="Warehouse robots: every move auto-recorded to MCAP and replayed headless as tests.",
         model="Bot MCAP (cached on bot, some uploaded) · headless service replay from the MCAP · open-loop CI suite of good scenarios · mock bot at scale · OTA canary on one robot.",
         features="Zach's notes on the talk: \"They record all the data so that they can iterate faster on historical data... like automated unit tests..\" and \"This is the #1 reason I want to use simulation!!!\"",
         posture="Internal practice (conference talk).",
         steal=["Every dump is a candidate replay test; promote the good ones into CI."],
         src=[], vault="Actuate 2025 - Unnatural Selection (Video); Mytra (ORG); MOC - Testing Robotic Systems",
         m={"Record": (2, "MCAP every move"), "Keep": (1, "cache on bot"), "Find": (0, "—"), "Look": (1, "Foxglove"), "Replay": (2, "replay as CI")}),
    dict(name="TIER IV log replayer + ros2_tracing / CARET", lane="AV log & resim", new=True,
         what="Open-source replay-as-test for Autoware, and the ROS 2 tracing stack.",
         model="Scenario = pre-filtered rosbag2 (input topics, time range) + pass conditions → open-loop Autoware → evaluators → result.jsonl (last line = verdict) + result bag; update-condition. ros2_tracing: LTTng tracepoints in rcl/rclcpp/rmw, snapshot mode; CARET: path latency.",
         features="ros2_tracing: a trace started late can't be decoded without its init metadata. CARET hooks via LD_PRELOAD and measures latency along a declared path.",
         posture="Open (Apache-2.0), alive.",
         steal=["A <b>replay case</b> = input slice + conditions → verdict file; last run's numbers become the next run's ruler.",
                "Pin a <b>start-of-run snapshot</b> (versions, wiring, params) into every dump; measure latency per declared path."],
         src=[101, 102, 99, 100], vault="MOC - Pipeline Profiler; MOC - Data Recorder",
         m={"Record": (1, "tracepoints"), "Keep": (1, "snapshot mode"), "Find": (0, "—"), "Look": (1, "Trace Compass"), "Replay": (2, "open-loop + verdict")}),
    dict(name="Actuate 2024: Blue River, farm-ng", lane="AV log & resim", new=True,
         what="Two talks Zach photographed: what to log, and where replay sits in verification.",
         model="Blue River log header: monotonic + realtime time, send + arrival time per message, start times, boot UUID of every device. farm-ng ladder: flat sim → MuJoCo → log replay (Foxglove/Rerun) → live test.",
         features="Zach's notes: \"Code looks the same wether in sim, real or logs\", \"Log over verbose\", \"New rule, nothing custom!!!\"",
         posture="Talks (Actuate 2024).",
         steal=["<b>Boot UUID + two clocks</b> in the run header — what makes the rig PC + mini PC timeline joinable.",
                "Replay is a rung between sim and live, not a substitute for either."],
         src=[], vault="Actuate notes (APPLE NOTE); Sources/Images/Actuate notes 1, 5, 6",
         m={"Record": (2, "header discipline"), "Keep": (0, "—"), "Find": (0, "—"), "Look": (0, "—"), "Replay": (1, "ladder")}),
    dict(name="copper-rs / Basis", lane="AV log & resim", new=True,
         what="Robot runtimes whose log is the replay input.",
         model="copper-rs: one log of every message + the clock; a per-cycle record of each task's output and timing; fsck / log-stats. Basis: MCAP + deterministic_replay.",
         features="Zach on copper: \"This is exactly what I was thinking\".",
         posture="Open source.",
         steal=["A per-tick record of every component's output and timing is the cheapest input log for recompute."],
         src=[], vault="Robot Control Architectures Beyond ros2_control (2026-11-15)",
         m={"Record": (2, "every message + clock"), "Keep": (1, "log"), "Find": (0, "—"), "Look": (0, "—"), "Replay": (2, "deterministic")}),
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

ENTRIES += [
    dict(name="Diagnostics records (ros2_medkit, PX4 events)", lane="Adjacent domains", new=True,
         what="The vault's diagnostics lane, which the first pass cited without its contents.",
         model="Seven record kinds (signal, live value, diagnostic, procedure → step, event, log, metric) on run_id + one clock; ros2_medkit/SOVD fault lifecycle PREFAILED → CONFIRMED → HEALED with freeze frames and a rosbag around each fault; PX4/MAVLink events declared with id + typed args.",
         features="Greenwave / Autoware: the observer judges staleness against a period the producer declared; \"can't tell\" is never green.",
         posture="Open.",
         steal=["PX4's <b>declared events</b> are the event-code registry; a confirmed fault opens a dump the way medkit captures a bag."],
         src=[], vault="C - Logs, Events, Diagnostics, Procedures; C - Diagnostics Record; ros2_medkit (SOFTWARE); MOC - Diagnostics",
         m={"Record": (2, "7 kinds, declared events"), "Keep": (1, "freeze frames"), "Find": (1, "fault model"), "Look": (0, "—"), "Replay": (0, "—")}),
    dict(name="dora logs · app flight recorders · changepoints", lane="Adjacent domains", new=True,
         what="Logs as a dataflow topic; save-the-last-N-seconds recorders readable by agents; shift detection over KPI series.",
         model="dora: node.log(level, msg, fields) → dora/logs topic. Jam.dev: rolling 2-min buffer + MCP server; Playwright/rrweb: filmstrip + event lanes on one clock. E-Divisive (Hunter, Otava): 12,321 changepoints → 178 commits.",
         features="Recorder subscribes to the log topic like any port; agents read dumps over MCP (Alloy does it for fleets).",
         posture="Open (dora, Playwright, rrweb, Otava); Jam.dev closed.",
         steal=["Expose dumps to agents through MCP.", "Once recompute runs nightly, detect shifts in its per-SHA match rate; don't eyeball them."],
         src=[], vault="Python - Dora User Guide; C - Flight Recorder Debugging; C - Trace Viewer Shape; C - Changepoint Detection (E-Divisive)",
         m={"Record": (1, "log topic"), "Keep": (2, "rolling buffer"), "Find": (1, "shifts"), "Look": (1, "filmstrip"), "Replay": (1, "agent-readable")}),
]

BAM_ROW = {"Record": (2, "robot_msgs + coded events"), "Keep": (2, "ring, run/1.x, RecordingPolicy"),
           "Find": (1, "catalog.py, 2 machines"), "Look": (2, "Rerun robot-view"), "Replay": (1, "review replay + shadow tap")}

# ------------------------------------------------------------------------------------------------- converged / diverged
CONVERGED = [
    ("MCAP is the kept container", "ROS 2 default, Foxglove-native, read by Lichtblick and PlotJuggler, imported by Rerun", [9, 18, 7]),
    ("One hub noun: a typed time span", "Foxglove Event, Roboto Event, Sift Annotation, Formant Annotation, FOQA exceedance, Heex event", [13, 41, 46, 22, 75]),
    ("Device × run/session × channel × event", "the core schema in nearly every platform", [41, 46, 13, 39]),
    ("Edge ring + trigger + window, then upload on demand", "rosbag2 snapshot, Foxlet, Formant on-demand, INSAION, Viam, FleetWise", [18, 15, 24, 36, 31, 33]),
    ("Events are log records with a code", "OTel 2025–26, DLT non-verbose, DEM, Zach's Oct 23 decision", [66, 78, 77]),
    ("Layouts are data, kept apart from the data source", "Rerun .rbl, Foxglove JSON/dataclasses, PlotJuggler XML", [4, 12, 19]),
    ("Low-cardinality identity, high-cardinality payload", "OTel Resource, Prometheus/Loki labels, Datadog tags", [67, 70, 71]),
    ("An incident becomes a replay test", "Tesla, Mytra, TIER IV replayer, Waymo/Aurora, Zach (Jun 2026)", [55, 101, 58]),
    ("A task-shaped log: run → step → event", "Open-RMF task_log, Orbit Run → RunEvent, FOQA phase, Formant task summary", [95, 39, 75]),
    ("A run header makes a dump readable alone", "OTel Resource, Blue River boot UUID + clocks, ros2_tracing init, MCAP Metadata", [67, 99, 9]),
]
DIVERGED = [
    ("Where triggers run", "edge, before upload (FleetWise, Heex, Tesla)", "cloud, after ingest (Formant, Roboto, Viam cloud)", "edge (data_recorder rules) — add retroactive runs"),
    ("Store everything vs filter at edge", "store all, search later (Roboto, Sift)", "filter at edge (Heex, Tesla)", "both: thin always + rich around events"),
    ("Who owns the schema", "vendor stream types (Formant, Rerun archetypes)", "your schema in the file (MCAP, FleetWise catalog)", "own it: robot_msgs"),
    ("Viewer- vs fleet-centric", "one recording deep (Rerun, PlotJuggler)", "many robots wide (Formant, InOrbit)", "robot-view deep; Z0 summary thin"),
    ("Replay", "open-loop playback (rosbag2, Foxglove)", "deterministic recompute / resim (Zoox, Applied, Apex)", "nothing yet — the main build"),
    ("Open vs closed", "open parts (MCAP, Rerun, Lichtblick, Transitive, ORO)", "closed platforms (Formant, Foxglove app, Roboto)", "open parts; market churn says so"),
    ("Where events come from", "inside the stack (Heex, Formant custom, PX4)", "computed afterwards (Roboto, Sift, FOQA)", "inside; add backfill"),
    ("Where the ring lives", "RAM (rosbag2 snapshot, JFR, BAM RingSink)", "disk splits (Isaac, Dexory, ReductStore FIFO)", "RAM today; heavy channels belong on disk"),
]

# ------------------------------------------------------------------------------------------------------- stock-part table
STOCK = [
    ("Record", "Schema of record", "robot_msgs dataclasses → MCAP jsonschema; OTel-style Resource", "Resource header (robot, site, SHA, hw rev) once per run in MCAP Metadata", [9, 67]),
    ("Record", "Coded events", "LogRecord meta code/args (done Dec 7); DLT/OTel semconv dictionary", "A versioned event-code registry with a schema per code, linted", [66, 78]),
    ("Record", "Run header (2nd pass)", "MCAP Metadata; Blue River header; ros2_tracing init snapshot", "Boot UUID per machine, monotonic + wall clock, send + arrival time, graph/config snapshot pinned into every dump", [9, 99]),
    ("Record", "Pick / episode record (2nd pass)", "LeRobot v3 episode index; Open-RMF task_log; RLDS flags", "One index row per pick (offsets into shared chunks), phases as steps, terminal vs truncated", [104, 95, 105]),
    ("Record", "Diagnostics lifecycle", "io-diagnostics DiagnosticRecord + AUTOSAR DEM semantics", "Debounce, freeze frame at first/last, aging, per-cycle scoping", [77]),
    ("Keep", "Kept container", "MCAP, 60 s chunks (run/1.x)", "Move recorder dumps + low-rate log off .rrd onto run/1.x MCAP (merge the two recorders)", [9, 18]),
    ("Keep", "Ring + trigger", "data_recorder RingSink + Trigger/Window/budget (exists)", "FleetWise fields: rising edge, min re-trigger interval, priority, expiry; lock dumped spans (EDR)", [33, 79]),
    ("Keep", "Always-on thin log", "historian deadband / swinging door", "Per-channel deadband in Fidelity instead of fixed 2 Hz", [80]),
    ("Keep", "Heavy-channel ring (2nd pass)", "Isaac look-back splits; ReductStore FIFO bucket", "Disk ring of rolling MCAP splits for video/depth beside the RAM ring", [103, 96]),
    ("Keep", "Upload", "Foxlet pattern: index all, upload on demand, protect pending; INSAION jobs", "The uploader box (Nov 30 P1) — not built", [15, 36]),
    ("Find", "Catalog", "data_recorder catalog.py + Rerun local catalog / DataFusion", "Per-chunk card: per-signal stats (Roboto) + count/max-gap (Applied); reach every machine", [41, 52, 88]),
    ("Find", "Rules live + over history", "Sift CEL rules; ReductStore JSON conditions with #ctx windows; FOQA reprocessing", "Give Trigger.when a real expression language (CEL; ReductStore's form if it becomes the edge store) and a backfill verb", [46, 97, 75]),
    ("Find", "Availability + alerting (2nd pass)", "Freedom expected-available, escalation, dedup", "Expected-available expression as uptime denominator and alert gate; escalate by duration", [91, 90]),
    ("Find", "Fleet summary (Z0)", "W&B summaries, robot_activity; Transitive's ClickHouse + Grafana", "Link each KPI point to its moment on the timeline (OTel exemplars)", [30, 69]),
    ("Look", "Viewers", "Rerun (blueprints) + Foxglove/Lichtblick on the same MCAP; Groot2 for BT; PlotJuggler", "One layout dataclass compiled to .rbl and Foxglove JSON", [4, 12, 17, 20]),
    ("Replay", "Recompute + verify", "like_keras pure forward; Drake Context pattern; Rerun segment layers", "Replay runner (fixed order, injected clock + RNG), comparator with Zoox three-way verdict, recompute@sha layer", [57, 62, 5]),
    ("Replay", "Replay case (2nd pass)", "TIER IV driving_log_replayer; Mytra's MCAP CI", "Scenario = input slice + conditions → verdict file; promote dumps into CI", [101, 102]),
    ("Replay", "Replayability gate", "Applied's segment quality metrics", "Store count/max gap per required channel per chunk at ingest", [52]),
    ("Replay", "Shadow mode", "Tesla data engine; like_keras live.shadow() (692fad6, exists)", "Disagreement and predicted-vs-happened as coded events and triggers", [54, 55]),
]

TOP5 = [
    ("Zoox's reproducibility check, as a replay case", "Replay logged inputs through the same SHA; verdict = matches / behaviour change / non-deterministic; dump keyframes + RNG on mismatch. Package it the TIER IV way (input slice + conditions → verdict file) so every dump can become a CI test, as Mytra does.", [57, 101]),
    ("FleetWise's campaign schema", "Fill out RecordingPolicy/Trigger: rising edge, min re-trigger interval, post <i>and</i> pre window (BAM has both), sample caps, priority, expiry, upload condition.", [33]),
    ("Foxlet's 'index everything, upload on demand'", "Plus Formant's coloured span on the timeline for what is available where.", [15, 24]),
    ("Roboto + Applied's ingest cards", "Per-signal stats and per-topic count/max-gap per chunk: Find becomes an index lookup and replay only starts where it will succeed.", [41, 52]),
    ("One rule language for live and history", "Written once (Sift CEL), run on the edge and backfilled over months; ReductStore's form also carries the window and drives edge → central sync.", [46, 97]),
]


# Zach's own earlier conclusions found by the second pass (raw notes, verbatim; typos kept). (date, quote, where)
OWN = [
    ("2024-02", "ROSbags you can reply back data, change algorithim, and see how it performs.", "Collecting Data"),
    ("2024-04-25", "Keep ROSBAGS for the last day or something? If something goes wrong then mode into permanent storage", "Data Logger (Notion)"),
    ("2024-09", "Code looks the same wether in sim, real or logs · Log over verbose · New rule, nothing custom!!!", "Actuate 2024 notes"),
    ("2025-04", "There is huge value in observability and looking your self at time series data.", "Notes 5 (Apple)"),
    ("2025-05-17", "it must be the only way!!! … you need to be able to inject in the lgoger…", "RobMoSys (BOK)"),
    ("2025-07-23", "Interesting that they do events aftewards… instead of inside the stack…", "bam_ros_common, on Roboto"),
    ("2025-07-25", "the better approach really is for a bystander on the side to just listen and log.", "Spec Doc"),
    ("2025-07-26", "logging polciies or application triggers for UI, etc these are all just policies ontop of the context.", "Freedom Robotics Docs"),
    ("2025-07-26", "very similiar component break down to what I was thinking about … not sure about for internal dev..", "Heex Documentaiton"),
    ("2025-07-26", "On board event processing is super important so that you can reduce data before you sent it away!!", "Timeline view of robotics data"),
    ("2025", "This is a really good reference!!! We should defintly be based around this...", "like_keras dataset notes, on LeRobot v3"),
    ("2026-06-17", "They record all the data so that they can iterate faster on historical data... like automated unit tests..", "on Mytra, Actuate 2025"),
    ("2026-07-21", "Whenever I can buy something that does an quite good job. DO IT BASICALLY EVERYTIME!!!", "DP - Visualizer"),
    ("2026", "We cannot get the counterfactual", "Q - Should I use a simulator"),
]

SECOND_PASS = dict(candidates=868, mirrors="Freedom guides (79 pages), Formant docs (402 pages)", relevant=333, used=35)


# ----------------------------------------------------------------------------------------------------------- rendering
def cite(ids: list[int]) -> str:
    return "".join(f'<a class="c" href="{html.escape(SOURCES[i][1])}" title="{html.escape(SOURCES[i][0])}">{i}</a>' for i in ids)


def matrix_html() -> str:
    head = "".join(f"<th>{s}</th>" for s in SLICES)
    rows = []
    for entry in ENTRIES + [dict(name="BAM today", m=BAM_ROW, lane="")]:
        cells = "".join(f'<td class="l{entry["m"][s][0]}">{html.escape(entry["m"][s][1])}</td>' for s in SLICES)
        cls = ' class="bam"' if entry["name"] == "BAM today" else ""
        badge = ' <span class="new">2nd</span>' if entry.get("new") else ""
        rows.append(f'<tr{cls}><th scope="row">{html.escape(entry["name"])}{badge}</th>{cells}</tr>')
    return f'<div class="scroll"><table class="matrix"><thead><tr><th>Who</th>{head}</tr></thead><tbody>{"".join(rows)}</tbody></table></div>'


def cards_html() -> str:
    out, lane = [], None
    for entry in ENTRIES:
        if entry["lane"] != lane:
            lane = entry["lane"]
            out.append(f'<h3 class="lane">{lane}</h3>')
        steal = "".join(f"<li>{s}</li>" for s in entry["steal"])
        badge = ' <span class="new">2nd pass</span>' if entry.get("new") else ""
        vault = f' · Vault: <i>{html.escape(entry["vault"])}</i>' if entry.get("vault") else ""
        out.append(f"""<details class="card"><summary><b>{html.escape(entry['name'])}</b>{badge} <span class="what">{entry['what']}</span></summary>
<dl><dt>Domain model</dt><dd>{entry['model']}</dd><dt>Approach &amp; features</dt><dd>{entry['features']}</dd>
<dt>Open / pricing</dt><dd>{entry['posture']}</dd></dl>
<div class="steal"><span>Steal this</span><ul>{steal}</ul></div><div class="srcs">Sources {cite(entry['src']) or '—'}{vault}</div></details>""")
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
               "Viewer- vs fleet-centric": 0.3, "Replay": 0.05, "Open vs closed": 0.15,
               "Where events come from": 0.3, "Where the ring lives": 0.2}[fork]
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
.new{font-size:10.5px;font-weight:600;color:var(--acc);border:1px solid var(--acc);border-radius:4px;padding:0 4px;vertical-align:1px}
ol.own{margin:6px 0 0 18px;padding:0;font-size:13.5px}ol.own li{margin:3px 0}ol.own b{color:var(--acc)}
"""


def build() -> str:
    own = "".join(f"<li><b>{html.escape(d)}</b> — “{html.escape(q)}” <i>({html.escape(w)})</i></li>" for d, q, w in OWN)
    new_n = sum(1 for e in ENTRIES if e.get("new"))
    sp = SECOND_PASS
    top5 = "".join(f"<div><b>{i}. {t}</b>{d} {cite(s)}</div>" for i, (t, d, s) in enumerate(TOP5, 1))
    sources = "".join(f'<li value="{i}"><a href="{html.escape(u)}">{html.escape(t)}</a></li>' for i, (t, u) in SOURCES.items())
    conv_list = "".join(f"<li><b>{html.escape(t)}</b> — {html.escape(d)} {cite(s)}</li>" for t, d, s in CONVERGED)
    div_list = "".join(f"<li><b>{html.escape(f)}</b>: {html.escape(l)} <i>vs</i> {html.escape(r)}. <span style='color:var(--acc)'>BAM: {html.escape(b)}</span></li>" for f, l, r, b in DIVERGED)
    return f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot Observability Prior Art</title><style>{CSS}</style></head><body><main>
<h1>Robot observability — prior art</h1>
<p class="sub">{len(ENTRIES)} entries ({new_n} added in the second pass) across viewers, fleet ops, data platforms, AV log/resim and mature adjacent domains · 2026-12-07 · Claude Code (Opus 5.5) · vault note: <i>Robot Observability — Prior Art (Research, 2026-12-07)</i></p>

<section class="verdict">
<p><b>Verdict: copy the field for Record, Keep and Look — it has converged, and BAM is already on the converged path. Build only Replay/Recompute and a cross-machine Find; nobody sells either for a small fleet.</b></p>
<ul>
<li><b>Converged:</b> MCAP as the kept file, a typed time span (event) as the hub noun, device × run × channel × event, edge ring + trigger + window with upload on demand, events as coded log records, layouts as data.</li>
<li><b>Confirms Zach's calls:</b> own the schema, viewers on top; one stream at several fidelities; events ride the log stream (OpenTelemetry made the same move in 2025–26 {cite([66])}); one RecordingPolicy value (= FleetWise campaigns, InOrbit config as code).</li>
<li><b>Challenges:</b> the recorder still keeps dumps and the low-rate log as <code>.rrd</code> — the field keeps MCAP; <code>Trigger.when</code> is free text — Sift, FleetWise, FOQA, Freedom, Formant and ReductStore all use a real expression language that runs live <i>and</i> over history; the fixed 2 Hz thin log — historians use per-signal deadbands.</li>
<li><b>Replay + recompute:</b> no product ships it for a generic stack. The design exists — Zoox's reproducibility patent {cite([57])}, Applied's determinism-by-design {cite([51])}, Apex's fixed-order replay {cite([59])} — and the packaging exists too: TIER IV's open-source replayer turns an input slice + conditions into a verdict file {cite([101])}, and Mytra turns every MCAP incident into a CI test. Determinism must be built in (fixed order, injected clock and RNG), never patched on.</li>
<li><b>Second pass adds two challenges:</b> heavy channels want a <b>disk ring</b> of rolling files (Isaac {cite([103])}, Dexory, your own 2024 note), and every dump must carry a <b>run header</b> (boot UUIDs, both clocks, graph, config) or it can't be read alone (ros2_tracing {cite([99])}, Blue River).</li>
<li><b>Market:</b> RoboMaker shut, FleetWise closed to new customers, Freedom dormant (changelog ends 2023), Rocos absorbed (2021), SwRI bag-database and RLDS archived (2025), Foxglove's app closed, Formant pivoted to AI — build on open parts (MCAP, Rerun, Lichtblick, LeRobot, ReductStore, Open-RMF, Transitive/ORO), borrow closed products' domain models.</li>
</ul>
<div class="top5">{top5}</div>
</section>

<h2>What you concluded earlier (second pass)</h2>
<p class="sub">Your own words from raw notes, oldest first. The design has been stable for two years; the first pass had none of these.</p>
<div class="box"><ol class="own">{own}</ol></div>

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

<h2>Second pass — what the first one missed</h2>
<div class="box"><ul>
<li><b>Sweep:</b> {sp['candidates']} candidate vault notes from a ~60-name grep (chats and settings excluded) plus two doc mirrors — {sp['mirrors']}. Every candidate was opened by one of five parallel readers; quotes were re-checked against the files.</li>
<li><b>Result:</b> about <b>{sp['relevant']}</b> relevant files (versions and duplicates included); the first pass had used <b>{sp['used']}</b>. About 60 carried something material; they became the {new_n} badged cards, the dated quotes above and the new rows in the tables.</li>
<li><b>Why it missed them:</b> doc mirrors instead of web docs; Zach's 2025 vendor reading sits deep in <code>Projects/BAM Robotics/…/bam_ros_common/</code> under names like "Heex Documentaiton" and "Spec Doc"; the Actuate notes are photographed handwriting; the Mytra talk is filed as a video note.</li>
<li><b>Changed:</b> verdict unchanged; top-5 #1 and #5 sharpened; three converged patterns and two forks added; two new challenges (disk ring, run header); shadow mode already exists (<code>live.shadow()</code>, like_keras 692fad6).</li>
</ul></div>

<h2>Uncertain</h2>
<div class="box"><ul>
<li><b>"Lightning robotics":</b> no robotics observability or fleet company by that name found. Closest fits: INSAION (rolling MCAP buffer + timeline-range upload) {cite([36])}, Alloy Robotics (AI root cause over fleet logs) {cite([37])}, Woeden (event-based capture) {cite([38])}. Lightwheel is sim data, Lightning eMotors is EV telematics.</li>
<li>Rerun Hub pricing/deployment; Foxglove Pro list price; Groot2 source licence; Heex's exact pre/post window semantics (inferred from method names); Cruise and Aurora internals (pages blocked, snippets only); PI attribute names (from memory).</li>
<li>Tesla figures come from secondary summaries of talks; the trigger-classifier mechanism is from the patent {cite([54])}.</li>
<li>Second pass: Freedom's corporate status; whether ReductStore's <code>#ctx_*</code> works inside a replication <code>when</code>; Isaac and ReductStore licence details; the company "started by the guys who work at amazon robotics" (Zach, Nov 30) not identified; Miru known only from a vault stub.</li>
</ul></div>

<h2>Sources</h2>
<ol class="src">{sources}</ol>
</main></body></html>"""


if __name__ == "__main__":
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(build(), encoding="utf-8")
    print(OUT, OUT.stat().st_size, "bytes")
