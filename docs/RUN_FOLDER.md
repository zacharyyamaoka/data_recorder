# Run folder — contract `run/1` (frozen 2026-11-30), minor `run/1.1` (2026-11-30)

> **run/1.1** ([PEP 0001](peps/0001-run-1.1-time-chunks-and-events.md)) is additive: `"minor": 1` in `run.json`,
> MCAP cut into 60 s chunks `run.0001.mcap …` (`files[]` gain `t_start`/`t_end`), events on `/events` plus the sidecar
> `events.jsonl`, and an optional `fidelity` tier. The schema string stays `"run/1"`; run/1 readers read 1.1 folders.

> **run/1.3** (2026-12-07) is additive too, and `"minor"` stays 1 (as run/1.2 did): every `run.event()` also writes a
> `foxglove.Log` message on `/log` (level from the event's `level` field, default INFO; message = its `text` field, else
> the name and its fields), so a Foxglove Log panel reads a run exactly as it reads the live robot. Messages are strict JSON:
> a NaN or ±Infinity is written as `null` (never a bare `NaN`, which strict readers such as Foxglove's reject).
> `run.log(..., schema={...})` lets a producer register its own JSON schema (its `title` is the schema name).
> The always-on recorder's low-rate tier is a run/1.x run too (`fidelity.tier = "low"`, `tags.source = "data-recorder lowrate"`).

Every robot run (real, sim, script, calibration, fault dump) is **one folder** under **one root**. The recorder
writes it. The storage monitor watches and retires it. The uploader copies it off the machine. The robot dashboard
reads it. Each of those binds to this folder and to nothing else. Change it only as `run/2`, through a PEP.

WHY (Zach, 2026-11-30, Daily Note): *"lets go with R2, mcap in the folder"*. Also: *"feels like maybe we should be tagging
the saved data with this meta information so that it can be handled correctly... then yes having 1 folder is a bit
simpler, centralized all the data."* Proposals: `/home/bam/robot_dashboards/reports/robot-dashboard-proposals-2026-11-30.html`.

## Where

- **Root:** `$ROBOT_RUNS_ROOT`, default `/archive/datasets/runs` (the ZFS bulk drive; NVMe `/` is for active work only).
  Amended 2026-11-30, before any consumer bound to it: `/archive` itself is root-owned, `/archive/datasets` is the user's.
  More roots may be listed one per line in `~/.config/robot-runs/roots`. Readers scan every root. Writers use the first.
- **Layout:** `<root>/<YYYY-MM-DD>/<run_id>/` (the UTC date the run started).
- **`run_id`:** `<YYYYMMDDTHHMMSSZ>-<slug>-<4 hex>`, e.g. `20261130T194201Z-real-play-sine-07-a3f9`. The slug is the
  run name lowercased, with `[^a-z0-9]+` → `-`, at most 40 chars. The id is unique across roots.

## What is in it

```
<run_id>/
  run.json          # the manifest below; the folder is a run if and only if this file parses as run/1
  run.mcap          # the streams (robot_msgs types as MCAP schemas); split as run.0001.mcap, run.0002.mcap … past ~2 GiB
                    #   run/1.1: always run.0001.mcap … , one per 60 s of log time (and past ~2 GiB)
  events.jsonl      # run/1.1, optional: one line per run.event(), appended as it happens (the query index)
  media/            # optional: mp4 per camera, with a frame_index,t_wall CSV beside each
  attachments/      # optional: configs, URDF, calibration files the run used
```

## `run.json`

```json
{
  "schema": "run/1",
  "run_id": "20261130T194201Z-real-play-sine-07-a3f9",
  "name": "real-play sine_07",
  "kind": "dev",
  "deployment": "pendulum_can11",
  "robot": "bam_pendulum_1",
  "backend": "real",
  "started_utc": "2026-11-30T19:42:01.204Z",
  "ended_utc": "2026-11-30T19:42:31.950Z",
  "git": {"repo": "bam_ws", "sha": "ff088dad3", "dirty": false},
  "host": "bam-desktop",
  "producer": "data_recorder 0.x",
  "files": [{"path": "run.mcap", "bytes": 39813120, "format": "mcap"}],
  "bytes_total": 39813120,
  "keep": false,
  "tags": {"target": "sine_07", "suite": "heldout-v1"}
}
```

| Field | Rule |
|---|---|
| `kind` | One of `dev`, `fault`, `evidence`, `calibration`, `sim`. Handling (retention, upload) is decided **by kind and `keep`**, never by folder. Unknown kinds are treated as `evidence` (kept). |
| `backend` | `real`, `mujoco`, `kin`, `twin`, `sim`, or another short word: the data_recorder `domain`. |
| `ended_utc` | `null` while recording. A run that is `null` and whose files have not changed for 10 min is **crashed**. Keep it, and show it as crashed. |
| `keep` | `true` pins the run: nothing retires it. The dashboard's Keep button and `run.keep()` set it. |
| `tags` | Free `string → string`. Filters and dashboards read them. |
| `t0_epoch` / `clock` | run/1.2: the run's t=0 (epoch s) and whether the producer logged `relative`, `epoch` or `mixed` time. MCAP `log_time` is always absolute epoch ns; a producer `t` below `1e9` is stored as `t0_epoch + t` (PEP 0001 §6). **Clock boundary:** every reader speaks epoch seconds except `read_messages()`, which keeps the producer's own clock. |
| `late_messages` / `dropped_messages` | Written at close. `late_messages`: messages that arrived after their chunk had closed and were kept in a neighbouring open chunk. `dropped_messages` / `dropped`: messages a real-robot run's `log()` refused because the writer's queue was full, and the stretches they fell in (`gaps()` reports them as `missing`); a robot's `log()` never waits. `backpressure_s`: total seconds a sim's `log()` waited for room. Events are never dropped. `files[].t_start`/`t_end` are each file's actual range (PEP 0001 §7). While recording, `files[]` lists only the closed chunks. |
| `description` | run/1.1, optional: `{"ref": <robot_descriptions id or package path>, "version": <sha or semver>}`, the hardware tree the run used, so a per-level robot viewer can open it. Written by the recorder only. |
| `files` / `bytes_total` | Written at close. While recording, readers sum the folder themselves. |

## The writer

`data_recorder.runs.record()` is the one door (README: *Record a run*). `catalog()` rebuilds the list from disk;
`update()` is the after-close edit; `read_messages()` reads every shard back. run/1.1 adds `run.event()`, and `events()`, `load()`, `query()`, `chunks()` (PEP 0001 §4). `data-recorder runs` lists and edits from the shell.
Messages are JSON-encoded with a `jsonschema` schema per type (robot_msgs values via `to_dict()`, so `_type` rides along);
log time is the `t` the producer passes, in seconds. A shard splits past ~2 GiB of message payload.
Live viewing is a sink beside the file, not part of the contract: `record(live=...)` (README, `data_recorder/live.py`).

## Who may change what

- The **recorder** creates the folder and writes `run.json` at open and at close.
- **Anyone** may change only `kind`, `keep` and `tags`, by atomic rewrite (write `run.json.tmp`, then `rename`). Nothing else
  is edited after close.
- The **storage monitor** removes a run folder as a whole, or (run/1.2) one `run.NNNN.mcap` chunk at a time. It never
  edits a file inside a run, and never removes `run.json`, `events.jsonl`, `attachments/`, `media/` or any chunk of a run
  whose `fidelity.tier` is `low`.
- The **uploader** never writes `run.json`; what it copied goes in its own ledger and in `chunks.jsonl` (below).

## `chunks.jsonl` — where each chunk is (run/1.2, 2026-11-30)

An append-only sidecar, one JSON line per state change of one chunk, `{"path": "run.0007.mcap", "state": …, …}`
(other keys allowed: `at_utc`, `by`, `store`, `bytes`). The **last line per path wins**. One owner per state:

| `state` | Appended by | Means (robot_msgs `Availability`) |
|---|---|---|
| `uploaded` | **Upload/Download** (fleet_pool), on the robot, for each chunk it sends | `in_pool` once the local file is gone |
| `retired` | **Storage Monitor**, when it deletes the chunk (`deleted`, the draft's spelling, reads the same) | `retired` |
| `at_edge` | **Upload/Download**'s downloader, in a pool cache, for a chunk that never left the robot | `at_edge` |

**Save/Load only reads it** (`data_recorder.runs.gaps()` / `chunks(include_missing=True)`): a chunk listed in `files[]`,
absent on disk and with no line here is `missing`. `chunks.jsonl` itself is never uploaded. `run.json` stays write-once
after close.
