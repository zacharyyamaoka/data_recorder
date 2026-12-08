# Foxglove hub: click the device, see its history

`src/data_recorder/hub.py` puts a robot's history on Foxglove's Data Platform, so the device page in Foxglove shows its
timeline. `data-recorder hub ...` is the command line. Decided 2026-12-07: Foxglove is the hub, we keep our own
domain model, and we use Foxglove's nouns.

## Our nouns, theirs

| Ours (catalog / runs)                                     | Foxglove                    | How                                                   |
|-----------------------------------------------------------|-----------------------------|-------------------------------------------------------|
| robot id `bam-arm`                                        | Device `bam-arm`            | `device_name()`, `ensure_device()` (GET, POST on 404) |
| sim robot `sim:bam_fb_v2`                                 | Device `sim-bam_fb_v2`      | `:` becomes `-`; a sim is its own device              |
| run/1.x MCAP chunk (`run.NNNN.mcap`, 60 s)                | Recording on the device     | Foxlet picks it up from its watched folder, or REST `upload()` |
| catalog `Moment`: coded event, dump, run start/end, session outcome | Event (start, end, metadata) | `event_of()`, `upload_events()`                       |
| low-rate `.rrd`, fault dump `.rrd`, box session (npz)     | (none: Foxglove indexes MCAP/bag only) | listed by the dry run as `not MCAP`, not uploaded |
| `catalog.timeline(robot, span)`                           | device page timeline, `GET /v1/data/coverage` | `hub.coverage()`                     |

Event metadata values are strings (that is the API's type): `text`, `level`, `code`, `ref`, `robot`, `source`, `key`, and
each coded argument as `arg.<name>`. `key` is a hash of robot, time and text. The local ledger
(`~/.local/state/data-recorder/hub/<device>.jsonl`) uses it so each event is posted once. Uploads carry `key = <run_id>/<file>`,
which Foxglove uses to de-duplicate a re-upload.

## Stock first: Foxlet uploads the files, we choose them and post the events

Foxlet (Foxglove's daemon, formerly "Foxglove Agent": `.deb`, static binary or Docker image) watches a folder and uploads
every closed `.mcap` to one device, using a device token. It also retries, de-duplicates and can delete after import. It
does **not** post events, and it does not choose what is worth paying for. So:

- **Staged is not uploaded.** The ledger notes a staged file as `staged`; only a confirmed upload (`hub.note_upload`, the
  REST path, or a confirmation of Foxlet's import) counts in `done_keys()` and in the budget. A staged file is skipped as
  `staged, Foxlet not confirmed` (staging it again would change nothing). Without Foxlet installed (no `foxlet` /
  `foxglove-agent` binary, no `/etc/foxglove/agent/envfile`), `hub sync --via foxlet` refuses in one line and stages
  nothing. When the outbox is not on the runs' filesystem, `stage()` copies and logs each copy with its size.
- **Foxlet** runs on the workstation with `STORAGE_ROOT=/archive/datasets/foxglove_outbox/bam-arm`. The mini PC runs
  balenaOS, so nothing installs there; `box_pull` already brings its sessions to `/archive/datasets/bam_rig/minipc`.
- **`hub sync --device bam-arm`** (the default `--via foxlet`) runs the cost policy. It hard-links each chosen MCAP into
  that folder (same ZFS filesystem, so no copy is made). Each file appears atomically: it is written as `*.active`, which
  Foxlet ignores, and then renamed. With a key, the command also posts the events.
- **`--via api`** uses the signed-URL upload directly (`POST /v1/data/upload {deviceId|deviceName, filename, key}`
  returns `{link}`, then `PUT` the bytes to `link`, with no auth header). Use it for backfill and for sim devices, since
  one Foxlet serves one device token.

Endpoints are taken from the official `foxglove-client` (`foxglove/client/api.py`, GitHub, 2026-12-07): base
`https://api.foxglove.dev`, `Authorization: Bearer <key>`, `/v1/devices`, `/v1/devices/{name}`, `/v1/data/upload`,
`/v1/events`, `/v1/data/coverage`, `/v1/custom-properties`. `tests/test_hub.py` and `tests/test_hub_ledger.py` run every
call against a local mock of those endpoints.

What the API reference says (docs.foxglove.dev/api, read 2026-12-07; no OpenAPI file is published at api.foxglove.dev):

- **Device names** match `^[A-Za-z0-9_.-]+$`, at most 100 characters. `device_name()` keeps to that (`sim:bam_fb_v2` →
  `sim-bam_fb_v2`; an over-long id is cut and given a short hash).
- **Device properties** are keys of the org's DEVICE custom properties; unknown keys are ignored. So `hub.device_properties()`
  reads `GET /v1/custom-properties?resourceType=device` and sends only keys defined there (none, if the list cannot be read).
  The sim example sends none on an org that defined none.
- **Events** have no batch create (`POST /v1/events` makes one). Rate limiting answers 429 with `Retry-After`. So
  `upload_events` retries each on 429/5xx with exponential backoff (1, 2, 4, 8 s, or `Retry-After`), and notes each success in
  the ledger at once: a run that gives up resumes where it stopped.
- **Budget**: `sync` (and the CLI) start from `ledger_budget()`: Pro's allowance less every confirmed upload in the ledgers
  (stored) and those of this UTC month (indexed), so a dry run shows the room really left.

## Rerun `.rrd` or MCAP? Upload only MCAP

Foxglove indexes `.mcap` and `.bag` only, and Rerun 0.40 has no `.rrd` → MCAP export (`rerun rrd --help`: compare,
filter, merge, migrate, optimize, print, route, split, stats, verify). Converting the ring dumps would mean writing our
own decoder and re-encoder for every archetype. That is hand-rolling, so we don't do it. The stock-first path is
**produce MCAP at the source**, and the run/1.x writer (`runs.py`) already does that:

- run/1.x chunks (tiers `full` and `low`) upload as they are;
- **the continuous timeline (done 2026-12-07):** the always-on recorder writes its low-rate tier ALSO as a run/1.x
  `low`-tier MCAP, one run per hourly rotation (`sinks.LowRateRunSink`, `[lowrate] mcap = true` in `rigs/bam_arm.toml`),
  `robot = "bam-arm"`, on the live topics (`/servo/state`, `/servo/command`, `/devices/<device>`, `/events`, `/log`) with
  at most one camera frame a minute. `plan_uploads` gives the `low` tier first place, so clicking the device shows all its
  history. The `.rrd` low-rate log stays as it is, for Rerun;
- fault dumps stay `.rrd` for Rerun. On Foxglove a fault is an **Event**, and the full-rate MCAP around it goes up through
  the event window rule;
- box sessions (npz) need an MCAP writer, the same idea as `import repick` but writing run/1.x instead of `.rrd`.

## The cost policy: `plan_uploads(recordings, events, budget)`

It is a pure function: the same inputs always give the same plan.

1. Skip anything Foxglove cannot index, and anything the ledger says is already up.
2. **Never raw camera at full rate.** A full-tier chunk is dropped when it has a picture topic *and* more than 50 kB/s of
   data. Without the byte rate, a camera-named topic would drop the sppm runs' small `/camera/look` results.
   2b. **Raw sound only where it matters** (2026-12-08). A full-tier chunk with a microphone's PCM topic (`…/audio/<domain>`,
   ~9 MB a minute) goes up only from a kept run or within `pad_s` of a WARN, an ERROR or a dump. Routine `pick.*` and
   `session.*` events do not qualify: they would send nearly every minute of a working day (~0.6 GB per hour picked).
3. The **low tier always** goes up, newest first.
4. Then runs marked **keep** (`data-recorder runs --keep`), and **sim runs whole**: a sim device shows nothing otherwise, and they are small (all 93 `sim:bam_fb_v2` chunks are 12.6 MB).
5. Then **full rate only near an event worth it**: WARN/ERROR, a dump, or a `pick.*`, `fault*` or `session.*` code, padded
   by 30 s on each side.
6. Files are taken greedily, in that order, while they fit the remaining storage and the month's remaining indexing
   allowance. The rest is reported as `over budget`.

## Measured: what the real arm writes (2026-12-07, `/archive`)

| Source | Measured | Per day if it ran 24 h |
|---|---|---|
| Workstation low-rate `.rrd` (2 Hz joints + 0.2 Hz × 3 cameras) | 448, 496, 589 MB for the hours 17:37–20:37Z on Dec 7; 3.70 GB over ~13 h on Dec 4 | ~12 GB |
| Of which pictures | `rerun rrd stats lowrate_20261207T170837Z.rrd`: 228 KiB of non-image data in 8.8 MiB (**~97 % images**) | non-image ≈ **0.3 GB** |
| Mini PC low-rate `.rrd` (the same arm, a second recorder) | 290 MB over ~42 min | ~10 GB (duplicate of the above) |
| Box sessions (npz + look JPEGs) | 0.13 / 0.58 / 0.99 GB on Dec 5 / 6 / 7 | ~1 GB |
| run/1.x real MCAPs, all of history | 1250 chunks, 699 MB that the policy keeps (Nov 14 → Dec 7) | ~0.03 GB |
| Fault dumps `.rrd` | 0.35 GB in 3 weeks | ~0.02 GB |

`hub.daily_bytes(hub.recordings("bam-arm"))` recomputes these numbers.

## Does it fit Pro? (1 TB stored, 1 TB/month indexed, 100 GB/month egress, 5 active devices)

- **With the policy** (low tier without pictures + full rate around events + sessions as MCAP): about **1.5 GB/day,
  45 GB/month**. Indexing uses 4.5 % of the allowance. Storage fills 1 TB after about 22 months. Cost: $0 over the base.
- **Everything, pictures included at 0.2 Hz**: about 14 GB/day, 420 GB/month. Indexing still fits (42 %). Storage passes
  1 TB in about 2.4 months, then costs $50 per TB per month, so roughly $200/month after a year with no retention.
  Hence the rule: pictures go up only inside event windows.
- **Egress (100 GB/month)** is what Foxglove *streams out* while you view or download, not what is uploaded. One hour of
  low tier without pictures is about 13 MB, so that is thousands of hours of viewing. With 0.2 Hz pictures it is about
  0.5 GB/h, which is still ~200 h/month.
- **Devices**: bam-arm plus each sim robot that is active in a month counts. The 6th and later active devices cost
  $20/month each, so sim runs should go up only for sims you want to watch.
- Rates (docs.foxglove.dev/docs/pricing, 2026-12-07): storage $50/TB-month, indexing $35/TB and egress $150/TB above the
  included amounts (first tier); devices $20/month each. `hub.monthly_cost()` computes this.

## Commands

```bash
cd ~/bam_ws/src/core/data_recorder && .venv/bin/data-recorder hub sync --device bam-arm --dry-run
```

This lists what would go up from the real `/archive` folders, with sizes and a per-reason summary of what was skipped.
It needs no key. Add `--all` to list every skipped file, `--since 7d` to narrow the window, `--budget-gb 50` to cap it.

```bash
cd ~/bam_ws/src/core/data_recorder && .venv/bin/data-recorder hub foxlet --device bam-arm
```

This prints Foxlet's envfile for `/etc/foxglove/agent/envfile`. The device token is left as a placeholder for you to
paste in.

Once the key exists (`~/.config/foxglove/api_key`, `chmod 600`, or `FOXGLOVE_API_KEY`):

```bash
cd ~/bam_ws/src/core/data_recorder && .venv/bin/data-recorder hub sync --device bam-arm
```

```bash
cd ~/bam_ws/src/core/data_recorder && .venv/bin/data-recorder hub status --device bam-arm
```

Without a key, `hub devices` and `hub sync --via api` print one line saying where to put the key, and exit 2.

## Simulated robots as devices

A sim robot is a Foxglove device like `bam-arm`: watched live over its OWN WebSocket connection (not the arm's server; port 8765
if free, else the next free one), and its history under its own device on the same timeline. `examples/sim_device.py` shows it end to end with the cheapest real sim on this machine.

- **The sim:** sim2real's `MjcfConfig` MuJoCo backend playing `bam_fb_v2_bare.xml` (cad2robot's export of the real arm: gravity,
  the drives' own torque limits, a host PD) behind a robot_msgs `HardwareInterface`. It runs in the sim2real venv inside
  `no_device_run.py` (no devices, `/archive` read-only) and streams JSON lines to the recorder, the same shape as `box_tap`
  reading the mini PC. It runs a scripted pick-shaped cycle with no object, so its stages are `cycle.*` events, not `pick.*`.
- **Same front end as the arm:** `runs.record(kind="sim", robot="bam_fb_v2", backend="mujoco", live=("foxglove",))` writes
  `/servo/state` (ServoState), `/servo/command` (ServoCommand) and `/events`, with the real arm's joint names
  (`layouts.REAL_ARM`). So "Live arm" and "Joint tracking" open on the sim unchanged.
- **One device per sim robot type, not per run:** `catalog.robot_of_run` gives `sim:bam_fb_v2`, and `device_name` turns it into
  `sim-bam_fb_v2`. The earlier `bam_fb_v2` MuJoCo runs (bed levelling) land on the same device. Each run is a Recording on it.
  WHY: Pro includes 5 active devices a month, and each one after that is $20/month.
- **Upload:** at the end the script uses this file's functions (`plan_uploads`, where sim runs go up whole, then
  `ensure_device`, `upload` and `upload_events`). Without a key it is a dry run that prints the plan; with a key it uploads.
  `hub sync --device sim:bam_fb_v2` finds the same run and the same events later.

Measured 2026-12-07: 10 s of sim is 500 joint states (50 Hz), 22 run events, and one 158 kB MCAP. Joint 2 (`revolute_6`) lags
the minimum-jerk command by at most 6.8° per cycle. Tests: `tests/test_sim_device.py` runs the sandboxed sim for 5 s. It
checks the MCAP topics, joint names and events with the stock `mcap` reader, the live channels with a raw WebSocket client,
and the upload against the REST mock.

Watch it live: run this, then open the one `ws://` URL it prints (its own server: 8765 only when the always-on recorder is
not holding it) in Foxglove > Open connection > Foxglove WebSocket, or click the app.foxglove.dev link on the same line. `--seconds 0` runs until Ctrl-C.

```bash
cd ~/bam_ws/src/core/data_recorder && .venv/bin/python examples/sim_device.py --seconds 60
```

Its history on the device, once the key exists:

```bash
cd ~/bam_ws/src/core/data_recorder && .venv/bin/data-recorder hub sync --device sim:bam_fb_v2 --via api
```
