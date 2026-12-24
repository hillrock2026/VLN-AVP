# CAP-15-AUTO-SKILL-DEMO-01A — Unseen Scene Bootstrap

**Status (2026-11-29): PASS — real observation-only archive, no vehicle motion.**

The accepted archive is
`docs/evidence/cap-15-auto-skill-demo-01a/carla/run-02/`.
`run-01/` is preserved as the first attempt: one camera destroy had not
propagated before the snapshot, so that snapshot contains its own sensor actor.
`run-02/` fixes the ordering and is the referenced result.

## What this task does

It prepares an unseen parking area for the long-term demo:

```
new scene -> real CARLA observations -> real Taichu outputs -> archived provenance
```

It stops there. It intentionally does **not** plan, ground a target, compose a
Skill Graph, create an Agent-Kernel session or move the vehicle.

## Scene selection

| Item | Value |
|---|---|
| Map | `Carla/Maps/UndergroundCarPark` (live map, unchanged) |
| Parking area | east module, aisle/rows around the live spawn point at `(12.0, -23.0)` |
| Spawn configuration | live map spawn point index `16`; ego heading overridden to `-90°` to face down the aisle |
| Ego initial pose (measured) | `(12.0003, -23.0009, 5.7875) m`, rotation `(0.132°, -90.003°, -0.017°)`, speed `0.0 m/s` |
| Snapshot identity | `ab03-scene-20261129T122622Z-f8981510` |
| Scene identity | `Carla/Maps/UndergroundCarPark:ab03-scene-20261129T122622Z-f8981510` |
| Observation revision | `4025908746` (content-derived capture generation; **not** a Kernel revision) |
| Static/environment objects | `2075` within a 40 m radius (`2053` static props + `22` traffic infrastructure) |
| Dynamic actors | `1` world actor: the CARLA spectator/client camera, bounding box UNKNOWN; no parked or moving vehicle |
| Occupancy evidence | `UNKNOWN` — no occupancy decision is made in this task |
| Road topology | map available, but the custom OpenDRIVE has `0` topology segments; lane references come from `get_waypoint` projection |

Observed scene (from the archived frames): an indoor B1-level concrete deck with
painted parking lines, yellow/black guarded columns, red fire pipes and cable
trays, a blue `P` sign, a red fire door, yellow wheel stops and large floor
markings. The high-oblique frame shows a marked bay area to the left of the
aisle. These are observations, not a selected target.

## Why this is not the W7 configuration

* The known W7 run starts at `(-4.2, -11.7)` and targets `bay03` around
  `(-9.5, -21.1)`; every measured row in
  `docs/evidence/ab-02-02-02a/discovery/inventory.json` has `x` in
  `[-14.4, -4.0]`.
* This scene starts at `(12.0, -23.0)`, in the **east** module, `19.752 m`
  from the W7 spawn baseline. No measured row, target profile or slot polygon
  in the repository covers `x > 0`.
* The bootstrap accepts **no** target bay id, slot polygon or target pose. The
  scene config contains no target keys, and a test enforces that the script
  contains no `bay03`, `bay11`, `PARKING_SLOT_XY`, target-profile or bay-entry
  dependency.
* The W7 spawn is read only as a *novelty baseline* (distance), and the W7
  target is dropped by `load_w7_reference`.

**Honest limitation:** the map asset is the *same* as W7; the novelty is a
genuinely different parking-area configuration, which the task explicitly
permits. `Town10HD_Opt` is also available, but it is an outdoor city map and
switching the live server's map would mutate shared state without being needed
for this parking-scene bootstrap. No map load was performed.

## Live observation integration

The bootstrap reuses accepted production interfaces; it adds no parallel driver:

* `vln.carla.scene_snapshot.collect_scene_snapshot` — real ego state, actors,
  static environment objects, road topology, geometry and occupancy evidence;
* `vln.carla.observation.CameraFrame` + `write_rgb_png` — real
  `sensor.camera.rgb` frames converted and written by the production helpers;
* `vln.carla.session.cleanup_session` — exact settings restore and leftover
  sweep;
* `vln.vlm.server_client.ZDTaichuServerBackend` — the existing Taichu service.

Four real 960x540 frames are archived: `front`, `front_left`, `front_right`,
`high_oblique`. Each records its image frame, world frame, camera transform,
PNG SHA-256 and RGB SHA-256.

## Taichu integration

Five real calls were made on the archived frames, with local prompts only (no
shared prompt module or global inference config changed):

| task | image view | raw file |
|---|---|---|
| `scene_description` | `front` | `taichu/scene_description.txt` |
| `parking_space_recognition` | `high_oblique` | `taichu/parking_space_recognition.txt` |
| `obstacle_recognition` | `front_left` | `taichu/obstacle_recognition.txt` |
| `spatial_relationships` | `front_right` | `taichu/spatial_relationships.txt` |
| `task_interpretation` | `front` | `taichu/task_interpretation.txt` |

Every raw response is byte-for-byte archived in `taichu/<task>.txt` and in the
matching JSON record. Predictions are **not** corrected. For example, the
parking-space response conflates the `B1` level sign with bay labels and
mentions a "6"; that error is preserved on purpose.

## Provenance chain

Every record carries:

* `scene_id` = `<live map name>:<snapshot_id>`;
* `snapshot_id`, snapshot frame and ego actor id;
* `observation_revision` and its content-derived rule;
* image identity (file, frame, SHA-256, wire SHA-256);
* Taichu endpoint, model name, request parameters, usage, finish reason,
  response-body SHA-256 and timestamps;
* CARLA server/client versions, endpoint, spawn point index and requested
  spawn transform;
* cleanup result (`leftover_vln_actors=0`, `settings_restored=true`).

`manifest.json` hashes every artifact in the run directory.
`scene_identity.json` + `scene_snapshot.json` + `observation_views/manifest.json`
+ `taichu/manifest.json` + `provenance.json` are the auditable chain.

## Boundaries honoured

* no Agent-Kernel session was created;
* no throttle/steer/brake motion command was dispatched (brake only, speed 0);
* no target coordinate, bay id or fixed SkillGraph was introduced;
* no SAT, candidate-evaluation or production safety gate was modified;
* `Agent-Kernel/` was not touched;
* no commit or push was made.

## Known observation limitations

* Snapshot collection is `PARTIAL`: actor `1` (CARLA spectator) reports a
  negative bounding-box extent, exactly as the accepted collector records it.
  The spectator is a client-side camera entity, not a world obstacle; it is
  left in the archive unmodified.
* Occupancy is `UNKNOWN`; this task does not decide free/occupied.
* The custom OpenDRIVE exposes zero topology segments; lane references are
  projections only.
* Taichu outputs are raw and include at least one incorrect parking-area
  interpretation (see above).

## Execution instructions

Prerequisites: the CARLA 0.10 server is running on `127.0.0.1:2000`, the Taichu
service is healthy on `127.0.0.1:8100`, and no `vln_` actors are present.

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP

# verify preconditions
/home/gaosong/workspace/.venv-carla010/bin/python - <<'PY'
import carla
c = carla.Client("127.0.0.1", 2000); c.set_timeout(30.0)
w = c.get_world()
print(w.get_map().name, len(w.get_actors()))
print([a.id for a in w.get_actors()
       if str(a.attributes.get("role_name", "")).startswith("vln_")])
PY
curl -s http://127.0.0.1:8100/health

# one observation-only run (new output directory; never overwrite a run)
/home/gaosong/workspace/.venv-carla010/bin/python \
    scripts/cap15_auto_skill_demo01a_scene_bootstrap.py \
    --spawn-index 16 --spawn-yaw-deg -90 \
    --out-dir docs/evidence/cap-15-auto-skill-demo-01a/carla/run-03
```

Exit codes: `0` archived, `2` map mismatch, `3` ego spawn failed, `4` capture
failed, `5` Taichu/integrity failure, `6` unexpected error.

`--skip-taichu` archives the observation only (not acceptance-complete).

## Verification

```bash
cd /home/gaosong/workspace/Agentic_Program/VLN-AVP
python3 -m pytest tests/vln/test_cap15_demo01a_scene_bootstrap.py -q
python3 -m pytest tests/vln/test_scene_snapshot.py \
    tests/vln/test_cap15_demo01_live_pipeline.py \
    tests/vln/test_cap15_demo01_03_live_driver.py -q
```

The run's own `result.json` must report:

* `status = PASS_ARCHIVED_OBSERVATION_ONLY`
* `observation_problems = []`, `model_problems = []`, `taichu_failures = []`
* `cleanup.leftover_vln_actors = 0`, `cleanup.settings_restored = true`

## Next step

**CAP-15-AUTO-SKILL-DEMO-01B — autonomous target grounding from the archived
observation.** Smallest useful scope: consume `run-02`'s snapshot and frames,
propose candidate parking regions/targets **without** any predefined bay id or
coordinate, and record the grounding evidence and any refusal — still with no
Agent-Kernel session and no vehicle motion. Only after a grounded candidate
exists should 01C consider scene-derived planning.