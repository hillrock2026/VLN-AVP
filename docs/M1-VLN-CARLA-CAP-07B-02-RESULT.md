# M1-VLN-CARLA-CAP-07B-02-EXEC — Result

Date: 2026-10-30
Scope: `vln.parking.autonomous` target-verification stage. The run starts from
the verified CAP-07B-01 approach state, takes two fresh close-range views of the
bound bay, verifies the target with the real Taichu model, and emits an
`ENTRY_AUTHORIZED` or explicit refusal artifact. **No parking manoeuvre, no bay
entry and no vehicle motion occurred.**

## 1. Verdict

**PASS — TARGET_VERIFICATION, decision `ENTRY_AUTHORIZED`.**

All five levels are real, not inferred:

1. code implemented;
2. offline tests pass;
3. two fresh real CARLA observations completed;
4. both real Taichu responses parsed and verified;
5. deterministic verifier emitted `ENTRY_AUTHORIZED`.

This is not a parking result. The permission is an artifact for a later parking
stage; it was not consumed, and the vehicle did not move.

## 2. What was implemented

### Skill and stage machine

`src/vln/parking/autonomous.py` (`vln.parking.autonomous`):

- explicit stages `APPROACH_COMPLETED -> VERIFYING_TARGET -> TARGET_CONFIRMED
  -> ENTRY_AUTHORIZED`, with `UNVERIFIED / REJECTED / SAFE_STOP` terminal
  refusals;
- `TARGET_CONFIRMED` and `ENTRY_AUTHORIZED` are separate: the first is the
  two-observation agreement, the second re-checks the still-safe stop and emits
  the permission;
- `EntryAuthorization` invariants: at least two observations, distinct image
  hashes, distinct view signatures, identity/occupancy/evidence true, exact
  task/target/bay/slot/approach identity, no motion;
- `is_usable_by` / `is_current` / `require_entry_authorization` reject another
  task/bay or changed binding/evidence;
- `refusal_authorization` produces an explicit `UNVERIFIED / REJECTED /
  SAFE_STOP` artifact for setup or safety refusals.

The Agent-Kernel in this repository registers **capabilities**, not a stageful
Skill schema. Per the task constraint, no Kernel change was made; this is the
minimal VLN-AVP-side compatibility layer, mirroring `vln.navigation.recovery`.
No vehicle motion was needed, so no Capability execution was requested.

### Close-range visual verification

- `src/vln/vlm/verification_prompt.py`: closed-vocabulary prompt for the
  highlighted bound region; asks for occupancy, boundary clarity, occlusion and
  evidence sufficiency plus `Selected: A`. It asks for no bay id, coordinate,
  confidence probability or JSON, and explicitly excludes pillars, barriers,
  wheel stops and ground markings from “occupied”.
- `src/vln/nav/target_verification.py`: strict parser; occupancy and `Selected`
  reuse the CAP-07A parser, while boundary/occlusion/evidence are closed
  vocabularies. Missing, duplicated or off-vocabulary fields are refused.
- `src/vln/vlm/server_client.py`: added
  `generate_image_with_metadata` (same one request/no redirect path) so evidence
  can record `server_response_id`, usage, finish reason, reasoning content,
  request-body hash and the exact request image SHA. `generate_image` behavior
  is unchanged.
- `scripts/carla_cap07b02_verify_target.py`: restores the CAP-07B-01 approach
  state, reads the actual CARLA pose, captures two fresh views with different
  camera mounts/orientations, calls the real model twice, runs the verifier and
  writes the permission artifact.

### Deterministic rules

Two observations must be fresh, distinct images from distinct view signatures.
Any occupied observation → `REJECTED`; any identity/entity mismatch → `REJECTED`;
unknown/parse failure/unclear boundary/occlusion/insufficient evidence → `UNVERIFIED`;
not stopped, speed ≥ 0.25 m/s or collision → `SAFE_STOP`; only two agreeing
`vacant + identity + boundary + evidence` observations plus a still-safe stop →
`TARGET_CONFIRMED` then `ENTRY_AUTHORIZED`.

## 3. Real run

Start was restored from the accepted CAP-07B-01 result
(`docs/evidence/cap07b-01-w4-4096/result.json`), not re-driven. The actual CARLA
state was read after spawn:

- pose `(-3.8943, -17.1788)`, yaw `-86.3512°`, speed `0.000 m/s`;
- distance to `park_entry` `0.571 m`, heading error `5.180°`;
- approach gate `goal_reached`, stopped;
- binding `bay03 / park_slot`, approach `park_entry`, target `bay03`;
- task `cap07b-02`; parent approach task `cap07b-01` recorded in
  `approach_source.source_task_id`.

Two fresh observations, camera mounts/orientations deliberately different:

| Observation | Camera offset / pitch / yaw | Camera world pose | Raw image SHA | Sent overlay SHA |
|---|---|---|---|---|
| `obs_01_view_a` | `(-5.0,-1.0,1.6)`, `-12`, `-25`, FOV 110 | `(-5.210,-12.244,7.363)`, yaw `-111.331°`, pitch `-11.704°` | `aee3e8102403548f90243eaa6bac05de16063c05dd7201bba3bf96ecbaf54a54` | `0811378d8dda579536febcfaaaca7aa36e6fb8ff973befef53d5fec812bb6fda` |
| `obs_02_view_b` | `(-5.0,-0.2,2.0)`, `-20`, `-55`, FOV 110 | `(-4.412,-12.191,7.763)`, yaw `-141.267°`, pitch `-19.793°` | `51cd86bc453f4413935659a86de402b6fedf3cecdff66b0f5227b6815076bf2a` | `d90211ad79ab3d5d24d48169ba7d4ce790044cdbcb773d8bd23b47c691ae5c76` |

Both projections used the bound bay03 polygon and had all four corners inside
the frame. The images sent to the model are the overlay images; the request SHA
matched the overlay SHA in both cases (`request_image_matches_overlay=true`).
The raw frames and overlays are in the evidence directory.

### Real Taichu results

Both requests: `ZDTaichu5.0-9B`, HTTP 200, `temperature=0`,
`enable_thinking=true`, `max_new_tokens=1800`, timeout 240 s.

| Observation | `server_response_id` | Prompt / completion tokens | Reasoning chars | Verbatim answer |
|---|---|---|---|---|
| `obs_01_view_a` | `chatcmpl-31925b99e6194be281521011` | 1084 / 400 | 1374 | `A: 空闲` / `边界: 清晰` / `遮挡: 无` / `证据: 充分` / `Selected: A` |
| `obs_02_view_b` | `chatcmpl-e95035da7a4148e5a3df8ed2` | 1084 / 604 | 2168 | same block |

Parser results: occupancy `vacant`, boundary `清晰`, occlusion `无`, evidence
`充分`, selected `A` for both. Verifier flags for both: `identity_verified=true`,
`occupancy_verified=true`, `evidence_sufficient=true`, `parse_ok=true`,
`request_ok=true`, reasons `[]`.

Deterministic verification result:

- stage `TARGET_CONFIRMED`, `target_confirmed=true`, all flags true;
- stage history `APPROACH_COMPLETED, VERIFYING_TARGET, TARGET_CONFIRMED`;
- observation hashes are the two distinct overlay SHAs above.

## 4. Entry authorization artifact

`docs/evidence/vln-carla-cap-07b-02/entry_authorization.json`:

- `authorization_id`:
  `7966359e878167ad10d2fefe7237c2c17ffdbbf728a3888fdea0a7010f11260c`
- `task_id=cap07b-02`, `target_id=bay03`, `bay_id=bay03`,
  `slot_node_id=park_slot`, `approach_node_id=park_entry`
- `verification_status=ENTRY_AUTHORIZED`, `decision=ENTRY_AUTHORIZED`
- `target_confirmed=true`, `identity_verified=true`,
  `occupancy_verified=true`, `evidence_sufficient=true`
- observation IDs `obs_01_view_a`, `obs_02_view_b` and their two distinct SHAs
- `stage_history` ends with `ENTRY_AUTHORIZED`
- `permits_entry=true`, `executes_motion=false`

It is bound to this task, bay, slot, approach node and these exact observation
hashes. The unit tests cover another task/bay reuse, changed evidence hashes,
changed binding status and a changed approach stage; all are rejected.

## 5. Safety result

- vehicle motion: **none**; the two views are sensor mount/orientation changes at
  the stationary approach pose, not vehicle translations;
- Agent-Kernel Capability executions: **0** (no motion needed, so no artificial
  motion was added);
- final speed: `0.000 m/s`;
- collisions: `0`;
- parking maneuver / bay entry: **not executed**;
- leftover `vln_` actors: `0`;
- CARLA settings restored: `true` (before == after);
- map: `Carla/Maps/UndergroundCarPark`; server version `0.10.0`.

One cleanup bug was found and fixed during the run: the first attempt called a
non-existent `carla_parking_nav.cleanup_session`. The corrected script uses
`vln.carla.session.cleanup_session`; the final run reports no destroy errors,
0 leftovers and exact settings restoration.

## 6. Attempt history (disclosed)

- **attempt 1** (`docs/evidence/vln-carla-cap-07b-02-attempt1-missing-raw/`):
  verification itself passed (`ENTRY_AUTHORIZED`), but the observation records
  did not store the raw model text and the cleanup helper name was wrong. Kept
  for transparency; not used as the final evidence.
- **attempt 2** (`docs/evidence/vln-carla-cap-07b-02-attempt2-preexisting-actors/`):
  preflight found leftover `vln_` actors from attempt 1 and returned `SAFE_STOP`
  before any observation or model call. Its cleanup swept the leftovers.
- **final run** (`docs/evidence/vln-carla-cap-07b-02/`): world clean, two fresh
  views, raw text and cleanup recorded, result as above.

No attempt used mock model output, historical images, duplicated images, a
second bay or a relaxed safety check.

## 7. Tests

New `tests/vln/test_autonomous_parking.py` (30 tests) covers the required cases:

- two agreeing vacant observations authorize; same image SHA or same view
  signature does not;
- one unknown/not-visible observation is `UNVERIFIED`;
- identity mismatch / entity mismatch is `REJECTED` and does not rebind;
- occupied target is `REJECTED`;
- empty/parse-failed observation is `UNVERIFIED`;
- occupancy disagreement is refused;
- binding identity mismatch is `REJECTED`;
- other-task/other-bay permission reuse is refused;
- missing evidence cannot construct an authorisation;
- a permission becomes unusable after evidence/binding/approach changes;
- `UNVERIFIED`, `REJECTED`, `SAFE_STOP` cannot enter the next stage;
- prompt/parser vocabulary and decorations.

Full regression: **1253 passed, 3 skipped, 2 failed**. The two failures are the
pre-existing `images/` file-count assertions (4 expected, 12 present), unrelated
to this task.

## 8. Limitations (not overclaimed)

- **Not parking.** `ENTRY_AUTHORIZED` only permits a later stage; no parking arc,
  bay entry or motion was executed.
- The two observations are different camera mounts/orientations at one
  stationary vehicle pose, not two vehicle positions. This satisfies the
  task's “adjust observation orientation” allowance and avoids unsafe motion;
  it is weaker than a two-position survey.
- Target identity is a **system association**: the overlay is projected from the
  bound bay03 polygon, and the model confirms `Selected: A`. The model does not
  name `bay03`; do not describe this as model recognition of the bay id.
- The highlighted bay03 strip contains a structural column/barrier. The prompt
  tells the model not to count such objects as vehicles; the model still
  reported clear/vacant. The verifier checks the model's structured evidence,
  not an independent depth/occupancy sensor. `ENTRY_AUTHORIZED` therefore means
  “two real views agree on the bound region under the stated contract”, not
  “the bay is physically free of every obstruction”.
- Real-run target invalidation, recovery, obstacle injection and two-position
  observation were not exercised; they are covered by unit tests or remain for
  later tasks.
- This is not production safety certification.

## 9. Evidence and Git

- Report: `docs/M1-VLN-CARLA-CAP-07B-02-RESULT.md`
- Final run: `docs/evidence/vln-carla-cap-07b-02/`
  - `result.json`, `approach_state.json`, `verification.json`,
    `entry_authorization.json`
  - `obs_01_view_a.json`, `obs_02_view_b.json` (prompt, raw model text, response
    IDs, usage, reasoning, parser/verifier)
  - raw and overlay PNGs for both views
  - `run.log`
- Earlier attempts as listed in §6.
- Git: branch `main`, HEAD
  `2d88614bff8ccef2897b8178bf30a2835166c8b0`; worktree is not clean (256
  pre-existing/new documentation and evidence entries). No commit and no push
  were performed.
