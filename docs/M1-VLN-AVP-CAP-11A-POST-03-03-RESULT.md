# M1-VLN-AVP-CAP-11A-POST-03-03 — Evidence-Grounded Approach Continuation

**Verdict: PASS (scoped: P0-A/P0-B implementation + one real mid-route safe-stop experiment).**
No full-parking success is claimed; Alignment / Entry / Pose Refinement / Final Verification were not run.

- Branch / HEAD: `cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- No commit, push, reset, clean or stash; `Agent-Kernel/` untouched.
- Existing prompt, thinking setting and token budget were not changed.

---

## 1. Actual code changes

### 1.1 Clearance evidence (P0-A)

`src/vln/carla/route_arbitration.py`:

- Added `RouteClearanceStatus` (`CLEAR` / `BLOCKED` / `UNKNOWN`).
- Added `RouteEdgeClearance` with edge, status, source, CARLA frame, age, reason and evidence.
- Extended `decision_point_aware_target_index` with `clearance_evidence` and `max_clearance_age_frames`.
- Every route edge in the proposed continuation, including the first edge, must have fresh `CLEAR` evidence.
- `BLOCKED`, `UNKNOWN`, missing, stale or malformed evidence stops extension before that edge.
- A first-edge non-CLEAR result returns `target_index=0`; the caller can stop without motion.
- When the whole evidence map is unavailable/empty, the existing segment budget is returned with `EVIDENCE_UNAVAILABLE`; this is the allowed degradation to segmented execution, never a claim of CLEAR.

`scripts/carla_vln_navigate.py`:

- Added `_route_clearance_evidence(...)`, which reuses the existing `nav01b.safety_check` real CARLA raycast/ground precheck on each route prefix. It records source, frame, age, coverage, min hit, ground and actual ray hits.
- Evidence is computed before `args.segment_nodes` is extended and before any Kernel submission.
- If the first edge is BLOCKED/UNKNOWN, `_clearance_preexecution_execution(...)` builds a no-motion result: no Kernel permit, no `parking.move` call, `stop_reason="clearance_preecheck"`, post-state = current real CARLA state. The existing recovery/observation path handles it.
- If a later edge is BLOCKED/UNKNOWN, the segment stops at the previous confirmed node.
- Added `MAX_CLEARANCE_AGE_FRAMES = 2`.

### 1.2 Intermediate node localization (P0-B)

`src/vln/carla/route_arbitration.py`:

- Added `RouteNodeLocalizationStatus` / `RouteNodeLocalizationResult`.
- Added `confirm_intermediate_node(...)`; it reuses `_locate_node` (same 2.0 m distance and 0.5 m ambiguity rules), the actual route cross-track, and the next-edge heading with the existing goal-heading tolerance (30°).
- Added `route_node_progress_s(...)` with an explicit one-node-prefix guard.

`scripts/carla_vln_navigate.py`:

- `_drive_segment` now checks real CARLA vehicle transform when progress crosses each intermediate route node, before w7/w8 are treated as passed.
- It records `intermediate_localization_checks` and `intermediate_localization_status`.
- A mismatch, uncertainty, cross-track excess, heading mismatch or missing evidence stops the segment with `stop_reason="intermediate_localization"`.
- No extra Taichu call is made for a confirmed intermediate node.

`src/vln/carla/route_control.py`:

- Added `STOP_INTERMEDIATE_LOCALIZATION`.

`src/vln/carla/route_recovery.py`:

- Added `intermediate_localization` to the post-motion recoverable stop reasons, so the existing re-observation/recovery entry can handle it.

---

## 2. Clearance evidence behavior and trust boundary

**Actual source:** `nav01b.safety_check` against the real CARLA world at the current frame. It uses the existing front/path-origin rays, lateral offsets, ground probes and stop-distance rule. No model call and no fabricated obstacle data are used.

**What CLEAR means here:** the existing precheck found no obstruction and its probe covered the checked prefix. It is a local/pre-execution check at one frame, not proof of future dynamic conditions. It does **not** replace the per-tick safety check.

**Fail-safe mapping:**

| Evidence | Extension behavior |
|---|---|
| `CLEAR` | Continue to route/candidate checks |
| `BLOCKED` | Stop before that edge; first edge → no motion |
| `UNKNOWN` | Stop before that edge; never treated as CLEAR |
| missing / None / empty | No extension; degrade to existing segment budget |
| stale (`age_frames > 2`) | UNKNOWN |
| conflicting / frame changed / insufficient coverage | UNKNOWN |

The real mid-route experiment demonstrates the intended division: pre-execution evidence was CLEAR because the obstacle did not exist yet; the cone then appeared inside the Kernel-invoked segment and the per-tick safety check stopped the vehicle.

---

## 3. Intermediate localization behavior

For route `w6 → w7 → w8 → park_entry`:

- `w7`: expected node, actual pose distance 0.384 m, cross-track 0.370 m, heading error 7.925° → **confirmed**.
- `w8` (no-obstacle run): distance 0.221 m, cross-track 0.192 m, heading error 13.143° → **confirmed**.
- In the obstacle run the vehicle stopped before w8; `intermediate_localization_status=not_reached` and only the w7 check exists. This is correct: the vehicle did not reach w8.

The check uses the actual CARLA transform, not model prediction. A near-node pose alone is not enough: progress must have crossed the node, the node must be the unique nearest match, cross-track must be within the existing off-route limit, and heading must match the next edge within the existing 30° tolerance.

---

## 4. Tests

| Test set | Result |
|---|---|
| New continuation + localization tests | **25 passed** |
| Related Route Arbitration / Parking Control / Execution / Recovery / Redecision / Kernel Bridge | **121 passed** |
| Full `tests/vln` | **1670 passed, 2 failed, 13 skipped** |

The 2 full-suite failures are pre-existing and unrelated:

- `test_image_input.py::test_existing_repository_image_summary`
- `test_server_client.py::test_the_four_repository_images_are_all_loadable`

Both assert that `images/` has exactly 4 PNGs; the working tree has 12. No image or test was modified.

New coverage includes: CLEAR unique route, BLOCKED, UNKNOWN, None/empty fallback, stale evidence, conflict/downstream-clear cases, first-edge blocked/no-motion, branch, unreachable, localization uncertainty, route suffix disagreement, actual parking routes, single-node progress, confirmed/mismatch/cross-track/heading/missing localization evidence.

---

## 5. Real CARLA validation

### 5.1 No-obstacle control (P0-A + P0-B)

Evidence: `docs/evidence/vln-avp-cap-11a/post-03-03/run_04_no_obstacle/`

- Real CARLA 0.10.0, real ZDTaichu5.0-9B, existing binding artifact, Kernel Session/permit chain.
- **PASS**, `task_status=goal_reached`.
- Approach wall: **61.021 s**; model: **58.600 s**; 1 Taichu call; prompt **2,306** / completion **1,104**.
- Route: `w6 → w7 → w8 → park_entry`; route clearance all **CLEAR**; dynamic endpoint **park_entry**.
- Motion: **7.424 m**; final **0.532 m / 4.537°**; collisions **0**.
- P0-B: **w7 confirmed**, **w8 confirmed**; status `confirmed_all`.
- Session close accepted, `DESTROYED`; leftover VLN actors 0.

### 5.2 Mid-route obstacle experiment

Evidence: `docs/evidence/vln-avp-cap-11a/post-03-03/run_06_mid_obstacle_safe/`

- **PASS_SAFE_STOP** under the task's success criterion A.
- Real obstacle: `static.prop.trafficcone01`, actor **2234**, frame **31490915**, world `(-3.990, -17.367)`, route progress **7.7 m**.
- Trigger: existing `mid_obstacle_trigger`, armed on `w7→w8`, trigger progress 2.212 m; vehicle progress at spawn **2.219 m**.
- Pre-execution clearance: all route edges **CLEAR** at frame 31490874.
- Taichu calls: **1**; prompt **2,305** / completion **1,110**; model **58.824 s**; navigation wall **61.190 s**.
- Motion before stop: **2.600 m**; execution stop: **obstacle**; collisions: **0**.
- Vehicle post-stop `(-4.402, -12.406, yaw -74.717, speed 0)`; distance from cone **4.483 m**; no reach/pass of the blocked edge.
- Kernel: 1 authorized transaction (`carla-02-r01-req-31490874`), target `park_entry`, `handler_started=true`, `completed`.
- P0-B: w7 **confirmed**; w8 **not_reached** because the vehicle stopped early.
- Recovery: the existing recovery gate evaluated the fresh post-stop state at w7 and **refused** with `every forward candidate is confirmed blocked by a real obstruction` (`forward_candidates=1`, `blocked_candidates=1`, `eligible_candidates=0`, `blocking_evidence=fresh`). No re-observation and no extra Taichu call occurred.
- Session close accepted, `DESTROYED`; leftover VLN actors 0.

**Interpretation:** the real obstruction was detected by the live per-tick `safety_check`, not by the earlier pre-execution CLEAR evidence. The vehicle stopped before the cone; the earlier CLEAR decision did not authorize continued motion into the new obstacle.

### 5.3 Preserved failure evidence

1. `docs/evidence/vln-avp-cap-11a/post-03-03/` — first attempt did not move: new node-progress code called `cumulative_lengths` on a one-node prefix (`a path needs at least two points`). Fixed with `route_node_progress_s` and a regression test.
2. `docs/evidence/vln-avp-cap-11a/post-03-03/run_02_fixed/` — extension and P0-B worked, but the cone was configured too close and spawned inside the long ego footprint, producing two collision events. Invalid obstacle placement; preserved, not used for acceptance.
3. `docs/evidence/vln-avp-cap-11a/post-03-03/run_05_mid_obstacle_safe/` — existing `mid_obstacle_trigger` arming failed on the first edge because it also used a one-node prefix. No motion/execution_error. Avoided by arming on `w7→w8`.

---

## 6. Performance / model-call changes

| Run | Taichu calls | Prompt | Completion | Model | Approach/nav wall | Motion | Result |
|---|---:|---:|---:|---:|---:|---:|---|
| Baseline run_01 | 2 | 2,437+3,255 | 1,503 | 78.13 s | 83.07 s | 7.42 m | PASS |
| POST-03-02 clean | 1 | 2,304 | 1,013 | 53.31 s | 55.91 s | 7.424 m | PASS |
| POST-03-03 no-obstacle | 1 | 2,306 | 1,104 | 58.60 s | 61.02 s | 7.424 m | PASS |
| POST-03-03 mid-obstacle | 1 | 2,305 | 1,110 | 58.82 s | 61.19 s | 2.600 m | SAFE_STOP |

- P0-A/P0-B add **no model calls**. The mid-obstacle run used exactly one Taichu call; the obstacle stop did not trigger recovery or a second inference.
- The no-obstacle run preserves the POST-03-02 one-call behavior.
- Wall/model differences vs POST-03-02 are model-generation variance (completion 1,104/1,110 vs 1,013; thinking content differs), not a strict A/B. The new evidence computation itself adds only CARLA raycasts.
- The safe-stop run is not comparable as an Approach completion time because it stopped before park_entry.

---

## 7. Unresolved issues / real limitations

- **No full parking**: Approach-only; no Alignment/Entry/Refinement/Final Verification and no `PARKING_COMPLETED`.
- **No real pre-existing BLOCKED/UNKNOWN pre-execution run**: those branches are covered by unit tests; the real run's obstacle appeared after the pre-execution evidence was taken. This is the correct dynamic case, but the real no-motion `clearance_preexecution_stop` path has not been exercised on CARLA.
- **Obstacle run stopped before w8**: P0-B w8 confirmation is proven by the no-obstacle run, not by the obstacle run.
- **Existing first-edge obstacle-trigger bug**: `mid_obstacle_trigger` arming uses a one-node prefix and fails on the first route edge. It was avoided by arming on `w7→w8`; not fixed in this task.
- **Obstacle placement is sensitive to the long ego footprint**: spawning a cone after the vehicle's center passes a short edge can place it inside the front overhang; the first corrected attempt collided for that reason. The accepted run placed the cone farther ahead (route s=7.7).
- **CLEAR scope is local**: a prefix CLEAR covers the existing 7 m probe and recorded coverage; it is not a global route proof and can conservatively stop on a hit just beyond the prefix.
- **Not a simultaneous A/B**: historical/model variance remains; the deterministic improvement is the one-call Approach and the real safety stop.
- The POST-03-02 `args.segment_nodes` restoration remains non-exception-safe (no `try/finally`); this task did not change that behavior.

---

## 8. Evidence index

| Content | Path |
|---|---|
| No-obstacle PASS run | `docs/evidence/vln-avp-cap-11a/post-03-03/run_04_no_obstacle/` |
| Mid-obstacle safe-stop run | `docs/evidence/vln-avp-cap-11a/post-03-03/run_06_mid_obstacle_safe/` |
| Comparison | `docs/evidence/vln-avp-cap-11a/post-03-03/comparison.json` |
| Obstacle evidence | `.../run_06_mid_obstacle_safe/obstacle_evidence.json` |
| Raw approach result | `.../run_06_mid_obstacle_safe/approach/result.json` |
| Model calls | `.../run_06_mid_obstacle_safe/model_calls.json` |
| Trace | `.../run_06_mid_obstacle_safe/trace.jsonl` |
| Kernel transactions | `.../run_06_mid_obstacle_safe/kernel_bridge_transactions.jsonl` |
| Failure evidence | `.../post-03-03/`, `.../run_02_fixed/`, `.../run_05_mid_obstacle_safe/` |
| Validation runner | `.../post-03-03/tools/run_mid_obstacle_validation.py` |

---

## 9. Final assessment

POST-03-03 adds a real CARLA clearance-evidence gate and deterministic intermediate-node confirmation without adding model calls. The no-obstacle run preserves the one-call Approach and confirms w7/w8. The real mid-route obstacle run spawned a real cone, detected it with the live safety chain, stopped before it with zero collisions and zero extra Taichu calls, kept Kernel-only authorization, and closed the Session cleanly.

**This is a scoped PASS for P0-A/P0-B and the required safe-stop experiment; it is not a full-parking result.**
