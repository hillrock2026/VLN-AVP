# M1-VLN-AVP-CAP-11A-POST-03-02 — Decision-Point-Aware Approach Execution

**Verdict: PASS (scoped to Approach + TARGET_VERIFICATION). Complete parking was not run and is not claimed.**

- Branch / HEAD: `cap-07b-06-final-parking` / `9cd14ce6befd04f7fbc3a32eb535d94ec3ae8b7e`
- No commit, push, reset, clean or stash.
- `Agent-Kernel/` was not modified.
- Thinking, token budget and prompt structure were not changed.

---

## 1. What changed

### 1.1 New deterministic continuation helper

`src/vln/carla/route_arbitration.py`:

- Added `RouteContinuationStatus` and `RouteContinuationResult`.
- Added `decision_point_aware_target_index(...)`.

It takes the **already-selected** route and inspects every intermediate node after the current node. At each node it requires:

1. the route's next edge is a real outgoing graph edge;
2. the route edge is the only forward, reachable, unblocked candidate;
3. the candidate's own A* route to the goal equals the remaining selected route.

It returns:

- the first genuine decision point, or
- the last node (Approach goal) when every intermediate node is unambiguous, or
- an earlier already-reachable node when a fail-safe condition is found.

Fail-safe statuses: `decision_point`, `blocked`, `unreachable`, `localization_uncertain`, `route_mismatch`, `graph_mismatch`, `evidence_unavailable`. In the last two cases the caller keeps its existing segment budget.

### 1.2 Approach wiring

`scripts/carla_vln_navigate.py`:

- Imported `decision_point_aware_target_index`.
- In the round loop, only when `--target-approach-only` is active, it computes the dynamic target index from `execution_arbitration.route_node_ids` and passes it through the **existing** `args.segment_nodes` path.
- This is necessary because the Kernel bridge handler recomputes the execution target from `args.segment_nodes` inside `_drive_segment`; mutating that same value keeps `_execute_segment_via_kernel` and `_drive_segment` in agreement.
- The original `segment_nodes` is restored after execution.
- The existing recovery-entry override remains in place; the new continuation is applied after it and can only shorten or extend to the first proven decision point.
- Added evidence to the round record: `decision_point_continuation` and `decision_point_segment_override`.

**Non-Approach stages are unchanged**: the new helper is only invoked for `target_approach_only`, so Entry / Alignment / Refinement keep their existing segment logic.

---

## 2. Existing functions reused

| Function | Reuse |
|---|---|
| `route_candidates` / `_build_candidates` | Per-node forward/reachable/blocked candidate classification |
| `_locate_node` (via `route_candidates`) | Node localization / ambiguity check |
| `RouteGraph.astar`, `edge_end_bearing`, `nodes` | Real graph route and arrival heading |
| `arbitrate_route` / `execution_route` | Route selection and executable route |
| `parking_continuation_target_index` | Existing fallback segment budget |
| `safety_check` | Pre-execution and per-tick safety |
| `SegmentMonitor` | Arrival, progress, off-route and stop checks |
| `CarlaExecutionBridge` + Kernel `parking.move` | One single-use permit per execution |
| `_drive_segment` / `pure_pursuit_command` | Existing controller and kinematics |
| `session01._run_verification_attempts` | Unchanged TARGET_VERIFICATION |

No parallel route planner, no new safety limits, no Kernel authorization changes.

---

## 3. Tests

| Test set | Result |
|---|---|
| New `tests/vln/test_route_continuation.py` | **11 passed** |
| `test_carla_route_arbitration`, `test_carla_parking_control`, `test_route_execution`, `test_carla_route_recovery`, `test_carla_route_redecision`, `test_carla_demo07b_route_feasibility` | **111 passed** |
| Full `tests/vln` | **1656 passed, 2 failed, 13 skipped** |

The two full-suite failures are pre-existing and unrelated to this change:

- `tests/vln/test_image_input.py::test_existing_repository_image_summary`
- `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

Both assert that `images/` contains exactly four PNGs; the working tree currently contains 12. No image or test was modified.

The new tests cover: linear multi-node continuation, genuine branch, blocked intermediate edge, unreachable downstream node, uncertain localization, route/candidate suffix disagreement, missing evidence fallback, graph mismatch fallback, direct `w7→park_entry`, and the real parking graph `w6→w7→w8→park_entry`.

---

## 4. Real CARLA validation

### 4.1 Authoritative run

Evidence: `docs/evidence/vln-avp-cap-11a/post-03-02/run_03_clean_approach_and_verification/`

- Real CARLA 0.10.0, `UndergroundCarPark`
- Real ZDTaichu5.0-9B on `127.0.0.1:8100`
- Existing Agent-Kernel Session / `parking.move` / single-use permit chain
- Existing bound target artifact: `docs/evidence/vln-avp-cap-11a/baseline/run_01/target_binding/binding.json`
- Session: `cap11a-post03-02-clean-20261102T094446Z`
- Session close: **accepted**, state `DESTROYED`, context revision 6
- Cleanup: `leftover_vln_actors=0`

### 4.2 Approach result

| Item | Measured |
|---|---|
| Taichu calls | **1** |
| Prompt tokens | **2,304** |
| Completion tokens | **1,013** |
| Total tokens | **3,317** |
| Model HTTP duration (`model.http`) | **53,298.75 ms** |
| Bridge latency | 53,299.273 ms |
| Model wall (`latency.totals.model_wall_s`) | **53.311 s** |
| Approach wall (`_run_approach`) | **55.905 s** |
| Observation | 1.620 s |
| CARLA execution | 0.789 s |
| Selected edge | `w6 → w7` |
| Selected route | `w6 → w7 → w8 → park_entry` |
| Dynamic endpoint | fallback index 2 → **target index 3 = park_entry** |
| Continuation stop reason | `goal` |
| Inspected intermediate nodes | **w7, w8** |
| Intermediate graph nodes traversed | **2** |
| Kernel authorization transactions | **1** (`carla-02-r01-req-30356020`, `handler_started=true`, status `completed`) |
| CARLA motion | **7.424 m** |
| Execution stop | `success` (arrival) |
| Safety precheck | `blocked=false` |
| Safety stops | **0** |
| Off-route stops | **0** (`cross_track_m=0.103` at arrival) |
| Collisions | **0** |
| Post-execution pose | `x=-3.874, y=-17.223, yaw=-86.995°, speed=0.0` |
| Final goal distance / heading error | **0.532 m / 4.537°** |
| `target_approach_verdict` | `ok=true`, `collision_count=0`, last Kernel status `completed` |
| Approach checks | all applicable checks `true` |

Representative Approach output: `Next direction: LEFT`, `Identified as: B1`, `Visible: 是`.

### 4.3 TARGET_VERIFICATION result

**PASS**: `TARGET_CONFIRMED`.

- Two independent fresh views: `attempt01_01_view_a`, `attempt01_02_view_b`
- `identity_verified=true`
- `occupancy_verified=true`
- `evidence_sufficient=true`
- `target_confirmed=true`
- no verification reasons
- Model calls: 2 (23.658 s / 439 completion tokens; 37.645 s / 704 completion tokens)

This confirms the optimized Approach did not remove the downstream independent observation stage.

### 4.4 Earlier evidence runs

- `post-03-02/` (Approach only): PASS, 1 call, 7.424 m, 0.532 m/4.537°, 0 collisions.
- `post-03-02/run_02_approach_and_verification/`: PASS Approach + PASS TARGET_VERIFICATION.

Both earlier runs used a runner that called `bridge.transactions()` instead of the `transactions` property, so their Session close was not recorded even though the vehicle run and Approach/verification results were valid. The runner was fixed; `run_03_clean_approach_and_verification/` is the authoritative run with a clean Session close.

---

## 5. Performance comparison

Historical baseline (run_01, 9cd14ce shim) vs measured clean run:

| Metric | Baseline | Measured | Delta |
|---|---:|---:|---:|
| Approach model calls | 2 | **1** | **−1** |
| Approach time | 83.07 s | **55.905 s** | **−27.165 s (−32.7%)** |
| Model time | 78.13 s | **53.311 s** | **−24.815 s** |
| Completion tokens | 1,503 | **1,013** | **−490** |
| CARLA movement | 7.42 m | **7.424 m** | ≈ same |
| Final distance / heading | 0.553 m / 4.978° | **0.532 m / 4.537°** | ≈ same |
| Collisions | 0 | **0** | same |
| TARGET_VERIFICATION | 2 calls, PASS | **2 calls, PASS** | unchanged |

**Measured**, not projected: the second Approach call is gone; the route was executed in one Kernel-authorized segment.

Run-to-run model variability (all one-call Approach):

| Run | Approach wall | Completion tokens |
|---|---:|---:|
| Approach-only run 01 | 49.454 s | 889 |
| Approach + verification run 02 | 43.943 s | 777 |
| Clean run 03 | 55.905 s | 1,013 |

The historical baseline is not a simultaneous controlled A/B. The validation Session also starts at APPROACH with a minimal context, whereas baseline run_01 had GOAL_UNDERSTANDING and TARGET_BINDING history; prompt-token and wall comparisons are therefore approximate. The deterministic result is the call-count reduction and the 7.424 m single-segment execution.

---

## 6. Safety / functional regressions

No regression was observed in this scoped run:

- One Kernel authorization transaction; the permit was consumed once.
- Pre-execution `safety_check` passed; per-tick safety remained active.
- `SegmentMonitor` ended on `success` (arrival), not off-route or timeout.
- Zero collisions, zero safety stops, zero off-route stops.
- Existing Pure Pursuit, steering limits and arrival checks unchanged.
- TARGET_VERIFICATION passed with two fresh views.
- Session closed cleanly; no leftover VLN actors.

Known residual risk (not observed): extending a segment removes one intermediate `_locate_node` checkpoint at the skipped node. The helper's fail-safe checks and `SegmentMonitor` are intended to cover it, but a real branch/obstacle scenario has not been run in this task. This is recorded as a limitation, not a proven regression.

---

## 7. Limitations

- **No complete parking run.** This task validated Approach and TARGET_VERIFICATION; it did not run Alignment, Entry, Refinement, or Final Verification, and does not claim `PARKING_COMPLETED`. Complete parking was not attempted because the live S1 pipeline would re-run TARGET_BINDING under the current CAP-10B gate, which the POST-03-01 investigation recorded as refusing S1; the scoped validation deliberately used the existing bound artifact as instructed. Reconciling that binding gate is a separate task.
- **Not a simultaneous controlled A/B.** The baseline is historical; model generation time varies run to run.
- **Minimal validation context.** The Approach Session starts with an APPROACH context and the existing binding artifact, not a full live GOAL_UNDERSTANDING → TARGET_BINDING history.
- **No real-CARLA branch/obstacle test.** Branch/blocked/unreachable/localization cases are covered by offline tests, not by a real CARLA vehicle run.
- **Recovery interaction not re-validated.** The existing recovery-entry override is preserved and the new helper is applied after it, but no real recovery run was performed for this change.
- **Runner evidence tooling** had a property-call bug in the first two runs; the clean run is authoritative.

---

## 8. Evidence index

| Content | Path |
|---|---|
| Authoritative clean run | `docs/evidence/vln-avp-cap-11a/post-03-02/run_03_clean_approach_and_verification/` |
| Run summary | `.../run_summary.json` |
| Approach raw result (prompts, responses, images, execution) | `.../approach/result.json` |
| Approach image | `.../approach/round_01_frame_30356018.png` |
| Model-call summary | `.../model_calls.json` |
| Trace (model.http, vision, execution) | `.../trace.jsonl` |
| Kernel transactions | `.../kernel_bridge_transactions.jsonl` |
| TARGET_VERIFICATION result | `.../target_verification/result.json` and `.../target_verification/attempt_01/` |
| Comparison summary | `docs/evidence/vln-avp-cap-11a/post-03-02/comparison.json` |
| Approach-only run | `docs/evidence/vln-avp-cap-11a/post-03-02/` |
| Approach + verification run 02 | `docs/evidence/vln-avp-cap-11a/post-03-02/run_02_approach_and_verification/` |
| Validation runner | `docs/evidence/vln-avp-cap-11a/post-03-02/tools/run_approach_validation.py` |

---

## 9. Final assessment

The implementation makes Approach recognize that the selected route is already determined and executes it through the existing Native Planner in one segment, requesting Taichu only at the initial visual decision and at genuine downstream decision points. In the real S1/w6 run it removed the second Approach call while preserving Kernel-only motion authorization, per-tick safety, the final pose, zero collisions, and TARGET_VERIFICATION.

**No full-parking success is claimed.**
