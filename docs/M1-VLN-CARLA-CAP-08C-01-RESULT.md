# M1-VLN-AVP-CAP-08C-01 — Session-Centric End-to-End Parking

Date: 2026-10-31
Scope: remove the independent Mission architecture, use one Agent-Kernel
Session as the only task lifecycle, and complete a real CARLA parking task
with real ZDTaichu5.0-9B, the existing parking skills and the existing
FinalParkingVerifier / ParkingCompletionGate.

## 1. Verdict

**PASS — `PARKING_COMPLETED`.**

- Final decision: `PARKING_COMPLETED`.
- `parking_completed = true`.
- FinalParkingVerifier: `FINAL_PARKING_VERIFIED`, 30/30 checks true.
- ParkingCompletionGate: `PARKING_COMPLETED`, no failed checks, no reasons.
- Final vehicle speed: `0.000 m/s`.
- Final pose: `x=-9.4816`, `y=-21.1966`, `yaw=-177.8627°`.
- Distance to bay centre: `0.0595 m`; heading error `2.1373°`;
  lateral error `0.0566 m`; longitudinal error `-0.0184 m`.
- Boundary clearance: `0.160 m`; obstacle clearance `0.964 m`;
  all three footprints inside bay03.
- Collisions: none. Cleanup: `leftover_vln_actors=0`.

### Completion levels

| Level | Status |
|---|---|
| IMPLEMENTED | YES |
| UNIT_TESTED | YES |
| INTEGRATED | YES |
| REAL_MODEL_VALIDATED | YES — real goal understanding + two real target-verification calls |
| CARLA_TASK_COMPLETED | YES — gate issued `PARKING_COMPLETED` |
| RECOVERY_VALIDATED | **NO** — no visual uncertainty occurred in this run |

### Scope statement

This run **reused the accepted real CAP-07A target binding and CAP-07B-01
approach / CAP-07B-03 alignment evidence as validated preconditions**. It
live-ran goal understanding, target verification, Entry, Pose Refinement,
Final Verification and the Completion Gate in one CARLA process and one
Agent-Kernel Session. It did **not** re-drive the approach or re-run the
alignment motion. The report does not present those as live motion in this run.

## 2. Mission architecture cleanup

### 2.1 Before cleanup

Active remnants found:

- `src/vln/mission/` — CAP-08A Mission core (`MissionContext`,
  `MissionOrchestrator`, `MissionPlanner`, `MissionStatus`, Mission state
  machine, registry, result, skill, adapters).
- `scripts/carla_cap08c01_parking_mission.py` — CAP-08C-01 Mission wrapper
  draft using the above.
- `tests/vln/test_mission_taichu_decision.py` — test for the Mission wrapper
  decision protocol.
- `docs/M1-VLN-CARLA-CAP-08C-01-RESULT.md` — Mission-wrapper draft report.
- `scripts/carla_cap07b04_entry.py` / `carla_cap07b05_refine.py` — `mission_id`
  domain keys and "Mission hook" wording.
- `runtime_host/kernel_host.cpp` — `vln.mission` Context object category and
  "vln-mission-" object name.
- `tests/integration/test_carla_kernel_persistent_session.py` — test-only
  `mission_id` domain keys.

### 2.2 Removed / changed

| Path | Action |
|---|---|
| `src/vln/mission/` | removed from the source tree; code deleted |
| `scripts/carla_cap08c01_parking_mission.py` | removed |
| `tests/vln/test_mission_taichu_decision.py` | removed |
| `docs/M1-VLN-CARLA-CAP-08C-01-RESULT.md` draft | replaced by this report |
| `scripts/carla_cap07b04_entry.py` | `mission_id` → `parking_session_id`; "Mission hook" → "Session hook"; added `PARKING_CONTEXT` domain snapshot |
| `scripts/carla_cap07b05_refine.py` | `mission_id` → `parking_session_id`; parking Context snapshot in the execution domain |
| `runtime_host/kernel_host.cpp` | Context category `vln.mission` → `vln.parking`; object name `vln-mission-` → `vln-parking-`; comments |
| `tests/integration/test_carla_kernel_persistent_session.py` | test domain keys renamed; new `session.context.update` test |
| `scripts/carla_cap08c01_session_parking.py` | new Session-centric driver |
| `src/vln/parking/session_decision.py` | strict goal-understanding and target-verification decision protocol (domain module) |

Historical CAP-08A reports were not edited. A new architecture decision note
was added: `docs/ARCHITECTURE-DECISION-SESSION-CENTRIC.md`. The removed code is
represented only by a non-code README at
`docs/evidence/cap-08a-01-superseded-mission/README.md`; no runnable Mission
Runtime, manager, controller, state machine, Mission ID or synchronisation code
remains.

### 2.3 Cleanup verification

Search after cleanup:

```text
rg -n '\bmission' src scripts tests runtime_host protocol
→ NO_MISSION_ACTIVE_TREE
rg -n 'vln.mission|MissionContext|MissionOrchestrator|MissionStatus|MissionPlanner'
→ no matches
```

Active documentation still containing the word Mission:

- `docs/ARCHITECTURE-DECISION-SESSION-CENTRIC.md` — the deprecation decision.
- `docs/CAP-08A-00-BASELINE.md`, `docs/CAP-08A-01-RESULT.md`,
  `docs/CAP-08A-01-REVIEW.md` — historical records of the design at that time;
  they are retained unchanged and are not current development guidance.

## 3. Session-centric implementation

### 3.1 One Session

| Item | Value |
|---|---|
| Session ID | `cap08c-01-s1` |
| Kernel Host | `/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host` |
| Host SHA-256 | `7b128b8a86e5abbd6095b63a5f999aa14c0e5e21cf2b045dcae9d511c07edb07` |
| Planner bridge | `127.0.0.1:38647` → `http://127.0.0.1:8100/v1/chat/completions` |
| Model parameters | `max_new_tokens=4096`, `temperature=0.0`, `enable_thinking=true` |
| Context/Git baseline | branch `cap-07b-06-final-parking`, HEAD `8bf61b1f0aaf851294b542ce72a2114c967de623` |
| Workflows | `2001`–`2006`, all `COMPLETED` |
| Context revision/turn | `1 → 14` / `1 → 14` |
| Session close | `DESTROYED`; later `session.get` → `session-closed` |

The Session driver is `scripts/carla_cap08c01_session_parking.py`. It is not a
task runtime: it invokes the existing parking skills and writes parking-domain
state to the Session Context.

### 3.2 Parking-domain state in Kernel Context

The authoritative parking domain state is stored in
`context.domain.parking` and updated through:

- `planner.plan` domain snapshots (goal understanding and target verification);
- `parking.move` request domain snapshots (Entry and Pose Refinement);
- `session.context.update` stage transitions with `expected_context_revision`
  and a compact domain snapshot.

The compact Context state contains: target identity, current stage, completed
stages, per-stage status, goal-understanding result, target-verification
result, recovery counters, last execution position/status, final verification
summary and completion-gate summary. Full raw evidence (images, prompts,
verifier inputs, per-round records) stays in `docs/evidence/...`, not in the
Context history.

Context revision sequence (from `session.get`):

| rev | turn | kind | stage/phase | request |
|---|---|---|---|---|
| 1 | 1 | planning | goal understanding / TARGET_BINDING | `cap08c-goal-a1-001` |
| 2 | 2 | stage_transition | TARGET_VERIFICATION | `cap08c-01-stage-target-verification` |
| 3 | 3 | planning | verification view A | `cap08c-verify-a1-o1-001` |
| 4 | 4 | planning | verification view B | `cap08c-verify-a1-o2-001` |
| 5 | 5 | stage_transition | ENTRY | `cap08c-01-stage-entry` |
| 6 | 6 | execution | `ARC_ENTRY` | `cap07b-04-s01-req-11410781` |
| 7 | 7 | execution | `FINAL_STRAIGHT` | `cap07b-04-s02-req-11411114` |
| 8 | 8 | execution | `TERMINAL_REVERSE_ALIGN` | `cap07b-04-t03-req-11411453` |
| 9 | 9 | execution | `TERMINAL_FORWARD_RETURN` | `cap07b-04-t04-req-11411827` |
| 10 | 10 | stage_transition | POSE_REFINEMENT | `cap08c-01-stage-pose-refinement` |
| 11 | 11 | execution | refinement reverse | `cap07b-05-r01-req-11412285` |
| 12 | 12 | execution | refinement forward | `cap07b-05-r02-req-11412786` |
| 13 | 13 | stage_transition | FINAL_VERIFICATION | `cap08c-01-stage-final-verification` |
| 14 | 14 | stage_transition | COMPLETED | `cap08c-01-stage-completed` |

The final Context parking snapshot reports all eight completed stages,
`FINAL_PARKING_VERIFIED` (30/30 checks) and
`PARKING_COMPLETED` with the gate decision id.

## 4. Real Taichu participation

### 4.1 Goal understanding

Prompt: user instruction + binding identity + vehicle state + a fresh image.
Strict parser requires `Task`, `Target`, `Target identity clear`, `Decision`,
`Evidence`.

| Item | Value |
|---|---|
| Server response | `chatcmpl-8638c0be724f4ad88422324f` |
| Context revision | 1 |
| Raw output | `Task: AUTONOMOUS_VALET_PARKING / Target: bay03 / Target identity clear: 是 / Decision: START_SESSION / Evidence: ...` |
| Evaluation | valid, `start_session=true` |

No target was invented; the model confirmed the already-bound target
`bay03/park_slot`.

### 4.2 Target verification

Two fresh close-range overlay views, each through `planner.plan` with the
Session Context:

| View | Server response | Context revision | Raw output |
|---|---|---|---|
| `attempt01_01_view_a` | `chatcmpl-61bffd49630641688504fe3d` | 3 | `Decision: CONTINUE_CURRENT_STAGE / A: 空闲 / 边界: 清晰 / 遮挡: 无 / 证据: 充分 / Selected: A` |
| `attempt01_02_view_b` | `chatcmpl-b9fae3e5f99b4adfa63db5c2` | 4 | same decision and verification values |

Deterministic target verification: `TARGET_CONFIRMED`, reasons `[]`,
`identity_verified=true`, `occupancy_verified=true`,
`evidence_sufficient=true`.

The second verification prompt contains the first planning entry in its
Kernel Context (`context_selection.selected_count` grows from 1 to 2),
demonstrating real Context injection, not a hash-only path.

## 5. Parking skills and real execution

| Stage | Implementation | This run |
|---|---|---|
| TARGET_BINDING | accepted CAP-07A binding | reused accepted evidence; identity `bay03/park_slot` |
| APPROACH | accepted CAP-07B-01 approach | reused accepted evidence; live pose checked at `park_entry` |
| TARGET_VERIFICATION | `vln.parking.autonomous` + real Taichu | live |
| ALIGNMENT | accepted CAP-07B-03 alignment | reused accepted evidence; Entry re-checked the live pose |
| ENTRY | `vln.parking.entry` | live, 4 Kernel-authorized executions |
| POSE_REFINEMENT | `vln.parking.refinement` | live, 2 Kernel-authorized executions |
| FINAL_VERIFICATION | `vln.parking.final_verification` | live read-only |
| COMPLETION | `ParkingCompletionGate` | live |

### Entry

| Round | Phase | Pre (x,y,yaw°,speed) | Post (x,y,yaw°,speed) | Moved |
|---|---|---|---|---|
| 1 | ARC_ENTRY | (-3.9963,-17.1861,-89.5378,0) | (-5.7311,-20.6986,-123.9450,0) | 3.917 m |
| 2 | FINAL_STRAIGHT | (-5.7311,-20.6986,-123.9450,0) | (-9.4750,-21.5435,-169.2644,0) | 3.838 m |
| 3 | TERMINAL_REVERSE_ALIGN | (-9.4750,-21.5435,-169.2644,0) | (-7.1133,-21.1062,-175.5275,0) | 2.402 m |
| 4 | TERMINAL_FORWARD_RETURN | (-7.1133,-21.1062,-175.5275,0) | (-9.4864,-21.2488,-176.5470,0) | 2.377 m |

Entry: `PASS`, `ENTRY_COMPLETED`, 4 executions, 0 collisions,
`leftover_vln_actors=0`.

### Pose Refinement

| Round | Phase | Pre (x,y,yaw°,speed) | Post (x,y,yaw°,speed) | Moved |
|---|---|---|---|---|
| 1 | reverse_align | (-9.4864,-21.2488,-176.5470,0) | (-7.6890,-21.1282,-177.4006,0) | 1.801 m |
| 2 | forward_return | (-7.6890,-21.1282,-177.4006,0) | (-9.4816,-21.1966,-177.8627,0) | 1.794 m |

Refinement: `PASS`, `PARKING_POSE_READY`, 2 executions, 0 collisions.

### Kernel authorization

All six `parking.move` requests were authorized and executed through the
existing single-use bridge permits:

```text
cap07b-04-s01-req-11410781  authorized=true handler_finished=true status=completed reason=executed
cap07b-04-s02-req-11411114  authorized=true handler_finished=true status=completed reason=executed
cap07b-04-t03-req-11411453  authorized=true handler_finished=true status=completed reason=executed
cap07b-04-t04-req-11411827  authorized=true handler_finished=true status=completed reason=executed
cap07b-05-r01-req-11412285  authorized=true handler_finished=true status=completed reason=executed
cap07b-05-r02-req-11412786  authorized=true handler_finished=true status=completed reason=executed
```

## 6. Final verification and completion gate

FinalParkingVerifier:

- `FINAL_PARKING_VERIFIED`, `verification_passed=true`;
- 30/30 checks true, reasons `[]`;
- `footprint_inside_bay=true` for actor, bbox-centred and configured
  footprints;
- `boundary_clearance_m=0.160`, `obstacle_clearance_m=0.964`,
  `distance_to_center_m=0.0595`, `heading_error_deg=2.1373`,
  `speed_mps=0.0`.

ParkingCompletionGate:

- `PARKING_COMPLETED`, `parking_completed=true`;
- `failed_checks=[]`, `reasons=[]`;
- task state `stage=PARKING_COMPLETED`, `bay_id=bay03`,
  `slot_node_id=park_slot`, `vehicle_actor_id=782`,
  decision id `71a7fccac8985f09b833915b308552468035f4f7cbb394ff505b48f59b90cbf6`.

Final CARLA state:

```json
{
  "map": "Carla/Maps/UndergroundCarPark",
  "frame": 11413316,
  "x": -9.4816, "y": -21.1966, "z": 5.7859,
  "yaw_deg": -177.8627, "speed_mps": 0.0,
  "vehicle_actor_id": 782,
  "vehicle_type_id": "vehicle.dodge.charger",
  "actor_alive": true
}
```

## 7. Recovery

- `recovery_used=false`; no visual uncertainty occurred.
- The Session retains the bounded recovery protocol (CAP-08B), but this run
  does **not** validate recovery on the real model/CARLA path.
- `RECOVERY_VALIDATED` is not claimed.

## 8. Tests

- `tests/vln/test_session_parking_decision.py`: **10 passed**.
- `tests/vln/test_context_prompt.py`: **10 passed**, including
  `stage_transition` domain-state rendering.
- Full VLN suite: **1494 passed, 6 skipped, 2 failed**. The two failures are
  the pre-existing `images/` file-count assertions (expected 4, actual 12),
  unrelated to this task.
- Host persistent Session/Context integration: **6 passed**, including the new
  `session.context.update` revision-guard test.
- Host planner integration: **3 passed**.
- Real run: one successful Session-centric end-to-end parking.

## 9. Failed attempts preserved

- `docs/evidence/vln-carla-cap-08c-01-attempt1-missing-decision/` — the model
  omitted the `Decision` line on both verification views; strict parsing
  refused and the task safe-stopped before any Entry motion. The prompt was
  fixed to require six lines with `Decision` first.
- `docs/evidence/vln-carla-cap-08c-01-attempt2-oversize-context/` — Entry and
  Refinement completed real motion, but the final Context snapshot exceeded
  the Host 64KB request-line limit before final verification. Context was
  changed to a compact domain summary; the next run passed.
- Earlier Mission-wrapper runs remain under `docs/evidence/cap-08c-01*` and
  are historical evidence, not the current architecture.

## 10. Git state

- Branch: `cap-07b-06-final-parking`
- HEAD: `8bf61b1f0aaf851294b542ce72a2114c967de623`
- No commit, push, reset, clean or stash.
- Embedded `Agent-Kernel/` was not modified by this task.
- Historical CAP-08A reports are unchanged; the new architecture decision note
  is `docs/ARCHITECTURE-DECISION-SESSION-CENTRIC.md`.

## 11. Remaining technical limits

1. Binding, approach and alignment motion were reused accepted evidence, not
   re-driven in this Session. The live target verification confirmed the
   target before Entry.
2. The existing parking skill task IDs remain `cap07b-04/05/06`; the Session
   is `cap08c-01-s1`. Bay/slot/actor identity is consistent and the gate is the
   completion authority.
3. No real visual-uncertainty recovery was triggered; that path is only
   unit-tested.
4. Final verifier limitations remain: discrete stability samples, sparse live
   obstacle probe, monocular RGB, single executor, CARLA simulation only.
5. This is one experiment, not a production safety certification.

## 12. Evidence index

- `docs/evidence/vln-carla-cap-08c-01/result.json` — Session-centric result,
  goal/verification, Entry/Refinement/Final/Gate, parking state, revisions.
- `docs/evidence/vln-carla-cap-08c-01/goal_understanding/` — real image,
  prompt, raw model output, response ID.
- `docs/evidence/vln-carla-cap-08c-01/target_verification/` — overlays, raw
  images, prompts, raw outputs, response IDs, TARGET_CONFIRMED.
- `docs/evidence/vln-carla-cap-08c-01/entry/` — Entry rounds, authorization,
  Kernel transactions, host stderr, cleanup.
- `docs/evidence/vln-carla-cap-08c-01/refinement/` — refinement rounds,
  authorization, transactions.
- `docs/evidence/vln-carla-cap-08c-01/final/` — FinalParkingVerifier inputs/
  result, completion gate request/decision, CARLA final state, collision and
  obstacle evidence, artifact chain.
- `docs/evidence/vln-carla-cap-08c-01/planner_bridge_stderr.log` — real Taichu
  calls.
- `docs/evidence/vln-carla-cap-08c-01-run.log` — runner summary.
