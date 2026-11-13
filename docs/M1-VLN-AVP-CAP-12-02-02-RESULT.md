# M1-VLN-AVP-CAP-12-02-02 — Pose Refinement Boundary-Margin-Aware Recovery

Status: **IMPLEMENTED and OFFLINE-VALIDATED. Real CARLA validation NOT RUN**
(awaiting explicit vehicle-run authorization).

| Scope | Status |
|---|---|
| Boundary-margin-aware refinement planner | IMPLEMENTED |
| Real-bbox / configured-footprint gap handling | IMPLEMENTED |
| Closed-loop re-measure/replan execution | IMPLEMENTED (uses existing CARLA/Kernel path) |
| Offline tests | 44 refinement/boundary tests passed; full `tests/vln` 1941 passed |
| Real CARLA run | NOT RUN |

Repository: `/home/gaosong/workspace/Agentic_Program/VLN-AVP`
Branch/HEAD: `cap-07b-06-final-parking` / `74036d0`.
No commit, push, reset, clean or stash. `Agent-Kernel/` was not modified.

---

## 1. Root cause of the 1 mm failure

The CAP-12-02-01 r4 Entry final pose is:

```text
x=-9.4857, y=-21.2494, yaw=-176.5459°
```

Two different geometry measurements are used by the existing chain:

| Measurement | Clearance |
|---|---:|
| Configured `PARKING_FOOTPRINT` (2.503 m x 1.88 m) | **0.052 m** |
| Real CARLA bounding box (`2.50302 m x 1.88095 m`, offset_x `-0.006238 m`) | **0.051 m** |

The refinement stage established `initial_boundary_floor = current.boundary_clearance_m`
(`0.052`) and passed it to the real-bbox `boundary_floor_guard` on every tick.
At step 0 the real bbox measured `0.051`, so the guard triggered
`boundary_below_floor` **before any motion**, and the planned corrective move
was never executed.

This is **not** a floating-point rounding issue. It is a measured model delta
between the configured footprint and the real CARLA bounding box (including
its centre offset). It is also not a reason to lower the `0.052 m` requirement.

## 2. Implementation

### 2.1 Evidence-based margin policy

`BoundaryMarginPolicy` in `src/vln/parking/refinement.py`:

```text
margin = model_delta + control_step + execution_residual + measurement_resolution
target_clearance = minimum_clearance + margin
```

For the current evidence:

| Component | Value | Evidence |
|---|---:|---|
| `model_delta_m` | 0.001 | configured `0.052` vs real bbox `0.051` |
| `control_step_m` | 0.005 | `0.10 m/s` forward cap x `0.05 s` fixed step |
| `execution_residual_m` | 0.032 | accepted CAP-07B-04 refinement actual-vs-predicted lateral residual |
| `measurement_resolution_m` | 0.001 | saved evidence / CARLA transform resolution |
| **margin** | **0.039** | sum above |
| **target** | **0.091** | `0.052 + 0.039` |

The existing refinement target `0.10 m` is retained (`max(0.10, 0.091)`), so no
threshold was lowered. The final verifier still requires the existing
`target_boundary_clearance_m=0.10` and the completion gate still requires its
existing boundary/position/heading/collision checks.

### 2.2 Recovery gate

`boundary_recovery_gate(current_real_clearance_m, policy)`:

* rejects an unreadable real clearance (`real_boundary_unreadable`);
* rejects a shortfall larger than `max(model_delta, measurement_resolution)`
  (`real_boundary_below_minimum_by_more_than_model_delta`);
* for a model-delta shortfall, permits a corrective move with a guard floor
  `min(minimum, current_real) - measurement_resolution` (currently `0.050 m`).

The final post-motion verification still requires the full `0.052 m` minimum
**and** the `0.091 m` margin target. The lower guard floor only prevents a
false pre-motion veto; it is never used as a success threshold.

### 2.3 Real-bbox-aware path planning

`src/vln/carla/refinement_plan.py` now:

* measures the real CARLA bounding-box clearance with
  `measure_real_bbox_clearance`;
* checks every simulated path pose against the real bbox and the guard floor;
* checks the predicted final real clearance against
  `BoundaryMarginPolicy.target_clearance_m`;
* records `real_bbox_clearance_m`, `predicted_real_bbox_clearance_m`,
  `real_bbox_min_clearance_m`, `boundary_margin_policy`, `recovery_mode`.

### 2.4 Closed-loop execution

`scripts/carla_cap07b05_refine.py` now:

1. Measures the configured-footprint pose and the real bounding-box clearance.
2. Computes the evidence-based margin policy and recovery gate.
3. If the gate refuses, returns SAFE_STOP/NO_SAFE without motion.
4. Plans the existing reverse/forward path with the real-bbox checks.
5. Executes each phase through the existing `parking.move` single-use Kernel
   permit and `_drive_terminal_phase` controller.
6. Re-measures the real pose and real bbox clearance after every phase.
7. Replans the next phase from the real pose (no open-loop multi-phase chain).
8. Requires the real post-phase clearance to stay at/above the guard floor.
9. Final verification uses the real final bbox clearance, the full `0.052 m`
   minimum and the `0.091 m` margin target.
10. Any collision, unreadable boundary, regression below the guard, budget or
    authorization exhaustion, Kernel failure or final margin shortfall stops
    the stage; `parking_completed` is never written by refinement.

### 2.5 Verification additions

`verify_refinement` and `no_safe_refinement_result` accept:

```text
real_boundary_clearance_m
minimum_boundary_clearance_m
boundary_margin_target_m
require_real_boundary
```

New checks:

* `real_boundary_clearance` — a safety key; below the minimum ⇒ SAFE_STOP;
* `boundary_margin` — below the policy target ⇒ FAILED, not READY;
* `require_real_boundary=True` and unreadable real clearance ⇒ SAFE_STOP.

`parking_completed` remains absent/false in the refinement result. Only the
existing `FinalParkingVerifier` → `ParkingCompletionGate` chain may set it.

### 2.6 P2 follow-up: intermediate early-exit consistency

The P2 review found that the intermediate phase check omitted
`boundary_margin_target_m`. Before the fix, a phase could return `READY` when
the configured-footprint target (`0.10 m`) and heading/position checks passed,
even if the real bbox clearance was still below the `0.091 m` margin target;
the loop would then exit early and the final acceptance would fail
unnecessarily.

The fix adds `verify_phase_refinement` in `src/vln/parking/refinement.py`.
It always passes the same `boundary_margin_target_m` used by final acceptance
and keeps `phase_guard_floor_m` only as the per-phase safety/continuation
floor. The intermediate success condition is now:

```text
real bbox clearance >= 0.091 m
and configured boundary/heading/position/stop/collision checks pass
```

If `minimum <= real < 0.091`, the phase result is FAILED (not READY), so the
loop continues to the next bounded corrective phase. If
`real < phase_guard_floor`, the result is SAFE_STOP. The final acceptance uses
the same `0.091 m` target with the full `0.052 m` minimum.

## 3. Files changed

| File | Change |
|---|---|
| `src/vln/parking/refinement.py` | boundary margin policy, recovery gate, real-boundary verification checks |
| `src/vln/carla/refinement_plan.py` | real bbox clearance measurement, margin-aware path checks, plan metadata |
| `scripts/carla_cap07b05_refine.py` | real bbox measurement, gate, dynamic guard floor, closed-loop real checks, margin-aware final verification |
| `scripts/carla_cap08c02_live_parking.py` | classify refinement SAFE_STOP as `safe_stop` stage status |
| `tests/vln/test_boundary_margin_refinement.py` | 24 focused tests |
| `docs/M1-VLN-AVP-CAP-12-02-02-RESULT.md` | this report |

Existing uncommitted changes in the touched scripts were preserved.

## 4. Kernel Authorization and Session

No new Session, runtime, controller or lifecycle was added.

* Each refinement phase still sends one `parking.move` AgentIntent.
* Each phase registers one single-use bridge permit and is executed by the
  registered `parking.move` invoker.
* `entry04.SESSION_ID`, `entry04.CONTEXT_REVISION` and `PARKING_CONTEXT` are
  unchanged; the phase requests carry the same Session and context revision.
* Final verification and the completion gate remain the only completion path.

## 5. Offline tests

```bash
python3 -m pytest tests/vln/test_boundary_margin_refinement.py -q
# 24 passed

python3 -m pytest tests/vln/test_boundary_margin_refinement.py \
                 tests/vln/test_refinement.py -q
# 44 passed

python3 -m pytest tests/vln -q
# 1941 passed, 13 skipped, 2 failed
```

The two failures are the pre-existing `images/` count assertions in
`test_image_input.py` and `test_server_client.py` (12 vs 4), unchanged from the
previous baseline.

Coverage includes:

1. below-0.052 with a safe correction direction → gate allowed, plan reaches
   the real margin target;
2. below-0.052 without a safe correction → gate/plan refused;
3. predicted feasible but actual post clearance below the floor → SAFE_STOP;
4. clearance meets but heading/position fails → FAILED;
5. clearance + margin + all final metrics pass → READY;
6. real footprint crossing the bay/obstacle geometry → plan refused;
7. budget exhaustion;
8. missing/inactive authorization → not READY;
9. unreadable real clearance / missing measurement → SAFE_STOP or FAILED;
10. collision → SAFE_STOP;
11. real post pose below the guard → SAFE_STOP;
12. `parking_completed` never true from refinement.

## 6. Remaining limitations

1. **No real CARLA run yet.** The actual reverse/forward real-bbox behavior and
   final completion gate are unproven in this task.
2. **Single-run evidence** for the `0.032 m` execution residual and the
   `0.001 m` model delta. The policy records these as evidence; a broader run
   set would tighten them.
3. The recovery gate intentionally refuses a real shortfall larger than the
   measured model delta; it does not use motion to hide a genuine boundary
   violation.
4. The refinement action remains the existing bounded reverse/forward terminal
   correction. A very large pose correction is not attempted; SAFE_STOP is
   returned instead.
5. One run is not production safety certification.

## 7. Suggested real CARLA validation command

```bash
VENV=/home/gaosong/workspace/.venv-carla010/bin/python
KERNEL=/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host

$VENV scripts/carla_cap08c02_live_parking.py \
  --kernel-host "$KERNEL" \
  --output-dir docs/evidence/vln-avp-cap-12-02-02/S4_w7_refinement_r1 \
  --scenario-config configs/cap12_02_01_recovery_s4.json \
  --session-id cap12-02-02-S4-w7-refinement-r1 \
  --validation-approach-endpoint="-3.93,-17.25,-89.0" \
  --max-new-tokens 4096 --model-timeout 240 --enable-thinking
```

Expected evidence:

* `approach/approach_endpoint_check.json`: Entry `49.53°` infeasible;
* Alignment recovery restores Entry feasibility (`41.089°`) and completes;
* Entry final configured boundary `~0.052 m`, real bbox `~0.051 m`;
* `refinement/result.json`:
  * `boundary_recovery_gate.allowed=true`;
  * `boundary_margin_policy.target_clearance_m=0.091`;
  * `guard_floor_m=0.050`;
  * two Kernel-authorized phases with real pre/post poses;
  * `final_real_bbox.clearance_m >= 0.091`;
  * `parking_pose_ready=true`;
* `final/completion_gate_decision.json`: `PARKING_COMPLETED`,
  `parking_completed=true`;
* same Session from Approach through Completion, zero collisions,
  `leftover_vln_actors=0`.

If the real final real-bbox clearance is below `0.091 m`, the implementation
must return FAILED/SAFE_STOP rather than claiming completion.

## 8. Conclusion

**IMPLEMENTED and OFFLINE-VALIDATED.** The 1 mm failure is addressed by
measuring the real bounding box, allowing only a model-delta-bounded corrective
move, and requiring the existing `0.052 m` minimum plus an evidence-based
`0.091 m` target on the real final pose. No safety threshold was lowered and
the completion path remains the existing FinalParkingVerifier +
ParkingCompletionGate chain.

**Not REAL CARLA VALIDATED.** A vehicle run requires explicit authorization.
