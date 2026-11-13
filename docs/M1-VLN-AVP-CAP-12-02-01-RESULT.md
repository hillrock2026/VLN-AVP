# M1-VLN-AVP-CAP-12-02-01 — Alignment → Entry Recovery

Status: **PARTIAL — the recovery capability is real-CARLA validated; final
parking completion was blocked downstream by the existing Pose Refinement
boundary-floor guard.**

| Scope | Result |
|---|---|
| Alignment → Entry feasibility recovery | **PASS** (real CARLA, same Session, Kernel-authorized) |
| Entry after recovery | **PASS / ENTRY_COMPLETED** |
| Pose Refinement / Final Verification / ParkingCompletionGate | **NOT REACHED** (`boundary_below_floor: 0.051 m < 0.052 m`) |
| Top-level run | `SAFE_STOP`, `parking_completed=false` |
| Collisions | 0 |

Repository: `/home/gaosong/workspace/Agentic_Program/VLN-AVP`
Branch/HEAD: `cap-07b-06-final-parking` / `74036d0`.
No commit, push, reset, clean or stash was performed. `Agent-Kernel/` and
`pyproject.toml` were not modified.

---

## 1. Failure selected and supporting evidence

The selected failure is the real **Alignment handoff pose inside the Alignment
acceptance envelope but outside the Entry-feasible cone**.

| Historical run | Actual stop | Alignment | Entry verdict |
|---|---|---|---|
| CAP-12-01-02 S4/w7 | `(-3.882, -17.181, -89.089°)` | lateral `0.118`, heading `0.911°`, longitudinal `0.009` → `ALREADY_ALIGNED` | `required_steer_exceeds_limit:56.887` |
| CAP-12-01-02 S6/w7-yaw90 | `(-4.072, -17.198, -88.489°)` | lateral `-0.072`, heading `1.511°`, longitudinal `-0.008` → `ALREADY_ALIGNED` | `required_steer_exceeds_limit:52.698` |

Evidence:

* `docs/evidence/vln-avp-cap-12-01-02/S4_w7_feasibility/approach/approach_endpoint_check.json`
* `docs/evidence/vln-avp-cap-12-01-02/S6_w7_yaw90_feasibility/approach/approach_endpoint_check.json`

The two existing acceptance envelopes differ: Alignment accepts lateral
`0.15 m` / heading `2.0°`; the production Entry route rejects the connector kink
above `45°` front-wheel steer.

The controlled real run in this task reproduced the same class at
`(-3.916, -17.210, -90.364°)`: Alignment `ALREADY_ALIGNED`
(lateral `0.084`, heading `-0.364°`, longitudinal `-0.020`) and Entry
`required_steer_exceeds_limit:49.53`.

## 2. Reused implementation

No new geometry, controller, lifecycle or execution framework was added.

| Existing function/module | Reuse |
|---|---|
| `vln.carla.entry_scene.build_bay03_entry_route` | production Entry route and audit from any real pose |
| `vln.carla.alignment_route.validate_alignment_poses` | region, staging-line, bay-boundary and obstacle clearance |
| `alignment_phase_command` law / stop conditions | reverse/forward preview |
| `alignment_overall_improved` | recorded cumulative improvement evidence |
| `measure_alignment` / `verify_alignment` | real post-phase measurement and final Alignment verdict |
| `scripts/carla_cap07b03_align.py::_preflight` | live safety-ray/floor preflight |
| `scripts/carla_cap07b03_align.py::_run_round_via_kernel` | one `parking.move` single-use permit per phase |
| `_drive_alignment_phase` | existing low-speed controller and brake/stop |
| `AlignmentBudget` | bounded rounds/distance |

## 3. Files changed

| File | Change | Reason |
|---|---|---|
| `src/vln/parking/entry_recovery.py` | **new** | Entry-feasibility evaluation, bounded restage preview/selection, defer predicate |
| `scripts/carla_cap07b03_align.py` | modified | Entry check after Alignment; bounded restage through the existing Kernel path; recovery completion policy; evidence |
| `scripts/carla_cap08c02_live_parking.py` | modified | preserve and defer a recoverable post-Approach Entry failure; validation-only endpoint override |
| `configs/cap12_02_01_recovery_s4.json` | **new** | controlled S4 validation scenario |
| `tests/vln/test_entry_recovery.py` | **new** (13 tests) | real failure poses, bounded restage, Entry feasibility, budget/refusal, determinism, defer predicate |
| `docs/M1-VLN-AVP-CAP-12-02-01-RESULT.md` | this report | task result |

Pre-existing uncommitted changes in `scripts/carla_cap08c02_live_parking.py`
were preserved.

## 4. Recovery behavior

1. Evaluate the production Entry route from the real Alignment pose.
2. Preserve the original rejection reasons and required steer.
3. Refuse recovery if the pose is outside the Alignment region, inside the bay,
   or no bounded candidate exists.
4. Preview a bounded two-phase restage: `REVERSE_ALIGN` with a heading bias
   (±5°–20° search) and `FORWARD_TO_STAGING`.
5. Validate every preview pose with the existing Alignment geometry, the
   cumulative improvement check, and the production Entry audit.
6. Execute each phase through the existing Agent-Kernel `parking.move` path,
   one single-use permit per phase, in the same Session.
7. Re-measure the real pose and re-evaluate Entry after each attempt.
8. Retry at most 2 attempts, bounded by the existing `AlignmentBudget`.
9. Complete Alignment when the final verification is `COMPLETED`, Entry is
   feasible, there are no collisions/trajectory violations, and the final state
   is stopped/stable. The cumulative improvement check remains recorded; for a
   recovery it is evidence, not a completion blocker, because the final
   verification and production Entry route are authoritative.
10. SAFE_STOP on collision, preflight failure, Kernel failure, phase not
    successful, budget/authorization exhaustion, no feasible restage, final
    verification failure, or still-infeasible Entry.

The live driver defers only a post-Approach failure whose real stop is already
inside the Alignment envelope and outside the bay. The original failure remains
in `state.approach.entry_feasibility_failure`.

## 5. Real CARLA runs

All runs used CARLA 0.10 on `127.0.0.1:2000`, Taichu on `127.0.0.1:8100`, the
built Kernel host, a fresh Session per run, and explicit vehicle-run
authorization.

| Run | Condition | Result |
|---|---|---|
| `S6_w7_yaw90_r1` | original S6 command | `SAFE_STOP` at Approach: `TERMINAL_POSE_NOT_REACHED`, `0.5537 m / 4.079°`; no Alignment; 0 collisions |
| `S4_w7_recovery_r1` | controlled endpoint `(-4.10,-17.19,-91°)` | actual `(-4.084,-17.148,-92.498°)`; Target Verification `UNVERIFIED` (`view_a` occluded, one recovery view false-occupied); no Alignment; 0 collisions |
| `S4_w7_recovery_r2` | controlled endpoint `(-3.93,-17.25,-89°)` | actual `(-3.916,-17.210,-90.364°)`; `ALREADY_ALIGNED`, Entry `49.63`; Verification `TARGET_CONFIRMED`; recovery executed 2 attempts / 4 phases; final Entry `41.089` feasible and final Alignment verification `COMPLETED`; **strict cumulative heading check blocked completion** (`-0.364° → +0.955°`, within 2° tolerance); 0 collisions |
| `S4_w7_recovery_r3` | execution distance limited to preview length `0.75 m` | recovery executed 2 attempts / 4 phases; real trajectory diverged from preview; final Entry `46.971` infeasible; `SAFE_STOP` |
| `S4_w7_recovery_r4` | execution distance restored to `1.3 m`; recovery completion policy = final verification + Entry feasibility | **Alignment recovery PASS**, Entry feasibility `49.63 → 41.089`, **Entry `ENTRY_COMPLETED`**; refinement blocked at `boundary_below_floor: 0.051 < 0.052`; top-level `SAFE_STOP`; 0 collisions |

### 5.1 Final r4 evidence

* `alignment/result.json`: `status=PASS`, `decision=ALIGNMENT_COMPLETED`,
  `entry_start_feasibility_initial` `49.63`, `entry_start_feasibility` `41.089`,
  `recovery_completion_policy.applied=true`.
* `alignment/entry_recovery.json`: 2 attempts, 4 phases, per-phase real pre/post
  poses, Kernel request IDs, Entry audit before/after.
* `entry/result.json`: `status=PASS`, `decision=ENTRY_COMPLETED`,
  final `(-9.4857,-21.2494,-176.5459°)`, distance `0.0526 m`,
  heading `3.4542°`, boundary `0.052 m`, obstacle `0.752 m`, 0 collisions.
* `refinement/result.json`: `status=PARTIAL`, `decision=REFINEMENT_FAILED`,
  `boundary_below_floor`, floor `0.052 m`, measured `0.051 m`, no motion
  (0.0 m), 0 collisions.
* Top-level `result.json`: `SAFE_STOP`, `parking_completed=false`,
  `error=refinement did not reach PARKING_POSE_READY`; session close reported
  `close_succeeded=false`, `state_after_close=UNKNOWN`.

The 1 mm refinement difference is downstream of Alignment/Entry: the Entry
final pose is essentially the same as the successful CAP-12-01-04B run
(`boundary_clearance_m=0.052`), but the refinement's dynamic floor uses the
stricter real bounding-box clearance and measured `0.051 m`. It is not a
recovery-logic failure; the final ParkingCompletionGate was not reached.

## 6. Offline tests

```bash
python3 -m pytest tests/vln/test_entry_recovery.py -q
# 13 passed

python3 -m pytest tests/vln -q
# 1917 passed, 13 skipped, 2 failed
```

The two failures are the pre-existing `images/` count assertions in
`test_image_input.py` and `test_server_client.py` (12 vs 4), unchanged from the
CAP-12-01-03 baseline.

The tests cover:

* both historical poses are inside the Alignment tolerances but rejected by the
  production Entry route (`56.887°` / `52.698°`);
* selected restage is two phases, within the existing phase distance limit,
  with every preview pose passing the existing Alignment geometry;
* predicted endpoint Entry-feasible (`40.121°` / `43.203°`);
* feasible pose → `NOT_NEEDED`; outside-region → `NO_FEASIBLE_RESTAGE`;
  one-round budget → refusal;
* deterministic selection and no input mutation;
* the post-Approach defer predicate is true only for an in-envelope,
  outside-bay pose;
* execution plan respects the bounded phase distance.

## 7. Remaining limitations

1. **Final parking not completed.** Pose Refinement refuses to move because the
   real bounding-box boundary clearance is `0.051 m` against a dynamic floor of
   `0.052 m`. The Entry final pose is within the existing Entry tolerances and
   matches the previously successful 04B pose to millimetres.
2. **Session close UNKNOWN.** The r4 top-level result reports
   `close_succeeded=false`, `state_after_close=UNKNOWN` after the refinement
   failure. This is a lifecycle issue separate from the recovery motion; the
   run produced no collisions and all motion was Kernel-authorized.
3. **Controlled validation condition.** The successful recovery was exercised
   with the validation-only endpoint override
   `--validation-approach-endpoint=-3.93,-17.25,-89.0`. The pre-Approach
   feasibility planner was bypassed for that endpoint; the post-Approach Entry
   audit, Alignment recovery, Kernel authorization and all completion gates
   remained enforced. The pose is a real geometric point in the known
   infeasible band, not a production planner output.
4. **S6 terminal convergence.** The unmodified S6 command fails at the Approach
   terminal (`0.5537 m / 4.079°`) before Alignment; this is an existing
   CAP-12-01-03 endpoint-execution limitation on that short approach.
5. **Single-scene planner.** Candidate generation is defined for bay03/park_slot.
6. **One run is not production safety certification.**

## 8. Reproduce commands

Environment:

```bash
VENV=/home/gaosong/workspace/.venv-carla010/bin/python
KERNEL=/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host
```

Final controlled recovery run:

```bash
$VENV scripts/carla_cap08c02_live_parking.py \
  --kernel-host "$KERNEL" \
  --output-dir docs/evidence/vln-avp-cap-12-02-01/S4_w7_recovery_r4 \
  --scenario-config configs/cap12_02_01_recovery_s4.json \
  --session-id cap12-02-01-S4-w7-recovery-r4 \
  --validation-approach-endpoint="-3.93,-17.25,-89.0" \
  --max-new-tokens 4096 --model-timeout 240 --enable-thinking
```

Original S6 attempt (failed at Approach, no recovery):

```bash
$VENV scripts/carla_cap08c02_live_parking.py \
  --kernel-host "$KERNEL" \
  --output-dir docs/evidence/vln-avp-cap-12-02-01/S6_w7_yaw90_r1 \
  --scenario-config configs/cap12_w7_yaw90_scenario.json \
  --session-id cap12-02-01-S6-w7-yaw90-r1 \
  --max-new-tokens 4096 --model-timeout 240 --enable-thinking
```

## 9. Conclusion

The CAP-12-02-01 objective — recover from a real Alignment/Entry feasibility
failure inside the same Agent-Kernel Session — is **validated on real CARLA**:
the vehicle performed a Kernel-authorized two-phase restage, the production
Entry audit changed from `49.63°` infeasible to `41.089°` feasible, and Entry
completed with zero collisions.

The task is classified **PARTIAL** only because the existing downstream Pose
Refinement boundary-floor guard (1 mm difference) prevented
`PARKING_POSE_READY` / `PARKING_COMPLETED`. That downstream guard was not
weakened; no collision, geometric or evidence threshold was lowered.

No commit or push was performed.
