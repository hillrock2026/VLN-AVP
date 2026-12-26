# M1-VLN-CARLA-CAP-07B-05-EXEC — Result

Date: 2026-10-31
Scope: `vln.parking.refinement` Parking Pose Refinement & Final Stop for
bay03. The run re-establishes a real Entry state in the same CARLA process,
searches independent in-bay candidate poses, proves a safe bounded refinement
path offline, executes two Kernel-authorized low-speed segments, brakes, and
verifies the final footprint.

**Verdict: PASS — `PARKING_POSE_READY`. This is not `PARKING_COMPLETED`.**

## 1. Final result

| Metric | Entry baseline | Refinement final | Change |
|---|---:|---:|---:|
| position | `(-9.4864, -21.2488)` | **`(-9.4816, -21.1966)`** | — |
| yaw | `-176.5466°` | **`-177.8625°`** | — |
| heading error vs west | 3.4534° | **2.1375°** | −1.3159° |
| distance to bay centre | 0.1096 m | **0.0595 m** | −0.0501 m |
| boundary clearance | 0.052 m | **0.161 m** | **+0.109 m (≈3.1×)** |
| obstacle clearance | 0.751 m | **0.754 m** | +0.003 m |
| full footprint inside bay | yes | **yes** | — |
| speed | 0 | **0** | — |
| stability | 5 samples, 0 drift | **5 samples, 0 drift** | — |
| collisions | 0 | **0** | — |

Final footprint corners:
`(-11.9478,-22.2293)`, `(-12.0179,-20.3506)`, `(-7.0154,-20.1639)`,
`(-6.9453,-22.0426)` — all inside bay03 `x∈[-14.4,-4.0], y∈[-22.39,-19.89]`.

`parking_completed=false`; `parking_pose_ready=true`; no parking-completion
artifact was produced. CAP-07B-06 remains responsible for final parking
verification.

## 2. Repository and Agent-Kernel baseline

- VLN-AVP: branch `main`, HEAD
  `2d88614bff8ccef2897b8178bf30a2835166c8b0`; worktree has the pre-existing
  modified/untracked work (269 entries at run start, including reports,
  evidence and unrelated nav/vlm modifications). Nothing was cleaned,
  stashed, reset or overwritten.
- Embedded `VLN-AVP/Agent-Kernel/`: no local modifications; tracked snapshot
  history ends at `c25f28e`. No file in it was modified.
- Sibling clone: the path named in the task
  (`/home/gaosong/Agentic_Program/Agent-Kernel`) is not present on this
  machine. The actual sibling checkout is
  `/home/gaosong/workspace/Agentic_Program/Agent-Kernel`, branch `main`, HEAD
  `dcd1341d768cacd50af640fb47ab627dbf3e1f5e`, clean. It was only read, never
  modified or pushed.
- The external Kernel host used for execution is
  `/home/gaosong/workspace/Agentic_Program/m1-vln-carla-02-build/kernel_host`.
- CARLA 0.10.0 was already running on port 2000; Taichu on 8100 was reachable.
  Neither service was restarted or reconfigured.

### Current-state problem and re-establishment

CAP-07B-04 cleaned up its vehicle; the world had zero actors. A first
cross-process handoff attempt kept the ego actor alive inside the Entry
process, but CARLA removed it when that client exited (`is_alive=false`). The
next Entry precheck correctly refused the leftover actor; that failed attempt
is preserved.

The final approach re-establishes Entry **in the same CARLA process** from the
accepted CAP-07B-03 `ALIGNMENT_COMPLETED` artifact, using the CAP-07B-04 Entry
chain. This is not "reading the historical Entry pose as current": Entry is
re-executed, and the resulting real final pose is then measured independently.
The in-process Entry result exactly matched the historical accepted pose
(pose gap 0.0 m, heading gap 0.0°); this is recorded, not assumed.

## 3. Implementation

### New files

- `src/vln/parking/refinement.py` — refinement stages, tolerances, budget,
  candidate search, independent measurement, refinement verifier, Entry
  completion id and single-use `REFINEMENT_AUTHORIZED` permission.
- `src/vln/carla/refinement_plan.py` — bay-centred candidate geometry, a
  two-phase reverse/forward path simulation using the measured low-speed yaw
  response, footprint/bay/obstacle sweep checks, and a bounded phase builder.
- `scripts/carla_cap07b05_refine.py` — real runner: in-process Entry
  re-establishment → candidate search → path proof → Kernel segments →
  final verifier → evidence.
- `tests/vln/test_refinement.py` — 20 tests.

### Adjusted CAP-07B-04 runner (untracked in this repository)

- `scripts/carla_cap07b04_entry.py`:
  - optional `--keep-vehicle` handoff (used only for the failed cross-process
    attempt);
  - optional `after_entry` callback so CAP-07B-05 can run in the same CARLA
    session;
  - optional `min_boundary_clearance` guard in the terminal handler, used by
    refinement to enforce the initial 0.052 m floor on every tick.

No Agent-Kernel source change was needed. `parking.move`, the Kernel Host,
the single-use bridge permits and the Host/bridge correlation were reused.

### Candidate search

- Grid: `x` offsets `[-0.10,-0.05,0,0.05,0.10]`, `y` offsets
  `[-0.10,-0.05,0,0.05,0.10]`, heading offsets `[-2,-1,0,1,2]°` around west;
  125 candidates.
- Each candidate is accepted only if the **rotated 5.006 m × 1.88 m footprint**
  is fully inside bay03, boundary clearance ≥0.10 m, obstacle clearance
  ≥0.20 m and heading error ≤2.5°.
- Selected: `(-9.5,-21.14)`, west `180°`, boundary 0.31 m, obstacle 0.79 m,
  centre distance 0, heading error 0. All 125 candidates passed the geometry
  filter in this scene; the centre/west pose has the best boundary margin.
  Synthetic tests cover footprint-outside, boundary, obstacle and narrow-bay
  rejections.

### Path feasibility

- Two bounded phases from the actual Entry pose: reverse ≤1.8 m at 0.10 m/s,
  forward ≤2.0 m at 0.10 m/s; 30 s per phase; 2 segments / 4.0 m / 60 s total.
- The offline simulation uses the measured CAP-07B-04 low-speed yaw response
  factor **0.16** (about 1/6 of the kinematic model).
- 808 simulated poses; every pose checked for full footprint inside bay03,
  boundary clearance ≥ the current 0.052 m, obstacle clearance ≥0.20 m and
  the terminal box.
- Simulated minimum boundary clearance **0.052 m** (the start; the path does
  not reduce it), minimum obstacle clearance 0.748 m, predicted final
  boundary 0.129 m / heading 2.1308° / centre 0.0899 m.
- Plan accepted; plan hash
  `65162862b2bbea16759ffbc94ba92652f927e2e5ec240b9f9378623f4904ae10`.
- Route arbitration: the waypoint graph arbiter selects aisle edges and is not
  applicable inside the bay. The refinement-local route arbitration is the
  typed candidate/path result: only a candidate that passes the independent
  footprint/boundary/obstacle filter and a path whose 808 simulated poses pass
  the sweep can proceed; otherwise the runner reports `NO_SAFE_REFINEMENT`.
  Safety preflight is the reused terminal preflight plus the real per-tick
  `safety_check`, obstacle and minimum-boundary guards inside the Kernel
  execution. No parallel safety framework was created.

### Thresholds (pre-declared)

| Check | Value | Source |
|---|---:|---|
| target heading | ≤2.5° | half of the existing 5° final-parking heading gate |
| target centre distance | ≤0.15 m | tighter than the existing 0.25 m parking position gate |
| target boundary clearance | ≥0.10 m | twice the existing 0.05 m painted-line floor |
| target obstacle clearance | ≥0.20 m | existing driving guard |
| path boundary floor | current 0.052 m | no reduction of the current margin |
| stop speed | <0.05 m/s | existing stop gate |
| stability | ≥3 samples, drift ≤0.02 m | existing stability gate |

The final 0.161 m boundary is above the 0.10 m target and 3.1× the initial
0.052 m; no threshold was lowered after the run.

## 4. Real execution

### In-process Entry re-establishment

- CAP-07B-04 Entry: PASS `ENTRY_COMPLETED`, 4 authorized segments, final
  `(-9.4864,-21.2488,-176.5466°)`, 0 collisions.
- Current vehicle: actor 681, `vehicle.dodge.charger`, bbox half extents
  `(2.503, 0.9405, 0.7702)` matching the configured footprint.
- Current pose gap to the in-process Entry final: 0.0 m / 0.0°; to the
  historical CAP-07B-04 accepted final: 0.0 m / 0.0°.
- Current Entry measurement: boundary 0.052 m, heading 3.4534°, centre
  0.1096 m, obstacle 0.751 m, footprint inside, speed 0, stable, 0 collisions.

### Refinement segments

| Segment | Kernel request | Motion | Stop | Post boundary / heading / centre |
|---|---|---:|---|---|
| `TERMINAL_REVERSE_ALIGN` | `cap07b-05-r01-req-10766446` | 1.801 m reverse | `distance_limit` | 0.186 m / 2.5996° / 1.811 m |
| `TERMINAL_FORWARD_RETURN` | `cap07b-05-r02-req-10766947` | 1.794 m forward | `slot_x_reached` | **0.161 m / 2.1375° / 0.0595 m** |

- Total refinement distance **3.5952 m**, 50.0 s sim; budget 4.0 m / 60 s.
- Both segments: `authorized=true`, `handler_started=true`,
  `handler_finished=true`, `status=completed`, `phase_success=true`,
  `stopped=true`, 0 collisions.
- The Entry + refinement run used 6 authorized Kernel transactions in total
  (4 Entry + 2 refinement); all are in
  `kernel_bridge_transactions.jsonl`.
- Refinement authorization: `REFINEMENT_AUTHORIZED`, consumed at
  `2026-10-30T16:00:02.640836+00:00`, not revoked; `permits_refinement=true`,
  `permits_parking_completed=false`, `permits_entry=false`,
  `permits_alignment=false`, `executes_motion=false`, single-use. It binds
  the Entry completion id
  `94c9844a876df9805ea5f2ce80a3c09f6c84bf7498ffec44ac6db55f9b1683d6`,
  the Entry authorization id and the plan hash.

### Final verifier

`verify_refinement` accepted the real final state:

- identity and authorization: true;
- footprint inside bay, boundary clearance, obstacle clearance, heading,
  position, stopped, stable, no collision: all true;
- stage `PARKING_POSE_READY`; `parking_completed=false`.

CARLA cleanup: `leftover_vln_actors=0`, `destroy_errors=[]`, settings restored
to synchronous mode / 0.05 s. No Kernel host process remained.

## 5. Attempts (disclosed)

1. `docs/evidence/vln-carla-cap-07b-05-attempt1-handoff-leftover/` — the
   cross-process handoff did not survive client exit; the next Entry precheck
   refused a leftover actor. No motion. The handoff evidence is preserved
   inside this attempt directory.
2. `docs/evidence/vln-carla-cap-07b-05-attempt2-phase-floor/` — in-process
   Entry PASS and refinement actually reached the final READY geometry
   (0.161 m / 2.1375° / 0.0595 m), but the per-phase check used the reverse
   phase's peak clearance 0.186 m as the floor for the forward phase and
   marked the forward phase below floor; the overall status was PARTIAL.
   Fixed by using the **initial Entry boundary 0.052 m** as the floor for the
   whole refinement; rerun then produced the final PASS. The attempt evidence
   is preserved.
3. Final `docs/evidence/vln-carla-cap-07b-05/` — PASS PARKING_POSE_READY.

The failed attempts had no collisions and no unauthorized/unbounded motion.
The acceptance thresholds were not changed between attempts; the fix was an
internal floor-selection bug (the correct floor is the initial Entry margin,
not an intermediate peak).

## 6. Tests

- New refinement tests: **20 passed**
  (`tests/vln/test_refinement.py`): candidate grid/centre selection, footprint
  outside, obstacle, narrow bay, safe path, no-safe path, phase plans, phase
  improvement/floor, authorization single-use/plan/revocation, READY, heading/
  clearance failure, collision safe stop, unstable not ready, NO_SAFE
  preservation/rejection, Entry completion id stability.
- Related regression subset (Entry/Alignment/CAP-07A/B/parking/route):
  **145 passed**.
- Agent-Kernel integration with the external host: **57 passed, 1 failed**
  (the pre-existing Host summary `records` expectation; unchanged).
- Full suite: **1435 passed, 3 failed, 165 skipped**.
  - 3 pre-existing failures: two `images/` file-count assertions (4 expected,
    12 present) and the stale CAP-02C test that expects `Relative position`
    and `Next direction` to be forced equal.
  - 165 skips are environment gates (`VLN_KERNEL_HOST_EXE` and real-model
    flags not set). Real-model gated tests and non-CAP-07B-05 CARLA
    integration tests were not executed.

## 7. Evidence

`docs/evidence/vln-carla-cap-07b-05/`:

- `result.json` — overall PASS/PARKING_POSE_READY, `parking_completed=false`,
  initial/final, rounds, budget, collisions, Entry re-establishment.
- `refinement_initial.json` — real Entry end pose, 5 stability samples,
  measurement, historical Entry evidence.
- `refinement_candidates.json` — all 125 candidate poses and reasons.
- `refinement_route.json` — selected target, two phase plans, 808 simulated
  poses, minimum clearances, plan hash.
- `refinement_rounds.json` — per-phase preflight, Kernel correlation, pre/post
  state, improvement, budget.
- `refinement_authorization.json` — consumed single-use refinement permission.
- `refinement_final.json`, `refinement_verification.json` — final real state
  and independent `PARKING_POSE_READY` result.
- `geometry_audit.json` — initial/final footprint/clearance, path plan and
  per-round geometry.
- `kernel_bridge_transactions.jsonl` — 6 authorized transactions (4 Entry +
  2 refinement) with real pre/post states and per-tick control records.
- `entry_reestablish_inprocess/` — the full in-process CAP-07B-04 Entry
  evidence (PASS ENTRY_COMPLETED; its own transactions, cleanup, settings).
- `run.log`.

Attempt directories as listed in §5.

## 8. Git

- Branch `main`; HEAD
  `2d88614bff8ccef2897b8178bf30a2835166c8b0` (unchanged).
- New untracked source: `src/vln/parking/refinement.py`,
  `src/vln/carla/refinement_plan.py`, `scripts/carla_cap07b05_refine.py`,
  `tests/vln/test_refinement.py`.
- Adjusted untracked CAP-07B-04 runner: `scripts/carla_cap07b04_entry.py`
  (handoff hook, after-entry callback, optional boundary-floor guard). This
  file was created untracked by CAP-07B-04; no tracked file was modified by
  this task.
- New untracked evidence: `docs/evidence/vln-carla-cap-07b-05/`, the two
  failed-attempt directories, and this report.
- Embedded Agent-Kernel and the sibling checkout were not modified. No commit
  and no push were performed.

## 9. Limitations

- The refinement is a bounded in-bay terminal correction, not final parking.
  `PARKING_POSE_READY` only means the pose is safe and ready for CAP-07B-06;
  `parking_completed=false`.
- The path proof uses a measured low-speed yaw response factor (0.16) and a
  discrete-tick simulation, not a continuous-time proof. The real per-tick
  guards and the optional minimum-boundary check are the runtime authority.
- The final 0.161 m boundary is a real improvement but still below the
  geometric centre maximum 0.31 m; the controller residual keeps 2.1375° of
  heading error. No zero-error claim is made.
- The candidate grid is small (125 poses around the bay centre); it is a
  safety-oriented local search, not a global pose optimiser. All 125 poses
  passed the geometry filter in this scene; synthetic tests cover rejection
  cases.
- The in-process Entry re-establishment was necessary because CAP-07B-04 had
  cleaned up its vehicle. The re-established Entry final matched the
  historical accepted pose exactly, but the run is a new Entry execution, not
  a continuation of the old actor.
- No Taichu call was made; refinement is deterministic geometry/controller
  work. The prior monocular-RGB and single-executor limits remain.
- This is simulation-only, not production safety certification.
