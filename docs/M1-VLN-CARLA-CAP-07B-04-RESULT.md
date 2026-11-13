# M1-VLN-CARLA-CAP-07B-04-EXEC — Result

Date: 2026-10-30
Scope: `vln.parking.entry` bounded Entry execution from the accepted CAP-07B-03
Alignment staging pose into bay03. The real CARLA run follows the measured
connector + validated 3.56 m arc + final straight, with two bounded terminal
Entry segments for the residual low-speed understeer, and ends with an
independent `ENTRY_COMPLETED` verification. **It is not `PARKING_COMPLETED`:
there is no parking verdict and no final-parking business flow.**

## 1. Verdict

**PASS — `ENTRY_COMPLETED` (real CARLA run).**

| Quantity | Value | Pre-declared Entry terminal tolerance |
|---|---:|---:|
| final pose | `(-9.4864, -21.2488)`, yaw `-176.5466°` | — |
| distance to slot `(-9.5, -21.3)` | **0.053 m** | ≤0.25 m |
| heading error vs west | **3.4534°** | ≤5.0° |
| full rotated footprint inside bay03 | **yes** | all four corners inside |
| footprint-to-bay boundary clearance | **0.052 m** | ≥0.05 m |
| static-obstacle clearance at final | **0.751 m** | ≥0.20 m |
| final speed | **0.000 m/s** | <0.05 m/s |
| stop stability | 5 samples, drift 0.000 m | ≥3 samples, ≤0.02 m |
| collisions | **0** | 0 |
| Kernel executions | **4**, all authorized | one single-use permit each |

The final decision was produced by `verify_entry` from the real CARLA pose,
rotated footprint and bay polygon. It did not trust a controller flag, the
Kernel completion status, a model answer or a parking-completion flag.

## 2. What was implemented

### New files

- `src/vln/parking/entry.py` — Entry states, tolerances, budget, measured
  route, `AlignmentCompletion`, `measure_entry`, `verify_entry`, and the
  single-use `EntryAuthorization` bound to the alignment completion and route
  hash.
- `src/vln/carla/entry_scene.py` — bay03 Entry route from the real staging
  pose, the validated `park_entry` point, `build_forward_right_arc` (3.56 m)
  and the final straight to the parking slot pose.
- `src/vln/carla/entry_route.py` — segmentation, steering feasibility,
  rotated-footprint sweep, obstacle/bay/corridor audit.
- `src/vln/carla/entry_control.py` — wrapper around the existing validated
  `parking_track_command` with per-segment speed/stop budget.
- `src/vln/carla/entry_terminal.py` — the bounded reverse-align + forward-
  return terminal phases used by the validated parking pipeline to remove the
  low-speed residual heading.
- `scripts/carla_cap07b04_entry.py` — real runner and evidence writer.
- `tests/vln/test_entry_route_control.py`, `test_entry_verification.py`,
  `test_entry_terminal.py` — 45 Entry tests.

No Agent-Kernel source was modified. The existing `parking.move` capability,
Kernel Host, single-use bridge permits and Host/bridge correlation were reused.

### Entry stage and permission

- States implemented: `ENTRY_PENDING`, `ENTRY_AUTHORIZED`, `ENTRY_EXECUTING`,
  `ENTRY_VALID`, `ENTRY_COMPLETED`, `ENTRY_REJECTED`, `SAFE_STOP`.
- The Entry permission is issued only from the accepted CAP-07B-03
  `ALIGNMENT_COMPLETED` artifact. It binds the alignment completion id, the
  alignment authorization id, the current binding, the actual starting pose,
  the Entry route id/hash, the budget and the tolerances.
- It is single-use, time-limited (600 s) and revocable. It was consumed at
  start and was not revoked on success.
- `permits_entry=true`, `permits_alignment=false`,
  `permits_parking_arc=false`, `permits_parking_completed=false`,
  `executes_motion=false`. The permission is a stage decision; every actual
  motion still required a separate Agent-Kernel single-use permit.
- The CAP-07B-03 alignment authorization was referenced as evidence only; it
  was not reused as an Entry motion permission.

### Route

Measured from the actual starting pose:

```text
staging pose
  -> 0.55 m connector to park_entry (-4.0, -17.74)
  -> validated forward-right arc, radius 3.56 m
  -> final straight to PARKING_SLOT_XY (-9.5, -21.3), west heading
```

- Route length: **8.0855 m**; 2 bounded main segments (4.2 m and 3.8855 m).
- Steering feasibility: minimum radius 3.56 m, required steer 40.121° of the
  45° limit.
- Rotated-footprint sweep over 163 samples: **0 corridor violations**, minimum
  static-obstacle clearance **0.858 m**, terminal footprint inside bay03 with
  **0.15 m** boundary clearance.
- The route is rejected before motion if the footprint sweep, obstacle guard,
  corridor, curvature or terminal footprint check fails.

### Execution model

Each segment is one bounded Kernel request with its own target and budget:
real state → authorization check → geometric preflight → `parking.move`
single-use permit → CARLA bridge → bounded low-speed control → brake → real
post state → independent verifier. No open-ended route execution is used.

## 3. Real run

Start was restored from the CAP-07B-03 final pose and the actual CARLA state
was read; the historical report was not trusted as the start state.

- alignment expected: `(-3.9959, -17.1843)`, yaw `-89.5386°`;
- actual restored: `(-3.9963, -17.1861)`, yaw `-89.5378°`;
- pose gate: distance **0.0018 m**, heading **0.0008°**, speed 0 — accepted;
- route: `bay03-entry-67b9f8aad34f`, hash
  `67b9f8aad34fdc6b41bc400e96631ec50645600df175af7da5d1a2394f2f02c3`;
- Entry authorization consumed at `2026-10-30T15:23:31.778963+00:00`.

### Main Entry route

| Round | Segment | Kernel request | Pre → post progress | Stop | Errors after |
|---|---|---|---:|---|---|
| 1 | `ARC_ENTRY` (4.2 m) | `cap07b-04-s01-req-10759240` | 0.000 → 4.175 m | `segment_end` | yaw `-123.94°`, footprint mid-turn |
| 2 | `FINAL_STRAIGHT` (3.8855 m) | `cap07b-04-s02-req-10759573` | 4.175 → 8.061 m | `segment_end` | slot distance 0.2448 m, heading error 10.7362°, footprint not yet inside |

Round 2 ended with the vehicle at `(-9.475, -21.5435)`, yaw `-169.2638°`.
The validated 3.56 m arc cannot be followed without residual heading by this
charger at low speed: the historical parking pipeline used a bounded reverse
align + forward return inside the bay for exactly this residual. CAP-07B-04
executes that terminal geometry as two further **separately authorized Entry
segments**, not as a parking verdict.

### Terminal Entry correction

| Round | Phase | Kernel request | Motion | Post |
|---|---|---|---:|---|
| 3 | `TERMINAL_REVERSE_ALIGN` | `cap07b-04-t03-req-10759912` | 2.402 m reverse | `(-7.1133,-21.1062)`, yaw `-175.5274°`, heading error 4.4726°, footprint inside bay |
| 4 | `TERMINAL_FORWARD_RETURN` | `cap07b-04-t04-req-10760286` | 2.377 m forward | `(-9.4864,-21.2488)`, yaw `-176.5466°`, heading error 3.4534°, footprint inside bay |

Round 3's main-route verifier reports `SAFE_STOP`/`route_deviation` because the
reverse deliberately leaves the forward route. The applicable checks for that
intermediate pose are the terminal reference box, terminal footprint buffer,
obstacle/collision guards and the reverse-phase improvement; they passed. The
forward return re-enters the route and the final main Entry verifier accepts
the terminal state. This is disclosed in
`entry_stage_history.json` and in the round record.

### Final state

```text
x = -9.4864, y = -21.2488, yaw = -176.5466°, speed = 0.000 m/s
distance to slot = 0.053 m, heading error = 3.4534°
footprint corners:
  (-11.9282,-22.3379) (-12.0415,-20.4613)
  (-7.0446,-20.1597)  (-6.9313,-22.0363)
```

All four corners are inside bay03 `x∈[-14.4,-4.0], y∈[-22.39,-19.89]`; the
minimum final boundary clearance is **0.052 m** against the pre-declared
**0.05 m** minimum. The final obstacle clearance is **0.751 m**.

### Distance and budget

- Main route executed: **8.0465 m** of the 8.0855 m route; terminal
  correction executed: **4.7784 m**; total **12.8249 m**.
- Budget: 8 segments / 4.2 m per segment / 15.0 m total / 40 s per segment /
  240 s total / 0.35 m/s cap. Used: 4 segments, 12.8249 m, 73.4 s; 2.175 m
  remained.
- Each of the four motions has a real pre/post state, a brake-to-stop and an
  independent post-state verification.

### Safety boundary

- Entry completed: **yes**, by the independent verifier.
- `PARKING_COMPLETED`: **no**; no parking verdict or final-parking flow.
- Collisions: **0**.
- Over-budget / unauthorized motion: **none**; all four motions were
  Kernel-authorized and within the declared segments.
- Final footprint: fully inside bay03 (not merely the reference point).
- The main-route trace audit covers 663 poses: max route deviation 0.2583 m,
  0 corridor violations, minimum obstacle clearance 0.475 m. The terminal
  trace audit covers 806 poses: 0 violations, minimum obstacle clearance
  0.725 m. The minimum footprint-to-bay clearance is 0.0 during the turning /
  terminal correction (the footprint temporarily crosses the painted bay
  boundary, as allowed for the turn), and **0.052 m at the final terminal
  pose**.
- CARLA cleanup: `leftover_vln_actors=0`, `destroy_errors=[]`, settings
  restored exactly. The console printed two `failed to destroy actor 675/676`
  lines during the post-run sweep (the same CARLA teardown noise disclosed in
  earlier stages); the final cleanup report is clean.

## 4. Attempts (disclosed)

All failed attempts are preserved as independent evidence directories. None
had a collision, Entry authorization misuse or over-budget motion.

1. `vln-carla-cap-07b-04-attempt1-corridor` — main segment stopped at 3.25 m:
   the 2.0 m swept corridor was too narrow for the turning body. **PARTIAL /
   SAFE_STOP**, 0 collisions.
2. `vln-carla-cap-07b-04-attempt2-arc-residual` — both main segments executed;
   final reference distance 0.2448 m but heading 10.7362° and footprint not
   inside. **PARTIAL / ENTRY_PENDING**, 0 collisions.
3. `vln-carla-cap-07b-04-attempt3-terminal-reverse` — terminal reverse reached
   heading 4.47° and footprint inside, but the runner treated a distance-limited
   reverse as an incomplete phase and did not run the forward return.
   **PARTIAL / SAFE_STOP**, 0 collisions.
4. `vln-carla-cap-07b-04-attempt4-terminal-verifier` — the reverse ran, but the
   main-route verifier's route-deviation check blocked the forward return.
   **PARTIAL / SAFE_STOP**, 0 collisions.
5. Final `vln-carla-cap-07b-04` — PASS, 4 authorized segments.

Fixes were limited to the swept corridor width (2.0→3.0 m), execution time
budgets, the terminal correction phases and phase-success semantics. The Entry
acceptance thresholds were **not** relaxed: 0.25 m / 5° / 0.05 m boundary /
0.20 m obstacle / 0.05 m/s stop / 3 stable samples remain as pre-declared.

## 5. Tests

- New Entry tests: **45 passed**
  (`test_entry_route_control.py`: 13, `test_entry_verification.py`: 24,
  `test_entry_terminal.py`: 8).
- Related regression subset (CAP-07A / CAP-07B-01 / CAP-07B-02 / Alignment /
  route/control/execution): **271 passed**.
- Agent-Kernel integration with the external `kernel_host`: **57 passed,
  1 failed**. The failure is the pre-existing
  `test_agent_intent_reaches_carla_bridge_through_real_kernel` expectation that
  the Host summary carries bridge per-step `records`; the Host summary does
  not (CAP-07B-01 consumed the same summary). The real Entry requests passed
  the same correlation chain, and the full records are in
  `kernel_bridge_transactions.jsonl`.
- Full suite: **1415 passed, 3 failed, 165 skipped**.
  - The 3 failures are pre-existing: two `images/` file-count assertions
    (4 expected, 12 present) and the stale CAP-02C test that still expects
    `Relative position` and `Next direction` to be forced equal.
  - The 165 skips are environment gates (`VLN_KERNEL_HOST_EXE` and real-model
    flags not set). Real-model gated tests and non-Entry CARLA integration
    tests were not executed in this task.

## 6. Evidence

`docs/evidence/vln-carla-cap-07b-04/`:

- `result.json` — full run, initial/final, rounds, terminal correction,
  budget, collision/cleanup/settings, safety flags.
- `entry_state_initial.json` — real start pose, 5 stability samples,
  measurement, verifier.
- `entry_authorization.json` — consumed single-use Entry permission.
- `entry_route.json` — measured route, segments, target, route hash.
- `entry_rounds.json` — four rounds: preflight, Kernel correlation, pre/post
  state, improvement, budget.
- `entry_state_final.json`, `entry_verification.json` — final real state and
  independent `ENTRY_COMPLETED` result.
- `geometry_audit.json` — route audit, 663-pose main trace audit, 806-pose
  terminal trace audit.
- `entry_stage_history.json` — derived stage summary (not a CARLA output).
- `terminal_correction_policy.json` — terminal phase limits and hash.
- `kernel_bridge_transactions.jsonl` — four authorized transactions with real
  pre/post states and control records.
- `kernel_host_stderr.log`, `run.log`.

Failed-attempt directories as listed in §4.

## 7. Limitations (not overclaimed)

- **Entry is not parking.** `ENTRY_COMPLETED` means the independent verifier
  accepted the terminal pose/footprint/safety conditions. No parking verdict,
  no final-parking business flow and no `PARKING_COMPLETED` were produced.
- The validated 3.56 m arc cannot be followed by this charger at low speed
  without residual heading; the run therefore uses the historical bounded
  reverse-align + forward-return terminal geometry as Entry terminal segments.
  These are separately authorized and bounded, but a reviewer should read them
  as **Entry terminal positioning**, not as a new parking feature.
- The final boundary clearance is **0.052 m**, only 0.002 m above the
  pre-declared 0.05 m minimum. This is a real marginal result; it is not
  overclaimed as comfortable. No threshold was changed after the run.
- The terminal reverse round's main-route verifier reports an intermediate
  `SAFE_STOP/route_deviation`; the terminal envelope audit and the post-forward
  verifier are the applicable checks. This is explicitly recorded.
- The Entry authorization artifact from this run does not embed the terminal
  correction policy in its `evidence` field (`null`); the policy is recorded in
  `result.json`, `entry_rounds.json` and `terminal_correction_policy.json`, and
  the authorization budget (8 segments / 15 m / 240 s) covers the two terminal
  segments. The runner code now passes the policy into future authorizations.
  This is an evidence-format gap, not a motion or verification gap.
- No new Taichu call was made. The target/route were already verified; the
  Entry run is deterministic. The CAP-07B-02 two-view and CAP-07B-03
  limitations (monocular RGB, system-associated bay identity, single-executor
  simulation) remain.
- This is a simulation-only result, not production safety certification.

## 8. Git

- Branch: `main`.
- HEAD: `2d88614bff8ccef2897b8178bf30a2835166c8b0` (unchanged).
- New untracked source: `src/vln/parking/entry.py`,
  `src/vln/carla/entry_scene.py`, `entry_route.py`, `entry_control.py`,
  `entry_terminal.py`, `scripts/carla_cap07b04_entry.py`, and the three
  `tests/vln/test_entry_*.py` files.
- New untracked evidence: `docs/evidence/vln-carla-cap-07b-04/`, the four
  failed-attempt directories, and this report.
- Modified tracked file: `src/vln/parking/autonomous.py` from the previous
  stage (additive reader only; not changed by this task).
- The pre-existing modified/untracked work was not overwritten, cleaned or
  reverted. No commit and no push were performed.
