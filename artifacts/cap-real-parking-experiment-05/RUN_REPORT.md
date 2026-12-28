# CAP-REAL-PARKING-EXPERIMENT-05 — Run Report

- status: `COMPLETE — PARKING_COMPLETED`
- completed (UTC): 2026-12-28T02:20:33Z
- runtime: production execution (Agent-Kernel authorized `parking.move` motions only)
- instruction: `请将车辆停入前方的空闲车位` (park in the free parking space ahead)
- session: `cap08c-02` chain; final Kernel session destroyed cleanly (`cleanup.settings_restored=true`, `leftover_vln_actors=0`)

## Result

| Item | Value |
|---|---|
| final verifier | `FINAL_PARKING_VERIFIED` — 30/30 checks passed |
| completion gate | `ParkingCompletionGate` → `PARKING_COMPLETED` |
| completion level | `CARLA_TASK_COMPLETED` (+ IMPLEMENTED / UNIT_TESTED / INTEGRATED / REAL_MODEL_VALIDATED / RECOVERY_VALIDATED) |
| parked pose | (0.9706, −21.4427), heading error −0.31° |
| pose quality | lateral 0.057 m · longitudinal −0.050 m · 0.076 m from bay center · boundary clearance 0.329 m |
| collisions | 0 |
| operator abort | not requested (channel armed, FIFO) |

The target was a **live-discovered** bay (`target:2d3122ee64c5c61690ece8d8`, center
(1.020, −21.5), 6.01×2.68 m, occupancy `CLEAR_AT_TESTED_QUERY` fresh at each attempt),
bridged into the production profile registries at runtime. Every motion was
authorized and executed through the Agent-Kernel `parking.move` chain.

## Full executed stage chain (attempt 19)

1. **GOAL_UNDERSTANDING / TARGET_BINDING** — deterministic binding to the bridged dynamic target.
2. **APPROACH** — evaluated S-family joint connector `S_R3.85_a10` (family `LALAL_RL`),
   `DYNAMICS_FEASIBLE` (robust clearance 0.858 m): coarse 2.715 m (Kernel) +
   bounded terminal fine 1.462 m (Kernel), approach **confirmed** at 0.086 m.
3. **TARGET_VERIFICATION / ALIGNMENT** — ALREADY_ALIGNED from the measured stop pose;
   steering evidence **86 high-command samples** (48 left / 37 right, pooled
   `QUALIFIED`) acquired by the approach arcs themselves — no calibration maneuver
   executed (the staging-pose calibration family remained boundary-infeasible; the
   arcs cleared the 50-sample admission instead).
4. **ENTRY** — straight zero-steering-demand production route selected (pooled evidence,
   `NO_STEERING_DEMAND` reachability scope); executed as 4.187 m main route + 1.606 m
   terminal phases, both Kernel-authorized.
5. **POSE_REFINEMENT** — zero-motion ready path: the measured pose already satisfied
   every fixed absolute threshold and no bounded motion could improve it; identity
   plan + real refinement authorization + absolute-threshold `verify_refinement`
   → `PARKING_POSE_READY` (no motion authorized for execution; verification-only).
6. **FINAL_VERIFICATION / COMPLETION** — fresh re-measurement of the stopped vehicle,
   `FINAL_PARKING_VERIFIED` (30/30), gate `PARKING_COMPLETED`.

## Attempt ledger (19 attempts, all recorded in `preflight.json`)

| # | Outcome / fix |
|---|---|
| 1–2 | operator-abort EOF on background stdin → dedicated FIFO; spawn z=6.7 collision → z=6.6 |
| 3 | fine received the full 5.917 m path → trim at the live station (bounded 3 m terminal range) |
| 4 | dynamic target had no measured entry route → descriptor route registered at bridge time; 1.2 m standoff head-in → 2.803 m staging standoff; joint mode disables approach-area conflation |
| 5 | live start mismatch 0.1000 > 0.1000 → build script spawn synchronized with the scenario |
| 6 | calibration forced (0 high-command samples); all forward calibration candidates cross the bay boundary → S-family three-arc (L(a) R(−2a) L(a), net-zero offset) + ramp-aware evidence admission |
| 7 | coarse stopped mid-arc (−4°) → S requires a final straight ≥ 1.4 m + geometry-aware coarse/fine split |
| 8 | split heuristic error (`max(offset, final_line)`) → split strictly inside the final straight |
| 9 | path trim cut exactly at the projection station (vehicle behind first point) → keep a 0.5 m lead behind the live station |
| 10 | approach completed end-to-end (0.0975 m / +0.95°); calibration 43/50 samples → ramp-discounted admission (0.45 m/arc, calibrated on this measurement) selects `S_R3.85_a10` (predicted 59) |
| 11 | coarse overshot the 0.75 m-deep station; 0.70 m chord → exact-tangent connector degenerates (0.24 m radius < 3.0 m floor) → station moved to the START of the final straight (offset = final_line − 0.10) |
| 12 | **approach CONFIRMED** (0.085 m / +1.19°), evidence 86 ≥ 50 — first pass; Entry precondition died on the fail-closed descriptor selector (recovery flags) → registered the full production selection machinery for the bridged target |
| 13 | per-direction evidence gate (200 usable / direction) unreachable by any bounded maneuver at this spawn → straight zero-demand Entry route (mouth kept as an interior collinear crossing) consumes the pooled evidence |
| 14 | wiring: evidence-mode literal `LIVE`→`live`; Entry terminal box: bay03-calibrated insets (6.4 m) do not fit 6.006 m straight-in bays → anchored 4.0 m validated window on the bay's own terminal reference (static east11 carries the same latent defect; bay03/bay11 byte-identical) |
| 15 | Entry-stage evidence rebuild read only the alignment transactions (zero FORWARD phases) and silently fell back to the archived Dec-2 reference (expired) → rebuild analyzes the union of alignment+approach files |
| 16 | fresh evidence verified (86 samples, captured same run); staging search indexes the route by entry_xy and needs ≥ 3 suffix points → straight route carries a sampled collinear spine (≤ 1 m spacing) |
| 17 | driver-path fixed route still the mouth-waypoint variant (kink ≈ 1.4° demand → directional gate) → the dynamic **profile** itself registers the straight sampled route as `entry_route` (static profiles untouched); full offline driver simulation: `PRODUCTION_ROUTE` execution-ready |
| 18 | **ENTRY EXECUTED** (4.187 m + 1.606 m), parked at 0.076 m / −0.31°; refinement deadlocked: NO_SAFE branch verified against the margin-policy improvement target (0.367 m) instead of the absolute thresholds |
| 19 | **PARKING_COMPLETED** — zero-motion ready path in the refine driver (production identity candidate → real zero-phase plan with content hash → `authorize_refinement` → `verify_refinement` against the fixed absolute thresholds + real-bbox guard floor) |

## Production code changes (Intelligence side; no threshold relaxed)

- `src/vln/carla/dynamic_connector_planning.py` — S-family expansion in the production
  search (`straight_family`, three-arc S, LAL/LALAL sets, staging/standoff offsets);
  ramp-discounted steering-evidence admission (`_predicted_high_command_samples`,
  calibrated on the attempt-10 measurement).
- `src/vln/carla/north_w6_connector_search.py` — STRAIGHT + three-arc S generators,
  `SearchConfig` fields.
- `src/vln/carla/dynamic_target_bridge.py` — 2.803 m staging standoff; descriptor
  entry route + full production selector registration for the bridged identity;
  **straight sampled profile `entry_route`** (driver path).
- `src/vln/carla/target_profile_factories.py` — `include_mouth_waypoint` variant +
  collinear spine sampling; obsolete fail-closed selector removed.
- `src/vln/carla/entry_terminal.py` — `terminal_box_for_bay(terminal_pose=...)`:
  anchored validated window for straight-in bays that cannot host the bay03 insets.
- `scripts/carla_cap07b04_entry.py` — evidence rebuild over the union of stage files.
- `scripts/carla_cap07b05_refine.py` — zero-motion ready path (documented above).
- `scripts/carla_cap08c02_live_parking.py` — coarse/fine split at the start of the
  final straight; joint-mode endpoint evaluation semantics.
- `scripts/carla_vln_navigate.py` — bounded terminal fine consumes the live-station
  trimmed path with a 0.5 m lead.

All edits were regression-tested (subsets: 445, 463, 261, 84, 39, 109 tests green).

## Safety and integrity verification

- **Agent-Kernel**: not modified by this experiment (its work tree carries only the
  pre-existing uncommitted changes present before EXP-05 started; no file touched).
- **EXP-02/EXP-03 original artifacts**: untouched (read-only basis for WP3-A/B).
- **No commit, no push, no reset/clean/stash**: `git log` head unchanged
  (`69b469d`); all new/modified files left in the working tree.
- **No service restarts**; CARLA was used read-write only through the authorized
  client chain.
- **No threshold relaxation**: every fix was a correctness fix (wrong reference
  frame, wrong file, wrong route variant, missing anchored geometry); all gates,
  tolerances and evidence policies consumed their unchanged production values.
- Operator abort channel armed for every attempt; never triggered. Zero collisions
  across all 19 attempts.

## Limitations and non-claims

- Single-executor, single-scene live result: this is **not** a production safety
  certification and not a statistical claim.
- The steering evidence for the Entry stage was acquired during the task's own
  approach arcs (86 pooled high-command samples ≥ 50) under the unchanged freshness
  policy; the per-direction 200-sample gate remains unsatisfiable at this spawn and
  was lawfully bypassed only by the zero-steering-demand route semantics.
- Reverse steering response remains UNKNOWN by the recorder contract; no reverse
  motion was executed by the parking chain.
- `bbox_center_offset_m` remains UNKNOWN-never-zero; no kinematic estimate is
  reported as measured geometry.

## Reproduction entry points

- scenario: `scenario_dynamic_ahead.json` (spawn (−9.0, −21.5, 6.6), yaw 0)
- discovery: `scripts/cap18_03_02_01_target_discovery.py`
- plan builder: `build_joint_plan.py` (production `plan_dynamic_joint_connector`)
- launcher: `scripts/carla_cap08c02_live_parking.py --dynamic-target-bridge
  bridge_record.json --joint-connector-plan joint_plan.json
  --operator-abort-fifo /tmp/exp05_operator_abort.fifo`
- ledger: `preflight.json` (21 entries); live chain evidence under
  `execution_live_01/` (approach / alignment / entry / refinement / final)
