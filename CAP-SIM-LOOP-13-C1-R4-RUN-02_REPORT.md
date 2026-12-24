# CAP-SIM-LOOP-13-C1-R4-RUN-02 Implementation Report

Date: 2026-12-22
Branch: `cap-learn-04-trajectory-to-skill`
HEAD: `62864eb7efc9ca3eb457d41a0916817017bab1f5`
Agent-Kernel: not modified. No commit, push, reset, clean, stash or file overwrite.
No CARLA/Taichu/Kernel process was started, stopped, restarted or called for motion.
All runtime validation below was offline against fake sessions and RUN-01 artifacts.

## 1. Modified / added files

Modified:
- `src/vln/carla/reposition_safety.py` (untracked module in this worktree)
- `scripts/carla_parking_nav.py`
- `src/vln/carla/steering_experiment_runtime.py`
- `scripts/carla_cap07b03_align.py`
- `src/vln/carla/steering_response_analysis.py`
- `src/vln/carla/entry_reachability.py`

Added:
- `tests/vln/test_cap_sim_loop_13_c1_r4_run02_ground_probe.py` (14 tests)
- `tests/vln/test_cap_sim_loop_13_c1_r4_run02_phase_b_accounting.py` (4 tests)
- `artifacts/cap-sim-loop-13-c1-r4-run-02/preparation/calibration_start_pose_request.json` (preparation input only)

## 2. Phase A — confirmed root cause and fix

### 2.1 Call chain
`SteeringExperimentRuntime.observe()` returns the active calibration step.
`_drive_alignment_phase()` overrides `VehicleControl.steer` with the step steer
and calls `reposition_safety.check_reposition_dynamic_safety()` every tick.
That builds `SafetyProbePlan` and runs corridor/radial rays plus 3 vertical
ground probes. A ground hit `> MAX_GROUND_Z=5.95` produced
`ground_too_high` -> BLOCKED -> SAFE_STOP.

### 2.2 Root cause geometry (RUN-01, step 141)
- pose: x=-3.9915, y=-15.3356, z=5.7906, yaw=-1.536121 rad (-88.0132 deg), speed=0.121 m/s
- action: steer=-0.8, forward, planned step max_distance=0.225 m (cal_s3 had
  already travelled 0.1501 m; remaining=0.0749 m)
- legacy plan predicted `ground_02` at arc distance **5.303 m** with
  **73.58 deg** heading rotation, position (-6.8146, -19.3967), and the
  vertical ray returned 6.80 m. Legacy probe mode still reproduces
  `ground_too_high:ground_02` in the offline replay.
- The bug was not a threshold: curvature from the full step steer was
  extrapolated over `half_length + front_margin + 2.5 m` (5.303 m), far beyond
  the actual action reachable area (~0.28 m). Velocity/clearance/collision data
  showed the vehicle never approached that structure (min footprint clearance
  1.716 m, 0 collisions, stop verified).

### 2.3 Minimal fix
1. `StepDecision` now exposes `step_max_distance_m` and
   `step_remaining_distance_m` (`steering_experiment_runtime.py`).
   The calibration alignment loop passes the live remaining step distance as
   `action_distance_m` to `check_reposition_dynamic_safety()`.
2. `build_safety_probe_plan()` accepts `action_distance_m` and optional
   `stopping_extension_m`. When `action_distance_m` is given:
   - `stopping_extension_m` defaults to the kinematic stopping extension
     `v^2/(2*1.0) + v*0.05 + 0.04` (1.0 m/s^2 decel, 0.05 s reaction,
     0.04 m margin; at 0.121 m/s = 0.05337 m, matching the existing
     `CALIBRATION_STOP_EXTENSION_M = 0.05` corridor).
   - `action_reachable_distance_m = action_distance_m + stopping_extension_m`.
   - Ground-probe lookahead offsets are proportionally scaled into the
     reachable horizon (`max_effective_offset == min(reachable, 2.5 m)`),
     always 3 distinct probes, never hardcoded to 0.225 m.
   - Curvature is integrated only over the actual motion offset; vehicle body
     lead and lookahead are not curved by full steering. For straight motion
     the result matches the previous geometry; for long actions with
     reachable >= 2.5 m, nominal offsets (0.5, 1.5, 2.5) are retained.
   - Without `action_distance_m`, the historical `route_preview` mode is
     byte-for-byte preserved (used by the restaging route-level driver).
3. RUN-01 pose replay with fixed action-aware plan:
   - 0.225 m action: reachable=0.27837 m, ground probes at 2.859/2.970/3.081 m
     predicted distance (vs 3.303/4.303/5.303 legacy), all within
     `half_length+front_margin+reachable`.
   - 0.0749 m remaining: even narrower (~2.83–2.93 m).
   - With a fake world returning 6.8 only at the old `ground_02` spot and
     5.801 elsewhere: legacy mode -> BLOCKED `ground_too_high`; fixed mode ->
     CLEAR. The old fault is unreachable and no longer triggers.

### 2.4 Ground vs non-ground structure evidence
- `Session.floor_hit()` added in `carla_parking_nav.py`, retaining the CARLA
  `LabelledPoint` label; `cast_ray` on CARLA 0.10 has only location+label
  (no actor id, no normal; both are logged as null with source note in code).
- `reposition_safety` classifies labels: ground-like
  (ground/roads/sidewalks/terrain/roadlines) -> `GROUND_CONFIRMED`;
  known non-ground objects (poles, guardrail, walls, buildings, fences,
  vehicles, pedestrians, vegetation, traffic signs/lights, etc.) ->
  `NON_GROUND_STRUCTURE`; missing/unrecognised -> `UNKNOWN_LABEL`.
- `evaluate_dynamic_safety()`:
  - GROUND_CONFIRMED/legacy floor height still uses unchanged
    `MAX_GROUND_Z=5.95` -> real ground height anomaly still BLOCKED
    `ground_too_high`.
  - NON_GROUND_STRUCTURE -> SAFETY_UNKNOWN `ground_hit_non_ground_structure`
    (top height is NOT interpreted as floor height; never CLEAR).
  - UNKNOWN_LABEL -> SAFETY_UNKNOWN `ground_evidence_unknown`.
  - NO_HIT/missing observation/error -> BLOCKED `ground_missing` /
    UNKNOWN `ground_observation_missing` / ERROR as before.
  - Legacy `floor_at`-only sessions remain supported; missing observation,
    stale/future timestamps and invalid inputs stay fail-closed.
  - 0.20 m obstacle clearance, stop-distance rule, 75 rays + 3 ground probes,
    footprint sweep and fail-closed statuses are unchanged.
- Diagnostics added to result metadata (`ground_probe_diagnostics` and raw
  `ground_observations`): probe_id, ray_origin, ray_endpoint, hit_position,
  hit_actor_id, hit_actor_type, hit_normal, hit_z, capture_timestamp(+UTC),
  vehicle_pose, predicted_pose, predicted_distance,
  action_reachable_distance, stopping_extension, hit_is_ground,
  ground_evidence_status, hit_label, floor_z, probe status/error.
  Per-tick alignment summaries also carry action distance, stopping extension,
  reachable distance, effective offsets and probe diagnostics. No decision
  depends on diagnostic-only fields.

### 2.5 Offline tests run
- `tests/vln/test_cap_sim_loop_13_c1_r4_run02_ground_probe.py`: 14 passed.
  Covers RUN-01 evidence replay (legacy BLOCKED vs fixed CLEAR), dynamic
  scaling (0.05/0.225/0.5/1.0/5.0 m), ground label clear, real ground anomaly
  blocked, guardrail/pole/wall/car tops (5.85 and 6.8 m) unknown not floor,
  unknown/missing labels fail-closed, missing probe/error/observation-missing,
  footprint/stop-distance/stopping-extension blocking, longer actions,
  reverse probes, StepDecision remaining distance, alignment driver integration,
  unchanged thresholds, invalid action fail-closed.
- `tests/vln/test_cap_sim_loop_13_c1_r4_run02_phase_b_accounting.py`: 4 passed.
- Existing targeted regression runs (all passed):
  - 376 passed: dynamic safety 31/32/35/38, alignment recovery 08,
    steering telemetry A02, experiment integration A03B, telemetry fail-closed
    cap16-03-06-01/03-02A, steering calibration 42 (plus new ground probe file).
  - 329 passed: production paired telemetry, calibration 42, directional
    evidence, joint terminal planning, geometry-complete planning, WP4A
    forward evidence/continuity/reposition/recovery, A02/A03B, cap16 telemetry.
  - 96 passed: steering response A03A, entry reachability, evidence freshness,
    phase telemetry, both new run-02 test files.

## 3. Phase B — calibration recovery audit and fix

Audit findings:
- Thresholds unchanged: pooled/per-direction usable >= 200, high-command >= 50,
  support envelope >= 20 deg, max age 1800 s, min independent maneuvers = 2,
  CALIBRATION max total 1.8 m, 8 steps x 0.225 m x 1.875 s x 0.12 m/s.
- LEFT/RIGHT entries are already computed separately from actual yaw motion;
  command sign is diagnostic only; reverse left/right stay UNKNOWN.
- Fix 1 (partial maneuver): `steering_response_analysis.analyze_transactions`
  now records observed/incomplete experiment step ids from the transaction
  record sequence + vehicle stop reason (`experiment_complete` and no safety
  stop -> complete; otherwise last observed step is partial). Each sample's
  `experiment.step_completion` is COMPLETE/PARTIAL; provenance keeps stop
  reason. `directional_evidence_from_samples()` keeps partial samples in the
  usable/ratio population (data preserved) but excludes partial maneuver IDs
  from `independent_maneuvers` and records them in `partial_maneuver_ids` /
  `complete_maneuver_ids` (all observed ids still in `maneuver_ids`).
- Fix 2 (freshness): directional freshness now checks every usable sample's
  timestamp: any missing or old timestamp makes freshness false (EXPIRED),
  preventing an old subset hiding behind one new sample. `oldest_age_s` and
  `timestamp_missing_count` are reported.
- Real RUN-01 offline recomputation:
  - step_completion: cal_s0/s1/s2 COMPLETE (38 each), cal_s3 PARTIAL (27).
  - forward_left: usable 67, independent complete maneuvers 2 (cal_s0, cal_s2).
  - forward_right: usable 57 (cal_s3 samples preserved), independent complete
    maneuvers **1** (cal_s1 only), partial `[request:cal_s3]`, reason
    `directional_independent_maneuvers_insufficient:1<2`.
  - pooled: usable 133, independent complete 3 (cal_s0/s1/s2), partial cal_s3.
  - All remain INSUFFICIENT; pooled support 14.086 < 20; right -0.9 unobserved.
  - RUN-01 historical artifacts untouched; historical evidence already
    expired by TTL and never merged.

## 4. New real calibration run plan (prepared, NOT executed)

Prepared request input:
`artifacts/cap-sim-loop-13-c1-r4-run-02/preparation/calibration_start_pose_request.json`
(request_id `cap-sim-loop-13-c1-r4-run-02-cal`, target pose -4.05, -14.5, -90 deg;
parser-validated offline; it is input only, not evidence or authorization).

Proposed authorized invocation (run only after explicit user authorization and
with CARLA + Taichu 8100 + signer-capable kernel_host already healthy; do not
restart services from this task):

```bash
PY=/home/gaosong/workspace/.venv-carla010/bin/python
KH=/home/gaosong/workspace/Agentic_Program/cap18-03-08-43-r3a-build/kernel_host
OUT=artifacts/cap-sim-loop-13-c1-r4-run-02/run-$(date -u +%Y%m%dT%H%M%SZ)
mkdir -p "$OUT" && mkfifo "$OUT/operator_abort.fifo"
# keep a writer open on the FIFO (operator ABORT/STOP/CANCEL), e.g. from another terminal
"$PY" scripts/carla_cap08c02_live_parking.py \
  --host 127.0.0.1 --port 2000 \
  --kernel-host "$KH" \
  --run-mode production_execution \
  --scenario-config configs/cap15_05_06_01a_w7_bay03_intent_consistent.json \
  --instruction '请将车辆停入前方靠近出口的空闲车位' \
  --session-id cap-sim-loop-13-c1-r4-run-02 \
  --output-dir "$OUT" \
  --operator-abort-fifo "$OUT/operator_abort.fifo" \
  --calibration-start-pose-request artifacts/cap-sim-loop-13-c1-r4-run-02/preparation/calibration_start_pose_request.json \
  --stop-after-calibration --post-calibration-reobservation
```

Preconditions / fresh state required:
- new Session id and new output/evidence directory; no RUN-01 binding/alignment
  reference/evidence reused; fresh CARLA scene + occupancy observation at each
  stage and post-staging re-observation; staging only through existing
  reposition planner/executor with Kernel permits; operator abort FIFO live.
- fixed Ground Probe path active (diagnostics recorded); original safety
  checks/thresholds active.
- expected schedule: 8 steps, 0.225 m each, 1.875 s, 0.12 m/s, max |steer| 0.9.
- risk/known limitation (not lowered): one full 8-step run yields at most
  ~300 records (~150 left / ~150 right, fewer after phase exclusions), below
  the per-direction 200-sample policy; pooled may qualify but forward_left/
  forward_right directional entries will likely remain INSUFFICIENT unless more
  fresh maneuvers/runs are authorized. RUN-01 post-stop joint planning also
  rejected ENTRY with geometric preview obstacle clearance <0.2 m for all
  candidates (`PRODUCTION_ROUTE 0.151`, etc.) and directional evidence unknown.
  The next real parking run must re-observe/re-plan from a fresh pose and
  resolve those feasibility blockers; thresholds are not relaxed.

## 5. Phase C readiness (no code rewrite)

Existing production path is already present:
- `scripts/carla_cap08c02_live_parking.py`: natural language -> Goal
  Understanding -> live binding (images + Taichu) -> Approach (Taichu +
  Kernel) -> target verification -> Alignment/calibration -> Entry ->
  Refinement -> Final verification -> completion gate, one Session.
- `scripts/cap130102_graph_parking.py --live-planning --live-pipeline
  --run-mode production_execution --forward-steering-evidence-run <run>`:
  requirement extraction/composition -> SkillGraph validation -> live pipeline
  driver (`vln.skills.live_pipeline` / `live_driver`) with production stages.
- RUN-01 before calibration stop completed GOAL_UNDERSTANDING, TARGET_BINDING,
  APPROACH, TARGET_VERIFICATION using the natural-language instruction.
After authorized Phase B calibration run, next functional step is a fresh
live-scene/fresh-evidence joint plan; do not enter Entry from stale references.
Full parking still requires resolving the currently observed Entry geometric
and directional evidence failures; report the earliest blocking node honestly.

## 6. GLM-5.3 independent review checklist

1. Ground Probe call chain in `reposition_safety.py`,
   `carla_parking_nav.py::Session.floor_hit`, and
   `carla_cap07b03_align.py` calibration dynamic check.
2. RUN-01 replay: legacy 5.303 m / 73.58 deg BLOCKED vs action-aware probes
   within reachable horizon CLEAR; verify step-remaining wiring.
3. Normal ground CLEAR, real ground anomaly (6.8 m, label Ground) BLOCKED
   `ground_too_high`, MAX_GROUND_Z still 5.95, clearance 0.20 unchanged.
4. Non-ground labels (GuardRail/Poles/Walls/Car) at 5.85/6.8 m -> UNKNOWN,
   top not read as floor; missing/unknown label UNKNOWN; missing/error
   observations fail-closed.
5. Footprint/stop-distance/stopping-extension constraints still block.
6. `action_distance_m` is dynamic (not hardcoded); long-action nominal offsets
   preserved; legacy route preview unchanged when not provided.
7. Diagnostics contain all requested fields and no decision changes.
8. Partial maneuver accounting: RUN-01 cal_s3 samples retained, excluded from
   complete independent maneuver count; mixed timestamps fail freshness;
   thresholds unchanged.
9. Agent-Kernel entirely untouched; historical artifacts preserved.
