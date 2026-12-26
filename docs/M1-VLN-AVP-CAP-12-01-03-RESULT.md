# M1-VLN-AVP-CAP-12-01-03 — Execute Selected Entry-Feasible Approach Endpoint

Status: **PARTIAL (endpoint execution itself PASS; downstream target verification
blocked Alignment/Entry).**

The selected endpoint is now the real `parking.move` target and the real CARLA
vehicle reaches it. On w7/S4 the approach passed its own endpoint gate with
`0.0446 m / 1.234°` and an Entry demand of `40.121°`. The session then stopped at
the existing **target verification** stage because the model reported bay03 as
occupied in one close view; Alignment and Entry were not entered. This is an
upstream cognition/evidence failure, not an endpoint-execution failure.

No commit, push, reset, clean or stash was performed. `Agent-Kernel/` and
`pyproject.toml` were not modified.

---

## 1. Files changed

| File | Change | Reason |
|---|---|---|
| `src/vln/carla/approach_endpoint_execution.py` | **new** (500 lines) | load selected endpoint; build heading-aligned terminal route; local terminal pose errors/verdict; explicit failure codes |
| `src/vln/carla/route_control.py` | modified (+51/−?) | `SegmentMonitor` gains optional `goal_heading_rad` / `heading_tolerance_rad` / `yaw_rad`; legacy callers unchanged |
| `scripts/carla_vln_navigate.py` | modified | load endpoint plan, endpoint goal spec, terminal route suffix, exact `parking.move` target, terminal arrival, terminal failure stop |
| `scripts/carla_cap08c02_live_parking.py` | modified | pass endpoint plan path; compare selected/commanded/actual; map terminal failure codes |
| `tests/vln/test_approach_endpoint_execution.py` | **new** (293 lines, 11 tests) | prove the endpoint data path, heading gate, unreachable/no-fallback, loader |

Pre-existing uncommitted changes in the navigation and session scripts were
preserved. No Kernel, Runtime Host or sibling clone change was needed.

---

## 2. Endpoint data path (actual, not metadata-only)

```
plan_approach_endpoint(...)                    # CAP-12-01-02 evaluator
  -> approach/approach_endpoint_plan.json      # selected.endpoint x/y/yaw
  -> carla_vln_navigate --approach-endpoint-plan <file>
     load_approach_endpoint_plan(...)          # yaw is mandatory; position-only refused
     plan_approach_terminal(route_points, ...) # route suffix: ... -> lead_in -> endpoint
     GoalSpec(node_id=park_entry, x/y/yaw=endpoint, 0.10 m / 1.5°)
     AgentIntent(parking.move, target={x,y,heading}=endpoint)
  -> Kernel authorization -> bridge single-use permit (target must match)
  -> registered parking.move invoker -> _drive_segment with the same route suffix
  -> real CARLA stop -> evaluate_goal(endpoint) -> session post-approach gate
```

The graph node `park_entry` remains only the route/identity node
(`target_node_id`), not the commanded pose. The commanded pose is the full
endpoint pose. The same `plan_approach_terminal` is called in
`_execute_segment_via_kernel` (precheck/intent) and in `_drive_segment`
(Kernel-invoked execution), so the authorized target and the followed route
cannot diverge.

Terminal route for the w7/S4 endpoint:

```
w7 (-4.2,-11.7) -> w8 (-3.9,-14.0) -> lead_in (-4.0,-15.69) -> endpoint (-4.0,-17.19)
final segment bearing = -90.000° (exactly the selected endpoint yaw)
```

The 1.5 m final straight makes the existing Pure Pursuit controller converge in
yaw; the local launch throttle `PARKING_LAUNCH_THROTTLE=0.40` is reused so the
stopped charger can start moving under the terminal speed cap.

---

## 3. Terminal arrival

The legacy approach arrival used `ARRIVAL_RADIUS_M = 0.75` around `park_entry`
and ignored heading. For the endpoint segment only:

* `SegmentMonitor` position stop radius: `0.05 m` (`0.5 ×` the local 0.10 m
  position tolerance);
* heading gate: `1.5°` against the selected endpoint yaw;
* `GoalSpec`: `0.10 m` position, `1.5°` heading;
* acceptance uses the real CARLA `final_state` after braking;
* the local speed cap is `0.50 m/s` with a `1.5 m / 0.15 m/s` goal slowdown.

`NO_FEASIBLE_ENDPOINT`, `ENDPOINT_UNREACHABLE`, `ROUTE_PLANNING_FAILED`,
`TERMINAL_POSE_NOT_REACHED`, `TERMINAL_HEADING_NOT_REACHED` and
`TERMINAL_ENTRY_FEASIBILITY_FAILED` are distinct result fields. A terminal
failure breaks the approach round loop immediately; it does not fall back to
`park_entry` and does not continue to another model round.

Kernel authorization is unchanged: one validated `AgentIntent` per segment,
one single-use bridge permit, target equality checked by both the bridge and
`_validate_kernel_correlation`, and the registered `parking.move` invoker
remains the only execution path.

---

## 4. Tests

```bash
python3 -m pytest tests/vln/test_approach_endpoint_execution.py -q      # 11 passed
python3 -m pytest tests/vln/test_approach_endpoint_execution.py \
                 tests/vln/test_approach_feasibility.py \
                 tests/vln/test_carla_route_control.py -q              # 51 passed
python3 -m pytest tests/vln -q                                          # 1879 passed, 13 skipped, 2 failed
```

The two failures are the pre-existing `images/` count assertions (12 files vs
4) in `test_image_input.py` and `test_server_client.py`; they are unrelated.

The new tests prove:

* selected endpoint x/y/yaw becomes the terminal target pose and the route ends
  at that pose with the exact final bearing;
* `parking.move`-bound terminal target is the selected endpoint, not
  `park_entry`;
* a position-only plan (no yaw) is refused;
* no-feasible plan is refused, not replaced by `park_entry`;
* off-route and out-of-area endpoints are `ENDPOINT_UNREACHABLE`;
* `SegmentMonitor` does not accept position-only arrival when a heading is
  configured, while the legacy monitor behavior is unchanged;
* terminal position vs heading failures are classified separately.

---

## 5. Real CARLA w7/S4

Evidence root: `docs/evidence/vln-avp-cap-12-01-03/S4_w7_endpoint_execution_r3/`.
Scenario and spawn are identical to CAP-12-01-02 / CAP-10A-01 S4.

### 5.1 Pre-approach plan

```
selected endpoint: staging_s0.550_l+0.000
pose:              (-4.000, -17.190, -90.000°)
predicted Entry:   40.121° required, 4.879° margin
```

### 5.2 Actual Approach execution

```
commanded goal_spec:  x=-4.0, y=-17.19, heading=-1.570796 rad (-90°),
                      distance_tolerance=0.10 m, heading_tolerance=1.5°
AgentIntent:          parking.move target {x:-4.0, y:-17.19, heading:-1.570796}
Kernel:               authorization + single-use permit; intent target = output target
Kernel execution:     completed, one segment
moved:                5.450 m
final real pose:      (-3.985, -17.148, -91.234°), speed 0.0
terminal errors:      position 0.0446 m, heading -1.234°
terminal verdict:     reached
approach status:      PASS, task_status=goal_reached
target approach verdict: ok
```

This is materially different from CAP-12-01-02 on the same scenario, where the
command was `park_entry` and the vehicle stopped at
`(-3.882, -17.181, -89.089°)` with lateral `0.118 m` (Entry `56.887°`).

### 5.3 Post-approach gate

`approach/approach_endpoint_verification.json`:

```
selected pose:        (-4.0, -17.19, -90°)
actual pose:          (-3.985, -17.148, -91.234°)
position error:       0.0446 m   (tolerance 0.10)
heading error:        -1.234°    (tolerance 1.5)
lateral / longitudinal: 0.015 m / -0.042 m
terminal_pose_reached: true
```

`approach/approach_endpoint_check.json`:

```
alignment prediction: ALREADY_ALIGNED (lateral 0.015 m, heading -1.234°,
                      longitudinal 0.042 m)
entry start pose:     (-3.985, -17.148, -91.234°)
entry required steer: 40.121° (limit 45°, margin +4.879°)
entry route length:   8.1238 m
obstacle clearance:   0.858 m (guard 0.20)
terminal footprint:   inside bay; painted-boundary clearance 0.15 m
entry audit:          ok
```

The real endpoint is Entry-feasible. Alignment is predicted not to move
(`ALREADY_ALIGNED`).

### 5.4 Downstream result

The session then ran the existing **target verification** stage. It failed:

```
stage: REJECTED
reasons: target_occupied:attempt02_02_view_d
view_d model text: "A: 占用 ..."  (bay03 reported occupied)
other view_c request failed (request_ok=false)
```

The historical CAP-10A-01 S4 verification passed on its first attempt with both
`view_a` and `view_b` reporting vacant. In this run `view_a` was vacant,
`view_b` and `view_c` returned failed requests, and `view_d` reported occupied;
the two-agreeing-view rule therefore rejected. The scene/binding evidence says
bay03 is vacant, so this is a model/evidence inconsistency in the existing
verification gate (with failed model requests), not an endpoint-geometry
result. Per the task scope, occupancy evidence was not redesigned. Consequences:

* Alignment was **not** entered (the session order is approach → verification →
  alignment);
* Entry was **not** entered;
* Pose Refinement, FinalParkingVerifier and ParkingCompletionGate were not
  reached;
* session outcome: `SAFE_STOP`, clean `DESTROYED` session, no post-approach
  motion beyond the endpoint stop.

### 5.5 Preserved unsuccessful attempts

| Run | Failure | Cause / fix |
|---|---|---|
| `S4_w7_endpoint_execution` | `ValueError: path_origin_s must be within the path` | endpoint route is shorter than the graph route; path-origin precheck rays now filtered to the terminal route length |
| `S4_w7_endpoint_execution_r2` | `TERMINAL_POSE_NOT_REACHED`, moved 0.0 m | terminal speed cap 0.30 gave 0.225 throttle, below the charger launch threshold; reused `PARKING_LAUNCH_THROTTLE=0.40` and raised the local cap |
| `S4_w7_endpoint_execution_r3` | target verification `target_occupied` | upstream model occupancy false positive; outside this task's scope |

---

## 6. Completion classification

**PARTIAL**, with the endpoint-execution scope itself passing:

* ✅ endpoint is the real `parking.move` target (x/y/yaw, not metadata only);
* ✅ real CARLA vehicle reached the terminal position and heading;
* ✅ post-approach gate passed with the real final state;
* ✅ Entry route/steering/clearance audit on the real endpoint passed;
* ✅ Kernel authorization and session lifecycle remained the only motion path;
* ❌ Alignment/Entry were not executed because the existing target verification
  stage rejected the model's occupancy evidence;
* ❌ no FinalParkingVerifier / ParkingCompletionGate result for this run.

No claim of `PARKING_COMPLETED` is made.

---

## 7. Remaining gaps

1. **Target verification false positive.** The model reported bay03 occupied in
   one close view while binding and another view reported vacant. This is an
   upstream cognition/evidence issue; the task explicitly excludes redesigning
   occupancy evidence.
2. **Alignment was not actually executed.** The post-gate predicts
   `ALREADY_ALIGNED`; this is a prediction, not a real Alignment run.
3. **Terminal accuracy.** The stop was `0.0446 m` from the endpoint and
   `1.234°` off yaw, inside the local `0.10 m / 1.5°` tolerances. The Entry
   geometry is insensitive to the small longitudinal offset, but tighter
   terminal accuracy would give more margin.
4. **Single run.** No repeated runs or other scenarios were used. Do not
   generalize this to production safety.

Next practical step: make target verification accept the repeated close-range
vacant evidence (outside this task), then rerun the same w7/S4 scenario. The
Approach/Endpoint chain itself no longer needs to be changed for that rerun.
