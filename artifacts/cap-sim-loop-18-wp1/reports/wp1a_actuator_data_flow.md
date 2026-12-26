# WP1-A — Production actuator constraint data flow

`Vehicle Physics → W6 Parameters → Planner Curvature → Required Steering →
Normalized Command → Clamp → CARLA Control`

| Stage | Production location | Actual value |
|---|---|---|
| CARLA vehicle physics | recorded `docs/evidence/cap-sim-loop-11-wp1-01/vehicle_configuration.json` (`vln.carla.steering_telemetry`, `WheelPhysicsControl` read via `actor.get_physics_control`) | ego `vehicle.dodge.charger`; front wheels `max_steer_angle = 70.0 deg`, `affected_by_steering=True` (wheels 0/1); rear wheels 0 deg / False; speed-dependent `steering_curve`. Production never calls `set_physics_control` (repo-wide grep: no writes). |
| Model kinematic limit | `src/vln/carla/route_control.py:59` `MAX_STEER_EFF = radians(45)` | 45 deg is a **planning/control model constant calibrated in 01B** — NOT a CARLA physics parameter and NOT a measured wheel angle (`steering_response_analysis.py:24` states this explicitly). CARLA physics would allow 70 deg. |
| Command clamp | `route_control.py:65` `STEER_COMMAND_LIMIT = 0.9`; applied in `pure_pursuit_command` (`route_control.py:522/529`), `parking_control.py:339-343/423-429`, `entry_control.py:108-154`, `reposition_safety.py:893` | every production command law clamps its normalized steer to ±0.9 |
| Wheelbase | `route_control.py:58` `WHEELBASE = 3.0` | planning-model parameter; the same constant feeds the searcher (`W6Inputs.wheelbase_m`) and every controller — one source, no divergence found |
| Searcher steering gate (pre-WP1) | `north_w6_connector_search.py` `evaluate_candidate`: `steer > degrees(w6.max_steer_rad)` with `w6.max_steer_rad = MAX_STEER_EFF` (all production construction sites: `scene_derived_planning.py:395`, `scene_route_discovery.py:539`, `joint_parking.py:498/1025`) | **45 deg** — the searcher did NOT enforce the 40.5 deg commandable limit |
| Searcher steering gate (WP1 fix) | same function, `steering_cap_deg = min(degrees(w6.max_steer_rad), COMMANDABLE_STEER_LIMIT_DEG)` where `COMMANDABLE_STEER_LIMIT_DEG = degrees(MAX_STEER_EFF) * STEER_COMMAND_LIMIT` | **40.5 deg** (only tightens; a scene limit below 40.5 still rules) |
| Curvature→steer mapping | `Primitive.required_steer_deg`: `atan(wheelbase * |κ|)` | identical bicycle-model mapping in the controllers (`parking_control.py:339`, `entry_control.py:108`, `pure_pursuit_command` via `atan2(2L·sin α, lookahead)`) — planner and controller agree |
| Normalized command | `steer = atan(L·κ)/MAX_STEER_EFF` clamped ±0.9 | linear in the model; CARLA multiplies the normalized command by each wheel's `max_steer_angle` (70 deg) times the speed curve — see boundary note |

## A. What 45 deg really is

A model constant (`MAX_STEER_EFF`), front-wheel bicycle model, symmetric
left/right (single value, no per-wheel split in the model). The CARLA physics
record for the spawned ego has 70 deg per front wheel, so the model is
**conservative relative to the simulator's steering capability**. No
per-wheel asymmetry exists in the model; CARLA has per-wheel values but both
front wheels record 70 deg.

## B. What 0.900 really is

A software saturation guard on the normalized command, applied by every
production command law (`pure_pursuit_command`, parking/entry feedforward).
Before the clamp the command is `atan(L·κ)/45 deg` (a physical-model wheel
angle normalized by the model limit). After the clamp CARLA receives a
normalized `VehicleControl.steer` ∈ [-0.9, 0.9]. Under the model's own
normalization the saturated command corresponds to 40.5 deg of model wheel
angle. **This is a software control-model constraint, not a physically
verified wheel-angle limit**: CARLA's linear mapping multiplies the command
by the wheel's 70 deg `max_steer_angle`, and the steering curve scales it
further with speed. Verifying the physical response would require live
vehicle motion, which this task is forbidden to perform.

## C. What the 3.0 m wheelbase really is

A planning-model parameter shared by searcher and controllers (single
constant). It is consistent with the full-size sedan class of the spawned
`vehicle.dodge.charger`; no separate CARLA wheelbase is read by production
(the physics record exposes wheel positions, not a wheelbase field). Planner
and controller use the same value, so no divergence is possible.

## D. Mapping consistency

`δ = atan(L·κ)` is used identically on both sides (planner feasibility and
controller feedforward). No steering nonlinearity, no Ackermann correction and
no per-wheel model exist in the production software path; the only
nonlinearity is inside the CARLA physics engine, outside the software model's
claim. `min_legal_radius_m = 3.0/tan(45 deg) = 3.0 m` (model limit); the
commandable minimum radius is `3.0/tan(40.5 deg) = 3.512455 m`.

## Conclusion of WP1-A

The production searcher did **not** enforce 40.5 deg (it enforced the 45 deg
model limit), while some other production modules already did
(`reposition_maneuvers.py:2171`, `reverse_staging_evaluation.py:85`,
`bidirectional_staging_discovery.py:186`, `entry_maneuvers.py:550`). Minimal
fix implemented in `evaluate_candidate` (only tightens; no threshold widened;
default search grids untouched). Regression:
`tests/vln/test_cap18_wp1_actuator_feasibility.py`.
