# M1-VLN-AVP-CAP-12-01-02 — Entry Feasibility-Aware Approach Planning

Status: **implemented, unit-tested, real-CARLA gate validated on w7**.
The reference `cap08c02_reference_w6` run is currently blocked **before Approach**
by the CAP-10B unified occupancy gate; that is documented below and was not
caused by this change.

Repository: `/home/gaosong/workspace/Agentic_Program/VLN-AVP`
Branch: `cap-07b-06-final-parking` at `74036d0`
No commit, push, reset, clean or stash was performed. `Agent-Kernel/` and
`pyproject.toml` were not modified.

---

## 1. Root cause of the historical 56.908° demand

`56.908` is a **geometric front-wheel steering demand**, not an actuator or
steering-wheel angle.

### 1.1 Exact production path

```
vln.carla.entry_scene.bay03_entry_route
  -> builds: actual alignment pose -> park_entry -> build_forward_right_arc(3.56 m)
  -> vln.carla.entry_route.route_geometry_audit
       -> vln.carla.parking_geometry.turn_metrics(points, wheelbase=3.0,
                                                  max_steer_rad=radians(45))
  -> vln.carla.entry_route.validate_entry_route
       -> EntryGeometryError("required_steer_exceeds_limit:56.908")
```

### 1.2 Inputs (CAP-10A-01 S4 / w7)

| Item | Value |
|---|---|
| Vehicle pose (alignment final) | `x=-3.8818 m`, `y=-17.1807 m`, `yaw=-89.0895°` |
| Parking entry node | `park_entry = (-4.0, -17.74) m` |
| First parking-arc chord | `(-4.003388, -17.895285) m` |
| Parking arc | `build_forward_right_arc`, radius `3.56 m`, final `x=-9.5` |
| Terminal | `park_slot = (-9.5, -21.3) m`, heading `π rad` (west) |
| Wheelbase | `3.0 m` (`route_control.WHEELBASE`) |
| Effective steering limit | `45°` (`route_control.MAX_STEER_EFF`) |

### 1.3 Calculation

The three consecutive polyline vertices are:

```
P1 (-3.8818, -17.1807)      connector start
P2 (-4.0000, -17.7400)      park_entry / straight-to-arc junction
P3 (-4.003388, -17.895285)  first 2.5° parking-arc sample
```

* Incoming bearing `P1->P2`: `-101.933°`
* Outgoing bearing `P2->P3`: `-91.250°`
* Turn at `P2`: `10.683°`
* Circumradius of `P1,P2,P3`: `1.955 m`
* `required_steer = atan(wheelbase / radius) = atan(3.0 / 1.955) = 56.908°`

The frame is the planar CARLA world `(x, y)` in metres; angles are
`atan2(dy, dx)` in degrees. The value is the bicycle-model front-wheel angle
demanded by the discrete polyline vertex, compared against the project's
effective 45° limit. It is **not** a measured actuator angle or steering-wheel
angle.

### 1.4 Why Alignment did not prevent it

The S4 stop was only `0.118 m` east of the staging line. With
`AlignmentTolerances(lateral_m=0.15, heading_deg=2.0, longitudinal_m=0.08)`,
`plan_alignment_round` returned `ALREADY_ALIGNED`, so Alignment moved zero
metres and Entry received the kinked pose.

S1/S3 are the counter-example: their stops had `heading_error=3.45°`, so
Alignment ran a reverse + forward correction and converged to `0.004 m` /
`0.012 m` lateral. Entry then passed. The problem is therefore not distance to
the bay; it is whether the handoff pose is inside the **Entry-feasible cone**.

The new evaluator reproduces the historical pose exactly (`56.908°`, unit test)
and the real new w7 run reproduced the same class at `56.887°` (the stop pose
differed by a fraction of a millimetre).

---

## 2. Reused production functions

No duplicate geometry, kinematics or collision code was added.

| Function / constant | Location | Reuse |
|---|---|---|
| `build_forward_right_arc` | `src/vln/carla/parking_control.py` | validated 3.56 m Entry arc |
| `cumulative_lengths` | `src/vln/carla/route_control.py` | route parameterisation |
| `turn_metrics` | `src/vln/carla/parking_geometry.py` | steering/circumradius check |
| `footprint_clearance` / `footprint_polygon_clearance` | `src/vln/carla/parking_geometry.py` | swept-footprint and bay-boundary checks (through the audit) |
| `route_geometry_audit` / `validate_entry_route` | `src/vln/carla/entry_route.py` | existing Entry hard gate |
| `bay03_entry_route` | `src/vln/carla/entry_scene.py` | exact production Entry route |
| `measure_alignment` | `src/vln/parking/alignment.py` | lateral/heading/longitudinal/staging errors |
| `plan_alignment_round` / `AlignmentBudget` | `src/vln/carla/alignment_route.py`, `src/vln/parking/alignment.py` | existing bounded Alignment phases |
| `bay03_alignment_target`, `ALIGNMENT_STANDOFF_M` | `src/vln/carla/alignment_scene.py` | measured staging target/region |
| `WHEELBASE`, `MAX_STEER_EFF` | `src/vln/carla/route_control.py` | 3.0 m / 45° limits |
| `EntryTolerances`, `EntryBudget` | `src/vln/parking/entry.py` | existing Entry thresholds/budget |

---

## 3. Files modified

| File | Change | Reason |
|---|---|---|
| `src/vln/carla/approach_feasibility.py` | **new** (~690 lines) | endpoint generation, Alignment prediction, Entry feasibility, hard constraints, lexicographic ranking, explicit no-feasible result |
| `src/vln/carla/entry_scene.py` | refactor (~30 lines) | split `build_bay03_entry_route` (construct + audit) from the validating `bay03_entry_route`; exact route unchanged (tested by route-hash equality) |
| `tests/vln/test_approach_feasibility.py` | **new** (~370 lines, 15 tests) | focused feasibility coverage |
| `scripts/carla_cap08c02_live_parking.py` | integration (~100 lines) | pre-approach plan, post-approach gate, evidence files, explicit safe-stop |

`scripts/carla_cap08c02_live_parking.py` already contained uncommitted
pre-existing changes before this task; they were preserved.

---

## 4. Implementation

### 4.1 Candidate generation (bounded, not tuned)

The candidate set is the existing Alignment acceptance envelope around the
existing staging reference:

* standoffs: `0.55 ± 0.08 m` → `{0.47, 0.55, 0.63} m` (the declared
  `AlignmentTolerances.longitudinal_m`);
* lateral offsets: `{-0.15, -0.075, 0, +0.075, +0.15} m` (the declared
  `AlignmentTolerances.lateral_m`);
* heading: the existing staging heading (`-π/2`, south).

This yields at most 15 candidates. No new waypoint, curve or acceptance
threshold is invented.

### 4.2 Per-endpoint evaluation

1. **Alignment pose hard checks**: finite pose; inside the declared staging
   region; reference not inside the bay; footprint boundary clearance
   `>= 0.10 m`; obstacle clearance `>= 0.20 m`; within the existing 1.5 m
   approach area; not south of `park_entry`.
2. **Alignment feasibility prediction** (existing planner):
   * if the pose is within the Alignment acceptance envelope →
     `ALREADY_ALIGNED`, Entry starts at the measured pose;
   * if a `REVERSE_ALIGN` or `FORWARD_TO_STAGING` phase is selected → Entry
     starts at the staging reference (closed-loop convergence; supported by
     the S1/S3 measured 0.004/0.012 m residual);
   * if every phase is refused → rejected.
3. **Entry feasibility**: build the exact production Entry route from the
   predicted start pose (`build_bay03_entry_route`) and evaluate the existing
   gate: steering limit, obstacle clearance, Entry corridor, terminal footprint
   inside the bay, terminal painted-boundary clearance.
4. **Hard constraints**: any failure rejects the candidate; rejection reasons
   are retained per candidate.
5. **Ranking** is lexicographic, with no invented weights:
   1. larger Entry steering margin,
   2. larger minimum Entry obstacle clearance,
   3. smaller Alignment lateral+longitudinal correction,
   4. smaller Alignment heading correction,
   5. larger terminal painted-boundary clearance,
   6. shorter Entry route length,
   7. smaller distance from the approach node,
   8. `endpoint_id`.

No feasible candidate returns
`status = no_feasible_endpoint` with all per-candidate reasons; there is no
silent fallback.

### 4.3 Integration point

In `carla_cap08c02_live_parking.py`, inside the existing APPROACH stage:

* **before motion**: build the measured bay-03 target with the production
  obstacle points and call `plan_approach_endpoint`;
  write `approach/approach_endpoint_plan.json`; if no candidate is feasible,
  mark APPROACH `safe_stop` before any Kernel request;
* **after the real Approach stop**: build an endpoint from the measured
  `final_state` and call `evaluate_approach_endpoint`; write
  `approach/approach_endpoint_check.json`; if infeasible, mark APPROACH
  `safe_stop` with the traceable reasons and do **not** call Alignment/Entry.

There is no new Mission Runtime, controller, task lifecycle or state machine.
All motion remains the existing Approach route through the existing
Agent-Kernel authorization chain; the planner itself performs no motion and no
model request. Plan and check evidence are attached to the Approach stage and
the top-level result (`approach_endpoint_plan`, `approach.endpoint_feasibility`).

---

## 5. Tests

Command:

```bash
python3 -m pytest tests/vln/test_approach_feasibility.py -q
```

Result: **15 passed**. Coverage:

1. reference endpoint feasible with the production route (`40.121°`, `4.879°` margin);
2. historical S4 pose rejected with exact `required_steer_exceeds_limit:56.908`;
3. historical S1/S3 poses accepted via the corrective-Alignment prediction;
4. excessive lateral offset rejected (`63.569°`);
5. endpoint outside the Alignment region rejected;
6. endpoint outside the 1.5 m approach area rejected;
7. Entry path collision rejected (`obstacle_clearance_at_s=...`);
8. obstacle-constrained corridor: near obstacle rejected, clear corridor accepted;
9. lateral-only error outside Alignment tolerance refused (no bounded phase);
10. no feasible candidate returns an explicit refusal with per-candidate reasons;
11. ranking prefers steering margin then least Alignment correction;
12. candidate grid is bounded and derived from the declared tolerances;
13. `build_bay03_entry_route` produces the same route hash/audit as
    `bay03_entry_route`;
14. invalid inputs (NaN, wrong target type, empty candidate set, non-positive
    approach radius, non-bay03 target) are rejected.

Full `tests/vln` run: **1868 passed, 13 skipped, 2 failed**. Both failures are
pre-existing and unrelated to this task:

* `tests/vln/test_image_input.py::test_existing_repository_image_summary`
* `tests/vln/test_server_client.py::test_the_four_repository_images_are_all_loadable`

They assert 4 `.png` files in `images/`; the directory currently contains 12.

---

## 6. Real CARLA execution

Evidence root: `docs/evidence/vln-avp-cap-12-01-02/`.

### 6.1 w7 / S4 — baseline vs feasibility-aware

| Item | CAP-10A-01 baseline (stored) | CAP-12-01-02 new run |
|---|---|---|
| Scenario | `S4_w7_short_aisle` | same config |
| Binding | bay03/park_slot | bay03/park_slot (`RECOVERED`) |
| Approach | 5.488 m | 5.488 m, **1 Kernel segment** |
| Approach stop | `(-3.8818, -17.1807, -89.0895°)` | `(-3.882, -17.181, -89.089°)` |
| Alignment | `ALIGNMENT_COMPLETED`, 0 m | **not executed** (gate) |
| Entry | rejected: `required_steer_exceeds_limit:56.908` | **not executed** |
| Outcome | status `FAIL` at ENTRY, 236.833 s | status `SAFE_STOP` at APPROACH, 77.371 s |
| Collisions | 0 | 0 |
| Session close | artifact missing (driver aborted after Entry) | `SAFETY_STOP`, `DESTROYED` |

New-run gate detail (`approach/approach_endpoint_check.json`):

```
alignment status      : ALREADY_ALIGNED (no motion)
lateral / heading     : 0.118 m / 0.911°
entry start pose      : (-3.882, -17.181, -89.089°)
entry route length    : 8.1029 m
entry required steer  : 56.887°   (limit 45°, margin -11.887°)
entry obstacle clear  : 0.858 m   (guard 0.20 m)
terminal footprint    : inside bay, boundary clearance 0.15 m
reasons               : entry:required_steer_exceeds_limit:56.887
```

Pre-approach plan (`approach/approach_endpoint_plan.json`, 15 candidates,
4 feasible) selected the staging reference:

```
staging_s0.550_l+0.000  (-4.0, -17.19), yaw -90°
entry required steer 40.121° (margin 4.879°)
```

The real stop missed that endpoint by `0.118 m` laterally. The gate converted
the historical post-Alignment Entry rejection into an Approach-boundary safe
stop, before Alignment or Entry motion.

### 6.2 w7 / same point, -90° initial orientation — additional scenario

Config: `configs/cap12_w7_yaw90_scenario.json` (same w7 spawn `(-4.2, -11.7)`,
`yaw=-90°`).

* binding: bay03/park_slot (`RECOVERED`);
* approach: 5.498 m, 1 Kernel segment, 0 collisions;
* stop: `(-4.072, -17.198, -88.489°)`, lateral `-0.072 m`, heading `1.511°`;
* Alignment prediction: `ALREADY_ALIGNED` (1.511° `< 2°`);
* Entry demand: **52.698°** > 45° (margin -7.698°);
* outcome: `SAFE_STOP` at APPROACH, 265.319 s; no Alignment/Entry motion.

This variant moved the residual to the west side of the narrow cone and still
did not enter it; the gate refused safely. It confirms the limitation in §7:
the current Approach execution does not control the final lateral residual.

### 6.3 w6 / S1 reference — blocked upstream

`docs/evidence/vln-avp-cap-12-01-02/S1_w6_feasibility/`

* target binding: **FAILED**, `unified occupancy evidence did not bind
  bay03/park_slot`;
* recovery assessment: `SAFE_STOP / IDENTITY_UNKNOWN`, **0 accepted** of 8
  evidence items; every view was excluded as partially occluded;
* no vehicle motion, no Approach, no Alignment/Entry.

This is the CAP-10B unified-occupancy gate, and the same failure exists in
`docs/evidence/vln-avp-cap-11a/run_01/result.json` (pre-change). It is not
caused by this task.

### 6.4 w4 / S3 — also blocked upstream

`docs/evidence/vln-avp-cap-12-01-02/S3_w4_feasibility/`

* target binding: **FAILED**, `unified occupancy evidence refused
  bay03/park_slot`; recovery assessment `REFUSED_OCCUPIED /
  OCCUPIED_CONFIRMED`;
* no motion.

### 6.5 Feasible-endpoint evidence

A new end-to-end run of a feasible endpoint under the new gate requires a
successful current binding. w6/w4 are blocked by the CAP-10B gate and w7 binds
but lands outside the cone (both real variants above). The feasible branch is
therefore evidenced by:

* the historical CAP-10A-01 S1 (`w6`) and S3 (`w4`) runs, which reached
  `PARKING_COMPLETED` through Alignment, Entry, refinement, FinalParkingVerifier
  and CompletionGate from stops at lateral `0.099/0.107 m` and heading
  `3.45°`; and
* the new unit tests (`s1_w6`, `s3_w4`) showing those exact poses are accepted
  by the evaluator as `CORRECTIVE_PHASE` with Entry demand `40.121°`.

This is not a substitute for a new end-to-end run; it is the available honest
evidence under the current upstream binding gate.

---

## 7. Remaining limitations

1. **The planner selects and gates; it does not re-drive.** The real Approach
   stop is produced by the existing navigation/Kernel execution (arrival
   radius and route graph). The selected endpoint is the planned handoff pose
   and the acceptance criterion; it does not rewrite the aisle route or the
   final stop. Consequently a stop that misses the selected endpoint by
   ~0.1 m is rejected rather than corrected.
2. **The Entry-feasible lateral cone is narrow.** With the existing straight
   connector at the 0.55 m standoff, the production gate admits roughly
   `x ∈ [-4.05, -3.93]` (about 0.12 m wide) at fixed heading. The Alignment
   lateral tolerance (`0.15 m`) is wider, so `ALREADY_ALIGNED` does not imply
   Entry feasibility. This is the geometric root cause, not a tuning artefact.
3. **Alignment prediction is a deterministic model.** When a corrective phase
   is selected, the evaluator predicts convergence to the staging reference
   (supported by S1/S3: 0.004/0.012 m). It does not model CARLA tracking error.
   Entry remains the final authority: it re-builds the route from the real
   alignment pose and refuses if the real pose is infeasible.
4. **The `cap08c02_reference_w6` end-to-end path is currently blocked** by the
   CAP-10B occupancy evidence gate, independently of this change.
5. **No production safety certification** is claimed. The results are
   single-executor CARLA experiments.

A small follow-up that would close the gap without a second controller:
couple the Alignment lateral acceptance (or a bounded final Approach lateral
correction) to the Entry-feasible interval, or add a validated approach
endpoint node on the staging line so the last segment targets the feasible pose
directly. Neither was implemented here because it changes existing stage
semantics beyond Approach planning.

---

## 8. Git diff summary

```
 M scripts/carla_cap08c02_live_parking.py     (integration; file had pre-existing changes)
 M src/vln/carla/entry_scene.py              (+31/-9 region: build/validate split)
?? src/vln/carla/approach_feasibility.py      (new, 692 lines)
?? tests/vln/test_approach_feasibility.py     (new, 373 lines, 15 tests)
?? configs/cap12_w7_yaw90_scenario.json        (new extra-scenario config)
?? docs/evidence/vln-avp-cap-12-01-02/        (new real-run evidence)
?? docs/M1-VLN-AVP-CAP-12-01-02-RESULT.md     (this report)
```

No changes to `Agent-Kernel/`, `pyproject.toml`, or existing acceptance
thresholds. No commit, push, reset or clean was performed.
