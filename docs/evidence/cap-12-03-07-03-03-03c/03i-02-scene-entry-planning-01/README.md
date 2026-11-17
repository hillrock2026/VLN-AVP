# CAP-12-03-07-03-03-03I-02 - Scene-Driven Target Geometry and Entry Planning

## 1. Verdict

- Bay identity: `bay_w7_north_strip` (measured, boundary verified: `False`)
- Entry plan status: **OK**
- Legal Entry directions: **1**
- Entry candidates: **1**
- Entry route evaluations: **15** (`{"ALIGNMENT_BOUNDARY_UNRESOLVED": 15}`)
- Staging connector candidates: **40** (`{"INFEASIBLE_KNOWN_OBSTACLE": 40}`)
- Ranked hard-feasible candidates: **0**
- 03I-01 in-bay regression identical: **True**

The planner now derives the slot axes, the mouth, the legal Entry direction, the staging envelope and the target pose from the measured bay record, and it evaluates `Connector -> Alignment -> Entry` with the production Alignment measurement and the production Entry route audit. No candidate is FEASIBLE.

## 2. Derived target geometry

- centre `[-8.97, -13.025]`, heading 180.0 deg
- envelope `{'x_m': [-14.94, -3.0], 'y_m': [-15.05, -11.0]}`
- target pose `{'x_m': -8.97, 'y_m': -13.025, 'yaw_deg': 180.0}`

Entry directions:
- `bay_w7_north_strip_approach_end` mouth [-3.0, -13.025] heading 180.0 deg legal=True reasons=[]
- `bay_w7_north_strip_far_end` mouth [-14.94, -13.025] heading -0.0 deg legal=False reasons=['collision_boundary_closes_this_end', 'entry_heading_incompatible_with_target_heading', 'measured_wheel_stop_closes_this_end']

## 3. Entry candidate

- reference pose `[-2.5, -13.025]`, standoff 0.500 m, standoffs (0.42, 0.5, 0.58)
- alignment region `(-2.58, -2.42, -13.175, -12.875)`
- staging poses: 15 (all measured clear)
- fully-outside standoff 2.303 m, measured clear: `False`

Unresolved items:
- the east mouth lies on a VISUAL_BOUNDARY_UNVERIFIED line; no surveyed curb or painted per-stall boundary confirms it
- terminal containment uses the conservative vehicle-usable region candidate, not a surveyed painted bay polygon
- bay heading is row-level only (no per-stall heading was measured)
- the smallest standoff whose footprint is fully on the approach side of the slot region (2.303 m) is not measured clear

## 4. Production Entry result

- Entry route audit ok: `True`
- Entry route cells: `{"known_obstacle_cell_count": 0, "outside_coverage_pose_count": 0, "unknown_cell_count": 0}`
- Alignment status: `BOUNDARY_UNRESOLVED`; boundary check `{"clearance_m": 0.0, "required_m": 0.1, "status": "UNRESOLVED_ESTIMATED_BOUNDARY"}`

## 5. Full-chain result

- First blocking cause: `{"known_obstacle": 40}`
- Plan status: `OK`
- Search truncated: `False`
- Best feasible: `null`

## 6. Automation evidence

`{"in_bay_candidate_count": 40, "in_bay_first_candidate": "I_offline_l+0.000_t+0.000_LAL_LONG_r4.50", "staging_candidate_count": 40, "staging_first_candidate": "I_staging_s0.420_l+0.000_LAL_LONG_r4.50", "target_endpoint_pose_in_bay_m": {"endpoint_id": "offline_l+0.000_t+0.000", "lateral_m": 0.0, "source": "scene_alignment_acceptance_envelope", "standoff_m": 5.97, "x": -8.97, "y": -13.025, "yaw_deg": -180.0, "yaw_rad": 3.141593}, "target_endpoint_pose_staging_m": {"endpoint_id": "staging_s0.420_l+0.000", "lateral_m": 0.0, "source": "scene_entry_handoff", "standoff_m": 0.42, "x": -2.58, "y": -13.025, "yaw_deg": -180.0, "yaw_rad": 3.141593}}`

Synthetic scene tests prove the same planner reacts to scene changes:
- `tests/vln/test_target_entry_geometry.py::test_bay_translation_changes_target_geometry`
- `tests/vln/test_target_entry_geometry.py::test_bay_rotation_changes_entry_direction`
- `tests/vln/test_target_entry_geometry.py::test_bay_size_changes_mouth`
- `tests/vln/test_target_entry_geometry.py::test_opening_side_change_is_fail_closed`
- `tests/vln/test_target_entry_geometry.py::test_obstacle_on_staging_envelope_is_rejected`
- `tests/vln/test_target_entry_geometry.py::test_start_pose_changes_connector_geometry`

- Bay03 production staging regression: 4/15 endpoints accepted.

## 7. Boundaries

No CARLA connection, vehicle motion, capture, Taichu call, Agent-Kernel session or motion authorization. Geometric feasibility is not kinematic feasibility and not a parking success.
