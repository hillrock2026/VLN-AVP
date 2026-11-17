# CAP-12-03-07-03-03-03I-01 - Scene-Driven Approach/Endpoint Planning

## 1. Verdict

- Scene: `north_strip_w6` (mode `in_bay_alignment`)
- Derived legal endpoints: **15** (production-equivalent: `True`)
- Endpoints searched with connectors: **5**
- Candidates generated/evaluated: **40** (`{"INFEASIBLE_KNOWN_OBSTACLE": 40}`)
- FEASIBLE: **0**

The planner now derives endpoints from the scene and searches each one with a bounded analytic family set. For the north-strip scene the derivation reproduces the 15 production acceptance poses exactly, because the scene has no Entry/Alignment geometry to derive a staging pose from. No candidate is FEASIBLE.

## 2. What the planner reuses

- endpoint grid: production `AlignmentTolerances` acceptance envelope (identical to `build_w6_endpoints`)
- connectors: existing analytic `solve_lal`, `solve_lal_lal` and the six-word Dubins solver
- acceptance: unchanged 03B `evaluate_candidate` full-footprint evaluator on the F merged grid, 0.10 m sampling
- downstream: production Alignment tolerance rules; the production bay03 Alignment/Entry audit for staging scenes

## 3. Results

- Classification counts: `{"INFEASIBLE_KNOWN_OBSTACLE": 40}`
- First blocking cause: `{"known_obstacle": 40}`
- Best fully-measured candidate: `I_offline_l-0.080_t-0.150_LALAL_RL_d1-35.0_r14.50_r23.00_s0.00` - INFEASIBLE_KNOWN_OBSTACLE, 3 KNOWN cells `['x43_y13', 'x43_y14', 'x44_y12']`, 102 UNKNOWN cells, 0 outside poses, path 26.0 m
- Fewest KNOWN cells overall: `I_offline_l-0.080_t+0.150_DUBINS_RLR_r4.50` - 1 KNOWN cell(s) `['x100_y38']`, 530 UNKNOWN cells, 67 outside poses
- 03H evaluator cross-check identical: `true`
- Generation failures: `{"offline_l+0.000_t+0.000": {"DUBINS:no_dubins_solution": 2, "LAL_SHORT:negative_leading_straight": 1}, "offline_l+0.080_t+0.150": {"DUBINS:no_dubins_solution": 2, "LAL_SHORT:negative_leading_straight": 1}, "offline_l+0.080_t-0.150": {"DUBINS:no_dubins_solution": 2, "LAL_SHORT:negative_leading_straight": 1}, "offline_l-0.080_t+0.150": {"DUBINS:no_dubins_solution": 2, "LAL_SHORT:negative_leading_straight": 1}, "offline_l-0.080_t-0.150": {"DUBINS:no_dubins_solution": 2, "LAL_SHORT:negative_leading_straight": 1}}`

## 4. Comparison with 03G / 03H

`{"candidates": 40, "classification_counts": {"INFEASIBLE_KNOWN_OBSTACLE": 40}, "connector_kinds": ["DUBINS", "LAL", "LALAL"], "endpoints_derived": 15, "endpoints_searched": 5, "families_per_endpoint": 11, "feasible": 0}`

Expanded:
- endpoint coverage: 03G used two fixed endpoints (its reference and its neighbourhood families) and 03H used one; this run searches the acceptance-envelope corners plus the centre (5 endpoints) and reports all 15.
- per-endpoint topology: long-way LAL at 1.5x/2x the legal minimum radius and six Dubins words at 1.5x the minimum radius were not evaluated per endpoint before (03B used 3.00-3.20 m, 03E used 3.0 m per endpoint).
- the endpoint envelope is derived from the measured bay centre, heading and production AlignmentTolerances, so a different bay or tolerance set yields different endpoints.
- staging-entry scenes reuse the production bay03 Alignment/Entry audit; the same endpoint derivation is exercised against the real Entry route.

Not expanded:
- no new physically legal approach direction exists for the north-strip scene: vln.carla.target_slot_usability states it has no per-stall Entry/Alignment geometry, so the only legal pre-entry poses are the in-bay acceptance envelope.
- the endpoint envelope is +/-0.08 m longitudinal and +/-0.15 m lateral, which cannot move the long-arc loop far enough to clear both the F cells and the C02 cluster.

## 5. Production downstream demonstration (bay03)

The same endpoint derivation was run for the production bay03 staging target: 15 endpoints, 4 accepted by the production Alignment/Entry audit. This proves the endpoint layer is not W6-specific; the connector stage for bay03 stays PENDING because no occupancy grid is part of this task.

## 6. Kinematic / execution boundary

No kinematic validation, no CARLA connection, no vehicle motion, no capture, no Taichu call, no Agent-Kernel session and no motion authorization. Connector geometry is not vehicle executability.

## 7. Binding blocker for this scene

The best fully-measured candidate is the 03G long-arc loop and it still intersects the three F-stage cells (x43/y13, x43/y14, x44/y12). Every eastward shift of that loop trades them for the known C02 cluster; the long-way and Dubins families either leave the measured grid or hit the east x=4.4 obstacle. UNKNOWN evidence remains on every candidate, so none can be promoted to FEASIBLE.
