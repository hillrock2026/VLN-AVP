# CAP-12-03-07-03-03-03I-03-01 - Bounded Hybrid A* Connector Search

## 1. Verdict

- Entry candidate: `bay_w7_north_strip_approach_entry` (reference [-2.5, -13.025])
- Endpoints searched: **5**
- Search runs (endpoint x mode): **10**
- Search status counts: `{"SEARCH_LIMIT_REACHED": 10}`
- Candidates found: **0**
- Distinct topology signatures: **0**
- Closure attempts / successes: 0 / 0
- 03I-02 analytic regression identical: **True**

The bounded search is scene-driven: it expands the measured grid with the production analytic primitives and accepts a connector only after an exact closure and the unchanged evaluator. The W6 result is reported as-is; a search limit or exhausted lattice is not an infeasibility proof.

## 2. Search configuration

`{"completeness": "bounded resolution search; same-key pruning is an approximation and is not a mathematical infeasibility proof", "footprint_sample_step_m": 0.1, "goal_trigger_distance_m": 3.0, "goal_trigger_heading_deg": 35.0, "heading_resolution_deg": 5.0, "heuristic": "dubins_six_words_min_radius_with_euclidean_fallback", "max_closure_nodes": 8, "max_expansions": 800, "mode": "fail_closed", "primitive_length_m": 0.6, "primitives": [{"radius_factor": 1.0, "turn": "L"}, {"radius_factor": 1.5, "turn": "L"}, {"radius_factor": null, "turn": "S"}, {"radius_factor": 1.5, "turn": "R"}, {"radius_factor": 1.0, "turn": "R"}], "xy_resolution_m": 0.25}`

Blocked evaluations (per mode):
`{"exploratory": {"known": 653, "outside": 52, "unknown": 0}, "fail_closed": {"known": 0, "outside": 0, "unknown": 5542}}`

Budget sensitivity probe (first endpoint):
`{"exploratory": {"blocked_known": 771, "blocked_outside": 322, "blocked_unknown": 0, "expansions": 2400, "nearest_distance_m": 0.573764, "nearest_heading_error_deg": 108.819719, "status": "SEARCH_LIMIT_REACHED"}, "fail_closed": {"blocked_known": 111, "blocked_outside": 0, "blocked_unknown": 3463, "expansions": 2400, "nearest_distance_m": 0.103708, "nearest_heading_error_deg": 154.656342, "status": "SEARCH_LIMIT_REACHED"}}`

## 3. Per-run results

| endpoint | mode | status | expansions | nearest (m) | blocked K/U/O | closure a/s | path (m) | final class |
|---|---|---|---:|---:|---|---:|---:|---|
| staging_s0.420_l+0.000 | fail_closed | SEARCH_LIMIT_REACHED | 800 | 0.949632 | 0/1123/0 | 0/0 | None | - |
| staging_s0.420_l+0.000 | exploratory | SEARCH_LIMIT_REACHED | 800 | 1.671387 | 152/0/8 | 0/0 | None | - |
| staging_s0.420_l+0.150 | fail_closed | SEARCH_LIMIT_REACHED | 800 | 0.948721 | 0/1154/0 | 0/0 | None | - |
| staging_s0.420_l+0.150 | exploratory | SEARCH_LIMIT_REACHED | 800 | 1.700847 | 166/0/34 | 0/0 | None | - |
| staging_s0.420_l-0.150 | fail_closed | SEARCH_LIMIT_REACHED | 800 | 0.973924 | 0/1082/0 | 0/0 | None | - |
| staging_s0.420_l-0.150 | exploratory | SEARCH_LIMIT_REACHED | 800 | 1.654327 | 126/0/0 | 0/0 | None | - |
| staging_s0.580_l+0.150 | fail_closed | SEARCH_LIMIT_REACHED | 800 | 1.108356 | 0/1116/0 | 0/0 | None | - |
| staging_s0.580_l+0.150 | exploratory | SEARCH_LIMIT_REACHED | 800 | 1.591565 | 105/0/10 | 0/0 | None | - |
| staging_s0.580_l-0.150 | fail_closed | SEARCH_LIMIT_REACHED | 800 | 1.090151 | 0/1067/0 | 0/0 | None | - |
| staging_s0.580_l-0.150 | exploratory | SEARCH_LIMIT_REACHED | 800 | 1.616487 | 104/0/0 | 0/0 | None | - |

## 4. Found candidates

- None.

## 5. Integration

`{"analytic_candidate_count": 5, "hybrid_candidate_count": 0, "topology_result_count": 1, "topology_search": true}`

## 6. Automation evidence

The synthetic test suite in `tests/vln/test_kinodynamic_connector_search.py` shows that moving an obstacle gate flips the crossing side, changing the start/goal/obstacle changes the path, UNKNOWN is allowed only in exploratory mode and never becomes CLEAR, and the exact closure and evaluator gates reject blocked suffixes.

## 7. Boundaries

Offline only: no CARLA connection, vehicle motion, capture, Taichu call, Agent-Kernel session or motion authorization. Search success is not kinematic executability and not a parking success.
