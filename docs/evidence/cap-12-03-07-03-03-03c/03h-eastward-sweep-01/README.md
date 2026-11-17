# CAP-12-03-07-03-03-03H - W6 Eastward Sweep Topology

## 1. Verdict

- Candidates generated: **24**
- Classification counts: `{"INFEASIBLE_KNOWN_OBSTACLE": 24}`
- Fully CLEAR candidates: **0**
- Kinematic readiness: **NOT_READY_FOR_I**

The eastward lead works as intended for the F obstacle: every generated candidate clears the three F cells. It fails one step later, because the same shift moves the loop-bottom footprint into the measured C02 obstacle cluster and the UNKNOWN band. The eastward shift window is empty.

## 2. Inputs

- F merged grid: `docs/evidence/cap-12-03-07-03-03-03c/03f-targeted-capture-01/merged_evidence`
- Grid: origin (-15.6, -21.4), 0.2 m, 104 x 80, 8320 cells
- Fixed start, target bay, pre-entry endpoint, footprint, tolerances, forward-only and clearance rules are in `input_manifest.json` (`fixed_task_fingerprint`).
- Fixed pre-entry endpoint: `offline_l-0.080_t-0.150` at (-8.89, -12.875), heading 180 deg; the target bay identity and heading are unchanged from the 03G reference.
- The three F-stage objects (StaticMeshActor_989/1927/104) are **not** in the 27 CAP-12-03-07-03-03-01 known-obstacle polygons, so the F merged cell status is the only evidence for them; the evaluator's obstacle-polygon clearance (0.528 m) does not cover them.

## 3. Algorithm

Each candidate is `Left(theta) + straight + Right(theta)` (an eastward arc lead that returns to the start heading) followed by the existing `LALAL_RL` sweep solved analytically to the fixed pre-entry endpoint. Family A reuses the 03G reference sweep parameters; Family B delays the first arc; Family C changes the sweep connection radius. Generation is deterministic and bounded at 40 candidates.

Evaluation uses the unchanged 03B full-footprint evaluator and the 03E per-cell provenance recorder on the F merged grid, with 0.10 m pose sampling. UNKNOWN, KNOWN_OBSTACLE and OUTSIDE_GRID cells are never treated as clear.

## 4. Results

- Reference 03G connector on F evidence: `INFEASIBLE_WITHIN_SEARCHED_FAMILY`, 7 known-obstacle poses, 104 UNKNOWN poses.
- Shift scan: the three F cells first disappear at delta = 0.14 m; the first non-F (C02) KNOWN cell appears at delta = 0.04 m; window empty: `True` (width -0.1 m).
- Minimum UNKNOWN cell count over the whole shift scan: 97 (zero-UNKNOWN shift: None).
- Loop-bottom clear strip: widest 1.2 m, required 5.406 m.
- North-side sweep alternative: 0 of 96 closed-form constructions valid.
- Candidates that clear all three F cells: 24 / 24; candidates that then intersect the C02 KNOWN cluster: 24 / 24.

### Closest candidate

`H_A_lead5_d0.00_rl3.00_d1-35_r14.50_r23.00_s0.00_offline_l-0.080_t-0.150` - sweep shifted 0.339095 m east, 5 KNOWN cells, 99 UNKNOWN cells, 0 outside poses. Blocking reasons: `['INFEASIBLE_KNOWN_OBSTACLE', 'UNKNOWN']`. The known cells are all C02 cells (x81..x83); the three F cells are clear.

## 5. Kinematic Admission

**NOT_READY_FOR_I** - no candidate passed H2, so no candidate may enter stage I. The blocking reasons are recorded per candidate in `candidate_results.json`.

## 6. Minimal Capture Region (proposal only, not executed)

- 114 UNKNOWN cells, x [-6.6, 0.8], y [-20.0, -17.4].
- This is **not** the recommended next step: the binding blocker is a KNOWN obstacle (the C02 cluster), so converting these UNKNOWN cells cannot by itself make any generated candidate feasible. It is recorded only so the remaining undetermined area of the sweep is not hidden.

## 7. Real Execution Boundary

No CARLA connection, no vehicle motion, no CARLA capture, no Taichu call, no Agent-Kernel session and no motion authorization occurred. This is an offline geometric search and is not a vehicle-executability or parking-success claim.
