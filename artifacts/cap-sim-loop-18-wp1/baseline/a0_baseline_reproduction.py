"""CAP-SIM-LOOP-18-WP1 A0: reproduce the recorded dyn-edd75145 baseline.

Runs the REAL production solvers/evaluator over the recorded scene inputs:

1. ``solve_lal(start, staging, 3.10, "short")`` — does the recorded
   LAL_R3.10 geometry reproduce exactly (arc/line lengths, arc end pose)?
2. ``evaluate_candidate`` with the production ``SearchConfig`` — what does the
   production evaluator now classify, and with which hard failure?
3. ``run_search`` with the production default ``SearchConfig`` restricted to
   the recorded endpoint — rejection histogram under the fixed 40.5 deg gate.

Output: baseline/a0_baseline_reproduction.json (+ stdout summary).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from search_harness import (  # noqa: E402
    ENDPOINT_ID,
    HARNESS_PROVENANCE,
    STAGING,
    START,
    build_inputs,
    load_recorded_cells,
    recorded_plan,
)

from vln.carla.north_w6_connector_search import (  # noqa: E402
    COMMANDABLE_STEER_LIMIT_DEG,
    PathCandidate,
    Pose2D,
    SearchConfig,
    evaluate_candidate,
    run_search,
    solve_lal,
)


def main() -> int:
    plan = recorded_plan()
    recorded = plan["search_provenance"]
    inputs = build_inputs()

    start = Pose2D(*START)
    target = Pose2D(*STAGING)

    report: dict = {
        "experiment": "CAP-SIM-LOOP-18-WP1-A0-baseline-reproduction",
        "harness_provenance": HARNESS_PROVENANCE,
        "production_functions": [
            "vln.carla.north_w6_connector_search.solve_lal",
            "vln.carla.north_w6_connector_search.evaluate_candidate",
            "vln.carla.north_w6_connector_search.run_search",
        ],
        "commandable_steer_limit_deg": COMMANDABLE_STEER_LIMIT_DEG,
        "recorded": {
            "candidate_id": plan["candidate_id"],
            "endpoint_id": plan["endpoint_id"],
            "search_candidate_id": recorded["search_candidate_id"],
            "path_length_m": recorded["path_length_m"],
            "max_required_steer_deg": recorded["max_required_steer_deg"],
            "classification_then": recorded["classification"],
            "min_boundary_clearance_m": recorded["min_boundary_clearance_m"],
            "min_known_clearance_m": recorded["min_known_clearance_m"],
            "pose_count": len(plan["poses"]),
        },
    }

    # --- 1. solver reproduction -------------------------------------------
    candidate, reason = solve_lal(start, target, 3.10, turn_mode="short")
    repro: dict = {"solve_reason": reason}
    if candidate is not None:
        arc = candidate.primitives[0]
        line = candidate.primitives[1]
        repro.update(
            {
                "arc_length_m": arc.length_m,
                "arc_radius_m": arc.radius_m,
                "arc_delta_psi_deg": math.degrees(arc.delta_psi_rad),
                "arc_end": arc.end.to_metadata(),
                "line_length_m": line.length_m,
                "path_length_m": candidate.path_length_m,
                "matches_recorded_arc_length": abs(
                    arc.length_m - recorded["primitives"][0]["length_m"]
                )
                < 1e-6,
                "matches_recorded_line_length": abs(
                    line.length_m - recorded["primitives"][1]["length_m"]
                )
                < 1e-6,
                "matches_recorded_total_length": abs(
                    candidate.path_length_m - recorded["path_length_m"]
                )
                < 1e-6,
            }
        )
        # Rebuild the exact production candidate identity used by run_search.
        production_candidate = PathCandidate(
            candidate_id=f"LAL_R3.10_{ENDPOINT_ID}",
            family="LAL",
            endpoint_id=ENDPOINT_ID,
            target=target,
            primitives=candidate.primitives,
        )
        evaluation = evaluate_candidate(
            inputs, production_candidate, SearchConfig(), store_poses=True
        )
        report["evaluation_under_fixed_gate"] = evaluation.to_metadata(
            include_poses=False
        )
        report["evaluation_pose_count"] = evaluation.sample_count
        report["evaluation_steering"] = {
            "max_required_steer_deg": evaluation.max_required_steer_deg,
            "commandable_limit_deg": COMMANDABLE_STEER_LIMIT_DEG,
            "margin_deg": evaluation.steering_margin_deg,
            "old_45deg_gate_would_pass": (
                evaluation.max_required_steer_deg <= 45.0 + 1e-9
            ),
        }
    report["solver_reproduction"] = repro

    # --- 2. full production search over the recorded endpoint -------------
    config = SearchConfig(
        lal_radii_m=(3.00, 3.05, 3.10, 3.15, 3.20),
        lal_turn_modes=("short", "long"),
    )
    result = run_search(inputs, config)
    summary = result.to_summary()
    per_candidate = []
    for evaluation in result.candidates:
        per_candidate.append(
            {
                "candidate_id": evaluation.candidate.candidate_id,
                "classification": evaluation.classification,
                "hard_failures": list(evaluation.hard_failures),
                "max_required_steer_deg": round(
                    evaluation.max_required_steer_deg, 4
                ),
            }
        )
    report["run_search"] = {
        "config": config.to_metadata(),
        "summary": summary,
        "candidates": per_candidate,
    }

    out = HERE / "a0_baseline_reproduction.json"
    out.write_text(json.dumps(report, indent=1), encoding="utf-8")

    print("== A0 baseline reproduction ==")
    print("solver reproduced:", repro.get("matches_recorded_total_length"))
    print(
        "arc/line lengths:",
        repro.get("arc_length_m"),
        repro.get("line_length_m"),
    )
    fixed = report.get("evaluation_under_fixed_gate", {})
    print("classification (fixed 40.5 gate):", fixed.get("classification"))
    print("hard failures:", fixed.get("hard_failures"))
    print("steering:", report.get("evaluation_steering"))
    print("run_search classification:", summary["classification"])
    print("rejections:", summary["generation_rejection_counts"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
