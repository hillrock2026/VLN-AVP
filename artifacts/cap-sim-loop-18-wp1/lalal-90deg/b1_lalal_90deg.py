"""CAP-SIM-LOOP-18-WP1 B1: LALAL composite-curvature +90 deg study.

Can two constant-curvature arcs with actuator-legal radii (>= 3.5125 m,
steer <= 40.5 deg) express the south->east +90 deg connector?

Production math (see solve_lal_lal): the last arc ends on the target heading,
so with theta_m the heading between the arcs:

* LL (delta1>0, delta2>0, sum +90): arc-only southward sink is
  R2 + sin(delta1)(R1-R2) >= min(R1,R2) > 3.1 m -> impossible in a corridor
  whose perpendicular depth is exactly 3.1 m.
* RL (delta1<0, delta2>0, sum +90): sink = R2 - cos(theta_m)(R1+R2),
  cos(theta_m) in (-1,0) -> sink > R2 -> impossible.
* LR (delta1>90, delta2<0, sum +90): sink = R2 - cos(theta_m)(R1+R2),
  cos(theta_m) in (0,1) -> a window of theta_m keeps the sink under 3.1 m
  while d1/m/f >= 0. This is the over-swing S family.
* RR (sum -270, wraps to +90): giant loops, kept as boundary probes.

This script grids the LR family (plus LL/RL/RR boundary probes) through the
REAL production solve_lal_lal/evaluate_candidate/run_search with an
EXPERIMENT-ONLY SearchConfig. Production defaults are untouched.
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
)

from vln.carla.north_w6_connector_search import (  # noqa: E402
    COMMANDABLE_STEER_LIMIT_DEG,
    PathCandidate,
    Pose2D,
    SearchConfig,
    evaluate_candidate,
    run_search,
    solve_lal_lal,
)

RADII = (3.5125, 3.52, 3.60, 3.80, 4.00, 4.50, 6.00)
LEADING = (0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 2.5)
#: LR over-swing S family: delta1 in (90,180), delta2 = 90 - delta1.
LR_ANGLE_SETS = tuple(
    ("LALAL_LR", float(delta1), 90.0 - float(delta1))
    for delta1 in (100.0, 105.0, 110.0, 115.0, 120.0, 125.0, 130.0, 135.0)
)
#: Boundary probes proving the other families cannot express this connector.
BOUNDARY_PROBES = (
    ("LALAL_LL", 45.0, 45.0),
    ("LALAL_LL", 60.0, 30.0),
    ("LALAL_LL", 30.0, 60.0),
    ("LALAL_RL", -30.0, 120.0),
    ("LALAL_RL", -60.0, 150.0),
    ("LALAL_RR", -135.0, -135.0),
    ("LALAL_RR", -100.0, -170.0),
)


def main() -> int:
    inputs = build_inputs()
    start = Pose2D(*START)
    target = Pose2D(*STAGING)

    rows = []
    angle_sets = LR_ANGLE_SETS + BOUNDARY_PROBES
    for family, d1_deg, d2_deg in angle_sets:
        for radius1 in RADII:
            for radius2 in RADII:
                for leading in LEADING:
                    candidate, reason = solve_lal_lal(
                        start,
                        target,
                        leading_straight_m=leading,
                        radius1_m=radius1,
                        delta1_rad=math.radians(d1_deg),
                        radius2_m=radius2,
                        delta2_rad=math.radians(d2_deg),
                        family=family,
                    )
                    if candidate is None:
                        rows.append(
                            {
                                "family": family,
                                "delta1_deg": d1_deg,
                                "delta2_deg": d2_deg,
                                "radius1_m": radius1,
                                "radius2_m": radius2,
                                "leading_m": leading,
                                "solve_reason": reason,
                            }
                        )
                        continue
                    production_candidate = PathCandidate(
                        candidate_id=(
                            f"{family}_R{radius1:.4f}_{radius2:.4f}"
                            f"_d{leading:.2f}_a{d1_deg:+.1f}_{d2_deg:+.1f}"
                            f"_{ENDPOINT_ID}"
                        ),
                        family=family,
                        endpoint_id=ENDPOINT_ID,
                        target=target,
                        primitives=candidate.primitives,
                    )
                    evaluation = evaluate_candidate(
                        inputs, production_candidate, SearchConfig()
                    )
                    rows.append(
                        {
                            "family": family,
                            "delta1_deg": d1_deg,
                            "delta2_deg": d2_deg,
                            "radius1_m": radius1,
                            "radius2_m": radius2,
                            "leading_m": leading,
                            "solve_reason": None,
                            "path_length_m": round(
                                production_candidate.path_length_m, 6
                            ),
                            "classification": evaluation.classification,
                            "hard_failures": list(evaluation.hard_failures),
                            "unknown_reasons": list(
                                evaluation.unknown_reasons
                            )[:4],
                            "max_required_steer_deg": round(
                                evaluation.max_required_steer_deg, 4
                            ),
                            "min_arc_radius_m": evaluation.min_arc_radius_m,
                            "unknown_pose_count": evaluation.unknown_pose_count,
                            "known_cell_pose_count": (
                                evaluation.known_cell_pose_count
                            ),
                            "footprint_outside_cell_coverage_poses": (
                                evaluation.footprint_outside_cell_coverage_poses
                            ),
                            "min_boundary_clearance_m": (
                                None
                                if evaluation.min_boundary_clearance_m is None
                                else round(
                                    evaluation.min_boundary_clearance_m, 4
                                )
                            ),
                            "min_boundary_id": evaluation.min_boundary_id,
                            "curvature_step_deg": round(
                                evaluation.curvature_step_deg, 4
                            ),
                            "candidate_id": production_candidate.candidate_id,
                        }
                    )

    generated = [row for row in rows if row["solve_reason"] is None]
    feasible = [
        row
        for row in generated
        if row["classification"] == "FEASIBLE_UNDER_KNOWN_GEOMETRY"
    ]
    unknown = [
        row for row in generated if row["classification"] == "UNKNOWN"
    ]

    # Full production run_search over the same experimental grid.
    config = SearchConfig(
        lal_radii_m=(3.10,),
        lal_turn_modes=("short",),
        lal_lal_radii_m=RADII,
        lal_lal_leading_straight_m=LEADING,
        lal_lal_angle_sets_deg=angle_sets,
    )
    result = run_search(inputs, config)
    summary = result.to_summary()

    best = None
    if feasible:
        best = min(
            feasible,
            key=lambda row: (
                -round(
                    COMMANDABLE_STEER_LIMIT_DEG
                    - row["max_required_steer_deg"],
                    4,
                ),
                row["path_length_m"],
                row["candidate_id"],
            ),
        )

    histogram: dict[str, int] = {}
    for row in rows:
        key = row["solve_reason"] or row["classification"]
        histogram[key] = histogram.get(key, 0) + 1

    report = {
        "experiment": "CAP-SIM-LOOP-18-WP1-B1-lalal-90deg-composite",
        "harness_provenance": HARNESS_PROVENANCE,
        "commandable_steer_limit_deg": COMMANDABLE_STEER_LIMIT_DEG,
        "grid": {
            "radii_m": list(RADII),
            "leading_straight_m": list(LEADING),
            "angle_sets": [
                {"family": f, "delta1_deg": a, "delta2_deg": b}
                for f, a, b in angle_sets
            ],
        },
        "attempt_count": len(rows),
        "generated_count": len(generated),
        "feasible_count": len(feasible),
        "unknown_count": len(unknown),
        "outcome_histogram": histogram,
        "best_feasible": best,
        "run_search_summary": summary,
        "rows": rows,
    }
    out = HERE / "b1_lalal_90deg.json"
    out.write_text(json.dumps(report, indent=1), encoding="utf-8")

    print("== B1 LALAL +90 deg ==")
    print("attempts:", len(rows), "generated:", len(generated))
    print("feasible:", len(feasible), "unknown:", len(unknown))
    print("histogram:", histogram)
    if best:
        print("best:", best["candidate_id"])
        print(
            "  length:", best["path_length_m"],
            "steer:", best["max_required_steer_deg"],
            "min_radius:", best["min_arc_radius_m"],
        )
        print(
            "  unknown_poses:", best["unknown_pose_count"],
            "outside_coverage:", best[
                "footprint_outside_cell_coverage_poses"
            ],
            "boundary:", best["min_boundary_clearance_m"],
            best["min_boundary_id"],
        )
    print("run_search:", summary["classification"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
