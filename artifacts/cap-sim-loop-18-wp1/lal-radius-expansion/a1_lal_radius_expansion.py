"""CAP-SIM-LOOP-18-WP1 A1: LAL radius expansion study.

The production default LAL radius grid (3.00..3.20) requires 43.15..45.00 deg
of steering, all above the 40.5 deg commandable limit. This experiment tests
actuator-legal radii (>= 3.5125 m) with the REAL production ``solve_lal`` /
``run_search``, using an EXPERIMENT-ONLY ``SearchConfig`` (the production
default config is untouched).

Radii: 3.5125 (commandable boundary), 3.52, 3.60, 3.80, 4.00.
Start/target unchanged: (-9.3, -18.5, -90 deg) -> (-2.582828, -21.6, 0 deg).

For each radius x turn mode we record: generation reason, leading straight,
final straight, arc length, total length, and (when generated) the production
``evaluate_candidate`` verdict.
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
    solve_lal,
)

RADII = (3.5125, 3.52, 3.60, 3.80, 4.00)


def main() -> int:
    inputs = build_inputs()
    start = Pose2D(*START)
    target = Pose2D(*STAGING)

    rows = []
    for radius in RADII:
        for turn_mode in ("short", "long"):
            candidate, reason = solve_lal(
                start, target, radius, turn_mode=turn_mode
            )
            row = {
                "radius_m": radius,
                "turn_mode": turn_mode,
                "required_steer_deg": round(
                    math.degrees(math.atan(3.0 / radius)), 4
                ),
                "solve_reason": reason,
            }
            if candidate is not None:
                prefix = "LAL" if turn_mode == "short" else "LAL_LONG"
                production_candidate = PathCandidate(
                    candidate_id=f"{prefix}_R{radius:.2f}_{ENDPOINT_ID}",
                    family=prefix,
                    endpoint_id=ENDPOINT_ID,
                    target=target,
                    primitives=candidate.primitives,
                )
                evaluation = evaluate_candidate(
                    inputs, production_candidate, SearchConfig()
                )
                prim = [
                    {
                        "kind": p.kind,
                        "length_m": round(p.length_m, 6),
                        "radius_m": p.radius_m,
                        "delta_psi_deg": round(
                            math.degrees(p.delta_psi_rad), 4
                        ),
                    }
                    for p in candidate.primitives
                ]
                row.update(
                    {
                        "primitives": prim,
                        "path_length_m": round(
                            production_candidate.path_length_m, 6
                        ),
                        "classification": evaluation.classification,
                        "hard_failures": list(evaluation.hard_failures),
                        "unknown_reasons": list(evaluation.unknown_reasons),
                        "max_required_steer_deg": round(
                            evaluation.max_required_steer_deg, 4
                        ),
                        "unknown_pose_count": evaluation.unknown_pose_count,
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
                    }
                )
            rows.append(row)

    # Full production run_search over the expanded grid, LALAL disabled to
    # isolate the LAL family (B1 covers composite curvature).
    config = SearchConfig(
        lal_radii_m=RADII,
        lal_turn_modes=("short", "long"),
        lal_lal_radii_m=(3.5125,),
        lal_lal_leading_straight_m=(0.0,),
        lal_lal_angle_sets_deg=(("LALAL_LL", 45.0, 45.0),),
    )
    result = run_search(inputs, config)
    summary = result.to_summary()

    report = {
        "experiment": "CAP-SIM-LOOP-18-WP1-A1-lal-radius-expansion",
        "harness_provenance": HARNESS_PROVENANCE,
        "commandable_steer_limit_deg": COMMANDABLE_STEER_LIMIT_DEG,
        "radii_tested": list(RADII),
        "geometric_pin_note": (
            "the perpendicular distance from the start to the target heading "
            "line is |(-21.6) - (-18.5)| = 3.1 m; a single +90 deg short-turn "
            "LAL therefore admits exactly R = 3.1 m (leading straight 0). "
            "Any R > 3.1 needs a negative leading straight and is rejected "
            "by the production solver."
        ),
        "rows": rows,
        "run_search_summary": summary,
    }
    out = HERE / "a1_lal_radius_expansion.json"
    out.write_text(json.dumps(report, indent=1), encoding="utf-8")

    print("== A1 LAL radius expansion ==")
    for row in rows:
        generated = "primitives" in row
        print(
            f"R={row['radius_m']:<7} {row['turn_mode']:<5} "
            f"steer={row['required_steer_deg']:<7} "
            f"reason={row['solve_reason']}"
            + (
                f" -> {row['classification']} steer={row['max_required_steer_deg']}"
                if generated
                else ""
            )
        )
    print("run_search:", summary["classification"])
    print("rejections:", summary["generation_rejection_counts"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
