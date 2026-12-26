#!/usr/bin/env python3
"""Run the bounded w6 analytic connector search and write JSON evidence.

Offline only: no CARLA import, no vehicle motion, no model call, no production
planner or Agent-Kernel change. The script refuses to overwrite an existing
non-empty output directory.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_connector_search import (
    DEFAULT_CORRIDOR_EVIDENCE_DIR,
    DEFAULT_INVENTORY_EVIDENCE_DIR,
    DEFAULT_REASSESSMENT_EVIDENCE_DIR,
    SearchConfig,
    evaluate_candidate,
    load_search_inputs,
    run_search,
)

_DEFAULT_OUT = (
    _REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-12-03-07-03-03-03b"
    / "run-01"
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8"
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(_DEFAULT_OUT))
    parser.add_argument(
        "--corridor-dir", default=str(DEFAULT_CORRIDOR_EVIDENCE_DIR)
    )
    parser.add_argument(
        "--inventory-dir", default=str(DEFAULT_INVENTORY_EVIDENCE_DIR)
    )
    parser.add_argument(
        "--reassessment-dir", default=str(DEFAULT_REASSESSMENT_EVIDENCE_DIR)
    )
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        raise SystemExit(f"refusing to overwrite non-empty directory: {out_dir}")
    out_dir.mkdir(parents=True, exist_ok=True)

    generated_utc = _utc_now()
    inputs = load_search_inputs(
        corridor_evidence_dir=args.corridor_dir,
        inventory_evidence_dir=args.inventory_dir,
        reassessment_evidence_dir=args.reassessment_dir,
    )
    config = SearchConfig()
    result = run_search(inputs, config)

    common = {
        "schema_version": "1",
        "task_id": "CAP-12-03-07-03-03-03B",
        "generated_utc": generated_utc,
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "model_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "coordinate_frame": "CARLA world frame; metres; yaw degrees counter-clockwise around +z",
    }

    _write_json(
        out_dir / "input_index.json",
        {
            **common,
            "inputs": inputs.to_metadata(),
            "thresholds": {
                "max_steer_deg": round(
                    math.degrees(inputs.w6.max_steer_rad), 6
                ),
                "wheelbase_m": inputs.w6.wheelbase_m,
                "min_legal_radius_m": round(
                    inputs.w6.min_legal_radius_m, 6
                ),
                "obstacle_clearance_m": inputs.w6.tolerances.obstacle_clearance_m,
                "west_wall_clearance_m": inputs.w6.west_wall.required_clearance_m,
                "alignment_tolerances": inputs.w6.tolerances.to_metadata(),
            },
        },
    )
    _write_json(
        out_dir / "search_config.json",
        {
            **common,
            "search_config": config.to_metadata(),
            "family_definitions": {
                "LAL": "line + arc + line, short heading change",
                "LAL_LONG": "line + long-way arc + line, same start and target headings",
                "LALAL_RR": "line + arc + line + arc + line, both arcs same direction",
                "LALAL_RL": "line + arc + line + arc + line, right then left",
                "LALAL_LR": "line + arc + line + arc + line, left then right",
                "LALAL_LL": "line + arc + line + arc + line, both arcs left",
            },
            "endpoint_source": (
                "15 alignment-tolerance endpoints recomputed by "
                "north_strip_w6_reassessment.build_w6_endpoints"
            ),
        },
    )

    candidates = [
        evaluation.to_metadata() for evaluation in result.candidates
    ]
    _write_json(
        out_dir / "candidates.json",
        {**common, "candidate_count": len(candidates), "candidates": candidates},
    )

    best_payload = None
    if result.best is not None:
        best_payload = result.best.to_metadata(include_poses=True)
    representative_payload = None
    if result.representative is not None:
        representative_payload = result.representative.to_metadata(
            include_poses=True
        )
    exact_center_payload = None
    exact_center = next(
        (
            item
            for item in result.candidates
            if item.candidate.endpoint_id == "offline_l+0.000_t+0.000"
        ),
        None,
    )
    if exact_center is not None:
        exact_center_payload = evaluate_candidate(
            inputs, exact_center.candidate, config, store_poses=True
        ).to_metadata(include_poses=True)
    _write_json(
        out_dir / "best_path.json",
        {
            **common,
            "status": (
                "FEASIBLE"
                if best_payload is not None
                else "NO_FEASIBLE_CANDIDATE"
            ),
            "best": best_payload,
            "representative_unknown": representative_payload,
            "exact_center_unknown": exact_center_payload,
        },
    )

    summary = result.to_summary()
    summary.update(
        {
            **common,
            "inputs": {
                "start_pose": inputs.w6.start.to_metadata(),
                "target_center_xy_m": list(inputs.w6.target_center_xy),
                "target_heading_deg": round(
                    math.degrees(inputs.w6.target_heading_rad), 6
                ),
                "endpoint_count": len(inputs.w6.endpoints),
                "known_obstacle_count": len(inputs.w6.known_obstacles),
                "unknown_obstacle_count": len(inputs.w6.unknown_obstacles),
                "cell_grid": inputs.cells.to_metadata(),
            },
            "scope": (
                "bounded forward family search over the measured corridor; "
                "not a global planner and not proof of global infeasibility"
            ),
            "not_a_global_impossibility": True,
            "search_parameter_combination_count": (
                len(inputs.w6.endpoints)
                * (
                    len(config.lal_radii_m) * len(config.lal_turn_modes)
                    + len(config.lal_lal_radii_m)
                    * len(config.lal_lal_radii_m)
                    * len(config.lal_lal_leading_straight_m)
                    * len(config.lal_lal_angle_sets_deg)
                )
            ),
            "parameter_rationale": [
                "LAL radii start at the 3.0 m minimum legal radius and stop at "
                "3.20 m because larger short-way radii require a negative "
                "leading straight for every endpoint",
                "LALAL radii span 3.0-6.0 m and angles span 20-160 degrees in "
                "12 left/right combinations that sum to the -105 degree "
                "heading change",
                "round-trip arc angles of 255 degrees are included as LAL_LONG "
                "because they are the only forward LAL solutions",
            ],
            "assumptions": [
                "start and target poses are the supplied scenario values",
                "all 15 alignment-tolerance endpoints share the target heading",
                "arc cells are treated conservatively: every 0.20 m cell square "
                "intersecting the footprint must be KNOWN_CLEAR",
                "the east x=-3.0 painted boundary is not a verified curb; cells "
                "east of it are measured clear but this is recorded as an "
                "assumption, not a curb proof",
                "line/arc joints have curvature steps; this is not a claim of "
                "controller-executable steering continuity",
            ],
            "limitations": [
                "bounded family search, not a global planner",
                "discrete 0.10 m pose sampling and 0.20 m cell evidence are not "
                "a continuous swept-volume proof",
                "obstacle boxes are conservative envelopes, not collision meshes",
                "no reverse, in-place rotation or teleport is used",
                "no CARLA motion, spawn, model call or production integration",
            ],
        }
    )
    _write_json(out_dir / "summary.json", summary)

    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
