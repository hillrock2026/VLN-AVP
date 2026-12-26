#!/usr/bin/env python3
"""Write the CAP-12-03-07-03-03-02 w6 connector reassessment evidence.

Offline only: no CARLA connection, no vehicle motion, no Taichu call, no
production planner or Agent-Kernel change.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.north_strip_w6_reassessment import (  # noqa: E402
    DEFAULT_EVIDENCE_DIR,
    reassess_w6,
)

TASK_ID = "CAP-12-03-07-03-03-02"


def _write(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False), encoding="utf-8"
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--evidence-dir", default=str(DEFAULT_EVIDENCE_DIR))
    parser.add_argument(
        "--out-dir",
        default=str(
            REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-02" / "run-01"
        ),
    )
    args = parser.parse_args()

    generated = datetime.now(timezone.utc).isoformat()
    result = reassess_w6(args.evidence_dir)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    header = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "input_evidence_dir": str(Path(args.evidence_dir)),
        "method": (
            "offline geometry evaluation of the inherited 07-03-02 w6 "
            "connector under the discrete obstacles measured by "
            "CAP-12-03-07-03-03-01"
        ),
    }

    config = {
        **header,
        "file": "reassessment_config.json",
        "inputs": result["inputs"],
        "obstacle_selection": {
            "source": "object_geometry.json",
            "known_rule": (
                "height_relation == OVERLAPS_VEHICLE_BODY_Z and "
                "physical_evidence == RAY_COLLISION_CONFIRMED"
            ),
            "unknown_rule": (
                "height_relation == OVERLAPS_VEHICLE_BODY_Z and "
                "classification == UNKNOWN"
            ),
            "north_segment": (
                "the 07-03-02 continuous north segment is discarded and replaced "
                "by the discrete obstacles; it is not used in any clearance check"
            ),
            "footprint_model": "axis-aligned world bounding-box rectangle",
        },
        "families": {
            "legacy_two_segment": (
                "the exact deterministic 07-03-02 two-segment connector, "
                "evaluated with discrete known obstacles"
            ),
            "fillet_smoothed_legacy": (
                "closed-form fillet inserted into the two-segment turn; checked "
                "against both leg lengths and the 45 deg steering limit"
            ),
            "single_arc_min_radius": (
                "single constant-radius arc at the minimum legal radius 3.0 m; "
                "checked against the pre-entry lateral/longitudinal tolerance"
            ),
        },
        "sampling": {
            "clearance_step_m": 0.10,
            "pose_heading_source": "path segment tangent; the legacy kink is "
            "evaluated with both incoming and outgoing headings",
            "continuous_swept_volume_proof": False,
        },
        "safety_thresholds": {
            "wheelbase_m": 3.0,
            "max_steer_deg": 45.0,
            "obstacle_clearance_m": 0.20,
            "lateral_tolerance_m": 0.15,
            "longitudinal_tolerance_m": 0.08,
            "heading_tolerance_deg": 2.0,
            "changed_from_production": False,
        },
        "limitations": result["limitations"],
    }

    obstacles = {
        **header,
        "file": "obstacle_input.json",
        "north_segment": result["inputs"]["north_segment"],
        "known_obstacles": result["obstacles"]["known"],
        "unknown_obstacles": result["obstacles"]["unknown"],
        "note": (
            "Known obstacle rectangles come from ray-confirmed bounding boxes. "
            "Unknown obstacles are retained as UNKNOWN, not treated as free."
        ),
    }

    legacy = {
        **header,
        "file": "legacy_w6_results.json",
        "old_reference": result["old_reference"],
        "legacy_candidates": result["legacy_candidates"],
        "comparison": result["old_result_comparison"],
    }

    candidates = {
        **header,
        "file": "candidate_results.json",
        "legacy_candidates": result["legacy_candidates"],
        "fillet_candidates": result["fillet_candidates"],
        "single_arc_candidates": result["single_arc_candidates"],
    }

    summary = {
        **header,
        "file": "summary.json",
        "counts": result["counts"],
        "classifications": result["classifications"],
        "old_result_comparison": result["old_result_comparison"],
        "answers": result["answers"],
        "unknown_sources": result["unknown_sources"],
        "limitations": result["limitations"],
    }

    _write(out_dir / "reassessment_config.json", config)
    _write(out_dir / "obstacle_input.json", obstacles)
    _write(out_dir / "legacy_w6_results.json", legacy)
    _write(out_dir / "candidate_results.json", candidates)
    _write(out_dir / "summary.json", summary)

    print(out_dir)
    print(json.dumps(result["classifications"], indent=1))
    print(json.dumps(result["answers"], indent=1))
    print(
        "real_obstacle_min_clearance_m",
        result["old_result_comparison"][
            "minimum_real_obstacle_clearance_on_legacy_paths_m"
        ],
    )
    print("old_north_reasons", result["old_result_comparison"]["old_reasons_with_north"])
    print(
        "new_steering_failures",
        len(result["old_result_comparison"]["independent_hard_failures_after_reassessment"]),
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
