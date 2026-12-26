#!/usr/bin/env python3
"""CAP-18.03-08-20 WP2-C: real-scene offline staging feasibility proof.

Runs the *production* staging discovery on the run-03 scene/geometry, then the
production joint gate (``select_robust_staging``) with the real production
Entry selector and the real Restaging planner. No CARLA, no Taichu, no Kernel,
no motion.

Output distinguishes SEARCH_BUDGET_EXHAUSTED / EVIDENCE_INSUFFICIENT /
RESTAGING_INFEASIBLE / ENDPOINT_ROBUSTNESS_FAILED /
ENTRY_INFEASIBLE_AFTER_EXECUTION / NO_EXECUTABLE_STAGING within the searched
domain. A bounded result is never reported as global scene infeasibility.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

from vln.carla import joint_staging_feasibility as joint
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.entry_maneuvers import find_executable_entry_staging_pose
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS
from vln.carla.reposition_maneuvers import staging_pose_preference
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import (
    ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
    ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
CURRENT = (-4.0633, -17.1743, math.radians(-89.7112))
EXPECTATION = SteeringEvidenceExpectation(
    vehicle_id="vehicle.dodge.charger", map_name="Carla/Maps/UndergroundCarPark"
)


def _evidence(captured_at):
    low = 0.7899152161911336
    return ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("run-03",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.15),
        sample_count=448,
        high_command_sample_count=66,
        response_ratio_low=low,
        response_ratio_median=low,
        response_ratio_high=low,
        max_observed_command=0.757488,
        notes="run-03 pre-restaging steering evidence",
        scope_notes="offline replay; no motion",
        captured_at=captured_at,
        source_episode_id="run-03",
        source_telemetry_ref="alignment/reposition.json",
        measurement_method="delta_eff = atan(wheelbase * yaw_rate / speed)",
        support_envelope_deg=31.991566255740914,
    )


def _staging_row_key(row):
    pose = row.get("pose") or {}
    goal = (
        float(pose.get("x")),
        float(pose.get("y")),
        math.radians(float(pose.get("yaw_deg"))),
    )
    _priority, distance = staging_pose_preference(CURRENT, goal)
    heading_delta = abs(float(row.get("heading_delta_deg") or 0.0))
    margins = row.get("margins") or {}

    def margin(key):
        value = margins.get(key)
        return -1e9 if value is None else float(value)

    return (
        -margin("preview_clearance_margin_m"),
        -margin("preview_cross_track_margin_m"),
        -margin("route_clearance_margin_m"),
        -margin("start_heading_margin_deg"),
        -margin("start_offset_margin_deg"),
        -margin("steer_margin_deg"),
        0 if heading_delta <= 0.5 else 1,
        distance,
        float(row.get("required_steer_deg") or 1e9),
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--geometry-probe", default="docs/evidence/carla-07a/geometry_probe.json")
    parser.add_argument("--output", default="artifacts/cap-18-03-08-20/wp2_feasibility.json")
    parser.add_argument("--max-poses", type=int, default=105)
    parser.add_argument(
        "--max-selector-invocations",
        type=int,
        default=ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
    )
    parser.add_argument("--max-joint-candidates", type=int, default=6)
    parser.add_argument("--max-endpoint-calls", type=int, default=32)
    parser.add_argument("--stop-on-first-robust", action="store_true", default=True)
    parser.add_argument(
        "--diagnostic-all-endpoints",
        action="store_true",
        default=False,
        help="evaluate every endpoint scenario (no fail-fast) for reporting",
    )
    args = parser.parse_args()

    probe = json.loads((REPO_ROOT / args.geometry_probe).read_text())
    obstacles = tuple(tuple(point) for point in probe["obstacle_points"])
    evidence = _evidence(datetime.now(timezone.utc).isoformat())
    validity = evaluate_steering_evidence_validity(
        evidence, mode="live", expectation=EXPECTATION
    )
    target = bay03_alignment_target(task_id="cap18-03-08-20-wp2", obstacle_points=obstacles)
    builder = ENTRY_ROUTE_SELECTORS[(target.bay_id, target.slot_node_id)]

    selector_calls = {"n": 0}
    selector_cache = {}

    def selector(**kwargs):
        pose = tuple(float(value) for value in kwargs["actual_pose"])
        key = (round(pose[0], 6), round(pose[1], 6), round(pose[2], 9))
        if key not in selector_cache:
            selector_calls["n"] += 1
            selector_cache[key] = builder(**kwargs)
        return selector_cache[key]

    t0 = time.monotonic()
    production_route, _audit = builder(
        task_id="cap18-03-08-20-wp2",
        actual_pose=CURRENT,
        obstacle_points=obstacles,
        recover_from_rejection=True,
        recovery_closed_loop_evidence=evidence,
        recovery_evidence_expectation=EXPECTATION,
    )
    t_production_route = time.monotonic() - t0

    t0 = time.monotonic()
    staging = find_executable_entry_staging_pose(
        task_id="cap18-03-08-20-wp2",
        current_pose=CURRENT,
        production_route=production_route,
        entry_xy=target.entry_xy,
        target_pose=production_route.target_pose,
        target_heading_rad=production_route.target_heading_rad,
        bay_polygon=production_route.bay_polygon,
        footprint=production_route.footprint,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=target.reference_xy,
        alignment_reference_heading_rad=target.reference_heading_rad,
        closed_loop_evidence=evidence,
        entry_route_selector=builder,
        entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
        evidence_expectation=EXPECTATION,
        lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
        longitudinal_offsets=ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
        heading_offsets_deg=ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
        max_poses=int(args.max_poses),
        max_selector_invocations=int(args.max_selector_invocations),
        max_scene_maneuvers=0,
        max_reachable_maneuvers=0,
        require_tracking_preview=True,
        stop_on_first=False,
        max_candidates=None,
    )
    t_staging = time.monotonic() - t0
    rows = list(staging.get("candidates") or ())
    rows.sort(key=_staging_row_key)
    ordered = dict(staging)
    ordered["candidates"] = rows

    t0 = time.monotonic()
    selection = joint.select_robust_staging(
        task_id="cap18-03-08-20-wp2",
        staging_result=ordered,
        current_pose=CURRENT,
        footprint=target.footprint,
        obstacle_points=obstacles,
        bay_polygon=target.bay_polygon,
        entry_route_selector=selector,
        closed_loop_evidence=evidence,
        evidence_expectation=EXPECTATION,
        evidence_validity=validity,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": evidence.support_envelope_deg,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
            "reverse_support_envelope_deg": None,
            "source_id": evidence.source_id,
            "captured_at": evidence.captured_at,
        },
        total_budget_m=float(EntryBudget().max_total_distance_m),
        boundary_clearance_m=float(target.tolerances.boundary_clearance_m),
        endpoint_scenarios=joint.production_endpoint_scenarios(),
        max_candidates=int(args.max_joint_candidates),
        max_endpoint_selector_calls=int(args.max_endpoint_calls),
        stop_on_first_robust=bool(args.stop_on_first_robust),
        fail_fast_endpoints=not bool(args.diagnostic_all_endpoints),
    )
    t_joint = time.monotonic() - t0

    # Coverage summary: which spatial ring / lateral / heading directions the
    # bounded selector actually evaluated, versus what remains uninvoked.
    ref_x, ref_y = target.reference_xy
    ref_yaw = target.reference_heading_rad
    fwd = (math.cos(ref_yaw), math.sin(ref_yaw))
    left = (-math.sin(ref_yaw), math.cos(ref_yaw))

    def _offsets(pose):
        dx = pose["x"] - ref_x
        dy = pose["y"] - ref_y
        longitudinal = -(dx * fwd[0] + dy * fwd[1])
        lateral = dx * left[0] + dy * left[1]
        heading = pose["yaw_deg"] - math.degrees(ref_yaw)
        return round(longitudinal, 3), round(lateral, 3), round(heading, 3)

    invoked_poses = [row.get("pose") for row in rows if row.get("pose")]
    invoked_poses += [
        rejection.get("pose")
        for rejection in (staging.get("rejections") or ())
        if rejection.get("pose") and rejection.get("selector_invoked") is True
    ]
    invoked_offsets = [_offsets(pose) for pose in invoked_poses]
    coverage = {
        "invoked_pose_count": len(invoked_offsets),
        "uninvoked_pose_count": (staging.get("search_bounds") or {}).get(
            "uninvoked_pose_count"
        ),
        "domain_exhausted": (staging.get("search_bounds") or {}).get(
            "domain_exhausted"
        ),
        "invoked_longitudinal_range_m": (
            None
            if not invoked_offsets
            else [min(o[0] for o in invoked_offsets), max(o[0] for o in invoked_offsets)]
        ),
        "invoked_lateral_range_m": (
            None
            if not invoked_offsets
            else [min(o[1] for o in invoked_offsets), max(o[1] for o in invoked_offsets)]
        ),
        "invoked_heading_range_deg": (
            None
            if not invoked_offsets
            else [min(o[2] for o in invoked_offsets), max(o[2] for o in invoked_offsets)]
        ),
    }
    joint_summary = []
    for evaluation in selection.evaluations:
        joint_summary.append(
            {
                "candidate_id": evaluation.nominal.candidate_id,
                "pose": evaluation.nominal.to_metadata()["pose"],
                "status": evaluation.status,
                "nominal_preview_clearance_m": evaluation.nominal.preview_clearance_m,
                "plan_predicted_endpoint_pose": evaluation.metrics.get(
                    "plan_predicted_endpoint_pose"
                ),
                "plan_predicted_position_error_m": evaluation.metrics.get(
                    "plan_predicted_position_error_m"
                ),
                "plan_predicted_heading_error_deg": evaluation.metrics.get(
                    "plan_predicted_heading_error_deg"
                ),
                "plan_predicted_endpoint_entry_ok": evaluation.metrics.get(
                    "plan_predicted_endpoint_entry_ok"
                ),
                "endpoints": [
                    {
                        "label": endpoint.scenario.label,
                        "evidence_grade": endpoint.scenario.evidence_grade,
                        "ok": endpoint.ok,
                        "preview_clearance_m": endpoint.preview_clearance_m,
                        "reasons": [
                            reason
                            for reason in endpoint.reasons
                            if "preview_obstacle_clearance" in reason
                            or "local_curvature" in reason
                        ][:2],
                    }
                    for endpoint in evaluation.endpoints
                ],
            }
        )

    completeness = (
        "fully searched declared grid; no robust candidate within it"
        if staging.get("search_bounds", {}).get("domain_exhausted")
        and not selection.robust
        else "bounded search only; not a global scene-infeasibility proof"
    )
    payload = {
        "schema": "vln.cap18_03_08_20.wp2_feasibility.v1",
        "scene": "run-03 bay03 / underground car park",
        "current_pose": CURRENT,
        "search": {
            "status": staging.get("status"),
            "poses_checked": staging.get("poses_checked"),
            "selector_invocations": staging.get("selector_invocations"),
            "executable_pose_count": staging.get("executable_pose_count"),
            "search_bounds": staging.get("search_bounds"),
            "executable_candidates": [
                {
                    "pose": row.get("pose"),
                    "candidate_id": row.get("candidate_id"),
                    "preview_clearance_m": row.get("predicted_executed_clearance_m"),
                    "route_length_m": row.get("route_length_m"),
                    "required_steer_deg": row.get("required_steer_deg"),
                }
                for row in rows
            ],
            "invoked_poses": [
                {
                    "pose": row.get("pose"),
                    "outcome": "EXECUTABLE_NOMINAL",
                    "candidate_id": row.get("candidate_id"),
                }
                for row in rows
            ]
            + [
                {
                    "pose": rejection.get("pose"),
                    "outcome": rejection.get("stage"),
                    "cheap_ready": rejection.get("cheap_ready"),
                    "reasons": list(rejection.get("reasons") or ())[:3],
                }
                for rejection in (staging.get("rejections") or ())
                if rejection.get("selector_invoked") is True
            ],
        },
        "coverage": coverage,
        "joint_summary": joint_summary,
        "joint_selection": selection.to_metadata(),
        "evidence": {
            "support_envelope_deg": evidence.support_envelope_deg,
            "captured_at": evidence.captured_at,
            "live_eligible": validity.live_eligible,
            "endpoint_model": "run-03 recorded real endpoint (bounded, labelled)",
        },
        "timing": {
            "production_route_s": round(t_production_route, 3),
            "staging_search_s": round(t_staging, 3),
            "joint_selection_s": round(t_joint, 3),
            "staging_selector_calls": staging.get("selector_invocations"),
            "joint_endpoint_selector_calls": selection.stats.get("endpoint_selector_calls"),
            "restaging_plans": selection.stats.get("restaging_plans"),
        },
        "completeness_claim": completeness,
        "verdict": {
            "robust_executable_found": bool(selection.robust),
            "status": selection.status,
            "offline_evaluation_only": True,
            "no_motion": True,
        },
    }
    output = (REPO_ROOT / args.output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(payload, indent=2))
    print(json.dumps({
        "search_status": staging.get("status"),
        "poses_checked": staging.get("poses_checked"),
        "selector_invocations": staging.get("selector_invocations"),
        "executable_pose_count": staging.get("executable_pose_count"),
        "joint_status": selection.status,
        "robust": selection.robust,
        "termination": selection.termination_reason,
        "stats": selection.stats,
        "timing": payload["timing"],
        "completeness": completeness,
    }, indent=2))
    print("wrote", output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
