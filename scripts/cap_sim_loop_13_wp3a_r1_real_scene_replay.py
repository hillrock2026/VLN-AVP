"""CAP-SIM-LOOP-13-WP3-A-R1 offline replay on the saved WP2-B real scene.

Read-only offline validation of the smooth radius-adaptive Entry route family
with extended staging-heading search. Historical forward/reverse steering
evidence is explicitly labeled OFFLINE_REPLAY and never promoted to live
eligibility. No CARLA, Agent-Kernel session, permit or vehicle motion occurs.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = Path(__file__).resolve().parent
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import cap_sim_loop_13_wp3a_real_scene_replay as wp3a_replay
from vln.carla.bidirectional_staging_discovery import (
    discover_bidirectional_staging_pose,
)
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_OFFLINE,
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS, build_bay03_entry_route
from vln.carla.parking_geometry import Footprint
from vln.carla.reverse_staging_profile import load_reverse_staging_profile
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import (
    ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
)

DEFAULT_RUN_DIR = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-wp2-b"
    / "run-20261219T115740Z"
)
REVERSE_PROFILE_DIR = (
    REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"
)


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _entry_replay(run_dir: Path, *, max_poses: int) -> dict:
    scene_input = _read_json(run_dir / "live_scene_geometry_input.json")
    target_bay = scene_input["target_bay"]
    current_pose = (
        float(scene_input["live_ego_pose"]["x"]),
        float(scene_input["live_ego_pose"]["y"]),
        float(scene_input["live_ego_pose"]["yaw_rad"]),
    )
    obstacle_points = tuple(
        (float(point[0]), float(point[1]))
        for point in scene_input["obstacle_points"]
    )
    footprint_meta = target_bay["footprint"]
    footprint = Footprint(
        half_length=float(footprint_meta["half_length_m"]),
        half_width=float(footprint_meta["half_width_m"]),
        front_margin=float(footprint_meta.get("front_margin_m", 0.3)),
    )
    target_pose = (-9.5, -21.3)
    target_heading = math.pi
    target_polygon = tuple(
        (float(point[0]), float(point[1]))
        for point in target_bay["bay_polygon"]
    )
    tolerances = EntryTolerances()
    budget = EntryBudget()
    expectation = SteeringEvidenceExpectation(
        vehicle_id=PRODUCTION_CLOSED_LOOP_EVIDENCE.vehicle,
        map_name=PRODUCTION_CLOSED_LOOP_EVIDENCE.map_name,
    )
    forward_validity = evaluate_steering_evidence_validity(
        PRODUCTION_CLOSED_LOOP_EVIDENCE,
        mode=EVIDENCE_MODE_OFFLINE,
        expectation=expectation,
    )
    production_route, production_audit = build_bay03_entry_route(
        task_id="wp3a-r1-offline-replay",
        actual_pose=current_pose,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )
    constraint = wp3a_replay.build_dynamic_obstacle_constraint(scene_input)
    reverse_profile = load_reverse_staging_profile(REVERSE_PROFILE_DIR)
    base_selector = ENTRY_ROUTE_SELECTORS[("bay03", "park_slot")]
    selector_records: list[dict] = []

    def offline_selector(**kwargs: Any):
        call_kwargs = dict(kwargs)
        call_kwargs["recovery_evidence_mode"] = EVIDENCE_MODE_OFFLINE
        pose = call_kwargs.get("actual_pose")
        record: dict[str, Any] = {
            "start_pose": (
                [round(float(v), 6) for v in pose]
                if isinstance(pose, (list, tuple)) and len(pose) == 3
                else None
            ),
            "recovery_evidence_mode": EVIDENCE_MODE_OFFLINE,
        }
        try:
            route, audit = base_selector(**call_kwargs)
        except Exception as error:  # noqa: BLE001 - recorded and re-raised
            record["status"] = "SELECTOR_ERROR"
            record["error"] = f"{type(error).__name__}: {error}"
            selector_records.append(record)
            raise
        audit = dict(audit or {})
        selection = audit.get("candidate_selection") or {}
        selected = selection.get("selected") or {}
        reachability = audit.get("reachability") or {}
        preview = audit.get("tracking_preview") or {}
        record.update(
            {
                "status": selection.get("status"),
                "selected_candidate_id": selection.get(
                    "selected_candidate_id"
                ),
                "selected_family": selected.get("family"),
                "selected_route_hash": selected.get("route_hash"),
                "selected_route_source": selected.get("route_source"),
                "audit_ok": bool(audit.get("ok")),
                "execution_ready": bool(audit.get("execution_ready")),
                "audit_reasons": list(audit.get("reasons") or ())[:12],
                "reachability": {
                    "overall_reachability": reachability.get(
                        "overall_reachability"
                    ),
                    "required_steer_deg": reachability.get("required_steer_deg"),
                    "support_envelope_deg": reachability.get(
                        "support_envelope_deg"
                    ),
                    "overall_reasons": list(reachability.get("reasons") or ())[
                        :8
                    ],
                    "evidence_validity": reachability.get("evidence_validity"),
                },
                "tracking_preview": {
                    "ok": preview.get("ok"),
                    "reached_route_end": preview.get("reached_route_end"),
                    "max_cross_track_m": preview.get("max_cross_track_m"),
                    "max_wall_penetration_m": preview.get(
                        "max_wall_penetration_m"
                    ),
                    "min_obstacle_clearance_m": preview.get(
                        "min_obstacle_clearance_m"
                    ),
                    "worst_obstacle_pose": preview.get("worst_obstacle_pose"),
                    "end_position_error_m": preview.get(
                        "end_position_error_m"
                    ),
                    "end_heading_error_deg": preview.get(
                        "end_heading_error_deg"
                    ),
                },
                "returned_route_source": audit.get("returned_route_source"),
            }
        )
        if (
            selection.get("status") == "SELECTED"
            and selected
            and route is not None
        ):
            record["selected_route"] = {
                "route_id": getattr(route, "route_id", None),
                "route_hash": getattr(route, "route_hash", None),
                "length_m": round(float(route.length_m), 6),
                "start_pose": list(route.start_pose),
                "target_pose": list(route.target_pose),
                "target_heading_rad": float(route.target_heading_rad),
                "points": [
                    [round(float(p[0]), 6), round(float(p[1]), 6)]
                    for p in route.points
                ],
                "segments": [
                    {
                        "index": getattr(segment, "index", None),
                        "phase": getattr(segment, "phase", None),
                        "start_s": getattr(segment, "start_s", None),
                        "end_s": getattr(segment, "end_s", None),
                    }
                    for segment in getattr(route, "segments", ())
                ],
            }
            record["selected_audit"] = {
                "turn": audit.get("turn"),
                "max_curvature_m1": audit.get("max_curvature_m1"),
                "min_curvature_radius_m": audit.get("min_curvature_radius_m"),
                "local_curvature_required_steer_deg": audit.get(
                    "local_curvature_required_steer_deg"
                ),
                "min_obstacle_clearance_m": audit.get(
                    "min_obstacle_clearance_m"
                ),
                "terminal_footprint_inside_bay": audit.get(
                    "terminal_footprint_inside_bay"
                ),
                "terminal_boundary_clearance_m": audit.get(
                    "terminal_boundary_clearance_m"
                ),
                "planned_max_wall_penetration_m": audit.get(
                    "planned_max_wall_penetration_m"
                ),
                "max_tangent_discontinuity_deg": audit.get(
                    "max_tangent_discontinuity_deg"
                ),
            }
        selector_records.append(record)
        return route, audit

    now = datetime.now(timezone.utc)
    discovery = discover_bidirectional_staging_pose(
        task_id="wp3a-r1-offline-replay",
        current_pose=current_pose,
        production_route=production_route,
        entry_xy=tuple(float(v) for v in target_bay["entry_xy"]),
        target_pose=target_pose,
        target_heading_rad=target_heading,
        bay_polygon=target_polygon,
        footprint=footprint,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        boundary_clearance_m=float(
            (target_bay.get("tolerances") or {}).get(
                "boundary_clearance_m", 0.1
            )
        ),
        closed_loop_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_expectation=expectation,
        evidence_validity=forward_validity,
        entry_route_selector=offline_selector,
        entry_route_selector_source=(
            "ENTRY_ROUTE_SELECTORS (offline replay evidence mode)"
        ),
        alignment_reference_xy=tuple(
            float(v) for v in target_bay["reference_xy"]
        ),
        alignment_reference_heading_rad=float(
            target_bay["reference_heading_rad"]
        ),
        lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
        longitudinal_offsets=ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
        heading_offsets_deg=ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG,
        region_y_min=float(target_bay["region"]["y_min"]),
        region_y_max=float(target_bay["region"]["y_max"]),
        max_poses=int(max_poses),
        max_selector_invocations=20,
        require_tracking_preview=True,
        reverse_profile=reverse_profile,
        reverse_profile_mode="offline_replay",
        reverse_profile_now_utc=now,
        allow_offline_evidence=True,
        obstacle_geometry_source="real_live_scene_geometry_input",
        max_generated_per_pose=80,
        max_evaluated_per_pose=3,
        dynamic_obstacle_constraint=constraint,
    )
    candidates = list(discovery.get("candidates") or [])
    selected = discovery.get("selected")
    selected_summary = None
    if isinstance(selected, Mapping):
        candidate = dict(selected)
        obstacle_geometry = candidate.get("obstacle_geometry")
        if isinstance(obstacle_geometry, Mapping):
            candidate["obstacle_geometry"] = {
                key: value
                for key, value in obstacle_geometry.items()
                if key != "points"
            }
        selected_summary = candidate
    pose_dispositions = []
    for row in discovery.get("pose_dispositions") or ():
        pose_dispositions.append(
            {
                "pose": row.get("pose"),
                "staging_family": row.get("staging_family"),
                "classification": row.get("classification"),
                "disposition": row.get("disposition"),
                "reasons": list(row.get("reasons") or ())[:10],
                "entry_status": row.get("entry_status"),
                "entry_reasons": list(row.get("entry_reasons") or ())[:10],
                "entry_kinematic_precheck": row.get(
                    "entry_kinematic_precheck"
                ),
                "adaptive_entry_precheck": row.get(
                    "adaptive_entry_precheck"
                ),
                "candidate_counts": row.get("candidate_counts"),
                "reverse_maneuver_generation": row.get(
                    "reverse_maneuver_generation"
                ),
                "candidate_dispositions": list(
                    row.get("candidate_dispositions") or ()
                ),
            }
        )
    candidate_signatures = sorted(
        {
            candidate.get("trajectory_signature")
            for candidate in candidates
            if candidate.get("trajectory_signature")
        }
    )
    return {
        "inputs": {
            "scene_input_digest": wp3a_replay.control_digest(scene_input),
            "obstacle_point_count": len(obstacle_points),
            "current_pose": list(current_pose),
            "target_bay_id": target_bay.get("bay_id"),
            "target_slot_node_id": target_bay.get("slot_node_id"),
            "target_pose": list(target_pose),
            "target_heading_rad": target_heading,
            "production_route_audit_ok": production_audit.get("ok"),
            "production_route_max_required_steer_deg": (
                production_audit.get("turn") or {}
            ).get("max_required_steer_deg"),
            "forward_evidence_mode": forward_validity.mode,
            "forward_evidence_valid": bool(forward_validity.valid),
            "forward_evidence_live_eligible": bool(
                forward_validity.live_eligible
            ),
            "reverse_profile_mode": "offline_replay",
            "reverse_profile_usable": bool(
                (discovery.get("reverse_profile_use") or {}).get("usable")
            ),
            "reverse_profile_production_fresh": bool(
                (discovery.get("reverse_profile_use") or {}).get(
                    "production_fresh"
                )
            ),
            "dynamic_constraint_trusted": bool(
                constraint is not None and constraint.trusted
            ),
            "dynamic_constraint_evidence_digest": (
                None if constraint is None else constraint.evidence_digest
            ),
            "heading_offsets_deg": list(
                ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG
            ),
            "max_poses": int(max_poses),
        },
        "discovery": {
            "status": discovery.get("status"),
            "decision": discovery.get("decision"),
            "termination_reason": discovery.get("termination_reason"),
            "candidate_count": len(candidates),
            "direction_counts": discovery.get("direction_counts"),
            "topology_counts": discovery.get("topology_counts"),
            "unique_trajectory_signatures": len(candidate_signatures),
            "pose_disposition_count": len(pose_dispositions),
            "pose_dispositions": pose_dispositions,
            "selected": (
                None
                if discovery.get("selected") is None
                else discovery["selected"].get("candidate_id")
            ),
            "selected_summary": selected_summary,
            "search_bounds": discovery.get("search_bounds"),
            "dynamic_consumption": discovery.get(
                "dynamic_obstacle_constraint"
            ),
            "completeness_claim": discovery.get("completeness_claim"),
            "elapsed_s": discovery.get("elapsed_s"),
            "non_claims": discovery.get("non_claims"),
        },
        "selector_calls": selector_records,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", default=str(DEFAULT_RUN_DIR))
    parser.add_argument("--max-poses", type=int, default=5)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    run_dir = Path(args.run_dir).resolve()
    target = wp3a_replay._target_replay(run_dir)
    entry = _entry_replay(run_dir, max_poses=int(args.max_poses))
    payload = {
        "schema": "vln.cap_sim_loop_13_wp3a_r1.real_scene_offline_replay.v1",
        "label": "OFFLINE_REPLAY_REAL_WP2B_SCENE_EVIDENCE_NO_MOTION",
        "run_dir": str(run_dir),
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "live_execution_claim": False,
        "non_claims": [
            "Offline replay only; no CARLA, Agent-Kernel session, permit or vehicle motion.",
            "Historical forward/reverse steering evidence is labeled offline replay and is never promoted to live eligibility.",
            "The selector was invoked in the explicit offline evidence mode for geometry research; online freshness is still unproven.",
            "Offline selector selection is not real vehicle execution or parking completion.",
        ],
        "target_selection": target,
        "entry_candidate_generation": entry,
    }
    if args.out:
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(
            json.dumps(payload, indent=1, ensure_ascii=False),
            encoding="utf-8",
        )
    else:
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        out_dir = (
            REPO_ROOT
            / "artifacts"
            / "cap-sim-loop-13-wp3a-r1"
            / f"run-{stamp}"
        )
        out_dir.mkdir(parents=True, exist_ok=False)
        out_path = out_dir / "replay.json"
        out_path.write_text(
            json.dumps(payload, indent=1, ensure_ascii=False),
            encoding="utf-8",
        )
    selected = entry["discovery"]["selected_summary"]
    print(
        json.dumps(
            {
                "out": str(out_path),
                "target_grounding": target["replay_with_dynamic_evidence"][
                    "grounding_status"
                ],
                "selected_bay_id": target["replay_with_dynamic_evidence"][
                    "selected_bay_id"
                ],
                "entry_status": entry["discovery"]["status"],
                "entry_decision": entry["discovery"]["decision"],
                "selected_candidate": entry["discovery"]["selected"],
                "selected_reasons": (
                    None
                    if selected is None
                    else selected.get("reasons")
                ),
                "entry_poses": entry["discovery"]["pose_disposition_count"],
                "entry_candidates": entry["discovery"]["candidate_count"],
            },
            ensure_ascii=False,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
