"""CAP-SIM-LOOP-13-WP3-A offline replay on the saved WP2-B real scene.

Read-only consumption of:
  artifacts/cap-sim-loop-13-wp2-b/run-20261219T115740Z/

It performs two offline checks:
1. Target selection replay with the real visual/occupancy evidence and the
   validated live dynamic-actor evidence (plus a bay-11 counterfactual and a
   tampered-digest fail-closed probe).
2. Entry candidate generation replay on the real scene geometry with the
   production Entry route selector, the historical steering evidence labeled
   OFFLINE_REPLAY (never live), and the production dynamic obstacle constraint.

No CARLA, Kernel, model call or vehicle motion is used.
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import math
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Sequence

from vln.carla.auto_task_understanding import (
    ELIGIBLE_FOR_VERIFICATION,
    CandidateTaskGrounding,
    load_autonomous_parking_task,
)
from vln.carla.automatic_target_grounding import (
    ProductionIdentityMapping,
    ground_targets,
)
from vln.carla.bidirectional_staging_discovery import (
    discover_bidirectional_staging_pose,
)
from vln.carla.dynamic_obstacle_constraint import build_dynamic_obstacle_constraint
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_OFFLINE,
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS, build_bay03_entry_route
from vln.carla.live_planning import (
    derive_live_bay_identities,
    qualified_identity_mappings,
)
from vln.carla.parking_entities import bay_entity
from vln.carla.parking_geometry import Footprint
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.reverse_staging_profile import load_reverse_staging_profile
from vln.carla.runtime_scene_state import load_runtime_scene_state
from vln.carla.scene_constraints import (
    ENTRY_FEASIBILITY_NOT_EVALUATED,
    TARGET_BINDING_NOT_BOUND,
    CandidateConstraint,
    load_scene_constraints,
)
from vln.carla.underground_carpark_parking import (
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.nav.binding_recovery import (
    TargetIdentityObservation,
    TargetOccupancyEvidence,
)
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import (
    ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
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


def _rebuild_evidence(run_dir: Path):
    all_evidence = _read_json(
        run_dir
        / "target_binding"
        / "live_grounding"
        / "all_evidence.json"
    )
    acquisitions = _read_json(
        run_dir
        / "target_binding"
        / "targeted_observation"
        / "acquisitions.json"
    )
    evidence_dicts = list(all_evidence["normal_evidence"]) + list(
        all_evidence["recovery_evidence"]
    )
    identity_dicts = list(all_evidence["identity_observations"])
    for item in acquisitions.get("acquisitions", ()):
        if item.get("status") == "ACQUIRED" and item.get("evidence"):
            evidence_dicts.append(item["evidence"])
        if item.get("status") == "ACQUIRED" and item.get("identity"):
            identity_dicts.append(item["identity"])
    ev_fields = {f.name for f in dataclasses.fields(TargetOccupancyEvidence)}
    id_fields = {f.name for f in dataclasses.fields(TargetIdentityObservation)}
    evidence = tuple(
        TargetOccupancyEvidence(
            **{key: value for key, value in payload.items() if key in ev_fields}
        )
        for payload in evidence_dicts
    )
    identities = tuple(
        TargetIdentityObservation(
            **{key: value for key, value in payload.items() if key in id_fields}
        )
        for payload in identity_dicts
    )
    return evidence, identities


def _bay11_candidate(constraints) -> CandidateConstraint:
    entity = bay_entity("bay11")
    xs = [float(p[0]) for p in entity.polygon]
    ys = [float(p[1]) for p in entity.polygon]
    return CandidateConstraint(
        constraint_candidate_key="offline-counterfactual:bay11",
        original_candidate_id="offline-counterfactual:bay11",
        level_id=constraints.candidates[0].level_id,
        candidate_status="DISCOVERED",
        center_world_m=(entity.center[0], entity.center[1], 0.0),
        heading_deg=0.0,
        length_m=10.4,
        width_m=2.5,
        polygon_xy_m=entity.polygon,
        supported_sides=(),
        supported_side_count=0,
        physical_support_count=0,
        open_side="left",
        boundary_object_ids=(),
        source_object_ids=(),
        source_snapshot_id=constraints.snapshot_id,
        source_model_id=constraints.model_id,
        approach=None,
        geometry_evidence=(),
        uncertainty=(),
        not_occupancy_note="offline counterfactual bay geometry from registered entity",
        occupancy_status="UNKNOWN",
        target_binding_status=TARGET_BINDING_NOT_BOUND,
        entry_feasibility_status=ENTRY_FEASIBILITY_NOT_EVALUATED,
        is_effective_constraint_candidate=True,
        is_executable_maneuver=False,
    )


def _target_replay(run_dir: Path) -> dict:
    task = load_autonomous_parking_task(run_dir / "live_parking_task.json")
    constraints = load_scene_constraints(
        run_dir / "graph" / "live_scene_constraints.json"
    )
    runtime = load_runtime_scene_state(
        run_dir / "graph" / "live_runtime_state.json"
    )
    evidence, identities = _rebuild_evidence(run_dir)
    scene_input = _read_json(run_dir / "live_scene_geometry_input.json")
    constraint = build_dynamic_obstacle_constraint(scene_input)
    mappings = qualified_identity_mappings(
        derive_live_bay_identities(constraints)
    )
    current_frame = max(item.frame_id for item in evidence)
    grounding = ground_targets(
        task,
        constraints,
        runtime,
        identity_mappings=mappings,
        occupancy_evidence=evidence,
        identity_observations=identities,
        current_frame=current_frame,
        min_views=2,
        dynamic_obstacle_constraint=constraint,
    )
    selected_item = grounding.candidate(grounding.selected_candidate_key)
    saved = _read_json(
        run_dir / "graph" / "live_grounding_after_reobserve.json"
    )
    dynamic = selected_item.occupancy_evidence["dynamic"]

    bay11 = _bay11_candidate(constraints)
    new_candidates = constraints.candidates + (bay11,)
    cf_constraints = replace(
        constraints,
        candidates=new_candidates,
        candidate_status_counts={
            status: sum(
                1 for item in new_candidates if item.candidate_status == status
            )
            for status in ("DISCOVERED", "PARTIAL", "UNKNOWN", "REJECTED")
        },
    )
    cf_task = replace(
        task,
        candidate_grounding=task.candidate_grounding
        + (
            CandidateTaskGrounding(
                constraint_candidate_key=bay11.constraint_candidate_key,
                original_candidate_id=bay11.original_candidate_id,
                level_id=bay11.level_id,
                candidate_status=bay11.candidate_status,
                eligibility=ELIGIBLE_FOR_VERIFICATION,
                occupancy_status="UNKNOWN",
                tested_query_status="UNKNOWN",
                coverage_status="FULL",
                conflict=False,
                floor_match=None,
                side_match=True,
                vehicle_size_match=True,
                entry_side_match=None,
                runtime_association_status=None,
                reasons=(),
            ),
        ),
    )
    cf_mappings = mappings + (
        ProductionIdentityMapping(
            constraint_candidate_key=bay11.constraint_candidate_key,
            bay_id="bay11",
            slot_node_id="bay11_slot",
            source="offline counterfactual mapping",
            evidence_ref="offline-counterfactual:bay11",
        ),
    )
    cf = ground_targets(
        cf_task,
        cf_constraints,
        runtime,
        identity_mappings=cf_mappings,
        occupancy_evidence=evidence,
        identity_observations=identities,
        current_frame=current_frame,
        min_views=2,
        dynamic_obstacle_constraint=constraint,
    )
    bay11_item = cf.candidate(bay11.constraint_candidate_key)

    tampered = dict(scene_input)
    attribution = dict(scene_input["dynamic_actor_to_cell_attribution"])
    attribution["digest"] = "0" * 64
    tampered["dynamic_actor_to_cell_attribution"] = attribution
    tampered["dynamic_attribution_evidence_digest"] = "0" * 64
    tampered_constraint = build_dynamic_obstacle_constraint(tampered)
    fail_closed = ground_targets(
        task,
        constraints,
        runtime,
        identity_mappings=mappings,
        occupancy_evidence=evidence,
        identity_observations=identities,
        current_frame=current_frame,
        min_views=2,
        dynamic_obstacle_constraint=tampered_constraint,
    )
    fail_closed_selected = (
        None
        if fail_closed.selected_candidate_key is None
        else fail_closed.candidate(fail_closed.selected_candidate_key)
    )
    return {
        "saved_baseline": {
            "grounding_status": saved["grounding_status"],
            "selected_bay_id": saved["selected_bay_id"],
            "occupancy_counts": saved["occupancy_counts"],
            "blocking_reasons": saved["blocking_reasons"],
        },
        "replay_with_dynamic_evidence": {
            "grounding_status": grounding.grounding_status,
            "planning_readiness": grounding.planning_readiness,
            "selected_bay_id": grounding.selected_bay_id,
            "selected_slot_node_id": grounding.selected_slot_node_id,
            "occupancy_counts": dict(grounding.occupancy_counts),
            "blocking_reasons": list(grounding.blocking_reasons),
            "selected_occupancy_status": selected_item.occupancy_status,
            "selected_dynamic": {
                "status": dynamic.get("status"),
                "evidence_digest": dynamic.get("evidence_digest"),
                "frame_provenance_status": dynamic.get("frame_provenance_status"),
                "checked_actor_ids": dynamic.get("checked_actor_ids"),
                "matched_actor_ids": dynamic.get("matched_actor_ids"),
                "min_clearance_m": dynamic.get("min_clearance_m"),
                "evidence_ids": dynamic.get("evidence_ids"),
                "aabb_only_overlap_actor_ids": dynamic.get(
                    "aabb_only_overlap_actor_ids"
                ),
            },
            "provenance_dynamic": grounding.provenance.get(
                "dynamic_obstacle_evidence"
            ),
        },
        "counterfactual_bay11": {
            "occupancy_status": bay11_item.occupancy_status,
            "target_qualified": bay11_item.target_qualified,
            "blocking_reasons": list(bay11_item.blocking_reasons),
            "dynamic": bay11_item.occupancy_evidence.get("dynamic"),
            "selected_bay_id_with_bay11_present": cf.selected_bay_id,
        },
        "tampered_dynamic_digest_fail_closed": {
            "constraint_trusted": bool(tampered_constraint.trusted),
            "grounding_status": fail_closed.grounding_status,
            "selected_bay_id": fail_closed.selected_bay_id,
            "blocking_reasons": list(fail_closed.blocking_reasons),
            "selected_occupancy_status": (
                None
                if fail_closed_selected is None
                else fail_closed_selected.occupancy_status
            ),
        },
    }


def _trajectory_signature(candidate: Mapping[str, Any]) -> str:
    payload = {
        "pose_key": candidate.get("pose_key"),
        "direction_class": candidate.get("direction_class"),
        "topology": candidate.get("topology"),
        "primitive_sequence": candidate.get("primitive_sequence"),
        "endpoint": candidate.get("endpoint"),
        "path_length_m": candidate.get("path_length_m"),
    }
    return hashlib.sha256(
        json.dumps(
            payload, sort_keys=True, separators=(",", ":"), ensure_ascii=False
        ).encode("utf-8")
    ).hexdigest()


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
    target_pose = (float(PARKING_SLOT_XY[0]), float(PARKING_SLOT_XY[1]))
    target_heading = float(PARKING_SLOT_HEADING_RAD)
    entry_xy = tuple(float(v) for v in target_bay["entry_xy"])
    bay_polygon = tuple(
        (float(point[0]), float(point[1]))
        for point in target_bay["bay_polygon"]
    )
    tolerances = EntryTolerances()
    budget = EntryBudget()
    boundary_clearance = float(
        (target_bay.get("tolerances") or {}).get(
            "boundary_clearance_m", tolerances.boundary_clearance_m
        )
    )
    constraint = build_dynamic_obstacle_constraint(scene_input)
    expectation = SteeringEvidenceExpectation(
        vehicle_id=PRODUCTION_CLOSED_LOOP_EVIDENCE.vehicle,
        map_name=PRODUCTION_CLOSED_LOOP_EVIDENCE.map_name,
    )
    forward_validity = evaluate_steering_evidence_validity(
        PRODUCTION_CLOSED_LOOP_EVIDENCE,
        mode=EVIDENCE_MODE_OFFLINE,
        expectation=expectation,
    )
    reverse_profile = load_reverse_staging_profile(REVERSE_PROFILE_DIR)
    production_route, production_audit = build_bay03_entry_route(
        task_id="wp3a-offline-replay",
        actual_pose=current_pose,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )
    now = datetime.now(timezone.utc)
    selector = ENTRY_ROUTE_SELECTORS[("bay03", "park_slot")]
    selector_calls: list[dict] = []

    def recording_selector(**kwargs: Any):
        pose = kwargs.get("actual_pose")
        entry = {
            "start_pose": [round(float(v), 6) for v in pose]
            if isinstance(pose, (list, tuple)) and len(pose) == 3
            else None
        }
        route, audit = selector(**kwargs)
        selection = (audit or {}).get("candidate_selection") or {}
        entry.update(
            {
                "status": selection.get("status"),
                "selected_candidate_id": selection.get("selected_candidate_id"),
                "execution_ready": bool((audit or {}).get("execution_ready")),
                "audit_ok": (audit or {}).get("ok"),
                "audit_reasons": list((audit or {}).get("reasons") or ())[:8],
            }
        )
        selector_calls.append(entry)
        return route, audit

    discovery = discover_bidirectional_staging_pose(
        task_id="wp3a-offline-replay",
        current_pose=current_pose,
        production_route=production_route,
        entry_xy=entry_xy,
        target_pose=target_pose,
        target_heading_rad=target_heading,
        bay_polygon=bay_polygon,
        footprint=footprint,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        boundary_clearance_m=boundary_clearance,
        closed_loop_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_expectation=expectation,
        evidence_validity=forward_validity,
        entry_route_selector=recording_selector,
        entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
        alignment_reference_xy=tuple(
            float(v) for v in target_bay["reference_xy"]
        ),
        alignment_reference_heading_rad=float(
            target_bay["reference_heading_rad"]
        ),
        lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
        longitudinal_offsets=ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
        heading_offsets_deg=ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
        region_y_min=float(target_bay["region"]["y_min"]),
        region_y_max=float(target_bay["region"]["y_max"]),
        max_poses=max_poses,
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
    candidates = discovery.get("candidates") or []
    signatures = [_trajectory_signature(candidate) for candidate in candidates]
    summary_candidates = []
    for candidate, signature in zip(candidates, signatures):
        entry = candidate.get("entry_evaluation") or {}
        dynamic_check = entry.get("dynamic_obstacle_check") or {}
        check = candidate.get("dynamic_obstacle_check") or {}
        summary_candidates.append(
            {
                "candidate_id": candidate.get("candidate_id"),
                "trajectory_signature": signature,
                "pose": candidate.get("pose"),
                "staging_family": candidate.get("staging_family"),
                "direction_class": candidate.get("direction_class"),
                "topology": candidate.get("topology"),
                "status": candidate.get("status"),
                "disposition": candidate.get("disposition"),
                "execution_ready": candidate.get("execution_ready"),
                "path_length_m": candidate.get("path_length_m"),
                "required_steer_deg": entry.get("required_steer_deg"),
                "start_heading_error_deg": (
                    entry.get("start_existing_compatibility") or {}
                ).get("start_heading_error_deg"),
                "entry_status": entry.get("status"),
                "entry_reasons": list(entry.get("reasons") or ())[:12],
                "dynamic_obstacle_rejection_reasons": list(
                    candidate.get("dynamic_obstacle_rejection_reasons") or ()
                ),
                "entry_dynamic_obstacle_check": {
                    "status": dynamic_check.get("status"),
                    "conflicting_actor_ids": dynamic_check.get(
                        "conflicting_actor_ids"
                    ),
                    "min_clearance_m": dynamic_check.get("min_clearance_m"),
                    "reasons": list(dynamic_check.get("reasons") or ()),
                },
                "restaging_dynamic_obstacle_check": {
                    "status": check.get("status"),
                    "conflicting_actor_ids": check.get("conflicting_actor_ids"),
                },
                "entry_kinematic_precheck": candidate.get(
                    "entry_kinematic_precheck"
                ),
                "dynamically_rejected": any(
                    str(reason).startswith("dynamic_obstacle")
                    for reason in entry.get("reasons") or ()
                ),
                "steering_rejected": any(
                    "steer" in str(reason) for reason in entry.get("reasons") or ()
                ),
                "heading_rejected": any(
                    "heading" in str(reason) for reason in entry.get("reasons") or ()
                ),
            }
        )
    direction_counts = dict(discovery.get("direction_counts") or {})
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
                "entry_kinematic_precheck": row.get("entry_kinematic_precheck"),
                "candidate_counts": row.get("candidate_counts"),
                "reverse_maneuver_generation": row.get(
                    "reverse_maneuver_generation"
                ),
            }
        )
    return {
        "inputs": {
            "scene_input_digest": control_digest(scene_input),
            "obstacle_point_count": len(obstacle_points),
            "target_bay_id": target_bay.get("bay_id"),
            "target_slot_node_id": target_bay.get("slot_node_id"),
            "current_pose": list(current_pose),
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
                discovery.get("reverse_profile_use", {}).get("usable")
            ),
            "reverse_profile_production_fresh": bool(
                discovery.get("reverse_profile_use", {}).get("production_fresh")
            ),
            "dynamic_constraint_trusted": bool(
                constraint is not None and constraint.trusted
            ),
            "dynamic_constraint_evidence_digest": (
                None if constraint is None else constraint.evidence_digest
            ),
            "max_poses": int(max_poses),
        },
        "discovery": {
            "status": discovery.get("status"),
            "decision": discovery.get("decision"),
            "termination_reason": discovery.get("termination_reason"),
            "candidate_count": len(candidates),
            "direction_counts": direction_counts,
            "unique_trajectory_signatures": len(set(signatures)),
            "pose_disposition_count": len(pose_dispositions),
            "pose_dispositions": pose_dispositions,
            "selected": (
                None
                if discovery.get("selected") is None
                else discovery["selected"].get("candidate_id")
            ),
            "search_bounds": discovery.get("search_bounds"),
            "dynamic_consumption": discovery.get("dynamic_obstacle_constraint"),
            "elapsed_s": discovery.get("elapsed_s"),
            "non_claims": discovery.get("non_claims"),
        },
        "selector_calls": selector_calls,
        "candidates": summary_candidates,
    }


def control_digest(payload: Mapping[str, Any]) -> str:
    from vln.carla.dynamic_hit_attribution import canonical_json_bytes

    return hashlib.sha256(canonical_json_bytes(payload)).hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", default=str(DEFAULT_RUN_DIR))
    parser.add_argument("--max-poses", type=int, default=5)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    run_dir = Path(args.run_dir).resolve()
    target = _target_replay(run_dir)
    entry = _entry_replay(run_dir, max_poses=int(args.max_poses))
    payload = {
        "schema": "vln.cap_sim_loop_13_wp3a.real_scene_offline_replay.v1",
        "label": "OFFLINE_REPLAY_REAL_WP2B_SCENE_EVIDENCE_NO_MOTION",
        "run_dir": str(run_dir),
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "live_execution_claim": False,
        "non_claims": [
            "Offline replay only; no CARLA, Agent-Kernel session, permit or vehicle motion.",
            "Historical forward/reverse steering evidence is labeled offline replay and is never promoted to live eligibility.",
            "Offline success is not online freshness or online execution proof.",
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
        out_dir = REPO_ROOT / "artifacts" / "cap-sim-loop-13-wp3a" / f"run-{stamp}"
        out_dir.mkdir(parents=True, exist_ok=False)
        out_path = out_dir / "replay.json"
        out_path.write_text(
            json.dumps(payload, indent=1, ensure_ascii=False),
            encoding="utf-8",
        )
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
                "bay11_counterfactual_occupancy": target["counterfactual_bay11"][
                    "occupancy_status"
                ],
                "entry_status": entry["discovery"]["status"],
                "entry_decision": entry["discovery"]["decision"],
                "entry_candidates": entry["discovery"]["candidate_count"],
                "entry_poses": entry["discovery"]["pose_disposition_count"],
            },
            ensure_ascii=False,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
