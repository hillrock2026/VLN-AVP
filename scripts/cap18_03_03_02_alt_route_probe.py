#!/usr/bin/env python3
"""CAP-18.03-03-02: extract the real bidirectional route for legal target cee8.

Runs the production scene-derived approach planner with the bidirectional
search and saves every K_ (search-found) candidate plus the full primitive /
gear / swept-path evidence.  Read-only CARLA boundary verification only.
"""

from __future__ import annotations

import json
import math
import sys
from dataclasses import replace
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import carla  # noqa: E402

import cap18_03_02_02_route_discovery as rr  # noqa: E402
from vln.carla.parking_target_discovery import scene_identity_for_model  # noqa: E402
from vln.carla.scene_approach_planning import (  # noqa: E402
    derive_approach_endpoints,
    plan_scene_approach,
)
from vln.carla.scene_derived_planning import (  # noqa: E402
    _approach_scene_from_input,
    build_scene_derived_planning_input,
)
from vln.carla.scene_geometry import load_scene_geometry  # noqa: E402
from vln.carla.scene_route_discovery import (  # noqa: E402
    _record_from_metadata,
    bind_discovered_target,
)
from vln.carla.joint_parking import (  # noqa: E402
    JointParkingPlan,
    JointPlanningStatus,
    candidate_from_evaluation,
)
from vln.carla.connector_assessment import (  # noqa: E402
    ConnectorEvidenceContext,
    assess_joint_plan,
)
from vln.skills import (  # noqa: E402
    CompositionRequest,
    JointCandidateEvidence,
    ParkingTaskSpec,
    PlanningEvidence,
    SceneFacts,
    SkillComposer,
    SkillGraphValidator,
    TaskConstraints,
    build_default_registry,
)
from vln.carla.scene_snapshot import load_scene_snapshot  # noqa: E402

TASK_ID = "CAP-18.03-03-02"
TARGET_ID = "target:cee87e8c7a1ba6b5bb4374a8"
OUT_DIR = REPO_ROOT / "artifacts/cap-18-03-03-02/alternative_route"


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    snapshot = load_scene_snapshot(
        REPO_ROOT / "artifacts/cap-18-03-02-02/scene_snapshot.json"
    )
    ego = rr._ego_observation(snapshot, snapshot.timestamp_utc)
    occupancy = rr._load_occupancy(
        REPO_ROOT / "artifacts/cap-18-03-02-02/occupancy_merged.json"
    )
    model = load_scene_geometry(
        REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_geometry_model.json"
    )
    canonical = scene_identity_for_model(model)
    occupancy = replace(occupancy, scene_id=canonical.scene_id)
    records = [
        _record_from_metadata(item)
        for item in json.loads(
            (REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_inventory.json").read_text(
                encoding="utf-8"
            )
        )["successor_inventory"]["records"]
    ]
    record = next(item for item in records if item.target_id == TARGET_ID)
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(30.0)
    world = client.get_world()
    binding = bind_discovered_target(
        record=record,
        model=model,
        occupancy=occupancy.to_runtime_snapshot(),
        world=world,
        carla_module=carla,
        scene_id=canonical.scene_id,
        observation_id=occupancy.source_run_id,
        frame=occupancy.frame_after,
        timestamp_utc=occupancy.captured_at_utc,
        floor_z_m=float(model.floor_levels[0].z_m),
    )
    if binding.status != "BOUND":
        raise RuntimeError(f"target binding failed: {binding.status} {binding.reasons}")
    planning_input = build_scene_derived_planning_input(
        binding.geometry_result,
        ego.to_vehicle_start(),
        occupancy.to_cell_grid(),
        evidence_dir="live",
        scene_id=canonical.scene_id,
    )
    scene = _approach_scene_from_input(planning_input)
    endpoints = derive_approach_endpoints(scene)
    plan = plan_scene_approach(
        scene,
        max_endpoints=len(endpoints),
        max_candidates=40,
        store_poses=True,
        topology_search=True,
        endpoints=endpoints,
        bidirectional=True,
    )
    k_records = []
    route = None
    for evaluation in plan.evaluations:
        candidate_id = str(evaluation.get("candidate_id"))
        if not candidate_id.startswith("K_"):
            continue
        record_k = {
            "candidate_id": candidate_id,
            "endpoint_id": evaluation.get("endpoint_id"),
            "classification": evaluation.get("classification"),
            "blocking_reasons": evaluation.get("blocking_reasons"),
            "evaluator_classification": evaluation.get("evaluator_classification"),
            "evaluator_hard_failures": evaluation.get("evaluator_hard_failures"),
            "known_obstacle_pose_count": evaluation.get("known_obstacle_pose_count"),
            "unknown_pose_count": evaluation.get("unknown_pose_count"),
            "outside_coverage_pose_count": evaluation.get("outside_coverage_pose_count"),
            "path_length_m": evaluation.get("path_length_m"),
            "max_required_steer_deg": evaluation.get("max_required_steer_deg"),
            "gear_transitions": evaluation.get("gear_transitions"),
            "reverse_segment_count": evaluation.get("reverse_segment_count"),
            "reverse_length_m": evaluation.get("reverse_length_m"),
            "motion_directions": evaluation.get("motion_directions"),
            "cusp_poses": evaluation.get("cusp_poses"),
            "forward_only": evaluation.get("forward_only"),
            "primitive_sequence": evaluation.get("primitive_sequence"),
            "execution_gears": evaluation.get("execution_gears"),
            "alignment": (
                evaluation.get("downstream") or {}
            ).get("connector_to_alignment"),
            "entry": (
                (evaluation.get("downstream") or {}).get("alignment_to_entry")
                or (evaluation.get("downstream") or {}).get("entry")
            ),
            "downstream": evaluation.get("downstream"),
        }
        k_records.append(record_k)
        if route is None:
            route = record_k
    assessment_metadata = None
    reverse_route = next(
        (item for item in k_records if item["gear_transitions"] > 0),
        None,
    )
    if reverse_route is not None:
        target_object = planning_input.alignment_target
        endpoint_by_id = {item.endpoint_id: item for item in endpoints}
        reverse_eval = next(
            item
            for item in plan.evaluations
            if item.get("candidate_id") == reverse_route["candidate_id"]
        )
        joint_candidate = candidate_from_evaluation(
            reverse_eval,
            start=planning_input.start,
            endpoint=endpoint_by_id[reverse_route["endpoint_id"]],
            target=target_object,
        )
        joint_plan = JointParkingPlan(
            status=JointPlanningStatus.INFEASIBLE,
            scene_id=canonical.scene_id,
            target_id=TARGET_ID,
            start_pose=planning_input.start,
            selected=None,
            candidates=(joint_candidate,),
            reasons=("PENDING_BOUNDARY_VERIFICATION",),
        )
        evidence = ConnectorEvidenceContext(
            scene_id=canonical.scene_id,
            observation_id=f"{canonical.scene_id}:occupancy",
            frame=occupancy.frame_after,
            captured_at_utc=occupancy.captured_at_utc,
            source=occupancy.source,
            freshness="FRESH",
            max_age_s=None,
            target_identity={
                "target_id": TARGET_ID,
                "candidate_id": record.source_candidate_id,
            },
        )
        assessment = assess_joint_plan(
            joint_plan,
            inputs=planning_input.inputs,
            evidence=evidence,
            target_identity={
                "target_id": TARGET_ID,
                "candidate_id": record.source_candidate_id,
            },
            generation_round=1,
        )
        assessment_metadata = assessment.to_metadata()
        (OUT_DIR / "joint_assessment.json").write_text(
            json.dumps(assessment_metadata, indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        candidate_metadata = joint_candidate.to_metadata()
        evidence_joint = JointCandidateEvidence(
            candidate_id=candidate_metadata["candidate_id"],
            feasible=bool(candidate_metadata["feasible"]),
            start_pose=candidate_metadata["start_pose"],
            connector=candidate_metadata["connector"],
            staging_pose=candidate_metadata["staging_pose"],
            approach=candidate_metadata["approach"],
            alignment=candidate_metadata["alignment"],
            entry=candidate_metadata["entry"],
            rejection_reasons=tuple(candidate_metadata["rejection_reasons"]),
            soft_costs=candidate_metadata["soft_costs"],
            connector_planner=candidate_metadata["connector_planner"],
            source="CAP-18.03-03-02 alternative target reverse route",
        )
        planning = PlanningEvidence(
            joint=evidence_joint,
            candidate_source=evidence_joint,
        )
        registry = build_default_registry()
        composition = SkillComposer().compose(
            CompositionRequest(
                task=ParkingTaskSpec(
                    task_id="cap18-03-03-02-alt-route",
                    target_id=TARGET_ID,
                    slot_node_id=str(
                        (record.geometry or {}).get("slot_node_id") or TARGET_ID
                    ),
                ),
                scene=SceneFacts(
                    scene_id=canonical.scene_id,
                    target_identity_verified=True,
                    occupancy_grid_available=True,
                    alignment_target_available=True,
                    measured_bay_geometry_available=True,
                    geometry_complete=True,
                    geometry_production_ready=False,
                    boundary_unverified=True,
                    direct_entry_approach=False,
                    obstacle_count=280,
                    unknown_cell_count=687,
                    aisle_width_m=4.0,
                ),
                constraints=TaskConstraints(allow_reverse=True),
                planning=planning,
            ),
            registry,
        )
        validation = (
            None
            if composition.graph is None
            else SkillGraphValidator(
                registry,
                context_types=composition.context_types,
                facts=composition.facts,
                planning=planning,
            ).validate(composition.graph)
        )
        skill_metadata = {
            "composition_status": composition.status,
            "unresolved_constraints": list(composition.unresolved_constraints),
            "evidence_gaps": list(composition.evidence_gaps),
            "selected_skills": dict(composition.selected_skills),
            "graph_gear": (
                None
                if composition.graph is None
                else dict(composition.graph.metadata.get("gear_transitions") or {})
            ),
            "validation": (
                None
                if validation is None
                else {
                    "ok": validation.ok,
                    "execution_ready": validation.execution_ready,
                    "issues": list(validation.issues),
                    "node_statuses": dict(validation.node_statuses),
                }
            ),
        }
        (OUT_DIR / "skill_composition.json").write_text(
            json.dumps(skill_metadata, indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
    summary = {
        "task_id": TASK_ID,
        "target_id": TARGET_ID,
        "target_geometry": record.geometry,
        "binding_status": binding.status,
        "endpoint_count": len(endpoints),
        "classification_counts": dict(plan.classification_counts),
        "search_telemetry": plan.search_telemetry,
        "k_candidate_count": len(k_records),
        "k_candidates": k_records,
        "reverse_route_candidate_id": (
            None if reverse_route is None else reverse_route["candidate_id"]
        ),
        "joint_assessment": (
            None
            if assessment_metadata is None
            else {
                "route_state": assessment_metadata.get("route_state"),
                "classification_counts": assessment_metadata.get(
                    "classification_counts"
                ),
                "selected_candidate_id": assessment_metadata.get(
                    "selected_candidate_id"
                ),
            }
        ),
        "skill_composition": (
            None
            if assessment_metadata is None
            else {
                "status": skill_metadata["composition_status"],
                "unresolved_constraints": skill_metadata["unresolved_constraints"],
                "validation": skill_metadata["validation"],
            }
        ),
        "safety": {
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    (OUT_DIR / "route_probe.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    if route is not None:
        (OUT_DIR / "route_candidate.json").write_text(
            json.dumps(route, indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
    print(
        json.dumps(
            {
                "k_count": len(k_records),
                "classifications": {
                    key: sum(
                        1 for item in k_records if item["classification"] == key
                    )
                    for key in sorted(
                        {item["classification"] for item in k_records}
                    )
                },
                "first": {
                    key: route.get(key)
                    for key in (
                        "candidate_id",
                        "classification",
                        "evaluator_hard_failures",
                        "gear_transitions",
                        "reverse_segment_count",
                        "motion_directions",
                    )
                }
                if route
                else None,
                "telemetry": plan.search_telemetry,
            },
            indent=1,
            ensure_ascii=False,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())