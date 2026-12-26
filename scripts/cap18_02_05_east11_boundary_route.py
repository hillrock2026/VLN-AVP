#!/usr/bin/env python3
"""CAP-18.02-05: east11 boundary verification + complete joint route planning.

Static only: one Ego is spawned and held at a measured east11 pose. No control,
Kernel session, permit or ``parking.move`` is created. The runner re-observes
RGB/depth/occupancy, verifies physical boundary support with real raycasts,
then feeds the fresh evidence into the existing production regeneration/joint
planner and SkillGraph integration.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import carla  # noqa: E402

import cap17_02_01_scene_adaptive as cap17  # noqa: E402
import cap18_02_04_east11_evidence as live04  # noqa: E402
from vln.carla.boundary_semantics import (  # noqa: E402
    classify_boundary_semantics,
    semantics_to_boundary_specs,
)
from vln.carla.boundary_verification import verify_boundary_support  # noqa: E402
from vln.carla.live_planning import capture_live_occupancy  # noqa: E402
from vln.carla.occupancy_unknown_analysis import (  # noqa: E402
    analyze_unknown_cells,
    assess_occupancy_freshness,
)
from vln.carla.parking_target_descriptor import (  # noqa: E402
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_UNKNOWN,
)
from vln.carla.rejection_regeneration import (  # noqa: E402
    plan_rejection_driven_regeneration,
)
from vln.carla.runtime_occupancy import ObservationView  # noqa: E402
from vln.carla.scene_adaptive_planning import (  # noqa: E402
    EgoObservation,
    OccupancyEvidence,
    integrate_pose_conditioned_skills,
    load_measured_target_from_evidence,
)
from vln.carla.scene_identity import (  # noqa: E402
    build_canonical_scene_identity,
)
from vln.carla.scene_understanding import run_scene_understanding  # noqa: E402
from vln.carla.target_descriptor_config import (  # noqa: E402
    DEFAULT_TARGET_DESCRIPTOR_CONFIG,
    load_target_descriptor_config,
)
from vln.skills.planning import PlanningEvidence  # noqa: E402
from vln.skills.requirement_extraction import (  # noqa: E402
    assess_complete_route_feasibility,
)
from vln.skills.validator import SkillGraphValidator  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

TASK_ID = "CAP-18.02-05"
DEFAULT_OUT = REPO_ROOT / "artifacts/cap-18-02-05/east11-live"
DEFAULT_BASE_URL = "http://127.0.0.1:8100"
POSE = (-9.5016508102417, -30.500017166137695, -1.2206768587930128e-05)
FLOOR_Z = 5.79


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _readiness(
    *,
    descriptor,
    plan,
    route,
    boundary,
    occupancy_status,
    integration,
    target_occupancy,
    unknown_analysis,
):
    validation = integration.graph_validation
    checks = {} if validation is None else dict(validation.checks)
    structure_valid = bool(
        validation is not None
        and checks.get("dag")
        and checks.get("terminal_completion_gate")
        and checks.get("terminal_verification")
        and checks.get("no_authorization_claim")
    )
    selected = None if plan is None else plan.selected
    geometry_feasible = bool(selected is not None)
    route_feasible = bool(route.get("ok"))
    boundary_verified = bool(boundary.boundary_verified)
    motion_ready = bool(
        geometry_feasible
        and route_feasible
        and boundary_verified
        and descriptor.motion_ready
        and validation is not None
        and validation.execution_ready
    )
    blockers = []
    if not boundary_verified:
        blockers.append("BOUNDARY_UNVERIFIED")
    if occupancy_status == OCCUPANCY_UNKNOWN:
        blockers.append("UNKNOWN_OCCUPANCY")
    elif occupancy_status == OCCUPANCY_OCCUPIED:
        blockers.append("TARGET_OCCUPIED")
    if not geometry_feasible:
        blockers.append("NO_FEASIBLE_ENDPOINT")
    if not route_feasible:
        blockers.extend(route.get("reasons") or ("ROUTE_FEASIBILITY_NOT_ESTABLISHED",))
    if validation is None or not validation.execution_ready:
        blockers.append("GRAPH_NOT_EXECUTABLE")
    return {
        "STRUCTURE_VALID": structure_valid,
        "GEOMETRY_FEASIBLE": geometry_feasible,
        "ROUTE_FEASIBLE": route_feasible,
        "MOTION_READY": motion_ready,
        "GRAPH_EXECUTION_READY": bool(
            validation is not None and validation.execution_ready
        ),
        "boundary_verified": boundary_verified,
        "boundary_status": boundary.status,
        "entry_status": boundary.entry_status,
        "planning_ready": descriptor.planning_ready,
        "geometry_production_ready": descriptor.geometry_production_ready,
        "descriptor_motion_ready": descriptor.motion_ready,
        "occupancy_status": occupancy_status,
        "target_bay_occupancy_status": target_occupancy["target_bay"]["status"],
        "target_bay_occupancy_counts": target_occupancy["target_bay"]["status_counts"],
        "adjacent_occupancy_counts": target_occupancy["adjacent_2m"]["status_counts"],
        "unknown_total": unknown_analysis["unknown_total"],
        "unknown_scope_counts": unknown_analysis["scope_counts"],
        "unknown_cause_counts": unknown_analysis["cause_counts"],
        "unknown_on_swept_path": unknown_analysis["swept_path_unknown"],
        "route": route,
        "blockers": list(dict.fromkeys(blockers)),
        "note": "static observation and planning only; no execution authority",
    }


def _refresh_stationary_ego(world, ego, *, map_name, initial_state):
    """Re-read the same stationary Ego immediately before route planning.

    The occupancy/boundary capture takes minutes; the Ego is never commanded,
    so a frame-fresh read of the same actor is used for route evidence. Any
    position drift above 0.05 m fails closed.
    """

    deadline = time.time() + 20.0
    state = None
    while time.time() < deadline:
        snapshot = world.get_snapshot()
        state = EgoObservation.from_actor(
            ego,
            map_name=map_name,
            frame=int(snapshot.frame),
            role_name="vln_cap180205_static_ego",
        )
        if state.stopped:
            break
        time.sleep(0.10)
    if state is None or not state.stopped:
        raise RuntimeError("Ego is not stopped at route-planning time")
    drift = math.hypot(state.x - initial_state.x, state.y - initial_state.y)
    if drift > 0.05:
        raise RuntimeError(f"stationary Ego drifted {drift:.3f} m before planning")
    return state


def run(*, host, port, out_dir, base_url, max_new_tokens, timeout_s):
    config = load_target_descriptor_config(DEFAULT_TARGET_DESCRIPTOR_CONFIG)
    descriptor = config.descriptor
    target = load_measured_target_from_evidence(
        config.bay_geometry_path,
        config.entry_plan_path,
        registration_id=config.registration_id,
        measured_at_utc="2026-11-29T00:00:00+00:00",
        instruction_terms=config.instruction_terms,
        candidate_id=config.candidate_id,
    )
    out_dir.mkdir(parents=True, exist_ok=True)
    client = carla.Client(host, port)
    client.set_timeout(60.0)
    world = client.get_world()
    map_name = str(world.get_map().name)
    if map_name != config.map_name:
        raise RuntimeError(f"map {map_name!r} does not match descriptor")
    result = {
        "task_id": TASK_ID,
        "started_utc": _utc_now(),
        "map_name": map_name,
        "target": {
            "bay_id": config.target_id,
            "slot_node_id": config.slot_node_id,
            "registration_id": config.registration_id,
        },
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "set_transform": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "status": None,
        "error": None,
    }
    actors_before = {int(actor.id) for actor in world.get_actors()}
    ego = None
    try:
        ego, _, trial = live04._spawn_stationary_ego(world, POSE, "cap18-02-05-e1")
        deadline = time.time() + 20.0
        ego_state = None
        while time.time() < deadline:
            snapshot = world.get_snapshot()
            ego_state = EgoObservation.from_actor(
                ego,
                map_name=map_name,
                frame=int(snapshot.frame),
                role_name="vln_cap180205_static_ego",
            )
            if ego_state.stopped:
                break
            time.sleep(0.10)
        if ego_state is None or not ego_state.stopped:
            raise RuntimeError(
                "stationary Ego did not settle below the stopped threshold"
            )
        live04._write_json(out_dir / "ego_state.json", ego_state.to_metadata())
        result["ego"] = {
            "actor_id": int(ego.id),
            "pose": ego_state.to_metadata()["pose"],
            "speed_mps": ego_state.speed_mps,
        }

        images = cap17._capture_ego_views(world, ego, out_dir, trial["views"])
        depth = live04._capture_depth_views(world, ego, out_dir, trial["views"])
        result["rgb"] = [image.to_metadata() for image in images]
        result["depth"] = list(depth)
        snapshot = world.get_snapshot()

        identity = build_canonical_scene_identity(
            map_name=map_name,
            ego_actor_id=int(ego.id),
            run_token=f"{int(time.time())}",
        )
        scene_id = identity.scene_id
        capture = capture_live_occupancy(
            world,
            carla,
            target=SimpleNamespace(footprint=target.bay.footprint),
            scene_id=scene_id,
            run_id=f"cap18-02-05-{int(time.time())}",
            timestamp_utc=_utc_now(),
            ego_x=ego_state.x,
            ego_y=ego_state.y,
            ego_yaw_rad=ego_state.yaw_rad,
            polygon=config.live_region_polygon,
            ground_top_m=live04.OCC_GROUND_TOP_M,
            body_bottom_m=live04.OCC_BODY_BOTTOM_M,
            body_top_m=live04.OCC_BODY_TOP_M,
            resolution_m=live04.OCC_RESOLUTION_M,
            margin_m=0.2,
            sample_step_m=live04.OCC_SAMPLE_STEP_M,
            max_cells=live04.OCC_MAX_CELLS,
            ego_actor_id=int(ego.id),
        )
        capture_completed_at = _utc_now()
        live04._write_json(out_dir / "occupancy_capture.json", capture.to_dict())
        view = ObservationView(
            observation_id=f"{scene_id}:occupancy:{capture.frame_after}",
            source="vln.carla.live_planning:capture_live_occupancy",
            timestamp_utc=capture.captured_at_utc,
            coverage_bounds_m=tuple(capture.grid.coverage_bounds),
            cell_count=len(capture.grid.statuses),
            viewpoint_xy_m=(ego_state.x, ego_state.y),
            viewpoint_yaw_deg=ego_state.yaw_deg,
        )
        occupancy = OccupancyEvidence.from_cell_grid(
            capture.grid,
            scene_id=scene_id,
            captured_at_utc=capture.captured_at_utc,
            source_run_id=f"{scene_id}:{capture.frame_after}",
            frame_before=capture.frame_before,
            frame_after=capture.frame_after,
            source="vln.carla.live_planning:capture_live_occupancy",
            views=(view,),
            evidence_refs=(
                f"occupancy_capture:{capture.frame_before}-{capture.frame_after}",
            ),
        )
        occupancy.save(out_dir / "occupancy.json")
        occupancy_payload = json.loads(
            (out_dir / "occupancy.json").read_text(encoding="utf-8")
        )
        occupancy_status = (
            OCCUPANCY_UNKNOWN
            if occupancy.unknown_cell_count > 0
            else (
                OCCUPANCY_OCCUPIED
                if occupancy.occupied_cell_count > 0
                else OCCUPANCY_CLEAR_AT_TESTED_QUERY
            )
        )
        freshness = assess_occupancy_freshness(
            capture_completed_at, max_age_s=120.0
        )
        freshness["capture_started_at_utc"] = capture.captured_at_utc
        freshness["capture_completed_at_utc"] = capture_completed_at
        if not freshness["fresh"]:
            raise RuntimeError(
                f"occupancy evidence is not fresh: {freshness['reason']} "
                f"age={freshness['age_s']}s"
            )
        result["occupancy_freshness"] = freshness
        target_occupancy = live04._target_occupancy_summary(
            occupancy_payload, descriptor
        )
        live04._write_json(out_dir / "target_occupancy.json", target_occupancy)
        result["occupancy"] = {
            "status": occupancy_status,
            "frame_before": capture.frame_before,
            "frame_after": capture.frame_after,
            "captured_at_utc": capture.captured_at_utc,
            "capture_completed_at_utc": capture_completed_at,
            "freshness": freshness,
            "clear_cell_count": occupancy.clear_cell_count,
            "occupied_cell_count": occupancy.occupied_cell_count,
            "unknown_cell_count": occupancy.unknown_cell_count,
            "coverage_xy_m": [round(v, 6) for v in occupancy.coverage_bounds],
            "target_region": target_occupancy,
        }

        boundary_timestamp = _utc_now()
        boundary = verify_boundary_support(
            world,
            carla,
            bay_id=target.bay.bay_id,
            slot_node_id=target.bay.slot_node_id,
            polygon=target.bay.slot_polygon,
            entry_xy=target.alignment_target.entry_xy,
            floor_z_m=FLOOR_Z,
            timestamp_utc=boundary_timestamp,
            frame=int(world.get_snapshot().frame),
        )
        live04._write_json(out_dir / "boundary_verification.json", boundary.to_metadata())
        planning_ego = _refresh_stationary_ego(
            world,
            ego,
            map_name=map_name,
            initial_state=ego_state,
        )
        result["planning_ego"] = {
            "pose": planning_ego.to_metadata()["pose"],
            "speed_mps": planning_ego.speed_mps,
            "frame": planning_ego.frame,
            "source": "frame-fresh read of the same stationary Ego",
        }
        semantics = classify_boundary_semantics(
            target.bay,
            target_identity={
                "bay_id": target.bay.bay_id,
                "slot_node_id": target.bay.slot_node_id,
            },
            scene_id=scene_id,
            entry_xy=target.alignment_target.entry_xy,
            boundary_verification=boundary,
            observation={
                "scene_id": scene_id,
                "observation_id": f"{scene_id}:{capture.frame_after}",
                "captured_at_utc": capture_completed_at,
                "frame": capture.frame_after,
            },
            entry_evidence={
                "legal": bool(target.entry_candidate.direction.legal),
                "evidence_refs": (
                    f"entry_candidate:{target.entry_candidate.candidate_id}",
                ),
            },
            max_age_s=120.0,
        )
        target = replace(
            target,
            bay=replace(
                target.bay,
                boundary_segments=semantics_to_boundary_specs(semantics),
            ),
            alignment_target=replace(
                target.alignment_target,
                boundary_semantics=tuple(semantics),
            ),
        )
        live04._write_json(
            out_dir / "boundary_semantics.json",
            {
                "schema": "vln.carla.boundary_semantics.v2",
                "target_identity": {
                    "bay_id": target.bay.bay_id,
                    "slot_node_id": target.bay.slot_node_id,
                },
                "scene_id": scene_id,
                "records": [item.to_metadata() for item in semantics],
            },
        )
        result["boundary"] = {
            "status": boundary.status,
            "boundary_verified": boundary.boundary_verified,
            "entry_edge_id": boundary.entry_edge_id,
            "entry_status": boundary.entry_status,
            "semantic_counts": {
                kind: sum(
                    1 for item in semantics if item.boundary_type == kind
                )
                for kind in (
                    "PHYSICAL_BOUNDARY",
                    "MARKED_BOUNDARY",
                    "OPEN_BOUNDARY",
                    "UNKNOWN_BOUNDARY",
                )
            },
            "edges": [
                {
                    "edge_id": edge.edge_id,
                    "role": edge.role,
                    "verified": edge.verified,
                    "full_support_fraction": round(edge.full_support_fraction, 4),
                    "max_unsupported_run_m": round(edge.max_unsupported_run_m, 4),
                    "reasons": list(edge.reasons),
                }
                for edge in boundary.edges
            ],
        }

        runtime_descriptor = live04._runtime_descriptor(
            descriptor,
            occupancy_status=target_occupancy["target_bay"]["status"],
            occupancy_evidence=result["occupancy"],
            captured_at=capture_completed_at,
        )
        runtime_descriptor = replace(
            runtime_descriptor,
            boundary_semantics=tuple(semantics),
        )
        if boundary.boundary_verified:
            runtime_descriptor = replace(
                runtime_descriptor,
                bay_geometry=replace(
                    runtime_descriptor.bay_geometry,
                    verified_boundary=True,
                    unresolved=tuple(
                        item
                        for item in runtime_descriptor.bay_geometry.unresolved
                        if not item.startswith(("boundary_unverified:", "no_measured_boundary_support:"))
                    ),
                    sources=tuple(
                        dict.fromkeys(
                            (
                                *runtime_descriptor.bay_geometry.sources,
                                "cap18_02_05:cast_ray_boundary_verification",
                            )
                        )
                    ),
                ),
            )
        runtime_descriptor = replace(
            runtime_descriptor,
            sources=tuple(
                dict.fromkeys(
                    (
                        *runtime_descriptor.sources,
                        f"cap18_02_05:boundary_verification:{boundary.status}",
                        f"cap18_02_05:unknown_analysis:{out_dir / 'unknown_analysis.json'}",
                    )
                )
            ),
        )
        live04._write_json(
            out_dir / "descriptor_runtime.json",
            runtime_descriptor.to_metadata(),
        )

        target_meta = cap17._target_metadata(target)
        bundle = cap17._bundle(
            scene_id=scene_id,
            target=target,
            ego=planning_ego,
            images=images,
            occupancy=occupancy,
            target_meta=target_meta,
            instruction=config.instruction,
        )
        bundle = replace(
            bundle,
            provenance={
                **dict(bundle.provenance),
                "depth_sensor": "carla.sensor.camera.depth",
                "depth_records": list(depth),
                "boundary_verification": boundary.status,
                "boundary_verified": boundary.boundary_verified,
            },
        )
        bundle.save(out_dir / "scene_evidence_bundle.json")

        planning_started_at = datetime.now(timezone.utc)
        regeneration = plan_rejection_driven_regeneration(
            target,
            planning_ego,
            occupancy,
            scene_id=scene_id,
            task_id=TASK_ID,
            max_rounds=2,
            round1_max_endpoints=5,
            max_candidates=40,
        )
        regeneration.save(out_dir / "regeneration.json", include_candidates=False)
        final_plan = regeneration.final_plan
        route = assess_complete_route_feasibility(
            final_plan,
            current_pose=planning_ego.to_vehicle_start(),
            now_utc=planning_started_at,
            max_start_age_s=30.0,
        )
        live04._write_json(out_dir / "route_feasibility.json", route)
        result["route"] = route

        candidate = None
        if final_plan.joint_plan is not None:
            candidate = final_plan.joint_plan.selected
        swept_path = (
            None
            if candidate is None
            else candidate.connector.get("path") or None
        )
        unknown = analyze_unknown_cells(
            occupancy_payload,
            capture.to_dict(),
            target_polygon=target.bay.slot_polygon,
            target_envelope=target.bay.envelope,
            swept_path=swept_path,
        )
        live04._write_json(out_dir / "unknown_analysis.json", unknown.to_metadata())

        backend = ZDTaichuServerBackend(
            base_url=base_url,
            timeout=float(timeout_s),
            max_new_tokens=int(max_new_tokens),
            temperature=0.0,
            enable_thinking=True,
        )
        understanding = run_scene_understanding(
            backend,
            bundle,
            config.instruction,
            max_images=2,
            registered_bay_ids=(config.target_id,),
        )
        understanding.save(out_dir / "scene_understanding.json")
        result["taichu"] = {
            "mode": "FRESH_REAL_INFERENCE",
            "model": "ZDTaichu5.0-9B",
            "target_bay_id": understanding.target_bay_id,
            "target_grounding": understanding.target_grounding,
            "occupancy": understanding.occupancy,
            "requirements": list(understanding.requirements),
            "confidence": understanding.confidence,
            "uncertainties": list(understanding.uncertainties),
            "missing_evidence": list(understanding.missing_evidence),
            "conflicts": list(understanding.conflicts),
            "view_outputs": list(understanding.view_outputs),
        }

        integration = integrate_pose_conditioned_skills(
            final_plan,
            bundle,
            understanding,
            instruction=config.instruction,
        )
        live04._write_json(out_dir / "integration.json", integration.to_metadata())
        ready = _readiness(
            descriptor=runtime_descriptor,
            plan=final_plan,
            route=route,
            boundary=boundary,
            occupancy_status=occupancy_status,
            integration=integration,
            target_occupancy=target_occupancy,
            unknown_analysis=unknown.to_metadata(),
        )
        live04._write_json(out_dir / "readiness.json", ready)
        result["regeneration"] = regeneration.summary()
        result["joint_plan"] = (
            None
            if final_plan.joint_plan is None
            else {
                "status": final_plan.joint_plan.status,
                "candidate_count": len(final_plan.joint_plan.candidates),
                "feasible_count": sum(
                    1 for item in final_plan.joint_plan.candidates if item.feasible
                ),
                "selected": result["route"]["selected_candidate_id"],
                "selected_summary": (
                    None
                    if candidate is None
                    else {
                        "connector_planner": candidate.connector_planner,
                        "path_length_m": candidate.connector.get("path_length_m"),
                        "min_obstacle_clearance_m": candidate.connector.get(
                            "min_obstacle_clearance_m"
                        ),
                        "min_boundary_clearance_m": candidate.connector.get(
                            "min_boundary_clearance_m"
                        ),
                        "unknown_pose_count": candidate.connector.get(
                            "unknown_pose_count"
                        ),
                        "outside_coverage_pose_count": candidate.connector.get(
                            "outside_coverage_pose_count"
                        ),
                        "stage_evidence": dict(candidate.stage_evidence),
                    }
                ),
            }
        )
        result["integration"] = {
            "status": integration.status,
            "reasons": list(integration.reasons),
            "requirement_extraction_status": (
                None
                if integration.requirement_extraction is None
                else integration.requirement_extraction.status
            ),
            "requirement_composition_status": (
                None
                if integration.requirement_composition is None
                else integration.requirement_composition.status
            ),
            "composition_status": (
                None
                if integration.scene_graph_result is None
                else integration.scene_graph_result.composition.status
            ),
            "graph_validation": (
                None
                if integration.graph_validation is None
                else integration.graph_validation.to_dict()
            ),
            "entry_reachability": (
                None
                if final_plan.reachability is None
                else final_plan.reachability.to_metadata()
            ),
            "entry_audit": dict(final_plan.entry_audit),
        }
        result["readiness"] = ready

        end_snapshot = world.get_snapshot()
        end_transform = ego.get_transform()
        drift = math.hypot(
            end_transform.location.x - ego_state.x,
            end_transform.location.y - ego_state.y,
        )
        result["stationarity"] = {
            "start_frame": int(snapshot.frame),
            "end_frame": int(end_snapshot.frame),
            "drift_m": round(drift, 6),
            "moved": bool(drift > 0.05),
            "end_speed_mps": float(
                ego.get_velocity().length()
                if hasattr(ego.get_velocity(), "length")
                else 0.0
            ),
        }
        result["status"] = (
            "EGO_MOVED_REJECTED"
            if result["stationarity"]["moved"]
            else "LIVE_EVIDENCE_AND_ROUTE_EVALUATED"
        )
        return result
    finally:
        if ego is not None:
            try:
                ego.destroy()
            except Exception as error:  # noqa: BLE001 - cleanup evidence
                result["ego_destroy_error"] = f"{type(error).__name__}: {error}"
        time.sleep(0.2)
        actors_after = {int(actor.id) for actor in world.get_actors()}
        result["cleanup"] = {
            "actors_before": len(actors_before),
            "actors_after": len(actors_after),
            "residual_new_actor_ids": sorted(actors_after - actors_before),
        }
        live04._write_json(out_dir / "result.json", result)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--base-url", default=DEFAULT_BASE_URL)
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--timeout", type=float, default=300.0)
    args = parser.parse_args(argv)
    try:
        result = run(
            host=args.host,
            port=args.port,
            out_dir=Path(args.out_dir).resolve(),
            base_url=args.base_url,
            max_new_tokens=args.max_new_tokens,
            timeout_s=args.timeout,
        )
    except Exception as error:  # noqa: BLE001 - report the real boundary
        result = {
            "task_id": TASK_ID,
            "status": "FAILED",
            "error": f"{type(error).__name__}: {error}",
        }
        live04._write_json(
            Path(args.out_dir).resolve() / "result.json", result
        )
        print(json.dumps(result, indent=1, ensure_ascii=False))
        return 1
    print(json.dumps(result, indent=1, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())