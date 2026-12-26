#!/usr/bin/env python3
"""CAP-15-05-04: read-only real-CARLA Entry Clearance validation.

One real capture, no motion:

``existing live ego pose (read only)``
    -> ``SceneSnapshot`` / ``SceneGeometryModel`` / ``SceneConstraintSet``
    -> live ray-cast occupancy capture (read only)
    -> selected joint candidate (``--plan-json`` replay or ``plan_joint_parking``)
    -> ``entry_trajectory_from_joint_plan`` (connector execution poses +
       production Entry route)
    -> ``build_live_runtime_state(..., entry_trajectory=...)``
    -> independent Final Parking Envelope query vs Entry Clearance assessment

The script never spawns a vehicle, never applies control, never creates an
Agent-Kernel session, never requests a motion authorization and never calls
Taichu. It fails closed on a missing identity, a missing plan or a missing
capture; no trajectory, pose or evidence is invented.

Exit codes: 0 assessment written, 2 precondition/identity failure,
3 unsupported map/world, 4 capture/environment failure.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import carla  # noqa: E402  (available only in the CARLA venv)

from vln.carla.entry_clearance import entry_trajectory_from_joint_plan  # noqa: E402
from vln.carla.live_planning import (  # noqa: E402
    build_live_runtime_state,
    capture_live_occupancy,
    derive_live_bay_identities,
    qualified_identity_mappings,
)
from vln.carla.planner_adapter import (  # noqa: E402
    replay_adapter_result_from_joint_plan,
)
from vln.carla.joint_parking import (  # noqa: E402
    VehicleStartPose,
    plan_joint_parking,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.scene_constraints import extract_scene_constraints  # noqa: E402
from vln.carla.scene_geometry import (  # noqa: E402
    DiscoveryConfig,
    reconstruct_scene_geometry,
)
from vln.carla.scene_snapshot import collect_scene_snapshot  # noqa: E402
from vln.carla.target_profiles import resolve_target_profile  # noqa: E402

TASK_ID = "CAP-15-05-04"
MAP_NAME = "UndergroundCarPark"
DEFAULT_OUTPUT = REPO_ROOT / "docs/evidence/cap-15-05-04/run-01"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def _find_existing_ego(world) -> Optional[object]:
    for actor in world.get_actors():
        role = actor.attributes.get("role_name", "")
        if role.startswith("vln_") and "vehicle" in actor.type_id:
            return actor
    return None


def _speed_mps(actor) -> float:
    velocity = actor.get_velocity()
    return math.sqrt(
        float(velocity.x) ** 2
        + float(velocity.y) ** 2
        + float(velocity.z) ** 2
    )


def _pose_of(actor) -> tuple[float, float, float]:
    transform = actor.get_transform()
    return (
        float(transform.location.x),
        float(transform.location.y),
        math.radians(float(transform.rotation.yaw)),
    )


def _capture_region(
    start_xy: tuple[float, float],
    target,
) -> tuple[tuple[float, float], ...]:
    """Combined corridor + target region; an experiment condition, not a plan."""

    def clamp(lo: float, hi: float, center: float) -> tuple[float, float]:
        half = 12.0
        if hi - lo <= 2.0 * half:
            return lo, hi
        return center - half, center + half

    x_min, x_max = clamp(
        min(start_xy[0], target.reference_xy[0], target.bay_center[0]) - 4.0,
        max(start_xy[0], target.reference_xy[0], target.bay_center[0]) + 4.0,
        float(target.bay_center[0]),
    )
    y_min, y_max = clamp(
        min(start_xy[1], target.reference_xy[1], target.bay_center[1]) - 8.0,
        max(start_xy[1], target.reference_xy[1], target.bay_center[1]) + 8.0,
        float(target.bay_center[1]),
    )
    return (
        (x_min, y_min),
        (x_max, y_min),
        (x_max, y_max),
        (x_min, y_max),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--bay", default="bay03")
    parser.add_argument("--slot", default="park_slot")
    parser.add_argument(
        "--plan-json",
        default="",
        help=(
            "archived joint plan metadata (vln.carla.joint_parking_plan.v1); "
            "when absent the production joint planner runs on the live grid"
        ),
    )
    parser.add_argument(
        "--resolution-m", type=float, default=0.4
    )
    parser.add_argument(
        "--output-dir", default=str(DEFAULT_OUTPUT)
    )
    args = parser.parse_args()

    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    result: dict[str, Any] = {
        "task_id": TASK_ID,
        "started_utc": _utc_now(),
        "carla_endpoint": f"{args.host}:{args.port}",
        "bay": args.bay,
        "slot": args.slot,
        "read_only_capture": True,
        "vehicle_control_applied": False,
        "vehicle_spawned": False,
        "taichu_called": False,
        "kernel_session": False,
        "motion_authorization_requested": False,
        "plan_source": (
            "replay" if args.plan_json else "live joint planner on capture grid"
        ),
    }

    profile = resolve_target_profile(args.bay, args.slot)
    if profile is None:
        result["failed"] = f"no measured target profile for {args.bay}/{args.slot}"
        _write_json(output / "result.json", result)
        return 2
    target = profile.alignment_target(task_id=f"{TASK_ID}-target")

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    if not world.get_map().name.endswith(MAP_NAME):
        result["failed"] = (
            f"loaded map {world.get_map().name!r} is not {MAP_NAME!r}"
        )
        _write_json(output / "result.json", result)
        return 3
    if not world.get_settings().synchronous_mode:
        result["failed"] = (
            "the read-only capture expects an already-synchronous world; "
            "refusing to change settings"
        )
        _write_json(output / "result.json", result)
        return 3

    ego = _find_existing_ego(world)
    if ego is None:
        result["failed"] = (
            "no existing vln_* ego actor: this procedure does not spawn one"
        )
        _write_json(output / "result.json", result)
        return 4
    if _speed_mps(ego) > 0.05:
        result["failed"] = "the existing ego is not stationary; refusing a capture"
        _write_json(output / "result.json", result)
        return 4
    ego_x, ego_y, ego_yaw = _pose_of(ego)
    result["ego"] = {
        "actor_id": ego.id,
        "type_id": ego.type_id,
        "pose": [round(ego_x, 6), round(ego_y, 6), round(math.degrees(ego_yaw), 6)],
    }

    snapshot = collect_scene_snapshot(
        world,
        carla,
        ego_actor_id=ego.id,
        static_region_radius_m=60.0,
        endpoint=f"{args.host}:{args.port}",
    )
    snapshot_path = snapshot.save(output / "live_scene_snapshot.json")
    model = reconstruct_scene_geometry(
        snapshot,
        config=DiscoveryConfig(grid_resolution_m=0.5),
        discover_candidates=True,
        source_snapshot_path=str(snapshot_path),
    )
    model_path = model.save(output / "live_scene_geometry_model.json")
    runtime_scene_id = f"{snapshot.world_identity.get('map_name') or MAP_NAME}:{snapshot.snapshot_id}"
    constraints = extract_scene_constraints(
        model,
        scene_id=runtime_scene_id,
        source_model_path=str(model_path),
    )
    constraints_path = constraints.save(output / "live_scene_constraints.json")

    identities = derive_live_bay_identities(constraints)
    target_identity = next(
        (item for item in identities if item.bay_id == args.bay), None
    )
    result["live_identities"] = [item.to_dict() for item in identities]
    if target_identity is None or not target_identity.qualified:
        result["failed"] = (
            f"no qualified live identity for {args.bay}: "
            + (
                "no association"
                if target_identity is None
                else "; ".join(target_identity.reasons)
            )
        )
        _write_json(output / "result.json", result)
        return 2

    live_capture = capture_live_occupancy(
        world,
        carla,
        target=target,
        scene_id=runtime_scene_id,
        run_id=f"{TASK_ID}-{int(time.time())}",
        timestamp_utc=_utc_now(),
        ego_x=ego_x,
        ego_y=ego_y,
        ego_yaw_rad=ego_yaw,
        polygon=_capture_region((ego_x, ego_y), target),
        resolution_m=args.resolution_m,
        max_cells=6000,
    )
    result["live_occupancy"] = live_capture.to_dict()
    _write_json(
        output / "live_occupancy.json",
        {
            "capture": live_capture.to_dict(),
            "cell_evidence": live_capture.evidence_metadata(),
        },
    )

    if args.plan_json:
        plan_metadata = json.loads(
            Path(args.plan_json).read_text(encoding="utf-8")
        )
        try:
            adapter_result = replay_adapter_result_from_joint_plan(
                plan_metadata,
                task_id=TASK_ID,
                scene_id=runtime_scene_id,
                bay_id=args.bay,
                slot_node_id=args.slot,
                target_geometry=target,
                source_path=str(Path(args.plan_json).resolve()),
            )
        except (TypeError, ValueError) as error:
            result["failed"] = (
                f"archived plan cannot be replayed: {type(error).__name__}: {error}"
            )
            _write_json(output / "result.json", result)
            return 2
        plan = adapter_result.plan
    else:
        start = VehicleStartPose(
            x=ego_x,
            y=ego_y,
            z=float(ego.get_transform().location.z),
            yaw_rad=ego_yaw,
            speed_mps=0.0,
            source="existing live CARLA ego actor (no motion)",
            captured_at_utc=_utc_now(),
            frame=int(world.get_snapshot().frame),
        )
        plan = plan_joint_parking(
            target,
            start,
            live_capture.grid,
            evidence_dir=output / "live_planning",
            scene_id=runtime_scene_id,
            max_endpoints=5,
            max_candidates=40,
        )
    result["joint_plan"] = {
        "status": plan.status,
        "target_id": plan.target_id,
        "selected_candidate_id": (
            None if plan.selected is None else plan.selected.candidate_id
        ),
        "candidate_count": len(plan.candidates),
        "reasons": list(plan.reasons),
    }
    if plan.selected is None:
        result["failed"] = (
            "no feasible selected joint candidate: Entry Clearance cannot be "
            "assessed without an actual candidate trajectory"
        )
        _write_json(output / "result.json", result)
        return 2

    try:
        entry_trajectory = entry_trajectory_from_joint_plan(
            plan,
            target,
            scene_id=runtime_scene_id,
            observation_revision=live_capture.captured_at_utc,
            observation_frame=live_capture.frame_after,
            task_id=TASK_ID,
            evidence_refs=(
                "live_capture",
                "live_scene_constraints",
                "selected_joint_candidate",
            ),
            constraint_candidate_key=target_identity.candidate_key,
        )
    except (TypeError, ValueError) as error:
        result["failed"] = (
            f"selected candidate has no assessable trajectory: "
            f"{type(error).__name__}: {error}"
        )
        _write_json(output / "result.json", result)
        return 2
    _write_json(
        output / "entry_swept_trajectory.json",
        entry_trajectory.to_metadata(),
    )

    runtime_state = build_live_runtime_state(
        constraints,
        snapshot,
        live_capture,
        target=target,
        candidate_key=target_identity.candidate_key,
        runtime_scene_id=runtime_scene_id,
        source_paths={
            "constraints": str(constraints_path),
            "snapshot": str(snapshot_path),
            "occupancy": str(output / "live_occupancy.json"),
        },
        entry_trajectory=entry_trajectory,
    )
    runtime_state.save(output / "live_runtime_state.json")
    association = runtime_state.candidate_associations[0]
    assessment = association.entry_clearance
    if assessment is None:
        result["failed"] = "runtime association produced no entry clearance"
        _write_json(output / "result.json", result)
        return 2

    _write_json(
        output / "entry_clearance.json", assessment.to_metadata()
    )
    comparison = {
        "final_parking_envelope_status": association.parking_envelope_status,
        "final_parking_envelope_trusted_clear": (
            association.parking_envelope_trusted_clear
        ),
        "final_parking_envelope_pose": (
            None
            if association.parking_envelope_pose is None
            else list(association.parking_envelope_pose)
        ),
        "candidate_region_status": association.occupancy_status,
        "candidate_region_known_cell_ids": list(association.known_cell_ids),
        "outside_envelope_known_cell_ids": list(
            association.outside_envelope_known_cell_ids
        ),
        "entry_clearance_status": assessment.status,
        "entry_kinematic_status": assessment.kinematic_status,
        "entry_coverage_status": assessment.coverage_status,
        "entry_blocked_cell_count": assessment.blocked_cell_count,
        "entry_unknown_cell_count": assessment.unknown_cell_count,
        "entry_ego_self_cell_count": assessment.ego_self_cell_count,
        "entry_conflict_cell_ids": list(assessment.conflict_cell_ids),
        "entry_blocked_cell_ids_sample": list(
            assessment.blocked_cell_ids[:10]
        ),
        "entry_unknown_cell_ids_sample": list(
            assessment.unknown_cell_ids[:10]
        ),
        "entry_stage_status": {
            stage.stage: stage.status for stage in assessment.stages
        },
        "independence_note": (
            "the envelope query places the footprint at the final parking "
            "pose only; the Entry assessment sweeps the actual candidate "
            "pose sequence and is never derived from the envelope result"
        ),
    }
    _write_json(output / "envelope_vs_entry.json", comparison)

    demonstrated = bool(
        assessment.blocked_cell_count or assessment.unknown_cell_count
    )
    result.update(
        {
            "status": "ASSESSED",
            "entry_clearance_status": assessment.status,
            "entry_kinematic_status": assessment.kinematic_status,
            "final_parking_envelope_status": (
                association.parking_envelope_status
            ),
            "envelope_vs_entry": comparison,
            "known_obstacle_or_unknown_association_demonstrated": demonstrated,
            "limitation": (
                None
                if demonstrated
                else "the captured scene contained no obstacle or unknown "
                "cell on the swept Entry region; no such evidence is claimed"
            ),
            "finished_utc": _utc_now(),
        }
    )
    _write_json(output / "result.json", result)
    print(json.dumps(result, indent=1, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())