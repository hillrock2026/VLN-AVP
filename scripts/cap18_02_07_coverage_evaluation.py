#!/usr/bin/env python3
"""CAP-18.02-07: offline coverage-aware route evaluation on fresh evidence.

Consumes the stationary CAP-18.02-07 evidence and runs the unchanged
production planner/regeneration.  It never imports CARLA, creates a session or
moves a vehicle; it only re-evaluates archived real observations.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.alignment_scene import (  # noqa: E402
    bay03_alignment_target,
    bay11_alignment_target,
)
from vln.carla.connector_assessment import (  # noqa: E402
    EVIDENCE_FRESH,
    ConnectorEvidenceContext,
    assess_joint_plan,
    occupancy_assessment_inputs,
)
from vln.carla.north_w6_connector_search import CellGrid  # noqa: E402
from vln.carla.rejection_regeneration import (  # noqa: E402
    plan_rejection_driven_regeneration,
)
from vln.carla.runtime_occupancy import ObservationView  # noqa: E402
from vln.carla.scene_adaptive_planning import (  # noqa: E402
    EgoObservation,
    OccupancyEvidence,
    load_measured_target_from_evidence,
)
from vln.carla.target_descriptor_config import (  # noqa: E402
    DEFAULT_TARGET_DESCRIPTOR_CONFIG,
    load_target_descriptor_config,
)
from vln.skills.requirement_extraction import (  # noqa: E402
    DEFAULT_OCCUPANCY_MAX_AGE_S,
    assess_complete_route_feasibility,
)

TASK_ID = "CAP-18.02-07"
EVIDENCE_ROOT = REPO_ROOT / "artifacts/cap-18-02-07/evidence"
OUT_ROOT = REPO_ROOT / "artifacts/cap-18-02-07/evaluation"


def _write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _load_ego(path: Path) -> EgoObservation:
    payload = json.loads(path.read_text(encoding="utf-8"))
    pose = payload["pose"]
    return EgoObservation(
        actor_id=int(payload["actor_id"]),
        type_id=str(payload["type_id"]),
        role_name=str(payload["role_name"]),
        map_name=str(payload["map_name"]),
        x=float(pose["x"]),
        y=float(pose["y"]),
        z=float(pose["z"]),
        yaw_deg=float(pose["yaw_deg"]),
        pitch_deg=float(pose["pitch_deg"]),
        roll_deg=float(pose["roll_deg"]),
        linear_velocity_mps=dict(payload["linear_velocity_mps"]),
        angular_velocity_deg_s=dict(payload["angular_velocity_deg_s"]),
        acceleration_mps2=dict(payload["acceleration_mps2"]),
        speed_mps=float(payload["speed_mps"]),
        bounding_box=dict(payload["bounding_box"]),
        frame=int(payload["frame"]),
        captured_at_utc=str(payload["captured_at_utc"]),
        source=str(payload.get("source") or "carla.vehicle.actor"),
    )


def _load_occupancy(path: Path) -> OccupancyEvidence:
    payload = json.loads(path.read_text(encoding="utf-8"))
    nx, ny = int(payload["nx"]), int(payload["ny"])
    ox, oy = payload["origin_xy_m"]
    grid = CellGrid(
        float(ox),
        float(oy),
        float(payload["step_m"]),
        nx,
        ny,
        tuple(["UNKNOWN"] * (nx * ny)),
    )
    statuses = list(grid.statuses)
    for cell in payload.get("clear_cells", ()):
        statuses[cell["iy"] * nx + cell["ix"]] = "KNOWN_CLEAR_AT_TESTED_QUERY"
    for cell in payload.get("occupied_cells", ()):
        statuses[cell["iy"] * nx + cell["ix"]] = "KNOWN_OBSTACLE"
    for cell in payload.get("unknown_cells", ()):
        statuses[cell["iy"] * nx + cell["ix"]] = "UNKNOWN"
    grid = CellGrid(
        float(ox),
        float(oy),
        float(payload["step_m"]),
        nx,
        ny,
        tuple(statuses),
    )
    view = ObservationView(
        observation_id=str(payload["views"][0]["observation_id"]),
        source=str(payload["views"][0]["source"]),
        timestamp_utc=str(payload["views"][0]["timestamp_utc"]),
        coverage_bounds_m=tuple(grid.coverage_bounds),
        cell_count=len(grid.statuses),
        viewpoint_xy_m=tuple(payload["views"][0]["viewpoint_xy_m"]),
        viewpoint_yaw_deg=float(payload["views"][0]["viewpoint_yaw_deg"]),
    )
    return OccupancyEvidence.from_cell_grid(
        grid,
        scene_id=str(payload["scene_id"]),
        captured_at_utc=str(payload["captured_at_utc"]),
        source_run_id=str(payload["source_run_id"]),
        frame_before=int(payload["frame_before"]),
        frame_after=int(payload["frame_after"]),
        source=str(payload["source"]),
        views=(view,),
        evidence_refs=tuple(payload.get("evidence_refs", ())),
    )


def _boundary_records(path: Path, observation_id: str) -> tuple[dict, ...]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    records = []
    for edge in payload.get("edges", ()):
        role = str(edge.get("role") or "")
        verified = bool(edge.get("verified"))
        if role == "ENTRY":
            boundary_type = "OPEN_BOUNDARY"
            pending = False
            status = "ENTRY_OPEN"
        elif verified:
            boundary_type = "PHYSICAL_BOUNDARY"
            pending = False
            status = "BOUNDARY_VERIFIED"
        else:
            boundary_type = "UNKNOWN_BOUNDARY"
            pending = True
            status = str(edge.get("status") or "BOUNDARY_UNVERIFIED")
        records.append(
            {
                "boundary_id": str(edge.get("edge_id")),
                "boundary_type": boundary_type,
                "verification_status": status,
                "pending": pending,
                "segment": {
                    "start_m": edge.get("start_xy_m"),
                    "end_m": edge.get("end_xy_m"),
                },
                "evidence_source": "real CARLA world.cast_ray boundary verification",
                "frame": payload.get("frame"),
                "timestamp_utc": payload.get("timestamp_utc"),
                "observation_id": observation_id,
            }
        )
    return tuple(records)


def _cell_evidence(path: Path) -> dict[str, dict]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    mapping = {}
    for record in payload.get("cell_evidence", ()):
        key = f"x{record['ix']}_y{record['iy']}"
        mapping[key] = record
    return mapping


def _physical_objects(path: Path) -> dict[str, dict]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    mapping: dict[str, dict] = {}
    for record in payload.get("environment_objects", ()):
        mapping[str(record["object_id"])] = {
            "name": record.get("name"),
            "source_api": record.get("source_api"),
            "world_bounding_box": record.get("world_bounding_box"),
        }
    for record in payload.get("live_actors", ()):
        box = record.get("bounding_box_local") or {}
        extent = box.get("extent_m") or (0.0, 0.0, 0.0)
        location = box.get("location_m") or (0.0, 0.0, 0.0)
        mapping[str(record["actor_id"])] = {
            "name": record.get("type_id"),
            "source_api": record.get("source_api"),
            "world_bounding_box": {
                "x_span_m": [
                    float(location[0]) - float(extent[0]),
                    float(location[0]) + float(extent[0]),
                ],
                "y_span_m": [
                    float(location[1]) - float(extent[1]),
                    float(location[1]) + float(extent[1]),
                ],
                "z_span_m": [
                    float(location[2]) - float(extent[2]),
                    float(location[2]) + float(extent[2]),
                ],
            },
        }
    return mapping


def _target_for(scene_key: str):
    if scene_key == "east11":
        config = load_target_descriptor_config(DEFAULT_TARGET_DESCRIPTOR_CONFIG)
        return load_measured_target_from_evidence(
            config.bay_geometry_path,
            config.entry_plan_path,
            registration_id=config.registration_id,
            measured_at_utc="2026-11-29T00:00:00+00:00",
            instruction_terms=config.instruction_terms,
            candidate_id=config.candidate_id,
        )
    if scene_key == "bay03":
        return bay03_alignment_target(task_id=f"{TASK_ID}-eval-bay03")
    if scene_key == "bay11":
        return bay11_alignment_target(task_id=f"{TASK_ID}-eval-bay11")
    raise ValueError(scene_key)


def run_scene(
    scene_key: str,
    *,
    max_candidates: int = 40,
    max_rounds: int = 2,
    assessment_only: bool = False,
) -> dict:
    scene_dir = EVIDENCE_ROOT / scene_key
    out_dir = OUT_ROOT / scene_key
    ego = _load_ego(scene_dir / "ego_state.json")
    occupancy = _load_occupancy(scene_dir / "occupancy.json")
    manifest = json.loads(
        (scene_dir / "manifest.json").read_text(encoding="utf-8")
    )
    observation_id = str(manifest["observation_id"])
    boundary_records = _boundary_records(
        scene_dir / "boundary_verification.json", observation_id
    )
    target = _target_for(scene_key)
    evidence = ConnectorEvidenceContext(
        scene_id=str(manifest["scene_id"]),
        observation_id=observation_id,
        frame=int(manifest["frame_after"]),
        captured_at_utc=str(manifest["captured_at_utc"]),
        source="CAP-18.02-07 stationary real CARLA capture",
        freshness=EVIDENCE_FRESH,
        max_age_s=DEFAULT_OCCUPANCY_MAX_AGE_S,
        now_utc=datetime.now(timezone.utc),
        target_identity={
            "bay_id": getattr(target, "bay_id", ""),
            "slot_node_id": getattr(target, "slot_node_id", ""),
        },
        boundary_records=boundary_records,
        boundary_verified=bool(
            json.loads(
                (scene_dir / "boundary_verification.json").read_text(
                    encoding="utf-8"
                )
            ).get("boundary_verified")
        ),
        target_verified_boundary=False,
        cell_evidence=_cell_evidence(scene_dir / "occupancy_capture.json"),
        physical_objects=_physical_objects(scene_dir / "static_geometry.json"),
    )
    regeneration = None
    regeneration_summary = None
    if assessment_only:
        regeneration_path = out_dir / "regeneration.json"
        if not regeneration_path.is_file():
            raise FileNotFoundError(
                f"assessment-only needs {regeneration_path}"
            )
        payload = json.loads(regeneration_path.read_text(encoding="utf-8"))
        final_round_payload = payload["rounds"][payload["final_round"] - 1]
        joint_payload = final_round_payload["joint_plan"]
        candidates = tuple(
            SimpleNamespace(
                candidate_id=item["candidate_id"],
                connector=dict(item["connector"]),
                classification=str(item["classification"]),
                rejection_reasons=tuple(item.get("rejection_reasons", ())),
                feasible=bool(item["feasible"]),
                stage_evidence=dict(item.get("stage_evidence") or {}),
            )
            for item in joint_payload["candidates"]
        )
        joint_plan = SimpleNamespace(
            scene_id=str(payload["scene_evidence_reference"]["scene_id"]),
            target_id=str(
                payload["target_identity"].get("bay_id")
                or payload["target_identity"].get("target_id")
                or ""
            ),
            status=str(final_round_payload["joint_plan_status"]),
            candidates=candidates,
            selected=None,
        )
        final_plan = SimpleNamespace(
            joint_plan=joint_plan,
            start=ego.to_vehicle_start(),
            scene_id=joint_plan.scene_id,
            target_id=joint_plan.target_id,
        )
        regeneration_summary = {
            key: payload.get(key)
            for key in (
                "termination",
                "round_count",
                "final_round",
                "final_candidate_id",
                "final_is_feasible",
                "strategy",
                "required_evidence",
                "actionable_classes",
                "pending_classes",
                "regeneration_limit_reached",
                "geometry_change_count",
                "changed_candidate_count",
            )
        }
        final_round_number = int(payload["final_round"])
    else:
        regeneration = plan_rejection_driven_regeneration(
            target,
            ego,
            occupancy,
            scene_id=evidence.scene_id,
            task_id=f"{TASK_ID}-{scene_key}",
            max_rounds=max_rounds,
            round1_max_endpoints=5,
            max_candidates=max_candidates,
            assessment_now_utc=datetime.fromisoformat(ego.captured_at_utc),
        )
        regeneration.save(out_dir / "regeneration.json", include_candidates=True)
        final_plan = regeneration.final_plan
        regeneration_summary = regeneration.summary()
        final_round_number = int(regeneration.final_round)
    footprint = getattr(getattr(target, "bay", None), "footprint", None)
    if footprint is None:
        footprint = getattr(target, "footprint", None)
    if footprint is None:
        raise ValueError("target exposes no vehicle footprint")
    # Recompute the assessment with the complete evidence context (cell ->
    # object identity -> measured bbox).  This does not re-plan; it only gives
    # the route assessment the full provenance the round-level summary omits.
    assessment = assess_joint_plan(
        final_plan.joint_plan,
        inputs=occupancy_assessment_inputs(occupancy, footprint),
        evidence=evidence,
        target_identity=evidence.target_identity,
        generation_round=final_round_number,
    )
    route = assess_complete_route_feasibility(
        final_plan,
        current_pose=ego.to_vehicle_start(),
        now_utc=datetime.fromisoformat(ego.captured_at_utc),
        max_start_age_s=30.0,
        scene_evidence=evidence,
        connector_assessment=assessment,
    )
    _write_json(out_dir / "route_feasibility.json", route)
    _write_json(
        out_dir / "connector_assessment.json",
        assessment.to_metadata(include_candidates=True),
    )
    summary = {
        "task_id": TASK_ID,
        "scene_key": scene_key,
        "scene_id": evidence.scene_id,
        "observation_id": observation_id,
        "frame": manifest["frame_after"],
        "captured_at_utc": manifest["captured_at_utc"],
        "target_identity": dict(evidence.target_identity),
        "occupancy": {
            "clear": occupancy.clear_cell_count,
            "occupied": occupancy.occupied_cell_count,
            "unknown": occupancy.unknown_cell_count,
            "coverage_xy_m": [round(v, 6) for v in occupancy.coverage_bounds],
        },
        "regeneration": regeneration_summary,
        "connector_assessment": assessment.summary(),
        "route": {
            "ok": route["ok"],
            "state": route["state"],
            "reasons": list(route["reasons"]),
            "connector_route_state": route.get("connector_route_state"),
            "connector_required_evidence": list(
                route.get("connector_required_evidence") or ()
            ),
        },
        "boundary": {
            "records": len(boundary_records),
            "verified": evidence.boundary_verified,
            "pending": [
                record["boundary_id"]
                for record in boundary_records
                if record["pending"]
            ],
        },
        "safety": {
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    _write_json(out_dir / "summary.json", summary)
    return summary


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene",
        action="append",
        choices=("east11", "bay03", "bay11"),
        help="scene to evaluate; repeatable (default: all three)",
    )
    parser.add_argument("--max-candidates", type=int, default=40)
    parser.add_argument("--max-rounds", type=int, default=2, choices=(1, 2))
    parser.add_argument(
        "--assessment-only",
        action="store_true",
        help="recompute assessment/route from an existing regeneration.json",
    )
    args = parser.parse_args(argv)
    scenes = args.scene or ["east11", "bay03", "bay11"]
    summaries = {}
    for scene_key in scenes:
        try:
            summaries[scene_key] = run_scene(
                scene_key,
                max_candidates=args.max_candidates,
                max_rounds=args.max_rounds,
                assessment_only=args.assessment_only,
            )
        except Exception as error:  # noqa: BLE001 - one scene failure is evidence
            summaries[scene_key] = {
                "status": "FAILED",
                "error": f"{type(error).__name__}: {error}",
            }
    print(json.dumps(summaries, indent=1, ensure_ascii=False, default=str))
    return 0 if all("error" not in item for item in summaries.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())