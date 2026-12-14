#!/usr/bin/env python3
"""CAP-18.03-01: production connector re-evaluation with reconciled multi-view
evidence.

No planner is re-run and no threshold changes.  The script loads the
CAP-18.02-07 production candidate set, rebuilds the production assessment
before/after the CAP-18.03-01 evidence, and reports every difference.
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
    ConnectorEvidenceContext,
    assess_joint_plan,
    occupancy_assessment_inputs,
)
from vln.carla.north_w6_connector_search import CellGrid  # noqa: E402
from vln.carla.north_w6_connector_search import STATUS_CLEAR, STATUS_KNOWN  # noqa: E402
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
    assess_complete_route_feasibility,
)

TASK_ID = "CAP-18.03-01"
SOURCE = REPO_ROOT / "artifacts/cap-18-02-07"
EVIDENCE = REPO_ROOT / "artifacts/cap-18-03-01/evidence"
OUT = REPO_ROOT / "artifacts/cap-18-03-01/evaluation"


def _write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _load_occupancy(path: Path) -> tuple[OccupancyEvidence, CellGrid]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    nx, ny = int(payload["nx"]), int(payload["ny"])
    ox, oy = payload["origin_xy_m"]
    statuses = ["UNKNOWN"] * (nx * ny)
    for cell in payload.get("clear_cells", ()):
        statuses[cell["iy"] * nx + cell["ix"]] = STATUS_CLEAR
    for cell in payload.get("occupied_cells", ()):
        statuses[cell["iy"] * nx + cell["ix"]] = STATUS_KNOWN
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
    from vln.carla.runtime_occupancy import ObservationView

    view = ObservationView(
        observation_id=str(payload["views"][0]["observation_id"]),
        source=str(payload["views"][0]["source"]),
        timestamp_utc=str(payload["views"][0]["timestamp_utc"]),
        coverage_bounds_m=tuple(grid.coverage_bounds),
        cell_count=len(grid.statuses),
        viewpoint_xy_m=tuple(payload["views"][0]["viewpoint_xy_m"]),
        viewpoint_yaw_deg=float(payload["views"][0]["viewpoint_yaw_deg"]),
    )
    occupancy = OccupancyEvidence.from_cell_grid(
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
    return occupancy, grid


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
        return bay03_alignment_target(task_id=f"{TASK_ID}-{scene_key}")
    return bay11_alignment_target(task_id=f"{TASK_ID}-{scene_key}")


def _footprint(target):
    footprint = getattr(getattr(target, "bay", None), "footprint", None)
    if footprint is None:
        footprint = getattr(target, "footprint", None)
    if footprint is None:
        raise ValueError("target has no footprint")
    return footprint


def _boundary_records(path: Path, observation_id: str) -> tuple[dict, ...]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    records = []
    for edge in payload.get("edges", ()):
        role = str(edge.get("role") or "")
        verified = bool(edge.get("verified"))
        if role == "ENTRY":
            boundary_type, pending, status = "OPEN_BOUNDARY", False, "ENTRY_OPEN"
        elif verified:
            boundary_type, pending, status = (
                "PHYSICAL_BOUNDARY",
                False,
                "BOUNDARY_VERIFIED",
            )
        else:
            boundary_type, pending, status = (
                "UNKNOWN_BOUNDARY",
                True,
                str(edge.get("status") or "BOUNDARY_UNVERIFIED"),
            )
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
                "evidence_source": "CAP-18.02-07 real cast_ray boundary verification",
                "frame": payload.get("frame"),
                "timestamp_utc": payload.get("timestamp_utc"),
                "observation_id": observation_id,
            }
        )
    return tuple(records)


def _cell_evidence(path: Path) -> dict[str, dict]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    return {
        f"x{record['ix']}_y{record['iy']}": record
        for record in payload.get("cell_evidence", ())
    }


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
        mapping[str(record["actor_id"])] = {
            "name": record.get("type_id"),
            "source_api": record.get("source_api"),
            "world_bounding_box": record.get("bounding_box_local"),
        }
    for record in payload.get("level_bbs", ()):
        mapping[str(record["object_id"])] = {
            "name": record.get("name"),
            "source_api": record.get("source_api"),
            "world_bounding_box": record.get("world_bounding_box"),
        }
    return mapping


def _reconciled_cells(path: Path) -> dict[str, dict]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    return {
        str(record["cell_id"]): {
            "state": record.get("state"),
            "conflicts": list(record.get("conflicts", ())),
            "object_ids": list(record.get("object_ids", ())),
        }
        for record in payload.get("cells", ())
    }


def _sensor_maps(path: Path) -> tuple[dict[str, list[str]], dict[str, list[str]]]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    observed: dict[str, list[str]] = {}
    occluded: dict[str, list[str]] = {}
    for view in payload.get("views", ()):
        view_id = str(view.get("viewpoint_id"))
        for cell in view.get("observed_cell_ids", ()):
            observed.setdefault(str(cell), []).append(view_id)
        for cell in view.get("occluded_cell_ids", ()):
            occluded.setdefault(str(cell), []).append(view_id)
    return observed, occluded


def _plan_from_regeneration(path: Path, scene_id: str) -> SimpleNamespace:
    payload = json.loads(path.read_text(encoding="utf-8"))
    final_round = payload["rounds"][payload["final_round"] - 1]
    joint_payload = final_round["joint_plan"]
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
    return SimpleNamespace(
        scene_id=scene_id,
        target_id=str(
            payload["target_identity"].get("bay_id")
            or payload["target_identity"].get("target_id")
            or ""
        ),
        status=str(final_round["joint_plan_status"]),
        candidates=candidates,
        selected=None,
        generation_round=int(payload["final_round"]),
    )


def _counts(assessment) -> dict:
    return {
        "classification_counts": dict(assessment.classification_counts),
        "all_class_counts": dict(assessment.all_class_counts),
        "required_evidence": list(assessment.required_evidence),
        "route_state": assessment.route_state,
        "route_classes": list(assessment.route_classes),
        "evidence_state": assessment.evidence_state,
        "sensor_observed_cell_count": sum(
            int(
                (item.sensor_coverage or {}).get(
                    "observed_cell_count", 0
                )
            )
            for item in assessment.candidates
        ),
        "sensor_unobserved_unknown_cell_count": sum(
            int(
                (item.sensor_coverage or {}).get(
                    "unobserved_unknown_cell_count", 0
                )
            )
            for item in assessment.candidates
        ),
        "reconciled_physical_known_cell_count": sum(
            int(
                (item.reconciliation or {}).get(
                    "physical_known_cell_count", 0
                )
            )
            for item in assessment.candidates
        ),
        "reconciled_ambiguous_known_cell_count": sum(
            len((item.reconciliation or {}).get("ambiguous_known_cells", ()))
            for item in assessment.candidates
        ),
        "reconciled_conflict_known_cell_count": sum(
            len((item.reconciliation or {}).get("conflict_known_cells", ()))
            for item in assessment.candidates
        ),
    }


def run_scene(scene_key: str) -> dict:
    source_scene = SOURCE / "evidence" / scene_key
    new_scene = EVIDENCE / scene_key
    occupancy, grid = _load_occupancy(source_scene / "occupancy.json")
    ego = _load_ego(source_scene / "ego_state.json")
    target = _target_for(scene_key)
    footprint = _footprint(target)
    inputs = occupancy_assessment_inputs(occupancy, footprint)
    regeneration_path = SOURCE / "evaluation" / scene_key / "regeneration.json"
    plan = _plan_from_regeneration(
        regeneration_path, scene_id=str(occupancy.scene_id)
    )
    boundary_records = _boundary_records(
        source_scene / "boundary_verification.json",
        observation_id=f"{occupancy.scene_id}:boundary",
    )
    base = ConnectorEvidenceContext(
        scene_id=str(occupancy.scene_id),
        observation_id=str(occupancy.source_run_id),
        frame=int(occupancy.frame_after),
        captured_at_utc=str(occupancy.captured_at_utc),
        source="CAP-18.02-07 occupancy + boundary + static geometry",
        freshness="FRESH",
        target_identity={
            "bay_id": getattr(target, "bay_id", ""),
            "slot_node_id": getattr(target, "slot_node_id", ""),
        },
        boundary_records=boundary_records,
        boundary_verified=False,
        target_verified_boundary=False,
        cell_evidence=_cell_evidence(source_scene / "occupancy_capture.json"),
        physical_objects=_physical_objects(source_scene / "static_geometry.json"),
    )
    observed, occluded = _sensor_maps(new_scene / "view_coverage.json")
    updated = ConnectorEvidenceContext(
        scene_id=base.scene_id,
        observation_id=str(
            json.loads(
                (new_scene / "manifest.json").read_text(encoding="utf-8")
            ).get("occupancy_source_run_id")
            or base.observation_id
        ),
        frame=base.frame,
        captured_at_utc=base.captured_at_utc,
        source=(
            "CAP-18.03-01 reconciled multi-view evidence over CAP-18.02-07 "
            "occupancy"
        ),
        freshness="FRESH",
        target_identity=dict(base.target_identity),
        boundary_records=base.boundary_records,
        boundary_verified=False,
        target_verified_boundary=False,
        cell_evidence=dict(base.cell_evidence),
        physical_objects=_physical_objects(new_scene / "static_geometry.json"),
        reconciled_cells=_reconciled_cells(new_scene / "reconciliation.json"),
        sensor_observed_cells=observed,
        sensor_occluded_cells=occluded,
    )
    before = assess_joint_plan(
        plan,
        inputs=inputs,
        evidence=base,
        target_identity=base.target_identity,
        generation_round=plan.generation_round,
    )
    after = assess_joint_plan(
        plan,
        inputs=inputs,
        evidence=updated,
        target_identity=updated.target_identity,
        generation_round=plan.generation_round,
    )
    wrapper = SimpleNamespace(
        joint_plan=plan,
        start=ego.to_vehicle_start(),
        scene_id=str(plan.scene_id),
        target_id=str(plan.target_id),
    )
    route_after = assess_complete_route_feasibility(
        wrapper,
        current_pose=ego.to_vehicle_start(),
        now_utc=datetime.fromisoformat(ego.captured_at_utc),
        max_start_age_s=30.0,
        scene_evidence=updated,
        connector_assessment=after,
    )
    changes = []
    before_by_id = {item.candidate_id: item for item in before.candidates}
    for item in after.candidates:
        old = before_by_id.get(item.candidate_id)
        if old is None:
            continue
        if (
            old.classification != item.classification
            or old.classes != item.classes
            or old.coverage_status != item.coverage_status
            or old.reasons != item.reasons
        ):
            changes.append(
                {
                    "candidate_id": item.candidate_id,
                    "before_classification": old.classification,
                    "after_classification": item.classification,
                    "before_classes": list(old.classes),
                    "after_classes": list(item.classes),
                    "before_coverage": old.coverage_status,
                    "after_coverage": item.coverage_status,
                    "sensor_observed_cell_count": item.sensor_coverage.get(
                        "observed_cell_count"
                    ),
                    "sensor_unobserved_unknown_cell_count": item.sensor_coverage.get(
                        "unobserved_unknown_cell_count"
                    ),
                    "physical_obstacles_after": len(item.physical_obstacles),
                }
            )
    summary = {
        "task_id": TASK_ID,
        "scene_key": scene_key,
        "scene_id": str(occupancy.scene_id),
        "candidate_count": len(plan.candidates),
        "before": _counts(before),
        "after": _counts(after),
        "changed_candidate_count": len(changes),
        "changes": changes[:50],
        "route_after": {
            "ok": route_after["ok"],
            "state": route_after["state"],
            "reasons": list(route_after["reasons"]),
            "connector_route_state": route_after.get("connector_route_state"),
            "connector_required_evidence": list(
                route_after.get("connector_required_evidence") or ()
            ),
        },
        "reconciliation": {
            "state_counts": json.loads(
                (new_scene / "reconciliation.json").read_text(encoding="utf-8")
            ).get("state_counts"),
            "conflict_count": json.loads(
                (new_scene / "reconciliation.json").read_text(encoding="utf-8")
            ).get("conflict_count"),
        },
        "sensor_coverage": {
            "observed_cell_count": len(observed),
            "occluded_cell_count": len(occluded),
        },
        "safety": {
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "candidate_generation": (
            "unchanged: planner inputs (occupancy grid + geometry) are the "
            "same; only assessment evidence changed"
        ),
    }
    _write_json(OUT / scene_key / "comparison.json", summary)
    _write_json(
        OUT / scene_key / "connector_assessment_after.json",
        after.to_metadata(include_candidates=True),
    )
    _write_json(
        OUT / scene_key / "connector_assessment_before.json",
        before.to_metadata(include_candidates=True),
    )
    _write_json(OUT / scene_key / "route_feasibility_after.json", route_after)
    return summary


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene",
        action="append",
        choices=("east11", "bay03", "bay11"),
    )
    args = parser.parse_args(argv)
    scenes = args.scene or ["east11", "bay03", "bay11"]
    summaries = {}
    for scene_key in scenes:
        try:
            summaries[scene_key] = run_scene(scene_key)
        except Exception as error:  # noqa: BLE001
            summaries[scene_key] = {
                "status": "FAILED",
                "error": f"{type(error).__name__}: {error}",
            }
    _write_json(OUT / "summary.json", summaries)
    print(json.dumps(summaries, indent=1, ensure_ascii=False, default=str))
    return 0 if all("error" not in item for item in summaries.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())