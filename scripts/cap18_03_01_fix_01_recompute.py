#!/usr/bin/env python3
"""CAP-18.03-01-FIX-01: recompute real depth evidence with the corrected
CARLA BGRA decoder and re-run the production assessment chain.

Reads the original CAP-18.03-01 ``.depth.bin`` files (never the old decoded
JSON), uses the official CARLA channel order, and writes new artifacts under
``artifacts/cap-18-03-01-fix-01``.  Original CAP-18.03-01 artifacts are kept.

No CARLA connection, vehicle motion, Kernel session/permit or parking.move.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from cap18_03_01_reevaluate import (  # noqa: E402
    _boundary_records,
    _cell_evidence,
    _footprint,
    _load_ego,
    _load_occupancy,
    _physical_objects,
    _plan_from_regeneration,
    _reconciled_cells,
    _target_for,
)
from vln.carla.canonical_evidence import update_canonical_evidence  # noqa: E402
from vln.carla.connector_assessment import (  # noqa: E402
    ConnectorEvidenceContext,
    assess_joint_plan,
    occupancy_assessment_inputs,
)
from vln.carla.geometry_reconciliation import (  # noqa: E402
    GeometryReconciliationReport,
    STATE_BBOX_ONLY_AMBIGUOUS,
    STATE_EVIDENCE_CONFLICT,
    STATE_MEASURED_CLEAR,
    STATE_RAY_CONFIRMED_OBSTACLE,
    STATE_UNKNOWN_PRESERVED,
)
from vln.carla.rejection_regeneration import (  # noqa: E402
    plan_rejection_driven_regeneration,
)
from vln.carla.viewpoint_planning import (  # noqa: E402
    DEPTH_VALID,
    CameraModel,
    TargetPoint,
    evaluate_actual_view,
)
from vln.skills.requirement_extraction import (  # noqa: E402
    assess_complete_route_feasibility,
)

TASK_ID = "CAP-18.03-01-FIX-01"
SOURCE_EVIDENCE = REPO_ROOT / "artifacts/cap-18-03-01/evidence"
SOURCE_EVALUATION = REPO_ROOT / "artifacts/cap-18-03-01/evaluation"
SOURCE_CAP180207 = REPO_ROOT / "artifacts/cap-18-02-07"
OUT = REPO_ROOT / "artifacts/cap-18-03-01-fix-01"


def _write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _camera_model(path: Path) -> CameraModel:
    payload = json.loads(path.read_text(encoding="utf-8"))
    return CameraModel(
        width=int(payload["width"]),
        height=int(payload["height"]),
        hfov_deg=float(payload["hfov_deg"]),
        sensor_type=str(payload.get("sensor_type") or "sensor.camera.rgb"),
        depth_available=bool(payload.get("depth_available", True)),
        depth_range_m=float(payload.get("depth_range_m") or 1000.0),
        blueprint_attributes=dict(payload.get("blueprint_attributes") or {}),
    )


def _camera_pose(meta: dict) -> dict:
    loc = meta["location_m"]
    rot = meta["rotation_deg"]
    return {
        "x": float(loc["x"]),
        "y": float(loc["y"]),
        "z": float(loc["z"]),
        "yaw_deg": float(rot["yaw"]),
        "pitch_deg": float(rot["pitch"]),
        "roll_deg": float(rot["roll"]),
    }


def _target_points(occupancy_capture: dict) -> tuple[TargetPoint, ...]:
    coverage = occupancy_capture.get("coverage_xy_m") or (0.0, 0.0, 0.0, 0.0)
    step = float(
        occupancy_capture.get("step_m")
        or (occupancy_capture.get("spec") or {}).get("resolution_m")
        or 0.4
    )
    targets = []
    for record in occupancy_capture.get("cell_evidence", ()):
        status = str(record.get("status") or "UNKNOWN")
        if status not in ("UNKNOWN", "KNOWN_OBSTACLE"):
            continue
        ix, iy = int(record["ix"]), int(record["iy"])
        targets.append(
            TargetPoint(
                cell_id=f"x{ix}_y{iy}",
                x=float(coverage[0]) + 0.5 * step + ix * step,
                y=float(coverage[2]) + 0.5 * step + iy * step,
                z=5.82,
                source=f"occupancy:{status}",
            )
        )
    return tuple(targets)


def _los_lookup(view_coverage: dict) -> dict[tuple[str, str], dict]:
    lookup = {}
    for view in view_coverage.get("views", ()):
        view_id = str(view["viewpoint_id"])
        for record in view.get("records", ()):
            los = record.get("line_of_sight")
            if los:
                lookup[(view_id, str(record["cell_id"]))] = dict(los)
    return lookup


def _pearson(xs, ys) -> float:
    if len(xs) < 2:
        return 0.0
    mx = sum(xs) / len(xs)
    my = sum(ys) / len(ys)
    num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    dx = math.sqrt(sum((x - mx) ** 2 for x in xs))
    dy = math.sqrt(sum((y - my) ** 2 for y in ys))
    if dx <= 0.0 or dy <= 0.0:
        return 0.0
    return num / (dx * dy)


def _recompute_scene(scene_key: str) -> dict:
    evidence_dir = SOURCE_EVIDENCE / scene_key
    occupancy_dir = SOURCE_CAP180207 / "evidence" / scene_key
    occupancy_capture = json.loads(
        (occupancy_dir / "occupancy_capture.json").read_text(encoding="utf-8")
    )
    occupancy_payload = json.loads(
        (occupancy_dir / "occupancy.json").read_text(encoding="utf-8")
    )
    result = json.loads(
        (evidence_dir / "result.json").read_text(encoding="utf-8")
    )
    old_coverage = json.loads(
        (evidence_dir / "view_coverage.json").read_text(encoding="utf-8")
    )
    reconciliation_payload = json.loads(
        (evidence_dir / "reconciliation.json").read_text(encoding="utf-8")
    )
    camera_model = _camera_model(evidence_dir / "camera_model.json")
    view_meta = {str(item["view_id"]): item for item in result["views"]}
    targets = _target_points(occupancy_capture)
    los_lookup = _los_lookup(old_coverage)
    scene_id = str(reconciliation_payload["scene_id"])

    views_fixed = []
    observed_all: dict[str, list[str]] = {}
    occluded_all: dict[str, list[str]] = {}
    unknown_all: dict[str, list[str]] = {}
    depth_status_counts: dict[str, int] = {}
    depth_samples = []
    ranges = []
    old_depth_samples = []
    old_ranges = []
    latest_view_time = None
    file_records = []
    old_totals = {
        "records": 0,
        "valid_depth_records": 0,
        "invalid_depth_records": 0,
        "observed": 0,
        "occluded": 0,
        "predicted": 0,
    }
    for old_view in old_coverage.get("views", ()):
        view_id = str(old_view["viewpoint_id"])
        meta = view_meta.get(view_id)
        if meta is None:
            raise RuntimeError(f"{scene_key}: no result metadata for {view_id}")
        depth_path = evidence_dir / f"{view_id}.depth.bin"
        raw = depth_path.read_bytes()
        camera_transform = _camera_pose(meta["camera_transform"])

        def los_callback(transform, target, _view_id=view_id):
            los = los_lookup.get((_view_id, target.cell_id))
            if los is None:
                return {
                    "available": False,
                    "occluded": None,
                    "status": "LOS_UNAVAILABLE_REPLAY",
                    "reason": "original run did not record LOS for this target",
                }
            return {
                "available": True,
                "occluded": bool(los.get("occluded")),
                "source": "CAP-18.03-01 real world.cast_ray",
                "nearest_hit_distance_m": los.get("nearest_hit_distance_m"),
                "target_range_m": los.get("target_range_m"),
            }

        coverage = evaluate_actual_view(
            viewpoint_id=view_id,
            scene_id=scene_id,
            camera_model=camera_model,
            camera_transform=camera_transform,
            frame=int(old_view.get("frame") or meta.get("frame") or 0),
            timestamp_utc=str(
                old_view.get("timestamp_utc")
                or meta.get("captured_at_utc")
                or meta.get("timestamp_s")
            ),
            sensor_type=camera_model.sensor_type,
            depth_raw_bgra=raw,
            targets=targets,
            los_callback=los_callback,
        )
        metadata = coverage.to_metadata()
        metadata["depth_file"] = {
            "path": str(depth_path),
            "bytes": len(raw),
            "sha256": _sha256(depth_path),
            "frame": int(old_view.get("frame") or meta.get("frame") or 0),
            "timestamp_s": float(meta.get("timestamp_s") or 0.0),
            "sensor_type": camera_model.sensor_type,
            "camera_transform": meta["camera_transform"],
            "scene_id": scene_id,
            "source_run_id": result.get("task_id"),
        }
        views_fixed.append(metadata)
        file_records.append(metadata["depth_file"])
        for cell in coverage.observed_cell_ids:
            observed_all.setdefault(cell, []).append(view_id)
        for cell in coverage.occluded_cell_ids:
            occluded_all.setdefault(cell, []).append(view_id)
        for cell in coverage.unknown_cell_ids:
            unknown_all.setdefault(cell, []).append(view_id)
        for record in coverage.records:
            status = str(record.get("depth_status") or "NOT_EVALUATED")
            depth_status_counts[status] = depth_status_counts.get(status, 0) + 1
            if status == DEPTH_VALID:
                depth_samples.append(float(record["depth_m"]))
                ranges.append(float(record["projection"]["range_m"]))
        for record in old_view.get("records", ()):
            projection = record.get("projection")
            if (
                projection
                and projection.get("inside_image")
                and record.get("depth_normalized") is not None
            ):
                old_depth_samples.append(float(record["depth_normalized"]))
                old_ranges.append(float(projection["range_m"]))
        view_time = old_view.get("timestamp_utc")
        if view_time:
            try:
                parsed = datetime.fromisoformat(str(view_time))
                if latest_view_time is None or parsed > latest_view_time:
                    latest_view_time = parsed
            except ValueError:
                pass
        old_totals["records"] += len(old_view.get("records", ()))
        old_totals["valid_depth_records"] += max(
            0,
            len(old_view.get("predicted_cell_ids", ()))
            - len(old_view.get("depth_invalid_cell_ids", ())),
        )
        old_totals["invalid_depth_records"] += len(
            old_view.get("depth_invalid_cell_ids", ())
        )
        old_totals["observed"] += len(old_view.get("observed_cell_ids", ()))
        old_totals["occluded"] += len(old_view.get("occluded_cell_ids", ()))
        old_totals["predicted"] += len(old_view.get("predicted_cell_ids", ()))

    fov_evaluated = sum(
        len(view.get("predicted_cell_ids", ())) for view in views_fixed
    )
    out_of_fov = sum(
        len(view.get("out_of_fov_cell_ids", ())) for view in views_fixed
    )
    new_totals = {
        "records": sum(depth_status_counts.values()),
        "fov_evaluated_records": fov_evaluated,
        "out_of_fov_records": out_of_fov,
        "valid_depth_records": depth_status_counts.get(DEPTH_VALID, 0),
        "invalid_depth_records": sum(
            count
            for status, count in depth_status_counts.items()
            if status not in (DEPTH_VALID, "NOT_EVALUATED", "OUT_OF_IMAGE")
        ),
        "observed": sum(len(v["observed_cell_ids"]) for v in views_fixed),
        "occluded": sum(len(v["occluded_cell_ids"]) for v in views_fixed),
        "unknown_los": sum(len(v["unknown_cell_ids"]) for v in views_fixed),
        "predicted": fov_evaluated,
    }
    audit = {
        "scene_key": scene_key,
        "scene_id": scene_id,
        "camera_model": camera_model.to_metadata(),
        "depth_files": file_records,
        "depth_file_count": len(file_records),
        "old_totals": old_totals,
        "new_totals": new_totals,
        "new_depth_status_counts": dict(sorted(depth_status_counts.items())),
        "valid_depth_correlation_vs_projection_range": round(
            _pearson(depth_samples, ranges), 6
        ),
        "old_depth_correlation_vs_projection_range": round(
            _pearson(old_depth_samples, old_ranges), 6
        ),
        "valid_depth_samples": len(depth_samples),
        "old_observed_cell_count": int(
            old_coverage.get("observed_cell_count", 0)
        ),
        "old_occluded_cell_count": int(
            old_coverage.get("occluded_cell_count", 0)
        ),
        "new_observed_cell_count": len(observed_all),
        "new_occluded_cell_count": len(occluded_all),
        "new_unknown_cell_count": len(unknown_all),
        "rule": (
            "CARLA official depth_m = 1000*(R+G*256+B*65536)/(256^3-1); "
            "only VALID depth + real LOS can be observed"
        ),
    }
    _write_json(OUT / "depth" / f"{scene_key}_audit.json", audit)
    _write_json(
        OUT / "depth" / f"{scene_key}_view_coverage_fixed.json",
        {
            "schema": "vln.carla.view_coverage.fixed.v1",
            "scene_key": scene_key,
            "scene_id": scene_id,
            "views": views_fixed,
            "observed_cell_count": len(observed_all),
            "occluded_cell_count": len(occluded_all),
            "unknown_cell_count": len(unknown_all),
        },
    )

    reconciliation = GeometryReconciliationReport.from_metadata(
        reconciliation_payload
    )
    canonical = update_canonical_evidence(
        occupancy_payload,
        reconciliation,
        [
            {
                "viewpoint_id": view["viewpoint_id"],
                "observed_cell_ids": view["observed_cell_ids"],
                "occluded_cell_ids": view["occluded_cell_ids"],
                "unknown_cell_ids": view["unknown_cell_ids"],
            }
            for view in views_fixed
        ],
        scene_id=scene_id,
        source_run_id=f"{TASK_ID}-{scene_key}",
        max_age_s=10800.0,
        now_utc=latest_view_time or datetime.now(timezone.utc),
    )
    canonical.save(OUT / "canonical" / f"{scene_key}_canonical_evidence.json")
    old_canonical_path = SOURCE_EVIDENCE / scene_key / "canonical_evidence.json"
    old_canonical = json.loads(old_canonical_path.read_text(encoding="utf-8"))
    canonical_comparison = {
        "scene_key": scene_key,
        "old_sensor_observed_cell_count": old_canonical.get(
            "sensor_observed_cell_count"
        ),
        "new_sensor_observed_cell_count": canonical.sensor_observed_cell_count,
        "old_status_counts": old_canonical.get("status_counts"),
        "new_status_counts": dict(canonical.status_counts),
        "old_freshness": old_canonical.get("freshness"),
        "new_freshness": canonical.freshness,
        "old_conflicts": len(old_canonical.get("conflicts", ())),
        "new_conflicts": len(canonical.conflicts),
        "sensor_observed_by_view": {
            view["viewpoint_id"]: len(view["observed_cell_ids"])
            for view in views_fixed
        },
    }
    _write_json(
        OUT / "canonical" / f"{scene_key}_comparison.json",
        canonical_comparison,
    )
    return {
        "audit": audit,
        "audit_path": str(OUT / "depth" / f"{scene_key}_audit.json"),
        "canonical_comparison": canonical_comparison,
        "observed_by_cell": observed_all,
        "occluded_by_cell": occluded_all,
        "unknown_by_cell": unknown_all,
        "scene_id": scene_id,
    }


def _reassess_scene(scene_key: str, fixed: dict, *, max_rounds: int) -> dict:
    source_scene = SOURCE_CAP180207 / "evidence" / scene_key
    occupancy, _ = _load_occupancy(source_scene / "occupancy.json")
    ego = _load_ego(source_scene / "ego_state.json")
    target = _target_for(scene_key)
    footprint = _footprint(target)
    inputs = occupancy_assessment_inputs(occupancy, footprint)
    plan = _plan_from_regeneration(
        SOURCE_CAP180207 / "evaluation" / scene_key / "regeneration.json",
        scene_id=str(occupancy.scene_id),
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
    fixed_evidence = SOURCE_EVIDENCE / scene_key
    updated = ConnectorEvidenceContext(
        scene_id=base.scene_id,
        observation_id=str(occupancy.source_run_id),
        frame=base.frame,
        captured_at_utc=base.captured_at_utc,
        source=(
            "CAP-18.03-01-FIX-01 corrected depth + reconciliation over "
            "CAP-18.02-07 occupancy"
        ),
        freshness="FRESH",
        target_identity=dict(base.target_identity),
        boundary_records=base.boundary_records,
        boundary_verified=False,
        target_verified_boundary=False,
        cell_evidence=dict(base.cell_evidence),
        physical_objects=_physical_objects(fixed_evidence / "static_geometry.json"),
        reconciled_cells=_reconciled_cells(fixed_evidence / "reconciliation.json"),
        sensor_observed_cells=fixed["observed_by_cell"],
        sensor_occluded_cells=fixed["occluded_by_cell"],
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
    route = assess_complete_route_feasibility(
        wrapper,
        current_pose=ego.to_vehicle_start(),
        now_utc=datetime.fromisoformat(ego.captured_at_utc),
        max_start_age_s=30.0,
        scene_evidence=updated,
        connector_assessment=after,
    )

    def counts(assessment):
        return {
            "classification_counts": dict(assessment.classification_counts),
            "all_class_counts": dict(assessment.all_class_counts),
            "required_evidence": list(assessment.required_evidence),
            "route_state": assessment.route_state,
            "route_classes": list(assessment.route_classes),
            "sensor_observed_cell_count": sum(
                int((item.sensor_coverage or {}).get("observed_cell_count", 0))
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
        }

    changes = []
    old_by_id = {item.candidate_id: item for item in before.candidates}
    for item in after.candidates:
        old = old_by_id.get(item.candidate_id)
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
                    "before_reasons": list(old.reasons),
                    "after_reasons": list(item.reasons),
                }
            )

    regeneration = plan_rejection_driven_regeneration(
        target,
        ego,
        occupancy,
        scene_id=str(occupancy.scene_id),
        task_id=f"{TASK_ID}-{scene_key}",
        max_rounds=max_rounds,
        round1_max_endpoints=5,
        max_candidates=40,
        assessment_now_utc=datetime.fromisoformat(ego.captured_at_utc),
        connector_evidence=updated,
    )
    regeneration.save(
        OUT / "regeneration" / scene_key / "regeneration.json",
        include_candidates=True,
    )
    regeneration_sensor = []
    for round_ in regeneration.rounds:
        assessment = round_.assessment
        if assessment is None:
            continue
        regeneration_sensor.append(
            {
                "round": round_.round_index,
                "candidate_count": len(assessment.candidates),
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
            }
        )
    comparison = {
        "task_id": TASK_ID,
        "scene_key": scene_key,
        "scene_id": str(occupancy.scene_id),
        "before": counts(before),
        "after": counts(after),
        "changed_candidate_count": len(changes),
        "changes": changes[:50],
        "route_after": {
            "ok": route["ok"],
            "state": route["state"],
            "reasons": list(route["reasons"]),
            "connector_route_state": route.get("connector_route_state"),
            "connector_required_evidence": list(
                route.get("connector_required_evidence") or ()
            ),
        },
        "regeneration": {
            "summary": regeneration.summary(),
            "strategy": (
                None
                if regeneration.strategy is None
                else regeneration.strategy.strategy_id
            ),
            "sensor_rounds": regeneration_sensor,
        },
        "safety": {
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
    }
    _write_json(OUT / "evaluation" / scene_key / "comparison.json", comparison)
    _write_json(
        OUT / "evaluation" / scene_key / "connector_assessment_after.json",
        after.to_metadata(include_candidates=True),
    )
    _write_json(
        OUT / "evaluation" / scene_key / "route_feasibility_after.json",
        route,
    )
    return comparison


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene",
        action="append",
        choices=("east11", "bay03", "bay11"),
    )
    parser.add_argument("--max-rounds", type=int, default=2, choices=(1, 2))
    args = parser.parse_args(argv)
    scenes = args.scene or ["east11", "bay03", "bay11"]
    summary = {}
    for scene_key in scenes:
        try:
            fixed = _recompute_scene(scene_key)
            evaluation = _reassess_scene(
                scene_key,
                fixed,
                max_rounds=args.max_rounds,
            )
            summary[scene_key] = {
                "audit": fixed["audit"],
                "canonical_comparison": fixed["canonical_comparison"],
                "evaluation": evaluation,
            }
        except Exception as error:  # noqa: BLE001
            summary[scene_key] = {
                "status": "FAILED",
                "error": f"{type(error).__name__}: {error}",
            }
    _write_json(OUT / "summary.json", summary)
    print(json.dumps(summary, indent=1, ensure_ascii=False, default=str))
    return 0 if all("error" not in item for item in summary.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())