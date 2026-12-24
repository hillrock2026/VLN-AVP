"""CAP-SIM-LOOP-12-WP2-R1 Phase E: counterfactual LOOP-09 offline replay.

The replay combines the real LOOP-09 Alignment terminal pose / saved target
geometry with the real LOOP-11-05 Reverse qualification artifact.  It is
explicitly labelled counterfactual: LOOP-09 did not consume LOOP-11-05 data.

Obstacle geometry is never guessed.  The LOOP-09 29-point obstacle probe is not
preserved with that run, so without an explicitly supplied, provenance-labelled
probe the replay keeps clearance UNKNOWN and returns SAFE_STOP.
"""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.bidirectional_staging_discovery import (
    CANDIDATE_DISPOSITION_PLANNING_ONLY,
    CANDIDATE_DISPOSITION_READY,
    ENTRY_STATUS_EXECUTION_READY,
    discover_bidirectional_staging_pose,
)
from vln.carla.entry_maneuvers import qualify_production_entry_route
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_OFFLINE,
    ClosedLoopEvidence,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS
from vln.carla.parking_geometry import Footprint
from vln.carla.reverse_staging_evaluation import (
    DIRECTION_CLASS_FORWARD_ONLY,
    DIRECTION_CLASS_MIXED,
    DIRECTION_CLASS_REVERSE_ONLY,
    EVALUATION_FEASIBLE,
    obstacle_geometry_metadata,
)
from vln.carla.reverse_staging_profile import (
    PROFILE_MODE_OFFLINE_REPLAY,
    load_reverse_staging_profile,
    validate_reverse_staging_profile,
)
from vln.carla.underground_carpark_parking import (
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.carla.wp3a_geometry_adapter import load_wp3a_live_ego_pose
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import (
    ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
)

__all__ = [
    "LOOP12_OFFLINE_REPLAY_SCHEMA",
    "LOOP12_WP2_R2_OFFLINE_REPLAY_SCHEMA",
    "run_loop09_offline_replay",
    "run_loop09_wp2_r2_offline_replay",
]

LOOP12_OFFLINE_REPLAY_SCHEMA = "vln.carla.loop12_offline_replay.v1"
LOOP12_WP2_R2_OFFLINE_REPLAY_SCHEMA = (
    "vln.carla.loop12_wp2_r2_offline_replay.v1"
)
_REPLAY_LABEL = "COUNTERFACTUAL_OFFLINE_REPLAY_NOT_LOOP09_ORIGINAL_INPUT"
_WP2_R2_REPLAY_LABEL = (
    "COUNTERFACTUAL_OFFLINE_REPLAY_WP2_R2_MEASURED_SUPPORT_ALIGNED_"
    "NOT_LOOP09_ORIGINAL_INPUT"
)
_LOOP09_EXPECTED_POSE_COUNT = 107


def _read_json(path: Path) -> Any:
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def _load_obstacle_probe(
    path: Optional[str | Path],
    *,
    source: Optional[str] = None,
) -> tuple[tuple[tuple[float, float], ...], Optional[str], dict]:
    if path is None:
        metadata = obstacle_geometry_metadata((), source=source)
        return (), None, metadata
    probe_path = Path(path)
    payload = _read_json(probe_path)
    raw_points = payload.get("obstacle_points") if isinstance(payload, Mapping) else None
    if not isinstance(raw_points, (list, tuple)) or not raw_points:
        metadata = obstacle_geometry_metadata((), source=source or str(probe_path))
        metadata["reason"] = "provided_obstacle_probe_missing_obstacle_points"
        return (), str(probe_path), metadata
    points = tuple(
        (float(point[0]), float(point[1]))
        for point in raw_points
        if isinstance(point, (list, tuple)) and len(point) >= 2
    )
    provenance_source = source or str(probe_path)
    metadata = obstacle_geometry_metadata(points, source=provenance_source)
    metadata["probe_generated_utc"] = payload.get("generated_utc")
    metadata["probe_carla_map"] = (
        (payload.get("carla") or {}).get("map")
        if isinstance(payload.get("carla"), Mapping)
        else None
    )
    return points, provenance_source, metadata


def _load_loop09_forward_evidence(
    loop09_dir: Path,
) -> tuple[ClosedLoopEvidence, Any, dict, dict]:
    alignment_dir = loop09_dir / "alignment"
    entry_feasibility = _read_json(alignment_dir / "entry_feasibility.json")
    reposition = _read_json(alignment_dir / "reposition.json")
    snapshot = _read_json(loop09_dir / "live_scene_snapshot.json")
    provenance = entry_feasibility["evidence_provenance"]
    steering_evidence = reposition["steering_evidence"]
    ego_type = ((snapshot.get("ego_state") or {}).get("type_id")) or (
        "vehicle.dodge.charger"
    )
    map_name = (
        (snapshot.get("world_identity") or {}).get("map_name")
        or "Carla/Maps/UndergroundCarPark"
    )
    evidence = ClosedLoopEvidence(
        source_id=str(provenance.get("source_id") or "paired_telemetry_analysis"),
        provenance=tuple(str(item) for item in (provenance.get("provenance") or ())),
        quality=str(provenance.get("quality") or "REAL_CARLA_INFERRED_FROM_YAW"),
        vehicle=str(ego_type),
        map_name=str(map_name),
        speed_range_mps=(0.0, 0.0),
        sample_count=int(steering_evidence.get("sample_count") or 0),
        high_command_sample_count=int(
            steering_evidence.get("high_command_sample_count")
            or provenance.get("high_command_sample_count")
            or 0
        ),
        response_ratio_low=float(provenance["response_ratio_low"]),
        response_ratio_median=float(provenance["response_ratio_median"]),
        response_ratio_high=float(provenance["response_ratio_high"]),
        max_observed_command=float(
            steering_evidence.get("max_observed_command") or 0.0
        ),
        notes=(
            "LOOP-09 archived forward closed-loop evidence reconstructed from "
            "saved evidence_provenance/steering_evidence metadata for "
            "counterfactual offline replay; not a fresh measurement."
        ),
        scope_notes=(
            "single vehicle/scene/run; speed range not preserved in the LOOP-09 "
            "archived summary"
        ),
        captured_at=(
            str(provenance.get("timestamp"))
            if provenance.get("timestamp")
            else None
        ),
        source_episode_id=(
            str(provenance.get("source_episode_id"))
            if provenance.get("source_episode_id")
            else None
        ),
        source_telemetry_ref=(
            str(provenance.get("source_telemetry_ref"))
            if provenance.get("source_telemetry_ref")
            else None
        ),
        measurement_method=(
            "archived_loop09_forward_closed_loop_provenance_offline_replay"
        ),
        support_envelope_deg=(
            float(steering_evidence["support_envelope_deg"])
            if steering_evidence.get("support_envelope_deg") is not None
            else None
        ),
        phase_qualification=(
            dict(steering_evidence.get("phase_qualification"))
            if isinstance(steering_evidence.get("phase_qualification"), Mapping)
            else None
        ),
    )
    validity = evaluate_steering_evidence_validity(
        evidence,
        mode=EVIDENCE_MODE_OFFLINE,
        expectation=None,
    )
    meta = {
        "source": "LOOP-09 archived forward closed-loop evidence metadata",
        "evidence_source_id": evidence.source_id,
        "captured_at": evidence.captured_at,
        "quality": evidence.quality,
        "vehicle": evidence.vehicle,
        "map_name": evidence.map_name,
        "sample_count": evidence.sample_count,
        "high_command_sample_count": evidence.high_command_sample_count,
        "support_envelope_deg": evidence.support_envelope_deg,
        "response_ratio_low": evidence.response_ratio_low,
        "response_ratio_median": evidence.response_ratio_median,
        "response_ratio_high": evidence.response_ratio_high,
        "validity": validity.to_metadata(),
        "speed_range_note": "speed range not preserved in LOOP-09 archived summary",
        "non_claim": (
            "Offline replay input only; this does not make LOOP-09 evidence "
            "currently fresh production evidence."
        ),
    }
    return evidence, validity, meta, provenance


def _candidate_stage_flags(candidate: Mapping[str, Any]) -> dict:
    compatibility = candidate.get("measured_response_compatibility") or {}
    clearance = candidate.get("clearance") or {}
    preview = candidate.get("preview")
    entry = candidate.get("entry_evaluation") or {}
    response_ok = bool(compatibility.get("ok"))
    continuity = candidate.get("topology_continuity") or {}
    if "ok" in continuity:
        gear_ok = bool(continuity.get("ok"))
    else:
        gear_ok = not any(
            str(reason).startswith(
                (
                    "gear_",
                    "cusp_",
                    "topology_",
                    "illegal_direction",
                    "primitive_non_positive",
                )
            )
            for reason in (candidate.get("reasons") or ())
        )
    clearance_status = clearance.get("status")
    clearance_ok = clearance_status == "CLEAR"
    preview_ok = True if not preview else bool(preview.get("ok"))
    endpoint_ok = (
        candidate.get("status") == EVALUATION_FEASIBLE
    )
    entry_ok = entry.get("status") == ENTRY_STATUS_EXECUTION_READY
    forward_only_ready = (
        candidate.get("direction_class") == DIRECTION_CLASS_FORWARD_ONLY
        and candidate.get("disposition") == CANDIDATE_DISPOSITION_READY
    )
    return {
        "response_compatibility": response_ok,
        "gear_transition_validation": gear_ok,
        "clearance_clear": clearance_ok,
        "clearance_status": clearance_status,
        "preview_ok": preview_ok,
        "restaging_feasible": endpoint_ok,
        "entry_execution_ready": entry_ok,
        "candidate_ready": forward_only_ready,
        "entry_status": entry.get("status"),
        "clearance_unknown": clearance_status == "UNKNOWN",
        "clearance_blocked": clearance_status == "BLOCKED",
        "preview_status": None if not preview else preview.get("status"),
    }


def _direction_summary(candidates: Sequence[Mapping[str, Any]]) -> dict:
    summary = {}
    for direction_class in (
        DIRECTION_CLASS_FORWARD_ONLY,
        DIRECTION_CLASS_REVERSE_ONLY,
        DIRECTION_CLASS_MIXED,
    ):
        rows = [
            candidate
            for candidate in candidates
            if candidate.get("direction_class") == direction_class
        ]
        status_counts: dict[str, int] = {}
        disposition_counts: dict[str, int] = {}
        topology_counts: dict[str, int] = {}
        entry_status_counts: dict[str, int] = {}
        clearance_status_counts: dict[str, int] = {}
        preview_status_counts: dict[str, int] = {}
        reason_counts: dict[str, int] = {}
        warning_counts: dict[str, int] = {}
        stage_pass = {
            "response_compatibility": 0,
            "gear_transition_validation": 0,
            "clearance_clear": 0,
            "preview_ok": 0,
            "restaging_feasible": 0,
            "entry_execution_ready": 0,
            "candidate_ready": 0,
        }
        for candidate in rows:
            status_counts[candidate.get("status")] = (
                status_counts.get(candidate.get("status"), 0) + 1
            )
            disposition_counts[candidate.get("disposition")] = (
                disposition_counts.get(candidate.get("disposition"), 0) + 1
            )
            topology_counts[candidate.get("topology")] = (
                topology_counts.get(candidate.get("topology"), 0) + 1
            )
            entry_status = (candidate.get("entry_evaluation") or {}).get(
                "status"
            )
            entry_status_counts[entry_status] = (
                entry_status_counts.get(entry_status, 0) + 1
            )
            clearance_status = (candidate.get("clearance") or {}).get("status")
            clearance_status_counts[clearance_status] = (
                clearance_status_counts.get(clearance_status, 0) + 1
            )
            preview = candidate.get("preview")
            preview_status = (
                None if not preview else preview.get("status")
            )
            preview_status_counts[str(preview_status)] = (
                preview_status_counts.get(str(preview_status), 0) + 1
            )
            for reason in candidate.get("reasons") or ():
                key = str(reason).split(":")[0]
                reason_counts[key] = reason_counts.get(key, 0) + 1
            for warning in candidate.get("warnings") or ():
                key = str(warning).split(":")[0]
                warning_counts[key] = warning_counts.get(key, 0) + 1
            flags = _candidate_stage_flags(candidate)
            for key in stage_pass:
                if flags.get(key):
                    stage_pass[key] += 1
        summary[direction_class] = {
            "candidate_count": len(rows),
            "status_counts": status_counts,
            "disposition_counts": disposition_counts,
            "topology_counts": topology_counts,
            "entry_status_counts": entry_status_counts,
            "clearance_status_counts": clearance_status_counts,
            "preview_status_counts": preview_status_counts,
            "top_reason_prefixes": dict(
                sorted(reason_counts.items(), key=lambda item: (-item[1], item[0]))[:12]
            ),
            "top_warning_prefixes": dict(
                sorted(warning_counts.items(), key=lambda item: (-item[1], item[0]))[:12]
            ),
            "stage_passing_counts": stage_pass,
        }
    return summary


def _earliest_blocker(
    candidates: Sequence[Mapping[str, Any]],
    *,
    discovery: Mapping[str, Any],
    obstacle_geometry: Mapping[str, Any],
) -> dict:
    if not candidates:
        return {
            "stage": "candidate_generation",
            "reason": discovery.get("termination_reason")
            or "no_candidates_generated",
            "detail": "No forward, reverse-only or mixed candidate was evaluated.",
        }
    stages = (
        ("measured_response_compatibility", "response_compatibility"),
        ("gear_transition_validation", "gear_transition_validation"),
        ("clearance", "clearance_clear"),
        ("reverse_preview", "preview_ok"),
        ("restaging_feasibility", "restaging_feasible"),
        ("entry_endpoint", "entry_execution_ready"),
        ("execution_validation", "candidate_ready"),
    )
    remaining = list(candidates)
    for stage_name, flag_name in stages:
        passed = [
            candidate
            for candidate in remaining
            if _candidate_stage_flags(candidate).get(flag_name)
        ]
        if passed:
            remaining = passed
            continue
        reason_counts: dict[str, int] = {}
        for candidate in remaining:
            if stage_name == "clearance":
                status = (candidate.get("clearance") or {}).get("status")
                reason_counts[f"clearance_{status}"] = (
                    reason_counts.get(f"clearance_{status}", 0) + 1
                )
                for reason in (candidate.get("clearance") or {}).get(
                    "reasons", ()
                ):
                    key = str(reason).split(":")[0]
                    reason_counts[key] = reason_counts.get(key, 0) + 1
            elif stage_name == "measured_response_compatibility":
                for reason in (
                    candidate.get("measured_response_compatibility") or {}
                ).get("reasons", ()):
                    key = str(reason).split(":")[0]
                    reason_counts[key] = reason_counts.get(key, 0) + 1
            elif stage_name == "reverse_preview":
                preview = candidate.get("preview") or {}
                if preview.get("applicable") is False:
                    reason_counts["not_applicable_forward_only"] = (
                        reason_counts.get("not_applicable_forward_only", 0) + 1
                    )
                for reason in preview.get("reasons", ()):
                    key = str(reason).split(":")[0]
                    reason_counts[key] = reason_counts.get(key, 0) + 1
            elif stage_name == "entry_endpoint":
                entry = candidate.get("entry_evaluation") or {}
                reason_counts[str(entry.get("status"))] = (
                    reason_counts.get(str(entry.get("status")), 0) + 1
                )
                for reason in entry.get("reasons", ()):
                    key = str(reason).split(":")[0]
                    reason_counts[key] = reason_counts.get(key, 0) + 1
            elif stage_name == "execution_validation":
                reason_counts[str(candidate.get("disposition"))] = (
                    reason_counts.get(str(candidate.get("disposition")), 0) + 1
                )
            else:
                for reason in candidate.get("reasons", ()):
                    key = str(reason).split(":")[0]
                    reason_counts[key] = reason_counts.get(key, 0) + 1
        if stage_name == "clearance" and obstacle_geometry.get("status") != "PROVIDED":
            reason_counts["obstacle_geometry_provenance_missing"] = len(remaining)
        return {
            "stage": stage_name,
            "candidates_reaching_stage": len(remaining),
            "reason_counts": dict(
                sorted(reason_counts.items(), key=lambda item: (-item[1], item[0]))[:12]
            ),
            "candidate_ids_sample": [
                candidate.get("candidate_id") for candidate in remaining[:5]
            ],
        }
    return {
        "stage": "none",
        "reason": "all stages passed",
        "candidates_reaching_stage": len(remaining),
    }


def _selector_invocation_summary(
    selector_key: tuple[Any, Any],
    invocations: Sequence[Mapping[str, Any]],
) -> dict:
    status_counts: dict[str, int] = {}
    totals: dict[str, int] = {
        "generated": 0,
        "validated": 0,
        "rejected": 0,
        "unknown": 0,
        "not_executable": 0,
    }
    execution_ready_count = 0
    for record in invocations:
        status = str(record.get("output_decision") or "UNKNOWN")
        status_counts[status] = status_counts.get(status, 0) + 1
        if record.get("output_execution_ready"):
            execution_ready_count += 1
        counts = record.get("input_candidate_counts") or {}
        if isinstance(counts, Mapping):
            for key, value in counts.items():
                if isinstance(value, (int, float)) and str(key) in totals:
                    totals[str(key)] += int(value)
    return {
        "registry": "vln.carla.entry_scene.ENTRY_ROUTE_SELECTORS",
        "selector_key": [str(selector_key[0]), str(selector_key[1])],
        "invocation_count": len(invocations),
        "output_decision_counts": status_counts,
        "output_execution_ready_count": execution_ready_count,
        "input_candidate_count_totals": totals,
        "invocations": [dict(record) for record in invocations],
    }


def _qualification_invocation_summary(
    invocations: Sequence[Mapping[str, Any]],
) -> dict:
    reason_counts: dict[str, int] = {}
    for record in invocations:
        for reason in record.get("reasons") or ():
            key = str(reason).split(":")[0]
            reason_counts[key] = reason_counts.get(key, 0) + 1
    return {
        "invocation_count": len(invocations),
        "ok_count": sum(1 for record in invocations if record.get("ok")),
        "execution_ready_count": sum(
            1 for record in invocations if record.get("execution_ready")
        ),
        "reason_counts": dict(
            sorted(
                reason_counts.items(),
                key=lambda item: (-item[1], item[0]),
            )[:20]
        ),
        "invocations": [dict(record) for record in invocations],
    }


def run_loop09_offline_replay(
    loop09_evidence_dir: str | Path,
    loop11_evidence_dir: str | Path,
    *,
    now_utc: Optional[datetime] = None,
    pose_limit: Optional[int] = None,
    obstacle_probe_path: Optional[str | Path] = None,
    obstacle_geometry_source: Optional[str] = None,
    pose_input_path: Optional[str | Path] = None,
    max_generated_per_pose: int = 100,
    max_evaluated_per_pose: int = 12,
    include_reeds_shepp: bool = False,
    entry_qualification_fn: Optional[Callable[..., Any]] = None,
    preview_uncertainty_sigma: float = 1.0,
) -> dict:
    root09 = Path(loop09_evidence_dir)
    root11 = Path(loop11_evidence_dir)
    result09 = _read_json(root09 / "result.json")
    alignment_result = _read_json(root09 / "alignment" / "result.json")
    final_state = alignment_result["final_state"]
    historical_pose = (
        float(final_state["x"]),
        float(final_state["y"]),
        float(final_state["yaw_rad"]),
    )
    pose_input = (
        load_wp3a_live_ego_pose(pose_input_path)
        if pose_input_path is not None
        else None
    )
    if pose_input is not None:
        current_pose = tuple(float(v) for v in pose_input["pose"])
        current_pose_source = "WP3A_LIVE_EGO_SNAPSHOT"
    else:
        current_pose = historical_pose
        current_pose_source = "HISTORICAL_LOOP09_ALIGNMENT_FINAL_STATE"
    target = result09.get("target") or alignment_result["target"]
    bay_polygon = tuple(
        (float(point[0]), float(point[1])) for point in target["bay_polygon"]
    )
    footprint_meta = target["footprint"]
    footprint = Footprint(
        half_length=float(footprint_meta["half_length_m"]),
        half_width=float(footprint_meta["half_width_m"]),
        front_margin=float(footprint_meta.get("front_margin_m", 0.3)),
    )
    reference_xy = tuple(float(v) for v in target["reference_xy"])
    reference_heading = float(target["reference_heading_rad"])
    entry_xy = tuple(float(v) for v in target["entry_xy"])
    region = target["region"]
    region_y_min = float(region["y_min"])
    region_y_max = float(region["y_max"])
    boundary_clearance = float(target["tolerances"]["boundary_clearance_m"])
    tolerances = EntryTolerances()
    budget = EntryBudget()

    profile = load_reverse_staging_profile(root11)
    replay_now = now_utc or datetime.now(timezone.utc)
    profile_use = validate_reverse_staging_profile(
        profile,
        mode=PROFILE_MODE_OFFLINE_REPLAY,
        now_utc=replay_now,
    )
    obstacle_points, resolved_source, obstacle_geo = _load_obstacle_probe(
        obstacle_probe_path,
        source=obstacle_geometry_source,
    )
    forward_evidence, forward_validity, forward_meta, forward_provenance = (
        _load_loop09_forward_evidence(root09)
    )
    selector_key = (str(target["bay_id"]), str(target["slot_node_id"]))
    base_entry_route_selector = ENTRY_ROUTE_SELECTORS.get(selector_key)
    if base_entry_route_selector is None:
        raise ValueError(
            f"no production Entry route selector for {selector_key!r}"
        )
    selector_invocations: list[dict] = []

    def entry_route_selector(**kwargs: Any):
        pose_arg = kwargs.get("actual_pose")
        obstacles_arg = kwargs.get("obstacle_points") or ()
        record: dict[str, Any] = {
            "invocation_index": len(selector_invocations) + 1,
            "task_id": kwargs.get("task_id"),
            "start_pose": (
                [round(float(v), 6) for v in pose_arg]
                if isinstance(pose_arg, (list, tuple)) and len(pose_arg) == 3
                else None
            ),
            "obstacle_point_count": (
                len(obstacles_arg)
                if isinstance(obstacles_arg, (list, tuple))
                else None
            ),
            "recover_from_rejection": bool(
                kwargs.get("recover_from_rejection")
            ),
            "include_alignment_replan": bool(
                kwargs.get("include_alignment_replan")
            ),
        }
        try:
            route, raw_audit = base_entry_route_selector(**kwargs)
        except Exception as error:  # noqa: BLE001 - recorded then re-raised
            record["output_decision"] = "SELECTOR_ERROR"
            record["error"] = f"{type(error).__name__}: {error}"
            selector_invocations.append(record)
            raise
        audit = dict(raw_audit) if isinstance(raw_audit, Mapping) else {}
        selection = audit.get("candidate_selection")
        selection = selection if isinstance(selection, Mapping) else {}
        counts = selection.get("counts")
        counts = counts if isinstance(counts, Mapping) else {}
        reachability = audit.get("reachability")
        reachability = (
            reachability if isinstance(reachability, Mapping) else {}
        )
        input_counts = {
            str(key): int(value)
            for key, value in counts.items()
            if isinstance(value, (int, float))
        }
        record.update(
            {
                "output_decision": selection.get("status") or "UNKNOWN",
                "route_present": route is not None,
                "route_source": (
                    getattr(route, "source", None)
                    if route is not None
                    else None
                ),
                "route_hash": (
                    getattr(route, "route_hash", None)
                    if route is not None
                    else None
                ),
                "input_candidate_counts": input_counts,
                "input_generated_candidate_count": int(
                    input_counts.get("generated", 0)
                ),
                "output_execution_ready": bool(
                    audit.get("execution_ready")
                ),
                "output_selected_candidate_id": selection.get(
                    "selected_candidate_id"
                ),
                "output_reachability": reachability.get(
                    "overall_reachability"
                ),
                "output_selection_reasons": [
                    str(item) for item in (selection.get("reasons") or ())
                ][:8],
                "output_audit_reasons": [
                    str(item) for item in (audit.get("reasons") or ())
                ][:8],
            }
        )
        selector_invocations.append(record)
        return route, audit

    qualification_invocations: list[dict] = []
    base_qualification_fn = (
        entry_qualification_fn or qualify_production_entry_route
    )

    def recording_qualification_fn(**kwargs: Any):
        pose_arg = kwargs.get("start_pose")
        obstacles_arg = kwargs.get("obstacle_points") or ()
        record: dict[str, Any] = {
            "invocation_index": len(qualification_invocations) + 1,
            "task_id": kwargs.get("task_id"),
            "start_pose": (
                [round(float(v), 6) for v in pose_arg]
                if isinstance(pose_arg, (list, tuple)) and len(pose_arg) == 3
                else None
            ),
            "obstacle_point_count": (
                len(obstacles_arg)
                if isinstance(obstacles_arg, (list, tuple))
                else None
            ),
        }
        try:
            qualification = base_qualification_fn(**kwargs)
        except Exception as error:  # noqa: BLE001 - recorded then re-raised
            record["status"] = "QUALIFICATION_ERROR"
            record["error"] = f"{type(error).__name__}: {error}"
            qualification_invocations.append(record)
            raise
        reasons = [
            str(item)
            for item in (getattr(qualification, "reasons", ()) or ())
        ]
        record.update(
            {
                "ok": bool(getattr(qualification, "ok", False)),
                "execution_ready": bool(
                    getattr(qualification, "execution_ready", False)
                ),
                "overall_reachability": getattr(
                    qualification, "overall_reachability", None
                ),
                "required_steer_deg": getattr(
                    qualification, "required_steer_deg", None
                ),
                "min_obstacle_clearance_m": getattr(
                    qualification, "min_obstacle_clearance_m", None
                ),
                "route_length_m": getattr(
                    qualification, "route_length_m", None
                ),
                "reasons": reasons[:12],
            }
        )
        qualification_invocations.append(record)
        return qualification

    discovery = discover_bidirectional_staging_pose(
        task_id=str(result09.get("task_id") or "cap-sim-loop-12-wp2-replay"),
        current_pose=current_pose,
        production_route=None,
        entry_xy=entry_xy,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=bay_polygon,
        footprint=footprint,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        boundary_clearance_m=boundary_clearance,
        closed_loop_evidence=forward_evidence,
        evidence_expectation=None,
        evidence_validity=forward_validity,
        entry_route_selector=entry_route_selector,
        entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
        alignment_reference_xy=reference_xy,
        alignment_reference_heading_rad=reference_heading,
        lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
        longitudinal_offsets=ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
        heading_offsets_deg=ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
        region_y_min=region_y_min,
        region_y_max=region_y_max,
        max_candidates=None,
        max_selector_invocations=20,
        require_tracking_preview=True,
        evidence_deadline=None,
        evidence_clock=None,
        performance_recorder=None,
        reverse_profile=profile,
        reverse_profile_mode=PROFILE_MODE_OFFLINE_REPLAY,
        reverse_profile_now_utc=replay_now,
        allow_offline_evidence=True,
        obstacle_geometry_source=resolved_source,
        entry_qualification_fn=recording_qualification_fn,
        max_generated_per_pose=max_generated_per_pose,
        max_evaluated_per_pose=max_evaluated_per_pose,
        include_reeds_shepp=include_reeds_shepp,
        preview_uncertainty_sigma=preview_uncertainty_sigma,
        max_poses=pose_limit,
    )
    candidates = discovery.get("candidates") or []
    direction_summary = _direction_summary(candidates)
    earliest_blocker = _earliest_blocker(
        candidates,
        discovery=discovery,
        obstacle_geometry=obstacle_geo,
    )
    generated_pose_count = discovery.get("search_bounds", {}).get(
        "domain_pose_count", discovery.get("poses_enumerated")
    )
    selector_summary = _selector_invocation_summary(
        selector_key, selector_invocations
    )
    qualification_summary = _qualification_invocation_summary(
        qualification_invocations
    )
    pose_input_metadata = (
        None
        if pose_input is None
        else {**pose_input, "pose": list(pose_input["pose"])}
    )
    input_lineage = {
        "historical_replay_input": {
            "role": "HISTORICAL_REPLAY_INPUT",
            "source": str(root09 / "alignment" / "result.json"),
            "alignment_final_state": {
                "x": historical_pose[0],
                "y": historical_pose[1],
                "yaw_rad": historical_pose[2],
                "yaw_deg": round(math.degrees(historical_pose[2]), 4),
            },
            "used_as_current_pose": pose_input is None,
        },
        "wp3a_live_snapshot_input": {
            "role": "WP3A_LIVE_SNAPSHOT_INPUT",
            "available": pose_input is not None,
            "used_as_current_pose": pose_input is not None,
            "pose_input": pose_input_metadata,
            "obstacle_geometry_source": resolved_source,
        },
        "evaluation_mode": "OFFLINE_COUNTERFACTUAL_EVALUATION",
        "offline_counterfactual": True,
        "live_execution_ready": False,
    }
    summary = {
        "schema": LOOP12_OFFLINE_REPLAY_SCHEMA,
        "replay_label": _REPLAY_LABEL,
        "counterfactual": True,
        "loop09_original_run_consumed_loop11": False,
        "real_carla_motion_executed": False,
        "agent_kernel_called": False,
        "input_lineage": input_lineage,
        "label_note": (
            "LOOP-09 originally ran forward-only and did not consume LOOP-11-05 "
            "reverse calibration data. This is a counterfactual offline replay."
        ),
        "inputs": {
            "loop09_evidence_dir": str(root09),
            "loop11_evidence_dir": str(root11),
            "loop09_scenario_id": result09.get("scenario_id"),
            "current_pose": {
                "x": current_pose[0],
                "y": current_pose[1],
                "yaw_rad": current_pose[2],
                "yaw_deg": round(math.degrees(current_pose[2]), 4),
                "source": current_pose_source,
            },
            "pose_input": pose_input_metadata,
            "input_lineage": input_lineage,
            "loop09_alignment_final_state": {
                "x": historical_pose[0],
                "y": historical_pose[1],
                "yaw_rad": historical_pose[2],
                "yaw_deg": round(math.degrees(historical_pose[2]), 4),
            },
            "loop09_alignment_final_verification_stage": (
                (alignment_result.get("final_verification") or {}).get("stage")
            ),
            "loop09_target": {
                "bay_id": target.get("bay_id"),
                "slot_node_id": target.get("slot_node_id"),
                "bay_polygon": [list(point) for point in bay_polygon],
                "reference_xy": list(reference_xy),
                "reference_heading_rad": reference_heading,
                "entry_xy": list(entry_xy),
                "region": dict(region),
                "footprint": dict(footprint_meta),
                "boundary_clearance_m": boundary_clearance,
                "obstacle_point_count_in_loop09": target.get(
                    "obstacle_point_count"
                ),
                "loop09_obstacle_probe_preserved": False,
            },
            "pose_domain": {
                "expected_loop09_pose_count": _LOOP09_EXPECTED_POSE_COUNT,
                "generated_pose_count": generated_pose_count,
                "current_pose_source": current_pose_source,
                "matches_loop09_count": (
                    pose_input is None
                    and pose_limit is None
                    and generated_pose_count == _LOOP09_EXPECTED_POSE_COUNT
                ),
                "offsets_source": (
                    "vln.parking.entry_restaging constants (not stored in "
                    "LOOP-09 artifact)"
                ),
                "target_pose_source": (
                    "vln.carla.underground_carpark_parking PARKING_SLOT_XY / "
                    "PARKING_SLOT_HEADING_RAD"
                ),
            },
            "forward_evidence": forward_meta,
            "reverse_profile": profile.to_metadata(),
            "reverse_profile_use": profile_use.to_metadata(),
            "obstacle_geometry": obstacle_geo,
            "obstacle_geometry_policy": (
                "LOOP-09 29-point obstacle probe is not preserved and was not "
                "reconstructed from ceiling props or Entry preview data; "
                "obstacle clearance is UNKNOWN/SAFE_STOP unless an explicitly "
                "labelled probe is supplied."
            ),
        },
        "discovery_status": discovery.get("status"),
        "discovery_decision": discovery.get("decision"),
        "termination_reason": discovery.get("termination_reason"),
        "pose_disposition_counts": discovery.get("pose_disposition_counts"),
        "candidate_count": discovery.get("candidate_count"),
        "direction_counts": discovery.get("direction_counts"),
        "direction_summary": direction_summary,
        "earliest_remaining_blocker": earliest_blocker,
        "entry_qualification_summary": qualification_summary,
        "entry_route_selector": selector_summary,
        "selected": discovery.get("selected"),
        "selected_planning": discovery.get("selected_planning"),
        "pose_dispositions": discovery.get("pose_dispositions"),
        "candidates": candidates,
        "non_claims": [
            "Counterfactual offline replay only; LOOP-09 did not consume LOOP-11-05 data.",
            "No CARLA vehicle motion, Agent-Kernel session/permit/HMAC or parking.move was invoked.",
            "LOOP-11-05 reverse qualification is historical evidence, not currently fresh production evidence.",
            "Missing obstacle geometry fails closed as UNKNOWN/SAFE_STOP; no obstacle geometry was reconstructed.",
            "Reverse/mixed candidates are planning-only and never execution-ready.",
            "Sampled footprint/hull clearance is not full swept-volume validation.",
        ],
        "discovery": discovery,
    }
    return summary


def _prefix_counts(reasons: Sequence[Any], *, limit: int = 20) -> dict:
    counts: dict[str, int] = {}
    for reason in reasons:
        key = str(reason).split(":")[0]
        counts[key] = counts.get(key, 0) + 1
    return dict(
        sorted(counts.items(), key=lambda item: (-item[1], item[0]))[:limit]
    )


def _wp2_r2_stage_metrics(candidates: Sequence[Mapping[str, Any]]) -> dict:
    response_ok = 0
    topology_valid = 0
    clearance_clear = 0
    clearance_unknown = 0
    clearance_blocked = 0
    entry_execution_ready = 0
    entry_planning_only = 0
    entry_invoked = 0
    ready = 0
    planning_only = 0
    execution_ready = 0
    support_reasons: list[str] = []
    topology_reasons: list[str] = []
    clearance_reasons: list[str] = []
    entry_reasons: list[str] = []
    candidate_reasons: list[str] = []
    per_direction: dict[str, dict[str, int]] = {}
    for candidate in candidates:
        direction_class = str(candidate.get("direction_class"))
        bucket = per_direction.setdefault(
            direction_class,
            {
                "candidate_count": 0,
                "support_compatible": 0,
                "topology_valid": 0,
                "clearance_valid": 0,
                "clearance_unknown": 0,
                "entry_qualified": 0,
                "ready": 0,
            },
        )
        bucket["candidate_count"] += 1
        flags = _candidate_stage_flags(candidate)
        if flags.get("response_compatibility"):
            response_ok += 1
            bucket["support_compatible"] += 1
        else:
            support_reasons.extend(
                (candidate.get("measured_response_compatibility") or {}).get(
                    "reasons", ()
                )
            )
        if flags.get("gear_transition_validation"):
            topology_valid += 1
            bucket["topology_valid"] += 1
        else:
            topology_reasons.extend(
                (candidate.get("topology_continuity") or {}).get(
                    "reasons", ()
                )
                or candidate.get("reasons", ())
            )
        clearance = candidate.get("clearance") or {}
        status = clearance.get("status")
        if status == "CLEAR":
            clearance_clear += 1
            bucket["clearance_valid"] += 1
        elif status == "UNKNOWN":
            clearance_unknown += 1
            bucket["clearance_unknown"] += 1
            clearance_reasons.extend(clearance.get("reasons", ()))
        elif status == "BLOCKED":
            clearance_blocked += 1
            clearance_reasons.extend(clearance.get("reasons", ()))
        entry = candidate.get("entry_evaluation") or {}
        if entry.get("invoked"):
            entry_invoked += 1
        if entry.get("status") == ENTRY_STATUS_EXECUTION_READY:
            entry_execution_ready += 1
            bucket["entry_qualified"] += 1
        elif entry.get("status") == "ENTRY_PLANNING_ONLY":
            entry_planning_only += 1
        if entry.get("status") not in (None, "NOT_EVALUATED"):
            entry_reasons.extend(entry.get("reasons", ()))
        if candidate.get("disposition") == CANDIDATE_DISPOSITION_READY:
            ready += 1
            bucket["ready"] += 1
        if candidate.get("disposition") == CANDIDATE_DISPOSITION_PLANNING_ONLY:
            planning_only += 1
        if candidate.get("execution_ready"):
            execution_ready += 1
        candidate_reasons.extend(candidate.get("reasons", ()))
    return {
        "evaluated_candidates": len(candidates),
        "support_compatible": response_ok,
        "support_incompatible": len(candidates) - response_ok,
        "topology_valid": topology_valid,
        "topology_invalid": len(candidates) - topology_valid,
        "clearance_valid": clearance_clear,
        "clearance_unknown": clearance_unknown,
        "clearance_blocked": clearance_blocked,
        "entry_qualified": entry_execution_ready,
        "entry_planning_only": entry_planning_only,
        "entry_evaluation_invoked": entry_invoked,
        "ready": ready,
        "planning_only": planning_only,
        "execution_ready": execution_ready,
        "support_compatibility": {
            "compatible": response_ok,
            "incompatible": len(candidates) - response_ok,
            "reason_counts": _prefix_counts(support_reasons),
        },
        "topology_continuity": {
            "valid": topology_valid,
            "invalid": len(candidates) - topology_valid,
            "reason_counts": _prefix_counts(topology_reasons),
        },
        "clearance": {
            "valid": clearance_clear,
            "unknown": clearance_unknown,
            "blocked": clearance_blocked,
            "reason_counts": _prefix_counts(clearance_reasons),
        },
        "entry_qualification": {
            "execution_ready": entry_execution_ready,
            "planning_only": entry_planning_only,
            "evaluation_invoked": entry_invoked,
            "reason_counts": _prefix_counts(entry_reasons),
        },
        "rejection_reasons": _prefix_counts(candidate_reasons),
        "direction_stage_counts": per_direction,
    }


def _load_baseline_replay_summary(
    baseline_replay_path: Optional[str | Path],
) -> Optional[dict]:
    if baseline_replay_path is None:
        return None
    path = Path(baseline_replay_path)
    if not path.is_file():
        return None
    payload = _read_json(path)
    if not isinstance(payload, Mapping):
        return None
    return {
        "path": str(path),
        "schema": payload.get("schema"),
        "replay_label": payload.get("replay_label"),
        "discovery_status": payload.get("discovery_status"),
        "discovery_decision": payload.get("discovery_decision"),
        "termination_reason": payload.get("termination_reason"),
        "candidate_count": payload.get("candidate_count"),
        "direction_counts": payload.get("direction_counts"),
        "pose_disposition_counts": payload.get("pose_disposition_counts"),
        "search_bounds": (
            (payload.get("discovery") or {}).get("search_bounds")
            if isinstance(payload.get("discovery"), Mapping)
            else None
        ),
    }


def run_loop09_wp2_r2_offline_replay(
    loop09_evidence_dir: str | Path,
    loop11_evidence_dir: str | Path,
    *,
    baseline_replay_path: Optional[str | Path] = None,
    now_utc: Optional[datetime] = None,
    pose_limit: Optional[int] = None,
    obstacle_probe_path: Optional[str | Path] = None,
    obstacle_geometry_source: Optional[str] = None,
    pose_input_path: Optional[str | Path] = None,
    max_generated_per_pose: int = 80,
    max_evaluated_per_pose: int = 3,
    include_reeds_shepp: bool = False,
    entry_qualification_fn: Optional[Callable[..., Any]] = None,
    preview_uncertainty_sigma: float = 1.0,
) -> dict:
    """WP2-R2 measured-support-aligned counterfactual offline replay."""

    result = run_loop09_offline_replay(
        loop09_evidence_dir,
        loop11_evidence_dir,
        now_utc=now_utc,
        pose_limit=pose_limit,
        obstacle_probe_path=obstacle_probe_path,
        obstacle_geometry_source=obstacle_geometry_source,
        pose_input_path=pose_input_path,
        max_generated_per_pose=max_generated_per_pose,
        max_evaluated_per_pose=max_evaluated_per_pose,
        include_reeds_shepp=include_reeds_shepp,
        entry_qualification_fn=entry_qualification_fn,
        preview_uncertainty_sigma=preview_uncertainty_sigma,
    )
    discovery = result["discovery"]
    candidates = result["candidates"]
    stage_metrics = _wp2_r2_stage_metrics(candidates)
    generation_counts = dict(
        discovery.get("candidate_generation_counts") or {}
    )
    evaluated = int(stage_metrics["evaluated_candidates"])
    baseline = _load_baseline_replay_summary(baseline_replay_path)
    baseline_candidate_count = (
        None if baseline is None else baseline.get("candidate_count")
    )
    comparison = {
        "wp2_r1_candidate_count": baseline_candidate_count,
        "wp2_r2_topology_generated_total": int(
            generation_counts.get("forward_generated_total", 0)
        )
        + int(generation_counts.get("reverse_mixed_generated_total", 0)),
        "wp2_r2_forward_generated_total": int(
            generation_counts.get("forward_generated_total", 0)
        ),
        "wp2_r2_reverse_mixed_generated_total": int(
            generation_counts.get("reverse_mixed_generated_total", 0)
        ),
        "wp2_r2_evaluated_candidate_count": evaluated,
        "wp2_r2_support_compatible": int(stage_metrics["support_compatible"]),
        "wp2_r2_topology_valid": int(stage_metrics["topology_valid"]),
        "wp2_r2_clearance_valid": int(stage_metrics["clearance_valid"]),
        "wp2_r2_entry_qualified": int(stage_metrics["entry_qualified"]),
        "wp2_r2_ready": int(stage_metrics["ready"]),
    }
    inputs = dict(result["inputs"])
    inputs["wp2_r2_replay_bounds"] = {
        "pose_limit": pose_limit,
        "max_generated_per_pose": int(max_generated_per_pose),
        "max_evaluated_per_pose": int(max_evaluated_per_pose),
        "include_reeds_shepp": bool(include_reeds_shepp),
        "preview_uncertainty_sigma": float(preview_uncertainty_sigma),
    }
    profile_use = dict(inputs.get("reverse_profile_use") or {})
    calibration_freshness = {
        "mode": profile_use.get("mode"),
        "usable": profile_use.get("usable"),
        "live_eligible": profile_use.get("live_eligible"),
        "replay_eligible": profile_use.get("replay_eligible"),
        "production_fresh": profile_use.get("production_fresh"),
        "offline_replay": profile_use.get("offline_replay"),
        "freshness_status": profile_use.get("freshness_status"),
        "age_s": profile_use.get("age_s"),
        "ttl_s": profile_use.get("ttl_s"),
        "reasons": list(profile_use.get("reasons") or ()),
        "label": profile_use.get("label"),
        "historical_qualification_not_live_evidence": not bool(
            profile_use.get("production_fresh")
        ),
        "execution_ready": False,
    }
    output = {
        "schema": LOOP12_WP2_R2_OFFLINE_REPLAY_SCHEMA,
        "replay_label": _WP2_R2_REPLAY_LABEL,
        "counterfactual": True,
        "loop09_original_run_consumed_loop11": False,
        "real_carla_motion_executed": False,
        "agent_kernel_called": False,
        "inputs": inputs,
        "input_lineage": inputs.get("input_lineage"),
        "current_pose_source": (
            (inputs.get("current_pose") or {}).get("source")
        ),
        "calibration_freshness": calibration_freshness,
        "measured_support_inventory": discovery.get(
            "measured_support_inventory"
        ),
        "candidate_counts": {
            "candidate_count": result["candidate_count"],
            "evaluated_candidates": evaluated,
            "topology_generated_total": comparison[
                "wp2_r2_topology_generated_total"
            ],
            "forward_generated_total": comparison[
                "wp2_r2_forward_generated_total"
            ],
            "reverse_mixed_generated_total": comparison[
                "wp2_r2_reverse_mixed_generated_total"
            ],
            "direction_counts": result["direction_counts"],
            "pose_disposition_counts": result["pose_disposition_counts"],
        },
        "candidate_id_uniqueness": discovery.get(
            "candidate_id_uniqueness"
        ),
        "direction_distribution": result["direction_counts"],
        "direction_summary": result["direction_summary"],
        "stage_candidate_counts": stage_metrics,
        "support_compatibility": stage_metrics["support_compatibility"],
        "topology_continuity": stage_metrics["topology_continuity"],
        "entry_qualification": stage_metrics["entry_qualification"],
        "entry_qualification_summary": result.get(
            "entry_qualification_summary"
        ),
        "entry_route_selector": result.get("entry_route_selector"),
        "clearance": stage_metrics["clearance"],
        "rejection_reasons": stage_metrics["rejection_reasons"],
        "wp2_r1_baseline": baseline,
        "comparison": comparison,
        "earliest_remaining_blocker": result["earliest_remaining_blocker"],
        "final_decision": {
            "discovery_status": result["discovery_status"],
            "discovery_decision": result["discovery_decision"],
            "termination_reason": result["termination_reason"],
            "safe_stop": result["discovery_decision"] == "SAFE_STOP",
            "selected": result["selected"],
            "selected_planning": result["selected_planning"],
            "obstacle_geometry_status": result["inputs"][
                "obstacle_geometry"
            ]["status"],
            "production_fresh_calibration": bool(
                profile_use.get("production_fresh")
            ),
            "current_pose_source": (
                (inputs.get("current_pose") or {}).get("source")
            ),
            "entry_qualification_invocation_count": int(
                (result.get("entry_qualification_summary") or {}).get(
                    "invocation_count", 0
                )
            ),
            "entry_route_selector_invocation_count": int(
                (result.get("entry_route_selector") or {}).get(
                    "invocation_count", 0
                )
            ),
            "execution_ready": False,
            "planning_ready_candidate_count": int(
                discovery.get("candidate_disposition_counts", {}).get(
                    CANDIDATE_DISPOSITION_READY, 0
                )
            ),
        },
        "pose_dispositions": result["pose_dispositions"],
        "candidates": candidates,
        "non_claims": list(result.get("non_claims") or ()) + [
            "WP2-R2 aligns generated primitives to exact measured support; it does not make historical LOOP-11 calibration live evidence.",
            "Missing obstacle geometry remains UNKNOWN/SAFE_STOP; no clearance was fabricated.",
        ]
        + (
            [
                "WP3-A live snapshot geometry/ego pose are offline counterfactual replay inputs; they do not establish live execution readiness.",
            ]
            if (
                inputs.get("pose_input")
                or (inputs.get("input_lineage") or {})
                .get("wp3a_live_snapshot_input", {})
                .get("available")
            )
            else []
        ),
        "discovery": discovery,
    }
    return output
