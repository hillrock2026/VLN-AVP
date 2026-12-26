"""CAP-SIM-LOOP-12-WP3-B Phase 2C/2D: live WP2-R2 planning integration.

Connects the live scene evidence produced by
:func:`vln.carla.live_planning.build_live_scene_geometry_input` (or the WP3-A
geometry adapter) to the existing production staging discovery entry point
:func:`vln.carla.forward_staging_discovery.discover_forward_staging_pose`,
which delegates to the bidirectional WP2-R2 discovery only when a live-fresh
reverse profile is supplied.

Design boundaries (fail-closed):

* The current ego pose comes from the live scene input / runtime state; the
  historical LOOP-09 pose is never substituted.
* Only a live-fresh reverse calibration profile is passed to discovery.
  Historical ``REVERSE_QUALIFIED`` evidence that is STALE is recorded and
  disqualified, leaving forward-only discovery. It is never promoted to live.
* Forward closed-loop evidence is revalidated at the supplied ``now_utc`` in
  live mode; an expired/invalid record becomes a SAFE_STOP (never a silent
  offline pass).
* Entry qualification and the production Entry route selector are the real
  production callables; their invocations and decisions are recorded.
* Planner output is planning evidence only: no Kernel authorization, no
  motion, no execution readiness beyond the existing candidate disposition,
  and no parking completion authority.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from dataclasses import replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.dynamic_hit_attribution import canonical_json_bytes
from vln.carla.dynamic_obstacle_constraint import (
    build_dynamic_obstacle_constraint,
)
from vln.carla.automatic_target_grounding import (
    GROUNDING_GROUNDED,
    PLANNING_READY as GROUNDING_PLANNING_READY,
)
from vln.carla.entry_maneuvers import qualify_production_entry_route
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    EVIDENCE_MODE_OFFLINE,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS
from vln.carla.forward_staging_discovery import discover_forward_staging_pose
from vln.carla.parking_geometry import Footprint
from vln.carla.reverse_staging_evaluation import obstacle_geometry_metadata
from vln.carla.reverse_staging_profile import (
    PROFILE_MODE_LIVE,
    load_reverse_staging_profile,
    validate_reverse_staging_profile,
)
from vln.carla.target_profiles import resolve_target_profile
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.skills.requirement_extraction import (
    RequirementBlockingState,
    RequirementExtraction,
    RequirementExtractionStatus,
    RequirementStatus,
)
from vln.parking.entry_restaging import (
    ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
)

__all__ = [
    "WP2_LIVE_INTEGRATION_SCHEMA",
    "WP2_SKILL_GRAPH_EVIDENCE_SCHEMA",
    "WP2_ENTRY_FAILURE_RECOVERY_SCHEMA",
    "WP2_RECOVERY_DEFAULT_TIME_BUDGET_S",
    "resolve_live_reverse_profile",
    "resolve_live_forward_evidence",
    "run_live_wp2_r2_staging_planning",
    "apply_wp2_r2_gate_to_requirements",
    "build_wp2_skill_graph_evidence",
    "run_wp2_entry_failure_recovery",
    "world_pose_to_restaging_offsets",
    "restaging_offsets_to_world_pose",
]

WP2_LIVE_INTEGRATION_SCHEMA = "vln.carla.wp2_live_integration.v1"
WP2_SKILL_GRAPH_EVIDENCE_SCHEMA = "vln.carla.wp2_skill_graph_evidence.v1"
WP2_DYNAMIC_ATTRIBUTION_RECEIPT_SCHEMA = (
    "vln.carla.wp2_dynamic_attribution_receipt.v1"
)
DYNAMIC_ATTRIBUTION_INPUT_SCHEMA = (
    "vln.carla.live_scene_dynamic_attribution.v1"
)


def _scene_dynamic_attribution_evidence(
    scene_input: Mapping[str, Any],
) -> dict:
    """Report whether the WP2-R2 scene input actually carried dynamic evidence.

    The existing staging planner does not consume dynamic attribution, so the
    receipt explicitly labels the payload as evidence-visible / planner-not-
    consumed. Digest verification is recomputed from the received block.
    """

    identity = scene_input.get("dynamic_actor_identity")
    attribution = scene_input.get("dynamic_actor_to_cell_attribution")
    identity_map = identity if isinstance(identity, Mapping) else None
    attribution_map = (
        attribution if isinstance(attribution, Mapping) else None
    )
    received = bool(
        identity_map is not None
        and attribution_map is not None
        and attribution_map.get("schema")
        == DYNAMIC_ATTRIBUTION_INPUT_SCHEMA
    )
    digest_recorded = (
        None if attribution_map is None else attribution_map.get("digest")
    )
    digest_expected = scene_input.get("dynamic_attribution_evidence_digest")
    digest_verified: Optional[bool] = None
    digest_reasons: list[str] = []
    if attribution_map is not None:
        body = {
            key: value
            for key, value in attribution_map.items()
            if key != "digest"
        }
        try:
            recomputed = hashlib.sha256(
                canonical_json_bytes(body)
            ).hexdigest()
        except Exception as error:  # noqa: BLE001 - fail closed receipt
            recomputed = None
            digest_reasons.append(
                f"DIGEST_RECOMPUTE_FAILED:{type(error).__name__}:{error}"
            )
        if recomputed is not None:
            if isinstance(digest_recorded, str) and recomputed == digest_recorded:
                digest_verified = True
            else:
                digest_verified = False
                digest_reasons.append("ATTRIBUTION_BLOCK_DIGEST_MISMATCH")
        if (
            digest_expected is not None
            and digest_recorded is not None
            and str(digest_expected) != str(digest_recorded)
        ):
            digest_verified = False
            digest_reasons.append("TOP_LEVEL_DIGEST_MISMATCH")
    if not received:
        status = "ABSENT"
    elif digest_verified is True:
        status = "RECEIVED_DIGEST_VERIFIED"
    elif digest_verified is False:
        status = "RECEIVED_DIGEST_MISMATCH"
    else:
        status = "RECEIVED_DIGEST_UNVERIFIED"
    identity_summary = None
    if identity_map is not None:
        actors = identity_map.get("actor_identity_summary")
        actor_summary = (
            {
                key: value
                for key, value in actors.items()
                if key != "actors"
            }
            if isinstance(actors, Mapping)
            else None
        )
        identity_summary = {
            "status": identity_map.get("status"),
            "evidence_present": identity_map.get("evidence_present"),
            "probe_valid": identity_map.get("probe_valid"),
            "probe_frame_before": identity_map.get("probe_frame_before"),
            "probe_frame_after": identity_map.get("probe_frame_after"),
            "probe_captured_at_utc": identity_map.get(
                "probe_captured_at_utc"
            ),
            "capture_frame_before": identity_map.get(
                "capture_frame_before"
            ),
            "capture_frame_after": identity_map.get("capture_frame_after"),
            "frame_provenance": identity_map.get("frame_provenance"),
            "evidence_reference": identity_map.get("evidence_reference"),
            "hit_evidence_summary": identity_map.get(
                "hit_evidence_summary"
            ),
            "actor_identity_summary": actor_summary,
            "planner_consumption": identity_map.get("planner_consumption"),
        }
    attribution_summary = None
    if attribution_map is not None:
        attribution_summary = {
            key: attribution_map.get(key)
            for key in (
                "status",
                "evidence_present",
                "evidence_digest",
                "evidence_frame_before",
                "evidence_frame_after",
                "evidence_captured_at_utc",
                "capture_frame_before",
                "capture_frame_after",
                "frame_provenance",
                "evidence_reference",
                "aabb_overlap_confirmed_cell_count",
                "semantic_hit_attributed_cell_count",
                "identity_evidence_state_counts",
                "dynamic_hit_attribution_classification_counts",
                "final_occupancy_status_counts",
                "remaining_unknown_cell_count",
                "unknown_preserved",
                "planner_consumption",
            )
        }
        attribution_summary["attributed_cell_record_count"] = len(
            attribution_map.get("cells") or ()
        )
    return {
        "schema": WP2_DYNAMIC_ATTRIBUTION_RECEIPT_SCHEMA,
        "status": status,
        "received": received,
        "planner_consumed": False,
        "consumption_status": "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED",
        "digest_verified": digest_verified,
        "digest_reasons": digest_reasons,
        "recorded_digest": digest_recorded,
        "identity_summary": identity_summary,
        "attribution_summary": attribution_summary,
        "evidence_frame_before": (
            None
            if attribution_map is None
            else attribution_map.get("evidence_frame_before")
        ),
        "evidence_frame_after": (
            None
            if attribution_map is None
            else attribution_map.get("evidence_frame_after")
        ),
        "evidence_captured_at_utc": (
            None
            if attribution_map is None
            else attribution_map.get("evidence_captured_at_utc")
        ),
        "provenance": (
            None
            if attribution_map is None
            else attribution_map.get("evidence_reference")
        ),
        "unknown_preserved": (
            None
            if attribution_map is None
            else attribution_map.get("unknown_preserved")
        ),
        "note": (
            "Dynamic actor identity and actor-to-cell attribution are visible "
            "in the WP2-R2 input lineage; the existing staging planner does "
            "not consume these fields and no safety gate is relaxed."
        ),
    }

_REVERSE_PROFILE_METADATA_FIELDS = (
    "profile_id",
    "qualification_status",
    "vehicle_configuration_hash",
    "vehicle_type_id",
    "collected_at_utc",
    "captured_at_utc",
)


def _finite(value: Any) -> Optional[float]:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _prefix_counts(reasons: Sequence[Any], *, limit: int = 20) -> dict:
    counts: dict[str, int] = {}
    for reason in reasons:
        key = str(reason).split(":")[0]
        counts[key] = counts.get(key, 0) + 1
    return dict(
        sorted(counts.items(), key=lambda item: (-item[1], item[0]))[:limit]
    )


def resolve_live_reverse_profile(
    profile: Any = None,
    *,
    profile_path: Optional[str | Path] = None,
    now_utc: Optional[datetime] = None,
    expected_vehicle_configuration_hash: Optional[str] = None,
    expected_vehicle_type_id: Optional[str] = None,
) -> tuple[Any, dict]:
    """Return a (profile, metadata) pair allowed for live discovery.

    The profile is returned only when the existing freshness policy accepts it
    in ``PROFILE_MODE_LIVE`` at ``now_utc``. STALE historical calibration is
    reported and returned as ``None`` so discovery stays forward-only.
    """

    now = now_utc or datetime.now(timezone.utc)
    metadata: dict[str, Any] = {
        "schema": "vln.carla.wp2_live_integration.reverse_profile.v1",
        "profile_path": None if profile_path is None else str(profile_path),
        "profile_loaded": profile is not None,
        "profile_passed_to_discovery": False,
        "reverse_qualified_live": False,
        "mode": PROFILE_MODE_LIVE,
        "usable": False,
        "live_eligible": False,
        "production_fresh": False,
        "freshness_status": "UNKNOWN",
        "qualification_status": None,
        "reasons": [],
        "non_claim": (
            "historical REVERSE_QUALIFIED is not live evidence unless the "
            "existing freshness policy accepts it now"
        ),
    }
    if profile is None and profile_path is not None:
        path = Path(profile_path)
        if not path.is_dir():
            metadata["freshness_status"] = "UNKNOWN_PROFILE_DIRECTORY_MISSING"
            metadata["reasons"] = [f"reverse_profile_path_missing:{path}"]
            return None, metadata
        try:
            profile = load_reverse_staging_profile(path)
            metadata["profile_loaded"] = True
        except Exception as error:  # noqa: BLE001 - fail closed
            metadata["freshness_status"] = "UNKNOWN_PROFILE_LOAD_FAILED"
            metadata["reasons"] = [
                f"reverse_profile_load_failed:{type(error).__name__}:{error}"
            ]
            return None, metadata
    if profile is None:
        metadata["freshness_status"] = "UNKNOWN_PROFILE_NOT_PROVIDED"
        metadata["reasons"] = ["reverse_profile_not_configured"]
        return None, metadata

    for field in _REVERSE_PROFILE_METADATA_FIELDS:
        if hasattr(profile, field):
            metadata[field] = getattr(profile, field)
    try:
        profile_use = validate_reverse_staging_profile(
            profile,
            mode=PROFILE_MODE_LIVE,
            now_utc=now,
            expected_vehicle_configuration_hash=(
                expected_vehicle_configuration_hash
            ),
            expected_vehicle_type_id=expected_vehicle_type_id,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        metadata["freshness_status"] = "UNKNOWN_VALIDATION_FAILED"
        metadata["reasons"] = [
            f"reverse_profile_validation_failed:"
            f"{type(error).__name__}:{error}"
        ]
        return None, metadata
    use_metadata = profile_use.to_metadata()
    for key in (
        "usable",
        "live_eligible",
        "production_fresh",
        "replay_eligible",
        "freshness_status",
        "age_s",
        "ttl_s",
        "reasons",
        "label",
        "execution_ready",
        "reverse_execution_ready",
        "staging_execution_ready",
    ):
        if key in use_metadata:
            metadata[key] = use_metadata[key]
    qualified_live = bool(profile_use.usable and profile_use.live_eligible)
    metadata["reverse_qualified_live"] = qualified_live
    metadata["profile_passed_to_discovery"] = qualified_live
    metadata["profile_use"] = use_metadata
    if qualified_live:
        return profile, metadata
    metadata["reasons"] = list(metadata.get("reasons") or ()) + [
        "reverse_profile_not_live_qualified",
    ]
    return None, metadata


def resolve_live_forward_evidence(
    forward_evidence: Any,
    *,
    now_utc: Optional[datetime] = None,
    evidence_expectation: Any = None,
    allow_offline_evidence: bool = False,
    precomputed_validity: Any = None,
) -> tuple[Any, dict]:
    """Validate forward steering evidence in live (or explicit offline) mode."""

    now = now_utc or datetime.now(timezone.utc)
    mode = EVIDENCE_MODE_OFFLINE if allow_offline_evidence else EVIDENCE_MODE_LIVE
    if precomputed_validity is not None:
        validity = precomputed_validity
        source = "precomputed_validity"
    else:
        validity = evaluate_steering_evidence_validity(
            forward_evidence,
            mode=mode,
            now_utc=now,
            expectation=evidence_expectation,
        )
        source = "evaluate_steering_evidence_validity"
    validity_metadata = (
        validity.to_metadata() if hasattr(validity, "to_metadata") else {}
    )
    metadata = {
        "schema": "vln.carla.wp2_live_integration.forward_evidence.v1",
        "source": source,
        "mode": mode,
        "validity_source": (
            "precomputed"
            if precomputed_validity is not None
            else "vln.carla.entry_reachability.evaluate_steering_evidence_validity"
        ),
        "validity": validity_metadata,
        "valid": bool(getattr(validity, "valid", False)),
        "live_eligible": bool(getattr(validity, "live_eligible", False)),
        "usable_for_discovery": bool(
            getattr(validity, "live_eligible", False)
            or (
                allow_offline_evidence
                and getattr(validity, "valid", False)
            )
        ),
        "non_claim": (
            "historical forward evidence is not live evidence unless the "
            "existing freshness policy accepts it now"
        ),
    }
    return validity, metadata


def _scene_ego_pose(scene_input: Mapping[str, Any]) -> tuple[Optional[tuple[float, float, float]], dict]:
    ego = scene_input.get("live_ego_pose")
    if not isinstance(ego, Mapping):
        return None, {
            "status": "UNKNOWN_MISSING_LIVE_EGO",
            "unknown_fields": ["live_ego_pose"],
        }
    status = str(ego.get("status") or "")
    x = _finite(ego.get("x"))
    y = _finite(ego.get("y"))
    yaw_rad = _finite(ego.get("yaw_rad"))
    xyz_summary = {
        "status": status,
        "x": x,
        "y": y,
        "yaw_rad": yaw_rad,
        "yaw_deg": _finite(ego.get("yaw_deg")),
        "actor_id": ego.get("actor_id"),
        "frame_id": ego.get("frame_id", ego.get("frame")),
        "captured_at_utc": ego.get("captured_at_utc"),
        "pose_source": ego.get("pose_source"),
        "source": ego.get("source"),
        "unknown_fields": list(ego.get("unknown_fields") or ()),
    }
    if not status.startswith("AVAILABLE") or None in (x, y, yaw_rad):
        xyz_summary["unknown_fields"] = list(
            dict.fromkeys(
                [*xyz_summary["unknown_fields"], "live_ego_pose_coordinates"]
            )
        )
        return None, xyz_summary
    return (x, y, yaw_rad), xyz_summary


def _scene_source_label(scene_input: Mapping[str, Any]) -> str:
    observation = (
        scene_input.get("observation")
        if isinstance(scene_input.get("observation"), Mapping)
        else {}
    )
    identifier = (
        observation.get("scene_id")
        or observation.get("run_id")
        or scene_input.get("source_run_id")
        or scene_input.get("schema")
        or "unknown"
    )
    return f"scene_input:{identifier}"


def _scene_obstacle_points(
    scene_input: Mapping[str, Any]
) -> tuple[tuple[tuple[float, float], ...], dict]:
    raw = scene_input.get("obstacle_points")
    if not isinstance(raw, (list, tuple)) or not raw:
        metadata = obstacle_geometry_metadata(
            (),
            source=str(scene_input.get("source_kind") or "live_scene_input"),
        )
        metadata["reason"] = "live_scene_input_missing_obstacle_points"
        return (), metadata
    points: list[tuple[float, float]] = []
    for point in raw:
        if not isinstance(point, (list, tuple)) or len(point) < 2:
            continue
        x = _finite(point[0])
        y = _finite(point[1])
        if x is not None and y is not None:
            points.append((x, y))
    metadata = obstacle_geometry_metadata(
        points,
        source=_scene_source_label(scene_input),
    )
    metadata["source_kind"] = scene_input.get("source_kind")
    metadata["provenance"] = {
        key: value
        for key, value in (
            scene_input.get("obstacle_point_provenance") or {}
        ).items()
        if key
        in (
            "status",
            "source",
            "known_obstacle_cell_count",
            "unknown_cell_count",
            "clear_cell_count",
            "excluded_ego_cells",
            "grid_sha256",
            "unknown_cells_preserved",
            "raw_point_count",
            "excluded_live_ego_self_hit_count",
            "filtered_obstacle_point_count",
            "live_ego_self_hit_points_source",
        )
    }
    return tuple(points), metadata


def _selector_invocation_summary(
    selector_key: tuple[Any, Any],
    invocations: Sequence[Mapping[str, Any]],
) -> dict:
    status_counts: dict[str, int] = {}
    totals: dict[str, int] = {}
    execution_ready_count = 0
    for record in invocations:
        status = str(record.get("output_decision") or "UNKNOWN")
        status_counts[status] = status_counts.get(status, 0) + 1
        if record.get("output_execution_ready"):
            execution_ready_count += 1
        counts = record.get("input_candidate_counts") or {}
        if isinstance(counts, Mapping):
            for key, value in counts.items():
                if isinstance(value, (int, float)):
                    totals[str(key)] = totals.get(str(key), 0) + int(value)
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
            sorted(reason_counts.items(), key=lambda item: (-item[1], item[0]))[
                :20
            ]
        ),
        "invocations": [dict(record) for record in invocations],
    }


def _blocked_result(
    *,
    task_id: str,
    reason: str,
    scene_input: Mapping[str, Any],
    now_utc: datetime,
    forward_metadata: Optional[Mapping[str, Any]] = None,
    reverse_metadata: Optional[Mapping[str, Any]] = None,
    extra: Optional[Mapping[str, Any]] = None,
) -> dict:
    return {
        "schema": WP2_LIVE_INTEGRATION_SCHEMA,
        "task_id": task_id,
        "status": "UNKNOWN",
        "decision": "SAFE_STOP",
        "termination_reason": reason,
        "planner_invoked": False,
        "planner_call_count": 0,
        "planner_entrypoint": (
            "vln.carla.forward_staging_discovery.discover_forward_staging_pose"
        ),
        "current_pose_source": "LIVE_RUNTIME_SCENE_STATE_EGO",
        "live_scene_input": {
            "schema": scene_input.get("schema"),
            "adapter_status": scene_input.get("adapter_status"),
            "source_kind": scene_input.get("source_kind"),
            "scene_id": (scene_input.get("observation") or {}).get("scene_id"),
            "captured_at_utc": (scene_input.get("observation") or {}).get(
                "captured_at_utc"
            ),
            "frame_before": (scene_input.get("observation") or {}).get(
                "frame_before"
            ),
            "frame_after": (scene_input.get("observation") or {}).get(
                "frame_after"
            ),
            "scene_revision": (scene_input.get("observation") or {}).get(
                "scene_revision"
            ),
            "obstacle_point_count": scene_input.get("obstacle_point_count", 0),
            "occupancy_status": (scene_input.get("occupancy") or {}).get(
                "status", "UNKNOWN"
            ),
            "boundary_status": (scene_input.get("boundary") or {}).get(
                "status", "UNKNOWN"
            ),
            "dynamic_identity_status": (
                scene_input.get("dynamic_actor_identity") or {}
            ).get("status")
            if isinstance(scene_input.get("dynamic_actor_identity"), Mapping)
            else None,
            "dynamic_attribution_status": (
                scene_input.get("dynamic_actor_to_cell_attribution") or {}
            ).get("status")
            if isinstance(
                scene_input.get("dynamic_actor_to_cell_attribution"), Mapping
            )
            else None,
            "dynamic_attribution_evidence_digest": scene_input.get(
                "dynamic_attribution_evidence_digest"
            ),
            "unknown_fields": list(scene_input.get("unknown_fields") or ()),
        },
        "dynamic_attribution_evidence": (
            _scene_dynamic_attribution_evidence(scene_input)
        ),
        "forward_evidence": dict(forward_metadata or {}),
        "reverse_profile": dict(reverse_metadata or {}),
        "entry_route_selector": _selector_invocation_summary(
            ("UNKNOWN", "UNKNOWN"), ()
        ),
        "entry_qualification": _qualification_invocation_summary(()),
        "candidate_generation_counts": {
            "forward_generated_total": 0,
            "reverse_mixed_generated_total": 0,
            "evaluated_candidate_total": 0,
        },
        "direction_counts": {
            "FORWARD_ONLY": 0,
            "REVERSE_ONLY": 0,
            "MIXED": 0,
        },
        "candidate_count": 0,
        "evaluated_candidate_count": 0,
        "candidate_dispositions": {},
        "clearance_status_counts": {},
        "entry_status_counts": {},
        "support_compatible_count": 0,
        "topology_valid_count": 0,
        "top_rejection_reasons": {},
        "execution_ready": False,
        "preview_only": True,
        "kernel_authorization": "ABSENT_BY_DESIGN",
        "parking_completed": False,
        "evaluated_at_utc": now_utc.astimezone(timezone.utc).isoformat(),
        "reasons": [reason],
        **dict(extra or {}),
        "non_claims": [
            "Live WP2-R2 planning integration only; no vehicle motion or Kernel authorization.",
            "UNKNOWN evidence is preserved; no obstacle, occupancy or boundary value is fabricated.",
            "Graph/planner readiness is not Kernel authorization and preview is not execution.",
        ],
    }


def run_live_wp2_r2_staging_planning(
    *,
    task_id: str,
    scene_input: Mapping[str, Any],
    target: Any = None,
    target_pose: Optional[Sequence[float]] = None,
    target_heading_rad: Optional[float] = None,
    footprint: Any = None,
    bay_polygon: Optional[Sequence[Sequence[float]]] = None,
    entry_xy: Optional[Sequence[float]] = None,
    alignment_reference_xy: Optional[Sequence[float]] = None,
    alignment_reference_heading_rad: Optional[float] = None,
    region_y_min: Optional[float] = None,
    region_y_max: Optional[float] = None,
    tolerances: Any = None,
    budget: Any = None,
    production_route: Any = None,
    now_utc: Optional[datetime] = None,
    forward_evidence: Any = None,
    evidence_expectation: Any = None,
    forward_evidence_validity: Any = None,
    reverse_profile: Any = None,
    reverse_profile_path: Optional[str | Path] = None,
    expected_vehicle_configuration_hash: Optional[str] = None,
    expected_vehicle_type_id: Optional[str] = None,
    obstacle_geometry_source: Optional[str] = None,
    max_generated_per_pose: int = 80,
    max_evaluated_per_pose: int = 3,
    include_reeds_shepp: bool = False,
    preview_uncertainty_sigma: float = 1.0,
    max_poses: Optional[int] = None,
    max_candidates: Optional[int] = None,
    max_selector_invocations: int = 20,
    allow_offline_evidence: bool = False,
    entry_qualification_fn: Optional[Callable[..., Any]] = None,
) -> dict:
    """Run the production WP2-R2 staging discovery on live scene evidence."""

    if not isinstance(scene_input, Mapping):
        raise TypeError("scene_input must be a mapping")
    if type(task_id) is not str or not task_id.strip():
        raise ValueError("task_id must be a non-blank string")
    now = now_utc or datetime.now(timezone.utc)
    required_schemas = (
        "vln.carla.live_scene_geometry_input.v1",
        "vln.carla.wp3a_geometry_adapter.v1",
    )
    if scene_input.get("schema") not in required_schemas:
        raise ValueError(
            "scene_input schema must be one of "
            f"{required_schemas!r}, got {scene_input.get('schema')!r}"
        )

    forward_validity, forward_metadata = resolve_live_forward_evidence(
        forward_evidence,
        now_utc=now,
        evidence_expectation=evidence_expectation,
        allow_offline_evidence=allow_offline_evidence,
        precomputed_validity=forward_evidence_validity,
    )
    live_reverse_profile, reverse_metadata = resolve_live_reverse_profile(
        reverse_profile,
        profile_path=reverse_profile_path,
        now_utc=now,
        expected_vehicle_configuration_hash=(
            expected_vehicle_configuration_hash
        ),
        expected_vehicle_type_id=expected_vehicle_type_id,
    )

    current_pose, ego_summary = _scene_ego_pose(scene_input)
    if current_pose is None:
        return _blocked_result(
            task_id=task_id,
            reason="LIVE_EGO_UNAVAILABLE",
            scene_input=scene_input,
            now_utc=now,
            forward_metadata=forward_metadata,
            reverse_metadata=reverse_metadata,
            extra={"live_ego_pose": ego_summary},
        )

    obstacle_points, obstacle_metadata = _scene_obstacle_points(scene_input)
    source_label = obstacle_geometry_source or obstacle_metadata.get("source")
    target_bay = (
        scene_input.get("target_bay")
        if isinstance(scene_input.get("target_bay"), Mapping)
        else {}
    )
    if target is not None:
        target_meta = (
            target.to_metadata()
            if hasattr(target, "to_metadata")
            else dict(target)
            if isinstance(target, Mapping)
            else {}
        )
    else:
        target_meta = dict(target_bay)

    bay_id = (
        target_meta.get("bay_id")
        or getattr(target, "bay_id", None)
        or target_bay.get("bay_id")
    )
    slot_node_id = (
        target_meta.get("slot_node_id")
        or getattr(target, "slot_node_id", None)
        or target_bay.get("slot_node_id")
    )
    if not bay_id or not slot_node_id:
        return _blocked_result(
            task_id=task_id,
            reason="TARGET_IDENTITY_UNAVAILABLE",
            scene_input=scene_input,
            now_utc=now,
            forward_metadata=forward_metadata,
            reverse_metadata=reverse_metadata,
        )

    profile = resolve_target_profile(str(bay_id), str(slot_node_id))
    resolved_target_pose = target_pose
    resolved_target_heading = target_heading_rad
    if profile is not None and (
        resolved_target_pose is None or resolved_target_heading is None
    ):
        if resolved_target_pose is None:
            resolved_target_pose = profile.slot_pose[:2]
        if resolved_target_heading is None:
            resolved_target_heading = float(profile.slot_pose[2])
    if (
        resolved_target_pose is None
        or resolved_target_heading is None
        or len(resolved_target_pose) < 2
    ):
        return _blocked_result(
            task_id=task_id,
            reason="TARGET_POSE_UNAVAILABLE",
            scene_input=scene_input,
            now_utc=now,
            forward_metadata=forward_metadata,
            reverse_metadata=reverse_metadata,
        )

    resolved_bay_polygon = bay_polygon
    if resolved_bay_polygon is None:
        resolved_bay_polygon = (
            target_meta.get("bay_polygon")
            or target_bay.get("bay_polygon")
            or getattr(target, "bay_polygon", None)
        )
    if not resolved_bay_polygon or len(resolved_bay_polygon) < 3:
        return _blocked_result(
            task_id=task_id,
            reason="TARGET_BAY_POLYGON_UNAVAILABLE",
            scene_input=scene_input,
            now_utc=now,
            forward_metadata=forward_metadata,
            reverse_metadata=reverse_metadata,
        )

    resolved_entry_xy = entry_xy
    if resolved_entry_xy is None:
        resolved_entry_xy = (
            target_meta.get("entry_xy")
            or target_bay.get("entry_xy")
            or getattr(target, "entry_xy", None)
        )
    resolved_reference_xy = alignment_reference_xy
    if resolved_reference_xy is None:
        resolved_reference_xy = (
            target_meta.get("reference_xy")
            or target_bay.get("reference_xy")
            or getattr(target, "reference_xy", None)
        )
    resolved_reference_heading = alignment_reference_heading_rad
    if resolved_reference_heading is None:
        resolved_reference_heading = (
            target_meta.get("reference_heading_rad")
            or target_bay.get("reference_heading_rad")
            or getattr(target, "reference_heading_rad", None)
        )
    if (
        resolved_entry_xy is None
        or len(resolved_entry_xy) < 2
        or resolved_reference_xy is None
        or len(resolved_reference_xy) < 2
        or resolved_reference_heading is None
    ):
        return _blocked_result(
            task_id=task_id,
            reason="TARGET_REFERENCE_GEOMETRY_UNAVAILABLE",
            scene_input=scene_input,
            now_utc=now,
            forward_metadata=forward_metadata,
            reverse_metadata=reverse_metadata,
        )

    resolved_footprint = footprint
    if resolved_footprint is None:
        resolved_footprint = getattr(target, "footprint", None)
    if resolved_footprint is None and isinstance(target_meta.get("footprint"), Mapping):
        fp = target_meta["footprint"]
        resolved_footprint = Footprint(
            half_length=float(fp["half_length_m"]),
            half_width=float(fp["half_width_m"]),
            front_margin=float(fp.get("front_margin_m", 0.3)),
        )
    if resolved_footprint is None:
        return _blocked_result(
            task_id=task_id,
            reason="TARGET_FOOTPRINT_UNAVAILABLE",
            scene_input=scene_input,
            now_utc=now,
            forward_metadata=forward_metadata,
            reverse_metadata=reverse_metadata,
        )

    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    boundary_clearance = None
    if target is not None and hasattr(target, "tolerances"):
        boundary_clearance = getattr(
            target.tolerances, "boundary_clearance_m", None
        )
    if boundary_clearance is None and isinstance(target_meta.get("tolerances"), Mapping):
        boundary_clearance = target_meta["tolerances"].get(
            "boundary_clearance_m"
        )
    if boundary_clearance is None:
        boundary_clearance = float(tolerances.boundary_clearance_m)

    if region_y_min is None:
        region_y_min = (
            target_meta.get("region", {}).get("y_min")
            if isinstance(target_meta.get("region"), Mapping)
            else None
        ) or getattr(target, "region_y_min", None)
    if region_y_max is None:
        region_y_max = (
            target_meta.get("region", {}).get("y_max")
            if isinstance(target_meta.get("region"), Mapping)
            else None
        ) or getattr(target, "region_y_max", None)

    selector_key = (str(bay_id), str(slot_node_id))
    if production_route is None and profile is not None and callable(
        getattr(profile, "entry_route", None)
    ):
        try:
            production_route, _production_route_audit = profile.entry_route(
                task_id=task_id,
                actual_pose=tuple(current_pose),
                obstacle_points=tuple(obstacle_points),
                tolerances=tolerances,
                budget=budget,
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            return _blocked_result(
                task_id=task_id,
                reason="ENTRY_PRODUCTION_ROUTE_UNAVAILABLE",
                scene_input=scene_input,
                now_utc=now,
                forward_metadata=forward_metadata,
                reverse_metadata=reverse_metadata,
                extra={
                    "route_error": f"{type(error).__name__}: {error}"
                },
            )
    if production_route is None:
        return _blocked_result(
            task_id=task_id,
            reason="ENTRY_PRODUCTION_ROUTE_UNAVAILABLE",
            scene_input=scene_input,
            now_utc=now,
            forward_metadata=forward_metadata,
            reverse_metadata=reverse_metadata,
            extra={
                "route_error": (
                    "no measured target profile production Entry route and no "
                    "production_route was supplied"
                )
            },
        )
    base_selector = ENTRY_ROUTE_SELECTORS.get(selector_key)
    if base_selector is None:
        return _blocked_result(
            task_id=task_id,
            reason="ENTRY_ROUTE_SELECTOR_UNAVAILABLE",
            scene_input=scene_input,
            now_utc=now,
            forward_metadata=forward_metadata,
            reverse_metadata=reverse_metadata,
            extra={"selector_key": list(selector_key)},
        )

    selector_invocations: list[dict] = []

    def recording_selector(**kwargs: Any):
        pose_arg = kwargs.get("actual_pose")
        obstacles_arg = kwargs.get("obstacle_points") or ()
        record: dict[str, Any] = {
            "invocation_index": len(selector_invocations) + 1,
            "task_id": kwargs.get("task_id"),
            "start_pose": (
                [round(float(value), 6) for value in pose_arg]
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
            route, raw_audit = base_selector(**kwargs)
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
                    str(item)
                    for item in (selection.get("reasons") or ())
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

    def recording_qualification(**kwargs: Any):
        pose_arg = kwargs.get("start_pose")
        obstacles_arg = kwargs.get("obstacle_points") or ()
        record: dict[str, Any] = {
            "invocation_index": len(qualification_invocations) + 1,
            "task_id": kwargs.get("task_id"),
            "start_pose": (
                [round(float(value), 6) for value in pose_arg]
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

    dynamic_obstacle_constraint = build_dynamic_obstacle_constraint(
        scene_input
    )
    discovery = discover_forward_staging_pose(
        task_id=task_id,
        current_pose=current_pose,
        production_route=production_route,
        entry_xy=tuple(float(value) for value in resolved_entry_xy[:2]),
        target_pose=tuple(float(value) for value in resolved_target_pose[:2]),
        target_heading_rad=float(resolved_target_heading),
        bay_polygon=tuple(
            (float(point[0]), float(point[1]))
            for point in resolved_bay_polygon
        ),
        footprint=resolved_footprint,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        boundary_clearance_m=float(boundary_clearance),
        closed_loop_evidence=forward_evidence,
        evidence_expectation=evidence_expectation,
        evidence_validity=forward_validity,
        entry_route_selector=recording_selector,
        entry_route_selector_source="ENTRY_ROUTE_SELECTORS",
        alignment_reference_xy=tuple(
            float(value) for value in resolved_reference_xy[:2]
        ),
        alignment_reference_heading_rad=float(resolved_reference_heading),
        lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
        longitudinal_offsets=ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
        heading_offsets_deg=ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG,
        region_y_min=(
            None if region_y_min is None else float(region_y_min)
        ),
        region_y_max=(
            None if region_y_max is None else float(region_y_max)
        ),
        max_candidates=max_candidates,
        max_selector_invocations=max_selector_invocations,
        require_tracking_preview=True,
        evidence_deadline=None,
        evidence_clock=None,
        performance_recorder=None,
        reverse_profile=live_reverse_profile,
        reverse_profile_mode=PROFILE_MODE_LIVE,
        reverse_profile_now_utc=now,
        expected_vehicle_configuration_hash=(
            expected_vehicle_configuration_hash
        ),
        expected_vehicle_type_id=expected_vehicle_type_id,
        allow_offline_evidence=bool(allow_offline_evidence),
        obstacle_geometry_source=source_label,
        entry_qualification_fn=recording_qualification,
        max_generated_per_pose=max_generated_per_pose,
        max_evaluated_per_pose=max_evaluated_per_pose,
        include_reeds_shepp=include_reeds_shepp,
        preview_uncertainty_sigma=preview_uncertainty_sigma,
        max_poses=max_poses,
        dynamic_obstacle_constraint=dynamic_obstacle_constraint,
    )

    candidates = discovery.get("candidates") or []
    forward_only_schema = (
        str(discovery.get("schema"))
        == "vln.carla.forward_staging_discovery.v1"
        or "direction_counts" not in discovery
    )
    if "direction_counts" in discovery:
        direction_counts = dict(discovery.get("direction_counts") or {})
    else:
        direction_counts = {
            "FORWARD_ONLY": 0,
            "REVERSE_ONLY": 0,
            "MIXED": 0,
        }
        for candidate in candidates:
            direction_class = str(
                candidate.get("direction_class") or "FORWARD_ONLY"
            )
            direction_counts[direction_class] = (
                direction_counts.get(direction_class, 0) + 1
            )
    dispositions: dict[str, int] = {}
    clearance_counts: dict[str, int] = {}
    entry_status_counts: dict[str, int] = {}
    rejection_reasons: list[str] = []
    support_compatible = 0
    topology_valid = 0
    for candidate in candidates:
        disposition = str(candidate.get("disposition"))
        dispositions[disposition] = dispositions.get(disposition, 0) + 1
        clearance_status = str(
            (candidate.get("clearance") or {}).get("status")
        )
        clearance_counts[clearance_status] = (
            clearance_counts.get(clearance_status, 0) + 1
        )
        entry_status = str(
            (candidate.get("entry_evaluation") or {}).get("status")
        )
        entry_status_counts[entry_status] = (
            entry_status_counts.get(entry_status, 0) + 1
        )
        if (candidate.get("measured_response_compatibility") or {}).get("ok"):
            support_compatible += 1
        if (candidate.get("topology_continuity") or {}).get("ok"):
            topology_valid += 1
        rejection_reasons.extend(candidate.get("reasons") or ())
        rejection_reasons.extend(
            (candidate.get("clearance") or {}).get("reasons") or ()
        )
        rejection_reasons.extend(
            (candidate.get("entry_evaluation") or {}).get("reasons") or ()
        )
    if not candidates:
        for row in discovery.get("pose_dispositions") or ():
            rejection_reasons.extend(row.get("reasons") or ())
            rejection_reasons.extend(row.get("forward_plan_reasons") or ())

    scene_observation = (
        scene_input.get("observation")
        if isinstance(scene_input.get("observation"), Mapping)
        else {}
    )
    occupancy_input = (
        scene_input.get("occupancy")
        if isinstance(scene_input.get("occupancy"), Mapping)
        else {}
    )
    boundary_input = (
        scene_input.get("boundary")
        if isinstance(scene_input.get("boundary"), Mapping)
        else {}
    )
    selector_summary = _selector_invocation_summary(
        selector_key, selector_invocations
    )
    qualification_summary = _qualification_invocation_summary(
        qualification_invocations
    )
    selected = discovery.get("selected")
    selected_metadata = None
    if isinstance(selected, Mapping):
        selected_metadata = {
            "candidate_id": selected.get("candidate_id"),
            "direction_class": selected.get("direction_class"),
            "disposition": selected.get("disposition"),
            "status": selected.get("status"),
            "path_length_m": selected.get("path_length_m"),
            "entry_status": selected.get("entry_status"),
        }
    if forward_only_schema:
        execution_ready = bool(selected is not None)
    else:
        execution_ready = bool(
            selected is not None
            and (selected.get("disposition") == "READY")
        )
    decision = discovery.get("decision")
    if decision is None:
        decision = "STAGING_READY" if selected is not None else "SAFE_STOP"
    generated = dict(discovery.get("candidate_generation_counts") or {})
    dynamic_attribution_receipt = _scene_dynamic_attribution_evidence(
        scene_input
    )
    dynamic_obstacle_summary = (
        None
        if dynamic_obstacle_constraint is None
        else dynamic_obstacle_constraint.consumption_summary()
    )
    if dynamic_obstacle_summary is not None:
        dynamic_attribution_receipt = {
            **dynamic_attribution_receipt,
            "planner_consumed": bool(
                dynamic_obstacle_summary["planner_consumed"]
            ),
            "consumption_status": dynamic_obstacle_summary[
                "consumption_status"
            ],
            "consumption_evidence": dynamic_obstacle_summary,
        }
    result = {
        "schema": WP2_LIVE_INTEGRATION_SCHEMA,
        "task_id": task_id,
        "status": discovery.get("status"),
        "decision": decision,
        "termination_reason": discovery.get("termination_reason"),
        "planner_invoked": True,
        "planner_call_count": 1,
        "forward_only_schema": bool(forward_only_schema),
        "planner_entrypoint": (
            "vln.carla.forward_staging_discovery.discover_forward_staging_pose"
        ),
        "discovery_entrypoint": (
            "vln.carla.bidirectional_staging_discovery."
            "discover_bidirectional_staging_pose"
            if live_reverse_profile is not None
            else "vln.carla.forward_staging_discovery.discover_forward_staging_pose"
        ),
        "current_pose_source": "LIVE_RUNTIME_SCENE_STATE_EGO",
        "live_scene_input": {
            "schema": scene_input.get("schema"),
            "adapter_status": scene_input.get("adapter_status"),
            "source_kind": scene_input.get("source_kind"),
            "scene_id": (
                scene_observation.get("scene_id")
                or scene_observation.get("run_id")
            ),
            "captured_at_utc": (
                scene_observation.get("captured_at_utc")
                or scene_observation.get("evidence_captured_utc")
            ),
            "frame_before": (
                scene_observation.get("frame_before")
                if scene_observation.get("frame_before") is not None
                else scene_observation.get("frame_id")
            ),
            "frame_after": (
                scene_observation.get("frame_after")
                if scene_observation.get("frame_after") is not None
                else scene_observation.get("frame_id")
            ),
            "scene_revision": scene_observation.get("scene_revision"),
            "obstacle_point_count": len(obstacle_points),
            "obstacle_geometry_source": source_label,
            "obstacle_geometry_status": obstacle_metadata.get("status"),
            "obstacle_geometry_sha256": obstacle_metadata.get("sha256"),
            "obstacle_point_provenance": obstacle_metadata.get("provenance"),
            "occupancy_status": occupancy_input.get("status", "UNKNOWN"),
            "occupancy_unknown_cell_count": occupancy_input.get(
                "unknown_cell_count"
            ),
            "occupancy_grid_sha256": occupancy_input.get("grid_sha256"),
            "boundary_status": boundary_input.get("status", "UNKNOWN"),
            "boundary_verified": bool(boundary_input.get("verified", False)),
            "dynamic_identity_status": (
                scene_input.get("dynamic_actor_identity") or {}
            ).get("status")
            if isinstance(scene_input.get("dynamic_actor_identity"), Mapping)
            else None,
            "dynamic_attribution_status": (
                scene_input.get("dynamic_actor_to_cell_attribution") or {}
            ).get("status")
            if isinstance(
                scene_input.get("dynamic_actor_to_cell_attribution"), Mapping
            )
            else None,
            "dynamic_attribution_evidence_digest": scene_input.get(
                "dynamic_attribution_evidence_digest"
            ),
            "dynamic_attribution_planner_consumed": (
                dynamic_attribution_receipt.get("planner_consumed", False)
            ),
            "dynamic_attribution_consumption_status": (
                dynamic_attribution_receipt.get(
                    "consumption_status",
                    "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED",
                )
            ),
            "dynamic_attribution_cell_count": len(
                (
                    scene_input.get("dynamic_actor_to_cell_attribution")
                    or {}
                ).get("cells")
                or ()
            )
            if isinstance(
                scene_input.get("dynamic_actor_to_cell_attribution"), Mapping
            )
            else None,
            "unknown_fields": list(scene_input.get("unknown_fields") or ()),
        },
        "dynamic_attribution_evidence": dynamic_attribution_receipt,
        "dynamic_obstacle_constraint": dynamic_obstacle_summary,
        "input_lineage": {
            "pose": {
                "role": "LIVE_SNAPSHOT_INPUT",
                "pose": list(current_pose),
                "source": "RuntimeSceneState.ego",
                "details": ego_summary,
            },
            "obstacles": {
                "role": "LIVE_SCENE_OBSTACLE_EVIDENCE",
                "source": source_label,
                "point_count": len(obstacle_points),
                "status": obstacle_metadata.get("status"),
                "sha256": obstacle_metadata.get("sha256"),
            },
            "target": {
                "role": "MEASURED_TARGET_GEOMETRY",
                "bay_id": str(bay_id),
                "slot_node_id": str(slot_node_id),
                "target_source": target_meta.get("source"),
                "target_geometry_status": target_meta.get("geometry_status"),
                "target_pose": [
                    float(value) for value in resolved_target_pose[:2]
                ],
                "target_heading_rad": float(resolved_target_heading),
            },
            "dynamic_actor_attribution": {
                "role": "DYNAMIC_ACTOR_IDENTITY_EVIDENCE_VISIBLE",
                "source": "live_scene_input.dynamic_actor_to_cell_attribution",
                "received": dynamic_attribution_receipt["received"],
                "status": dynamic_attribution_receipt["status"],
                "planner_consumed": dynamic_attribution_receipt.get(
                    "planner_consumed", False
                ),
                "consumption_status": dynamic_attribution_receipt.get(
                    "consumption_status",
                    "EVIDENCE_VISIBLE_PLANNER_NOT_CONSUMED",
                ),
                "evidence_frame_before": dynamic_attribution_receipt[
                    "evidence_frame_before"
                ],
                "evidence_frame_after": dynamic_attribution_receipt[
                    "evidence_frame_after"
                ],
                "evidence_digest": dynamic_attribution_receipt[
                    "recorded_digest"
                ],
                "digest_verified": dynamic_attribution_receipt[
                    "digest_verified"
                ],
            },
            "evaluation_mode": (
                "OFFLINE_COUNTERFACTUAL_EVALUATION"
                if allow_offline_evidence
                else "LIVE_PLANNER_EVALUATION_NO_MOTION"
            ),
            "live_execution_ready": False,
            "kernel_authorization": "ABSENT_BY_DESIGN",
        },
        "forward_evidence": forward_metadata,
        "reverse_profile": reverse_metadata,
        "entry_route_selector": selector_summary,
        "entry_qualification": qualification_summary,
        "candidate_generation_counts": {
            "forward_generated_total": int(
                generated.get(
                    "forward_generated_total",
                    len(candidates) if forward_only_schema else 0,
                )
            ),
            "reverse_mixed_generated_total": int(
                generated.get("reverse_mixed_generated_total", 0)
            ),
            "evaluated_candidate_total": int(
                generated.get("evaluated_candidate_total", len(candidates))
            ),
        },
        "direction_counts": direction_counts,
        "candidate_count": int(
            discovery.get("candidate_count")
            or len(candidates)
        ),
        "evaluated_candidate_count": len(candidates),
        "candidate_dispositions": dispositions,
        "clearance_status_counts": clearance_counts,
        "entry_status_counts": entry_status_counts,
        "support_compatible_count": support_compatible,
        "topology_valid_count": topology_valid,
        "top_rejection_reasons": _prefix_counts(rejection_reasons),
        "selected_planning_candidate": selected_metadata,
        "execution_ready": execution_ready,
        "preview_only": True,
        "kernel_authorization": "ABSENT_BY_DESIGN",
        "parking_completed": False,
        "evaluated_at_utc": now.astimezone(timezone.utc).isoformat(),
        "non_claims": [
            "Live WP2-R2 planning integration only; no vehicle motion, Kernel session, permit or parking.move.",
            "Historical reverse/forward evidence that is not live-fresh is never promoted to live evidence.",
            "Forward candidates are preserved; reverse/mixed candidates are only evaluated when a live-fresh reverse profile exists.",
            "Planner execution_ready is a planning disposition, not Kernel authorization or parking completion.",
            "UNKNOWN occupancy/boundary evidence is preserved and never converted to CLEAR/VACANT/FEASIBLE.",
        ],
        "discovery": discovery,
    }
    return result


def _task_constraints_summary(task: Any) -> Any:
    if task is None:
        return "UNKNOWN"
    if isinstance(task, Mapping):
        filters = task.get("filters")
        return {
            "filters": dict(filters) if isinstance(filters, Mapping) else filters,
            "constraint_provenance": task.get("constraint_provenance"),
            "instruction": task.get("instruction"),
            "understanding_status": task.get("understanding_status"),
            "grounding_status": task.get("grounding_status"),
        }
    filters = getattr(task, "filters", None)
    return {
        "filters": (
            filters.to_metadata()
            if hasattr(filters, "to_metadata")
            else (
                dict(filters)
                if isinstance(filters, Mapping)
                else getattr(task, "filters", None)
            )
        ),
        "constraint_provenance": getattr(task, "constraint_provenance", None),
        "instruction": getattr(task, "instruction", None),
        "understanding_status": getattr(task, "understanding_status", None),
        "grounding_status": getattr(task, "grounding_status", None),
    }


def _grounding_summary(grounding: Any) -> Any:
    if grounding is None:
        return "UNKNOWN"
    if isinstance(grounding, Mapping):
        return dict(grounding)
    result: dict[str, Any] = {}
    for field in (
        "grounding_status",
        "planning_readiness",
        "selected_candidate_key",
        "selected_bay_id",
        "selected_slot_node_id",
        "occupancy_counts",
        "blocking_reasons",
        "provenance",
    ):
        if hasattr(grounding, field):
            value = getattr(grounding, field)
            if hasattr(value, "to_metadata"):
                value = value.to_metadata()
            elif not isinstance(value, (str, int, float, bool, list, dict, type(None))):
                value = str(value)
            result[field] = value
    return result


def _wp2_planning_gate_summary(wp2_result: Mapping[str, Any]) -> dict:
    decision = str(wp2_result.get("decision") or "UNKNOWN")
    status = wp2_result.get("status")
    termination_reason = wp2_result.get("termination_reason")
    execution_ready = wp2_result.get("execution_ready") is True
    ready = bool(execution_ready and decision == "STAGING_READY")
    blocking_reasons: list[str] = []
    if not ready:
        detail = termination_reason or status or "UNKNOWN"
        blocking_reasons.append(f"WP2_R2_{decision}:{detail}")
    return {
        "ready": ready,
        "execution_ready": execution_ready,
        "decision": decision,
        "status": status,
        "termination_reason": termination_reason,
        "blocking_reasons": blocking_reasons,
    }


def _field_value(value: Any, name: str) -> Any:
    if value is None:
        return None
    if isinstance(value, Mapping):
        return value.get(name)
    return getattr(value, name, None)


def apply_wp2_r2_gate_to_requirements(
    extraction: RequirementExtraction,
    wp2_result: Mapping[str, Any],
) -> RequirementExtraction:
    """Make the WP2-R2 planner verdict part of the SkillGraph requirement state.

    A WP2-R2 SAFE_STOP/UNKNOWN cannot leave an executable graph: every
    required capability is blocked with the planner's own termination reason
    recorded, so composition can only be EVIDENCE_PENDING/BLOCKED, never READY.
    The real WP2-R2 summary is attached to the extraction evidence so the
    SkillGraph consumes it instead of keeping an unrelated JSON artifact.
    """

    if not isinstance(extraction, RequirementExtraction):
        raise TypeError("extraction must be a RequirementExtraction")
    if not isinstance(wp2_result, Mapping):
        raise TypeError("wp2_result must be a mapping")
    gate = _wp2_planning_gate_summary(wp2_result)
    wp2_evidence = {
        "schema": wp2_result.get("schema"),
        "status": wp2_result.get("status"),
        "decision": wp2_result.get("decision"),
        "termination_reason": wp2_result.get("termination_reason"),
        "execution_ready": wp2_result.get("execution_ready"),
        "planner_invoked": wp2_result.get("planner_invoked"),
        "reasons": [str(item) for item in (wp2_result.get("reasons") or ())],
        "consumed_by_skill_graph": True,
        "feeds_graph_readiness": True,
    }
    evidence = dict(extraction.evidence)
    evidence["wp2_r2_planning"] = wp2_evidence
    if gate["ready"]:
        return replace(extraction, evidence=evidence)
    blocking_state = (
        RequirementBlockingState.SAFE_STOP
        if str(wp2_result.get("decision") or "") == "SAFE_STOP"
        else RequirementBlockingState.UNKNOWN
    )
    gate_reasons = tuple(gate["blocking_reasons"])
    requirements = []
    for requirement in extraction.requirements:
        if requirement.status == RequirementStatus.NOT_REQUIRED:
            requirements.append(requirement)
            continue
        reasons = tuple(
            dict.fromkeys([*requirement.unresolved_reasons, *gate_reasons])
        )
        requirements.append(
            replace(
                requirement,
                status=RequirementStatus.REQUIRED_BLOCKED,
                blocking_state=blocking_state,
                unresolved_reasons=reasons,
            )
        )
    unresolved = tuple(
        dict.fromkeys([*extraction.unresolved_reasons, *gate_reasons])
    )
    status = (
        RequirementExtractionStatus.BLOCKED
        if str(wp2_result.get("decision") or "") == "SAFE_STOP"
        else RequirementExtractionStatus.EVIDENCE_PENDING
    )
    return replace(
        extraction,
        status=status,
        requirements=tuple(requirements),
        unresolved_reasons=unresolved,
        evidence=evidence,
    )


def build_wp2_skill_graph_evidence(
    wp2_result: Mapping[str, Any],
    *,
    task: Any = None,
    grounding: Any = None,
    requirement_extraction: Any = None,
    registry: Any = None,
    graph_validation: Any = None,
    provenance: Optional[Mapping[str, Any]] = None,
) -> dict:
    """Summarise the task -> grounding -> requirements -> contracts -> graph link.

    The Phase 2D hand-off record preserves user constraints and grounding
    provenance, ties the WP2-R2 planner verdict to its traceable evidence, and
    states explicitly that graph readiness is not Kernel authorization and
    preview is not execution. ``graph_readiness`` is an overall evidence gate:
    it is true only when task understanding, constraints, grounding,
    requirement extraction, WP2-R2 planning and graph validation all pass. A
    single ready node cannot promote it.
    """

    if not isinstance(wp2_result, Mapping):
        raise TypeError("wp2_result must be a mapping")
    constraints = _task_constraints_summary(task)
    grounding_meta = _grounding_summary(grounding)
    constraints_preserved = (
        constraints != "UNKNOWN"
        and isinstance(constraints, Mapping)
        and constraints.get("filters") is not None
    )
    extraction_meta: Any
    if requirement_extraction is None:
        extraction_meta = "UNKNOWN"
    elif isinstance(requirement_extraction, Mapping):
        extraction_meta = dict(requirement_extraction)
    elif hasattr(requirement_extraction, "to_metadata"):
        extraction_meta = requirement_extraction.to_metadata()
    else:
        extraction_meta = "UNKNOWN"
    contracts: Any = "UNKNOWN"
    if (
        registry is not None
        and isinstance(extraction_meta, Mapping)
        and isinstance(extraction_meta.get("requirements"), list)
    ):
        contract_rows = []
        for requirement in extraction_meta["requirements"]:
            if not isinstance(requirement, Mapping):
                continue
            skill_ids: list[str] = []
            primary = requirement.get("skill_id")
            if primary is not None:
                skill_ids.append(str(primary))
            for candidate_skill in requirement.get("candidate_skill_ids") or ():
                text = str(candidate_skill)
                if text and text not in skill_ids:
                    skill_ids.append(text)
            if not skill_ids:
                skill_ids = [None]  # type: ignore[list-item]
            for skill_id in skill_ids:
                contract = None
                if skill_id is not None and hasattr(registry, "try_get"):
                    try:
                        contract = registry.try_get(str(skill_id))
                    except Exception:  # noqa: BLE001 - evidence only
                        contract = None
                contract_rows.append(
                    {
                        "requirement_id": requirement.get("requirement_id"),
                        "capability": requirement.get("capability"),
                        "status": requirement.get("status"),
                        "blocking_state": requirement.get("blocking_state"),
                        "unresolved_reasons": list(
                            requirement.get("unresolved_reasons") or ()
                        ),
                        "skill_id": skill_id,
                        "candidate_skill_ids": list(
                            requirement.get("candidate_skill_ids") or ()
                        ),
                        "contract_status": (
                            None
                            if contract is None
                            else getattr(contract, "status", None)
                        ),
                        "skill_version": (
                            None
                            if contract is None
                            else getattr(contract, "version", None)
                        ),
                        "execution_mode": (
                            None
                            if contract is None
                            else getattr(contract, "execution_mode", None)
                        ),
                    }
                )
        contracts = contract_rows
    graph_validation_ok: Any = None
    if graph_validation is not None:
        if isinstance(graph_validation, Mapping):
            graph_validation_ok = bool(graph_validation.get("ok"))
        elif hasattr(graph_validation, "ok"):
            graph_validation_ok = bool(graph_validation.ok)

    task_status = _field_value(task, "understanding_status")
    grounding_status = _field_value(grounding, "grounding_status")
    grounding_readiness = _field_value(grounding, "planning_readiness")
    if isinstance(grounding, Mapping):
        grounding_status = grounding.get("grounding_status")
        grounding_readiness = grounding.get("planning_readiness")
    requirements_ready = (
        isinstance(extraction_meta, Mapping)
        and extraction_meta.get("status") == RequirementExtractionStatus.READY
    )
    wp2_gate = _wp2_planning_gate_summary(wp2_result)
    gate_checks = {
        "task_constraints_preserved": bool(constraints_preserved),
        "task_understanding_complete": task_status == "COMPLETE",
        "grounding_ready": (
            str(grounding_status) == GROUNDING_GROUNDED
            and str(grounding_readiness) == GROUNDING_PLANNING_READY
        ),
        "requirements_ready": bool(requirements_ready),
        "wp2_r2_execution_ready": bool(wp2_gate["ready"]),
        "graph_validation_ok": graph_validation_ok is True,
    }
    graph_blocking_reasons: list[str] = []
    if not constraints_preserved:
        graph_blocking_reasons.append("TASK_CONSTRAINTS_NOT_PRESERVED")
    if task_status != "COMPLETE":
        graph_blocking_reasons.append(
            f"TASK_UNDERSTANDING_NOT_COMPLETE:{task_status}"
        )
    if not gate_checks["grounding_ready"]:
        graph_blocking_reasons.append(
            f"GROUNDING_NOT_READY:{grounding_status}/{grounding_readiness}"
        )
    if not requirements_ready:
        graph_blocking_reasons.append(
            "REQUIREMENTS_NOT_READY:"
            + str(
                extraction_meta.get("status")
                if isinstance(extraction_meta, Mapping)
                else extraction_meta
            )
        )
    graph_blocking_reasons.extend(wp2_gate["blocking_reasons"])
    if graph_validation_ok is not True:
        graph_blocking_reasons.append(
            f"GRAPH_VALIDATION_NOT_OK:{graph_validation_ok}"
        )
    graph_ready = all(value is True for value in gate_checks.values())
    graph_readiness_status = "READY" if graph_ready else "EVIDENCE_PENDING"
    discovery = (
        wp2_result.get("discovery")
        if isinstance(wp2_result.get("discovery"), Mapping)
        else {}
    )
    return {
        "schema": WP2_SKILL_GRAPH_EVIDENCE_SCHEMA,
        "task_constraints": constraints,
        "task_constraints_preserved": bool(constraints_preserved),
        "grounding_provenance": grounding_meta,
        "skill_requirements": extraction_meta,
        "skill_contracts": contracts,
        "wp2_r2_planning": {
            "schema": wp2_result.get("schema"),
            "status": wp2_result.get("status"),
            "decision": wp2_result.get("decision"),
            "termination_reason": wp2_result.get("termination_reason"),
            "planner_entrypoint": wp2_result.get("planner_entrypoint"),
            "direction_counts": wp2_result.get("direction_counts"),
            "candidate_generation_counts": wp2_result.get(
                "candidate_generation_counts"
            ),
            "candidate_count": wp2_result.get("candidate_count"),
            "evaluated_candidate_count": wp2_result.get(
                "evaluated_candidate_count"
            ),
            "selector_invocation_count": (
                (wp2_result.get("entry_route_selector") or {}).get(
                    "invocation_count"
                )
            ),
            "entry_qualification_invocation_count": (
                (wp2_result.get("entry_qualification") or {}).get(
                    "invocation_count"
                )
            ),
            "execution_ready": wp2_result.get("execution_ready"),
            "top_rejection_reasons": wp2_result.get(
                "top_rejection_reasons"
            ),
            "reasons": [
                str(item) for item in (wp2_result.get("reasons") or ())
            ],
            "evidence_digest": __import__("hashlib").sha256(
                json.dumps(
                    {
                        "input_lineage": wp2_result.get("input_lineage"),
                        "candidate_count": wp2_result.get("candidate_count"),
                        "direction_counts": wp2_result.get("direction_counts"),
                        "termination_reason": wp2_result.get(
                            "termination_reason"
                        ),
                    },
                    sort_keys=True,
                    default=str,
                ).encode("utf-8")
            ).hexdigest(),
        },
        "graph_readiness": bool(graph_ready),
        "graph_readiness_status": graph_readiness_status,
        "graph_validation_ok": graph_validation_ok,
        "graph_blocking_reasons": graph_blocking_reasons,
        "gate_checks": gate_checks,
        "wp2_r2_consumed_by_skill_graph": True,
        "wp2_r2_feeds_graph_readiness": True,
        "kernel_authorization": "ABSENT_BY_DESIGN",
        "graph_ready_is_not_kernel_authorization": True,
        "preview_is_not_execution": True,
        "parking_completion_gate_required": True,
        "parking_completed": False,
        "discovery_decision": discovery.get("decision"),
        "provenance": dict(provenance or {}),
        "non_claims": [
            "SkillGraph evidence linkage only; no Kernel authorization or motion is created.",
            "Graph READY is not Kernel authorization and preview is not execution.",
            "ParkingCompletionGate remains the only completion confirmation.",
        ],
    }

# --------------------------------------------------------------------------- #
# CAP-SIM-LOOP-15-WP1 (+R1): online experience-guided Entry failure recovery
# --------------------------------------------------------------------------- #

WP2_ENTRY_FAILURE_RECOVERY_SCHEMA = "vln.carla.wp2_entry_failure_recovery.v1"

#: Verdicts, strictly fail-closed. Nothing here is ever an execution
#: authorization; ``planning_feasible`` speaks only about pre-screened
#: planner output handed to the production restaging search.
_WP2_RECOVERY_VERDICT_SAFE_STOP = "SAFE_STOP"
_WP2_RECOVERY_VERDICT_DEFERRED_REOBSERVE = "DEFERRED_REOBSERVE"
_WP2_RECOVERY_VERDICT_READY = "RECOVERY_CANDIDATES_READY"
_WP2_RECOVERY_VERDICT_NO_FEASIBLE = "NO_FEASIBLE_CANDIDATE"
_WP2_RECOVERY_VERDICT_ERROR = "ERROR_FAIL_CLOSED"
#: Non-blocking skip: a structured, hard-fact-free eligible Entry
#: rejection whose own inputs are insufficient for the WP2 PRE-SCREEN
#: (e.g. the entry result recorded no obstacle points). The baseline
#: Restaging lifecycle — which re-measures and runs its own evidence
#: machinery — proceeds unchanged; WP2 simply contributes no handoff.
#: This is distinct from DEFERRED_REOBSERVE, which asserts the scene
#: evidence itself is stale/insufficient and must block.
_WP2_RECOVERY_VERDICT_SKIPPED_INPUTS = "SKIPPED_INSUFFICIENT_PRESCREEN_INPUTS"

_RECOVERY_HARD_STOP_CLASSES = ("HARD_SAFETY", "AUTHORIZATION", "UNKNOWN")

#: Default online time budget for the whole WP2 recovery stage. The
#: stage runs synchronously before the production restaging search, so
#: it must not consume the evidence validity window; an insufficient
#: budget defers (REOBSERVE) instead of planning on stale evidence.
#: 150 s covers the default 6-invocation pre-screen budget at the
#: conservative 20 s/invocation estimate plus admission overhead;
#: anything smaller defers honestly rather than running over.
WP2_RECOVERY_DEFAULT_TIME_BUDGET_S = 150.0

#: Conservative per-invocation cost estimate of the pre-screen selector
#: call, used to decide BEFORE invoking the selector whether the
#: remaining time budget can honour the requested invocation budget.
WP2_RECOVERY_ESTIMATED_SELECTOR_INVOCATION_S = 20.0


def _live_pose_from_state(
    current_state: Mapping[str, Any],
) -> Optional[tuple[float, float, float]]:
    x = _finite(current_state.get("x"))
    y = _finite(current_state.get("y"))
    yaw = _finite(current_state.get("yaw_rad"))
    if yaw is None:
        yaw_deg = _finite(current_state.get("yaw_deg"))
        yaw = None if yaw_deg is None else math.radians(yaw_deg)
    if None in (x, y, yaw):
        return None
    return (float(x), float(y), float(yaw))


def _target_metadata(target: Any) -> dict:
    if target is None:
        return {}
    if isinstance(target, Mapping):
        return dict(target)
    if hasattr(target, "to_metadata"):
        return dict(target.to_metadata())
    return {}


def world_pose_to_restaging_offsets(
    pose: Sequence[float],
    *,
    reference_xy: Sequence[float],
    reference_heading_rad: float,
) -> tuple[float, float, float]:
    """Convert a candidate world pose into production restaging offsets.

    Exact inverse of the production staging-grid reconstruction in
    ``vln.carla.entry_maneuvers._find_executable_entry_staging_pose_impl``
    (``x = ref + left*lateral - forward*longitudinal``, reference = the
    alignment reference pose, NOT the current ego pose). Use the SAME
    ``reference_xy`` / ``reference_heading_rad`` the restaging search
    will use, and the reconstructed pose equals the candidate world
    pose bit-for-bit (heading wrapped to (-180, 180] deg).
    """

    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    rx, ry = float(reference_xy[0]), float(reference_xy[1])
    heading = float(reference_heading_rad)
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    dx, dy = x - rx, y - ry
    lateral = dx * left[0] + dy * left[1]
    longitudinal = -(dx * forward[0] + dy * forward[1])
    heading_offset_deg = math.degrees(
        math.atan2(math.sin(yaw - heading), math.cos(yaw - heading))
    )
    return (lateral, longitudinal, heading_offset_deg)


def restaging_offsets_to_world_pose(
    offsets: Sequence[float],
    *,
    reference_xy: Sequence[float],
    reference_heading_rad: float,
) -> tuple[float, float, float]:
    """Reconstruct the world pose from production restaging offsets."""

    lateral, longitudinal, heading_offset_deg = (
        float(offsets[0]),
        float(offsets[1]),
        float(offsets[2]),
    )
    rx, ry = float(reference_xy[0]), float(reference_xy[1])
    heading = float(reference_heading_rad)
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    x = rx + left[0] * lateral - forward[0] * longitudinal
    y = ry + left[1] * lateral - forward[1] * longitudinal
    yaw = heading + math.radians(heading_offset_deg)
    return (x, y, yaw)


def run_wp2_entry_failure_recovery(
    *,
    task_id: str,
    entry_result: Mapping[str, Any],
    current_state: Mapping[str, Any],
    obstacle_points: Sequence[Sequence[float]],
    target: Any,
    session_id: Optional[str] = None,
    run_identity: Optional[str] = None,
    user_instruction: Optional[str] = None,
    task_constraints: Optional[Mapping[str, Any]] = None,
    episode_library: Sequence[Any] = (),
    episode_library_source: Optional[str] = None,
    now_utc: Optional[datetime] = None,
    max_selector_invocations: int = 6,
    stop_after_feasible: int = 3,
    selector_budget_source: str = "explicit",
    time_budget_s: Optional[float] = None,
    estimated_selector_invocation_s: float = (
        WP2_RECOVERY_ESTIMATED_SELECTOR_INVOCATION_S
    ),
    deadline_utc: Optional[datetime] = None,
    evidence_expires_at_utc: Optional[datetime] = None,
    lateral_offsets: Optional[Sequence[float]] = None,
    longitudinal_offsets: Optional[Sequence[float]] = None,
    heading_offsets_deg: Optional[Sequence[float]] = None,
) -> dict:
    """Experience-guided Entry-failure recovery on live evidence only.

    Invoked by the online parking orchestration after an *eligible* Entry
    planning failure, this runs the existing WP2 chain end to end on the
    current run's own evidence:

        Entry Failure -> WP2 Live Integration -> Experience Retrieval ->
        Applicability -> Recovery Proposal -> Restaging Candidate
        Handoff (world poses) -> Pre-Screen Entry Selector

    Evidence levels (R1-1): the proposal's selector calls are a bounded
    PRE-SCREEN (fixed/alternate production route audit per pose, no
    closed-loop evidence, no recovery families, no alignment replan).
    Candidates that pass are *pre-screened candidates* — never
    production ``execution_ready``. Production feasibility is decided
    exclusively by the existing Restaging/Entry search with live
    evidence; this function does not re-run expensive audits to obtain
    a production label.

    Handoff (R1-2): pre-screened candidates are handed over as explicit
    WORLD poses. The online caller converts them to restaging offsets
    with :func:`world_pose_to_restaging_offsets` against the same
    alignment reference the restaging search uses, so
    ``WP2 candidate world pose == Restaging reconstructed world pose``.

    Time budget (R1-4): ``deadline_utc`` (or ``time_budget_s`` from
    ``now_utc``) bounds the whole stage. An insufficient budget defers
    with ``DEFERRED_REOBSERVE`` instead of planning on evidence the
    delay would render stale; per-stage durations are recorded.

    Fail-closed contract (R1-5): hard-stop / authorization / unknown
    classifications, and any internal error in the ONLINE caller,
    must block the current recovery execution path; an evidence-class
    failure defers to re-observation. ``execution_authorized`` and
    ``parking_completed`` are False by construction.
    """

    # Lazy imports keep the vln.carla -> vln.memory import edge out of
    # package initialization (vln.memory pulls parking/completion which
    # imports back into vln.carla).
    from vln.carla.experience_preference import build_experience_preference
    from vln.memory.episode_retrieval import (
        EpisodeSceneQuery,
        retrieve_episodes,
    )
    from vln.memory.experience_applicability import (
        evaluate_experience_applicability,
    )
    from vln.parking.entry_failure_replanning import (
        DIVERSITY_REPLAY_FAMILY,
        PRE_SCREEN_CONFIGURATION,
        PROPOSAL_EVIDENCE_INSUFFICIENT,
        PROPOSAL_FEASIBLE,
        build_entry_planning_proposal,
    )
    from vln.skills.task_continuation import (
        classify_stage_failure,
        extract_safety_facts,
    )

    started_monotonic = time.monotonic()
    # Single consistent time base (R2-4): deadline arithmetic always uses
    # the real wall clock; ``now_utc`` is recorded metadata only, never a
    # deadline anchor.
    now = datetime.now(timezone.utc)
    recorded_event_time = now_utc or now
    if deadline_utc is None:
        budget_s = (
            WP2_RECOVERY_DEFAULT_TIME_BUDGET_S
            if time_budget_s is None
            else float(time_budget_s)
        )
        deadline = now + timedelta(seconds=budget_s)
    else:
        deadline = deadline_utc
        budget_s = (deadline - now).total_seconds()
    if evidence_expires_at_utc is not None:
        # The effective deadline never outlives the evidence: planning
        # past the validity window would consume exactly the freshness
        # the subsequent execution needs. No TTL is extended.
        if evidence_expires_at_utc < now:
            evidence_expired_at_admission = True
        else:
            evidence_expired_at_admission = False
            deadline = min(deadline, evidence_expires_at_utc)
    else:
        evidence_expired_at_admission = False
    chain: list[dict[str, Any]] = []
    stage_timings: dict[str, float] = {}
    entry_result = entry_result if isinstance(entry_result, Mapping) else {}

    def _record(
        verdict: str,
        *,
        proposal: Any = None,
        retrieval: Any = None,
        applicability: Any = None,
        preference: Any = None,
        handoff: Any = None,
        reasons: Optional[Sequence[str]] = None,
        planning_feasible: bool = False,
    ) -> dict:
        return {
            "schema": WP2_ENTRY_FAILURE_RECOVERY_SCHEMA,
            "task_id": task_id,
            "identity": {
                "task_id": task_id,
                "session_id": session_id,
                "run_identity": run_identity,
                "user_instruction": user_instruction,
            },
            "verdict": verdict,
            "planning_feasible": planning_feasible,
            "production_feasibility": (
                "PENDING_RESTAGING_VALIDATION" if planning_feasible else "NONE"
            ),
            "execution_authorized": False,
            "parking_completed": False,
            "chain": chain,
            "proposal": proposal,
            "experience_retrieval": retrieval,
            "applicability": applicability,
            "experience_preference": preference,
            "restaging_candidate_handoff": handoff or {},
            "configuration": {
                "selector_budget": {
                    "max_invocations": int(max_selector_invocations),
                    "source": str(selector_budget_source),
                },
                "time_budget": {
                    "budget_s": (
                        None if deadline_utc is not None else budget_s
                    ),
                    "deadline_utc": deadline.astimezone(timezone.utc).isoformat(),
                    "estimated_selector_invocation_s": float(
                        estimated_selector_invocation_s
                    ),
                    "evidence_expires_at_utc": (
                        None
                        if evidence_expires_at_utc is None
                        else evidence_expires_at_utc.astimezone(
                            timezone.utc
                        ).isoformat()
                    ),
                    "guarantee": (
                        "soft budget: checked between stages and between "
                        "selector invocations, never a preemptive hard "
                        "deadline; no TTL is extended"
                    ),
                },
                "episode_library_supplied": bool(list(episode_library)),
                "experience_memory_online_default": (
                    "disabled unless an episode library is configured "
                    "(online script default: no --wp2-recovery-library)"
                ),
            },
            "stage_timings_s": {
                key: round(value, 3) for key, value in stage_timings.items()
            },
            "elapsed_s": round(time.monotonic() - started_monotonic, 3),
            "reasons": [str(item) for item in (reasons or ())],
            "non_claims": [
                "Pre-screened planning evidence only; never Kernel "
                "authorization or parking completion.",
                "A pre-screen pass is NOT production execution readiness; "
                "production feasibility is decided by the live "
                "Restaging/Entry search.",
                "Historical episode poses/obstacles never replace current "
                "CARLA evidence; retrieval contributes preferences and "
                "checks only.",
                "Production selector hard constraints unchanged; no "
                "direction preference forced.",
                "The existing Restaging/Reobservation lifecycle and Kernel "
                "path are untouched.",
            ],
        }

    def _defer_reobserve(reasons: Sequence[str]) -> dict:
        chain.append(
            {
                "step": "FAIL_CLOSED_GUARD",
                "decision": "re-observation required before replanning",
                "reasons": [str(item) for item in reasons],
            }
        )
        return _record(_WP2_RECOVERY_VERDICT_DEFERRED_REOBSERVE, reasons=reasons)

    # ---- step 1: the live Entry failure event --------------------------
    entry_error = entry_result.get("error")
    entry_error = entry_error if isinstance(entry_error, str) else None
    facts = extract_safety_facts(entry_result)
    # R2-1: a normal eligible Entry rejection is recognized from its
    # structured facts alone (the same signature ``restaging_eligibility``
    # admits) even when no error string was recorded. The PLANNING hint
    # is only applied when there is no error text to classify — hard
    # safety facts and hard reason markers always keep precedence, and
    # an error string keeps its own keyword classification.
    suggestion = entry_result.get("entry_staging_suggestion")
    structured_eligible_rejection = (
        isinstance(suggestion, Mapping)
        and suggestion.get("status")
        in ("EXECUTABLE_STAGING_FOUND", "SEARCH_BUDGET_EXHAUSTED")
        and entry_result.get("decision") == "ENTRY_REJECTED"
        and entry_result.get("entry_completed") is not True
        and int(entry_result.get("kernel_executions") or 0) == 0
    )
    classification_hint = (
        "PLANNING" if (not entry_error and structured_eligible_rejection) else None
    )
    production_class = classify_stage_failure(
        "ENTRY",
        failure_class=classification_hint,
        reason=entry_error or "",
        verifier_safety=bool(facts.get("verifier_safety")),
        kernel_denied=bool(facts.get("kernel_denied")),
        collision=bool(facts.get("collision")),
        motion_unknown=bool(facts.get("kernel_unknown")),
    ).value
    chain.append(
        {
            "step": "ENTRY_FAILURE",
            "entry_status": entry_result.get("status"),
            "entry_decision": entry_result.get("decision"),
            "entry_error": entry_error,
            "kernel_executions": entry_result.get("kernel_executions"),
            "entry_completed": entry_result.get("entry_completed"),
            "production_failure_class": production_class,
            "classification_hint": classification_hint,
            "structured_eligible_rejection": structured_eligible_rejection,
            "safety_facts": {
                key: bool(facts.get(key))
                for key in (
                    "collision",
                    "kernel_denied",
                    "kernel_failed",
                    "kernel_request_failed",
                    "kernel_unknown",
                    "verifier_safety",
                    "operator_abort",
                )
            },
        }
    )

    # ---- step 2: WP2 live integration admission ------------------------
    chain.append(
        {
            "step": "WP2_LIVE_INTEGRATION",
            "entrypoint": (
                "vln.carla.wp2_live_integration.run_wp2_entry_failure_recovery"
            ),
            "session_id": session_id,
            "run_identity": run_identity,
            "now_utc": recorded_event_time.astimezone(timezone.utc).isoformat(),
        }
    )
    if production_class in _RECOVERY_HARD_STOP_CLASSES:
        chain.append(
            {
                "step": "FAIL_CLOSED_GUARD",
                "production_failure_class": production_class,
                "decision": (
                    "SAFE_STOP: no proposal is generated and the online "
                    "caller must block the current recovery execution path"
                ),
            }
        )
        return _record(
            _WP2_RECOVERY_VERDICT_SAFE_STOP,
            reasons=[
                "entry failure classification "
                f"{production_class} stays in the HARD_STOP family; "
                "it cannot be converted into ordinary recovery success"
            ],
        )

    # ---- live evidence (current run measurements only) -----------------
    live_pose = _live_pose_from_state(current_state)
    obstacles = tuple(
        (float(point[0]), float(point[1]))
        for point in (obstacle_points or ())
        if isinstance(point, (list, tuple))
        and len(point) >= 2
        and _finite(point[0]) is not None
        and _finite(point[1]) is not None
    )
    target_meta = _target_metadata(target)
    bay_polygon = target_meta.get("bay_polygon")
    bay_id = target_meta.get("bay_id")
    slot_node_id = target_meta.get("slot_node_id")
    missing_live: list[str] = []
    if live_pose is None:
        missing_live.append("current_measured_ego_pose")
    if not obstacles:
        missing_live.append("current_obstacle_evidence")
    if not bay_polygon:
        missing_live.append("target_bay_polygon")
    if not bay_id or not slot_node_id:
        missing_live.append("target_identity")
    if production_class == "EVIDENCE":
        return _defer_reobserve(
            [
                "entry failure classification EVIDENCE requires fresh "
                "evidence acquisition (REOBSERVE); no recovery proposal "
                "is generated from evidence-starved state"
            ]
        )
    if missing_live:
        # R2-1/R2-2 distinction: for a normal (planning-class) eligible
        # rejection, missing PRE-SCREEN inputs are a WP2-enrichment
        # limitation, not scene-evidence starvation — the baseline
        # Restaging lifecycle (which re-measures and re-validates its own
        # evidence) proceeds unchanged and WP2 contributes no handoff.
        chain.append(
            {
                "step": "FAIL_CLOSED_GUARD",
                "decision": (
                    "WP2 pre-screen skipped; baseline restaging proceeds"
                ),
                "missing_prescreen_inputs": missing_live,
            }
        )
        return _record(
            _WP2_RECOVERY_VERDICT_SKIPPED_INPUTS,
            reasons=[
                "insufficient inputs for the WP2 pre-screen: "
                + ", ".join(missing_live)
                + "; the baseline restaging lifecycle proceeds unchanged"
            ],
        )

    # ---- time budget / evidence freshness gates (R1-4/R2-4): never plan
    # on evidence the planning delay itself would render stale.
    if evidence_expired_at_admission:
        return _defer_reobserve(
            [
                "wp2_evidence_expired_before_recovery: the entry evidence "
                "validity window had already closed; re-observation is "
                "required before any replanning"
            ]
        )
    if datetime.now(timezone.utc) >= deadline:
        return _defer_reobserve(
            [
                "wp2_time_budget_exhausted_before_experience_retrieval: "
                f"{budget_s:.1f}s budget already elapsed at admission"
            ]
        )

    # ---- step 3: experience retrieval on the live scene ----------------
    retrieval_started = time.monotonic()
    query = EpisodeSceneQuery(
        bay_id=str(bay_id),
        slot_node_id=str(slot_node_id),
        bay_polygon=bay_polygon,
        obstacle_points=obstacles,
        ego_pose=live_pose,
        ego_measurements={
            key: value
            for key, value in dict(current_state).items()
            if _finite(value) is not None or isinstance(value, (str, int))
        },
        task_constraints=dict(task_constraints or {}),
        current_stage="ENTRY",
    )
    library = list(episode_library)
    retrieval_meta: dict[str, Any] = {
        "library_size": len(library),
        "library_source": episode_library_source,
    }
    preference = None
    preference_meta: dict[str, Any] = {}
    applicability_summaries: list[dict[str, Any]] = []
    if library:
        retrieval = retrieve_episodes(query, library)
        evaluations = [
            evaluate_experience_applicability(match, query)
            for match in retrieval.matches
        ]
        preference = build_experience_preference(evaluations)
        retrieval_meta.update(
            {
                "status": retrieval.status,
                "match_count": len(retrieval.matches),
                "relevant_episode_ids": [
                    match.episode_id for match in retrieval.relevant
                ],
                "match_episode_ids": [
                    match.episode_id for match in retrieval.matches
                ],
            }
        )
        applicability_summaries = [
            evaluation.to_dict() for evaluation in evaluations
        ]
        preference_meta = dict(preference.to_metadata())
    else:
        retrieval_meta["status"] = "unavailable_no_library"
    stage_timings["experience_retrieval"] = (
        time.monotonic() - retrieval_started
    )
    chain.append(
        {
            "step": "EXPERIENCE_RETRIEVAL",
            **{
                key: retrieval_meta.get(key)
                for key in (
                    "status",
                    "library_size",
                    "library_source",
                    "match_count",
                    "relevant_episode_ids",
                )
            },
        }
    )

    # ---- step 4: applicability -----------------------------------------
    # (computed inside the retrieval stage above; timed together — the
    # per-stage split is recorded as zero for applicability itself)
    applicable_count = sum(
        1
        for item in applicability_summaries
        if item.get("applicability") == "APPLICABLE"
    )
    stage_timings["applicability"] = 0.0
    chain.append(
        {
            "step": "APPLICABILITY",
            "evaluation_count": len(applicability_summaries),
            "applicable_count": applicable_count,
        }
    )

    # ---- time budget gate before the selector pre-screen ---------------
    estimated_proposal_s = (
        int(max_selector_invocations) * float(estimated_selector_invocation_s)
    )
    remaining_s = (deadline - datetime.now(timezone.utc)).total_seconds()
    if remaining_s < estimated_proposal_s:
        return _defer_reobserve(
            [
                "wp2_time_budget_insufficient_for_proposal: "
                f"{remaining_s:.1f}s remaining < {estimated_proposal_s:.1f}s "
                f"estimated for {int(max_selector_invocations)} pre-screen "
                "selector invocations; refusing to plan on evidence the "
                "planning delay would render stale"
            ]
        )

    # ---- step 5: recovery proposal through the bounded pre-screen ------
    if lateral_offsets is None:
        lateral_offsets = DIVERSITY_REPLAY_FAMILY["lateral_offsets_m"]
    if longitudinal_offsets is None:
        longitudinal_offsets = DIVERSITY_REPLAY_FAMILY[
            "longitudinal_offsets_m"
        ]
    if heading_offsets_deg is None:
        heading_offsets_deg = DIVERSITY_REPLAY_FAMILY["heading_offsets_deg"]
    scene_inputs = {
        "bay_id": str(bay_id),
        "slot_node_id": str(slot_node_id),
        "start_pose": live_pose,
        "bay_polygon": bay_polygon,
        "footprint": target_meta.get("footprint"),
        "obstacle_points": [list(point) for point in obstacles],
        "provenance": {
            "pose": "live measured ego state (current run)",
            "obstacles": "entry stage live obstacle evidence (current run)",
            "target": "current bound alignment target",
            "note": (
                "no historical episode pose or obstacle set is "
                "substituted for this live evidence"
            ),
        },
    }
    proposal_started = time.monotonic()
    proposal = build_entry_planning_proposal(
        task_id=task_id,
        scene_inputs=scene_inputs,
        experience_preference=preference,
        retrieved_episode_ids=retrieval_meta.get("relevant_episode_ids") or (),
        scene_scope="live_inputs",
        lateral_offsets=lateral_offsets,
        longitudinal_offsets=longitudinal_offsets,
        heading_offsets_deg=heading_offsets_deg,
        max_selector_invocations=int(max_selector_invocations),
        stop_after_feasible=int(stop_after_feasible),
        deadline_utc=deadline,
    )
    stage_timings["recovery_proposal"] = (
        time.monotonic() - proposal_started
    )
    proposal_dict = proposal.to_dict()
    ranking = (proposal_dict.get("experience") or {}).get(
        "ranking_explanation", {}
    )
    baseline_order = list(ranking.get("baseline_order") or ())
    augmented_order = list(ranking.get("augmented_order") or baseline_order)
    chain.append(
        {
            "step": "RECOVERY_PROPOSAL",
            "proposal_status": proposal.status,
            "recovery_scope": proposal.recovery_scope,
            "candidate_evidence_level": "PRE_SCREEN",
            "experience_preference_generated": preference is not None,
            "candidate_order_changed": (
                preference is not None and baseline_order != augmented_order
            ),
        }
    )

    feasible = [
        item for item in proposal.candidates if item["execution_ready"]
    ]
    handoff: dict[str, Any] = {
        "candidate_evidence_level": "PRE_SCREEN",
        "production_validation": (
            "deferred to the existing production Restaging/Entry search "
            "(live evidence, unchanged gates, Kernel authorization)"
        ),
        "conversion": (
            "caller converts each world pose with "
            "world_pose_to_restaging_offsets against the SAME alignment "
            "reference the restaging search uses"
        ),
        "candidates": [],
    }
    if feasible:
        handoff["candidates"] = [
            {
                "candidate_id": item["candidate_id"],
                "world_pose": list(item["pose"]),
                "evidence_level": "PRE_SCREEN",
            }
            for item in feasible
        ]
        chain.append(
            {
                "step": "RESTAGING_CANDIDATE_HANDOFF",
                "candidate_count": len(feasible),
                "candidate_ids": [item["candidate_id"] for item in feasible],
                "world_poses": [item["pose"] for item in feasible],
                "candidate_evidence_level": "PRE_SCREEN",
                "production_validation": (
                    "deferred_to_production_restaging_search"
                ),
            }
        )
        chain.append(
            {
                "step": "PRE_SCREEN_ENTRY_SELECTOR",
                "registry": PRE_SCREEN_CONFIGURATION["selector_registry"],
                "configuration": dict(PRE_SCREEN_CONFIGURATION),
                "selector_key": [str(bay_id), str(slot_node_id)],
                "invocation_count": len(
                    proposal_dict.get("selector_invocations") or []
                ),
                "pre_screen_pass_count": proposal.candidate_lifecycle[
                    "hard_constraint_passed"
                ],
                "note": (
                    "bounded pre-screen audit; NOT the production "
                    "execution verdict — production feasibility is "
                    "decided by the live Restaging/Entry search"
                ),
            }
        )

    verdict: str
    planning_feasible = False
    if proposal.status == PROPOSAL_FEASIBLE:
        verdict = _WP2_RECOVERY_VERDICT_READY
        planning_feasible = True
        reasons = [
            f"{len(feasible)} pre-screened candidate pose(s) handed to "
            "the production restaging search; production feasibility, "
            "execution and authorization remain with the existing "
            "Restaging lifecycle and Kernel path"
        ]
    elif proposal.status == PROPOSAL_EVIDENCE_INSUFFICIENT:
        verdict = _WP2_RECOVERY_VERDICT_DEFERRED_REOBSERVE
        reasons = ["proposal scene inputs incomplete: re-observe first"]
    else:
        verdict = _WP2_RECOVERY_VERDICT_NO_FEASIBLE
        reasons = [
            "no pre-screen-feasible candidate under the unchanged "
            "production constraints; per-candidate rejection reasons "
            "preserved"
        ]
    return _record(
        verdict,
        proposal=proposal_dict,
        retrieval=retrieval_meta,
        applicability=applicability_summaries,
        preference=preference_meta,
        handoff=handoff,
        reasons=reasons,
        planning_feasible=planning_feasible,
    )
