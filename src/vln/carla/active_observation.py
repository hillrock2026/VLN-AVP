"""AB-03-03-05: conflict-driven active observation requests.

The active observation layer does not replace the binding/occupancy evidence
model. It reads the existing ``TargetOccupancyAssessment``, expresses which
occupancy-critical region is disputed, selects real camera poses with the
existing ``vln.carla.target_view_selection`` search, and records how new
evidence relates to the old evidence.

No model is called here and no camera is spawned; acquisition stays in the
existing binding path.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from .parking_entities import BayEntity, CameraPose, EgoPose2D
from .target_view_selection import (
    CameraCandidate,
    ViewEvaluation,
    select_verification_views_from_ego,
)

__all__ = [
    "ActiveObservationPlan",
    "ObservationRegion",
    "ReobserveRequest",
    "build_conflict_reobserve_request",
    "frames_are_independent",
    "plan_active_observation",
    "region_from_bay",
]

#: The VACANT rule already excludes any view whose measured occupancy-critical
#: occlusion reaches this ratio; an active view must beat it, not relax it.
REQUIRED_CRITICAL_OCCLUSION_MAX = 0.10
VOLUME_HEIGHT_M = 2.2
REGION_ID = "occupancy_critical"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _digest(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, default=str).encode("utf-8")
    ).hexdigest()


@dataclass(frozen=True)
class ObservationRegion:
    """The spatial region an active observation must cover."""

    region_id: str
    bay_id: str
    slot_node_id: str
    polygon: tuple[tuple[float, float], ...]
    center: tuple[float, float]
    floor_z_m: float
    volume_height_m: float = VOLUME_HEIGHT_M
    required_critical_occluded_ratio_max: float = REQUIRED_CRITICAL_OCCLUSION_MAX
    required_visible_observability: str = "OBSERVABLE"
    description: str = ""

    def to_dict(self) -> dict:
        return {
            "region_id": self.region_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "polygon": [list(point) for point in self.polygon],
            "center": list(self.center),
            "floor_z_m": self.floor_z_m,
            "volume_height_m": self.volume_height_m,
            "required_critical_occluded_ratio_max": (
                self.required_critical_occluded_ratio_max
            ),
            "required_visible_observability": self.required_visible_observability,
            "description": self.description,
        }


def region_from_bay(
    entity: BayEntity,
    *,
    floor_z_m: float,
    region_id: str = REGION_ID,
) -> ObservationRegion:
    return ObservationRegion(
        region_id=region_id,
        bay_id=entity.bay_id,
        slot_node_id=entity.slot_node_id,
        polygon=tuple((float(x), float(y)) for x, y in entity.polygon),
        center=(float(entity.center[0]), float(entity.center[1])),
        floor_z_m=float(floor_z_m),
        description=(
            "occupancy-critical 3D volume above the target bay floor; the "
            "region the VACANT rule requires to be visible and unoccluded"
        ),
    )


@dataclass(frozen=True)
class ReobserveRequest:
    """A structured request for new evidence about one disputed region."""

    request_id: str
    reason_codes: tuple[str, ...]
    target_bay_id: str
    target_slot_node_id: str
    region: ObservationRegion
    conflict_evidence_ids: tuple[str, ...]
    evidence_states: Mapping[str, str]
    evidence_details: Mapping[str, Mapping[str, Any]]
    source_camera_poses: tuple[Mapping[str, Any], ...]
    occluders: tuple[Mapping[str, Any], ...]
    unresolved_questions: tuple[str, ...]
    required_observation_coverage: Mapping[str, Any]
    prior_frame_ids: tuple[int, ...]
    prior_evidence_ids: tuple[str, ...]
    created_at_utc: str = field(default_factory=_utc_now)

    def to_dict(self) -> dict:
        return {
            "schema": "vln.carla.active_observation.reobserve_request.v1",
            "request_id": self.request_id,
            "reason_codes": list(self.reason_codes),
            "target_bay_id": self.target_bay_id,
            "target_slot_node_id": self.target_slot_node_id,
            "region": self.region.to_dict(),
            "conflict_evidence_ids": list(self.conflict_evidence_ids),
            "evidence_states": dict(self.evidence_states),
            "evidence_details": {
                key: dict(value)
                for key, value in self.evidence_details.items()
            },
            "source_camera_poses": [dict(item) for item in self.source_camera_poses],
            "occluders": [dict(item) for item in self.occluders],
            "unresolved_questions": list(self.unresolved_questions),
            "required_observation_coverage": dict(
                self.required_observation_coverage
            ),
            "prior_frame_ids": list(self.prior_frame_ids),
            "prior_evidence_ids": list(self.prior_evidence_ids),
            "created_at_utc": self.created_at_utc,
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_dict(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination


def _camera_pose_metadata(value: Any) -> Mapping[str, Any]:
    if isinstance(value, Mapping):
        return {
            key: value.get(key)
            for key in ("x", "y", "z", "yaw", "pitch", "roll")
            if key in value
        }
    return {
        key: getattr(value, key)
        for key in ("x", "y", "z", "yaw_deg", "pitch_deg", "roll_deg")
        if hasattr(value, key)
    }


def build_conflict_reobserve_request(
    assessment: Mapping[str, Any],
    evidence: Sequence[Any],
    *,
    entity: BayEntity,
    floor_z_m: float,
    min_new_views: int = 2,
) -> Optional[ReobserveRequest]:
    """Build a request from a non-VACANT/UNKNOWN occupancy assessment.

    The request is evidence-referencing, not evidence-replacing: it names the
    accepted/conflicting records and the region they disagree about.
    """

    occupancy = str(assessment.get("occupancy") or "UNKNOWN")
    decision_code = str(assessment.get("decision_code") or "")
    vacant_ids = tuple(assessment.get("vacant_evidence_ids") or ())
    occupied_ids = tuple(assessment.get("occupied_evidence_ids") or ())
    unknown_ids = tuple(assessment.get("unknown_evidence_ids") or ())
    conflict_ids = tuple(
        dict.fromkeys((*vacant_ids, *occupied_ids, *unknown_ids))
    )
    reason_codes: list[str] = []
    if occupied_ids and vacant_ids:
        reason_codes.append("OCCUPANCY_CONFLICT")
    elif occupied_ids:
        reason_codes.append("OCCUPIED_EVIDENCE")
    elif unknown_ids:
        reason_codes.append("OCCUPANCY_UNKNOWN")
    elif occupancy != "VACANT":
        reason_codes.append(f"OCCUPANCY_{occupancy}")
    else:
        return None
    if decision_code:
        reason_codes.append(decision_code)

    by_id = {
        str(item.evidence_id): item
        for item in evidence
        if getattr(item, "evidence_id", "")
    }
    disputed = [by_id[item] for item in conflict_ids if item in by_id]
    states = {
        str(item.evidence_id): str(item.occupancy).upper()
        for item in disputed
    }
    details = {
        str(item.evidence_id): {
            "occupancy": str(item.occupancy).upper(),
            "target_visibility": str(item.target_visibility),
            "occupancy_observability": str(item.occupancy_observability),
            "acceptance_status": str(item.acceptance_status),
            "exclusion_reasons": list(item.exclusion_reasons),
            "critical_occluded_ratio": (
                (item.occlusion_metrics or {}).get("critical_occluded_ratio")
            ),
            "frame_id": int(item.frame_id),
            "camera_pose": _camera_pose_metadata(item.camera_pose),
        }
        for item in disputed
    }
    camera_poses = tuple(
        _camera_pose_metadata(item.camera_pose) for item in disputed
    )
    occluders: list[dict] = []
    for item in disputed:
        metrics = item.occlusion_metrics or {}
        for occluder in metrics.get("occluders") or ():
            entry = dict(occluder)
            entry["evidence_id"] = item.evidence_id
            occluders.append(entry)
    unresolved = [
        "is the occupancy-critical region inside the target bay clear?",
        "is the OCCUPIED verdict attributable to a known occluder outside "
        "the target bay rather than to an object inside it?",
        "does the disputed view actually cover the occupancy-critical region "
        "with an unoccluded line of sight?",
    ]
    coverage = {
        "region_id": REGION_ID,
        "max_critical_occluded_ratio": REQUIRED_CRITICAL_OCCLUSION_MAX,
        "required_observability": "OBSERVABLE",
        "target_fully_in_frame": True,
        "min_independent_new_views": int(min_new_views),
        "new_frame_must_differ_from_prior": True,
        "must_not_modify_existing_evidence": True,
        "may_not_use_majority_to_remove_conflict": True,
    }
    payload = {
        "target": [entity.bay_id, entity.slot_node_id],
        "reasons": reason_codes,
        "ids": list(conflict_ids),
    }
    return ReobserveRequest(
        request_id="reobserve-" + _digest(payload)[:16],
        reason_codes=tuple(dict.fromkeys(reason_codes)),
        target_bay_id=entity.bay_id,
        target_slot_node_id=entity.slot_node_id,
        region=region_from_bay(entity, floor_z_m=floor_z_m),
        conflict_evidence_ids=conflict_ids,
        evidence_states=states,
        evidence_details=details,
        source_camera_poses=camera_poses,
        occluders=tuple(occluders),
        unresolved_questions=tuple(unresolved),
        required_observation_coverage=coverage,
        prior_frame_ids=tuple(
            sorted(
                int(item.frame_id)
                for item in evidence
                if getattr(item, "frame_id", None) is not None
            )
        ),
        prior_evidence_ids=tuple(
            sorted(str(item.evidence_id) for item in evidence)
        ),
    )


@dataclass(frozen=True)
class ActiveObservationPlan:
    request: ReobserveRequest
    selected_views: tuple[ViewEvaluation, ...]
    evaluated_candidates: tuple[ViewEvaluation, ...]
    coverage_escalation: Mapping[str, Any]

    @property
    def ready(self) -> bool:
        return bool(self.selected_views)

    def to_dict(self) -> dict:
        rejected = [
            item.to_metadata()
            for item in self.evaluated_candidates
            if not item.eligible
        ]
        return {
            "schema": "vln.carla.active_observation.plan.v1",
            "request": self.request.to_dict(),
            "selected_views": [
                item.to_metadata() for item in self.selected_views
            ],
            "evaluated_candidate_count": len(self.evaluated_candidates),
            "rejected_candidate_count": len(rejected),
            "rejected_candidates": rejected[:80],
            "coverage_escalation": dict(self.coverage_escalation),
            "ready": self.ready,
        }


def _prior_camera_pose(value: Mapping[str, Any]) -> Optional[CameraPose]:
    try:
        return CameraPose(
            float(value["x"]),
            float(value["y"]),
            float(value["z"]),
            float(value.get("yaw", 0.0)),
            float(value.get("pitch", 0.0)),
            float(value.get("roll", 0.0)),
        )
    except (KeyError, TypeError, ValueError):
        return None


def plan_active_observation(
    request: ReobserveRequest,
    *,
    ego: EgoPose2D,
    entity: BayEntity,
    ego_z: float,
    floor_z: float,
    width: int,
    height: int,
    occluders: Sequence[Any] = (),
    ego_pitch: float = 0.0,
    ego_roll: float = 0.0,
    max_views: int = 2,
) -> ActiveObservationPlan:
    """Select geometry-eligible new camera poses for the disputed region."""

    prior_poses = tuple(
        pose
        for pose in (
            _prior_camera_pose(item) for item in request.source_camera_poses
        )
        if pose is not None
    )
    selected, evaluations, coverage = select_verification_views_from_ego(
        ego=ego,
        entity=entity,
        ego_z=ego_z,
        floor_z=floor_z,
        width=width,
        height=height,
        occluders=occluders,
        ego_pitch=ego_pitch,
        ego_roll=ego_roll,
        prior_camera_poses=prior_poses,
        max_views=max_views,
        critical_limit=request.region.required_critical_occluded_ratio_max,
        allow_mouth_views=True,
    )
    # Only views that clear the same occlusion limit the VACANT rule uses may
    # be acquired; the selector already enforces it, this is defence in depth.
    eligible = tuple(
        item
        for item in selected
        if item.eligible
        and item.critical_occluded_ratio
        <= request.region.required_critical_occluded_ratio_max
    )
    return ActiveObservationPlan(
        request=request,
        selected_views=eligible,
        evaluated_candidates=tuple(evaluations),
        coverage_escalation=dict(coverage),
    )


def frames_are_independent(
    frame_id: int, prior_frame_ids: Sequence[int]
) -> tuple[bool, str]:
    """A new observation must be a genuinely new world frame."""

    if type(frame_id) is not int or frame_id < 0:
        return False, "INVALID_FRAME_ID"
    if any(int(item) == frame_id for item in prior_frame_ids):
        return False, "DUPLICATE_FRAME_ID"
    return True, "NEW_FRAME"