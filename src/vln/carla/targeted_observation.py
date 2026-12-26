"""Directed active observation of one unresolved OCCUPIED claim.

CAP-15-05-06-01B left ``normal_03_v1`` as an unresolved OCCUPIED signal: the
neighbouring bay11 vehicle occluded 33.75% of the bay03 occupancy-critical
region from that camera, so the model's OCCUPIED answer could not be accepted
or converted to VACANT. The generic active-observation sweep added views that
happened to be clear, but nothing tied a new view to that specific claim.

This module plans a *directed* observation instead:

* the claim's own camera pose, critical region, measured occlusion ratios and
  measured occluder cuboids are the planning inputs;
* candidate camera positions are placed on the side of the region that the
  occluder geometry leaves open, and their yaw/pitch are aimed from the
  composed camera position at the region, not taken from a fixed angle table;
* every candidate is projected and line-of-sight tested with the existing
  production helpers; a candidate is eligible only when the whole target
  volume is in frame and the production critical-occlusion limit is met;
* the acquired frame carries a link naming the claim, the plan, the planned
  pose and the measured evaluation, so the fusion layer can decide whether the
  claim was really re-observed without moving any threshold.

Nothing here captures an image, spawns a sensor, moves the ego vehicle or
opens an Agent-Kernel Session; acquisition stays in the existing binding path.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.nav.binding_recovery import (
    CRITICAL_OCCLUSION_EXCLUDE_RATIO,
    REASON_UNRESOLVED_OCCUPIED,
    TARGETED_LINK_SCHEMA,
    TARGETED_OBSERVATION_KIND,
)

from .active_observation import ObservationRegion, REGION_ID, region_from_bay
from .occlusion_geometry import OccluderBox
from .parking_entities import (
    BayEntity,
    CameraPose,
    EgoPose2D,
    project_bay_volume,
    project_point,
)
from .target_view_selection import (
    CANDIDATE_INDEPENDENCE_MARGIN_M,
    CameraCandidate,
    ViewEvaluation,
    evaluate_candidate,
    poses_are_independent,
)

__all__ = [
    "MAX_TARGETED_VIEWS",
    "ClaimedOccluder",
    "TargetedObservationPlan",
    "TargetedObservationRequest",
    "TargetedViewEvaluation",
    "UnresolvedOccupiedClaim",
    "build_targeted_observation_link",
    "build_targeted_observation_request",
    "build_targeted_observation_requests",
    "plan_targeted_observation",
]

MAX_TARGETED_VIEWS = 3
TARGETED_SCHEMA = "vln.carla.targeted_observation.v1"
TARGETED_PLAN_SCHEMA = "vln.carla.targeted_observation.plan.v1"

#: Camera offsets stay a local transform of the stationary ego: acquisition
#: spawns an attached sensor and never moves the vehicle.
MAX_CAMERA_REACH_M = 8.5
#: Camera height above the target floor. These are physical heights, not view
#: angles; the pitch below is computed from the resulting geometry.
CAMERA_HEIGHTS_ABOVE_FLOOR_M = (1.2, 2.0, 2.8)
MID_VOLUME_HEIGHT_M = 1.1
TARGET_VOLUME_HEIGHT_M = 2.2
TARGETED_FOVS = (120.0, 110.0)
_BEARING_STEP_DEG = 10.0
_AVOIDANCE_MARGIN_DEG = 8.0
_MIN_PITCH_DEG = -50.0
_MAX_PITCH_DEG = -4.0
_OCCLUDER_CLEARANCE_M = 0.25
_MAX_REJECTED_RECORDS = 80
#: Selection preference only: a pair far beyond the production independence
#: threshold is preferred over a pair that only clears it.
_STRONG_DISTANCE_M = 0.7
_STRONG_ANGLE_DEG = 12.0


def _poses_are_strongly_independent(first: CameraPose, second: CameraPose) -> bool:
    distance = math.sqrt(
        (first.x - second.x) ** 2
        + (first.y - second.y) ** 2
        + (first.z - second.z) ** 2
    )
    yaw_gap = abs(_wrap_degrees(first.yaw_deg - second.yaw_deg))
    pitch_gap = abs(first.pitch_deg - second.pitch_deg)
    return (
        distance >= _STRONG_DISTANCE_M
        or yaw_gap >= _STRONG_ANGLE_DEG
        or pitch_gap >= _STRONG_ANGLE_DEG
    )


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _digest(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, default=str).encode("utf-8")
    ).hexdigest()


def _pose_dict(pose: CameraPose) -> dict:
    return {
        "x": round(pose.x, 4),
        "y": round(pose.y, 4),
        "z": round(pose.z, 4),
        "yaw": round(pose.yaw_deg, 4),
        "pitch": round(pose.pitch_deg, 4),
        "roll": round(pose.roll_deg, 4),
    }


def _finite_pose(pose: Mapping[str, Any]) -> bool:
    return all(
        type(pose.get(key)) in (int, float)
        and math.isfinite(float(pose[key]))
        for key in ("x", "y", "z")
    )


@dataclass(frozen=True)
class ClaimedOccluder:
    """One measured occluder cuboid copied from the claim's LOS metrics."""

    actor_id: int
    role_name: str
    type_id: str
    center: tuple[float, float, float]
    half_extents: tuple[float, float, float]
    z_min: float
    z_max: float

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> Optional["ClaimedOccluder"]:
        try:
            actor_id = int(value["actor_id"])
            center = tuple(float(item) for item in value["center"])
            half = tuple(float(item) for item in value["half_extents"])
            z_min = float(value["z_min"])
            z_max = float(value["z_max"])
        except (KeyError, TypeError, ValueError):
            return None
        if len(center) != 3 or len(half) != 3:
            return None
        if not all(math.isfinite(item) for item in (*center, *half, z_min, z_max)):
            return None
        return cls(
            actor_id=actor_id,
            role_name=str(value.get("role_name") or ""),
            type_id=str(value.get("type_id") or ""),
            center=center,
            half_extents=half,
            z_min=z_min,
            z_max=z_max,
        )

    def to_dict(self) -> dict:
        return {
            "actor_id": self.actor_id,
            "role_name": self.role_name,
            "type_id": self.type_id,
            "center": [round(item, 4) for item in self.center],
            "half_extents": [round(item, 4) for item in self.half_extents],
            "z_min": round(self.z_min, 4),
            "z_max": round(self.z_max, 4),
        }


@dataclass(frozen=True)
class UnresolvedOccupiedClaim:
    evidence_id: str
    frame_id: int
    camera_pose: Mapping[str, Any]
    critical_occluded_ratio: float
    boundary_occluded_ratio: Optional[float]
    occluders: tuple[ClaimedOccluder, ...]

    def to_dict(self) -> dict:
        return {
            "evidence_id": self.evidence_id,
            "frame_id": self.frame_id,
            "camera_pose": dict(self.camera_pose),
            "critical_occluded_ratio": round(self.critical_occluded_ratio, 6),
            "boundary_occluded_ratio": self.boundary_occluded_ratio,
            "occluders": [item.to_dict() for item in self.occluders],
        }


@dataclass(frozen=True)
class TargetedObservationRequest:
    request_id: str
    target_bay_id: str
    target_slot_node_id: str
    region: ObservationRegion
    claim: UnresolvedOccupiedClaim
    required_critical_occluded_ratio_max: float
    max_views: int
    prior_frame_ids: tuple[int, ...]
    prior_camera_poses: tuple[Mapping[str, Any], ...]
    coverage_requirement: Mapping[str, Any]
    created_at_utc: str = field(default_factory=_utc_now)

    def to_dict(self) -> dict:
        return {
            "schema": TARGETED_SCHEMA,
            "request_id": self.request_id,
            "target_bay_id": self.target_bay_id,
            "target_slot_node_id": self.target_slot_node_id,
            "region": self.region.to_dict(),
            "claim": self.claim.to_dict(),
            "required_critical_occluded_ratio_max": (
                self.required_critical_occluded_ratio_max
            ),
            "max_views": self.max_views,
            "prior_frame_ids": list(self.prior_frame_ids),
            "prior_camera_poses": [
                dict(item) for item in self.prior_camera_poses
            ],
            "coverage_requirement": dict(self.coverage_requirement),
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


def _assessment_value(assessment: Any, key: str, default: Any = None) -> Any:
    if isinstance(assessment, Mapping):
        return assessment.get(key, default)
    return getattr(assessment, key, default)


def _claim_from_evidence(item: Any) -> Optional[UnresolvedOccupiedClaim]:
    occupancy = str(getattr(item, "occupancy", "")).upper()
    reasons = tuple(getattr(item, "exclusion_reasons", ()) or ())
    metrics = getattr(item, "occlusion_metrics", None)
    pose = getattr(item, "camera_pose", None)
    if (
        occupancy != "OCCUPIED"
        or REASON_UNRESOLVED_OCCUPIED not in reasons
        or not isinstance(metrics, Mapping)
        or metrics.get("verified") is not True
        or not isinstance(pose, Mapping)
        or not _finite_pose(pose)
    ):
        return None
    critical = metrics.get("critical_occluded_ratio")
    if (
        type(critical) not in (int, float)
        or not math.isfinite(float(critical))
        or float(critical) <= CRITICAL_OCCLUSION_EXCLUDE_RATIO
    ):
        return None
    occluders = tuple(
        occluder
        for occluder in (
            ClaimedOccluder.from_metadata(value)
            for value in (metrics.get("occluders") or ())
            if isinstance(value, Mapping)
        )
        if occluder is not None
    )
    if not occluders:
        return None
    boundary = metrics.get("boundary_occluded_ratio")
    return UnresolvedOccupiedClaim(
        evidence_id=str(getattr(item, "evidence_id", "")),
        frame_id=int(getattr(item, "frame_id", -1)),
        camera_pose=dict(pose),
        critical_occluded_ratio=float(critical),
        boundary_occluded_ratio=(
            float(boundary)
            if type(boundary) in (int, float) and math.isfinite(float(boundary))
            else None
        ),
        occluders=occluders,
    )


def _all_prior_poses(
    evidence: Sequence[Any],
) -> tuple[Mapping[str, Any], ...]:
    poses: list[Mapping[str, Any]] = []
    for item in evidence:
        pose = getattr(item, "camera_pose", None)
        if isinstance(pose, Mapping) and _finite_pose(pose):
            poses.append(dict(pose))
    return tuple(poses)


def build_targeted_observation_request(
    assessment: Any,
    evidence: Sequence[Any],
    *,
    entity: BayEntity,
    floor_z_m: float,
    claim_evidence_id: Optional[str] = None,
    max_views: int = MAX_TARGETED_VIEWS,
) -> Optional[TargetedObservationRequest]:
    """Build a directed request for one occlusion-attributed OCCUPIED claim.

    Claims excluded for identity or image-quality reasons are deliberately not
    eligible: their blocking cause is not an occluded line of sight, so a new
    view cannot explain them.
    """

    unresolved_ids = tuple(
        str(value)
        for value in (_assessment_value(assessment, "unresolved_occupied_ids") or ())
    )
    if not unresolved_ids:
        return None
    by_id = {
        str(getattr(item, "evidence_id", "")): item for item in evidence
    }
    ordered_ids = list(unresolved_ids)
    if claim_evidence_id is not None:
        if claim_evidence_id not in ordered_ids:
            return None
        ordered_ids = [claim_evidence_id]
    if not ordered_ids:
        return None
    claim = None
    for evidence_id in ordered_ids:
        item = by_id.get(evidence_id)
        if item is None:
            continue
        claim = _claim_from_evidence(item)
        if claim is not None:
            break
    if claim is None:
        return None

    required = float(CRITICAL_OCCLUSION_EXCLUDE_RATIO)
    coverage = {
        "region_id": REGION_ID,
        "max_critical_occluded_ratio": required,
        "required_observability": "OBSERVABLE",
        "target_volume_fully_in_frame": True,
        "targeted_at_claim": claim.evidence_id,
        "must_be_new_frame": True,
        "must_be_independent_of_claim_view": True,
        "may_not_delete_claim": True,
        "may_not_change_thresholds": True,
    }
    request_id = "targeted-" + _digest(
        {
            "claim": claim.evidence_id,
            "claim_frame": claim.frame_id,
            "target": [entity.bay_id, entity.slot_node_id],
            "prior_frames": [
                int(getattr(item, "frame_id", -1)) for item in evidence
            ],
        }
    )[:16]
    bounded_views = min(max(1, int(max_views)), MAX_TARGETED_VIEWS)
    return TargetedObservationRequest(
        request_id=request_id,
        target_bay_id=entity.bay_id,
        target_slot_node_id=entity.slot_node_id,
        region=region_from_bay(entity, floor_z_m=float(floor_z_m)),
        claim=claim,
        required_critical_occluded_ratio_max=required,
        max_views=bounded_views,
        prior_frame_ids=tuple(
            sorted(
                int(getattr(item, "frame_id", -1))
                for item in evidence
                if type(getattr(item, "frame_id", None)) is int
            )
        ),
        prior_camera_poses=_all_prior_poses(evidence),
        coverage_requirement=coverage,
    )


def build_targeted_observation_requests(
    assessment: Any,
    evidence: Sequence[Any],
    *,
    entity: BayEntity,
    floor_z_m: float,
    max_views: int = MAX_TARGETED_VIEWS,
) -> tuple[TargetedObservationRequest, ...]:
    """One request per occlusion-attributed OCCUPIED claim, newest first."""

    requests: list[TargetedObservationRequest] = []
    for evidence_id in _assessment_value(assessment, "unresolved_occupied_ids") or ():
        request = build_targeted_observation_request(
            assessment,
            evidence,
            entity=entity,
            floor_z_m=floor_z_m,
            claim_evidence_id=str(evidence_id),
            max_views=max_views,
        )
        if request is not None:
            requests.append(request)
    return tuple(requests)


@dataclass(frozen=True)
class TargetedViewEvaluation:
    evaluation: ViewEvaluation
    occluder_projected_overlap: float
    occluder_actor_ids: tuple[int, ...]
    target_volume_in_frame: bool
    volume_bbox: Optional[tuple[float, float, float, float]]
    center_penalty: float
    standoff_m: float
    claim_distance_m: float
    claim_yaw_gap_deg: float
    claim_pitch_gap_deg: float
    reasons: tuple[str, ...]

    @property
    def eligible(self) -> bool:
        return not self.reasons

    @property
    def candidate(self) -> CameraCandidate:
        return self.evaluation.candidate

    @property
    def camera_pose(self) -> CameraPose:
        return self.evaluation.camera_pose

    @property
    def score(self) -> float:
        return self.evaluation.score

    def to_metadata(self) -> dict:
        return {
            "candidate": self.candidate.to_metadata(),
            "camera_pose": _pose_dict(self.camera_pose),
            "critical_occluded_ratio": self.evaluation.critical_occluded_ratio,
            "boundary_occluded_ratio": self.evaluation.boundary_occluded_ratio,
            "surface_occluded_ratio": self.evaluation.surface_occluded_ratio,
            "upper_occluded_ratio": self.evaluation.upper_occluded_ratio,
            "target_in_frame": bool(self.evaluation.projected.all_in_frame),
            "in_frame_ratio": self.evaluation.projected.in_frame_ratio,
            "visible_corners": self.evaluation.projected.visible_corners,
            "target_volume_in_frame": self.target_volume_in_frame,
            "volume_bbox": (
                None
                if self.volume_bbox is None
                else [round(value, 2) for value in self.volume_bbox]
            ),
            "occluder_projected_overlap": round(
                self.occluder_projected_overlap, 6
            ),
            "occluder_actor_ids": list(self.occluder_actor_ids),
            "standoff_m": round(self.standoff_m, 4),
            "claim_camera_distance_m": round(self.claim_distance_m, 4),
            "claim_yaw_gap_deg": round(self.claim_yaw_gap_deg, 4),
            "claim_pitch_gap_deg": round(self.claim_pitch_gap_deg, 4),
            "score": round(self.score, 6),
            "eligible": self.eligible,
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class TargetedObservationPlan:
    request: TargetedObservationRequest
    selected_views: tuple[TargetedViewEvaluation, ...]
    evaluated_candidates: tuple[TargetedViewEvaluation, ...]
    planning: Mapping[str, Any]

    @property
    def ready(self) -> bool:
        return bool(self.selected_views)

    @property
    def plan_id(self) -> str:
        return str(self.planning.get("plan_id") or "")

    def to_dict(self) -> dict:
        rejected = [
            item.to_metadata()
            for item in self.evaluated_candidates
            if not item.eligible
        ]
        return {
            "schema": TARGETED_PLAN_SCHEMA,
            "request": self.request.to_dict(),
            "planning": dict(self.planning),
            "selected_views": [
                item.to_metadata() for item in self.selected_views
            ],
            "evaluated_candidate_count": len(self.evaluated_candidates),
            "rejected_candidate_count": len(rejected),
            "rejected_candidates": rejected[:_MAX_REJECTED_RECORDS],
            "ready": self.ready,
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_dict(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination


def _point_inside_box(point: tuple[float, float, float], box: OccluderBox) -> bool:
    delta = (
        point[0] - box.center[0],
        point[1] - box.center[1],
        point[2] - box.center[2],
    )
    for axis, half in zip(box.axes, box.half_extents):
        projection = sum(a * b for a, b in zip(delta, axis))
        if abs(projection) > half + _OCCLUDER_CLEARANCE_M:
            return False
    return True


def _projected_bbox_overlap(
    pose: CameraPose,
    box: OccluderBox,
    target_bbox: tuple[float, float, float, float],
    *,
    fov_deg: float,
    width: int,
    height: int,
) -> float:
    points = [
        projected[:2]
        for projected in (
            project_point(pose, corner, fov_deg=fov_deg, width=width, height=height)
            for corner in box.corners
        )
        if projected is not None
    ]
    if not points or not all(math.isfinite(value) for value in target_bbox):
        return 0.0
    us = [item[0] for item in points]
    vs = [item[1] for item in points]
    target_width = target_bbox[2] - target_bbox[0]
    target_height = target_bbox[3] - target_bbox[1]
    if target_width <= 0.0 or target_height <= 0.0:
        return 0.0
    overlap_width = min(target_bbox[2], max(us)) - max(target_bbox[0], min(us))
    overlap_height = min(target_bbox[3], max(vs)) - max(target_bbox[1], min(vs))
    if overlap_width <= 0.0 or overlap_height <= 0.0:
        return 0.0
    return (overlap_width * overlap_height) / (target_width * target_height)


def _avoidance_intervals(
    region_center: tuple[float, float],
    claim: UnresolvedOccupiedClaim,
) -> list[tuple[float, float]]:
    """Angular sectors (camera bearing from the region) hidden by occluders."""

    intervals: list[tuple[float, float]] = []
    for occluder in claim.occluders:
        dx = occluder.center[0] - region_center[0]
        dy = occluder.center[1] - region_center[1]
        distance = math.hypot(dx, dy)
        if distance <= 1e-6:
            intervals.append((0.0, 180.0))
            intervals.append((180.0, 360.0))
            continue
        bearing = math.degrees(math.atan2(dy, dx)) % 360.0
        radius = math.hypot(occluder.half_extents[0], occluder.half_extents[1])
        half_angle = math.degrees(math.atan2(radius, distance))
        half_angle = min(half_angle + _AVOIDANCE_MARGIN_DEG, 85.0)
        intervals.append(
            ((bearing - half_angle) % 360.0, (bearing + half_angle) % 360.0)
        )
    return intervals


def _bearing_in_intervals(
    bearing: float, intervals: Sequence[tuple[float, float]]
) -> bool:
    for start, end in intervals:
        if start <= end:
            if start <= bearing <= end:
                return True
        elif bearing >= start or bearing <= end:
            return True
    return False


def _wrap_degrees(value: float) -> float:
    return (value + 180.0) % 360.0 - 180.0


def plan_targeted_observation(
    request: TargetedObservationRequest,
    *,
    ego: EgoPose2D,
    entity: BayEntity,
    ego_z: float,
    floor_z: float,
    width: int,
    height: int,
    occluders: Sequence[OccluderBox] = (),
    max_views: int = MAX_TARGETED_VIEWS,
    edge_margin_px: float = 2.0,
) -> TargetedObservationPlan:
    """Geometry- and line-of-sight-driven directed view selection."""

    if request.target_bay_id != entity.bay_id:
        raise ValueError("request bay does not match the entity")
    bounded_views = min(max(1, int(max_views)), MAX_TARGETED_VIEWS)
    claim_actor_ids = tuple(
        sorted({item.actor_id for item in request.claim.occluders})
    )
    live_by_actor = {box.actor_id: box for box in occluders}
    missing = [actor_id for actor_id in claim_actor_ids if actor_id not in live_by_actor]
    planning: dict[str, Any] = {
        "claim_evidence_id": request.claim.evidence_id,
        "claim_frame_id": request.claim.frame_id,
        "claim_critical_occluded_ratio": round(
            request.claim.critical_occluded_ratio, 6
        ),
        "occluder_actor_ids": list(claim_actor_ids),
        "live_occluder_actor_ids": [
            actor_id for actor_id in claim_actor_ids if actor_id in live_by_actor
        ],
        "candidate_count": 0,
        "eligible_count": 0,
        "rejected_reason_counts": {},
        "selected": [],
        "ready": False,
        "not_ready_reason": None,
        "ego_motion": {
            "policy": "CAMERA_ONLY_NO_VEHICLE_MOTION",
            "requires_ego_motion": False,
            "kernel_authorization_required": False,
            "unreachable_observation_positions": [],
        },
    }
    if missing:
        planning["not_ready_reason"] = "OCCLUDER_GEOMETRY_UNAVAILABLE"
        planning["missing_occluder_actor_ids"] = missing
        planning["plan_id"] = "targeted-plan-" + _digest(planning)[:16]
        return TargetedObservationPlan(
            request=request,
            selected_views=(),
            evaluated_candidates=(),
            planning=planning,
        )
    relevant_boxes = tuple(live_by_actor[actor_id] for actor_id in claim_actor_ids)

    center = entity.center
    half_span = max(
        math.hypot(x - center[0], y - center[1]) for x, y in entity.polygon
    )
    base_fov = TARGETED_FOVS[0]
    fit_distance = half_span / math.tan(
        math.radians(base_fov * 0.5 * 0.85)
    )
    standoffs = (
        round(fit_distance, 4),
        round(fit_distance * 1.3, 4),
        round(fit_distance * 1.6, 4),
    )
    intervals = _avoidance_intervals(center, request.claim)
    bearings = sorted(
        {round(value * _BEARING_STEP_DEG, 4) for value in range(36)}
    )
    for start, end in intervals:
        bearings.extend((start, end))
    bearings = sorted({round(value % 360.0, 4) for value in bearings})
    planning["avoidance"] = {
        "region_center": [round(center[0], 4), round(center[1], 4)],
        "forbidden_bearing_intervals_deg": [
            [round(start, 4), round(end, 4)] for start, end in intervals
        ],
        "step_deg": _BEARING_STEP_DEG,
        "margin_deg": _AVOIDANCE_MARGIN_DEG,
        "basis": "measured occluder centre and horizontal radius",
    }
    planning["standoffs_m"] = list(standoffs)
    planning["camera_heights_above_floor_m"] = list(
        CAMERA_HEIGHTS_ABOVE_FLOOR_M
    )

    prior_poses = [
        pose
        for pose in (
            _camera_pose_from_mapping(value)
            for value in request.prior_camera_poses
        )
        if pose is not None
    ]
    claim_pose = _camera_pose_from_mapping(request.claim.camera_pose)
    if claim_pose is None:
        planning["not_ready_reason"] = "CLAIM_CAMERA_POSE_INVALID"
        planning["plan_id"] = "targeted-plan-" + _digest(planning)[:16]
        return TargetedObservationPlan(
            request=request,
            selected_views=(),
            evaluated_candidates=(),
            planning=planning,
        )

    ego_yaw = math.radians(ego.yaw_deg)
    forward = (math.cos(ego_yaw), math.sin(ego_yaw))
    right = (-math.sin(ego_yaw), math.cos(ego_yaw))
    evaluations: list[TargetedViewEvaluation] = []
    for standoff in standoffs:
        for bearing in bearings:
            if _bearing_in_intervals(bearing, intervals):
                continue
            radians = math.radians(bearing)
            position_x = center[0] + standoff * math.cos(radians)
            position_y = center[1] + standoff * math.sin(radians)
            dx = position_x - ego.x
            dy = position_y - ego.y
            offset_forward = dx * forward[0] + dy * forward[1]
            offset_right = dx * right[0] + dy * right[1]
            if math.hypot(offset_forward, offset_right) > MAX_CAMERA_REACH_M:
                planning["ego_motion"][
                    "unreachable_observation_positions"
                ].append(
                    {
                        "world_position": [
                            round(position_x, 3),
                            round(position_y, 3),
                            round(floor_z + MID_VOLUME_HEIGHT_M, 3),
                        ],
                        "bearing_deg": round(bearing, 3),
                        "standoff_m": round(standoff, 3),
                        "attached_camera_offset_m": round(
                            math.hypot(offset_forward, offset_right), 3
                        ),
                        "reason": "OUTSIDE_ATTACHED_CAMERA_REACH",
                    }
                )
                continue
            camera_z_world = floor_z + MID_VOLUME_HEIGHT_M
            for camera_height in CAMERA_HEIGHTS_ABOVE_FLOOR_M:
                position_z = floor_z + camera_height
                if any(
                    _point_inside_box(
                        (position_x, position_y, position_z), box
                    )
                    for box in relevant_boxes
                ):
                    continue
                horizontal = math.hypot(
                    center[0] - position_x, center[1] - position_y
                )
                pitch = math.degrees(
                    math.atan2(camera_z_world - position_z, horizontal)
                )
                if not _MIN_PITCH_DEG <= pitch <= _MAX_PITCH_DEG:
                    continue
                yaw_relative = _wrap_degrees(
                    math.degrees(
                        math.atan2(
                            center[1] - position_y,
                            center[0] - position_x,
                        )
                    )
                    - ego.yaw_deg
                )
                offset_z = position_z - ego_z
                if offset_z < 0.4 or offset_z > 4.5:
                    continue
                for fov in TARGETED_FOVS:
                    candidate = CameraCandidate(
                        name=(
                            f"targeted_s{standoff:.2f}_b{bearing:.1f}_"
                            f"h{camera_height:.1f}_f{fov:.0f}"
                        ),
                        offset=(
                            round(offset_forward, 4),
                            round(offset_right, 4),
                            round(offset_z, 4),
                        ),
                        pitch=round(pitch, 4),
                        yaw=round(yaw_relative, 4),
                        fov=float(fov),
                    )
                    evaluations.append(
                        _evaluate_targeted_candidate(
                            candidate,
                            ego=ego,
                            entity=entity,
                            ego_z=ego_z,
                            floor_z=floor_z,
                            width=width,
                            height=height,
                            occluders=tuple(live_by_actor.values()),
                            relevant_boxes=relevant_boxes,
                            claim_pose=claim_pose,
                            prior_poses=prior_poses,
                            critical_limit=(
                                request.required_critical_occluded_ratio_max
                            ),
                            edge_margin_px=edge_margin_px,
                            standoff=standoff,
                        )
                    )

    eligible = [item for item in evaluations if item.eligible]
    ordered = sorted(
        eligible,
        key=lambda item: (
            item.occluder_projected_overlap > 0.0,
            round(item.evaluation.critical_occluded_ratio, 6),
            -round(item.evaluation.projected.in_frame_ratio, 6),
            item.center_penalty,
            item.standoff_m,
        ),
    )
    selected: list[TargetedViewEvaluation] = []
    prior = [claim_pose, *prior_poses]
    while len(selected) < bounded_views:
        acceptable = [
            item
            for item in ordered
            if item not in selected
            and all(
                poses_are_independent(
                    item.camera_pose,
                    pose,
                    distance_margin_m=CANDIDATE_INDEPENDENCE_MARGIN_M,
                )
                for pose in prior
            )
        ]
        if not acceptable:
            break
        robust = [
            item
            for item in acceptable
            if all(_poses_are_strongly_independent(item.camera_pose, pose) for pose in prior)
        ]
        chosen = (robust or acceptable)[0]
        selected.append(chosen)
        prior.append(chosen.camera_pose)

    reason_counts: dict[str, int] = {}
    for item in evaluations:
        for reason in item.reasons:
            reason_counts[reason] = reason_counts.get(reason, 0) + 1
    planning.update(
        {
            "candidate_count": len(evaluations),
            "eligible_count": len(eligible),
            "rejected_reason_counts": reason_counts,
            "selected": [item.candidate.name for item in selected],
            "ready": bool(selected),
            "not_ready_reason": None if selected else "NO_ELIGIBLE_VIEW",
        }
    )
    unreachable = planning["ego_motion"]["unreachable_observation_positions"]
    if not selected and unreachable:
        planning["ego_motion"].update(
            {
                "requires_ego_motion": True,
                "kernel_authorization_required": True,
                "note": (
                    "no eligible attached-camera view exists; the recorded "
                    "positions need a separately authorized Kernel motion, "
                    "which this implementation does not perform"
                ),
            }
        )
    planning["plan_id"] = "targeted-plan-" + _digest(
        {
            "request_id": request.request_id,
            "selected": [item.to_metadata() for item in selected],
            "occluders": list(claim_actor_ids),
        }
    )[:16]
    return TargetedObservationPlan(
        request=request,
        selected_views=tuple(selected),
        evaluated_candidates=tuple(evaluations),
        planning=planning,
    )


def _camera_pose_from_mapping(value: Mapping[str, Any]) -> Optional[CameraPose]:
    try:
        return CameraPose(
            float(value["x"]),
            float(value["y"]),
            float(value["z"]),
            float(value.get("yaw", value.get("yaw_deg", 0.0))),
            float(value.get("pitch", value.get("pitch_deg", 0.0))),
            0.0,
        )
    except (KeyError, TypeError, ValueError):
        return None


def _evaluate_targeted_candidate(
    candidate: CameraCandidate,
    *,
    ego: EgoPose2D,
    entity: BayEntity,
    ego_z: float,
    floor_z: float,
    width: int,
    height: int,
    occluders: Sequence[OccluderBox],
    relevant_boxes: Sequence[OccluderBox],
    claim_pose: CameraPose,
    prior_poses: Sequence[CameraPose],
    critical_limit: float,
    edge_margin_px: float,
    standoff: float,
) -> TargetedViewEvaluation:
    evaluation = evaluate_candidate(
        candidate,
        ego=ego,
        entity=entity,
        ego_z=ego_z,
        floor_z=floor_z,
        width=width,
        height=height,
        occluders=occluders,
        edge_margin_px=edge_margin_px,
        critical_limit=critical_limit,
    )
    pose = evaluation.camera_pose
    volume = project_bay_volume(
        pose,
        entity,
        fov_deg=candidate.fov,
        width=width,
        height=height,
        floor_z=floor_z,
        height_m=TARGET_VOLUME_HEIGHT_M,
    )
    if volume is None:
        volume_in_frame = False
        volume_bbox = None
        center_penalty = 1.0
    else:
        in_frame = all(
            0.0 <= point[0] < width and 0.0 <= point[1] < height
            and point[2] > 0.0
            for point in volume
        )
        volume_in_frame = in_frame
        us = [point[0] for point in volume]
        vs = [point[1] for point in volume]
        volume_bbox = (min(us), min(vs), max(us), max(vs))
        center_u = (volume_bbox[0] + volume_bbox[2]) / 2.0
        center_v = (volume_bbox[1] + volume_bbox[3]) / 2.0
        center_penalty = abs(center_u - width / 2.0) / width + abs(
            center_v - height / 2.0
        ) / height

    if volume_bbox is None or not all(
        math.isfinite(value) for value in volume_bbox
    ):
        overlap = 0.0
    else:
        overlap = max(
            (
                _projected_bbox_overlap(
                    pose,
                    box,
                    volume_bbox,
                    fov_deg=candidate.fov,
                    width=width,
                    height=height,
                )
                for box in relevant_boxes
            ),
            default=0.0,
        )

    reasons = list(evaluation.reasons)
    if not volume_in_frame:
        reasons.append("target_volume_out_of_frame")
    if not poses_are_independent(pose, claim_pose):
        reasons.append("not_independent_of_claim_view")
    if any(not poses_are_independent(pose, prior) for prior in prior_poses):
        reasons.append("not_independent_of_prior_view")

    return TargetedViewEvaluation(
        evaluation=evaluation,
        occluder_projected_overlap=overlap,
        occluder_actor_ids=tuple(sorted({box.actor_id for box in relevant_boxes})),
        target_volume_in_frame=volume_in_frame,
        volume_bbox=volume_bbox,
        center_penalty=center_penalty,
        standoff_m=standoff,
        claim_distance_m=math.sqrt(
            (evaluation.camera_pose.x - claim_pose.x) ** 2
            + (evaluation.camera_pose.y - claim_pose.y) ** 2
            + (evaluation.camera_pose.z - claim_pose.z) ** 2
        ),
        claim_yaw_gap_deg=abs(
            _wrap_degrees(evaluation.camera_pose.yaw_deg - claim_pose.yaw_deg)
        ),
        claim_pitch_gap_deg=abs(
            evaluation.camera_pose.pitch_deg - claim_pose.pitch_deg
        ),
        reasons=tuple(dict.fromkeys(reasons)),
    )


def build_targeted_observation_link(
    request: TargetedObservationRequest,
    plan: TargetedObservationPlan,
    view: TargetedViewEvaluation,
    *,
    actual_frame_id: int,
    actual_camera_pose: Mapping[str, Any],
) -> dict:
    """Provenance that ties one acquired image to the claim it re-observes."""

    return {
        "schema": TARGETED_LINK_SCHEMA,
        "observation_kind": TARGETED_OBSERVATION_KIND,
        "request_id": request.request_id,
        "plan_id": plan.plan_id,
        "claim_evidence_id": request.claim.evidence_id,
        "claim_frame_id": request.claim.frame_id,
        "claim_critical_occluded_ratio": round(
            request.claim.critical_occluded_ratio, 6
        ),
        "target_bay_id": request.target_bay_id,
        "target_slot_node_id": request.target_slot_node_id,
        "region_id": request.region.region_id,
        "selected_view": view.candidate.name,
        "planned_camera_pose": _pose_dict(view.camera_pose),
        "actual_camera_pose": dict(actual_camera_pose),
        "actual_frame_id": int(actual_frame_id),
        "evaluated": {
            "critical_occluded_ratio": view.evaluation.critical_occluded_ratio,
            "boundary_occluded_ratio": view.evaluation.boundary_occluded_ratio,
            "occluder_projected_overlap": round(
                view.occluder_projected_overlap, 6
            ),
            "target_volume_in_frame": view.target_volume_in_frame,
            "target_in_frame": bool(view.evaluation.projected.all_in_frame),
            "in_frame_ratio": view.evaluation.projected.in_frame_ratio,
            "standoff_m": round(view.standoff_m, 4),
        },
        "occluder_actor_ids": list(view.occluder_actor_ids),
        "prior_frame_ids": list(request.prior_frame_ids),
        "created_at_utc": _utc_now(),
    }