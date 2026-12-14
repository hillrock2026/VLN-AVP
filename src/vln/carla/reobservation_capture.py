"""CAP-17.02-03-02B: real, stationary CARLA re-observation capture.

This module is the CARLA half of the re-observation stage. It consumes a
validated :class:`~vln.skills.reobservation.ConsumedReobservationRequest`,
plans camera and/or occupancy observation from the *current* Ego pose, captures
new evidence with the existing production primitives, associates it to the
request, and returns a persisted :class:`ObservationResult`.

It deliberately does **not**:

* move the Ego vehicle, call ``apply_control`` or ``set_transform``;
* create a Kernel session, permit, HMAC or ``parking.move``;
* fuse evidence, verify a boundary, upgrade UNKNOWN, re-plan or re-validate;
* mark a re-observation request ``COMPLETED``.

Camera selection reuses ``vln.carla.target_view_selection``; occupancy capture
reuses ``vln.carla.live_planning.capture_live_occupancy``; frames come from
``sensor.camera.rgb`` and are written from the captured bytes only.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.skills.evidence_gap import GapType
from vln.skills.reobservation import (
    AssociationReport,
    AssociationStatus,
    ConsumedReobservationRequest,
    ObservationResult,
    ObservationStatus,
    associate_capture,
    build_observation_result,
)

from .live_planning import capture_live_occupancy
from .observation import CameraFrame, write_rgb_png
from .occlusion_geometry import OccluderBox
from .parking_entities import BayEntity, CameraPose, EgoPose2D
from .runtime_occupancy import ObservationView
from .scene_adaptive_planning import EgoObservation, OccupancyEvidence
from .scene_understanding import ImageEvidence
from .target_view_selection import (
    CameraCandidate,
    ViewEvaluation,
    camera_pose_from_ego,
    candidates_from_ego,
    coverage_candidates_from_ego,
    evaluate_candidate,
    select_recovery_views,
)

__all__ = [
    "OBSERVATION_PLAN_SCHEMA",
    "OBSERVATION_CAPTURE_SCHEMA",
    "ObservationPlanStatus",
    "ReobservationPlan",
    "TargetRegionError",
    "build_observation_candidates",
    "collect_occluders",
    "plan_reobservation",
    "execute_reobservation",
]

OBSERVATION_PLAN_SCHEMA = "vln.carla.reobservation.plan.v1"
OBSERVATION_CAPTURE_SCHEMA = "vln.carla.reobservation.capture.v1"

#: Same production limit the VACANT/occlusion paths use; never relaxed here.
CRITICAL_OCCLUSION_LIMIT = 0.10
MAX_REOBSERVATION_VIEWS = 2
DEFAULT_CAPTURE_WIDTH = 960
DEFAULT_CAPTURE_HEIGHT = 540
DEFAULT_CAMERA_WAIT_S = 30.0
MAX_IMAGE_SNAPSHOT_SKEW = 60
#: A freshly spawned, uncontrolled CARLA vehicle settles a few millimetres on
#: its suspension. This tolerance accepts that measured settle while still
#: rejecting any controlled/teleport displacement.
MAX_EGO_POSITION_DELTA_M = 0.02
MAX_EGO_VERTICAL_DELTA_M = 0.10
MAX_EGO_YAW_DELTA_DEG = 0.5


class ObservationPlanStatus:
    OBSERVATION_FEASIBLE = "OBSERVATION_FEASIBLE"
    PARTIAL_OBSERVATION_FEASIBLE = "PARTIAL_OBSERVATION_FEASIBLE"
    UNOBSERVABLE = "UNOBSERVABLE"
    REQUIRES_VIEWPOINT_CHANGE = "REQUIRES_VIEWPOINT_CHANGE"
    FAILED = "FAILED"


class TargetRegionError(ValueError):
    """The request region cannot be converted to measured camera geometry."""


def _utc_now() -> str:
    from datetime import datetime, timezone

    return datetime.now(timezone.utc).isoformat()


def _digest(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(
            value,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            default=str,
        ).encode("utf-8")
    ).hexdigest()


def _sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def _wrap_degrees(value: float) -> float:
    return (float(value) + 180.0) % 360.0 - 180.0


def _target_center(polygon: Sequence[Sequence[float]]) -> tuple[float, float]:
    if not polygon:
        raise TargetRegionError("target polygon is empty")
    return (
        sum(float(point[0]) for point in polygon) / len(polygon),
        sum(float(point[1]) for point in polygon) / len(polygon),
    )


def _polygon_from_region(
    region: Mapping[str, Any],
    *,
    bbox_expansion_m: float = 0.0,
) -> tuple[tuple[float, float], ...]:
    raw = region.get("polygon_m")
    if isinstance(raw, (list, tuple)) and len(raw) >= 3:
        points = []
        for index, point in enumerate(raw):
            if not isinstance(point, (list, tuple)) or len(point) != 2:
                raise TargetRegionError(f"polygon_m[{index}] is not an (x, y) pair")
            points.append(
                (_finite(point[0], f"polygon_m[{index}].x"),
                 _finite(point[1], f"polygon_m[{index}].y"))
            )
        return tuple(points)
    bbox = region.get("bbox_xy_m")
    if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
        x_min, x_max, y_min, y_max = (float(value) for value in bbox)
        margin = max(0.0, float(bbox_expansion_m))
        if x_max - x_min <= 1e-9:
            x_min -= margin
            x_max += margin
        if y_max - y_min <= 1e-9:
            y_min -= margin
            y_max += margin
        if x_max - x_min <= 1e-9 or y_max - y_min <= 1e-9:
            raise TargetRegionError(
                "request bbox is degenerate and no expansion was supplied"
            )
        return (
            (x_min, y_min),
            (x_max, y_min),
            (x_max, y_max),
            (x_min, y_max),
        )
    raise TargetRegionError(
        "request region has neither polygon_m nor a non-degenerate bbox_xy_m"
    )


def _region_bbox(region: Mapping[str, Any]) -> Optional[list[float]]:
    bbox = region.get("bbox_xy_m")
    if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
        values = [float(value) for value in bbox]
        return values
    polygon = region.get("polygon_m")
    if isinstance(polygon, (list, tuple)) and polygon:
        xs = [float(point[0]) for point in polygon]
        ys = [float(point[1]) for point in polygon]
        return [min(xs), max(xs), min(ys), max(ys)]
    return None


def _bbox_inside(
    inner: Sequence[float], outer: Sequence[float], *, tolerance: float = 1e-6
) -> bool:
    return (
        inner[0] >= outer[0] - tolerance
        and inner[1] <= outer[1] + tolerance
        and inner[2] >= outer[2] - tolerance
        and inner[3] <= outer[3] + tolerance
    )


def _polygon_bbox(polygon: Sequence[Sequence[float]]) -> list[float]:
    xs = [float(point[0]) for point in polygon]
    ys = [float(point[1]) for point in polygon]
    return [min(xs), max(xs), min(ys), max(ys)]


def build_observation_candidates(
    ego: EgoObservation,
    entity: BayEntity,
) -> tuple[CameraCandidate, ...]:
    """Production view candidates plus the standard front/high re-observation views."""

    ego2d = EgoPose2D(x=ego.x, y=ego.y, yaw_deg=ego.yaw_deg)
    bearing = _wrap_degrees(
        math.degrees(
            math.atan2(
                entity.center[1] - ego.y,
                entity.center[0] - ego.x,
            )
        )
        - ego.yaw_deg
    )
    explicit = (
        CameraCandidate(
            name="reobserve_front",
            offset=(1.0, 0.0, 1.5),
            pitch=-5.0,
            yaw=round(bearing, 6),
            fov=100.0,
        ),
        CameraCandidate(
            name="reobserve_high",
            offset=(0.0, 0.0, 2.5),
            pitch=-30.0,
            yaw=round(bearing, 6),
            fov=100.0,
        ),
        CameraCandidate(
            name="reobserve_side",
            offset=(0.0, -2.5, 1.8),
            pitch=-18.0,
            yaw=round(bearing, 6),
            fov=110.0,
        ),
    )
    combined: list[CameraCandidate] = []
    seen: set[str] = set()
    for candidate in (
        *explicit,
        *candidates_from_ego(ego2d, entity),
        *coverage_candidates_from_ego(ego2d, entity, include_mouth=True),
    ):
        if candidate.name in seen:
            continue
        seen.add(candidate.name)
        combined.append(candidate)
    return tuple(combined)


@dataclass(frozen=True)
class ReobservationPlan:
    plan_id: str
    request_id: str
    gap_ids: tuple[str, ...]
    request_type: str
    status: str
    reason_codes: tuple[str, ...]
    target_id: str
    candidate_id: str
    source_scene_revision: str
    source_frame: Optional[int]
    required_sensor_modalities: tuple[str, ...]
    missing_modalities: tuple[str, ...]
    selected_views: tuple[Mapping[str, Any], ...] = ()
    evaluated_candidate_count: int = 0
    rejected_reason_counts: Mapping[str, int] = field(default_factory=dict)
    occluder_actor_ids: tuple[int, ...] = ()
    occluder_unknown: bool = False
    target_region_polygon: tuple[tuple[float, float], ...] = ()
    occupancy_capture_bbox: Optional[tuple[float, float, float, float]] = None
    requires_vehicle_motion: bool = False
    requires_viewpoint_change: bool = False
    metadata: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "schema": OBSERVATION_PLAN_SCHEMA,
            "plan_id": self.plan_id,
            "request_id": self.request_id,
            "gap_ids": list(self.gap_ids),
            "request_type": self.request_type,
            "status": self.status,
            "reason_codes": list(self.reason_codes),
            "target_id": self.target_id,
            "candidate_id": self.candidate_id,
            "source_scene_revision": self.source_scene_revision,
            "source_frame": self.source_frame,
            "required_sensor_modalities": list(
                self.required_sensor_modalities
            ),
            "missing_modalities": list(self.missing_modalities),
            "selected_views": [dict(item) for item in self.selected_views],
            "evaluated_candidate_count": self.evaluated_candidate_count,
            "rejected_reason_counts": dict(
                sorted(self.rejected_reason_counts.items())
            ),
            "occluder_actor_ids": list(self.occluder_actor_ids),
            "occluder_unknown": self.occluder_unknown,
            "target_region_polygon": [
                [round(x, 6), round(y, 6)]
                for x, y in self.target_region_polygon
            ],
            "occupancy_capture_bbox": (
                None
                if self.occupancy_capture_bbox is None
                else [round(value, 6) for value in self.occupancy_capture_bbox]
            ),
            "requires_vehicle_motion": False,
            "requires_viewpoint_change": self.requires_viewpoint_change,
            "ego_motion_policy": "STATIONARY_OBSERVATION_ONLY",
            "metadata": dict(self.metadata),
        }


def _view_metadata(
    view: ViewEvaluation,
    *,
    partial: bool = False,
) -> dict:
    return {
        "name": view.candidate.name,
        "offset": [round(float(value), 6) for value in view.candidate.offset],
        "pitch": round(float(view.candidate.pitch), 6),
        "yaw": round(float(view.candidate.yaw), 6),
        "fov": round(float(view.candidate.fov), 6),
        "world_camera_pose": {
            "x": round(view.camera_pose.x, 6),
            "y": round(view.camera_pose.y, 6),
            "z": round(view.camera_pose.z, 6),
            "yaw_deg": round(view.camera_pose.yaw_deg, 6),
            "pitch_deg": round(view.camera_pose.pitch_deg, 6),
            "roll_deg": round(view.camera_pose.roll_deg, 6),
        },
        "eligible": bool(view.eligible),
        "partial": bool(partial),
        "score": round(float(view.score), 6),
        "reasons": list(view.reasons),
        "critical_occluded_ratio": round(
            float(view.critical_occluded_ratio), 6
        ),
        "boundary_occluded_ratio": round(
            float(view.boundary_occluded_ratio), 6
        ),
        "occluder_unknown": bool(view.occluder_unknown),
        "target_in_frame": bool(view.projected.all_in_frame),
        "in_frame_ratio": round(float(view.projected.in_frame_ratio), 6),
        "visible_corners": int(view.projected.visible_corners),
        "distance_m": round(float(view.projected.distance_m), 6),
    }


def _plan_id(payload: Mapping[str, Any]) -> str:
    return "obsplan-" + _digest(payload)[:16]


def _empty_plan(
    consumed: ConsumedReobservationRequest,
    *,
    status: str,
    reasons: Sequence[str],
    missing_modalities: Sequence[str] = (),
    metadata: Optional[Mapping[str, Any]] = None,
) -> ReobservationPlan:
    payload = {
        "request_id": consumed.request_id,
        "status": status,
        "reasons": list(reasons),
        "selected": [],
    }
    return ReobservationPlan(
        plan_id=_plan_id(payload),
        request_id=consumed.request_id,
        gap_ids=consumed.gap_ids,
        request_type=consumed.request_type,
        status=status,
        reason_codes=tuple(dict.fromkeys(str(item) for item in reasons)),
        target_id=consumed.target_id,
        candidate_id=consumed.candidate_id,
        source_scene_revision=consumed.scene_revision,
        source_frame=consumed.source_frame,
        required_sensor_modalities=consumed.required_sensor_modalities,
        missing_modalities=tuple(missing_modalities),
        requires_viewpoint_change=(
            status == ObservationPlanStatus.REQUIRES_VIEWPOINT_CHANGE
        ),
        metadata=dict(metadata or {}),
    )


def plan_reobservation(
    consumed: ConsumedReobservationRequest,
    *,
    ego: EgoObservation,
    sensor_modalities: Sequence[str],
    floor_z_m: Optional[float],
    width: int = DEFAULT_CAPTURE_WIDTH,
    height: int = DEFAULT_CAPTURE_HEIGHT,
    occluders: Sequence[OccluderBox] = (),
    occluder_unknown: bool = False,
    prior_camera_poses: Sequence[CameraPose] = (),
    max_views: int = 1,
    occupancy_capture_polygon: Optional[Sequence[Sequence[float]]] = None,
    bbox_expansion_m: float = 0.2,
) -> ReobservationPlan:
    """Plan a stationary observation from the current real Ego pose."""

    if not isinstance(consumed, ConsumedReobservationRequest):
        raise TypeError("consumed must be a ConsumedReobservationRequest")
    if not isinstance(ego, EgoObservation):
        raise TypeError("ego must be an EgoObservation")
    if max_views < 1:
        raise ValueError("max_views must be positive")
    available = {str(item) for item in sensor_modalities}
    missing = tuple(
        item
        for item in consumed.required_sensor_modalities
        if item not in available
    )
    if not consumed.capture_allowed:
        return _empty_plan(
            consumed,
            status=ObservationPlanStatus.UNOBSERVABLE,
            reasons=("EVIDENCE_CONFLICT_REQUIRES_RESOLUTION",),
            missing_modalities=missing,
        )
    if missing:
        return _empty_plan(
            consumed,
            status=ObservationPlanStatus.UNOBSERVABLE,
            reasons=tuple(f"SENSOR_MODALITY_UNAVAILABLE:{item}" for item in missing),
            missing_modalities=missing,
        )

    needs_occupancy = "occupancy_grid" in consumed.required_sensor_modalities
    needs_rgb = "rgb" in consumed.required_sensor_modalities
    reasons: list[str] = []
    metadata: dict[str, Any] = {
        "sensor_modalities": sorted(available),
        "occluder_count": len(occluders),
        "occluder_unknown": bool(occluder_unknown),
        "ego_motion_policy": "STATIONARY_OBSERVATION_ONLY",
    }

    occupancy_bbox = None
    planning_region = consumed.observation_region or consumed.target_region
    if needs_occupancy:
        request_bbox = _region_bbox(planning_region)
        if request_bbox is None:
            return _empty_plan(
                consumed,
                status=ObservationPlanStatus.UNOBSERVABLE,
                reasons=("REQUEST_REGION_BBOX_MISSING",),
            )
        if occupancy_capture_polygon is None:
            return _empty_plan(
                consumed,
                status=ObservationPlanStatus.UNOBSERVABLE,
                reasons=("OCCUPANCY_CAPTURE_REGION_UNKNOWN",),
            )
        capture_bbox = _polygon_bbox(occupancy_capture_polygon)
        if not _bbox_inside(request_bbox, capture_bbox):
            return _empty_plan(
                consumed,
                status=ObservationPlanStatus.REQUIRES_VIEWPOINT_CHANGE,
                reasons=("REQUEST_REGION_OUTSIDE_OCCUPANCY_CAPTURE",),
                metadata={**metadata, "request_bbox": request_bbox,
                          "capture_bbox": capture_bbox},
            )
        occupancy_bbox = (
            request_bbox[0] - bbox_expansion_m,
            request_bbox[1] + bbox_expansion_m,
            request_bbox[2] - bbox_expansion_m,
            request_bbox[3] + bbox_expansion_m,
        )

    selected: tuple[ViewEvaluation, ...] = ()
    evaluations: tuple[ViewEvaluation, ...] = ()
    polygon: tuple[tuple[float, float], ...] = ()
    if needs_rgb:
        if floor_z_m is None:
            return _empty_plan(
                consumed,
                status=ObservationPlanStatus.FAILED,
                reasons=("FLOOR_Z_UNKNOWN",),
                metadata=metadata,
            )
        try:
            polygon = _polygon_from_region(
                planning_region, bbox_expansion_m=bbox_expansion_m
            )
        except TargetRegionError as error:
            return _empty_plan(
                consumed,
                status=ObservationPlanStatus.UNOBSERVABLE,
                reasons=(f"TARGET_REGION_INVALID:{error}",),
                metadata=metadata,
            )
        entity = BayEntity(
            bay_id=consumed.target_id or "reobservation_target",
            slot_node_id=str(
                (consumed.target_entity or {}).get("target_slot_node_id")
                or "reobservation_slot"
            ),
            polygon=polygon,
            center=_target_center(polygon),
        )
        ego2d = EgoPose2D(x=ego.x, y=ego.y, yaw_deg=ego.yaw_deg)
        candidates = build_observation_candidates(ego, entity)
        selected, evaluations = select_recovery_views(
            candidates,
            ego=ego2d,
            entity=entity,
            ego_z=ego.z,
            floor_z=float(floor_z_m),
            width=width,
            height=height,
            occluders=occluders,
            ego_pitch=ego.pitch_deg,
            ego_roll=ego.roll_deg,
            prior_camera_poses=prior_camera_poses,
            max_views=max_views,
            critical_limit=CRITICAL_OCCLUSION_LIMIT,
        )
        rejected: dict[str, int] = {}
        for item in evaluations:
            if item.eligible:
                continue
            for reason in item.reasons:
                rejected[reason] = rejected.get(reason, 0) + 1
        metadata["rejected_reason_counts"] = rejected
        metadata["evaluated_candidate_count"] = len(evaluations)
        if not selected:
            all_in_frame = [
                item
                for item in evaluations
                if item.projected.all_in_frame
                and item.critical_occluded_ratio < CRITICAL_OCCLUSION_LIMIT
            ]
            if all_in_frame:
                # A constrained but usable partial view: keep the best one.
                selected = (
                    max(all_in_frame, key=lambda item: item.score),
                )
                reasons.append("PARTIAL_VIEW_SELECTED")
            elif not any(
                item.projected.visible_corners > 0
                or item.projected.in_frame_ratio > 0.0
                for item in evaluations
            ):
                return _empty_plan(
                    consumed,
                    status=ObservationPlanStatus.REQUIRES_VIEWPOINT_CHANGE,
                    reasons=("TARGET_NOT_VISIBLE_FROM_CURRENT_EGO",),
                    metadata=metadata,
                )
            elif any(
                item.critical_occluded_ratio >= CRITICAL_OCCLUSION_LIMIT
                for item in evaluations
            ):
                return _empty_plan(
                    consumed,
                    status=ObservationPlanStatus.REQUIRES_VIEWPOINT_CHANGE,
                    reasons=("TARGET_OCCLUDED_FROM_CURRENT_EGO",),
                    metadata=metadata,
                )
            else:
                return _empty_plan(
                    consumed,
                    status=ObservationPlanStatus.REQUIRES_VIEWPOINT_CHANGE,
                    reasons=("TARGET_NOT_VISIBLE_FROM_CURRENT_EGO",),
                    metadata=metadata,
                )
        if occluder_unknown:
            reasons.append("OCCLUSION_UNVERIFIED")
        if len(selected) < max_views:
            reasons.append("FEWER_VIEWS_THAN_REQUESTED")

    if not needs_rgb and not needs_occupancy:
        return _empty_plan(
            consumed,
            status=ObservationPlanStatus.UNOBSERVABLE,
            reasons=("NO_OBSERVABLE_MODALITY",),
        )
    status = (
        ObservationPlanStatus.PARTIAL_OBSERVATION_FEASIBLE
        if reasons
        else ObservationPlanStatus.OBSERVATION_FEASIBLE
    )
    view_metadata = tuple(
        _view_metadata(
            view,
            partial=view not in selected or not view.eligible,
        )
        for view in selected
    )
    payload = {
        "request_id": consumed.request_id,
        "status": status,
        "views": [item["name"] for item in view_metadata],
        "reasons": list(reasons),
    }
    return ReobservationPlan(
        plan_id=_plan_id(payload),
        request_id=consumed.request_id,
        gap_ids=consumed.gap_ids,
        request_type=consumed.request_type,
        status=status,
        reason_codes=tuple(dict.fromkeys(str(item) for item in reasons)),
        target_id=consumed.target_id,
        candidate_id=consumed.candidate_id,
        source_scene_revision=consumed.scene_revision,
        source_frame=consumed.source_frame,
        required_sensor_modalities=consumed.required_sensor_modalities,
        missing_modalities=(),
        selected_views=view_metadata,
        evaluated_candidate_count=len(evaluations),
        rejected_reason_counts=dict(
            sorted((metadata.get("rejected_reason_counts") or {}).items())
        ),
        occluder_actor_ids=tuple(sorted({box.actor_id for box in occluders})),
        occluder_unknown=bool(occluder_unknown),
        target_region_polygon=polygon,
        occupancy_capture_bbox=occupancy_bbox,
        requires_vehicle_motion=False,
        requires_viewpoint_change=False,
        metadata=metadata,
    )


def collect_occluders(
    world: Any,
    *,
    ego_actor_id: int,
    target_center: tuple[float, float],
    max_distance_m: float = 50.0,
) -> tuple[tuple[OccluderBox, ...], bool]:
    """Collect measured actor cuboids around the target; unknown on API failure."""

    try:
        actors = list(world.get_actors())
    except Exception:
        return (), True
    boxes: list[OccluderBox] = []
    unknown = False
    for actor in actors:
        try:
            if int(actor.id) == int(ego_actor_id):
                continue
            type_id = str(getattr(actor, "type_id", ""))
            obstacle_actor = type_id.startswith(("vehicle.", "walker."))
            if not hasattr(actor, "bounding_box"):
                # Non-obstacle actors such as traffic lights/static props do
                # not carry a vehicle cuboid; they are not silently treated
                # as known occluders.
                continue
            transform = actor.get_transform()
            bounding = actor.bounding_box
            half = (
                float(bounding.extent.x),
                float(bounding.extent.y),
                float(bounding.extent.z),
            )
            if not all(math.isfinite(value) and value > 0.0 for value in half):
                if obstacle_actor:
                    unknown = True
                continue
            center_location = transform.transform(bounding.location)
            distance = math.hypot(
                center_location.x - target_center[0],
                center_location.y - target_center[1],
            )
            if distance > max_distance_m:
                continue
            boxes.append(
                OccluderBox.from_pose(
                    actor_id=int(actor.id),
                    role_name=str(
                        actor.attributes.get("role_name", "")
                    ),
                    type_id=str(actor.type_id),
                    center=(
                        center_location.x,
                        center_location.y,
                        center_location.z,
                    ),
                    yaw_deg=float(transform.rotation.yaw),
                    pitch_deg=float(transform.rotation.pitch),
                    roll_deg=float(transform.rotation.roll),
                    half_extents=half,
                    distance_m=distance,
                )
            )
        except Exception:
            if str(getattr(actor, "type_id", "")).startswith(
                ("vehicle.", "walker.")
            ):
                unknown = True
            continue
    boxes.sort(key=lambda item: (item.distance_m, item.actor_id))
    return tuple(boxes), unknown


def _transform_metadata(transform: Any) -> dict:
    return {
        "location_m": {
            "x": round(float(transform.location.x), 6),
            "y": round(float(transform.location.y), 6),
            "z": round(float(transform.location.z), 6),
        },
        "rotation_deg": {
            "pitch": round(float(transform.rotation.pitch), 6),
            "yaw": round(float(transform.rotation.yaw), 6),
            "roll": round(float(transform.rotation.roll), 6),
        },
    }


class _LatestImage:
    def __init__(self) -> None:
        self.image = None

    def __call__(self, image: Any) -> None:
        self.image = image


def _capture_rgb_views(
    world: Any,
    carla_module: Any,
    ego_actor: Any,
    plan: ReobservationPlan,
    *,
    out_dir: Path,
    width: int,
    height: int,
    wait_s: float = DEFAULT_CAMERA_WAIT_S,
) -> dict:
    images: list[ImageEvidence] = []
    frames: list[dict] = []
    sensors: list[dict] = []
    failures: list[str] = []
    try:
        library = world.get_blueprint_library()
        for view in plan.selected_views:
            name = str(view.get("name") or "reobserve")
            offset = view.get("offset") or [0.0, 0.0, 0.0]
            relative = carla_module.Transform(
                carla_module.Location(
                    x=float(offset[0]),
                    y=float(offset[1]),
                    z=float(offset[2]),
                ),
                carla_module.Rotation(
                    pitch=float(view.get("pitch", 0.0)),
                    yaw=float(view.get("yaw", 0.0)),
                    roll=0.0,
                ),
            )
            blueprint = library.find("sensor.camera.rgb")
            blueprint.set_attribute("image_size_x", str(width))
            blueprint.set_attribute("image_size_y", str(height))
            blueprint.set_attribute("fov", str(float(view.get("fov", 100.0))))
            blueprint.set_attribute("sensor_tick", "0.0")
            blueprint.set_attribute("role_name", f"vln_02b_{name}")
            camera = None
            latest = _LatestImage()
            try:
                camera = world.spawn_actor(
                    blueprint, relative, attach_to=ego_actor
                )
                camera.listen(latest)
                deadline = time.time() + wait_s
                while time.time() < deadline and latest.image is None:
                    time.sleep(0.05)
                image = latest.image
                if image is None:
                    failures.append(f"NO_FRAME:{name}")
                    continue
                if image.width != width or image.height != height:
                    failures.append(f"FRAME_SIZE:{name}")
                    continue
                if len(image.raw_data) != width * height * 4:
                    failures.append(f"FRAME_BUFFER:{name}")
                    continue
                snapshot = world.get_snapshot()
                sim_frame = int(snapshot.frame)
                skew = sim_frame - int(image.frame)
                if abs(skew) > MAX_IMAGE_SNAPSHOT_SKEW:
                    failures.append(f"STALE_FRAME:{name}:{skew}")
                    continue
                frame = CameraFrame.from_bgra(
                    frame_id=int(image.frame),
                    timestamp=float(image.timestamp),
                    width=image.width,
                    height=image.height,
                    raw_bgra=bytes(image.raw_data),
                    sim_frame=sim_frame,
                )
                path = out_dir / f"{name}_frame_{frame.frame_id}.png"
                write_rgb_png(str(path), frame.rgb, frame.width, frame.height)
                images.append(
                    ImageEvidence(
                        image_id=name,
                        path=str(path),
                        sha256=frame.rgb_sha256(),
                        width=frame.width,
                        height=frame.height,
                        frame_id=frame.frame_id,
                        sim_frame=sim_frame,
                        timestamp_s=frame.timestamp,
                        camera_transform={
                            "world": _transform_metadata(
                                camera.get_transform()
                            ),
                            "relative_to_ego": _transform_metadata(relative),
                            "fov_deg": float(view.get("fov", 100.0)),
                            "planned_view": dict(view),
                            "ego_actor_id": int(ego_actor.id),
                        },
                        role=f"vln_02b_{name}",
                        file_sha256=_sha256_file(path),
                    )
                )
                frames.append(
                    {
                        "view": name,
                        "frame_id": frame.frame_id,
                        "sim_frame": sim_frame,
                        "timestamp_s": round(frame.timestamp, 6),
                        "sha256": frame.rgb_sha256(),
                        "file_sha256": _sha256_file(path),
                        "path": str(path),
                        "sensor_id": int(camera.id),
                    }
                )
                sensors.append(
                    {
                        "sensor_id": int(camera.id),
                        "type_id": str(camera.type_id),
                        "modality": "rgb",
                        "role_name": f"vln_02b_{name}",
                        "relative_transform": _transform_metadata(relative),
                        "world_transform": _transform_metadata(
                            camera.get_transform()
                        ),
                        "width": width,
                        "height": height,
                        "fov_deg": float(view.get("fov", 100.0)),
                        "ego_actor_id": int(ego_actor.id),
                    }
                )
            finally:
                if camera is not None:
                    try:
                        camera.stop()
                    except Exception:
                        pass
                    try:
                        camera.destroy()
                    except Exception:
                        pass
    except Exception as error:  # noqa: BLE001 - fail closed
        failures.append(f"RGB_CAPTURE_EXCEPTION:{type(error).__name__}:{error}")
    return {
        "images": images,
        "frames": frames,
        "sensors": sensors,
        "failures": failures,
        "observed_modalities": ["rgb"] if frames else [],
    }


def _capture_occupancy(
    world: Any,
    carla_module: Any,
    ego: EgoObservation,
    plan: ReobservationPlan,
    *,
    target_footprint: Any,
    polygon: Sequence[Sequence[float]],
    ground_top_m: float,
    body_bottom_m: float,
    body_top_m: float,
    out_dir: Path,
    run_id: str,
    scene_id: str,
    resolution_m: float = 0.4,
    margin_m: float = 0.2,
    sample_step_m: float = 0.10,
    max_cells: int = 9000,
) -> dict:
    failures: list[str] = []
    if plan.occupancy_capture_bbox is None:
        return {
            "frames": [],
            "sensors": [],
            "failures": ["OCCUPANCY_CAPTURE_BBOX_MISSING"],
            "observed_modalities": [],
            "evidence_refs": [],
            "occupancy": None,
        }
    if not str(scene_id).strip():
        return {
            "frames": [],
            "sensors": [],
            "failures": ["OCCUPANCY_SCENE_IDENTITY_MISSING"],
            "observed_modalities": [],
            "evidence_refs": [],
            "occupancy": None,
        }
    try:
        capture = capture_live_occupancy(
            world,
            carla_module,
            target=type("Target", (), {"footprint": target_footprint})(),
            scene_id=scene_id,
            run_id=run_id,
            timestamp_utc=_utc_now(),
            ego_x=ego.x,
            ego_y=ego.y,
            ego_yaw_rad=ego.yaw_rad,
            polygon=tuple(polygon),
            ground_top_m=ground_top_m,
            body_bottom_m=body_bottom_m,
            body_top_m=body_top_m,
            resolution_m=resolution_m,
            margin_m=margin_m,
            sample_step_m=sample_step_m,
            max_cells=max_cells,
            ego_actor_id=ego.actor_id,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return {
            "frames": [],
            "sensors": [],
            "failures": [
                f"OCCUPANCY_CAPTURE_EXCEPTION:{type(error).__name__}:{error}"
            ],
            "observed_modalities": [],
            "evidence_refs": [],
            "occupancy": None,
        }
    try:
        view = ObservationView(
            observation_id=f"{scene_id}:occupancy:{capture.frame_after}",
            source="vln.carla.live_planning:capture_live_occupancy",
            timestamp_utc=capture.captured_at_utc,
            coverage_bounds_m=tuple(capture.grid.coverage_bounds),
            cell_count=len(capture.grid.statuses),
            viewpoint_xy_m=(ego.x, ego.y),
            viewpoint_yaw_deg=ego.yaw_deg,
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
            merge_notes=("reobservation:ego footprint cells production-excluded",),
        )
        occupancy_path = out_dir / "occupancy.json"
        occupancy.save(occupancy_path)
        capture_path = out_dir / "occupancy_capture.json"
        capture_path.write_text(
            json.dumps(capture.to_dict(), indent=1, ensure_ascii=False)
            + "\n",
            encoding="utf-8",
        )
        snapshot = world.get_snapshot()
        timestamp_s = float(snapshot.timestamp.elapsed_seconds)
        file_sha = _sha256_file(occupancy_path)
        frame_entry = {
            "view": "occupancy",
            "frame_id": int(capture.frame_after),
            "sim_frame": int(capture.frame_after),
            "timestamp_s": round(timestamp_s, 6),
            "sha256": file_sha,
            "file_sha256": file_sha,
            "grid_digest_sha256": occupancy.to_metadata(
                include_cells=False
            )["status_digest_sha256"],
            "path": str(occupancy_path),
            "sensor_id": None,
            "frame_before": int(capture.frame_before),
            "frame_after": int(capture.frame_after),
            "status_counts": occupancy.counts(),
            "coverage_xy_m": [round(v, 6) for v in occupancy.coverage_bounds],
            "coordinate_frame": occupancy.coordinate_frame,
        }
        return {
            "frames": [frame_entry],
            "sensors": [
                {
                    "sensor_id": None,
                    "type_id": "vln.carla.live_planning.capture_live_occupancy",
                    "modality": "occupancy_grid",
                    "role_name": "vln_02b_occupancy",
                    "ego_actor_id": ego.actor_id,
                    "run_id": run_id,
                    "frame_before": capture.frame_before,
                    "frame_after": capture.frame_after,
                    "coordinate_frame": occupancy.coordinate_frame,
                }
            ],
            "failures": failures,
            "observed_modalities": ["occupancy_grid"],
            "evidence_refs": [
                {
                    "kind": "occupancy_grid",
                    "path": str(occupancy_path),
                    "sha256": file_sha,
                    "grid_digest_sha256": frame_entry["grid_digest_sha256"],
                    "frame_before": capture.frame_before,
                    "frame_after": capture.frame_after,
                    "source_run_id": occupancy.source_run_id,
                },
                {
                    "kind": "occupancy_capture",
                    "path": str(capture_path),
                    "sha256": _sha256_file(capture_path),
                    "frame_before": capture.frame_before,
                    "frame_after": capture.frame_after,
                },
            ],
            "occupancy": occupancy,
        }
    except Exception as error:  # noqa: BLE001 - fail closed
        return {
            "frames": [],
            "sensors": [],
            "failures": [
                f"OCCUPANCY_EVIDENCE_EXCEPTION:{type(error).__name__}:{error}"
            ],
            "observed_modalities": [],
            "evidence_refs": [],
            "occupancy": None,
        }


def _ego_pose(ego: EgoObservation) -> dict:
    return {
        "x": round(ego.x, 6),
        "y": round(ego.y, 6),
        "z": round(ego.z, 6),
        "yaw_deg": round(ego.yaw_deg, 6),
        "pitch_deg": round(ego.pitch_deg, 6),
        "roll_deg": round(ego.roll_deg, 6),
        "frame": ego.frame,
        "captured_at_utc": ego.captured_at_utc,
    }


def _ego_moved(
    before: EgoObservation, after: EgoObservation
) -> tuple[bool, tuple[str, ...]]:
    reasons: list[str] = []
    if before.actor_id != after.actor_id:
        reasons.append("EGO_ACTOR_CHANGED")
    if math.hypot(after.x - before.x, after.y - before.y) > MAX_EGO_POSITION_DELTA_M:
        reasons.append("EGO_POSITION_CHANGED")
    if abs(after.z - before.z) > MAX_EGO_VERTICAL_DELTA_M:
        reasons.append("EGO_Z_CHANGED")
    yaw_delta_deg = abs(
        (float(after.yaw_deg) - float(before.yaw_deg) + 180.0) % 360.0 - 180.0
    )
    if yaw_delta_deg > MAX_EGO_YAW_DELTA_DEG:
        reasons.append("EGO_YAW_CHANGED")
    if after.speed_mps > 0.05:
        reasons.append("EGO_MOVING")
    return bool(reasons), tuple(reasons)


def _empty_association(
    consumed: ConsumedReobservationRequest,
    *,
    reason: str,
    source_frame: Optional[int],
) -> AssociationReport:
    return AssociationReport(
        status=AssociationStatus.UNASSOCIATED,
        checks={"observed": False},
        failures=(reason,),
        source_frame=source_frame,
        captured_frames=(),
        evidence_sha256=(),
        scene_id=consumed.scene_id or "",
        scene_revision="",
        coordinate_frame=consumed.coordinate_frame or "",
        observed_modalities=(),
        missing_modalities=consumed.required_sensor_modalities,
        ego_actor_id=None,
        source_ego_actor_id=consumed.required_provenance.get("ego_actor_id"),
        conflict_gap_ids=consumed.conflict_gap_ids,
    )


def execute_reobservation(
    consumed: ConsumedReobservationRequest,
    *,
    world: Any,
    carla_module: Any,
    ego_actor: Any,
    target_footprint: Any,
    target_polygon: Optional[Sequence[Sequence[float]]] = None,
    ground_top_m: Optional[float] = None,
    body_bottom_m: Optional[float] = None,
    body_top_m: Optional[float] = None,
    out_dir: str | Path,
    run_id: str,
    width: int = DEFAULT_CAPTURE_WIDTH,
    height: int = DEFAULT_CAPTURE_HEIGHT,
    occupancy_capture_polygon: Optional[Sequence[Sequence[float]]] = None,
    max_views: int = 1,
    prior_camera_poses: Sequence[CameraPose] = (),
    prior_evidence_sha256: Sequence[str] = (),
) -> tuple[ObservationResult, ReobservationPlan, dict, dict]:
    """Plan, capture, associate and persist one stationary re-observation."""

    destination = Path(out_dir)
    destination.mkdir(parents=True, exist_ok=True)
    ego_before = EgoObservation.from_actor(
        ego_actor,
        map_name=str(world.get_map().name),
        frame=int(world.get_snapshot().frame),
    )
    target_center = None
    polygon_for_plan = tuple(
        (float(point[0]), float(point[1]))
        for point in (target_polygon or ())
    )
    if polygon_for_plan:
        target_center = _target_center(polygon_for_plan)
    else:
        region = consumed.observation_region or consumed.target_region
        bbox = region.get("bbox_xy_m")
        if isinstance(bbox, (list, tuple)) and len(bbox) == 4:
            target_center = (
                0.5 * (float(bbox[0]) + float(bbox[1])),
                0.5 * (float(bbox[2]) + float(bbox[3])),
            )
    occluders: tuple[OccluderBox, ...] = ()
    occluder_unknown = False
    if target_center is not None:
        occluders, occluder_unknown = collect_occluders(
            world,
            ego_actor_id=int(ego_actor.id),
            target_center=target_center,
        )
    # The capture implementation is available for exactly these modalities.
    available_modalities = ["rgb", "occupancy_grid"]
    plan = plan_reobservation(
        consumed,
        ego=ego_before,
        sensor_modalities=available_modalities,
        floor_z_m=ground_top_m,
        width=width,
        height=height,
        occluders=occluders,
        occluder_unknown=occluder_unknown,
        prior_camera_poses=prior_camera_poses,
        max_views=max_views,
        occupancy_capture_polygon=occupancy_capture_polygon,
        bbox_expansion_m=0.2,
    )
    plan_path = destination / "observation_plan.json"
    plan_path.write_text(
        json.dumps(plan.to_metadata(), indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )

    capture: dict[str, Any] = {
        "failed": False,
        "partial": False,
        "evidence_refs": [],
        "captured_frames": [],
        "sensor_provenance": [],
        "observed_modalities": [],
        "missing_modalities": list(consumed.required_sensor_modalities),
        "failures": [],
        "provenance": {},
    }
    if plan.status not in (
        ObservationPlanStatus.OBSERVATION_FEASIBLE,
        ObservationPlanStatus.PARTIAL_OBSERVATION_FEASIBLE,
    ):
        association = _empty_association(
            consumed,
            reason=f"NOT_CAPTURED:{plan.status}",
            source_frame=consumed.source_frame,
        )
        capture["failed"] = True
        capture["failures"].append(f"NOT_CAPTURED:{plan.status}")
    else:
        capture["partial"] = (
            plan.status == ObservationPlanStatus.PARTIAL_OBSERVATION_FEASIBLE
        )
        # Resolve the canonical scene identity once for this observation and
        # hand the same value to the occupancy capture and the result; the
        # frame-scoped revision stays separate.
        capture_scene_id = consumed.scene_id or (
            f"cap17-02b:{ego_actor.id}:{run_id}"
        )
        capture_scene_revision = f"cap17-02b:{ego_actor.id}:{run_id}"
        if "rgb" in consumed.required_sensor_modalities:
            rgb = _capture_rgb_views(
                world,
                carla_module,
                ego_actor,
                plan,
                out_dir=destination,
                width=width,
                height=height,
            )
            capture["evidence_refs"].extend(
                {
                    "kind": "rgb",
                    "image_id": image.image_id,
                    "path": image.path,
                    "sha256": image.sha256,
                    "file_sha256": image.file_sha256,
                    "frame_id": image.frame_id,
                    "sim_frame": image.sim_frame,
                    "timestamp_s": image.timestamp_s,
                }
                for image in rgb["images"]
            )
            capture["captured_frames"].extend(rgb["frames"])
            capture["sensor_provenance"].extend(rgb["sensors"])
            capture["observed_modalities"].extend(
                rgb["observed_modalities"]
            )
            capture["failures"].extend(rgb["failures"])
        if "occupancy_grid" in consumed.required_sensor_modalities:
            if occupancy_capture_polygon is None:
                capture["failures"].append(
                    "OCCUPANCY_CAPTURE_POLYGON_MISSING"
                )
            elif ground_top_m is None or body_bottom_m is None or body_top_m is None:
                capture["failures"].append("OCCUPANCY_HEIGHT_UNKNOWN")
            else:
                occ = _capture_occupancy(
                    world,
                    carla_module,
                    ego_before,
                    plan,
                    target_footprint=target_footprint,
                    polygon=occupancy_capture_polygon,
                    ground_top_m=ground_top_m,
                    body_bottom_m=body_bottom_m,
                    body_top_m=body_top_m,
                    out_dir=destination,
                    run_id=run_id,
                    scene_id=capture_scene_id,
                )
                capture["evidence_refs"].extend(occ["evidence_refs"])
                capture["captured_frames"].extend(occ["frames"])
                capture["sensor_provenance"].extend(occ["sensors"])
                capture["observed_modalities"].extend(
                    occ["observed_modalities"]
                )
                capture["failures"].extend(occ["failures"])
        capture["observed_modalities"] = tuple(
            dict.fromkeys(capture["observed_modalities"])
        )
        capture["missing_modalities"] = [
            item
            for item in consumed.required_sensor_modalities
            if item not in capture["observed_modalities"]
        ]
        ego_after = EgoObservation.from_actor(
            ego_actor,
            map_name=str(world.get_map().name),
            frame=int(world.get_snapshot().frame),
        )
        moved, moved_reasons = _ego_moved(ego_before, ego_after)
        if moved:
            capture["failures"].extend(moved_reasons)
        # Any Ego displacement invalidates a stationary observation, even if
        # frames were acquired before the displacement was detected.
        capture["failed"] = moved or (
            bool(capture["failures"]) and not capture["captured_frames"]
        )
        if capture["failures"] and capture["captured_frames"]:
            capture["partial"] = True
        file_checks = {
            str(item.get("path")): _sha256_file(item["path"])
            == str(item.get("file_sha256") or item.get("sha256"))
            for item in capture["evidence_refs"]
            if item.get("path")
        }
        association = associate_capture(
            consumed,
            expected_ego_actor_id=int(ego_actor.id),
            captured_ego_actor_id=int(ego_before.actor_id),
            source_ego_actor_id=consumed.required_provenance.get(
                "ego_actor_id"
            ),
            source_scene_id=consumed.scene_id or "",
            captured_scene_id=capture_scene_id,
            source_scene_revision=consumed.scene_revision,
            captured_scene_revision=capture_scene_revision,
            coordinate_frame=consumed.coordinate_frame or "",
            observed_modalities=capture["observed_modalities"],
            captured_frames=capture["captured_frames"],
            prior_evidence_sha256=prior_evidence_sha256,
            file_sha256_check=file_checks,
            captured_target_id=consumed.target_id,
            captured_candidate_id=consumed.candidate_id,
        )
        capture["provenance"] = {
            "run_id": run_id,
            "scene_id": capture_scene_id,
            "scene_revision": capture_scene_revision,
            "source_scene_revision": consumed.scene_revision,
            "ego_actor_id": int(ego_actor.id),
            "ego_pose_before": _ego_pose(ego_before),
            "ego_pose_after": _ego_pose(ego_after),
            "ego_pose_delta": {
                "x_m": round(ego_after.x - ego_before.x, 6),
                "y_m": round(ego_after.y - ego_before.y, 6),
                "z_m": round(ego_after.z - ego_before.z, 6),
                "yaw_deg": round(
                    (float(ego_after.yaw_deg) - float(ego_before.yaw_deg)
                     + 180.0) % 360.0 - 180.0,
                    6,
                ),
            },
            "vertical_settle_tolerance_m": MAX_EGO_VERTICAL_DELTA_M,
            "vehicle_motion": "NONE",
            "control_applied": False,
            "set_transform_called": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "hmac": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        }
        result = build_observation_result(
            consumed,
            plan_metadata=plan.to_metadata(),
            plan_status=plan.status,
            capture=capture,
            association=association,
            ego_pose_before=_ego_pose(ego_before),
            ego_pose_after=_ego_pose(ego_after),
            scene_id=capture_scene_id,
            scene_revision=capture_scene_revision,
            source_scene_revision=consumed.scene_revision,
            ego_actor_id=int(ego_before.actor_id),
            source_ego_actor_id=consumed.required_provenance.get(
                "ego_actor_id"
            ),
        )
        association_path = destination / "association.json"
        association_path.write_text(
            json.dumps(
                association.to_metadata(), indent=1, ensure_ascii=False
            )
            + "\n",
            encoding="utf-8",
        )
        result_path = destination / "observation_result.json"
        result.save(result_path)
        return result, plan, association.to_metadata(), capture

    ego_after = EgoObservation.from_actor(
        ego_actor,
        map_name=str(world.get_map().name),
        frame=int(world.get_snapshot().frame),
    )
    result = build_observation_result(
        consumed,
        plan_metadata=plan.to_metadata(),
        plan_status=plan.status,
        capture=capture,
        association=association,
        ego_pose_before=_ego_pose(ego_before),
        ego_pose_after=_ego_pose(ego_after),
        scene_id=consumed.scene_id or "",
        scene_revision="",
        source_scene_revision=consumed.scene_revision,
        ego_actor_id=int(ego_before.actor_id),
        source_ego_actor_id=consumed.required_provenance.get("ego_actor_id"),
    )
    (destination / "association.json").write_text(
        json.dumps(association.to_metadata(), indent=1, ensure_ascii=False)
        + "\n",
        encoding="utf-8",
    )
    result.save(destination / "observation_result.json")
    return result, plan, association.to_metadata(), capture