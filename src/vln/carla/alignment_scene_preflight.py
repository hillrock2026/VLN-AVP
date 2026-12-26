"""Read-only Alignment scene capture and offline preflight assessment.

CAP-16.03.06-02-PREP. This module prepares the evidence and decision interface
for the first controlled Alignment steering-response experiment. It is
deliberately narrow:

* :func:`capture_alignment_scene` reuses the production read-only
  :func:`vln.carla.scene_snapshot.collect_scene_snapshot` and
  :func:`vln.carla.steering_telemetry.capture_vehicle_configuration`. It never
  ticks the world, applies control, changes a transform or creates a session.
* :func:`build_alignment_scene_capture` turns one ``SceneSnapshot`` plus a
  vehicle configuration into an explicit, provenance-preserving capture.
* :func:`assess_alignment_region` consumes that capture and an
  :class:`~vln.parking.alignment.AlignmentTarget` and returns one of
  ``PREFLIGHT_PASS``, ``PREFLIGHT_BLOCKED``, ``PREFLIGHT_UNKNOWN`` or
  ``PREFLIGHT_INFEASIBLE``.

The steering envelopes are *declared geometric bounds*. They are not measured
steering responses, yaw rates or proof that the vehicle can track the bound.
That evidence requires CAP-16.03.06-03 real measurements. ``PREFLIGHT_PASS``
only certifies the declared envelopes against the captured static evidence.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.parking_geometry import (
    Footprint,
    point_in_polygon,
    point_to_segment_distance,
    segment_to_segment_distance,
)
from vln.carla.scene_snapshot import (
    COLLECTION_COMPLETE,
    SECTION_COMPLETE,
    ActorRecord,
    EgoState,
    SceneSnapshot,
    StaticObstacle,
    collect_scene_snapshot,
    ground_footprint_polygon,
)
from vln.carla.steering_telemetry import capture_vehicle_configuration
from vln.parking.alignment import AlignmentTarget, AlignmentTolerances

__all__ = [
    "PREFLIGHT_SCHEMA_VERSION",
    "PREFLIGHT_PASS",
    "PREFLIGHT_BLOCKED",
    "PREFLIGHT_UNKNOWN",
    "PREFLIGHT_INFEASIBLE",
    "CHECK_PASS",
    "CHECK_FAIL",
    "CHECK_UNKNOWN",
    "CHECK_INFEASIBLE",
    "CHECK_INVALID",
    "CAPTURE_COMPLETE",
    "CAPTURE_PARTIAL",
    "CAPTURE_UNKNOWN",
    "CAPTURE_INVALID",
    "ENVELOPE_POSITIVE",
    "ENVELOPE_NEGATIVE",
    "TRACKABILITY_UNVERIFIED_BOUND_ONLY",
    "AlignmentSceneCapture",
    "SteeringEnvelope",
    "EnvelopePose",
    "AlignmentPreflightConfig",
    "PreflightCheck",
    "AlignmentRegionAssessment",
    "capture_alignment_scene",
    "build_alignment_scene_capture",
    "assess_alignment_region",
    "assess_open_region",
]

PREFLIGHT_SCHEMA_VERSION = "vln.carla.alignment_scene_preflight.v1"

PREFLIGHT_PASS = "PREFLIGHT_PASS"
PREFLIGHT_BLOCKED = "PREFLIGHT_BLOCKED"
PREFLIGHT_UNKNOWN = "PREFLIGHT_UNKNOWN"
PREFLIGHT_INFEASIBLE = "PREFLIGHT_INFEASIBLE"

CHECK_PASS = "PASS"
CHECK_FAIL = "FAIL"
CHECK_UNKNOWN = "UNKNOWN"
CHECK_INFEASIBLE = "INFEASIBLE"
CHECK_INVALID = "INVALID"

CAPTURE_COMPLETE = "COMPLETE"
CAPTURE_PARTIAL = "PARTIAL"
CAPTURE_UNKNOWN = "UNKNOWN"
CAPTURE_INVALID = "INVALID"

ENVELOPE_POSITIVE = "POSITIVE"
ENVELOPE_NEGATIVE = "NEGATIVE"

#: The only accepted declaration for the current preparation stage. It states
#: that the envelope is a configured bound, not a measured steering response.
TRACKABILITY_UNVERIFIED_BOUND_ONLY = "UNVERIFIED_BOUND_ONLY"

_EPS = 1e-9


def _finite(value: Any, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a finite number") from error
    if not math.isfinite(number):
        raise ValueError(f"{name} must be a finite number")
    return number


def _nonblank(value: Any, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank str")
    return value


def _round(value: Optional[float], digits: int = 6) -> Optional[float]:
    return None if value is None else round(float(value), digits)


# --------------------------------------------------------------------------- #
# Capture
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class AlignmentSceneCapture:
    """One read-only scene capture plus its vehicle configuration evidence."""

    snapshot: SceneSnapshot
    vehicle_configuration: Optional[Mapping[str, Any]]
    capture_status: str
    frame_consistency: str
    map_identity_status: str
    association: Mapping[str, Any]
    errors: tuple[str, ...]
    source: str

    def __post_init__(self) -> None:
        if not isinstance(self.snapshot, SceneSnapshot):
            raise ValueError("snapshot must be a SceneSnapshot")
        for name, value in (
            ("capture_status", self.capture_status),
            ("frame_consistency", self.frame_consistency),
            ("map_identity_status", self.map_identity_status),
        ):
            if value not in (
                CAPTURE_COMPLETE,
                CAPTURE_PARTIAL,
                CAPTURE_UNKNOWN,
                CAPTURE_INVALID,
            ):
                raise ValueError(f"unknown {name} {value!r}")
        if not isinstance(self.association, Mapping):
            raise ValueError("association must be a mapping")
        _nonblank(self.source, "source")

    @property
    def ego(self) -> EgoState:
        return self.snapshot.ego_state

    @property
    def frame(self) -> Optional[int]:
        return self.snapshot.collection_status.frame_start

    @property
    def map_name(self) -> Optional[str]:
        return self.snapshot.road_topology.map_name or None

    def to_metadata(self) -> dict:
        return {
            "schema_version": PREFLIGHT_SCHEMA_VERSION,
            "capture_status": self.capture_status,
            "frame_consistency": self.frame_consistency,
            "map_identity_status": self.map_identity_status,
            "association": dict(self.association),
            "errors": list(self.errors),
            "source": self.source,
            "ego": self.snapshot.ego_state.to_metadata(),
            "world_identity": dict(self.snapshot.world_identity),
            "road_topology": self.snapshot.road_topology.to_metadata(),
            "dynamic_obstacles": [
                actor.to_metadata() for actor in self.snapshot.dynamic_obstacles
            ],
            "static_obstacles": [
                item.to_metadata() for item in self.snapshot.static_obstacles
            ],
            "collection_status": self.snapshot.collection_status.to_metadata(),
            "geometry_evidence": self.snapshot.geometry_evidence.to_metadata(),
            "vehicle_configuration": (
                None
                if self.vehicle_configuration is None
                else dict(self.vehicle_configuration)
            ),
            "provenance_note": (
                "all live values are copied from the capture; missing fields "
                "remain null and are never defaulted"
            ),
        }


def _config_status(
    vehicle_configuration: Optional[Mapping[str, Any]]
) -> tuple[str, tuple[str, ...]]:
    errors: list[str] = []
    if vehicle_configuration is None:
        return CAPTURE_UNKNOWN, ("vehicle_configuration_unavailable",)
    if not isinstance(vehicle_configuration, Mapping):
        return CAPTURE_INVALID, ("vehicle_configuration_not_mapping",)
    configuration = vehicle_configuration.get("configuration")
    config_hash = vehicle_configuration.get("configuration_hash")
    if not isinstance(configuration, Mapping):
        errors.append("vehicle_configuration.configuration_missing")
    if type(config_hash) is not str or not config_hash.strip():
        errors.append("vehicle_configuration.hash_missing")
    missing = vehicle_configuration.get("missing_fields")
    if isinstance(missing, (list, tuple)) and missing:
        critical = [
            item
            for item in missing
            if any(
                str(item).startswith(prefix)
                for prefix in (
                    "vehicle_type_id",
                    "physics_control",
                    "map_name",
                    "world_settings",
                    "controller_parameters",
                )
            )
        ]
        if critical:
            errors.append("vehicle_configuration_has_critical_missing_fields")
    if errors:
        return CAPTURE_PARTIAL, tuple(errors)
    return CAPTURE_COMPLETE, ()


def build_alignment_scene_capture(
    snapshot: SceneSnapshot,
    *,
    vehicle_configuration: Optional[Mapping[str, Any]] = None,
    expected_frame: Optional[int] = None,
    expected_map_name: Optional[str] = None,
    association_context: Optional[Mapping[str, Any]] = None,
) -> AlignmentSceneCapture:
    """Build the narrow capture from one already-collected scene snapshot.

    This function performs no I/O and never fabricates missing evidence. It is
    the offline-testable half of the live capture wrapper.
    """

    if not isinstance(snapshot, SceneSnapshot):
        raise ValueError("snapshot must be a SceneSnapshot")

    errors: list[str] = []
    status = snapshot.collection_status
    ego = snapshot.ego_state
    frame_start = status.frame_start
    frame_end = status.frame_end

    if frame_start is None or frame_end is None:
        frame_consistency = CAPTURE_UNKNOWN
        errors.append("frame_missing")
    elif frame_start != frame_end:
        frame_consistency = CAPTURE_INVALID
        errors.append("frame_mismatch_during_capture")
    elif expected_frame is not None and frame_start != expected_frame:
        frame_consistency = CAPTURE_INVALID
        errors.append("expected_frame_mismatch")
    elif ego.frame is not None and ego.frame != frame_start:
        frame_consistency = CAPTURE_INVALID
        errors.append("ego_frame_mismatch")
    else:
        frame_consistency = CAPTURE_COMPLETE

    map_name = snapshot.road_topology.map_name or None
    if not snapshot.road_topology.map_available or map_name is None:
        map_identity_status = CAPTURE_UNKNOWN
        errors.append("map_identity_unavailable")
    elif expected_map_name is not None and map_name != expected_map_name:
        map_identity_status = CAPTURE_INVALID
        errors.append("expected_map_mismatch")
    else:
        map_identity_status = CAPTURE_COMPLETE

    config_status, config_errors = _config_status(vehicle_configuration)
    errors.extend(config_errors)

    if not ego.available:
        capture_status = CAPTURE_UNKNOWN
        errors.append("ego_unavailable")
    elif ego.actor_id is None:
        capture_status = CAPTURE_UNKNOWN
        errors.append("ego_actor_id_unavailable")
    elif frame_consistency == CAPTURE_INVALID or map_identity_status == CAPTURE_INVALID:
        capture_status = CAPTURE_INVALID
    elif snapshot.collection_status.overall != COLLECTION_COMPLETE:
        capture_status = CAPTURE_PARTIAL
        errors.append("scene_collection_not_complete")
    elif ego.bounding_box is None or not ego.ground_footprint:
        capture_status = CAPTURE_PARTIAL
        errors.append("ego_geometry_incomplete")
    elif config_status != CAPTURE_COMPLETE:
        capture_status = CAPTURE_PARTIAL
    else:
        capture_status = CAPTURE_COMPLETE

    association = {
        "snapshot_id": snapshot.snapshot_id,
        "timestamp_utc": snapshot.timestamp_utc,
        "frame_start": frame_start,
        "frame_end": frame_end,
        "sim_time_s": snapshot.world_identity.get("sim_time_s"),
        "map_name": map_name,
        "ego_actor_id": ego.actor_id,
        "ego_type_id": ego.type_id or None,
        "ego_frame": ego.frame,
        "vehicle_actor_id": (
            None
            if vehicle_configuration is None
            else vehicle_configuration.get("vehicle_actor_id")
        ),
        "vehicle_blueprint_id": (
            None
            if vehicle_configuration is None
            else vehicle_configuration.get("vehicle_blueprint_id")
        ),
        "vehicle_configuration_hash": (
            None
            if vehicle_configuration is None
            else vehicle_configuration.get("configuration_hash")
        ),
        "actor_count": len(snapshot.actors),
        "dynamic_obstacle_count": len(snapshot.dynamic_obstacles),
        "static_obstacle_count": len(snapshot.static_obstacles),
        "capture_source": (
            "vln.carla.scene_snapshot.collect_scene_snapshot + "
            "vln.carla.steering_telemetry.capture_vehicle_configuration"
        ),
        "association_note": (
            "IDs and hashes are copied from the live capture; missing values "
            "stay null and are not inferred"
        ),
    }
    if association_context is not None:
        if not isinstance(association_context, Mapping):
            errors.append("association_context_not_mapping")
        else:
            association.update(dict(association_context))

    return AlignmentSceneCapture(
        snapshot=snapshot,
        vehicle_configuration=(
            None if vehicle_configuration is None else dict(vehicle_configuration)
        ),
        capture_status=capture_status,
        frame_consistency=frame_consistency,
        map_identity_status=map_identity_status,
        association=association,
        errors=tuple(errors),
        source="vln.carla.alignment_scene_preflight.build_alignment_scene_capture",
    )


def capture_alignment_scene(
    world: Any,
    carla_module: Any,
    *,
    ego: Any = None,
    ego_actor_id: Optional[int] = None,
    session: Any = None,
    expected_frame: Optional[int] = None,
    expected_map_name: Optional[str] = None,
    captured_at_utc: Optional[str] = None,
    static_region_radius_m: Optional[float] = 40.0,
    lane_sample_step_m: float = 2.0,
    lane_sample_count: int = 5,
    fixed_dt: Optional[float] = None,
    controller_parameters: Optional[Mapping[str, Any]] = None,
    run_id: Optional[str] = None,
    association_context: Optional[Mapping[str, Any]] = None,
) -> AlignmentSceneCapture:
    """Capture one read-only Alignment preflight scene.

    Only read APIs are used: ``world.get_snapshot/get_map/get_actors/
    get_environment_objects/get_level_bbs/get_settings``, actor getters and
    ``Vehicle.get_physics_control``. The function never calls ``tick``,
    ``apply_control`` or any setters.
    """

    if ego is not None:
        ego_actor_id = getattr(ego, "id", ego_actor_id)
    snapshot = collect_scene_snapshot(
        world,
        carla_module,
        captured_at_utc=captured_at_utc,
        ego_actor_id=ego_actor_id,
        static_region_radius_m=static_region_radius_m,
        lane_sample_step_m=lane_sample_step_m,
        lane_sample_count=lane_sample_count,
    )

    ego_actor = ego
    if ego_actor is None and snapshot.ego_state.actor_id is not None:
        try:
            ego_actor = world.get_actor(snapshot.ego_state.actor_id)
        except Exception:
            ego_actor = None

    vehicle_configuration = None
    if ego_actor is not None:
        vehicle_configuration = capture_vehicle_configuration(
            session=session if session is not None else SimpleNamespace(world=world),
            ego=ego_actor,
            carla_module=carla_module,
            fixed_dt=fixed_dt,
            controller_parameters=controller_parameters,
            run_id=run_id,
        )

    return build_alignment_scene_capture(
        snapshot,
        vehicle_configuration=vehicle_configuration,
        expected_frame=expected_frame,
        expected_map_name=expected_map_name,
        association_context=association_context,
    )


# --------------------------------------------------------------------------- #
# Declared steering envelopes
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class EnvelopePose:
    """One pose on a declared constant-curvature geometric bound."""

    fraction: float
    arc_m: float
    x_m: float
    y_m: float
    yaw_rad: float

    def to_metadata(self) -> dict:
        return {
            "fraction": round(self.fraction, 6),
            "arc_m": round(self.arc_m, 6),
            "x_m": round(self.x_m, 6),
            "y_m": round(self.y_m, 6),
            "yaw_deg": round(math.degrees(self.yaw_rad), 6),
        }


@dataclass(frozen=True)
class SteeringEnvelope:
    """A declared, conservative steering movement bound, not a response law.

    ``direction`` is the sign of the declared yaw change: ``POSITIVE`` is
    counter-clockwise/left in the CARLA x-y frame, ``NEGATIVE`` is clockwise/
    right. The mapping from a steering-command sign to this yaw direction is
    not verified here; it requires CAP-16.03.06-03 real measurements.
    """

    direction: str
    yaw_delta_deg: float
    forward_m: float
    samples: int = 5
    provenance: str = (
        "declared constant-curvature geometric bound; not a measured steering "
        "response and not a trackability proof"
    )

    def __post_init__(self) -> None:
        if self.direction not in (ENVELOPE_POSITIVE, ENVELOPE_NEGATIVE):
            raise ValueError(f"unknown envelope direction {self.direction!r}")
        _finite(self.yaw_delta_deg, "yaw_delta_deg")
        _finite(self.forward_m, "forward_m")
        if self.yaw_delta_deg < 0.0:
            raise ValueError("yaw_delta_deg must be non-negative")
        if self.forward_m <= 0.0:
            raise ValueError("forward_m must be positive")
        if type(self.samples) is not int or self.samples < 2:
            raise ValueError("samples must be an int >= 2")
        _nonblank(self.provenance, "provenance")

    @property
    def sign(self) -> int:
        return 1 if self.direction == ENVELOPE_POSITIVE else -1

    def poses(
        self, x_m: float, y_m: float, yaw_rad: float
    ) -> tuple[EnvelopePose, ...]:
        x0 = _finite(x_m, "x_m")
        y0 = _finite(y_m, "y_m")
        yaw0 = _finite(yaw_rad, "yaw_rad")
        curvature = (
            self.sign * math.radians(self.yaw_delta_deg) / self.forward_m
        )
        poses: list[EnvelopePose] = []
        for index in range(self.samples):
            fraction = index / float(self.samples - 1)
            arc = self.forward_m * fraction
            if abs(curvature) < 1e-12:
                x = x0 + arc * math.cos(yaw0)
                y = y0 + arc * math.sin(yaw0)
            else:
                x = x0 + (
                    math.sin(yaw0 + curvature * arc) - math.sin(yaw0)
                ) / curvature
                y = y0 - (
                    math.cos(yaw0 + curvature * arc) - math.cos(yaw0)
                ) / curvature
            poses.append(
                EnvelopePose(
                    fraction=fraction,
                    arc_m=arc,
                    x_m=x,
                    y_m=y,
                    yaw_rad=yaw0 + curvature * arc,
                )
            )
        return tuple(poses)

    def to_metadata(self) -> dict:
        return {
            "direction": self.direction,
            "sign": self.sign,
            "yaw_delta_deg": self.yaw_delta_deg,
            "forward_m": self.forward_m,
            "samples": self.samples,
            "provenance": self.provenance,
            "yaw_rate_claim": "NONE",
            "trackability_claim": "NONE",
        }


@dataclass(frozen=True)
class AlignmentPreflightConfig:
    """Explicit preflight thresholds and declared envelopes.

    ``stopping_decel_mps2`` and ``max_speed_mps`` have no defaults. Without a
    verified value the stopping-distance check returns UNKNOWN, never a
    guessed clearance.
    """

    positive_envelope: SteeringEnvelope
    negative_envelope: SteeringEnvelope
    stopping_decel_mps2: Optional[float] = None
    max_speed_mps: Optional[float] = None
    trackability_assumption: str = TRACKABILITY_UNVERIFIED_BOUND_ONLY
    dynamic_uncertainty_m: float = 0.50
    dynamic_obstacle_clearance_m: float = 0.30
    required_obstacle_clearance_m: Optional[float] = None
    required_boundary_clearance_m: Optional[float] = None
    footprint_dimension_tolerance_m: float = 0.05
    obstacle_evidence_radius_m: float = 2.0
    max_forward_scan_m: float = 8.0
    forward_scan_step_m: float = 0.25
    source: str = "configured_offline_alignment_preflight"

    def __post_init__(self) -> None:
        if not isinstance(self.positive_envelope, SteeringEnvelope):
            raise ValueError("positive_envelope must be a SteeringEnvelope")
        if not isinstance(self.negative_envelope, SteeringEnvelope):
            raise ValueError("negative_envelope must be a SteeringEnvelope")
        if self.positive_envelope.direction != ENVELOPE_POSITIVE:
            raise ValueError("positive_envelope.direction must be POSITIVE")
        if self.negative_envelope.direction != ENVELOPE_NEGATIVE:
            raise ValueError("negative_envelope.direction must be NEGATIVE")
        for name in (
            "dynamic_uncertainty_m",
            "dynamic_obstacle_clearance_m",
            "footprint_dimension_tolerance_m",
            "obstacle_evidence_radius_m",
            "max_forward_scan_m",
            "forward_scan_step_m",
        ):
            value = _finite(getattr(self, name), name)
            if value < 0.0:
                raise ValueError(f"{name} must be non-negative")
        if self.max_forward_scan_m <= 0.0:
            raise ValueError("max_forward_scan_m must be positive")
        if self.forward_scan_step_m <= 0.0:
            raise ValueError("forward_scan_step_m must be positive")
        if self.forward_scan_step_m > self.max_forward_scan_m:
            raise ValueError("forward_scan_step_m must not exceed max_forward_scan_m")
        for name in (
            "stopping_decel_mps2",
            "max_speed_mps",
            "required_obstacle_clearance_m",
            "required_boundary_clearance_m",
        ):
            value = getattr(self, name)
            if value is not None:
                value = _finite(value, name)
                if value <= 0.0:
                    raise ValueError(f"{name} must be positive when provided")
        _nonblank(self.trackability_assumption, "trackability_assumption")
        _nonblank(self.source, "source")

    def to_metadata(self) -> dict:
        return {
            "positive_envelope": self.positive_envelope.to_metadata(),
            "negative_envelope": self.negative_envelope.to_metadata(),
            "stopping_decel_mps2": self.stopping_decel_mps2,
            "max_speed_mps": self.max_speed_mps,
            "trackability_assumption": self.trackability_assumption,
            "dynamic_uncertainty_m": self.dynamic_uncertainty_m,
            "dynamic_obstacle_clearance_m": self.dynamic_obstacle_clearance_m,
            "required_obstacle_clearance_m": self.required_obstacle_clearance_m,
            "required_boundary_clearance_m": (
                self.required_boundary_clearance_m
            ),
            "footprint_dimension_tolerance_m": (
                self.footprint_dimension_tolerance_m
            ),
            "obstacle_evidence_radius_m": self.obstacle_evidence_radius_m,
            "max_forward_scan_m": self.max_forward_scan_m,
            "forward_scan_step_m": self.forward_scan_step_m,
            "source": self.source,
        }


# --------------------------------------------------------------------------- #
# Geometry helpers
# --------------------------------------------------------------------------- #


def _region_polygon(target: AlignmentTarget) -> tuple[tuple[float, float], ...]:
    return (
        (target.region_x_min, target.region_y_min),
        (target.region_x_max, target.region_y_min),
        (target.region_x_max, target.region_y_max),
        (target.region_x_min, target.region_y_max),
    )


def _point_in_rect(x: float, y: float, target: AlignmentTarget) -> bool:
    return (
        target.region_x_min <= x <= target.region_x_max
        and target.region_y_min <= y <= target.region_y_max
    )


def _convex_hull(
    points: Sequence[Sequence[float]],
) -> tuple[tuple[float, float], ...]:
    unique = sorted({(round(float(x), 9), round(float(y), 9)) for x, y in points})
    if len(unique) <= 1:
        return tuple(unique)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return tuple(lower[:-1] + upper[:-1])


def _polygon_distance(
    first: Sequence[Sequence[float]],
    second: Sequence[Sequence[float]],
) -> Optional[float]:
    if len(first) < 3 or len(second) < 3:
        return None
    if any(point_in_polygon(x, y, second) for x, y in first):
        return 0.0
    if any(point_in_polygon(x, y, first) for x, y in second):
        return 0.0
    best = float("inf")
    for index in range(len(first)):
        a = first[index]
        b = first[(index + 1) % len(first)]
        for other in range(len(second)):
            c = second[other]
            d = second[(other + 1) % len(second)]
            distance = segment_to_segment_distance(
                a[0], a[1], b[0], b[1], c[0], c[1], d[0], d[1]
            )
            if distance < best:
                best = distance
    return None if math.isinf(best) else best


def _point_polygon_distance(
    x: float, y: float, polygon: Sequence[Sequence[float]]
) -> Optional[float]:
    if len(polygon) < 3:
        return None
    if point_in_polygon(x, y, polygon):
        return 0.0
    best = float("inf")
    for index in range(len(polygon)):
        a = polygon[index]
        b = polygon[(index + 1) % len(polygon)]
        distance = point_to_segment_distance(x, y, a[0], a[1], b[0], b[1])
        if distance < best:
            best = distance
    return None if math.isinf(best) else best


def _actor_polygon(actor: ActorRecord) -> Optional[tuple[tuple[float, float], ...]]:
    if len(actor.ground_footprint) >= 3:
        return actor.ground_footprint
    if actor.world_box is not None:
        polygon = ground_footprint_polygon(actor.world_box)
        if len(polygon) >= 3:
            return polygon
    return None


def _static_polygon(
    item: StaticObstacle,
) -> Optional[tuple[tuple[float, float], ...]]:
    if len(item.ground_footprint) >= 3:
        return item.ground_footprint
    if item.world_box is not None:
        polygon = ground_footprint_polygon(item.world_box)
        if len(polygon) >= 3:
            return polygon
    return None


def _record_location(record: Any) -> Optional[tuple[float, float]]:
    location = getattr(record, "world_location", None)
    if location is None:
        location = getattr(record, "transform_location", None)
    if location is not None:
        return (float(location.x), float(location.y))
    box = getattr(record, "world_box", None)
    if box is not None:
        return (float(box.center.x), float(box.center.y))
    return None


def _relevant_to_polygon(
    record: Any,
    polygon: Sequence[Sequence[float]],
    max_distance_m: float,
) -> bool:
    location = _record_location(record)
    if location is None:
        return True
    distance = _point_polygon_distance(location[0], location[1], polygon)
    return distance is not None and distance <= max_distance_m


# --------------------------------------------------------------------------- #
# Assessment result types
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class PreflightCheck:
    name: str
    status: str
    reason: str
    evidence: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        _nonblank(self.name, "name")
        if self.status not in (
            CHECK_PASS,
            CHECK_FAIL,
            CHECK_UNKNOWN,
            CHECK_INFEASIBLE,
            CHECK_INVALID,
        ):
            raise ValueError(f"unknown check status {self.status!r}")
        _nonblank(self.reason, "reason")

    def to_metadata(self) -> dict:
        return {
            "name": self.name,
            "status": self.status,
            "reason": self.reason,
            "evidence": dict(self.evidence),
        }


@dataclass(frozen=True)
class AlignmentRegionAssessment:
    outcome: str
    reasons: tuple[str, ...]
    checks: tuple[PreflightCheck, ...]
    envelopes: Mapping[str, Any]
    association: Mapping[str, Any]
    capture_status: str
    frame: Optional[int]
    map_name: Optional[str]
    ego_actor_id: Optional[int]
    non_claims: tuple[str, ...]
    config: Mapping[str, Any]

    def __post_init__(self) -> None:
        if self.outcome not in (
            PREFLIGHT_PASS,
            PREFLIGHT_BLOCKED,
            PREFLIGHT_UNKNOWN,
            PREFLIGHT_INFEASIBLE,
        ):
            raise ValueError(f"unknown outcome {self.outcome!r}")

    def to_metadata(self) -> dict:
        return {
            "schema_version": PREFLIGHT_SCHEMA_VERSION,
            "outcome": self.outcome,
            "reasons": list(self.reasons),
            "checks": [check.to_metadata() for check in self.checks],
            "envelopes": dict(self.envelopes),
            "association": dict(self.association),
            "capture_status": self.capture_status,
            "frame": self.frame,
            "map_name": self.map_name,
            "ego_actor_id": self.ego_actor_id,
            "non_claims": list(self.non_claims),
            "config": dict(self.config),
        }


_NON_CLAIMS = (
    "PREFLIGHT_PASS certifies only the declared geometric envelopes against "
    "the captured static evidence; it does not certify a steering response, "
    "yaw rate or trackability.",
    "CAP-16.03.06-03 real measurements are required before claiming any "
    "steering command -> yaw response.",
    "World bounding boxes are conservative envelopes, not collision meshes.",
    "UNKNOWN evidence is never interpreted as clear space.",
    "GetWheelSteerAngle is not used as an actual wheel steering angle.",
)


def _check(
    name: str,
    status: str,
    reason: str,
    **evidence: Any,
) -> PreflightCheck:
    return PreflightCheck(name=name, status=status, reason=reason, evidence=evidence)


def _aggregate(checks: Sequence[PreflightCheck]) -> tuple[str, tuple[str, ...]]:
    reasons = tuple(
        check.reason for check in checks if check.status != CHECK_PASS
    )
    if any(check.status == CHECK_INVALID for check in checks):
        return PREFLIGHT_UNKNOWN, reasons
    if any(check.status == CHECK_INFEASIBLE for check in checks):
        return PREFLIGHT_INFEASIBLE, reasons
    if any(check.status == CHECK_FAIL for check in checks):
        return PREFLIGHT_BLOCKED, reasons
    if any(check.status == CHECK_UNKNOWN for check in checks):
        return PREFLIGHT_UNKNOWN, reasons
    return PREFLIGHT_PASS, reasons


# --------------------------------------------------------------------------- #
# Individual checks
# --------------------------------------------------------------------------- #


def _check_capture(
    capture: Any,
    *,
    expected_frame: Optional[int],
    expected_map_name: Optional[str],
) -> PreflightCheck:
    if not isinstance(capture, AlignmentSceneCapture):
        return _check(
            "capture", CHECK_UNKNOWN, "CAPTURE_MISSING_NOT_ALIGNMENT_CAPTURE"
        )
    if capture.capture_status == CAPTURE_INVALID:
        if capture.frame_consistency != CAPTURE_COMPLETE:
            return _check("capture", CHECK_INVALID, "FRAME_MISMATCH")
        if capture.map_identity_status != CAPTURE_COMPLETE:
            return _check("capture", CHECK_INVALID, "MAP_IDENTITY_MISMATCH")
        return _check("capture", CHECK_INVALID, "CAPTURE_INVALID")
    if capture.frame_consistency != CAPTURE_COMPLETE:
        return _check("capture", CHECK_INVALID, "FRAME_MISMATCH")
    if capture.map_identity_status != CAPTURE_COMPLETE:
        return _check("capture", CHECK_INVALID, "MAP_IDENTITY_MISMATCH")
    if capture.capture_status != CAPTURE_COMPLETE:
        return _check("capture", CHECK_UNKNOWN, "CAPTURE_INCOMPLETE")
    if capture.snapshot.collection_status.overall != COLLECTION_COMPLETE:
        return _check("capture", CHECK_UNKNOWN, "SCENE_COLLECTION_INCOMPLETE")
    if expected_frame is not None and capture.frame != expected_frame:
        return _check("capture", CHECK_INVALID, "EXPECTED_FRAME_MISMATCH")
    if expected_map_name is not None and capture.map_name != expected_map_name:
        return _check("capture", CHECK_INVALID, "EXPECTED_MAP_MISMATCH")
    return _check(
        "capture",
        CHECK_PASS,
        "CAPTURE_COMPLETE",
        frame=capture.frame,
        map_name=capture.map_name,
        capture_status=capture.capture_status,
    )


def _check_ego_footprint(
    capture: AlignmentSceneCapture,
    target: AlignmentTarget,
    config: AlignmentPreflightConfig,
) -> PreflightCheck:
    ego = capture.ego
    if not ego.available:
        return _check("ego_footprint", CHECK_UNKNOWN, "EGO_UNAVAILABLE")
    if ego.world_location is None or ego.world_rotation is None:
        return _check("ego_footprint", CHECK_UNKNOWN, "EGO_POSE_UNKNOWN")
    if ego.bounding_box is None or ego.bounding_box_status != SECTION_COMPLETE:
        return _check("ego_footprint", CHECK_UNKNOWN, "EGO_BBOX_UNKNOWN")
    if ego.length_m is None or ego.width_m is None:
        return _check("ego_footprint", CHECK_UNKNOWN, "EGO_DIMENSIONS_UNKNOWN")
    if not ego.ground_footprint:
        return _check("ego_footprint", CHECK_UNKNOWN, "EGO_FOOTPRINT_UNKNOWN")
    length_error = abs(ego.length_m - target.footprint.length)
    width_error = abs(ego.width_m - target.footprint.width)
    if (
        length_error > config.footprint_dimension_tolerance_m
        or width_error > config.footprint_dimension_tolerance_m
    ):
        return _check(
            "ego_footprint",
            CHECK_FAIL,
            "FOOTPRINT_CONFIGURATION_MISMATCH",
            ego_length_m=ego.length_m,
            ego_width_m=ego.width_m,
            target_length_m=target.footprint.length,
            target_width_m=target.footprint.width,
            length_error_m=length_error,
            width_error_m=width_error,
            tolerance_m=config.footprint_dimension_tolerance_m,
        )
    return _check(
        "ego_footprint",
        CHECK_PASS,
        "EGO_FOOTPRINT_MATCHES_TARGET",
        ego_length_m=ego.length_m,
        ego_width_m=ego.width_m,
        footprint_vertex_count=len(ego.ground_footprint),
    )


def _check_region(
    capture: AlignmentSceneCapture,
    target: AlignmentTarget,
) -> PreflightCheck:
    ego = capture.ego
    if ego.world_location is None:
        return _check("region", CHECK_UNKNOWN, "EGO_LOCATION_UNKNOWN")
    if not _point_in_rect(
        ego.world_location.x, ego.world_location.y, target
    ):
        return _check(
            "region",
            CHECK_FAIL,
            "EGO_OUTSIDE_EXPERIMENT_REGION",
            ego_x_m=ego.world_location.x,
            ego_y_m=ego.world_location.y,
        )
    if not _point_in_rect(target.reference_xy[0], target.reference_xy[1], target):
        return _check(
            "region", CHECK_INFEASIBLE, "TARGET_REFERENCE_OUTSIDE_REGION"
        )
    region = _region_polygon(target)
    distance = _polygon_distance(region, target.bay_polygon)
    if distance is None:
        return _check("region", CHECK_UNKNOWN, "REGION_BAY_DISTANCE_UNKNOWN")
    if distance <= _EPS:
        return _check(
            "region",
            CHECK_INFEASIBLE,
            "EXPERIMENT_REGION_OVERLAPS_BAY",
            region_bay_distance_m=0.0,
        )
    return _check(
        "region",
        CHECK_PASS,
        "EGO_AND_TARGET_INSIDE_REGION",
        region_bay_distance_m=distance,
    )


def _check_vehicle_configuration(
    capture: AlignmentSceneCapture,
) -> PreflightCheck:
    payload = capture.vehicle_configuration
    if payload is None:
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "VEHICLE_CONFIGURATION_MISSING",
        )
    if not isinstance(payload, Mapping):
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "VEHICLE_CONFIGURATION_INVALID",
        )
    configuration = payload.get("configuration")
    config_hash = payload.get("configuration_hash")
    if not isinstance(configuration, Mapping):
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "VEHICLE_CONFIGURATION_BODY_MISSING",
        )
    if type(config_hash) is not str or not config_hash.strip():
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "VEHICLE_CONFIGURATION_HASH_MISSING",
        )
    physics = configuration.get("physics_control")
    if not isinstance(physics, Mapping):
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "VEHICLE_PHYSICS_CONFIGURATION_MISSING",
        )
    wheels = physics.get("wheels")
    if not isinstance(wheels, (list, tuple)) or not wheels:
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "VEHICLE_WHEEL_CONFIGURATION_MISSING",
        )
    curve = physics.get("steering_curve")
    if not isinstance(curve, (list, tuple)) or not curve:
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "VEHICLE_STEERING_CURVE_MISSING",
        )
    world_settings = configuration.get("world_settings")
    if not isinstance(world_settings, Mapping):
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "WORLD_SETTINGS_MISSING",
        )
    if world_settings.get("synchronous_mode") is not True:
        return _check(
            "vehicle_configuration",
            CHECK_FAIL,
            "WORLD_NOT_SYNCHRONOUS",
        )
    fixed_dt = world_settings.get("fixed_delta_seconds_s")
    if fixed_dt is None or float(fixed_dt) <= 0.0:
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "FIXED_DELTA_SECONDS_UNKNOWN",
        )
    map_name = configuration.get("map_name")
    if type(map_name) is not str or not map_name.strip():
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "MAP_NAME_MISSING",
        )
    if capture.map_name is not None and map_name != capture.map_name:
        return _check(
            "vehicle_configuration",
            CHECK_FAIL,
            "MAP_IDENTITY_MISMATCH",
            configuration_map_name=map_name,
            capture_map_name=capture.map_name,
        )
    controller = configuration.get("controller_parameters")
    if not isinstance(controller, Mapping) or not controller:
        return _check(
            "vehicle_configuration",
            CHECK_UNKNOWN,
            "CONTROLLER_PARAMETERS_MISSING",
        )
    config_actor_id = payload.get("vehicle_actor_id")
    if (
        config_actor_id is not None
        and capture.ego.actor_id is not None
        and int(config_actor_id) != capture.ego.actor_id
    ):
        return _check(
            "vehicle_configuration",
            CHECK_FAIL,
            "VEHICLE_ACTOR_ID_MISMATCH",
            configuration_actor_id=int(config_actor_id),
            ego_actor_id=capture.ego.actor_id,
        )
    config_blueprint = payload.get("vehicle_blueprint_id")
    if config_blueprint is None:
        config_blueprint = configuration.get("vehicle_type_id")
    if (
        isinstance(config_blueprint, str)
        and config_blueprint
        and capture.ego.type_id
        and config_blueprint != capture.ego.type_id
    ):
        return _check(
            "vehicle_configuration",
            CHECK_FAIL,
            "VEHICLE_BLUEPRINT_MISMATCH",
            configuration_blueprint=config_blueprint,
            ego_type_id=capture.ego.type_id,
        )
    return _check(
        "vehicle_configuration",
        CHECK_PASS,
        "VEHICLE_CONFIGURATION_COMPLETE",
        configuration_hash=config_hash,
        vehicle_actor_id=config_actor_id,
        vehicle_blueprint_id=config_blueprint,
        synchronous_mode=True,
    )


def _check_actor_association(
    capture: AlignmentSceneCapture,
) -> PreflightCheck:
    ego = capture.ego
    if ego.actor_id is None:
        return _check(
            "actor_association", CHECK_UNKNOWN, "EGO_ACTOR_ID_MISSING"
        )
    if capture.frame is None:
        return _check("actor_association", CHECK_UNKNOWN, "FRAME_MISSING")
    if ego.frame is not None and ego.frame != capture.frame:
        return _check(
            "actor_association",
            CHECK_INVALID,
            "EGO_FRAME_MISMATCH",
            ego_frame=ego.frame,
            capture_frame=capture.frame,
        )
    region = _region_polygon_for_capture(capture)
    for actor in capture.snapshot.actors:
        if actor.frame is not None and actor.frame != capture.frame:
            return _check(
                "actor_association",
                CHECK_INVALID,
                "ACTOR_FRAME_MISMATCH",
                actor_id=actor.actor_id,
                actor_frame=actor.frame,
                capture_frame=capture.frame,
            )
        if actor.identity_status != SECTION_COMPLETE:
            if region is None or _relevant_to_polygon(
                actor, region, 5.0
            ):
                return _check(
                    "actor_association",
                    CHECK_UNKNOWN,
                    "ACTOR_IDENTITY_UNKNOWN",
                    identity_key=actor.identity_key,
                )
    return _check(
        "actor_association",
        CHECK_PASS,
        "ACTOR_EVIDENCE_ASSOCIATED",
        actor_count=len(capture.snapshot.actors),
    )


def _region_polygon_for_capture(
    capture: AlignmentSceneCapture,
) -> Optional[tuple[tuple[float, float], ...]]:
    """Use the captured ego position as a local relevance proxy.

    Actor association must not fail because an unrelated actor elsewhere in a
    40 m capture has an unknown id. This proxy is only a relevance filter; it
    is never used as a safety clearance.
    """

    ego = capture.ego
    if ego.world_location is None:
        return None
    x, y = ego.world_location.x, ego.world_location.y
    return ((x - 5.0, y - 5.0), (x + 5.0, y - 5.0), (x + 5.0, y + 5.0), (x - 5.0, y + 5.0))


def _envelope_footprint_polygons(
    envelope: SteeringEnvelope,
    ego: EgoState,
    target: AlignmentTarget,
) -> tuple[tuple[EnvelopePose, ...], tuple[tuple[float, float], ...]]:
    location = ego.world_location
    rotation = ego.world_rotation
    if location is None or rotation is None:
        raise ValueError("ego pose unavailable")
    poses = envelope.poses(
        location.x, location.y, math.radians(rotation.yaw_deg)
    )
    corners = []
    for pose in poses:
        corners.extend(target.footprint.corners(pose.x_m, pose.y_m, pose.yaw_rad))
    return poses, _convex_hull(corners)


def _check_static_obstacles(
    name: str,
    capture: AlignmentSceneCapture,
    swept_hull: Sequence[Sequence[float]],
    *,
    required_clearance_m: float,
    evidence_radius_m: float,
) -> PreflightCheck:
    best: Optional[float] = None
    best_object = None
    for item in capture.snapshot.static_obstacles:
        polygon = _static_polygon(item)
        if polygon is None:
            if _relevant_to_polygon(item, swept_hull, evidence_radius_m):
                return _check(
                    name,
                    CHECK_UNKNOWN,
                    "STATIC_OBSTACLE_GEOMETRY_UNKNOWN",
                    object_id=item.object_id,
                )
            continue
        distance = _polygon_distance(swept_hull, polygon)
        if distance is None:
            return _check(
                name,
                CHECK_UNKNOWN,
                "STATIC_OBSTACLE_CLEARANCE_UNKNOWN",
                object_id=item.object_id,
            )
        if distance > evidence_radius_m:
            continue
        if best is None or distance < best:
            best = distance
            best_object = item.object_id
        if distance < required_clearance_m:
            return _check(
                name,
                CHECK_FAIL,
                "STATIC_OBSTACLE_CLEARANCE",
                object_id=item.object_id,
                distance_m=distance,
                required_m=required_clearance_m,
            )
    return _check(
        name,
        CHECK_PASS,
        "STATIC_OBSTACLE_CLEARANCE_OK",
        min_clearance_m=best,
        nearest_object_id=best_object,
    )


def _check_dynamic_obstacles(
    name: str,
    capture: AlignmentSceneCapture,
    swept_hull: Sequence[Sequence[float]],
    *,
    uncertainty_m: float,
    clearance_m: float,
) -> PreflightCheck:
    required = max(uncertainty_m, clearance_m)
    observed: list[dict] = []
    for actor in capture.snapshot.dynamic_obstacles:
        polygon = _actor_polygon(actor)
        if polygon is None:
            if _relevant_to_polygon(actor, swept_hull, required + 2.0):
                return _check(
                    name,
                    CHECK_UNKNOWN,
                    "DYNAMIC_OBSTACLE_GEOMETRY_UNKNOWN",
                    actor_id=actor.actor_id,
                    identity_key=actor.identity_key,
                )
            continue
        distance = _polygon_distance(swept_hull, polygon)
        if distance is None:
            return _check(
                name,
                CHECK_UNKNOWN,
                "DYNAMIC_OBSTACLE_CLEARANCE_UNKNOWN",
                actor_id=actor.actor_id,
            )
        observed.append(
            {
                "actor_id": actor.actor_id,
                "distance_m": distance,
                "kind": actor.kind,
            }
        )
        if distance <= required:
            return _check(
                name,
                CHECK_FAIL,
                "DYNAMIC_OBSTACLE_IN_ENVELOPE",
                actor_id=actor.actor_id,
                distance_m=distance,
                required_m=required,
            )
    return _check(
        name,
        CHECK_PASS,
        "DYNAMIC_OBSTACLE_UNCERTAINTY_OK",
        required_m=required,
        observed=observed,
    )


def _check_envelope(
    envelope_name: str,
    envelope: SteeringEnvelope,
    capture: AlignmentSceneCapture,
    target: AlignmentTarget,
    config: AlignmentPreflightConfig,
) -> tuple[list[PreflightCheck], dict]:
    checks: list[PreflightCheck] = []
    prefix = envelope_name.lower()
    if envelope.direction != envelope_name:
        checks.append(
            _check(
                f"{prefix}_direction",
                CHECK_UNKNOWN,
                "ENVELOPE_DIRECTION_MISMATCH",
                expected=envelope_name,
                actual=envelope.direction,
            )
        )
        return checks, {"direction": envelope.direction, "poses": []}
    try:
        poses, swept_hull = _envelope_footprint_polygons(
            envelope, capture.ego, target
        )
    except Exception as error:
        checks.append(
            _check(
                f"{prefix}_geometry",
                CHECK_UNKNOWN,
                "ENVELOPE_GEOMETRY_UNAVAILABLE",
                error=f"{type(error).__name__}: {error}",
            )
        )
        return checks, {"direction": envelope.direction, "poses": []}

    outside = [
        pose for pose in poses if not _point_in_rect(pose.x_m, pose.y_m, target)
    ]
    if outside:
        checks.append(
            _check(
                f"{prefix}_region",
                CHECK_INFEASIBLE,
                "ENVELOPE_OUTSIDE_REGION",
                outside_pose_count=len(outside),
                first_outside=outside[0].to_metadata(),
            )
        )
    else:
        checks.append(
            _check(
                f"{prefix}_region",
                CHECK_PASS,
                "ENVELOPE_INSIDE_REGION",
                pose_count=len(poses),
            )
        )

    required_boundary = (
        config.required_boundary_clearance_m
        if config.required_boundary_clearance_m is not None
        else target.tolerances.boundary_clearance_m
    )
    boundary_distance = _polygon_distance(swept_hull, target.bay_polygon)
    if boundary_distance is None:
        checks.append(
            _check(
                f"{prefix}_boundary",
                CHECK_UNKNOWN,
                "ENVELOPE_BOUNDARY_CLEARANCE_UNKNOWN",
            )
        )
    elif boundary_distance < required_boundary:
        checks.append(
            _check(
                f"{prefix}_boundary",
                CHECK_FAIL,
                "ENVELOPE_BOUNDARY_CLEARANCE",
                distance_m=boundary_distance,
                required_m=required_boundary,
            )
        )
    else:
        checks.append(
            _check(
                f"{prefix}_boundary",
                CHECK_PASS,
                "ENVELOPE_BOUNDARY_CLEARANCE_OK",
                distance_m=boundary_distance,
                required_m=required_boundary,
            )
        )

    required_obstacle = (
        config.required_obstacle_clearance_m
        if config.required_obstacle_clearance_m is not None
        else target.tolerances.obstacle_clearance_m
    )
    checks.append(
        _check_static_obstacles(
            f"{prefix}_static",
            capture,
            swept_hull,
            required_clearance_m=required_obstacle,
            evidence_radius_m=config.obstacle_evidence_radius_m,
        )
    )
    checks.append(
        _check_dynamic_obstacles(
            f"{prefix}_dynamic",
            capture,
            swept_hull,
            uncertainty_m=config.dynamic_uncertainty_m,
            clearance_m=config.dynamic_obstacle_clearance_m,
        )
    )
    evidence = {
        "direction": envelope.direction,
        "envelope": envelope.to_metadata(),
        "poses": [pose.to_metadata() for pose in poses],
        "swept_hull_xy_m": [[round(x, 6), round(y, 6)] for x, y in swept_hull],
        "boundary_clearance_m": _round(boundary_distance),
        "required_boundary_clearance_m": required_boundary,
        "required_obstacle_clearance_m": required_obstacle,
    }
    return checks, evidence


def _first_stopping_violation(
    capture: AlignmentSceneCapture,
    target: AlignmentTarget,
    config: AlignmentPreflightConfig,
    *,
    required_obstacle_m: float,
    required_boundary_m: float,
) -> tuple[Optional[float], Optional[str], Optional[str], Optional[str]]:
    ego = capture.ego
    location = ego.world_location
    rotation = ego.world_rotation
    if location is None or rotation is None:
        return None, None, None, "EGO_POSE_UNKNOWN"
    yaw = math.radians(rotation.yaw_deg)
    distance = 0.0
    while distance <= config.max_forward_scan_m + _EPS:
        x = location.x + distance * math.cos(yaw)
        y = location.y + distance * math.sin(yaw)
        corners = target.footprint.corners(x, y, yaw)
        boundary = _polygon_distance(corners, target.bay_polygon)
        if boundary is not None and boundary < required_boundary_m:
            return distance, "BAY_BOUNDARY", None, None
        for item in capture.snapshot.static_obstacles:
            polygon = _static_polygon(item)
            if polygon is None:
                if _relevant_to_polygon(item, corners, config.obstacle_evidence_radius_m):
                    return None, None, None, "STATIC_OBSTACLE_GEOMETRY_UNKNOWN"
                continue
            obstacle_distance = _polygon_distance(corners, polygon)
            if obstacle_distance is None:
                return None, None, None, "STATIC_OBSTACLE_CLEARANCE_UNKNOWN"
            if obstacle_distance > config.obstacle_evidence_radius_m:
                continue
            if obstacle_distance < required_obstacle_m:
                return distance, "STATIC_OBSTACLE", item.object_id, None
        required_dynamic = max(
            config.dynamic_uncertainty_m, config.dynamic_obstacle_clearance_m
        )
        for actor in capture.snapshot.dynamic_obstacles:
            polygon = _actor_polygon(actor)
            if polygon is None:
                if _relevant_to_polygon(actor, corners, required_dynamic + 2.0):
                    return None, None, None, "DYNAMIC_OBSTACLE_GEOMETRY_UNKNOWN"
                continue
            obstacle_distance = _polygon_distance(corners, polygon)
            if obstacle_distance is None:
                return None, None, None, "DYNAMIC_OBSTACLE_CLEARANCE_UNKNOWN"
            if obstacle_distance <= required_dynamic:
                return distance, "DYNAMIC_OBSTACLE", actor.identity_key, None
        distance += config.forward_scan_step_m
    return None, None, None, "STOPPING_DISTANCE_SCAN_HORIZON"


def _check_stopping_distance(
    capture: AlignmentSceneCapture,
    target: AlignmentTarget,
    config: AlignmentPreflightConfig,
) -> PreflightCheck:
    ego = capture.ego
    if ego.speed_mps is None:
        return _check(
            "stopping_distance", CHECK_UNKNOWN, "EGO_SPEED_UNKNOWN"
        )
    if config.max_speed_mps is None:
        return _check(
            "stopping_distance", CHECK_UNKNOWN, "MAX_SPEED_UNVERIFIED"
        )
    if config.stopping_decel_mps2 is None:
        return _check(
            "stopping_distance",
            CHECK_UNKNOWN,
            "STOPPING_DECELERATION_UNVERIFIED",
        )
    if ego.speed_mps > config.max_speed_mps + _EPS:
        return _check(
            "stopping_distance",
            CHECK_FAIL,
            "EGO_SPEED_ABOVE_EXPERIMENT_CAP",
            ego_speed_mps=ego.speed_mps,
            max_speed_mps=config.max_speed_mps,
        )
    stopping_distance = (
        config.max_speed_mps * config.max_speed_mps
        / (2.0 * config.stopping_decel_mps2)
    )
    required_obstacle = (
        config.required_obstacle_clearance_m
        if config.required_obstacle_clearance_m is not None
        else target.tolerances.obstacle_clearance_m
    )
    required_boundary = (
        config.required_boundary_clearance_m
        if config.required_boundary_clearance_m is not None
        else target.tolerances.boundary_clearance_m
    )
    available, kind, object_id, unknown_reason = _first_stopping_violation(
        capture,
        target,
        config,
        required_obstacle_m=required_obstacle,
        required_boundary_m=required_boundary,
    )
    if unknown_reason is not None:
        return _check(
            "stopping_distance",
            CHECK_UNKNOWN,
            unknown_reason,
            stopping_distance_m=stopping_distance,
            max_speed_mps=config.max_speed_mps,
            stopping_decel_mps2=config.stopping_decel_mps2,
        )
    if available is None:
        return _check(
            "stopping_distance",
            CHECK_UNKNOWN,
            "AVAILABLE_STOPPING_DISTANCE_UNKNOWN",
            stopping_distance_m=stopping_distance,
        )
    if stopping_distance > available + _EPS:
        return _check(
            "stopping_distance",
            CHECK_FAIL,
            "INSUFFICIENT_STOPPING_DISTANCE",
            stopping_distance_m=stopping_distance,
            available_distance_m=available,
            first_limit=kind,
            first_limit_object_id=object_id,
        )
    return _check(
        "stopping_distance",
        CHECK_PASS,
        "STOPPING_DISTANCE_AVAILABLE",
        stopping_distance_m=stopping_distance,
        available_distance_m=available,
        first_limit=kind,
        first_limit_object_id=object_id,
    )


def _check_trackability_declaration(
    config: AlignmentPreflightConfig,
) -> PreflightCheck:
    if config.trackability_assumption != TRACKABILITY_UNVERIFIED_BOUND_ONLY:
        return _check(
            "trackability_declaration",
            CHECK_UNKNOWN,
            "TRACKABILITY_ASSUMPTION_NOT_DECLARED_AS_BOUND",
            actual=config.trackability_assumption,
        )
    return _check(
        "trackability_declaration",
        CHECK_PASS,
        "TRACKABILITY_DECLARED_UNVERIFIED_BOUND_ONLY",
        assumption=config.trackability_assumption,
        note="PREFLIGHT_PASS does not certify trackability",
    )


# --------------------------------------------------------------------------- #
# Open-region assessment (no bay assumption)
# --------------------------------------------------------------------------- #


def _in_bounds(
    x: float,
    y: float,
    *,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
) -> bool:
    return x_min <= x <= x_max and y_min <= y <= y_max


def _validate_region(
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
) -> Optional[str]:
    try:
        values = [float(value) for value in (x_min, x_max, y_min, y_max)]
    except (TypeError, ValueError):
        return "REGION_BOUNDS_INVALID"
    if not all(math.isfinite(value) for value in values):
        return "REGION_BOUNDS_INVALID"
    if values[0] >= values[1] or values[2] >= values[3]:
        return "REGION_BOUNDS_INVALID"
    return None


def _check_open_region(
    capture: AlignmentSceneCapture,
    *,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
) -> PreflightCheck:
    invalid = _validate_region(x_min, x_max, y_min, y_max)
    if invalid is not None:
        return _check("open_region", CHECK_INFEASIBLE, invalid)
    ego = capture.ego
    if ego.world_location is None:
        return _check("open_region", CHECK_UNKNOWN, "EGO_LOCATION_UNKNOWN")
    if not _in_bounds(
        ego.world_location.x,
        ego.world_location.y,
        x_min=x_min,
        x_max=x_max,
        y_min=y_min,
        y_max=y_max,
    ):
        return _check(
            "open_region",
            CHECK_FAIL,
            "EGO_OUTSIDE_EXPERIMENT_REGION",
            ego_x_m=ego.world_location.x,
            ego_y_m=ego.world_location.y,
        )
    return _check(
        "open_region",
        CHECK_PASS,
        "EGO_INSIDE_DECLARED_OPEN_REGION",
        region={
            "x_min": float(x_min),
            "x_max": float(x_max),
            "y_min": float(y_min),
            "y_max": float(y_max),
        },
    )


def _check_open_envelope(
    envelope_name: str,
    envelope: SteeringEnvelope,
    capture: AlignmentSceneCapture,
    footprint: Footprint,
    config: AlignmentPreflightConfig,
    *,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
) -> tuple[list[PreflightCheck], dict]:
    checks: list[PreflightCheck] = []
    prefix = envelope_name.lower()
    if envelope.direction != envelope_name:
        checks.append(
            _check(
                f"{prefix}_direction",
                CHECK_UNKNOWN,
                "ENVELOPE_DIRECTION_MISMATCH",
                expected=envelope_name,
                actual=envelope.direction,
            )
        )
        return checks, {"direction": envelope.direction, "poses": []}
    try:
        poses, swept_hull = _envelope_footprint_polygons(
            envelope, capture.ego, SimpleNamespace(footprint=footprint)
        )
    except Exception as error:
        checks.append(
            _check(
                f"{prefix}_geometry",
                CHECK_UNKNOWN,
                "ENVELOPE_GEOMETRY_UNAVAILABLE",
                error=f"{type(error).__name__}: {error}",
            )
        )
        return checks, {"direction": envelope.direction, "poses": []}

    outside = [
        pose
        for pose in poses
        if not _in_bounds(
            pose.x_m,
            pose.y_m,
            x_min=x_min,
            x_max=x_max,
            y_min=y_min,
            y_max=y_max,
        )
    ]
    if outside:
        checks.append(
            _check(
                f"{prefix}_region",
                CHECK_INFEASIBLE,
                "ENVELOPE_OUTSIDE_REGION",
                outside_pose_count=len(outside),
                first_outside=outside[0].to_metadata(),
            )
        )
    else:
        checks.append(
            _check(
                f"{prefix}_region",
                CHECK_PASS,
                "ENVELOPE_INSIDE_REGION",
                pose_count=len(poses),
            )
        )

    required_obstacle = (
        config.required_obstacle_clearance_m
        if config.required_obstacle_clearance_m is not None
        else AlignmentTolerances().obstacle_clearance_m
    )
    checks.append(
        _check_static_obstacles(
            f"{prefix}_static",
            capture,
            swept_hull,
            required_clearance_m=required_obstacle,
            evidence_radius_m=config.obstacle_evidence_radius_m,
        )
    )
    checks.append(
        _check_dynamic_obstacles(
            f"{prefix}_dynamic",
            capture,
            swept_hull,
            uncertainty_m=config.dynamic_uncertainty_m,
            clearance_m=config.dynamic_obstacle_clearance_m,
        )
    )
    evidence = {
        "direction": envelope.direction,
        "envelope": envelope.to_metadata(),
        "poses": [pose.to_metadata() for pose in poses],
        "swept_hull_xy_m": [[round(x, 6), round(y, 6)] for x, y in swept_hull],
        "boundary_check": "NOT_APPLICABLE_OPEN_REGION",
        "required_obstacle_clearance_m": required_obstacle,
    }
    return checks, evidence


def _first_stopping_violation_open(
    capture: AlignmentSceneCapture,
    footprint: Footprint,
    config: AlignmentPreflightConfig,
    *,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    required_obstacle_m: float,
) -> tuple[Optional[float], Optional[str], Optional[str], Optional[str]]:
    ego = capture.ego
    location = ego.world_location
    rotation = ego.world_rotation
    if location is None or rotation is None:
        return None, None, None, "EGO_POSE_UNKNOWN"
    yaw = math.radians(rotation.yaw_deg)
    distance = 0.0
    previous = 0.0
    while distance <= config.max_forward_scan_m + _EPS:
        x = location.x + distance * math.cos(yaw)
        y = location.y + distance * math.sin(yaw)
        if not _in_bounds(
            x, y, x_min=x_min, x_max=x_max, y_min=y_min, y_max=y_max
        ):
            return previous, "REGION_BOUNDARY", None, None
        corners = footprint.corners(x, y, yaw)
        for item in capture.snapshot.static_obstacles:
            polygon = _static_polygon(item)
            if polygon is None:
                if _relevant_to_polygon(item, corners, config.obstacle_evidence_radius_m):
                    return None, None, None, "STATIC_OBSTACLE_GEOMETRY_UNKNOWN"
                continue
            obstacle_distance = _polygon_distance(corners, polygon)
            if obstacle_distance is None:
                return None, None, None, "STATIC_OBSTACLE_CLEARANCE_UNKNOWN"
            if obstacle_distance > config.obstacle_evidence_radius_m:
                continue
            if obstacle_distance < required_obstacle_m:
                return distance, "STATIC_OBSTACLE", item.object_id, None
        required_dynamic = max(
            config.dynamic_uncertainty_m, config.dynamic_obstacle_clearance_m
        )
        for actor in capture.snapshot.dynamic_obstacles:
            polygon = _actor_polygon(actor)
            if polygon is None:
                if _relevant_to_polygon(actor, corners, required_dynamic + 2.0):
                    return None, None, None, "DYNAMIC_OBSTACLE_GEOMETRY_UNKNOWN"
                continue
            obstacle_distance = _polygon_distance(corners, polygon)
            if obstacle_distance is None:
                return None, None, None, "DYNAMIC_OBSTACLE_CLEARANCE_UNKNOWN"
            if obstacle_distance <= required_dynamic:
                return distance, "DYNAMIC_OBSTACLE", actor.identity_key, None
        previous = distance
        distance += config.forward_scan_step_m
    return None, None, None, "STOPPING_DISTANCE_SCAN_HORIZON"


def _check_stopping_distance_open(
    capture: AlignmentSceneCapture,
    footprint: Footprint,
    config: AlignmentPreflightConfig,
    *,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
) -> PreflightCheck:
    ego = capture.ego
    if ego.speed_mps is None:
        return _check(
            "stopping_distance", CHECK_UNKNOWN, "EGO_SPEED_UNKNOWN"
        )
    if config.max_speed_mps is None:
        return _check(
            "stopping_distance", CHECK_UNKNOWN, "MAX_SPEED_UNVERIFIED"
        )
    if config.stopping_decel_mps2 is None:
        return _check(
            "stopping_distance",
            CHECK_UNKNOWN,
            "STOPPING_DECELERATION_UNVERIFIED",
        )
    if config.required_obstacle_clearance_m is None:
        return _check(
            "stopping_distance",
            CHECK_UNKNOWN,
            "OBSTACLE_CLEARANCE_UNVERIFIED",
        )
    if ego.speed_mps > config.max_speed_mps + _EPS:
        return _check(
            "stopping_distance",
            CHECK_FAIL,
            "EGO_SPEED_ABOVE_EXPERIMENT_CAP",
            ego_speed_mps=ego.speed_mps,
            max_speed_mps=config.max_speed_mps,
        )
    stopping_distance = (
        config.max_speed_mps * config.max_speed_mps
        / (2.0 * config.stopping_decel_mps2)
    )
    available, kind, object_id, unknown_reason = _first_stopping_violation_open(
        capture,
        footprint,
        config,
        x_min=x_min,
        x_max=x_max,
        y_min=y_min,
        y_max=y_max,
        required_obstacle_m=config.required_obstacle_clearance_m,
    )
    if unknown_reason is not None:
        return _check(
            "stopping_distance",
            CHECK_UNKNOWN,
            unknown_reason,
            stopping_distance_m=stopping_distance,
            max_speed_mps=config.max_speed_mps,
            stopping_decel_mps2=config.stopping_decel_mps2,
        )
    if available is None:
        return _check(
            "stopping_distance",
            CHECK_UNKNOWN,
            "AVAILABLE_STOPPING_DISTANCE_UNKNOWN",
            stopping_distance_m=stopping_distance,
        )
    if stopping_distance > available + _EPS:
        return _check(
            "stopping_distance",
            CHECK_FAIL,
            "INSUFFICIENT_STOPPING_DISTANCE",
            stopping_distance_m=stopping_distance,
            available_distance_m=available,
            first_limit=kind,
            first_limit_object_id=object_id,
        )
    return _check(
        "stopping_distance",
        CHECK_PASS,
        "STOPPING_DISTANCE_AVAILABLE",
        stopping_distance_m=stopping_distance,
        available_distance_m=available,
        first_limit=kind,
        first_limit_object_id=object_id,
    )


def assess_open_region(
    capture: Any,
    *,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    footprint: Footprint,
    config: Any,
    expected_frame: Optional[int] = None,
    expected_map_name: Optional[str] = None,
) -> AlignmentRegionAssessment:
    """Assess a declared open reference region without assuming a bay.

    This is the generic-region counterpart of :func:`assess_alignment_region`.
    It uses the captured ego, actor and obstacle evidence and the declared
    reference region only. No painted-bay polygon is assumed. The region edge
    is used as a conservative stopping limit, not as a physical wall.
    """

    try:
        return _assess_open_region(
            capture,
            x_min=x_min,
            x_max=x_max,
            y_min=y_min,
            y_max=y_max,
            footprint=footprint,
            config=config,
            expected_frame=expected_frame,
            expected_map_name=expected_map_name,
        )
    except Exception as error:  # pragma: no cover - defensive
        return AlignmentRegionAssessment(
            outcome=PREFLIGHT_UNKNOWN,
            reasons=(f"ASSESSMENT_EXCEPTION:{type(error).__name__}:{error}",),
            checks=(
                _check(
                    "assessment",
                    CHECK_UNKNOWN,
                    "ASSESSMENT_EXCEPTION",
                    error=f"{type(error).__name__}: {error}",
                ),
            ),
            envelopes={},
            association={},
            capture_status=CAPTURE_UNKNOWN,
            frame=None,
            map_name=None,
            ego_actor_id=None,
            non_claims=_NON_CLAIMS
            + (
                "Open-region mode assumes no painted bay boundary; the declared "
                "reference region is only an experiment limit.",
            ),
            config={},
        )


def _assess_open_region(
    capture: Any,
    *,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    footprint: Footprint,
    config: Any,
    expected_frame: Optional[int],
    expected_map_name: Optional[str],
) -> AlignmentRegionAssessment:
    if not isinstance(capture, AlignmentSceneCapture):
        return _unknown_assessment(
            "CAPTURE_MISSING_NOT_ALIGNMENT_CAPTURE", capture, config
        )
    if not isinstance(footprint, Footprint):
        return _unknown_assessment("FOOTPRINT_INVALID", capture, config)
    if not isinstance(config, AlignmentPreflightConfig):
        return _unknown_assessment("PREFLIGHT_CONFIG_INVALID", capture, config)

    checks: list[PreflightCheck] = [
        _check_capture(
            capture,
            expected_frame=expected_frame,
            expected_map_name=expected_map_name,
        ),
        _check_actor_association(capture),
        _check_ego_footprint(
            capture,
            SimpleNamespace(footprint=footprint),
            config,
        ),
        _check_open_region(
            capture,
            x_min=x_min,
            x_max=x_max,
            y_min=y_min,
            y_max=y_max,
        ),
        _check_vehicle_configuration(capture),
        _check_trackability_declaration(config),
    ]

    envelope_evidence: dict[str, Any] = {}
    for name, envelope in (
        (ENVELOPE_POSITIVE, config.positive_envelope),
        (ENVELOPE_NEGATIVE, config.negative_envelope),
    ):
        envelope_checks, evidence = _check_open_envelope(
            name,
            envelope,
            capture,
            footprint,
            config,
            x_min=x_min,
            x_max=x_max,
            y_min=y_min,
            y_max=y_max,
        )
        checks.extend(envelope_checks)
        envelope_evidence[name] = evidence

    checks.append(
        _check_stopping_distance_open(
            capture,
            footprint,
            config,
            x_min=x_min,
            x_max=x_max,
            y_min=y_min,
            y_max=y_max,
        )
    )

    outcome, reasons = _aggregate(checks)
    return AlignmentRegionAssessment(
        outcome=outcome,
        reasons=reasons,
        checks=tuple(checks),
        envelopes=envelope_evidence,
        association=dict(capture.association),
        capture_status=capture.capture_status,
        frame=capture.frame,
        map_name=capture.map_name,
        ego_actor_id=capture.ego.actor_id,
        non_claims=_NON_CLAIMS
        + (
            "Open-region mode assumes no painted bay boundary; the declared "
            "reference region is only an experiment limit.",
        ),
        config=config.to_metadata(),
    )


# --------------------------------------------------------------------------- #
# Public assessment
# --------------------------------------------------------------------------- #


def assess_alignment_region(
    capture: Any,
    target: Any,
    config: Any,
    *,
    expected_frame: Optional[int] = None,
    expected_map_name: Optional[str] = None,
) -> AlignmentRegionAssessment:
    """Assess one captured scene for a bounded Alignment experiment.

    The function is total for malformed evidence: unknown input returns
    ``PREFLIGHT_UNKNOWN`` with explicit reasons. It never upgrades missing
    evidence to clear space.
    """

    try:
        return _assess_alignment_region(
            capture,
            target,
            config,
            expected_frame=expected_frame,
            expected_map_name=expected_map_name,
        )
    except Exception as error:  # pragma: no cover - defensive
        return AlignmentRegionAssessment(
            outcome=PREFLIGHT_UNKNOWN,
            reasons=(
                f"ASSESSMENT_EXCEPTION:{type(error).__name__}:{error}",
            ),
            checks=(
                _check(
                    "assessment",
                    CHECK_UNKNOWN,
                    "ASSESSMENT_EXCEPTION",
                    error=f"{type(error).__name__}: {error}",
                ),
            ),
            envelopes={},
            association={},
            capture_status=CAPTURE_UNKNOWN,
            frame=None,
            map_name=None,
            ego_actor_id=None,
            non_claims=_NON_CLAIMS,
            config={},
        )


def _assess_alignment_region(
    capture: Any,
    target: Any,
    config: Any,
    *,
    expected_frame: Optional[int],
    expected_map_name: Optional[str],
) -> AlignmentRegionAssessment:
    if not isinstance(capture, AlignmentSceneCapture):
        return _unknown_assessment(
            "CAPTURE_MISSING_NOT_ALIGNMENT_CAPTURE", capture, config
        )
    if not isinstance(target, AlignmentTarget):
        return _unknown_assessment("TARGET_INVALID", capture, config)
    if not isinstance(config, AlignmentPreflightConfig):
        return _unknown_assessment("PREFLIGHT_CONFIG_INVALID", capture, config)

    checks: list[PreflightCheck] = [
        _check_capture(
            capture,
            expected_frame=expected_frame,
            expected_map_name=expected_map_name,
        ),
        _check_actor_association(capture),
        _check_ego_footprint(capture, target, config),
        _check_region(capture, target),
        _check_vehicle_configuration(capture),
        _check_trackability_declaration(config),
    ]

    envelope_evidence: dict[str, Any] = {}
    for name, envelope in (
        (ENVELOPE_POSITIVE, config.positive_envelope),
        (ENVELOPE_NEGATIVE, config.negative_envelope),
    ):
        envelope_checks, evidence = _check_envelope(
            name, envelope, capture, target, config
        )
        checks.extend(envelope_checks)
        envelope_evidence[name] = evidence

    checks.append(_check_stopping_distance(capture, target, config))

    outcome, reasons = _aggregate(checks)
    return AlignmentRegionAssessment(
        outcome=outcome,
        reasons=reasons,
        checks=tuple(checks),
        envelopes=envelope_evidence,
        association=dict(capture.association),
        capture_status=capture.capture_status,
        frame=capture.frame,
        map_name=capture.map_name,
        ego_actor_id=capture.ego.actor_id,
        non_claims=_NON_CLAIMS,
        config=config.to_metadata(),
    )


def _unknown_assessment(
    reason: str,
    capture: Any,
    config: Any,
) -> AlignmentRegionAssessment:
    return AlignmentRegionAssessment(
        outcome=PREFLIGHT_UNKNOWN,
        reasons=(reason,),
        checks=(_check("assessment", CHECK_UNKNOWN, reason),),
        envelopes={},
        association=(
            dict(capture.association)
            if isinstance(capture, AlignmentSceneCapture)
            else {}
        ),
        capture_status=(
            capture.capture_status
            if isinstance(capture, AlignmentSceneCapture)
            else CAPTURE_UNKNOWN
        ),
        frame=(
            capture.frame if isinstance(capture, AlignmentSceneCapture) else None
        ),
        map_name=(
            capture.map_name if isinstance(capture, AlignmentSceneCapture) else None
        ),
        ego_actor_id=(
            capture.ego.actor_id
            if isinstance(capture, AlignmentSceneCapture)
            else None
        ),
        non_claims=_NON_CLAIMS,
        config=(
            config.to_metadata()
            if isinstance(config, AlignmentPreflightConfig)
            else {}
        ),
    )