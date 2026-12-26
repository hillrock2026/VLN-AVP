"""Read-only actor and collision-geometry inventory for the North Strip corridor.

CAP-12-03-07-02 modelled the strip's north edge at y=-11.0 as one continuous
``STRUCTURAL_COLUMN_BEAM`` segment. This module records what the CARLA runtime
actually contains there. It is measurement code only and is not imported by the
production slot, binding, approach, entry or completion-gate paths.

The module does not import ``carla``. Runtime collectors take the module as an
argument, which keeps the geometry and classification logic testable offline.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Iterable, Mapping, Optional, Sequence

__all__ = [
    "METRES_PER_UNREAL_CM",
    "CLASS_KNOWN_OBSTACLE",
    "CLASS_KNOWN_CLEAR_AT_TESTED_HEIGHT",
    "CLASS_UNKNOWN",
    "CLASSIFICATIONS",
    "RELATION_OVERLAPS_VEHICLE_BODY",
    "RELATION_ABOVE_VEHICLE_BODY",
    "RELATION_BELOW_VEHICLE_BODY",
    "RELATION_GROUND_SURFACE",
    "RELATION_NON_VOLUMETRIC",
    "RELATION_UNKNOWN",
    "PHYSICAL_RAY_CONFIRMED",
    "PHYSICAL_GEOMETRY_ONLY",
    "PHYSICAL_NON_VOLUMETRIC",
    "PHYSICAL_GROUND_SURFACE",
    "PHYSICAL_UNKNOWN",
    "GROUND_SURFACE_TOLERANCE_M",
    "Vec3",
    "Rotation",
    "OrientedBox",
    "SceneObject",
    "VehicleZBand",
    "RayHit",
    "RayQuery",
    "ObjectClassification",
    "SampledRun",
    "unreal_cm_to_m",
    "world_box_from_local",
    "vehicle_z_band_from_measured_bbox",
    "collect_environment_objects",
    "collect_dynamic_actors",
    "attribute_point",
    "parse_ray_hits",
    "cast_ray_query",
    "classify_ray_query",
    "classify_scene_object",
    "merge_sampled_runs",
    "assess_continuous_boundary",
    "scene_object_to_metadata",
    "ray_query_to_metadata",
    "object_classification_to_metadata",
    "sampled_run_to_metadata",
]

METRES_PER_UNREAL_CM = 0.01

CLASS_KNOWN_OBSTACLE = "KNOWN_OBSTACLE"
CLASS_KNOWN_CLEAR_AT_TESTED_HEIGHT = "KNOWN_CLEAR_AT_TESTED_HEIGHT"
CLASS_UNKNOWN = "UNKNOWN"
CLASSIFICATIONS = frozenset(
    {CLASS_KNOWN_OBSTACLE, CLASS_KNOWN_CLEAR_AT_TESTED_HEIGHT, CLASS_UNKNOWN}
)

RELATION_OVERLAPS_VEHICLE_BODY = "OVERLAPS_VEHICLE_BODY_Z"
RELATION_ABOVE_VEHICLE_BODY = "ABOVE_VEHICLE_BODY_Z"
RELATION_BELOW_VEHICLE_BODY = "BELOW_VEHICLE_BODY_Z"
RELATION_GROUND_SURFACE = "GROUND_SURFACE"
RELATION_NON_VOLUMETRIC = "NON_VOLUMETRIC"
RELATION_UNKNOWN = "UNKNOWN"

PHYSICAL_RAY_CONFIRMED = "RAY_COLLISION_CONFIRMED"
PHYSICAL_GEOMETRY_ONLY = "GEOMETRY_ONLY"
PHYSICAL_NON_VOLUMETRIC = "NON_VOLUMETRIC"
PHYSICAL_GROUND_SURFACE = "GROUND_SURFACE"
PHYSICAL_UNKNOWN = "UNKNOWN"

GROUND_SURFACE_TOLERANCE_M = 0.005

ATTRIBUTION_UNIQUE = "UNIQUE"
ATTRIBUTION_UNIQUE_DOMINANT = "UNIQUE_DOMINANT"
ATTRIBUTION_AMBIGUOUS = "AMBIGUOUS"
ATTRIBUTION_NONE = "NONE"

_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


@dataclass(frozen=True)
class Vec3:
    x: float
    y: float
    z: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "x", _finite(self.x, "x"))
        object.__setattr__(self, "y", _finite(self.y, "y"))
        object.__setattr__(self, "z", _finite(self.z, "z"))

    def __sub__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x - other.x, self.y - other.y, self.z - other.z)

    def __add__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x + other.x, self.y + other.y, self.z + other.z)

    def scaled(self, factor: float) -> "Vec3":
        return Vec3(self.x * factor, self.y * factor, self.z * factor)

    def dot(self, other: "Vec3") -> float:
        return self.x * other.x + self.y * other.y + self.z * other.z

    def norm(self) -> float:
        return math.sqrt(self.dot(self))

    def distance_to(self, other: "Vec3") -> float:
        return (self - other).norm()

    def as_list(self, digits: int = 6) -> list[float]:
        return [round(self.x, digits), round(self.y, digits), round(self.z, digits)]


@dataclass(frozen=True)
class Rotation:
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    roll_deg: float = 0.0

    def __post_init__(self) -> None:
        object.__setattr__(self, "pitch_deg", _finite(self.pitch_deg, "pitch_deg"))
        object.__setattr__(self, "yaw_deg", _finite(self.yaw_deg, "yaw_deg"))
        object.__setattr__(self, "roll_deg", _finite(self.roll_deg, "roll_deg"))

    def matrix(self) -> tuple[tuple[float, float, float], ...]:
        # Rotation is frozen, so the matrix is an immutable function of the
        # declared angles; it is memoized per instance because the capture
        # loops re-rotate with the same rotation thousands of times.
        cached = self.__dict__.get("_matrix_cache")
        if cached is None:
            p = math.radians(self.pitch_deg)
            y = math.radians(self.yaw_deg)
            r = math.radians(self.roll_deg)
            cp, sp = math.cos(p), math.sin(p)
            cy, sy = math.cos(y), math.sin(y)
            cr, sr = math.cos(r), math.sin(r)
            cached = (
                (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
                (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
                (-sp, cp * sr, cp * cr),
            )
            object.__setattr__(self, "_matrix_cache", cached)
        return cached

    def rotate(self, vector: Vec3) -> Vec3:
        m = self.matrix()
        return Vec3(
            m[0][0] * vector.x + m[0][1] * vector.y + m[0][2] * vector.z,
            m[1][0] * vector.x + m[1][1] * vector.y + m[1][2] * vector.z,
            m[2][0] * vector.x + m[2][1] * vector.y + m[2][2] * vector.z,
        )

    def inverse_rotate(self, vector: Vec3) -> Vec3:
        m = self.matrix()
        return Vec3(
            m[0][0] * vector.x + m[1][0] * vector.y + m[2][0] * vector.z,
            m[0][1] * vector.x + m[1][1] * vector.y + m[2][1] * vector.z,
            m[0][2] * vector.x + m[1][2] * vector.y + m[2][2] * vector.z,
        )

    def as_list(self) -> list[float]:
        return [
            round(self.pitch_deg, 6),
            round(self.yaw_deg, 6),
            round(self.roll_deg, 6),
        ]


@dataclass(frozen=True)
class OrientedBox:
    center: Vec3
    half_extent: Vec3
    rotation: Rotation = field(default_factory=Rotation)

    def __post_init__(self) -> None:
        if self.half_extent.x < 0.0 or self.half_extent.y < 0.0 or self.half_extent.z < 0.0:
            raise ValueError("half extents must be non-negative")

    def vertices(self) -> tuple[Vec3, ...]:
        # The box is frozen, so the corner set is an immutable function of the
        # declared fields; it is memoized per instance because every span,
        # selection and containment query used to rebuild all eight corners.
        cached = self.__dict__.get("_vertices_cache")
        if cached is None:
            corners = []
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    for sz in (-1.0, 1.0):
                        local = Vec3(
                            sx * self.half_extent.x,
                            sy * self.half_extent.y,
                            sz * self.half_extent.z,
                        )
                        corners.append(self.center + self.rotation.rotate(local))
            cached = tuple(corners)
            object.__setattr__(self, "_vertices_cache", cached)
        return cached

    def contains(self, point: Vec3, tolerance: float = 0.0) -> bool:
        # Same arithmetic as rotating (point - center) by the inverse matrix,
        # computed component-wise to avoid allocating two Vec3 per call. The
        # operand order matches Rotation.inverse_rotate term for term.
        m = self.rotation.matrix()
        vx = point.x - self.center.x
        vy = point.y - self.center.y
        vz = point.z - self.center.z
        local_x = m[0][0] * vx + m[1][0] * vy + m[2][0] * vz
        local_y = m[0][1] * vx + m[1][1] * vy + m[2][1] * vz
        local_z = m[0][2] * vx + m[1][2] * vy + m[2][2] * vz
        return (
            abs(local_x) <= self.half_extent.x + tolerance + _EPS
            and abs(local_y) <= self.half_extent.y + tolerance + _EPS
            and abs(local_z) <= self.half_extent.z + tolerance + _EPS
        )

    def axis_span(self, axis: str) -> tuple[float, float]:
        cache = self.__dict__.get("_span_cache")
        if cache is None:
            cache = {}
            object.__setattr__(self, "_span_cache", cache)
        span = cache.get(axis)
        if span is None:
            values = [getattr(vertex, axis) for vertex in self.vertices()]
            span = (min(values), max(values))
            cache[axis] = span
        return span

    @property
    def z_span(self) -> tuple[float, float]:
        return self.axis_span("z")

    @property
    def x_span(self) -> tuple[float, float]:
        return self.axis_span("x")

    @property
    def y_span(self) -> tuple[float, float]:
        return self.axis_span("y")

    @property
    def volume(self) -> float:
        return 8.0 * self.half_extent.x * self.half_extent.y * self.half_extent.z

    @property
    def non_volumetric(self) -> bool:
        return self.volume <= 1e-12

    def to_metadata(self) -> dict:
        return {
            "center_m": self.center.as_list(),
            "half_extent_m": self.half_extent.as_list(),
            "rotation_deg": self.rotation.as_list(),
            "x_span_m": [round(value, 6) for value in self.x_span],
            "y_span_m": [round(value, 6) for value in self.y_span],
            "z_span_m": [round(value, 6) for value in self.z_span],
            "volume_m3": round(self.volume, 9),
            "vertices_world_m": [vertex.as_list() for vertex in self.vertices()],
        }


def unreal_cm_to_m(value: float) -> float:
    return _finite(value, "value") * METRES_PER_UNREAL_CM


def world_box_from_local(
    local_center: Vec3,
    local_half_extent: Vec3,
    *,
    location: Vec3,
    rotation: Rotation,
    scale: Vec3 = Vec3(1.0, 1.0, 1.0),
) -> OrientedBox:
    """Convert an actor-local bounding box to world space.

    Scale is applied in the local frame before rotation and translation. CARLA
    does not expose an actor scale in this version, so callers must pass an
    explicit value and record that assumption.
    """

    scaled_center = Vec3(
        local_center.x * scale.x,
        local_center.y * scale.y,
        local_center.z * scale.z,
    )
    center = location + rotation.rotate(scaled_center)
    half_extent = Vec3(
        local_half_extent.x * scale.x,
        local_half_extent.y * scale.y,
        local_half_extent.z * scale.z,
    )
    return OrientedBox(center=center, half_extent=half_extent, rotation=rotation)


@dataclass(frozen=True)
class SceneObject:
    object_id: str
    name: str
    object_type: Optional[str]
    source_api: str
    transform_location: Vec3
    transform_rotation: Rotation
    transform_scale: Optional[Vec3]
    local_box: Optional[OrientedBox]
    world_box: OrientedBox
    collision_enabled: Optional[bool]
    collision_note: str
    is_alive: Optional[bool] = None
    physics_control_available: Optional[bool] = None

    def __post_init__(self) -> None:
        _nonblank(self.object_id, "object_id")
        _nonblank(self.name, "name")
        _nonblank(self.source_api, "source_api")
        if self.collision_enabled is not None:
            raise ValueError(
                "CARLA provides no collision flag; collision_enabled must stay None"
            )


@dataclass(frozen=True)
class VehicleZBand:
    origin_z_m: float
    bbox_offset_z_m: float
    half_height_m: float
    floor_z_m: float
    source: str

    def __post_init__(self) -> None:
        for name in ("origin_z_m", "bbox_offset_z_m", "half_height_m", "floor_z_m"):
            object.__setattr__(self, name, _finite(getattr(self, name), name))
        if self.half_height_m <= 0.0:
            raise ValueError("half_height_m must be positive")
        _nonblank(self.source, "source")

    @property
    def body_bottom_z_m(self) -> float:
        return self.origin_z_m + self.bbox_offset_z_m - self.half_height_m

    @property
    def body_top_z_m(self) -> float:
        return self.origin_z_m + self.bbox_offset_z_m + self.half_height_m

    @property
    def bottom_above_floor_m(self) -> float:
        return self.body_bottom_z_m - self.floor_z_m

    @property
    def top_above_floor_m(self) -> float:
        return self.body_top_z_m - self.floor_z_m

    def to_metadata(self) -> dict:
        return {
            "origin_z_m": round(self.origin_z_m, 6),
            "bbox_offset_z_m": round(self.bbox_offset_z_m, 6),
            "half_height_m": round(self.half_height_m, 6),
            "floor_z_m": round(self.floor_z_m, 6),
            "body_bottom_z_m": round(self.body_bottom_z_m, 6),
            "body_top_z_m": round(self.body_top_z_m, 6),
            "body_bottom_above_floor_m": round(self.bottom_above_floor_m, 6),
            "body_top_above_floor_m": round(self.top_above_floor_m, 6),
            "source": self.source,
            "unit": "m",
        }


def vehicle_z_band_from_measured_bbox(
    *,
    origin_z_m: float,
    bbox_offset_z_m: float,
    half_height_m: float,
    floor_z_m: float,
    source: str,
) -> VehicleZBand:
    return VehicleZBand(
        origin_z_m=origin_z_m,
        bbox_offset_z_m=bbox_offset_z_m,
        half_height_m=half_height_m,
        floor_z_m=floor_z_m,
        source=source,
    )


def _vec3(value: object) -> Vec3:
    return Vec3(
        float(getattr(value, "x")),
        float(getattr(value, "y")),
        float(getattr(value, "z")),
    )


def _rotation(value: object) -> Rotation:
    return Rotation(
        pitch_deg=float(getattr(value, "pitch", 0.0)),
        yaw_deg=float(getattr(value, "yaw", 0.0)),
        roll_deg=float(getattr(value, "roll", 0.0)),
    )


def collect_environment_objects(world: Any, carla_module: Any) -> tuple[SceneObject, ...]:
    """Collect static map objects through ``world.get_environment_objects``.

    CARLA returns each environment object's bounding box already in world
    coordinates. No actor id, collision flag, mesh asset path or scale is
    exposed here, so those fields are recorded as unavailable.
    """

    raw = world.get_environment_objects(carla_module.CityObjectLabel.Any)
    objects = []
    for item in raw:
        box = item.bounding_box
        objects.append(
            SceneObject(
                object_id=str(item.id),
                name=str(item.name),
                object_type=str(getattr(item, "type", None)),
                source_api="world.get_environment_objects(CityObjectLabel.Any)",
                transform_location=_vec3(item.transform.location),
                transform_rotation=_rotation(item.transform.rotation),
                transform_scale=None,
                local_box=None,
                world_box=OrientedBox(
                    center=_vec3(box.location),
                    half_extent=_vec3(box.extent),
                    rotation=_rotation(box.rotation),
                ),
                collision_enabled=None,
                collision_note=(
                    "CARLA environment objects expose no collision flag, mesh "
                    "asset path or actor scale; the bounding box is a world-space "
                    "envelope and is not a collision mesh"
                ),
            )
        )
    return tuple(objects)


def collect_dynamic_actors(world: Any) -> tuple[SceneObject, ...]:
    """Collect live actors. Scale is unavailable, so world boxes assume 1.0."""

    objects = []
    for actor in world.get_actors():
        transform = actor.get_transform()
        bbox = actor.bounding_box
        extent = _vec3(bbox.extent)
        if (
            extent.x < 0.0
            or extent.y < 0.0
            or extent.z < 0.0
            or not all(math.isfinite(value) for value in (extent.x, extent.y, extent.z))
        ):
            continue
        location = _vec3(transform.location)
        rotation = _rotation(transform.rotation)
        local_box = OrientedBox(
            center=_vec3(bbox.location),
            half_extent=extent,
            rotation=_rotation(bbox.rotation),
        )
        physics_available = None
        try:
            actor.get_physics_control()
            physics_available = True
        except Exception:
            physics_available = False
        objects.append(
            SceneObject(
                object_id=str(actor.id),
                name=str(actor.type_id),
                object_type="ACTOR",
                source_api="world.get_actors()",
                transform_location=location,
                transform_rotation=rotation,
                transform_scale=None,
                local_box=local_box,
                world_box=world_box_from_local(
                    local_box.center,
                    local_box.half_extent,
                    location=location,
                    rotation=rotation,
                    scale=Vec3(1.0, 1.0, 1.0),
                ),
                collision_enabled=None,
                collision_note=(
                    "CARLA exposes no collision-enabled flag; world box assumes "
                    "actor scale 1.0 because scale is unavailable"
                ),
                is_alive=bool(getattr(actor, "is_alive", False)),
                physics_control_available=physics_available,
            )
        )
    return tuple(objects)


def attribute_point(
    point: Vec3,
    objects: Sequence[SceneObject],
    *,
    tolerance: float = 0.01,
) -> tuple[tuple[str, ...], str]:
    """Map a ray hit point to environment objects whose box contains it.

    The API hit carries no actor id. This is an explicit bounding-box inference,
    not an API identity. Overlapping boxes are reported as ambiguous.
    """

    candidates = [obj for obj in objects if obj.world_box.contains(point, tolerance)]
    if not candidates:
        return (), ATTRIBUTION_NONE
    candidates.sort(key=lambda obj: obj.world_box.volume)
    if len(candidates) == 1:
        return (candidates[0].object_id,), ATTRIBUTION_UNIQUE
    smallest = candidates[0].world_box.volume
    second = candidates[1].world_box.volume
    ids = tuple(obj.object_id for obj in candidates[:8])
    if second > 0.0 and smallest < 0.25 * second:
        return ids, ATTRIBUTION_UNIQUE_DOMINANT
    if smallest <= 1e-12 < second:
        return ids, ATTRIBUTION_AMBIGUOUS
    return ids, ATTRIBUTION_AMBIGUOUS


# attribute_point accepts points up to its tolerance outside the strict
# oriented volume; rotation can carry that slack up to sqrt(3) * tolerance
# beyond the axis-aligned span, so the per-ray candidate prefilter inflates
# the segment bounds by twice the tolerance. That keeps the candidate set a
# strict superset of every object that could contain a hit on the segment.
SEGMENT_PREFILTER_TOLERANCE_M = 0.02


def _segment_object_candidates(
    objects: Sequence[SceneObject], origin: Vec3, endpoint: Vec3
) -> tuple[SceneObject, ...]:
    """Objects whose world box can contain any point on one ray segment.

    A box that contains a segment point must overlap the segment's
    axis-aligned bounds (inflated per SEGMENT_PREFILTER_TOLERANCE_M), so this
    is a conservative superset filter; order is preserved.
    """

    margin = SEGMENT_PREFILTER_TOLERANCE_M
    x_lo = min(origin.x, endpoint.x) - margin
    x_hi = max(origin.x, endpoint.x) + margin
    y_lo = min(origin.y, endpoint.y) - margin
    y_hi = max(origin.y, endpoint.y) + margin
    z_lo = min(origin.z, endpoint.z) - margin
    z_hi = max(origin.z, endpoint.z) + margin
    candidates = []
    for obj in objects:
        box = obj.world_box
        if (
            box.x_span[1] < x_lo
            or box.x_span[0] > x_hi
            or box.y_span[1] < y_lo
            or box.y_span[0] > y_hi
            or box.z_span[1] < z_lo
            or box.z_span[0] > z_hi
        ):
            continue
        candidates.append(obj)
    return tuple(candidates)


def _hits_within_segment_bounds(
    raw_hits: Iterable[object], origin: Vec3, endpoint: Vec3
) -> bool:
    """True when every raw hit lies within the inflated segment bounds.

    ``world.cast_ray`` reports points along the cast segment, and the
    candidate prefilter is derived from that contract. A hit outside the
    bounds would be an API anomaly; callers fall back to the full object
    list instead of risking a lost attribution.
    """

    margin = SEGMENT_PREFILTER_TOLERANCE_M
    x_lo = min(origin.x, endpoint.x) - margin
    x_hi = max(origin.x, endpoint.x) + margin
    y_lo = min(origin.y, endpoint.y) - margin
    y_hi = max(origin.y, endpoint.y) + margin
    z_lo = min(origin.z, endpoint.z) - margin
    z_hi = max(origin.z, endpoint.z) + margin
    for raw in raw_hits:
        location = getattr(raw, "location", None)
        if location is None:
            continue
        if not (
            x_lo <= float(location.x) <= x_hi
            and y_lo <= float(location.y) <= y_hi
            and z_lo <= float(location.z) <= z_hi
        ):
            return False
    return True


@dataclass(frozen=True)
class RayHit:
    location: Vec3
    label: Optional[int]
    label_repr: str
    distance_m: float
    at_query_origin: bool
    candidate_object_ids: tuple[str, ...]
    attribution: str

    def to_metadata(self) -> dict:
        return {
            "location_m": self.location.as_list(),
            "label": self.label,
            "label_repr": self.label_repr,
            "hit_normal": None,
            "hit_normal_note": "CARLA 0.10 LabelledPoint exposes no surface normal",
            "hit_actor_id": None,
            "hit_actor_id_note": (
                "CARLA 0.10 LabelledPoint exposes no actor id; candidate ids are a "
                "bounding-box inference"
            ),
            "distance_m": round(self.distance_m, 6),
            "at_query_origin": self.at_query_origin,
            "candidate_object_ids": list(self.candidate_object_ids),
            "attribution": self.attribution,
        }


def _label_value(raw_label: object) -> tuple[Optional[int], str]:
    representation = str(raw_label)
    try:
        return int(raw_label), representation
    except Exception:
        return None, representation


def parse_ray_hits(
    raw_hits: Iterable[object],
    *,
    origin: Vec3,
    objects: Sequence[SceneObject],
) -> tuple[RayHit, ...]:
    hits = []
    for raw in raw_hits:
        location = _vec3(raw.location)
        label, label_repr = _label_value(getattr(raw, "label", None))
        candidate_ids, attribution = attribute_point(location, objects)
        hits.append(
            RayHit(
                location=location,
                label=label,
                label_repr=label_repr,
                distance_m=origin.distance_to(location),
                at_query_origin=origin.distance_to(location) <= 1e-4,
                candidate_object_ids=candidate_ids,
                attribution=attribution,
            )
        )
    return tuple(hits)


@dataclass(frozen=True)
class RayQuery:
    query_id: str
    purpose: str
    api: str
    timestamp_utc: str
    origin: Vec3
    endpoint: Vec3
    z_m: float
    floor_z_m: float
    hits: tuple[RayHit, ...]
    scope_window: Optional[tuple[float, float]] = None
    error: Optional[str] = None

    def __post_init__(self) -> None:
        _nonblank(self.query_id, "query_id")
        _nonblank(self.purpose, "purpose")
        _nonblank(self.api, "api")
        _nonblank(self.timestamp_utc, "timestamp_utc")

    @property
    def direction(self) -> Vec3:
        delta = self.endpoint - self.origin
        length = delta.norm()
        if length <= _EPS:
            return Vec3(0.0, 0.0, 0.0)
        return delta.scaled(1.0 / length)

    @property
    def length_m(self) -> float:
        return self.origin.distance_to(self.endpoint)

    @property
    def height_above_floor_m(self) -> float:
        return self.z_m - self.floor_z_m

    @property
    def hits_in_scope(self) -> tuple[RayHit, ...]:
        if self.scope_window is None:
            return self.hits
        low, high = self.scope_window
        return tuple(
            hit
            for hit in self.hits
            if low - _EPS <= hit.location.y <= high + _EPS
        )

    @property
    def hit(self) -> bool:
        return bool(self.hits_in_scope)

    @property
    def origin_inside_geometry(self) -> bool:
        return any(hit.at_query_origin for hit in self.hits)

    @property
    def first_hit(self) -> Optional[RayHit]:
        hits = self.hits_in_scope
        return hits[0] if hits else None

    @property
    def classification(self) -> str:
        return classify_ray_query(self)

    def to_metadata(self) -> dict:
        return {
            "query_id": self.query_id,
            "purpose": self.purpose,
            "api": self.api,
            "timestamp_utc": self.timestamp_utc,
            "origin_m": self.origin.as_list(),
            "endpoint_m": self.endpoint.as_list(),
            "direction": self.direction.as_list(),
            "ray_length_m": round(self.length_m, 6),
            "height_m": {
                "z_m": round(self.z_m, 6),
                "above_floor_m": round(self.height_above_floor_m, 6),
            },
            "scope_window_y_m": (
                None
                if self.scope_window is None
                else [round(self.scope_window[0], 6), round(self.scope_window[1], 6)]
            ),
            "hit": self.hit,
            "origin_inside_geometry": self.origin_inside_geometry,
            "raw_hit_count": len(self.hits),
            "hits_in_scope_count": len(self.hits_in_scope),
            "hits": [hit.to_metadata() for hit in self.hits],
            "classification": self.classification,
            "error": self.error,
        }


def cast_ray_query(
    world: Any,
    carla_module: Any,
    *,
    query_id: str,
    purpose: str,
    origin: Vec3,
    endpoint: Vec3,
    z_m: float,
    floor_z_m: float,
    timestamp_utc: str,
    objects: Sequence[SceneObject],
    scope_window: Optional[tuple[float, float]] = None,
) -> RayQuery:
    """Execute one read-only ``world.cast_ray`` call and retain every hit."""

    try:
        raw_hits = world.cast_ray(
            carla_module.Location(x=origin.x, y=origin.y, z=origin.z),
            carla_module.Location(x=endpoint.x, y=endpoint.y, z=endpoint.z),
        )
        if _hits_within_segment_bounds(raw_hits, origin, endpoint):
            candidates = _segment_object_candidates(objects, origin, endpoint)
        else:
            candidates = tuple(objects)
        hits = parse_ray_hits(raw_hits, origin=origin, objects=candidates)
        error = None
    except Exception as exc:
        hits = ()
        error = f"{type(exc).__name__}: {exc}"
    return RayQuery(
        query_id=query_id,
        purpose=purpose,
        api="world.cast_ray(initial_location, final_location)",
        timestamp_utc=timestamp_utc,
        origin=origin,
        endpoint=endpoint,
        z_m=z_m,
        floor_z_m=floor_z_m,
        hits=hits,
        scope_window=scope_window,
        error=error,
    )


def classify_ray_query(query: RayQuery) -> str:
    if query.error is not None:
        return CLASS_UNKNOWN
    return CLASS_KNOWN_OBSTACLE if query.hit else CLASS_KNOWN_CLEAR_AT_TESTED_HEIGHT


@dataclass(frozen=True)
class ObjectClassification:
    object_id: str
    classification: str
    height_relation: str
    physical_evidence: str
    overlaps_vehicle_body: bool
    ray_confirmed: bool
    non_volumetric: bool
    reasons: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.classification not in CLASSIFICATIONS:
            raise ValueError(f"unknown classification {self.classification!r}")
        if (
            self.classification == CLASS_KNOWN_OBSTACLE
            and not (self.overlaps_vehicle_body and self.ray_confirmed)
        ):
            raise ValueError(
                "KNOWN_OBSTACLE requires vehicle-body overlap and ray confirmation"
            )


def classify_scene_object(
    scene_object: SceneObject,
    vehicle_band: VehicleZBand,
    *,
    ray_confirmed_ids: Iterable[str],
    ground_surface_top_z_m: Optional[float] = None,
) -> ObjectClassification:
    """Classify one object strictly for the vehicle body's height range.

    An object entirely above the vehicle body is not a KNOWN_OBSTACLE for that
    body even when it is a confirmed solid. Its physical evidence and height
    relation are recorded separately so it is neither treated as a ground
    obstacle nor ignored.

    ``ground_surface_top_z_m`` is the measured top of the floor/paint layer. It
    keeps the floor and painted lines from entering the vehicle-body band through
    the few-centimetre overlap of the measured bounding box with the floor plane.
    """

    confirmed = scene_object.object_id in set(ray_confirmed_ids)
    box = scene_object.world_box
    z_min, z_max = box.z_span
    non_volumetric = box.non_volumetric
    ground_top = (
        None
        if ground_surface_top_z_m is None
        else _finite(ground_surface_top_z_m, "ground_surface_top_z_m")
    )
    is_ground = ground_top is not None and (
        z_max <= ground_top + GROUND_SURFACE_TOLERANCE_M + _EPS
    )
    obstacle_bottom = vehicle_band.body_bottom_z_m
    if ground_top is not None:
        obstacle_bottom = max(obstacle_bottom, ground_top + GROUND_SURFACE_TOLERANCE_M)
    overlaps = (not is_ground) and z_min < vehicle_band.body_top_z_m - _EPS and (
        z_max > obstacle_bottom + _EPS
    )
    if non_volumetric:
        relation = RELATION_NON_VOLUMETRIC
    elif is_ground:
        relation = RELATION_GROUND_SURFACE
    elif z_min >= vehicle_band.body_top_z_m - _EPS:
        relation = RELATION_ABOVE_VEHICLE_BODY
    elif z_max <= obstacle_bottom + _EPS:
        relation = RELATION_BELOW_VEHICLE_BODY
    else:
        relation = RELATION_OVERLAPS_VEHICLE_BODY

    if non_volumetric:
        physical = PHYSICAL_NON_VOLUMETRIC
    elif is_ground:
        physical = PHYSICAL_GROUND_SURFACE
    elif confirmed:
        physical = PHYSICAL_RAY_CONFIRMED
    else:
        physical = PHYSICAL_GEOMETRY_ONLY

    classification = (
        CLASS_KNOWN_OBSTACLE
        if relation == RELATION_OVERLAPS_VEHICLE_BODY and confirmed
        else CLASS_UNKNOWN
    )

    reasons = []
    if non_volumetric:
        reasons.append("zero-volume box (paint/decal/plane); not a solid obstacle")
    if is_ground:
        reasons.append(
            "box top is at the measured floor/paint surface; floor is not a vehicle-body obstacle"
        )
    if relation == RELATION_ABOVE_VEHICLE_BODY:
        reasons.append(
            "object starts above the measured vehicle roof; not a vehicle-body obstacle"
        )
    if relation == RELATION_BELOW_VEHICLE_BODY:
        reasons.append("object ends below the measured vehicle body")
    if relation == RELATION_OVERLAPS_VEHICLE_BODY and not confirmed:
        reasons.append("no ray hit confirmed this object's collision mesh")
    if not confirmed and not is_ground and not non_volumetric:
        reasons.append("bounding box alone is not a collision mesh")
    if box.half_extent.x <= 0.0 or box.half_extent.y <= 0.0:
        reasons.append("box has zero horizontal extent; interval attribution is unknown")

    return ObjectClassification(
        object_id=scene_object.object_id,
        classification=classification,
        height_relation=relation,
        physical_evidence=physical,
        overlaps_vehicle_body=overlaps,
        ray_confirmed=confirmed,
        non_volumetric=non_volumetric,
        reasons=tuple(reasons),
    )


@dataclass(frozen=True)
class SampledRun:
    z_m: float
    above_floor_m: float
    classification: str
    x_min_sampled_m: float
    x_max_sampled_m: float
    sample_count: int
    sample_step_m: float

    def __post_init__(self) -> None:
        if self.classification not in CLASSIFICATIONS:
            raise ValueError(f"unknown classification {self.classification!r}")
        if self.sample_count < 1:
            raise ValueError("sample_count must be positive")
        if self.sample_step_m <= 0.0:
            raise ValueError("sample_step_m must be positive")

    def to_metadata(self) -> dict:
        return {
            "z_m": round(self.z_m, 6),
            "above_floor_m": round(self.above_floor_m, 6),
            "classification": self.classification,
            "x_min_sampled_m": round(self.x_min_sampled_m, 6),
            "x_max_sampled_m": round(self.x_max_sampled_m, 6),
            "sample_count": self.sample_count,
            "sample_step_m": round(self.sample_step_m, 6),
            "continuous_claim": False,
            "note": (
                "only the listed sampled x positions were tested; space between "
                "samples remains UNKNOWN and is not interpolated"
            ),
        }


def merge_sampled_runs(
    queries: Sequence[RayQuery],
    *,
    sample_step_m: float,
) -> tuple[SampledRun, ...]:
    """Group equal-height x-sweep results without interpolating between samples."""

    grouped: dict[float, list[RayQuery]] = {}
    for query in queries:
        if query.purpose != "x_sweep":
            continue
        grouped.setdefault(query.z_m, []).append(query)

    runs: list[SampledRun] = []
    for z_m in sorted(grouped):
        ordered = sorted(grouped[z_m], key=lambda query: query.origin.x)
        current: list[RayQuery] = []
        for query in ordered:
            if current:
                previous = current[-1]
                same_class = (
                    previous.classification == query.classification
                )
                contiguous = (
                    query.origin.x - previous.origin.x
                    <= sample_step_m * 1.5 + _EPS
                )
                if not (same_class and contiguous):
                    runs.append(_run_from_queries(current, sample_step_m))
                    current = []
            current.append(query)
        if current:
            runs.append(_run_from_queries(current, sample_step_m))
    return tuple(runs)


def _run_from_queries(
    queries: Sequence[RayQuery], sample_step_m: float
) -> SampledRun:
    first = queries[0]
    return SampledRun(
        z_m=first.z_m,
        above_floor_m=first.height_above_floor_m,
        classification=first.classification,
        x_min_sampled_m=min(query.origin.x for query in queries),
        x_max_sampled_m=max(query.origin.x for query in queries),
        sample_count=len(queries),
        sample_step_m=sample_step_m,
    )


def _merge_intervals(
    intervals: Sequence[tuple[float, float]],
) -> list[tuple[float, float]]:
    ordered = sorted((start, end) for start, end in intervals if end > start)
    merged: list[tuple[float, float]] = []
    for start, end in ordered:
        if not merged or start > merged[-1][1]:
            merged.append((start, end))
        else:
            merged[-1] = (merged[-1][0], max(merged[-1][1], end))
    return merged


def assess_continuous_boundary(
    objects: Sequence[SceneObject],
    classifications: Mapping[str, ObjectClassification],
    *,
    x_min_m: float,
    x_max_m: float,
    edge_y_band_m: Optional[tuple[float, float]] = None,
) -> dict:
    """Test whether ray-confirmed vehicle-body obstacles cover the whole edge.

    Coverage intervals come from CARLA environment bounding boxes. The boxes can
    be wider than the collision mesh, so a gap is strong evidence of no
    continuity while a filled interval still relies on the box envelope.
    ``edge_y_band_m`` keeps objects that sit well north of the y=-11 edge from
    extending its x coverage.
    """

    if x_min_m >= x_max_m:
        raise ValueError("x_min_m must be smaller than x_max_m")
    if edge_y_band_m is not None and edge_y_band_m[0] >= edge_y_band_m[1]:
        raise ValueError("edge_y_band_m must be ordered")
    intervals = []
    contributors = []
    for obj in objects:
        item = classifications.get(obj.object_id)
        if item is None:
            continue
        if item.classification != CLASS_KNOWN_OBSTACLE:
            continue
        if not item.overlaps_vehicle_body:
            continue
        if edge_y_band_m is not None:
            y_min, y_max = obj.world_box.y_span
            if y_max <= edge_y_band_m[0] + _EPS or y_min >= edge_y_band_m[1] - _EPS:
                continue
        start, end = obj.world_box.x_span
        start = max(start, x_min_m)
        end = min(end, x_max_m)
        if end > start:
            intervals.append((start, end))
            contributors.append(
                {
                    "object_id": obj.object_id,
                    "name": obj.name,
                    "x_span_m": [round(start, 6), round(end, 6)],
                    "y_span_m": [
                        round(value, 6) for value in obj.world_box.y_span
                    ],
                    "z_span_m": [
                        round(value, 6) for value in obj.world_box.z_span
                    ],
                }
            )
    merged = _merge_intervals(intervals)
    gaps = []
    cursor = x_min_m
    for start, end in merged:
        if start > cursor + _EPS:
            gaps.append((cursor, start))
        cursor = max(cursor, end)
    if cursor < x_max_m - _EPS:
        gaps.append((cursor, x_max_m))
    return {
        "edge": "y=-11.0 north edge of the North Strip",
        "x_domain_m": [round(x_min_m, 6), round(x_max_m, 6)],
        "edge_y_band_m": (
            None
            if edge_y_band_m is None
            else [round(edge_y_band_m[0], 6), round(edge_y_band_m[1], 6)]
        ),
        "covered_x_intervals_m": [
            [round(start, 6), round(end, 6)] for start, end in merged
        ],
        "gap_x_intervals_m": [[round(start, 6), round(end, 6)] for start, end in gaps],
        "gap_widths_m": [round(end - start, 6) for start, end in gaps],
        "contributing_objects": contributors,
        "continuous_coverage": not gaps,
        "basis": (
            "ray-confirmed vehicle-body obstacles and their CARLA environment "
            "bounding-box x spans; gaps are untested space, not proven free space"
        ),
        "caveats": [
            "bounding boxes can be wider than the actual collision mesh",
            "gaps were sampled at discrete x positions; a gap is not a continuous free corridor",
            "this assessment does not modify CAP-12-03-07-02 planning inputs",
        ],
    }


def scene_object_to_metadata(scene_object: SceneObject) -> dict:
    return {
        "object_id": scene_object.object_id,
        "name": scene_object.name,
        "type": scene_object.object_type,
        "source_api": scene_object.source_api,
        "transform": {
            "location_m": scene_object.transform_location.as_list(),
            "rotation_deg": scene_object.transform_rotation.as_list(),
            "scale": (
                None
                if scene_object.transform_scale is None
                else scene_object.transform_scale.as_list()
            ),
            "scale_note": (
                "UNKNOWN: CARLA exposes no scale for this object"
                if scene_object.transform_scale is None
                else "explicit caller value"
            ),
        },
        "local_bounding_box": (
            None if scene_object.local_box is None else scene_object.local_box.to_metadata()
        ),
        "local_bounding_box_note": (
            "UNKNOWN: environment-object boxes are reported in world space"
            if scene_object.local_box is None
            else "actor bounding_box is actor-local"
        ),
        "world_bounding_box": scene_object.world_box.to_metadata(),
        "collision_enabled": scene_object.collision_enabled,
        "collision_note": scene_object.collision_note,
        "is_alive": scene_object.is_alive,
        "physics_control_available": scene_object.physics_control_available,
        "query_method": scene_object.source_api,
        "evidence_source": "CARLA runtime read",
        "unit": "m",
        "uncertainty": (
            "oriented bounding box, not a collision mesh; mesh asset and "
            "collision flag are unavailable"
        ),
    }


def ray_query_to_metadata(query: RayQuery) -> dict:
    return query.to_metadata()


def object_classification_to_metadata(item: ObjectClassification) -> dict:
    return {
        "object_id": item.object_id,
        "classification": item.classification,
        "height_relation": item.height_relation,
        "physical_evidence": item.physical_evidence,
        "overlaps_vehicle_body": item.overlaps_vehicle_body,
        "ray_confirmed": item.ray_confirmed,
        "non_volumetric": item.non_volumetric,
        "reasons": list(item.reasons),
        "classification_scope": "vehicle body height range only",
    }


def sampled_run_to_metadata(run: SampledRun) -> dict:
    return run.to_metadata()
