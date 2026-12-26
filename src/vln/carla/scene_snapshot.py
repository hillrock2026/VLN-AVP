"""Read-only, automatic CARLA scene snapshots.

AB-03-01-01 makes the live CARLA world the source of truth for scene data. A
snapshot records what the connected world actually contains: the ego vehicle,
the other actors, static environment objects, CARLA map/lane references and the
raw geometry evidence those reads produce. It never substitutes a configured
spawn pose, a bay id or a hand-written obstacle for a real world read.

Deliberate boundaries (these belong to later AB-03 tasks):

* no parking-slot detection or occupancy decision -- ``OccupancyEvidence`` is
  always ``UNKNOWN`` and is never converted to ``FREE``/``EMPTY``;
* no target binding, Taichu call, skill composition, joint-candidate search or
  execution state machine;
* no spawn, tick, world-settings change or vehicle motion. The collector is a
  pure observer of an already-running world.

Like the rest of ``vln.carla`` this module is stdlib-only: the ``carla`` module
is passed in as ``carla_module`` so the logic and its tests run without the
simulator installed. Actor bounding-box conversion and the scene-object type
reuse :mod:`vln.carla.north_corridor_inventory` instead of re-implementing them.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.carla.north_corridor_inventory import (
    OrientedBox,
    Rotation,
    SceneObject,
    Vec3,
    world_box_from_local,
)

__all__ = [
    "SNAPSHOT_SCHEMA_VERSION",
    "COORDINATE_FRAME",
    "UNITS",
    "COLLECTION_COMPLETE",
    "COLLECTION_PARTIAL",
    "COLLECTION_INCOMPLETE",
    "SECTION_COMPLETE",
    "SECTION_PARTIAL",
    "SECTION_UNAVAILABLE",
    "SECTION_UNKNOWN",
    "KIND_VEHICLE",
    "KIND_PEDESTRIAN",
    "KIND_STATIC_PROP",
    "KIND_TRAFFIC_INFRASTRUCTURE",
    "KIND_SENSOR",
    "KIND_CONTROLLER",
    "KIND_SPECTATOR",
    "KIND_UNKNOWN",
    "DYNAMIC_OBSTACLE_KINDS",
    "STATIC_OBSTACLE_KINDS",
    "NON_OBSTACLE_ACTOR_KINDS",
    "OCCUPANCY_UNKNOWN",
    "OCCUPANCY_UNAVAILABLE",
    "SNAPSHOT_ROTATION_ORDER",
    "BBOX_ROTATION_ORDER",
    "SceneSnapshotError",
    "SnapshotFormatError",
    "SnapshotIncompleteError",
    "EgoState",
    "ActorRecord",
    "StaticObstacle",
    "LaneReference",
    "LaneSample",
    "RoadTopology",
    "GeometryEvidence",
    "OccupancyEvidence",
    "CollectionStatus",
    "SceneSnapshot",
    "classify_actor_kind",
    "find_ego_actor",
    "ground_footprint_polygon",
    "collect_live_actor_records",
    "collect_scene_snapshot",
    "scene_snapshot_from_metadata",
    "load_scene_snapshot",
    "to_vehicle_start_pose",
    "to_scene_objects",
    "to_unknown_obstacles",
    "to_planning_payload",
]

SNAPSHOT_SCHEMA_VERSION = "1"

COORDINATE_FRAME = (
    "CARLA world frame: x forward/east-like, y right/north-like, z up; "
    "metres; rotations in degrees (pitch, yaw, roll). Actor bounding boxes are "
    "reported both in actor-local space and as world-space oriented boxes; the "
    "ground footprint is the XY projection of the world box bottom face. The "
    "CARLA map lane frame is a separate OpenDRIVE frame and is labelled as such."
)

UNITS = {
    "length": "m",
    "rotation": "deg",
    "speed": "m/s",
    "angular_velocity": "deg/s",
    "acceleration": "m/s^2",
}

COLLECTION_COMPLETE = "COMPLETE"
COLLECTION_PARTIAL = "PARTIAL"
COLLECTION_INCOMPLETE = "INCOMPLETE"
_COLLECTION_STATES = frozenset(
    {COLLECTION_COMPLETE, COLLECTION_PARTIAL, COLLECTION_INCOMPLETE}
)

SECTION_COMPLETE = "COMPLETE"
SECTION_PARTIAL = "PARTIAL"
SECTION_UNAVAILABLE = "UNAVAILABLE"
SECTION_UNKNOWN = "UNKNOWN"
_SECTION_STATES = frozenset(
    {SECTION_COMPLETE, SECTION_PARTIAL, SECTION_UNAVAILABLE, SECTION_UNKNOWN}
)

KIND_VEHICLE = "VEHICLE"
KIND_PEDESTRIAN = "PEDESTRIAN"
KIND_STATIC_PROP = "STATIC_PROP"
KIND_TRAFFIC_INFRASTRUCTURE = "TRAFFIC_INFRASTRUCTURE"
KIND_SENSOR = "SENSOR"
KIND_CONTROLLER = "CONTROLLER"
KIND_SPECTATOR = "SPECTATOR"
KIND_UNKNOWN = "UNKNOWN"
_KINDS = frozenset(
    {
        KIND_VEHICLE,
        KIND_PEDESTRIAN,
        KIND_STATIC_PROP,
        KIND_TRAFFIC_INFRASTRUCTURE,
        KIND_SENSOR,
        KIND_CONTROLLER,
        KIND_SPECTATOR,
        KIND_UNKNOWN,
    }
)

#: Kinds that can move and therefore belong in ``dynamic_obstacles``. An
#: UNKNOWN actor is deliberately included: an unclassified actor must never be
#: silently ignored.
DYNAMIC_OBSTACLE_KINDS = frozenset({KIND_VEHICLE, KIND_PEDESTRIAN, KIND_UNKNOWN})
#: Kinds that are fixed scene furniture.
STATIC_OBSTACLE_KINDS = frozenset({KIND_STATIC_PROP, KIND_TRAFFIC_INFRASTRUCTURE})
#: Actors that are part of the vehicle stack or simulator client, not obstacles.
_NON_OBSTACLE_KINDS = frozenset(
    {KIND_SENSOR, KIND_CONTROLLER, KIND_SPECTATOR}
)
NON_OBSTACLE_ACTOR_KINDS = _NON_OBSTACLE_KINDS

OCCUPANCY_UNKNOWN = "UNKNOWN"
OCCUPANCY_UNAVAILABLE = "UNAVAILABLE"
_OCCUPANCY_STATES = frozenset({OCCUPANCY_UNKNOWN, OCCUPANCY_UNAVAILABLE})
#: Values that would require an occupancy decision, which this task does not make.
_FORBIDDEN_OCCUPANCY_STATES = frozenset({"FREE", "EMPTY", "OCCUPIED", "VACANT"})

#: Rotation order inside this snapshot: ``Rotation.as_list`` is
#: ``[pitch, yaw, roll]`` and is used by ``world_bounding_box.rotation_deg``.
SNAPSHOT_ROTATION_ORDER = "pitch,yaw,roll (degrees)"
#: ``Obstacle.bbox_rotation_deg`` order expected by the existing production
#: consumer. ``north_strip_w6_reassessment._select_obstacles`` converts the
#: snapshot's ``[pitch, yaw, roll]`` to ``[yaw, pitch, roll]``; the adapter
#: below must do the same or roll/pitch values are silently swapped.
BBOX_ROTATION_ORDER = "yaw,pitch,roll (degrees)"

_EPS = 1e-9


class SceneSnapshotError(RuntimeError):
    """Base error for scene-snapshot acquisition and use."""


class SnapshotFormatError(SceneSnapshotError):
    """A serialized snapshot cannot be parsed or is from another schema."""


class SnapshotIncompleteError(SceneSnapshotError):
    """A consumer asked for data the snapshot explicitly marked unavailable."""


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


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _vec3_attr(value: object, name: str = "vector") -> Vec3:
    return Vec3(
        float(getattr(value, "x")),
        float(getattr(value, "y")),
        float(getattr(value, "z")),
    )


def _rotation_attr(value: object) -> Rotation:
    return Rotation(
        pitch_deg=float(getattr(value, "pitch", 0.0)),
        yaw_deg=float(getattr(value, "yaw", 0.0)),
        roll_deg=float(getattr(value, "roll", 0.0)),
    )


def _optional_vec3(value: object) -> Optional[Vec3]:
    if value is None:
        return None
    try:
        return _vec3_attr(value)
    except Exception:
        return None


def _speed_mps(velocity: Optional[Vec3]) -> Optional[float]:
    if velocity is None:
        return None
    return math.sqrt(velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2)


def classify_actor_kind(type_id: object) -> str:
    """Map a CARLA ``type_id`` prefix to a coarse kind.

    Only prefixes that unambiguously identify a class are mapped. Everything
    else stays ``UNKNOWN`` with its raw ``type_id`` retained, so an unexpected
    actor is never silently treated as inert.
    """

    text = str(type_id or "").strip().lower()
    if text.startswith("vehicle."):
        return KIND_VEHICLE
    if text.startswith("walker.") or text.startswith("pedestrian."):
        return KIND_PEDESTRIAN
    if text.startswith("sensor."):
        return KIND_SENSOR
    if text.startswith("controller."):
        return KIND_CONTROLLER
    if text == "spectator" or text.startswith("spectator."):
        return KIND_SPECTATOR
    if text.startswith("traffic."):
        return KIND_TRAFFIC_INFRASTRUCTURE
    if text.startswith("static."):
        return KIND_STATIC_PROP
    return KIND_UNKNOWN


def _role_name(actor: object) -> str:
    attributes = getattr(actor, "attributes", None)
    if not isinstance(attributes, Mapping):
        return ""
    return str(attributes.get("role_name", "") or "")


def _ego_rank(actor: object) -> tuple:
    role = _role_name(actor).strip().lower()
    if role == "hero":
        rank = 0
    elif role.startswith("vln_ego"):
        rank = 1
    elif "ego" in role:
        rank = 2
    else:
        rank = 3
    try:
        actor_id = int(getattr(actor, "id"))
    except Exception:
        actor_id = -(2 ** 31)
    return (rank, actor_id)


def find_ego_actor(
    actors: Iterable[object],
    *,
    ego_actor_id: Optional[int] = None,
) -> tuple[Optional[object], str, tuple[str, ...]]:
    """Locate the live ego among real CARLA actors.

    Returns ``(actor, identity_source, warnings)``. Explicit id selection is a
    *real* actor lookup, never a configured pose. With no matching actor the
    result is ``None`` and the caller must record the ego as unavailable.
    """

    actor_list = list(actors)
    if ego_actor_id is not None:
        try:
            target = int(ego_actor_id)
        except Exception as exc:
            return None, "explicit_actor_id_invalid", (f"ego_actor_id: {exc}",)
        matches = [
            actor
            for actor in actor_list
            if _safe_int(getattr(actor, "id", None)) == target
        ]
        if len(matches) == 1:
            return matches[0], f"explicit actor id {target}", ()
        if not matches:
            return (
                None,
                f"explicit actor id {target} not found",
                (f"no live actor has id {target}",),
            )
        return (
            None,
            f"explicit actor id {target} ambiguous",
            (f"{len(matches)} actors share id {target}",),
        )

    candidates = []
    for actor in actor_list:
        type_id = str(getattr(actor, "type_id", "") or "").lower()
        if not type_id.startswith("vehicle."):
            continue
        role = _role_name(actor).strip().lower()
        if role == "hero" or "ego" in role:
            candidates.append(actor)
    if not candidates:
        return None, "no role_name ego match", ()
    candidates.sort(key=_ego_rank)
    warnings: list[str] = []
    if len(candidates) > 1:
        ids = [str(getattr(item, "id", "?")) for item in candidates]
        warnings.append(
            "multiple ego candidates by role_name %s; selected actor %s"
            % (ids, ids[0])
        )
    selected = candidates[0]
    return selected, f"role_name match on actor {getattr(selected, 'id', '?')}", tuple(
        warnings
    )


def _safe_int(value: object) -> Optional[int]:
    try:
        return int(value)
    except Exception:
        return None


def _convex_hull_xy(
    points: Iterable[Sequence[float]],
) -> tuple[tuple[float, float], ...]:
    """Andrew monotone chain hull of 2D points, CCW, collinear points removed.

    The footprint must be the XY projection of all eight world-space box
    vertices, not the four corners of one local face: with non-zero pitch or
    roll the bottom face is tilted and its corners can project inside the true
    silhouette.
    """

    unique = sorted(
        {(round(float(point[0]), 9), round(float(point[1]), 9)) for point in points}
    )
    if len(unique) <= 2:
        return tuple((round(x, 6), round(y, 6)) for x, y in unique)

    def cross(origin, first, second) -> float:
        return (first[0] - origin[0]) * (second[1] - origin[1]) - (
            first[1] - origin[1]
        ) * (second[0] - origin[0])

    lower: list[tuple[float, float]] = []
    for point in unique:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 1e-12:
            lower.pop()
        lower.append(point)
    upper: list[tuple[float, float]] = []
    for point in reversed(unique):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 1e-12:
            upper.pop()
        upper.append(point)
    hull = lower[:-1] + upper[:-1]
    return tuple((round(x, 6), round(y, 6)) for x, y in hull)


def ground_footprint_polygon(box: OrientedBox) -> tuple[tuple[float, float], ...]:
    """XY footprint of a world box: convex hull of all eight world vertices.

    For a yaw-only box this is the four-corner rectangle. With non-zero pitch
    or roll it is the correct 2D silhouette (up to six vertices) instead of a
    degenerate projection of one tilted face. The result is a conservative
    envelope, not a collision mesh.
    """

    return _convex_hull_xy((vertex.x, vertex.y) for vertex in box.vertices())


# --------------------------------------------------------------------------- #
# Serialization helpers
# --------------------------------------------------------------------------- #


def _vec3_to_metadata(value: Optional[Vec3]) -> Optional[list]:
    return None if value is None else value.as_list()


def _vec3_from_metadata(value: Optional[Sequence]) -> Optional[Vec3]:
    if value is None:
        return None
    if len(value) != 3:
        raise SnapshotFormatError("vector must have three components")
    return Vec3(float(value[0]), float(value[1]), float(value[2]))


def _rotation_to_metadata(value: Optional[Rotation]) -> Optional[list]:
    return None if value is None else value.as_list()


def _rotation_from_metadata(value: Optional[Sequence]) -> Optional[Rotation]:
    if value is None:
        return None
    if len(value) != 3:
        raise SnapshotFormatError("rotation must have three components")
    return Rotation(
        pitch_deg=float(value[0]), yaw_deg=float(value[1]), roll_deg=float(value[2])
    )


def _obstacle_rotation(rotation: Optional[Rotation]) -> tuple[float, float, float]:
    """Convert snapshot [pitch, yaw, roll] to Obstacle [yaw, pitch, roll]."""

    if rotation is None:
        return (0.0, 0.0, 0.0)
    return (rotation.yaw_deg, rotation.pitch_deg, rotation.roll_deg)


def _box_to_metadata(box: Optional[OrientedBox]) -> Optional[dict]:
    if box is None:
        return None
    return {
        "center_m": box.center.as_list(),
        "half_extent_m": box.half_extent.as_list(),
        "rotation_deg": box.rotation.as_list(),
        "x_span_m": [round(v, 6) for v in box.x_span],
        "y_span_m": [round(v, 6) for v in box.y_span],
        "z_span_m": [round(v, 6) for v in box.z_span],
        "vertices_note": (
            "world vertices are derived from center, half extent and rotation"
        ),
    }


def _box_from_metadata(value: Optional[Mapping]) -> Optional[OrientedBox]:
    if value is None:
        return None
    try:
        center = value["center_m"]
        half = value["half_extent_m"]
        rotation = value.get("rotation_deg", (0.0, 0.0, 0.0))
    except KeyError as exc:
        raise SnapshotFormatError(f"bounding box missing {exc}") from exc
    return OrientedBox(
        center=_vec3_from_metadata(center),
        half_extent=_vec3_from_metadata(half),
        rotation=_rotation_from_metadata(rotation) or Rotation(),
    )


def _footprint_to_metadata(
    polygon: Sequence[Sequence[float]],
) -> list[list[float]]:
    return [[round(float(x), 6), round(float(y), 6)] for x, y in polygon]


def _footprint_from_metadata(
    value: Optional[Sequence[Sequence[float]]],
) -> tuple[tuple[float, float], ...]:
    if not value:
        return ()
    points = []
    for point in value:
        if len(point) != 2:
            raise SnapshotFormatError("footprint point must have two components")
        points.append((float(point[0]), float(point[1])))
    return tuple(points)


def _require(mapping: Mapping, key: str) -> Any:
    if key not in mapping:
        raise SnapshotFormatError(f"snapshot metadata is missing {key!r}")
    return mapping[key]


# --------------------------------------------------------------------------- #
# Dataclasses
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class LaneReference:
    """One CARLA map waypoint, in the OpenDRIVE lane frame."""

    road_id: int
    lane_id: int
    lane_type: str
    s: float
    lane_width: float
    is_junction: bool
    world_location: Vec3
    yaw_deg: float
    source: str

    def __post_init__(self) -> None:
        _nonblank(self.lane_type, "lane_type")
        _nonblank(self.source, "source")
        for name in ("s", "lane_width", "yaw_deg"):
            _finite(getattr(self, name), name)

    def to_metadata(self) -> dict:
        return {
            "road_id": int(self.road_id),
            "lane_id": int(self.lane_id),
            "lane_type": self.lane_type,
            "s_m": round(self.s, 6),
            "lane_width_m": round(self.lane_width, 6),
            "is_junction": bool(self.is_junction),
            "world_location_m": self.world_location.as_list(),
            "yaw_deg": round(self.yaw_deg, 6),
            "source": self.source,
            "frame_note": (
                "world_location_m is the CARLA world transform of the map "
                "waypoint; the OpenDRIVE lane frame may have a different z basis"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "LaneReference":
        return cls(
            road_id=int(_require(value, "road_id")),
            lane_id=int(_require(value, "lane_id")),
            lane_type=str(_require(value, "lane_type")),
            s=float(_require(value, "s_m")),
            lane_width=float(_require(value, "lane_width_m")),
            is_junction=bool(value.get("is_junction", False)),
            world_location=_vec3_from_metadata(_require(value, "world_location_m")),
            yaw_deg=float(_require(value, "yaw_deg")),
            source=str(_require(value, "source")),
        )


@dataclass(frozen=True)
class LaneSample:
    """A bounded walk along one lane in one direction."""

    distance_m: float
    direction: str
    sibling_count: int
    reference: LaneReference

    def __post_init__(self) -> None:
        _finite(self.distance_m, "distance_m")
        if self.direction not in ("next", "previous"):
            raise ValueError("direction must be 'next' or 'previous'")
        if self.sibling_count < 1:
            raise ValueError("sibling_count must be positive")

    def to_metadata(self) -> dict:
        return {
            "distance_m": round(self.distance_m, 6),
            "direction": self.direction,
            "sibling_count": int(self.sibling_count),
            "lane": self.reference.to_metadata(),
            "distance_note": "nominal walk distance; exact s is lane.s_m",
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "LaneSample":
        return cls(
            distance_m=float(_require(value, "distance_m")),
            direction=str(_require(value, "direction")),
            sibling_count=int(_require(value, "sibling_count")),
            reference=LaneReference.from_metadata(_require(value, "lane")),
        )


@dataclass(frozen=True)
class EgoState:
    """The real ego read from the world. Never built from configured inputs."""

    available: bool
    actor_id: Optional[int]
    role_name: str
    type_id: str
    world_location: Optional[Vec3]
    world_rotation: Optional[Rotation]
    linear_velocity: Optional[Vec3]
    angular_velocity: Optional[Vec3]
    acceleration: Optional[Vec3]
    speed_mps: Optional[float]
    bounding_box: Optional[OrientedBox]
    bounding_box_status: str
    ground_footprint: tuple[tuple[float, float], ...]
    length_m: Optional[float]
    width_m: Optional[float]
    height_m: Optional[float]
    waypoint: Optional[LaneReference]
    lane_samples: tuple[LaneSample, ...]
    frame: Optional[int]
    captured_at_utc: str
    source: str
    errors: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.captured_at_utc, "captured_at_utc")
        _nonblank(self.source, "source")
        if self.bounding_box_status not in (SECTION_COMPLETE, SECTION_UNKNOWN):
            raise ValueError("bounding_box_status must be COMPLETE or UNKNOWN")
        if self.available and self.world_location is None:
            raise ValueError("an available ego needs a world location")
        for name in ("speed_mps", "length_m", "width_m", "height_m"):
            value = getattr(self, name)
            if value is not None and _finite(value, name) < 0.0:
                raise ValueError(f"{name} must be non-negative")

    def to_metadata(self) -> dict:
        return {
            "available": bool(self.available),
            "actor_id": self.actor_id,
            "role_name": self.role_name,
            "type_id": self.type_id,
            "world_location_m": _vec3_to_metadata(self.world_location),
            "world_rotation_deg": _rotation_to_metadata(self.world_rotation),
            "linear_velocity_mps": _vec3_to_metadata(self.linear_velocity),
            "angular_velocity_deg_s": _vec3_to_metadata(self.angular_velocity),
            "acceleration_mps2": _vec3_to_metadata(self.acceleration),
            "speed_mps": None if self.speed_mps is None else round(self.speed_mps, 6),
            "bounding_box": _box_to_metadata(self.bounding_box),
            "bounding_box_status": self.bounding_box_status,
            "ground_footprint_xy_m": _footprint_to_metadata(self.ground_footprint),
            "dimensions_m": {
                "length": self.length_m,
                "width": self.width_m,
                "height": self.height_m,
            },
            "waypoint": None if self.waypoint is None else self.waypoint.to_metadata(),
            "lane_samples": [sample.to_metadata() for sample in self.lane_samples],
            "frame": self.frame,
            "captured_at_utc": self.captured_at_utc,
            "source": self.source,
            "errors": list(self.errors),
            "identity_note": (
                "actor_id is the CARLA runtime id of the live ego actor; it is "
                "not derived from a scenario or bay configuration"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "EgoState":
        dimensions = value.get("dimensions_m") or {}
        return cls(
            available=bool(_require(value, "available")),
            actor_id=(
                None if value.get("actor_id") is None else int(value["actor_id"])
            ),
            role_name=str(value.get("role_name", "")),
            type_id=str(value.get("type_id", "")),
            world_location=_vec3_from_metadata(value.get("world_location_m")),
            world_rotation=_rotation_from_metadata(value.get("world_rotation_deg")),
            linear_velocity=_vec3_from_metadata(value.get("linear_velocity_mps")),
            angular_velocity=_vec3_from_metadata(
                value.get("angular_velocity_deg_s")
            ),
            acceleration=_vec3_from_metadata(value.get("acceleration_mps2")),
            speed_mps=(
                None if value.get("speed_mps") is None else float(value["speed_mps"])
            ),
            bounding_box=_box_from_metadata(value.get("bounding_box")),
            bounding_box_status=str(value.get("bounding_box_status", SECTION_UNKNOWN)),
            ground_footprint=_footprint_from_metadata(
                value.get("ground_footprint_xy_m")
            ),
            length_m=(
                None if dimensions.get("length") is None else float(dimensions["length"])
            ),
            width_m=(
                None if dimensions.get("width") is None else float(dimensions["width"])
            ),
            height_m=(
                None
                if dimensions.get("height") is None
                else float(dimensions["height"])
            ),
            waypoint=(
                None
                if value.get("waypoint") is None
                else LaneReference.from_metadata(value["waypoint"])
            ),
            lane_samples=tuple(
                LaneSample.from_metadata(item)
                for item in value.get("lane_samples", ())
            ),
            frame=None if value.get("frame") is None else int(value["frame"]),
            captured_at_utc=str(_require(value, "captured_at_utc")),
            source=str(_require(value, "source")),
            errors=tuple(str(item) for item in value.get("errors", ())),
        )


@dataclass(frozen=True)
class ActorRecord:
    """One non-ego actor, including unusable ones (kept as UNKNOWN)."""

    actor_id: Optional[int]
    type_id: str
    role_name: str
    kind: str
    is_alive: bool
    status: str
    world_location: Optional[Vec3]
    world_rotation: Optional[Rotation]
    local_box_center: Optional[Vec3]
    local_half_extent: Optional[Vec3]
    local_box_rotation: Optional[Rotation]
    world_box: Optional[OrientedBox]
    ground_footprint: tuple[tuple[float, float], ...]
    linear_velocity: Optional[Vec3]
    angular_velocity: Optional[Vec3]
    acceleration: Optional[Vec3]
    speed_mps: Optional[float]
    relative_to_ego: Optional[dict]
    physics_control_available: Optional[bool]
    frame: Optional[int]
    captured_at_utc: str
    source: str
    identity_status: str = SECTION_COMPLETE
    record_index: int = -1
    errors: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.kind not in _KINDS:
            raise ValueError(f"unknown actor kind {self.kind!r}")
        if self.status not in (SECTION_COMPLETE, SECTION_UNKNOWN):
            raise ValueError("actor status must be COMPLETE or UNKNOWN")
        if self.identity_status not in (SECTION_COMPLETE, SECTION_UNKNOWN):
            raise ValueError("identity_status must be COMPLETE or UNKNOWN")
        if self.actor_id is None and self.identity_status != SECTION_UNKNOWN:
            raise ValueError("a missing actor id must keep identity_status UNKNOWN")
        if self.actor_id is None and self.record_index < 0:
            raise ValueError("an unknown-id actor needs a non-negative record_index")
        _nonblank(self.type_id, "type_id")
        _nonblank(self.captured_at_utc, "captured_at_utc")
        _nonblank(self.source, "source")
        if self.speed_mps is not None and _finite(self.speed_mps, "speed_mps") < 0.0:
            raise ValueError("speed_mps must be non-negative")

    @property
    def identity_key(self) -> str:
        """Stable identity used by adapters; never collides on a sentinel id."""

        if self.actor_id is not None:
            return f"actor:{self.actor_id}"
        return f"actor:unknown:{self.record_index}"

    def counts_as_obstacle(self) -> bool:
        return (
            self.is_alive
            and self.kind not in _NON_OBSTACLE_KINDS
            and self.world_box is not None
        )

    def to_metadata(self) -> dict:
        return {
            "actor_id": self.actor_id,
            "identity_status": self.identity_status,
            "identity_key": self.identity_key,
            "record_index": self.record_index,
            "type_id": self.type_id,
            "role_name": self.role_name,
            "kind": self.kind,
            "is_alive": bool(self.is_alive),
            "status": self.status,
            "world_location_m": _vec3_to_metadata(self.world_location),
            "world_rotation_deg": _rotation_to_metadata(self.world_rotation),
            "local_bounding_box": (
                None
                if self.local_box_center is None or self.local_half_extent is None
                else {
                    "center_m": self.local_box_center.as_list(),
                    "half_extent_m": self.local_half_extent.as_list(),
                    "rotation_deg": _rotation_to_metadata(self.local_box_rotation),
                }
            ),
            "world_bounding_box": _box_to_metadata(self.world_box),
            "ground_footprint_xy_m": _footprint_to_metadata(self.ground_footprint),
            "linear_velocity_mps": _vec3_to_metadata(self.linear_velocity),
            "angular_velocity_deg_s": _vec3_to_metadata(self.angular_velocity),
            "acceleration_mps2": _vec3_to_metadata(self.acceleration),
            "speed_mps": None if self.speed_mps is None else round(self.speed_mps, 6),
            "relative_to_ego": self.relative_to_ego,
            "physics_control_available": self.physics_control_available,
            "frame": self.frame,
            "captured_at_utc": self.captured_at_utc,
            "source": self.source,
            "errors": list(self.errors),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "ActorRecord":
        local = value.get("local_bounding_box") or {}
        actor_id = (
            None if value.get("actor_id") is None else int(value["actor_id"])
        )
        return cls(
            actor_id=actor_id,
            identity_status=str(
                value.get(
                    "identity_status",
                    SECTION_COMPLETE if actor_id is not None else SECTION_UNKNOWN,
                )
            ),
            record_index=int(value.get("record_index", -1)),
            type_id=str(_require(value, "type_id")),
            role_name=str(value.get("role_name", "")),
            kind=str(_require(value, "kind")),
            is_alive=bool(value.get("is_alive", False)),
            status=str(value.get("status", SECTION_UNKNOWN)),
            world_location=_vec3_from_metadata(value.get("world_location_m")),
            world_rotation=_rotation_from_metadata(value.get("world_rotation_deg")),
            local_box_center=_vec3_from_metadata(local.get("center_m")),
            local_half_extent=_vec3_from_metadata(local.get("half_extent_m")),
            local_box_rotation=_rotation_from_metadata(local.get("rotation_deg")),
            world_box=_box_from_metadata(value.get("world_bounding_box")),
            ground_footprint=_footprint_from_metadata(
                value.get("ground_footprint_xy_m")
            ),
            linear_velocity=_vec3_from_metadata(value.get("linear_velocity_mps")),
            angular_velocity=_vec3_from_metadata(
                value.get("angular_velocity_deg_s")
            ),
            acceleration=_vec3_from_metadata(value.get("acceleration_mps2")),
            speed_mps=(
                None if value.get("speed_mps") is None else float(value["speed_mps"])
            ),
            relative_to_ego=value.get("relative_to_ego"),
            physics_control_available=value.get("physics_control_available"),
            frame=None if value.get("frame") is None else int(value["frame"]),
            captured_at_utc=str(_require(value, "captured_at_utc")),
            source=str(_require(value, "source")),
            errors=tuple(str(item) for item in value.get("errors", ())),
        )


@dataclass(frozen=True)
class StaticObstacle:
    """A fixed scene object: environment object or static actor."""

    object_id: str
    name: str
    object_type: Optional[str]
    kind: str
    source_api: str
    status: str
    transform_location: Optional[Vec3]
    transform_rotation: Optional[Rotation]
    world_box: Optional[OrientedBox]
    ground_footprint: tuple[tuple[float, float], ...]
    frame: Optional[int]
    captured_at_utc: str
    errors: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.object_id, "object_id")
        _nonblank(self.source_api, "source_api")
        _nonblank(self.captured_at_utc, "captured_at_utc")
        if self.kind not in _KINDS:
            raise ValueError(f"unknown static kind {self.kind!r}")
        if self.status not in (SECTION_COMPLETE, SECTION_UNKNOWN):
            raise ValueError("static status must be COMPLETE or UNKNOWN")

    def to_metadata(self) -> dict:
        return {
            "object_id": self.object_id,
            "name": self.name,
            "object_type": self.object_type,
            "kind": self.kind,
            "source_api": self.source_api,
            "status": self.status,
            "transform": {
                "location_m": _vec3_to_metadata(self.transform_location),
                "rotation_deg": _rotation_to_metadata(self.transform_rotation),
            },
            "world_bounding_box": _box_to_metadata(self.world_box),
            "ground_footprint_xy_m": _footprint_to_metadata(self.ground_footprint),
            "frame": self.frame,
            "captured_at_utc": self.captured_at_utc,
            "errors": list(self.errors),
            "uncertainty": (
                "oriented bounding-box envelope, not a collision mesh; CARLA "
                "exposes no collision flag or mesh asset path"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "StaticObstacle":
        transform = value.get("transform") or {}
        return cls(
            object_id=str(_require(value, "object_id")),
            name=str(value.get("name", "")),
            object_type=value.get("object_type"),
            kind=str(_require(value, "kind")),
            source_api=str(_require(value, "source_api")),
            status=str(value.get("status", SECTION_UNKNOWN)),
            transform_location=_vec3_from_metadata(transform.get("location_m")),
            transform_rotation=_rotation_from_metadata(transform.get("rotation_deg")),
            world_box=_box_from_metadata(value.get("world_bounding_box")),
            ground_footprint=_footprint_from_metadata(
                value.get("ground_footprint_xy_m")
            ),
            frame=None if value.get("frame") is None else int(value["frame"]),
            captured_at_utc=str(_require(value, "captured_at_utc")),
            errors=tuple(str(item) for item in value.get("errors", ())),
        )


@dataclass(frozen=True)
class RoadTopology:
    """CARLA map/lane references. Topology is not a drivable-area proof."""

    map_name: str
    map_available: bool
    projection_lane_type: Optional[str]
    topology_segment_count: Optional[int]
    ego_waypoint: Optional[LaneReference]
    ego_lane_samples: tuple[LaneSample, ...]
    adjacent_lanes: tuple[LaneReference, ...]
    drivable_area_status: str
    limitations: tuple[str, ...]
    errors: tuple[str, ...]
    captured_at_utc: str
    frame: Optional[int]

    def __post_init__(self) -> None:
        _nonblank(self.captured_at_utc, "captured_at_utc")
        if self.drivable_area_status != "TOPOLOGY_ONLY_NOT_VERIFIED":
            raise ValueError(
                "drivable_area_status must stay TOPOLOGY_ONLY_NOT_VERIFIED"
            )

    def to_metadata(self) -> dict:
        return {
            "map_name": self.map_name,
            "map_available": bool(self.map_available),
            "projection_lane_type": self.projection_lane_type,
            "topology_segment_count": self.topology_segment_count,
            "ego_waypoint": (
                None if self.ego_waypoint is None else self.ego_waypoint.to_metadata()
            ),
            "ego_lane_samples": [
                sample.to_metadata() for sample in self.ego_lane_samples
            ],
            "adjacent_lanes": [lane.to_metadata() for lane in self.adjacent_lanes],
            "drivable_area_status": self.drivable_area_status,
            "drivable_area_note": (
                "lane waypoints describe CARLA road topology only; they are NOT "
                "a verified drivable area and do not account for actor occupancy"
            ),
            "limitations": list(self.limitations),
            "errors": list(self.errors),
            "captured_at_utc": self.captured_at_utc,
            "frame": self.frame,
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "RoadTopology":
        return cls(
            map_name=str(value.get("map_name", "")),
            map_available=bool(_require(value, "map_available")),
            projection_lane_type=value.get("projection_lane_type"),
            topology_segment_count=(
                None
                if value.get("topology_segment_count") is None
                else int(value["topology_segment_count"])
            ),
            ego_waypoint=(
                None
                if value.get("ego_waypoint") is None
                else LaneReference.from_metadata(value["ego_waypoint"])
            ),
            ego_lane_samples=tuple(
                LaneSample.from_metadata(item)
                for item in value.get("ego_lane_samples", ())
            ),
            adjacent_lanes=tuple(
                LaneReference.from_metadata(item)
                for item in value.get("adjacent_lanes", ())
            ),
            drivable_area_status=str(
                value.get("drivable_area_status", "TOPOLOGY_ONLY_NOT_VERIFIED")
            ),
            limitations=tuple(
                str(item) for item in value.get("limitations", ())
            ),
            errors=tuple(str(item) for item in value.get("errors", ())),
            captured_at_utc=str(_require(value, "captured_at_utc")),
            frame=None if value.get("frame") is None else int(value["frame"]),
        )


@dataclass(frozen=True)
class GeometryEvidence:
    """Counts and provenance for geometry collected in this snapshot."""

    available: bool
    environment_objects_total: Optional[int]
    environment_objects_selected: Optional[int]
    level_bounding_box_count: Optional[int]
    actor_world_box_count: int
    region: Optional[dict]
    sources: tuple[str, ...]
    errors: tuple[str, ...]
    limitations: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "available": bool(self.available),
            "environment_objects_total": self.environment_objects_total,
            "environment_objects_selected": self.environment_objects_selected,
            "level_bounding_box_count": self.level_bounding_box_count,
            "actor_world_box_count": int(self.actor_world_box_count),
            "region": self.region,
            "sources": list(self.sources),
            "errors": list(self.errors),
            "limitations": list(self.limitations),
            "bounding_box_model": (
                "world-space oriented envelopes; ground footprints are XY "
                "projections of the bottom face"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "GeometryEvidence":
        return cls(
            available=bool(_require(value, "available")),
            environment_objects_total=(
                None
                if value.get("environment_objects_total") is None
                else int(value["environment_objects_total"])
            ),
            environment_objects_selected=(
                None
                if value.get("environment_objects_selected") is None
                else int(value["environment_objects_selected"])
            ),
            level_bounding_box_count=(
                None
                if value.get("level_bounding_box_count") is None
                else int(value["level_bounding_box_count"])
            ),
            actor_world_box_count=int(value.get("actor_world_box_count", 0)),
            region=value.get("region"),
            sources=tuple(str(item) for item in value.get("sources", ())),
            errors=tuple(str(item) for item in value.get("errors", ())),
            limitations=tuple(
                str(item) for item in value.get("limitations", ())
            ),
        )


@dataclass(frozen=True)
class OccupancyEvidence:
    """Placeholder occupancy section. This task makes no occupancy decision."""

    status: str
    decision: None
    reason: str
    sources: tuple[str, ...]
    limitations: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.status in _FORBIDDEN_OCCUPANCY_STATES:
            raise ValueError(
                "AB-03-01-01 must not decide occupancy; status cannot be %r"
                % (self.status,)
            )
        if self.status not in _OCCUPANCY_STATES:
            raise ValueError(f"unknown occupancy status {self.status!r}")
        if self.decision is not None:
            raise ValueError("occupancy decision must stay None in AB-03-01-01")

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "available": False,
            "decision": None,
            "reason": self.reason,
            "sources": list(self.sources),
            "limitations": list(self.limitations),
            "unknown_not_free_note": (
                "UNKNOWN means no occupancy evidence was collected here; it is "
                "never equivalent to EMPTY or FREE"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "OccupancyEvidence":
        return cls(
            status=str(_require(value, "status")),
            decision=value.get("decision"),
            reason=str(value.get("reason", "")),
            sources=tuple(str(item) for item in value.get("sources", ())),
            limitations=tuple(
                str(item) for item in value.get("limitations", ())
            ),
        )


@dataclass(frozen=True)
class CollectionStatus:
    """Per-section acquisition outcome. Never hides a failure."""

    overall: str
    ego: str
    actors: str
    static_objects: str
    road_topology: str
    geometry: str
    occupancy: str
    frame_start: Optional[int]
    frame_end: Optional[int]
    captured_at_utc: str
    errors: tuple[str, ...]
    warnings: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.overall not in _COLLECTION_STATES:
            raise ValueError(f"unknown overall status {self.overall!r}")
        for name in (
            "ego",
            "actors",
            "static_objects",
            "road_topology",
            "geometry",
            "occupancy",
        ):
            if getattr(self, name) not in _SECTION_STATES:
                raise ValueError(f"unknown section status {name}={getattr(self, name)!r}")
        _nonblank(self.captured_at_utc, "captured_at_utc")

    def to_metadata(self) -> dict:
        return {
            "overall": self.overall,
            "sections": {
                "ego": self.ego,
                "actors": self.actors,
                "static_objects": self.static_objects,
                "road_topology": self.road_topology,
                "geometry": self.geometry,
                "occupancy": self.occupancy,
            },
            "frame_start": self.frame_start,
            "frame_end": self.frame_end,
            "frames_advanced": (
                None
                if self.frame_start is None or self.frame_end is None
                else self.frame_end - self.frame_start
            ),
            "captured_at_utc": self.captured_at_utc,
            "errors": list(self.errors),
            "warnings": list(self.warnings),
            "status_rule": (
                "INCOMPLETE when the ego or map is unavailable; PARTIAL when a "
                "section is partial/unavailable or an actor box is unusable; "
                "COMPLETE only when every required read succeeded"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "CollectionStatus":
        sections = value.get("sections") or {}
        return cls(
            overall=str(_require(value, "overall")),
            ego=str(sections.get("ego", SECTION_UNKNOWN)),
            actors=str(sections.get("actors", SECTION_UNKNOWN)),
            static_objects=str(sections.get("static_objects", SECTION_UNKNOWN)),
            road_topology=str(sections.get("road_topology", SECTION_UNKNOWN)),
            geometry=str(sections.get("geometry", SECTION_UNKNOWN)),
            occupancy=str(sections.get("occupancy", SECTION_UNKNOWN)),
            frame_start=(
                None if value.get("frame_start") is None else int(value["frame_start"])
            ),
            frame_end=(
                None if value.get("frame_end") is None else int(value["frame_end"])
            ),
            captured_at_utc=str(_require(value, "captured_at_utc")),
            errors=tuple(str(item) for item in value.get("errors", ())),
            warnings=tuple(str(item) for item in value.get("warnings", ())),
        )


@dataclass(frozen=True)
class SceneSnapshot:
    """A serializable, provenance-preserving view of one world capture."""

    snapshot_id: str
    timestamp_utc: str
    world_identity: dict
    coordinate_frame: str
    units: dict
    ego_state: EgoState
    actors: tuple[ActorRecord, ...]
    dynamic_obstacles: tuple[ActorRecord, ...]
    static_obstacles: tuple[StaticObstacle, ...]
    road_topology: RoadTopology
    geometry_evidence: GeometryEvidence
    occupancy_evidence: OccupancyEvidence
    collection_status: CollectionStatus
    source_provenance: dict

    def __post_init__(self) -> None:
        _nonblank(self.snapshot_id, "snapshot_id")
        _nonblank(self.timestamp_utc, "timestamp_utc")
        _nonblank(self.coordinate_frame, "coordinate_frame")
        if not isinstance(self.world_identity, Mapping):
            raise ValueError("world_identity must be a mapping")
        if not isinstance(self.source_provenance, Mapping):
            raise ValueError("source_provenance must be a mapping")
        actor_keys = {actor.identity_key for actor in self.actors}
        if len(actor_keys) != len(self.actors):
            raise ValueError("actor identity keys are not unique")
        if (
            self.ego_state.available
            and self.ego_state.actor_id is not None
            and f"actor:{self.ego_state.actor_id}" in actor_keys
        ):
            raise ValueError("the ego actor must not also appear as another actor")
        for actor in self.dynamic_obstacles:
            if actor.identity_key not in actor_keys:
                raise ValueError(
                    "dynamic_obstacles must reference actors in the actors list"
                )
        if (
            self.collection_status.overall == COLLECTION_COMPLETE
            and not self.ego_state.available
        ):
            raise ValueError("a snapshot without an ego cannot be COMPLETE")
        if (
            self.collection_status.overall == COLLECTION_COMPLETE
            and not self.road_topology.map_available
        ):
            raise ValueError("a snapshot without a map cannot be COMPLETE")

    def to_metadata(self) -> dict:
        return {
            "schema_version": SNAPSHOT_SCHEMA_VERSION,
            "snapshot_id": self.snapshot_id,
            "timestamp_utc": self.timestamp_utc,
            "world_identity": dict(self.world_identity),
            "coordinate_frame": self.coordinate_frame,
            "units": dict(self.units),
            "ego_state": self.ego_state.to_metadata(),
            "actors": [actor.to_metadata() for actor in self.actors],
            "dynamic_obstacles": [
                actor.to_metadata() for actor in self.dynamic_obstacles
            ],
            "static_obstacles": [
                item.to_metadata() for item in self.static_obstacles
            ],
            "road_topology": self.road_topology.to_metadata(),
            "geometry_evidence": self.geometry_evidence.to_metadata(),
            "occupancy_evidence": self.occupancy_evidence.to_metadata(),
            "collection_status": self.collection_status.to_metadata(),
            "source_provenance": dict(self.source_provenance),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination

    @classmethod
    def from_metadata(cls, value: Mapping) -> "SceneSnapshot":
        schema = value.get("schema_version")
        if str(schema) != SNAPSHOT_SCHEMA_VERSION:
            raise SnapshotFormatError(
                f"unsupported snapshot schema {schema!r}; expected "
                f"{SNAPSHOT_SCHEMA_VERSION!r}"
            )
        return cls(
            snapshot_id=str(_require(value, "snapshot_id")),
            timestamp_utc=str(_require(value, "timestamp_utc")),
            world_identity=dict(_require(value, "world_identity")),
            coordinate_frame=str(_require(value, "coordinate_frame")),
            units=dict(_require(value, "units")),
            ego_state=EgoState.from_metadata(_require(value, "ego_state")),
            actors=tuple(
                ActorRecord.from_metadata(item) for item in value.get("actors", ())
            ),
            dynamic_obstacles=tuple(
                ActorRecord.from_metadata(item)
                for item in value.get("dynamic_obstacles", ())
            ),
            static_obstacles=tuple(
                StaticObstacle.from_metadata(item)
                for item in value.get("static_obstacles", ())
            ),
            road_topology=RoadTopology.from_metadata(
                _require(value, "road_topology")
            ),
            geometry_evidence=GeometryEvidence.from_metadata(
                _require(value, "geometry_evidence")
            ),
            occupancy_evidence=OccupancyEvidence.from_metadata(
                _require(value, "occupancy_evidence")
            ),
            collection_status=CollectionStatus.from_metadata(
                _require(value, "collection_status")
            ),
            source_provenance=dict(_require(value, "source_provenance")),
        )


def scene_snapshot_from_metadata(value: Mapping) -> SceneSnapshot:
    return SceneSnapshot.from_metadata(value)


def load_scene_snapshot(path: str | Path) -> SceneSnapshot:
    source = Path(path)
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise SnapshotFormatError(f"cannot read snapshot {source}: {exc}") from exc
    if not isinstance(payload, Mapping):
        raise SnapshotFormatError("snapshot root must be an object")
    return SceneSnapshot.from_metadata(payload)


# --------------------------------------------------------------------------- #
# Collection
# --------------------------------------------------------------------------- #


def _frame_of(world: object) -> Optional[int]:
    try:
        return int(world.get_snapshot().frame)
    except Exception:
        return None


def _sim_time_of(world: object) -> Optional[float]:
    try:
        return float(world.get_snapshot().timestamp.elapsed_seconds)
    except Exception:
        return None


def _lane_type_name(value: object) -> str:
    name = getattr(value, "name", None)
    if isinstance(name, str) and name:
        return name
    return str(value)


def _lane_reference(waypoint: object, source: str) -> LaneReference:
    transform = waypoint.transform
    return LaneReference(
        road_id=int(waypoint.road_id),
        lane_id=int(waypoint.lane_id),
        lane_type=_lane_type_name(waypoint.lane_type),
        s=float(waypoint.s),
        lane_width=float(waypoint.lane_width),
        is_junction=bool(waypoint.is_junction),
        world_location=_vec3_attr(transform.location),
        yaw_deg=float(transform.rotation.yaw),
        source=source,
    )


def _lane_sample_key(waypoint: object) -> tuple:
    return (
        int(waypoint.road_id),
        int(waypoint.lane_id),
        round(float(waypoint.s), 2),
    )


def _walk_lane(
    waypoint: object,
    *,
    direction: str,
    step_m: float,
    count: int,
) -> tuple[LaneSample, ...]:
    if step_m <= 0.0 or count <= 0:
        return ()
    samples: list[LaneSample] = []
    current = waypoint
    visited = {_lane_sample_key(current)}
    for index in range(1, count + 1):
        method = getattr(current, "next" if direction == "next" else "previous")
        try:
            candidates = list(method(step_m))
        except Exception:
            break
        candidates = [
            item
            for item in candidates
            if _lane_sample_key(item) not in visited
        ]
        if not candidates:
            break
        candidates.sort(
            key=lambda item: (int(item.road_id), int(item.lane_id), float(item.s))
        )
        current = candidates[0]
        visited.add(_lane_sample_key(current))
        samples.append(
            LaneSample(
                distance_m=index * step_m,
                direction=direction,
                sibling_count=len(candidates),
                reference=_lane_reference(
                    current,
                    source=f"map waypoint.{direction}({step_m:g} m) walk",
                ),
            )
        )
    return tuple(samples)


def _project_ego_waypoint(
    map_obj: object,
    carla_module: object,
    location: object,
) -> tuple[Optional[object], Optional[str], tuple[str, ...]]:
    errors: list[str] = []
    lane_types = getattr(carla_module, "LaneType", None)
    for name in ("Driving", "Any"):
        lane_type = getattr(lane_types, name, None) if lane_types is not None else None
        if lane_type is None:
            continue
        try:
            waypoint = map_obj.get_waypoint(
                location, project_to_road=True, lane_type=lane_type
            )
        except Exception as exc:
            errors.append(f"get_waypoint(lane_type={name}): {type(exc).__name__}: {exc}")
            continue
        if waypoint is not None:
            return waypoint, name, tuple(errors)
    try:
        waypoint = map_obj.get_waypoint(location, project_to_road=False)
    except Exception as exc:
        errors.append(f"get_waypoint(project_to_road=False): {type(exc).__name__}: {exc}")
        return None, None, tuple(errors)
    if waypoint is not None:
        return waypoint, "unprojected", tuple(errors)
    return None, None, tuple(errors)


def _relative_to_ego(
    ego_location: Optional[Vec3],
    ego_rotation: Optional[Rotation],
    actor_location: Optional[Vec3],
) -> Optional[dict]:
    if ego_location is None or ego_rotation is None or actor_location is None:
        return None
    dx = actor_location.x - ego_location.x
    dy = actor_location.y - ego_location.y
    yaw = math.radians(ego_rotation.yaw_deg)
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    local_x = cos_yaw * dx + sin_yaw * dy
    local_y = -sin_yaw * dx + cos_yaw * dy
    bearing = math.degrees(math.atan2(dy, dx))
    bearing = (bearing + 180.0) % 360.0 - 180.0
    return {
        "distance_m": round(math.hypot(dx, dy), 6),
        "bearing_world_deg": round(bearing, 6),
        "local_x_m": round(local_x, 6),
        "local_y_m": round(local_y, 6),
        "longitudinal_m": round(local_x, 6),
        "lateral_m": round(local_y, 6),
        "frame_note": (
            "local_x is ego-forward, local_y is ego-right; world bearing is "
            "atan2(dy, dx) in the CARLA world frame"
        ),
    }


def _collect_ego(
    ego_actor: Optional[object],
    carla_module: object,
    *,
    captured_at_utc: str,
    frame: Optional[int],
    map_obj: Optional[object],
    lane_sample_step_m: float,
    lane_sample_count: int,
) -> tuple[EgoState, tuple[str, ...]]:
    errors: list[str] = []
    if ego_actor is None:
        return (
            EgoState(
                available=False,
                actor_id=None,
                role_name="",
                type_id="",
                world_location=None,
                world_rotation=None,
                linear_velocity=None,
                angular_velocity=None,
                acceleration=None,
                speed_mps=None,
                bounding_box=None,
                bounding_box_status=SECTION_UNKNOWN,
                ground_footprint=(),
                length_m=None,
                width_m=None,
                height_m=None,
                waypoint=None,
                lane_samples=(),
                frame=frame,
                captured_at_utc=captured_at_utc,
                source="live CARLA world",
                errors=("no live ego actor matched role_name/actor_id",),
            ),
            ("no live ego actor available",),
        )

    actor_id = _safe_int(getattr(ego_actor, "id", None))
    type_id = str(getattr(ego_actor, "type_id", ""))
    role = _role_name(ego_actor)
    try:
        transform = ego_actor.get_transform()
        world_location = _vec3_attr(transform.location, "ego transform location")
        world_rotation = _rotation_attr(transform.rotation)
    except Exception as exc:
        errors.append(f"ego get_transform: {type(exc).__name__}: {exc}")
        return (
            EgoState(
                available=False,
                actor_id=actor_id,
                role_name=role,
                type_id=type_id,
                world_location=None,
                world_rotation=None,
                linear_velocity=None,
                angular_velocity=None,
                acceleration=None,
                speed_mps=None,
                bounding_box=None,
                bounding_box_status=SECTION_UNKNOWN,
                ground_footprint=(),
                length_m=None,
                width_m=None,
                height_m=None,
                waypoint=None,
                lane_samples=(),
                frame=frame,
                captured_at_utc=captured_at_utc,
                source="live CARLA world",
                errors=tuple(errors),
            ),
            tuple(errors),
        )

    velocity = _optional_vec3(_safe_call(ego_actor, "get_velocity"))
    angular = _optional_vec3(_safe_call(ego_actor, "get_angular_velocity"))
    acceleration = _optional_vec3(_safe_call(ego_actor, "get_acceleration"))

    box: Optional[OrientedBox] = None
    box_status = SECTION_UNKNOWN
    footprint: tuple[tuple[float, float], ...] = ()
    length = width = height = None
    try:
        raw_box = ego_actor.bounding_box
        local_center = _vec3_attr(raw_box.location, "ego bbox location")
        extent = _vec3_attr(raw_box.extent, "ego bbox extent")
        if extent.x < 0.0 or extent.y < 0.0 or extent.z < 0.0:
            raise ValueError("ego bounding-box extent is negative")
        box = world_box_from_local(
            local_center, extent, location=world_location, rotation=world_rotation
        )
        footprint = ground_footprint_polygon(box)
        length = 2.0 * extent.x
        width = 2.0 * extent.y
        height = 2.0 * extent.z
        box_status = SECTION_COMPLETE
    except Exception as exc:
        errors.append(f"ego bounding_box: {type(exc).__name__}: {exc}")

    waypoint = None
    lane_samples: tuple[LaneSample, ...] = ()
    if map_obj is not None:
        raw_location = transform.location
        projected, _lane_name, projection_errors = _project_ego_waypoint(
            map_obj, carla_module, raw_location
        )
        errors.extend(projection_errors)
        if projected is not None:
            try:
                waypoint = _lane_reference(projected, source="map.get_waypoint(ego)")
                lane_samples = _walk_lane(
                    projected,
                    direction="next",
                    step_m=lane_sample_step_m,
                    count=lane_sample_count,
                ) + _walk_lane(
                    projected,
                    direction="previous",
                    step_m=lane_sample_step_m,
                    count=lane_sample_count,
                )
            except Exception as exc:
                errors.append(f"ego lane walk: {type(exc).__name__}: {exc}")

    return (
        EgoState(
            available=True,
            actor_id=actor_id,
            role_name=role,
            type_id=type_id,
            world_location=world_location,
            world_rotation=world_rotation,
            linear_velocity=velocity,
            angular_velocity=angular,
            acceleration=acceleration,
            speed_mps=_speed_mps(velocity),
            bounding_box=box,
            bounding_box_status=box_status,
            ground_footprint=footprint,
            length_m=length,
            width_m=width,
            height_m=height,
            waypoint=waypoint,
            lane_samples=lane_samples,
            frame=frame,
            captured_at_utc=captured_at_utc,
            source=f"live CARLA ego actor id={actor_id}",
            errors=tuple(errors),
        ),
        tuple(errors),
    )


def _safe_call(target: object, name: str) -> object:
    method = getattr(target, name, None)
    if method is None:
        return None
    try:
        return method()
    except Exception:
        return None


def _collect_actor(
    actor: object,
    *,
    ego: EgoState,
    captured_at_utc: str,
    frame: Optional[int],
    record_index: int,
) -> ActorRecord:
    errors: list[str] = []
    actor_id = _safe_int(getattr(actor, "id", None))
    type_id = str(getattr(actor, "type_id", "") or "")
    role = _role_name(actor)
    kind = classify_actor_kind(type_id)
    if actor_id is None:
        errors.append("actor id unavailable from the world")
    try:
        is_alive = bool(getattr(actor, "is_alive", False))
    except Exception as exc:
        is_alive = False
        errors.append(f"is_alive: {type(exc).__name__}: {exc}")

    world_location = world_rotation = None
    local_center = local_extent = local_rotation = None
    world_box = None
    footprint: tuple[tuple[float, float], ...] = ()
    status = SECTION_UNKNOWN
    try:
        transform = actor.get_transform()
        world_location = _vec3_attr(transform.location, "actor transform location")
        world_rotation = _rotation_attr(transform.rotation)
    except Exception as exc:
        errors.append(f"get_transform: {type(exc).__name__}: {exc}")

    try:
        raw_box = actor.bounding_box
        local_center = _vec3_attr(raw_box.location, "bbox location")
        local_extent = _vec3_attr(raw_box.extent, "bbox extent")
        raw_rotation = getattr(raw_box, "rotation", None)
        local_rotation = (
            _rotation_attr(raw_rotation) if raw_rotation is not None else Rotation()
        )
        if local_extent.x < 0.0 or local_extent.y < 0.0 or local_extent.z < 0.0:
            raise ValueError("bounding-box extent is negative")
        if world_location is not None and world_rotation is not None:
            world_box = world_box_from_local(
                local_center,
                local_extent,
                location=world_location,
                rotation=world_rotation,
            )
            footprint = ground_footprint_polygon(world_box)
        else:
            raise ValueError("world transform unavailable for box conversion")
        status = SECTION_COMPLETE
    except Exception as exc:
        errors.append(f"bounding_box: {type(exc).__name__}: {exc}")

    velocity = _optional_vec3(_safe_call(actor, "get_velocity"))
    angular = _optional_vec3(_safe_call(actor, "get_angular_velocity"))
    acceleration = _optional_vec3(_safe_call(actor, "get_acceleration"))
    physics_available = None
    get_physics = getattr(actor, "get_physics_control", None)
    if get_physics is not None:
        try:
            get_physics()
            physics_available = True
        except Exception:
            physics_available = False

    return ActorRecord(
        actor_id=actor_id,
        identity_status=(
            SECTION_COMPLETE if actor_id is not None else SECTION_UNKNOWN
        ),
        record_index=record_index,
        type_id=type_id,
        role_name=role,
        kind=kind,
        is_alive=is_alive,
        status=status,
        world_location=world_location,
        world_rotation=world_rotation,
        local_box_center=local_center,
        local_half_extent=local_extent,
        local_box_rotation=local_rotation,
        world_box=world_box,
        ground_footprint=footprint,
        linear_velocity=velocity,
        angular_velocity=angular,
        acceleration=acceleration,
        speed_mps=_speed_mps(velocity),
        relative_to_ego=_relative_to_ego(
            ego.world_location, ego.world_rotation, world_location
        ),
        physics_control_available=physics_available,
        frame=frame,
        captured_at_utc=captured_at_utc,
        source=f"world.get_actors() actor id={actor_id}",
        errors=tuple(errors),
    )


def _collect_static_environment(
    world: object,
    carla_module: object,
    *,
    captured_at_utc: str,
    frame: Optional[int],
    region: Optional[dict],
) -> tuple[
    tuple[StaticObstacle, ...],
    int,
    Optional[int],
    tuple[str, ...],
    tuple[str, ...],
]:
    api_errors: list[str] = []
    item_failures: list[str] = []
    label = getattr(getattr(carla_module, "CityObjectLabel", None), "Any", None)
    try:
        raw_objects = list(world.get_environment_objects(label))
    except Exception as exc:
        return (
            (),
            0,
            None,
            (f"get_environment_objects: {type(exc).__name__}: {exc}",),
            (),
        )
    total = len(raw_objects)
    selected: list[StaticObstacle] = []
    for index, item in enumerate(raw_objects):
        raw_id = getattr(item, "id", None)
        if raw_id is None:
            # Never merge objects on a shared "unknown" id.
            object_id = f"unknown-env:{index}"
            identity_note = (
                "environment object id unavailable; assigned a unique fallback id"
            )
        else:
            object_id = str(raw_id)
            identity_note = None
        name = str(getattr(item, "name", ""))
        object_type = getattr(item, "type", None)
        item_errors: list[str] = []
        if identity_note is not None:
            item_errors.append(identity_note)
        world_box = None
        footprint: tuple[tuple[float, float], ...] = ()
        transform_location = transform_rotation = None
        status = SECTION_UNKNOWN
        try:
            transform = item.transform
            transform_location = _vec3_attr(transform.location, "env transform location")
            transform_rotation = _rotation_attr(transform.rotation)
            raw_box = item.bounding_box
            raw_rotation = getattr(raw_box, "rotation", None)
            box_rotation = (
                _rotation_attr(raw_rotation) if raw_rotation is not None else Rotation()
            )
            world_box = OrientedBox(
                center=_vec3_attr(raw_box.location, "env bbox location"),
                half_extent=_vec3_attr(raw_box.extent, "env bbox extent"),
                rotation=box_rotation,
            )
            footprint = ground_footprint_polygon(world_box)
            status = SECTION_COMPLETE
        except Exception as exc:
            item_errors.append(f"{type(exc).__name__}: {exc}")
        if region is not None and world_box is not None and not _box_in_region(
            world_box, region
        ):
            continue
        kind = _classify_environment_type(object_type)
        selected.append(
            StaticObstacle(
                object_id=object_id,
                name=name,
                object_type=None if object_type is None else str(object_type),
                kind=kind,
                source_api="world.get_environment_objects(CityObjectLabel.Any)",
                status=status,
                transform_location=transform_location,
                transform_rotation=transform_rotation,
                world_box=world_box,
                ground_footprint=footprint,
                frame=frame,
                captured_at_utc=captured_at_utc,
                errors=tuple(item_errors),
            )
        )
        if item_errors:
            item_failures.append(
                f"environment object {object_id}: " + "; ".join(item_errors)
            )
    selected.sort(key=_static_sort_key)
    return tuple(selected), total, None, tuple(api_errors), tuple(item_failures)


def _classify_environment_type(object_type: object) -> str:
    """Environment objects are fixed scenery by source; classify within that."""

    text = str(object_type or "").lower()
    if "traffic" in text:
        return KIND_TRAFFIC_INFRASTRUCTURE
    return KIND_STATIC_PROP


def _static_sort_key(item: StaticObstacle) -> tuple:
    try:
        return (0, int(item.object_id))
    except Exception:
        return (1, item.object_id)


def _box_in_region(box: OrientedBox, region: dict) -> bool:
    center = region.get("center_m")
    radius = float(region.get("radius_m", 0.0))
    if not center or radius <= 0.0:
        return True
    x0, x1 = box.x_span
    y0, y1 = box.y_span
    cx, cy = float(center[0]), float(center[1])
    nearest_x = min(max(cx, x0), x1)
    nearest_y = min(max(cy, y0), y1)
    return math.hypot(cx - nearest_x, cy - nearest_y) <= radius + _EPS


def _collect_static_actors(
    actors: Sequence[ActorRecord],
    *,
    captured_at_utc: str,
    frame: Optional[int],
) -> tuple[StaticObstacle, ...]:
    items: list[StaticObstacle] = []
    for actor in actors:
        if actor.kind not in STATIC_OBSTACLE_KINDS:
            continue
        items.append(
            StaticObstacle(
                object_id=f"actor:{actor.actor_id}",
                name=actor.type_id,
                object_type=actor.type_id,
                kind=actor.kind,
                source_api=actor.source,
                status=actor.status,
                transform_location=actor.world_location,
                transform_rotation=actor.world_rotation,
                world_box=actor.world_box,
                ground_footprint=actor.ground_footprint,
                frame=frame,
                captured_at_utc=captured_at_utc,
                errors=actor.errors,
            )
        )
    return tuple(items)


def _collect_road_topology(
    map_obj: Optional[object],
    carla_module: object,
    ego: EgoState,
    *,
    map_errors: Sequence[str],
    captured_at_utc: str,
    frame: Optional[int],
) -> RoadTopology:
    limitations = [
        "CARLA lane waypoints describe road topology only; they are not a "
        "verified drivable area and do not account for actor occupancy",
        "the lane walk is bounded in distance and stops at lane ends",
        "adjacent lanes are reported only when CARLA exposes them",
    ]
    if map_obj is None:
        return RoadTopology(
            map_name="",
            map_available=False,
            projection_lane_type=None,
            topology_segment_count=None,
            ego_waypoint=None,
            ego_lane_samples=(),
            adjacent_lanes=(),
            drivable_area_status="TOPOLOGY_ONLY_NOT_VERIFIED",
            limitations=tuple(limitations),
            errors=tuple(map_errors),
            captured_at_utc=captured_at_utc,
            frame=frame,
        )
    errors = list(map_errors)
    map_name = ""
    try:
        map_name = str(map_obj.name)
    except Exception as exc:
        errors.append(f"map.name: {type(exc).__name__}: {exc}")

    topology_count = None
    try:
        topology_count = len(map_obj.get_topology())
    except Exception as exc:
        errors.append(f"map.get_topology: {type(exc).__name__}: {exc}")

    adjacent: list[LaneReference] = []
    projection_lane_type = None
    ego_waypoint = ego.waypoint
    if ego_waypoint is not None and ego.available:
        try:
            raw_location = carla_module.Location(
                x=ego.world_location.x,
                y=ego.world_location.y,
                z=ego.world_location.z,
            )
            projected, projection_lane_type, projection_errors = _project_ego_waypoint(
                map_obj, carla_module, raw_location
            )
            errors.extend(projection_errors)
            if projected is not None:
                for label, getter in (
                    ("left", "get_left_lane"),
                    ("right", "get_right_lane"),
                ):
                    method = getattr(projected, getter, None)
                    if method is None:
                        continue
                    for lane in _as_waypoints(method()):
                        adjacent.append(
                            _lane_reference(
                                lane,
                                source=f"map waypoint.{getter}() ({label})",
                            )
                        )
        except Exception as exc:
            errors.append(f"adjacent lanes: {type(exc).__name__}: {exc}")

    return RoadTopology(
        map_name=map_name,
        map_available=True,
        projection_lane_type=projection_lane_type,
        topology_segment_count=topology_count,
        ego_waypoint=ego_waypoint,
        ego_lane_samples=ego.lane_samples,
        adjacent_lanes=tuple(adjacent),
        drivable_area_status="TOPOLOGY_ONLY_NOT_VERIFIED",
        limitations=tuple(limitations),
        errors=tuple(errors),
        captured_at_utc=captured_at_utc,
        frame=frame,
    )


def _as_waypoints(value: object) -> tuple[object, ...]:
    if value is None:
        return ()
    if isinstance(value, (list, tuple)):
        return tuple(item for item in value if item is not None)
    return (value,)


def collect_live_actor_records(
    world: object,
    *,
    captured_at_utc: str,
    frame: Optional[int] = None,
) -> tuple[ActorRecord, ...]:
    """Collect every live actor as a read-only :class:`ActorRecord`.

    Reuses the same actor collector as :func:`collect_scene_snapshot` so
    geometry, velocity, angular velocity, footprint and source frame stay
    aligned with the snapshot schema. No spawn, tick or mutation occurs.
    """

    timestamp = captured_at_utc or _utc_now()
    frame_value = _frame_of(world) if frame is None else int(frame)
    placeholder_ego = EgoState(
        available=False,
        actor_id=None,
        role_name="",
        type_id="",
        world_location=None,
        world_rotation=None,
        linear_velocity=None,
        angular_velocity=None,
        acceleration=None,
        speed_mps=None,
        bounding_box=None,
        bounding_box_status=SECTION_UNKNOWN,
        ground_footprint=(),
        length_m=None,
        width_m=None,
        height_m=None,
        waypoint=None,
        lane_samples=(),
        frame=frame_value,
        captured_at_utc=timestamp,
        source="not collected: live actor geometry helper",
        errors=(),
    )
    raw = list(world.get_actors())
    records: list[ActorRecord] = []
    for index, actor in enumerate(raw):
        records.append(
            _collect_actor(
                actor,
                ego=placeholder_ego,
                captured_at_utc=timestamp,
                frame=frame_value,
                record_index=index,
            )
        )
    records.sort(
        key=lambda item: (
            item.actor_id is None,
            item.actor_id if item.actor_id is not None else 0,
            item.record_index,
        )
    )
    return tuple(records)


def collect_scene_snapshot(
    world: object,
    carla_module: object,
    *,
    captured_at_utc: Optional[str] = None,
    ego_actor_id: Optional[int] = None,
    static_region_radius_m: Optional[float] = 40.0,
    lane_sample_step_m: float = 2.0,
    lane_sample_count: int = 5,
    server_version: Optional[str] = None,
    client_version: Optional[str] = None,
    endpoint: Optional[str] = None,
    settings_read_only: Optional[Mapping] = None,
) -> SceneSnapshot:
    """Capture one consistent, read-only snapshot of ``world``.

    Every section is attempted independently and its outcome is recorded.
    A failure never produces a snapshot that looks complete: the overall
    status becomes INCOMPLETE or PARTIAL and the error is retained.
    """

    timestamp = captured_at_utc or _utc_now()
    frame_start = _frame_of(world)
    sim_time = _sim_time_of(world)
    errors: list[str] = []
    warnings: list[str] = []

    map_obj = None
    map_errors: list[str] = []
    try:
        map_obj = world.get_map()
    except Exception as exc:
        map_errors.append(f"world.get_map: {type(exc).__name__}: {exc}")
        errors.extend(map_errors)

    # Ego discovery and state.
    actors_raw: list[object] = []
    actors_status = SECTION_COMPLETE
    try:
        actors_raw = list(world.get_actors())
    except Exception as exc:
        actors_status = SECTION_UNAVAILABLE
        errors.append(f"world.get_actors: {type(exc).__name__}: {exc}")
    ego_actor, identity_source, identity_warnings = find_ego_actor(
        actors_raw, ego_actor_id=ego_actor_id
    )
    warnings.extend(identity_warnings)
    ego, ego_errors = _collect_ego(
        ego_actor,
        carla_module,
        captured_at_utc=timestamp,
        frame=frame_start,
        map_obj=map_obj,
        lane_sample_step_m=lane_sample_step_m,
        lane_sample_count=lane_sample_count,
    )
    errors.extend(ego_errors)
    ego_section_status = SECTION_COMPLETE if ego.available else SECTION_UNAVAILABLE
    if not ego.available:
        errors.append(f"ego unavailable ({identity_source})")

    # Other actors.
    actor_records: list[ActorRecord] = []
    ego_id = ego.actor_id if ego.available else None
    for record_index, actor in enumerate(actors_raw):
        if ego_id is not None and _safe_int(getattr(actor, "id", None)) == ego_id:
            continue
        record = _collect_actor(
            actor,
            ego=ego,
            captured_at_utc=timestamp,
            frame=frame_start,
            record_index=record_index,
        )
        actor_records.append(record)
        if (
            record.status != SECTION_COMPLETE
            and record.kind not in _NON_OBSTACLE_KINDS
        ):
            actors_status = SECTION_PARTIAL
            errors.append(
                f"actor {record.identity_key} geometry UNKNOWN: "
                + "; ".join(record.errors)
            )
        if record.identity_status != SECTION_COMPLETE:
            actors_status = SECTION_PARTIAL
            errors.append(
                f"actor {record.identity_key} id UNKNOWN: "
                "a stable fallback identity was used"
            )
    actor_records.sort(
        key=lambda item: (
            item.actor_id is None,
            item.actor_id if item.actor_id is not None else 0,
            item.record_index,
        )
    )
    dynamic = tuple(
        item
        for item in actor_records
        if item.kind in DYNAMIC_OBSTACLE_KINDS and item.is_alive
    )

    # Static environment objects, bounded to a region around the ego when known.
    region = None
    if ego.available and static_region_radius_m is not None and static_region_radius_m > 0:
        region = {
            "center_m": [round(ego.world_location.x, 6), round(ego.world_location.y, 6)],
            "radius_m": float(static_region_radius_m),
            "source": "ego world location",
        }
    (
        env_records,
        env_total,
        env_level_count,
        env_api_errors,
        env_item_failures,
    ) = _collect_static_environment(
        world,
        carla_module,
        captured_at_utc=timestamp,
        frame=frame_start,
        region=region,
    )
    if env_api_errors:
        errors.extend(env_api_errors)
    if env_item_failures:
        errors.extend(env_item_failures)
    static_actors = _collect_static_actors(
        actor_records, captured_at_utc=timestamp, frame=frame_start
    )
    static_records = tuple(static_actors) + tuple(env_records)
    if env_api_errors:
        static_status = SECTION_UNAVAILABLE
    elif env_item_failures:
        static_status = SECTION_PARTIAL
    else:
        static_status = SECTION_COMPLETE

    # Level bounding boxes are an extra geometry count, not an obstacle list.
    level_count = env_level_count
    if level_count is None:
        label = getattr(getattr(carla_module, "CityObjectLabel", None), "Any", None)
        try:
            level_count = len(world.get_level_bbs(label))
        except Exception as exc:
            errors.append(f"get_level_bbs: {type(exc).__name__}: {exc}")

    # Geometry evidence: what raw geometry this capture actually produced.
    geometry_errors = list(env_api_errors) + list(env_item_failures)
    if any(
        item.status != SECTION_COMPLETE
        and item.kind not in _NON_OBSTACLE_KINDS
        for item in actor_records
    ):
        geometry_errors.append("one or more actor boxes are UNKNOWN")
    geometry = GeometryEvidence(
        available=actors_status != SECTION_UNAVAILABLE or static_status != SECTION_UNAVAILABLE,
        environment_objects_total=env_total if not env_api_errors else None,
        environment_objects_selected=len(env_records) if not env_api_errors else None,
        level_bounding_box_count=level_count,
        actor_world_box_count=len(actor_records),
        region=region,
        sources=(
            "world.get_actors()",
            "world.get_environment_objects(CityObjectLabel.Any)",
            "world.get_level_bbs(CityObjectLabel.Any)",
        ),
        errors=tuple(geometry_errors),
        limitations=(
            "bounding boxes are conservative envelopes, not collision meshes",
            "CARLA exposes no collision flag, mesh asset path or actor scale",
            "static objects are region-filtered when an ego location is known",
        ),
    )
    geometry_status = SECTION_PARTIAL if geometry_errors else SECTION_COMPLETE

    road = _collect_road_topology(
        map_obj,
        carla_module,
        ego,
        map_errors=map_errors,
        captured_at_utc=timestamp,
        frame=frame_start,
    )
    road_status = SECTION_COMPLETE
    if not road.map_available:
        road_status = SECTION_UNAVAILABLE
    elif road.errors or road.ego_waypoint is None:
        road_status = SECTION_PARTIAL
    if road.topology_segment_count == 0:
        warnings.append(
            "CARLA map exposes zero topology segments; lane references come "
            "from get_waypoint projection only"
        )

    occupancy = OccupancyEvidence(
        status=OCCUPANCY_UNKNOWN,
        decision=None,
        reason=(
            "AB-03-01-01 acquires raw scene geometry only; no occupancy "
            "capture or decision is performed"
        ),
        sources=(),
        limitations=(
            "actor and object boxes are not occupancy evidence",
            "UNKNOWN is not EMPTY or FREE",
        ),
    )

    frame_end = _frame_of(world)
    if frame_start is not None and frame_end is not None and frame_end != frame_start:
        warnings.append(
            f"world advanced {frame_end - frame_start} frame(s) during capture"
        )

    overall = COLLECTION_COMPLETE
    frame_advanced = (
        frame_start is not None
        and frame_end is not None
        and frame_end != frame_start
    )
    if not ego.available or not road.map_available:
        overall = COLLECTION_INCOMPLETE
    elif (
        errors
        or frame_advanced
        or actors_status == SECTION_PARTIAL
        or static_status == SECTION_UNAVAILABLE
        or geometry_errors
    ):
        overall = COLLECTION_PARTIAL

    status = CollectionStatus(
        overall=overall,
        ego=ego_section_status,
        actors=actors_status,
        static_objects=static_status,
        road_topology=road_status,
        geometry=geometry_status,
        occupancy=OCCUPANCY_UNKNOWN,
        frame_start=frame_start,
        frame_end=frame_end,
        captured_at_utc=timestamp,
        errors=tuple(errors),
        warnings=tuple(warnings),
    )

    snapshot_id = _snapshot_id(timestamp, frame_start)
    world_identity = {
        "map_name": road.map_name,
        "server_version": server_version,
        "client_version": client_version,
        "carla_endpoint": endpoint,
        "frame_start": frame_start,
        "frame_end": frame_end,
        "sim_time_s": sim_time,
        "settings_read_only": None if settings_read_only is None else dict(settings_read_only),
        "setting_change_note": "settings are recorded as read; none were applied",
    }
    provenance = {
        "collector": "vln.carla.scene_snapshot.collect_scene_snapshot",
        "collector_version": SNAPSHOT_SCHEMA_VERSION,
        "api_calls": [
            "world.get_snapshot",
            "world.get_settings",
            "world.get_actors",
            "world.get_environment_objects",
            "world.get_level_bbs",
            "world.get_map",
            "map.get_waypoint",
            "map.get_topology",
            "actor.get_transform",
            "actor.get_velocity",
            "actor.get_angular_velocity",
            "actor.get_acceleration",
            "actor.bounding_box",
            "actor.get_physics_control",
        ],
        "read_only": True,
        "spawned_actors": 0,
        "world_settings_changed": False,
        "tick_calls": 0,
        "vehicle_motion_executed": False,
        "parking_session_created": False,
        "kernel_motion_authorized": False,
        "taichu_invoked": False,
        "identity_source": identity_source,
        "notes": [
            "automatic acquisition from the connected world; no configured "
            "spawn pose, bay id or obstacle coordinate is used",
        ],
    }

    return SceneSnapshot(
        snapshot_id=snapshot_id,
        timestamp_utc=timestamp,
        world_identity=world_identity,
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        ego_state=ego,
        actors=tuple(actor_records),
        dynamic_obstacles=dynamic,
        static_obstacles=static_records,
        road_topology=road,
        geometry_evidence=geometry,
        occupancy_evidence=occupancy,
        collection_status=status,
        source_provenance=provenance,
    )


def _snapshot_id(timestamp_utc: str, frame: Optional[int]) -> str:
    compact = timestamp_utc
    try:
        parsed = datetime.fromisoformat(timestamp_utc.replace("Z", "+00:00"))
        compact = parsed.astimezone(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    except Exception:
        compact = "".join(ch for ch in timestamp_utc if ch.isalnum())[:20] or "unknown"
    suffix = "" if frame is None else f"-f{frame}"
    return f"ab03-scene-{compact}{suffix}"


def collect_frame_anchored_ego(
    world: object,
    carla_module: object,
    *,
    ego_actor_id: int,
    expected_frame: int,
    captured_at_utc: Optional[str] = None,
) -> EgoState:
    """Re-read the live ego so its frame is provably ``expected_frame``.

    The world frame is read immediately before and immediately after the ego
    reads. Only when both reads equal ``expected_frame`` is the returned ego
    available with ``frame == expected_frame``: the pose then provably
    belongs to the same world frame the occupancy capture recorded. Any frame
    movement, missing actor or failed read returns an **unavailable** ego
    with the reason recorded in ``errors``; callers must never fall back to a
    silently older ego when an anchored one was requested.
    """

    timestamp = captured_at_utc or _utc_now()

    def _unavailable(frame: Optional[int], *reasons: str) -> EgoState:
        return EgoState(
            available=False,
            actor_id=ego_actor_id,
            role_name="",
            type_id="",
            world_location=None,
            world_rotation=None,
            linear_velocity=None,
            angular_velocity=None,
            acceleration=None,
            speed_mps=None,
            bounding_box=None,
            bounding_box_status=SECTION_UNKNOWN,
            ground_footprint=(),
            length_m=None,
            width_m=None,
            height_m=None,
            waypoint=None,
            lane_samples=(),
            frame=frame,
            captured_at_utc=timestamp,
            source=(
                f"frame-anchored ego recheck (expected world frame "
                f"{expected_frame})"
            ),
            errors=reasons,
        )

    frame_before = _frame_of(world)
    if frame_before is None:
        return _unavailable(None, "frame read failed before ego recheck")
    if frame_before != expected_frame:
        return _unavailable(
            frame_before,
            (
                f"frame moved before ego recheck: expected {expected_frame}, "
                f"read {frame_before}"
            ),
        )
    try:
        actor = world.get_actor(ego_actor_id)
    except Exception as exc:
        return _unavailable(
            frame_before,
            f"ego actor {ego_actor_id} lookup failed: "
            f"{type(exc).__name__}: {exc}",
        )
    if actor is None:
        return _unavailable(
            frame_before, f"ego actor {ego_actor_id} is not alive"
        )
    try:
        transform = actor.get_transform()
        location = _vec3_attr(transform.location, "ego transform location")
        rotation = _rotation_attr(transform.rotation)
    except Exception as exc:
        return _unavailable(
            frame_before,
            f"ego get_transform: {type(exc).__name__}: {exc}",
        )
    velocity = _optional_vec3(_safe_call(actor, "get_velocity"))
    angular = _optional_vec3(_safe_call(actor, "get_angular_velocity"))
    acceleration = _optional_vec3(_safe_call(actor, "get_acceleration"))

    frame_after = _frame_of(world)
    if frame_after is None:
        return _unavailable(frame_before, "frame read failed after ego recheck")
    if frame_after != expected_frame:
        return _unavailable(
            frame_before,
            (
                f"frame advanced during ego recheck: {frame_before} -> "
                f"{frame_after}"
            ),
        )
    return EgoState(
        available=True,
        actor_id=_safe_int(getattr(actor, "id", None)),
        role_name=_role_name(actor),
        type_id=str(getattr(actor, "type_id", "")),
        world_location=location,
        world_rotation=rotation,
        linear_velocity=velocity,
        angular_velocity=angular,
        acceleration=acceleration,
        speed_mps=_speed_mps(velocity),
        bounding_box=None,
        bounding_box_status=SECTION_UNKNOWN,
        ground_footprint=(),
        length_m=None,
        width_m=None,
        height_m=None,
        waypoint=None,
        lane_samples=(),
        frame=expected_frame,
        captured_at_utc=timestamp,
        source=(
            f"frame-anchored ego recheck at world frame {expected_frame} "
            "(frame confirmed identical before and after the read)"
        ),
        errors=(),
    )


# --------------------------------------------------------------------------- #
# Adapters for existing planning / probe consumers
# --------------------------------------------------------------------------- #


def to_vehicle_start_pose(snapshot: SceneSnapshot):
    """Convert the live ego into the existing ``VehicleStartPose``.

    Raises ``SnapshotIncompleteError`` when the ego or its speed is unavailable
    so a missing value is never replaced by a configured or zero pose.
    """

    ego = snapshot.ego_state
    if not ego.available or ego.world_location is None or ego.world_rotation is None:
        raise SnapshotIncompleteError(
            "snapshot has no available ego; refusing to fabricate a start pose"
        )
    if ego.speed_mps is None:
        raise SnapshotIncompleteError(
            "ego speed is UNKNOWN in this snapshot; refusing to substitute zero"
        )
    from vln.carla.joint_parking import VehicleStartPose

    return VehicleStartPose(
        x=ego.world_location.x,
        y=ego.world_location.y,
        z=ego.world_location.z,
        yaw_rad=math.radians(ego.world_rotation.yaw_deg),
        speed_mps=ego.speed_mps,
        source=(
            f"scene snapshot {snapshot.snapshot_id} ego actor {ego.actor_id}"
        ),
        captured_at_utc=ego.captured_at_utc or snapshot.timestamp_utc,
        frame=ego.frame,
    )


def to_scene_objects(snapshot: SceneSnapshot) -> tuple[SceneObject, ...]:
    """Rebuild the ``SceneObject`` form used by ``cast_ray_query``.

    Box-less records are skipped because their geometry is UNKNOWN; they are
    still present in the snapshot itself.
    """

    objects: list[SceneObject] = []
    if snapshot.ego_state.bounding_box is not None and snapshot.ego_state.available:
        ego = snapshot.ego_state
        objects.append(
            SceneObject(
                object_id=f"ego:{ego.actor_id}",
                name=ego.type_id,
                object_type="EGO",
                source_api=ego.source,
                transform_location=ego.world_location,
                transform_rotation=ego.world_rotation,
                transform_scale=None,
                local_box=None,
                world_box=ego.bounding_box,
                collision_enabled=None,
                collision_note="ego box from the live world; envelope, not mesh",
                is_alive=True,
                physics_control_available=None,
            )
        )
    for actor in snapshot.actors:
        if actor.world_box is None or actor.world_location is None or actor.world_rotation is None:
            continue
        local_box = None
        if actor.local_box_center is not None and actor.local_half_extent is not None:
            local_box = OrientedBox(
                center=actor.local_box_center,
                half_extent=actor.local_half_extent,
                rotation=actor.local_box_rotation or Rotation(),
            )
        objects.append(
            SceneObject(
                object_id=actor.identity_key,
                name=actor.type_id,
                object_type="ACTOR",
                source_api=actor.source,
                transform_location=actor.world_location,
                transform_rotation=actor.world_rotation,
                transform_scale=None,
                local_box=local_box,
                world_box=actor.world_box,
                collision_enabled=None,
                collision_note=(
                    "world box from the snapshot; assumes actor scale 1.0 and an "
                    "envelope, not a collision mesh"
                ),
                is_alive=actor.is_alive,
                physics_control_available=actor.physics_control_available,
            )
        )
    for item in snapshot.static_obstacles:
        if item.world_box is None:
            continue
        objects.append(
            SceneObject(
                object_id=f"static:{item.object_id}",
                name=item.name,
                object_type=item.object_type,
                source_api=item.source_api,
                transform_location=item.transform_location or item.world_box.center,
                transform_rotation=item.transform_rotation or Rotation(),
                transform_scale=None,
                local_box=None,
                world_box=item.world_box,
                collision_enabled=None,
                collision_note=(
                    "environment box is already world-space; envelope, not mesh"
                ),
            )
        )
    return tuple(objects)


def to_unknown_obstacles(snapshot: SceneSnapshot) -> tuple:
    """Expose snapshot geometry as UNKNOWN obstacles for the joint planner.

    No occupancy decision is made here: every item is ``UNKNOWN_OBSTACLE`` and
    ``ray_confirmed=False``. Consumers must combine it with separate evidence
    before treating anything as a confirmed obstruction.
    """

    from vln.carla.north_strip_w6_reassessment import Obstacle

    def _spans(box: OrientedBox) -> Optional[tuple]:
        if box.non_volumetric:
            return None
        x_span = box.x_span
        y_span = box.y_span
        if x_span[0] >= x_span[1] or y_span[0] >= y_span[1]:
            return None
        return x_span, y_span, box.z_span

    records = []
    for actor in snapshot.dynamic_obstacles:
        box = actor.world_box
        if box is None:
            continue
        spans = _spans(box)
        if spans is None:
            continue
        x_span, y_span, z_span = spans
        records.append(
            Obstacle(
                object_id=actor.identity_key,
                name=actor.type_id,
                x_span_m=x_span,
                y_span_m=y_span,
                z_span_m=z_span,
                status="UNKNOWN_OBSTACLE",
                source_path=f"scene_snapshot:{snapshot.snapshot_id}",
                source_pointer=f"/dynamic_obstacles/{actor.identity_key}",
                ray_confirmed=False,
                bbox_rotation_deg=_obstacle_rotation(actor.world_rotation),
                note=(
                    "live snapshot geometry only; occupancy UNKNOWN and no ray "
                    "confirmation, so this is not a confirmed obstruction; "
                    f"bbox_rotation_deg order is {BBOX_ROTATION_ORDER}"
                ),
            )
        )
    for item in snapshot.static_obstacles:
        box = item.world_box
        if box is None:
            continue
        spans = _spans(box)
        if spans is None:
            continue
        x_span, y_span, z_span = spans
        records.append(
            Obstacle(
                object_id=f"static:{item.object_id}",
                name=item.name,
                x_span_m=x_span,
                y_span_m=y_span,
                z_span_m=z_span,
                status="UNKNOWN_OBSTACLE",
                source_path=f"scene_snapshot:{snapshot.snapshot_id}",
                source_pointer=f"/static_obstacles/{item.object_id}",
                ray_confirmed=False,
                bbox_rotation_deg=_obstacle_rotation(item.transform_rotation),
                note=(
                    "live snapshot geometry only; occupancy UNKNOWN and no ray "
                    "confirmation, so this is not a confirmed obstruction; "
                    f"bbox_rotation_deg order is {BBOX_ROTATION_ORDER}"
                ),
            )
        )
    records.sort(key=lambda item: item.object_id)
    return tuple(records)


def to_planning_payload(snapshot: SceneSnapshot) -> dict:
    """A source-preserving hand-off for downstream planning modules.

    The payload carries the coordinate frame, capture time, world frame and
    provenance so mixed old/new inputs cannot silently lose their origin.
    """

    ego = snapshot.ego_state
    start_pose = None
    start_pose_error = None
    try:
        start_pose = to_vehicle_start_pose(snapshot).to_metadata()
    except SnapshotIncompleteError as exc:
        start_pose_error = str(exc)
    return {
        "snapshot_id": snapshot.snapshot_id,
        "timestamp_utc": snapshot.timestamp_utc,
        "coordinate_frame": snapshot.coordinate_frame,
        "units": dict(snapshot.units),
        "rotation_order": {
            "snapshot_rotation_deg": SNAPSHOT_ROTATION_ORDER,
            "obstacle_bbox_rotation_deg": BBOX_ROTATION_ORDER,
            "note": (
                "snapshot boxes store [pitch, yaw, roll]; the Obstacle adapter "
                "converts to the existing consumer's [yaw, pitch, roll]"
            ),
        },
        "world_identity": dict(snapshot.world_identity),
        "collection_status": snapshot.collection_status.to_metadata(),
        "ego": {
            "available": ego.available,
            "actor_id": ego.actor_id,
            "start_pose": start_pose,
            "start_pose_error": start_pose_error,
            "footprint_xy_m": _footprint_to_metadata(ego.ground_footprint),
            "dimensions_m": {
                "length": ego.length_m,
                "width": ego.width_m,
                "height": ego.height_m,
            },
            "waypoint": None if ego.waypoint is None else ego.waypoint.to_metadata(),
        },
        "obstacles_unknown": [
            item.to_metadata() for item in to_unknown_obstacles(snapshot)
        ],
        "occupancy_evidence": snapshot.occupancy_evidence.to_metadata(),
        "provenance": dict(snapshot.source_provenance),
        "limitations": [
            "obstacles are UNKNOWN, not confirmed; no occupancy decision was made",
            "footprints are bounding-box projections, not collision meshes",
            "CARLA lane waypoints are topology, not a verified drivable area",
        ],
    }
