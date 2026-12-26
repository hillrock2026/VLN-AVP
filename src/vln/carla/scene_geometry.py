"""Automatic scene-geometry reconstruction and parking-candidate discovery.

AB-03-01-02 consumes an AB-03-01-01 :class:`~vln.carla.scene_snapshot.SceneSnapshot`
and derives, without any map-specific or bay-specific input:

* world-space geometry objects with identity, footprint, dimensions and source;
* floor-level candidates, structural elements (wall/column/beam), ground and
  surface markings;
* spatial relations (distance, overlap, adjacency, vertical relation);
* open spatial regions ("no static geometry observed", never ``FREE``);
* parking-bay *geometric candidates* with boundary support, an approach
  corridor and explicit ``DISCOVERED`` / ``PARTIAL`` / ``UNKNOWN`` /
  ``REJECTED`` status.

The module is stdlib-only and never imports ``carla``. It reuses the existing
geometry primitives instead of duplicating them: ``Vec3``/``Rotation``/
``OrientedBox`` and ``world_box_from_local`` from
:mod:`vln.carla.north_corridor_inventory`, the vehicle ``Footprint`` and
polygon/segment helpers from :mod:`vln.carla.parking_geometry`, the production
vehicle footprint from :mod:`vln.carla.parking_verdict`, and the existing
``Obstacle``/``SceneObject`` planning interfaces.

Boundaries of this task: candidates are geometric evidence only. They are not
occupancy decisions, not verified parking targets, and they do not enter any
Kernel execution path. No bay03/bay11 coordinate, configured spawn pose or
hand-written obstacle is used as input.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_corridor_inventory import OrientedBox, Rotation, Vec3
from vln.carla.parking_geometry import (
    Footprint,
    point_in_polygon,
    point_to_segment_distance,
    segment_to_segment_distance,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.scene_snapshot import (
    BBOX_ROTATION_ORDER,
    SNAPSHOT_ROTATION_ORDER,
    EgoState,
    SceneSnapshot,
    ground_footprint_polygon,
)
from vln.parking.completion import FinalParkingTolerances

__all__ = [
    "SCENE_GEOMETRY_SCHEMA_VERSION",
    "DISCOVERY_CONFIG_VERSION",
    "CLASS_GROUND_SURFACE",
    "CLASS_GROUND_PATCH",
    "CLASS_SURFACE_MARKING",
    "CLASS_LOW_FIXTURE",
    "CLASS_WALL",
    "CLASS_COLUMN",
    "CLASS_STRUCTURE",
    "CLASS_LOW_OBSTACLE",
    "CLASS_SMALL_ATTACHMENT",
    "CLASS_OVERHEAD",
    "CLASS_OTHER_LEVEL",
    "CLASS_UNKNOWN",
    "GEOMETRY_COMPLETE",
    "GEOMETRY_PARTIAL",
    "GEOMETRY_UNKNOWN",
    "MODEL_COMPLETE",
    "MODEL_PARTIAL",
    "MODEL_INCOMPLETE",
    "CANDIDATE_DISCOVERED",
    "CANDIDATE_PARTIAL",
    "CANDIDATE_UNKNOWN",
    "CANDIDATE_REJECTED",
    "REGION_OPEN",
    "REGION_STATIC",
    "REGION_UNKNOWN",
    "EGO_LEVEL_ASSOCIATED",
    "EGO_LEVEL_UNKNOWN",
    "DiscoveryConfig",
    "LevelClassification",
    "GeometryObject",
    "SpatialRelation",
    "FloorLevelCandidate",
    "SpatialRegion",
    "SideSupport",
    "ApproachRegion",
    "ParkingCandidate",
    "CandidateOrientation",
    "CandidateSupportValidation",
    "normalize_candidate_orientation",
    "validate_candidate_supports",
    "SceneGeometryModel",
    "reconstruct_scene_geometry",
    "scene_geometry_from_metadata",
    "load_scene_geometry",
    "to_scene_objects",
    "to_unknown_obstacles",
    "to_scene_bounds",
    "to_planning_payload",
]

SCENE_GEOMETRY_SCHEMA_VERSION = "1"
DISCOVERY_CONFIG_VERSION = "2"

CLASS_GROUND_SURFACE = "GROUND_SURFACE"
CLASS_GROUND_PATCH = "GROUND_PATCH"
CLASS_SURFACE_MARKING = "SURFACE_MARKING_CANDIDATE"
CLASS_LOW_FIXTURE = "LOW_FIXTURE_CANDIDATE"
CLASS_WALL = "WALL_CANDIDATE"
CLASS_COLUMN = "COLUMN_CANDIDATE"
CLASS_STRUCTURE = "STRUCTURE_CANDIDATE"
CLASS_LOW_OBSTACLE = "LOW_OBSTACLE_CANDIDATE"
CLASS_SMALL_ATTACHMENT = "SMALL_ATTACHMENT"
CLASS_OVERHEAD = "OVERHEAD_STRUCTURE_CANDIDATE"
CLASS_OTHER_LEVEL = "OTHER_LEVEL_GEOMETRY"
CLASS_UNKNOWN = "UNKNOWN"

GROUND_CLASSES = frozenset({CLASS_GROUND_SURFACE, CLASS_GROUND_PATCH})
BOUNDARY_SUPPORT_CLASSES = frozenset(
    {
        CLASS_WALL,
        CLASS_COLUMN,
        CLASS_STRUCTURE,
        CLASS_LOW_OBSTACLE,
        CLASS_LOW_FIXTURE,
        CLASS_SURFACE_MARKING,
    }
)
BLOCKING_CLASSES = frozenset(
    {CLASS_WALL, CLASS_COLUMN, CLASS_STRUCTURE, CLASS_LOW_OBSTACLE}
)

GEOMETRY_COMPLETE = "COMPLETE"
GEOMETRY_PARTIAL = "PARTIAL"
GEOMETRY_UNKNOWN = "UNKNOWN"
_GEOMETRY_STATUSES = frozenset(
    {GEOMETRY_COMPLETE, GEOMETRY_PARTIAL, GEOMETRY_UNKNOWN}
)

MODEL_COMPLETE = "COMPLETE"
MODEL_PARTIAL = "PARTIAL"
MODEL_INCOMPLETE = "INCOMPLETE"
_MODEL_STATUSES = frozenset({MODEL_COMPLETE, MODEL_PARTIAL, MODEL_INCOMPLETE})

CANDIDATE_DISCOVERED = "DISCOVERED"
CANDIDATE_PARTIAL = "PARTIAL"
CANDIDATE_UNKNOWN = "UNKNOWN"
CANDIDATE_REJECTED = "REJECTED"
_CANDIDATE_STATUSES = frozenset(
    {CANDIDATE_DISCOVERED, CANDIDATE_PARTIAL, CANDIDATE_UNKNOWN, CANDIDATE_REJECTED}
)
_FORBIDDEN_CANDIDATE_STATUSES = frozenset({"FREE", "VACANT", "EMPTY", "OCCUPIED"})

REGION_OPEN = "NO_STATIC_GEOMETRY_OBSERVED"
REGION_STATIC = "STATIC_GEOMETRY_OBSERVED"
REGION_UNKNOWN = "UNKNOWN"
_REGION_STATUSES = frozenset({REGION_OPEN, REGION_STATIC, REGION_UNKNOWN})

EGO_LEVEL_ASSOCIATED = "ASSOCIATED"
EGO_LEVEL_UNKNOWN = "UNKNOWN"

FLOOR_DOMINANT = "DOMINANT"
FLOOR_SECONDARY = "SECONDARY"
_FLOOR_STATUSES = frozenset({FLOOR_DOMINANT, FLOOR_SECONDARY})

APPROACH_CLEAR = "CLEAR_OF_STATIC_GEOMETRY"
APPROACH_LIMITED = "LIMITED"
APPROACH_UNKNOWN = "UNKNOWN"
_APPROACH_STATUSES = frozenset({APPROACH_CLEAR, APPROACH_LIMITED, APPROACH_UNKNOWN})

_EPS = 1e-9
#: Reuses the final-parking obstacle guard; no new safety margin is invented.
PHYSICAL_CLEARANCE_M = float(FinalParkingTolerances().obstacle_clearance_m)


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


def _round6(value: float) -> float:
    return round(float(value), 6)


# --------------------------------------------------------------------------- #
# 2D geometry helpers (reuse parking_geometry primitives)
# --------------------------------------------------------------------------- #


def _polygon_area(polygon: Sequence[Sequence[float]]) -> float:
    if len(polygon) < 3:
        return 0.0
    area = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        area += x0 * y1 - x1 * y0
    return abs(area) / 2.0


def _polygon_aabb(
    polygon: Sequence[Sequence[float]],
) -> tuple[float, float, float, float]:
    xs = [point[0] for point in polygon]
    ys = [point[1] for point in polygon]
    return (min(xs), max(xs), min(ys), max(ys))


def _point_polygon_distance(
    x: float, y: float, polygon: Sequence[Sequence[float]]
) -> float:
    """Distance from a point to a polygon, line or point (degenerate hulls)."""

    if not polygon:
        return float("inf")
    if len(polygon) < 3:
        if len(polygon) == 1:
            return math.hypot(x - polygon[0][0], y - polygon[0][1])
        return point_to_segment_distance(
            x,
            y,
            polygon[0][0],
            polygon[0][1],
            polygon[1][0],
            polygon[1][1],
        )
    if point_in_polygon(x, y, polygon):
        return 0.0
    return min(
        point_to_segment_distance(
            x,
            y,
            polygon[index][0],
            polygon[index][1],
            polygon[(index + 1) % len(polygon)][0],
            polygon[(index + 1) % len(polygon)][1],
        )
        for index in range(len(polygon))
    )


def _polygon_edges(
    polygon: Sequence[Sequence[float]],
) -> tuple[tuple[tuple[float, float], tuple[float, float]], ...]:
    """Edges of a polygon, or one segment/two identical points for a degenerate hull."""

    if len(polygon) == 1:
        point = (float(polygon[0][0]), float(polygon[0][1]))
        return ((point, point),)
    if len(polygon) == 2:
        return (
            (
                (float(polygon[0][0]), float(polygon[0][1])),
                (float(polygon[1][0]), float(polygon[1][1])),
            ),
        )
    return tuple(
        (
            (float(polygon[index][0]), float(polygon[index][1])),
            (float(polygon[(index + 1) % len(polygon)][0]), float(polygon[(index + 1) % len(polygon)][1])),
        )
        for index in range(len(polygon))
    )


def _polygons_intersect(
    first: Sequence[Sequence[float]], second: Sequence[Sequence[float]]
) -> bool:
    for (ax, ay), (bx, by) in _polygon_edges(first):
        for (cx, cy), (dx, dy) in _polygon_edges(second):
            if segment_to_segment_distance(ax, ay, bx, by, cx, cy, dx, dy) <= _EPS:
                return True
    if len(first) >= 3 and any(
        point_in_polygon(point[0], point[1], first) for point in second
    ):
        return True
    if len(second) >= 3 and any(
        point_in_polygon(point[0], point[1], second) for point in first
    ):
        return True
    return False


def _polygon_distance(
    first: Sequence[Sequence[float]], second: Sequence[Sequence[float]]
) -> float:
    if not first or not second:
        return float("inf")
    if _polygons_intersect(first, second):
        return 0.0
    best = float("inf")
    for (ax, ay), (bx, by) in _polygon_edges(first):
        for (cx, cy), (dx, dy) in _polygon_edges(second):
            best = min(best, segment_to_segment_distance(ax, ay, bx, by, cx, cy, dx, dy))
    return best


def _rect_polygon(
    center_x: float, center_y: float, length: float, width: float, heading_deg: float
) -> tuple[tuple[float, float], ...]:
    heading = math.radians(heading_deg)
    cos_h, sin_h = math.cos(heading), math.sin(heading)
    half_l, half_w = length / 2.0, width / 2.0
    local = (
        (half_l, -half_w),
        (half_l, half_w),
        (-half_l, half_w),
        (-half_l, -half_w),
    )
    return tuple(
        (
            _round6(center_x + lx * cos_h - ly * sin_h),
            _round6(center_y + lx * sin_h + ly * cos_h),
        )
        for lx, ly in local
    )


def _side_segments(
    polygon: Sequence[Sequence[float]],
) -> tuple[tuple[str, tuple[float, float], tuple[float, float]], ...]:
    """Rectangle sides in local (front, right, back, left) order."""

    names = ("front", "right", "back", "left")
    return tuple(
        (names[index], polygon[index], polygon[(index + 1) % len(polygon)])
        for index in range(4)
    )


def _side_center_and_normal(
    polygon: Sequence[Sequence[float]], side_index: int
) -> tuple[tuple[float, float], tuple[float, float], float]:
    start = polygon[side_index]
    end = polygon[(side_index + 1) % len(polygon)]
    center = ((start[0] + end[0]) / 2.0, (start[1] + end[1]) / 2.0)
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.hypot(dx, dy)
    if length <= _EPS:
        return center, (0.0, 0.0), 0.0
    # outward normal for a CCW polygon: rotate the edge clockwise
    return center, (dy / length, -dx / length), length


def _wrap_deg(angle: float) -> float:
    value = angle % 360.0
    return value - 360.0 if value > 180.0 else value


# --------------------------------------------------------------------------- #
# Spatial index
# --------------------------------------------------------------------------- #


class _GridIndex:
    def __init__(self, cell_size: float = 2.0) -> None:
        self.cell_size = float(cell_size)
        self._cells: dict[tuple[int, int], list[int]] = {}
        self._aabbs: list[tuple[float, float, float, float]] = []

    def add(self, key: int, aabb: tuple[float, float, float, float]) -> None:
        self._aabbs.append(aabb)
        x0, x1, y0, y1 = aabb
        for ix in range(int(math.floor(x0 / self.cell_size)), int(math.floor(x1 / self.cell_size)) + 1):
            for iy in range(int(math.floor(y0 / self.cell_size)), int(math.floor(y1 / self.cell_size)) + 1):
                self._cells.setdefault((ix, iy), []).append(key)

    def query(self, aabb: tuple[float, float, float, float]) -> set[int]:
        x0, x1, y0, y1 = aabb
        found: set[int] = set()
        for ix in range(int(math.floor(x0 / self.cell_size)), int(math.floor(x1 / self.cell_size)) + 1):
            for iy in range(int(math.floor(y0 / self.cell_size)), int(math.floor(y1 / self.cell_size)) + 1):
                found.update(self._cells.get((ix, iy), ()))
        return found


# --------------------------------------------------------------------------- #
# Configuration
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class DiscoveryConfig:
    """Generic thresholds; no map or bay coordinate appears here.

    Sources: the vehicle footprint is the production ``PARKING_FOOTPRINT``;
    the stall envelope and clearance ranges are generic parking-geometry
    envelopes, not measurements of bay03/bay11. Every threshold is recorded in
    the model metadata so a reviewer can see exactly what produced a candidate.
    """

    grid_resolution_m: float = 0.5
    max_grid_cells: int = 400_000
    support_margin_m: float = 0.8
    #: A soft boundary (paint / low fixture) only supports a side when its
    #: measured segment is parallel to that side. This is the same 6 deg angle
    #: tolerance used by the measured Entry-face and slot-detection rules.
    support_angle_tolerance_deg: float = 6.0
    body_clearance_m: float = PHYSICAL_CLEARANCE_M
    approach_min_depth_m: float = 3.0
    approach_max_depth_m: float = 8.0
    approach_width_inset_m: float = 0.1
    bay_length_range_m: tuple[float, float] = (4.8, 6.6)
    bay_width_range_m: tuple[float, float] = (2.2, 3.2)
    min_blocking_footprint_m2: float = 0.02
    ground_max_thickness_m: float = 0.35
    ground_min_area_m2: float = 1.0
    level_cluster_tolerance_m: float = 0.35
    min_floor_support_objects: int = 5
    min_floor_area_m2: float = 10.0
    max_floor_levels: int = 3
    body_height_m: float = 2.0
    relation_radius_m: float = 3.0
    relation_neighbors: int = 3
    region_min_area_m2: float = 4.0
    max_regions_per_level: int = 50
    max_center_samples: int = 6000
    center_step_cells: int = 2
    max_candidates: int = 200
    max_rejected_candidates: int = 50

    def __post_init__(self) -> None:
        for name in (
            "grid_resolution_m",
            "support_margin_m",
            "support_angle_tolerance_deg",
            "body_clearance_m",
            "approach_min_depth_m",
            "approach_max_depth_m",
            "ground_max_thickness_m",
            "ground_min_area_m2",
            "level_cluster_tolerance_m",
            "min_floor_area_m2",
            "body_height_m",
            "relation_radius_m",
            "region_min_area_m2",
        ):
            if _finite(getattr(self, name), name) <= 0.0:
                raise ValueError(f"{name} must be positive")
        if not (0.0 < self.support_angle_tolerance_deg < 90.0):
            raise ValueError("support_angle_tolerance_deg must be within (0, 90)")
        if self.bay_length_range_m[0] >= self.bay_length_range_m[1]:
            raise ValueError("bay_length_range_m must be ordered")
        if self.bay_width_range_m[0] >= self.bay_width_range_m[1]:
            raise ValueError("bay_width_range_m must be ordered")
        if self.max_grid_cells < 100:
            raise ValueError("max_grid_cells is too small")
        if self.center_step_cells < 1:
            raise ValueError("center_step_cells must be positive")

    def to_metadata(self) -> dict:
        return {
            "config_version": DISCOVERY_CONFIG_VERSION,
            "grid_resolution_m": self.grid_resolution_m,
            "max_grid_cells": self.max_grid_cells,
            "support_margin_m": self.support_margin_m,
            "support_angle_tolerance_deg": self.support_angle_tolerance_deg,
            "body_clearance_m": self.body_clearance_m,
            "approach_min_depth_m": self.approach_min_depth_m,
            "approach_max_depth_m": self.approach_max_depth_m,
            "bay_length_range_m": [round(v, 6) for v in self.bay_length_range_m],
            "bay_width_range_m": [round(v, 6) for v in self.bay_width_range_m],
            "min_blocking_footprint_m2": self.min_blocking_footprint_m2,
            "ground_max_thickness_m": self.ground_max_thickness_m,
            "ground_min_area_m2": self.ground_min_area_m2,
            "level_cluster_tolerance_m": self.level_cluster_tolerance_m,
            "min_floor_support_objects": self.min_floor_support_objects,
            "min_floor_area_m2": self.min_floor_area_m2,
            "max_floor_levels": self.max_floor_levels,
            "body_height_m": self.body_height_m,
            "relation_radius_m": self.relation_radius_m,
            "relation_neighbors": self.relation_neighbors,
            "region_min_area_m2": self.region_min_area_m2,
            "max_regions_per_level": self.max_regions_per_level,
            "max_center_samples": self.max_center_samples,
            "center_step_cells": self.center_step_cells,
            "max_candidates": self.max_candidates,
            "vehicle_footprint": PARKING_FOOTPRINT.to_metadata(),
            "threshold_sources": {
                "vehicle_footprint": "src/vln/carla/parking_verdict.py PARKING_FOOTPRINT",
                "body_clearance_m": (
                    "vln.parking.completion.FinalParkingTolerances().obstacle_clearance_m"
                ),
                "bay_dimensions": (
                    "generic parking-stall envelope (4.8-6.6 m by 2.2-3.2 m); "
                    "not a bay03/bay11 measurement"
                ),
                "grid_and_margins": "AB-03-01-02 generic geometric thresholds",
            },
        }


# --------------------------------------------------------------------------- #
# Model records
# --------------------------------------------------------------------------- #


def _vec3_to_metadata(value: Optional[Vec3]) -> Optional[list]:
    return None if value is None else value.as_list()


def _vec3_from_metadata(value: Optional[Sequence]) -> Optional[Vec3]:
    if value is None:
        return None
    if len(value) != 3:
        raise ValueError("vector needs three components")
    return Vec3(float(value[0]), float(value[1]), float(value[2]))


def _rotation_to_metadata(value: Optional[Rotation]) -> Optional[list]:
    return None if value is None else value.as_list()


def _rotation_from_metadata(value: Optional[Sequence]) -> Optional[Rotation]:
    if value is None:
        return None
    if len(value) != 3:
        raise ValueError("rotation needs three components")
    return Rotation(
        pitch_deg=float(value[0]), yaw_deg=float(value[1]), roll_deg=float(value[2])
    )


def _box_to_metadata(box: Optional[OrientedBox]) -> Optional[dict]:
    if box is None:
        return None
    return {
        "center_m": box.center.as_list(),
        "half_extent_m": box.half_extent.as_list(),
        "rotation_deg": box.rotation.as_list(),
        "x_span_m": [_round6(v) for v in box.x_span],
        "y_span_m": [_round6(v) for v in box.y_span],
        "z_span_m": [_round6(v) for v in box.z_span],
    }


def _box_from_metadata(value: Optional[Mapping]) -> Optional[OrientedBox]:
    if value is None:
        return None
    return OrientedBox(
        center=_vec3_from_metadata(value["center_m"]),
        half_extent=_vec3_from_metadata(value["half_extent_m"]),
        rotation=_rotation_from_metadata(value.get("rotation_deg")) or Rotation(),
    )


def _polygon_to_metadata(
    polygon: Sequence[Sequence[float]],
) -> list[list[float]]:
    return [[_round6(point[0]), _round6(point[1])] for point in polygon]


def _polygon_from_metadata(
    value: Optional[Sequence[Sequence[float]]],
) -> tuple[tuple[float, float], ...]:
    if not value:
        return ()
    return tuple((float(point[0]), float(point[1])) for point in value)


@dataclass(frozen=True)
class LevelClassification:
    """One object's role at one detected floor level."""

    level_id: str
    level_z_m: float
    geometry_class: str
    vertical_relation: str
    blocks_vehicle_body: Optional[bool]
    boundary_support: bool
    evidence: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.level_id, "level_id")
        _finite(self.level_z_m, "level_z_m")
        _nonblank(self.geometry_class, "geometry_class")
        _nonblank(self.vertical_relation, "vertical_relation")
        if self.blocks_vehicle_body is not None and type(self.blocks_vehicle_body) is not bool:
            raise ValueError("blocks_vehicle_body must be bool or None")
        if type(self.boundary_support) is not bool:
            raise ValueError("boundary_support must be a bool")

    def to_metadata(self) -> dict:
        return {
            "level_id": self.level_id,
            "level_z_m": _round6(self.level_z_m),
            "geometry_class": self.geometry_class,
            "vertical_relation": self.vertical_relation,
            "blocks_vehicle_body": self.blocks_vehicle_body,
            "boundary_support": self.boundary_support,
            "evidence": list(self.evidence),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "LevelClassification":
        return cls(
            level_id=str(value["level_id"]),
            level_z_m=float(value["level_z_m"]),
            geometry_class=str(value["geometry_class"]),
            vertical_relation=str(value["vertical_relation"]),
            blocks_vehicle_body=value.get("blocks_vehicle_body"),
            boundary_support=bool(value.get("boundary_support", False)),
            evidence=tuple(str(item) for item in value.get("evidence", ())),
        )


@dataclass(frozen=True)
class GeometryObject:
    """One reconstructed world-space object, tied to its snapshot source."""

    geometry_id: str
    source_snapshot_id: str
    source_kind: str
    source_object_id: str
    source_identity_status: str
    source_api: str
    name: str
    kind: str
    status: str
    world_location: Optional[Vec3]
    world_rotation: Optional[Rotation]
    world_box: Optional[OrientedBox]
    footprint_xy_m: tuple[tuple[float, float], ...]
    footprint_area_m2: Optional[float]
    dimensions_m: Optional[tuple[float, float, float]]
    z_span_m: Optional[tuple[float, float]]
    level_classifications: tuple[LevelClassification, ...] = ()
    errors: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.geometry_id, "geometry_id")
        _nonblank(self.source_snapshot_id, "source_snapshot_id")
        _nonblank(self.source_kind, "source_kind")
        _nonblank(self.source_object_id, "source_object_id")
        _nonblank(self.source_api, "source_api")
        if self.status not in _GEOMETRY_STATUSES:
            raise ValueError(f"unknown geometry status {self.status!r}")

    @property
    def has_geometry(self) -> bool:
        # A thin vertical wall/plane projects to a 2-point line; it is still
        # valid geometry and must not be dropped as "no footprint".
        return self.world_box is not None and len(self.footprint_xy_m) >= 2

    def classification_for_level(self, level_id: str) -> Optional[LevelClassification]:
        for item in self.level_classifications:
            if item.level_id == level_id:
                return item
        return None

    def to_metadata(self) -> dict:
        return {
            "geometry_id": self.geometry_id,
            "source_snapshot_id": self.source_snapshot_id,
            "source_kind": self.source_kind,
            "source_object_id": self.source_object_id,
            "source_identity_status": self.source_identity_status,
            "source_api": self.source_api,
            "name": self.name,
            "kind": self.kind,
            "status": self.status,
            "world_location_m": _vec3_to_metadata(self.world_location),
            "world_rotation_deg": _rotation_to_metadata(self.world_rotation),
            "world_bounding_box": _box_to_metadata(self.world_box),
            "footprint_xy_m": _polygon_to_metadata(self.footprint_xy_m),
            "footprint_area_m2": (
                None if self.footprint_area_m2 is None else _round6(self.footprint_area_m2)
            ),
            "dimensions_m": (
                None
                if self.dimensions_m is None
                else [_round6(value) for value in self.dimensions_m]
            ),
            "z_span_m": (
                None if self.z_span_m is None else [_round6(v) for v in self.z_span_m]
            ),
            "level_classifications": [
                item.to_metadata() for item in self.level_classifications
            ],
            "errors": list(self.errors),
            "geometry_note": (
                "world-space oriented bounding-box envelope and its XY convex-hull "
                "footprint; not a collision mesh"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "GeometryObject":
        dimensions = value.get("dimensions_m")
        z_span = value.get("z_span_m")
        return cls(
            geometry_id=str(value["geometry_id"]),
            source_snapshot_id=str(value["source_snapshot_id"]),
            source_kind=str(value["source_kind"]),
            source_object_id=str(value["source_object_id"]),
            source_identity_status=str(value.get("source_identity_status", "UNKNOWN")),
            source_api=str(value["source_api"]),
            name=str(value.get("name", "")),
            kind=str(value.get("kind", "")),
            status=str(value.get("status", GEOMETRY_UNKNOWN)),
            world_location=_vec3_from_metadata(value.get("world_location_m")),
            world_rotation=_rotation_from_metadata(value.get("world_rotation_deg")),
            world_box=_box_from_metadata(value.get("world_bounding_box")),
            footprint_xy_m=_polygon_from_metadata(value.get("footprint_xy_m")),
            footprint_area_m2=(
                None if value.get("footprint_area_m2") is None else float(value["footprint_area_m2"])
            ),
            dimensions_m=(
                None
                if dimensions is None
                else (float(dimensions[0]), float(dimensions[1]), float(dimensions[2]))
            ),
            z_span_m=(
                None if z_span is None else (float(z_span[0]), float(z_span[1]))
            ),
            level_classifications=tuple(
                LevelClassification.from_metadata(item)
                for item in value.get("level_classifications", ())
            ),
            errors=tuple(str(item) for item in value.get("errors", ())),
        )


@dataclass(frozen=True)
class SpatialRelation:
    relation_id: str
    subject_id: str
    object_id: str
    relation: str
    distance_m: float
    vertical_relation: str
    bearing_deg: float
    distance_model: str = "convex_hull_edge_distance"

    def __post_init__(self) -> None:
        _nonblank(self.relation_id, "relation_id")
        _nonblank(self.subject_id, "subject_id")
        _nonblank(self.object_id, "object_id")
        if self.relation not in ("OVERLAPS", "ADJACENT", "NEAR", "SEPARATE"):
            raise ValueError(f"unknown spatial relation {self.relation!r}")
        _finite(self.distance_m, "distance_m")
        if self.distance_m < 0.0:
            raise ValueError("distance_m must be non-negative")

    def to_metadata(self) -> dict:
        return {
            "relation_id": self.relation_id,
            "subject_id": self.subject_id,
            "object_id": self.object_id,
            "relation": self.relation,
            "distance_m": _round6(self.distance_m),
            "vertical_relation": self.vertical_relation,
            "bearing_deg": _round6(self.bearing_deg),
            "distance_model": self.distance_model,
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "SpatialRelation":
        return cls(
            relation_id=str(value["relation_id"]),
            subject_id=str(value["subject_id"]),
            object_id=str(value["object_id"]),
            relation=str(value["relation"]),
            distance_m=float(value["distance_m"]),
            vertical_relation=str(value["vertical_relation"]),
            bearing_deg=float(value["bearing_deg"]),
            distance_model=str(value.get("distance_model", "convex_hull_edge_distance")),
        )


@dataclass(frozen=True)
class FloorLevelCandidate:
    level_id: str
    z_m: float
    support_object_count: int
    support_area_m2: float
    bounds_m: tuple[float, float, float, float]
    level_status: str
    evidence: tuple[str, ...]
    limitations: tuple[str, ...]

    def __post_init__(self) -> None:
        _nonblank(self.level_id, "level_id")
        _finite(self.z_m, "z_m")
        if self.support_object_count < 0:
            raise ValueError("support_object_count must be non-negative")
        if self.level_status not in _FLOOR_STATUSES:
            raise ValueError(f"unknown floor status {self.level_status!r}")

    def to_metadata(self) -> dict:
        return {
            "level_id": self.level_id,
            "z_m": _round6(self.z_m),
            "support_object_count": self.support_object_count,
            "support_area_m2": _round6(self.support_area_m2),
            "bounds_m": [_round6(v) for v in self.bounds_m],
            "level_status": self.level_status,
            "evidence": list(self.evidence),
            "limitations": list(self.limitations),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "FloorLevelCandidate":
        bounds = value["bounds_m"]
        return cls(
            level_id=str(value["level_id"]),
            z_m=float(value["z_m"]),
            support_object_count=int(value["support_object_count"]),
            support_area_m2=float(value["support_area_m2"]),
            bounds_m=tuple(float(item) for item in bounds),
            level_status=str(value["level_status"]),
            evidence=tuple(str(item) for item in value.get("evidence", ())),
            limitations=tuple(str(item) for item in value.get("limitations", ())),
        )


@dataclass(frozen=True)
class SpatialRegion:
    region_id: str
    level_id: str
    level_z_m: float
    status: str
    bounds_m: tuple[float, float, float, float]
    area_m2: float
    cell_count: int
    cell_size_m: float
    nearest_boundary_ids: tuple[str, ...]
    evidence: tuple[str, ...]
    limitations: tuple[str, ...]

    def __post_init__(self) -> None:
        _nonblank(self.region_id, "region_id")
        if self.status not in _REGION_STATUSES:
            raise ValueError(f"unknown region status {self.status!r}")
        if self.area_m2 < 0.0:
            raise ValueError("area_m2 must be non-negative")

    def to_metadata(self) -> dict:
        return {
            "region_id": self.region_id,
            "level_id": self.level_id,
            "level_z_m": _round6(self.level_z_m),
            "status": self.status,
            "bounds_m": [_round6(v) for v in self.bounds_m],
            "area_m2": _round6(self.area_m2),
            "cell_count": self.cell_count,
            "cell_size_m": _round6(self.cell_size_m),
            "nearest_boundary_ids": list(self.nearest_boundary_ids),
            "evidence": list(self.evidence),
            "limitations": list(self.limitations),
            "status_note": (
                "NO_STATIC_GEOMETRY_OBSERVED means no static box occupied the cell; "
                "it is not FREE, VACANT or verified drivable space"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "SpatialRegion":
        bounds = value["bounds_m"]
        return cls(
            region_id=str(value["region_id"]),
            level_id=str(value["level_id"]),
            level_z_m=float(value["level_z_m"]),
            status=str(value["status"]),
            bounds_m=tuple(float(item) for item in bounds),
            area_m2=float(value["area_m2"]),
            cell_count=int(value["cell_count"]),
            cell_size_m=float(value["cell_size_m"]),
            nearest_boundary_ids=tuple(
                str(item) for item in value.get("nearest_boundary_ids", ())
            ),
            evidence=tuple(str(item) for item in value.get("evidence", ())),
            limitations=tuple(str(item) for item in value.get("limitations", ())),
        )


@dataclass(frozen=True)
class SideSupport:
    side: str
    support_kind: str
    distance_m: float
    object_ids: tuple[str, ...]
    note: str = ""
    #: Projected length of the validated support on the side line.
    projection_overlap_m: float = 0.0
    #: VALID / REJECTED / OPEN. Empty means an older record that predates
    #: class-aware validation; callers must revalidate before grounding a mouth.
    validation: str = ""
    #: Objects that were considered for this side and rejected by the
    #: class-aware orientation / overlap / spacing rules.
    rejected_object_ids: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.side, "side")
        _nonblank(self.support_kind, "support_kind")
        _finite(self.distance_m, "distance_m")
        if self.distance_m < 0.0:
            raise ValueError("distance_m must be non-negative")
        overlap = _finite(self.projection_overlap_m, "projection_overlap_m")
        if overlap < 0.0:
            raise ValueError("projection_overlap_m must be non-negative")
        if self.validation not in ("", "VALID", "REJECTED", "OPEN"):
            raise ValueError(f"unknown support validation {self.validation!r}")
        if self.validation in ("REJECTED", "OPEN") and self.object_ids:
            raise ValueError("a non-valid support cannot carry effective object ids")

    def to_metadata(self) -> dict:
        return {
            "side": self.side,
            "support_kind": self.support_kind,
            "distance_m": _round6(self.distance_m),
            "object_ids": list(self.object_ids),
            "note": self.note,
            "projection_overlap_m": _round6(self.projection_overlap_m),
            "validation": self.validation,
            "rejected_object_ids": list(self.rejected_object_ids),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "SideSupport":
        return cls(
            side=str(value["side"]),
            support_kind=str(value["support_kind"]),
            distance_m=float(value["distance_m"]),
            object_ids=tuple(str(item) for item in value.get("object_ids", ())),
            note=str(value.get("note", "")),
            projection_overlap_m=float(value.get("projection_overlap_m", 0.0)),
            validation=str(value.get("validation", "")),
            rejected_object_ids=tuple(
                str(item) for item in value.get("rejected_object_ids", ())
            ),
        )


@dataclass(frozen=True)
class ApproachRegion:
    side: str
    status: str
    polygon_xy_m: tuple[tuple[float, float], ...]
    depth_m: float
    width_m: float
    clear_depth_m: float
    evidence: tuple[str, ...]
    limitations: tuple[str, ...]

    def __post_init__(self) -> None:
        _nonblank(self.side, "side")
        if self.status not in _APPROACH_STATUSES:
            raise ValueError(f"unknown approach status {self.status!r}")
        for name in ("depth_m", "width_m", "clear_depth_m"):
            if _finite(getattr(self, name), name) < 0.0:
                raise ValueError(f"{name} must be non-negative")

    def to_metadata(self) -> dict:
        return {
            "side": self.side,
            "status": self.status,
            "polygon_xy_m": _polygon_to_metadata(self.polygon_xy_m),
            "depth_m": _round6(self.depth_m),
            "width_m": _round6(self.width_m),
            "clear_depth_m": _round6(self.clear_depth_m),
            "evidence": list(self.evidence),
            "limitations": list(self.limitations),
            "status_note": (
                "CLEAR_OF_STATIC_GEOMETRY means no static box was observed in the "
                "sampled corridor; it is not FREE or verified drivable"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "ApproachRegion":
        return cls(
            side=str(value["side"]),
            status=str(value["status"]),
            polygon_xy_m=_polygon_from_metadata(value.get("polygon_xy_m")),
            depth_m=float(value["depth_m"]),
            width_m=float(value["width_m"]),
            clear_depth_m=float(value["clear_depth_m"]),
            evidence=tuple(str(item) for item in value.get("evidence", ())),
            limitations=tuple(str(item) for item in value.get("limitations", ())),
        )


@dataclass(frozen=True)
class ParkingCandidate:
    candidate_id: str
    level_id: str
    level_z_m: float
    status: str
    center_world_m: tuple[float, float, float]
    heading_deg: float
    length_m: float
    width_m: float
    polygon_xy_m: tuple[tuple[float, float], ...]
    supported_sides: tuple[SideSupport, ...]
    supported_side_count: int
    physical_support_count: int
    open_side: Optional[str]
    approach: Optional[ApproachRegion]
    approach_depth_m: float
    boundary_object_ids: tuple[str, ...]
    source_snapshot_id: str
    score: float
    evidence: tuple[str, ...]
    uncertainty: tuple[str, ...]
    rejection_reasons: tuple[str, ...]
    not_occupancy_note: str = (
        "geometric candidate only; not FREE, VACANT, a verified parking target, "
        "or an executable maneuver"
    )

    def __post_init__(self) -> None:
        _nonblank(self.candidate_id, "candidate_id")
        if self.status in _FORBIDDEN_CANDIDATE_STATUSES:
            raise ValueError(
                "a candidate must not claim FREE/VACANT/OCCUPIED status"
            )
        if self.status not in _CANDIDATE_STATUSES:
            raise ValueError(f"unknown candidate status {self.status!r}")
        _nonblank(self.level_id, "level_id")
        _nonblank(self.source_snapshot_id, "source_snapshot_id")
        for name in ("length_m", "width_m", "approach_depth_m"):
            if _finite(getattr(self, name), name) < 0.0:
                raise ValueError(f"{name} must be non-negative")
        if len(self.polygon_xy_m) not in (0, 4):
            raise ValueError("candidate polygon must be empty or a rectangle")

    def to_metadata(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "level_id": self.level_id,
            "level_z_m": _round6(self.level_z_m),
            "status": self.status,
            "center_world_m": [_round6(v) for v in self.center_world_m],
            "heading_deg": _round6(self.heading_deg),
            "length_m": _round6(self.length_m),
            "width_m": _round6(self.width_m),
            "polygon_xy_m": _polygon_to_metadata(self.polygon_xy_m),
            "supported_sides": [item.to_metadata() for item in self.supported_sides],
            "supported_side_count": self.supported_side_count,
            "physical_support_count": self.physical_support_count,
            "open_side": self.open_side,
            "approach": None if self.approach is None else self.approach.to_metadata(),
            "approach_depth_m": _round6(self.approach_depth_m),
            "boundary_object_ids": list(self.boundary_object_ids),
            "source_snapshot_id": self.source_snapshot_id,
            "score": _round6(self.score),
            "evidence": list(self.evidence),
            "uncertainty": list(self.uncertainty),
            "rejection_reasons": list(self.rejection_reasons),
            "not_occupancy_note": self.not_occupancy_note,
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "ParkingCandidate":
        center = value["center_world_m"]
        return cls(
            candidate_id=str(value["candidate_id"]),
            level_id=str(value["level_id"]),
            level_z_m=float(value["level_z_m"]),
            status=str(value["status"]),
            center_world_m=(float(center[0]), float(center[1]), float(center[2])),
            heading_deg=float(value["heading_deg"]),
            length_m=float(value["length_m"]),
            width_m=float(value["width_m"]),
            polygon_xy_m=_polygon_from_metadata(value.get("polygon_xy_m")),
            supported_sides=tuple(
                SideSupport.from_metadata(item)
                for item in value.get("supported_sides", ())
            ),
            supported_side_count=int(value.get("supported_side_count", 0)),
            physical_support_count=int(value.get("physical_support_count", 0)),
            open_side=value.get("open_side"),
            approach=(
                None
                if value.get("approach") is None
                else ApproachRegion.from_metadata(value["approach"])
            ),
            approach_depth_m=float(value.get("approach_depth_m", 0.0)),
            boundary_object_ids=tuple(
                str(item) for item in value.get("boundary_object_ids", ())
            ),
            source_snapshot_id=str(value["source_snapshot_id"]),
            score=float(value.get("score", 0.0)),
            evidence=tuple(str(item) for item in value.get("evidence", ())),
            uncertainty=tuple(str(item) for item in value.get("uncertainty", ())),
            rejection_reasons=tuple(
                str(item) for item in value.get("rejection_reasons", ())
            ),
            not_occupancy_note=str(value.get("not_occupancy_note", "")),
        )


@dataclass(frozen=True)
class CandidateOrientation:
    """A candidate re-expressed so its observed open side is the approach end.

    The discovered ``source_candidate`` is immutable evidence. ``candidate`` is
    the representation the live bay/Entry path may consume; it keeps the same
    ``candidate_id`` and only re-expresses heading, side names and polygon point
    order. A left/right open side is explicitly ``supported=False`` because the
    existing Entry planner only reasons along the bay axis.
    """

    source_candidate: ParkingCandidate
    candidate: ParkingCandidate
    applied: bool
    supported: bool
    reason: str
    heading_delta_deg: float = 0.0
    side_name_map: tuple[tuple[str, str], ...] = ()
    polygon_point_order: str = "unchanged"

    @property
    def source_candidate_id(self) -> str:
        return self.source_candidate.candidate_id

    def to_metadata(self) -> dict:
        return {
            "source_candidate_id": self.source_candidate.candidate_id,
            "normalized_candidate_id": self.candidate.candidate_id,
            "applied": self.applied,
            "supported": self.supported,
            "reason": self.reason,
            "heading_delta_deg": _round6(self.heading_delta_deg),
            "source_heading_deg": _round6(self.source_candidate.heading_deg),
            "normalized_heading_deg": _round6(self.candidate.heading_deg),
            "source_open_side": self.source_candidate.open_side,
            "normalized_open_side": self.candidate.open_side,
            "side_name_map": dict(self.side_name_map),
            "polygon_point_order": self.polygon_point_order,
            "note": (
                "the source candidate is preserved verbatim; this record is "
                "an explicit orientation view, not a new discovery"
            ),
        }


_ORIENTATION_180_SIDE_MAP = (
    ("front", "back"),
    ("right", "left"),
    ("back", "front"),
    ("left", "right"),
)


def _wrap_heading_deg(value: float) -> float:
    wrapped = value % 360.0
    return 0.0 if abs(wrapped - 360.0) <= _EPS else wrapped


def _rotate_polygon_180_order(
    polygon: Sequence[Sequence[float]],
) -> tuple[tuple[float, float], ...]:
    """Represent a 180 deg rectangle rotation without changing coordinates.

    A 4-point rectangle rotated by 180 deg around its centre is the same point
    set with a cyclic shift of two vertices. This keeps the winding valid and
    avoids unnecessary coordinate edits.
    """

    points = tuple((float(point[0]), float(point[1])) for point in polygon)
    if not points:
        return ()
    if len(points) == 4:
        return (points[2], points[3], points[0], points[1])
    center_x = sum(point[0] for point in points) / len(points)
    center_y = sum(point[1] for point in points) / len(points)
    return tuple(
        (_round6(2.0 * center_x - point[0]), _round6(2.0 * center_y - point[1]))
        for point in points
    )


def normalize_candidate_orientation(
    candidate: ParkingCandidate,
) -> CandidateOrientation:
    """Align the observed open side with the Entry planner's approach end.

    Only the 180 deg front/back mismatch is corrected. ``left``/``right`` open
    sides need a 90 deg transformation and are deliberately not supported by
    the along-axis Entry planner; they are returned ``supported=False`` and
    callers must fail closed.
    """

    if not isinstance(candidate, ParkingCandidate):
        raise TypeError("candidate must be a ParkingCandidate")
    if candidate.open_side is None:
        return CandidateOrientation(
            source_candidate=candidate,
            candidate=candidate,
            applied=False,
            supported=True,
            reason="no_open_side",
        )
    if candidate.open_side == "back":
        return CandidateOrientation(
            source_candidate=candidate,
            candidate=candidate,
            applied=False,
            supported=True,
            reason="open_side_back_is_approach_end",
        )
    if candidate.open_side in ("left", "right"):
        return CandidateOrientation(
            source_candidate=candidate,
            candidate=candidate,
            applied=False,
            supported=False,
            reason=(
                "open_side_"
                f"{candidate.open_side}_requires_90_deg_rotation_"
                "unsupported_by_along_axis_entry"
            ),
        )
    if candidate.open_side not in ("front", "back", "left", "right"):
        return CandidateOrientation(
            source_candidate=candidate,
            candidate=candidate,
            applied=False,
            supported=False,
            reason=f"unknown_open_side:{candidate.open_side}",
        )

    side_map = dict(_ORIENTATION_180_SIDE_MAP)
    approach = candidate.approach
    if approach is not None:
        approach = replace(
            approach,
            side=side_map.get(approach.side, approach.side),
            polygon_xy_m=_rotate_polygon_180_order(approach.polygon_xy_m),
            evidence=tuple(approach.evidence)
            + ("orientation normalized by 180 deg for the Entry approach end",),
        )
    normalized = replace(
        candidate,
        heading_deg=_wrap_heading_deg(candidate.heading_deg + 180.0),
        polygon_xy_m=_rotate_polygon_180_order(candidate.polygon_xy_m),
        supported_sides=tuple(
            replace(item, side=side_map.get(item.side, item.side))
            for item in candidate.supported_sides
        ),
        open_side=side_map.get(candidate.open_side, candidate.open_side),
        approach=approach,
        evidence=tuple(candidate.evidence)
        + ("orientation normalized by 180 deg: open side front->back",),
    )
    return CandidateOrientation(
        source_candidate=candidate,
        candidate=normalized,
        applied=True,
        supported=True,
        reason="front_open_side_rotated_180_to_approach_end",
        heading_delta_deg=180.0,
        side_name_map=_ORIENTATION_180_SIDE_MAP,
        polygon_point_order="cyclic_shift_2",
    )


@dataclass(frozen=True)
class CandidateSupportValidation:
    """Class-aware revalidation of a candidate's side supports."""

    candidate_id: str
    level_id: str
    level_found: bool
    validated: bool
    supports: tuple[SideSupport, ...]
    reasons: tuple[str, ...] = ()

    @property
    def changed_sides(self) -> tuple[str, ...]:
        return tuple(
            item.side
            for item in self.supports
            if item.validation in ("REJECTED", "OPEN")
        )

    def to_metadata(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "level_id": self.level_id,
            "level_found": self.level_found,
            "validated": self.validated,
            "reasons": list(self.reasons),
            "supports": [item.to_metadata() for item in self.supports],
            "changed_sides": list(self.changed_sides),
        }


@dataclass(frozen=True)
class SceneGeometryModel:
    model_id: str
    schema_version: str
    snapshot_id: str
    timestamp_utc: str
    coordinate_frame: str
    world_identity: dict
    units: dict
    vehicle_footprint: dict
    discovery_config: dict
    floor_levels: tuple[FloorLevelCandidate, ...]
    dominant_level_id: Optional[str]
    ego_level_association: str
    ego_level_id: Optional[str]
    objects: tuple[GeometryObject, ...]
    relations: tuple[SpatialRelation, ...]
    regions: tuple[SpatialRegion, ...]
    candidates: tuple[ParkingCandidate, ...]
    model_status: str
    source_provenance: dict
    limitations: tuple[str, ...]

    def __post_init__(self) -> None:
        _nonblank(self.model_id, "model_id")
        _nonblank(self.snapshot_id, "snapshot_id")
        _nonblank(self.timestamp_utc, "timestamp_utc")
        _nonblank(self.coordinate_frame, "coordinate_frame")
        if self.schema_version != SCENE_GEOMETRY_SCHEMA_VERSION:
            raise ValueError("unexpected scene-geometry schema version")
        if self.model_status not in _MODEL_STATUSES:
            raise ValueError(f"unknown model status {self.model_status!r}")
        if self.ego_level_association not in (EGO_LEVEL_ASSOCIATED, EGO_LEVEL_UNKNOWN):
            raise ValueError("ego_level_association must be ASSOCIATED or UNKNOWN")
        object_ids = [item.geometry_id for item in self.objects]
        if len(object_ids) != len(set(object_ids)):
            raise ValueError("geometry ids must be unique")
        level_ids = [item.level_id for item in self.floor_levels]
        if len(level_ids) != len(set(level_ids)):
            raise ValueError("floor level ids must be unique")
        if self.dominant_level_id is not None and self.dominant_level_id not in level_ids:
            raise ValueError("dominant_level_id is not a detected floor level")
        for candidate in self.candidates:
            if candidate.source_snapshot_id != self.snapshot_id:
                raise ValueError("candidate source snapshot does not match the model")
            if candidate.level_id not in level_ids:
                raise ValueError("candidate level is not a detected floor level")
        if not self.floor_levels and self.candidates:
            raise ValueError("candidates require a detected floor level")

    def to_metadata(self) -> dict:
        return {
            "schema_version": self.schema_version,
            "model_id": self.model_id,
            "snapshot_id": self.snapshot_id,
            "timestamp_utc": self.timestamp_utc,
            "coordinate_frame": self.coordinate_frame,
            "world_identity": dict(self.world_identity),
            "units": dict(self.units),
            "rotation_order": {
                "snapshot_rotation_deg": SNAPSHOT_ROTATION_ORDER,
                "obstacle_bbox_rotation_deg": BBOX_ROTATION_ORDER,
            },
            "vehicle_footprint": dict(self.vehicle_footprint),
            "discovery_config": dict(self.discovery_config),
            "floor_levels": [item.to_metadata() for item in self.floor_levels],
            "dominant_level_id": self.dominant_level_id,
            "ego_level_association": self.ego_level_association,
            "ego_level_id": self.ego_level_id,
            "objects": [item.to_metadata() for item in self.objects],
            "relations": [item.to_metadata() for item in self.relations],
            "regions": [item.to_metadata() for item in self.regions],
            "candidates": [item.to_metadata() for item in self.candidates],
            "model_status": self.model_status,
            "source_provenance": dict(self.source_provenance),
            "limitations": list(self.limitations),
            "candidate_status_note": (
                "DISCOVERED/PARTIAL/UNKNOWN/REJECTED are geometric statuses; none "
                "is an occupancy decision or a verified parking target"
            ),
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
    def from_metadata(cls, value: Mapping) -> "SceneGeometryModel":
        schema = str(value.get("schema_version"))
        if schema != SCENE_GEOMETRY_SCHEMA_VERSION:
            raise ValueError(
                f"unsupported scene-geometry schema {schema!r}; expected "
                f"{SCENE_GEOMETRY_SCHEMA_VERSION!r}"
            )
        return cls(
            model_id=str(value["model_id"]),
            schema_version=schema,
            snapshot_id=str(value["snapshot_id"]),
            timestamp_utc=str(value["timestamp_utc"]),
            coordinate_frame=str(value["coordinate_frame"]),
            world_identity=dict(value.get("world_identity", {})),
            units=dict(value.get("units", {})),
            vehicle_footprint=dict(value.get("vehicle_footprint", {})),
            discovery_config=dict(value.get("discovery_config", {})),
            floor_levels=tuple(
                FloorLevelCandidate.from_metadata(item)
                for item in value.get("floor_levels", ())
            ),
            dominant_level_id=value.get("dominant_level_id"),
            ego_level_association=str(
                value.get("ego_level_association", EGO_LEVEL_UNKNOWN)
            ),
            ego_level_id=value.get("ego_level_id"),
            objects=tuple(
                GeometryObject.from_metadata(item)
                for item in value.get("objects", ())
            ),
            relations=tuple(
                SpatialRelation.from_metadata(item)
                for item in value.get("relations", ())
            ),
            regions=tuple(
                SpatialRegion.from_metadata(item)
                for item in value.get("regions", ())
            ),
            candidates=tuple(
                ParkingCandidate.from_metadata(item)
                for item in value.get("candidates", ())
            ),
            model_status=str(value.get("model_status", MODEL_INCOMPLETE)),
            source_provenance=dict(value.get("source_provenance", {})),
            limitations=tuple(str(item) for item in value.get("limitations", ())),
        )


def scene_geometry_from_metadata(value: Mapping) -> SceneGeometryModel:
    return SceneGeometryModel.from_metadata(value)


def load_scene_geometry(path: str | Path) -> SceneGeometryModel:
    source = Path(path)
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot read scene geometry {source}: {exc}") from exc
    return SceneGeometryModel.from_metadata(payload)


# --------------------------------------------------------------------------- #
# Reconstruction
# --------------------------------------------------------------------------- #


def _object_from_snapshot(
    *,
    snapshot_id: str,
    source_kind: str,
    source_object_id: str,
    source_identity_status: str,
    source_api: str,
    name: str,
    kind: str,
    world_location: Optional[Vec3],
    world_rotation: Optional[Rotation],
    world_box: Optional[OrientedBox],
    stored_footprint: Sequence[Sequence[float]] = (),
    errors: Sequence[str] = (),
) -> GeometryObject:
    footprint = (
        ground_footprint_polygon(world_box)
        if world_box is not None
        else tuple((float(p[0]), float(p[1])) for p in stored_footprint)
    )
    area = (
        _polygon_area(footprint)
        if len(footprint) >= 3
        else (0.0 if world_box is not None else None)
    )
    dimensions = None
    z_span = None
    if world_box is not None:
        dimensions = (
            2.0 * world_box.half_extent.x,
            2.0 * world_box.half_extent.y,
            2.0 * world_box.half_extent.z,
        )
        z_span = world_box.z_span
    status = GEOMETRY_COMPLETE if world_box is not None else GEOMETRY_UNKNOWN
    if source_identity_status != GEOMETRY_COMPLETE:
        status = GEOMETRY_UNKNOWN if world_box is None else GEOMETRY_PARTIAL
    if errors and status == GEOMETRY_COMPLETE:
        status = GEOMETRY_PARTIAL
    return GeometryObject(
        geometry_id=f"geom:{snapshot_id}:{source_kind.lower()}:{source_object_id}",
        source_snapshot_id=snapshot_id,
        source_kind=source_kind,
        source_object_id=source_object_id,
        source_identity_status=source_identity_status,
        source_api=source_api,
        name=name,
        kind=kind,
        status=status,
        world_location=world_location,
        world_rotation=world_rotation,
        world_box=world_box,
        footprint_xy_m=tuple(footprint),
        footprint_area_m2=area,
        dimensions_m=dimensions,
        z_span_m=z_span,
        errors=tuple(errors),
    )


def _build_geometry_objects(snapshot: SceneSnapshot) -> tuple[GeometryObject, ...]:
    objects: list[GeometryObject] = []
    seen: set[str] = set()

    def _add(item: GeometryObject) -> None:
        identifier = item.geometry_id
        if identifier in seen:
            suffix = 1
            while f"{identifier}#{suffix}" in seen:
                suffix += 1
            identifier = f"{identifier}#{suffix}"
            item = replace(item, geometry_id=identifier)
        seen.add(identifier)
        objects.append(item)

    ego = snapshot.ego_state
    if ego.available and ego.bounding_box is not None:
        _add(
            _object_from_snapshot(
                snapshot_id=snapshot.snapshot_id,
                source_kind="EGO",
                source_object_id=str(ego.actor_id if ego.actor_id is not None else "unknown"),
                source_identity_status=(
                    GEOMETRY_COMPLETE if ego.actor_id is not None else GEOMETRY_UNKNOWN
                ),
                source_api=ego.source,
                name=ego.type_id,
                kind="EGO",
                world_location=ego.world_location,
                world_rotation=ego.world_rotation,
                world_box=ego.bounding_box,
                stored_footprint=ego.ground_footprint,
                errors=ego.errors,
            )
        )

    for item in snapshot.static_obstacles:
        if item.object_id.startswith("actor:"):
            # static actors are already represented in snapshot.actors
            continue
        identity_status = (
            GEOMETRY_UNKNOWN
            if item.object_id.startswith("unknown-env:")
            else GEOMETRY_COMPLETE
        )
        _add(
            _object_from_snapshot(
                snapshot_id=snapshot.snapshot_id,
                source_kind="STATIC_ENVIRONMENT",
                source_object_id=item.object_id,
                source_identity_status=identity_status,
                source_api=item.source_api,
                name=item.name,
                kind=item.kind,
                world_location=item.transform_location,
                world_rotation=item.transform_rotation,
                world_box=item.world_box,
                stored_footprint=item.ground_footprint,
                errors=item.errors,
            )
        )

    for actor in snapshot.actors:
        _add(
            _object_from_snapshot(
                snapshot_id=snapshot.snapshot_id,
                source_kind="ACTOR",
                source_object_id=actor.identity_key,
                source_identity_status=actor.identity_status,
                source_api=actor.source,
                name=actor.type_id,
                kind=actor.kind,
                world_location=actor.world_location,
                world_rotation=actor.world_rotation,
                world_box=actor.world_box,
                stored_footprint=actor.ground_footprint,
                errors=actor.errors,
            )
        )
    return tuple(objects)


def _detect_floor_levels(
    objects: Sequence[GeometryObject], config: DiscoveryConfig
) -> tuple[FloorLevelCandidate, ...]:
    ground_like: list[tuple[float, float, GeometryObject]] = []
    for item in objects:
        if item.source_kind != "STATIC_ENVIRONMENT" or item.world_box is None:
            continue
        if item.z_span_m is None or item.footprint_area_m2 is None:
            continue
        z0, z1 = item.z_span_m
        if (z1 - z0) <= config.ground_max_thickness_m and item.footprint_area_m2 >= config.ground_min_area_m2:
            ground_like.append((z0, item.footprint_area_m2, item))
    if not ground_like:
        return ()

    clusters: list[dict[str, Any]] = []
    for z0, area, item in sorted(ground_like, key=lambda row: row[0]):
        for cluster in clusters:
            if abs(z0 - cluster["z_mean"]) <= config.level_cluster_tolerance_m:
                cluster["z_values"].append(z0)
                cluster["z_mean"] = sum(cluster["z_values"]) / len(cluster["z_values"])
                cluster["area"] += area
                cluster["count"] += 1
                cluster["objects"].append(item)
                x0, x1, y0, y1 = cluster["bounds"]
                bx0, bx1, by0, by1 = _polygon_aabb(item.footprint_xy_m)
                cluster["bounds"] = (
                    min(x0, bx0),
                    max(x1, bx1),
                    min(y0, by0),
                    max(y1, by1),
                )
                break
        else:
            bx0, bx1, by0, by1 = _polygon_aabb(item.footprint_xy_m)
            clusters.append(
                {
                    "z_values": [z0],
                    "z_mean": z0,
                    "area": area,
                    "count": 1,
                    "objects": [item],
                    "bounds": (bx0, bx1, by0, by1),
                }
            )
    clusters = [
        cluster
        for cluster in clusters
        if cluster["count"] >= config.min_floor_support_objects
        and cluster["area"] >= config.min_floor_area_m2
    ]
    clusters.sort(
        key=lambda cluster: (-cluster["count"], -cluster["area"], cluster["z_mean"])
    )
    levels: list[FloorLevelCandidate] = []
    for index, cluster in enumerate(clusters[: config.max_floor_levels]):
        z = sum(cluster["z_values"]) / len(cluster["z_values"])
        level_id = f"L{z:.3f}"
        levels.append(
            FloorLevelCandidate(
                level_id=level_id,
                z_m=z,
                support_object_count=cluster["count"],
                support_area_m2=cluster["area"],
                bounds_m=cluster["bounds"],
                level_status=FLOOR_DOMINANT if index == 0 else FLOOR_SECONDARY,
                evidence=(
                    f"{cluster['count']} flat ground-like static objects",
                    f"total footprint area {cluster['area']:.1f} m2",
                    f"bottom-z cluster within {config.level_cluster_tolerance_m:.2f} m",
                ),
                limitations=(
                    "floor and ceiling can both be flat; without an ego level "
                    "association this level is a candidate, not a confirmed floor",
                    "ground objects are bounding-box envelopes, not a continuous mesh",
                ),
            )
        )
    return tuple(levels)


def _classify_for_level(
    item: GeometryObject, level: FloorLevelCandidate, config: DiscoveryConfig
) -> LevelClassification:
    box = item.world_box
    if box is None:
        return LevelClassification(
            level_id=level.level_id,
            level_z_m=level.z_m,
            geometry_class=CLASS_UNKNOWN,
            vertical_relation="UNKNOWN",
            blocks_vehicle_body=None,
            boundary_support=False,
            evidence=("geometry unavailable; no box classification",),
        )
    z0, z1 = box.z_span
    dx = 2.0 * box.half_extent.x
    dy = 2.0 * box.half_extent.y
    dz = z1 - z0
    area = item.footprint_area_m2 if item.footprint_area_m2 is not None else dx * dy
    floor = level.z_m
    floor_tol = 0.20

    if z1 <= floor - 0.25:
        return LevelClassification(
            level_id=level.level_id,
            level_z_m=floor,
            geometry_class=CLASS_OTHER_LEVEL,
            vertical_relation="BELOW_LEVEL",
            blocks_vehicle_body=False,
            boundary_support=False,
            evidence=(f"box top {z1:.2f} m is below floor {floor:.2f} m",),
        )
    if z0 >= floor + config.body_height_m + 0.5:
        return LevelClassification(
            level_id=level.level_id,
            level_z_m=floor,
            geometry_class=CLASS_OVERHEAD,
            vertical_relation="ABOVE_LEVEL",
            blocks_vehicle_body=False,
            boundary_support=False,
            evidence=(f"box bottom {z0:.2f} m is above the body band",),
        )
    if z1 <= floor + floor_tol and dz <= config.ground_max_thickness_m:
        if dz <= 0.15 and max(dx, dy) >= 0.5 and min(dx, dy) <= 0.35:
            geometry_class = CLASS_SURFACE_MARKING
            evidence = ("flat thin elongated ground object; boundary evidence only",)
        elif area >= 2.0:
            geometry_class = CLASS_GROUND_SURFACE
            evidence = ("flat ground-sized object; not a body obstacle",)
        else:
            geometry_class = CLASS_GROUND_PATCH
            evidence = ("small flat ground object; not a body obstacle",)
        return LevelClassification(
            level_id=level.level_id,
            level_z_m=floor,
            geometry_class=geometry_class,
            vertical_relation="AT_FLOOR",
            blocks_vehicle_body=False,
            boundary_support=geometry_class == CLASS_SURFACE_MARKING,
            evidence=evidence,
        )
    if z0 <= floor + floor_tol and z1 <= floor + 0.55 and dz <= 0.6:
        return LevelClassification(
            level_id=level.level_id,
            level_z_m=floor,
            geometry_class=CLASS_LOW_FIXTURE,
            vertical_relation="LOW_FIXTURE",
            blocks_vehicle_body=False,
            boundary_support=True,
            evidence=("low floor fixture (wheel-stop/curb-like); boundary evidence",),
        )
    if z0 >= floor + config.body_height_m:
        return LevelClassification(
            level_id=level.level_id,
            level_z_m=floor,
            geometry_class=CLASS_OVERHEAD,
            vertical_relation="ABOVE_BODY",
            blocks_vehicle_body=False,
            boundary_support=False,
            evidence=(f"box bottom {z0:.2f} m is above the body band",),
        )
    if z1 > floor + 0.30 and z0 < floor + config.body_height_m:
        if dz >= 1.0:
            # Tall objects are structures even when they are a zero-thickness
            # vertical plane (a 2-point line footprint), so classify them
            # before the horizontal-area small-attachment rule.
            if max(dx, dy) >= 2.0 and min(dx, dy) <= 0.8:
                geometry_class = CLASS_WALL
                evidence = (
                    f"tall elongated structure dx={dx:.2f} dy={dy:.2f} dz={dz:.2f}",
                )
            elif max(dx, dy) < 2.0 and min(dx, dy) >= 0.15:
                geometry_class = CLASS_COLUMN
                evidence = (
                    f"tall compact structure dx={dx:.2f} dy={dy:.2f} dz={dz:.2f}",
                )
            else:
                geometry_class = CLASS_STRUCTURE
                evidence = (
                    f"tall structure dx={dx:.2f} dy={dy:.2f} dz={dz:.2f}",
                )
        elif area < config.min_blocking_footprint_m2 and max(dx, dy) < 0.5:
            return LevelClassification(
                level_id=level.level_id,
                level_z_m=floor,
                geometry_class=CLASS_SMALL_ATTACHMENT,
                vertical_relation="OVERLAPS_BODY",
                blocks_vehicle_body=False,
                boundary_support=False,
                evidence=(
                    f"horizontal area {area:.3f} m2 is below the "
                    f"{config.min_blocking_footprint_m2:.3f} m2 blocking threshold",
                ),
            )
        else:
            geometry_class = CLASS_LOW_OBSTACLE
            evidence = (f"body-band low obstacle dz={dz:.2f}",)
        return LevelClassification(
            level_id=level.level_id,
            level_z_m=floor,
            geometry_class=geometry_class,
            vertical_relation="OVERLAPS_BODY",
            blocks_vehicle_body=True,
            boundary_support=True,
            evidence=evidence,
        )
    return LevelClassification(
        level_id=level.level_id,
        level_z_m=floor,
        geometry_class=CLASS_UNKNOWN,
        vertical_relation="UNKNOWN",
        blocks_vehicle_body=None,
        boundary_support=False,
        evidence=(
            f"z span [{z0:.2f}, {z1:.2f}] did not match a geometry class",
        ),
    )


def _classify_objects(
    objects: Sequence[GeometryObject],
    levels: Sequence[FloorLevelCandidate],
    config: DiscoveryConfig,
) -> tuple[GeometryObject, ...]:
    if not levels:
        return tuple(objects)
    classified = []
    for item in objects:
        classifications = tuple(
            _classify_for_level(item, level, config) for level in levels
        )
        classified.append(replace(item, level_classifications=classifications))
    return tuple(classified)


def _vertical_relation(
    first: Optional[tuple[float, float]], second: Optional[tuple[float, float]]
) -> str:
    if first is None or second is None:
        return "UNKNOWN"
    if first[1] <= second[0] + _EPS:
        return "ABOVE"
    if second[1] <= first[0] + _EPS:
        return "BELOW"
    return "OVERLAPS_Z"


def _build_relations(
    objects: Sequence[GeometryObject], config: DiscoveryConfig
) -> tuple[SpatialRelation, ...]:
    candidates = [
        item
        for item in objects
        if item.has_geometry
        and any(
            classification.boundary_support
            or classification.blocks_vehicle_body
            for classification in item.level_classifications
        )
    ]
    index = _GridIndex(cell_size=max(1.0, config.relation_radius_m))
    for position, item in enumerate(candidates):
        index.add(position, _polygon_aabb(item.footprint_xy_m))
    relations: dict[tuple[str, str], SpatialRelation] = {}
    for position, subject in enumerate(candidates):
        x0, x1, y0, y1 = _polygon_aabb(subject.footprint_xy_m)
        nearby = index.query(
            (
                x0 - config.relation_radius_m,
                x1 + config.relation_radius_m,
                y0 - config.relation_radius_m,
                y1 + config.relation_radius_m,
            )
        )
        rows = []
        for other_position in nearby:
            if other_position == position:
                continue
            other = candidates[other_position]
            distance = _polygon_distance(
                subject.footprint_xy_m, other.footprint_xy_m
            )
            if distance > config.relation_radius_m + _EPS:
                continue
            relation = (
                "OVERLAPS"
                if distance <= _EPS
                else "ADJACENT"
                if distance <= 0.25
                else "NEAR"
            )
            rows.append((distance, relation, other))
        rows.sort(key=lambda row: (row[0], row[2].geometry_id))
        for distance, relation, other in rows[: config.relation_neighbors]:
            subject_id, object_id = sorted((subject.geometry_id, other.geometry_id))
            key = (subject_id, object_id)
            if key in relations:
                continue
            sx, sy = subject.world_box.center.x, subject.world_box.center.y
            ox, oy = other.world_box.center.x, other.world_box.center.y
            bearing = math.degrees(math.atan2(oy - sy, ox - sx))
            relations[key] = SpatialRelation(
                relation_id=f"rel:{subject_id}|{object_id}",
                subject_id=subject_id,
                object_id=object_id,
                relation=relation,
                distance_m=distance,
                vertical_relation=_vertical_relation(
                    subject.z_span_m, other.z_span_m
                ),
                bearing_deg=_wrap_deg(bearing),
            )
    return tuple(
        sorted(relations.values(), key=lambda item: item.relation_id)
    )


def _associate_ego(
    ego: EgoState, levels: Sequence[FloorLevelCandidate]
) -> tuple[str, Optional[str]]:
    if not ego.available or ego.world_location is None or not levels:
        return EGO_LEVEL_UNKNOWN, None
    nearest = min(
        levels, key=lambda level: abs(level.z_m - ego.world_location.z)
    )
    if abs(nearest.z_m - ego.world_location.z) <= 0.75:
        return EGO_LEVEL_ASSOCIATED, nearest.level_id
    return EGO_LEVEL_UNKNOWN, None


# --------------------------------------------------------------------------- #
# Region discovery
# --------------------------------------------------------------------------- #


def _ground_and_blocking(
    objects: Sequence[GeometryObject], level: FloorLevelCandidate
) -> tuple[list[GeometryObject], list[GeometryObject], list[GeometryObject]]:
    ground = []
    blocking = []
    boundary = []
    for item in objects:
        if not item.has_geometry:
            continue
        if item.source_kind == "EGO":
            # The stationary observation ego is the observer, not scene
            # geometry. Leaving it in blocking makes approach clearance and
            # candidate scores depend on where the ego happens to be parked;
            # downstream scene_constraints/live_scene_planning already exclude
            # source_kind EGO the same way.
            continue
        classification = item.classification_for_level(level.level_id)
        if classification is None:
            continue
        if (
            classification.geometry_class in GROUND_CLASSES
            and (item.footprint_area_m2 or 0.0) > 1e-6
        ):
            ground.append(item)
        if classification.blocks_vehicle_body is True:
            blocking.append(item)
        if classification.boundary_support:
            boundary.append(item)
    return ground, blocking, boundary


def _grid_for_level(
    ground: Sequence[GeometryObject],
    blocking: Sequence[GeometryObject],
    level: FloorLevelCandidate,
    config: DiscoveryConfig,
) -> tuple[tuple[float, float], int, int, float]:
    source = ground if ground else blocking
    if not source:
        return (0.0, 0.0), 0, 0, config.grid_resolution_m
    xs = []
    ys = []
    for item in source:
        x0, x1, y0, y1 = _polygon_aabb(item.footprint_xy_m)
        xs.extend((x0, x1))
        ys.extend((y0, y1))
    x_min, x_max = min(xs) - 1.0, max(xs) + 1.0
    y_min, y_max = min(ys) - 1.0, max(ys) + 1.0
    resolution = config.grid_resolution_m
    while True:
        nx = int(math.floor((x_max - x_min) / resolution)) + 1
        ny = int(math.floor((y_max - y_min) / resolution)) + 1
        if nx * ny <= config.max_grid_cells:
            return (x_min, y_min), nx, ny, resolution
        resolution += 0.25
        if resolution > 5.0:
            return (x_min, y_min), 0, 0, resolution


def _cell_center(
    origin: tuple[float, float], resolution: float, ix: int, iy: int
) -> tuple[float, float]:
    return (origin[0] + ix * resolution, origin[1] + iy * resolution)


def _mark_polygon_cells(
    mask: list[bool],
    nx: int,
    ny: int,
    origin: tuple[float, float],
    resolution: float,
    polygon: Sequence[Sequence[float]],
    *,
    clearance: float = 0.0,
) -> None:
    x0, x1, y0, y1 = _polygon_aabb(polygon)
    ix0 = max(0, int(math.floor((x0 - clearance - origin[0]) / resolution)))
    ix1 = min(nx - 1, int(math.ceil((x1 + clearance - origin[0]) / resolution)))
    iy0 = max(0, int(math.floor((y0 - clearance - origin[1]) / resolution)))
    iy1 = min(ny - 1, int(math.ceil((y1 + clearance - origin[1]) / resolution)))
    for iy in range(iy0, iy1 + 1):
        for ix in range(ix0, ix1 + 1):
            if mask[iy * nx + ix]:
                continue
            x, y = _cell_center(origin, resolution, ix, iy)
            if _point_polygon_distance(x, y, polygon) <= clearance + _EPS:
                mask[iy * nx + ix] = True


def _bfs_distance(
    seeds: list[bool], nx: int, ny: int, resolution: float
) -> list[float]:
    distance = [float("inf")] * (nx * ny)
    queue: list[int] = []
    for index, present in enumerate(seeds):
        if present:
            distance[index] = 0.0
            queue.append(index)
    head = 0
    while head < len(queue):
        index = queue[head]
        head += 1
        ix, iy = index % nx, index // nx
        base = distance[index] + resolution
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx_i, ny_i = ix + dx, iy + dy
            if 0 <= nx_i < nx and 0 <= ny_i < ny:
                other = ny_i * nx + nx_i
                if base < distance[other]:
                    distance[other] = base
                    queue.append(other)
    return distance


def _discover_regions(
    objects: Sequence[GeometryObject],
    level: FloorLevelCandidate,
    config: DiscoveryConfig,
) -> tuple[SpatialRegion, ...]:
    ground, blocking, boundary = _ground_and_blocking(objects, level)
    if not ground:
        return ()
    origin, nx, ny, resolution = _grid_for_level(ground, blocking, level, config)
    if nx == 0 or ny == 0:
        return ()
    covered = [False] * (nx * ny)
    for item in ground:
        _mark_polygon_cells(
            covered, nx, ny, origin, resolution, item.footprint_xy_m, clearance=0.1
        )
    blocked = [False] * (nx * ny)
    for item in blocking:
        _mark_polygon_cells(
            blocked,
            nx,
            ny,
            origin,
            resolution,
            item.footprint_xy_m,
            clearance=config.body_clearance_m,
        )
    unknown = [False] * (nx * ny)
    for item in objects:
        classification = item.classification_for_level(level.level_id)
        if classification is None or classification.geometry_class != CLASS_UNKNOWN:
            continue
        if item.world_location is None:
            continue
        x, y = item.world_location.x, item.world_location.y
        ix = int(round((x - origin[0]) / resolution))
        iy = int(round((y - origin[1]) / resolution))
        for diy in (-1, 0, 1):
            for dix in (-1, 0, 1):
                jx, jy = ix + dix, iy + diy
                if 0 <= jx < nx and 0 <= jy < ny:
                    unknown[jy * nx + jx] = True
    open_cells = [
        covered[index] and not blocked[index] and not unknown[index]
        for index in range(nx * ny)
    ]
    visited = [False] * (nx * ny)
    regions: list[SpatialRegion] = []
    for start in range(nx * ny):
        if not open_cells[start] or visited[start]:
            continue
        queue = [start]
        visited[start] = True
        cells: list[int] = []
        while queue:
            index = queue.pop()
            cells.append(index)
            ix, iy = index % nx, index // nx
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                jx, jy = ix + dx, iy + dy
                if 0 <= jx < nx and 0 <= jy < ny:
                    other = jy * nx + jx
                    if open_cells[other] and not visited[other]:
                        visited[other] = True
                        queue.append(other)
        area = len(cells) * resolution * resolution
        if area < config.region_min_area_m2:
            continue
        xs = [origin[0] + (index % nx) * resolution for index in cells]
        ys = [origin[1] + (index // nx) * resolution for index in cells]
        bounds = (min(xs), max(xs), min(ys), max(ys))
        region_id = (
            f"region:{level.level_id}:{int(round(bounds[0] * 100))}:"
            f"{int(round(bounds[2] * 100))}:{len(regions)}"
        )
        nearby = []
        region_box = _rect_polygon(
            (bounds[0] + bounds[1]) / 2.0,
            (bounds[2] + bounds[3]) / 2.0,
            max(bounds[1] - bounds[0], 0.1),
            max(bounds[3] - bounds[2], 0.1),
            0.0,
        )
        for item in boundary:
            if _polygon_distance(item.footprint_xy_m, region_box) <= 2.0:
                nearby.append(item.geometry_id)
        regions.append(
            SpatialRegion(
                region_id=region_id,
                level_id=level.level_id,
                level_z_m=level.z_m,
                status=REGION_OPEN,
                bounds_m=bounds,
                area_m2=area,
                cell_count=len(cells),
                cell_size_m=resolution,
                nearest_boundary_ids=tuple(sorted(nearby)[:8]),
                evidence=(
                    f"{len(cells)} covered cells with no static blocking box",
                    "cells are covered by ground evidence and not blocked",
                ),
                limitations=(
                    "no static geometry observed in these cells; this is not FREE "
                    "or verified drivable space",
                    "unmeasured or dynamically occupied space can still be blocked",
                ),
            )
        )
    regions.sort(key=lambda item: item.area_m2, reverse=True)
    return tuple(regions[: config.max_regions_per_level])


# --------------------------------------------------------------------------- #
# Candidate discovery
# --------------------------------------------------------------------------- #


def _support_kind(item: GeometryObject, level: FloorLevelCandidate) -> str:
    classification = item.classification_for_level(level.level_id)
    if classification is None:
        return "UNKNOWN_GEOMETRY"
    geometry_class = classification.geometry_class
    if geometry_class in (CLASS_WALL, CLASS_COLUMN, CLASS_STRUCTURE, CLASS_LOW_OBSTACLE):
        return "PHYSICAL_STRUCTURE"
    if geometry_class == CLASS_LOW_FIXTURE:
        return "LOW_FIXTURE"
    if geometry_class == CLASS_SURFACE_MARKING:
        return "SURFACE_MARKING"
    return "UNKNOWN_GEOMETRY"


def _support_segment(
    item: GeometryObject,
) -> Optional[tuple[tuple[float, float], tuple[float, float]]]:
    """Longest measured edge of one boundary object's footprint.

    Surface markings are often thin rectangles (two long edges) or degenerate
    two-point lines; the longest edge is the measured boundary line. This is
    geometry extraction only; the object's semantic class is unchanged.
    """

    footprint = item.footprint_xy_m
    if len(footprint) == 2:
        return (
            (float(footprint[0][0]), float(footprint[0][1])),
            (float(footprint[1][0]), float(footprint[1][1])),
        )
    if len(footprint) < 3:
        return None
    edges = [
        (footprint[index], footprint[(index + 1) % len(footprint)])
        for index in range(len(footprint))
    ]
    first, second = max(
        edges, key=lambda edge: math.dist(edge[0], edge[1])
    )
    if math.dist(first, second) <= _EPS:
        return None
    return (
        (float(first[0]), float(first[1])),
        (float(second[0]), float(second[1])),
    )


def _unit_vector(dx: float, dy: float) -> Optional[tuple[float, float]]:
    length = math.hypot(dx, dy)
    if length <= _EPS:
        return None
    return (dx / length, dy / length)


def _project_interval(
    start: tuple[float, float],
    end: tuple[float, float],
    side_start: tuple[float, float],
    side_unit: tuple[float, float],
) -> tuple[float, float]:
    ax = (start[0] - side_start[0]) * side_unit[0] + (
        start[1] - side_start[1]
    ) * side_unit[1]
    bx = (end[0] - side_start[0]) * side_unit[0] + (
        end[1] - side_start[1]
    ) * side_unit[1]
    return (min(ax, bx), max(ax, bx))


def _merged_coverage(intervals: Sequence[tuple[float, float]]) -> float:
    if not intervals:
        return 0.0
    ordered = sorted(intervals)
    total = 0.0
    current_start, current_end = ordered[0]
    for start, end in ordered[1:]:
        if start <= current_end + _EPS:
            current_end = max(current_end, end)
        else:
            total += max(0.0, current_end - current_start)
            current_start, current_end = start, end
    total += max(0.0, current_end - current_start)
    return total


def _validate_support_geometry(
    item: GeometryObject,
    kind: str,
    *,
    side_start: tuple[float, float],
    side_end: tuple[float, float],
    side_midpoint: tuple[float, float],
    side_unit: tuple[float, float],
    side_length: float,
    config: DiscoveryConfig,
) -> dict:
    """Class-aware support validation for one boundary object.

    Soft boundaries (paint / low fixture) need a parallel measured segment with
    enough projection overlap. Physical structures are validated by footprint
    proximity to the side midpoint and actual projection overlap; a wall or
    column is not rejected merely because it is not a parallel line.
    """

    margin = config.support_margin_m
    if kind in ("SURFACE_MARKING", "LOW_FIXTURE", "UNKNOWN_GEOMETRY"):
        segment = _support_segment(item)
        if segment is None:
            return {
                "valid": False,
                "reason": "support_segment_unavailable",
                "overlap": 0.0,
                "distance": margin,
                "interval": None,
            }
        seg_unit = _unit_vector(
            segment[1][0] - segment[0][0],
            segment[1][1] - segment[0][1],
        )
        if seg_unit is None:
            return {
                "valid": False,
                "reason": "support_segment_degenerate",
                "overlap": 0.0,
                "distance": margin,
                "interval": None,
            }
        cosine = abs(
            seg_unit[0] * side_unit[0] + seg_unit[1] * side_unit[1]
        )
        angle_limit = math.cos(
            math.radians(config.support_angle_tolerance_deg)
        )
        if cosine < angle_limit - _EPS:
            angle_deg = math.degrees(math.acos(min(1.0, cosine)))
            return {
                "valid": False,
                "reason": f"support_not_parallel:angle_deg={angle_deg:.2f}",
                "overlap": 0.0,
                "distance": margin,
                "interval": None,
            }
        low, high = _project_interval(
            segment[0], segment[1], side_start, side_unit
        )
        interval = (
            max(0.0, low),
            min(side_length, high),
        )
        overlap = max(0.0, interval[1] - interval[0])
        # Individual segments may be shorter than the vehicle half-width; the
        # side-level union coverage is checked after all segments are known.
        if overlap <= _EPS:
            return {
                "valid": False,
                "reason": "support_projection_overlap_zero",
                "overlap": overlap,
                "distance": margin,
                "interval": interval,
            }
        distance = segment_to_segment_distance(
            segment[0][0],
            segment[0][1],
            segment[1][0],
            segment[1][1],
            side_start[0],
            side_start[1],
            side_end[0],
            side_end[1],
        )
        if distance > margin + _EPS:
            return {
                "valid": False,
                "reason": f"support_distance_exceeds_margin:{distance:.3f}",
                "overlap": overlap,
                "distance": distance,
                "interval": interval,
            }
        return {
            "valid": True,
            "reason": "parallel_soft_support",
            "overlap": overlap,
            "distance": distance,
            "interval": interval,
        }

    # Physical structure / dynamic vehicle: use the measured footprint.
    footprint = item.footprint_xy_m
    if len(footprint) < 2:
        return {
            "valid": False,
            "reason": "physical_support_footprint_unavailable",
            "overlap": 0.0,
            "distance": margin,
            "interval": None,
        }
    midpoint_distance = _point_polygon_distance(
        side_midpoint[0], side_midpoint[1], footprint
    )
    if midpoint_distance > margin + _EPS:
        return {
            "valid": False,
            "reason": (
                "physical_support_not_near_side_midpoint:"
                f"{midpoint_distance:.3f}"
            ),
            "overlap": 0.0,
            "distance": midpoint_distance,
            "interval": None,
        }
    projections = [
        (point[0] - side_start[0]) * side_unit[0]
        + (point[1] - side_start[1]) * side_unit[1]
        for point in footprint
    ]
    interval = (max(0.0, min(projections)), min(side_length, max(projections)))
    overlap = max(0.0, interval[1] - interval[0])
    if overlap <= _EPS and not any(
        -_EPS <= value <= side_length + _EPS for value in projections
    ):
        return {
            "valid": False,
            "reason": "physical_support_no_projection_overlap",
            "overlap": 0.0,
            "distance": midpoint_distance,
            "interval": None,
        }
    side_to_object = math.inf
    for index in range(len(footprint)):
        a = footprint[index]
        b = footprint[(index + 1) % len(footprint)]
        side_to_object = min(
            side_to_object,
            segment_to_segment_distance(
                side_start[0],
                side_start[1],
                side_end[0],
                side_end[1],
                float(a[0]),
                float(a[1]),
                float(b[0]),
                float(b[1]),
            ),
        )
    if side_to_object > margin + _EPS:
        return {
            "valid": False,
            "reason": f"physical_support_distance_exceeds_margin:{side_to_object:.3f}",
            "overlap": overlap,
            "distance": side_to_object,
            "interval": interval,
        }
    return {
        "valid": True,
        "reason": "physical_footprint_support",
        "overlap": overlap,
        "distance": min(midpoint_distance, side_to_object),
        "interval": interval,
    }


_SUPPORT_KIND_PRIORITY = {
    "PHYSICAL_STRUCTURE": 4,
    "DYNAMIC_VEHICLE": 3,
    "SURFACE_MARKING": 2,
    "LOW_FIXTURE": 1,
    "UNKNOWN_GEOMETRY": 0,
}


def _side_supports(
    polygon: Sequence[Sequence[float]],
    object_index: _GridIndex,
    objects: Sequence[GeometryObject],
    level: FloorLevelCandidate,
    config: DiscoveryConfig,
) -> tuple[SideSupport, ...]:
    supports: list[SideSupport] = []
    for name, start, end in _side_segments(polygon):
        side_start = (float(start[0]), float(start[1]))
        side_end = (float(end[0]), float(end[1]))
        side_midpoint = (
            0.5 * (side_start[0] + side_end[0]),
            0.5 * (side_start[1] + side_end[1]),
        )
        side_length = math.dist(side_start, side_end)
        side_unit = _unit_vector(
            side_end[0] - side_start[0],
            side_end[1] - side_start[1],
        )
        if side_unit is None or side_length <= _EPS:
            supports.append(
                SideSupport(
                    side=name,
                    support_kind="OPEN",
                    distance_m=config.support_margin_m,
                    object_ids=(),
                    note="degenerate side segment",
                    validation="OPEN",
                )
            )
            continue
        side_aabb = (
            min(side_start[0], side_end[0]) - config.support_margin_m,
            max(side_start[0], side_end[0]) + config.support_margin_m,
            min(side_start[1], side_end[1]) - config.support_margin_m,
            max(side_start[1], side_end[1]) + config.support_margin_m,
        )
        valid: list[dict] = []
        rejected: list[tuple[str, str]] = []
        for position in object_index.query(side_aabb):
            item = objects[position]
            classification = item.classification_for_level(level.level_id)
            if classification is None or not classification.boundary_support:
                continue
            if item.world_box is None:
                continue
            kind = _support_kind(item, level)
            if kind == "UNKNOWN_GEOMETRY":
                # Unknown-class geometry never grounds a boundary, but its
                # rejection is recorded instead of silently dropped.
                rejected.append(
                    (item.geometry_id, "support_class_unknown")
                )
                continue
            result = _validate_support_geometry(
                item,
                kind,
                side_start=side_start,
                side_end=side_end,
                side_midpoint=side_midpoint,
                side_unit=side_unit,
                side_length=side_length,
                config=config,
            )
            if result["valid"]:
                valid.append(
                    {
                        "item": item,
                        "kind": kind,
                        **result,
                    }
                )
            else:
                rejected.append((item.geometry_id, result["reason"]))

        physical_valid = [
            item
            for item in valid
            if item["kind"] in ("PHYSICAL_STRUCTURE", "DYNAMIC_VEHICLE")
        ]
        soft_valid = [
            item
            for item in valid
            if item["kind"] in ("SURFACE_MARKING", "LOW_FIXTURE")
        ]
        min_overlap = min(side_length, PARKING_FOOTPRINT.half_width)
        soft_coverage = _merged_coverage(
            [item["interval"] for item in soft_valid if item["interval"]]
        )
        if soft_valid and not physical_valid and soft_coverage < min_overlap - _EPS:
            for item in soft_valid:
                rejected.append(
                    (
                        item["item"].geometry_id,
                        "support_projection_overlap_insufficient:"
                        f"union={soft_coverage:.3f}<{min_overlap:.3f}",
                    )
                )
            soft_valid = []
        effective = physical_valid + soft_valid
        all_intervals = [
            item["interval"] for item in effective if item["interval"]
        ]
        union_overlap = _merged_coverage(all_intervals)
        if effective:
            support_kind = max(
                (item["kind"] for item in effective),
                key=lambda kind: _SUPPORT_KIND_PRIORITY.get(kind, -1),
            )
            object_ids = tuple(
                dict.fromkeys(item["item"].geometry_id for item in effective)
            )
            distance = min(item["distance"] for item in effective)
            reasons = [
                f"{item['item'].geometry_id.split(':')[-1]}:{item['reason']}"
                for item in effective
            ]
            rejected_text = "; ".join(
                f"{object_id.split(':')[-1]}:{reason}"
                for object_id, reason in rejected[:6]
            )
            note = (
                "validated support: "
                f"{support_kind} x{len(object_ids)}; "
                f"projection_overlap={union_overlap:.3f} m; "
                f"min_distance={distance:.3f} m; "
                f"accepted={'|'.join(reasons)}"
            )
            if rejected_text:
                note += f"; rejected={rejected_text}"
            supports.append(
                SideSupport(
                    side=name,
                    support_kind=support_kind,
                    distance_m=distance,
                    object_ids=object_ids,
                    note=note,
                    projection_overlap_m=union_overlap,
                    validation="VALID",
                    rejected_object_ids=tuple(
                        dict.fromkeys(item[0] for item in rejected)
                    ),
                )
            )
            continue

        if rejected:
            rejected_text = "; ".join(
                f"{object_id.split(':')[-1]}:{reason}"
                for object_id, reason in rejected[:8]
            )
            supports.append(
                SideSupport(
                    side=name,
                    support_kind="OPEN",
                    distance_m=config.support_margin_m,
                    object_ids=(),
                    note=f"support rejected: {rejected_text}",
                    projection_overlap_m=union_overlap,
                    validation="REJECTED",
                    rejected_object_ids=tuple(
                        dict.fromkeys(item[0] for item in rejected)
                    ),
                )
            )
        else:
            supports.append(
                SideSupport(
                    side=name,
                    support_kind="OPEN",
                    distance_m=config.support_margin_m,
                    object_ids=(),
                    note="no boundary object within the support margin",
                    validation="OPEN",
                )
            )
    return tuple(supports)


def validate_candidate_supports(
    model: "SceneGeometryModel",
    candidate: ParkingCandidate,
    *,
    config: Optional[DiscoveryConfig] = None,
) -> CandidateSupportValidation:
    """Revalidate a candidate's effective sides against the live model.

    This is the guard against stale supports loaded from an older serialized
    candidate: ``verified_boundary`` must never be based on object-ID presence
    alone. The original candidate is not modified.
    """

    if not isinstance(model, SceneGeometryModel):
        raise TypeError("model must be a SceneGeometryModel")
    if not isinstance(candidate, ParkingCandidate):
        raise TypeError("candidate must be a ParkingCandidate")
    if config is None:
        raw_config = dict(getattr(model, "discovery_config", {}) or {})
        overrides: dict[str, float] = {}
        for key in ("support_margin_m", "support_angle_tolerance_deg"):
            if key in raw_config:
                try:
                    overrides[key] = float(raw_config[key])
                except (TypeError, ValueError):
                    pass
        cfg = DiscoveryConfig(**overrides)
    else:
        cfg = config
    level = next(
        (
            item
            for item in model.floor_levels
            if item.level_id == candidate.level_id
        ),
        None,
    )
    if level is None:
        return CandidateSupportValidation(
            candidate_id=candidate.candidate_id,
            level_id=candidate.level_id,
            level_found=False,
            validated=False,
            supports=candidate.supported_sides,
            reasons=("candidate_level_not_found",),
        )
    if len(candidate.polygon_xy_m) != 4:
        return CandidateSupportValidation(
            candidate_id=candidate.candidate_id,
            level_id=candidate.level_id,
            level_found=True,
            validated=False,
            supports=candidate.supported_sides,
            reasons=("candidate_polygon_missing_or_not_a_quad",),
        )
    index = _GridIndex(cell_size=2.0)
    indexed_objects: list[GeometryObject] = []
    for item in model.objects:
        if len(item.footprint_xy_m) < 2:
            continue
        index.add(len(indexed_objects), _polygon_aabb(item.footprint_xy_m))
        indexed_objects.append(item)
    supports = _side_supports(
        candidate.polygon_xy_m, index, indexed_objects, level, cfg
    )
    reasons = tuple(
        f"{item.side}:{item.validation}"
        for item in supports
        if item.validation in ("REJECTED", "OPEN")
    )
    return CandidateSupportValidation(
        candidate_id=candidate.candidate_id,
        level_id=candidate.level_id,
        level_found=True,
        validated=True,
        supports=supports,
        reasons=reasons,
    )


def _approach_depth(
    polygon: Sequence[Sequence[float]],
    side_index: int,
    blocking: Sequence[GeometryObject],
    blocking_index: _GridIndex,
    level: FloorLevelCandidate,
    config: DiscoveryConfig,
) -> tuple[float, tuple[tuple[float, float], ...], str]:
    center, normal, side_length = _side_center_and_normal(polygon, side_index)
    if side_length <= _EPS:
        return 0.0, (), APPROACH_UNKNOWN
    width = max(0.1, side_length - 2.0 * config.approach_width_inset_m)
    offsets = (-width / 2.0, 0.0, width / 2.0)
    depth_limit = config.approach_max_depth_m
    step = 0.25
    clear = depth_limit
    for offset in offsets:
        origin = (
            center[0] + normal[0] * 0.0 + (-normal[1]) * offset,
            center[1] + normal[1] * 0.0 + normal[0] * offset,
        )
        travelled = 0.0
        while travelled <= depth_limit + _EPS:
            x = origin[0] + normal[0] * travelled
            y = origin[1] + normal[1] * travelled
            if not (
                level.bounds_m[0] - 0.5 <= x <= level.bounds_m[1] + 0.5
                and level.bounds_m[2] - 0.5 <= y <= level.bounds_m[3] + 0.5
            ):
                clear = min(clear, travelled)
                break
            blocked = False
            for position in blocking_index.query((x - 0.5, x + 0.5, y - 0.5, y + 0.5)):
                item = blocking[position]
                if item.footprint_xy_m and _point_polygon_distance(
                    x, y, item.footprint_xy_m
                ) <= config.body_clearance_m + _EPS:
                    blocked = True
                    break
            if blocked:
                clear = min(clear, travelled)
                break
            travelled += step
    clear = min(clear, depth_limit)
    approach_center = (
        center[0] + normal[0] * clear / 2.0,
        center[1] + normal[1] * clear / 2.0,
    )
    polygon_out = _rect_polygon(
        approach_center[0],
        approach_center[1],
        max(clear, 0.1),
        max(width, 0.1),
        math.degrees(math.atan2(normal[1], normal[0])),
    )
    status = (
        APPROACH_CLEAR
        if clear >= config.approach_min_depth_m
        else APPROACH_LIMITED
        if clear > 0.0
        else APPROACH_UNKNOWN
    )
    return clear, polygon_out, status


def _candidate_status(
    supported: Sequence[SideSupport],
    physical: Sequence[SideSupport],
    open_side: Optional[str],
    approach_depth: float,
    unknown_near: Sequence[str],
    config: DiscoveryConfig,
) -> tuple[str, tuple[str, ...], tuple[str, ...]]:
    """Geometric status rules shared by the grid search and the row pass."""

    uncertainty: list[str] = []
    reasons: tuple[str, ...] = ()
    if open_side is None:
        status = CANDIDATE_PARTIAL
    elif (
        len(supported) >= 3
        and physical
        and approach_depth >= config.approach_min_depth_m
    ):
        status = CANDIDATE_DISCOVERED
    elif len(supported) >= 2 and approach_depth >= config.approach_min_depth_m:
        status = CANDIDATE_PARTIAL
        uncertainty.append("boundary support is incomplete")
    elif len(supported) >= 2 and approach_depth >= 1.0:
        status = CANDIDATE_PARTIAL
        uncertainty.append("approach corridor is shorter than the minimum")
    else:
        status = CANDIDATE_REJECTED
        reasons = (
            "fewer than two supported sides or no usable approach corridor",
        )
    if unknown_near and status == CANDIDATE_DISCOVERED:
        status = CANDIDATE_PARTIAL
    return status, tuple(uncertainty), reasons


def _union_intervals(
    intervals: Sequence[tuple[float, float]],
    *,
    gap_m: float = 0.05,
) -> list[tuple[float, float]]:
    ordered = sorted(
        (min(first, second), max(first, second))
        for first, second in intervals
        if max(first, second) - min(first, second) > _EPS
    )
    merged: list[list[float]] = []
    for start, end in ordered:
        if not merged or start > merged[-1][1] + gap_m:
            merged.append([start, end])
        else:
            merged[-1][1] = max(merged[-1][1], end)
    return [(float(start), float(end)) for start, end in merged]


def _intersect_intervals(
    first: Sequence[tuple[float, float]],
    second: Sequence[tuple[float, float]],
    *,
    min_length_m: float = 0.05,
) -> list[tuple[float, float]]:
    overlaps: list[tuple[float, float]] = []
    for a0, a1 in first:
        for b0, b1 in second:
            start, end = max(a0, b0), min(a1, b1)
            if end - start > min_length_m:
                overlaps.append((start, end))
    return overlaps


def _row_level_candidates(
    candidates: Sequence[ParkingCandidate],
    boundary: Sequence[GeometryObject],
    boundary_index: _GridIndex,
    blocking: Sequence[GeometryObject],
    blocking_index: _GridIndex,
    objects: Sequence[GeometryObject],
    level: FloorLevelCandidate,
    config: DiscoveryConfig,
    snapshot_id: str,
) -> list[ParkingCandidate]:
    """Extend a stall candidate to its measured continuous parking row.

    A parking bay can be longer than the vehicle-stall envelope used by the
    grid search. When both long sides of a candidate are measured parallel
    soft boundaries (painted lines / low fixtures), the true bay is the
    continuous span between those boundaries. The grid search otherwise emits
    overlapping stall-sized placements inside that bay, which cannot qualify
    the production identity unambiguously. This pass uses only measured
    boundary segments: it centres the stall width on the measured row midline
    and extends its length to the continuous overlap of the two side lines.
    It never relaxes a support/approach/unknown threshold; the extended
    candidate is re-evaluated with the same rules.
    """

    row_margin = max(3.0, config.bay_width_range_m[1])
    half_search = 3.0
    seen: set[tuple[float, float, float, float, float]] = set()
    rows: list[ParkingCandidate] = []
    side_index_map = {"front": 0, "right": 1, "back": 2, "left": 3}
    cosine = math.cos(math.radians(config.support_angle_tolerance_deg))

    for candidate in candidates:
        if candidate.status == CANDIDATE_REJECTED:
            continue
        if not candidate.polygon_xy_m or candidate.length_m <= 0.0:
            continue
        heading = math.radians(candidate.heading_deg)
        # Cardinal long axes only: the row pass pairs the two long sides.
        long_x = abs(math.cos(heading)) >= abs(math.sin(heading))
        u = (1.0, 0.0) if long_x else (0.0, 1.0)
        n = (0.0, 1.0) if long_x else (-1.0, 0.0)
        center_x, center_y = candidate.center_world_m[:2]
        half_length = 0.5 * candidate.length_m + 2.0

        groups: dict[float, dict[str, Any]] = {}
        for item in boundary:
            aabb = _polygon_aabb(item.footprint_xy_m)
            if (
                aabb[1] < center_x - half_length - row_margin
                or aabb[0] > center_x + half_length + row_margin
                or aabb[3] < center_y - half_length - row_margin
                or aabb[2] > center_y + half_length + row_margin
            ):
                continue
            segment = _support_segment(item)
            if segment is None:
                continue
            (x0, y0), (x1, y1) = segment
            segment_length = math.dist((x0, y0), (x1, y1))
            if segment_length <= 0.3:
                continue
            direction = (
                (x1 - x0) / segment_length,
                (y1 - y0) / segment_length,
            )
            if abs(direction[0] * u[0] + direction[1] * u[1]) < cosine:
                continue
            kind = _support_kind(item, level)
            if kind not in ("SURFACE_MARKING", "LOW_FIXTURE"):
                continue
            offset = (
                (x0 - center_x) * n[0] + (y0 - center_y) * n[1]
            )
            if abs(offset) > row_margin:
                continue
            first = (
                (x0 - center_x) * u[0] + (y0 - center_y) * u[1]
            )
            second = (
                (x1 - center_x) * u[0] + (y1 - center_y) * u[1]
            )
            if max(abs(first), abs(second)) > half_length:
                continue
            key = round(offset, 2)
            group = groups.setdefault(
                key, {"offset": offset, "intervals": []}
            )
            group["intervals"].append((min(first, second), max(first, second)))

        positive = [item for item in groups.values() if item["offset"] > 0.05]
        negative = [item for item in groups.values() if item["offset"] < -0.05]
        best: Optional[tuple[float, dict, dict, tuple[float, float]]] = None
        for positive_group in positive:
            positive_span = _union_intervals(
                positive_group["intervals"]
            )
            for negative_group in negative:
                negative_span = _union_intervals(
                    negative_group["intervals"]
                )
                for start, end in _intersect_intervals(
                    positive_span, negative_span
                ):
                    # The measured row must span the candidate's own centre.
                    if not (start - 0.6 <= 0.0 <= end + 0.6):
                        continue
                    if best is None or end - start > best[0]:
                        best = (
                            end - start,
                            positive_group,
                            negative_group,
                            (start, end),
                        )
        if best is None:
            continue
        row_length, positive_group, negative_group, (start, end) = best
        if row_length < candidate.length_m + 0.5:
            continue
        long_center = 0.5 * (start + end)
        mid_offset = 0.5 * (
            positive_group["offset"] + negative_group["offset"]
        )
        row_center = (
            center_x + u[0] * long_center + n[0] * mid_offset,
            center_y + u[1] * long_center + n[1] * mid_offset,
        )
        row_key = (
            round(row_center[0], 2),
            round(row_center[1], 2),
            round(candidate.heading_deg, 1),
            round(row_length, 2),
            round(candidate.width_m, 2),
        )
        if row_key in seen:
            continue
        seen.add(row_key)

        polygon = _rect_polygon(
            row_center[0],
            row_center[1],
            row_length,
            candidate.width_m,
            candidate.heading_deg,
        )
        supports = _side_supports(
            polygon, boundary_index, boundary, level, config
        )
        supported = [
            item for item in supports if item.support_kind != "OPEN"
        ]
        physical = [
            item
            for item in supported
            if item.support_kind in ("PHYSICAL_STRUCTURE", "DYNAMIC_VEHICLE")
        ]
        open_candidates = [
            item for item in supports if item.support_kind == "OPEN"
        ]
        open_side = (
            None
            if not open_candidates
            else max(open_candidates, key=lambda item: item.distance_m).side
        )
        approach = None
        approach_depth = 0.0
        if open_side is not None:
            side_index = side_index_map[open_side]
            approach_depth, approach_polygon, approach_status = _approach_depth(
                polygon,
                side_index,
                blocking,
                blocking_index,
                level,
                config,
            )
            approach = ApproachRegion(
                side=open_side,
                status=approach_status,
                polygon_xy_m=approach_polygon,
                depth_m=config.approach_max_depth_m,
                width_m=max(
                    0.1,
                    _side_length(polygon, side_index)
                    - 2.0 * config.approach_width_inset_m,
                ),
                clear_depth_m=approach_depth,
                evidence=(
                    "row pass: corridor sampled along the open side",
                ),
                limitations=(
                    "CLEAR_OF_STATIC_GEOMETRY is not FREE or verified drivable",
                ),
            )
        unknown_near = _unknown_near(
            objects,
            level,
            row_center[0],
            row_center[1],
            max(row_length, candidate.width_m) + 1.0,
        )
        status, status_uncertainty, reasons = _candidate_status(
            supported,
            physical,
            open_side,
            approach_depth,
            unknown_near,
            config,
        )
        if status == CANDIDATE_REJECTED:
            continue
        uncertainty: list[str] = []
        if len(physical) < 2:
            uncertainty.append(
                "boundary support is mostly surface markings or low fixtures, "
                "not physical structures"
            )
        uncertainty.extend(status_uncertainty)
        if unknown_near:
            uncertainty.append(
                "unknown geometry near the candidate: "
                + ", ".join(unknown_near[:4])
            )
        score = (
            3.0 * len(supported)
            + 2.0 * len(physical)
            + min(approach_depth, 6.0)
            + (
                1.0
                if row_length <= config.bay_length_range_m[1]
                else 0.0
            )
        )
        rows.append(
            _candidate_record(
                level=level,
                center=row_center,
                heading=candidate.heading_deg,
                length=row_length,
                width=candidate.width_m,
                polygon=polygon,
                status=status,
                supports=supports,
                approach=approach,
                approach_depth=approach_depth,
                boundary_ids=tuple(
                    sorted(
                        {
                            object_id
                            for item in supported
                            for object_id in item.object_ids
                        }
                    )
                ),
                score=score,
                evidence=(
                    "row extension from measured parallel boundaries",
                    f"row_length_m={row_length:.3f}",
                    f"supported_sides={len(supported)}",
                    f"physical_supports={len(physical)}",
                    f"approach_depth_m={approach_depth:.2f}",
                ),
                uncertainty=tuple(uncertainty),
                reasons=reasons,
                snapshot_id=snapshot_id,
            )
        )
    return rows


def _discover_candidates(
    objects: Sequence[GeometryObject],
    level: FloorLevelCandidate,
    config: DiscoveryConfig,
    snapshot_id: str,
) -> tuple[ParkingCandidate, ...]:
    ground, blocking, boundary = _ground_and_blocking(objects, level)
    if not ground or not boundary:
        return ()
    origin, nx, ny, resolution = _grid_for_level(ground, blocking, level, config)
    if nx == 0 or ny == 0:
        return ()

    blocking_index = _GridIndex(cell_size=2.0)
    for position, item in enumerate(blocking):
        blocking_index.add(position, _polygon_aabb(item.footprint_xy_m))
    boundary_index = _GridIndex(cell_size=2.0)
    for position, item in enumerate(boundary):
        boundary_index.add(position, _polygon_aabb(item.footprint_xy_m))

    covered = [False] * (nx * ny)
    for item in ground:
        _mark_polygon_cells(
            covered, nx, ny, origin, resolution, item.footprint_xy_m, clearance=0.1
        )
    blocked = [False] * (nx * ny)
    for item in blocking:
        _mark_polygon_cells(
            blocked,
            nx,
            ny,
            origin,
            resolution,
            item.footprint_xy_m,
            clearance=config.body_clearance_m,
        )
    boundary_cells = [False] * (nx * ny)
    boundary_clearance = max(0.05, resolution * 0.5)
    for item in boundary:
        _mark_polygon_cells(
            boundary_cells,
            nx,
            ny,
            origin,
            resolution,
            item.footprint_xy_m,
            clearance=boundary_clearance,
        )
    blocked_distance = _bfs_distance(blocked, nx, ny, resolution)
    boundary_distance = _bfs_distance(boundary_cells, nx, ny, resolution)

    footprint = PARKING_FOOTPRINT
    base_length = max(
        config.bay_length_range_m[0], footprint.length + 0.4
    )
    base_width = max(config.bay_width_range_m[0], footprint.width + 0.5)
    base_length = min(base_length, config.bay_length_range_m[1])
    base_width = min(base_width, config.bay_width_range_m[1])
    sizes = (
        (base_length, base_width),
        (
            min(config.bay_length_range_m[1], base_length + 0.6),
            min(config.bay_width_range_m[1], base_width + 0.3),
        ),
    )
    half_width = base_width / 2.0
    min_center_distance = half_width + config.body_clearance_m
    max_center_distance = half_width + config.support_margin_m + 0.5

    centers: list[tuple[float, float]] = []
    for iy in range(1, ny - 1, config.center_step_cells):
        for ix in range(1, nx - 1, config.center_step_cells):
            index = iy * nx + ix
            if not covered[index] or blocked[index]:
                continue
            if blocked_distance[index] < min_center_distance:
                continue
            if not (min_center_distance <= boundary_distance[index] <= max_center_distance):
                continue
            centers.append(_cell_center(origin, resolution, ix, iy))
    if len(centers) > config.max_center_samples:
        stride = max(1, len(centers) // config.max_center_samples + 1)
        centers = centers[::stride][: config.max_center_samples]

    accepted: list[ParkingCandidate] = []
    rejected: list[ParkingCandidate] = []
    for center_x, center_y in centers:
        for heading in (0.0, 90.0, 45.0, 135.0):
            for length, width in sizes:
                polygon = _rect_polygon(center_x, center_y, length, width, heading)
                poly_aabb = _polygon_aabb(polygon)
                expanded = _rect_polygon(
                    center_x,
                    center_y,
                    length + 2.0 * config.body_clearance_m,
                    width + 2.0 * config.body_clearance_m,
                    heading,
                )
                nearby_blocking = blocking_index.query(
                    (
                        poly_aabb[0] - config.body_clearance_m,
                        poly_aabb[1] + config.body_clearance_m,
                        poly_aabb[2] - config.body_clearance_m,
                        poly_aabb[3] + config.body_clearance_m,
                    )
                )
                intersects = any(
                    _polygons_intersect(expanded, blocking[position].footprint_xy_m)
                    for position in nearby_blocking
                )
                if intersects:
                    if len(rejected) < config.max_rejected_candidates * 2:
                        rejected.append(
                            _candidate_record(
                                level=level,
                                center=(center_x, center_y),
                                heading=heading,
                                length=length,
                                width=width,
                                polygon=polygon,
                                status=CANDIDATE_REJECTED,
                                supports=(),
                                approach=None,
                                approach_depth=0.0,
                                boundary_ids=(),
                                score=0.0,
                                evidence=("rectangle tested against static geometry",),
                                uncertainty=(),
                                reasons=("bay rectangle intersects static geometry",),
                                snapshot_id=snapshot_id,
                            )
                        )
                    continue
                if not (
                    level.bounds_m[0] - 0.75 <= poly_aabb[0]
                    and poly_aabb[1] <= level.bounds_m[1] + 0.75
                    and level.bounds_m[2] - 0.75 <= poly_aabb[2]
                    and poly_aabb[3] <= level.bounds_m[3] + 0.75
                ):
                    continue
                supports = _side_supports(
                    polygon, boundary_index, boundary, level, config
                )
                supported = [item for item in supports if item.support_kind != "OPEN"]
                physical = [
                    item
                    for item in supported
                    if item.support_kind in ("PHYSICAL_STRUCTURE", "DYNAMIC_VEHICLE")
                ]
                uncertainty: list[str] = []
                # Only physical structures enclose a bay. A painted line or a
                # low fixture is a soft boundary: the vehicle can cross it, so
                # the side remains usable as an approach direction.
                physical_sides = {item.side for item in physical}
                soft_sides = [
                    item for item in supports if item.side not in physical_sides
                ]
                if soft_sides:
                    truly_open = [
                        item for item in soft_sides if item.support_kind == "OPEN"
                    ]
                    open_candidates = truly_open or soft_sides
                    open_side = max(
                        open_candidates, key=lambda item: item.distance_m
                    ).side
                    soft_boundary = next(
                        (
                            item
                            for item in supports
                            if item.side == open_side and item.support_kind != "OPEN"
                        ),
                        None,
                    )
                    if soft_boundary is not None:
                        uncertainty.append(
                            "approach side has a "
                            f"{soft_boundary.support_kind} boundary; entry crosses a "
                            "soft boundary, not a physical opening"
                        )
                else:
                    open_side = None
                    uncertainty.append(
                        "enclosed on all sides by physical structures; no open "
                        "approach side"
                    )
                side_index_map = {"front": 0, "right": 1, "back": 2, "left": 3}
                approach = None
                approach_depth = 0.0
                if open_side is not None:
                    clear, approach_poly, approach_status = _approach_depth(
                        polygon,
                        side_index_map[open_side],
                        blocking,
                        blocking_index,
                        level,
                        config,
                    )
                    approach_depth = clear
                    approach = ApproachRegion(
                        side=open_side,
                        status=approach_status,
                        polygon_xy_m=approach_poly,
                        depth_m=config.approach_max_depth_m,
                        width_m=max(0.1, _side_length(polygon, side_index_map[open_side]) - 2.0 * config.approach_width_inset_m),
                        clear_depth_m=clear,
                        evidence=(
                            "corridor sampled along the open side",
                            "clear depth is to the first sampled static blocking geometry or the level bound",
                        ),
                        limitations=(
                            "CLEAR_OF_STATIC_GEOMETRY is not FREE or verified drivable",
                        ),
                    )
                if len(physical) < 2:
                    uncertainty.append(
                        "boundary support is mostly surface markings or low fixtures, "
                        "not physical structures"
                    )
                unknown_near = _unknown_near(
                    objects, level, center_x, center_y, max(length, width) + 1.0
                )
                if unknown_near:
                    uncertainty.append(
                        "unknown geometry near the candidate: "
                        + ", ".join(unknown_near[:4])
                    )
                status, status_uncertainty, reasons = _candidate_status(
                    supported,
                    physical,
                    open_side,
                    approach_depth,
                    unknown_near,
                    config,
                )
                uncertainty.extend(status_uncertainty)
                score = (
                    3.0 * len(supported)
                    + 2.0 * len(physical)
                    + min(approach_depth, 6.0)
                    + (1.0 if length <= config.bay_length_range_m[1] else 0.0)
                )
                record = _candidate_record(
                    level=level,
                    center=(center_x, center_y),
                    heading=heading,
                    length=length,
                    width=width,
                    polygon=polygon,
                    status=status,
                    supports=supports,
                    approach=approach,
                    approach_depth=approach_depth,
                    boundary_ids=tuple(
                        sorted({oid for item in supported for oid in item.object_ids})
                    ),
                    score=score,
                    evidence=(
                        f"supported_sides={len(supported)}",
                        f"physical_supports={len(physical)}",
                        f"approach_depth_m={approach_depth:.2f}",
                    ),
                    uncertainty=tuple(uncertainty),
                    reasons=reasons,
                    snapshot_id=snapshot_id,
                )
                if status == CANDIDATE_REJECTED:
                    if len(rejected) < config.max_rejected_candidates * 2:
                        rejected.append(record)
                else:
                    accepted.append(record)

    row_candidates = _row_level_candidates(
        accepted,
        boundary,
        boundary_index,
        blocking,
        blocking_index,
        objects,
        level,
        config,
        snapshot_id,
    )
    accepted.extend(row_candidates)
    accepted = _nms(accepted, config)
    rejected.sort(key=lambda item: item.score, reverse=True)
    rejected = rejected[: config.max_rejected_candidates]
    combined = accepted + rejected
    combined.sort(
        key=lambda item: (
            {CANDIDATE_DISCOVERED: 0, CANDIDATE_PARTIAL: 1, CANDIDATE_REJECTED: 2}.get(
                item.status, 3
            ),
            -item.score,
            item.candidate_id,
        )
    )
    return tuple(combined[: config.max_candidates])


def _side_length(polygon: Sequence[Sequence[float]], side_index: int) -> float:
    start = polygon[side_index]
    end = polygon[(side_index + 1) % len(polygon)]
    return math.hypot(end[0] - start[0], end[1] - start[1])


def _unknown_near(
    objects: Sequence[GeometryObject],
    level: FloorLevelCandidate,
    x: float,
    y: float,
    radius: float,
) -> list[str]:
    found = []
    for item in objects:
        classification = item.classification_for_level(level.level_id)
        if classification is None or classification.geometry_class != CLASS_UNKNOWN:
            continue
        if item.world_location is None:
            continue
        if math.hypot(item.world_location.x - x, item.world_location.y - y) <= radius:
            found.append(item.geometry_id)
    return found


def _candidate_record(
    *,
    level: FloorLevelCandidate,
    center: tuple[float, float],
    heading: float,
    length: float,
    width: float,
    polygon: Sequence[Sequence[float]],
    status: str,
    supports: Sequence[SideSupport],
    approach: Optional[ApproachRegion],
    approach_depth: float,
    boundary_ids: Sequence[str],
    score: float,
    evidence: Sequence[str],
    uncertainty: Sequence[str],
    reasons: Sequence[str],
    snapshot_id: str,
) -> ParkingCandidate:
    supported = [item for item in supports if item.support_kind != "OPEN"]
    physical = [
        item for item in supported
        if item.support_kind in ("PHYSICAL_STRUCTURE", "DYNAMIC_VEHICLE")
    ]
    candidate_id = (
        f"cand:{level.level_id}:{int(round(center[0] * 100))}:"
        f"{int(round(center[1] * 100))}:h{int(round(heading))}:"
        f"l{int(round(length * 100))}x{int(round(width * 100))}"
    )
    return ParkingCandidate(
        candidate_id=candidate_id,
        level_id=level.level_id,
        level_z_m=level.z_m,
        status=status,
        center_world_m=(center[0], center[1], level.z_m),
        heading_deg=heading,
        length_m=length,
        width_m=width,
        polygon_xy_m=tuple((float(point[0]), float(point[1])) for point in polygon),
        supported_sides=tuple(supports),
        supported_side_count=len(supported),
        physical_support_count=len(physical),
        open_side=approach.side if approach is not None else None,
        approach=approach,
        approach_depth_m=approach_depth,
        boundary_object_ids=tuple(boundary_ids),
        source_snapshot_id=snapshot_id,
        score=score,
        evidence=tuple(evidence),
        uncertainty=tuple(uncertainty),
        rejection_reasons=tuple(reasons),
    )


def _polygon_iou_like(first: Sequence[Sequence[float]], second: Sequence[Sequence[float]]) -> float:
    """Cheap overlap proxy: AABB intersection over union."""

    ax0, ax1, ay0, ay1 = _polygon_aabb(first)
    bx0, bx1, by0, by1 = _polygon_aabb(second)
    ix0, ix1 = max(ax0, bx0), min(ax1, bx1)
    iy0, iy1 = max(ay0, by0), min(ay1, by1)
    if ix1 <= ix0 or iy1 <= iy0:
        return 0.0
    intersection = (ix1 - ix0) * (iy1 - iy0)
    union = (
        (ax1 - ax0) * (ay1 - ay0)
        + (bx1 - bx0) * (by1 - by0)
        - intersection
    )
    return intersection / union if union > 0.0 else 0.0


def _nms(
    candidates: Sequence[ParkingCandidate], config: DiscoveryConfig
) -> list[ParkingCandidate]:
    ordered = sorted(candidates, key=lambda item: (-item.score, item.candidate_id))
    kept: list[ParkingCandidate] = []
    for candidate in ordered:
        suppress = False
        for other in kept:
            distance = math.hypot(
                candidate.center_world_m[0] - other.center_world_m[0],
                candidate.center_world_m[1] - other.center_world_m[1],
            )
            heading_delta = abs(_wrap_deg(candidate.heading_deg - other.heading_deg))
            if distance < 1.2 and heading_delta < 20.0:
                suppress = True
                break
            if _polygon_iou_like(candidate.polygon_xy_m, other.polygon_xy_m) > 0.35:
                suppress = True
                break
        if not suppress:
            kept.append(candidate)
        if len(kept) >= config.max_candidates:
            break
    return kept


# --------------------------------------------------------------------------- #
# Reconstruction entry point
# --------------------------------------------------------------------------- #


def reconstruct_scene_geometry(
    snapshot: SceneSnapshot,
    *,
    config: Optional[DiscoveryConfig] = None,
    discover_candidates: bool = True,
    source_snapshot_path: Optional[str] = None,
) -> SceneGeometryModel:
    """Build the complete scene-geometry model from one snapshot."""

    if not isinstance(snapshot, SceneSnapshot):
        raise TypeError("snapshot must be a SceneSnapshot")
    cfg = config or DiscoveryConfig()
    objects = _build_geometry_objects(snapshot)
    floor_levels = _detect_floor_levels(objects, cfg)
    objects = _classify_objects(objects, floor_levels, cfg)
    dominant = floor_levels[0] if floor_levels else None
    ego_association, ego_level_id = _associate_ego(snapshot.ego_state, floor_levels)
    relations = _build_relations(objects, cfg)

    regions: list[SpatialRegion] = []
    candidates: list[ParkingCandidate] = []
    if discover_candidates and floor_levels:
        for level in floor_levels:
            regions.extend(_discover_regions(objects, level, cfg))
            candidates.extend(
                _discover_candidates(objects, level, cfg, snapshot.snapshot_id)
            )
    candidates.sort(
        key=lambda item: (
            {CANDIDATE_DISCOVERED: 0, CANDIDATE_PARTIAL: 1, CANDIDATE_REJECTED: 2,
             CANDIDATE_UNKNOWN: 3}.get(item.status, 4),
            -item.score,
            item.candidate_id,
        )
    )

    limitations = [
        "objects are world-space bounding-box envelopes, not collision meshes",
        "open regions and approaches mean no static box was observed; they are "
        "not FREE, VACANT or verified drivable space",
        "candidates are geometric evidence only; they are not occupancy decisions "
        "or verified parking targets and do not enter a Kernel execution path",
        "surface markings and low fixtures are boundary evidence, not full-height obstacles",
    ]
    if not snapshot.ego_state.available:
        limitations.append(
            "snapshot has no live ego; ego floor-level association is UNKNOWN"
        )
    if not floor_levels:
        limitations.append(
            "no floor-level candidate was detected from flat ground-like objects"
        )
    if len(floor_levels) > 1:
        limitations.append(
            "multiple flat levels detected; floor/ceiling ambiguity keeps the "
            "dominant level a candidate, not a confirmed floor"
        )
    if floor_levels:
        limitations.append(
            "dominant floor = the level with the most flat ground-like support "
            "objects; without an ego association it is not a confirmed floor"
        )
    if snapshot.road_topology.topology_segment_count in (0, None):
        limitations.append(
            "CARLA map topology is empty or unavailable; road/lane data was not "
            "used for geometry discovery"
        )
    if not candidates:
        limitations.append(
            "no parking candidate met the conservative geometric conditions"
        )
    if any(
        item.status != GEOMETRY_COMPLETE for item in objects
    ):
        limitations.append(
            "one or more objects have UNKNOWN/PARTIAL geometry; nearby candidates "
            "are downgraded"
        )

    model_status = MODEL_COMPLETE
    if not objects or not floor_levels:
        model_status = MODEL_INCOMPLETE
    elif (
        snapshot.ego_state.available is False
        or ego_association != EGO_LEVEL_ASSOCIATED
        or dominant is None
        or any(item.status != GEOMETRY_COMPLETE for item in objects)
        or not any(item.status == CANDIDATE_DISCOVERED for item in candidates)
    ):
        model_status = MODEL_PARTIAL

    stamp = snapshot.timestamp_utc
    model_id = f"scene-geometry-{snapshot.snapshot_id}"
    payload_for_hash = {
        "snapshot_id": snapshot.snapshot_id,
        "config": cfg.to_metadata(),
        "object_count": len(objects),
        "level_ids": [level.level_id for level in floor_levels],
    }
    config_hash = hashlib.sha256(
        json.dumps(payload_for_hash, sort_keys=True).encode("utf-8")
    ).hexdigest()
    provenance = {
        "generator": "vln.carla.scene_geometry.reconstruct_scene_geometry",
        "generator_version": SCENE_GEOMETRY_SCHEMA_VERSION,
        "source_snapshot_id": snapshot.snapshot_id,
        "source_snapshot_path": source_snapshot_path,
        "source_snapshot_timestamp_utc": snapshot.timestamp_utc,
        "source_snapshot_world_identity": dict(snapshot.world_identity),
        "source_snapshot_collection_status": snapshot.collection_status.overall,
        "config_hash": config_hash,
        "read_only": True,
        "spawned_actors": 0,
        "vehicle_motion_executed": False,
        "parking_session_created": False,
        "kernel_motion_authorized": False,
        "taichu_invoked": False,
        "bay_specific_inputs": False,
        "notes": [
            "derived only from the SceneSnapshot; no bay03/bay11 coordinate or "
            "configured start pose is used",
        ],
    }
    return SceneGeometryModel(
        model_id=model_id,
        schema_version=SCENE_GEOMETRY_SCHEMA_VERSION,
        snapshot_id=snapshot.snapshot_id,
        timestamp_utc=stamp,
        coordinate_frame=snapshot.coordinate_frame,
        world_identity=dict(snapshot.world_identity),
        units=dict(snapshot.units),
        vehicle_footprint=PARKING_FOOTPRINT.to_metadata(),
        discovery_config=cfg.to_metadata(),
        floor_levels=floor_levels,
        dominant_level_id=dominant.level_id if dominant is not None else None,
        ego_level_association=ego_association,
        ego_level_id=ego_level_id,
        objects=objects,
        relations=relations,
        regions=tuple(regions),
        candidates=tuple(candidates),
        model_status=model_status,
        source_provenance=provenance,
        limitations=tuple(limitations),
    )


# --------------------------------------------------------------------------- #
# Downstream adapters
# --------------------------------------------------------------------------- #


def to_scene_objects(
    model: SceneGeometryModel, *, level_id: Optional[str] = None
) -> tuple:
    """Rebuild existing ``SceneObject`` records for the Geometry Probe.

    ``level_id`` restricts the list to objects classified at one floor level;
    without it every reconstructed object is returned.
    """

    from vln.carla.north_corridor_inventory import SceneObject

    objects = []
    for item in model.objects:
        if not item.has_geometry:
            continue
        if level_id is not None:
            classification = item.classification_for_level(level_id)
            if classification is None or classification.geometry_class == CLASS_OTHER_LEVEL:
                continue
        objects.append(
            SceneObject(
                object_id=item.geometry_id,
                name=item.name,
                object_type=item.kind,
                source_api=item.source_api,
                transform_location=item.world_location or item.world_box.center,
                transform_rotation=item.world_rotation or Rotation(),
                transform_scale=None,
                local_box=None,
                world_box=item.world_box,
                collision_enabled=None,
                collision_note=(
                    "world box from the scene snapshot; envelope, not a collision mesh"
                ),
                is_alive=True,
                physics_control_available=None,
            )
        )
    return tuple(objects)


def to_unknown_obstacles(
    model: SceneGeometryModel, *, level_id: Optional[str] = None
) -> tuple:
    """Expose body-band objects as UNKNOWN obstacles for joint planning.

    ``level_id`` restricts the result to objects that block at that floor
    level; without it an object that blocks at any level is included once.
    """

    from vln.carla.north_strip_w6_reassessment import Obstacle

    records = []
    for item in model.objects:
        if item.world_box is None:
            continue
        blocking_levels = {
            classification.level_id
            for classification in item.level_classifications
            if classification.blocks_vehicle_body is True
        }
        if not blocking_levels:
            continue
        if level_id is not None and level_id not in blocking_levels:
            continue
        box = item.world_box
        if box.non_volumetric:
            continue
        x_span, y_span = box.x_span, box.y_span
        if x_span[0] >= x_span[1] or y_span[0] >= y_span[1]:
            continue
        rotation = item.world_rotation or Rotation()
        level_note = (
            f"level {level_id}" if level_id is not None else
            f"levels {sorted(blocking_levels)}"
        )
        records.append(
            Obstacle(
                object_id=item.geometry_id,
                name=item.name,
                x_span_m=x_span,
                y_span_m=y_span,
                z_span_m=box.z_span,
                status="UNKNOWN_OBSTACLE",
                source_path=f"scene_geometry:{model.model_id}",
                source_pointer=f"/objects/{item.geometry_id}",
                ray_confirmed=False,
                bbox_rotation_deg=(rotation.yaw_deg, rotation.pitch_deg, rotation.roll_deg),
                note=(
                    f"reconstructed snapshot geometry at {level_note}; occupancy "
                    "UNKNOWN and no ray confirmation; "
                    f"bbox_rotation_deg order is {BBOX_ROTATION_ORDER}"
                ),
            )
        )
    records.sort(key=lambda item: item.object_id)
    return tuple(records)


def to_scene_bounds(model: SceneGeometryModel) -> dict:
    return {
        "snapshot_id": model.snapshot_id,
        "coordinate_frame": model.coordinate_frame,
        "dominant_level_id": model.dominant_level_id,
        "ego_level_association": model.ego_level_association,
        "ego_level_id": model.ego_level_id,
        "floor_levels": [item.to_metadata() for item in model.floor_levels],
        "structural_objects": [
            item.to_metadata()
            for item in model.objects
            if any(
                classification.geometry_class
                in (CLASS_WALL, CLASS_COLUMN, CLASS_STRUCTURE, CLASS_LOW_OBSTACLE)
                for classification in item.level_classifications
            )
        ],
        "regions": [item.to_metadata() for item in model.regions],
        "limitations": list(model.limitations),
    }


def to_planning_payload(model: SceneGeometryModel) -> dict:
    """Source-preserving hand-off for AB-03-02 / AB-03-03."""

    discovered = [
        item for item in model.candidates if item.status == CANDIDATE_DISCOVERED
    ]
    partial = [
        item for item in model.candidates if item.status == CANDIDATE_PARTIAL
    ]
    rejected = [
        item for item in model.candidates if item.status == CANDIDATE_REJECTED
    ]
    counts_by_level: dict[str, dict[str, int]] = {}
    for level in model.floor_levels:
        rows = [item for item in model.candidates if item.level_id == level.level_id]
        counts_by_level[level.level_id] = {
            "discovered": sum(1 for item in rows if item.status == CANDIDATE_DISCOVERED),
            "partial": sum(1 for item in rows if item.status == CANDIDATE_PARTIAL),
            "rejected": sum(1 for item in rows if item.status == CANDIDATE_REJECTED),
            "unknown": sum(1 for item in rows if item.status == CANDIDATE_UNKNOWN),
        }
    actor_ids = {
        item.geometry_id for item in model.objects if item.source_kind == "ACTOR"
    }
    dominant_obstacles = to_unknown_obstacles(
        model, level_id=model.dominant_level_id
    )
    static_obstacles = [
        item for item in dominant_obstacles if item.object_id not in actor_ids
    ]
    dynamic_obstacles = [
        item for item in to_unknown_obstacles(model) if item.object_id in actor_ids
    ]
    return {
        "model_id": model.model_id,
        "schema_version": model.schema_version,
        "snapshot_id": model.snapshot_id,
        "timestamp_utc": model.timestamp_utc,
        "coordinate_frame": model.coordinate_frame,
        "units": dict(model.units),
        "rotation_order": {
            "snapshot_rotation_deg": SNAPSHOT_ROTATION_ORDER,
            "obstacle_bbox_rotation_deg": BBOX_ROTATION_ORDER,
            "note": (
                "snapshot boxes store [pitch, yaw, roll]; Obstacle adapters "
                "convert to the existing consumer's [yaw, pitch, roll]"
            ),
        },
        "world_identity": dict(model.world_identity),
        "vehicle_footprint": dict(model.vehicle_footprint),
        "floor_levels": [item.to_metadata() for item in model.floor_levels],
        "dominant_level_id": model.dominant_level_id,
        "ego_level_association": model.ego_level_association,
        "ego_level_id": model.ego_level_id,
        "geometry_summary": {
            "object_count": len(model.objects),
            "relation_count": len(model.relations),
            "region_count": len(model.regions),
            "candidate_count": len(model.candidates),
            "discovered_count": len(discovered),
            "partial_count": len(partial),
            "rejected_count": len(rejected),
            "unknown_count": sum(
                1 for item in model.candidates if item.status == CANDIDATE_UNKNOWN
            ),
            "by_level": counts_by_level,
            "static_obstacles_dominant_level": len(static_obstacles),
            "static_obstacles_all_levels": len(to_unknown_obstacles(model)),
            "dynamic_obstacles": len(dynamic_obstacles),
        },
        "regions": [item.to_metadata() for item in model.regions],
        "candidates_discovered": [item.to_metadata() for item in discovered],
        "candidates_partial": [item.to_metadata() for item in partial],
        "candidates_rejected": [item.to_metadata() for item in rejected],
        "static_obstacles_unknown_dominant_level": [
            item.to_metadata() for item in static_obstacles
        ],
        "dynamic_obstacles_unknown": [
            item.to_metadata() for item in dynamic_obstacles
        ],
        "obstacle_status_note": (
            "all obstacles are UNKNOWN_OBSTACLE with ray_confirmed=False; they "
            "are snapshot geometry, not occupancy evidence and not a safety gate"
        ),
        "candidate_status_note": (
            "DISCOVERED/PARTIAL/REJECTED are geometric statuses; none is FREE, "
            "VACANT, a verified parking target or an executable maneuver"
        ),
        "provenance": dict(model.source_provenance),
        "limitations": list(model.limitations),
    }
