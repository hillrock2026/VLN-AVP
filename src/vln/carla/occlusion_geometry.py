"""Geometric line-of-sight visibility for a parking bay.

CAP-10B-01B treated a 2D bounding-box overlap between an adjacent vehicle's
projection and the target ROI as partial occlusion. That conflates three
different facts:

* **physical intrusion** - the neighbour's 3D footprint intersects the bay;
* **projected overlap** - their image bounding boxes overlap;
* **visual occlusion** - the neighbour actually blocks the line of sight from
  the camera to the bay's occupancy-critical region.

This module measures the third fact from measured CARLA geometry. The bay is
resampled as four layers:

* ``surface``   - the painted floor polygon;
* ``critical``  - the occupancy-critical interior (floor plus a low band,
  inset from the painted boundary);
* ``boundary``  - the painted-boundary band (edge only);
* ``upper``     - the volume above the low band.

Every sample is projected and the segment from the camera to the sample is
tested against each measured occluder cuboid with an exact slab test. Ratios
are computed per region, so an adjacent car that only projects over the ROI
but does not hide the bay interior no longer invalidates a VACANT observation.

The method is geometric, not pixel-level: CARLA RGB frames carry no depth, so
this module never claims pixel-accurate occlusion. It reports exact ray tests
against measured cuboids; unknown occluder geometry is reported separately so
the caller can keep the conservative ``UNKNOWN`` semantics.

Pure Python and dependency-free, like the other ``vln.carla`` geometry helpers.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from .parking_entities import CameraPose, project_point

__all__ = [
    "OCCLUSION_METHOD_GEOMETRIC_LOS",
    "REGION_SURFACE",
    "REGION_CRITICAL",
    "REGION_BOUNDARY",
    "REGION_UPPER",
    "OccluderBox",
    "RegionVisibility",
    "LocalOcclusionAssessment",
    "segment_intersects_box",
    "sample_polygon_grid",
    "convex_hull",
    "point_in_polygon",
    "distance_to_polygon_boundary",
    "assess_local_occlusion",
]

OCCLUSION_METHOD_GEOMETRIC_LOS = "geometric_line_of_sight_v1"

REGION_SURFACE = "surface"
REGION_CRITICAL = "critical"
REGION_BOUNDARY = "boundary"
REGION_UPPER = "upper"

DEFAULT_SAMPLE_SPACING_M = 0.25
DEFAULT_BOUNDARY_DEPTH_M = 0.35
DEFAULT_CRITICAL_Z_OFFSETS = (0.05, 0.45, 0.85)
DEFAULT_UPPER_Z_OFFSETS = (1.15, 1.65)
DEFAULT_VOLUME_HEIGHT_M = 2.2
SURFACE_Z_OFFSET_M = 0.05

_EPS = 1e-9


def _dot(
    first: tuple[float, float, float], second: tuple[float, float, float]
) -> float:
    return first[0] * second[0] + first[1] * second[1] + first[2] * second[2]


def _cross(
    first: tuple[float, float, float], second: tuple[float, float, float]
) -> tuple[float, float, float]:
    return (
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    )


def _finite_tuple(
    values: Sequence[float], length: int, name: str
) -> tuple[float, ...]:
    if len(values) != length:
        raise ValueError(f"{name} must have {length} values")
    result = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in result):
        raise ValueError(f"{name} values must be finite")
    return result


def point_in_polygon(
    polygon: Sequence[tuple[float, float]], x: float, y: float
) -> bool:
    """Ray-casting point-in-polygon test (boundary membership is inclusive)."""

    inside = False
    count = len(polygon)
    for index in range(count):
        x0, y0 = polygon[index]
        x1, y1 = polygon[(index + 1) % count]
        if (y0 > y) != (y1 > y):
            cross_x = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
            if x < cross_x:
                inside = not inside
    return inside


def _distance_to_segment(
    px: float,
    py: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> float:
    dx = bx - ax
    dy = by - ay
    if abs(dx) < _EPS and abs(dy) < _EPS:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def distance_to_polygon_boundary(
    polygon: Sequence[tuple[float, float]], x: float, y: float
) -> float:
    """Shortest distance from a point to the polygon's painted edge."""

    return min(
        _distance_to_segment(
            x, y, polygon[index][0], polygon[index][1],
            polygon[(index + 1) % len(polygon)][0],
            polygon[(index + 1) % len(polygon)][1],
        )
        for index in range(len(polygon))
    )


def sample_polygon_grid(
    polygon: Sequence[tuple[float, float]],
    *,
    z: float,
    spacing_m: float = DEFAULT_SAMPLE_SPACING_M,
) -> tuple[tuple[float, float, float], ...]:
    """Deterministic interior grid over a polygon at one height."""

    if len(polygon) < 3:
        raise ValueError("polygon must have at least three points")
    if not math.isfinite(z):
        raise ValueError("z must be finite")
    if not math.isfinite(spacing_m) or spacing_m <= 0.0:
        raise ValueError("spacing_m must be positive and finite")
    xs = [float(point[0]) for point in polygon]
    ys = [float(point[1]) for point in polygon]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    samples: list[tuple[float, float, float]] = []
    rows = max(1, int(math.ceil((max_y - min_y) / spacing_m)))
    columns = max(1, int(math.ceil((max_x - min_x) / spacing_m)))
    for row in range(rows):
        y = min_y + (row + 0.5) * (max_y - min_y) / rows
        for column in range(columns):
            x = min_x + (column + 0.5) * (max_x - min_x) / columns
            if point_in_polygon(polygon, x, y):
                samples.append((x, y, float(z)))
    return tuple(samples)


def convex_hull(
    points: Sequence[tuple[float, float]],
) -> tuple[tuple[float, float], ...]:
    """Monotonic-chain convex hull, used to mask a region in the image."""

    unique = sorted({(float(x), float(y)) for x, y in points})
    if len(unique) < 3:
        return tuple(unique)

    def _cross2(
        origin: tuple[float, float],
        first: tuple[float, float],
        second: tuple[float, float],
    ) -> float:
        return (first[0] - origin[0]) * (second[1] - origin[1]) - (
            first[1] - origin[1]
        ) * (second[0] - origin[0])

    lower: list[tuple[float, float]] = []
    for point in unique:
        while len(lower) >= 2 and _cross2(lower[-2], lower[-1], point) <= 0.0:
            lower.pop()
        lower.append(point)
    upper: list[tuple[float, float]] = []
    for point in reversed(unique):
        while len(upper) >= 2 and _cross2(upper[-2], upper[-1], point) <= 0.0:
            upper.pop()
        upper.append(point)
    hull = lower[:-1] + upper[:-1]
    return tuple(hull) if len(hull) >= 3 else tuple(unique)


@dataclass(frozen=True)
class OccluderBox:
    """A measured vehicle cuboid in world coordinates."""

    actor_id: int
    role_name: str
    type_id: str
    center: tuple[float, float, float]
    axes: tuple[
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
    ]
    half_extents: tuple[float, float, float]
    corners: tuple[tuple[float, float, float], ...]
    footprint: tuple[tuple[float, float], ...]
    distance_m: float
    z_min: float
    z_max: float

    def __post_init__(self) -> None:
        _finite_tuple(self.center, 3, "center")
        _finite_tuple(self.half_extents, 3, "half_extents")
        if not all(value > 0.0 for value in self.half_extents):
            raise ValueError("half_extents must be positive")
        if len(self.axes) != 3:
            raise ValueError("axes must contain three vectors")
        for axis in self.axes:
            _finite_tuple(axis, 3, "axis")
        if len(self.corners) != 8:
            raise ValueError("corners must contain eight world points")
        if len(self.footprint) != 4:
            raise ValueError("footprint must contain four world points")
        if not (math.isfinite(self.distance_m) and self.distance_m >= 0.0):
            raise ValueError("distance_m must be non-negative and finite")
        if not (math.isfinite(self.z_min) and math.isfinite(self.z_max)):
            raise ValueError("z_min/z_max must be finite")
        if self.z_max < self.z_min:
            raise ValueError("z_max must not be below z_min")

    @classmethod
    def from_pose(
        cls,
        *,
        actor_id: int,
        role_name: str,
        type_id: str,
        center: tuple[float, float, float],
        yaw_deg: float,
        pitch_deg: float = 0.0,
        roll_deg: float = 0.0,
        half_extents: tuple[float, float, float],
        distance_m: float,
    ) -> "OccluderBox":
        """Build the cuboid from a CARLA transform and bounding-box extent."""

        pose = CameraPose(
            x=float(center[0]),
            y=float(center[1]),
            z=float(center[2]),
            yaw_deg=float(yaw_deg),
            pitch_deg=float(pitch_deg),
            roll_deg=float(roll_deg),
        )
        forward, right, up = pose.basis()
        axes = (forward, right, up)
        half = _finite_tuple(half_extents, 3, "half_extents")
        if not all(value > 0.0 for value in half):
            raise ValueError("half_extents must be positive")
        corners = []
        footprint = []
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                for sz in (-1.0, 1.0):
                    corners.append(
                        (
                            pose.x + sx * half[0] * forward[0]
                            + sy * half[1] * right[0]
                            + sz * half[2] * up[0],
                            pose.y + sx * half[0] * forward[1]
                            + sy * half[1] * right[1]
                            + sz * half[2] * up[1],
                            pose.z + sx * half[0] * forward[2]
                            + sy * half[1] * right[2]
                            + sz * half[2] * up[2],
                        )
                    )
        for sx, sy in ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)):
            footprint.append(
                (
                    pose.x + sx * half[0] * forward[0]
                    + sy * half[1] * right[0],
                    pose.y + sx * half[0] * forward[1]
                    + sy * half[1] * right[1],
                )
            )
        zs = [corner[2] for corner in corners]
        return cls(
            actor_id=int(actor_id),
            role_name=role_name,
            type_id=type_id,
            center=(pose.x, pose.y, pose.z),
            axes=axes,
            half_extents=half,
            corners=tuple(corners),
            footprint=tuple(footprint),
            distance_m=float(distance_m),
            z_min=min(zs),
            z_max=max(zs),
        )

    def to_metadata(self) -> dict:
        return {
            "actor_id": self.actor_id,
            "role_name": self.role_name,
            "type_id": self.type_id,
            "center": [round(value, 4) for value in self.center],
            "half_extents": [round(value, 4) for value in self.half_extents],
            "z_min": round(self.z_min, 4),
            "z_max": round(self.z_max, 4),
            "distance_m": round(self.distance_m, 3),
        }


def segment_intersects_box(
    start: tuple[float, float, float],
    end: tuple[float, float, float],
    box: OccluderBox,
) -> bool:
    """Exact segment/cuboid intersection in the box's local frame.

    ``start`` is the camera and ``end`` the target sample; only the part of the
    segment between them is tested, so an occluder behind the target never
    counts.
    """

    t_min = 0.0
    t_max = 1.0
    delta = (
        end[0] - start[0],
        end[1] - start[1],
        end[2] - start[2],
    )
    for axis_index in range(3):
        axis = box.axes[axis_index]
        half = box.half_extents[axis_index]
        origin = _dot(
            (
                start[0] - box.center[0],
                start[1] - box.center[1],
                start[2] - box.center[2],
            ),
            axis,
        )
        direction = _dot(delta, axis)
        if abs(direction) < _EPS:
            if origin < -half - _EPS or origin > half + _EPS:
                return False
            continue
        first = (-half - origin) / direction
        second = (half - origin) / direction
        if first > second:
            first, second = second, first
        t_min = max(t_min, first)
        t_max = min(t_max, second)
        if t_min > t_max:
            return False
    return t_max > _EPS and t_min < 1.0 - _EPS


@dataclass(frozen=True)
class RegionVisibility:
    """Per-region observability of one bay layer in one camera view."""

    name: str
    sample_count: int
    in_frame_count: int
    occluded_count: int
    visible_count: int
    out_of_frame_count: int
    occluded_ratio: float
    visible_ratio: float
    image_hull: tuple[tuple[float, float], ...] = ()
    image_bbox: Optional[tuple[float, float, float, float]] = None
    occluder_hits: Mapping[str, int] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not (math.isfinite(self.occluded_ratio) and 0.0 <= self.occluded_ratio <= 1.0):
            raise ValueError("occluded_ratio must be in [0, 1]")
        if not (math.isfinite(self.visible_ratio) and 0.0 <= self.visible_ratio <= 1.0):
            raise ValueError("visible_ratio must be in [0, 1]")

    def to_metadata(self) -> dict:
        return {
            "name": self.name,
            "sample_count": self.sample_count,
            "in_frame_count": self.in_frame_count,
            "occluded_count": self.occluded_count,
            "visible_count": self.visible_count,
            "out_of_frame_count": self.out_of_frame_count,
            "occluded_ratio": round(self.occluded_ratio, 6),
            "visible_ratio": round(self.visible_ratio, 6),
            "image_hull": [
                [round(point[0], 2), round(point[1], 2)]
                for point in self.image_hull
            ],
            "image_bbox": (
                [round(value, 2) for value in self.image_bbox]
                if self.image_bbox is not None
                else None
            ),
            "occluder_hits": {
                key: int(value) for key, value in self.occluder_hits.items()
            },
        }


@dataclass(frozen=True)
class LocalOcclusionAssessment:
    """Measured visibility of one target bay from one camera pose."""

    method: str
    floor_z: float
    volume_height_m: float
    sample_spacing_m: float
    boundary_depth_m: float
    camera_distance_m: float
    regions: Mapping[str, RegionVisibility]
    occluders: tuple[OccluderBox, ...]
    occluder_unknown: bool
    geometric_uncertainty: Mapping[str, Any]

    @property
    def verified(self) -> bool:
        return self.method == OCCLUSION_METHOD_GEOMETRIC_LOS and not self.occluder_unknown

    @property
    def critical_occluded_ratio(self) -> float:
        return self.regions[REGION_CRITICAL].occluded_ratio

    @property
    def boundary_occluded_ratio(self) -> float:
        return self.regions[REGION_BOUNDARY].occluded_ratio

    @property
    def surface_occluded_ratio(self) -> float:
        return self.regions[REGION_SURFACE].occluded_ratio

    @property
    def upper_occluded_ratio(self) -> float:
        return self.regions[REGION_UPPER].occluded_ratio

    def to_metadata(self) -> dict:
        return {
            "method": self.method,
            "verified": self.verified,
            "floor_z": round(self.floor_z, 4),
            "volume_height_m": round(self.volume_height_m, 3),
            "sample_spacing_m": self.sample_spacing_m,
            "boundary_depth_m": self.boundary_depth_m,
            "camera_distance_m": round(self.camera_distance_m, 3),
            "critical_occluded_ratio": round(self.critical_occluded_ratio, 6),
            "boundary_occluded_ratio": round(self.boundary_occluded_ratio, 6),
            "surface_occluded_ratio": round(self.surface_occluded_ratio, 6),
            "upper_occluded_ratio": round(self.upper_occluded_ratio, 6),
            "occluder_unknown": self.occluder_unknown,
            "occluders": [box.to_metadata() for box in self.occluders],
            "geometric_uncertainty": dict(self.geometric_uncertainty),
            "regions": {
                name: region.to_metadata() for name, region in self.regions.items()
            },
        }


class _RegionAccumulator:
    def __init__(self, name: str) -> None:
        self.name = name
        self.sample_count = 0
        self.in_frame_count = 0
        self.occluded_count = 0
        self.visible_count = 0
        self.out_of_frame_count = 0
        self.visible_points: list[tuple[float, float]] = []
        self.occluder_hits: dict[str, int] = {}

    def add(
        self,
        *,
        in_frame: bool,
        projected: Optional[tuple[float, float, float]],
        hit_actor_ids: Sequence[int],
    ) -> None:
        self.sample_count += 1
        if not in_frame or projected is None:
            self.out_of_frame_count += 1
            return
        self.in_frame_count += 1
        if hit_actor_ids:
            self.occluded_count += 1
            for actor_id in hit_actor_ids:
                key = str(actor_id)
                self.occluder_hits[key] = self.occluder_hits.get(key, 0) + 1
        else:
            self.visible_count += 1
            self.visible_points.append((projected[0], projected[1]))

    def finish(self) -> RegionVisibility:
        occluded_ratio = (
            self.occluded_count / self.in_frame_count
            if self.in_frame_count
            else 1.0
        )
        visible_ratio = (
            self.visible_count / self.in_frame_count
            if self.in_frame_count
            else 0.0
        )
        hull = convex_hull(self.visible_points)
        bbox = None
        if self.visible_points:
            us = [point[0] for point in self.visible_points]
            vs = [point[1] for point in self.visible_points]
            bbox = (min(us), min(vs), max(us), max(vs))
        return RegionVisibility(
            name=self.name,
            sample_count=self.sample_count,
            in_frame_count=self.in_frame_count,
            occluded_count=self.occluded_count,
            visible_count=self.visible_count,
            out_of_frame_count=self.out_of_frame_count,
            occluded_ratio=occluded_ratio,
            visible_ratio=visible_ratio,
            image_hull=hull,
            image_bbox=bbox,
            occluder_hits=dict(self.occluder_hits),
        )


def _classify_sample(
    *,
    pose: CameraPose,
    sample: tuple[float, float, float],
    occluders: Sequence[OccluderBox],
    fov_deg: float,
    width: int,
    height: int,
) -> tuple[bool, Optional[tuple[float, float, float]], tuple[int, ...]]:
    projected = project_point(
        pose, sample, fov_deg=fov_deg, width=width, height=height
    )
    in_frame = bool(
        projected is not None
        and 0.0 <= projected[0] < width
        and 0.0 <= projected[1] < height
    )
    if not in_frame:
        return False, projected, ()
    hits = tuple(
        box.actor_id
        for box in occluders
        if segment_intersects_box((pose.x, pose.y, pose.z), sample, box)
    )
    return True, projected, hits


def assess_local_occlusion(
    *,
    camera_pose: CameraPose,
    polygon: Sequence[tuple[float, float]],
    floor_z: float,
    fov_deg: float,
    width: int,
    height: int,
    occluders: Sequence[OccluderBox] = (),
    volume_height_m: float = DEFAULT_VOLUME_HEIGHT_M,
    sample_spacing_m: float = DEFAULT_SAMPLE_SPACING_M,
    boundary_depth_m: float = DEFAULT_BOUNDARY_DEPTH_M,
    critical_z_offsets: Sequence[float] = DEFAULT_CRITICAL_Z_OFFSETS,
    upper_z_offsets: Sequence[float] = DEFAULT_UPPER_Z_OFFSETS,
    occluder_unknown: bool = False,
) -> LocalOcclusionAssessment:
    """Measure the bay's per-region visibility from one real camera pose.

    ``critical`` is the occupancy-critical interior (inset by
    ``boundary_depth_m``); ``boundary`` is the painted-edge band. The split is
    what lets a rendered bbox overlap be distinguished from real occlusion of
    the area that decides occupancy.
    """

    if len(polygon) < 3:
        raise ValueError("polygon must have at least three points")
    if not math.isfinite(floor_z):
        raise ValueError("floor_z must be finite")
    if type(width) is not int or type(height) is not int or width < 1 or height < 1:
        raise ValueError("width and height must be positive integers")
    if not math.isfinite(volume_height_m) or volume_height_m <= 0.0:
        raise ValueError("volume_height_m must be positive and finite")
    if not math.isfinite(sample_spacing_m) or sample_spacing_m <= 0.0:
        raise ValueError("sample_spacing_m must be positive and finite")
    if not math.isfinite(boundary_depth_m) or boundary_depth_m <= 0.0:
        raise ValueError("boundary_depth_m must be positive and finite")
    for offsets, name in (
        (critical_z_offsets, "critical_z_offsets"),
        (upper_z_offsets, "upper_z_offsets"),
    ):
        if not offsets:
            raise ValueError(f"{name} must not be empty")
        for value in offsets:
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} values must be positive and finite")

    center_x = sum(point[0] for point in polygon) / len(polygon)
    center_y = sum(point[1] for point in polygon) / len(polygon)
    camera_distance = math.hypot(camera_pose.x - center_x, camera_pose.y - center_y)

    surface = _RegionAccumulator(REGION_SURFACE)
    critical = _RegionAccumulator(REGION_CRITICAL)
    boundary = _RegionAccumulator(REGION_BOUNDARY)
    upper = _RegionAccumulator(REGION_UPPER)
    unprojectable = 0
    out_of_frame = 0
    total_samples = 0

    surface_samples = sample_polygon_grid(
        polygon, z=floor_z + SURFACE_Z_OFFSET_M, spacing_m=sample_spacing_m
    )
    for sample in surface_samples:
        in_frame, projected, hits = _classify_sample(
            pose=camera_pose,
            sample=sample,
            occluders=occluders,
            fov_deg=fov_deg,
            width=width,
            height=height,
        )
        surface.add(in_frame=in_frame, projected=projected, hit_actor_ids=hits)
        total_samples += 1
        if projected is None:
            unprojectable += 1
        elif not in_frame:
            out_of_frame += 1

    for offset in critical_z_offsets:
        for sample in sample_polygon_grid(
            polygon, z=floor_z + offset, spacing_m=sample_spacing_m
        ):
            in_frame, projected, hits = _classify_sample(
                pose=camera_pose,
                sample=sample,
                occluders=occluders,
                fov_deg=fov_deg,
                width=width,
                height=height,
            )
            distance = distance_to_polygon_boundary(polygon, sample[0], sample[1])
            target = boundary if distance <= boundary_depth_m else critical
            target.add(in_frame=in_frame, projected=projected, hit_actor_ids=hits)
            total_samples += 1
            if projected is None:
                unprojectable += 1
            elif not in_frame:
                out_of_frame += 1

    for offset in upper_z_offsets:
        if offset >= volume_height_m:
            continue
        for sample in sample_polygon_grid(
            polygon, z=floor_z + offset, spacing_m=sample_spacing_m
        ):
            in_frame, projected, hits = _classify_sample(
                pose=camera_pose,
                sample=sample,
                occluders=occluders,
                fov_deg=fov_deg,
                width=width,
                height=height,
            )
            upper.add(in_frame=in_frame, projected=projected, hit_actor_ids=hits)
            total_samples += 1
            if projected is None:
                unprojectable += 1
            elif not in_frame:
                out_of_frame += 1

    uncertainty = {
        "total_samples": total_samples,
        "unprojectable_samples": unprojectable,
        "out_of_frame_samples": out_of_frame,
        "camera_inside_bay": point_in_polygon(
            polygon, camera_pose.x, camera_pose.y
        ),
        "method_is_pixel_level": False,
        "notes": (
            "ray tests use measured cuboids; RGB frames provide no depth, so "
            "thin or unmodelled obstacles remain outside this measurement"
        ),
    }
    return LocalOcclusionAssessment(
        method=OCCLUSION_METHOD_GEOMETRIC_LOS,
        floor_z=floor_z,
        volume_height_m=volume_height_m,
        sample_spacing_m=sample_spacing_m,
        boundary_depth_m=boundary_depth_m,
        camera_distance_m=camera_distance,
        regions={
            REGION_SURFACE: surface.finish(),
            REGION_CRITICAL: critical.finish(),
            REGION_BOUNDARY: boundary.finish(),
            REGION_UPPER: upper.finish(),
        },
        occluders=tuple(occluders),
        occluder_unknown=bool(occluder_unknown),
        geometric_uncertainty=uncertainty,
    )
