"""CAP-15-02-02: directional usable region for measured bay geometry.

The legacy usability assessment is axis-aligned: it rejects diagonal boundary
segments and reduces every region to an AABB. This module computes a
direction-specific convex centre region from the measured polygon and boundary
segments using half-plane clipping and the vehicle footprint support function,
then filters candidate centres by the measured occupancy grid.

Nothing here promotes geometry to production readiness. A computable region is
reported with ``production_ready=False``; the caller still needs a verified
boundary, a legal measured entry face, clear occupancy and the existing
production gates.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    SearchInputs,
)
from vln.carla.parking_geometry import (
    Footprint,
    point_in_polygon,
    point_to_segment_distance,
    segment_to_segment_distance,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BayGeometry,
    BoundarySpec,
    EntryDirection,
)
from vln.carla.target_slot_usability import (
    PAINTED_BOUNDARY_CLEARANCE_M,
    PHYSICAL_OBSTACLE_CLEARANCE_M,
)

__all__ = [
    "DirectionalUsableRegion",
    "RegionClearanceCheck",
    "assess_directional_usable_region",
]

_EPS = 1e-9
_CENTER_STEP_M = 0.10
_STAGING_STEP_M = 0.05
_MAX_STAGING_POSES = 2000

_STATUS_FEASIBLE = "FEASIBLE_CANDIDATE"
_STATUS_GEOMETRY_ONLY = "FEASIBLE_GEOMETRY_ONLY"
_STATUS_UNRESOLVED = "UNRESOLVED"
_STATUS_INFEASIBLE = "INFEASIBLE"


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _dot(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _unit(ax: float, ay: float) -> tuple[float, float]:
    length = math.hypot(ax, ay)
    if length <= _EPS:
        raise ValueError("cannot normalise a zero-length vector")
    return (ax / length, ay / length)


def _polygon_area(polygon: Sequence[tuple[float, float]]) -> float:
    area = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        area += x0 * y1 - x1 * y0
    return 0.5 * area


def _point_in_or_on_polygon(
    x: float, y: float, polygon: Sequence[tuple[float, float]]
) -> bool:
    if point_in_polygon(x, y, polygon):
        return True
    for index, start in enumerate(polygon):
        end = polygon[(index + 1) % len(polygon)]
        if point_to_segment_distance(x, y, start[0], start[1], end[0], end[1]) <= 1e-6:
            return True
    return False


def _convex_hull(
    points: Sequence[tuple[float, float]],
) -> tuple[tuple[float, float], ...]:
    unique = sorted({(round(x, 6), round(y, 6)) for x, y in points})
    if len(unique) <= 2:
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


def _aabb(
    polygon: Sequence[tuple[float, float]],
) -> Optional[tuple[float, float, float, float]]:
    if not polygon:
        return None
    xs = [point[0] for point in polygon]
    ys = [point[1] for point in polygon]
    return (min(xs), max(xs), min(ys), max(ys))


def _support(
    footprint: Footprint,
    heading_rad: float,
    normal: tuple[float, float],
) -> float:
    forward = (math.cos(heading_rad), math.sin(heading_rad))
    lateral = (-math.sin(heading_rad), math.cos(heading_rad))
    return footprint.half_length * abs(_dot(forward, normal)) + (
        footprint.half_width * abs(_dot(lateral, normal))
    )


def _clip_half_plane(
    polygon: Sequence[tuple[float, float]],
    normal: tuple[float, float],
    offset: float,
) -> tuple[tuple[float, float], ...]:
    """Keep the part of a convex polygon with ``dot(normal, p) >= offset``."""

    if not polygon:
        return ()
    result: list[tuple[float, float]] = []
    count = len(polygon)
    for index in range(count):
        current = polygon[index]
        following = polygon[(index + 1) % count]
        current_value = _dot(normal, current) - offset
        following_value = _dot(normal, following) - offset
        if current_value >= -_EPS:
            result.append(current)
        if (current_value > _EPS and following_value < -_EPS) or (
            current_value < -_EPS and following_value > _EPS
        ):
            denominator = current_value - following_value
            if abs(denominator) > _EPS:
                t = current_value / denominator
                result.append(
                    (
                        current[0] + (following[0] - current[0]) * t,
                        current[1] + (following[1] - current[1]) * t,
                    )
                )
    return tuple(result)


@dataclass(frozen=True)
class RegionClearanceCheck:
    """One measured constraint that shaped the region."""

    constraint_id: str
    source: str
    kind: str
    required_m: float
    verified: bool
    note: str = ""

    def to_metadata(self) -> dict:
        return {
            "constraint_id": self.constraint_id,
            "source": self.source,
            "kind": self.kind,
            "required_m": round(self.required_m, 6),
            "verified": self.verified,
            "note": self.note,
        }


@dataclass(frozen=True)
class DirectionalUsableRegion:
    """Direction-specific centre/staging region with explicit evidence state."""

    direction_id: str
    entry_heading_rad: float
    status: str
    center_region: tuple[tuple[float, float], ...]
    center_aabb: Optional[tuple[float, float, float, float]]
    staging_region: tuple[tuple[float, float], ...]
    staging_aabb: Optional[tuple[float, float, float, float]]
    staging_poses: tuple[tuple[float, float, float], ...]
    staging_keys: frozenset[tuple[float, float]] = frozenset()
    clearance_checks: tuple[RegionClearanceCheck, ...] = ()
    unverified_constraint_ids: tuple[str, ...] = ()
    unknown_occupancy: bool = False
    outside_coverage: bool = False
    occupancy_checked: bool = False
    blockers: tuple[str, ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)
    production_ready: bool = False
    #: Search-space diagnostics: samples rejected because they were UNKNOWN /
    #: OCCUPIED or outside coverage.  They are *not* the selected region.
    search_blockers: tuple[str, ...] = ()
    #: True only when a pose inside the selected centre/staging region is
    #: unknown/occupied.  By construction the selected poses passed the
    #: footprint occupancy check, so these stay False; the search diagnostics
    #: above keep the rejected samples auditable.
    selected_region_unknown: bool = False
    selected_region_outside: bool = False

    def staging_contains(self, x: float, y: float, heading_rad: float) -> bool:
        if abs(math.remainder(heading_rad - self.entry_heading_rad, 2.0 * math.pi)) > 1e-5:
            return False
        return (round(float(x), 4), round(float(y), 4)) in self.staging_keys

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.directional_usable_region.v1",
            "direction_id": self.direction_id,
            "entry_heading_deg": round(
                math.degrees(self.entry_heading_rad), 6
            ),
            "status": self.status,
            "center_region": [
                [round(x, 6), round(y, 6)] for x, y in self.center_region
            ],
            "center_aabb_m": (
                None
                if self.center_aabb is None
                else {
                    "x_m": [round(self.center_aabb[0], 6), round(self.center_aabb[1], 6)],
                    "y_m": [round(self.center_aabb[2], 6), round(self.center_aabb[3], 6)],
                }
            ),
            "staging_region": [
                [round(x, 6), round(y, 6)] for x, y in self.staging_region
            ],
            "staging_aabb_m": (
                None
                if self.staging_aabb is None
                else {
                    "x_m": [round(self.staging_aabb[0], 6), round(self.staging_aabb[1], 6)],
                    "y_m": [round(self.staging_aabb[2], 6), round(self.staging_aabb[3], 6)],
                }
            ),
            "staging_pose_count": len(self.staging_poses),
            "clearance_checks": [
                item.to_metadata() for item in self.clearance_checks
            ],
            "unverified_constraint_ids": list(self.unverified_constraint_ids),
            "unknown_occupancy": self.unknown_occupancy,
            "outside_coverage": self.outside_coverage,
            "occupancy_checked": self.occupancy_checked,
            "blockers": list(self.blockers),
            "search_blockers": list(self.search_blockers),
            "selected_region_unknown": self.selected_region_unknown,
            "selected_region_outside": self.selected_region_outside,
            "production_ready": self.production_ready,
            "provenance": dict(self.provenance),
        }


def _boundary_required(boundary: BoundarySpec) -> tuple[float, bool]:
    if boundary.kind == BOUNDARY_PAINTED:
        return PAINTED_BOUNDARY_CLEARANCE_M, True
    if boundary.kind == BOUNDARY_COLLISION:
        return PHYSICAL_OBSTACLE_CLEARANCE_M, True
    return PHYSICAL_OBSTACLE_CLEARANCE_M, False


def _footprint_segment_clearance(
    x: float,
    y: float,
    heading_rad: float,
    footprint: Footprint,
    start: tuple[float, float],
    end: tuple[float, float],
) -> float:
    corners = footprint.corners(x, y, heading_rad)
    best = math.inf
    for index in range(4):
        a = corners[index]
        b = corners[(index + 1) % 4]
        distance = segment_to_segment_distance(
            a[0], a[1], b[0], b[1], start[0], start[1], end[0], end[1]
        )
        best = min(best, distance)
    return best


def _occupancy_status(
    inputs: Optional[SearchInputs],
    x: float,
    y: float,
    heading_rad: float,
) -> tuple[str, bool]:
    """Return (status, outside) for one pose; UNKNOWN is not clear."""

    if inputs is None:
        return "NOT_CHECKED", False
    cells = intersected_cells(inputs, x, y, heading_rad)
    if cells is None:
        return "OUTSIDE", True
    if any(status == STATUS_KNOWN for _ix, _iy, status in cells):
        return "OCCUPIED", False
    if any(status == STATUS_UNKNOWN for _ix, _iy, status in cells):
        return "UNKNOWN", False
    return "CLEAR", False


def assess_directional_usable_region(
    bay: BayGeometry,
    direction: EntryDirection,
    *,
    inputs: Optional[SearchInputs] = None,
    footprint: Optional[Footprint] = None,
    obstacle_polygons: Sequence[Sequence[tuple[float, float]]] = (),
    center_step_m: float = _CENTER_STEP_M,
    staging_step_m: float = _STAGING_STEP_M,
) -> DirectionalUsableRegion:
    """Compute the centre and staging regions for one measured entry face."""

    if not isinstance(bay, BayGeometry):
        raise TypeError("bay must be a BayGeometry")
    if not isinstance(direction, EntryDirection):
        raise TypeError("direction must be an EntryDirection")
    footprint = footprint or bay.footprint
    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    center_step_m = _finite(center_step_m, "center_step_m")
    staging_step_m = _finite(staging_step_m, "staging_step_m")
    if center_step_m <= 0.0 or staging_step_m <= 0.0:
        raise ValueError("sampling steps must be positive")

    heading = direction.entry_heading_rad
    blockers: list[str] = list(direction.reasons)
    unverified: list[str] = []
    checks: list[RegionClearanceCheck] = []
    constraints: list[tuple[tuple[float, float], float]] = []
    if not direction.legal:
        blockers.append("direction_not_legal")
    if not bay.verified_boundary:
        blockers.append("bay_boundary_not_verified")

    # Measured slot polygon edges: the vehicle footprint must stay inside.
    polygon = tuple((float(x), float(y)) for x, y in bay.slot_polygon)
    if len(polygon) < 3 or abs(_polygon_area(polygon)) <= _EPS:
        blockers.append("slot_polygon_invalid")
        polygon = ()
    else:
        for index in range(len(polygon)):
            start = polygon[index]
            end = polygon[(index + 1) % len(polygon)]
            normal = _normal_for(start, end, bay.center_xy)
            if normal is None:
                blockers.append(f"polygon_edge_ambiguous_side:{index}")
                continue
            support = _support(footprint, heading, normal)
            constraints.append(
                (normal, _dot(normal, start) + support)
            )

    # Measured boundaries add their painted/physical clearance semantics.
    for boundary in bay.boundary_segments:
        normal = _normal_for(boundary.start, boundary.end, bay.center_xy)
        if normal is None:
            blockers.append(f"boundary_ambiguous_side:{boundary.edge_id}")
            continue
        required, verified = _boundary_required(boundary)
        support = _support(footprint, heading, normal)
        constraints.append((normal, _dot(normal, boundary.start) + required + support))
        checks.append(
            RegionClearanceCheck(
                constraint_id=boundary.edge_id,
                source=boundary.source,
                kind=boundary.kind,
                required_m=required,
                verified=verified,
                note="measured boundary",
            )
        )
        if not verified:
            unverified.append(boundary.edge_id)

    # Wheel stops constrain the vehicle on the bay-centre side of the stop line.
    for index, stop in enumerate(bay.wheel_stops):
        normal = _normal_for(stop.start, stop.end, bay.center_xy)
        if normal is None:
            blockers.append(f"wheel_stop_ambiguous_side:{index}")
            continue
        support = _support(footprint, heading, normal)
        constraints.append(
            (
                normal,
                _dot(normal, stop.start)
                + PHYSICAL_OBSTACLE_CLEARANCE_M
                + support,
            )
        )
        checks.append(
            RegionClearanceCheck(
                constraint_id=f"wheel_stop:{index}",
                source="WHEEL_STOP",
                kind="wheel_stop",
                required_m=PHYSICAL_OBSTACLE_CLEARANCE_M,
                verified=True,
                note="measured wheel stop face nearest the bay centre",
            )
        )

    # Optional convex obstacle polygons: the face nearest the bay centre.
    for index, obstacle in enumerate(obstacle_polygons):
        points = tuple((float(p[0]), float(p[1])) for p in obstacle)
        if len(points) < 3:
            continue
        nearest = min(
            range(len(points)),
            key=lambda i: math.dist(
                (
                    0.5 * (points[i][0] + points[(i + 1) % len(points)][0]),
                    0.5 * (points[i][1] + points[(i + 1) % len(points)][1]),
                ),
                bay.center_xy,
            ),
        )
        start = points[nearest]
        end = points[(nearest + 1) % len(points)]
        normal = _normal_for(start, end, bay.center_xy)
        if normal is None:
            continue
        support = _support(footprint, heading, normal)
        constraints.append(
            (
                normal,
                _dot(normal, start)
                + PHYSICAL_OBSTACLE_CLEARANCE_M
                + support,
            )
        )
        checks.append(
            RegionClearanceCheck(
                constraint_id=f"obstacle:{index}",
                source="OBSTACLE_POLYGON",
                kind="obstacle",
                required_m=PHYSICAL_OBSTACLE_CLEARANCE_M,
                verified=True,
                note="obstacle face nearest the bay centre",
            )
        )

    # Clip a large rectangle by every measured half-plane.
    margin = footprint.half_length + footprint.half_width + 5.0
    aabb = _aabb(polygon) if polygon else None
    if aabb is None:
        blockers.append("no_slot_polygon")
        clipped: tuple[tuple[float, float], ...] = ()
    else:
        clipped = (
            (aabb[0] - margin, aabb[2] - margin),
            (aabb[1] + margin, aabb[2] - margin),
            (aabb[1] + margin, aabb[3] + margin),
            (aabb[0] - margin, aabb[3] + margin),
        )
        for normal, offset in constraints:
            clipped = _clip_half_plane(clipped, normal, offset)
            if len(clipped) < 3:
                blockers.append("usable_region_empty")
                break
    if len(clipped) < 3:
        return _empty_region(
            direction,
            heading,
            checks,
            unverified,
            blockers,
            inputs is not None,
        )

    # Sample centres inside the clipped region and filter by footprint/occupancy.
    region_aabb = _aabb(clipped)
    assert region_aabb is not None
    x = region_aabb[0]
    valid_centres: list[tuple[float, float]] = []
    unknown = False
    outside = False
    while x <= region_aabb[1] + _EPS:
        y = region_aabb[2]
        while y <= region_aabb[3] + _EPS:
            if _point_in_or_on_polygon(x, y, clipped):
                if _centre_valid(
                    bay,
                    direction,
                    footprint,
                    inputs,
                    obstacle_polygons,
                    x,
                    y,
                ):
                    valid_centres.append((x, y))
                else:
                    status, is_outside = _occupancy_status(
                        inputs, x, y, heading
                    )
                    unknown = unknown or status == "UNKNOWN" or status == "OCCUPIED"
                    outside = outside or is_outside
            y += center_step_m
        x += center_step_m
    search_blockers: list[str] = []
    if unknown:
        search_blockers.append("occupancy_unknown_or_occupied_poses_rejected")
    if outside:
        search_blockers.append("occupancy_outside_coverage_poses_rejected")

    center_region = _convex_hull(valid_centres)
    if len(center_region) < 3:
        blockers.append("no_valid_centre_pose")
    center_aabb = _aabb(center_region)

    # Staging poses along the approach side, using the same acceptance grid as
    # the production Entry derivation (standoff ± longitudinal, 5 laterals).
    staging_poses: list[tuple[float, float, float]] = []
    keys: set[tuple[float, float]] = set()
    lateral_values = (
        -bay.tolerances.lateral_m,
        -0.5 * bay.tolerances.lateral_m,
        0.0,
        0.5 * bay.tolerances.lateral_m,
        bay.tolerances.lateral_m,
    )
    longitudinal = bay.tolerances.longitudinal_m
    approach = (-math.cos(heading), -math.sin(heading))
    lateral_axis = bay.lateral
    standoff = 0.10
    while standoff <= 2.90 + _EPS:
        for offset in (-longitudinal, 0.0, longitudinal):
            value = standoff + offset
            if value <= 0.0:
                continue
            for lateral in lateral_values:
                px = (
                    direction.mouth_xy[0]
                    + approach[0] * value
                    + lateral_axis[0] * lateral
                )
                py = (
                    direction.mouth_xy[1]
                    + approach[1] * value
                    + lateral_axis[1] * lateral
                )
                if not _staging_valid(
                    bay,
                    footprint,
                    inputs,
                    obstacle_polygons,
                    px,
                    py,
                    heading,
                    mouth_boundary=direction.boundary,
                ):
                    continue
                key = (round(px, 4), round(py, 4))
                if key in keys:
                    continue
                keys.add(key)
                if len(staging_poses) < _MAX_STAGING_POSES:
                    staging_poses.append((px, py, heading))
        standoff += staging_step_m
    staging_region = _convex_hull([(p[0], p[1]) for p in staging_poses])
    staging_aabb = _aabb(staging_region)

    status = _STATUS_FEASIBLE
    if not direction.legal or len(center_region) < 3 or not staging_poses:
        status = _STATUS_INFEASIBLE
    elif (
        direction.unverified
        or unverified
        or not bay.verified_boundary
        or blockers
    ):
        status = _STATUS_UNRESOLVED
    elif inputs is None:
        status = _STATUS_GEOMETRY_ONLY

    return DirectionalUsableRegion(
        direction_id=direction.direction_id,
        entry_heading_rad=heading,
        status=status,
        center_region=center_region,
        center_aabb=center_aabb,
        staging_region=staging_region,
        staging_aabb=staging_aabb,
        staging_poses=tuple(staging_poses),
        staging_keys=frozenset(keys),
        clearance_checks=tuple(checks),
        unverified_constraint_ids=tuple(dict.fromkeys(unverified)),
        unknown_occupancy=unknown,
        outside_coverage=outside,
        occupancy_checked=inputs is not None,
        blockers=tuple(dict.fromkeys(blockers)),
        search_blockers=tuple(dict.fromkeys(search_blockers)),
        selected_region_unknown=False,
        selected_region_outside=False,
        provenance={
            "assessment": "vln.carla.directional_usability",
            "center_step_m": center_step_m,
            "staging_step_m": staging_step_m,
            "half_plane_count": len(constraints),
            "valid_center_count": len(valid_centres),
            "search_unknown_poses_rejected": unknown,
            "search_outside_poses_rejected": outside,
            "footprint": footprint.to_metadata(),
            "direction_face_status": direction.face_status,
            "direction_mouth_segment": (
                None
                if direction.mouth_segment is None
                else [
                    [round(v, 6) for v in direction.mouth_segment[0]],
                    [round(v, 6) for v in direction.mouth_segment[1]],
                ]
            ),
        },
        production_ready=False,
    )


def _normal_for(
    start: tuple[float, float],
    end: tuple[float, float],
    toward: tuple[float, float],
) -> Optional[tuple[float, float]]:
    try:
        direction = _unit(end[0] - start[0], end[1] - start[1])
    except ValueError:
        return None
    normal = (-direction[1], direction[0])
    midpoint = (0.5 * (start[0] + end[0]), 0.5 * (start[1] + end[1]))
    if _dot(normal, (toward[0] - midpoint[0], toward[1] - midpoint[1])) < 0.0:
        normal = (-normal[0], -normal[1])
    if abs(_dot(normal, (toward[0] - midpoint[0], toward[1] - midpoint[1]))) <= _EPS:
        return None
    return normal


def _centre_valid(
    bay: BayGeometry,
    direction: EntryDirection,
    footprint: Footprint,
    inputs: Optional[SearchInputs],
    obstacles: Sequence[Sequence[tuple[float, float]]],
    x: float,
    y: float,
) -> bool:
    heading = direction.entry_heading_rad
    if not all(
        _point_in_or_on_polygon(px, py, bay.slot_polygon)
        for px, py in footprint.corners(x, y, heading)
    ):
        return False
    for boundary in bay.boundary_segments:
        required, _verified = _boundary_required(boundary)
        if (
            _footprint_segment_clearance(
                x, y, heading, footprint, boundary.start, boundary.end
            )
            < required - _EPS
        ):
            return False
    for stop in bay.wheel_stops:
        if (
            _footprint_segment_clearance(
                x, y, heading, footprint, stop.start, stop.end
            )
            < PHYSICAL_OBSTACLE_CLEARANCE_M - _EPS
        ):
            return False
    for obstacle in obstacles:
        points = tuple((float(p[0]), float(p[1])) for p in obstacle)
        if len(points) < 3:
            continue
        for index in range(len(points)):
            if (
                _footprint_segment_clearance(
                    x,
                    y,
                    heading,
                    footprint,
                    points[index],
                    points[(index + 1) % len(points)],
                )
                < PHYSICAL_OBSTACLE_CLEARANCE_M - _EPS
            ):
                return False
    status, _outside = _occupancy_status(inputs, x, y, heading)
    return status in ("CLEAR", "NOT_CHECKED")


def _staging_valid(
    bay: BayGeometry,
    footprint: Footprint,
    inputs: Optional[SearchInputs],
    obstacles: Sequence[Sequence[tuple[float, float]]],
    x: float,
    y: float,
    heading: float,
    *,
    mouth_boundary: Optional[BoundarySpec] = None,
) -> bool:
    for boundary in bay.boundary_segments:
        # The vehicle is expected to cross a painted/visual mouth line during
        # entry; that line constrains the final parked footprint, not the
        # staging pose outside it. A collision mouth never reaches this point
        # because the direction is already illegal.
        if (
            mouth_boundary is not None
            and boundary.edge_id == mouth_boundary.edge_id
            and boundary.kind != BOUNDARY_COLLISION
        ):
            continue
        required, _verified = _boundary_required(boundary)
        if (
            _footprint_segment_clearance(
                x, y, heading, footprint, boundary.start, boundary.end
            )
            < required - _EPS
        ):
            return False
    for stop in bay.wheel_stops:
        if (
            _footprint_segment_clearance(
                x, y, heading, footprint, stop.start, stop.end
            )
            < PHYSICAL_OBSTACLE_CLEARANCE_M - _EPS
        ):
            return False
    for obstacle in obstacles:
        points = tuple((float(p[0]), float(p[1])) for p in obstacle)
        if len(points) < 3:
            continue
        for index in range(len(points)):
            if (
                _footprint_segment_clearance(
                    x,
                    y,
                    heading,
                    footprint,
                    points[index],
                    points[(index + 1) % len(points)],
                )
                < PHYSICAL_OBSTACLE_CLEARANCE_M - _EPS
            ):
                return False
    status, _outside = _occupancy_status(inputs, x, y, heading)
    return status in ("CLEAR", "NOT_CHECKED")


def _empty_region(
    direction: EntryDirection,
    heading: float,
    checks: Sequence[RegionClearanceCheck],
    unverified: Sequence[str],
    blockers: Sequence[str],
    occupancy_checked: bool,
) -> DirectionalUsableRegion:
    return DirectionalUsableRegion(
        direction_id=direction.direction_id,
        entry_heading_rad=heading,
        status=_STATUS_INFEASIBLE,
        center_region=(),
        center_aabb=None,
        staging_region=(),
        staging_aabb=None,
        staging_poses=(),
        staging_keys=frozenset(),
        clearance_checks=tuple(checks),
        unverified_constraint_ids=tuple(dict.fromkeys(unverified)),
        unknown_occupancy=False,
        outside_coverage=False,
        occupancy_checked=occupancy_checked,
        blockers=tuple(dict.fromkeys(blockers)),
        provenance={"assessment": "vln.carla.directional_usability"},
        production_ready=False,
        search_blockers=(),
        selected_region_unknown=False,
        selected_region_outside=False,
    )