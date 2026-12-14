"""CAP-16-01-03-03A: directional Entry bay-boundary semantics.

The production Entry guard originally measured the deepest outside footprint
corner against the *nearest* bay-polygon edge.  That conflates two physically
different boundaries:

* an **opening edge** - a boundary the authorised Entry route is allowed to
  cross (the aisle side of a parallel row strip, or the mouth end of a
  stall).  A footprint corner beyond it is normal and must not be treated as
  a wall penetration;
* a **wall edge** - the back wall / row end.  A footprint corner beyond it is
  a real excursion and must still be bounded.

The semantics here are *measured*, not configured per bay:

* the authorised route enters the bay exactly once.  Every polygon edge that
  route crosses transversally from outside to inside is an opening
  (``AUTHORIZED_ROUTE_CROSSING``);
* an **end** edge (its outward normal is roughly parallel to the slot
  heading) that faces the approved Entry start pose and is already overhung
  by the start footprint is the entry end - the space behind the vehicle is
  the approach area it came from (``ENTRY_END_START_FOOTPRINT``).  The
  vehicle's rear may sweep past the slot end while it pivots into the row;
* every other edge is a wall (``WALL_NOT_CROSSED`` / ``WALL_FACES_AWAY`` /
  ``WALL_NO_START_OVERHANG`` / ``WALL_AMBIGUOUS_ORIENTATION``).

Penetration is then attributed per footprint corner: a ray from the vehicle
reference point (inside the bay) to the corner exits through exactly one
boundary edge, and only wall exits contribute.  Corner depth is measured
perpendicular to that wall's line.

Everything is fail-closed.  A non-convex polygon, a route that does not
enter the bay exactly once, a route that touches or leaves the boundary, a
target that is not inside, or a reference point that is not inside all fall
back to the previous strict metric (deepest corner to the nearest polygon
edge, i.e. :func:`vln.carla.entry_terminal.footprint_bay_penetration_m`).
An edge whose orientation is between "end" and "side" is never granted the
start-overhang exemption; it stays a wall unless the authorised route crosses
it.  This module never moves a gate threshold and never disables the guard.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

from vln.carla.parking_geometry import (
    Footprint,
    point_in_polygon,
    point_to_segment_distance,
)

__all__ = [
    "EDGE_OPENING",
    "EDGE_WALL",
    "REASON_AUTHORIZED_ROUTE_CROSSING",
    "REASON_ENTRY_END_START_FOOTPRINT",
    "REASON_WALL_NOT_CROSSED",
    "REASON_WALL_FACES_AWAY",
    "REASON_WALL_NO_START_OVERHANG",
    "REASON_WALL_AMBIGUOUS_ORIENTATION",
    "BayBoundaryEdge",
    "BayBoundaryModel",
    "WallPenetration",
    "EntryBoundaryGuardResult",
    "build_entry_bay_boundary",
    "entry_bay_boundary_for_route",
    "evaluate_footprint_wall_penetration",
    "evaluate_entry_boundary_guard",
]

EDGE_OPENING = "OPENING"
EDGE_WALL = "WALL"

REASON_AUTHORIZED_ROUTE_CROSSING = "authorized_route_crossing"
REASON_ENTRY_END_START_FOOTPRINT = "entry_end_start_footprint"
REASON_WALL_NOT_CROSSED = "wall_not_crossed_by_route"
REASON_WALL_FACES_AWAY = "wall_faces_away_from_entry_start"
REASON_WALL_NO_START_OVERHANG = "wall_no_start_footprint_overhang"
REASON_WALL_AMBIGUOUS_ORIENTATION = "wall_ambiguous_edge_orientation"

FAIL_POLYGON_NOT_CONVEX = "bay_polygon_not_convex"
FAIL_TARGET_OUTSIDE = "target_not_inside_bay"
FAIL_START_INSIDE = "entry_start_inside_bay"
FAIL_ROUTE_POINTS = "route_points_invalid"
FAIL_ROUTE_ENDPOINTS = "route_endpoints_do_not_match_start_and_target"
FAIL_ROUTE_TOUCHES_BOUNDARY = "route_touches_bay_boundary"
FAIL_ROUTE_LEAVES_BAY = "route_leaves_bay"
FAIL_ROUTE_NO_ENTRY = "route_does_not_enter_bay"
FAIL_ROUTE_AMBIGUOUS = "ambiguous_route_boundary_crossing"


FAIL_REFERENCE_NOT_INSIDE = "reference_point_not_inside_bay"
FAIL_CORNER_EXIT_AMBIGUOUS = "footprint_corner_exit_ambiguous"

_EPS = 1e-9
#: An edge orientation this close to 45 degrees to the slot heading is not
#: classified as either an end or a side face; it only becomes an opening
#: when the authorised route crosses it.
_ORIENTATION_AMBIGUITY_BAND = 0.05
_END_EDGE_ALIGN_MIN = math.sqrt(0.5) + _ORIENTATION_AMBIGUITY_BAND
_BOUNDARY_TOUCH_EPS_M = 1e-6
_ROUTE_ENDPOINT_TOL_M = 0.05


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise TypeError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _clean_polygon(bay_polygon: Sequence[Sequence[float]]) -> tuple[tuple[float, float], ...]:
    try:
        raw = tuple(bay_polygon)
    except TypeError:
        raise TypeError("bay_polygon must be an iterable of (x, y) pairs") from None
    if len(raw) < 3:
        raise ValueError("bay_polygon needs at least three points")
    polygon: list[tuple[float, float]] = []
    for point in raw:
        if not isinstance(point, (tuple, list)) or len(point) != 2:
            raise ValueError("each bay_polygon point must be an (x, y) pair")
        px = _finite(point[0], "bay_polygon.x")
        py = _finite(point[1], "bay_polygon.y")
        polygon.append((px, py))
    nodes = tuple(polygon)
    for index in range(len(nodes)):
        ax, ay = nodes[index]
        bx, by = nodes[(index + 1) % len(nodes)]
        if math.hypot(bx - ax, by - ay) <= _EPS:
            raise ValueError("bay_polygon has a zero-length edge")
    area = _signed_area(nodes)
    if abs(area) <= _EPS:
        raise ValueError("bay_polygon has zero area")
    return nodes


def _signed_area(polygon: Sequence[tuple[float, float]]) -> float:
    area = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        area += x0 * y1 - x1 * y0
    return 0.5 * area


def _centroid(polygon: Sequence[tuple[float, float]]) -> tuple[float, float]:
    return (
        sum(point[0] for point in polygon) / len(polygon),
        sum(point[1] for point in polygon) / len(polygon),
    )


def _edge_geometry(
    polygon: Sequence[tuple[float, float]],
) -> tuple[tuple[tuple[float, float], tuple[float, float], tuple[float, float]], ...]:
    """Return ``(start, end, outward_unit_normal)`` for every polygon edge."""

    area = _signed_area(polygon)
    edges = []
    for index in range(len(polygon)):
        start = polygon[index]
        end = polygon[(index + 1) % len(polygon)]
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length = math.hypot(dx, dy)
        if area > 0.0:
            normal = (dy / length, -dx / length)
        else:
            normal = (-dy / length, dx / length)
        edges.append((start, end, normal))
    return tuple(edges)


def _cross(ax: float, ay: float, bx: float, by: float) -> float:
    return ax * by - ay * bx


def _is_convex(polygon: Sequence[tuple[float, float]]) -> bool:
    sign = 0
    count = len(polygon)
    for index in range(count):
        ax, ay = polygon[index]
        bx, by = polygon[(index + 1) % count]
        cx, cy = polygon[(index + 2) % count]
        cross = _cross(bx - ax, by - ay, cx - bx, cy - by)
        if abs(cross) <= 1e-12:
            continue
        current = 1 if cross > 0.0 else -1
        if sign == 0:
            sign = current
        elif current != sign:
            return False
    return True


def _on_boundary(
    x: float, y: float, polygon: Sequence[tuple[float, float]]
) -> bool:
    for index in range(len(polygon)):
        ax, ay = polygon[index]
        bx, by = polygon[(index + 1) % len(polygon)]
        if point_to_segment_distance(x, y, ax, ay, bx, by) <= _BOUNDARY_TOUCH_EPS_M:
            return True
    return False


def _proper_intersection(
    p: tuple[float, float],
    q: tuple[float, float],
    a: tuple[float, float],
    b: tuple[float, float],
) -> Optional[tuple[str, float, float]]:
    """Segment ``p->q`` vs edge ``a->b``.

    Returns ``("hit", t, u)`` for a transversal crossing that is strictly
    inside both segments, ``("ambiguous", t, u)`` for a collinear overlap or
    an endpoint/vertex touch, and ``None`` for no intersection.
    """

    dx1, dy1 = q[0] - p[0], q[1] - p[1]
    dx2, dy2 = b[0] - a[0], b[1] - a[1]
    len1 = math.hypot(dx1, dy1)
    len2 = math.hypot(dx2, dy2)
    if len1 <= _EPS or len2 <= _EPS:
        return None
    denominator = _cross(dx1, dy1, dx2, dy2)
    if abs(denominator) <= 1e-12 * len1 * len2:
        offset = _cross(a[0] - p[0], a[1] - p[1], dx2, dy2)
        if abs(offset) <= 1e-12 * len2 * len2:
            return ("ambiguous", 0.0, 0.0)
        return None
    t = _cross(a[0] - p[0], a[1] - p[1], dx2, dy2) / denominator
    u = _cross(a[0] - p[0], a[1] - p[1], dx1, dy1) / denominator
    if t < -1e-12 or t > 1.0 + 1e-12 or u < -1e-12 or u > 1.0 + 1e-12:
        return None
    if _EPS < t < 1.0 - _EPS and _EPS < u < 1.0 - _EPS:
        return ("hit", t, u)
    return ("ambiguous", t, u)


def _route_crossings(
    route_points: Sequence[Sequence[float]],
    polygon: Sequence[tuple[float, float]],
) -> tuple[Optional[tuple[int, ...]], Optional[str]]:
    """Collect the outside->inside boundary crossings of one Entry route."""

    try:
        raw = tuple(route_points)
    except TypeError:
        return None, FAIL_ROUTE_POINTS
    if len(raw) < 2:
        return None, FAIL_ROUTE_POINTS
    points: list[tuple[float, float]] = []
    for point in raw:
        if not isinstance(point, (tuple, list)) or len(point) != 2:
            return None, FAIL_ROUTE_POINTS
        try:
            px = float(point[0])
            py = float(point[1])
        except (TypeError, ValueError):
            return None, FAIL_ROUTE_POINTS
        if not (math.isfinite(px) and math.isfinite(py)):
            return None, FAIL_ROUTE_POINTS
        if points and math.hypot(px - points[-1][0], py - points[-1][1]) <= _EPS:
            continue
        points.append((px, py))
    if len(points) < 2:
        return None, FAIL_ROUTE_POINTS
    inside_flags = [
        point_in_polygon(px, py, polygon) for px, py in points
    ]
    if inside_flags[0]:
        return None, FAIL_START_INSIDE
    if not inside_flags[-1]:
        return None, FAIL_TARGET_OUTSIDE
    for px, py in points:
        if _on_boundary(px, py, polygon):
            return None, FAIL_ROUTE_TOUCHES_BOUNDARY
    crossings: list[int] = []
    count = len(polygon)
    for index in range(1, len(points)):
        entering = not inside_flags[index - 1] and inside_flags[index]
        leaving = inside_flags[index - 1] and not inside_flags[index]
        if not entering and not leaving:
            continue
        hits: list[tuple[int, float]] = []
        for edge_index in range(count):
            a = polygon[edge_index]
            b = polygon[(edge_index + 1) % count]
            result = _proper_intersection(
                points[index - 1], points[index], a, b
            )
            if result is None:
                continue
            kind, _t, _u = result
            if kind != "hit":
                return None, FAIL_ROUTE_AMBIGUOUS
            hits.append((edge_index, _u))
        if len(hits) != 1:
            return None, FAIL_ROUTE_AMBIGUOUS
        if leaving:
            return None, FAIL_ROUTE_LEAVES_BAY
        crossings.append(hits[0][0])
    if not crossings:
        return None, FAIL_ROUTE_NO_ENTRY
    if len(set(crossings)) != len(crossings):
        # A convex bay cannot be entered through the same edge twice without
        # leaving it in between; treat that evidence as inconsistent.
        return None, FAIL_ROUTE_AMBIGUOUS
    return tuple(crossings), None


@dataclass(frozen=True)
class BayBoundaryEdge:
    """One polygon edge with its Entry-relative direction and role."""

    index: int
    start: tuple[float, float]
    end: tuple[float, float]
    outward_normal: tuple[float, float]
    is_end_edge: bool
    faces_entry_start: bool
    start_footprint_beyond: bool
    kind: str
    reason: str

    def signed_outward_distance(
        self, x: float, y: float
    ) -> float:
        return (
            self.outward_normal[0] * (x - self.start[0])
            + self.outward_normal[1] * (y - self.start[1])
        )

    def to_metadata(self) -> dict:
        return {
            "index": self.index,
            "start_m": [round(self.start[0], 6), round(self.start[1], 6)],
            "end_m": [round(self.end[0], 6), round(self.end[1], 6)],
            "outward_normal": [
                round(self.outward_normal[0], 6),
                round(self.outward_normal[1], 6),
            ],
            "is_end_edge": self.is_end_edge,
            "faces_entry_start": self.faces_entry_start,
            "start_footprint_beyond": self.start_footprint_beyond,
            "kind": self.kind,
            "reason": self.reason,
        }


@dataclass(frozen=True)
class BayBoundaryModel:
    """Directional boundary model for one authorised Entry route."""

    polygon: tuple[tuple[float, float], ...]
    edges: tuple[BayBoundaryEdge, ...]
    start_pose: tuple[float, float, float]
    target_xy: tuple[float, float]
    target_heading_rad: float
    route_crossing_edge_indices: tuple[int, ...]
    fail_closed_reason: Optional[str]

    @property
    def opening_edge_indices(self) -> tuple[int, ...]:
        if self.fail_closed_reason is not None:
            return ()
        return tuple(
            edge.index for edge in self.edges if edge.kind == EDGE_OPENING
        )

    @property
    def wall_edge_indices(self) -> tuple[int, ...]:
        if self.fail_closed_reason is not None:
            return tuple(edge.index for edge in self.edges)
        return tuple(edge.index for edge in self.edges if edge.kind == EDGE_WALL)

    @property
    def fail_closed(self) -> bool:
        return self.fail_closed_reason is not None

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.entry_bay_boundary.v1",
            "polygon": [
                [round(px, 6), round(py, 6)] for px, py in self.polygon
            ],
            "start_pose": {
                "x": round(self.start_pose[0], 6),
                "y": round(self.start_pose[1], 6),
                "yaw_deg": round(math.degrees(self.start_pose[2]), 6),
            },
            "target_xy_m": [
                round(self.target_xy[0], 6),
                round(self.target_xy[1], 6),
            ],
            "target_heading_deg": round(
                math.degrees(self.target_heading_rad), 6
            ),
            "route_crossing_edge_indices": list(
                self.route_crossing_edge_indices
            ),
            "opening_edge_indices": list(self.opening_edge_indices),
            "wall_edge_indices": list(self.wall_edge_indices),
            "fail_closed_reason": self.fail_closed_reason,
            "edges": [edge.to_metadata() for edge in self.edges],
        }


def build_entry_bay_boundary(
    *,
    bay_polygon: Sequence[Sequence[float]],
    start_pose: Sequence[float],
    target_xy: Sequence[float],
    target_heading_rad: float,
    footprint: Footprint,
    route_points: Sequence[Sequence[float]],
) -> BayBoundaryModel:
    """Derive the directional boundary model for one authorised Entry route.

    Malformed geometry (non-finite coordinates, fewer than three points, a
    zero-length edge or zero area) raises; that is a caller/geometry-integrity
    error.  Semantically insufficient evidence (non-convex bay, a route that
    does not enter exactly once, a target outside, a start already inside)
    returns an all-wall model with ``fail_closed_reason`` set, so the caller
    keeps the previous strict metric.
    """

    polygon = _clean_polygon(bay_polygon)
    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    if len(start_pose) != 3:
        raise ValueError("start_pose must be (x, y, yaw)")
    sx = _finite(start_pose[0], "start_pose.x")
    sy = _finite(start_pose[1], "start_pose.y")
    syaw = _finite(start_pose[2], "start_pose.yaw_rad")
    if len(target_xy) != 2:
        raise ValueError("target_xy must be an (x, y) pair")
    tx = _finite(target_xy[0], "target_xy.x")
    ty = _finite(target_xy[1], "target_xy.y")
    heading = _finite(target_heading_rad, "target_heading_rad")

    start = (sx, sy, syaw)
    target = (tx, ty)
    centroid = _centroid(polygon)
    edge_geometry = _edge_geometry(polygon)
    heading_vector = (math.cos(heading), math.sin(heading))
    start_corners = footprint.corners(sx, sy, syaw)

    def edge_entries(
        kinds: Optional[dict[int, tuple[str, str]]] = None,
        fail_closed_reason: Optional[str] = None,
    ) -> tuple[BayBoundaryEdge, ...]:
        kinds = kinds or {}
        entries: list[BayBoundaryEdge] = []
        for index, (a, b, normal) in enumerate(edge_geometry):
            kind, reason = kinds.get(
                index, (EDGE_WALL, fail_closed_reason or REASON_WALL_NOT_CROSSED)
            )
            align = abs(
                normal[0] * heading_vector[0] + normal[1] * heading_vector[1]
            )
            is_end = align >= _END_EDGE_ALIGN_MIN
            facing_projection = (
                normal[0] * (sx - centroid[0])
                + normal[1] * (sy - centroid[1])
            )
            beyond = any(
                normal[0] * (corner[0] - a[0])
                + normal[1] * (corner[1] - a[1])
                > 0.0
                for corner in start_corners
            )
            entries.append(
                BayBoundaryEdge(
                    index=index,
                    start=a,
                    end=b,
                    outward_normal=normal,
                    is_end_edge=is_end,
                    faces_entry_start=facing_projection > 0.0,
                    start_footprint_beyond=beyond,
                    kind=kind,
                    reason=reason,
                )
            )
        return tuple(entries)

    def fail(reason: str) -> BayBoundaryModel:
        return BayBoundaryModel(
            polygon=polygon,
            edges=edge_entries(fail_closed_reason=reason),
            start_pose=start,
            target_xy=target,
            target_heading_rad=heading,
            route_crossing_edge_indices=(),
            fail_closed_reason=reason,
        )

    if not _is_convex(polygon):
        return fail(FAIL_POLYGON_NOT_CONVEX)
    if not point_in_polygon(tx, ty, polygon) or _on_boundary(tx, ty, polygon):
        return fail(FAIL_TARGET_OUTSIDE)
    if not _route_endpoints_match(route_points, start, target):
        return fail(FAIL_ROUTE_ENDPOINTS)
    crossings, route_reason = _route_crossings(route_points, polygon)
    if route_reason is not None or crossings is None:
        return fail(route_reason or FAIL_ROUTE_POINTS)

    kinds: dict[int, tuple[str, str]] = {}
    crossed = set(crossings)
    for index, (a, b, normal) in enumerate(edge_geometry):
        if index in crossed:
            kinds[index] = (EDGE_OPENING, REASON_AUTHORIZED_ROUTE_CROSSING)
            continue
        align = abs(
            normal[0] * heading_vector[0] + normal[1] * heading_vector[1]
        )
        facing_projection = (
            normal[0] * (sx - centroid[0]) + normal[1] * (sy - centroid[1])
        )
        beyond = any(
            normal[0] * (corner[0] - a[0]) + normal[1] * (corner[1] - a[1])
            > 0.0
            for corner in start_corners
        )
        if align >= math.sqrt(0.5) - _ORIENTATION_AMBIGUITY_BAND and align < _END_EDGE_ALIGN_MIN:
            kinds[index] = (EDGE_WALL, REASON_WALL_AMBIGUOUS_ORIENTATION)
        elif align >= _END_EDGE_ALIGN_MIN and facing_projection > 0.0 and beyond:
            kinds[index] = (EDGE_OPENING, REASON_ENTRY_END_START_FOOTPRINT)
        elif facing_projection <= 0.0:
            kinds[index] = (EDGE_WALL, REASON_WALL_FACES_AWAY)
        elif not beyond:
            kinds[index] = (EDGE_WALL, REASON_WALL_NO_START_OVERHANG)
        else:
            kinds[index] = (EDGE_WALL, REASON_WALL_NOT_CROSSED)

    return BayBoundaryModel(
        polygon=polygon,
        edges=edge_entries(kinds=kinds),
        start_pose=start,
        target_xy=target,
        target_heading_rad=heading,
        route_crossing_edge_indices=crossings,
        fail_closed_reason=None,
    )


def _route_endpoints_match(
    route_points: Sequence[Sequence[float]],
    start: tuple[float, float, float],
    target: tuple[float, float],
) -> bool:
    try:
        points = tuple(route_points)
    except TypeError:
        return False
    if len(points) < 2:
        return False
    try:
        first = (float(points[0][0]), float(points[0][1]))
        last = (float(points[-1][0]), float(points[-1][1]))
    except (TypeError, ValueError, IndexError):
        return False
    return (
        math.hypot(first[0] - start[0], first[1] - start[1])
        <= _ROUTE_ENDPOINT_TOL_M
        and math.hypot(last[0] - target[0], last[1] - target[1])
        <= _ROUTE_ENDPOINT_TOL_M
    )


def entry_bay_boundary_for_route(route) -> BayBoundaryModel:
    """Derive the model from the production ``EntryRoute`` record."""

    from vln.parking.entry import EntryRoute

    if not isinstance(route, EntryRoute):
        raise TypeError("route must be an EntryRoute")
    return build_entry_bay_boundary(
        bay_polygon=route.bay_polygon,
        start_pose=route.start_pose,
        target_xy=route.target_pose,
        target_heading_rad=route.target_heading_rad,
        footprint=route.footprint,
        route_points=route.points,
    )


@dataclass(frozen=True)
class WallPenetration:
    """Deepest wall-edge excursion of one rotated footprint."""

    depth_m: float
    footprint_inside: bool
    reference_inside: bool
    fail_closed_reason: Optional[str]
    edge_index: Optional[int]
    edge_kind: Optional[str]
    corner_index: Optional[int]
    corner_xy: Optional[tuple[float, float]]
    strict_fallback_depth_m: Optional[float] = None

    @property
    def fail_closed(self) -> bool:
        return self.fail_closed_reason is not None

    def to_metadata(self) -> dict:
        return {
            "depth_m": round(self.depth_m, 6),
            "footprint_inside": self.footprint_inside,
            "reference_inside": self.reference_inside,
            "fail_closed_reason": self.fail_closed_reason,
            "edge_index": self.edge_index,
            "edge_kind": self.edge_kind,
            "corner_index": self.corner_index,
            "corner_xy_m": (
                None
                if self.corner_xy is None
                else [round(self.corner_xy[0], 6), round(self.corner_xy[1], 6)]
            ),
            "strict_fallback_depth_m": (
                None
                if self.strict_fallback_depth_m is None
                else round(self.strict_fallback_depth_m, 6)
            ),
        }


def _nearest_boundary_depth(
    corners: Sequence[tuple[float, float]],
    polygon: Sequence[tuple[float, float]],
) -> tuple[float, Optional[int], Optional[int]]:
    """The previous strict metric: deepest corner to its nearest edge."""

    deepest = 0.0
    deepest_edge: Optional[int] = None
    deepest_corner: Optional[int] = None
    count = len(polygon)
    for corner_index, (px, py) in enumerate(corners):
        if point_in_polygon(px, py, polygon):
            continue
        nearest = None
        nearest_index = None
        for edge_index in range(count):
            ax, ay = polygon[edge_index]
            bx, by = polygon[(edge_index + 1) % count]
            distance = point_to_segment_distance(px, py, ax, ay, bx, by)
            if nearest is None or distance < nearest:
                nearest = distance
                nearest_index = edge_index
        if nearest is not None and nearest > deepest:
            deepest = nearest
            deepest_edge = nearest_index
            deepest_corner = corner_index
    return deepest, deepest_edge, deepest_corner


def _first_boundary_exit(
    origin: tuple[float, float],
    corner: tuple[float, float],
    polygon: Sequence[tuple[float, float]],
) -> Optional[tuple[int, float]]:
    """First polygon edge crossed by the ray ``origin -> corner``.

    ``None`` means the exit is ambiguous (vertex/collinear/tangent); the
    caller then falls back to the strict metric for that corner.
    """

    hits: list[tuple[float, int, float]] = []
    count = len(polygon)
    for edge_index in range(count):
        a = polygon[edge_index]
        b = polygon[(edge_index + 1) % count]
        result = _proper_intersection(origin, corner, a, b)
        if result is None:
            continue
        kind, t, u = result
        if kind != "hit":
            return None
        hits.append((t, edge_index, u))
    if not hits:
        return None
    hits.sort(key=lambda item: item[0])
    if len(hits) > 1 and abs(hits[1][0] - hits[0][0]) <= 1e-9:
        return None
    return hits[0][1], hits[0][2]


def evaluate_footprint_wall_penetration(
    x: float,
    y: float,
    yaw_rad: float,
    footprint: Footprint,
    model: BayBoundaryModel,
) -> WallPenetration:
    """Wall-only penetration of the rotated footprint at one pose.

    A corner outside the bay is attributed to the boundary edge its ray from
    the (inside) vehicle reference point exits through.  Opening exits are
    allowed; wall exits contribute the perpendicular distance past that wall
    line.  Any ambiguity or a fail-closed model falls back to the previous
    strict metric.
    """

    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    if not isinstance(model, BayBoundaryModel):
        raise TypeError("model must be a BayBoundaryModel")
    px = _finite(x, "x")
    py = _finite(y, "y")
    yaw = _finite(yaw_rad, "yaw_rad")
    polygon = model.polygon
    corners = footprint.corners(px, py, yaw)
    if all(point_in_polygon(cx, cy, polygon) for cx, cy in corners):
        return WallPenetration(
            depth_m=0.0,
            footprint_inside=True,
            reference_inside=point_in_polygon(px, py, polygon),
            fail_closed_reason=None,
            edge_index=None,
            edge_kind=None,
            corner_index=None,
            corner_xy=None,
        )

    reference_inside = point_in_polygon(px, py, polygon) and not _on_boundary(
        px, py, polygon
    )
    strict_reason = model.fail_closed_reason
    if strict_reason is None and not reference_inside:
        strict_reason = FAIL_REFERENCE_NOT_INSIDE
    if strict_reason is None and not model.opening_edge_indices:
        strict_reason = FAIL_ROUTE_NO_ENTRY
    if strict_reason is not None:
        depth, edge_index, corner_index = _nearest_boundary_depth(
            corners, polygon
        )
        return WallPenetration(
            depth_m=depth,
            footprint_inside=False,
            reference_inside=reference_inside,
            fail_closed_reason=strict_reason,
            # The strict metric does not establish edge identity, so the
            # nearest edge is reported for diagnostics only.
            edge_index=edge_index,
            edge_kind=None,
            corner_index=corner_index,
            corner_xy=None if corner_index is None else corners[corner_index],
            strict_fallback_depth_m=depth,
        )

    opening = set(model.opening_edge_indices)
    worst_depth = 0.0
    worst_edge: Optional[int] = None
    worst_corner: Optional[int] = None
    worst_from_strict = False
    ambiguity: Optional[str] = None
    strict_depth = None
    for corner_index, (cx, cy) in enumerate(corners):
        if point_in_polygon(cx, cy, polygon):
            continue
        exit_hit = _first_boundary_exit((px, py), (cx, cy), polygon)
        if exit_hit is None:
            depth, edge_index, _corner = _nearest_boundary_depth(
                ((cx, cy),), polygon
            )
            strict_depth = depth if strict_depth is None else max(strict_depth, depth)
            ambiguity = FAIL_CORNER_EXIT_AMBIGUOUS
            if depth > worst_depth:
                worst_depth = depth
                worst_edge = edge_index
                worst_corner = corner_index
                worst_from_strict = True
            continue
        edge_index, _u = exit_hit
        if edge_index in opening:
            continue
        edge = model.edges[edge_index]
        depth = edge.signed_outward_distance(cx, cy)
        if depth < 0.0:
            a = polygon[edge_index]
            b = polygon[(edge_index + 1) % len(polygon)]
            depth = point_to_segment_distance(
                cx, cy, a[0], a[1], b[0], b[1]
            )
        if depth > worst_depth:
            worst_depth = depth
            worst_edge = edge_index
            worst_corner = corner_index
            worst_from_strict = False

    return WallPenetration(
        depth_m=worst_depth,
        footprint_inside=False,
        reference_inside=True,
        fail_closed_reason=ambiguity,
        edge_index=worst_edge,
        edge_kind=(
            None
            if worst_edge is None or worst_from_strict
            else model.edges[worst_edge].kind
        ),
        corner_index=worst_corner,
        corner_xy=None if worst_corner is None else corners[worst_corner],
        strict_fallback_depth_m=strict_depth,
    )


@dataclass(frozen=True)
class EntryBoundaryGuardResult:
    """Per-tick boundary-guard decision for current and predicted pose."""

    triggered: bool
    limit_m: float
    current: WallPenetration
    predicted: WallPenetration

    @property
    def depth_m(self) -> float:
        return max(self.current.depth_m, self.predicted.depth_m)

    def to_metadata(self) -> dict:
        return {
            "triggered": self.triggered,
            "limit_m": round(self.limit_m, 6),
            "current": self.current.to_metadata(),
            "predicted": self.predicted.to_metadata(),
            "worst_depth_m": round(self.depth_m, 6),
        }


def evaluate_entry_boundary_guard(
    model: BayBoundaryModel,
    *,
    x: float,
    y: float,
    yaw_rad: float,
    footprint: Footprint,
    predicted_x: float,
    predicted_y: float,
    predicted_yaw_rad: float,
    limit_m: float,
) -> EntryBoundaryGuardResult:
    """Evaluate the unchanged bounded Entry boundary guard.

    The threshold is supplied by the caller (``0.75 m`` in production); this
    function only decides whether either pose exceeds it.
    """

    if not isinstance(model, BayBoundaryModel):
        raise TypeError("model must be a BayBoundaryModel")
    limit = _finite(limit_m, "limit_m")
    if limit <= 0.0:
        raise ValueError("limit_m must be positive")
    current = evaluate_footprint_wall_penetration(
        x, y, yaw_rad, footprint, model
    )
    predicted = evaluate_footprint_wall_penetration(
        predicted_x, predicted_y, predicted_yaw_rad, footprint, model
    )
    return EntryBoundaryGuardResult(
        triggered=max(current.depth_m, predicted.depth_m) > limit,
        limit_m=limit,
        current=current,
        predicted=predicted,
    )