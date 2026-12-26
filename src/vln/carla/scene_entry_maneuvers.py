"""Scene-derived Entry maneuvers (CAP-15-07-02B).

The production Entry stage has exactly one maneuver per bound bay:
:data:`vln.carla.entry_scene.ENTRY_ROUTE_BUILDERS` builds a fixed route (a
straight to ``park_entry``, one forward arc and a final straight). Every
planner candidate therefore approaches through the same Entry geometry, and if
that geometry sweeps a measured obstacle there is no alternative to consider.

This module derives a *family* of forward-only Entry maneuvers from the
measured scene instead of a profile table:

* the measured start pose (the predicted post-Alignment Entry pose),
* the measured final parking pose (the production route's own target),
* the measured bay polygon (its mouth edge is the edge closest to the measured
  Entry point, isolated with the same rule the joint scene uses),
* the vehicle's own kinematics (the legal minimum radius,
  ``wheelbase / tan(max_steer)``).

The maneuvers are:

``PRODUCTION_ROUTE``
    The existing validated production route, included unchanged so the search
    can never be worse than today.
``DUBINS_DIRECT_<word>``
    A forward-only Dubins path from the start pose to the measured final pose
    for each of the six Dubins words
    (:func:`vln.carla.north_w6_alternative_connector.dubins_candidate`).
``MOUTH_ALIGNED_<word>``
    A forward-only Dubins path from the start pose to the measured mouth
    crossing pose on the bay axis, followed by the straight into the final
    pose. This is the "enter through the mouth" family the production arc does
    not represent.

Radii are multiples of the legal minimum radius (the same 1.1x / 1.5x factors
the connector Dubins families use). Nothing here reads a bay id, an actor id,
a side or a pre-baked waypoint: every maneuver is a function of the measured
geometry and the kinematic limits passed in.

The module is pure geometry. It builds :class:`vln.parking.entry.EntryRoute`
records with the production segmenter/hash and reports
:func:`vln.carla.entry_route.route_geometry_audit`. Occupancy, obstacle and
UNKNOWN evaluation stays in the planner layer, which audits every maneuver with
the same production evaluators it uses for connectors.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Sequence

from vln.carla.entry_route import _pose_at, build_segments, route_geometry_audit
from vln.carla.north_w6_alternative_connector import DUBINS_WORDS, dubins_candidate
from vln.carla.north_w6_connector_search import (
    Primitive,
    Pose2D,
    SampledPose,
    line_primitive,
    sample_primitives,
)
from vln.carla.route_control import cumulative_lengths
from vln.parking.entry import (
    EntryBudget,
    EntryGeometryError,
    EntryRoute,
    EntryTolerances,
    entry_route_hash,
)

__all__ = [
    "DEFAULT_ENTRY_MANEUVER_RADIUS_FACTORS",
    "DIRECTION_FORWARD",
    "DIRECTION_REVERSE",
    "DIRECTIONS",
    "MAX_ENTRY_MANEUVERS",
    "MANEUVER_DUBINS_DIRECT",
    "MANEUVER_FORWARD_CUSP_REVERSE",
    "MANEUVER_LEAD_IN",
    "MANEUVER_MOUTH_ALIGNED",
    "MANEUVER_PRODUCTION_ROUTE",
    "MANEUVER_REVERSE_DUBINS",
    "EntryManeuverGeometry",
    "build_entry_maneuver_route",
    "derive_entry_maneuvers",
    "lead_in_distances",
    "maneuver_geometry_hash",
    "maneuver_poses",
    "maneuver_record_geometry_hash",
    "maneuver_route_points",
    "polyline_poses",
]

MANEUVER_PRODUCTION_ROUTE = "PRODUCTION_ROUTE"
MANEUVER_DUBINS_DIRECT = "DUBINS_DIRECT"
MANEUVER_LEAD_IN = "LEAD_IN_DUBINS"
MANEUVER_MOUTH_ALIGNED = "MOUTH_ALIGNED"
MANEUVER_REVERSE_DUBINS = "REVERSE_DUBINS"
MANEUVER_FORWARD_CUSP_REVERSE = "FORWARD_CUSP_REVERSE"

#: Explicit motion direction. ``FORWARD`` means the vehicle moves along its
#: heading; ``REVERSE`` means it moves opposite to its heading (CARLA
#: ``VehicleControl(reverse=True)``). The vehicle yaw is always the pose yaw;
#: the motion tangent is ``yaw + pi`` for a reverse primitive.
DIRECTION_FORWARD = "FORWARD"
DIRECTION_REVERSE = "REVERSE"
DIRECTIONS = (DIRECTION_FORWARD, DIRECTION_REVERSE)

#: Same bounded search resolution the connector Dubins families use: the legal
#: minimum radius requires the full steering range, so a real margin is kept.
DEFAULT_ENTRY_MANEUVER_RADIUS_FACTORS = (1.1, 1.5)
MAX_ENTRY_MANEUVERS = 120

#: Route polyline sampling. Dense enough for the production swept audit while
#: keeping the arc circumradius well conditioned for ``turn_metrics``.
_ROUTE_SAMPLE_STEP_M = 0.10
_POINT_TOL_M = 1e-6
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _pose3(value: Any, name: str) -> tuple[float, float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(f"{name} must be an (x, y, yaw_rad) triple")
    return (
        _finite(value[0], f"{name}.x"),
        _finite(value[1], f"{name}.y"),
        _finite(value[2], f"{name}.yaw_rad"),
    )


def _dedupe_points(
    points: Sequence[Sequence[float]],
) -> tuple[tuple[float, float], ...]:
    deduped: list[tuple[float, float]] = []
    for point in points:
        if not isinstance(point, (tuple, list)) or len(point) != 2:
            raise ValueError("route points must be (x, y) pairs")
        x = _finite(point[0], "point.x")
        y = _finite(point[1], "point.y")
        if deduped and (
            math.hypot(x - deduped[-1][0], y - deduped[-1][1])
            <= _POINT_TOL_M
        ):
            continue
        deduped.append((x, y))
    return tuple(deduped)


@dataclass(frozen=True)
class EntryManeuverGeometry:
    """One Entry maneuver (forward, reverse or mixed-gear) from measured geometry.

    ``primitives`` are expressed in *motion space*: a forward primitive moves
    along its heading, a reverse primitive moves opposite to its heading. The
    vehicle pose at a reverse sample is ``heading + pi``. ``directions`` is
    aligned one-to-one with ``primitives``; ``cusp_poses`` records the vehicle
    pose at every declared gear change so a mixed-gear path can never be read
    as one continuous-gear curve.
    """

    maneuver_id: str
    strategy: str
    word: Optional[str]
    radius_m: Optional[float]
    start_pose: tuple[float, float, float]
    terminal_pose: tuple[float, float, float]
    via_pose: Optional[tuple[float, float, float]]
    primitives: tuple[Primitive, ...]
    points: tuple[tuple[float, float], ...]
    directions: tuple[str, ...] = ()
    cusp_poses: tuple[tuple[float, float, float], ...] = ()
    notes: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not self.maneuver_id.strip():
            raise ValueError("maneuver_id must be non-blank")
        if self.strategy not in (
            MANEUVER_PRODUCTION_ROUTE,
            MANEUVER_DUBINS_DIRECT,
            MANEUVER_LEAD_IN,
            MANEUVER_MOUTH_ALIGNED,
            MANEUVER_REVERSE_DUBINS,
            MANEUVER_FORWARD_CUSP_REVERSE,
        ):
            raise ValueError(f"unknown maneuver strategy {self.strategy!r}")
        if len(self.points) < 2:
            raise ValueError("a maneuver needs at least two route points")
        if self.radius_m is not None and self.radius_m <= 0.0:
            raise ValueError("maneuver radius must be positive")
        if self.primitives and len(self.directions) != len(self.primitives):
            raise ValueError(
                "directions must be aligned one-to-one with primitives"
            )
        for direction in self.directions:
            if direction not in DIRECTIONS:
                raise ValueError(f"unknown maneuver direction {direction!r}")
        transitions = 0
        for index in range(1, len(self.primitives)):
            previous = self.primitives[index - 1]
            current = self.primitives[index]
            if math.hypot(
                previous.end.x - current.start.x,
                previous.end.y - current.start.y,
            ) > 1e-6:
                raise ValueError("maneuver primitives are not position-continuous")
            heading_gap = abs(_wrap(previous.end.yaw_rad - current.start.yaw_rad))
            if self.directions[index] == self.directions[index - 1]:
                if heading_gap > 1e-6:
                    raise ValueError(
                        "maneuver heading discontinuity inside one gear"
                    )
            else:
                transitions += 1
                if abs(heading_gap - math.pi) > 1e-6:
                    raise ValueError(
                        "a gear change must flip the motion heading by pi"
                    )
        if len(self.cusp_poses) != transitions:
            raise ValueError(
                "cusp_poses must record exactly one pose per gear change"
            )
        if not self.primitives:
            # A production polyline is a forward maneuver by construction.
            if self.directions and set(self.directions) != {DIRECTION_FORWARD}:
                raise ValueError(
                    "a primitive-less maneuver can only be FORWARD"
                )

    @property
    def motion_directions(self) -> tuple[str, ...]:
        """Consecutive distinct motion directions, in path order."""

        if not self.directions:
            return (DIRECTION_FORWARD,)
        ordered: list[str] = []
        for direction in self.directions:
            if not ordered or ordered[-1] != direction:
                ordered.append(direction)
        return tuple(ordered)

    @property
    def gear_transitions(self) -> int:
        return max(0, len(self.motion_directions) - 1)

    @property
    def path_length_m(self) -> float:
        return sum(
            math.hypot(
                self.points[index][0] - self.points[index - 1][0],
                self.points[index][1] - self.points[index - 1][1],
            )
            for index in range(1, len(self.points))
        )

    def to_metadata(self) -> dict:
        return {
            "maneuver_id": self.maneuver_id,
            "strategy": self.strategy,
            "word": self.word,
            "radius_m": None if self.radius_m is None else round(self.radius_m, 4),
            "start_pose": {
                "x_m": round(self.start_pose[0], 6),
                "y_m": round(self.start_pose[1], 6),
                "yaw_deg": round(math.degrees(self.start_pose[2]), 6),
            },
            "terminal_pose": {
                "x_m": round(self.terminal_pose[0], 6),
                "y_m": round(self.terminal_pose[1], 6),
                "yaw_deg": round(math.degrees(self.terminal_pose[2]), 6),
            },
            "via_pose": (
                None
                if self.via_pose is None
                else {
                    "x_m": round(self.via_pose[0], 6),
                    "y_m": round(self.via_pose[1], 6),
                    "yaw_deg": round(math.degrees(self.via_pose[2]), 6),
                }
            ),
            "point_count": len(self.points),
            "path_length_m": round(self.path_length_m, 6),
            "primitive_count": len(self.primitives),
            "directions": list(self.directions),
            "motion_directions": list(self.motion_directions),
            "gear_transitions": self.gear_transitions,
            "cusp_poses": [
                {
                    "x_m": round(pose[0], 6),
                    "y_m": round(pose[1], 6),
                    "yaw_deg": round(math.degrees(pose[2]), 6),
                }
                for pose in self.cusp_poses
            ],
            "notes": list(self.notes),
        }


def _wrap(value: float) -> float:
    return math.remainder(value, 2.0 * math.pi)


def _ray_segment_intersection(
    origin: tuple[float, float],
    direction: tuple[float, float],
    a: tuple[float, float],
    b: tuple[float, float],
) -> Optional[tuple[float, tuple[float, float], float]]:
    """Intersection of ``origin + t * direction`` (t >= 0) with segment a-b."""

    vx, vy = b[0] - a[0], b[1] - a[1]
    denominator = direction[0] * vy - direction[1] * vx
    if abs(denominator) <= 1e-12:
        return None
    ax, ay = a[0] - origin[0], a[1] - origin[1]
    determinant = -denominator
    t = (-ax * vy + vx * ay) / determinant
    u = (direction[0] * ay - ax * direction[1]) / determinant
    if t < -_EPS or u < -_EPS or u > 1.0 + _EPS:
        return None
    return (
        t,
        (origin[0] + direction[0] * t, origin[1] + direction[1] * t),
        u,
    )


def _mouth_crossing_pose(
    *,
    bay_polygon: Sequence[Sequence[float]],
    entry_xy: tuple[float, float],
    terminal_pose: tuple[float, float, float],
) -> Optional[tuple[float, float, float]]:
    """Where the bay axis through the final pose crosses the measured mouth.

    The mouth is the bay-polygon edge whose midpoint is closest to the measured
    Entry point (the same rule the joint scene uses to isolate the open edge).
    The crossing is the ray from the final pose opposite to the final heading.
    """

    polygon = tuple(
        (_finite(point[0], "bay_polygon.x"), _finite(point[1], "bay_polygon.y"))
        for point in bay_polygon
    )
    if len(polygon) < 3:
        return None
    edges = [
        (polygon[index], polygon[(index + 1) % len(polygon)])
        for index in range(len(polygon))
    ]

    def midpoint(edge) -> tuple[float, float]:
        return (
            0.5 * (edge[0][0] + edge[1][0]),
            0.5 * (edge[0][1] + edge[1][1]),
        )

    mouth = min(
        edges,
        key=lambda edge: math.dist(midpoint(edge), entry_xy),
    )
    heading = terminal_pose[2]
    backward = (-math.cos(heading), -math.sin(heading))
    hit = _ray_segment_intersection(
        (terminal_pose[0], terminal_pose[1]), backward, mouth[0], mouth[1]
    )
    if hit is None:
        return None
    distance, point, _u = hit
    if distance <= 0.05:
        return None
    return (point[0], point[1], heading)


def _primitive_points(
    primitives: Sequence[Primitive],
) -> tuple[tuple[float, float], ...]:
    poses = sample_primitives(primitives, _ROUTE_SAMPLE_STEP_M)
    return _dedupe_points([(pose.x, pose.y) for pose in poses])


def polyline_poses(
    points: Sequence[Sequence[float]],
    *,
    terminal_heading_rad: float,
    step_m: float = _ROUTE_SAMPLE_STEP_M,
) -> tuple[SampledPose, ...]:
    """Sample a route polyline with the production ``_pose_at`` tangents."""

    step = _finite(step_m, "step_m")
    if step <= 0.0:
        raise ValueError("step_m must be positive")
    deduped = _dedupe_points(points)
    if len(deduped) < 2:
        raise ValueError("a route polyline needs at least two distinct points")
    cumulative = cumulative_lengths(deduped)
    total = float(cumulative[-1])
    if total <= _EPS:
        raise ValueError("route polyline has zero length")
    stations = [
        min(total, index * step) for index in range(int(total / step) + 1)
    ]
    if stations[-1] < total - 1e-9:
        stations.append(total)
    poses: list[SampledPose] = []
    for index, station in enumerate(stations):
        x, y, yaw = _pose_at(
            deduped, cumulative, station, float(terminal_heading_rad)
        )
        poses.append(
            SampledPose(
                index=index,
                station_m=station,
                x=x,
                y=y,
                yaw_rad=yaw,
                primitive_index=0,
            )
        )
    return tuple(poses)


def lead_in_distances(
    *,
    bay_polygon: Sequence[Sequence[float]],
    entry_xy: Sequence[float],
    start_pose: Sequence[float],
) -> tuple[float, ...]:
    """Forward distances from the start pose to the bay's non-mouth boundaries.

    The mouth edge is the polygon edge whose midpoint is closest to the
    measured Entry point. Every other edge is a side/back boundary; where the
    ray from the start pose along its heading crosses one of them is a depth at
    which the turn can begin. ``0`` (turn immediately) is always included, and
    the midpoint between the nearest and farthest crossing is added so the
    family covers the measured depth instead of one hand-picked standoff.
    """

    start = _pose3(start_pose, "start_pose")
    if len(entry_xy) != 2:
        raise ValueError("entry_xy must be an (x, y) pair")
    entry_point = (
        _finite(entry_xy[0], "entry_xy.x"),
        _finite(entry_xy[1], "entry_xy.y"),
    )
    polygon = tuple(
        (_finite(point[0], "bay_polygon.x"), _finite(point[1], "bay_polygon.y"))
        for point in bay_polygon
    )
    if len(polygon) < 3:
        return (0.0,)
    edges = [
        (polygon[index], polygon[(index + 1) % len(polygon)])
        for index in range(len(polygon))
    ]

    def midpoint(edge) -> tuple[float, float]:
        return (
            0.5 * (edge[0][0] + edge[1][0]),
            0.5 * (edge[0][1] + edge[1][1]),
        )

    mouth = min(edges, key=lambda edge: math.dist(midpoint(edge), entry_point))
    direction = (math.cos(start[2]), math.sin(start[2]))
    crossings: list[float] = []
    for edge in edges:
        if edge is mouth:
            continue
        hit = _ray_segment_intersection(
            (start[0], start[1]), direction, edge[0], edge[1]
        )
        if hit is None:
            continue
        distance = hit[0]
        if distance > 0.05:
            crossings.append(distance)
    leads = [0.0]
    if crossings:
        crossings = sorted(set(round(value, 6) for value in crossings))
    else:
        # A staging heading a few degrees off the bay axis can miss the
        # non-mouth edge segments even though the vehicle still faces into the
        # bay (the real CAP-16/18 Alignment poses do). Project the polygon
        # vertices onto the start heading instead so the depth family is not
        # silently dropped to (0.0,).
        direction = (math.cos(start[2]), math.sin(start[2]))
        projections = sorted(
            {
                round(
                    (point[0] - start[0]) * direction[0]
                    + (point[1] - start[1]) * direction[1],
                    6,
                )
                for point in polygon
            }
        )
        positive = [value for value in projections if value > 0.05]
        crossings = (
            [positive[0], positive[-1]]
            if len(positive) >= 2
            else positive
        )
    if crossings:
        leads.extend(crossings)
        leads.append(round(0.5 * (crossings[0] + crossings[-1]), 6))
    return tuple(sorted(set(leads)))


def _primitive_length(primitives: Sequence[Primitive]) -> float:
    return sum(float(primitive.length_m) for primitive in primitives)


def _reverse_dubins_primitives(
    start_pose: Pose2D,
    terminal_pose: Pose2D,
    radius_m: float,
    word: str,
) -> Optional[tuple[Primitive, ...]]:
    """Motion-space primitives for driving *in reverse* from start to terminal.

    A reverse path from ``S`` to ``T`` (vehicle yaws ``S.yaw`` -> ``T.yaw``) has
    motion tangents ``S.yaw + pi`` -> ``T.yaw + pi``. It is therefore exactly a
    forward Dubins path between the heading-reversed poses; feeding those
    primitives with ``direction=REVERSE`` reproduces the required vehicle
    poses (vehicle yaw = motion tangent + pi).
    """

    start_rev = Pose2D(start_pose.x, start_pose.y, _wrap(start_pose.yaw_rad + math.pi))
    terminal_rev = Pose2D(
        terminal_pose.x, terminal_pose.y, _wrap(terminal_pose.yaw_rad + math.pi)
    )
    candidate = dubins_candidate(start_rev, terminal_rev, radius_m, word)
    if candidate is None:
        return None
    return tuple(candidate.primitives)


def derive_entry_maneuvers(
    *,
    entry_start_pose: Sequence[float],
    terminal_pose: Sequence[float],
    terminal_heading_rad: float,
    bay_polygon: Sequence[Sequence[float]],
    entry_xy: Sequence[float],
    wheelbase_m: float,
    max_steer_rad: float,
    production_points: Sequence[Sequence[float]] = (),
    radius_factors: Sequence[float] = DEFAULT_ENTRY_MANEUVER_RADIUS_FACTORS,
    lead_distances_m: Optional[Sequence[float]] = None,
    max_route_length_m: Optional[float] = None,
    max_maneuvers: int = MAX_ENTRY_MANEUVERS,
    include_reverse: bool = True,
) -> tuple[EntryManeuverGeometry, ...]:
    """Derive the Entry maneuver family from measured geometry.

    ``lead_distances_m`` defaults to the measured bay-depth crossings (see
    :func:`lead_in_distances`). ``max_route_length_m`` is the production Entry
    budget; longer geometry is not generated because the existing Entry stage
    could not execute it. ``include_reverse`` adds the pure-reverse family and
    the forward-lead + reverse (cusp) family with explicit gear semantics.
    """

    start = _pose3(entry_start_pose, "entry_start_pose")
    terminal = (
        _finite(terminal_pose[0], "terminal_pose.x"),
        _finite(terminal_pose[1], "terminal_pose.y"),
        _finite(terminal_heading_rad, "terminal_heading_rad"),
    )
    if len(entry_xy) != 2:
        raise ValueError("entry_xy must be an (x, y) pair")
    entry_point = (
        _finite(entry_xy[0], "entry_xy.x"),
        _finite(entry_xy[1], "entry_xy.y"),
    )
    wheelbase = _finite(wheelbase_m, "wheelbase_m")
    max_steer = _finite(max_steer_rad, "max_steer_rad")
    if wheelbase <= 0.0 or max_steer <= 0.0:
        raise ValueError("kinematic constants must be positive")
    if type(max_maneuvers) is not int or max_maneuvers < 1:
        raise ValueError("max_maneuvers must be a positive int")
    limit = None
    if max_route_length_m is not None:
        limit = _finite(max_route_length_m, "max_route_length_m")
        if limit <= 0.0:
            raise ValueError("max_route_length_m must be positive")
    factors = tuple(_finite(value, "radius_factor") for value in radius_factors)
    if not factors or any(value <= 1.0 + _EPS for value in factors):
        raise ValueError(
            "radius factors must be > 1 and leave a steering margin"
        )
    if lead_distances_m is None:
        leads = lead_in_distances(
            bay_polygon=bay_polygon, entry_xy=entry_point, start_pose=start
        )
    else:
        leads = tuple(
            sorted(
                {
                    0.0,
                    *(
                        _finite(value, "lead_distance")
                        for value in lead_distances_m
                    ),
                }
            )
        )
        if any(value <= 0.0 for value in leads[1:]):
            raise ValueError("lead distances must be positive")

    rmin = wheelbase / math.tan(max_steer)
    start_pose = Pose2D(*start)
    terminal_pose_2d = Pose2D(*terminal)
    maneuvers: list[EntryManeuverGeometry] = []
    seen: set[tuple[int, int, int, int]] = set()

    def accept(
        *,
        maneuver_id: str,
        strategy: str,
        word: Optional[str],
        radius_m: Optional[float],
        via_pose: Optional[tuple[float, float, float]],
        primitives: Sequence[Primitive],
        points: Sequence[tuple[float, float]],
        notes: Sequence[str],
        directions: Sequence[str] = (),
        cusp_poses: Sequence[tuple[float, float, float]] = (),
    ) -> None:
        if limit is not None and _primitive_length(primitives) > limit + 1e-6:
            return
        deduped = _dedupe_points(points)
        if len(deduped) < 2:
            return
        stride = max(1, len(deduped) // 20)
        # Direction is part of the identity: the same geometry driven forward
        # and in reverse are different maneuvers.
        signature = (
            tuple(directions),
            tuple(
                (round(x, 2), round(y, 2))
                for x, y in deduped[::stride]
            ),
        )
        if signature in seen:
            return
        seen.add(signature)
        maneuvers.append(
            EntryManeuverGeometry(
                maneuver_id=maneuver_id,
                strategy=strategy,
                word=word,
                radius_m=radius_m,
                start_pose=start,
                terminal_pose=terminal,
                via_pose=via_pose,
                primitives=tuple(primitives),
                points=deduped,
                directions=tuple(directions),
                cusp_poses=tuple(cusp_poses),
                notes=tuple(notes),
            )
        )

    production = _dedupe_points(production_points)
    if len(production) >= 2 and (
        limit is None
        or sum(
            math.hypot(
                production[index][0] - production[index - 1][0],
                production[index][1] - production[index - 1][1],
            )
            for index in range(1, len(production))
        )
        <= limit + 1e-6
    ):
        maneuvers.append(
            EntryManeuverGeometry(
                maneuver_id=MANEUVER_PRODUCTION_ROUTE,
                strategy=MANEUVER_PRODUCTION_ROUTE,
                word=None,
                radius_m=None,
                start_pose=start,
                terminal_pose=terminal,
                via_pose=None,
                primitives=(),
                points=production,
                notes=("validated production Entry route",),
            )
        )

    for lead in leads:
        lead_pose = Pose2D(
            start[0] + math.cos(start[2]) * lead,
            start[1] + math.sin(start[2]) * lead,
            start[2],
        )
        lead_primitive = (
            line_primitive(start_pose, lead) if lead > 1e-9 else None
        )
        for factor in factors:
            radius = factor * rmin
            for word in DUBINS_WORDS:
                candidate = dubins_candidate(
                    lead_pose, terminal_pose_2d, radius, word
                )
                if candidate is None:
                    continue
                primitives = list(candidate.primitives)
                if lead_primitive is not None:
                    primitives.insert(0, lead_primitive)
                if lead <= 1e-9:
                    identifier = (
                        f"{MANEUVER_DUBINS_DIRECT}_{word}_r{radius:.2f}"
                    )
                    strategy = MANEUVER_DUBINS_DIRECT
                    notes = (
                        "forward-only Dubins path to the measured final pose",
                    )
                else:
                    identifier = (
                        f"{MANEUVER_LEAD_IN}_L{lead:.2f}_{word}_r{radius:.2f}"
                    )
                    strategy = MANEUVER_LEAD_IN
                    notes = (
                        "measured lead-in straight then forward-only Dubins "
                        "to the measured final pose",
                    )
                accept(
                    maneuver_id=identifier,
                    strategy=strategy,
                    word=word,
                    radius_m=radius,
                    via_pose=None,
                    primitives=primitives,
                    points=_primitive_points(primitives),
                    notes=notes,
                    directions=(DIRECTION_FORWARD,) * len(primitives),
                )

    mouth_pose = _mouth_crossing_pose(
        bay_polygon=bay_polygon,
        entry_xy=entry_point,
        terminal_pose=terminal,
    )
    if mouth_pose is not None:
        mouth_2d = Pose2D(*mouth_pose)
        straight_m = math.hypot(
            terminal[0] - mouth_pose[0], terminal[1] - mouth_pose[1]
        )
        for lead in leads:
            lead_pose = Pose2D(
                start[0] + math.cos(start[2]) * lead,
                start[1] + math.sin(start[2]) * lead,
                start[2],
            )
            lead_primitive = (
                line_primitive(start_pose, lead) if lead > 1e-9 else None
            )
            for factor in factors:
                radius = factor * rmin
                for word in DUBINS_WORDS:
                    candidate = dubins_candidate(
                        lead_pose, mouth_2d, radius, word
                    )
                    if candidate is None:
                        continue
                    primitives = list(candidate.primitives)
                    if lead_primitive is not None:
                        primitives.insert(0, lead_primitive)
                    if straight_m > 0.05:
                        primitives.append(
                            line_primitive(primitives[-1].end, straight_m)
                        )
                    points = _primitive_points(primitives)
                    if len(points) < 2:
                        continue
                    if math.hypot(
                        points[-1][0] - terminal[0],
                        points[-1][1] - terminal[1],
                    ) > 1e-3:
                        continue
                    accept(
                        maneuver_id=(
                            f"{MANEUVER_MOUTH_ALIGNED}_L{lead:.2f}_"
                            f"{word}_r{radius:.2f}"
                        ),
                        strategy=MANEUVER_MOUTH_ALIGNED,
                        word=word,
                        radius_m=radius,
                        via_pose=mouth_pose,
                        primitives=primitives,
                        points=points,
                        notes=(
                            "forward-only Dubins to the measured mouth "
                            "crossing plus the straight into the measured "
                            "final pose",
                        ),
                        directions=(DIRECTION_FORWARD,) * len(primitives),
                    )

    if include_reverse:
        # Pure reverse: from the Entry start the vehicle backs along a Dubins
        # path to the measured final pose. Derived entirely from the measured
        # start/terminal poses and the legal radius; no handpicked cusp.
        for factor in factors:
            radius = factor * rmin
            for word in DUBINS_WORDS:
                reverse_primitives = _reverse_dubins_primitives(
                    start_pose, terminal_pose_2d, radius, word
                )
                if reverse_primitives is None:
                    continue
                points = _primitive_points(reverse_primitives)
                if len(points) < 2:
                    continue
                accept(
                    maneuver_id=f"{MANEUVER_REVERSE_DUBINS}_{word}_r{radius:.2f}",
                    strategy=MANEUVER_REVERSE_DUBINS,
                    word=word,
                    radius_m=radius,
                    via_pose=None,
                    primitives=reverse_primitives,
                    points=points,
                    notes=(
                        "reverse-only Dubins manoeuvre to the measured final "
                        "pose (vehicle yaw = motion tangent + pi)",
                    ),
                    directions=(DIRECTION_REVERSE,) * len(reverse_primitives),
                )
        # Forward lead + reverse: drive forward along the measured approach
        # axis to a cusp depth (the same measured bay-depth crossings used by
        # the forward lead-in family), stop, then reverse into the slot. The
        # gear change is explicit: one cusp pose per direction change.
        for lead in leads:
            if lead <= 1e-9:
                continue
            cusp = Pose2D(
                start[0] + math.cos(start[2]) * lead,
                start[1] + math.sin(start[2]) * lead,
                start[2],
            )
            lead_primitive = line_primitive(start_pose, lead)
            for factor in factors:
                radius = factor * rmin
                for word in DUBINS_WORDS:
                    reverse_primitives = _reverse_dubins_primitives(
                        cusp, terminal_pose_2d, radius, word
                    )
                    if reverse_primitives is None:
                        continue
                    primitives = (lead_primitive,) + tuple(reverse_primitives)
                    points = _primitive_points(primitives)
                    if len(points) < 2:
                        continue
                    accept(
                        maneuver_id=(
                            f"{MANEUVER_FORWARD_CUSP_REVERSE}_L{lead:.2f}_"
                            f"{word}_r{radius:.2f}"
                        ),
                        strategy=MANEUVER_FORWARD_CUSP_REVERSE,
                        word=word,
                        radius_m=radius,
                        via_pose=(cusp.x, cusp.y, cusp.yaw_rad),
                        primitives=primitives,
                        points=points,
                        notes=(
                            "forward lead along the measured axis, stop, then "
                            "reverse Dubins into the measured final pose",
                        ),
                        directions=(
                            (DIRECTION_FORWARD,)
                            + (DIRECTION_REVERSE,) * len(reverse_primitives)
                        ),
                        cusp_poses=((cusp.x, cusp.y, cusp.yaw_rad),),
                    )

    if len(maneuvers) > max_maneuvers:
        # Keep every strategy represented instead of slicing the tail away.
        # The generation order is forward-first, so a plain prefix truncation
        # silently dropped the reverse and forward-cusp-reverse families.
        grouped: dict[str, list[EntryManeuverGeometry]] = {}
        for item in maneuvers:
            grouped.setdefault(item.strategy, []).append(item)
        order = (
            MANEUVER_PRODUCTION_ROUTE,
            MANEUVER_DUBINS_DIRECT,
            MANEUVER_LEAD_IN,
            MANEUVER_MOUTH_ALIGNED,
            MANEUVER_REVERSE_DUBINS,
            MANEUVER_FORWARD_CUSP_REVERSE,
        )
        balanced: list[EntryManeuverGeometry] = []
        cursor = {strategy: 0 for strategy in order}
        remaining = True
        while remaining and len(balanced) < max_maneuvers:
            remaining = False
            for strategy in order:
                group = grouped.get(strategy) or []
                index = cursor[strategy]
                if index >= len(group):
                    continue
                balanced.append(group[index])
                cursor[strategy] = index + 1
                remaining = True
                if len(balanced) >= max_maneuvers:
                    break
        maneuvers = balanced
    return tuple(maneuvers)


def maneuver_poses(
    maneuver: EntryManeuverGeometry,
    *,
    step_m: float = _ROUTE_SAMPLE_STEP_M,
) -> tuple[SampledPose, ...]:
    """Sample a maneuver with the *vehicle* pose at every point.

    A reverse primitive's motion tangent is ``yaw + pi``; the footprint pose is
    still defined by the vehicle yaw, so the sampled yaw is flipped back for
    reverse sections. A primitive-less (production) maneuver is sampled along
    its polyline as a forward maneuver.
    """

    if not isinstance(maneuver, EntryManeuverGeometry):
        raise TypeError("maneuver must be an EntryManeuverGeometry")
    if not maneuver.primitives:
        return polyline_poses(
            maneuver.points,
            terminal_heading_rad=float(maneuver.terminal_pose[2]),
            step_m=step_m,
        )
    samples = sample_primitives(maneuver.primitives, step_m)
    directions = maneuver.directions
    poses: list[SampledPose] = []
    for sample in samples:
        direction = directions[sample.primitive_index]
        yaw = (
            sample.yaw_rad
            if direction == DIRECTION_FORWARD
            else _wrap(sample.yaw_rad + math.pi)
        )
        poses.append(
            SampledPose(
                index=sample.index,
                station_m=sample.station_m,
                x=sample.x,
                y=sample.y,
                yaw_rad=yaw,
                primitive_index=sample.primitive_index,
            )
        )
    return tuple(poses)


def _maneuver_geometry_hash_payload(
    *,
    maneuver_id: str,
    strategy: str,
    word: Optional[str],
    radius_m: Optional[float],
    start_pose: Sequence[float],
    terminal_pose: Sequence[float],
    cusp_poses: Sequence[Sequence[float]],
    directions: Sequence[str],
    points: Sequence[Sequence[float]],
) -> dict:
    return {
        "schema": "vln.carla.scene_entry_maneuver_geometry.v1",
        "maneuver_id": str(maneuver_id),
        "strategy": str(strategy),
        "word": None if word is None else str(word),
        "radius_m": None if radius_m is None else round(float(radius_m), 6),
        "start_pose": [round(float(value), 6) for value in start_pose],
        "terminal_pose": [round(float(value), 6) for value in terminal_pose],
        "cusp_poses": [
            [round(float(value), 6) for value in pose] for pose in cusp_poses
        ],
        "directions": [str(direction) for direction in directions],
        "points": [[round(float(x), 6), round(float(y), 6)] for x, y in points],
    }


def _hash_payload(payload: dict) -> str:
    return hashlib.sha256(
        json.dumps(payload, sort_keys=True).encode("utf-8")
    ).hexdigest()


def maneuver_geometry_hash(maneuver: EntryManeuverGeometry) -> str:
    """Direction-sensitive identity of one maneuver geometry."""

    if not isinstance(maneuver, EntryManeuverGeometry):
        raise TypeError("maneuver must be an EntryManeuverGeometry")
    return _hash_payload(
        _maneuver_geometry_hash_payload(
            maneuver_id=maneuver.maneuver_id,
            strategy=maneuver.strategy,
            word=maneuver.word,
            radius_m=maneuver.radius_m,
            start_pose=maneuver.start_pose,
            terminal_pose=maneuver.terminal_pose,
            cusp_poses=maneuver.cusp_poses,
            directions=maneuver.directions,
            points=maneuver.points,
        )
    )


def maneuver_record_geometry_hash(record: Any) -> str:
    """Recompute the geometry identity of a planner maneuver record.

    The record carries the same fields the planner hashed, so grounding can
    verify that the selected maneuver was not altered between planning and the
    swept assessment.
    """

    if not isinstance(record, Mapping):
        raise ValueError("maneuver record must be a mapping")
    start = record.get("start_pose")
    terminal = record.get("terminal_pose")
    if not isinstance(start, Mapping) or not isinstance(terminal, Mapping):
        raise ValueError("maneuver record has no start/terminal pose")
    cusps = record.get("cusp_poses") or ()
    directions = record.get("primitive_directions")
    if directions is None:
        raise ValueError("maneuver record has no primitive directions")
    points = record.get("points")
    if not isinstance(points, (list, tuple)):
        raise ValueError("maneuver record has no points")
    return _hash_payload(
        _maneuver_geometry_hash_payload(
            maneuver_id=record.get("maneuver_id", ""),
            strategy=record.get("strategy", ""),
            word=record.get("word"),
            radius_m=record.get("radius_m"),
            start_pose=(
                start.get("x_m"),
                start.get("y_m"),
                start.get("yaw_rad"),
            ),
            terminal_pose=(
                terminal.get("x_m"),
                terminal.get("y_m"),
                terminal.get("yaw_rad"),
            ),
            cusp_poses=[
                (pose[0], pose[1], pose[2]) for pose in cusps
            ],
            directions=directions,
            points=points,
        )
    )


def maneuver_route_points(
    maneuver: EntryManeuverGeometry,
) -> tuple[tuple[float, float], ...]:
    return tuple(maneuver.points)


def build_entry_maneuver_route(
    target: Any,
    maneuver: EntryManeuverGeometry,
    *,
    task_id: str,
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
) -> tuple[EntryRoute, dict]:
    """Build and audit one maneuver as a production ``EntryRoute``.

    The route uses the production segmenter, hash contract and geometry audit;
    only its sampled polyline differs from the profile route.
    """

    if not isinstance(maneuver, EntryManeuverGeometry):
        raise TypeError("maneuver must be an EntryManeuverGeometry")
    if type(task_id) is not str or not task_id.strip():
        raise ValueError("task_id must be a non-blank str")
    points = _dedupe_points(maneuver.points)
    if len(points) < 2:
        raise EntryGeometryError("maneuver route needs two distinct points")
    cumulative = tuple(cumulative_lengths(points))
    if cumulative[-1] <= 1e-6:
        raise EntryGeometryError("maneuver route has zero length")
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    terminal_heading = float(maneuver.terminal_pose[2])
    target_pose = (
        float(maneuver.terminal_pose[0]),
        float(maneuver.terminal_pose[1]),
    )
    segments = build_segments(
        points,
        cumulative,
        max_segment_distance_m=budget.max_segment_distance_m,
        target_heading_rad=terminal_heading,
    )
    bay_polygon = tuple(
        (float(x), float(y)) for x, y in getattr(target, "bay_polygon")
    )
    bay_id = str(getattr(target, "bay_id"))
    slot_node_id = str(getattr(target, "slot_node_id"))
    approach_node_id = str(getattr(target, "approach_node_id"))
    route_hash = entry_route_hash(
        points=points,
        segments=segments,
        target_pose=target_pose,
        target_heading_rad=terminal_heading,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        approach_node_id=approach_node_id,
    )
    route = EntryRoute(
        task_id=task_id,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        approach_node_id=approach_node_id,
        start_pose=tuple(float(value) for value in maneuver.start_pose),
        points=points,
        cumulative=cumulative,
        segments=segments,
        target_pose=target_pose,
        target_heading_rad=terminal_heading,
        bay_polygon=bay_polygon,
        footprint=target.footprint,
        obstacle_points=tuple(
            (float(x), float(y))
            for x, y in getattr(target, "obstacle_points", ()) or ()
        ),
        tolerances=tolerances,
        route_hash=route_hash,
        route_id=f"{bay_id}-scene-entry-{route_hash[:12]}",
        source=(
            f"scene-derived Entry maneuver {maneuver.maneuver_id} "
            f"({maneuver.strategy})"
        ),
    )
    audit = route_geometry_audit(route)
    return route, audit