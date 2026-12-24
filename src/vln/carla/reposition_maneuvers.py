"""Scene-derived pose-to-pose reposition maneuvers (CAP-18.03-08-05).

The production Alignment stage can finish inside its acceptance envelope while
the bound Entry route is still not execution-ready (CAP-18.03-08-04 run-03).
The wide staging search then finds a *different* Entry staging pose, but the
existing Alignment planner can only make millimetre-scale corrections: it has
no bounded pose-to-pose repositioning executor.

This module is the pure planning half of that executor. It derives a family of
maneuvers from the measured start pose, the searched staging pose, the vehicle
kinematics and the measured scene:

``FORWARD_STRAIGHT`` / ``REVERSE_STRAIGHT``
    The exact one-gear straight, when the two poses are collinear.
``FORWARD_DUBINS`` / ``REVERSE_DUBINS``
    The six Dubins words driven entirely forward or entirely in reverse.
``FORWARD_CUSP_REVERSE`` / ``REVERSE_CUSP_FORWARD``
    A measured lead along the start heading, a stop, then the opposite gear.
``REEDS_SHEPP_CUSP``
    One free cusp: two Dubins words with opposite gears and an explicitly
    sampled cusp pose. This is the bounded, multi-gear connection family; it is
    the class of motion a pure Dubins executor (the production Entry route)
    cannot represent.

Every candidate is evaluated with the existing production primitives:

* :func:`vln.carla.parking_geometry.turn_metrics` - steering demand, minimum
  radius, kinematic feasibility against the unchanged 45 deg / 3.0 m limits;
* :func:`vln.carla.parking_geometry.path_clearance` - sampled swept footprint
  against the measured obstacle points (the same helper the connector planner
  uses);
* :func:`vln.carla.parking_geometry.footprint_polygon_clearance` - the bay
  boundary is a painted polygon, not a point cloud, so it is checked edge to
  edge at every sampled pose;
* the unchanged Entry distance budget: reposition + planned Entry route must
  fit in the same 15 m allowance.

Nothing here hard-codes a staging pose, a bay id, a route or a threshold. The
module never moves a vehicle, talks to the Kernel or authorizes an execution.
It reports ``FEASIBLE``/``INFEASIBLE``/``SEARCH_EXHAUSTED`` with real reason
codes (:data:`REASON_KINEMATICS`, :data:`REASON_CLEARANCE`, ...).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_w6_alternative_connector import DUBINS_WORDS, dubins_candidate
from vln.carla.north_w6_connector_search import (
    Pose2D,
    Primitive,
    arc_primitive,
    line_primitive,
    sample_primitives,
)
from vln.carla.parking_geometry import (
    Footprint,
    footprint_clearance,
    footprint_polygon_clearance,
    path_clearance,
    turn_metrics,
)
from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
    cumulative_lengths,
    wrap_angle,
)
from vln.parking.alignment import AlignmentTolerances

__all__ = [
    "DIRECTION_FORWARD",
    "DIRECTION_REVERSE",
    "REASON_BUDGET",
    "REASON_CLEARANCE",
    "REASON_ENDPOINT",
    "REASON_EVIDENCE_STALE",
    "REASON_GEOMETRY",
    "REASON_KINEMATICS",
    "REASON_OCCUPANCY",
    "REPOSITION_STATUS_FEASIBLE",
    "REPOSITION_STATUS_INFEASIBLE",
    "REPOSITION_STATUS_SEARCH_EXHAUSTED",
    "REPOSITION_STATUS_UNKNOWN",
    "RepositionCandidate",
    "RepositionManeuver",
    "RepositionPhase",
    "RepositionPlan",
    "TurnRadiusSupport",
    "build_reposition_maneuvers",
    "build_reposition_phases",
    "derive_reposition_maneuvers",
    "derive_forward_only_reposition_maneuvers",
    "plan_reposition",
    "sample_maneuver",
    "staging_pose_preference",
]

DIRECTION_FORWARD = "FORWARD"
DIRECTION_REVERSE = "REVERSE"
DIRECTIONS = (DIRECTION_FORWARD, DIRECTION_REVERSE)

TOPOLOGY_FORWARD_STRAIGHT = "FORWARD_STRAIGHT"
TOPOLOGY_REVERSE_STRAIGHT = "REVERSE_STRAIGHT"
TOPOLOGY_FORWARD_DUBINS = "FORWARD_DUBINS"
TOPOLOGY_REVERSE_DUBINS = "REVERSE_DUBINS"
TOPOLOGY_FORWARD_CUSP_REVERSE = "FORWARD_CUSP_REVERSE"
TOPOLOGY_REVERSE_CUSP_FORWARD = "REVERSE_CUSP_FORWARD"
TOPOLOGY_DOUBLE_CUSP = "REVERSE_FORWARD_ARC_REVERSE"
TOPOLOGY_REVERSE_S_CURVE = "REVERSE_S_CURVE"
TOPOLOGY_FORWARD_S_CURVE = "FORWARD_S_CURVE"
TOPOLOGY_FORWARD_TURN_S_CURVE = "FORWARD_TURN_S_CURVE"
TOPOLOGY_REEDS_SHEPP = "REEDS_SHEPP_CUSP"

#: Terminal-heading capability of each maneuver family. ``CONTROLLED`` means
#: the construction explicitly drives the terminal heading to the goal heading
#: (Dubins / cusp / turn families); its predicted terminal heading must match
#: the goal to solver precision. ``PRESERVED`` means the primitives carry the
#: start heading through to the end (straight and S-curve families): the
#: family cannot independently change heading, so a goal heading outside the
#: production staging heading acceptance is not achievable and is rejected
#: before the maneuver can be accepted.
TERMINAL_HEADING_CONTROLLED = "CONTROLLED"
TERMINAL_HEADING_PRESERVED = "PRESERVED"
TOPOLOGY_TERMINAL_HEADING_CAPABILITY = {
    TOPOLOGY_FORWARD_STRAIGHT: TERMINAL_HEADING_PRESERVED,
    TOPOLOGY_REVERSE_STRAIGHT: TERMINAL_HEADING_PRESERVED,
    TOPOLOGY_FORWARD_DUBINS: TERMINAL_HEADING_CONTROLLED,
    TOPOLOGY_REVERSE_DUBINS: TERMINAL_HEADING_CONTROLLED,
    TOPOLOGY_FORWARD_CUSP_REVERSE: TERMINAL_HEADING_CONTROLLED,
    TOPOLOGY_REVERSE_CUSP_FORWARD: TERMINAL_HEADING_CONTROLLED,
    TOPOLOGY_DOUBLE_CUSP: TERMINAL_HEADING_CONTROLLED,
    TOPOLOGY_REVERSE_S_CURVE: TERMINAL_HEADING_PRESERVED,
    TOPOLOGY_FORWARD_S_CURVE: TERMINAL_HEADING_PRESERVED,
    TOPOLOGY_FORWARD_TURN_S_CURVE: TERMINAL_HEADING_CONTROLLED,
    TOPOLOGY_REEDS_SHEPP: TERMINAL_HEADING_CONTROLLED,
}

REPOSITION_STATUS_FEASIBLE = "FEASIBLE"
REPOSITION_STATUS_INFEASIBLE = "INFEASIBLE"
REPOSITION_STATUS_SEARCH_EXHAUSTED = "SEARCH_EXHAUSTED"
REPOSITION_STATUS_UNKNOWN = "UNKNOWN"

REASON_KINEMATICS = "KINEMATICS"
REASON_GEOMETRY = "GEOMETRY"
REASON_OCCUPANCY = "OCCUPANCY"
REASON_CLEARANCE = "CLEARANCE"
REASON_BUDGET = "BUDGET"
REASON_ENDPOINT = "ENDPOINT"
REASON_EVIDENCE_STALE = "EVIDENCE_STALE"

_SAMPLE_STEP_M = 0.10
_POINT_TOL_M = 1e-6
_EPS = 1e-9
#: A direction whose maximum primitive steering demand is below this is a
#: straight leg and needs no steering-support evidence.
_SUPPORT_EPS_DEG = 0.5
_ENDPOINT_POSITION_TOL_M = 0.25
_ENDPOINT_HEADING_TOL_DEG = 5.0
#: A heading-preserving family delivers terminal heading == start heading; the
#: goal heading is acceptable only when it is already inside the existing
#: production staging (Alignment) heading tolerance of that achievable
#: heading. This is the production Alignment threshold, not a new generic
#: endpoint tolerance. Families with CONTROLLED heading capability must match
#: the goal heading to numerical construction precision.
_HEADING_PRESERVING_GOAL_TOLERANCE_DEG = AlignmentTolerances().heading_deg
_TERMINAL_HEADING_SOLVER_TOL_RAD = 1e-6
#: Existing production Alignment distance budget (``AlignmentBudget``); the
#: reposition is an Alignment-class staging maneuver. The joint envelope is
#: EntryBudget(15 m) + AlignmentBudget(6 m) = 21 m; neither existing budget is
#: widened here.
DEFAULT_ALIGNMENT_BUDGET_M = 6.00
#: One bounded Alignment-class execution phase (``max_phase_distance_m``).
_MAX_PHASE_LENGTH_M = 1.30
#: Curved forward phases use shorter hand-offs. Run-01 of CAP-18.03-08-12
#: accumulated a 0.35 m endpoint miss over a 1.25 m S-curve phase, which the
#: next absolute phase could not recover. Shorter phases keep each hand-off
#: inside the production success tolerance without changing any threshold.
_MAX_FORWARD_CURVED_PHASE_LENGTH_M = 0.60
#: The final phase must leave room for the bounded terminal heading servo
#: (0.75 m) plus its 0.15 m path-tracking tail. Run-06 planned a 0.364 m final
#: phase, so the servo covered only ~0.20 m and stopped at 2.369 deg heading.
_MIN_TERMINAL_PHASE_LENGTH_M = 0.90

_DEFAULT_RADIUS_FACTORS = (1.10, 1.187, 1.25, 1.50, 1.75, 2.00, 2.50)
_DEFAULT_LEAD_DISTANCES_M = (0.50, 1.00, 1.25, 1.50, 1.65, 1.75, 2.00, 2.50)


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _single_arc_primitives(
    start: Pose2D,
    goal: Pose2D,
    radius_m: float,
    motion_turn: str,
) -> Optional[tuple[Primitive, ...]]:
    delta = wrap_angle(goal.yaw_rad - start.yaw_rad)
    if motion_turn == "L" and delta <= 1e-6:
        return None
    if motion_turn == "R" and delta >= -1e-6:
        return None
    try:
        arc = arc_primitive(start, float(radius_m), delta)
    except ValueError:
        return None
    if math.hypot(arc.end.x - goal.x, arc.end.y - goal.y) > 1e-4:
        return None
    if abs(wrap_angle(arc.end.yaw_rad - goal.yaw_rad)) > 1e-4:
        return None
    return (arc,)


class _DubinsPrimitives:
    def __init__(self, primitives: Sequence[Primitive]) -> None:
        self.primitives = tuple(primitives)


def _safe_dubins_candidate(
    start: Pose2D,
    target: Pose2D,
    radius_m: float,
    word: str,
    *,
    allow_single_arc: bool = False,
    **kwargs: Any,
) -> Any:
    if allow_single_arc and word in ("LSL", "RSR"):
        single = _single_arc_primitives(
            start,
            target,
            radius_m,
            "L" if word == "LSL" else "R",
        )
        if single is not None:
            return _DubinsPrimitives(single)
    try:
        return dubins_candidate(
            start, target, radius_m, word, **kwargs
        )
    except ValueError:
        # Dubins endpoints that produce a zero-length arc are degenerate for
        # this primitive representation; the other words/radii still apply.
        return None


@dataclass(frozen=True)
class TurnRadiusSupport:
    """Discrete supported turning radii per direction and motion-space turn.

    Radii are in metres.  ``L``/``R`` are motion-space path turns
    (``delta_psi_rad`` positive/negative), which is the frame the primitive
    generators and ``dubins_candidate`` use.  For reverse primitives the
    vehicle yaw changes by the same ``delta_psi_rad`` but the signed
    longitudinal displacement is negative, so a motion-space left turn maps to
    negative vehicle-frame curvature (RIGHT steering command) and vice versa.
    """

    forward_motion_left_m: tuple[float, ...] = ()
    forward_motion_right_m: tuple[float, ...] = ()
    reverse_motion_left_m: tuple[float, ...] = ()
    reverse_motion_right_m: tuple[float, ...] = ()

    def __post_init__(self) -> None:
        for name in (
            "forward_motion_left_m",
            "forward_motion_right_m",
            "reverse_motion_left_m",
            "reverse_motion_right_m",
        ):
            cleaned: list[float] = []
            for value in getattr(self, name):
                number = _finite(value, name)
                if number <= 0.0:
                    raise ValueError(f"{name} radii must be positive")
                if not any(
                    abs(number - existing) <= 1e-9 * max(1.0, abs(existing))
                    for existing in cleaned
                ):
                    cleaned.append(number)
            object.__setattr__(self, name, tuple(cleaned))

    @classmethod
    def symmetric(cls, radii_m: Sequence[float]) -> "TurnRadiusSupport":
        radii = tuple(float(value) for value in radii_m)
        return cls(radii, radii, radii, radii)

    def radii(self, direction: str, motion_turn: str) -> tuple[float, ...]:
        if motion_turn not in ("L", "R"):
            raise ValueError(f"unknown motion turn {motion_turn!r}")
        if direction == DIRECTION_FORWARD:
            return (
                self.forward_motion_left_m
                if motion_turn == "L"
                else self.forward_motion_right_m
            )
        if direction == DIRECTION_REVERSE:
            return (
                self.reverse_motion_left_m
                if motion_turn == "L"
                else self.reverse_motion_right_m
            )
        raise ValueError(f"unknown direction {direction!r}")

    def ordered_radii(self, direction: str) -> tuple[float, ...]:
        ordered: list[float] = []
        for motion_turn in ("L", "R"):
            for radius in self.radii(direction, motion_turn):
                if not _radius_in(ordered, radius):
                    ordered.append(radius)
        return tuple(ordered)

    def common_radii(self, direction: str) -> tuple[float, ...]:
        right = self.radii(direction, "R")
        return tuple(
            radius
            for radius in self.radii(direction, "L")
            if _radius_in(right, radius)
        )

    def has_radius(
        self, direction: str, motion_turn: str, radius: float
    ) -> bool:
        return _radius_in(self.radii(direction, motion_turn), radius)


def _radius_in(radii: Sequence[float], radius: float) -> bool:
    number = float(radius)
    return any(
        abs(number - existing) <= 1e-9 * max(1.0, abs(existing))
        for existing in radii
    )


def _word_radius_allowed(
    support: TurnRadiusSupport,
    direction: str,
    word: str,
    radius: float,
) -> bool:
    letters = {character for character in word if character in ("L", "R")}
    if not letters:
        return False
    if letters == {"L"}:
        return support.has_radius(direction, "L", radius)
    if letters == {"R"}:
        return support.has_radius(direction, "R", radius)
    return support.has_radius(
        direction, "L", radius
    ) and support.has_radius(direction, "R", radius)


def _support_from_factors(
    factors: Sequence[float], rmin: float
) -> TurnRadiusSupport:
    return TurnRadiusSupport.symmetric(
        tuple(float(factor) * rmin for factor in factors)
    )


def _pose3(value: Any, name: str) -> tuple[float, float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(f"{name} must be an (x, y, yaw_rad) triple")
    return (
        _finite(value[0], f"{name}.x"),
        _finite(value[1], f"{name}.y"),
        _finite(value[2], f"{name}.yaw_rad"),
    )


def staging_pose_preference(
    current_pose: Sequence[float],
    staging_pose: Sequence[float],
    *,
    heading_tol_rad: float = math.radians(0.5),
    lateral_tol_m: float = 0.05,
    min_behind_m: float = 0.5,
) -> tuple[int, float]:
    """Rank a staging row without running the expensive maneuver search.

    A staging pose on the measured heading line behind the vehicle connects
    with the measured zero-steer reverse straight. That is the only
    production-validated reverse leg with no reverse-arc steering evidence, so
    it is tried before nearer poses whose connection needs an S-curve or a
    reverse arc. ``(0, distance)`` sorts ahead of ``(1, distance)``.
    """

    current = _pose3(current_pose, "current_pose")
    staging = _pose3(staging_pose, "staging_pose")
    dx = staging[0] - current[0]
    dy = staging[1] - current[1]
    heading = current[2]
    lateral = abs(-dx * math.sin(heading) + dy * math.cos(heading))
    behind = -(dx * math.cos(heading) + dy * math.sin(heading))
    heading_delta = abs(wrap_angle(staging[2] - heading))
    straight = (
        behind >= float(min_behind_m)
        and lateral <= float(lateral_tol_m)
        and heading_delta <= float(heading_tol_rad)
    )
    return (0 if straight else 1, math.hypot(dx, dy))


def _dedupe_points(
    points: Sequence[Sequence[float]],
) -> tuple[tuple[float, float], ...]:
    deduped: list[tuple[float, float]] = []
    for point in points:
        if not isinstance(point, (tuple, list)) or len(point) != 2:
            raise ValueError("route points must be (x, y) pairs")
        x = _finite(point[0], "point.x")
        y = _finite(point[1], "point.y")
        if deduped and math.hypot(x - deduped[-1][0], y - deduped[-1][1]) <= _POINT_TOL_M:
            continue
        deduped.append((x, y))
    return tuple(deduped)


def _path_length(points: Sequence[Sequence[float]]) -> float:
    return sum(
        math.hypot(
            points[index][0] - points[index - 1][0],
            points[index][1] - points[index - 1][1],
        )
        for index in range(1, len(points))
    )


def _reverse_dubins_primitives(
    start_pose: Pose2D,
    goal_pose: Pose2D,
    radius_m: float,
    word: str,
    *,
    allow_single_arc: bool = False,
) -> Optional[tuple[Primitive, ...]]:
    """Dubins primitives whose motion is driven in reverse.

    A reverse path from ``S`` to ``T`` is a forward Dubins path between the
    heading-reversed poses; the vehicle yaw at each sample is the motion
    tangent minus pi.
    """

    start_rev = Pose2D(start_pose.x, start_pose.y, wrap_angle(start_pose.yaw_rad + math.pi))
    goal_rev = Pose2D(goal_pose.x, goal_pose.y, wrap_angle(goal_pose.yaw_rad + math.pi))
    candidate = _safe_dubins_candidate(
        start_rev,
        goal_rev,
        radius_m,
        word,
        allow_single_arc=allow_single_arc,
    )
    if candidate is None:
        return None
    return tuple(candidate.primitives)


def _reverse_line(start_pose: Pose2D, length_m: float) -> Primitive:
    """A reverse straight in motion space (start heading already flipped)."""

    motion_start = Pose2D(start_pose.x, start_pose.y, wrap_angle(start_pose.yaw_rad + math.pi))
    return line_primitive(motion_start, length_m)


@dataclass(frozen=True)
class RepositionPhase:
    """One bounded, single-gear execution phase of a reposition maneuver."""

    phase_index: int
    direction: str
    points: tuple[tuple[float, float], ...]
    start_station_m: float
    end_station_m: float
    length_m: float
    start_pose: tuple[float, float, float]
    end_pose: tuple[float, float, float]

    def __post_init__(self) -> None:
        if type(self.phase_index) is not int or self.phase_index < 0:
            raise ValueError("phase_index must be a non-negative int")
        if self.direction not in DIRECTIONS:
            raise ValueError(f"unknown direction {self.direction!r}")
        if len(self.points) < 2:
            raise ValueError("a reposition phase needs at least two points")
        for name in ("start_station_m", "end_station_m", "length_m"):
            value = _finite(getattr(self, name), name)
            if value < 0.0:
                raise ValueError(f"{name} must be non-negative")
        if self.end_station_m + _EPS < self.start_station_m:
            raise ValueError("phase stations are not monotonic")
        for pose in (self.start_pose, self.end_pose):
            if len(pose) != 3 or any(
                not math.isfinite(float(value)) for value in pose
            ):
                raise ValueError("phase poses must be finite (x, y, yaw) triples")

    @property
    def reverse(self) -> bool:
        return self.direction == DIRECTION_REVERSE

    def to_metadata(self) -> dict:
        return {
            "phase_index": self.phase_index,
            "direction": self.direction,
            "reverse": self.reverse,
            "point_count": len(self.points),
            "start_station_m": round(self.start_station_m, 4),
            "end_station_m": round(self.end_station_m, 4),
            "length_m": round(self.length_m, 4),
            "start_pose": {
                "x": round(self.start_pose[0], 4),
                "y": round(self.start_pose[1], 4),
                "yaw_deg": round(math.degrees(self.start_pose[2]), 4),
            },
            "end_pose": {
                "x": round(self.end_pose[0], 4),
                "y": round(self.end_pose[1], 4),
                "yaw_deg": round(math.degrees(self.end_pose[2]), 4),
            },
            "points": [[round(x, 4), round(y, 4)] for x, y in self.points],
        }


@dataclass(frozen=True)
class RepositionManeuver:
    """One complete pose-to-pose connection with explicit gear changes."""

    maneuver_id: str
    topology: str
    start_pose: tuple[float, float, float]
    goal_pose: tuple[float, float, float]
    primitives: tuple[Primitive, ...]
    points: tuple[tuple[float, float], ...]
    directions: tuple[str, ...]
    cusp_poses: tuple[tuple[float, float, float], ...] = ()
    radius_m: Optional[float] = None
    notes: tuple[str, ...] = ()
    gear_sequence: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not self.maneuver_id.strip():
            raise ValueError("maneuver_id must be non-blank")
        if len(self.points) < 2:
            raise ValueError("a reposition maneuver needs at least two points")
        if self.primitives and len(self.directions) != len(self.primitives):
            raise ValueError("directions must align one-to-one with primitives")
        transitions = 0
        for index in range(1, len(self.primitives)):
            previous = self.primitives[index - 1]
            current = self.primitives[index]
            if math.hypot(
                previous.end.x - current.start.x,
                previous.end.y - current.start.y,
            ) > 1e-6:
                raise ValueError("reposition primitives are not position-continuous")
            gap = abs(wrap_angle(previous.end.yaw_rad - current.start.yaw_rad))
            if self.directions[index] == self.directions[index - 1]:
                if gap > 1e-6:
                    raise ValueError("heading discontinuity inside one gear")
            else:
                transitions += 1
                if abs(gap - math.pi) > 1e-6:
                    raise ValueError("a gear change must flip the motion heading by pi")
        if len(self.cusp_poses) != transitions:
            raise ValueError("one cusp pose per gear change is required")

    @property
    def path_length_m(self) -> float:
        return _path_length(self.points)

    @property
    def gear_transitions(self) -> int:
        return max(0, len(self.gear_sequence) - 1)

    def to_metadata(self) -> dict:
        return {
            "maneuver_id": self.maneuver_id,
            "topology": self.topology,
            "start_pose": {
                "x": round(self.start_pose[0], 6),
                "y": round(self.start_pose[1], 6),
                "yaw_deg": round(math.degrees(self.start_pose[2]), 6),
            },
            "goal_pose": {
                "x": round(self.goal_pose[0], 6),
                "y": round(self.goal_pose[1], 6),
                "yaw_deg": round(math.degrees(self.goal_pose[2]), 6),
            },
            "radius_m": None if self.radius_m is None else round(self.radius_m, 4),
            "point_count": len(self.points),
            "path_length_m": round(self.path_length_m, 4),
            "gear_sequence": list(self.gear_sequence),
            "cusp_poses": [
                {
                    "x": round(pose[0], 4),
                    "y": round(pose[1], 4),
                    "yaw_deg": round(math.degrees(pose[2]), 4),
                }
                for pose in self.cusp_poses
            ],
            "primitive_count": len(self.primitives),
            "notes": list(self.notes),
        }


@dataclass(frozen=True)
class RepositionCandidate:
    maneuver: RepositionManeuver
    feasible: bool
    reasons: tuple[str, ...]
    reason_code: Optional[str]
    required_steer_deg: Optional[float]
    min_radius_m: Optional[float]
    min_obstacle_clearance_m: Optional[float]
    min_boundary_clearance_m: Optional[float]
    endpoint_position_error_m: float
    endpoint_heading_error_deg: float
    total_budget_m: float
    remaining_budget_m: float
    telemetry: Mapping[str, Any] = field(default_factory=dict)
    dynamic_obstacle_check: Optional[Mapping[str, Any]] = None

    def to_metadata(self) -> dict:
        return {
            "maneuver": self.maneuver.to_metadata(),
            "feasible": self.feasible,
            "reasons": list(self.reasons),
            "reason_code": self.reason_code,
            "required_steer_deg": self.required_steer_deg,
            "min_radius_m": self.min_radius_m,
            "min_obstacle_clearance_m": self.min_obstacle_clearance_m,
            "min_boundary_clearance_m": self.min_boundary_clearance_m,
            "endpoint_position_error_m": round(self.endpoint_position_error_m, 4),
            "endpoint_heading_error_deg": round(
                self.endpoint_heading_error_deg, 4
            ),
            "total_budget_m": round(self.total_budget_m, 4),
            "remaining_budget_m": round(self.remaining_budget_m, 4),
            "telemetry": dict(self.telemetry),
            "dynamic_obstacle_check": (
                None
                if self.dynamic_obstacle_check is None
                else dict(self.dynamic_obstacle_check)
            ),
        }


@dataclass(frozen=True)
class RepositionPlan:
    status: str
    reasons: tuple[str, ...]
    selected: Optional[RepositionCandidate]
    candidates: tuple[RepositionCandidate, ...]
    checked: int
    search_space: Mapping[str, Any] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return self.status == REPOSITION_STATUS_FEASIBLE and self.selected is not None

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.reposition_plan.v1",
            "status": self.status,
            "ok": self.ok,
            "reasons": list(self.reasons),
            "checked": self.checked,
            "selected": None if self.selected is None else self.selected.to_metadata(),
            "candidates": [item.to_metadata() for item in self.candidates[:10]],
            "search_space": dict(self.search_space),
        }


def _sample_direction_poses(
    primitives: Sequence[Primitive],
    directions: Sequence[str],
    *,
    step_m: float = _SAMPLE_STEP_M,
) -> tuple[tuple[float, float, float, float, str, int], ...]:
    """Samples as ``(station, x, y, vehicle_yaw, direction, primitive_index)``."""

    samples = sample_primitives(primitives, step_m)
    rows: list[tuple[float, float, float, float, str, int]] = []
    for sample in samples:
        direction = directions[sample.primitive_index]
        yaw = (
            sample.yaw_rad
            if direction == DIRECTION_FORWARD
            else wrap_angle(sample.yaw_rad + math.pi)
        )
        rows.append(
            (
                float(sample.station_m),
                float(sample.x),
                float(sample.y),
                float(yaw),
                direction,
                int(sample.primitive_index),
            )
        )
    return tuple(rows)


def sample_maneuver(
    maneuver: RepositionManeuver,
    *,
    step_m: float = _SAMPLE_STEP_M,
) -> tuple[tuple[float, float, float, float, str, int], ...]:
    """Vehicle-yaw samples of one maneuver (reverse samples are flipped back)."""

    if not isinstance(maneuver, RepositionManeuver):
        raise TypeError("maneuver must be a RepositionManeuver")
    return _sample_direction_poses(
        maneuver.primitives, maneuver.directions, step_m=step_m
    )


def _build_phases(
    maneuver: RepositionManeuver,
    *,
    step_m: float = _SAMPLE_STEP_M,
    max_phase_length_m: float = _MAX_PHASE_LENGTH_M,
) -> tuple[RepositionPhase, ...]:
    rows = sample_maneuver(maneuver, step_m=step_m)
    if len(rows) < 2:
        raise ValueError("sampled maneuver has fewer than two poses")
    groups: list[list[tuple[float, float, float, float, str, int]]] = []
    for row in rows:
        if not groups:
            groups.append([row])
            continue
        if groups[-1][-1][4] != row[4]:
            # The cusp point is the previous sample's position with the
            # vehicle yaw unchanged; sample_primitives emits the first
            # step of the new gear 0.1 m later, so carry the exact cusp
            # point into the new phase to keep the phases continuous.
            previous = groups[-1][-1]
            groups.append(
                [
                    (
                        previous[0],
                        previous[1],
                        previous[2],
                        previous[3],
                        row[4],
                        row[5],
                    )
                ]
            )
        groups[-1].append(row)
    phases: list[RepositionPhase] = []
    for group_index, group in enumerate(groups):
        group_limit = max_phase_length_m
        group_yaw_change = sum(
            abs(wrap_angle(group[index + 1][3] - group[index][3]))
            for index in range(len(group) - 1)
        )
        if group and group[0][4] == DIRECTION_FORWARD and len(group) > 1:
            if group_yaw_change > math.radians(5.0):
                group_limit = min(
                    group_limit, _MAX_FORWARD_CURVED_PHASE_LENGTH_M
                )
        # Reserve a servo-capable final phase only when the final leg still
        # has heading to converge. A straight final leg keeps its historical
        # split (position-only hand-off is sufficient there).
        is_final_group = (
            group_index == len(groups) - 1
            and group_yaw_change > math.radians(0.5)
        )
        chunk_start = 0
        while chunk_start < len(group) - 1:
            chunk_end = chunk_start
            group_remaining = group[-1][0] - group[chunk_start][0]
            forced_end = False
            if is_final_group and group_remaining > group_limit + _EPS:
                if group_remaining <= max_phase_length_m + _EPS:
                    chunk_end = len(group) - 1
                    forced_end = True
                elif (
                    group_remaining - group_limit
                    < _MIN_TERMINAL_PHASE_LENGTH_M
                ):
                    # Rebalance the last two hand-offs so the final phase can
                    # run the full terminal heading servo on real path.
                    target_station = (
                        group[-1][0] - _MIN_TERMINAL_PHASE_LENGTH_M
                    )
                    while (
                        chunk_end + 1 < len(group)
                        and group[chunk_end + 1][0]
                        <= target_station + _EPS
                    ):
                        chunk_end += 1
                    if chunk_end == chunk_start:
                        chunk_end = chunk_start + 1
                    forced_end = True
            if not forced_end:
                while chunk_end + 1 < len(group):
                    candidate_length = (
                        group[chunk_end + 1][0] - group[chunk_start][0]
                    )
                    if candidate_length > group_limit + _EPS:
                        break
                    chunk_end += 1
            if chunk_end == chunk_start:
                chunk_end = chunk_start + 1
            points = _dedupe_points(
                [(row[1], row[2]) for row in group[chunk_start : chunk_end + 1]]
            )
            if len(points) >= 2:
                start_row = group[chunk_start]
                end_row = group[chunk_end]
                length = end_row[0] - start_row[0]
                phases.append(
                    RepositionPhase(
                        phase_index=len(phases),
                        direction=start_row[4],
                        points=points,
                        start_station_m=start_row[0],
                        end_station_m=end_row[0],
                        length_m=length,
                        start_pose=(start_row[1], start_row[2], start_row[3]),
                        end_pose=(end_row[1], end_row[2], end_row[3]),
                    )
                )
            chunk_start = chunk_end
    return tuple(phases)


def build_reposition_phases(
    maneuver: RepositionManeuver,
    *,
    step_m: float = _SAMPLE_STEP_M,
    max_phase_length_m: float = _MAX_PHASE_LENGTH_M,
) -> tuple[RepositionPhase, ...]:
    """Split a maneuver into bounded single-gear execution phases."""

    if not isinstance(maneuver, RepositionManeuver):
        raise TypeError("maneuver must be a RepositionManeuver")
    return _build_phases(
        maneuver, step_m=step_m, max_phase_length_m=max_phase_length_m
    )


def build_reposition_maneuvers(**kwargs: Any) -> tuple[RepositionManeuver, ...]:
    """Alias kept explicit for callers that use the ``build_*`` naming."""

    return derive_reposition_maneuvers(**kwargs)


def _accept_maneuver(
    *,
    maneuver_id: str,
    topology: str,
    start_pose: tuple[float, float, float],
    goal_pose: tuple[float, float, float],
    primitives: Sequence[Primitive],
    directions: Sequence[str],
    cusp_poses: Sequence[tuple[float, float, float]] = (),
    radius_m: Optional[float] = None,
    notes: Sequence[str] = (),
    max_length_m: Optional[float] = None,
) -> Optional[RepositionManeuver]:
    if not primitives:
        return None
    rows = _sample_direction_poses(primitives, directions)
    points = _dedupe_points([(row[1], row[2]) for row in rows])
    if len(points) < 2:
        return None
    length = _path_length(points)
    if max_length_m is not None and length > max_length_m + 1e-6:
        return None
    if math.hypot(points[-1][0] - goal_pose[0], points[-1][1] - goal_pose[1]) > 5e-3:
        return None
    if math.hypot(points[0][0] - start_pose[0], points[0][1] - start_pose[1]) > 5e-3:
        return None
    # Predicted terminal heading comes from the sampled trajectory, not from
    # the goal pose. Check the requested terminal heading against this
    # topology's actual heading capability before accepting the maneuver.
    predicted_terminal_yaw = rows[-1][3]
    terminal_heading_residual = abs(
        wrap_angle(predicted_terminal_yaw - goal_pose[2])
    )
    capability = TOPOLOGY_TERMINAL_HEADING_CAPABILITY.get(topology)
    if capability == TERMINAL_HEADING_PRESERVED:
        if terminal_heading_residual > math.radians(
            _HEADING_PRESERVING_GOAL_TOLERANCE_DEG
        ) + _EPS:
            return None
    elif capability == TERMINAL_HEADING_CONTROLLED:
        if terminal_heading_residual > _TERMINAL_HEADING_SOLVER_TOL_RAD + _EPS:
            return None
    else:
        # An unclassified topology cannot prove its terminal-heading
        # capability; fail closed rather than silently accepting it.
        return None
    gear_sequence: list[str] = []
    for direction in directions:
        if not gear_sequence or gear_sequence[-1] != direction:
            gear_sequence.append(direction)
    try:
        return RepositionManeuver(
            maneuver_id=maneuver_id,
            topology=topology,
            start_pose=start_pose,
            goal_pose=goal_pose,
            primitives=tuple(primitives),
            points=points,
            directions=tuple(directions),
            cusp_poses=tuple(cusp_poses),
            radius_m=radius_m,
            notes=tuple(notes),
            gear_sequence=tuple(gear_sequence),
        )
    except ValueError:
        return None


def derive_reposition_maneuvers(
    *,
    start_pose: Sequence[float],
    goal_pose: Sequence[float],
    wheelbase_m: float = WHEELBASE,
    max_steer_rad: float = MAX_STEER_EFF,
    radius_factors: Sequence[float] = _DEFAULT_RADIUS_FACTORS,
    max_path_length_m: Optional[float] = None,
    max_candidates: int = 640,
    include_reeds_shepp: bool = True,
    turn_support: Optional[TurnRadiusSupport] = None,
) -> tuple[RepositionManeuver, ...]:
    """Derive genuinely different topologies between two measured poses."""

    start = _pose3(start_pose, "start_pose")
    goal = _pose3(goal_pose, "goal_pose")
    wheelbase = _finite(wheelbase_m, "wheelbase_m")
    max_steer = _finite(max_steer_rad, "max_steer_rad")
    if wheelbase <= 0.0:
        raise ValueError("wheelbase_m must be positive")
    if not 0.0 < max_steer < math.pi / 2.0:
        raise ValueError("max_steer_rad must be in (0, pi/2)")
    factors = tuple(_finite(value, "radius_factor") for value in radius_factors)
    if not factors or any(value <= 1.0 + _EPS for value in factors):
        raise ValueError("radius factors must be > 1")
    if type(max_candidates) is not int or max_candidates < 1:
        raise ValueError("max_candidates must be a positive int")
    limit = None
    if max_path_length_m is not None:
        limit = _finite(max_path_length_m, "max_path_length_m")
        if limit <= 0.0:
            raise ValueError("max_path_length_m must be positive")

    start2d = Pose2D(*start)
    goal2d = Pose2D(*goal)
    rmin = wheelbase / math.tan(max_steer)
    support = (
        turn_support
        if turn_support is not None
        else _support_from_factors(factors, rmin)
    )
    support_aligned = turn_support is not None
    forward_radii = support.ordered_radii(DIRECTION_FORWARD)
    reverse_radii = support.ordered_radii(DIRECTION_REVERSE)
    combined_radii: list[float] = list(forward_radii)
    for radius in reverse_radii:
        if not _radius_in(combined_radii, radius):
            combined_radii.append(radius)
    forward_common_radii = support.common_radii(DIRECTION_FORWARD)
    reverse_common_radii = support.common_radii(DIRECTION_REVERSE)
    dx = goal[0] - start[0]
    dy = goal[1] - start[1]
    displacement = math.hypot(dx, dy)
    heading = start[2]
    forward = (math.cos(heading), math.sin(heading))
    longitudinal = dx * forward[0] + dy * forward[1]

    maneuvers: list[RepositionManeuver] = []
    seen: set[tuple] = set()

    def add(maneuver: Optional[RepositionManeuver]) -> None:
        if maneuver is None:
            return
        stride = max(1, len(maneuver.points) // 16)
        signature = (
            maneuver.gear_sequence,
            tuple(
                (round(x, 2), round(y, 2))
                for x, y in maneuver.points[::stride]
            ),
        )
        if signature in seen:
            return
        seen.add(signature)
        if len(maneuvers) < max_candidates:
            maneuvers.append(maneuver)

    # 1. Exact single-gear straights (collinear poses only).
    if displacement > 1e-3 and abs(wrap_angle(goal[2] - start[2])) < 1e-3:
        cross = abs(dx * math.sin(heading) - dy * math.cos(heading))
        if cross < 1e-3:
            if longitudinal > 1e-6:
                add(
                    _accept_maneuver(
                        maneuver_id=f"{TOPOLOGY_FORWARD_STRAIGHT}_L{longitudinal:.3f}",
                        topology=TOPOLOGY_FORWARD_STRAIGHT,
                        start_pose=start,
                        goal_pose=goal,
                        primitives=(line_primitive(start2d, longitudinal),),
                        directions=(DIRECTION_FORWARD,),
                        notes=("exact forward straight between the measured poses",),
                        max_length_m=limit,
                    )
                )
            elif longitudinal < -1e-6:
                add(
                    _accept_maneuver(
                        maneuver_id=f"{TOPOLOGY_REVERSE_STRAIGHT}_L{-longitudinal:.3f}",
                        topology=TOPOLOGY_REVERSE_STRAIGHT,
                        start_pose=start,
                        goal_pose=goal,
                        primitives=(_reverse_line(start2d, -longitudinal),),
                        directions=(DIRECTION_REVERSE,),
                        notes=("exact reverse straight between the measured poses",),
                        max_length_m=limit,
                    )
                )

    # 2. Pure forward and pure reverse Dubins words.
    for radius in combined_radii:
        if len(maneuvers) >= max_candidates:
            break
        for word in DUBINS_WORDS:
            if len(maneuvers) >= max_candidates:
                break
            if _word_radius_allowed(
                support, DIRECTION_FORWARD, word, radius
            ):
                forward_candidate = _safe_dubins_candidate(
                    start2d,
                    goal2d,
                    radius,
                    word,
                    allow_single_arc=support_aligned,
                )
                if forward_candidate is not None:
                    add(
                        _accept_maneuver(
                            maneuver_id=(
                                f"{TOPOLOGY_FORWARD_DUBINS}_{word}_r{radius:.2f}"
                            ),
                            topology=TOPOLOGY_FORWARD_DUBINS,
                            start_pose=start,
                            goal_pose=goal,
                            primitives=forward_candidate.primitives,
                            directions=(DIRECTION_FORWARD,)
                            * len(forward_candidate.primitives),
                            radius_m=radius,
                            notes=("forward-only Dubins connection",),
                            max_length_m=limit,
                        )
                    )
            if _word_radius_allowed(
                support, DIRECTION_REVERSE, word, radius
            ):
                reverse_primitives = _reverse_dubins_primitives(
                    start2d,
                    goal2d,
                    radius,
                    word,
                    allow_single_arc=support_aligned,
                )
                if reverse_primitives is not None:
                    add(
                        _accept_maneuver(
                            maneuver_id=(
                                f"{TOPOLOGY_REVERSE_DUBINS}_{word}_r{radius:.2f}"
                            ),
                            topology=TOPOLOGY_REVERSE_DUBINS,
                            start_pose=start,
                            goal_pose=goal,
                            primitives=reverse_primitives,
                            directions=(DIRECTION_REVERSE,)
                            * len(reverse_primitives),
                            radius_m=radius,
                            notes=("reverse-only Dubins connection",),
                            max_length_m=limit,
                        )
                    )

    # 3. One measured lead then the opposite gear.
    lead_distances = sorted(set(_DEFAULT_LEAD_DISTANCES_M))
    for lead in lead_distances:
        if len(maneuvers) >= max_candidates:
            break
        if lead > displacement + 1.0:
            continue
        cusp_forward = Pose2D(
            start[0] + forward[0] * lead,
            start[1] + forward[1] * lead,
            start[2],
        )
        lead_primitive = line_primitive(start2d, lead)
        cusp_pose = (cusp_forward.x, cusp_forward.y, cusp_forward.yaw_rad)
        for radius in reverse_radii:
            if len(maneuvers) >= max_candidates:
                break
            for word in DUBINS_WORDS:
                if len(maneuvers) >= max_candidates:
                    break
                if not _word_radius_allowed(
                    support, DIRECTION_REVERSE, word, radius
                ):
                    continue
                reverse_primitives = _reverse_dubins_primitives(
                    cusp_forward,
                    goal2d,
                    radius,
                    word,
                    allow_single_arc=support_aligned,
                )
                if reverse_primitives is not None:
                    add(
                        _accept_maneuver(
                            maneuver_id=(
                                f"{TOPOLOGY_FORWARD_CUSP_REVERSE}_L{lead:.2f}_"
                                f"{word}_r{radius:.2f}"
                            ),
                            topology=TOPOLOGY_FORWARD_CUSP_REVERSE,
                            start_pose=start,
                            goal_pose=goal,
                            primitives=(lead_primitive,) + reverse_primitives,
                            directions=(DIRECTION_FORWARD,)
                            + (DIRECTION_REVERSE,) * len(reverse_primitives),
                            cusp_poses=(cusp_pose,),
                            radius_m=radius,
                            notes=(
                                "forward lead along the start heading, stop, "
                                "then reverse Dubins to the staging pose",
                            ),
                            max_length_m=limit,
                        )
                    )
        # Reverse lead: back up along -heading, stop, then forward Dubins.
        motion_start = Pose2D(
            start[0], start[1], wrap_angle(start[2] + math.pi)
        )
        reverse_lead = line_primitive(motion_start, lead)
        cusp_reverse = Pose2D(
            start[0] - forward[0] * lead,
            start[1] - forward[1] * lead,
            start[2],
        )
        cusp_reverse_pose = (
            cusp_reverse.x,
            cusp_reverse.y,
            cusp_reverse.yaw_rad,
        )
        for radius in forward_radii:
            if len(maneuvers) >= max_candidates:
                break
            for word in DUBINS_WORDS:
                if len(maneuvers) >= max_candidates:
                    break
                if not _word_radius_allowed(
                    support, DIRECTION_FORWARD, word, radius
                ):
                    continue
                forward_candidate = _safe_dubins_candidate(
                    cusp_reverse,
                    goal2d,
                    radius,
                    word,
                    allow_single_arc=support_aligned,
                )
                if forward_candidate is not None:
                    add(
                        _accept_maneuver(
                            maneuver_id=(
                                f"{TOPOLOGY_REVERSE_CUSP_FORWARD}_L{lead:.2f}_"
                                f"{word}_r{radius:.2f}"
                            ),
                            topology=TOPOLOGY_REVERSE_CUSP_FORWARD,
                            start_pose=start,
                            goal_pose=goal,
                            primitives=(reverse_lead,)
                            + forward_candidate.primitives,
                            directions=(DIRECTION_REVERSE,)
                            + (DIRECTION_FORWARD,)
                            * len(forward_candidate.primitives),
                            cusp_poses=(cusp_reverse_pose,),
                            radius_m=radius,
                            notes=(
                                "reverse lead along -heading, stop, then "
                                "forward Dubins to the staging pose",
                            ),
                            max_length_m=limit,
                        )
                    )

    # 4. Forward S-curve with straight reverse/forward leads. This topology uses
    #    only the reliable controllers for this scene: straight reverse, a
    #    forward S-curve, and a straight final leg. The reverse straight clears
    #    the bay line without steering; the forward S shifts laterally and
    #    returns the heading; the final straight lands on the staging pose.
    left = (-math.sin(start[2]), math.cos(start[2]))
    lateral_goal = dx * left[0] + dy * left[1]
    for radius in forward_common_radii:
        if len(maneuvers) >= max_candidates:
            break
        ratio = abs(lateral_goal) / (2.0 * radius)
        if ratio > 1.0 - 1e-9:
            continue
        psi = math.acos(max(-1.0, min(1.0, 1.0 - ratio)))
        if psi <= 1e-6:
            continue
        sign = 1.0 if lateral_goal >= 0.0 else -1.0
        motion_yaw = wrap_angle(start[2] + math.pi)
        for lead in tuple(index * 0.25 for index in range(0, 25)):
            if len(maneuvers) >= max_candidates:
                break
            lead_primitive = (
                line_primitive(
                    Pose2D(start[0], start[1], motion_yaw), lead
                )
                if lead > 1e-9
                else None
            )
            base = (
                Pose2D(lead_primitive.end.x, lead_primitive.end.y, start[2])
                if lead_primitive is not None
                else start2d
            )
            first = arc_primitive(base, radius, psi * sign)
            second = arc_primitive(first.end, radius, -psi * sign)
            hx, hy = math.cos(start[2]), math.sin(start[2])
            along = (
                (goal[0] - second.end.x) * hx
                + (goal[1] - second.end.y) * hy
            )
            lateral = (
                -(goal[0] - second.end.x) * hy
                + (goal[1] - second.end.y) * hx
            )
            if abs(lateral) > 0.02:
                continue
            final = None
            final_direction = None
            if along > 0.05:
                final = line_primitive(
                    Pose2D(second.end.x, second.end.y, start[2]), along
                )
                final_direction = DIRECTION_FORWARD
            elif along < -0.05:
                final = line_primitive(
                    Pose2D(second.end.x, second.end.y, motion_yaw), -along
                )
                final_direction = DIRECTION_REVERSE
            primitives = (
                ((lead_primitive,) if lead_primitive is not None else ())
                + (first, second)
                + ((final,) if final is not None else ())
            )
            directions = (
                ((DIRECTION_REVERSE,) if lead_primitive is not None else ())
                + (DIRECTION_FORWARD, DIRECTION_FORWARD)
                + ((final_direction,) if final is not None else ())
            )
            cusp_poses: list[tuple[float, float, float]] = []
            if lead_primitive is not None:
                cusp_poses.append((base.x, base.y, base.yaw_rad))
            if final is not None and final_direction == DIRECTION_REVERSE:
                cusp_poses.append(
                    (second.end.x, second.end.y, second.end.yaw_rad)
                )
            add(
                _accept_maneuver(
                    maneuver_id=(
                        f"{TOPOLOGY_FORWARD_S_CURVE}_L{lead:.2f}_"
                        f"P{math.degrees(psi):.2f}_r{radius:.2f}"
                    ),
                    topology=TOPOLOGY_FORWARD_S_CURVE,
                    start_pose=start,
                    goal_pose=goal,
                    primitives=primitives,
                    directions=directions,
                    cusp_poses=tuple(cusp_poses),
                    radius_m=radius,
                    notes=(
                        "reverse straight clear, forward S-curve, straight "
                        "final leg; no reverse arc",
                    ),
                    max_length_m=limit,
                )
            )

    # 4b. Forward heading-correction turn followed by an equal-heading forward
    #     S-curve.  The plain S family only connects poses with the same
    #     heading; a measured start that is off the aisle heading (run-27: 30
    #     deg) therefore had no forward-only connection and fell back to a
    #     reverse lead into the blocked rear space.  A turn at the legal radius
    #     aligns the heading, then the S absorbs the lateral/longitudinal
    #     offset.  All segments are forward.
    heading_delta = wrap_angle(goal[2] - start[2])
    if abs(heading_delta) > 1e-3:
        turn_side = "L" if heading_delta > 0.0 else "R"
        for turn_radius in support.radii(DIRECTION_FORWARD, turn_side):
            if len(maneuvers) >= max_candidates:
                break
            turn = arc_primitive(start2d, turn_radius, heading_delta)
            after_turn = Pose2D(turn.end.x, turn.end.y, goal[2])
            aligned_left = (-math.sin(goal[2]), math.cos(goal[2]))
            dx2 = goal[0] - after_turn.x
            dy2 = goal[1] - after_turn.y
            lateral2 = dx2 * aligned_left[0] + dy2 * aligned_left[1]
            for radius in forward_common_radii:
                if len(maneuvers) >= max_candidates:
                    break
                ratio = abs(lateral2) / (2.0 * radius)
                if ratio > 1.0 - 1e-9:
                    continue
                psi = math.acos(max(-1.0, min(1.0, 1.0 - ratio)))
                if psi <= 1e-6:
                    continue
                sign = 1.0 if lateral2 >= 0.0 else -1.0
                first = arc_primitive(after_turn, radius, psi * sign)
                second = arc_primitive(first.end, radius, -psi * sign)
                hx, hy = math.cos(goal[2]), math.sin(goal[2])
                along = (
                    (goal[0] - second.end.x) * hx
                    + (goal[1] - second.end.y) * hy
                )
                if along <= 0.05:
                    continue
                residual_lateral = (
                    -(goal[0] - second.end.x) * hy
                    + (goal[1] - second.end.y) * hx
                )
                if abs(residual_lateral) > 0.02:
                    continue
                final = line_primitive(
                    Pose2D(second.end.x, second.end.y, goal[2]), along
                )
                primitives = (turn, first, second, final)
                directions = (DIRECTION_FORWARD,) * len(primitives)
                add(
                    _accept_maneuver(
                        maneuver_id=(
                            f"{TOPOLOGY_FORWARD_TURN_S_CURVE}_"
                            f"T{math.degrees(heading_delta):.2f}_r{turn_radius:.2f}_"
                            f"P{math.degrees(psi):.2f}_r{radius:.2f}"
                        ),
                        topology=TOPOLOGY_FORWARD_TURN_S_CURVE,
                        start_pose=start,
                        goal_pose=goal,
                        primitives=primitives,
                        directions=directions,
                        radius_m=radius,
                        notes=(
                            "forward turn to the goal heading, forward S-curve, "
                            "straight final leg; no reverse segment",
                        ),
                        max_length_m=limit,
                    )
                )

    # 5. Reverse S-curve (one gear): reverse away from the bay, a pair of
    #    opposite reverse arcs that returns the heading, then a reverse
    #    straight onto the staging pose. The arc angle is solved from the
    #    measured lateral offset (the S-curve shifts by 2R(1-cos psi)); the
    #    reverse lead and final straight are solved from the longitudinal
    #    offset. Every generated path is still fully sampled by the evaluator.
    left = (-math.sin(start[2]), math.cos(start[2]))
    lateral_goal = dx * left[0] + dy * left[1]
    for radius in reverse_common_radii:
        if len(maneuvers) >= max_candidates:
            break
        ratio = abs(lateral_goal) / (2.0 * radius)
        if ratio > 1.0 - 1e-9:
            continue
        psi = math.acos(max(-1.0, min(1.0, 1.0 - ratio)))
        if psi <= 1e-6:
            continue
        sign = 1.0 if lateral_goal >= 0.0 else -1.0
        motion_yaw = wrap_angle(start[2] + math.pi)
        for lead in tuple(index * 0.25 for index in range(0, 9)):
            if len(maneuvers) >= max_candidates:
                break
            lead_primitive = (
                line_primitive(
                    Pose2D(start[0], start[1], motion_yaw), lead
                )
                if lead > 1e-9
                else None
            )
            base = (
                Pose2D(lead_primitive.end.x, lead_primitive.end.y, motion_yaw)
                if lead_primitive is not None
                else Pose2D(start[0], start[1], motion_yaw)
            )
            first = arc_primitive(
                base, radius, -psi * sign, gear="REVERSE"
            )
            second = arc_primitive(
                first.end, radius, psi * sign, gear="REVERSE"
            )
            hx, hy = math.cos(start[2]), math.sin(start[2])
            forward_length = (
                (goal[0] - second.end.x) * hx
                + (goal[1] - second.end.y) * hy
            )
            lateral = (
                -(goal[0] - second.end.x) * hy
                + (goal[1] - second.end.y) * hx
            )
            if abs(lateral) > 0.05 or forward_length <= 0.05:
                continue
            final = line_primitive(
                Pose2D(second.end.x, second.end.y, start[2]),
                forward_length,
            )
            cusp_pose = (
                second.end.x,
                second.end.y,
                start[2],
            )
            primitives = (
                ((lead_primitive,) if lead_primitive is not None else ())
                + (first, second, final)
            )
            add(
                _accept_maneuver(
                    maneuver_id=(
                        f"{TOPOLOGY_REVERSE_S_CURVE}_L{lead:.2f}_"
                        f"P{math.degrees(psi):.2f}_r{radius:.2f}"
                    ),
                    topology=TOPOLOGY_REVERSE_S_CURVE,
                    start_pose=start,
                    goal_pose=goal,
                    primitives=primitives,
                    directions=(
                        ((DIRECTION_REVERSE,) if lead_primitive is not None else ())
                        + (DIRECTION_REVERSE, DIRECTION_REVERSE, DIRECTION_FORWARD)
                    ),
                    cusp_poses=(cusp_pose,),
                    radius_m=radius,
                    notes=(
                        "reverse S-curve away from the bay, then a measured "
                        "forward straight onto the staging pose; explicit "
                        "cusp, full footprint sampled",
                    ),
                    max_length_m=limit,
                )
            )

    # 5. Two-cusp three-point family: reverse lead, a short forward arc away from
    #    the blocked side, then a reverse Dubins connection to the staging pose.
    #    This is the natural topology when the vehicle is already at the bay
    #    line and forward motion into the bay is not available.
    for lead in (0.25, 0.50, 0.75, 1.00, 1.25, 1.50):
        if len(maneuvers) >= max_candidates:
            break
        if lead > displacement + 1.0:
            continue
        motion_start = Pose2D(
            start[0], start[1], wrap_angle(start[2] + math.pi)
        )
        reverse_lead = line_primitive(motion_start, lead)
        cusp1 = Pose2D(
            reverse_lead.end.x, reverse_lead.end.y, start[2]
        )
        cusp1_pose = (cusp1.x, cusp1.y, cusp1.yaw_rad)
        # The forward nudge and the reverse connection have independent
        # radii: a larger forward radius keeps the short arc inside the
        # measured support envelope, while the reverse connection may use the
        # production arc radius up to the unchanged command clamp.
        for arc_radius in forward_radii:
            if len(maneuvers) >= max_candidates:
                break
            for angle_deg in (-45.0, -30.0, -15.0, 15.0, 30.0, 45.0):
                if len(maneuvers) >= max_candidates:
                    break
                arc_side = "L" if angle_deg > 0.0 else "R"
                if not support.has_radius(
                    DIRECTION_FORWARD, arc_side, arc_radius
                ):
                    continue
                arc = arc_primitive(
                    cusp1, arc_radius, math.radians(angle_deg)
                )
                cusp2 = Pose2D(arc.end.x, arc.end.y, arc.end.yaw_rad)
                cusp2_pose = (cusp2.x, cusp2.y, cusp2.yaw_rad)
                for reverse_radius in reverse_radii:
                    if len(maneuvers) >= max_candidates:
                        break
                    for word in DUBINS_WORDS:
                        if len(maneuvers) >= max_candidates:
                            break
                        if not _word_radius_allowed(
                            support, DIRECTION_REVERSE, word, reverse_radius
                        ):
                            continue
                        reverse_primitives = _reverse_dubins_primitives(
                            cusp2,
                            goal2d,
                            reverse_radius,
                            word,
                            allow_single_arc=support_aligned,
                        )
                        if reverse_primitives is None:
                            continue
                        add(
                            _accept_maneuver(
                                maneuver_id=(
                                    f"{TOPOLOGY_DOUBLE_CUSP}_L{lead:.2f}_"
                                    f"A{angle_deg:+.0f}_ra{arc_radius:.2f}_"
                                    f"{word}_rr{reverse_radius:.2f}"
                                ),
                                topology=TOPOLOGY_DOUBLE_CUSP,
                                start_pose=start,
                                goal_pose=goal,
                                primitives=(reverse_lead, arc)
                                + reverse_primitives,
                                directions=(DIRECTION_REVERSE, DIRECTION_FORWARD)
                                + (DIRECTION_REVERSE,) * len(reverse_primitives),
                                cusp_poses=(cusp1_pose, cusp2_pose),
                                radius_m=reverse_radius,
                                notes=(
                                    "reverse lead, stop, short forward arc away "
                                    "from the blocked side, stop, reverse Dubins "
                                    "to the staging pose",
                                ),
                                max_length_m=limit,
                            )
                        )

    # 5. Bounded Reeds-Shepp-like one-cusp family: two Dubins words with
    #    opposite gears around a sampled cusp pose.
    if include_reeds_shepp and displacement > 0.25:
        ux, uy = dx / displacement, dy / displacement
        heading_offsets_deg = (-30.0, -15.0, 0.0, 15.0, 30.0)
        for fraction in (0.35, 0.50, 0.65):
            cx = start[0] + ux * displacement * fraction
            cy = start[1] + uy * displacement * fraction
            for offset_deg in heading_offsets_deg:
                cusp_yaw = wrap_angle(start[2] + math.radians(offset_deg))
                cusp = Pose2D(cx, cy, cusp_yaw)
                cusp_pose = (cx, cy, cusp_yaw)
                for radius in combined_radii:
                    for first_word in DUBINS_WORDS:
                        for second_word in DUBINS_WORDS:
                            # forward then reverse
                            if _word_radius_allowed(
                                support,
                                DIRECTION_FORWARD,
                                first_word,
                                radius,
                            ) and _word_radius_allowed(
                                support,
                                DIRECTION_REVERSE,
                                second_word,
                                radius,
                            ):
                                first_fwd = _safe_dubins_candidate(
                                    start2d,
                                    cusp,
                                    radius,
                                    first_word,
                                    allow_single_arc=support_aligned,
                                )
                                second_rev = _reverse_dubins_primitives(
                                    cusp,
                                    goal2d,
                                    radius,
                                    second_word,
                                    allow_single_arc=support_aligned,
                                )
                                if first_fwd is not None and second_rev is not None:
                                    add(
                                        _accept_maneuver(
                                            maneuver_id=(
                                                f"{TOPOLOGY_REEDS_SHEPP}_FR_"
                                                f"{first_word}_{second_word}_"
                                                f"c{fraction:.2f}_h{offset_deg:+.0f}_"
                                                f"r{radius:.2f}"
                                            ),
                                            topology=TOPOLOGY_REEDS_SHEPP,
                                            start_pose=start,
                                            goal_pose=goal,
                                            primitives=(
                                                tuple(first_fwd.primitives)
                                                + tuple(second_rev)
                                            ),
                                            directions=(DIRECTION_FORWARD,)
                                            * len(first_fwd.primitives)
                                            + (DIRECTION_REVERSE,)
                                            * len(second_rev),
                                            cusp_poses=(cusp_pose,),
                                            radius_m=radius,
                                            notes=(
                                                "Reeds-Shepp-like forward+reverse "
                                                "connection around a sampled cusp",
                                            ),
                                            max_length_m=limit,
                                        )
                                    )
                            # reverse then forward
                            if _word_radius_allowed(
                                support,
                                DIRECTION_REVERSE,
                                first_word,
                                radius,
                            ) and _word_radius_allowed(
                                support,
                                DIRECTION_FORWARD,
                                second_word,
                                radius,
                            ):
                                first_rev = _reverse_dubins_primitives(
                                    start2d,
                                    cusp,
                                    radius,
                                    first_word,
                                    allow_single_arc=support_aligned,
                                )
                                second_fwd = _safe_dubins_candidate(
                                    cusp,
                                    goal2d,
                                    radius,
                                    second_word,
                                    allow_single_arc=support_aligned,
                                )
                                if first_rev is not None and second_fwd is not None:
                                    add(
                                        _accept_maneuver(
                                            maneuver_id=(
                                                f"{TOPOLOGY_REEDS_SHEPP}_RF_"
                                                f"{first_word}_{second_word}_"
                                                f"c{fraction:.2f}_h{offset_deg:+.0f}_"
                                                f"r{radius:.2f}"
                                            ),
                                            topology=TOPOLOGY_REEDS_SHEPP,
                                            start_pose=start,
                                            goal_pose=goal,
                                            primitives=(
                                                tuple(first_rev)
                                                + tuple(second_fwd.primitives)
                                            ),
                                            directions=(DIRECTION_REVERSE,)
                                            * len(first_rev)
                                            + (DIRECTION_FORWARD,)
                                            * len(second_fwd.primitives),
                                            cusp_poses=(cusp_pose,),
                                            radius_m=radius,
                                            notes=(
                                                "Reeds-Shepp-like reverse+forward "
                                                "connection around a sampled cusp",
                                            ),
                                            max_length_m=limit,
                                        )
                                    )
                            if len(maneuvers) >= max_candidates:
                                break
                        if len(maneuvers) >= max_candidates:
                            break
                    if len(maneuvers) >= max_candidates:
                        break
                if len(maneuvers) >= max_candidates:
                    break
            if len(maneuvers) >= max_candidates:
                break

    return tuple(maneuvers)


def derive_forward_only_reposition_maneuvers(
    *,
    start_pose: Sequence[float],
    goal_pose: Sequence[float],
    wheelbase_m: float = WHEELBASE,
    max_steer_rad: float = MAX_STEER_EFF,
    radius_factors: Sequence[float] = _DEFAULT_RADIUS_FACTORS,
    max_path_length_m: Optional[float] = None,
    max_candidates: int = 640,
    turn_support: Optional[TurnRadiusSupport] = None,
) -> tuple[RepositionManeuver, ...]:
    """Derive only pure-forward reposition maneuvers.

    All reverse/mixed/cusp families are excluded.  Every candidate is still
    audited by the unchanged production checks.
    """

    start = _pose3(start_pose, "start_pose")
    goal = _pose3(goal_pose, "goal_pose")
    wheelbase = _finite(wheelbase_m, "wheelbase_m")
    max_steer = _finite(max_steer_rad, "max_steer_rad")
    if wheelbase <= 0.0:
        raise ValueError("wheelbase_m must be positive")
    if not 0.0 < max_steer < math.pi / 2.0:
        raise ValueError("max_steer_rad must be in (0, pi/2)")
    factors = tuple(_finite(value, "radius_factor") for value in radius_factors)
    if not factors or any(value <= 1.0 + _EPS for value in factors):
        raise ValueError("radius factors must be > 1")
    if type(max_candidates) is not int or max_candidates < 1:
        raise ValueError("max_candidates must be a positive int")
    limit = None
    if max_path_length_m is not None:
        limit = _finite(max_path_length_m, "max_path_length_m")
        if limit <= 0.0:
            raise ValueError("max_path_length_m must be positive")

    start2d = Pose2D(*start)
    goal2d = Pose2D(*goal)
    rmin = wheelbase / math.tan(max_steer)
    support = (
        turn_support
        if turn_support is not None
        else _support_from_factors(factors, rmin)
    )
    support_aligned = turn_support is not None
    forward_radii = support.ordered_radii(DIRECTION_FORWARD)
    forward_common_radii = support.common_radii(DIRECTION_FORWARD)
    dx = goal[0] - start[0]
    dy = goal[1] - start[1]
    displacement = math.hypot(dx, dy)
    heading = start[2]
    forward = (math.cos(heading), math.sin(heading))
    longitudinal = dx * forward[0] + dy * forward[1]
    maneuvers: list[RepositionManeuver] = []
    seen: set[tuple] = set()

    def add(maneuver: Optional[RepositionManeuver]) -> None:
        if maneuver is None:
            return
        stride = max(1, len(maneuver.points) // 16)
        signature = (
            maneuver.gear_sequence,
            tuple(
                (round(x, 2), round(y, 2))
                for x, y in maneuver.points[::stride]
            ),
        )
        if signature in seen:
            return
        seen.add(signature)
        if len(maneuvers) < max_candidates:
            maneuvers.append(maneuver)

    if displacement > 1e-3 and abs(wrap_angle(goal[2] - start[2])) < 1e-3:
        cross = abs(dx * math.sin(heading) - dy * math.cos(heading))
        if cross < 1e-3 and longitudinal > 1e-6:
            add(
                _accept_maneuver(
                    maneuver_id=f"{TOPOLOGY_FORWARD_STRAIGHT}_L{longitudinal:.3f}",
                    topology=TOPOLOGY_FORWARD_STRAIGHT,
                    start_pose=start,
                    goal_pose=goal,
                    primitives=(line_primitive(start2d, longitudinal),),
                    directions=(DIRECTION_FORWARD,),
                    notes=("exact forward straight between the measured poses",),
                    max_length_m=limit,
                )
            )

    for radius in forward_radii:
        for word in DUBINS_WORDS:
            if not _word_radius_allowed(
                support, DIRECTION_FORWARD, word, radius
            ):
                continue
            candidate = _safe_dubins_candidate(
                start2d,
                goal2d,
                radius,
                word,
                allow_single_arc=support_aligned,
            )
            if candidate is None:
                continue
            add(
                _accept_maneuver(
                    maneuver_id=f"{TOPOLOGY_FORWARD_DUBINS}_{word}_r{radius:.2f}",
                    topology=TOPOLOGY_FORWARD_DUBINS,
                    start_pose=start,
                    goal_pose=goal,
                    primitives=candidate.primitives,
                    directions=(DIRECTION_FORWARD,) * len(candidate.primitives),
                    radius_m=radius,
                    notes=("forward-only Dubins connection",),
                    max_length_m=limit,
                )
            )

    left = (-math.sin(start[2]), math.cos(start[2]))
    lateral_goal = dx * left[0] + dy * left[1]
    for radius in forward_common_radii:
        ratio = abs(lateral_goal) / (2.0 * radius)
        if ratio > 1.0 - 1e-9:
            continue
        psi = math.acos(max(-1.0, min(1.0, 1.0 - ratio)))
        if psi <= 1e-6:
            continue
        sign = 1.0 if lateral_goal >= 0.0 else -1.0
        first = arc_primitive(start2d, radius, psi * sign)
        second = arc_primitive(first.end, radius, -psi * sign)
        hx, hy = math.cos(start[2]), math.sin(start[2])
        along = (goal[0] - second.end.x) * hx + (goal[1] - second.end.y) * hy
        lateral = -(goal[0] - second.end.x) * hy + (goal[1] - second.end.y) * hx
        if abs(lateral) > 0.02 or along <= 0.05:
            continue
        final = line_primitive(Pose2D(second.end.x, second.end.y, start[2]), along)
        add(
            _accept_maneuver(
                maneuver_id=(
                    f"{TOPOLOGY_FORWARD_S_CURVE}_L0.00_"
                    f"P{math.degrees(psi):.2f}_r{radius:.2f}"
                ),
                topology=TOPOLOGY_FORWARD_S_CURVE,
                start_pose=start,
                goal_pose=goal,
                primitives=(first, second, final),
                directions=(DIRECTION_FORWARD,) * 3,
                radius_m=radius,
                notes=("pure-forward S-curve",),
                max_length_m=limit,
            )
        )

    heading_delta = wrap_angle(goal[2] - start[2])
    if abs(heading_delta) > 1e-3:
        turn_side = "L" if heading_delta > 0.0 else "R"
        for turn_radius in support.radii(DIRECTION_FORWARD, turn_side):
            turn = arc_primitive(start2d, turn_radius, heading_delta)
            after_turn = Pose2D(turn.end.x, turn.end.y, goal[2])
            aligned_left = (-math.sin(goal[2]), math.cos(goal[2]))
            dx2 = goal[0] - after_turn.x
            dy2 = goal[1] - after_turn.y
            lateral2 = dx2 * aligned_left[0] + dy2 * aligned_left[1]
            for radius in forward_common_radii:
                ratio = abs(lateral2) / (2.0 * radius)
                if ratio > 1.0 - 1e-9:
                    continue
                psi = math.acos(max(-1.0, min(1.0, 1.0 - ratio)))
                if psi <= 1e-6:
                    continue
                sign = 1.0 if lateral2 >= 0.0 else -1.0
                first = arc_primitive(after_turn, radius, psi * sign)
                second = arc_primitive(first.end, radius, -psi * sign)
                hx, hy = math.cos(goal[2]), math.sin(goal[2])
                along = (goal[0] - second.end.x) * hx + (goal[1] - second.end.y) * hy
                residual_lateral = (
                    -(goal[0] - second.end.x) * hy
                    + (goal[1] - second.end.y) * hx
                )
                if along <= 0.05 or abs(residual_lateral) > 0.02:
                    continue
                final = line_primitive(
                    Pose2D(second.end.x, second.end.y, goal[2]), along
                )
                add(
                    _accept_maneuver(
                        maneuver_id=(
                            f"{TOPOLOGY_FORWARD_TURN_S_CURVE}_"
                            f"T{math.degrees(heading_delta):.2f}_r{turn_radius:.2f}_"
                            f"P{math.degrees(psi):.2f}_r{radius:.2f}"
                        ),
                        topology=TOPOLOGY_FORWARD_TURN_S_CURVE,
                        start_pose=start,
                        goal_pose=goal,
                        primitives=(turn, first, second, final),
                        directions=(DIRECTION_FORWARD,) * 4,
                        radius_m=radius,
                        notes=(
                            "forward turn to the goal heading, forward S-curve, "
                            "straight final leg; no reverse segment",
                        ),
                        max_length_m=limit,
                    )
                )

    return tuple(maneuvers)


def _direction_groups(
    rows: Sequence[tuple[float, float, float, float, str, int]],
) -> list[list[tuple[float, float, float, float, str, int]]]:
    groups: list[list[tuple[float, float, float, float, str, int]]] = []
    for row in rows:
        if not groups or groups[-1][-1][4] != row[4]:
            groups.append([row])
        else:
            groups[-1].append(row)
    return groups


def _direction_support_status(
    demand_deg: float,
    envelope: object,
    declared: str,
    evidence_ok: bool,
    *,
    allow_unmeasured_bootstrap: bool = False,
) -> str:
    """Classify one direction's steering demand against its own evidence.

    ``allow_unmeasured_bootstrap`` is a narrow, explicit lifecycle exception
    for the first path-acquisition leg only: it produces the
    ``UNMEASURED_BOOTSTRAP`` status (never ``MEASURED_AND_SUPPORTED``) so the
    first production motion can generate real steering evidence.  It is never
    enabled for Alignment/Entry planning or for reverse motion.
    """

    if not evidence_ok:
        return "STALE_OR_INVALID"
    if demand_deg <= _SUPPORT_EPS_DEG:
        return "NOT_REQUIRED"
    if declared == "MEASURED_BUT_UNSUPPORTED":
        return "MEASURED_BUT_UNSUPPORTED"
    if declared == "MEASURED_AND_SUPPORTED":
        if envelope is None:
            return "UNMEASURED"
        try:
            measured = float(envelope)
        except (TypeError, ValueError):
            return "UNMEASURED"
        if not math.isfinite(measured):
            return "UNMEASURED"
        return (
            "MEASURED_AND_SUPPORTED"
            if demand_deg <= measured + 1e-9
            else "MEASURED_BUT_UNSUPPORTED"
        )
    if (
        allow_unmeasured_bootstrap
        and declared == "UNMEASURED"
        and envelope is None
    ):
        return "UNMEASURED_BOOTSTRAP"
    return "UNMEASURED"


def _evaluate_candidate(
    maneuver: RepositionManeuver,
    *,
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    required_clearance_m: float,
    boundary_clearance_m: float,
    entry_route_length_m: Optional[float],
    total_budget_m: float,
    alignment_budget_m: float,
    joint_budget_m: Optional[float] = None,
    endpoint_position_tol_m: float,
    endpoint_heading_tol_deg: float,
    telemetry: Mapping[str, Any],
    dynamic_obstacle_constraint: Any = None,
    geometry_evaluation_only: bool = False,
) -> RepositionCandidate:
    reasons: list[str] = []
    reason_code: Optional[str] = None

    endpoint_position_error = math.hypot(
        maneuver.points[-1][0] - maneuver.goal_pose[0],
        maneuver.points[-1][1] - maneuver.goal_pose[1],
    )
    # The sampled end yaw is the goal yaw by construction; compare the last
    # sample's vehicle yaw explicitly.
    rows = sample_maneuver(maneuver)
    endpoint_heading_error = abs(
        math.degrees(wrap_angle(rows[-1][3] - maneuver.goal_pose[2]))
    )
    dynamic_check = None
    if dynamic_obstacle_constraint is not None:
        dynamic_check = dynamic_obstacle_constraint.check_poses(
            [(row[1], row[2], row[3]) for row in rows],
            footprint,
            required_clearance_m=float(required_clearance_m),
            scope="restaging_maneuver",
        )
        if dynamic_check.get("status") != "CLEAR":
            reasons.extend(dynamic_check.get("reasons") or ())
            reason_code = reason_code or REASON_CLEARANCE
    if endpoint_position_error > endpoint_position_tol_m:
        reasons.append(
            f"endpoint_position:{endpoint_position_error:.3f}m>"
            f"{endpoint_position_tol_m:.3f}m"
        )
        reason_code = reason_code or REASON_ENDPOINT
    if endpoint_heading_error > endpoint_heading_tol_deg:
        reasons.append(
            f"endpoint_heading:{endpoint_heading_error:.3f}deg>"
            f"{endpoint_heading_tol_deg:.3f}deg"
        )
        reason_code = reason_code or REASON_ENDPOINT

    # A cusp is a stop + gear change, not a steering demand: evaluate the
    # steering/radius on each constant-gear group independently. Evaluating
    # the whole polyline would treat the cusp vertex as an impossible turn.
    required_steer: Optional[float] = None
    min_radius: Optional[float] = None
    for group in _direction_groups(rows):
        group_points = _dedupe_points([(row[1], row[2]) for row in group])
        if len(group_points) < 3:
            continue
        turn = turn_metrics(group_points)
        group_steer = turn.get("max_required_steer_deg")
        group_radius = turn.get("min_radius_m")
        if group_steer is not None and (
            required_steer is None or float(group_steer) > required_steer
        ):
            required_steer = float(group_steer)
        if group_radius is not None and (
            min_radius is None or float(group_radius) < min_radius
        ):
            min_radius = float(group_radius)
        if turn.get("kinematically_feasible") is not True:
            reasons.append(
                "required_steer_exceeds_limit:"
                f"{group_steer}deg>{turn.get('max_steer_deg')}deg"
            )
            reason_code = reason_code or REASON_KINEMATICS
    limit_radius = WHEELBASE / math.tan(MAX_STEER_EFF)
    if min_radius is not None and min_radius < limit_radius - 1e-6:
        reasons.append(f"minimum_radius:{min_radius}m<limit:{limit_radius:.3f}m")
        reason_code = reason_code or REASON_KINEMATICS

    # Direction-resolved support is cheap; the swept-clearance geometry is not.
    # Any non-zero steering demand whose direction has no measured support is
    # rejected before the expensive checks run.  Forward and reverse use
    # separate evidence; a missing forward envelope never means "supported".
    evidence_ok = telemetry.get("evidence_valid", True)
    forward_steer = max(
        (
            float(primitive.required_steer_deg(WHEELBASE))
            for primitive, direction in zip(
                maneuver.primitives, maneuver.directions
            )
            if direction == DIRECTION_FORWARD
        ),
        default=0.0,
    )
    reverse_steer = max(
        (
            float(primitive.required_steer_deg(WHEELBASE))
            for primitive, direction in zip(
                maneuver.primitives, maneuver.directions
            )
            if direction == DIRECTION_REVERSE
        ),
        default=0.0,
    )
    forward_envelope = telemetry.get("support_envelope_deg")
    forward_declared = str(
        telemetry.get("forward_support_status")
        or (
            "MEASURED_AND_SUPPORTED"
            if forward_envelope is not None
            else "UNMEASURED"
        )
    )
    reverse_envelope = telemetry.get("reverse_support_envelope_deg")
    reverse_declared = str(telemetry.get("reverse_support_status") or "UNMEASURED")
    bootstrap_forward = bool(
        telemetry.get("bootstrap_forward_unmeasured")
        and telemetry.get("bootstrap_scope")
        in ("path_acquisition", "calibration_staging")
    ) and forward_envelope is None
    forward_status = _direction_support_status(
        forward_steer,
        forward_envelope,
        forward_declared,
        evidence_ok,
        allow_unmeasured_bootstrap=bootstrap_forward,
    )
    reverse_status = _direction_support_status(
        reverse_steer, reverse_envelope, reverse_declared, evidence_ok
    )
    geometry_required = bool(
        geometry_evaluation_only
        or (
            evidence_ok
            and forward_status
            in ("MEASURED_AND_SUPPORTED", "NOT_REQUIRED", "UNMEASURED_BOOTSTRAP")
            and reverse_status in ("MEASURED_AND_SUPPORTED", "NOT_REQUIRED")
        )
    )

    clearance: dict = {}
    min_obstacle = None
    min_boundary: Optional[float] = None
    if geometry_required:
        clearance = path_clearance(
            maneuver.points,
            footprint,
            obstacle_points,
            sample_step_m=_SAMPLE_STEP_M,
        )
        min_obstacle = clearance.get("min_clearance_m")
        if min_obstacle is None:
            reasons.append("clearance_not_measured: no obstacle points")
            reason_code = reason_code or REASON_OCCUPANCY
        elif float(min_obstacle) < required_clearance_m - 1e-9:
            reasons.append(
                f"obstacle_clearance:{min_obstacle}m<{required_clearance_m:.3f}m"
            )
            reason_code = reason_code or REASON_CLEARANCE

        for _station, x, y, yaw, _direction, _primitive in rows:
            measured = footprint_polygon_clearance(
                x, y, yaw, footprint, bay_polygon
            )
            value = measured.get("min_clearance_m")
            if value is not None and (
                min_boundary is None or float(value) < min_boundary
            ):
                min_boundary = float(value)
        if (
            min_boundary is not None
            and min_boundary < boundary_clearance_m - 1e-9
        ):
            reasons.append(
                f"boundary_clearance:{min_boundary:.3f}m<"
                f"{boundary_clearance_m:.3f}m"
            )
            reason_code = reason_code or REASON_CLEARANCE

    planned_total = maneuver.path_length_m + float(entry_route_length_m or 0.0)
    joint_limit = (
        float(joint_budget_m)
        if joint_budget_m is not None
        else total_budget_m + alignment_budget_m
    )
    remaining = joint_limit - planned_total
    if entry_route_length_m is None:
        reasons.append("entry_route_length_unavailable")
        reason_code = reason_code or REASON_BUDGET
    elif float(entry_route_length_m) > total_budget_m + 1e-9:
        # The production Entry budget is unchanged: the Entry route from the
        # staging pose must still fit it.
        reasons.append(
            f"entry_route_budget:{entry_route_length_m:.3f}m>{total_budget_m:.3f}m"
        )
        reason_code = reason_code or REASON_BUDGET
    elif maneuver.path_length_m > total_budget_m + 1e-9:
        reasons.append(
            f"reposition_budget:{maneuver.path_length_m:.3f}m>{total_budget_m:.3f}m"
        )
        reason_code = reason_code or REASON_BUDGET
    elif planned_total > joint_limit + 1e-9:
        # Initial planning uses total_budget_m + alignment_budget_m; a replan
        # supplies the exact remaining joint envelope as joint_budget_m and
        # must not receive the Alignment grace a second time.
        reasons.append(
            f"joint_budget:{planned_total:.3f}m>{joint_limit:.3f}m"
        )
        reason_code = reason_code or REASON_BUDGET

    # The normalized steering command is the production clamp, independent of
    # direction. Telemetry support (forward only, because the recorder's
    # reverse steering sign is explicitly unmeasured) is applied below.
    if (
        required_steer is not None
        and required_steer > math.degrees(MAX_STEER_EFF) * STEER_COMMAND_LIMIT + 1e-9
    ):
        reasons.append(
            f"required_command_exceeds_clamp:{required_steer:.3f}deg>"
            f"{math.degrees(MAX_STEER_EFF) * STEER_COMMAND_LIMIT:.3f}deg"
        )
        reason_code = reason_code or REASON_KINEMATICS

    # Direction statuses were resolved above, before the swept-clearance
    # geometry.  Forward and reverse are independent: a reverse straight needs
    # no reverse support, a reverse arc can never inherit the forward envelope,
    # and a forward arc cannot default to supported when its envelope is
    # missing.  A zero-demand leg is the only status that needs no sample.
    support_ok = True
    support_reason = None
    evidence_reasons: list[str] = []

    def _record_support(reason: str) -> None:
        if geometry_evaluation_only:
            evidence_reasons.append(reason)
        else:
            reasons.append(reason)

    if evidence_ok is False:
        support_ok = False
        support_reason = str(telemetry.get("evidence_reason") or "evidence_invalid")
        _record_support(f"evidence_stale:{support_reason}")
        if not geometry_evaluation_only:
            reason_code = reason_code or REASON_EVIDENCE_STALE
    if forward_status == "MEASURED_BUT_UNSUPPORTED":
        support_ok = False
        support_reason = (
            f"forward_steer:{forward_steer:.3f}deg>"
            f"support:{forward_envelope!r}"
        )
        _record_support(f"telemetry_support:{support_reason}")
        if not geometry_evaluation_only:
            reason_code = reason_code or REASON_EVIDENCE_STALE
    elif forward_status == "UNMEASURED":
        support_ok = False
        support_reason = (
            f"forward_steer:{forward_steer:.3f}deg has no measured support "
            "envelope"
        )
        _record_support(
            "forward_steering_unmeasured:"
            f"{forward_steer:.3f}deg"
        )
        if not geometry_evaluation_only:
            reason_code = reason_code or REASON_EVIDENCE_STALE
    if reverse_status == "MEASURED_BUT_UNSUPPORTED":
        support_ok = False
        support_reason = (
            f"reverse_steer:{reverse_steer:.3f}deg>"
            f"support:{reverse_envelope!r}"
        )
        _record_support(f"reverse_telemetry_support:{support_reason}")
        if not geometry_evaluation_only:
            reason_code = reason_code or REASON_EVIDENCE_STALE
    elif reverse_status == "UNMEASURED":
        support_ok = False
        support_reason = (
            f"reverse_steer:{reverse_steer:.3f}deg is unmeasured by the "
            "recorder contract"
        )
        _record_support(
            "reverse_steering_unmeasured:"
            f"{reverse_steer:.3f}deg"
        )
        if not geometry_evaluation_only:
            reason_code = reason_code or REASON_EVIDENCE_STALE

    return RepositionCandidate(
        maneuver=maneuver,
        feasible=not reasons,
        reasons=tuple(reasons),
        reason_code=reason_code,
        required_steer_deg=None if required_steer is None else float(required_steer),
        min_radius_m=None if min_radius is None else float(min_radius),
        min_obstacle_clearance_m=(
            None if min_obstacle is None else float(min_obstacle)
        ),
        min_boundary_clearance_m=min_boundary,
        endpoint_position_error_m=endpoint_position_error,
        endpoint_heading_error_deg=endpoint_heading_error,
        total_budget_m=planned_total,
        remaining_budget_m=remaining,
        dynamic_obstacle_check=dynamic_check,
        telemetry={
            **dict(telemetry),
            "forward_required_steer_deg": round(forward_steer, 4),
            "forward_steer_status": forward_status,
            "reverse_required_steer_deg": round(reverse_steer, 4),
            "reverse_steer_status": reverse_status,
            "reverse_support_envelope_deg": reverse_envelope,
            "support_ok": support_ok,
            "support_reason": support_reason,
            "evidence_reasons": list(evidence_reasons),
            "geometry_evaluation_only": bool(geometry_evaluation_only),
            "reverse_steering_sign": "UNMEASURED_BY_RECORDER_CONTRACT",
        },
    )


def plan_reposition(
    *,
    start_pose: Sequence[float],
    goal_pose: Sequence[float],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    entry_route_length_m: Optional[float],
    total_budget_m: float = 15.0,
    alignment_budget_m: float = DEFAULT_ALIGNMENT_BUDGET_M,
    joint_budget_m: Optional[float] = None,
    required_clearance_m: float = 0.20,
    boundary_clearance_m: float = 0.10,
    wheelbase_m: float = WHEELBASE,
    max_steer_rad: float = MAX_STEER_EFF,
    radius_factors: Sequence[float] = _DEFAULT_RADIUS_FACTORS,
    telemetry: Optional[Mapping[str, Any]] = None,
    endpoint_position_tol_m: float = _ENDPOINT_POSITION_TOL_M,
    endpoint_heading_tol_deg: float = _ENDPOINT_HEADING_TOL_DEG,
    max_candidates: int = 640,
    prefer_topologies: Sequence[str] = (),
    forward_only: bool = False,
    dynamic_obstacle_constraint: Any = None,
    geometry_evaluation_only: bool = False,
) -> RepositionPlan:
    """Plan and audit the complete pose-to-pose reposition connection.

    ``total_budget_m`` is the production Entry distance budget and bounds each
    component individually; ``alignment_budget_m`` is the initial Alignment
    grace used only to derive the default joint envelope. A replanner that
    already holds the remaining joint envelope must pass it explicitly as
    ``joint_budget_m`` so the grace is not added a second time.
    """

    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    total_budget = _finite(total_budget_m, "total_budget_m")
    if total_budget <= 0.0:
        raise ValueError("total_budget_m must be positive")
    alignment_budget = _finite(alignment_budget_m, "alignment_budget_m")
    if alignment_budget <= 0.0:
        raise ValueError("alignment_budget_m must be positive")
    if joint_budget_m is not None:
        joint_budget = _finite(joint_budget_m, "joint_budget_m")
        if joint_budget <= 0.0:
            raise ValueError("joint_budget_m must be positive")
        if joint_budget > total_budget + alignment_budget + 1e-9:
            raise ValueError(
                "joint_budget_m must not exceed "
                "total_budget_m + alignment_budget_m"
            )
    else:
        joint_budget = total_budget + alignment_budget
    required_clearance = _finite(required_clearance_m, "required_clearance_m")
    boundary_clearance = _finite(boundary_clearance_m, "boundary_clearance_m")
    if required_clearance < 0.0 or boundary_clearance < 0.0:
        raise ValueError("clearance thresholds must be non-negative")
    if len(bay_polygon) < 3:
        raise ValueError("bay_polygon needs at least three points")
    telemetry_data = dict(telemetry or {})
    if telemetry_data.get("evidence_valid") is False and not geometry_evaluation_only:
        return RepositionPlan(
            status=REPOSITION_STATUS_INFEASIBLE,
            reasons=(
                "evidence_stale:"
                + str(telemetry_data.get("evidence_reason") or "evidence_invalid"),
            ),
            selected=None,
            candidates=(),
            checked=0,
            search_space={
                "reason_code": REASON_EVIDENCE_STALE,
                "telemetry": telemetry_data,
            },
        )

    # Kinematic length is bounded by the production Entry budget before the
    # Entry route length is known; the exact joint check happens per candidate.
    if forward_only:
        maneuvers = derive_forward_only_reposition_maneuvers(
            start_pose=start_pose,
            goal_pose=goal_pose,
            wheelbase_m=wheelbase_m,
            max_steer_rad=max_steer_rad,
            radius_factors=radius_factors,
            max_path_length_m=total_budget,
            max_candidates=max_candidates,
        )
    else:
        maneuvers = derive_reposition_maneuvers(
            start_pose=start_pose,
            goal_pose=goal_pose,
            wheelbase_m=wheelbase_m,
            max_steer_rad=max_steer_rad,
            radius_factors=radius_factors,
            max_path_length_m=total_budget,
            max_candidates=max_candidates,
        )
    if not maneuvers:
        return RepositionPlan(
            status=REPOSITION_STATUS_SEARCH_EXHAUSTED,
            reasons=("no_geometry_fits_the_remaining_budget",),
            selected=None,
            candidates=(),
            checked=0,
            search_space={
                "entry_route_length_m": entry_route_length_m,
                "total_budget_m": total_budget,
                "alignment_budget_m": alignment_budget,
                "joint_budget_m": joint_budget,
            },
        )

    candidates = tuple(
        _evaluate_candidate(
            maneuver,
            footprint=footprint,
            obstacle_points=obstacle_points,
            bay_polygon=bay_polygon,
            required_clearance_m=required_clearance,
            boundary_clearance_m=boundary_clearance,
            entry_route_length_m=entry_route_length_m,
            total_budget_m=total_budget,
            alignment_budget_m=alignment_budget,
            joint_budget_m=joint_budget,
            endpoint_position_tol_m=endpoint_position_tol_m,
            endpoint_heading_tol_deg=endpoint_heading_tol_deg,
            telemetry=telemetry_data,
            dynamic_obstacle_constraint=dynamic_obstacle_constraint,
            geometry_evaluation_only=bool(geometry_evaluation_only),
        )
        for maneuver in maneuvers
    )
    feasible = [item for item in candidates if item.feasible]
    preferred = tuple(prefer_topologies)
    if preferred:
        feasible.sort(
            key=lambda item: (
                0 if item.maneuver.topology in preferred else 1,
                item.maneuver.gear_transitions,
                item.total_budget_m,
                item.required_steer_deg or 1e9,
            )
        )
    else:
        feasible.sort(
            key=lambda item: (
                item.maneuver.gear_transitions,
                item.total_budget_m,
                item.required_steer_deg or 1e9,
            )
        )
    if feasible:
        reason_codes = tuple(
            dict.fromkeys(
                item.reason_code for item in candidates if item.reason_code
            )
        )
        return RepositionPlan(
            status=REPOSITION_STATUS_FEASIBLE,
            reasons=(),
            selected=feasible[0],
            candidates=tuple(feasible + [item for item in candidates if not item.feasible]),
            checked=len(candidates),
            search_space={
                "generated": len(maneuvers),
                "feasible": len(feasible),
                "rejection_reason_codes": list(reason_codes),
                "entry_route_length_m": entry_route_length_m,
                "total_budget_m": total_budget,
                "alignment_budget_m": alignment_budget,
                "joint_budget_m": joint_budget,
                "radius_factors": list(radius_factors),
            },
        )
    reason_codes = tuple(
        dict.fromkeys(item.reason_code for item in candidates if item.reason_code)
    )
    status = (
        REPOSITION_STATUS_UNKNOWN
        if reason_codes == (REASON_OCCUPANCY,)
        else REPOSITION_STATUS_INFEASIBLE
    )
    return RepositionPlan(
        status=status,
        reasons=tuple(
            dict.fromkeys(
                reason
                for item in candidates
                for reason in item.reasons
            )
        ),
        selected=None,
        candidates=candidates,
        checked=len(candidates),
        search_space={
            "generated": len(maneuvers),
            "feasible": 0,
            "rejection_reason_codes": list(reason_codes),
            "entry_route_length_m": entry_route_length_m,
            "total_budget_m": total_budget,
            "alignment_budget_m": alignment_budget,
            "joint_budget_m": joint_budget,
        },
    )