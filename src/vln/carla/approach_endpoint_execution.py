"""Execute a selected Approach endpoint as a complete terminal pose.

CAP-12-01-02 selected and verified an Entry-feasible staging endpoint but the
real Approach still drove to the ``park_entry`` graph node and stopped on the
legacy 0.75 m arrival radius. This module closes that gap with the smallest
pure layer that the existing navigation runner can consume:

* :func:`load_approach_endpoint_plan` reads the selected endpoint from the
  existing ``approach_endpoint_plan.json`` evidence (x, y and yaw are all
  required; yaw is never dropped);
* :func:`plan_approach_terminal` appends a short straight lead-in and a final
  segment whose tangent is exactly the selected endpoint heading. When the
  measured start pose is off the graph route, it first builds a
  curvature-bounded connector from that pose, so the initial cross-track and
  heading error are not deferred to the final straight;
* :func:`terminal_pose_errors` / :func:`terminal_pose_reached` apply local,
  explicit terminal position and heading tolerances to the real CARLA state;
* :func:`classify_terminal_failure` returns the task's failure vocabulary:
  ``ENDPOINT_UNREACHABLE``, ``ROUTE_PLANNING_FAILED``,
  ``TERMINAL_POSE_NOT_REACHED`` and ``TERMINAL_HEADING_NOT_REACHED``.

The module is pure (no ``carla`` import, no motion). The existing navigation
runner still authorizes every motion through Agent-Kernel ``parking.move``; this
module only decides *where the already-authorized route ends* and *whether the
real final state satisfies that endpoint*.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional, Sequence

from vln.carla.parking_geometry import (
    Footprint,
    evaluate_path,
    point_to_segment_distance,
    turn_metrics,
)
from vln.carla.route_control import (
    cumulative_lengths,
    point_at_s,
    project_to_path,
    wrap_angle,
)

__all__ = [
    "APPROACH_TERMINAL_LEAD_IN_M",
    "APPROACH_TERMINAL_POSITION_TOLERANCE_M",
    "APPROACH_TERMINAL_HEADING_TOLERANCE_DEG",
    "APPROACH_TERMINAL_SPEED_CAP_MPS",
    "APPROACH_TERMINAL_MAX_JOIN_LATERAL_M",
    "APPROACH_TERMINAL_START_POSITION_TOLERANCE_M",
    "APPROACH_TERMINAL_START_HEADING_TOLERANCE_DEG",
    "APPROACH_TERMINAL_MAX_START_OFFSET_M",
    "APPROACH_TERMINAL_MAX_CONNECTOR_DEVIATION_M",
    "APPROACH_TERMINAL_CONNECTOR_MIN_RADIUS_M",
    "APPROACH_TERMINAL_CONNECTOR_FALLBACK_RADIUS_M",
    "APPROACH_TERMINAL_MAX_LEAD_IN_M",
    "APPROACH_TERMINAL_LEAD_IN_STEP_M",
    "APPROACH_TERMINAL_CONNECTOR_SAMPLES",
    "APPROACH_TERMINAL_CONNECTOR_FRACTIONS",
    "ApproachExecutionTarget",
    "ApproachTerminalPlan",
    "ApproachTerminalError",
    "TerminalFailureCode",
    "load_approach_endpoint_plan",
    "plan_approach_terminal",
    "terminal_pose_errors",
    "terminal_pose_reached",
    "terminal_endpoint_passed",
    "classify_terminal_failure",
]

#: Final straight before the endpoint. A 1.5 m straight at the selected heading
#: lets the shared Pure Pursuit law converge in yaw before the stop; it is short
#: enough to stay inside the measured bay-03 staging region.
APPROACH_TERMINAL_LEAD_IN_M = 1.5

#: Local terminal acceptance. These are deliberately separate from the global
#: aisle ``ARRIVAL_RADIUS_M`` (0.75 m) and from every other Skill's thresholds.
#: The post-approach Entry audit remains the final authority on feasibility.
APPROACH_TERMINAL_POSITION_TOLERANCE_M = 0.10
APPROACH_TERMINAL_HEADING_TOLERANCE_DEG = 1.5

#: Local low-speed cap for the endpoint segment. Reuses the shared Pure Pursuit
#: law; the goal slowdown brings the vehicle to the terminal straight at
#: ``0.15 m/s``. The cap must be high enough for the stopped charger to launch
#: (the same reason ``PARKING_LAUNCH_THROTTLE`` exists in the parking law).
APPROACH_TERMINAL_SPEED_CAP_MPS = 0.50

#: The selected endpoint must be able to join the existing route without a
#: large lateral jump. The staging candidates are within a few centimetres.
APPROACH_TERMINAL_MAX_JOIN_LATERAL_M = 0.50

#: A real Approach segment can begin with the vehicle only approximately on
#: the graph route (CAP-12-03-01 START-01 began 0.70 m to the east). Leaving
#: that error to the final 1.5 m straight made the shared Pure Pursuit law
#: cross the endpoint with -8.16 deg heading error. These thresholds decide
#: when the terminal route must start from the measured pose instead.
APPROACH_TERMINAL_START_POSITION_TOLERANCE_M = 0.05
APPROACH_TERMINAL_START_HEADING_TOLERANCE_DEG = (
    APPROACH_TERMINAL_HEADING_TOLERANCE_DEG
)
APPROACH_TERMINAL_MAX_START_OFFSET_M = 2.0

#: A start connector is a cubic Hermite-like transition from the measured pose
#: to the final straight. It may not wander far from the approved route and
#: must satisfy the production wheelbase/steering audit. The primary radius
#: keeps a margin below the 45 deg steering limit; the fallback still never
#: exceeds the production limit. The 1.0 m corridor bound keeps a transition
#: east of the occupied bay-11 vehicle (its east edge is x=-6.99) while still
#: covering the measured START-01 offset of 0.703 m.
APPROACH_TERMINAL_MAX_CONNECTOR_DEVIATION_M = 1.0
APPROACH_TERMINAL_CONNECTOR_MIN_RADIUS_M = 3.3
APPROACH_TERMINAL_CONNECTOR_FALLBACK_RADIUS_M = 3.0

#: Prefer the longest terminal straight that still has a feasible connector.
#: 2.0 m is the measured compromise for the START-01 0.70 m lateral error:
#: connector radius 3.66 m (39.34 deg required steer) plus a 2.0 m straight.
APPROACH_TERMINAL_MAX_LEAD_IN_M = 2.25
APPROACH_TERMINAL_LEAD_IN_STEP_M = 0.25
APPROACH_TERMINAL_CONNECTOR_SAMPLES = 40
APPROACH_TERMINAL_CONNECTOR_FRACTIONS = tuple(
    0.20 + 0.05 * index for index in range(9)
)


class TerminalFailureCode:
    NO_FEASIBLE_ENDPOINT = "NO_FEASIBLE_ENDPOINT"
    ENDPOINT_UNREACHABLE = "ENDPOINT_UNREACHABLE"
    APPROACH_REFERENCE_CONFLICT = "APPROACH_REFERENCE_CONFLICT"
    ROUTE_PLANNING_FAILED = "ROUTE_PLANNING_FAILED"
    TERMINAL_POSE_NOT_REACHED = "TERMINAL_POSE_NOT_REACHED"
    TERMINAL_HEADING_NOT_REACHED = "TERMINAL_HEADING_NOT_REACHED"
    TERMINAL_ENTRY_FEASIBILITY_FAILED = "TERMINAL_ENTRY_FEASIBILITY_FAILED"
    TERMINAL_START_INFEASIBLE = "TERMINAL_START_INFEASIBLE"

    ALL = frozenset(
        {
            NO_FEASIBLE_ENDPOINT,
            ENDPOINT_UNREACHABLE,
            APPROACH_REFERENCE_CONFLICT,
            ROUTE_PLANNING_FAILED,
            TERMINAL_POSE_NOT_REACHED,
            TERMINAL_HEADING_NOT_REACHED,
            TERMINAL_ENTRY_FEASIBILITY_FAILED,
            TERMINAL_START_INFEASIBLE,
        }
    )


class ApproachTerminalError(ValueError):
    """A selected endpoint cannot be expressed at the execution boundary."""

    def __init__(self, code: str, reason: str) -> None:
        if code not in TerminalFailureCode.ALL:
            raise ValueError(f"unknown terminal failure code {code!r}")
        if type(reason) is not str or not reason.strip():
            raise ValueError("reason must be a non-blank str")
        self.code = code
        self.reason = reason
        super().__init__(f"{code}: {reason}")


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            f"{name} must be a number",
        )
    number = float(value)
    if not math.isfinite(number):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            f"{name} must be finite",
        )
    return number


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            f"{name} must be a non-blank str",
        )
    return value


def _bezier_samples(
    p0: tuple[float, float],
    p1: tuple[float, float],
    p2: tuple[float, float],
    p3: tuple[float, float],
    count: int,
) -> tuple[tuple[float, float], ...]:
    points = []
    for index in range(count + 1):
        t = index / float(count)
        u = 1.0 - t
        points.append(
            (
                u * u * u * p0[0]
                + 3.0 * u * u * t * p1[0]
                + 3.0 * u * t * t * p2[0]
                + t * t * t * p3[0],
                u * u * u * p0[1]
                + 3.0 * u * u * t * p1[1]
                + 3.0 * u * t * t * p2[1]
                + t * t * t * p3[1],
            )
        )
    return tuple(points)


def _polyline_distance(
    point: tuple[float, float],
    polyline: Sequence[Sequence[float]],
) -> float:
    return min(
        point_to_segment_distance(
            point[0],
            point[1],
            polyline[index - 1][0],
            polyline[index - 1][1],
            polyline[index][0],
            polyline[index][1],
        )
        for index in range(1, len(polyline))
    )


def _route_alignment(
    route_points: Sequence[tuple[float, float]],
    cumulative: Sequence[float],
    x: float,
    y: float,
    yaw_rad: float,
) -> tuple[float, float, float]:
    s, _, _, lateral = project_to_path(
        route_points, cumulative, x, y, 0.0
    )
    p0 = point_at_s(route_points, cumulative, s)
    p1 = point_at_s(
        route_points, cumulative, min(float(cumulative[-1]), s + 0.5)
    )
    if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) <= 1e-9:
        p0 = route_points[-2]
        p1 = route_points[-1]
    tangent = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    return s, lateral, wrap_angle(yaw_rad - tangent)


def _turn_min_radius_m(turn: dict) -> float:
    """Return the audit radius, mapping a truly straight path to +infinity.

    ``turn_metrics`` uses ``None`` for a path whose circumradius is infinite,
    i.e. a collinear/straight path. That is zero curvature, not a zero radius.
    Any other missing or non-finite value is a broken audit and is rejected:
    only a straight path (zero maximum turn) may use the infinity mapping.
    """

    radius = turn.get("min_radius_m")
    if radius is None:
        required = turn.get("max_required_steer_deg")
        max_turn = turn.get("max_turn_deg")
        if (
            turn.get("kinematically_feasible") is not True
            or type(required) not in (int, float)
            or type(max_turn) not in (int, float)
            or not math.isfinite(float(required))
            or not math.isfinite(float(max_turn))
            or abs(float(max_turn)) > 1e-9
        ):
            raise ApproachTerminalError(
                TerminalFailureCode.ROUTE_PLANNING_FAILED,
                "turn audit returned no finite radius for a non-straight path",
            )
        return math.inf
    if type(radius) not in (int, float):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "turn audit radius is not a number",
        )
    value = float(radius)
    if not math.isfinite(value) or value <= 0.0:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "turn audit radius is not a finite positive number",
        )
    return value


def _audit_terminal_path(
    points: Sequence[Sequence[float]],
    *,
    footprint: Footprint | None,
    obstacle_points: Sequence[Sequence[float]],
    required_clearance_m: float,
) -> dict:
    """Audit the planned terminal route with the production geometry checks."""

    if footprint is None:
        turn = turn_metrics(points)
        report = {
            "feasible": bool(turn["kinematically_feasible"]),
            "reasons": [] if turn["kinematically_feasible"] else [
                "required_steer_exceeds_limit"
            ],
            "required_clearance_m": float(required_clearance_m),
            "turn": turn,
            "clearance": {"min_clearance_m": None},
            "footprint": None,
        }
        return report
    report = evaluate_path(
        points,
        footprint,
        obstacle_points,
        required_clearance_m=float(required_clearance_m),
        sample_step_m=0.25,
    )
    if not obstacle_points:
        # No measured obstacle cloud is available; the kinematic audit still
        # applies, but a missing cloud is not treated as a blocked path.
        reasons = [
            reason
            for reason in report["reasons"]
            if not reason.startswith("clearance_not_measured")
        ]
        report = dict(report)
        report["reasons"] = reasons
        report["feasible"] = not reasons
    return report


@dataclass(frozen=True)
class _StartConnector:
    points: tuple[tuple[float, float], ...]
    lead_in_xy: tuple[float, float]
    lead_in_m: float
    join_s_m: float
    join_lateral_m: float
    control_fraction: float
    deviation_m: float
    audit: dict


def _prefer_connector_candidate(
    candidate: _StartConnector,
    best: _StartConnector | None,
) -> bool:
    """Existing ordering: longer lead-in first, then larger turn radius."""

    if best is None:
        return True
    if candidate.lead_in_m > best.lead_in_m + 1e-9:
        return True
    if abs(candidate.lead_in_m - best.lead_in_m) <= 1e-9:
        return _turn_min_radius_m(
            candidate.audit["turn"]
        ) > _turn_min_radius_m(best.audit["turn"])
    return False


def _connector_candidate(
    *,
    start_pose: tuple[float, float, float],
    lead_in_xy: tuple[float, float],
    target_yaw_rad: float,
    control_fraction: float,
    samples: int,
) -> tuple[tuple[float, float], ...]:
    x0, y0, yaw0 = start_pose
    chord = math.hypot(lead_in_xy[0] - x0, lead_in_xy[1] - y0)
    if chord <= 1e-9:
        raise ApproachTerminalError(
            TerminalFailureCode.TERMINAL_START_INFEASIBLE,
            "start connector has zero length",
        )
    reach = chord * control_fraction
    p1 = (x0 + reach * math.cos(yaw0), y0 + reach * math.sin(yaw0))
    p2 = (
        lead_in_xy[0] - reach * math.cos(target_yaw_rad),
        lead_in_xy[1] - reach * math.sin(target_yaw_rad),
    )
    return _bezier_samples(
        (x0, y0), p1, p2, lead_in_xy, samples
    )


def _plan_start_connector(
    *,
    route_points: Sequence[tuple[float, float]],
    cumulative: Sequence[float],
    start_pose: tuple[float, float, float],
    target: "ApproachExecutionTarget",
    forward: tuple[float, float],
    requested_lead_in_m: float,
    max_join_lateral_m: float,
    footprint: Footprint | None,
    obstacle_points: Sequence[Sequence[float]],
    required_clearance_m: float,
    max_start_offset_m: float,
    max_deviation_m: float,
    min_radius_m: float,
    fallback_radius_m: float,
    max_lead_in_m: float,
    lead_in_step_m: float,
    samples: int,
) -> _StartConnector:
    """Build the longest feasible transition from the measured pose."""

    start_offset = _polyline_distance(
        (start_pose[0], start_pose[1]), route_points
    )
    if start_offset > max_start_offset_m + 1e-9:
        raise ApproachTerminalError(
            TerminalFailureCode.TERMINAL_START_INFEASIBLE,
            f"measured pose is {start_offset:.3f} m off the approved route",
        )
    for required_radius in sorted(
        {float(min_radius_m), float(fallback_radius_m)}, reverse=True
    ):
        best: _StartConnector | None = None
        lead_in_m = float(requested_lead_in_m)
        upper_lead_in_m = max(float(max_lead_in_m), float(requested_lead_in_m))
        while lead_in_m <= upper_lead_in_m + 1e-9:
            lead_in_xy = (
                target.x - forward[0] * lead_in_m,
                target.y - forward[1] * lead_in_m,
            )
            ahead = (
                (lead_in_xy[0] - start_pose[0]) * forward[0]
                + (lead_in_xy[1] - start_pose[1]) * forward[1]
            )
            if ahead <= 1e-9:
                lead_in_m += lead_in_step_m
                continue
            join_s, _, _, join_lateral = project_to_path(
                route_points,
                cumulative,
                lead_in_xy[0],
                lead_in_xy[1],
                0.0,
            )
            if join_s <= 1e-6 or join_lateral > max_join_lateral_m + 1e-9:
                lead_in_m += lead_in_step_m
                continue
            for fraction in APPROACH_TERMINAL_CONNECTOR_FRACTIONS:
                connector = _connector_candidate(
                    start_pose=start_pose,
                    lead_in_xy=lead_in_xy,
                    target_yaw_rad=target.yaw_rad,
                    control_fraction=fraction,
                    samples=samples,
                )
                deviation = max(
                    _polyline_distance(point, route_points)
                    for point in connector
                )
                if deviation > max_deviation_m + 1e-9:
                    continue
                path = connector + ((target.x, target.y),)
                audit = _audit_terminal_path(
                    path,
                    footprint=footprint,
                    obstacle_points=obstacle_points,
                    required_clearance_m=required_clearance_m,
                )
                if not audit["feasible"]:
                    continue
                radius = _turn_min_radius_m(audit["turn"])
                if radius + 1e-9 < required_radius:
                    continue
                candidate = _StartConnector(
                    points=connector,
                    lead_in_xy=lead_in_xy,
                    lead_in_m=lead_in_m,
                    join_s_m=join_s,
                    join_lateral_m=join_lateral,
                    control_fraction=fraction,
                    deviation_m=deviation,
                    audit=audit,
                )
                # Search lead-in lengths ascending: keep the longest feasible
                # straight. Within one length keep the largest turn radius;
                # collinear paths are +infinity, not a missing value.
                if _prefer_connector_candidate(candidate, best):
                    best = candidate
            lead_in_m += lead_in_step_m
        if best is not None:
            return best
    raise ApproachTerminalError(
        TerminalFailureCode.TERMINAL_START_INFEASIBLE,
        "no curvature-bounded start connector reaches the terminal straight",
    )


@dataclass(frozen=True)
class ApproachExecutionTarget:
    """The selected endpoint as a complete execution target pose."""

    endpoint_id: str
    x: float
    y: float
    yaw_rad: float
    source: str = "approach_endpoint_plan"
    #: The node identity/coordinates the endpoint plan was evaluated against.
    #: Both are optional for legacy in-process callers; when the plan JSON
    #: carries a reference the loader populates them and the execution
    #: boundary refuses a mismatch instead of silently using another node.
    approach_node_id: Optional[str] = None
    approach_node_xy: Optional[tuple[float, float]] = None
    #: Measured centre of the terminal area the endpoint was planned in. When
    #: present it is the gate reference instead of ``approach_node_xy``; the
    #: node still proves route identity. This separates the bay-11 graph node
    #: (Entry arc exit) from its measured staging area.
    approach_terminal_xy: Optional[tuple[float, float]] = None

    def __post_init__(self) -> None:
        _nonblank(self.endpoint_id, "endpoint_id")
        _nonblank(self.source, "source")
        object.__setattr__(self, "x", _finite(self.x, "x"))
        object.__setattr__(self, "y", _finite(self.y, "y"))
        object.__setattr__(self, "yaw_rad", _finite(self.yaw_rad, "yaw_rad"))
        if self.approach_node_id is not None:
            _nonblank(self.approach_node_id, "approach_node_id")
        for name in ("approach_node_xy", "approach_terminal_xy"):
            point = getattr(self, name)
            if point is None:
                continue
            if not isinstance(point, (tuple, list)) or len(point) != 2:
                raise ApproachTerminalError(
                    TerminalFailureCode.ROUTE_PLANNING_FAILED,
                    f"{name} must be an (x, y) pair",
                )
            object.__setattr__(
                self,
                name,
                (
                    _finite(point[0], f"{name}.x"),
                    _finite(point[1], f"{name}.y"),
                ),
            )

    @property
    def terminal_xy(self) -> tuple[float, float]:
        if self.approach_terminal_xy is not None:
            return self.approach_terminal_xy
        if self.approach_node_xy is not None:
            return self.approach_node_xy
        return (self.x, self.y)

    @property
    def pose(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.yaw_rad)

    def to_metadata(self) -> dict:
        payload = {
            "endpoint_id": self.endpoint_id,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "yaw_rad": round(self.yaw_rad, 6),
            "yaw_deg": round(math.degrees(wrap_angle(self.yaw_rad)), 4),
            "source": self.source,
        }
        if (
            self.approach_node_id is not None
            or self.approach_node_xy is not None
            or self.approach_terminal_xy is not None
        ):
            payload["approach_reference"] = {
                "approach_node_id": self.approach_node_id,
                "approach_node_xy": (
                    None
                    if self.approach_node_xy is None
                    else [
                        round(self.approach_node_xy[0], 6),
                        round(self.approach_node_xy[1], 6),
                    ]
                ),
                "terminal_xy": (
                    None
                    if self.approach_terminal_xy is None
                    else [
                        round(self.approach_terminal_xy[0], 6),
                        round(self.approach_terminal_xy[1], 6),
                    ]
                ),
            }
        return payload


@dataclass(frozen=True)
class ApproachTerminalPlan:
    """The route suffix and local arrival contract for one endpoint."""

    target: ApproachExecutionTarget
    route_points: tuple[tuple[float, float], ...]
    lead_in_xy: tuple[float, float]
    join_s_m: float
    join_lateral_m: float
    lead_in_m: float
    position_tolerance_m: float
    heading_tolerance_deg: float
    speed_cap_mps: float
    approach_node_xy: tuple[float, float]
    approach_area_distance_m: float
    requested_lead_in_m: float = APPROACH_TERMINAL_LEAD_IN_M
    approach_node_id: Optional[str] = None
    approach_terminal_xy: Optional[tuple[float, float]] = None
    start_connector_used: bool = False
    start_cross_track_m: Optional[float] = None
    start_heading_error_deg: Optional[float] = None
    start_connector_deviation_m: Optional[float] = None
    terminal_path_feasibility: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        if len(self.route_points) < 2:
            raise ValueError("terminal route needs at least two points")
        last_x, last_y = self.route_points[-1]
        if math.hypot(last_x - self.target.x, last_y - self.target.y) > 1e-6:
            raise ValueError("terminal route must end at the selected endpoint")
        if not (0.0 < self.position_tolerance_m <= 1.0):
            raise ValueError("position tolerance must be in (0, 1] m")
        if not (0.0 < self.heading_tolerance_deg <= 30.0):
            raise ValueError("heading tolerance must be in (0, 30] deg")
        if not (0.0 < self.speed_cap_mps <= 1.0):
            raise ValueError("speed cap must be in (0, 1] m/s")

    @property
    def target_pose(self) -> tuple[float, float, float]:
        return self.target.pose

    @property
    def heading_tolerance_rad(self) -> float:
        return math.radians(self.heading_tolerance_deg)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.approach_terminal.v1",
            "endpoint": self.target.to_metadata(),
            "target_pose": {
                "x": round(self.target.x, 4),
                "y": round(self.target.y, 4),
                "yaw_rad": round(self.target.yaw_rad, 6),
                "yaw_deg": round(
                    math.degrees(wrap_angle(self.target.yaw_rad)), 4
                ),
            },
            "lead_in_xy": [round(v, 4) for v in self.lead_in_xy],
            "lead_in_m": round(self.lead_in_m, 4),
            "join_s_m": round(self.join_s_m, 4),
            "join_lateral_m": round(self.join_lateral_m, 4),
            "route_point_count": len(self.route_points),
            "route_length_m": round(
                cumulative_lengths(self.route_points)[-1], 4
            ),
            "position_tolerance_m": self.position_tolerance_m,
            "heading_tolerance_deg": self.heading_tolerance_deg,
            "speed_cap_mps": self.speed_cap_mps,
            "approach_node_xy": [round(v, 4) for v in self.approach_node_xy],
            "approach_terminal_xy": [
                round(v, 4) for v in (self.approach_terminal_xy or self.approach_node_xy)
            ],
            "approach_node_id": self.approach_node_id,
            "approach_area_distance_m": round(self.approach_area_distance_m, 4),
            "start_connector": {
                "used": self.start_connector_used,
                "cross_track_m": (
                    None
                    if self.start_cross_track_m is None
                    else round(self.start_cross_track_m, 4)
                ),
                "heading_error_deg": (
                    None
                    if self.start_heading_error_deg is None
                    else round(self.start_heading_error_deg, 4)
                ),
                "deviation_m": (
                    None
                    if self.start_connector_deviation_m is None
                    else round(self.start_connector_deviation_m, 4)
                ),
                "requested_lead_in_m": round(self.requested_lead_in_m, 4),
                "effective_lead_in_m": round(self.lead_in_m, 4),
                "path_feasibility": self.terminal_path_feasibility,
            },
        }


def load_approach_endpoint_plan(
    path: str | Path,
    *,
    expected_approach_node_id: Optional[str] = None,
    expected_approach_node_xy: Optional[tuple[float, float]] = None,
) -> ApproachExecutionTarget:
    """Read the selected endpoint from ``approach_endpoint_plan.json``.

    When the executor supplies the node it will actually stop against, the
    plan must carry a matching ``approach_reference``. A legacy plan without
    one, or a plan evaluated against another node, is refused: the pre-session
    gate and the executor may never measure the endpoint against different
    references (CAP-18.01C-01).
    """

    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as error:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            f"cannot read approach endpoint plan: {type(error).__name__}: {error}",
        ) from None
    if not isinstance(payload, dict):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "approach endpoint plan is not a JSON object",
        )
    status = payload.get("status")
    if status != "selected":
        raise ApproachTerminalError(
            TerminalFailureCode.NO_FEASIBLE_ENDPOINT,
            f"approach endpoint plan status is {status!r}, not 'selected'",
        )
    selected = payload.get("selected")
    if not isinstance(selected, dict):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "selected approach endpoint is missing",
        )
    endpoint = selected.get("endpoint")
    if not isinstance(endpoint, dict):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "selected endpoint pose is missing",
        )
    if endpoint.get("yaw_rad") is not None:
        yaw_rad = endpoint["yaw_rad"]
    elif endpoint.get("yaw_deg") is not None:
        yaw_rad = math.radians(float(endpoint["yaw_deg"]))
    else:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "selected endpoint has no yaw; refusing a position-only target",
        )

    reference = payload.get("approach_reference")
    node_id: Optional[str] = None
    node_xy: Optional[tuple[float, float]] = None
    terminal_xy: Optional[tuple[float, float]] = None
    if reference is not None:
        if not isinstance(reference, dict):
            raise ApproachTerminalError(
                TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                "approach_reference is not a JSON object",
            )
        raw_id = reference.get("approach_node_id")
        if raw_id is not None:
            if type(raw_id) is not str or not raw_id.strip():
                raise ApproachTerminalError(
                    TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                    "approach_reference.approach_node_id is not a non-blank str",
                )
            node_id = raw_id
        raw_xy = reference.get("approach_node_xy")
        if raw_xy is not None:
            if (
                not isinstance(raw_xy, (list, tuple))
                or len(raw_xy) != 2
                or any(
                    type(value) not in (int, float)
                    or not math.isfinite(float(value))
                    for value in raw_xy
                )
            ):
                raise ApproachTerminalError(
                    TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                    "approach_reference.approach_node_xy is not a finite "
                    "(x, y) pair",
                )
            node_xy = (float(raw_xy[0]), float(raw_xy[1]))
        raw_terminal = reference.get("terminal_xy")
        if raw_terminal is not None:
            if (
                not isinstance(raw_terminal, (list, tuple))
                or len(raw_terminal) != 2
                or any(
                    type(value) not in (int, float)
                    or not math.isfinite(float(value))
                    for value in raw_terminal
                )
            ):
                raise ApproachTerminalError(
                    TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                    "approach_reference.terminal_xy is not a finite (x, y) pair",
                )
            terminal_xy = (float(raw_terminal[0]), float(raw_terminal[1]))

    if expected_approach_node_id is not None:
        if reference is None:
            raise ApproachTerminalError(
                TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                "the approach plan carries no terminal reference; refusing to "
                f"measure it against {expected_approach_node_id!r}",
            )
        if node_id != expected_approach_node_id:
            raise ApproachTerminalError(
                TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                f"approach plan reference {node_id!r} does not match the "
                f"execution node {expected_approach_node_id!r}",
            )
    if expected_approach_node_xy is not None:
        expected = (float(expected_approach_node_xy[0]), float(expected_approach_node_xy[1]))
        if node_xy is None:
            raise ApproachTerminalError(
                TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                "the approach plan carries no terminal node coordinates; "
                "refusing to assume the execution node position",
            )
        if math.hypot(node_xy[0] - expected[0], node_xy[1] - expected[1]) > 1e-6:
            raise ApproachTerminalError(
                TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                f"approach plan node {node_xy} does not match the execution "
                f"node {expected}",
            )

    return ApproachExecutionTarget(
        endpoint_id=_nonblank(endpoint.get("endpoint_id"), "endpoint_id"),
        x=endpoint.get("x"),
        y=endpoint.get("y"),
        yaw_rad=yaw_rad,
        source=str(endpoint.get("source") or "approach_endpoint_plan"),
        approach_node_id=node_id,
        approach_node_xy=node_xy,
        approach_terminal_xy=terminal_xy,
    )


def plan_approach_terminal(
    route_points: Sequence[Sequence[float]],
    *,
    approach_node_xy: tuple[float, float],
    target: ApproachExecutionTarget,
    approach_node_id: Optional[str] = None,
    lead_in_m: float = APPROACH_TERMINAL_LEAD_IN_M,
    position_tolerance_m: float = APPROACH_TERMINAL_POSITION_TOLERANCE_M,
    heading_tolerance_deg: float = APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    speed_cap_mps: float = APPROACH_TERMINAL_SPEED_CAP_MPS,
    max_join_lateral_m: float = APPROACH_TERMINAL_MAX_JOIN_LATERAL_M,
    approach_area_radius_m: float = 1.5,
    start_pose: Sequence[float] | None = None,
    footprint: Footprint | None = None,
    obstacle_points: Sequence[Sequence[float]] = (),
    required_clearance_m: float = 0.2,
    start_position_tolerance_m: float = (
        APPROACH_TERMINAL_START_POSITION_TOLERANCE_M
    ),
    start_heading_tolerance_deg: float = (
        APPROACH_TERMINAL_START_HEADING_TOLERANCE_DEG
    ),
    max_start_offset_m: float = APPROACH_TERMINAL_MAX_START_OFFSET_M,
    max_connector_deviation_m: float = (
        APPROACH_TERMINAL_MAX_CONNECTOR_DEVIATION_M
    ),
    connector_min_radius_m: float = APPROACH_TERMINAL_CONNECTOR_MIN_RADIUS_M,
    connector_fallback_radius_m: float = (
        APPROACH_TERMINAL_CONNECTOR_FALLBACK_RADIUS_M
    ),
    max_lead_in_m: float = APPROACH_TERMINAL_MAX_LEAD_IN_M,
    lead_in_step_m: float = APPROACH_TERMINAL_LEAD_IN_STEP_M,
) -> ApproachTerminalPlan:
    """Build a route suffix that ends at ``target`` with its exact heading.

    When ``start_pose`` is supplied and the real vehicle is not on the graph
    route, the suffix starts from that measured pose with a curvature-bounded
    connector. Keeping the initial cross-track/heading error for the final
    straight was the CAP-12-03-01 START-01 failure: the car reached the
    endpoint with -8.158 deg heading error. An on-route start keeps the
    original plan byte-for-byte, so the accepted CAP-12-02-03 path is not
    changed.
    """

    if not isinstance(target, ApproachExecutionTarget):
        raise TypeError("target must be an ApproachExecutionTarget")
    points = tuple(
        (float(point[0]), float(point[1])) for point in route_points
    )
    if len(points) < 2:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "route needs at least two points",
        )
    start: tuple[float, float, float] | None = None
    if start_pose is not None:
        if len(start_pose) != 3:
            raise ApproachTerminalError(
                TerminalFailureCode.TERMINAL_START_INFEASIBLE,
                "start_pose must contain x, y and yaw_rad",
            )
        start = (
            _finite(start_pose[0], "start_pose.x"),
            _finite(start_pose[1], "start_pose.y"),
            _finite(start_pose[2], "start_pose.yaw_rad"),
        )
    try:
        obstacles = tuple(
            (float(point[0]), float(point[1])) for point in obstacle_points
        )
    except (TypeError, ValueError):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "obstacle_points must be an iterable of (x, y) pairs",
        ) from None
    for name, value in (
        ("lead_in_m", lead_in_m),
        ("position_tolerance_m", position_tolerance_m),
        ("heading_tolerance_deg", heading_tolerance_deg),
        ("speed_cap_mps", speed_cap_mps),
        ("max_join_lateral_m", max_join_lateral_m),
        ("approach_area_radius_m", approach_area_radius_m),
        ("required_clearance_m", required_clearance_m),
        ("start_position_tolerance_m", start_position_tolerance_m),
        ("start_heading_tolerance_deg", start_heading_tolerance_deg),
        ("max_start_offset_m", max_start_offset_m),
        ("max_connector_deviation_m", max_connector_deviation_m),
        ("connector_min_radius_m", connector_min_radius_m),
        ("connector_fallback_radius_m", connector_fallback_radius_m),
        ("max_lead_in_m", max_lead_in_m),
        ("lead_in_step_m", lead_in_step_m),
    ):
        _finite(value, name)
    for name, value in (
        ("required_clearance_m", required_clearance_m),
        ("start_position_tolerance_m", start_position_tolerance_m),
        ("start_heading_tolerance_deg", start_heading_tolerance_deg),
        ("max_start_offset_m", max_start_offset_m),
        ("max_connector_deviation_m", max_connector_deviation_m),
        ("connector_min_radius_m", connector_min_radius_m),
        ("connector_fallback_radius_m", connector_fallback_radius_m),
        ("max_lead_in_m", max_lead_in_m),
        ("lead_in_step_m", lead_in_step_m),
    ):
        if float(value) <= 0.0:
            raise ApproachTerminalError(
                TerminalFailureCode.ROUTE_PLANNING_FAILED,
                f"{name} must be positive",
            )
    if lead_in_m <= 0.0:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED, "lead_in_m must be positive"
        )
    if max_join_lateral_m <= 0.0:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "max_join_lateral_m must be positive",
        )
    if not (0.0 < position_tolerance_m <= 1.0):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "position_tolerance_m must be in (0, 1]",
        )
    if not (0.0 < heading_tolerance_deg <= 30.0):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "heading_tolerance_deg must be in (0, 30]",
        )
    if not (0.0 < speed_cap_mps <= 1.0):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "speed_cap_mps must be in (0, 1]",
        )
    node_x, node_y = float(approach_node_xy[0]), float(approach_node_xy[1])
    if approach_node_id is not None:
        if type(approach_node_id) is not str or not approach_node_id.strip():
            raise ApproachTerminalError(
                TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                "approach_node_id must be a non-blank str",
            )
        if (
            target.approach_node_id is not None
            and target.approach_node_id != approach_node_id
        ):
            raise ApproachTerminalError(
                TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
                f"endpoint was planned against {target.approach_node_id!r}, "
                f"execution uses {approach_node_id!r}",
            )
    if target.approach_node_xy is not None and (
        math.hypot(
            target.approach_node_xy[0] - node_x,
            target.approach_node_xy[1] - node_y,
        )
        > 1e-6
    ):
        raise ApproachTerminalError(
            TerminalFailureCode.APPROACH_REFERENCE_CONFLICT,
            f"endpoint was planned against node {target.approach_node_xy}, "
            f"execution uses {approach_node_xy}",
        )
    area_x, area_y = (
        target.approach_terminal_xy
        if target.approach_terminal_xy is not None
        else (node_x, node_y)
    )
    area_distance = math.hypot(target.x - area_x, target.y - area_y)
    if area_distance > approach_area_radius_m + 1e-9:
        raise ApproachTerminalError(
            TerminalFailureCode.ENDPOINT_UNREACHABLE,
            f"selected endpoint is {area_distance:.3f} m from the terminal "
            "area",
        )

    forward = (math.cos(target.yaw_rad), math.sin(target.yaw_rad))
    cumulative = cumulative_lengths(points)
    start_connector = None
    start_cross_track_m = None
    start_heading_error_deg = None
    if start is not None:
        start_s, start_lateral, start_heading_error = _route_alignment(
            points, cumulative, start[0], start[1], start[2]
        )
        start_cross_track_m = float(start_lateral)
        start_heading_error_deg = math.degrees(start_heading_error)
        off_route = (
            start_lateral > start_position_tolerance_m + 1e-9
            or abs(start_heading_error_deg)
            > start_heading_tolerance_deg + 1e-9
        )
        if off_route:
            start_connector = _plan_start_connector(
                route_points=points,
                cumulative=cumulative,
                start_pose=start,
                target=target,
                forward=forward,
                requested_lead_in_m=float(lead_in_m),
                max_join_lateral_m=float(max_join_lateral_m),
                footprint=footprint,
                obstacle_points=obstacles,
                required_clearance_m=float(required_clearance_m),
                max_start_offset_m=float(max_start_offset_m),
                max_deviation_m=float(max_connector_deviation_m),
                min_radius_m=float(connector_min_radius_m),
                fallback_radius_m=float(connector_fallback_radius_m),
                max_lead_in_m=float(max_lead_in_m),
                lead_in_step_m=float(lead_in_step_m),
                samples=APPROACH_TERMINAL_CONNECTOR_SAMPLES,
            )

    if start_connector is not None:
        lead_in = start_connector.lead_in_xy
        join_s = start_connector.join_s_m
        join_lateral = start_connector.join_lateral_m
        effective_lead_in_m = start_connector.lead_in_m
        has_connector = True
        terminal_points = list(start_connector.points)
        terminal_points.append((target.x, target.y))
        terminal_path_feasibility = start_connector.audit
        connector_deviation_m = start_connector.deviation_m
    else:
        has_connector = False
        effective_lead_in_m = float(lead_in_m)
        lead_in = (
            target.x - forward[0] * lead_in_m,
            target.y - forward[1] * lead_in_m,
        )
        join_s, _, _, join_lateral = project_to_path(
            points, cumulative, lead_in[0], lead_in[1], 0.0
        )
        if join_lateral > max_join_lateral_m + 1e-9:
            raise ApproachTerminalError(
                TerminalFailureCode.ENDPOINT_UNREACHABLE,
                "selected endpoint lead-in is "
                f"{join_lateral:.3f} m off the approach route",
            )
        if join_s <= 1e-6:
            raise ApproachTerminalError(
                TerminalFailureCode.ENDPOINT_UNREACHABLE,
                "selected endpoint lead-in projects onto the route start",
            )

        prefix: list[tuple[float, float]] = []
        for index, point in enumerate(points):
            if cumulative[index] < join_s - 1e-9:
                prefix.append(point)
            else:
                break
        if not prefix:
            raise ApproachTerminalError(
                TerminalFailureCode.ROUTE_PLANNING_FAILED,
                "route prefix before the endpoint is empty",
            )

        # Connect the last original route point directly to the lead-in.
        # Appending the perpendicular projection would create a tiny backward
        # jog when the lead-in lies just north of the projection; the straight
        # connector keeps the terminal path monotonic.
        terminal_points = list(prefix)
        for point in (lead_in, (target.x, target.y)):
            if math.hypot(
                point[0] - terminal_points[-1][0],
                point[1] - terminal_points[-1][1],
            ) > 1e-6:
                terminal_points.append(point)
        if terminal_points[-1] != (target.x, target.y):
            terminal_points.append((target.x, target.y))
        connector_deviation_m = None
        terminal_path_feasibility = _audit_terminal_path(
            terminal_points,
            footprint=footprint,
            obstacle_points=obstacles,
            required_clearance_m=float(required_clearance_m),
        )
        if not terminal_path_feasibility["feasible"]:
            raise ApproachTerminalError(
                TerminalFailureCode.ROUTE_PLANNING_FAILED,
                "planned terminal route is not feasible: "
                + "; ".join(terminal_path_feasibility["reasons"]),
            )
    if len(terminal_points) < 3:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "terminal route has no lead-in segment",
        )
    final_dx = terminal_points[-1][0] - terminal_points[-2][0]
    final_dy = terminal_points[-1][1] - terminal_points[-2][1]
    final_length = math.hypot(final_dx, final_dy)
    if final_length <= 1e-6:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "terminal route ends without a final segment",
        )
    final_heading = math.atan2(final_dy, final_dx)
    if abs(wrap_angle(final_heading - target.yaw_rad)) > 1e-6:
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "terminal route tangent does not match the selected endpoint yaw",
        )
    if (
        math.hypot(
            terminal_points[-2][0] - lead_in[0],
            terminal_points[-2][1] - lead_in[1],
        )
        > 1e-6
    ):
        raise ApproachTerminalError(
            TerminalFailureCode.ROUTE_PLANNING_FAILED,
            "terminal route penultimate point is not the lead-in",
        )

    return ApproachTerminalPlan(
        target=target,
        route_points=tuple(terminal_points),
        lead_in_xy=lead_in,
        join_s_m=join_s,
        join_lateral_m=join_lateral,
        lead_in_m=effective_lead_in_m,
        position_tolerance_m=float(position_tolerance_m),
        heading_tolerance_deg=float(heading_tolerance_deg),
        speed_cap_mps=float(speed_cap_mps),
        approach_node_xy=(node_x, node_y),
        approach_node_id=approach_node_id,
        approach_terminal_xy=(area_x, area_y),
        approach_area_distance_m=area_distance,
        requested_lead_in_m=float(lead_in_m),
        start_connector_used=has_connector,
        start_cross_track_m=start_cross_track_m,
        start_heading_error_deg=start_heading_error_deg,
        start_connector_deviation_m=connector_deviation_m,
        terminal_path_feasibility=dict(terminal_path_feasibility),
    )


def terminal_pose_errors(
    x: float,
    y: float,
    yaw_rad: float,
    target: ApproachExecutionTarget,
) -> dict:
    """Position and heading errors of a real state against the endpoint."""

    if not isinstance(target, ApproachExecutionTarget):
        raise TypeError("target must be an ApproachExecutionTarget")
    x = _finite(x, "x")
    y = _finite(y, "y")
    yaw_rad = _finite(yaw_rad, "yaw_rad")
    dx, dy = x - target.x, y - target.y
    forward = (math.cos(target.yaw_rad), math.sin(target.yaw_rad))
    left = (-math.sin(target.yaw_rad), math.cos(target.yaw_rad))
    heading_error = wrap_angle(yaw_rad - target.yaw_rad)
    return {
        "x": round(x, 4),
        "y": round(y, 4),
        "yaw_rad": round(yaw_rad, 6),
        "yaw_deg": round(math.degrees(yaw_rad), 4),
        "dx_m": round(dx, 4),
        "dy_m": round(dy, 4),
        "position_error_m": round(math.hypot(dx, dy), 4),
        "longitudinal_m": round(dx * forward[0] + dy * forward[1], 4),
        "lateral_m": round(dx * left[0] + dy * left[1], 4),
        "heading_error_rad": round(heading_error, 6),
        "heading_error_deg": round(math.degrees(heading_error), 4),
    }


def terminal_pose_reached(
    errors: dict,
    *,
    position_tolerance_m: float,
    heading_tolerance_deg: float,
) -> bool:
    """Both position and heading must satisfy the local terminal tolerances."""

    return (
        float(errors["position_error_m"]) <= float(position_tolerance_m) + 1e-9
        and abs(float(errors["heading_error_deg"]))
        <= float(heading_tolerance_deg) + 1e-9
    )


def terminal_endpoint_passed(
    errors: dict,
    *,
    position_tolerance_m: float,
) -> bool:
    """True once the vehicle has driven past the endpoint beyond tolerance.

    The target lies behind a forward-only controller at that point. Continuing
    to track it cannot recover the pose; the execution loop stops instead of
    waiting for the generic stuck timeout (CAP-12-03-01 START-01 overshot by
    0.545 m before stopping).
    """

    return float(errors["longitudinal_m"]) > float(position_tolerance_m) + 1e-9


def classify_terminal_failure(
    errors: dict,
    *,
    position_tolerance_m: float,
    heading_tolerance_deg: float,
) -> Optional[str]:
    """Return the first failing terminal code, or ``None`` when reached."""

    if float(errors["position_error_m"]) > float(position_tolerance_m) + 1e-9:
        return TerminalFailureCode.TERMINAL_POSE_NOT_REACHED
    if abs(float(errors["heading_error_deg"])) > float(heading_tolerance_deg) + 1e-9:
        return TerminalFailureCode.TERMINAL_HEADING_NOT_REACHED
    return None
