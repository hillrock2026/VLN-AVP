"""CAP-16-01-02A: closed-loop terminal fine approach.

The Approach stage executes an already evaluated joint connector. In the real
CAP-16-01-01 run-04 that single open-loop segment landed 0.18 m beyond the
``park_entry`` endpoint while still moving at about 0.4 m/s, so the production
0.10 m / 1.5 deg gate refused to continue.

This module implements the terminal half of the approved two-stage fix:

1. the coarse stage executes a prefix of the *same evaluated connector* and
   stops at a distinct staging pose short of the endpoint;
2. the terminal stage plans a short connector from the measured Ego pose to
   the **original endpoint pose**, audits it with the production geometry and
   clearance checks, and drives it in closed loop.

Measured evidence drove two decisions that are easy to get wrong:

* the run-04 connector leaves a ~0.10 m lateral error at the staging pose, and
  a 45 deg steering limit cannot remove that inside the last metre, so the
  terminal stage must own enough distance (bounded, but more than one metre);
* tracking the evaluated suffix alone would end parallel to the path, so the
  terminal path is the production ``plan_approach_terminal`` connector, whose
  final straight has exactly the endpoint heading.

The original endpoint pose is never moved, relaxed or replaced. The module is
pure (no ``carla`` import, no motion, no Kernel); the production navigator
still authorizes every motion through Agent-Kernel ``parking.move`` with a
single-use permit.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence

from vln.carla.approach_endpoint_execution import (
    ApproachExecutionTarget,
    ApproachTerminalError,
    ApproachTerminalPlan,
    TerminalFailureCode,
    plan_approach_terminal,
    terminal_pose_errors,
)
from vln.carla.joint_execution import JointConnectorExecutionPlan
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import (
    MAX_STEER_EFF,
    WHEELBASE,
    ControlCommand,
    clamp,
    cumulative_lengths,
    point_at_s,
    project_to_path,
    wrap_angle,
)

__all__ = [
    "TERMINAL_FINE_POSITION_TOLERANCE_M",
    "TERMINAL_FINE_HEADING_TOLERANCE_DEG",
    "TERMINAL_FINE_SPEED_CAP_MPS",
    "TERMINAL_FINE_TARGET_STOP_M",
    "TERMINAL_FINE_MAX_RANGE_M",
    "TERMINAL_FINE_MIN_RANGE_M",
    "TerminalFineCode",
    "TerminalFineError",
    "TerminalFinePlan",
    "TerminalFineMonitor",
    "joint_terminal_offset_for_length",
    "FeedbackFreshness",
    "classify_terminal_safety",
    "plan_terminal_fine_approach",
    "terminal_fine_command",
    "terminal_fine_verdict",
    "terminal_kernel_failure_code",
    "joint_terminal_stage_required",
    "validate_coarse_staging_handoff",
]

#: The production Approach gate. These are the same thresholds the existing
#: terminal contract uses; the fine controller reuses them and never raises
#: them. The controller stops a little inside the gate so the measured stop
#: drift cannot cross it.
TERMINAL_FINE_POSITION_TOLERANCE_M = 0.10
TERMINAL_FINE_HEADING_TOLERANCE_DEG = 1.5
TERMINAL_FINE_TARGET_STOP_M = 0.07

#: The terminal stage is deliberately slower than the coarse connector. The
#: measured run-04 terminal speed was ~0.4 m/s, which could not stop inside
#: 0.10 m; this schedule is distance-proportional with a creep floor and a
#: full brake inside the stop envelope.
TERMINAL_FINE_SPEED_CAP_MPS = 0.30
TERMINAL_FINE_MIN_CRAWL_MPS = 0.08
TERMINAL_FINE_SLOWDOWN_MARGIN_M = 0.06
TERMINAL_FINE_BRAKE_DECEL_MPS2 = 1.0
TERMINAL_FINE_BRAKE_MARGIN_M = 0.04
TERMINAL_FINE_HOLD_SPEED_MPS = 0.12
TERMINAL_FINE_LATERAL_BIAS_GAIN = 1.0
TERMINAL_FINE_HEADING_GAIN = 3.0
TERMINAL_FINE_CURVATURE_DELTA_M = 0.10

#: The terminal path is bounded. It covers the last part of the connector only;
#: the coarse stage owns the rest of the evaluated trajectory.
TERMINAL_FINE_MAX_RANGE_M = 3.0
TERMINAL_FINE_MIN_RANGE_M = 0.60
TERMINAL_FINE_LEAD_IN_M = 0.50
TERMINAL_FINE_MAX_LEAD_IN_M = 1.00
TERMINAL_FINE_REQUIRED_CLEARANCE_M = 0.20
TERMINAL_FINE_MAX_START_OFFSET_M = 1.00

#: Coarse hand-off. The coarse stage may overshoot the planned staging pose
#: (the measured connector does); it may not stop past the original endpoint,
#: stop off the evaluated trajectory, or leave more than the bounded terminal
#: range.
TERMINAL_FINE_HANDOFF_UNDERSHOOT_M = 0.60
TERMINAL_FINE_HANDOFF_MAX_CROSS_TRACK_M = 0.30
TERMINAL_FINE_HANDOFF_MAX_HEADING_DEG = 15.0
TERMINAL_FINE_HANDOFF_STOPPED_SPEED_MPS = 0.05

#: Runtime bounds.
TERMINAL_FINE_MAX_STEPS = 1200
TERMINAL_FINE_MAX_SIM_SECONDS = 40.0
TERMINAL_FINE_STALL_SPEED_MPS = 0.03
TERMINAL_FINE_STALL_SECONDS = 3.0
TERMINAL_FINE_NO_PROGRESS_SECONDS = 8.0
TERMINAL_FINE_PROGRESS_EPS_M = 0.01
TERMINAL_FINE_STOP_SPEED_MPS = 0.05

#: A duplicated snapshot frame means the world stopped producing new Ego
#: feedback. Three consecutive repeats is already more than the synchronous
#: mode's normal zero-repeat; the controller stops instead of driving blind.
TERMINAL_FINE_STALE_FRAMES = 3


class TerminalFineCode:
    REACHED = "TERMINAL_FINE_REACHED"
    NOT_REACHED = "TERMINAL_FINE_NOT_REACHED"
    OVERSHOOT = "TERMINAL_FINE_OVERSHOOT"
    STALLED = "TERMINAL_FINE_STALLED"
    NOT_CONVERGING = "TERMINAL_FINE_NOT_CONVERGING"
    TIMEOUT = "TERMINAL_FINE_TIMEOUT"
    FEEDBACK_STALE = "TERMINAL_FINE_FEEDBACK_STALE"
    ENVIRONMENT_UNKNOWN = "TERMINAL_FINE_ENVIRONMENT_UNKNOWN"
    OBSTACLE = "TERMINAL_FINE_OBSTACLE"
    COLLISION = "TERMINAL_FINE_COLLISION"
    START_INFEASIBLE = "TERMINAL_FINE_START_INFEASIBLE"
    GEOMETRY_INFEASIBLE = "TERMINAL_FINE_GEOMETRY_INFEASIBLE"
    KERNEL_REJECTED = "TERMINAL_FINE_KERNEL_REJECTED"
    KERNEL_FAILED = "TERMINAL_FINE_KERNEL_FAILED"

    ALL = frozenset(
        {
            REACHED,
            NOT_REACHED,
            OVERSHOOT,
            STALLED,
            NOT_CONVERGING,
            TIMEOUT,
            FEEDBACK_STALE,
            ENVIRONMENT_UNKNOWN,
            OBSTACLE,
            COLLISION,
            START_INFEASIBLE,
            GEOMETRY_INFEASIBLE,
            KERNEL_REJECTED,
            KERNEL_FAILED,
        }
    )


class TerminalFineError(ApproachTerminalError):
    """The evaluated connector cannot start a bounded fine terminal stage."""

    def __init__(self, code: str, reason: str) -> None:
        if code not in TerminalFineCode.ALL:
            raise ValueError(f"unknown terminal fine code {code!r}")
        super().__init__(TerminalFailureCode.ROUTE_PLANNING_FAILED, reason)
        self.terminal_code = code


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise TerminalFineError(
            TerminalFineCode.START_INFEASIBLE, f"{name} must be a number"
        )
    number = float(value)
    if not math.isfinite(number):
        raise TerminalFineError(
            TerminalFineCode.START_INFEASIBLE, f"{name} must be finite"
        )
    return number


def _signed_lateral(
    x: float, y: float, px: float, py: float, tangent_x: float, tangent_y: float
) -> float:
    """Signed offset from the path (positive left of the travel direction)."""

    return (x - px) * (-tangent_y) + (y - py) * tangent_x


def _path_point_and_tangent(
    points: Sequence[Sequence[float]],
    cumulative: Sequence[float],
    s: float,
    *,
    step_m: float = 0.25,
) -> tuple[float, float, float]:
    total = float(cumulative[-1])
    p0 = point_at_s(points, cumulative, s)
    p1 = point_at_s(points, cumulative, min(total, s + step_m))
    if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) <= 1e-9:
        p0, p1 = points[-2], points[-1]
    length = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    if length <= 1e-9:
        raise TerminalFineError(
            TerminalFineCode.GEOMETRY_INFEASIBLE,
            "terminal path has no usable tangent",
        )
    return p0[0], p0[1], math.atan2(p1[1] - p0[1], p1[0] - p0[0])


def _tangent_at(
    points: Sequence[Sequence[float]],
    cumulative: Sequence[float],
    s: float,
) -> float:
    return _path_point_and_tangent(
        points, cumulative, s, step_m=TERMINAL_FINE_CURVATURE_DELTA_M
    )[2]


@dataclass(frozen=True)
class TerminalFinePlan:
    """The audited terminal connector and its closed-loop contract."""

    path: ApproachTerminalPlan
    target: ApproachExecutionTarget
    start_pose: tuple[float, float, float]
    route_length_m: float
    position_tolerance_m: float
    heading_tolerance_deg: float
    speed_cap_mps: float
    source: str = "production_approach_terminal_connector"
    audit: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not isinstance(self.path, ApproachTerminalPlan):
            raise TypeError("path must be an ApproachTerminalPlan")
        if not isinstance(self.target, ApproachExecutionTarget):
            raise TypeError("target must be an ApproachExecutionTarget")
        if len(self.start_pose) != 3:
            raise ValueError("start_pose must contain x, y and yaw_rad")
        if self.route_length_m <= 0.0:
            raise ValueError("terminal route length must be positive")
        if not (0.0 < self.position_tolerance_m <= 1.0):
            raise ValueError("position tolerance must be in (0, 1] m")
        if not (0.0 < self.heading_tolerance_deg <= 30.0):
            raise ValueError("heading tolerance must be in (0, 30] deg")
        if not (0.0 < self.speed_cap_mps <= 1.0):
            raise ValueError("speed cap must be in (0, 1] m/s")

    @property
    def route_points(self) -> tuple[tuple[float, float], ...]:
        return tuple(
            (float(point[0]), float(point[1])) for point in self.path.route_points
        )

    @property
    def cumulative(self) -> tuple[float, ...]:
        return tuple(cumulative_lengths(self.route_points))

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.terminal_fine_approach.v1",
            "source": self.source,
            "target_pose": self.target.to_metadata(),
            "start_pose": {
                "x": round(self.start_pose[0], 6),
                "y": round(self.start_pose[1], 6),
                "yaw_rad": round(self.start_pose[2], 9),
                "yaw_deg": round(
                    math.degrees(wrap_angle(self.start_pose[2])), 4
                ),
            },
            "route_point_count": len(self.route_points),
            "route_length_m": round(self.route_length_m, 4),
            "lead_in_m": round(self.path.lead_in_m, 4),
            "join_lateral_m": round(self.path.join_lateral_m, 4),
            "start_connector_used": self.path.start_connector_used,
            "start_connector_deviation_m": (
                None
                if self.path.start_connector_deviation_m is None
                else round(self.path.start_connector_deviation_m, 4)
            ),
            "position_tolerance_m": self.position_tolerance_m,
            "heading_tolerance_deg": self.heading_tolerance_deg,
            "speed_cap_mps": self.speed_cap_mps,
            "path_feasibility": self.audit,
        }


def plan_terminal_fine_approach(
    *,
    route_points: Sequence[Sequence[float]],
    target: ApproachExecutionTarget,
    start_pose: Sequence[float],
    footprint: Optional[Footprint] = None,
    obstacle_points: Sequence[Sequence[float]] = (),
    required_clearance_m: float = TERMINAL_FINE_REQUIRED_CLEARANCE_M,
    lead_in_m: float = TERMINAL_FINE_LEAD_IN_M,
    max_lead_in_m: float = TERMINAL_FINE_MAX_LEAD_IN_M,
    max_start_offset_m: float = TERMINAL_FINE_MAX_START_OFFSET_M,
    position_tolerance_m: float = TERMINAL_FINE_POSITION_TOLERANCE_M,
    heading_tolerance_deg: float = TERMINAL_FINE_HEADING_TOLERANCE_DEG,
    speed_cap_mps: float = TERMINAL_FINE_SPEED_CAP_MPS,
    max_range_m: float = TERMINAL_FINE_MAX_RANGE_M,
    min_range_m: float = TERMINAL_FINE_MIN_RANGE_M,
) -> TerminalFinePlan:
    """Plan and audit the bounded terminal connector to the original endpoint.

    The production ``plan_approach_terminal`` builds a curvature-bounded start
    connector from the measured pose to a short final straight whose tangent
    is exactly the endpoint heading, and audits it with ``evaluate_path``
    (kinematics + footprint clearance). This wrapper only adds the terminal
    stage's own range bounds and records the contract.
    """

    if not isinstance(target, ApproachExecutionTarget):
        raise TypeError("target must be an ApproachExecutionTarget")
    if len(start_pose) != 3:
        raise TerminalFineError(
            TerminalFineCode.START_INFEASIBLE,
            "start_pose must contain x, y and yaw_rad",
        )
    start = (
        _finite(start_pose[0], "start_pose.x"),
        _finite(start_pose[1], "start_pose.y"),
        _finite(start_pose[2], "start_pose.yaw_rad"),
    )
    max_range_m = _finite(max_range_m, "max_range_m")
    min_range_m = _finite(min_range_m, "min_range_m")
    if min_range_m <= 0.0 or max_range_m <= min_range_m:
        raise TerminalFineError(
            TerminalFineCode.START_INFEASIBLE, "terminal range bounds are invalid"
        )
    points = tuple(
        (float(point[0]), float(point[1])) for point in route_points
    )
    if len(points) < 2:
        raise TerminalFineError(
            TerminalFineCode.GEOMETRY_INFEASIBLE,
            "evaluated connector needs at least two points",
        )
    try:
        path = plan_approach_terminal(
            points,
            approach_node_xy=(target.x, target.y),
            target=target,
            lead_in_m=float(lead_in_m),
            position_tolerance_m=float(position_tolerance_m),
            heading_tolerance_deg=float(heading_tolerance_deg),
            speed_cap_mps=float(speed_cap_mps),
            max_join_lateral_m=TERMINAL_FINE_HANDOFF_MAX_CROSS_TRACK_M,
            approach_area_radius_m=1.5,
            start_pose=start,
            footprint=footprint,
            obstacle_points=obstacle_points,
            required_clearance_m=float(required_clearance_m),
            start_position_tolerance_m=0.05,
            start_heading_tolerance_deg=float(heading_tolerance_deg),
            max_start_offset_m=float(max_start_offset_m),
            max_connector_deviation_m=1.0,
            connector_min_radius_m=3.3,
            connector_fallback_radius_m=3.0,
            max_lead_in_m=float(max_lead_in_m),
            lead_in_step_m=0.25,
        )
    except ApproachTerminalError as error:
        raise TerminalFineError(
            TerminalFineCode.START_INFEASIBLE, str(error)
        ) from None
    route_length = float(cumulative_lengths(path.route_points)[-1])
    if route_length > max_range_m + 1e-9:
        raise TerminalFineError(
            TerminalFineCode.START_INFEASIBLE,
            f"terminal connector is {route_length:.3f} m, more than the "
            f"bounded terminal range {max_range_m:.3f} m",
        )
    if route_length < min_range_m - 1e-9:
        raise TerminalFineError(
            TerminalFineCode.START_INFEASIBLE,
            f"terminal connector is only {route_length:.3f} m, less than the "
            f"minimum terminal range {min_range_m:.3f} m",
        )
    return TerminalFinePlan(
        path=path,
        target=target,
        start_pose=start,
        route_length_m=route_length,
        position_tolerance_m=float(position_tolerance_m),
        heading_tolerance_deg=float(heading_tolerance_deg),
        speed_cap_mps=float(speed_cap_mps),
        audit=dict(path.terminal_path_feasibility),
    )


def joint_terminal_stage_required(
    *,
    joint_connector_present: bool,
    position_tolerance_m: float = TERMINAL_FINE_POSITION_TOLERANCE_M,
) -> bool:
    """Whether a joint connector must hand the endpoint to the terminal stage.

    The single open-loop coarse connector cannot meet the production Approach
    gate. CAP-16-01-01 run-04 and CAP-16-02-01 run-03 both recorded it stopping
    about 0.18 m past ``park_entry`` while still moving at ~0.4 m/s: the coarse
    speed law targets ``PARKING_GOAL_SPEED_MPS`` (0.4 m/s) inside the last metre
    and the overshoot stop only fires after the vehicle is already past the
    endpoint by more than the tolerance. The bounded terminal stage owns the
    final metres, decelerates to a stop and removes the lateral residual.

    Any joint connector executed against the production 0.10 m gate must
    therefore use the two-stage terminal stage. A caller with a genuinely
    looser gate may still choose the single-stage path.
    """

    if type(joint_connector_present) is not bool:
        raise TypeError("joint_connector_present must be a bool")
    tolerance = float(position_tolerance_m)
    if not math.isfinite(tolerance) or tolerance <= 0.0:
        raise ValueError("position_tolerance_m must be a positive finite number")
    if not joint_connector_present:
        return False
    return tolerance <= TERMINAL_FINE_POSITION_TOLERANCE_M + 1e-9


def joint_terminal_offset_for_length(
    connector_length_m: float,
    *,
    requested_offset_m: float = 2.4,
    margin_m: float = 0.05,
) -> float:
    """Clamp the coarse stop so it stays strictly inside the connector.

    ``fixed_route_stop_from_plan`` requires ``offset < connector length``.
    A short evaluated connector (CAP-18.03-08-15 run-04: 1.83 m) would
    otherwise abort before any motion with the unchanged 2.4 m default.
    """

    length = float(connector_length_m)
    requested = float(requested_offset_m)
    margin = float(margin_m)
    for name, value in (
        ("connector_length_m", length),
        ("requested_offset_m", requested),
        ("margin_m", margin),
    ):
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"{name} must be a non-negative finite number")
    if length <= margin:
        return 0.0
    return min(requested, length - margin)


def validate_coarse_staging_handoff(
    plan: JointConnectorExecutionPlan,
    *,
    x: float,
    y: float,
    yaw_rad: float,
    speed_mps: float,
    collision_delta: int = 0,
) -> dict:
    """Check the coarse stop against the evaluated connector, not a new target.

    The coarse stage may overshoot its planned staging pose (the measured
    connector does). It may not stop past the original endpoint (a
    forward-only terminal stage cannot recover that), stop off the evaluated
    trajectory, or leave more than the bounded terminal range.
    """

    if not isinstance(plan, JointConnectorExecutionPlan):
        raise TypeError("plan must be a JointConnectorExecutionPlan")
    x = _finite(x, "x")
    y = _finite(y, "y")
    yaw_rad = _finite(yaw_rad, "yaw_rad")
    speed = _finite(speed_mps, "speed_mps")
    points = plan.path_xy
    cumulative = cumulative_lengths(points)
    total = float(cumulative[-1])
    s, px, py, cross = project_to_path(points, cumulative, x, y, 0.0)
    remaining = total - s
    tangent = _tangent_at(points, cumulative, s)
    heading_error_deg = math.degrees(wrap_angle(yaw_rad - tangent))
    target_x, target_y, target_yaw = plan.staging_pose
    errors = terminal_pose_errors(
        x,
        y,
        yaw_rad,
        ApproachExecutionTarget(
            endpoint_id="coarse_handoff_target",
            x=target_x,
            y=target_y,
            yaw_rad=target_yaw,
            source="evaluated_connector_endpoint",
        ),
    )
    reasons: list[str] = []
    if type(collision_delta) is not int or collision_delta < 0:
        raise ValueError("collision_delta must be a non-negative int")
    if collision_delta > 0:
        reasons.append(f"coarse_collision:{collision_delta}")
    if speed > TERMINAL_FINE_HANDOFF_STOPPED_SPEED_MPS + 1e-9:
        reasons.append(f"coarse_not_stopped:{speed:.3f}")
    if cross > TERMINAL_FINE_HANDOFF_MAX_CROSS_TRACK_M + 1e-9:
        reasons.append(f"coarse_off_route:{cross:.3f}")
    if abs(heading_error_deg) > TERMINAL_FINE_HANDOFF_MAX_HEADING_DEG + 1e-9:
        reasons.append(f"coarse_heading_misaligned:{heading_error_deg:.3f}")
    if errors["longitudinal_m"] > TERMINAL_FINE_POSITION_TOLERANCE_M + 1e-9:
        reasons.append(f"coarse_past_endpoint:{errors['longitudinal_m']:.3f}")
    if remaining < TERMINAL_FINE_MIN_RANGE_M - 1e-9:
        reasons.append(f"terminal_range_too_short:{remaining:.3f}")
    if remaining > TERMINAL_FINE_MAX_RANGE_M + 1e-9:
        reasons.append(f"terminal_range_too_long:{remaining:.3f}")
    return {
        "ok": not reasons,
        "reasons": reasons,
        "projected_s_m": round(s, 4),
        "remaining_to_endpoint_m": round(remaining, 4),
        "cross_track_m": round(cross, 4),
        "path_heading_error_deg": round(heading_error_deg, 4),
        "position_error_m": errors["position_error_m"],
        "longitudinal_m": errors["longitudinal_m"],
        "lateral_m": errors["lateral_m"],
        "heading_error_deg": errors["heading_error_deg"],
        "speed_mps": round(speed, 4),
    }


def terminal_fine_command(
    *,
    x: float,
    y: float,
    yaw_rad: float,
    speed_mps: float,
    points: Sequence[Sequence[float]],
    cumulative: Sequence[float],
    s: float,
    target_yaw_rad: float,
    distance_to_target_m: float,
    speed_cap_mps: float = TERMINAL_FINE_SPEED_CAP_MPS,
    position_tolerance_m: float = TERMINAL_FINE_POSITION_TOLERANCE_M,
    heading_tolerance_deg: float = TERMINAL_FINE_HEADING_TOLERANCE_DEG,
) -> tuple[ControlCommand, dict]:
    """Closed-loop low-speed command along the audited terminal connector.

    Steering follows the path tangent (curvature feedforward plus a Stanley-
    style lateral bias and heading correction). Speed is distance-proportional
    with a creep floor, and the command brakes fully inside the stop envelope
    or as soon as both pose errors are inside the production gate. Braking
    straightens the wheels so the final yaw cannot drift after the gate.
    """

    x = _finite(x, "x")
    y = _finite(y, "y")
    yaw_rad = _finite(yaw_rad, "yaw_rad")
    speed = _finite(speed_mps, "speed_mps")
    target_yaw_rad = _finite(target_yaw_rad, "target_yaw_rad")
    distance = _finite(distance_to_target_m, "distance_to_target_m")
    speed_cap = _finite(speed_cap_mps, "speed_cap_mps")
    position_tolerance = _finite(position_tolerance_m, "position_tolerance_m")
    heading_tolerance = _finite(heading_tolerance_deg, "heading_tolerance_deg")
    if speed < 0.0 or distance < 0.0:
        raise ValueError("speed and distance must be non-negative")
    if not (0.0 < speed_cap <= 1.0):
        raise ValueError("speed_cap_mps must be in (0, 1]")
    if not (0.0 < position_tolerance <= 1.0):
        raise ValueError("position_tolerance_m must be in (0, 1]")
    if not (0.0 < heading_tolerance <= 30.0):
        raise ValueError("heading_tolerance_deg must be in (0, 30]")

    total = float(cumulative[-1])
    s = clamp(float(s), 0.0, total)
    px, py, tangent = _path_point_and_tangent(
        points, cumulative, s, step_m=TERMINAL_FINE_CURVATURE_DELTA_M
    )
    lateral = _signed_lateral(x, y, px, py, math.cos(tangent), math.sin(tangent))
    lo = max(0.0, s - TERMINAL_FINE_CURVATURE_DELTA_M)
    hi = min(total, s + TERMINAL_FINE_CURVATURE_DELTA_M)
    if hi - lo > 1e-6:
        slope = wrap_angle(
            _tangent_at(points, cumulative, hi)
            - _tangent_at(points, cumulative, lo)
        ) / (hi - lo)
    else:
        slope = 0.0
    curvature_steer = math.atan(WHEELBASE * slope) / MAX_STEER_EFF
    feedforward = clamp(curvature_steer, -1.0, 1.0)
    remaining_path = max(0.0, total - s)
    fade = clamp(remaining_path / 0.30, 0.0, 1.0)
    bias = math.atan(
        TERMINAL_FINE_LATERAL_BIAS_GAIN
        * lateral
        / max(remaining_path, 0.30)
    ) * fade
    desired = tangent - bias
    heading_error = wrap_angle(desired - yaw_rad)
    steer = clamp(
        feedforward + TERMINAL_FINE_HEADING_GAIN * heading_error, -0.9, 0.9
    )

    target_heading_error = wrap_angle(target_yaw_rad - yaw_rad)
    stop_m = max(0.02, min(TERMINAL_FINE_TARGET_STOP_M, position_tolerance - 0.03))
    hold = (
        distance <= stop_m
        and abs(math.degrees(target_heading_error))
        <= heading_tolerance - 0.05
        and speed <= TERMINAL_FINE_HOLD_SPEED_MPS
    )
    crawl = (
        TERMINAL_FINE_MIN_CRAWL_MPS
        if distance < 0.25
        else max(TERMINAL_FINE_MIN_CRAWL_MPS, 0.12)
    )
    v_target = clamp(
        0.8 * max(0.0, distance - TERMINAL_FINE_SLOWDOWN_MARGIN_M),
        crawl,
        speed_cap,
    )
    stopping_distance = (
        speed * speed / (2.0 * TERMINAL_FINE_BRAKE_DECEL_MPS2)
        + speed * 0.05
        + TERMINAL_FINE_BRAKE_MARGIN_M
    )
    full_brake = distance <= stop_m or distance <= stopping_distance or hold
    if full_brake:
        throttle, brake = 0.0, 1.0
        steer = 0.0
    else:
        error = v_target - speed
        if error > 0.0:
            throttle = clamp(0.12 + 0.35 * error, 0.0, 0.55)
            brake = 0.0
        else:
            throttle = 0.0
            brake = clamp(-0.6 * error, 0.0, 0.8)
        if speed < 0.05 and throttle > 0.0:
            # The stopped charger needs a launch assist, exactly like the
            # validated low-speed parking law.
            throttle = max(throttle, 0.40)
    info = {
        "s_m": round(s, 4),
        "path_length_m": round(total, 4),
        "path_point": {"x": round(px, 4), "y": round(py, 4)},
        "signed_lateral_m": round(lateral, 4),
        "path_tangent_deg": round(math.degrees(wrap_angle(tangent)), 4),
        "path_slope_rad_per_m": round(slope, 6),
        "desired_heading_deg": round(math.degrees(wrap_angle(desired)), 4),
        "path_heading_error_deg": round(math.degrees(heading_error), 4),
        "target_heading_error_deg": round(
            math.degrees(target_heading_error), 4
        ),
        "curvature_steer": round(curvature_steer, 4),
        "v_target_mps": round(v_target, 4),
        "stopping_distance_m": round(stopping_distance, 4),
        "goal_hold": bool(hold),
        "full_brake": bool(full_brake),
    }
    return ControlCommand(throttle=throttle, brake=brake, steer=steer), info


class FeedbackFreshness:
    """Detect a repeated or non-finite Ego feedback snapshot."""

    def __init__(self, max_stale_frames: int = TERMINAL_FINE_STALE_FRAMES) -> None:
        if type(max_stale_frames) is not int or max_stale_frames < 1:
            raise ValueError("max_stale_frames must be a positive int")
        self.max_stale_frames = max_stale_frames
        self.last_frame: Optional[int] = None
        self.last_t: Optional[float] = None
        self.stale = 0

    def check(self, *, t: object, snapshot_frame: object) -> Optional[str]:
        if type(t) is not int and type(t) is not float:
            return TerminalFineCode.FEEDBACK_STALE
        if not math.isfinite(float(t)):
            return TerminalFineCode.FEEDBACK_STALE
        if type(snapshot_frame) is not int:
            return TerminalFineCode.FEEDBACK_STALE
        if self.last_frame is None:
            self.last_frame = int(snapshot_frame)
            self.last_t = float(t)
            return None
        if snapshot_frame <= self.last_frame:
            self.stale += 1
            if self.stale >= self.max_stale_frames:
                return TerminalFineCode.FEEDBACK_STALE
            return None
        self.stale = 0
        self.last_frame = int(snapshot_frame)
        self.last_t = float(t)
        return None


class TerminalFineMonitor:
    """Bounded convergence state machine for the terminal stage."""

    def __init__(
        self,
        *,
        position_tolerance_m: float = TERMINAL_FINE_POSITION_TOLERANCE_M,
        heading_tolerance_deg: float = TERMINAL_FINE_HEADING_TOLERANCE_DEG,
        start_t: float,
        max_steps: int = TERMINAL_FINE_MAX_STEPS,
        max_sim_seconds: float = TERMINAL_FINE_MAX_SIM_SECONDS,
        stall_seconds: float = TERMINAL_FINE_STALL_SECONDS,
        stall_speed_mps: float = TERMINAL_FINE_STALL_SPEED_MPS,
        no_progress_seconds: float = TERMINAL_FINE_NO_PROGRESS_SECONDS,
        progress_epsilon_m: float = TERMINAL_FINE_PROGRESS_EPS_M,
        stop_speed_mps: float = TERMINAL_FINE_STOP_SPEED_MPS,
    ) -> None:
        for name, value in (
            ("position_tolerance_m", position_tolerance_m),
            ("heading_tolerance_deg", heading_tolerance_deg),
            ("start_t", start_t),
            ("max_sim_seconds", max_sim_seconds),
            ("stall_seconds", stall_seconds),
            ("stall_speed_mps", stall_speed_mps),
            ("no_progress_seconds", no_progress_seconds),
            ("progress_epsilon_m", progress_epsilon_m),
            ("stop_speed_mps", stop_speed_mps),
        ):
            if type(value) is not int and type(value) is not float:
                raise ValueError(f"{name} must be a number")
            if not math.isfinite(float(value)):
                raise ValueError(f"{name} must be finite")
        if type(max_steps) is not int or max_steps < 1:
            raise ValueError("max_steps must be a positive int")
        if position_tolerance_m <= 0.0 or heading_tolerance_deg <= 0.0:
            raise ValueError("tolerances must be positive")
        if max_sim_seconds <= 0.0 or stall_seconds <= 0.0:
            raise ValueError("time limits must be positive")
        self.position_tolerance_m = float(position_tolerance_m)
        self.heading_tolerance_deg = float(heading_tolerance_deg)
        self.start_t = float(start_t)
        self.max_steps = max_steps
        self.max_sim_seconds = float(max_sim_seconds)
        self.stall_seconds = float(stall_seconds)
        self.stall_speed_mps = float(stall_speed_mps)
        self.no_progress_seconds = float(no_progress_seconds)
        self.progress_epsilon_m = float(progress_epsilon_m)
        self.stop_speed_mps = float(stop_speed_mps)
        self.best_distance_m = math.inf
        self.best_t = float(start_t)
        self.last_moving_t = float(start_t)
        self.stop_reason: Optional[str] = None
        self.stop_code: Optional[str] = None
        self.stop_t: Optional[float] = None

    def update(
        self,
        *,
        t: float,
        step: int,
        errors: dict,
        speed_mps: float,
    ) -> tuple[Optional[str], dict]:
        """Return ``(terminal_code_or_None, metadata)`` for one measured step."""

        if self.stop_code is not None:
            return self.stop_code, self.to_metadata(errors=errors)
        for name, value in (
            ("t", t),
            ("errors.position_error_m", errors.get("position_error_m")),
            ("errors.heading_error_deg", errors.get("heading_error_deg")),
            ("errors.longitudinal_m", errors.get("longitudinal_m")),
        ):
            if type(value) is not int and type(value) is not float:
                raise ValueError(f"{name} must be a number")
            if not math.isfinite(float(value)):
                raise ValueError(f"{name} must be finite")
        if type(step) is not int or step < 0:
            raise ValueError("step must be a non-negative int")
        if type(speed_mps) is not int and type(speed_mps) is not float:
            raise ValueError("speed_mps must be a number")
        if not math.isfinite(float(speed_mps)) or speed_mps < 0.0:
            raise ValueError("speed_mps must be finite and non-negative")

        distance = float(errors["position_error_m"])
        heading = abs(float(errors["heading_error_deg"]))
        longitudinal = float(errors["longitudinal_m"])
        speed = float(speed_mps)
        code: Optional[str] = None
        if distance < self.best_distance_m - self.progress_epsilon_m:
            self.best_distance_m = distance
            self.best_t = float(t)
        if speed >= self.stall_speed_mps:
            self.last_moving_t = float(t)

        if step >= self.max_steps or t - self.start_t > self.max_sim_seconds:
            code = TerminalFineCode.TIMEOUT
        elif (
            distance <= self.position_tolerance_m + 1e-9
            and heading <= self.heading_tolerance_deg + 1e-9
            and speed <= self.stop_speed_mps + 1e-9
        ):
            code = TerminalFineCode.REACHED
        elif longitudinal > self.position_tolerance_m + 1e-9:
            code = TerminalFineCode.OVERSHOOT
        elif (
            distance <= self.position_tolerance_m + 1e-9
            and heading > self.heading_tolerance_deg + 1e-9
            and speed <= self.stop_speed_mps + 1e-9
        ):
            # The position is inside the gate but the heading is not, and the
            # car is stopped. A forward-only terminal stage cannot rotate in
            # place; continuing would leave the position gate.
            code = TerminalFineCode.NOT_REACHED
        elif t - self.best_t > self.no_progress_seconds:
            code = TerminalFineCode.NOT_CONVERGING
        elif (
            speed < self.stall_speed_mps
            and distance > max(0.25, 2.0 * self.position_tolerance_m)
            and t - self.last_moving_t > self.stall_seconds
        ):
            code = TerminalFineCode.STALLED
        if code is not None:
            self.stop_code = code
            self.stop_reason = _segment_stop_reason(code)
            self.stop_t = float(t)
        return code, self.to_metadata(errors=errors)

    def to_metadata(self, *, errors: Optional[dict] = None) -> dict:
        return {
            "stop_code": self.stop_code,
            "stop_reason": self.stop_reason,
            "stop_t": self.stop_t,
            "elapsed_s": (
                None if self.stop_t is None else round(self.stop_t - self.start_t, 3)
            ),
            "best_distance_m": (
                None
                if not math.isfinite(self.best_distance_m)
                else round(self.best_distance_m, 4)
            ),
            "position_tolerance_m": self.position_tolerance_m,
            "heading_tolerance_deg": self.heading_tolerance_deg,
            "errors": {} if errors is None else dict(errors),
        }


def _segment_stop_reason(code: str) -> str:
    return {
        TerminalFineCode.REACHED: "success",
        TerminalFineCode.OVERSHOOT: "terminal_overshoot",
        TerminalFineCode.NOT_REACHED: "terminal_heading_not_reached",
        TerminalFineCode.STALLED: "terminal_stalled",
        TerminalFineCode.NOT_CONVERGING: "terminal_not_converging",
        TerminalFineCode.TIMEOUT: "terminal_timeout",
        TerminalFineCode.FEEDBACK_STALE: "terminal_feedback_stale",
        TerminalFineCode.ENVIRONMENT_UNKNOWN: "terminal_environment_unknown",
        TerminalFineCode.OBSTACLE: "obstacle",
        TerminalFineCode.COLLISION: "collision",
    }.get(code, code)


def terminal_fine_verdict(
    errors: dict,
    *,
    position_tolerance_m: float,
    heading_tolerance_deg: float,
    speed_mps: float,
    stopped: bool,
    stop_speed_mps: float = TERMINAL_FINE_STOP_SPEED_MPS,
) -> dict:
    """Re-validate the final real pose after the terminal segment stopped.

    This mirrors the existing Approach completion check; it never widens it.
    """

    reasons: list[str] = []
    if float(errors["position_error_m"]) > position_tolerance_m + 1e-9:
        reasons.append("position_outside_tolerance")
    if abs(float(errors["heading_error_deg"])) > heading_tolerance_deg + 1e-9:
        reasons.append("heading_outside_tolerance")
    if float(speed_mps) > stop_speed_mps + 1e-9:
        reasons.append("speed_not_stopped")
    if not stopped:
        reasons.append("not_confirmed_stopped")
    return {
        "ok": not reasons,
        "reasons": reasons,
        "position_error_m": errors["position_error_m"],
        "heading_error_deg": errors["heading_error_deg"],
        "speed_mps": round(float(speed_mps), 4),
        "stopped": bool(stopped),
        "position_tolerance_m": position_tolerance_m,
        "heading_tolerance_deg": heading_tolerance_deg,
    }


def classify_terminal_safety(
    *,
    blocked: bool,
    obstacle_hit: bool,
    ground_bad: bool,
    ground_unknown: bool,
    collision_delta: int,
) -> Optional[str]:
    """Map the existing safety verdict onto the terminal failure vocabulary."""

    if type(collision_delta) is not int or collision_delta < 0:
        raise ValueError("collision_delta must be a non-negative int")
    if collision_delta > 0:
        return TerminalFineCode.COLLISION
    if not blocked:
        return None
    if ground_unknown:
        return TerminalFineCode.ENVIRONMENT_UNKNOWN
    if obstacle_hit:
        return TerminalFineCode.OBSTACLE
    return TerminalFineCode.ENVIRONMENT_UNKNOWN


def terminal_kernel_failure_code(stop_reason: Optional[str]) -> Optional[str]:
    """Terminal failure code for a Kernel transport/validation stop."""

    if stop_reason == "kernel_validation_failed":
        return TerminalFineCode.KERNEL_REJECTED
    if stop_reason == "kernel_transport_failed":
        return TerminalFineCode.KERNEL_FAILED
    return None