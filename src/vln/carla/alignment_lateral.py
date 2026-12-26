"""Scene-derived Alignment lateral correction planner (CAP-18.03-08-06-02).

The production Alignment planner only generates heading/longitudinal phases:
its `_integrate_forward/reverse` commands steer from heading error and the
phase paths are effectively straight along the reference heading.  When the
vehicle is already close to the staging line but laterally offset (run-15:
lateral -0.3176 m, heading 1.36 deg, longitudinal -0.04 m), no bounded
heading-only phase can change the lateral error; `plan_alignment_round`
explicitly refuses "only the lateral error".

This module generates a bounded **lateral correction maneuver** from the real
current pose to the measured staging reference pose. It reuses the existing
production maneuver primitives and the existing reposition path planner /
controller (forward straight, reverse straight, forward S-curve, cusps), with
the unchanged footprint/clearance/steering/command/budget gates.  It does not
add a second controller or a second execution service.

The planner is pure: it never moves a vehicle, talks to the Kernel or accepts
an unmeasured pose.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.entry_maneuvers import ENTRY_TRACKING_HEADING_ALLOWANCE_DEG
from vln.carla.parking_geometry import footprint_polygon_clearance
from vln.carla.reposition_maneuvers import (
    build_reposition_phases,
    plan_reposition,
    sample_maneuver,
)
from vln.parking.alignment import (
    AlignmentMeasurement,
    AlignmentTarget,
    measure_alignment,
)

__all__ = [
    "LATERAL_CORRECTION_FEASIBLE",
    "LATERAL_CORRECTION_INFEASIBLE",
    "LATERAL_CORRECTION_NOT_REQUIRED",
    "LateralCorrectionPlan",
    "plan_lateral_correction",
]

LATERAL_CORRECTION_FEASIBLE = "FEASIBLE"
LATERAL_CORRECTION_INFEASIBLE = "INFEASIBLE"
LATERAL_CORRECTION_NOT_REQUIRED = "NOT_REQUIRED"

_EPS = 1e-9
_DEFAULT_RADIUS_FACTORS = (1.5, 1.75, 2.0, 2.5)


@dataclass(frozen=True)
class LateralCorrectionPlan:
    status: str
    reason: Optional[str]
    reposition_plan: Any
    phases: tuple[Any, ...]
    goal_pose: tuple[float, float, float]
    predicted_errors: Optional[Mapping[str, Any]]
    searched: int
    #: Planned boundary clearance recomputed with the production tracking
    #: heading allowance (+/-16 deg). The geometric audit alone understates
    #: executed clearance when the tracker lags at low speed.
    tracking_boundary_clearance_m: Optional[float] = None

    @property
    def ok(self) -> bool:
        return self.status == LATERAL_CORRECTION_FEASIBLE

    @property
    def required(self) -> bool:
        return self.status != LATERAL_CORRECTION_NOT_REQUIRED

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.alignment_lateral_correction.v1",
            "status": self.status,
            "ok": self.ok,
            "reason": self.reason,
            "goal_pose": {
                "x": round(self.goal_pose[0], 4),
                "y": round(self.goal_pose[1], 4),
                "yaw_deg": round(math.degrees(self.goal_pose[2]), 4),
            },
            "predicted_errors": (
                None if self.predicted_errors is None else dict(self.predicted_errors)
            ),
            "searched": self.searched,
            "tracking_boundary_clearance_m": (
                None
                if self.tracking_boundary_clearance_m is None
                else round(float(self.tracking_boundary_clearance_m), 4)
            ),
            "reposition_plan": (
                None
                if self.reposition_plan is None
                else self.reposition_plan.to_metadata()
            ),
            "phases": [phase.to_metadata() for phase in self.phases],
        }


def _within_tolerances(
    target: AlignmentTarget, measurement: AlignmentMeasurement
) -> bool:
    tol = target.tolerances
    return (
        abs(measurement.lateral_error_m) <= tol.lateral_m + _EPS
        and abs(measurement.heading_error_deg) <= tol.heading_deg + _EPS
        and abs(measurement.longitudinal_error_m) <= tol.longitudinal_m + _EPS
    )


def _wrap_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _tracking_boundary_clearance(
    maneuver: Any,
    footprint: Any,
    bay_polygon: Sequence[Sequence[float]],
) -> Optional[float]:
    """Conservative painted-boundary clearance under the tracking envelope.

    The geometric audit uses the path tangent. A low-speed tracker lags the
    commanded heading (run-02 of CAP-18.03-08-15 measured the reverse leg
    entering the bay boundary by 0.1 m with a planned 0.135 m). Re-evaluate the
    unchanged footprint against the unchanged bay polygon with the production
    heading allowance in both directions and return the worst value.
    """

    allowance = math.radians(ENTRY_TRACKING_HEADING_ALLOWANCE_DEG)
    minimum: Optional[float] = None
    for primitive in getattr(maneuver, "primitives", ()) or ():
        samples = max(2, int(math.ceil(float(primitive.length_m) / 0.10)) + 1)
        delta = _wrap_angle(primitive.end.yaw_rad - primitive.start.yaw_rad)
        for index in range(samples):
            fraction = index / (samples - 1)
            x = primitive.start.x + (
                primitive.end.x - primitive.start.x
            ) * fraction
            y = primitive.start.y + (
                primitive.end.y - primitive.start.y
            ) * fraction
            yaw = primitive.start.yaw_rad + delta * fraction
            for offset in (0.0, allowance, -allowance):
                measured = footprint_polygon_clearance(
                    x, y, yaw + offset, footprint, bay_polygon
                )
                value = measured.get("min_clearance_m")
                if value is None:
                    return None
                value = float(value)
                if minimum is None or value < minimum:
                    minimum = value
    return minimum


def plan_lateral_correction(
    *,
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    budget_remaining_m: float,
    footprint: Any = None,
    obstacle_points: Sequence[Sequence[float]] = (),
    bay_polygon: Optional[Sequence[Sequence[float]]] = None,
    telemetry: Optional[Mapping[str, Any]] = None,
    radius_factors: Sequence[float] = _DEFAULT_RADIUS_FACTORS,
) -> LateralCorrectionPlan:
    """Plan a bounded maneuver from the real pose to the staging reference."""

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if not isinstance(measurement, AlignmentMeasurement):
        raise TypeError("measurement must be an AlignmentMeasurement")
    if type(budget_remaining_m) not in (int, float) or not math.isfinite(
        float(budget_remaining_m)
    ):
        raise ValueError("budget_remaining_m must be a finite number")
    remaining = float(budget_remaining_m)
    if remaining <= 0.15:
        return LateralCorrectionPlan(
            status=LATERAL_CORRECTION_INFEASIBLE,
            reason="alignment_budget_exhausted",
            reposition_plan=None,
            phases=(),
            goal_pose=(
                float(target.reference_xy[0]),
                float(target.reference_xy[1]),
                float(target.reference_heading_rad),
            ),
            predicted_errors=None,
            searched=0,
        )
    if _within_tolerances(target, measurement):
        return LateralCorrectionPlan(
            status=LATERAL_CORRECTION_NOT_REQUIRED,
            reason="all_alignment_errors_within_tolerance",
            reposition_plan=None,
            phases=(),
            goal_pose=(
                float(target.reference_xy[0]),
                float(target.reference_xy[1]),
                float(target.reference_heading_rad),
            ),
            predicted_errors=measurement.to_metadata(),
            searched=0,
        )

    footprint = footprint or target.footprint
    obstacles = (
        tuple((float(point[0]), float(point[1])) for point in obstacle_points)
        if obstacle_points
        else tuple(target.obstacle_points)
    )
    polygon = (
        tuple((float(point[0]), float(point[1])) for point in bay_polygon)
        if bay_polygon is not None
        else tuple(target.bay_polygon)
    )
    telemetry_data = dict(telemetry or {})
    start = (
        float(measurement.x),
        float(measurement.y),
        float(measurement.yaw_rad),
    )
    left = target.left
    lateral_sign = 1.0 if measurement.lateral_error_m >= 0.0 else -1.0
    # The exact staging line is the primary objective. A within-tolerance
    # residual is a fallback when it buys the steering headroom the exact
    # maneuver cannot: run-23 showed the exact-radius S sits at the low-speed
    # steering-response limit and under-rotates.
    residual = min(
        float(target.tolerances.lateral_m) * (2.0 / 3.0),
        max(0.0, abs(measurement.lateral_error_m) - 0.01),
    )
    target_laterals = [0.0]
    if residual > 0.01:
        target_laterals.append(lateral_sign * residual)

    def _goal_for(lateral_target_m: float):
        return (
            float(target.reference_xy[0]) + left[0] * lateral_target_m,
            float(target.reference_xy[1]) + left[1] * lateral_target_m,
            float(target.reference_heading_rad),
        )

    def _best_for_goal(goal_pose):
        searches = 0
        plan = _attempt(goal_pose, radius_factors, prefer_forward_s=True)
        searches += 1
        if not plan.ok:
            plan = _attempt(goal_pose, radius_factors, prefer_forward_s=False)
            searches += 1
        if not plan.ok:
            plan = _attempt(
                goal_pose,
                (1.187, 1.5, 1.75, 2.0, 2.5),
                prefer_forward_s=True,
            )
            searches += 1
        return plan, searches

    def _attempt(
        goal_pose,
        factors: Sequence[float],
        *,
        prefer_forward_s: bool,
    ):
        return plan_reposition(
            start_pose=start,
            goal_pose=goal_pose,
            footprint=footprint,
            obstacle_points=obstacles,
            bay_polygon=polygon,
            entry_route_length_m=0.0,
            total_budget_m=remaining,
            alignment_budget_m=0.01,
            required_clearance_m=target.tolerances.obstacle_clearance_m,
            boundary_clearance_m=target.tolerances.boundary_clearance_m,
            radius_factors=factors,
            telemetry=telemetry_data,
            prefer_topologies=(
                ("FORWARD_S_CURVE",) if prefer_forward_s else ()
            ),
        )

    best_searches = 0
    last_plan = None
    # Candidates are ranked by executability, not by path length. run-23
    # measured that the shortest S-curve (R=5.25, 29.7 deg) sits at the
    # low-speed steering-response limit, so its arcs under-rotate; a slightly
    # longer but shallower arc (larger radius) tracks. Lateral is still an
    # explicit objective: the exact staging line is tried first, and the
    # within-tolerance residual target is only a fallback. Between the two,
    # the candidate leaving more steering headroom wins.
    ranked: list[tuple[tuple, Any, tuple[float, float, float], Any, float]] = []
    for lateral_target in target_laterals:
        goal_pose = _goal_for(lateral_target)
        plan, searches = _best_for_goal(goal_pose)
        best_searches += searches
        last_plan = plan
        if not plan.ok:
            continue
        for candidate in plan.candidates:
            if not candidate.feasible:
                continue
            if candidate.maneuver.path_length_m > remaining + 1e-6:
                continue
            # The geometric audit uses the path tangent. Reject a maneuver that
            # would cross the painted boundary once the production heading
            # allowance is applied; a tighter ranking must never turn a
            # preview-safe S-curve into an observed boundary safety stop.
            tracking_clearance = _tracking_boundary_clearance(
                candidate.maneuver, footprint, polygon
            )
            if (
                tracking_clearance is None
                or tracking_clearance
                < float(target.tolerances.boundary_clearance_m) - _EPS
            ):
                continue
            key = (
                0 if candidate.maneuver.topology == "FORWARD_S_CURVE" else 1,
                (
                    float(candidate.required_steer_deg)
                    if candidate.required_steer_deg is not None
                    else 1e9
                ),
                abs(lateral_target),
                float(candidate.maneuver.path_length_m),
            )
            ranked.append(
                (key, plan, goal_pose, candidate, tracking_clearance)
            )
    if not ranked:
        goal_pose = _goal_for(0.0)
        reason = "no_lateral_correction_maneuver"
        if last_plan is not None:
            reason = (
                "; ".join(last_plan.reasons[:8])
                or "no_lateral_correction_maneuver"
            )
        return LateralCorrectionPlan(
            status=LATERAL_CORRECTION_INFEASIBLE,
            reason=reason,
            reposition_plan=last_plan,
            phases=(),
            goal_pose=goal_pose,
            predicted_errors=None,
            searched=best_searches,
        )
    _key, plan, goal, selected, tracking_clearance = min(
        ranked, key=lambda item: item[0]
    )
    plan = replace(plan, selected=selected)
    phases = build_reposition_phases(selected.maneuver)
    if not phases:
        return LateralCorrectionPlan(
            status=LATERAL_CORRECTION_INFEASIBLE,
            reason="lateral_correction_has_no_executable_phase",
            reposition_plan=plan,
            phases=(),
            goal_pose=goal,
            predicted_errors=None,
            searched=best_searches,
        )
    maneuver_samples = sample_maneuver(selected.maneuver)
    if len(maneuver_samples) < 2:
        return LateralCorrectionPlan(
            status=LATERAL_CORRECTION_INFEASIBLE,
            reason="lateral_correction_maneuver_not_sampled",
            reposition_plan=plan,
            phases=(),
            goal_pose=goal,
            predicted_errors=None,
            searched=best_searches,
        )
    terminal_sample = maneuver_samples[-1]
    terminal_x = float(terminal_sample[1])
    terminal_y = float(terminal_sample[2])
    terminal_yaw = float(terminal_sample[3])
    predicted = measure_alignment(
        target,
        x=terminal_x,
        y=terminal_y,
        yaw_rad=terminal_yaw,
        speed_mps=0.0,
        stopped=True,
    )
    structural_error = {
        "x": round(terminal_x, 6),
        "y": round(terminal_y, 6),
        "yaw_deg": round(math.degrees(terminal_yaw), 6),
        "lateral_error_m": predicted.lateral_error_m,
        "heading_error_deg": predicted.heading_error_deg,
        "longitudinal_error_m": predicted.longitudinal_error_m,
    }
    return LateralCorrectionPlan(
        status=LATERAL_CORRECTION_FEASIBLE,
        reason=None,
        reposition_plan=plan,
        phases=phases,
        goal_pose=goal,
        predicted_errors={
            "source": "selected_maneuver_sampled_endpoint",
            "lateral_error_m": predicted.lateral_error_m,
            "heading_error_deg": predicted.heading_error_deg,
            "longitudinal_error_m": predicted.longitudinal_error_m,
            "structural_maneuver_endpoint_error": structural_error,
            "expected_tracking_error": None,
            "expected_execution_error": None,
            "expected_tracking_error_status": "no_grounded_estimate",
        },
        searched=best_searches,
        tracking_boundary_clearance_m=tracking_clearance,
    )