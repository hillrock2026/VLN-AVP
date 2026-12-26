"""Bounded local route planning for the Alignment stage.

The general graph arbiter answers "which waypoint edge may be driven". At the
CAP-07B-01 approach pose the only graph continuation is the validated parking
arc into the bay, and Alignment is explicitly forbidden to drive that arc.
This module therefore arbitrates the *alignment-local* corridor instead:

* only a short reverse arc (to remove heading error while gaining north
  clearance) or a short forward return to the staging line is allowed;
* every sampled pose must stay inside the declared alignment region, outside
  the painted bay polygon, and clear of the measured static obstacles;
* no path may move south of the staging line, so it can never become an entry
  path by accident.

It returns a typed result. Only ``SELECTED`` carries a plan; every other status
is a refusal. It is pure and imports no CARLA package.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Optional, Sequence

from vln.carla.parking_geometry import (
    Footprint,
    footprint_clearance,
    footprint_polygon_clearance,
)
from vln.parking.alignment import (
    AlignmentBudget,
    AlignmentMeasurement,
    AlignmentPhase,
    AlignmentTarget,
    measure_alignment,
    terminal_tolerance_violations,
)

__all__ = [
    "AlignmentRouteStatus",
    "AlignmentPlan",
    "AlignmentRouteResult",
    "plan_alignment_round",
    "plan_alignment_restage_round",
    "validate_alignment_poses",
    "terminal_pose_violations",
    "intermediate_pose_safety_violations",
    "build_intermediate_safety_contract",
    "plan_endpoint_admission_violations",
    "ALIGNMENT_STEP_M",
    "ALIGNMENT_ENDPOINT_SEARCH_STEP_M",
]

ALIGNMENT_STEP_M = 0.05
#: Reverse endpoint search resolution. The feasible terminal interval can be
#: narrower than the 0.05 m path sampling step, so the integrator searches at
#: a finer resolution before materialising the bounded execution path.
ALIGNMENT_ENDPOINT_SEARCH_STEP_M = 0.0005
WHEELBASE_M = 3.0
#: The phase controller stops at ``travelled >= max_distance`` and then brakes;
#: the extra braking ticks move the vehicle a few millimetres past the planned
#: distance. run-23 measured 0.0020 m, which overran the unchanged 6.00 m
#: budget. A phase may therefore never be planned into the last 2 cm of the
#: budget. This reserves budget; it never expands it.
ALIGNMENT_BUDGET_SETTLE_M = 0.02
#: Completion criteria of the production forward phase controller
#: (``alignment_control.alignment_phase_command``). The planned forward path
#: must cover the whole distance the controller may travel, including its
#: 0.04 m overshoot allowance past the staging line.
FORWARD_STOP_LONGITUDINAL_M = 0.02
FORWARD_STOP_HEADING_DEG = 0.3
#: Maximum number of phases in one pre-validated Restage continuation chain.
MAX_RESTAGE_SEQUENCE_PHASES = 2
INTERMEDIATE_SAFETY_CONTRACT_SCHEMA = (
    "vln.carla.alignment_intermediate_safety.v1"
)
CONTINUATION_CONTRACT_SCHEMA = "vln.carla.alignment_continuation.v1"


class AlignmentRouteStatus:
    SELECTED = "selected"
    ALREADY_ALIGNED = "already_aligned"
    REFUSED_NO_PHASE = "refused_no_phase"
    REFUSED_REGION = "refused_region"
    REFUSED_CLEARANCE = "refused_clearance"
    REFUSED_BUDGET = "refused_budget"
    REFUSED_NO_IMPROVEMENT = "refused_no_improvement"
    REFUSED_TERMINAL = "refused_terminal"

    ALL = frozenset(
        {
            SELECTED,
            ALREADY_ALIGNED,
            REFUSED_NO_PHASE,
            REFUSED_REGION,
            REFUSED_CLEARANCE,
            REFUSED_BUDGET,
            REFUSED_NO_IMPROVEMENT,
            REFUSED_TERMINAL,
        }
    )
    REFUSED = frozenset(ALL - {SELECTED, ALREADY_ALIGNED})


def _wrap(value: float) -> float:
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _heading_error_rad(target: AlignmentTarget, yaw: float) -> float:
    return _wrap(target.reference_heading_rad - yaw)


def _longitudinal_error_m(
    target: AlignmentTarget, x: float, y: float
) -> float:
    forward = target.forward
    return -(
        (x - target.reference_xy[0]) * forward[0]
        + (y - target.reference_xy[1]) * forward[1]
    )


def _lateral_error_m(target: AlignmentTarget, x: float, y: float) -> float:
    left = target.left
    return (
        (x - target.reference_xy[0]) * left[0]
        + (y - target.reference_xy[1]) * left[1]
    )


@dataclass(frozen=True)
class AlignmentPlan:
    """One bounded alignment phase, already checked against the scene."""

    phase: str
    round_index: int
    reverse: bool
    points: tuple[tuple[float, float], ...]
    poses: tuple[tuple[float, float, float], ...]
    length_m: float
    start_pose: tuple[float, float, float]
    end_pose: tuple[float, float, float]
    heading_target_rad: float
    speed_cap_mps: float
    max_sim_seconds: float
    max_distance_m: float
    heading_before_deg: float
    longitudinal_before_m: float
    lateral_before_m: float
    checks: dict
    intermediate: bool = False
    safety_contract: Optional[Mapping] = None
    continuation: Optional[Mapping] = None

    def __post_init__(self) -> None:
        if self.phase not in AlignmentPhase.ALL:
            raise ValueError(f"unknown alignment phase {self.phase!r}")
        if type(self.reverse) is not bool:
            raise ValueError("reverse must be a bool")
        if self.reverse != (self.phase == AlignmentPhase.REVERSE_ALIGN):
            raise ValueError("phase and reverse flag disagree")
        if len(self.points) < 2 or len(self.poses) != len(self.points):
            raise ValueError("a plan needs at least two points and matching poses")
        if not (0.0 < self.length_m <= self.max_distance_m + 1e-6):
            raise ValueError("plan length exceeds its distance limit")
        if type(self.intermediate) is not bool:
            raise ValueError("intermediate must be a bool")
        if self.intermediate:
            if not isinstance(self.safety_contract, Mapping):
                raise ValueError(
                    "an intermediate phase needs an explicit safety contract"
                )
            if not isinstance(self.continuation, Mapping):
                raise ValueError(
                    "an intermediate phase needs a validated continuation plan"
                )

    def to_metadata(self) -> dict:
        return {
            "phase": self.phase,
            "round_index": self.round_index,
            "reverse": self.reverse,
            "role": "intermediate" if self.intermediate else "final",
            "intermediate": self.intermediate,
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
            "heading_target_deg": round(
                math.degrees(self.heading_target_rad), 4
            ),
            "speed_cap_mps": self.speed_cap_mps,
            "max_sim_seconds": self.max_sim_seconds,
            "max_distance_m": self.max_distance_m,
            "heading_before_deg": round(self.heading_before_deg, 4),
            "longitudinal_before_m": round(self.longitudinal_before_m, 4),
            "lateral_before_m": round(self.lateral_before_m, 4),
            "checks": dict(self.checks),
            "intermediate_safety_contract": (
                None
                if self.safety_contract is None
                else dict(self.safety_contract)
            ),
            "continuation": (
                None if self.continuation is None else dict(self.continuation)
            ),
            "points": [[round(x, 4), round(y, 4)] for x, y in self.points],
        }


@dataclass(frozen=True)
class AlignmentRouteResult:
    status: str
    reason: str
    plan: AlignmentPlan | None

    def __post_init__(self) -> None:
        if self.status not in AlignmentRouteStatus.ALL:
            raise ValueError(f"unknown alignment route status {self.status!r}")
        if (self.status == AlignmentRouteStatus.SELECTED) != (self.plan is not None):
            raise ValueError("only a selected route carries a plan")
        if self.status == AlignmentRouteStatus.SELECTED and self.reason:
            raise ValueError("a selected route cannot carry a refusal reason")
        if self.status in AlignmentRouteStatus.REFUSED and not self.reason:
            raise ValueError("a refused route needs a refusal reason")

    @property
    def ok(self) -> bool:
        return self.status == AlignmentRouteStatus.SELECTED

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "ok": self.ok,
            "reason": self.reason,
            "plan": None if self.plan is None else self.plan.to_metadata(),
        }


def validate_alignment_poses(
    target: AlignmentTarget,
    poses: Sequence[Sequence[float]],
    *,
    footprint: Footprint | None = None,
    region_margin_m: float = 0.0,
) -> tuple[str, ...]:
    """Return every geometric violation in a sequence of ``(x, y, yaw)`` poses.

    This is the independent audit used for both the planned path and the real
    trajectory the controller actually produced.
    """

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if type(region_margin_m) not in (int, float) or not math.isfinite(
        float(region_margin_m)
    ):
        raise ValueError("region_margin_m must be a finite number")
    margin = float(region_margin_m)
    if margin < 0.0:
        raise ValueError("region_margin_m must be non-negative")
    footprint = footprint or target.footprint
    tolerance = target.tolerances
    reasons: list[str] = []
    south_limit = target.reference_xy[1] - 0.10
    for index, pose in enumerate(poses):
        if not isinstance(pose, (tuple, list)) or len(pose) != 3:
            reasons.append(f"pose_{index}_not_xyz")
            continue
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            reasons.append(f"pose_{index}_not_finite")
            continue
        if not target.region_contains(x, y):
            reasons.append(f"pose_{index}_outside_region")
        elif margin > 0.0 and (
            x < target.region_x_min + margin - 1e-9
            or x > target.region_x_max - margin + 1e-9
            or y < target.region_y_min + margin - 1e-9
            or y > target.region_y_max - margin + 1e-9
        ):
            reasons.append(f"pose_{index}_outside_region_margin")
        if y < south_limit:
            reasons.append(f"pose_{index}_south_of_staging_line")
        clearance = footprint_polygon_clearance(
            x, y, yaw, footprint, target.bay_polygon
        )
        if clearance["min_clearance_m"] is None:
            reasons.append(f"pose_{index}_clearance_unmeasured")
        elif clearance["min_clearance_m"] < tolerance.boundary_clearance_m:
            reasons.append(f"pose_{index}_boundary_clearance")
        if target.obstacle_points:
            obstacle = footprint_clearance(
                x, y, yaw, footprint, target.obstacle_points
            )
            measured = obstacle["min_clearance_m"]
            if measured is not None and measured < tolerance.obstacle_clearance_m:
                reasons.append(f"pose_{index}_obstacle_clearance")
    return tuple(dict.fromkeys(reasons))


def terminal_pose_violations(
    target: AlignmentTarget,
    x: float,
    y: float,
    yaw: float,
) -> tuple[str, ...]:
    """Production terminal-tolerance check for one planned/observed pose."""

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    return terminal_tolerance_violations(
        target,
        longitudinal_error_m=_longitudinal_error_m(target, x, y),
        lateral_error_m=_lateral_error_m(target, x, y),
        heading_error_deg=math.degrees(_heading_error_rad(target, yaw)),
    )


def intermediate_pose_safety_violations(
    target: AlignmentTarget,
    x: float,
    y: float,
    yaw: float,
    *,
    region_margin_m: float = 0.0,
) -> tuple[str, ...]:
    """Independent safety contract for a non-final intermediate waypoint.

    Terminal Alignment tolerances are intentionally not applied to an
    intermediate waypoint, but region, staging-line, painted-boundary and
    measured-obstacle clearance requirements remain mandatory.
    """

    return validate_alignment_poses(
        target,
        [(x, y, yaw)],
        region_margin_m=region_margin_m,
    )


def build_intermediate_safety_contract(
    target: AlignmentTarget,
    x: float,
    y: float,
    yaw: float,
    *,
    region_margin_m: float = 0.0,
) -> dict:
    violations = intermediate_pose_safety_violations(
        target, x, y, yaw, region_margin_m=region_margin_m
    )
    clearance = footprint_polygon_clearance(
        x, y, yaw, target.footprint, target.bay_polygon
    )
    obstacle_clearance = None
    if target.obstacle_points:
        obstacle_clearance = footprint_clearance(
            x, y, yaw, target.footprint, target.obstacle_points
        )["min_clearance_m"]
    return {
        "schema": INTERMEDIATE_SAFETY_CONTRACT_SCHEMA,
        "ok": not violations,
        "reasons": list(violations),
        "terminal_tolerances_required": False,
        "region_margin_m": float(region_margin_m),
        "end_pose": [float(x), float(y), float(yaw)],
        "checks": {
            "region_contains": target.region_contains(x, y),
            "north_of_staging_line": y
            >= target.reference_xy[1] - 0.10,
            "boundary_clearance_m": clearance["min_clearance_m"],
            "boundary_clearance_required_m": (
                target.tolerances.boundary_clearance_m
            ),
            "obstacle_clearance_m": obstacle_clearance,
            "obstacle_clearance_required_m": (
                target.tolerances.obstacle_clearance_m
            ),
            "terminal_violations_not_admissible_as_final": list(
                terminal_pose_violations(target, x, y, yaw)
            ),
        },
    }


def _plan_phase_summary(plan: AlignmentPlan) -> dict:
    return {
        "phase": plan.phase,
        "reverse": plan.reverse,
        "intermediate": bool(plan.intermediate),
        "length_m": round(float(plan.length_m), 6),
        "max_distance_m": round(float(plan.max_distance_m), 6),
        "start_pose": [round(float(value), 6) for value in plan.start_pose],
        "end_pose": [round(float(value), 9) for value in plan.end_pose],
        "points": [
            [round(float(x), 6), round(float(y), 6)]
            for x, y in plan.points
        ],
        "poses": [
            [
                round(float(x), 6),
                round(float(y), 6),
                round(float(yaw), 9),
            ]
            for x, y, yaw in plan.poses
        ],
        "checks": dict(plan.checks),
        "safety_contract": (
            dict(plan.safety_contract)
            if plan.safety_contract is not None
            else None
        ),
    }


def plan_endpoint_admission_violations(
    target: AlignmentTarget,
    plan: AlignmentPlan,
    *,
    budget: Optional[AlignmentBudget] = None,
) -> tuple[str, ...]:
    """Independently validate final or explicitly contracted intermediate plan.

    A final plan must satisfy all production terminal tolerances. An
    intermediate plan is admitted only with an explicit, independently
    recomputed safety contract and a complete planned continuation whose last
    phase reaches all terminal tolerances within the remaining budget.
    """

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    budget_reasons: list[str] = []
    if budget is not None:
        if not isinstance(budget, AlignmentBudget):
            raise TypeError("budget must be an AlignmentBudget")
        if not budget.can_start_round:
            budget_reasons.append("alignment_budget_exhausted")
        remaining = budget.remaining_distance_m()
        try:
            plan_length = float(plan.length_m)
        except (AttributeError, TypeError, ValueError):
            budget_reasons.append("plan_length_malformed")
        else:
            if not math.isfinite(plan_length) or plan_length <= 0.0:
                budget_reasons.append("plan_length_malformed")
            elif plan_length > remaining + 1e-6:
                budget_reasons.append(
                    "phase_length_exceeds_remaining_budget:"
                    f"{plan_length:.4f}>{remaining:.4f}"
                )
    try:
        end = tuple(float(value) for value in plan.end_pose)
    except (AttributeError, TypeError, ValueError):
        return tuple(
            dict.fromkeys((*budget_reasons, "plan_end_pose_malformed"))
        )
    if len(end) != 3 or not all(math.isfinite(value) for value in end):
        return tuple(
            dict.fromkeys((*budget_reasons, "plan_end_pose_malformed"))
        )
    terminal_violations = terminal_pose_violations(target, *end)
    if not terminal_violations:
        return tuple(dict.fromkeys(budget_reasons))
    if not getattr(plan, "intermediate", False):
        return tuple(dict.fromkeys((*budget_reasons, *terminal_violations)))
    contract = getattr(plan, "safety_contract", None)
    if not isinstance(contract, Mapping):
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "intermediate_contract_missing",
                    *terminal_violations,
                )
            )
        )
    if contract.get("schema") != INTERMEDIATE_SAFETY_CONTRACT_SCHEMA:
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "intermediate_contract_schema",
                    *terminal_violations,
                )
            )
        )
    if contract.get("ok") is not True:
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "intermediate_contract_not_ok",
                    *terminal_violations,
                )
            )
        )
    if contract.get("terminal_tolerances_required") is not False:
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "intermediate_contract_not_explicitly_nonterminal",
                    *terminal_violations,
                )
            )
        )
    margin = contract.get("region_margin_m", 0.0)
    if type(margin) in (int, float) and math.isfinite(float(margin)) and margin >= 0:
        actual_margin = float(margin)
    else:
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "intermediate_contract_region_margin",
                    *terminal_violations,
                )
            )
        )
    contract_pose = contract.get("end_pose")
    try:
        if contract_pose is not None:
            contract_xyz = tuple(float(value) for value in contract_pose)
            if len(contract_xyz) != 3:
                raise ValueError
            if (
                math.hypot(
                    contract_xyz[0] - end[0], contract_xyz[1] - end[1]
                )
                > 1e-4
                or abs(_wrap(contract_xyz[2] - end[2])) > 1e-4
            ):
                return tuple(
                    dict.fromkeys(
                        (
                            *budget_reasons,
                            "intermediate_contract_pose_mismatch",
                            *terminal_violations,
                        )
                    )
                )
    except (TypeError, ValueError):
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "intermediate_contract_pose_malformed",
                    *terminal_violations,
                )
            )
        )
    safety_violations = intermediate_pose_safety_violations(
        target, *end, region_margin_m=actual_margin
    )
    if safety_violations:
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "intermediate_endpoint_unsafe:"
                    + ",".join(safety_violations[:6]),
                    *terminal_violations,
                )
            )
        )
    current_poses = getattr(plan, "poses", None)
    if current_poses is not None:
        current_path_violations = validate_alignment_poses(
            target, current_poses, region_margin_m=actual_margin
        )
        if current_path_violations:
            return tuple(
                dict.fromkeys(
                    (
                        *budget_reasons,
                        "intermediate_path_unsafe:"
                        + ",".join(current_path_violations[:6]),
                        *terminal_violations,
                    )
                )
            )
    continuation = getattr(plan, "continuation", None)
    if not isinstance(continuation, Mapping):
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "continuation_contract_missing",
                    *terminal_violations,
                )
            )
        )
    if continuation.get("schema") != CONTINUATION_CONTRACT_SCHEMA:
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "continuation_contract_schema",
                    *terminal_violations,
                )
            )
        )
    if continuation.get("ok") is not True:
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "continuation_contract_not_ok",
                    *terminal_violations,
                )
            )
        )
    planned = continuation.get("planned_phases")
    if not isinstance(planned, (list, tuple)) or not planned:
        return tuple(
            dict.fromkeys(
                (
                    *budget_reasons,
                    "continuation_planned_phases_missing",
                    *terminal_violations,
                )
            )
        )
    reasons: list[str] = list(budget_reasons)
    total_distance = float(getattr(plan, "length_m", 0.0) or 0.0)
    previous_end = end
    for index, item in enumerate(planned):
        if not isinstance(item, Mapping):
            reasons.append(f"planned_phase_{index}_malformed")
            continue
        phase = item.get("phase")
        reverse = item.get("reverse")
        length = item.get("length_m")
        if phase not in AlignmentPhase.ALL:
            reasons.append(f"planned_phase_{index}_unknown_phase")
        if type(reverse) is not bool or reverse != (
            phase == AlignmentPhase.REVERSE_ALIGN
        ):
            reasons.append(f"planned_phase_{index}_reverse_mismatch")
        if (
            type(length) not in (int, float)
            or not math.isfinite(float(length))
            or float(length) <= 0.0
        ):
            reasons.append(f"planned_phase_{index}_length_invalid")
        else:
            total_distance += float(length)
        if index < len(planned) - 1 and item.get("intermediate") is not True:
            reasons.append(
                f"planned_phase_{index}_not_explicitly_intermediate"
            )
        if index < len(planned) - 1:
            item_contract = item.get("safety_contract")
            if not isinstance(item_contract, Mapping) or item_contract.get(
                "ok"
            ) is not True:
                reasons.append(
                    f"planned_phase_{index}_safety_contract_missing"
                )
        poses = item.get("poses")
        if not isinstance(poses, (list, tuple)) or len(poses) < 2:
            reasons.append(f"planned_phase_{index}_poses_missing")
        else:
            pose_violations = validate_alignment_poses(
                target, poses, region_margin_m=actual_margin
            )
            if pose_violations:
                reasons.extend(
                    f"planned_phase_{index}_path:{reason}"
                    for reason in pose_violations[:6]
                )
        try:
            start_pose = tuple(float(v) for v in item.get("start_pose"))
            planned_end = tuple(float(v) for v in item.get("end_pose"))
        except (TypeError, ValueError):
            reasons.append(f"planned_phase_{index}_poses_malformed")
            continue
        if len(start_pose) != 3 or len(planned_end) != 3:
            reasons.append(f"planned_phase_{index}_poses_malformed")
            continue
        if (
            math.hypot(
                start_pose[0] - previous_end[0],
                start_pose[1] - previous_end[1],
            )
            > 1e-3
            or abs(_wrap(start_pose[2] - previous_end[2])) > 1e-3
        ):
            reasons.append(f"planned_phase_{index}_not_continuous")
        previous_end = planned_end
        if index == len(planned) - 1:
            final_violations = terminal_pose_violations(target, *planned_end)
            if final_violations:
                reasons.extend(
                    f"final_terminal:{reason}" for reason in final_violations
                )
    if budget is not None:
        if total_distance > budget.remaining_distance_m() + 1e-6:
            reasons.append(
                "planned_sequence_budget_overrun:"
                f"{total_distance:.4f}>{budget.remaining_distance_m():.4f}"
            )
        available_rounds = max(0, budget.max_rounds - budget.rounds_used)
        if len(planned) > max(0, available_rounds - 1):
            reasons.append("planned_sequence_round_overrun")
    if continuation.get("final_pose") is not None:
        try:
            final_pose = tuple(
                float(value) for value in continuation.get("final_pose")
            )
        except (TypeError, ValueError):
            reasons.append("continuation_final_pose_malformed")
        else:
            if len(final_pose) != 3:
                reasons.append("continuation_final_pose_malformed")
            else:
                final_violations = terminal_pose_violations(target, *final_pose)
                if final_violations:
                    reasons.extend(
                        f"continuation_final:{reason}"
                        for reason in final_violations
                    )
    return tuple(dict.fromkeys(reasons))


def _reverse_step(
    target: AlignmentTarget,
    x: float,
    y: float,
    yaw: float,
    step: float,
) -> tuple[float, float, float]:
    heading_error = _heading_error_rad(target, yaw)
    steer = _clamp(-10.0 * heading_error, -0.9, 0.9)
    yaw_next = yaw + (math.tan(steer) / WHEELBASE_M) * (-step)
    mid = 0.5 * (yaw + yaw_next)
    x_next = x + math.cos(mid) * (-step)
    y_next = y + math.sin(mid) * (-step)
    return x_next, y_next, yaw_next


def _resample_fine_path(
    fine: Sequence[tuple[float, float, float, float]],
    end_index: int,
) -> tuple[list[tuple[float, float]], list[tuple[float, float, float]], float]:
    points: list[tuple[float, float]] = []
    poses: list[tuple[float, float, float]] = []
    next_mark = 0.0
    for s, x, y, yaw in fine[: end_index + 1]:
        if s + 1e-12 >= next_mark:
            points.append((x, y))
            poses.append((x, y, yaw))
            next_mark = s + ALIGNMENT_STEP_M
    end_s, end_x, end_y, end_yaw = fine[end_index]
    if not poses or poses[-1] != (end_x, end_y, end_yaw):
        if poses and math.hypot(
            poses[-1][0] - end_x, poses[-1][1] - end_y
        ) <= 1e-9:
            poses[-1] = (end_x, end_y, end_yaw)
            points[-1] = (end_x, end_y)
        else:
            points.append((end_x, end_y))
            poses.append((end_x, end_y, end_yaw))
    return points, poses, end_s


def _integrate_reverse(
    target: AlignmentTarget,
    start: tuple[float, float, float],
    *,
    max_distance_m: float,
    max_sim_seconds: float,
    stop_at_terminal: bool = True,
) -> tuple[list[tuple[float, float]], list[tuple[float, float, float]], float]:
    x, y, yaw = start
    north_limit = target.region_y_max - 0.02
    fine: list[tuple[float, float, float, float]] = [(0.0, x, y, yaw)]
    travelled = 0.0
    tol = target.tolerances
    best_by_interval_start: Optional[int] = None
    best_score = math.inf
    in_feasible_interval = False
    feasible_found = False
    search_step = min(ALIGNMENT_ENDPOINT_SEARCH_STEP_M, max_distance_m)
    while travelled < max_distance_m - 1e-9:
        step = min(search_step, max_distance_m - travelled)
        x_next, y_next, yaw_next = _reverse_step(
            target, x, y, yaw, step
        )
        if y_next > north_limit:
            break
        travelled += step
        x, y, yaw = x_next, y_next, yaw_next
        fine.append((travelled, x, y, yaw))
        if not stop_at_terminal:
            continue
        index = len(fine) - 1
        violations = terminal_pose_violations(target, x, y, yaw)
        if not violations:
            feasible_found = True
            in_feasible_interval = True
            score = max(
                abs(_longitudinal_error_m(target, x, y))
                / max(float(tol.longitudinal_m), 1e-9),
                abs(_lateral_error_m(target, x, y))
                / max(float(tol.lateral_m), 1e-9),
                abs(math.degrees(_heading_error_rad(target, yaw)))
                / max(float(tol.heading_deg), 1e-9),
            )
            if best_by_interval_start is None or score < best_score:
                best_by_interval_start = index
                best_score = score
        elif in_feasible_interval:
            # First feasible interval has closed; never continue toward the
            # distance budget after passing a valid terminal region.
            break
    if stop_at_terminal and feasible_found and best_by_interval_start is not None:
        return _resample_fine_path(fine, best_by_interval_start)
    # No feasible terminal endpoint exists in the budget. Return the full
    # integrated path; _plan still rejects it through the mandatory terminal
    # gate and never manufactures a feasible endpoint.
    return _resample_fine_path(fine, len(fine) - 1)


def _integrate_forward(
    target: AlignmentTarget,
    start: tuple[float, float, float],
    *,
    max_distance_m: float,
    max_sim_seconds: float,
) -> tuple[list[tuple[float, float]], list[tuple[float, float, float]], float]:
    x, y, yaw = start
    points = [(x, y)]
    poses = [(x, y, yaw)]
    travelled = 0.0
    south_limit = target.reference_xy[1] - 0.04
    while travelled < max_distance_m - 1e-9:
        heading_error = _heading_error_rad(target, yaw)
        steer = _clamp(10.0 * heading_error, -0.9, 0.9)
        step = min(ALIGNMENT_STEP_M, max_distance_m - travelled)
        yaw_next = yaw + (math.tan(steer) / WHEELBASE_M) * step
        mid = 0.5 * (yaw + yaw_next)
        x_next = x + math.cos(mid) * step
        y_next = y + math.sin(mid) * step
        if y_next < south_limit:
            break
        points.append((x_next, y_next))
        poses.append((x_next, y_next, yaw_next))
        travelled += step
        x, y, yaw = x_next, y_next, yaw_next
        if (
            abs(_longitudinal_error_m(target, x, y))
            <= FORWARD_STOP_LONGITUDINAL_M
            and abs(math.degrees(_heading_error_rad(target, yaw)))
            <= FORWARD_STOP_HEADING_DEG
        ):
            break
    return points, poses, travelled


def _plan(
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    *,
    phase: str,
    round_index: int,
    budget: AlignmentBudget,
    region_margin_m: float = 0.0,
    max_lateral_worsening_m: Optional[float] = None,
) -> AlignmentRouteResult:
    max_distance = min(
        budget.max_phase_distance_m,
        max(
            0.0,
            budget.remaining_distance_m() - ALIGNMENT_BUDGET_SETTLE_M,
        ),
    )
    if max_distance < 0.15:
        return AlignmentRouteResult(
            AlignmentRouteStatus.REFUSED_BUDGET,
            "no phase distance remains in the alignment budget",
            None,
        )
    start = (measurement.x, measurement.y, measurement.yaw_rad)
    if phase == AlignmentPhase.REVERSE_ALIGN:
        points, poses, length = _integrate_reverse(
            target,
            start,
            max_distance_m=max_distance,
            max_sim_seconds=budget.max_phase_sim_seconds,
        )
        speed_cap = budget.reverse_speed_cap_mps
    else:
        points, poses, length = _integrate_forward(
            target,
            start,
            max_distance_m=max_distance,
            max_sim_seconds=budget.max_phase_sim_seconds,
        )
        speed_cap = budget.forward_speed_cap_mps
    if length < min(0.15, float(target.tolerances.longitudinal_m)):
        return AlignmentRouteResult(
            AlignmentRouteStatus.REFUSED_NO_PHASE,
            f"{phase} produced no usable displacement",
            None,
        )

    violations = validate_alignment_poses(
        target, poses, region_margin_m=region_margin_m
    )
    if violations:
        status = (
            AlignmentRouteStatus.REFUSED_REGION
            if any("region" in reason or "staging_line" in reason for reason in violations)
            else AlignmentRouteStatus.REFUSED_CLEARANCE
        )
        return AlignmentRouteResult(status, "; ".join(violations[:6]), None)

    end = poses[-1]
    terminal_violations = terminal_pose_violations(
        target, end[0], end[1], end[2]
    )
    if terminal_violations:
        return AlignmentRouteResult(
            AlignmentRouteStatus.REFUSED_TERMINAL,
            f"{phase} terminal pose outside tolerance: "
            + "; ".join(terminal_violations),
            None,
        )
    heading_after_deg = math.degrees(_heading_error_rad(target, end[2]))
    longitudinal_after = _longitudinal_error_m(target, end[0], end[1])
    improved = (
        abs(heading_after_deg) < abs(measurement.heading_error_deg) - 0.2
        if phase == AlignmentPhase.REVERSE_ALIGN
        else (
            abs(longitudinal_after)
            < abs(measurement.longitudinal_error_m) - 0.005
            or abs(heading_after_deg)
            < abs(measurement.heading_error_deg) - 0.2
        )
    )
    if not improved:
        return AlignmentRouteResult(
            AlignmentRouteStatus.REFUSED_NO_IMPROVEMENT,
            f"{phase} would not reduce the measured error",
            None,
        )
    lateral_after = _lateral_error_m(target, end[0], end[1])
    if max_lateral_worsening_m is not None:
        bound = max(
            abs(measurement.lateral_error_m), target.tolerances.lateral_m
        ) + float(max_lateral_worsening_m)
        if abs(lateral_after) > bound + 1e-9:
            return AlignmentRouteResult(
                AlignmentRouteStatus.REFUSED_NO_IMPROVEMENT,
                "lateral_worsened_beyond_policy:"
                f"before={measurement.lateral_error_m:.4f},"
                f"after={lateral_after:.4f},bound={bound:.4f}",
                None,
            )

    plan = AlignmentPlan(
        phase=phase,
        round_index=round_index,
        reverse=phase == AlignmentPhase.REVERSE_ALIGN,
        points=tuple(points),
        poses=tuple(poses),
        length_m=length,
        start_pose=start,
        end_pose=end,
        heading_target_rad=target.reference_heading_rad,
        speed_cap_mps=speed_cap,
        max_sim_seconds=budget.max_phase_sim_seconds,
        # The reverse controller stops on its distance limit; cap that limit at
        # the validated terminal endpoint so it cannot drive past it.
        max_distance_m=(
            length if phase == AlignmentPhase.REVERSE_ALIGN else max_distance
        ),
        heading_before_deg=measurement.heading_error_deg,
        longitudinal_before_m=measurement.longitudinal_error_m,
        lateral_before_m=measurement.lateral_error_m,
        checks={
            "poses_checked": len(poses),
            "boundary_clearance_min_m": min(
                footprint_polygon_clearance(
                    x, y, yaw, target.footprint, target.bay_polygon
                )["min_clearance_m"]
                for x, y, yaw in poses
            ),
            "heading_after_deg": round(heading_after_deg, 4),
            "longitudinal_after_m": round(longitudinal_after, 4),
            "lateral_after_m": round(lateral_after, 4),
            "stays_north_of_staging_line": all(
                y >= target.reference_xy[1] - 0.10 for x, y, _ in poses
            ),
            "ends_north_of_staging_line": end[1]
            >= target.reference_xy[1] - 0.06,
            "terminal_tolerances_satisfied": True,
        },
    )
    return AlignmentRouteResult(
        AlignmentRouteStatus.SELECTED, "", plan
    )


def _phase_preferences(
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
) -> Optional[tuple[str, str]]:
    tol = target.tolerances
    heading_abs = abs(measurement.heading_error_deg)
    longitudinal_abs = abs(measurement.longitudinal_error_m)
    lateral_abs = abs(measurement.lateral_error_m)
    if (
        heading_abs <= tol.heading_deg
        and longitudinal_abs <= tol.longitudinal_m
        and lateral_abs <= tol.lateral_m
    ):
        return None
    north_room = target.region_y_max - measurement.y
    if heading_abs > 0.6 and north_room >= 0.35:
        return (
            AlignmentPhase.REVERSE_ALIGN,
            AlignmentPhase.FORWARD_TO_STAGING,
        )
    if longitudinal_abs > 0.03 or heading_abs > 0.6:
        return (
            AlignmentPhase.FORWARD_TO_STAGING,
            AlignmentPhase.REVERSE_ALIGN,
        )
    return None


def _polyline_length(points: Sequence[Sequence[float]]) -> float:
    return sum(
        math.hypot(
            points[index][0] - points[index - 1][0],
            points[index][1] - points[index - 1][1],
        )
        for index in range(1, len(points))
    )


def _phase_progress_and_lateral_ok(
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    phase: str,
    end: tuple[float, float, float],
    max_lateral_worsening_m: Optional[float],
) -> bool:
    heading_after_deg = math.degrees(_heading_error_rad(target, end[2]))
    longitudinal_after = _longitudinal_error_m(target, end[0], end[1])
    improved = (
        abs(heading_after_deg) < abs(measurement.heading_error_deg) - 0.2
        if phase == AlignmentPhase.REVERSE_ALIGN
        else (
            abs(longitudinal_after)
            < abs(measurement.longitudinal_error_m) - 0.005
            or abs(heading_after_deg)
            < abs(measurement.heading_error_deg) - 0.2
        )
    )
    if not improved:
        return False
    lateral_after = _lateral_error_m(target, end[0], end[1])
    if max_lateral_worsening_m is not None:
        bound = max(
            abs(measurement.lateral_error_m), target.tolerances.lateral_m
        ) + float(max_lateral_worsening_m)
        if abs(lateral_after) > bound + 1e-9:
            return False
    return True


def _plan_round_terminal(
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    *,
    budget: AlignmentBudget,
    round_index: int,
    region_margin_m: float = 0.0,
    max_lateral_worsening_m: Optional[float] = None,
) -> AlignmentRouteResult:
    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if not isinstance(measurement, AlignmentMeasurement):
        raise TypeError("measurement must be an AlignmentMeasurement")
    if not isinstance(budget, AlignmentBudget):
        raise TypeError("budget must be an AlignmentBudget")
    if type(round_index) is not int or round_index < 1:
        raise ValueError("round_index must be a positive int")
    if not budget.can_start_round:
        return AlignmentRouteResult(
            AlignmentRouteStatus.REFUSED_BUDGET,
            "alignment round or distance budget is exhausted",
            None,
        )

    tol = target.tolerances
    heading_abs = abs(measurement.heading_error_deg)
    longitudinal_abs = abs(measurement.longitudinal_error_m)
    lateral_abs = abs(measurement.lateral_error_m)
    if (
        heading_abs <= tol.heading_deg
        and longitudinal_abs <= tol.longitudinal_m
        and lateral_abs <= tol.lateral_m
    ):
        return AlignmentRouteResult(
            AlignmentRouteStatus.ALREADY_ALIGNED,
            "",
            None,
        )

    preferences = _phase_preferences(target, measurement)
    if preferences is None:
        return AlignmentRouteResult(
            AlignmentRouteStatus.REFUSED_NO_PHASE,
            "only the lateral error is outside tolerance; no bounded phase can "
            "correct it without entering the bay",
            None,
        )
    preferred, alternate = preferences
    first = _plan(
        target,
        measurement,
        phase=preferred,
        round_index=round_index,
        budget=budget,
        region_margin_m=region_margin_m,
        max_lateral_worsening_m=max_lateral_worsening_m,
    )
    if first.status in (
        AlignmentRouteStatus.SELECTED,
        AlignmentRouteStatus.ALREADY_ALIGNED,
    ):
        return first
    second = _plan(
        target,
        measurement,
        phase=alternate,
        round_index=round_index,
        budget=budget,
        region_margin_m=region_margin_m,
        max_lateral_worsening_m=max_lateral_worsening_m,
    )
    if second.status in (
        AlignmentRouteStatus.SELECTED,
        AlignmentRouteStatus.ALREADY_ALIGNED,
    ):
        return second
    status = (
        first.status
        if first.status in AlignmentRouteStatus.REFUSED
        else second.status
    )
    return AlignmentRouteResult(
        status,
        f"preferred {preferred}: {first.reason}; "
        f"alternate {alternate}: {second.reason}",
        None,
    )


def _plan_intermediate_candidate(
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    *,
    phase: str,
    round_index: int,
    budget: AlignmentBudget,
    points: Sequence[tuple[float, float]],
    poses: Sequence[tuple[float, float, float]],
    length: float,
    region_margin_m: float,
    max_lateral_worsening_m: Optional[float],
    remaining_phases: int,
) -> Optional[AlignmentRouteResult]:
    start = (measurement.x, measurement.y, measurement.yaw_rad)
    end = tuple(poses[-1])
    terminal_violations = terminal_pose_violations(target, *end)
    if not terminal_violations:
        return None
    if not _phase_progress_and_lateral_ok(
        target,
        measurement,
        phase,
        end,
        max_lateral_worsening_m,
    ):
        return None
    path_violations = validate_alignment_poses(
        target, poses, region_margin_m=region_margin_m
    )
    if path_violations:
        return None
    contract = build_intermediate_safety_contract(
        target, end[0], end[1], end[2], region_margin_m=region_margin_m
    )
    if not contract["ok"]:
        return None
    try:
        budget_after = budget.record_round(length)
    except ValueError:
        return None
    if not budget_after.can_start_round:
        return None
    end_measurement = measure_alignment(
        target,
        x=end[0],
        y=end[1],
        yaw_rad=end[2],
        speed_mps=0.0,
        stopped=True,
    )
    next_result = _plan_round_with_sequences(
        target,
        end_measurement,
        budget=budget_after,
        round_index=round_index + 1,
        region_margin_m=region_margin_m,
        max_lateral_worsening_m=max_lateral_worsening_m,
        remaining_phases=remaining_phases - 1,
    )
    if next_result.status not in (
        AlignmentRouteStatus.SELECTED,
        AlignmentRouteStatus.ALREADY_ALIGNED,
    ):
        return None
    if next_result.plan is None:
        return None
    next_plan = next_result.plan
    planned_phases = [_plan_phase_summary(next_plan)]
    if next_plan.intermediate and next_plan.continuation is not None:
        planned_phases.extend(
            list(next_plan.continuation.get("planned_phases") or ())
        )
    continuation = {
        "schema": CONTINUATION_CONTRACT_SCHEMA,
        "ok": True,
        "planned_phases": planned_phases,
        "final_pose": list(planned_phases[-1]["end_pose"]),
        "final_checks": dict(planned_phases[-1]["checks"]),
    }
    heading_after_deg = math.degrees(_heading_error_rad(target, end[2]))
    longitudinal_after = _longitudinal_error_m(target, end[0], end[1])
    lateral_after = _lateral_error_m(target, end[0], end[1])
    speed_cap = (
        budget.reverse_speed_cap_mps
        if phase == AlignmentPhase.REVERSE_ALIGN
        else budget.forward_speed_cap_mps
    )
    plan = AlignmentPlan(
        phase=phase,
        round_index=round_index,
        reverse=phase == AlignmentPhase.REVERSE_ALIGN,
        points=tuple(points),
        poses=tuple(poses),
        length_m=length,
        start_pose=start,
        end_pose=end,
        heading_target_rad=target.reference_heading_rad,
        speed_cap_mps=speed_cap,
        max_sim_seconds=budget.max_phase_sim_seconds,
        max_distance_m=length,
        heading_before_deg=measurement.heading_error_deg,
        longitudinal_before_m=measurement.longitudinal_error_m,
        lateral_before_m=measurement.lateral_error_m,
        checks={
            "poses_checked": len(poses),
            "boundary_clearance_min_m": min(
                footprint_polygon_clearance(
                    x, y, yaw, target.footprint, target.bay_polygon
                )["min_clearance_m"]
                for x, y, yaw in poses
            ),
            "heading_after_deg": round(heading_after_deg, 4),
            "longitudinal_after_m": round(longitudinal_after, 4),
            "lateral_after_m": round(lateral_after, 4),
            "stays_north_of_staging_line": all(
                y >= target.reference_xy[1] - 0.10 for x, y, _ in poses
            ),
            "ends_north_of_staging_line": end[1]
            >= target.reference_xy[1] - 0.06,
            "terminal_tolerances_satisfied": False,
            "terminal_violations": list(terminal_violations),
            "intermediate_safety_contract_ok": True,
            "planned_phase_count": 1 + len(planned_phases),
            "planned_final_pose": list(planned_phases[-1]["end_pose"]),
        },
        intermediate=True,
        safety_contract=contract,
        continuation=continuation,
    )
    return AlignmentRouteResult(AlignmentRouteStatus.SELECTED, "", plan)


def _plan_intermediate_phase(
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    *,
    phase: str,
    round_index: int,
    budget: AlignmentBudget,
    region_margin_m: float,
    max_lateral_worsening_m: Optional[float],
    remaining_phases: int,
) -> Optional[AlignmentRouteResult]:
    max_distance = min(
        budget.max_phase_distance_m,
        max(
            0.0,
            budget.remaining_distance_m() - ALIGNMENT_BUDGET_SETTLE_M,
        ),
    )
    if max_distance < 0.15:
        return None
    start = (measurement.x, measurement.y, measurement.yaw_rad)
    if phase == AlignmentPhase.REVERSE_ALIGN:
        points, poses, total_length = _integrate_reverse(
            target,
            start,
            max_distance_m=max_distance,
            max_sim_seconds=budget.max_phase_sim_seconds,
            stop_at_terminal=False,
        )
    else:
        points, poses, total_length = _integrate_forward(
            target,
            start,
            max_distance_m=max_distance,
            max_sim_seconds=budget.max_phase_sim_seconds,
        )
    if len(poses) < 2:
        return None
    for end_index in range(len(poses) - 1, 0, -1):
        prefix_points = points[: end_index + 1]
        prefix_poses = poses[: end_index + 1]
        length = _polyline_length(prefix_points)
        if length < min(0.15, float(target.tolerances.longitudinal_m)):
            continue
        if length > max_distance + 1e-6:
            length = max_distance
        candidate = _plan_intermediate_candidate(
            target,
            measurement,
            phase=phase,
            round_index=round_index,
            budget=budget,
            points=prefix_points,
            poses=prefix_poses,
            length=length,
            region_margin_m=region_margin_m,
            max_lateral_worsening_m=max_lateral_worsening_m,
            remaining_phases=remaining_phases,
        )
        if candidate is not None:
            return candidate
    return None


def _plan_round_with_sequences(
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    *,
    budget: AlignmentBudget,
    round_index: int,
    region_margin_m: float = 0.0,
    max_lateral_worsening_m: Optional[float] = None,
    remaining_phases: int = MAX_RESTAGE_SEQUENCE_PHASES,
) -> AlignmentRouteResult:
    final_result = _plan_round_terminal(
        target,
        measurement,
        budget=budget,
        round_index=round_index,
        region_margin_m=region_margin_m,
        max_lateral_worsening_m=max_lateral_worsening_m,
    )
    if final_result.status in (
        AlignmentRouteStatus.SELECTED,
        AlignmentRouteStatus.ALREADY_ALIGNED,
    ):
        return final_result
    if remaining_phases <= 1 or not budget.can_start_round:
        return final_result
    preferences = _phase_preferences(target, measurement)
    if preferences is None:
        return final_result
    limited_phases = min(
        remaining_phases,
        max(1, budget.max_rounds - budget.rounds_used),
    )
    for phase in preferences:
        candidate = _plan_intermediate_phase(
            target,
            measurement,
            phase=phase,
            round_index=round_index,
            budget=budget,
            region_margin_m=region_margin_m,
            max_lateral_worsening_m=max_lateral_worsening_m,
            remaining_phases=limited_phases,
        )
        if candidate is not None:
            return candidate
    return final_result


def plan_alignment_restage_round(
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    *,
    budget: AlignmentBudget,
    round_index: int,
    region_margin_m: float = 0.0,
    max_lateral_worsening_m: Optional[float] = None,
    max_sequence_phases: int = MAX_RESTAGE_SEQUENCE_PHASES,
) -> AlignmentRouteResult:
    """Plan one Restage phase with an optional validated continuation chain."""

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if not isinstance(measurement, AlignmentMeasurement):
        raise TypeError("measurement must be an AlignmentMeasurement")
    if not isinstance(budget, AlignmentBudget):
        raise TypeError("budget must be an AlignmentBudget")
    if type(round_index) is not int or round_index < 1:
        raise ValueError("round_index must be a positive int")
    if type(max_sequence_phases) is not int or max_sequence_phases < 1:
        raise ValueError("max_sequence_phases must be a positive int")
    return _plan_round_with_sequences(
        target,
        measurement,
        budget=budget,
        round_index=round_index,
        region_margin_m=region_margin_m,
        max_lateral_worsening_m=max_lateral_worsening_m,
        remaining_phases=max_sequence_phases,
    )


def plan_alignment_round(
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    *,
    budget: AlignmentBudget,
    round_index: int,
    region_margin_m: float = 0.0,
    max_lateral_worsening_m: Optional[float] = None,
) -> AlignmentRouteResult:
    """Choose and validate exactly one bounded alignment phase.

    A terminal-feasible single phase is preferred. If impossible, a
    validated intermediate phase with an explicit safety contract and a
    complete terminal-feasible continuation sequence may be selected.
    """

    return plan_alignment_restage_round(
        target,
        measurement,
        budget=budget,
        round_index=round_index,
        region_margin_m=region_margin_m,
        max_lateral_worsening_m=max_lateral_worsening_m,
    )
