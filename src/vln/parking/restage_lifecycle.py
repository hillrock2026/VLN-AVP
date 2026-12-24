"""Multi-phase Restage execution lifecycle (CAP-18.03-08-06-01).

A Restage may consist of dependent motion phases.  An intermediate phase can
legitimately worsen one Alignment metric (for example a REVERSE_ALIGN phase
that buys heading for the following FORWARD_TO_STAGING phase).  The existing
production loop treated a false ``alignment_round_improved`` as a terminal
failure, which stopped run-13 after the first corrective phase even though the
phase was safe and the next phase was still plannable.

This module separates three decisions:

1. **Phase execution validity** - the safety/feedback/endpoint/region/budget
   gate that decides whether the vehicle may proceed at all.
2. **Phase-local improvement** - kept as diagnostic evidence.  It is not, by
   itself, a terminal condition.
3. **Whole-Restage result** - only the final real pose, final Alignment
   verification and fresh Entry feasibility decide whether recovery succeeded.

The phase loop here is the production loop used by
``scripts/carla_cap07b03_align.py``; it is generic over injected plan /
preflight / execute / measure callbacks so the tests can assert the exact
phase call order, count, stop reason and that no second phase is executed
after a safety failure.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.alignment_route import plan_endpoint_admission_violations
from vln.parking.alignment import (
    AlignmentBudget,
    AlignmentMeasurement,
    AlignmentTarget,
    measurement_terminal_violations,
    terminal_tolerance_violations,
    wrap_degrees,
)

__all__ = [
    "PHASE_ACTION_COMPLETE",
    "PHASE_ACTION_CONTINUE",
    "PHASE_ACTION_STOP",
    "RESTAGE_LOOP_BUDGET_EXHAUSTED",
    "RESTAGE_LOOP_COMPLETE",
    "RESTAGE_LOOP_ROUND_LIMIT",
    "RESTAGE_LOOP_STOP",
    "PhaseExecutionValidity",
    "RestageContinuation",
    "RestagePhaseLoopResult",
    "decide_phase_continuation",
    "finalize_restage_recovery",
    "classify_post_restage_entry_feasibility",
    "POST_RESTAGE_FEASIBILITY_FEASIBLE",
    "POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE",
    "POST_RESTAGE_FEASIBILITY_DEFERRED",
    "run_restage_phase_loop",
    "validate_phase_execution",
]

PHASE_ACTION_CONTINUE = "CONTINUE"
PHASE_ACTION_COMPLETE = "COMPLETE"
PHASE_ACTION_STOP = "STOP"

RESTAGE_LOOP_COMPLETE = "RESTAGE_COMPLETE"
RESTAGE_LOOP_STOP = "RESTAGE_STOP"
RESTAGE_LOOP_BUDGET_EXHAUSTED = "RESTAGE_BUDGET_EXHAUSTED"
RESTAGE_LOOP_ROUND_LIMIT = "RESTAGE_ROUND_LIMIT"

_EPS = 1e-9
_PHASE_TERMINAL_REASONS = frozenset(
    {"heading_aligned", "staging_reached", "distance_limit", "phase_endpoint"}
)
_FEEDBACK_REQUIRED_KEYS = (
    "status",
    "stop_reason",
    "safety_stop",
    "phase_success",
    "stopped",
    "post_state",
    "collision_count",
)
_POST_STATE_POSITION_TOL_M = 0.10
_POST_STATE_HEADING_TOL_DEG = 2.0
_POST_STATE_SPEED_TOL_MPS = 0.05


def _finite(value: object) -> bool:
    return (
        type(value) in (int, float)
        and math.isfinite(float(value))
    )


def _pose_terminal_violations(
    target: AlignmentTarget, pose: Sequence[float]
) -> tuple[str, ...]:
    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if len(pose) != 3:
        return ("terminal_pose_malformed",)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    if not all(math.isfinite(value) for value in (x, y, yaw)):
        return ("terminal_pose_nonfinite",)
    forward = target.forward
    left = target.left
    dx = x - target.reference_xy[0]
    dy = y - target.reference_xy[1]
    return terminal_tolerance_violations(
        target,
        longitudinal_error_m=-(dx * forward[0] + dy * forward[1]),
        lateral_error_m=dx * left[0] + dy * left[1],
        heading_error_deg=wrap_degrees(
            math.degrees(yaw - target.reference_heading_rad)
        ),
    )


def _state_finite(state: Mapping[str, Any]) -> bool:
    return all(
        _finite(state.get(key))
        for key in ("x", "y", "yaw_rad", "speed")
    )


@dataclass(frozen=True)
class PhaseExecutionValidity:
    """Whether one executed phase is safe and valid as a hand-off state."""

    ok: bool
    reasons: tuple[str, ...]
    feedback_complete: bool
    stopped: bool
    safety_stop: bool
    collision_count: int
    terminal_feasible: bool = True
    terminal_reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.ok and self.reasons:
            raise ValueError("a valid phase cannot carry reasons")
        if not self.ok and not self.reasons:
            raise ValueError("an invalid phase must carry a reason")
        if type(self.feedback_complete) is not bool:
            raise ValueError("feedback_complete must be a bool")
        if type(self.stopped) is not bool:
            raise ValueError("stopped must be a bool")
        if type(self.safety_stop) is not bool:
            raise ValueError("safety_stop must be a bool")
        if type(self.collision_count) is not int or self.collision_count < 0:
            raise ValueError("collision_count must be a non-negative int")
        if type(self.terminal_feasible) is not bool:
            raise ValueError("terminal_feasible must be a bool")
        if type(self.terminal_reasons) is not tuple:
            raise ValueError("terminal_reasons must be a tuple")

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.parking.restage_phase_validity.v1",
            "ok": self.ok,
            "reasons": list(self.reasons),
            "feedback_complete": self.feedback_complete,
            "stopped": self.stopped,
            "safety_stop": self.safety_stop,
            "collision_count": self.collision_count,
            "terminal_feasible": self.terminal_feasible,
            "terminal_reasons": list(self.terminal_reasons),
        }

    @property
    def terminal_only_failure(self) -> bool:
        if self.ok or self.terminal_feasible:
            return False
        terminal = set(self.terminal_reasons)
        return bool(self.reasons) and all(
            reason in terminal for reason in self.reasons
        )


@dataclass(frozen=True)
class RestageContinuation:
    """The next-phase decision, with phase-local improvement kept as evidence."""

    action: str
    reasons: tuple[str, ...]
    phase_improved: bool
    next_phase_available: bool
    next_preflight_ok: bool
    budget_ok: bool
    post_terminal_feasible: bool = True
    terminal_reasons: tuple[str, ...] = ()
    recovery_phase_validated: bool = False

    def __post_init__(self) -> None:
        if self.action not in (
            PHASE_ACTION_CONTINUE,
            PHASE_ACTION_COMPLETE,
            PHASE_ACTION_STOP,
        ):
            raise ValueError(f"unknown continuation action {self.action!r}")
        for name in (
            "phase_improved",
            "next_phase_available",
            "next_preflight_ok",
            "budget_ok",
            "post_terminal_feasible",
            "recovery_phase_validated",
        ):
            if type(getattr(self, name)) is not bool:
                raise ValueError(f"{name} must be a bool")
        if type(self.terminal_reasons) is not tuple:
            raise ValueError("terminal_reasons must be a tuple")

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.parking.restage_continuation.v1",
            "action": self.action,
            "reasons": list(self.reasons),
            "phase_improved": self.phase_improved,
            "next_phase_available": self.next_phase_available,
            "next_preflight_ok": self.next_preflight_ok,
            "budget_ok": self.budget_ok,
            "post_terminal_feasible": self.post_terminal_feasible,
            "terminal_reasons": list(self.terminal_reasons),
            "recovery_phase_validated": self.recovery_phase_validated,
        }


@dataclass(frozen=True)
class RestagePhaseLoopResult:
    status: str
    reason: Optional[str]
    phases: tuple[Mapping[str, Any], ...]
    final_measurement: AlignmentMeasurement
    final_verification: Any
    budget: AlignmentBudget

    @property
    def ok(self) -> bool:
        return self.status == RESTAGE_LOOP_COMPLETE

    @property
    def executed_phase_count(self) -> int:
        return len(self.phases)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.parking.restage_phase_loop.v1",
            "status": self.status,
            "ok": self.ok,
            "reason": self.reason,
            "executed_phase_count": self.executed_phase_count,
            "phases": [dict(phase) for phase in self.phases],
            "budget": self.budget.to_metadata(),
        }


def validate_phase_execution(
    *,
    execution: Optional[Mapping[str, Any]],
    actual_state: Mapping[str, Any],
    measurement: AlignmentMeasurement,
    target: AlignmentTarget,
    budget_before: AlignmentBudget,
    budget_after: AlignmentBudget,
) -> PhaseExecutionValidity:
    """Validate one phase's safety, feedback, endpoint and hand-off state.

    Local Alignment improvement is deliberately not part of this function.
    """

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if not isinstance(measurement, AlignmentMeasurement):
        raise TypeError("measurement must be an AlignmentMeasurement")
    if not isinstance(budget_before, AlignmentBudget) or not isinstance(
        budget_after, AlignmentBudget
    ):
        raise TypeError("budgets must be AlignmentBudget instances")
    if not isinstance(actual_state, Mapping):
        return PhaseExecutionValidity(
            ok=False,
            reasons=("actual_state_missing",),
            feedback_complete=False,
            stopped=False,
            safety_stop=False,
            collision_count=0,
        )

    reasons: list[str] = []
    feedback_complete = isinstance(execution, Mapping) and bool(execution)
    if not feedback_complete:
        reasons.append("execution_feedback_missing")
        execution = {}

    missing = [
        key for key in _FEEDBACK_REQUIRED_KEYS if key not in execution
    ]
    if "travelled_m" not in execution and "moved_m" not in execution:
        missing.append("travelled_m|moved_m")
    if "sim_seconds" not in execution:
        missing.append("sim_seconds")
    if missing:
        feedback_complete = False
        reasons.append("execution_feedback_incomplete:" + ",".join(missing))

    status = str(execution.get("status") or "")
    stop_reason = str(execution.get("stop_reason") or "")
    safety_stop = execution.get("safety_stop") is True
    collision_count = int(execution.get("collision_count") or 0)
    phase_success = execution.get("phase_success") is True
    execution_stopped = execution.get("stopped") is True

    if status != "completed":
        reasons.append(f"phase_status_not_completed:{status or 'missing'}")
    if safety_stop:
        reasons.append("phase_safety_stop:" + (stop_reason or "unknown"))
    if collision_count > 0:
        reasons.append(f"phase_collision:{collision_count}")
    if not phase_success:
        reasons.append("phase_not_successful:" + (stop_reason or "unknown"))
    if stop_reason not in _PHASE_TERMINAL_REASONS:
        reasons.append("phase_stop_reason_not_terminal:" + (stop_reason or "missing"))
    if not execution_stopped:
        reasons.append("phase_not_stopped")

    if not _state_finite(actual_state):
        reasons.append("actual_state_incomplete_or_nonfinite")
    actual_speed = float(actual_state.get("speed") or 0.0)
    if actual_speed >= target.tolerances.stop_speed_mps:
        reasons.append(f"actual_speed_not_stopped:{actual_speed:.4f}")
    stopped = (
        _state_finite(actual_state)
        and actual_speed < target.tolerances.stop_speed_mps
    )

    if not measurement.stopped:
        reasons.append("measurement_not_stopped")
    if not measurement.inside_allowed_region:
        reasons.append("post_phase_outside_region")
    if measurement.reference_inside_bay:
        reasons.append("post_phase_reference_inside_bay")
    if (
        measurement.boundary_clearance_m is None
        or measurement.boundary_clearance_m
        < target.tolerances.boundary_clearance_m
    ):
        reasons.append("post_phase_boundary_clearance")
    if (
        measurement.obstacle_clearance_m is not None
        and measurement.obstacle_clearance_m
        < target.tolerances.obstacle_clearance_m
    ):
        reasons.append("post_phase_obstacle_clearance")

    post_state = execution.get("post_state")
    if isinstance(post_state, Mapping) and _state_finite(actual_state):
        if _finite(post_state.get("x")) and _finite(post_state.get("y")):
            position_gap = math.hypot(
                float(post_state["x"]) - float(actual_state["x"]),
                float(post_state["y"]) - float(actual_state["y"]),
            )
            if position_gap > _POST_STATE_POSITION_TOL_M:
                reasons.append(f"post_state_mismatch_position:{position_gap:.4f}")
        if (
            _finite(post_state.get("yaw_rad"))
            and _finite(actual_state.get("yaw_rad"))
        ):
            heading_gap = abs(
                math.degrees(
                    math.remainder(
                        float(post_state["yaw_rad"])
                        - float(actual_state["yaw_rad"]),
                        2.0 * math.pi,
                    )
                )
            )
            if heading_gap > _POST_STATE_HEADING_TOL_DEG:
                reasons.append(f"post_state_mismatch_heading:{heading_gap:.3f}")
        if _finite(post_state.get("speed")) and _finite(
            actual_state.get("speed")
        ):
            speed_gap = abs(
                float(post_state["speed"]) - float(actual_state["speed"])
            )
            if speed_gap > _POST_STATE_SPEED_TOL_MPS:
                reasons.append(f"post_state_mismatch_speed:{speed_gap:.4f}")
    elif post_state is not None:
        reasons.append("post_state_malformed")

    if budget_after.distance_used_m + _EPS < budget_before.distance_used_m:
        reasons.append("budget_distance_decreased")
    if (
        budget_after.distance_used_m
        > budget_after.max_total_distance_m + _EPS
    ):
        reasons.append(
            "budget_distance_overrun:"
            f"{budget_after.distance_used_m:.4f}>"
            f"{budget_after.max_total_distance_m:.4f}"
        )
    if budget_after.rounds_used > budget_after.max_rounds:
        reasons.append("budget_rounds_overrun")

    terminal_reasons = measurement_terminal_violations(target, measurement)
    reasons.extend(terminal_reasons)
    return PhaseExecutionValidity(
        ok=not reasons,
        reasons=tuple(dict.fromkeys(reasons)),
        feedback_complete=feedback_complete,
        stopped=stopped,
        safety_stop=safety_stop,
        collision_count=collision_count,
        terminal_feasible=not terminal_reasons,
        terminal_reasons=terminal_reasons,
    )


def decide_phase_continuation(
    *,
    phase_validity: PhaseExecutionValidity,
    phase_improved: bool,
    final_verified: bool,
    next_phase_available: bool,
    next_preflight_ok: bool,
    budget_ok: bool,
    post_terminal_feasible: Optional[bool] = None,
    terminal_reasons: Optional[Sequence[str]] = None,
    recovery_phase_validated: bool = False,
) -> RestageContinuation:
    """Decide the next action without treating improvement as a safety gate."""

    if not isinstance(phase_validity, PhaseExecutionValidity):
        raise TypeError("phase_validity must be a PhaseExecutionValidity")
    for name, value in (
        ("phase_improved", phase_improved),
        ("final_verified", final_verified),
        ("next_phase_available", next_phase_available),
        ("next_preflight_ok", next_preflight_ok),
        ("budget_ok", budget_ok),
        ("recovery_phase_validated", recovery_phase_validated),
    ):
        if type(value) is not bool:
            raise TypeError(f"{name} must be a bool")
    if post_terminal_feasible is None:
        post_terminal_feasible = phase_validity.terminal_feasible
    elif type(post_terminal_feasible) is not bool:
        raise TypeError("post_terminal_feasible must be a bool or None")
    if terminal_reasons is None:
        terminal_reasons = phase_validity.terminal_reasons
    terminal_reason_tuple = tuple(str(item) for item in terminal_reasons)

    if not phase_validity.ok and not (
        phase_validity.terminal_only_failure
        and not post_terminal_feasible
    ):
        return RestageContinuation(
            action=PHASE_ACTION_STOP,
            reasons=tuple(
                dict.fromkeys(
                    ("phase_execution_invalid", *phase_validity.reasons)
                )
            ),
            phase_improved=phase_improved,
            next_phase_available=next_phase_available,
            next_preflight_ok=next_preflight_ok,
            budget_ok=budget_ok,
            post_terminal_feasible=post_terminal_feasible,
            terminal_reasons=terminal_reason_tuple,
            recovery_phase_validated=recovery_phase_validated,
        )
    if final_verified and post_terminal_feasible:
        return RestageContinuation(
            action=PHASE_ACTION_COMPLETE,
            reasons=(),
            phase_improved=phase_improved,
            next_phase_available=next_phase_available,
            next_preflight_ok=next_preflight_ok,
            budget_ok=budget_ok,
            post_terminal_feasible=True,
            terminal_reasons=(),
            recovery_phase_validated=recovery_phase_validated,
        )
    if not budget_ok:
        return RestageContinuation(
            action=PHASE_ACTION_STOP,
            reasons=("budget_exhausted",),
            phase_improved=phase_improved,
            next_phase_available=next_phase_available,
            next_preflight_ok=next_preflight_ok,
            budget_ok=False,
            post_terminal_feasible=post_terminal_feasible,
            terminal_reasons=terminal_reason_tuple,
            recovery_phase_validated=recovery_phase_validated,
        )
    if not post_terminal_feasible:
        recovery_ok = (
            recovery_phase_validated
            and next_phase_available
            and next_preflight_ok
        )
        if not recovery_ok:
            return RestageContinuation(
                action=PHASE_ACTION_STOP,
                reasons=tuple(
                    dict.fromkeys(
                        (
                            "post_phase_outside_terminal_tolerance",
                            *terminal_reason_tuple,
                            *(("no_validated_recovery_phase",) if not recovery_phase_validated else ()),
                        )
                    )
                ),
                phase_improved=phase_improved,
                next_phase_available=next_phase_available,
                next_preflight_ok=next_preflight_ok,
                budget_ok=budget_ok,
                post_terminal_feasible=False,
                terminal_reasons=terminal_reason_tuple,
                recovery_phase_validated=recovery_phase_validated,
            )
        return RestageContinuation(
            action=PHASE_ACTION_CONTINUE,
            reasons=("post_phase_outside_terminal_tolerance_recovery_validated",),
            phase_improved=phase_improved,
            next_phase_available=True,
            next_preflight_ok=True,
            budget_ok=True,
            post_terminal_feasible=False,
            terminal_reasons=terminal_reason_tuple,
            recovery_phase_validated=True,
        )
    if not next_phase_available:
        return RestageContinuation(
            action=PHASE_ACTION_STOP,
            reasons=("no_next_phase_after_phase",),
            phase_improved=phase_improved,
            next_phase_available=False,
            next_preflight_ok=next_preflight_ok,
            budget_ok=budget_ok,
            post_terminal_feasible=post_terminal_feasible,
            terminal_reasons=terminal_reason_tuple,
            recovery_phase_validated=recovery_phase_validated,
        )
    if not next_preflight_ok:
        return RestageContinuation(
            action=PHASE_ACTION_STOP,
            reasons=("next_phase_preflight_failed",),
            phase_improved=phase_improved,
            next_phase_available=True,
            next_preflight_ok=False,
            budget_ok=budget_ok,
            post_terminal_feasible=post_terminal_feasible,
            terminal_reasons=terminal_reason_tuple,
            recovery_phase_validated=recovery_phase_validated,
        )
    reasons = (
        ("phase_improved_false_continue_for_next_phase",)
        if not phase_improved
        else ()
    )
    return RestageContinuation(
        action=PHASE_ACTION_CONTINUE,
        reasons=reasons,
        phase_improved=phase_improved,
        next_phase_available=True,
        next_preflight_ok=True,
        budget_ok=True,
        post_terminal_feasible=post_terminal_feasible,
        terminal_reasons=terminal_reason_tuple,
        recovery_phase_validated=recovery_phase_validated,
    )


def run_restage_phase_loop(
    *,
    target: AlignmentTarget,
    initial_measurement: AlignmentMeasurement,
    budget: AlignmentBudget,
    max_rounds: int,
    verify_phase: Callable[[AlignmentMeasurement], Any],
    plan_phase: Callable[
        [AlignmentMeasurement, AlignmentBudget, int], Any
    ],
    preflight_phase: Callable[[Any], Mapping[str, Any]],
    execute_phase: Callable[[Any, int], Mapping[str, Any]],
    measure_state: Callable[
        [], tuple[AlignmentMeasurement, Mapping[str, Any], Any]
    ],
    phase_improved: Callable[
        [Any, AlignmentMeasurement, AlignmentMeasurement],
        tuple[bool, Sequence[str]],
    ],
    on_phase: Optional[
        Callable[
            [
                Mapping[str, Any],
                AlignmentMeasurement,
                Mapping[str, Any],
                Mapping[str, Any],
            ],
            None,
        ]
    ] = None,
) -> RestagePhaseLoopResult:
    """Execute the dependent Restage phases with the production decisions."""

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if not isinstance(initial_measurement, AlignmentMeasurement):
        raise TypeError("initial_measurement must be an AlignmentMeasurement")
    if not isinstance(budget, AlignmentBudget):
        raise TypeError("budget must be an AlignmentBudget")
    if type(max_rounds) is not int or max_rounds < 1:
        raise ValueError("max_rounds must be a positive int")

    current = initial_measurement
    phases: list[Mapping[str, Any]] = []
    final_verification: Any = None

    for round_index in range(1, max_rounds + 1):
        if not budget.can_start_round:
            return RestagePhaseLoopResult(
                status=RESTAGE_LOOP_BUDGET_EXHAUSTED,
                reason="alignment_budget_exhausted",
                phases=tuple(phases),
                final_measurement=current,
                final_verification=final_verification,
                budget=budget,
            )
        verification = verify_phase(current)
        final_verification = verification
        if getattr(verification, "completed", False):
            return RestagePhaseLoopResult(
                status=RESTAGE_LOOP_COMPLETE,
                reason=None,
                phases=tuple(phases),
                final_measurement=current,
                final_verification=verification,
                budget=budget,
            )

        route = plan_phase(current, budget, round_index)
        if not getattr(route, "ok", False):
            return RestagePhaseLoopResult(
                status=RESTAGE_LOOP_STOP,
                reason=(
                    f"route_{getattr(route, 'status', 'unknown')}:"
                    f"{getattr(route, 'reason', '')}"
                ),
                phases=tuple(phases),
                final_measurement=current,
                final_verification=verification,
                budget=budget,
            )
        plan = route.plan
        planned_admission_violations = plan_endpoint_admission_violations(
            target, plan, budget=budget
        )
        if planned_admission_violations:
            prefix = (
                "phase_plan_intermediate_contract: "
                if getattr(plan, "intermediate", False)
                else "phase_plan_outside_terminal_tolerance: "
            )
            return RestagePhaseLoopResult(
                status=RESTAGE_LOOP_STOP,
                reason=prefix + "; ".join(planned_admission_violations),
                phases=tuple(phases),
                final_measurement=current,
                final_verification=verification,
                budget=budget,
            )
        planned_admission_record = {
            "ok": True,
            "violations": [],
            "intermediate": bool(getattr(plan, "intermediate", False)),
            "budget": budget.to_metadata(),
        }
        preflight = dict(preflight_phase(plan))
        if preflight.get("ok") is not True:
            return RestagePhaseLoopResult(
                status=RESTAGE_LOOP_STOP,
                reason="safety_preflight: "
                + ", ".join(str(item) for item in preflight.get("reasons") or ()),
                phases=tuple(phases),
                final_measurement=current,
                final_verification=verification,
                budget=budget,
            )

        kernel = dict(execute_phase(plan, round_index))
        if kernel.get("ok") is not True:
            return RestagePhaseLoopResult(
                status=RESTAGE_LOOP_STOP,
                reason="kernel:" + str(kernel.get("error")),
                phases=tuple(phases),
                final_measurement=current,
                final_verification=verification,
                budget=budget,
            )
        execution = kernel.get("execution")
        if not isinstance(execution, Mapping):
            execution = {}

        after_measurement, after_state, _samples = measure_state()
        moved = float(
            execution.get("travelled_m")
            or execution.get("moved_m")
            or 0.0
        )
        try:
            budget_after = budget.record_round(moved)
        except ValueError as error:
            return RestagePhaseLoopResult(
                status=RESTAGE_LOOP_BUDGET_EXHAUSTED,
                reason=f"budget_record_failed:{error}",
                phases=tuple(phases),
                final_measurement=after_measurement,
                final_verification=verification,
                budget=budget,
            )

        improved, improvement_reasons = phase_improved(
            plan, current, after_measurement
        )
        validity = validate_phase_execution(
            execution=execution,
            actual_state=after_state,
            measurement=after_measurement,
            target=target,
            budget_before=budget,
            budget_after=budget_after,
        )

        after_terminal_reasons = measurement_terminal_violations(
            target, after_measurement
        )
        phase_handoff_ok = validity.ok or validity.terminal_only_failure
        after_verification = (
            verify_phase(after_measurement) if phase_handoff_ok else None
        )
        final_verified = bool(
            after_verification is not None
            and getattr(after_verification, "completed", False)
            and not after_terminal_reasons
        )
        next_phase_available = False
        next_preflight_ok = False
        next_route_plan_terminal_ok = False
        fresh_pose_replan_record: dict[str, Any] = {
            "observed_pose_source": "fresh_observed_pose",
            "attempted": False,
            "planned": False,
            "route_status": None,
            "route_reason": None,
            "admission_ok": False,
            "admission_violations": [],
            "preflight_ok": False,
            "preflight_reasons": [],
            "next_route": None,
        }
        if (
            phase_handoff_ok
            and not final_verified
            and round_index < max_rounds
            and budget_after.can_start_round
        ):
            next_route = plan_phase(after_measurement, budget_after, round_index + 1)
            fresh_pose_replan_record["attempted"] = True
            fresh_pose_replan_record["planned"] = bool(
                getattr(next_route, "ok", False)
            )
            fresh_pose_replan_record["route_status"] = getattr(
                next_route, "status", None
            )
            fresh_pose_replan_record["route_reason"] = getattr(
                next_route, "reason", None
            )
            fresh_pose_replan_record["next_route"] = (
                next_route.to_metadata()
                if callable(getattr(next_route, "to_metadata", None))
                else None
            )
            next_phase_available = bool(getattr(next_route, "ok", False))
            if next_phase_available:
                next_plan_violations = plan_endpoint_admission_violations(
                    target, next_route.plan, budget=budget_after
                )
                fresh_pose_replan_record["admission_violations"] = list(
                    next_plan_violations
                )
                fresh_pose_replan_record["admission_ok"] = (
                    not next_plan_violations
                )
                next_route_plan_terminal_ok = not next_plan_violations
                next_phase_available = next_route_plan_terminal_ok
                if next_phase_available:
                    next_preflight = preflight_phase(next_route.plan)
                    next_preflight_ok = next_preflight.get("ok") is True
                    fresh_pose_replan_record["preflight_ok"] = (
                        next_preflight_ok
                    )
                    fresh_pose_replan_record["preflight_reasons"] = list(
                        next_preflight.get("reasons") or ()
                    )

        decision = decide_phase_continuation(
            phase_validity=validity,
            phase_improved=bool(improved),
            final_verified=final_verified,
            next_phase_available=next_phase_available,
            next_preflight_ok=next_preflight_ok,
            budget_ok=budget_after.can_start_round,
            post_terminal_feasible=not after_terminal_reasons,
            terminal_reasons=after_terminal_reasons,
            recovery_phase_validated=bool(
                next_phase_available
                and next_route_plan_terminal_ok
                and next_preflight_ok
            ),
        )
        record = {
            "round": round_index,
            "phase": plan.phase,
            "reverse": plan.reverse,
            "plan": (
                plan.to_metadata()
                if callable(getattr(plan, "to_metadata", None))
                else None
            ),
            "safety_preflight": preflight,
            "planned_admission": planned_admission_record,
            "fresh_pose_replan": fresh_pose_replan_record,
            "kernel": kernel.get("kernel"),
            "execution": dict(execution),
            "improvement": {
                "ok": bool(improved),
                "reasons": list(improvement_reasons),
                "before": current.to_metadata(),
                "after": after_measurement.to_metadata(),
            },
            "phase_validity": validity.to_metadata(),
            "continuation": decision.to_metadata(),
            "terminal_feasibility": {
                "ok": not after_terminal_reasons,
                "reasons": list(after_terminal_reasons),
                "measurement_source": "fresh_observed_pose",
            },
            "post_measurement": after_measurement.to_metadata(),
            "post_state": dict(after_state),
            "budget_before": budget.to_metadata(),
            "budget_after": budget_after.to_metadata(),
        }
        phases.append(record)
        if on_phase is not None:
            on_phase(record, after_measurement, after_state, execution)
        if final_verified:
            final_verification = after_verification
        else:
            final_verification = verification

        if decision.action == PHASE_ACTION_COMPLETE:
            return RestagePhaseLoopResult(
                status=RESTAGE_LOOP_COMPLETE,
                reason=None,
                phases=tuple(phases),
                final_measurement=after_measurement,
                final_verification=after_verification,
                budget=budget_after,
            )
        if decision.action == PHASE_ACTION_STOP:
            return RestagePhaseLoopResult(
                status=RESTAGE_LOOP_STOP,
                reason="; ".join(decision.reasons) or "phase_stopped",
                phases=tuple(phases),
                final_measurement=after_measurement,
                final_verification=(
                    after_verification
                    if after_verification is not None
                    else verification
                ),
                budget=budget_after,
            )
        current = after_measurement
        budget = budget_after

    return RestagePhaseLoopResult(
        status=RESTAGE_LOOP_ROUND_LIMIT,
        reason="alignment_round_limit",
        phases=tuple(phases),
        final_measurement=current,
        final_verification=final_verification,
        budget=budget,
    )



POST_RESTAGE_FEASIBILITY_FEASIBLE = "FEASIBLE"
POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE = "DEFINITIVE_INFEASIBLE"
POST_RESTAGE_FEASIBILITY_DEFERRED = "DEFERRED"

_DEFERRED_FEASIBILITY_MARKERS = (
    "telemetry_evidence_unavailable",
    "telemetry_evidence_expired",
    "telemetry_evidence_stale",
    "telemetry_evidence",
    "closed_loop_evidence_missing",
    "closed_loop_evidence_not_real",
    "closed_loop_evidence_expired",
    "closed_loop_evidence",
    "evidence_expired",
    "evidence_stale",
    "evidence_unavailable",
    "evidence_invalid",
    "evidence_missing",
    "evidence_not_real",
    "evidence_conflict",
    "conflict",
    "contradict",
    "evidence_inconsistent",
    "support_envelope_inconsistent",
    "evidence_vehicle_mismatch",
    "evidence_map_mismatch",
    "evidence_identity_mismatch",
    "evidence_mismatch",
    "captured_at_missing",
    "evidence_captured_at_future",
    "evidence_telemetry_ref_missing",
    "evidence_measurement_method_missing",
    "evidence_live_identity_unavailable",
    "evidence_not_live_eligible",
    "evidence_sample_count_insufficient",
    "evidence_support_envelope_missing",
    "evidence_support_envelope_insufficient",
    "entry_candidate_set_empty",
    "entry_candidate_evaluation_incomplete",
    "entry_candidate_evidence_conflict",
    "entry_candidate_evidence_deferred",
    "entry_candidate_evidence_pending",
    "entry_candidate_feasibility_unknown",
    "entry_candidate_feasible_unselected",
    "invalid_vehicle_evidence",
)


def _post_restage_field(feasibility: Any, name: str, default: Any = None) -> Any:
    if isinstance(feasibility, Mapping):
        return feasibility.get(name, default)
    return getattr(feasibility, name, default)


def _post_restage_evidence_meta_deferred(meta: Mapping[str, Any]) -> bool:
    if str(meta.get("source") or "") == "unavailable" or meta.get("error"):
        return True
    if meta.get("expired") is True or meta.get("stale") is True:
        return True
    for key in ("live_eligible", "valid", "freshness_ok", "structural_ok"):
        if meta.get(key) is False:
            return True
    for nested in (
        meta.get("evidence_validity"),
        meta.get("validity"),
    ):
        if not isinstance(nested, Mapping):
            continue
        if (
            nested.get("live_eligible") is False
            or nested.get("valid") is False
            or nested.get("freshness_ok") is False
        ):
            return True
        nested_reasons = " ".join(
            str(reason).lower() for reason in (nested.get("reasons") or ())
        )
        if any(
            marker in nested_reasons
            for marker in _DEFERRED_FEASIBILITY_MARKERS
        ):
            return True
    meta_reasons = " ".join(
        str(reason).lower() for reason in (meta.get("reasons") or ())
    )
    return any(
        marker in meta_reasons for marker in _DEFERRED_FEASIBILITY_MARKERS
    )


def _candidate_states_allow_definitive_infeasible(feasibility: Any) -> bool:
    raw_states = _post_restage_field(feasibility, "candidate_states", None)
    if not isinstance(raw_states, (list, tuple)) or not raw_states:
        return False
    candidate_count = _post_restage_field(feasibility, "candidate_count", None)
    if candidate_count is not None:
        try:
            count = int(candidate_count)
        except (TypeError, ValueError):
            return False
        if count <= 0 or len(raw_states) != count:
            return False
    if (
        _post_restage_field(
            feasibility, "candidate_evaluation_complete", None
        )
        is not True
    ):
        return False
    for row in raw_states:
        if not isinstance(row, Mapping):
            return False
        if row.get("evaluation_complete") is False:
            return False
        if str(row.get("state") or "").upper() != "INFEASIBLE":
            return False
        evidence_status = row.get("evidence_status")
        if evidence_status not in (None, "", "VALID", "NOT_REQUESTED"):
            return False
        text = " ".join(
            str(reason).lower() for reason in (row.get("reasons") or ())
        )
        if any(
            marker in text for marker in _DEFERRED_FEASIBILITY_MARKERS
        ):
            return False
    return True


def classify_post_restage_entry_feasibility(
    feasibility: Any,
    evidence_meta: Optional[Mapping[str, Any]] = None,
) -> str:
    """Classify the post-Restaging Entry feasibility probe.

    Only a definitive INFEASIBLE produced by current, valid evidence stops the
    lifecycle before fresh Reobservation. UNKNOWN, missing, stale or otherwise
    unevaluable evidence is deferred to the mandatory post-Reobservation Entry
    gate. Existing safety/freshness thresholds are not changed here.
    """

    if feasibility is None:
        return POST_RESTAGE_FEASIBILITY_DEFERRED
    meta = dict(evidence_meta or {})
    if _post_restage_evidence_meta_deferred(meta):
        return POST_RESTAGE_FEASIBILITY_DEFERRED
    ok = _post_restage_field(feasibility, "ok", None)
    evidence_status = _post_restage_field(
        feasibility, "evidence_status", None
    )
    if ok is True:
        if evidence_status not in (None, "VALID", "NOT_REQUESTED"):
            return POST_RESTAGE_FEASIBILITY_DEFERRED
        raw_states = _post_restage_field(
            feasibility, "candidate_states", None
        )
        if raw_states is not None:
            if not isinstance(raw_states, (list, tuple)) or not raw_states:
                return POST_RESTAGE_FEASIBILITY_DEFERRED
            feasible_rows = [
                row
                for row in raw_states
                if isinstance(row, Mapping)
                and str(row.get("state") or "").upper() == "FEASIBLE"
                and row.get("evidence_status")
                in (None, "", "VALID", "NOT_REQUESTED")
            ]
            if not feasible_rows:
                return POST_RESTAGE_FEASIBILITY_DEFERRED
        return POST_RESTAGE_FEASIBILITY_FEASIBLE
    if ok is not False:
        return POST_RESTAGE_FEASIBILITY_DEFERRED
    if evidence_status != "VALID":
        return POST_RESTAGE_FEASIBILITY_DEFERRED
    reasons = tuple(
        str(reason)
        for reason in (
            _post_restage_field(feasibility, "reasons", ()) or ()
        )
    )
    lowered = " ".join(reason.lower() for reason in reasons)
    if any(marker in lowered for marker in _DEFERRED_FEASIBILITY_MARKERS):
        return POST_RESTAGE_FEASIBILITY_DEFERRED
    selection_status = _post_restage_field(
        feasibility, "selection_status", None
    )
    if selection_status is not None and str(selection_status).upper() != (
        "INFEASIBLE"
    ):
        return POST_RESTAGE_FEASIBILITY_DEFERRED
    reachability = _post_restage_field(feasibility, "reachability", None)
    if isinstance(reachability, Mapping):
        overall = str(
            reachability.get("overall_reachability") or ""
        ).upper()
        closed_loop = str(
            reachability.get("closed_loop_status") or ""
        ).upper()
        if overall in ("UNKNOWN", "BLOCKED") or closed_loop == "UNKNOWN":
            return POST_RESTAGE_FEASIBILITY_DEFERRED
    if not _candidate_states_allow_definitive_infeasible(feasibility):
        return POST_RESTAGE_FEASIBILITY_DEFERRED
    return POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE


def finalize_restage_recovery(
    *,
    loop_status: str,
    final_verification_completed: bool,
    entry_feasibility_ok: Optional[bool] = None,
    stopped: bool,
    collision_count: int,
    entry_feasibility_status: Optional[str] = None,
) -> tuple[bool, Optional[str]]:
    """Finished Restage pose; Entry feasibility is decided post-reobservation.

    ``entry_feasibility_ok=None`` defers only an UNKNOWN/missing/stale probe.
    A current, valid, definitive INFEASIBLE probe
    (``entry_feasibility_status == DEFINITIVE_INFEASIBLE``) fails closed before
    unnecessary Reobservation. ``True``/``False`` keep the explicit verdict for
    callers that already own the final gate.
    """

    for name, value in (
        ("final_verification_completed", final_verification_completed),
        ("stopped", stopped),
    ):
        if type(value) is not bool:
            raise TypeError(f"{name} must be a bool")
    if entry_feasibility_ok is not None and type(entry_feasibility_ok) is not bool:
        raise TypeError("entry_feasibility_ok must be a bool or None")
    if type(collision_count) is not int or collision_count < 0:
        raise ValueError("collision_count must be a non-negative int")
    if loop_status != RESTAGE_LOOP_COMPLETE:
        return False, f"restage_loop:{loop_status}"
    if not final_verification_completed:
        return False, "final_alignment_verification_failed"
    if entry_feasibility_ok is False:
        return False, "entry_not_feasible_after_restage"
    if collision_count > 0:
        return False, f"restage_collision:{collision_count}"
    if not stopped:
        return False, "vehicle_not_stopped_after_restage"
    if entry_feasibility_ok is None:
        if entry_feasibility_status in (
            POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE,
            "INFEASIBLE",
        ):
            return False, "entry_not_feasible_after_restage"
        return True, "entry_feasibility_deferred_to_post_reobservation"
    return True, None