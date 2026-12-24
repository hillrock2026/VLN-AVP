"""CAP-18.03-08-27: validated multi-phase Restage and fresh-pose continuation."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from types import SimpleNamespace

import pytest

from vln.carla.alignment_control import alignment_round_improved
from vln.carla.alignment_route import (
    AlignmentPhase,
    AlignmentRouteStatus,
    plan_alignment_round,
    plan_endpoint_admission_violations,
    terminal_pose_violations,
    validate_alignment_poses,
)
from vln.carla.alignment_scene import bay03_alignment_target
from vln.parking.alignment import (
    AlignmentBudget,
    AlignmentStability,
    measure_alignment,
)
from vln.parking.restage_lifecycle import (
    PHASE_ACTION_COMPLETE,
    PHASE_ACTION_CONTINUE,
    RESTAGE_LOOP_COMPLETE,
    RESTAGE_LOOP_STOP,
    run_restage_phase_loop,
)

FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
CAP25_P1 = (-3.4347, -16.2564, math.radians(-86.9262))
CAP25_P2 = (-3.524, -14.9517, math.radians(-89.0981))
OLD_P1_END = (-3.4487, -14.9566, math.radians(-89.9748))
# Fixture where a single terminal phase is infeasible but a validated
# reverse-intermediate -> forward-terminal sequence converges.
SEQUENCE_START = (-3.5, -16.19, math.radians(-85.0))


def _target():
    base = bay03_alignment_target(
        task_id="cap18-03-08-27", obstacle_points=FAR_OBSTACLES
    )
    return replace(
        base,
        reference_xy=(-3.4, -16.19),
        reference_heading_rad=math.radians(-90.0),
        approach_terminal_xy=(-3.4, -16.19),
        region_x_min=-4.837246200843438,
        region_x_max=-2.65,
        region_y_min=-18.0,
        region_y_max=-11.674360360439811,
    )


def _measure(target, pose):
    return measure_alignment(
        target,
        x=pose[0],
        y=pose[1],
        yaw_rad=pose[2],
        speed_mps=0.0,
        stopped=True,
        stability=AlignmentStability(3, 0.0, 0.0, True),
    )


def _state(pose):
    return {
        "x": pose[0],
        "y": pose[1],
        "yaw_rad": pose[2],
        "speed": 0.0,
    }


@dataclass(frozen=True)
class _LegacyPlan:
    end: tuple
    intermediate: bool = False
    safety_contract: object = None
    continuation: object = None

    @property
    def end_pose(self):
        return self.end

    def to_metadata(self) -> dict:
        return {
            "phase": AlignmentPhase.REVERSE_ALIGN,
            "intermediate": self.intermediate,
        }


@dataclass(frozen=True)
class _Route:
    plan: object
    status: str = AlignmentRouteStatus.SELECTED
    reason: str = ""

    @property
    def ok(self) -> bool:
        return self.status == AlignmentRouteStatus.SELECTED


def _terminal_verified(target):
    def verify(measurement_candidate):
        return SimpleNamespace(
            completed=not terminal_pose_violations(
                target,
                measurement_candidate.x,
                measurement_candidate.y,
                measurement_candidate.yaw_rad,
            )
        )

    return verify


def _execution_for(plan_candidate):
    pose = plan_candidate.end_pose
    return {
        "status": "completed",
        "stop_reason": "distance_limit",
        "safety_stop": False,
        "phase_success": True,
        "stopped": True,
        "collision_count": 0,
        "travelled_m": float(plan_candidate.length_m),
        "sim_seconds": 10.0,
        "post_state": {
            "x": pose[0],
            "y": pose[1],
            "yaw_rad": pose[2],
            "speed": 0.0,
        },
    }


def test_cap25_overlimit_phase_and_heading_only_intermediate_still_refused():
    target = _target()
    initial = _measure(target, CAP25_P1)
    observed = _measure(target, CAP25_P2)
    assert observed.longitudinal_error_m == pytest.approx(1.2383, abs=1e-4)

    # The old CAP-25 phase endpoint (+1.2334 m longitudinal) has no explicit
    # intermediate contract and no validated continuation.
    legacy_plan = _LegacyPlan(OLD_P1_END)
    violations = plan_endpoint_admission_violations(
        target, legacy_plan, budget=AlignmentBudget()
    )
    assert any(
        "terminal_longitudinal_out_of_tolerance" in reason
        for reason in violations
    )
    # Even marking it intermediate cannot admit heading-only progress without
    # a safety contract and a complete terminal-feasible continuation.
    heading_only = _LegacyPlan(OLD_P1_END, intermediate=True)
    heading_only_violations = plan_endpoint_admission_violations(
        target, heading_only, budget=AlignmentBudget()
    )
    assert any(
        "intermediate_contract_missing" in reason
        for reason in heading_only_violations
    )

    preflight_calls = []
    execute_calls = []
    result = run_restage_phase_loop(
        target=target,
        initial_measurement=initial,
        budget=AlignmentBudget(max_rounds=2),
        max_rounds=2,
        verify_phase=lambda _m: SimpleNamespace(completed=False),
        plan_phase=lambda _m, _b, _r: _Route(plan=legacy_plan),
        preflight_phase=lambda p: preflight_calls.append(p) or {"ok": True},
        execute_phase=lambda p, r: execute_calls.append((p, r))
        or {"ok": True, "execution": _execution_for(legacy_plan)},
        measure_state=lambda: (
            observed,
            _state(CAP25_P2),
            [],
        ),
        phase_improved=lambda _p, _b, _a: (False, ()),
    )
    assert result.status == RESTAGE_LOOP_STOP
    assert "phase_plan_outside_terminal_tolerance" in (result.reason or "")
    assert "terminal_longitudinal_out_of_tolerance" in (result.reason or "")
    assert preflight_calls == []
    assert execute_calls == []


def test_intermediate_plan_requires_complete_terminal_continuation():
    target = _target()
    initial = _measure(target, SEQUENCE_START)
    route = plan_alignment_round(
        target, initial, budget=AlignmentBudget(max_rounds=4), round_index=1
    )
    assert route.ok
    plan = route.plan
    assert plan.phase == AlignmentPhase.REVERSE_ALIGN
    assert plan.intermediate is True
    assert plan_endpoint_admission_violations(
        target, plan, budget=AlignmentBudget(max_rounds=4)
    ) == ()
    assert plan_endpoint_admission_violations(
        target, plan
    ) == ()
    # Without a complete continuation contract the intermediate is refused.
    with pytest.raises(ValueError):
        replace(plan, continuation=None)
    # A continuation whose final phase is outside terminal tolerance is not a
    # valid convergence path.
    bad_phases = [dict(item) for item in plan.continuation["planned_phases"]]
    bad_end = list(bad_phases[-1]["end_pose"])
    bad_end[1] = target.reference_xy[1] - 0.50
    bad_phases[-1]["end_pose"] = bad_end
    bad_continuation = dict(plan.continuation)
    bad_continuation["planned_phases"] = bad_phases
    bad_continuation["final_pose"] = bad_end
    bad_plan = replace(plan, continuation=bad_continuation)
    bad_violations = plan_endpoint_admission_violations(
        target, bad_plan, budget=AlignmentBudget(max_rounds=4)
    )
    assert any("final_terminal" in reason for reason in bad_violations)
    assert any(
        "continuation_final" in reason for reason in bad_violations
    )


def test_validated_multiphase_restage_replans_from_fresh_pose_and_converges():
    target = _target()
    budget = AlignmentBudget(max_rounds=4)
    current_pose = {"pose": SEQUENCE_START}
    plans = []
    records = []
    observed_inputs = []

    def plan_phase(measurement_candidate, budget_candidate, round_index):
        observed_inputs.append((measurement_candidate, round_index))
        route = plan_alignment_round(
            target,
            measurement_candidate,
            budget=budget_candidate,
            round_index=round_index,
        )
        if route.ok:
            plans.append(route.plan)
        return route

    def preflight(plan_candidate):
        violations = validate_alignment_poses(target, plan_candidate.poses)
        admission = plan_endpoint_admission_violations(
            target, plan_candidate, budget=budget_candidate_holder[0]
        )
        return {
            "ok": not violations and not admission,
            "reasons": list(violations) + list(admission),
        }

    budget_candidate_holder = [budget]

    def execute(plan_candidate, _round_index):
        pose = plan_candidate.end_pose
        current_pose["pose"] = pose
        budget_candidate_holder[0] = budget_candidate_holder[0].record_round(
            float(plan_candidate.length_m)
        )
        return {
            "ok": True,
            "kernel": {},
            "execution": _execution_for(plan_candidate),
        }

    def measure():
        pose = current_pose["pose"]
        return (
            _measure(target, pose),
            _state(pose),
            [],
        )

    result = run_restage_phase_loop(
        target=target,
        initial_measurement=_measure(target, SEQUENCE_START),
        budget=budget,
        max_rounds=4,
        verify_phase=_terminal_verified(target),
        plan_phase=plan_phase,
        preflight_phase=preflight,
        execute_phase=execute,
        measure_state=measure,
        phase_improved=lambda p, b, a: alignment_round_improved(
            target, phase=p.phase, before=b, after=a
        ),
        on_phase=lambda record, _m, _s, _e: records.append(record),
    )

    assert result.status == RESTAGE_LOOP_COMPLETE
    assert result.executed_phase_count == 2
    assert [record["phase"] for record in records] == [
        AlignmentPhase.REVERSE_ALIGN,
        AlignmentPhase.FORWARD_TO_STAGING,
    ]
    first = plans[0]
    second = plans[-1]
    assert first.phase == AlignmentPhase.REVERSE_ALIGN
    assert first.intermediate is True
    assert first.safety_contract is not None
    assert first.safety_contract["ok"] is True
    assert first.safety_contract["terminal_tolerances_required"] is False
    assert terminal_pose_violations(target, *first.end_pose)
    assert first.continuation is not None
    assert first.continuation["ok"] is True
    assert second.phase == AlignmentPhase.FORWARD_TO_STAGING
    assert second.intermediate is False
    assert terminal_pose_violations(target, *second.end_pose) == ()
    # Round 2 was replanned from the fresh observed pose (round-1 endpoint),
    # not from the precomputed continuation plan alone.
    round_two_inputs = [
        item for item in observed_inputs if item[1] == 2
    ]
    assert round_two_inputs
    for measurement_candidate, _round in round_two_inputs:
        assert measurement_candidate.x == pytest.approx(
            first.end_pose[0], abs=1e-4
        )
        assert measurement_candidate.y == pytest.approx(
            first.end_pose[1], abs=1e-4
        )
    assert len(records) == 2
    assert records[0]["terminal_feasibility"]["ok"] is False
    assert records[0]["continuation"]["action"] == PHASE_ACTION_CONTINUE
    assert records[1]["terminal_feasibility"]["ok"] is True
    assert records[1]["continuation"]["action"] == PHASE_ACTION_COMPLETE
    final = result.final_measurement
    assert abs(final.longitudinal_error_m) <= target.tolerances.longitudinal_m
    assert abs(final.lateral_error_m) <= target.tolerances.lateral_m
    assert abs(final.heading_error_deg) <= target.tolerances.heading_deg


def test_fresh_observation_invalidates_planned_continuation():
    target = _target()
    budget = AlignmentBudget(max_rounds=4)
    invalid_pose = (-3.10, -14.89, math.radians(-90.0))
    executed = []
    records = []

    def plan_phase(measurement_candidate, budget_candidate, round_index):
        return plan_alignment_round(
            target,
            measurement_candidate,
            budget=budget_candidate,
            round_index=round_index,
        )

    def execute(plan_candidate, _round_index):
        executed.append(plan_candidate)
        return {
            "ok": True,
            "kernel": {},
            "execution": {
                "status": "completed",
                "stop_reason": "distance_limit",
                "safety_stop": False,
                "phase_success": True,
                "stopped": True,
                "collision_count": 0,
                "travelled_m": float(plan_candidate.length_m),
                "sim_seconds": 10.0,
                "post_state": {
                    "x": invalid_pose[0],
                    "y": invalid_pose[1],
                    "yaw_rad": invalid_pose[2],
                    "speed": 0.0,
                },
            },
        }

    result = run_restage_phase_loop(
        target=target,
        initial_measurement=_measure(target, SEQUENCE_START),
        budget=budget,
        max_rounds=4,
        verify_phase=_terminal_verified(target),
        plan_phase=plan_phase,
        preflight_phase=lambda p: {
            "ok": not validate_alignment_poses(target, p.poses),
            "reasons": list(validate_alignment_poses(target, p.poses)),
        },
        execute_phase=execute,
        measure_state=lambda: (
            _measure(target, invalid_pose),
            _state(invalid_pose),
            [],
        ),
        phase_improved=lambda p, b, a: alignment_round_improved(
            target, phase=p.phase, before=b, after=a
        ),
        on_phase=lambda record, _m, _s, _e: records.append(record),
    )

    assert len(executed) == 1
    assert executed[0].intermediate is True
    assert result.status == RESTAGE_LOOP_STOP
    assert "post_phase_outside_terminal_tolerance" in (result.reason or "")
    assert "no_validated_recovery_phase" in (result.reason or "")
    assert len(records) == 1
    assert records[0]["post_measurement"]["lateral_error_m"] == pytest.approx(
        0.30, abs=1e-3
    )
