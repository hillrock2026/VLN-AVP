"""CAP-18.03-08-06-01: Restage multi-phase execution lifecycle tests.

These tests exercise the production lifecycle module used by
``scripts/carla_cap07b03_align.py`` with injected plan/preflight/execute
callbacks, so the phase count, order, stop reason and Kernel-execute boundary
are asserted without CARLA.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Any

import pytest

from vln.carla.alignment_route import AlignmentRouteStatus
from vln.carla.alignment_scene import bay03_alignment_target
from vln.parking.alignment import (
    AlignmentBudget,
    AlignmentMeasurement,
    measure_alignment,
)
from vln.parking.restage_lifecycle import (
    PHASE_ACTION_COMPLETE,
    PHASE_ACTION_CONTINUE,
    PHASE_ACTION_STOP,
    RESTAGE_LOOP_COMPLETE,
    RESTAGE_LOOP_STOP,
    PhaseExecutionValidity,
    decide_phase_continuation,
    finalize_restage_recovery,
    run_restage_phase_loop,
    validate_phase_execution,
)

FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))


def _target():
    base = bay03_alignment_target(
        task_id="test-restage", obstacle_points=FAR_OBSTACLES
    )
    return replace(
        base,
        reference_xy=(-4.0, -16.8),
        reference_heading_rad=math.radians(-90.0),
        approach_terminal_xy=(-4.0, -16.8),
        region_x_min=-4.60,
        region_x_max=-3.40,
        region_y_min=-17.60,
        region_y_max=-16.00,
    )


def _measurement(target, pose=(-4.0, -16.8, math.radians(-90.0))):
    return measure_alignment(
        target,
        x=pose[0],
        y=pose[1],
        yaw_rad=pose[2],
        speed_mps=0.0,
        stopped=True,
    )


def _state(pose=(-4.0, -16.8, math.radians(-90.0))):
    return {
        "x": pose[0],
        "y": pose[1],
        "yaw_rad": pose[2],
        "speed": 0.0,
    }


def _execution(
    *,
    pose=(-4.0, -16.8, math.radians(-90.0)),
    stop_reason="distance_limit",
    safety_stop=False,
    collision_count=0,
    phase_success=True,
    stopped=True,
    travelled_m=0.30,
    include_post_state=True,
):
    execution = {
        "status": "completed",
        "stop_reason": stop_reason,
        "safety_stop": safety_stop,
        "phase_success": phase_success,
        "stopped": stopped,
        "collision_count": collision_count,
        "travelled_m": travelled_m,
        "sim_seconds": 10.0,
        "pre_state": {"x": pose[0], "y": pose[1], "speed": 0.0},
    }
    if include_post_state:
        execution["post_state"] = {
            "x": pose[0],
            "y": pose[1],
            "speed": 0.0,
        }
    return execution


@dataclass(frozen=True)
class _FakePlan:
    phase: str = "FORWARD_TO_STAGING"
    reverse: bool = False
    length_m: float = 0.30

    def to_metadata(self) -> dict:
        return {"phase": self.phase, "reverse": self.reverse}

    @property
    def end_pose(self):
        return (-4.0, -16.8, math.radians(-90.0))


@dataclass(frozen=True)
class _FakeRoute:
    status: str = AlignmentRouteStatus.SELECTED
    reason: str = ""
    plan: Any = _FakePlan()

    @property
    def ok(self) -> bool:
        return self.status == AlignmentRouteStatus.SELECTED


class _Verification:
    def __init__(self, completed: bool) -> None:
        self.completed = completed


def _validity(ok=True, reasons=()):
    return PhaseExecutionValidity(
        ok=ok,
        reasons=tuple(reasons),
        feedback_complete=True,
        stopped=True,
        safety_stop=False,
        collision_count=0,
    )


# ---------------------------------------------------------------------------
# Direct phase validity / decision tests
# ---------------------------------------------------------------------------


def test_phase_validity_rejects_safety_stop_and_collision():
    target = _target()
    before = AlignmentBudget(max_rounds=4)
    after = before.record_round(0.30)
    measurement = _measurement(target)

    safety = validate_phase_execution(
        execution=_execution(safety_stop=True, phase_success=False),
        actual_state=_state(),
        measurement=measurement,
        target=target,
        budget_before=before,
        budget_after=after,
    )
    assert safety.ok is False
    assert any("safety_stop" in reason for reason in safety.reasons)

    collision = validate_phase_execution(
        execution=_execution(collision_count=1, phase_success=False),
        actual_state=_state(),
        measurement=measurement,
        target=target,
        budget_before=before,
        budget_after=after,
    )
    assert collision.ok is False
    assert any("collision" in reason for reason in collision.reasons)


def test_phase_validity_rejects_incomplete_feedback_and_budget_overrun():
    target = _target()
    before = AlignmentBudget(max_rounds=4, max_total_distance_m=0.20)
    after = before.record_round(0.30)
    measurement = _measurement(target)

    incomplete = validate_phase_execution(
        execution=_execution(include_post_state=False),
        actual_state=_state(),
        measurement=measurement,
        target=target,
        budget_before=before,
        budget_after=after,
    )
    assert incomplete.ok is False
    assert incomplete.feedback_complete is False
    assert any("feedback_incomplete" in reason for reason in incomplete.reasons)
    assert any("budget_distance_overrun" in reason for reason in incomplete.reasons)


def test_improvement_false_continues_when_next_phase_is_valid():
    decision = decide_phase_continuation(
        phase_validity=_validity(),
        phase_improved=False,
        final_verified=False,
        next_phase_available=True,
        next_preflight_ok=True,
        budget_ok=True,
    )
    assert decision.action == PHASE_ACTION_CONTINUE
    assert decision.phase_improved is False
    assert decision.reasons == (
        "phase_improved_false_continue_for_next_phase",
    )


def test_improvement_false_stops_without_a_valid_next_phase():
    decision = decide_phase_continuation(
        phase_validity=_validity(),
        phase_improved=False,
        final_verified=False,
        next_phase_available=False,
        next_preflight_ok=False,
        budget_ok=True,
    )
    assert decision.action == PHASE_ACTION_STOP
    assert decision.reasons == ("no_next_phase_after_phase",)

    preflight_failed = decide_phase_continuation(
        phase_validity=_validity(),
        phase_improved=False,
        final_verified=False,
        next_phase_available=True,
        next_preflight_ok=False,
        budget_ok=True,
    )
    assert preflight_failed.action == PHASE_ACTION_STOP
    assert preflight_failed.reasons == ("next_phase_preflight_failed",)


# ---------------------------------------------------------------------------
# Loop call-sequence tests
# ---------------------------------------------------------------------------


class _Harness:
    def __init__(
        self,
        *,
        target,
        improvement_flags=(False, True),
        executions=None,
        plan_ok=True,
        preflight_ok=True,
        budget=None,
        complete_after_phases=2,
    ):
        self.target = target
        self.improvement_flags = list(improvement_flags)
        self.executions = executions
        self.plan_ok = plan_ok
        self.preflight_ok = preflight_ok
        self.budget = budget or AlignmentBudget(max_rounds=4)
        self.complete_after_phases = complete_after_phases
        self.execute_count = 0
        self.plan_count = 0
        self.preflight_count = 0
        self.verified = False
        self.records = []
        self.phases = []

    def verify(self, measurement):
        return _Verification(self.verified)

    def plan(self, measurement, budget, round_index):
        self.plan_count += 1
        if not self.plan_ok:
            return _FakeRoute(
                status=AlignmentRouteStatus.REFUSED_NO_PHASE,
                reason="test_refused",
                plan=None,
            )
        if len(self.phases) == 0:
            phase = "REVERSE_ALIGN"
        elif len(self.phases) == 1:
            phase = "FORWARD_TO_STAGING"
        else:
            phase = "FORWARD_TO_STAGING"
        plan = _FakePlan(phase=phase, reverse=phase == "REVERSE_ALIGN")
        return _FakeRoute(plan=plan)

    def preflight(self, plan):
        self.preflight_count += 1
        return {"ok": self.preflight_ok, "reasons": [] if self.preflight_ok else ["blocked"]}

    def execute(self, plan, round_index):
        self.execute_count += 1
        self.phases.append(plan.phase)
        index = self.execute_count - 1
        if self.executions is not None and index < len(self.executions):
            execution = self.executions[index]
        else:
            execution = _execution()
        self.verified = self.execute_count >= self.complete_after_phases
        return {"ok": True, "execution": execution, "kernel": {"request_id": f"r{round_index}"}}

    def measure(self):
        return (
            _measurement(self.target),
            _state(),
            [],
        )

    def improved(self, plan, before, after):
        if self.improvement_flags:
            flag = self.improvement_flags.pop(0)
        else:
            flag = True
        return flag, () if flag else ("post_phase_lateral_worsened",)

    def on_phase(self, record, after_measurement, after_state, execution):
        self.records.append(record)

    def run(self):
        return run_restage_phase_loop(
            target=self.target,
            initial_measurement=_measurement(self.target),
            budget=self.budget,
            max_rounds=4,
            verify_phase=self.verify,
            plan_phase=self.plan,
            preflight_phase=self.preflight,
            execute_phase=self.execute,
            measure_state=self.measure,
            phase_improved=self.improved,
            on_phase=self.on_phase,
        )


def test_case1_intermediate_improvement_false_allows_phase2():
    harness = _Harness(target=_target(), improvement_flags=(False, True))
    result = harness.run()

    assert result.status == RESTAGE_LOOP_COMPLETE
    assert result.executed_phase_count == 2
    assert harness.execute_count == 2
    assert harness.phases == ["REVERSE_ALIGN", "FORWARD_TO_STAGING"]
    first = harness.records[0]
    assert first["improvement"]["ok"] is False
    assert first["continuation"]["action"] == PHASE_ACTION_CONTINUE
    assert first["continuation"]["reasons"] == [
        "phase_improved_false_continue_for_next_phase"
    ]
    assert harness.records[1]["continuation"]["action"] == PHASE_ACTION_COMPLETE


def test_case2_safety_stop_prevents_phase2():
    target = _target()
    executions = [
        _execution(
            stop_reason="route_deviation",
            safety_stop=True,
            phase_success=False,
        )
    ]
    harness = _Harness(target=target, executions=executions)
    result = harness.run()

    assert result.status == RESTAGE_LOOP_STOP
    assert harness.execute_count == 1
    assert harness.phases == ["REVERSE_ALIGN"]
    assert "safety_stop" in (result.reason or "")


def test_case3_collision_prevents_phase2():
    target = _target()
    executions = [
        _execution(collision_count=1, phase_success=False)
    ]
    harness = _Harness(target=target, executions=executions)
    result = harness.run()

    assert result.status == RESTAGE_LOOP_STOP
    assert harness.execute_count == 1
    assert "collision" in (result.reason or "")


def test_case4_unavailable_next_phase_is_not_executed():
    target = _target()
    harness = _Harness(target=target, improvement_flags=(False,))
    harness.plan_ok = True
    # Let the first phase execute, then refuse the next-phase probe.
    original_plan = harness.plan
    calls = {"n": 0}

    def plan(measurement, budget, round_index):
        calls["n"] += 1
        if calls["n"] == 1:
            return original_plan(measurement, budget, round_index)
        harness.plan_count += 1
        return _FakeRoute(
            status=AlignmentRouteStatus.REFUSED_NO_PHASE,
            reason="next_start_invalid",
            plan=None,
        )

    harness.plan = plan
    result = harness.run()

    assert result.status == RESTAGE_LOOP_STOP
    assert harness.execute_count == 1
    assert result.reason == "no_next_phase_after_phase"


def test_case5_incomplete_feedback_prevents_phase2():
    target = _target()
    executions = [
        _execution(include_post_state=False)
    ]
    harness = _Harness(target=target, executions=executions)
    result = harness.run()

    assert result.status == RESTAGE_LOOP_STOP
    assert harness.execute_count == 1
    assert "feedback_incomplete" in (result.reason or "")


def test_case6_exhausted_budget_prevents_phase2():
    target = _target()
    harness = _Harness(
        target=target,
        improvement_flags=(True,),
        executions=[_execution(travelled_m=0.50)],
        budget=AlignmentBudget(max_rounds=4, max_total_distance_m=0.50),
    )
    result = harness.run()

    assert result.status == RESTAGE_LOOP_STOP
    assert harness.execute_count == 1
    assert result.reason == "budget_exhausted"


def test_case7_complete_two_phase_restage_can_authorize_recovery():
    harness = _Harness(target=_target(), improvement_flags=(True, True))
    result = harness.run()

    assert result.status == RESTAGE_LOOP_COMPLETE
    assert harness.execute_count == 2
    ok, reason = finalize_restage_recovery(
        loop_status=result.status,
        final_verification_completed=True,
        entry_feasibility_ok=True,
        stopped=True,
        collision_count=0,
    )
    assert ok is True
    assert reason is None


def test_run13_reverse_phase_continues_with_fresh_observed_pose():
    """CAP-18.03-08-27: a validated intermediate reverse phase continues only
    after re-planning from the freshly observed CARLA pose; the real sequence
    converges through a terminal-feasible final forward phase."""

    from vln.carla.alignment_control import alignment_round_improved
    from vln.carla.alignment_route import (
        plan_alignment_round,
        plan_endpoint_admission_violations,
        terminal_pose_violations,
        validate_alignment_poses,
    )

    base = bay03_alignment_target(
        task_id="run-13-replay", obstacle_points=FAR_OBSTACLES
    )
    target = replace(
        base,
        reference_xy=(-3.0734, -15.1693),
        reference_heading_rad=math.radians(-89.7109),
        approach_terminal_xy=(-3.0734, -15.1693),
        region_x_min=-4.8133,
        region_x_max=-2.3234,
        region_y_min=-18.0,
        region_y_max=-12.78,
    )
    initial = measure_alignment(
        target,
        x=-3.0424,
        y=-15.237,
        yaw_rad=math.radians(-63.7342),
        speed_mps=0.0,
        stopped=True,
    )
    current_pose = {
        "pose": (-3.0424, -15.237, math.radians(-63.7342)),
    }
    budget = AlignmentBudget(max_rounds=2)
    execute_count = {"n": 0}
    planned_plans = []
    records = []
    budgets = [budget]

    def verify(measurement_candidate):
        return _Verification(
            abs(measurement_candidate.longitudinal_error_m)
            <= target.tolerances.longitudinal_m
            and abs(measurement_candidate.lateral_error_m)
            <= target.tolerances.lateral_m
            and abs(measurement_candidate.heading_error_deg)
            <= target.tolerances.heading_deg
        )

    def plan(measurement_candidate, budget_candidate, round_index):
        planned_plans.append((measurement_candidate, round_index))
        return plan_alignment_round(
            target,
            measurement_candidate,
            budget=budget_candidate,
            round_index=round_index,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
        )

    def preflight(plan_candidate):
        violations = validate_alignment_poses(target, plan_candidate.poses)
        admission = plan_endpoint_admission_violations(
            target, plan_candidate, budget=budgets[0]
        )
        return {
            "ok": not violations and not admission,
            "reasons": list(violations) + list(admission),
        }

    def execute(plan_candidate, _round_index):
        execute_count["n"] += 1
        pose = plan_candidate.end_pose
        current_pose["pose"] = pose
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
                "pre_state": {
                    "x": pose[0],
                    "y": pose[1],
                    "speed": 0.0,
                },
                "post_state": {
                    "x": pose[0],
                    "y": pose[1],
                    "yaw_rad": pose[2],
                    "speed": 0.0,
                },
                "records": [],
            },
        }

    def measure():
        x, y, yaw = current_pose["pose"]
        return (
            measure_alignment(
                target,
                x=x,
                y=y,
                yaw_rad=yaw,
                speed_mps=0.0,
                stopped=True,
            ),
            {"x": x, "y": y, "yaw_rad": yaw, "speed": 0.0},
            [],
        )

    def improved(plan_candidate, before, after):
        return alignment_round_improved(
            target,
            phase=plan_candidate.phase,
            before=before,
            after=after,
        )

    def on_phase(record, _after_measurement, _after_state, _execution):
        records.append(record)
        budgets[0] = budgets[0].record_round(
            float(record["execution"]["travelled_m"])
        )

    result = run_restage_phase_loop(
        target=target,
        initial_measurement=initial,
        budget=budget,
        max_rounds=2,
        verify_phase=verify,
        plan_phase=plan,
        preflight_phase=preflight,
        execute_phase=execute,
        measure_state=measure,
        phase_improved=improved,
        on_phase=on_phase,
    )

    assert execute_count["n"] == 2
    assert result.status == RESTAGE_LOOP_COMPLETE
    assert len(planned_plans) >= 2
    first_measurement, first_round = planned_plans[0]
    second_measurement, second_round = planned_plans[1]
    assert first_round == 1 and second_round == 2
    assert len(records) == 2
    first_candidate = records[0]["plan"]
    second_candidate = records[1]["plan"]
    assert first_candidate["phase"] == "REVERSE_ALIGN"
    assert first_candidate["intermediate"] is True
    assert first_candidate["intermediate_safety_contract"]["ok"] is True
    assert first_candidate["continuation"]["ok"] is True
    assert records[0]["terminal_feasibility"]["ok"] is False
    assert records[0]["continuation"]["action"] == PHASE_ACTION_CONTINUE
    assert second_candidate["phase"] == "FORWARD_TO_STAGING"
    assert second_candidate["intermediate"] is False
    # The second phase was planned from the freshly observed pose, which is
    # exactly the first phase endpoint the execution reported.
    first_end = first_candidate["end_pose"]
    assert second_measurement.x == pytest.approx(first_end["x"], abs=2e-4)
    assert second_measurement.y == pytest.approx(first_end["y"], abs=2e-4)
    assert second_candidate["checks"]["terminal_tolerances_satisfied"] is True
    assert terminal_pose_violations(
        target,
        second_candidate["end_pose"]["x"],
        second_candidate["end_pose"]["y"],
        math.radians(second_candidate["end_pose"]["yaw_deg"]),
    ) == ()
    assert records[1]["continuation"]["action"] == PHASE_ACTION_COMPLETE
    assert result.final_verification.completed is True


def test_case8_two_phase_restage_does_not_imply_entry_feasible():
    harness = _Harness(target=_target(), improvement_flags=(True, True))
    result = harness.run()
    assert result.status == RESTAGE_LOOP_COMPLETE
    assert harness.execute_count == 2

    ok, reason = finalize_restage_recovery(
        loop_status=result.status,
        final_verification_completed=True,
        entry_feasibility_ok=False,
        stopped=True,
        collision_count=0,
    )
    assert ok is False
    assert reason == "entry_not_feasible_after_restage"