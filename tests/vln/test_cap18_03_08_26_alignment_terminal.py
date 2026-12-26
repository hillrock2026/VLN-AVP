"""CAP-18.03-08-26 regression tests: terminal feasibility and Lateral endpoint."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from types import SimpleNamespace

import pytest

from vln.carla.alignment_control import alignment_round_improved
from vln.carla.alignment_lateral import plan_lateral_correction
from vln.carla.alignment_route import (
    ALIGNMENT_ENDPOINT_SEARCH_STEP_M,
    ALIGNMENT_STEP_M,
    AlignmentPhase,
    AlignmentRouteStatus,
    plan_alignment_round,
    terminal_pose_violations,
    validate_alignment_poses,
)
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.north_w6_connector_search import Pose2D, line_primitive
from vln.carla.reposition_maneuvers import (
    RepositionCandidate,
    RepositionManeuver,
    RepositionPlan,
    sample_maneuver,
)
from vln.parking.alignment import (
    AlignmentBudget,
    AlignmentStability,
    measure_alignment,
)
from vln.parking.restage_lifecycle import (
    PHASE_ACTION_CONTINUE,
    PHASE_ACTION_STOP,
    RESTAGE_LOOP_STOP,
    decide_phase_continuation,
    run_restage_phase_loop,
    validate_phase_execution,
)

FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
CAP25_P1 = (-3.4347, -16.2564, math.radians(-86.9262))
CAP25_P2 = (-3.524, -14.9517, math.radians(-89.0981))
# Old CAP-25 phase-1 plan endpoint: predicted longitudinal +1.2334 m.
OLD_P1_END = (-3.4487, -14.9566, math.radians(-89.9748))
# Old CAP-25 phase-2 plan endpoint: predicted longitudinal +1.7621 m.
OLD_P2_END = (-3.5366, -14.4279, math.radians(-89.2994))


def _cap25_target():
    base = bay03_alignment_target(
        task_id="cap18-03-08-26", obstacle_points=FAR_OBSTACLES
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


def _execution_for(pose):
    return {
        "status": "completed",
        "stop_reason": "distance_limit",
        "safety_stop": False,
        "phase_success": True,
        "stopped": True,
        "collision_count": 0,
        "travelled_m": 0.30,
        "sim_seconds": 5.0,
        "post_state": {
            "x": pose[0],
            "y": pose[1],
            "yaw_rad": pose[2],
            "speed": 0.0,
        },
    }


@dataclass(frozen=True)
class _FakePlan:
    phase: str
    reverse: bool
    end: tuple
    length_m: float = 0.30

    @property
    def end_pose(self):
        return self.end

    def to_metadata(self) -> dict:
        return {"phase": self.phase, "reverse": self.reverse}


@dataclass(frozen=True)
class _FakeRoute:
    status: str = AlignmentRouteStatus.SELECTED
    reason: str = ""
    plan: object = None

    @property
    def ok(self) -> bool:
        return self.status == AlignmentRouteStatus.SELECTED


def test_cap25_phase1_infeasible_reverse_endpoint_is_rejected_before_kernel():
    target = _cap25_target()
    measurement = _measure(target, CAP25_P1)

    # The planner now finds the narrow feasible terminal interval and never
    # selects the old +1.2334 m endpoint.
    route = plan_alignment_round(
        target, measurement, budget=AlignmentBudget(), round_index=1
    )
    assert route.status == AlignmentRouteStatus.SELECTED, route.reason
    assert route.plan.phase == AlignmentPhase.REVERSE_ALIGN
    assert (
        abs(route.plan.checks["longitudinal_after_m"])
        <= target.tolerances.longitudinal_m
    )
    assert route.plan.length_m < 0.5
    assert terminal_pose_violations(target, *OLD_P1_END)

    # Even an executable-looking legacy plan is refused by the progression
    # gate before preflight/execute callbacks are reached.
    execute_calls = []
    old_plan = _FakePlan(AlignmentPhase.REVERSE_ALIGN, True, OLD_P1_END)
    result = run_restage_phase_loop(
        target=target,
        initial_measurement=measurement,
        budget=AlignmentBudget(max_rounds=2),
        max_rounds=2,
        verify_phase=lambda _m: SimpleNamespace(completed=False),
        plan_phase=lambda _m, _b, _r: _FakeRoute(plan=old_plan),
        preflight_phase=lambda _p: {"ok": True},
        execute_phase=lambda p, r: execute_calls.append((p, r))
        or {"ok": True, "execution": _execution_for(CAP25_P1)},
        measure_state=lambda: (
            _measure(target, CAP25_P1),
            _state(CAP25_P1),
            [],
        ),
        phase_improved=lambda _p, _b, _a: (False, ()),
    )
    assert result.status == RESTAGE_LOOP_STOP
    assert "phase_plan_outside_terminal_tolerance" in (result.reason or "")
    assert "terminal_longitudinal_out_of_tolerance" in (result.reason or "")
    assert execute_calls == []


def test_cap25_phase2_observed_outside_tolerance_blocks_ordinary_phase():
    target = _cap25_target()
    before = _measure(target, CAP25_P1)
    observed = _measure(target, CAP25_P2)
    assert observed.longitudinal_error_m == pytest.approx(1.2383, abs=1e-4)
    assert terminal_pose_violations(target, *OLD_P2_END) != ()

    # The fresh planner never selects the old +1.7621 m reverse endpoint; it
    # may only choose a terminal-feasible alternative phase.
    route = plan_alignment_round(
        target, observed, budget=AlignmentBudget(), round_index=2
    )
    assert not (
        route.ok
        and abs(route.plan.checks["longitudinal_after_m"])
        > target.tolerances.longitudinal_m
    )
    if route.ok:
        assert route.plan.phase == AlignmentPhase.FORWARD_TO_STAGING
        assert (
            abs(route.plan.checks["longitudinal_after_m"])
            <= target.tolerances.longitudinal_m
        )

    plans = iter(
        [
            _FakeRoute(
                plan=_FakePlan(
                    AlignmentPhase.FORWARD_TO_STAGING,
                    False,
                    (-3.4, -16.19, math.radians(-90.0)),
                )
            ),
            _FakeRoute(
                plan=_FakePlan(
                    AlignmentPhase.REVERSE_ALIGN, True, OLD_P2_END
                )
            ),
        ]
    )
    executed = []
    records = []
    result = run_restage_phase_loop(
        target=target,
        initial_measurement=before,
        budget=AlignmentBudget(max_rounds=3),
        max_rounds=3,
        verify_phase=lambda _m: SimpleNamespace(completed=False),
        plan_phase=lambda _m, _b, _r: next(plans),
        preflight_phase=lambda _p: {"ok": True},
        execute_phase=lambda p, r: executed.append(p.phase)
        or {"ok": True, "execution": _execution_for(CAP25_P2)},
        measure_state=lambda: (
            observed,
            _state(CAP25_P2),
            [],
        ),
        phase_improved=lambda p, b, a: alignment_round_improved(
            target, phase=p.phase, before=b, after=a
        ),
        on_phase=lambda record, _m, _s, _e: records.append(record),
    )
    assert executed == [AlignmentPhase.FORWARD_TO_STAGING]
    assert result.status == RESTAGE_LOOP_STOP
    assert "post_phase_outside_terminal_tolerance" in (result.reason or "")
    assert "terminal_longitudinal_out_of_tolerance:1.2383" in (
        result.reason or ""
    )
    assert len(records) == 1
    assert records[0]["terminal_feasibility"]["ok"] is False
    assert records[0]["improvement"]["ok"] is False
    assert any(
        "terminal_longitudinal_out_of_tolerance" in reason
        for reason in records[0]["improvement"]["reasons"]
    )


def test_reverse_infeasible_forward_recovery_can_be_selected():
    target = _cap25_target()
    measurement = _measure(target, CAP25_P2)
    route = plan_alignment_round(
        target, measurement, budget=AlignmentBudget(), round_index=2
    )
    assert route.status == AlignmentRouteStatus.SELECTED, route.reason
    assert route.plan.phase == AlignmentPhase.FORWARD_TO_STAGING
    end = route.plan.end_pose
    assert terminal_pose_violations(target, *end) == ()
    assert not validate_alignment_poses(target, route.plan.poses)


def test_staging_line_crossing_and_boundary_clearance_remain_rejected():
    target = _cap25_target()
    crossing = validate_alignment_poses(
        target,
        [(-3.4, target.reference_xy[1] - 0.20, math.radians(-90.0))],
    )
    assert "pose_0_south_of_staging_line" in crossing

    # Move the bay boundary so the whole path violates the 0.10 m clearance.
    tight = replace(
        target,
        bay_polygon=(
            (-5.0, -18.0),
            (-4.45, -18.0),
            (-4.45, -16.0),
            (-5.0, -16.0),
        ),
    )
    route = plan_alignment_round(
        tight,
        _measure(tight, CAP25_P1),
        budget=AlignmentBudget(),
        round_index=1,
    )
    assert route.status == AlignmentRouteStatus.REFUSED_CLEARANCE
    assert "boundary_clearance" in route.reason
    assert not route.ok


def test_genuinely_feasible_endpoint_within_all_tolerances_is_executable():
    target = _cap25_target()
    measurement = _measure(target, CAP25_P1)
    route = plan_alignment_round(
        target, measurement, budget=AlignmentBudget(), round_index=1
    )
    assert route.status == AlignmentRouteStatus.SELECTED, route.reason
    plan = route.plan
    end = plan.end_pose
    assert terminal_pose_violations(target, *end) == ()
    measurement_after = _measure(target, end)
    assert abs(measurement_after.longitudinal_error_m) <= (
        target.tolerances.longitudinal_m
    )
    assert abs(measurement_after.lateral_error_m) <= target.tolerances.lateral_m
    assert abs(measurement_after.heading_error_deg) <= (
        target.tolerances.heading_deg
    )
    assert not validate_alignment_poses(target, plan.poses)


def test_narrow_reverse_feasible_interval_is_not_skipped():
    target = _cap25_target()
    measurement = _measure(target, CAP25_P1)
    assert ALIGNMENT_ENDPOINT_SEARCH_STEP_M < ALIGNMENT_STEP_M
    route = plan_alignment_round(
        target, measurement, budget=AlignmentBudget(), round_index=1
    )
    assert route.status == AlignmentRouteStatus.SELECTED, route.reason
    plan = route.plan
    assert plan.phase == AlignmentPhase.REVERSE_ALIGN
    # The feasible terminal interval (about 0.025 m wide) is narrower than the
    # 0.05 m path integration step; the fine search must still land inside it.
    assert 0.08 < plan.length_m < 0.20
    end = plan.end_pose
    assert terminal_pose_violations(target, *end) == ()

    # At the legacy 0.05 m sampling none of the grid samples satisfy all
    # terminal tolerances, proving the fine endpoint search did the work.
    from vln.carla.alignment_route import (
        _heading_error_rad,
        _lateral_error_m,
        _longitudinal_error_m,
        _reverse_step,
    )

    x, y, yaw = CAP25_P1
    grid_endpoints = []
    travelled = 0.0
    while travelled < 1.30 - 1e-9:
        step = min(ALIGNMENT_STEP_M, 1.30 - travelled)
        x, y, yaw = _reverse_step(target, x, y, yaw, step)
        travelled += step
        if (
            abs(_longitudinal_error_m(target, x, y))
            <= target.tolerances.longitudinal_m
            and abs(_lateral_error_m(target, x, y))
            <= target.tolerances.lateral_m
            and abs(math.degrees(_heading_error_rad(target, yaw)))
            <= target.tolerances.heading_deg
        ):
            grid_endpoints.append((travelled, x, y, yaw))
    assert grid_endpoints == []


def test_lateral_prediction_uses_selected_maneuver_endpoint_not_goal(
    monkeypatch,
):
    import vln.carla.alignment_lateral as lateral_module

    target = replace(
        _cap25_target(),
        reference_xy=(-3.4, -16.19),
        reference_heading_rad=math.radians(-90.0),
        approach_terminal_xy=(-3.4, -16.19),
    )
    start = (-3.10, -16.19, math.radians(-88.5))
    measurement = _measure(target, start)

    def fake_plan_reposition(**kwargs):
        start_pose = tuple(kwargs["start_pose"])
        goal_pose = tuple(kwargs["goal_pose"])
        primitive = line_primitive(Pose2D(*start_pose), 0.20)
        end = primitive.end
        maneuver = RepositionManeuver(
            maneuver_id="test-straight",
            topology="FORWARD_STRAIGHT",
            start_pose=start_pose,
            goal_pose=goal_pose,
            primitives=(primitive,),
            points=((start_pose[0], start_pose[1]), (end.x, end.y)),
            directions=("FORWARD",),
            gear_sequence=("FORWARD",),
        )
        candidate = RepositionCandidate(
            maneuver=maneuver,
            feasible=True,
            reasons=(),
            reason_code=None,
            required_steer_deg=1.0,
            min_radius_m=None,
            min_obstacle_clearance_m=1.0,
            min_boundary_clearance_m=1.0,
            endpoint_position_error_m=0.0,
            endpoint_heading_error_deg=1.5,
            total_budget_m=0.20,
            remaining_budget_m=5.0,
        )
        return RepositionPlan(
            status="FEASIBLE",
            reasons=(),
            selected=candidate,
            candidates=(candidate,),
            checked=1,
        )

    monkeypatch.setattr(
        lateral_module, "plan_reposition", fake_plan_reposition
    )
    plan = plan_lateral_correction(
        target=target,
        measurement=measurement,
        budget_remaining_m=6.0,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=target.bay_polygon,
        telemetry={"evidence_valid": True, "support_envelope_deg": 31.99},
    )
    assert plan.ok, plan.reason
    maneuver = plan.reposition_plan.selected.maneuver
    terminal = sample_maneuver(maneuver)[-1]
    expected = _measure(
        target,
        (float(terminal[1]), float(terminal[2]), float(terminal[3])),
    )
    predicted = plan.predicted_errors
    assert predicted["source"] == "selected_maneuver_sampled_endpoint"
    assert predicted["lateral_error_m"] == pytest.approx(
        expected.lateral_error_m
    )
    assert predicted["heading_error_deg"] == pytest.approx(
        expected.heading_error_deg
    )
    assert predicted["longitudinal_error_m"] == pytest.approx(
        expected.longitudinal_error_m
    )
    goal_measurement = _measure(target, plan.goal_pose)
    assert abs(predicted["heading_error_deg"]) > 1.0
    assert abs(
        predicted["heading_error_deg"] - goal_measurement.heading_error_deg
    ) > 1.0
    structural = predicted["structural_maneuver_endpoint_error"]
    assert structural["heading_error_deg"] == pytest.approx(
        expected.heading_error_deg
    )
    assert predicted["expected_tracking_error"] is None


def test_post_execution_progression_uses_fresh_pose_not_heading_only():
    target = _cap25_target()
    initial = _measure(target, CAP25_P1)
    fresh_pose = CAP25_P2
    observed = _measure(target, fresh_pose)
    assert observed.heading_error_deg == pytest.approx(0.9019, abs=1e-3)
    assert observed.longitudinal_error_m == pytest.approx(1.2383, abs=1e-4)

    verify_inputs = []
    records = []

    def verify_phase(measurement_candidate):
        verify_inputs.append(measurement_candidate)
        # Even an over-optimistic verification result must not mark a pose
        # outside terminal tolerance as complete Alignment.
        return SimpleNamespace(
            completed=measurement_candidate.longitudinal_error_m > 1.0
        )

    plans = iter(
        [
            _FakeRoute(
                plan=_FakePlan(
                    AlignmentPhase.REVERSE_ALIGN,
                    True,
                    (-3.4, -16.19, math.radians(-90.0)),
                )
            ),
            _FakeRoute(
                status=AlignmentRouteStatus.REFUSED_TERMINAL,
                reason="no_valid_recovery",
                plan=None,
            ),
        ]
    )
    result = run_restage_phase_loop(
        target=target,
        initial_measurement=initial,
        budget=AlignmentBudget(max_rounds=3),
        max_rounds=3,
        verify_phase=verify_phase,
        plan_phase=lambda _m, _b, _r: next(plans),
        preflight_phase=lambda _p: {"ok": True},
        execute_phase=lambda _p, _r: {
            "ok": True,
            "execution": _execution_for(fresh_pose),
        },
        measure_state=lambda: (
            observed,
            _state(fresh_pose),
            [],
        ),
        phase_improved=lambda p, b, a: alignment_round_improved(
            target, phase=p.phase, before=b, after=a
        ),
        on_phase=lambda record, _m, _s, _e: records.append(record),
    )
    assert result.status == RESTAGE_LOOP_STOP
    assert "post_phase_outside_terminal_tolerance" in (result.reason or "")
    assert "terminal_longitudinal_out_of_tolerance:1.2383" in (
        result.reason or ""
    )
    assert len(records) == 1
    record = records[0]
    assert record["terminal_feasibility"]["measurement_source"] == (
        "fresh_observed_pose"
    )
    assert record["post_measurement"]["longitudinal_error_m"] == pytest.approx(
        1.2383, abs=1e-4
    )
    assert record["post_measurement"]["heading_error_deg"] == pytest.approx(
        0.9019, abs=1e-3
    )
    # The fresh measurement (not the planned endpoint) reached verification.
    assert any(
        item.longitudinal_error_m == pytest.approx(1.2383, abs=1e-4)
        for item in verify_inputs
    )

    budget_before = AlignmentBudget(max_rounds=4)
    budget_after = budget_before.record_round(0.30)
    validity = validate_phase_execution(
        execution=_execution_for(fresh_pose),
        actual_state=_state(fresh_pose),
        measurement=observed,
        target=target,
        budget_before=budget_before,
        budget_after=budget_after,
    )
    assert validity.ok is False
    assert validity.terminal_only_failure is True
    assert validity.terminal_feasible is False
    assert any(
        "terminal_longitudinal_out_of_tolerance" in reason
        for reason in validity.terminal_reasons
    )
    stop_decision = decide_phase_continuation(
        phase_validity=validity,
        phase_improved=True,
        final_verified=True,
        next_phase_available=True,
        next_preflight_ok=True,
        budget_ok=True,
    )
    assert stop_decision.action == PHASE_ACTION_STOP
    assert "post_phase_outside_terminal_tolerance" in stop_decision.reasons
    recovery_decision = decide_phase_continuation(
        phase_validity=validity,
        phase_improved=True,
        final_verified=False,
        next_phase_available=True,
        next_preflight_ok=True,
        budget_ok=True,
        recovery_phase_validated=True,
    )
    assert recovery_decision.action == PHASE_ACTION_CONTINUE
    assert recovery_decision.recovery_phase_validated is True
