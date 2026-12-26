"""Offline tests for bounded Alignment -> Entry feasibility recovery.

The real failure poses are the historical CAP-10A-01 S4 and CAP-12-01-02 S6
stops.  They are inside the declared Alignment acceptance tolerances but the
production Entry route rejects their connector kink.
"""

from __future__ import annotations

import math

from vln.carla.alignment_route import validate_alignment_poses
from vln.carla.alignment_scene import bay03_alignment_target
from vln.parking.alignment import AlignmentBudget, measure_alignment
from vln.parking.entry_recovery import (
    EntryRecoveryStatus,
    RESTAGE_HEADING_OFFSETS_DEG,
    defer_post_approach_feasibility,
    evaluate_entry_start_feasibility,
    plan_restage,
)

_S4_POSE = (-3.882, -17.181, math.radians(-89.089))
_S6_POSE = (-4.072, -17.198, math.radians(-88.489))
_FEASIBLE_POSE = (-3.985, -17.148, math.radians(-91.234))


def _target():
    return bay03_alignment_target(task_id="test-entry-recovery")


def _measurement(target, pose):
    return measure_alignment(
        target,
        x=pose[0],
        y=pose[1],
        yaw_rad=pose[2],
        speed_mps=0.0,
        stopped=True,
    )


def _plan(pose, *, budget=None, target=None):
    target = target or _target()
    measurement = _measurement(target, pose)
    return plan_restage(
        target=target,
        measurement=measurement,
        budget=budget or AlignmentBudget(max_rounds=4),
        task_id="test-entry-recovery",
    )


def test_alignment_tolerances_accept_pose_that_entry_rejects():
    target = _target()
    measurement = _measurement(target, _S4_POSE)
    tolerance = target.tolerances

    assert abs(measurement.lateral_error_m) <= tolerance.lateral_m
    assert abs(measurement.heading_error_deg) <= tolerance.heading_deg
    assert abs(measurement.longitudinal_error_m) <= tolerance.longitudinal_m

    feasibility = evaluate_entry_start_feasibility(
        target=target, pose=_S4_POSE, task_id="test-entry-recovery"
    )
    assert not feasibility.ok
    assert feasibility.required_steer_deg > feasibility.max_steer_deg


def test_s4_historical_failure_is_detected_by_production_entry_route():
    feasibility = evaluate_entry_start_feasibility(
        target=_target(), pose=_S4_POSE, task_id="test-entry-recovery"
    )

    assert not feasibility.ok
    assert any(
        "required_steer_exceeds_limit:56.887" in reason
        for reason in feasibility.reasons
    )


def test_s6_historical_failure_is_detected_by_production_entry_route():
    feasibility = evaluate_entry_start_feasibility(
        target=_target(), pose=_S6_POSE, task_id="test-entry-recovery"
    )

    assert not feasibility.ok
    assert any(
        "required_steer_exceeds_limit:52.698" in reason
        for reason in feasibility.reasons
    )


def test_feasible_pose_needs_no_restage():
    plan = _plan(_FEASIBLE_POSE)

    assert plan.status == EntryRecoveryStatus.NOT_NEEDED
    assert not plan.phases
    assert plan.predicted_entry_feasibility is not None
    assert plan.predicted_entry_feasibility.ok


def test_s4_restage_selects_a_bounded_two_phase_plan():
    target = _target()
    plan = _plan(_S4_POSE, target=target)

    assert plan.status == EntryRecoveryStatus.SELECTED, plan.reason
    assert [phase.phase for phase in plan.phases] == [
        "REVERSE_ALIGN",
        "FORWARD_TO_STAGING",
    ]
    assert plan.offset_deg is not None
    assert abs(plan.offset_deg) in RESTAGE_HEADING_OFFSETS_DEG
    assert plan.predicted_entry_feasibility is not None
    assert plan.predicted_entry_feasibility.ok
    assert not plan.path_violations

    combined = plan.phases[0].poses + plan.phases[1].poses[1:]
    assert not validate_alignment_poses(target, combined)
    final = _measurement(target, plan.predicted_end_pose)
    assert abs(final.lateral_error_m) <= target.tolerances.lateral_m
    assert abs(final.heading_error_deg) <= target.tolerances.heading_deg
    assert abs(final.longitudinal_error_m) <= target.tolerances.longitudinal_m


def test_s6_restage_selects_a_bounded_two_phase_plan():
    plan = _plan(_S6_POSE)

    assert plan.status == EntryRecoveryStatus.SELECTED, plan.reason
    assert plan.predicted_entry_feasibility is not None
    assert plan.predicted_entry_feasibility.ok
    assert plan.offset_deg is not None
    assert plan.offset_deg < 0.0


def test_restage_execution_plan_respects_the_bounded_phase_distance():
    target = _target()
    measurement = _measurement(target, _S4_POSE)
    plan = _plan(_S4_POSE, target=target)

    assert plan.ok
    for phase in plan.phases:
        alignment_plan = phase.to_alignment_plan(
            round_index=1, before=measurement
        )
        assert alignment_plan.max_distance_m == phase.max_distance_m
        assert alignment_plan.length_m <= alignment_plan.max_distance_m
        assert alignment_plan.end_pose == phase.end_pose


def test_restage_phases_respect_the_existing_budget():
    budget = AlignmentBudget(max_rounds=4)
    plan = _plan(_S4_POSE, budget=budget)

    assert plan.ok
    for phase in plan.phases:
        assert phase.length_m <= phase.max_distance_m
        assert phase.max_distance_m <= budget.max_phase_distance_m + 1e-9


def test_restage_requires_two_bounded_phases():
    plan = _plan(_S4_POSE, budget=AlignmentBudget(max_rounds=1))

    assert plan.status == EntryRecoveryStatus.NO_FEASIBLE_RESTAGE
    assert "two bounded phases" in plan.reason
    assert not plan.phases


def test_outside_region_pose_has_no_feasible_restage():
    plan = _plan((-3.0, -17.0, math.radians(-90.0)))

    assert plan.status == EntryRecoveryStatus.NO_FEASIBLE_RESTAGE
    assert not plan.phases
    assert plan.rejected_offsets


def test_restage_is_deterministic():
    first = _plan(_S4_POSE).to_metadata()
    second = _plan(_S4_POSE).to_metadata()

    assert first == second


def test_post_approach_failure_is_deferrable_only_inside_the_alignment_envelope():
    assert defer_post_approach_feasibility(
        "ALREADY_ALIGNED",
        {"inside_allowed_region": True, "reference_inside_bay": False},
    )
    assert defer_post_approach_feasibility(
        "CORRECTIVE_PHASE",
        {"inside_allowed_region": True, "reference_inside_bay": False},
    )
    assert not defer_post_approach_feasibility(
        "ALREADY_ALIGNED",
        {"inside_allowed_region": False, "reference_inside_bay": False},
    )
    assert not defer_post_approach_feasibility(
        "ALREADY_ALIGNED",
        {"inside_allowed_region": True, "reference_inside_bay": True},
    )
    assert not defer_post_approach_feasibility("REFUSED_REGION", {})
    assert not defer_post_approach_feasibility("ALREADY_ALIGNED", None)


def test_restage_does_not_mutate_inputs():
    target = _target()
    measurement = _measurement(target, _S4_POSE)
    budget = AlignmentBudget(max_rounds=4)
    before_target = target.to_metadata()
    before_budget = budget.to_metadata()
    before_measurement = measurement.to_metadata()

    plan_restage(
        target=target,
        measurement=measurement,
        budget=budget,
        task_id="test-entry-recovery",
    )

    assert target.to_metadata() == before_target
    assert budget.to_metadata() == before_budget
    assert measurement.to_metadata() == before_measurement
