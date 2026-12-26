"""Boundary-margin-aware Pose Refinement recovery tests.

The real CAP-12-02-01 Entry final pose has configured-footprint clearance
0.052 m but real CARLA bounding-box clearance 0.051 m. These tests reproduce
that 1 mm model delta and prove that a corrective refinement is allowed only
when the real boundary is within the measured model delta and the planned
endpoint reaches the evidence-based margin target.
"""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from vln.carla.parking_verdict import BAY03_CENTER, BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.refinement_plan import (
    measure_real_bbox_clearance,
    plan_refinement_path,
)
from vln.parking.refinement import (
    BoundaryMarginPolicy,
    RefinementBudget,
    RefinementStage,
    RefinementStability,
    RefinementTolerances,
    authorize_refinement,
    boundary_recovery_gate,
    consume_refinement_authorization,
    generate_candidates,
    measure_refinement,
    no_safe_refinement_result,
    verify_phase_refinement,
    verify_refinement,
)

NOW = "2026-11-09T07:00:00+00:00"
ENTRY_COMPLETION_ID = "e" * 64
ENTRY_AUTH_ID = "a" * 64
BAY = tuple((float(x), float(y)) for x, y in BAY03_POLYGON)
CENTER = (float(BAY03_CENTER[0]), float(BAY03_CENTER[1]))

#: Real CARLA bounding box measured in the CAP-12-02-01 r4 run.
REAL_BBOX = {
    "half_length": 2.503021717071533,
    "half_width": 0.9404758214950562,
    "bbox_offset_x": -0.00623817415907979,
    "bbox_offset_y": 0.0,
    "clearance_m": 0.051,
}


def _policy() -> BoundaryMarginPolicy:
    return BoundaryMarginPolicy(
        minimum_clearance_m=0.052,
        model_delta_m=0.001,
        control_step_m=0.005,
        execution_residual_m=0.032,
        measurement_resolution_m=0.001,
    )


def _measure(
    x=-9.4857,
    y=-21.2494,
    yaw_deg=-176.5459,
    *,
    collision=0,
):
    return measure_refinement(
        x=x,
        y=y,
        yaw_rad=math.radians(yaw_deg),
        speed_mps=0.0,
        stopped=True,
        center=CENTER,
        bay_heading_rad=math.pi,
        bay_polygon=BAY,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        stability=RefinementStability(5, 0.0, 0.0, True),
        collision_count=collision,
    )


def _effective_tolerances(policy=None):
    policy = policy or _policy()
    return RefinementTolerances(
        target_boundary_clearance_m=max(
            RefinementTolerances().target_boundary_clearance_m,
            policy.target_clearance_m,
        )
    )


def _selection(current=None, *, tolerances=None):
    current = current or _measure()
    return generate_candidates(
        current_x=current.x,
        current_y=current.y,
        current_heading_rad=current.yaw_rad,
        center=CENTER,
        bay_heading_rad=math.pi,
        bay_polygon=BAY,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=tolerances or _effective_tolerances(),
    )


def _plan(current=None, *, real_bbox=None, policy=None, tolerances=None):
    current = current or _measure()
    policy = policy or _policy()
    tolerances = tolerances or _effective_tolerances(policy)
    selection = _selection(current, tolerances=tolerances)
    assert selection.ok, selection.reasons
    return plan_refinement_path(
        current,
        selection.selected,
        bay_polygon=BAY,
        bay_center=CENTER,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=tolerances,
        real_bbox=REAL_BBOX if real_bbox is None else real_bbox,
        boundary_policy=policy,
    )


def _authorized(plan, current=None):
    current = current or _measure()
    authorization = authorize_refinement(
        task_id="cap07b-05",
        bay_id="bay03",
        slot_node_id="park_slot",
        entry_completion_id=ENTRY_COMPLETION_ID,
        entry_authorization_id=ENTRY_AUTH_ID,
        start_pose=(current.x, current.y, current.yaw_rad),
        target_pose=(plan.target.x, plan.target.y, plan.target.heading_rad),
        plan_hash=plan.plan_hash,
        tolerances=_effective_tolerances(),
        budget=RefinementBudget(),
        now=NOW,
    )
    return consume_refinement_authorization(
        authorization,
        task_id="cap07b-05",
        bay_id="bay03",
        slot_node_id="park_slot",
        entry_completion_id=ENTRY_COMPLETION_ID,
        plan_hash=plan.plan_hash,
        now=NOW,
    )


def _phase_verify(
    authorization,
    plan,
    measurement,
    *,
    real_clearance,
    guard_floor=0.050,
    margin_target=0.091,
):
    return verify_phase_refinement(
        task_id="cap07b-05",
        bay_id="bay03",
        slot_node_id="park_slot",
        entry_completion_id=ENTRY_COMPLETION_ID,
        plan_hash=plan.plan_hash,
        authorization=authorization,
        measurement=measurement,
        tolerances=_effective_tolerances(),
        phase_real_clearance_m=real_clearance,
        phase_guard_floor_m=guard_floor,
        boundary_margin_target_m=margin_target,
        now=NOW,
    )


def _verify(
    authorization,
    plan,
    measurement,
    *,
    real_clearance,
    minimum=0.052,
    margin_target=0.091,
):
    return verify_refinement(
        task_id="cap07b-05",
        bay_id="bay03",
        slot_node_id="park_slot",
        entry_completion_id=ENTRY_COMPLETION_ID,
        plan_hash=plan.plan_hash,
        authorization=authorization,
        measurement=measurement,
        tolerances=_effective_tolerances(),
        real_boundary_clearance_m=real_clearance,
        minimum_boundary_clearance_m=minimum,
        boundary_margin_target_m=margin_target,
        now=NOW,
    )


def test_margin_policy_is_the_sum_of_measured_evidence():
    policy = _policy()

    assert policy.margin_m == pytest.approx(0.039)
    assert policy.target_clearance_m == pytest.approx(0.091)
    metadata = policy.to_metadata()
    assert metadata["margin_m"] == pytest.approx(0.039)
    assert metadata["target_clearance_m"] == pytest.approx(0.091)
    assert "minimum_clearance_m" in metadata["formula"]


def test_real_bbox_clearance_reproduces_the_one_millimetre_delta():
    configured = _measure()
    real = measure_real_bbox_clearance(
        x=configured.x,
        y=configured.y,
        yaw_rad=configured.yaw_rad,
        half_length=REAL_BBOX["half_length"],
        half_width=REAL_BBOX["half_width"],
        bbox_offset_x=REAL_BBOX["bbox_offset_x"],
        bbox_offset_y=REAL_BBOX["bbox_offset_y"],
        bay_polygon=BAY,
    )

    assert configured.boundary_clearance_m == pytest.approx(0.052, abs=1e-3)
    assert real["clearance_m"] == pytest.approx(0.051, abs=1e-3)
    assert real["footprint_inside_bay"] is True
    assert configured.boundary_clearance_m - real["clearance_m"] == pytest.approx(
        0.001, abs=5e-4
    )


def test_gate_allows_model_delta_shortfall_with_a_guard_floor():
    gate = boundary_recovery_gate(0.051, _policy())

    assert gate.allowed
    assert gate.guard_floor_m == pytest.approx(0.050)
    assert gate.reason == "real_boundary_within_model_delta"


def test_gate_rejects_a_real_shortfall_larger_than_the_model_delta():
    gate = boundary_recovery_gate(0.045, _policy())

    assert not gate.allowed
    assert gate.guard_floor_m is None
    assert "more_than_model_delta" in gate.reason


def test_gate_rejects_unreadable_real_clearance():
    gate = boundary_recovery_gate(None, _policy())

    assert not gate.allowed
    assert gate.reason == "real_boundary_unreadable"


def test_margin_aware_plan_reaches_the_real_boundary_target():
    # Zero execution residual keeps this endpoint-margin regression on the
    # pre-AB-02-02-10-03 behavior: with a residual the trajectory-level floor
    # (0.05 + residual) rejects every candidate from this recorded 0.051 m
    # bay03 pose (pinned in test_ab02_02_10_03_trajectory_residual_floor).
    policy = replace(_policy(), execution_residual_m=0.0)
    plan = _plan(policy=policy)

    assert plan.ok, plan.reasons
    assert plan.recovery_mode
    assert plan.real_bbox_clearance_m == pytest.approx(0.051, abs=1e-3)
    assert plan.real_bbox_min_clearance_m >= 0.050 - 1e-9
    assert plan.predicted_real_bbox_clearance_m is not None
    assert plan.predicted_real_bbox_clearance_m >= policy.target_clearance_m
    assert plan.boundary_margin_policy == policy.to_metadata()


def test_plan_rejects_real_footprint_that_crosses_the_bay():
    bad = dict(REAL_BBOX)
    bad["half_width"] = 1.5

    plan = _plan(real_bbox=bad)

    assert not plan.ok
    assert any("real" in reason for reason in plan.reasons)


def test_real_boundary_below_minimum_is_safe_stop():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)

    result = _verify(
        authorization, plan, measurement, real_clearance=0.045
    )

    assert result.stage == RefinementStage.SAFE_STOP
    assert result.checks["real_boundary_clearance"] is False
    assert not result.ready


def test_margin_shortfall_is_failed_not_ready():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)

    result = _verify(
        authorization, plan, measurement, real_clearance=0.080
    )

    assert result.stage == RefinementStage.FAILED
    assert result.checks["real_boundary_clearance"] is True
    assert result.checks["boundary_margin"] is False
    assert not result.ready


def test_real_boundary_and_margin_pass_is_ready():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)

    result = _verify(
        authorization, plan, measurement, real_clearance=0.160
    )

    assert result.stage == RefinementStage.READY
    assert result.ready
    assert result.checks["boundary_clearance"] is True
    assert result.checks["real_boundary_clearance"] is True
    assert result.checks["boundary_margin"] is True


def test_clearance_pass_does_not_mask_heading_failure():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=-175.0)

    result = _verify(
        authorization, plan, measurement, real_clearance=0.160
    )

    assert result.stage == RefinementStage.FAILED
    assert result.checks["heading"] is False
    assert not result.ready


def test_collision_is_safe_stop_even_with_good_clearance():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0, collision=1)

    result = _verify(
        authorization, plan, measurement, real_clearance=0.160
    )

    assert result.stage == RefinementStage.SAFE_STOP
    assert result.checks["no_collision"] is False
    assert not result.ready


def test_no_safe_refinement_rejects_a_real_boundary_violation():
    result = no_safe_refinement_result(
        task_id="cap07b-05",
        bay_id="bay03",
        slot_node_id="park_slot",
        entry_completion_id=ENTRY_COMPLETION_ID,
        current=_measure(),
        reasons=("no_safe_refinement_path",),
        tolerances=_effective_tolerances(),
        real_boundary_clearance_m=0.045,
        minimum_boundary_clearance_m=0.052,
    )

    assert result.stage == RefinementStage.SAFE_STOP
    assert result.checks["real_boundary_clearance"] is False


def test_budget_exhaustion_blocks_a_new_segment():
    budget = RefinementBudget(max_segments=1)
    updated = budget.record_segment(0.1, 0.1)

    assert not updated.can_start_segment


def test_missing_authorization_cannot_be_ready():
    plan = _plan()
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)

    result = verify_refinement(
        task_id="cap07b-05",
        bay_id="bay03",
        slot_node_id="park_slot",
        entry_completion_id=ENTRY_COMPLETION_ID,
        plan_hash=plan.plan_hash,
        authorization=None,
        measurement=measurement,
        tolerances=_effective_tolerances(),
        real_boundary_clearance_m=0.160,
        minimum_boundary_clearance_m=0.052,
        boundary_margin_target_m=0.091,
        now=NOW,
    )

    assert not result.ready
    assert result.stage == RefinementStage.FAILED


def test_intermediate_phase_at_margin_target_can_exit_early():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)

    result = _phase_verify(
        authorization, plan, measurement, real_clearance=0.095
    )

    assert result.stage == RefinementStage.READY
    assert result.ready
    assert result.checks["real_boundary_clearance"] is True
    assert result.checks["boundary_margin"] is True


def test_intermediate_phase_below_margin_target_does_not_exit_early():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)

    result = _phase_verify(
        authorization, plan, measurement, real_clearance=0.080
    )

    assert result.stage == RefinementStage.FAILED
    assert not result.ready
    assert result.checks["real_boundary_clearance"] is True
    assert result.checks["boundary_margin"] is False


def test_intermediate_phase_below_guard_floor_is_safe_stop():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)

    result = _phase_verify(
        authorization, plan, measurement, real_clearance=0.045
    )

    assert result.stage == RefinementStage.SAFE_STOP
    assert result.checks["real_boundary_clearance"] is False
    assert not result.ready


def test_intermediate_phase_still_requires_other_final_checks():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=-175.0)

    result = _phase_verify(
        authorization, plan, measurement, real_clearance=0.095
    )

    assert result.stage == RefinementStage.FAILED
    assert result.checks["heading"] is False
    assert not result.ready


def test_intermediate_and_final_acceptance_use_the_same_margin_target():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)

    for real_clearance, expected_ready in ((0.080, False), (0.095, True)):
        phase = _phase_verify(
            authorization,
            plan,
            measurement,
            real_clearance=real_clearance,
        )
        final = _verify(
            authorization,
            plan,
            measurement,
            real_clearance=real_clearance,
        )
        assert phase.ready is expected_ready
        assert final.ready is expected_ready
        assert phase.checks["boundary_margin"] is expected_ready
        assert final.checks["boundary_margin"] is expected_ready


def test_unreadable_real_boundary_is_safe_stop_when_required():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)

    result = verify_refinement(
        task_id="cap07b-05",
        bay_id="bay03",
        slot_node_id="park_slot",
        entry_completion_id=ENTRY_COMPLETION_ID,
        plan_hash=plan.plan_hash,
        authorization=authorization,
        measurement=measurement,
        tolerances=_effective_tolerances(),
        real_boundary_clearance_m=None,
        minimum_boundary_clearance_m=0.052,
        boundary_margin_target_m=0.091,
        require_real_boundary=True,
        now=NOW,
    )

    assert result.stage == RefinementStage.SAFE_STOP
    assert result.checks["real_boundary_clearance"] is False
    assert not result.ready


def test_no_safe_refinement_rejects_unreadable_real_boundary():
    result = no_safe_refinement_result(
        task_id="cap07b-05",
        bay_id="bay03",
        slot_node_id="park_slot",
        entry_completion_id=ENTRY_COMPLETION_ID,
        current=_measure(),
        reasons=("no_safe_refinement_path",),
        tolerances=_effective_tolerances(),
        real_boundary_clearance_m=None,
        minimum_boundary_clearance_m=0.052,
        require_real_boundary=True,
    )

    assert result.stage == RefinementStage.SAFE_STOP
    assert result.checks["real_boundary_clearance"] is False


def test_missing_measurement_is_not_ready():
    plan = _plan()
    authorization = _authorized(plan)

    result = verify_refinement(
        task_id="cap07b-05",
        bay_id="bay03",
        slot_node_id="park_slot",
        entry_completion_id=ENTRY_COMPLETION_ID,
        plan_hash=plan.plan_hash,
        authorization=authorization,
        measurement=None,
        tolerances=_effective_tolerances(),
        real_boundary_clearance_m=0.160,
        minimum_boundary_clearance_m=0.052,
        boundary_margin_target_m=0.091,
        now=NOW,
    )

    assert not result.ready
    assert result.stage == RefinementStage.FAILED


def test_refinement_result_never_claims_parking_completed():
    plan = _plan()
    authorization = _authorized(plan)
    measurement = _measure(x=-9.5, y=-21.14, yaw_deg=180.0)
    result = _verify(
        authorization, plan, measurement, real_clearance=0.160
    )
    metadata = result.to_metadata()

    assert result.ready
    assert metadata["parking_completed"] is False
    assert metadata["stage"] == RefinementStage.READY
