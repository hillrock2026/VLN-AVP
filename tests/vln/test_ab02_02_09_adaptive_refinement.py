"""AB-02-02-09 boundary-aware adaptive refinement regression.

The recorded `full-joint-03` refinement pose is replayed without CARLA or
Kernel motion. With a zero execution residual the original reverse-first
plan is rejected (configured clearance 0.099 -> 0.098, below the 0.099
no-regression floor) and the bounded forward clearance-bias search must find
a fully checked candidate; every simulated pose must stay inside the bay and
above the same floors. The recorded policy residual (0.032 m) additionally
triggers the AB-02-02-10-03 trajectory-level residual floor, from which no
candidate is feasible (pinned in
``test_ab02_02_10_03_trajectory_residual_floor``).
"""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from vln.carla.entry_terminal import (
    TerminalPhase,
    terminal_correction_config_for_bay,
    terminal_phase_command,
    terminal_reference_in_box,
)
from vln.carla.parking_geometry import (
    footprint_polygon_clearance,
    point_in_polygon,
)
from vln.carla.parking_verdict import (
    BAY03_CENTER,
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.refinement_plan import (
    BIAS_PHASE_LABEL,
    BIAS_SEARCH_STEP_M,
    build_clearance_bias_phase_plan,
    build_refinement_phase_plan,
    plan_refinement_path,
    refinement_budget_for_plan,
    refinement_phase_specs,
)
from vln.parking.refinement import (
    BoundaryMarginPolicy,
    CandidatePose,
    RefinementStability,
    RefinementTolerances,
    measure_refinement,
    refinement_bias_improved,
    refinement_phase_improved,
)

# Recorded full-joint-03 refinement inputs.
CURRENT_POSE = (-9.4829, -16.0783, math.radians(-176.5441))
REAL_BBOX = {
    "clearance_m": 0.098,
    "half_length": 2.503021717071533,
    "half_width": 0.9404758214950562,
    "bbox_offset_x": -0.00623817415907979,
    "bbox_offset_y": -3.996802716596996e-17,
}
POLICY = BoundaryMarginPolicy(
    minimum_clearance_m=0.099,
    model_delta_m=0.001,
    control_step_m=0.005,
    execution_residual_m=0.032,
    measurement_resolution_m=0.001,
)
#: Zero execution residual: the trajectory-level residual floor equals the
#: hard real floor, so the planner behaves exactly as before AB-02-02-10-03.
ZERO_RESIDUAL_POLICY = BoundaryMarginPolicy(
    minimum_clearance_m=0.099,
    model_delta_m=0.001,
    control_step_m=0.005,
    execution_residual_m=0.0,
    measurement_resolution_m=0.001,
)
ZERO_RESIDUAL_TOLERANCES = RefinementTolerances(
    target_boundary_clearance_m=max(0.10, ZERO_RESIDUAL_POLICY.target_clearance_m)
)
TOLERANCES = RefinementTolerances(
    target_boundary_clearance_m=max(0.10, POLICY.target_clearance_m)
)
CONFIG = terminal_correction_config_for_bay(BAY11_POLYGON)


def _current(pose=CURRENT_POSE):
    x, y, yaw = pose
    return measure_refinement(
        x=x,
        y=y,
        yaw_rad=yaw,
        speed_mps=0.0,
        stopped=True,
        center=BAY11_CENTER,
        bay_heading_rad=math.pi,
        bay_polygon=BAY11_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        stability=RefinementStability(5, 0.0, 0.0, True),
        collision_count=0,
    )


def _target():
    x, y = BAY11_CENTER
    return CandidatePose(
        x=x,
        y=y,
        heading_rad=math.pi,
        heading_error_deg=0.0,
        distance_to_center_m=0.0,
        footprint_corners=PARKING_FOOTPRINT.corners(x, y, math.pi),
        footprint_inside_bay=True,
        boundary_clearance_m=footprint_polygon_clearance(
            x, y, math.pi, PARKING_FOOTPRINT, BAY11_POLYGON
        )["min_clearance_m"],
        obstacle_clearance_m=None,
        accepted=True,
    )


def _plan(*, obstacle_points=(), real_bbox=REAL_BBOX, policy=POLICY, tolerances=TOLERANCES):
    return plan_refinement_path(
        _current(),
        _target(),
        bay_polygon=BAY11_POLYGON,
        bay_center=BAY11_CENTER,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        real_bbox=real_bbox,
        boundary_policy=policy,
    )


def _legacy_plan(*, obstacle_points=()):
    """The recorded pose under a zero execution residual (pre-10-03 gate)."""

    return _plan(
        obstacle_points=obstacle_points,
        policy=ZERO_RESIDUAL_POLICY,
        tolerances=ZERO_RESIDUAL_TOLERANCES,
    )


def _measure_at(x, y, yaw):
    return measure_refinement(
        x=x,
        y=y,
        yaw_rad=yaw,
        speed_mps=0.0,
        stopped=True,
        center=BAY11_CENTER,
        bay_heading_rad=math.pi,
        bay_polygon=BAY11_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        stability=RefinementStability(5, 0.0, 0.0, True),
        collision_count=0,
    )


def _drive(phase_plan, measurement, config):
    x, y, yaw = measurement.x, measurement.y, measurement.yaw_rad
    speed = travelled = sim_time = 0.0
    for _ in range(4000):
        command = terminal_phase_command(
            phase_plan,
            x=x,
            y=y,
            yaw_rad=yaw,
            speed_mps=speed,
            travelled_m=travelled,
            sim_seconds=sim_time,
            config=config,
        )
        if command.done:
            break
        if command.command.throttle > 0.0:
            speed = min(phase_plan.speed_cap_mps, speed + 0.12 * 0.05)
        else:
            speed = max(0.0, speed - 0.5 * 0.05)
        if speed < 0.01:
            speed = phase_plan.speed_cap_mps
        sign = -1.0 if phase_plan.reverse else 1.0
        yaw += (
            TOLERANCES.yaw_response_factor
            * (math.tan(command.command.steer) / 3.0)
            * sign
            * speed
            * 0.05
        )
        x += math.cos(yaw) * sign * speed * 0.05
        y += math.sin(yaw) * sign * speed * 0.05
        travelled += speed * 0.05
        sim_time += 0.05
    return _measure_at(x, y, yaw)


def test_offline_execution_sequence_reaches_refinement_ready() -> None:
    # Zero residual: the bias plan stays selectable and the offline
    # phase-by-phase replay must still reach the refinement tolerances.
    plan = _legacy_plan()
    assert plan.ok, plan.reasons
    measurement = _current()
    for label, bias_distance_m in refinement_phase_specs(plan):
        before = measurement
        if label == BIAS_PHASE_LABEL:
            phase_plan = build_clearance_bias_phase_plan(
                measurement, bias_distance_m, tolerances=ZERO_RESIDUAL_TOLERANCES
            )
            measurement = _drive(phase_plan, measurement, plan.config)
            improved, reasons = refinement_bias_improved(
                before=before,
                after=measurement,
                boundary_floor_m=0.097,
                bias_distance_m=bias_distance_m,
                tolerances=ZERO_RESIDUAL_TOLERANCES,
            )
        else:
            phase = (
                TerminalPhase.REVERSE_ALIGN
                if label == "reverse_align"
                else TerminalPhase.FORWARD_RETURN
            )
            phase_plan = build_refinement_phase_plan(
                measurement, _target(), phase, tolerances=ZERO_RESIDUAL_TOLERANCES
            )
            measurement = _drive(phase_plan, measurement, plan.config)
            improved, reasons = refinement_phase_improved(
                phase,
                before=before,
                after=measurement,
                boundary_floor_m=0.097,
                tolerances=ZERO_RESIDUAL_TOLERANCES,
            )
        assert improved, (label, reasons, measurement.to_metadata())

    assert (
        measurement.heading_error_deg
        <= ZERO_RESIDUAL_TOLERANCES.target_heading_deg
    )
    assert (
        measurement.distance_to_center_m
        <= ZERO_RESIDUAL_TOLERANCES.target_position_m
    )
    assert measurement.footprint_inside_bay
    assert (
        measurement.boundary_clearance_m
        >= ZERO_RESIDUAL_TOLERANCES.target_boundary_clearance_m
    )


def test_full_joint_03_pose_selects_a_bounded_bias_candidate() -> None:
    # Zero residual keeps the exact AB-02-02-09 selection.
    plan = _legacy_plan()

    assert plan.ok, plan.reasons
    assert plan.bias_distance_m == pytest.approx(1.0)
    assert plan.phase_labels == (
        BIAS_PHASE_LABEL,
        "reverse_align",
        "forward_return",
    )
    assert len(plan.phases) == 3
    assert plan.min_boundary_clearance_m >= 0.099 - 1e-9
    assert plan.real_bbox_min_clearance_m >= 0.097 - 1e-9
    assert plan.trajectory_residual_floor_m == pytest.approx(0.097)

    predicted = plan.predicted_final
    assert (
        predicted.heading_error_deg <= ZERO_RESIDUAL_TOLERANCES.target_heading_deg
    )
    assert (
        predicted.distance_to_center_m
        <= ZERO_RESIDUAL_TOLERANCES.target_position_m
    )
    assert (
        predicted.boundary_clearance_m
        >= ZERO_RESIDUAL_TOLERANCES.target_boundary_clearance_m
    )
    assert predicted.footprint_inside_bay
    assert (
        plan.predicted_real_bbox_clearance_m
        >= ZERO_RESIDUAL_POLICY.target_clearance_m
    )

    biases = [candidate["bias_distance_m"] for candidate in plan.candidates_evaluated]
    assert biases[0] == 0.0
    assert biases[-1] == pytest.approx(1.0)
    assert all(
        abs(value / BIAS_SEARCH_STEP_M - round(value / BIAS_SEARCH_STEP_M)) < 1e-9
        for value in biases
    )
    assert all(value <= ZERO_RESIDUAL_TOLERANCES.forward_max_distance_m + 1e-9 for value in biases)
    assert all(not candidate["ok"] for candidate in plan.candidates_evaluated[:-1])
    assert plan.candidates_evaluated[-1]["ok"] is True


def test_every_simulated_pose_is_inside_the_bay_and_above_the_floor() -> None:
    plan = _legacy_plan()

    assert plan.ok, plan.reasons
    for x, y, yaw in plan.simulated_poses:
        corners = PARKING_FOOTPRINT.corners(x, y, yaw)
        assert all(point_in_polygon(px, py, BAY11_POLYGON) for px, py in corners)
        clearance = footprint_polygon_clearance(
            x, y, yaw, PARKING_FOOTPRINT, BAY11_POLYGON
        )["min_clearance_m"]
        assert clearance is not None
        assert clearance >= 0.099 - 1e-9
        assert terminal_reference_in_box(x, y, CONFIG)


def test_execution_sequence_comes_from_the_selected_plan() -> None:
    plan = _legacy_plan()

    assert refinement_phase_specs(plan) == (
        (BIAS_PHASE_LABEL, pytest.approx(1.0)),
        ("reverse_align", None),
        ("forward_return", None),
    )
    legacy = replace(
        plan,
        bias_distance_m=None,
        phase_labels=("reverse_align", "forward_return"),
    )
    assert refinement_phase_specs(legacy) == (
        ("reverse_align", None),
        ("forward_return", None),
    )


def test_budget_is_derived_from_the_three_phase_plan_and_capped() -> None:
    plan = _legacy_plan()

    budget = refinement_budget_for_plan(plan)
    assert budget.max_segments == 3
    assert budget.max_total_distance_m == pytest.approx(4.0)
    assert budget.max_total_sim_seconds == pytest.approx(60.0)

    oversized = replace(
        plan, predicted_travel_m=20.0, predicted_sim_seconds=500.0
    )
    capped = refinement_budget_for_plan(oversized)
    assert capped.max_total_distance_m == pytest.approx(6.0)
    assert capped.max_total_sim_seconds == pytest.approx(120.0)


def test_obstacle_on_every_candidate_reports_no_feasible_candidate() -> None:
    obstacles = (
        (-9.5, -16.14),
        (-10.5, -16.10),
        (-7.0, -16.10),
    )
    plan = _plan(obstacle_points=obstacles)

    assert not plan.ok
    assert "no_feasible_refinement_candidate" in plan.reasons
    assert len(plan.candidates_evaluated) >= 2
    assert all(not candidate["ok"] for candidate in plan.candidates_evaluated)
    assert any(
        "obstacle" in reason
        for candidate in plan.candidates_evaluated
        for reason in candidate["reasons"]
    )
    # The rejection must come from a sampled trajectory pose, not only the
    # final-pose check.
    assert any(
        reason.startswith(("reverse_align_", "forward_clearance_bias_", "forward_return_"))
        and "obstacle" in reason
        for candidate in plan.candidates_evaluated
        for reason in candidate["reasons"]
    )


def test_insufficient_real_boundary_margin_rejects_all_candidates() -> None:
    policy = BoundaryMarginPolicy(
        minimum_clearance_m=0.20,
        model_delta_m=0.001,
        control_step_m=0.005,
        execution_residual_m=0.032,
        measurement_resolution_m=0.001,
    )
    tolerances = RefinementTolerances(
        target_boundary_clearance_m=max(0.10, policy.target_clearance_m)
    )
    plan = _plan(policy=policy, tolerances=tolerances)

    assert not plan.ok
    assert "no_feasible_refinement_candidate" in plan.reasons
    assert any(
        "real_boundary" in reason or "predicted_final_boundary" in reason
        for candidate in plan.candidates_evaluated
        for reason in candidate["reasons"]
    )


def test_centered_aligned_pose_keeps_the_legacy_reverse_first_plan() -> None:
    current = _current((BAY11_CENTER[0], BAY11_CENTER[1], math.pi))
    policy = BoundaryMarginPolicy(minimum_clearance_m=0.10)
    tolerances = RefinementTolerances(
        target_boundary_clearance_m=max(0.10, policy.target_clearance_m)
    )
    plan = plan_refinement_path(
        current,
        _target(),
        bay_polygon=BAY11_POLYGON,
        bay_center=BAY11_CENTER,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=tolerances,
        real_bbox={**REAL_BBOX, "clearance_m": 0.31},
        boundary_policy=policy,
    )

    assert plan.ok, plan.reasons
    assert plan.bias_distance_m is None
    assert plan.phase_labels == ("reverse_align", "forward_return")
    assert len(plan.phases) == 2
    assert plan.candidates_evaluated[0]["bias_distance_m"] == 0.0
    assert plan.candidates_evaluated[0]["ok"] is True
    legacy_budget = refinement_budget_for_plan(plan)
    assert legacy_budget.max_segments == 2
    assert legacy_budget.max_total_distance_m == pytest.approx(4.0)
    assert legacy_budget.max_total_sim_seconds == pytest.approx(60.0)


def test_bay03_legacy_reverse_first_plan_is_unchanged() -> None:
    bay = tuple((float(x), float(y)) for x, y in BAY03_POLYGON)
    center = (float(BAY03_CENTER[0]), float(BAY03_CENTER[1]))
    current = measure_refinement(
        x=-9.4857,
        y=-21.2494,
        yaw_rad=math.radians(-176.5459),
        speed_mps=0.0,
        stopped=True,
        center=center,
        bay_heading_rad=math.pi,
        bay_polygon=bay,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        stability=RefinementStability(5, 0.0, 0.0, True),
        collision_count=0,
    )
    policy = BoundaryMarginPolicy(
        minimum_clearance_m=0.052,
        model_delta_m=0.001,
        control_step_m=0.005,
        # Zero execution residual: the bay03 reverse-first correction is the
        # pre-10-03 validated behavior. A nonzero residual adds the
        # trajectory-level floor (0.05 + residual), which this recorded 0.051
        # bay03 pose cannot satisfy on any candidate (pinned in
        # test_ab02_02_10_03_trajectory_residual_floor).
        execution_residual_m=0.0,
        measurement_resolution_m=0.001,
    )
    target = CandidatePose(
        x=center[0],
        y=center[1],
        heading_rad=math.pi,
        heading_error_deg=0.0,
        distance_to_center_m=0.0,
        footprint_corners=PARKING_FOOTPRINT.corners(center[0], center[1], math.pi),
        footprint_inside_bay=True,
        boundary_clearance_m=footprint_polygon_clearance(
            center[0], center[1], math.pi, PARKING_FOOTPRINT, bay
        )["min_clearance_m"],
        obstacle_clearance_m=None,
        accepted=True,
    )
    plan = plan_refinement_path(
        current,
        target,
        bay_polygon=bay,
        bay_center=center,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=RefinementTolerances(
            target_boundary_clearance_m=max(0.10, policy.target_clearance_m)
        ),
        real_bbox={**REAL_BBOX, "clearance_m": 0.051},
        boundary_policy=policy,
    )

    assert plan.ok, plan.reasons
    assert plan.bias_distance_m is None
    assert plan.phase_labels == ("reverse_align", "forward_return")
    assert plan.candidates_evaluated[0]["ok"] is True


def test_bias_phase_builder_bounds_and_heading() -> None:
    current = _current()
    plan = build_clearance_bias_phase_plan(current, 1.0, tolerances=TOLERANCES)

    assert plan.reverse is False
    assert plan.target_heading_rad == pytest.approx(current.yaw_rad)
    assert plan.max_distance_m == pytest.approx(1.10)
    assert plan.target_x < current.x  # bay heading is west

    with pytest.raises(ValueError):
        build_clearance_bias_phase_plan(current, 0.0, tolerances=TOLERANCES)
    with pytest.raises(ValueError):
        build_clearance_bias_phase_plan(
            current, TOLERANCES.forward_max_distance_m + 0.01, tolerances=TOLERANCES
        )


def test_bias_phase_improvement_requires_progress_and_no_heading_loss() -> None:
    before = _current()
    moved = _current((before.x - 0.8, before.y - 0.05, before.yaw_rad))
    ok, reasons = refinement_bias_improved(
        before=before,
        after=moved,
        boundary_floor_m=0.097,
        bias_distance_m=1.0,
        tolerances=TOLERANCES,
    )
    assert ok, reasons

    still, reasons = refinement_bias_improved(
        before=before,
        after=before,
        boundary_floor_m=0.097,
        bias_distance_m=1.0,
        tolerances=TOLERANCES,
    )
    assert not still
    assert "phase_bias_did_not_progress" in reasons

    turned = _current(
        (before.x - 0.8, before.y - 0.05, before.yaw_rad + math.radians(3.0))
    )
    ok, reasons = refinement_bias_improved(
        before=before,
        after=turned,
        boundary_floor_m=0.097,
        bias_distance_m=1.0,
        tolerances=TOLERANCES,
    )
    assert not ok
    assert "phase_bias_heading_worsened" in reasons
