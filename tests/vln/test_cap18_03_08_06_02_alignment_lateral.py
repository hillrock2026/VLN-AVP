"""CAP-18.03-08-06-02: Alignment lateral correction planner tests."""

from __future__ import annotations

import math
from dataclasses import replace

from vln.carla.alignment_lateral import (
    LATERAL_CORRECTION_FEASIBLE,
    LATERAL_CORRECTION_INFEASIBLE,
    LATERAL_CORRECTION_NOT_REQUIRED,
    plan_lateral_correction,
)
from vln.carla.alignment_scene import bay03_alignment_target
from vln.parking.alignment import AlignmentBudget, measure_alignment

FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
REFERENCE = (-3.0734, -15.1693, math.radians(-89.7109))


def _target():
    base = bay03_alignment_target(
        task_id="test-lateral", obstacle_points=FAR_OBSTACLES
    )
    return replace(
        base,
        reference_xy=REFERENCE[:2],
        reference_heading_rad=REFERENCE[2],
        approach_terminal_xy=REFERENCE[:2],
        region_x_min=-4.8133,
        region_x_max=-2.3234,
        region_y_min=-18.0,
        region_y_max=-12.78,
    )


def _measurement(target, pose):
    return measure_alignment(
        target,
        x=pose[0],
        y=pose[1],
        yaw_rad=pose[2],
        speed_mps=0.0,
        stopped=True,
    )


def test_run15_final_pose_generates_a_bounded_lateral_correction():
    target = _target()
    measurement = _measurement(
        target, (-3.3908, -15.2148, math.radians(-88.3554))
    )
    plan = plan_lateral_correction(
        target=target,
        measurement=measurement,
        budget_remaining_m=6.0,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=target.bay_polygon,
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 30.4367,
        },
    )

    assert plan.status == LATERAL_CORRECTION_FEASIBLE, plan.reason
    assert plan.ok
    maneuver = plan.reposition_plan.selected.maneuver
    assert maneuver.path_length_m <= 6.0 + 1e-6
    assert plan.reposition_plan.selected.required_steer_deg <= 30.4367 + 1e-9
    assert len(plan.phases) >= 2
    for phase in plan.phases:
        assert phase.length_m <= 1.30 + 1e-6
    assert plan.predicted_errors is not None
    # The planner may leave a small residual inside the unchanged tolerance
    # to preserve heading-correction budget.
    assert (
        abs(plan.predicted_errors["lateral_error_m"])
        <= target.tolerances.lateral_m + 1e-9
    )
    # Predicted endpoint error comes from the selected maneuver's sampled
    # trajectory endpoint, never from the goal pose itself.
    from vln.carla.reposition_maneuvers import sample_maneuver

    terminal = sample_maneuver(maneuver)[-1]
    expected = measure_alignment(
        target,
        x=float(terminal[1]),
        y=float(terminal[2]),
        yaw_rad=float(terminal[3]),
        speed_mps=0.0,
        stopped=True,
    )
    assert plan.predicted_errors["source"] == (
        "selected_maneuver_sampled_endpoint"
    )
    assert abs(
        plan.predicted_errors["heading_error_deg"]
        - expected.heading_error_deg
    ) <= 1e-9
    assert abs(
        plan.predicted_errors["lateral_error_m"]
        - expected.lateral_error_m
    ) <= 1e-9
    assert abs(
        plan.predicted_errors["longitudinal_error_m"]
        - expected.longitudinal_error_m
    ) <= 1e-9
    # This PRESERVED 4x4 5.25 m S-curve carries the start heading; the goal
    # pose heading is not the actual predicted terminal heading.
    assert abs(plan.predicted_errors["heading_error_deg"]) > 1e-6
    assert plan.predicted_errors["expected_tracking_error"] is None


def test_run13_heading_residual_generates_a_correction():
    target = _target()
    measurement = _measurement(
        target, (-3.0424, -15.237, math.radians(-63.7342))
    )
    plan = plan_lateral_correction(
        target=target,
        measurement=measurement,
        budget_remaining_m=6.0,
        # Controller-geometry fixture: this heading residual needs a declared
        # reverse steering envelope. Unmeasured reverse arcs are rejected in
        # production (test_cap18_03_08_09_direction_support.py).
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 31.99,
            "reverse_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_envelope_deg": 45.0,
        },
    )

    assert plan.status == LATERAL_CORRECTION_FEASIBLE, plan.reason
    maneuver = plan.reposition_plan.selected.maneuver
    assert maneuver.gear_transitions >= 1
    assert maneuver.path_length_m <= 6.0 + 1e-6


def test_aligned_pose_needs_no_lateral_correction():
    target = _target()
    plan = plan_lateral_correction(
        target=target,
        measurement=_measurement(target, REFERENCE),
        budget_remaining_m=6.0,
        telemetry={"evidence_valid": True, "support_envelope_deg": 31.99},
    )
    assert plan.status == LATERAL_CORRECTION_NOT_REQUIRED
    assert plan.required is False


def test_mirrored_lateral_offset_is_scene_derived_not_hardcoded():
    target = _target()
    east = _measurement(
        target,
        (REFERENCE[0] + 0.32, REFERENCE[1], REFERENCE[2]),
    )
    west = _measurement(
        target,
        (REFERENCE[0] - 0.32, REFERENCE[1], REFERENCE[2]),
    )
    for measurement in (east, west):
        plan = plan_lateral_correction(
            target=target,
            measurement=measurement,
            budget_remaining_m=6.0,
            telemetry={
                "evidence_valid": True,
                "support_envelope_deg": 31.99,
            },
        )
        assert plan.status == LATERAL_CORRECTION_FEASIBLE, plan.reason
        assert plan.reposition_plan.selected.maneuver.path_length_m <= 6.0 + 1e-6


def test_missing_or_insufficient_telemetry_fails_closed():
    target = _target()
    measurement = _measurement(
        target, (-3.3908, -15.2148, math.radians(-88.3554))
    )
    missing = plan_lateral_correction(
        target=target,
        measurement=measurement,
        budget_remaining_m=6.0,
        telemetry={"evidence_valid": False, "evidence_reason": "expired"},
    )
    assert missing.status == LATERAL_CORRECTION_INFEASIBLE
    assert missing.ok is False

    low_support = plan_lateral_correction(
        target=target,
        measurement=_measurement(
            target, (-3.0424, -15.237, math.radians(-63.7342))
        ),
        budget_remaining_m=6.0,
        telemetry={"evidence_valid": True, "support_envelope_deg": 20.0},
    )
    assert low_support.status == LATERAL_CORRECTION_INFEASIBLE


def test_budget_too_small_fails_closed():
    target = _target()
    measurement = _measurement(
        target, (-3.3908, -15.2148, math.radians(-88.3554))
    )
    plan = plan_lateral_correction(
        target=target,
        measurement=measurement,
        budget_remaining_m=0.50,
        telemetry={"evidence_valid": True, "support_envelope_deg": 31.99},
    )
    assert plan.status == LATERAL_CORRECTION_INFEASIBLE
    assert plan.reason is not None


def test_selection_prefers_steering_headroom_within_tolerance():
    """Executability outranks the shortest path at the low-speed envelope."""

    target = _target()
    measurement = _measurement(
        target, (-3.3908, -15.2148, math.radians(-88.3554))
    )
    plan = plan_lateral_correction(
        target=target,
        measurement=measurement,
        budget_remaining_m=6.0,
        telemetry={"evidence_valid": True, "support_envelope_deg": 31.99},
    )

    assert plan.status == LATERAL_CORRECTION_FEASIBLE, plan.reason
    selected = plan.reposition_plan.selected
    assert selected.maneuver.topology == "FORWARD_S_CURVE"
    # Lateral remains an explicit objective: the goal is inside the unchanged
    # lateral tolerance (0.15 m), either exactly or at the bounded residual.
    assert abs(plan.goal_pose[0] - REFERENCE[0]) <= target.tolerances.lateral_m
    assert (
        abs(plan.predicted_errors["lateral_error_m"])
        <= target.tolerances.lateral_m
    )
    forward_feasible = [
        candidate
        for candidate in plan.reposition_plan.candidates
        if candidate.feasible
        and candidate.maneuver.topology == "FORWARD_S_CURVE"
        and candidate.maneuver.path_length_m <= 6.0 + 1e-6
    ]
    assert forward_feasible
    best_steer = min(
        float(candidate.required_steer_deg)
        for candidate in forward_feasible
        if candidate.required_steer_deg is not None
    )
    assert abs(float(selected.required_steer_deg) - best_steer) <= 1e-9


def test_forward_phase_uses_alignment_law_only_at_the_phase_end():
    """Pure Pursuit holds the arc mid-phase; the validated law lands it."""

    from vln.carla.reposition_control import reposition_phase_command
    from vln.carla.route_control import cumulative_lengths, wrap_angle

    radius = 5.25
    yaw0 = math.radians(-88.8646)
    psi = math.radians(12.45)
    sx, sy = -3.469, -12.7084
    cx = sx - radius * math.sin(yaw0)
    cy = sy + radius * math.cos(yaw0)
    points = []
    for index in range(24):
        delta = psi * index / 23
        yaw = yaw0 + delta
        points.append(
            (
                cx + radius * math.sin(yaw),
                cy - radius * math.cos(yaw),
            )
        )
    cumulative = list(cumulative_lengths(points))
    length = cumulative[-1]
    reference = REFERENCE[2]

    def command_at(station: float):
        index = min(
            range(len(cumulative)),
            key=lambda item: abs(cumulative[item] - station),
        )
        yaw = yaw0 + psi * (index / 23)
        command = reposition_phase_command(
            direction="FORWARD",
            x=points[index][0],
            y=points[index][1],
            yaw_rad=yaw,
            speed_mps=0.05,
            points=points,
            cumulative=cumulative,
            s=station,
            phase_length_m=length,
            terminal_heading_rad=reference,
            terminal_heading_distance_m=0.75,
        )
        return command, yaw

    mid, _mid_yaw = command_at(0.30)
    assert mid.info.lookahead_m > 0.0
    assert mid.steer > 0.0  # arc curves left, Pure Pursuit steers left

    terminal, terminal_yaw = command_at(length - 0.40)
    heading_error = wrap_angle(reference - terminal_yaw)
    expected = max(-0.9, min(0.9, 10.0 * heading_error))
    assert terminal.info.lookahead_m == 0.0
    assert abs(terminal.steer - expected) <= 1e-6


def test_alignment_phase_never_plans_into_the_budget_settle_margin():
    from vln.carla.alignment_route import (
        ALIGNMENT_BUDGET_SETTLE_M,
        AlignmentRouteStatus,
        plan_alignment_round,
    )

    target = _target()
    measurement = _measurement(
        target, (-3.1081, -15.2357, math.radians(-86.6371))
    )
    budget = AlignmentBudget(max_rounds=4, distance_used_m=6.0 - 1.24)
    route = plan_alignment_round(
        target, measurement, budget=budget, round_index=1
    )

    assert route.status == AlignmentRouteStatus.SELECTED, route.reason
    assert (
        route.plan.max_distance_m
        <= 1.24 - ALIGNMENT_BUDGET_SETTLE_M + 1e-9
    )

    exhausted = plan_alignment_round(
        target,
        measurement,
        budget=AlignmentBudget(max_rounds=4, distance_used_m=6.0 - 0.16),
        round_index=1,
    )
    assert exhausted.status == AlignmentRouteStatus.REFUSED_BUDGET

def test_cap18_03_08_15_rejects_tangent_only_boundary_clearance():
    """run-02 selected a 0.135 m tangent-only S-curve that the real tracker
    drove into the 0.10 m bay boundary. The planner must retain the existing
    16 deg tracking allowance in its candidate filter and choose a lead-in
    topology whose conservative clearance stays above the unchanged gate."""

    target = replace(
        _target(),
        reference_xy=(-3.0684, -16.1693),
        reference_heading_rad=math.radians(-89.7112),
        approach_terminal_xy=(-3.0684, -16.1693),
    )
    measurement = _measurement(
        target, (-3.275, -16.1244, math.radians(-87.7805))
    )
    plan = plan_lateral_correction(
        target=target,
        measurement=measurement,
        budget_remaining_m=6.0,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=target.bay_polygon,
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 31.991566255740914,
        },
    )

    assert plan.status == LATERAL_CORRECTION_FEASIBLE, plan.reason
    assert plan.tracking_boundary_clearance_m is not None
    assert (
        plan.tracking_boundary_clearance_m
        >= target.tolerances.boundary_clearance_m
    )
    maneuver = plan.reposition_plan.selected.maneuver
    # L0.00 starts the S immediately and has zero clearance under the
    # tracking allowance; it must never be selected.
    assert maneuver.maneuver_id != "FORWARD_S_CURVE_L0.00_P9.48_r7.50"
    assert "_L0.00_" not in maneuver.maneuver_id
    assert maneuver.path_length_m <= 6.0 + 1e-6
