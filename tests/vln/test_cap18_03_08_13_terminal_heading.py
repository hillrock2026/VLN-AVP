"""CAP-18.03-08-13: Approach terminal position/heading joint completion."""

from __future__ import annotations

import math

import pytest

from vln.carla.approach_endpoint_execution import (
    ApproachExecutionTarget,
    TerminalFailureCode,
    classify_terminal_failure,
    terminal_pose_errors,
    terminal_pose_reached,
)
from vln.carla.reposition_maneuvers import (
    build_reposition_phases,
    derive_reposition_maneuvers,
)

POSITION_TOL = 0.10
HEADING_TOL = 1.5


def _reached(position: float, heading: float) -> bool:
    return terminal_pose_reached(
        {"position_error_m": position, "heading_error_deg": heading},
        position_tolerance_m=POSITION_TOL,
        heading_tolerance_deg=HEADING_TOL,
    )


def test_run06_position_satisfied_heading_not_satisfied_is_not_complete():
    assert _reached(0.079, 2.369) is False
    assert classify_terminal_failure(
        {"position_error_m": 0.079, "heading_error_deg": 2.369},
        position_tolerance_m=POSITION_TOL,
        heading_tolerance_deg=HEADING_TOL,
    ) == TerminalFailureCode.TERMINAL_HEADING_NOT_REACHED


def test_position_inside_but_heading_still_converging_cannot_complete():
    assert _reached(0.079, 1.6) is False
    assert _reached(0.001, 2.369) is False


def test_position_and_heading_together_allow_completion():
    assert _reached(0.079, 1.5) is True
    assert _reached(0.10, 1.5) is True
    assert _reached(0.10, 1.4) is True
    assert _reached(0.101, 1.4) is False


def test_heading_failure_code_matches_production_verifier():
    errors = {"position_error_m": 0.079, "heading_error_deg": 2.369}
    assert classify_terminal_failure(
        errors,
        position_tolerance_m=POSITION_TOL,
        heading_tolerance_deg=HEADING_TOL,
    ) == "TERMINAL_HEADING_NOT_REACHED"
    assert classify_terminal_failure(
        {"position_error_m": 0.11, "heading_error_deg": 0.0},
        position_tolerance_m=POSITION_TOL,
        heading_tolerance_deg=HEADING_TOL,
    ) == TerminalFailureCode.TERMINAL_POSE_NOT_REACHED


def test_wrap_across_pi_uses_short_angular_error():
    target = ApproachExecutionTarget(
        endpoint_id="wrap",
        x=0.0,
        y=0.0,
        yaw_rad=math.radians(179.0),
    )
    errors = terminal_pose_errors(
        0.0, 0.0, math.radians(-179.0), target
    )
    assert abs(errors["heading_error_deg"]) == pytest.approx(2.0, abs=0.01)
    assert _reached(0.0, abs(errors["heading_error_deg"])) is False
    opposite = terminal_pose_errors(
        0.0, 0.0, math.radians(178.0), target
    )
    assert abs(opposite["heading_error_deg"]) == pytest.approx(1.0, abs=0.01)
    assert _reached(0.0, abs(opposite["heading_error_deg"])) is True


def test_final_phase_keeps_terminal_heading_servo_length():
    start = (-4.1989, -11.701, math.radians(-119.9931))
    goal = (-4.0, -17.19, math.radians(-90.0))
    maneuver = next(
        item
        for item in derive_reposition_maneuvers(
            start_pose=start,
            goal_pose=goal,
            max_path_length_m=15.0,
        )
        if item.topology == "FORWARD_DUBINS"
    )
    phases = build_reposition_phases(maneuver)
    assert phases[-1].length_m >= 0.90
    assert phases[-1].length_m <= 1.30


def test_terminal_heading_change_gets_a_servo_capable_final_phase():
    start = (-4.0, -11.7, -math.pi / 2.0)
    goal = (-4.0, -17.19, math.radians(-89.0))
    maneuver = next(
        item
        for item in derive_reposition_maneuvers(
            start_pose=start,
            goal_pose=goal,
            max_path_length_m=15.0,
        )
        if item.topology == "FORWARD_DUBINS"
        and abs(item.goal_pose[2] - start[2]) > math.radians(0.5)
    )
    phases = build_reposition_phases(maneuver)
    assert phases[-1].length_m >= 0.90
    assert sum(phase.length_m for phase in phases) == pytest.approx(
        maneuver.path_length_m, abs=0.01
    )

def test_cap13_real_success_and_rejection_values_are_consistent():
    # CAP-18.03-08-13 run-01 real values.
    assert _reached(0.078, 1.196) is True
    assert _reached(0.064, 1.551) is False
    # One axis alone is never enough.
    assert _reached(0.05, 2.0) is False
    assert _reached(0.20, 0.5) is False

