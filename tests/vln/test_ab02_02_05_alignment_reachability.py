"""AB-02-02-05: Alignment reachability and terminal lead-in planning."""

from __future__ import annotations

import math

import pytest

from vln.carla.alignment_reachability import (
    evaluate_alignment_reachability,
    terminal_kind_from_path,
)
from vln.carla.alignment_route import (
    AlignmentPhase,
    AlignmentRouteStatus,
    plan_alignment_round,
)
from vln.carla.alignment_scene import bay11_alignment_target
from vln.parking.alignment import AlignmentBudget, measure_alignment




def _staging(standoff: float, lateral: float):
    target = bay11_alignment_target(task_id="reach")
    forward = target.forward
    left = target.left
    return (
        target.entry_xy[0] - forward[0] * standoff + left[0] * lateral,
        target.entry_xy[1] - forward[1] * standoff + left[1] * lateral,
        target.reference_heading_rad,
    )


def test_terminal_kind_requires_a_real_straight_window() -> None:
    short_line_after_arc = [
        [-5.0, -9.0, 0.0],
        [-4.5, -9.5, -0.2],
        [-4.2, -10.2, -0.5],
        [-4.15, -10.8, -0.6],
    ]
    assert terminal_kind_from_path(short_line_after_arc)["kind"] == "ARC"
    straight = [
        [-5.0, -9.0, -1.44],
        [-4.7, -9.4, -1.44],
        [-4.4, -9.9, -1.44],
        [-4.15, -10.7, -1.44],
    ]
    assert terminal_kind_from_path(straight)["kind"] == "LINE"


def test_old_arc_candidate_is_alignment_unreachable_at_the_measured_stop() -> None:
    target = bay11_alignment_target(task_id="reach")
    staging = _staging(1.22, 0.15)
    reachability = evaluate_alignment_reachability(
        target, staging, terminal_kind="ARC"
    )
    assert reachability.ok is False
    assert any("alignment_phase_unreachable" in r for r in reachability.reasons)
    assert reachability.calibration["mode"] == "measured_terminal_arc"


def test_north_staging_pose_is_alignment_reachable_with_a_straight_terminal() -> None:
    target = bay11_alignment_target(task_id="reach")
    staging = _staging(1.38, 0.0)
    reachability = evaluate_alignment_reachability(
        target, staging, terminal_kind="LINE"
    )
    assert reachability.ok is True
    statuses = {item["status"] for item in reachability.tested}
    assert "already_aligned" in statuses
    assert "phase_reachable" in statuses


def test_alignment_phase_falls_back_when_the_preferred_phase_exits_the_region() -> None:
    target = bay11_alignment_target(task_id="reach")
    # North stop: the preferred reverse phase exits the region margin, the
    # forward phase is the feasible alternative.
    forward = target.forward
    left = target.left
    x = target.reference_xy[0] + left[0] * -0.05 - forward[0] * 0.18
    y = target.reference_xy[1] + left[1] * -0.05 - forward[1] * 0.18
    yaw = target.reference_heading_rad + math.radians(-1.5)
    measurement = measure_alignment(
        target, x=x, y=y, yaw_rad=yaw, speed_mps=0.0, stopped=True
    )
    result = plan_alignment_round(
        target,
        measurement,
        budget=AlignmentBudget(max_rounds=4),
        round_index=1,
        region_margin_m=0.10,
        max_lateral_worsening_m=0.10,
    )
    assert result.status == AlignmentRouteStatus.SELECTED
    assert result.plan is not None
    assert result.plan.phase == AlignmentPhase.FORWARD_TO_STAGING


def test_alignment_rejects_a_phase_that_worsens_lateral_beyond_the_policy() -> None:
    target = bay11_alignment_target(task_id="reach")
    forward = target.forward
    left = target.left
    # A start far west of the staging line: the reverse swing worsens lateral.
    x = target.reference_xy[0] + left[0] * -0.47 - forward[0] * -0.062
    y = target.reference_xy[1] + left[1] * -0.47 - forward[1] * -0.062
    yaw = target.reference_heading_rad + math.radians(19.36)
    measurement = measure_alignment(
        target, x=x, y=y, yaw_rad=yaw, speed_mps=0.0, stopped=True
    )
    result = plan_alignment_round(
        target,
        measurement,
        budget=AlignmentBudget(max_rounds=4),
        round_index=1,
        max_lateral_worsening_m=0.10,
    )
    assert result.status != AlignmentRouteStatus.SELECTED


def test_region_margin_rejects_the_boundary_reverse_phase_before_execution() -> None:
    """AB-02-02-05 full-joint-01: the reverse ended 0.03 m from the region
    edge and the real tracking overshoot exited it. With the measured
    tracking margin the reverse must be refused and the forward replacement
    selected."""

    target = bay11_alignment_target(task_id="reach")
    measurement = measure_alignment(
        target,
        x=-4.2427,
        y=-10.7769,
        yaw_rad=-1.417746,
        speed_mps=0.0,
        stopped=True,
    )
    unmargined = plan_alignment_round(
        target,
        measurement,
        budget=AlignmentBudget(max_rounds=4),
        round_index=1,
    )
    assert unmargined.status == AlignmentRouteStatus.SELECTED
    # The reverse terminal pose is infeasible under the production terminal
    # gate; the valid alternative is the forward phase.
    assert unmargined.plan.phase == AlignmentPhase.FORWARD_TO_STAGING

    margined = plan_alignment_round(
        target,
        measurement,
        budget=AlignmentBudget(max_rounds=4),
        round_index=1,
        region_margin_m=0.10,
        max_lateral_worsening_m=0.10,
    )
    assert margined.status == AlignmentRouteStatus.SELECTED
    assert margined.plan.phase == AlignmentPhase.FORWARD_TO_STAGING


def test_forward_phase_covers_the_production_controller_envelope() -> None:
    target = bay11_alignment_target(task_id="reach")
    tolerance = target.tolerances
    measurement = measure_alignment(
        target,
        x=-4.2427,
        y=-10.7769,
        yaw_rad=-1.417746,
        speed_mps=0.0,
        stopped=True,
    )
    result = plan_alignment_round(
        target,
        measurement,
        budget=AlignmentBudget(max_rounds=1),
        round_index=1,
        region_margin_m=0.10,
        max_lateral_worsening_m=0.10,
    )
    assert result.status == AlignmentRouteStatus.SELECTED
    plan = result.plan
    assert plan.phase == AlignmentPhase.FORWARD_TO_STAGING
    # The forward controller may drive to its 0.04 m overshoot allowance; the
    # planned envelope must cover that, not stop at the first 0.02 m crossing.
    assert plan.length_m >= tolerance.longitudinal_m
    assert abs(plan.checks["longitudinal_after_m"]) <= tolerance.longitudinal_m
    assert abs(plan.checks["heading_after_deg"]) <= tolerance.heading_deg
    assert abs(plan.checks["lateral_after_m"]) <= tolerance.lateral_m


def test_line_contract_box_covers_the_measured_straight_stop() -> None:
    target = bay11_alignment_target(task_id="reach")
    staging = _staging(1.38, 0.0)
    reachability = evaluate_alignment_reachability(
        target, staging, terminal_kind="LINE"
    )
    assert reachability.ok is True
    calibration = reachability.calibration
    assert calibration["mode"] == "straight_lead_in_contract_box"
    assert calibration["lateral_m"] == 0.10
    observed = calibration["observed_ab02_02_05"]
    assert abs(observed["lateral_m"]) <= calibration["lateral_m"]
    assert abs(observed["longitudinal_m"]) <= calibration["longitudinal_m"]
    assert abs(observed["heading_deg"]) <= calibration["heading_deg"]


def test_staging_pose_on_the_staging_line_has_no_south_correction_room() -> None:
    """A stop past a staging pose at the Alignment standoff is refused: the
    contract box's south corner crosses the staging line where no forward
    correction is allowed. This is why the planner prefers the 1.38 m
    endpoint, not the 1.22 m one."""

    target = bay11_alignment_target(task_id="reach")
    reachability = evaluate_alignment_reachability(
        target, _staging(1.22, 0.0), terminal_kind="LINE"
    )
    assert reachability.ok is False
    assert any(
        "alignment_phase_unreachable" in reason
        for reason in reachability.reasons
    )
