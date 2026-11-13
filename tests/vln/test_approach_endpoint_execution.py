"""Tests for the selected-endpoint Approach execution contract.

These tests prove the pure data path the navigation runner uses:

    evaluator-selected endpoint -> terminal route/target pose -> arrival gate

They use the production w7 approach route, the production endpoint planner and
the production ``SegmentMonitor``; no CARLA and no mocks.
"""

from __future__ import annotations

import json
import math

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_endpoint_execution import (
    APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    APPROACH_TERMINAL_POSITION_TOLERANCE_M,
    ApproachExecutionTarget,
    ApproachTerminalError,
    TerminalFailureCode,
    classify_terminal_failure,
    load_approach_endpoint_plan,
    plan_approach_terminal,
    terminal_pose_errors,
    terminal_pose_reached,
)
from vln.carla.approach_feasibility import plan_approach_endpoint
from vln.carla.route_control import (
    STOP_SUCCESS,
    STOP_TIMEOUT,
    SegmentMonitor,
    cumulative_lengths,
)
from vln.carla.waypoints import UNDERGROUND_CARPARK_NODES


W7_ROUTE = (
    (UNDERGROUND_CARPARK_NODES["w7"].x, UNDERGROUND_CARPARK_NODES["w7"].y),
    (UNDERGROUND_CARPARK_NODES["w8"].x, UNDERGROUND_CARPARK_NODES["w8"].y),
    (-4.0, -17.74),
)
PARK_ENTRY = (-4.0, -17.74)


def _target(x=-4.0, y=-17.19, yaw_deg=-90.0):
    return ApproachExecutionTarget(
        endpoint_id="staging_s0.550_l+0.000",
        x=x,
        y=y,
        yaw_rad=math.radians(yaw_deg),
    )


def test_terminal_target_keeps_x_y_and_yaw():
    target = _target()
    plan = plan_approach_terminal(
        W7_ROUTE, approach_node_xy=PARK_ENTRY, target=target
    )

    assert plan.target_pose == pytest.approx(
        (target.x, target.y, target.yaw_rad)
    )
    assert plan.target_pose != (PARK_ENTRY[0], PARK_ENTRY[1])
    assert plan.route_points[-1] == pytest.approx((target.x, target.y))
    assert plan.route_points[-2] == pytest.approx(plan.lead_in_xy)
    final_heading = math.atan2(
        plan.route_points[-1][1] - plan.route_points[-2][1],
        plan.route_points[-1][0] - plan.route_points[-2][0],
    )
    assert math.degrees(final_heading) == pytest.approx(-90.0, abs=1e-6)
    assert plan.lead_in_m == pytest.approx(1.5)
    assert plan.join_lateral_m <= 0.5
    # The legacy graph node remains the route identity, not the target pose.
    assert plan.target.endpoint_id == "staging_s0.550_l+0.000"


def test_terminal_route_preserves_the_original_prefix():
    plan = plan_approach_terminal(
        W7_ROUTE, approach_node_xy=PARK_ENTRY, target=_target()
    )

    assert plan.route_points[0] == pytest.approx(W7_ROUTE[0])
    assert plan.route_points[1] == pytest.approx(W7_ROUTE[1])
    length = cumulative_lengths(plan.route_points)[-1]
    assert length == pytest.approx(5.512, abs=0.02)


def test_selected_plan_loads_as_the_execution_target(tmp_path):
    target = bay03_alignment_target(task_id="test-endpoint-execution")
    approach_plan = plan_approach_endpoint(
        task_id="test-endpoint-execution", target=target
    )
    assert approach_plan.selected is not None
    path = tmp_path / "approach_endpoint_plan.json"
    path.write_text(
        json.dumps(approach_plan.to_metadata(), ensure_ascii=False),
        encoding="utf-8",
    )

    execution_target = load_approach_endpoint_plan(path)

    selected = approach_plan.selected.endpoint
    assert execution_target.endpoint_id == selected.endpoint_id
    assert execution_target.x == pytest.approx(selected.x)
    assert execution_target.y == pytest.approx(selected.y)
    assert execution_target.yaw_rad == pytest.approx(selected.yaw_rad)
    assert execution_target.source == selected.source

    terminal = plan_approach_terminal(
        W7_ROUTE, approach_node_xy=PARK_ENTRY, target=execution_target
    )
    assert terminal.target_pose == pytest.approx(
        (selected.x, selected.y, selected.yaw_rad)
    )


def test_endpoint_without_yaw_is_refused(tmp_path):
    path = tmp_path / "plan.json"
    path.write_text(
        json.dumps(
            {
                "status": "selected",
                "selected": {
                    "endpoint": {
                        "endpoint_id": "no_yaw",
                        "x": -4.0,
                        "y": -17.19,
                    }
                },
            }
        ),
        encoding="utf-8",
    )

    with pytest.raises(ApproachTerminalError) as excinfo:
        load_approach_endpoint_plan(path)
    assert excinfo.value.code == TerminalFailureCode.ROUTE_PLANNING_FAILED


def test_no_feasible_plan_is_refused_not_fallen_back(tmp_path):
    path = tmp_path / "plan.json"
    path.write_text(
        json.dumps({"status": "no_feasible_endpoint", "selected": None}),
        encoding="utf-8",
    )

    with pytest.raises(ApproachTerminalError) as excinfo:
        load_approach_endpoint_plan(path)
    assert excinfo.value.code == TerminalFailureCode.NO_FEASIBLE_ENDPOINT


def test_endpoint_off_the_route_is_unreachable():
    target = _target(x=-3.3, y=-17.19)

    with pytest.raises(ApproachTerminalError) as excinfo:
        plan_approach_terminal(
            W7_ROUTE, approach_node_xy=PARK_ENTRY, target=target
        )
    assert excinfo.value.code == TerminalFailureCode.ENDPOINT_UNREACHABLE
    assert target.pose != (PARK_ENTRY[0], PARK_ENTRY[1])


def test_endpoint_too_far_from_approach_node_is_unreachable():
    target = _target(x=-6.0, y=-17.19)

    with pytest.raises(ApproachTerminalError) as excinfo:
        plan_approach_terminal(
            W7_ROUTE, approach_node_xy=PARK_ENTRY, target=target
        )
    assert excinfo.value.code == TerminalFailureCode.ENDPOINT_UNREACHABLE


def test_terminal_pose_requires_position_and_heading():
    target = _target()
    ok = terminal_pose_errors(-4.01, -17.18, math.radians(-89.8), target)
    position_only = terminal_pose_errors(-4.01, -17.18, math.radians(-80.0), target)
    far = terminal_pose_errors(-4.30, -17.18, math.radians(-90.0), target)

    assert terminal_pose_reached(
        ok,
        position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
        heading_tolerance_deg=APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    )
    assert not terminal_pose_reached(
        position_only,
        position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
        heading_tolerance_deg=APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    )
    assert (
        classify_terminal_failure(
            position_only,
            position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
            heading_tolerance_deg=APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
        )
        == TerminalFailureCode.TERMINAL_HEADING_NOT_REACHED
    )
    assert (
        classify_terminal_failure(
            far,
            position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
            heading_tolerance_deg=APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
        )
        == TerminalFailureCode.TERMINAL_POSE_NOT_REACHED
    )


def test_segment_monitor_does_not_accept_position_only_arrival():
    monitor = SegmentMonitor(
        goal_x=0.0,
        goal_y=0.0,
        start_t=0.0,
        arrival_radius_m=0.10,
        max_sim_seconds=30.0,
        goal_heading_rad=0.0,
        heading_tolerance_rad=math.radians(2.0),
    )

    reason_at_position_only = monitor.update(
        t=0.1,
        x=0.05,
        y=0.0,
        speed_mps=0.05,
        progress_s=1.0,
        cross_track_m=0.0,
        blocked=False,
        yaw_rad=math.radians(10.0),
    )
    assert reason_at_position_only is None
    assert monitor.stop_reason is None

    reason_with_heading = monitor.update(
        t=0.2,
        x=0.02,
        y=0.0,
        speed_mps=0.05,
        progress_s=1.0,
        cross_track_m=0.0,
        blocked=False,
        yaw_rad=math.radians(1.0),
    )
    assert reason_with_heading == STOP_SUCCESS


def test_segment_monitor_legacy_arrival_is_unchanged():
    monitor = SegmentMonitor(
        goal_x=0.0, goal_y=0.0, start_t=0.0, arrival_radius_m=0.10
    )
    reason = monitor.update(
        t=0.1,
        x=0.05,
        y=0.0,
        speed_mps=0.05,
        progress_s=1.0,
        cross_track_m=0.0,
        blocked=False,
    )
    assert reason == STOP_SUCCESS


def test_terminal_timeout_with_bad_pose_maps_to_pose_failure():
    monitor = SegmentMonitor(
        goal_x=0.0,
        goal_y=0.0,
        start_t=0.0,
        arrival_radius_m=0.05,
        max_sim_seconds=0.1,
        goal_heading_rad=0.0,
        heading_tolerance_rad=math.radians(2.0),
    )
    reason = monitor.update(
        t=0.2,
        x=0.5,
        y=0.0,
        speed_mps=0.05,
        progress_s=1.0,
        cross_track_m=0.0,
        blocked=False,
        yaw_rad=0.0,
    )
    assert reason == STOP_TIMEOUT
    errors = terminal_pose_errors(0.5, 0.0, 0.0, _target())
    assert (
        classify_terminal_failure(
            errors,
            position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
            heading_tolerance_deg=APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
        )
        == TerminalFailureCode.TERMINAL_POSE_NOT_REACHED
    )
