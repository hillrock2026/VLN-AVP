"""Offline tests for the shared 01B controller, safety verdict and monitor.

These are the exact rules the CARLA scripts execute. A passing test proves the
rule; it is not evidence that a vehicle moved.
"""

from __future__ import annotations

import math

import pytest

from vln.carla import (
    STOP_OBSTACLE,
    STOP_OFF_ROUTE,
    STOP_STUCK,
    STOP_SUCCESS,
    STOP_TIMEOUT,
    SegmentMonitor,
    cumulative_lengths,
    forward_safety_verdict,
    forward_stop_threshold,
    point_at_s,
    project_to_path,
    pure_pursuit_command,
)


# ----------------------------------------------------------------------
# Geometry helpers
# ----------------------------------------------------------------------


def test_arc_length_projection_and_sampling() -> None:
    points = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]
    cumulative = cumulative_lengths(points)
    assert cumulative == [0.0, 3.0, 7.0]
    assert point_at_s(points, cumulative, 4.0) == (3.0, 1.0)
    s, px, py, distance = project_to_path(points, cumulative, 3.5, 2.0)
    assert s == pytest.approx(5.0)
    assert (px, py) == (3.0, 2.0)
    assert distance == pytest.approx(0.5)


def test_projection_minimum_prevents_rewinding() -> None:
    points = [(0.0, 0.0), (10.0, 0.0)]
    cumulative = cumulative_lengths(points)
    s, _, _, _ = project_to_path(points, cumulative, 1.0, 0.5, s_min=6.0)
    assert s >= 5.0


def test_projection_window_keeps_a_self_intersecting_route_on_its_start_leg() -> None:
    # A loop whose return leg ends next to the start. The global closest point
    # is the return leg; the local progress window must keep the start leg.
    points = [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (0.0, 5.0), (0.0, 0.2)]
    cumulative = cumulative_lengths(points)
    global_s, _, _, _ = project_to_path(points, cumulative, 0.0, 0.3)
    assert global_s > 20.0
    s, px, py, distance = project_to_path(
        points, cumulative, 0.0, 0.3, 0.0, window_m=10.0
    )
    assert s <= 10.0
    assert (px, py) == pytest.approx((0.0, 0.0))
    assert distance == pytest.approx(0.3)


# ----------------------------------------------------------------------
# Pure Pursuit: sign, bounds and goal slowdown
# ----------------------------------------------------------------------


def test_straight_route_has_near_zero_steer_and_positive_throttle() -> None:
    points = [(0.0, 0.0), (10.0, 0.0)]
    cumulative = cumulative_lengths(points)
    command, info = pure_pursuit_command(
        x=0.0,
        y=0.0,
        yaw_rad=0.0,
        speed_mps=0.0,
        points=points,
        cumulative=cumulative,
        s=0.0,
        distance_to_goal_m=10.0,
    )
    assert abs(command.steer) < 1e-9
    assert 0.0 < command.throttle <= 0.55
    assert command.brake == 0.0
    assert info.v_target == pytest.approx(4.0)


def test_right_and_left_turns_produce_the_correct_steer_sign() -> None:
    right_points = [(0.0, 0.0), (5.0, 0.0), (5.0, -5.0)]
    right_cum = cumulative_lengths(right_points)
    right, _ = pure_pursuit_command(
        x=2.0,
        y=0.0,
        yaw_rad=0.0,
        speed_mps=2.0,
        points=right_points,
        cumulative=right_cum,
        s=2.0,
        distance_to_goal_m=8.0,
    )
    assert right.steer < 0.0

    left_points = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)]
    left_cum = cumulative_lengths(left_points)
    left, _ = pure_pursuit_command(
        x=2.0,
        y=0.0,
        yaw_rad=0.0,
        speed_mps=2.0,
        points=left_points,
        cumulative=left_cum,
        s=2.0,
        distance_to_goal_m=8.0,
    )
    assert left.steer > 0.0


@pytest.mark.parametrize("yaw_deg", [-180.0, -90.0, 0.0, 90.0, 179.0])
def test_control_values_stay_inside_the_carla_controller_bounds(yaw_deg: float) -> None:
    points = [(0.0, 0.0), (4.0, 1.0), (4.0, 8.0)]
    cumulative = cumulative_lengths(points)
    command, _ = pure_pursuit_command(
        x=1.0,
        y=0.0,
        yaw_rad=math.radians(yaw_deg),
        speed_mps=5.0,
        points=points,
        cumulative=cumulative,
        s=3.0,
        distance_to_goal_m=6.0,
    )
    assert -0.9 <= command.steer <= 0.9
    assert 0.0 <= command.throttle <= 0.55
    assert 0.0 <= command.brake <= 0.8


def test_goal_slowdown_caps_the_target_speed() -> None:
    points = [(0.0, 0.0), (10.0, 0.0)]
    cumulative = cumulative_lengths(points)
    _, info = pure_pursuit_command(
        x=0.0,
        y=0.0,
        yaw_rad=0.0,
        speed_mps=0.0,
        points=points,
        cumulative=cumulative,
        s=0.0,
        distance_to_goal_m=1.0,
        goal_slowdown_distance_m=2.5,
        goal_speed_mps=1.2,
    )
    assert info.v_target == pytest.approx(1.2)


def test_optional_speed_cap_limits_the_target_speed() -> None:
    points = [(0.0, 0.0), (10.0, 0.0)]
    cumulative = cumulative_lengths(points)
    command, info = pure_pursuit_command(
        x=0.0,
        y=0.0,
        yaw_rad=0.0,
        speed_mps=0.0,
        points=points,
        cumulative=cumulative,
        s=0.0,
        distance_to_goal_m=10.0,
        speed_cap_mps=0.8,
    )
    assert info.v_target == pytest.approx(0.8)
    assert command.throttle == pytest.approx(0.12 + 0.35 * 0.8)
    assert command.brake == 0.0


def test_invalid_speed_cap_is_rejected() -> None:
    with pytest.raises(ValueError):
        pure_pursuit_command(
            x=0.0,
            y=0.0,
            yaw_rad=0.0,
            speed_mps=0.0,
            points=[(0.0, 0.0), (10.0, 0.0)],
            cumulative=[0.0, 10.0],
            s=0.0,
            distance_to_goal_m=10.0,
            speed_cap_mps=0.0,
        )


# ----------------------------------------------------------------------
# Forward safety verdict (01B rule)
# ----------------------------------------------------------------------


def test_forward_stop_threshold_is_speed_dependent_and_capped() -> None:
    assert forward_stop_threshold(0.0) == 3.0
    assert forward_stop_threshold(2.0) == 5.0
    assert forward_stop_threshold(10.0) == 8.0


def test_obstacle_inside_stop_distance_blocks() -> None:
    verdict = forward_safety_verdict(
        min_hit_m=2.0, speed_mps=0.0, ground_z=[5.80, 5.80, 5.80]
    )
    assert verdict.blocked is True
    assert verdict.obstacle_hit is True
    assert verdict.ground_bad is False


def test_clear_corridor_and_floor_do_not_block() -> None:
    verdict = forward_safety_verdict(
        min_hit_m=None, speed_mps=4.0, ground_z=[5.80, 5.80, 5.80]
    )
    assert verdict.blocked is False


@pytest.mark.parametrize("ground", [[None], [6.10], [5.80, None]])
def test_missing_or_raised_ground_blocks(ground: list) -> None:
    verdict = forward_safety_verdict(
        min_hit_m=None, speed_mps=1.0, ground_z=ground
    )
    assert verdict.blocked is True
    assert verdict.ground_bad is True


# ----------------------------------------------------------------------
# Segment monitor: arrival / obstacle / off-route / stuck / timeout
# ----------------------------------------------------------------------


def _monitor(**overrides) -> SegmentMonitor:
    parameters = dict(
        goal_x=10.0,
        goal_y=0.0,
        start_t=0.0,
        arrival_radius_m=1.0,
        max_sim_seconds=30.0,
    )
    parameters.update(overrides)
    return SegmentMonitor(**parameters)


def test_arrival_is_success() -> None:
    monitor = _monitor()
    reason = monitor.update(
        t=1.0, x=9.5, y=0.0, speed_mps=1.0, progress_s=9.5, cross_track_m=0.0, blocked=False
    )
    assert reason == STOP_SUCCESS


def test_blocked_corridor_is_obstacle_and_takes_precedence_over_timeout() -> None:
    monitor = _monitor(max_sim_seconds=1.0)
    reason = monitor.update(
        t=2.0, x=5.0, y=0.0, speed_mps=2.0, progress_s=5.0, cross_track_m=0.0, blocked=True
    )
    assert reason == STOP_OBSTACLE


def test_no_progress_while_stopped_is_stuck() -> None:
    monitor = _monitor()
    reason = monitor.update(
        t=6.0, x=0.0, y=0.0, speed_mps=0.0, progress_s=0.0, cross_track_m=0.0, blocked=False
    )
    assert reason == STOP_STUCK


def test_sustained_cross_track_error_is_off_route() -> None:
    monitor = _monitor()
    first = monitor.update(
        t=1.0, x=5.0, y=3.0, speed_mps=2.0, progress_s=5.0, cross_track_m=3.0, blocked=False
    )
    assert first is None
    second = monitor.update(
        t=2.5, x=6.0, y=3.0, speed_mps=2.0, progress_s=6.0, cross_track_m=3.0, blocked=False
    )
    assert second == STOP_OFF_ROUTE


def test_sim_time_limit_is_timeout() -> None:
    monitor = _monitor(max_sim_seconds=4.0)
    reason = monitor.update(
        t=5.0, x=5.0, y=0.0, speed_mps=3.0, progress_s=5.0, cross_track_m=0.0, blocked=False
    )
    assert reason == STOP_TIMEOUT


def test_stop_reason_is_sticky() -> None:
    monitor = _monitor()
    monitor.update(
        t=1.0, x=9.5, y=0.0, speed_mps=1.0, progress_s=9.5, cross_track_m=0.0, blocked=False
    )
    second = monitor.update(
        t=2.0, x=0.0, y=0.0, speed_mps=0.0, progress_s=0.0, cross_track_m=0.0, blocked=True
    )
    assert second == STOP_SUCCESS
    assert monitor.to_metadata()["stop_reason"] == STOP_SUCCESS
