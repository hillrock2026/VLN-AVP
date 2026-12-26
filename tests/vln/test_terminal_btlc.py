"""Bounded Terminal Lookahead Correction (BTLC) regression tests.

The correction only shortens the steering denominator on a connector-enabled
terminal route whose Pure Pursuit target is already clamped to the endpoint.
These tests prove the bounded behaviour offline; they are not CARLA evidence.
"""

from __future__ import annotations

import math

import pytest

from vln.carla import (
    STOP_SUCCESS,
    SegmentMonitor,
    cumulative_lengths,
    point_at_s,
    pure_pursuit_command,
)
from vln.carla.approach_endpoint_execution import (
    ApproachExecutionTarget,
    terminal_endpoint_passed,
    terminal_pose_errors,
)
from vln.carla.route_control import (
    MAX_STEER_EFF,
    TERMINAL_LOOKAHEAD_MIN_M,
    WHEELBASE,
    clamp,
    wrap_angle,
)

ROUTE = ((0.0, 0.0), (0.0, -10.0))
CUMULATIVE = cumulative_lengths(ROUTE)
ENDPOINT_X = 0.0
ENDPOINT_Y = -10.0
ENDPOINT_YAW_RAD = -math.pi / 2.0


def _terminal_state(distance_m: float, *, heading_error_deg: float = 2.0):
    # Heading error is yaw - endpoint heading. A positive error means the
    # vehicle points left of the endpoint direction, so Pure Pursuit steers
    # right (negative steer).
    x = ENDPOINT_X
    y = ENDPOINT_Y + float(distance_m)
    yaw_rad = ENDPOINT_YAW_RAD + math.radians(heading_error_deg)
    s = clamp(float(CUMULATIVE[-1]) - float(distance_m), 0.0, CUMULATIVE[-1])
    return x, y, yaw_rad, s


def _terminal_command(
    distance_m: float,
    *,
    connector_terminal: bool = True,
    heading_error_deg: float = 2.0,
    lookahead_m: float = 1.53,
    speed_mps: float = 0.15,
    distance_to_goal_m: float | None = None,
    goal_slowdown_distance_m: float = 1.5,
):
    x, y, yaw_rad, s = _terminal_state(
        distance_m, heading_error_deg=heading_error_deg
    )
    return pure_pursuit_command(
        x=x,
        y=y,
        yaw_rad=yaw_rad,
        speed_mps=speed_mps,
        points=ROUTE,
        cumulative=CUMULATIVE,
        s=s,
        distance_to_goal_m=(
            abs(float(distance_m))
            if distance_to_goal_m is None
            else float(distance_to_goal_m)
        ),
        lookahead_base=lookahead_m,
        lookahead_gain=0.0,
        lookahead_min=lookahead_m,
        lookahead_max=lookahead_m,
        goal_slowdown_distance_m=goal_slowdown_distance_m,
        goal_speed_mps=0.15,
        speed_cap_mps=0.5,
        connector_terminal=connector_terminal,
    )


def _legacy_steer(
    *,
    x: float,
    y: float,
    yaw_rad: float,
    s: float,
    lookahead_m: float,
) -> float:
    """The pre-BTLC steering law, computed independently of the controller."""

    target = point_at_s(ROUTE, CUMULATIVE, min(CUMULATIVE[-1], s + lookahead_m))
    alpha = wrap_angle(math.atan2(target[1] - y, target[0] - x) - yaw_rad)
    delta = math.atan2(2.0 * WHEELBASE * math.sin(alpha), lookahead_m)
    return clamp(delta / MAX_STEER_EFF, -0.9, 0.9)


# ----------------------------------------------------------------------
# Activation and effective distance
# ----------------------------------------------------------------------


def test_two_metres_keeps_the_legacy_control_even_when_clamped() -> None:
    # A 2.5 m nominal lookahead clamps the target at d=2.0 m, so this case
    # isolates the 1.5 m activation range from the clamp condition.
    command, info = _terminal_command(2.0, lookahead_m=2.5)
    legacy, _ = _terminal_command(
        2.0, lookahead_m=2.5, connector_terminal=False
    )
    assert info.btlc_active is False
    assert info.lookahead_effective_m == pytest.approx(2.5)
    assert command.steer == legacy.steer
    assert command.throttle == legacy.throttle
    assert command.brake == legacy.brake


def test_one_metre_uses_the_measured_distance() -> None:
    command, info = _terminal_command(1.0)
    assert info.btlc_active is True
    assert info.lookahead_effective_m == pytest.approx(1.0)
    alpha = math.radians(info.alpha_deg)
    expected = clamp(
        math.atan2(2.0 * WHEELBASE * math.sin(alpha), 1.0) / MAX_STEER_EFF,
        -0.9,
        0.9,
    )
    assert command.steer == pytest.approx(expected)


def test_half_metre_uses_the_minimum() -> None:
    command, info = _terminal_command(0.5)
    assert info.btlc_active is True
    assert info.lookahead_effective_m == pytest.approx(TERMINAL_LOOKAHEAD_MIN_M)
    alpha = math.radians(info.alpha_deg)
    expected = clamp(
        math.atan2(2.0 * WHEELBASE * math.sin(alpha), TERMINAL_LOOKAHEAD_MIN_M)
        / MAX_STEER_EFF,
        -0.9,
        0.9,
    )
    assert command.steer == pytest.approx(expected)


def test_ten_centimetres_uses_the_minimum() -> None:
    _, info = _terminal_command(0.1)
    assert info.btlc_active is True
    assert info.lookahead_effective_m == pytest.approx(TERMINAL_LOOKAHEAD_MIN_M)


@pytest.mark.parametrize("distance_m", [1e-9, 1e-6, 1e-3, 0.0])
def test_near_zero_distance_stays_finite_and_bounded(distance_m: float) -> None:
    command, info = _terminal_command(distance_m)
    assert math.isfinite(command.steer)
    assert math.isfinite(command.throttle)
    assert math.isfinite(command.brake)
    assert -0.9 <= command.steer <= 0.9
    if distance_m == 0.0:
        # The endpoint direction is undefined exactly at the vehicle; the
        # correction must stand down rather than amplify a numeric artefact.
        assert info.btlc_active is False
        assert info.lookahead_effective_m == pytest.approx(1.53)
    else:
        assert info.btlc_active is True
        assert info.lookahead_effective_m == pytest.approx(
            TERMINAL_LOOKAHEAD_MIN_M
        )


def test_activation_boundary_at_one_and_a_half_metres_is_inclusive() -> None:
    _, inside = _terminal_command(1.5)
    assert inside.btlc_active is True
    assert inside.lookahead_effective_m == pytest.approx(1.5)

    _, outside = _terminal_command(1.5 + 2e-9)
    assert outside.btlc_active is False
    assert outside.lookahead_effective_m == pytest.approx(1.53)


# ----------------------------------------------------------------------
# Path isolation
# ----------------------------------------------------------------------


def test_non_connector_path_is_unchanged() -> None:
    points = ((0.0, 0.0), (3.0, 0.0), (3.0, -4.0), (1.0, -8.0))
    cumulative = cumulative_lengths(points)
    kwargs = dict(
        x=2.0,
        y=-5.0,
        yaw_rad=math.radians(-100.0),
        speed_mps=0.3,
        s=6.0,
        distance_to_goal_m=1.0,
    )
    command, info = pure_pursuit_command(
        points=points,
        cumulative=cumulative,
        lookahead_base=1.5,
        lookahead_gain=0.0,
        lookahead_min=1.5,
        lookahead_max=1.5,
        **kwargs,
    )
    # The route ends 3.6 m away, so no terminal correction may apply even if
    # the caller were to mark it; the default call is the legacy law.
    assert info.btlc_active is False
    target = point_at_s(points, cumulative, min(cumulative[-1], 6.0 + 1.5))
    alpha = wrap_angle(
        math.atan2(target[1] - 2.0, target[0] - (-5.0)) - math.radians(-100.0)
    )
    delta = math.atan2(2.0 * WHEELBASE * math.sin(alpha), 1.5)
    assert command.steer == pytest.approx(
        clamp(delta / MAX_STEER_EFF, -0.9, 0.9)
    )


def test_connector_without_endpoint_clamp_is_unchanged() -> None:
    # d=3.0 m but the nominal target is still on the path, not the endpoint.
    command, info = _terminal_command(3.0)
    x, y, yaw_rad, s = _terminal_state(3.0)
    assert info.btlc_active is False
    assert info.lookahead_effective_m == pytest.approx(1.53)
    assert command.steer == pytest.approx(
        _legacy_steer(x=x, y=y, yaw_rad=yaw_rad, s=s, lookahead_m=1.53)
    )


def test_high_curvature_section_beyond_the_range_is_bit_identical() -> None:
    points = (
        (0.0, 0.0),
        (0.4, -1.5),
        (1.4, -3.0),
        (2.2, -4.5),
        (2.2, -7.0),
        (2.2, -9.0),
    )
    cumulative = cumulative_lengths(points)
    kwargs = dict(
        x=2.2,
        y=-6.0,
        yaw_rad=math.radians(-80.0),
        speed_mps=0.5,
        points=points,
        cumulative=cumulative,
        s=4.5,
        distance_to_goal_m=3.0,
        lookahead_base=1.5,
        lookahead_gain=0.2,
        lookahead_min=1.2,
        lookahead_max=2.5,
        goal_slowdown_distance_m=1.5,
        goal_speed_mps=0.15,
        speed_cap_mps=0.5,
    )
    legacy, legacy_info = pure_pursuit_command(
        connector_terminal=False, **kwargs
    )
    marked, marked_info = pure_pursuit_command(
        connector_terminal=True, **kwargs
    )
    assert marked_info.btlc_active is False
    assert legacy_info.target_x == marked_info.target_x
    assert legacy_info.target_y == marked_info.target_y
    assert legacy.steer == marked.steer
    assert legacy.throttle == marked.throttle
    assert legacy.brake == marked.brake


def test_overshoot_dead_zone_with_target_behind_is_not_corrected() -> None:
    # 5 cm past the endpoint: inside the 0.10 m overshoot guard but with the
    # target behind the vehicle, so BTLC must stand down.
    command, info = _terminal_command(-0.05)
    legacy, legacy_info = _terminal_command(-0.05, connector_terminal=False)
    assert info.btlc_active is False
    assert info.lookahead_effective_m == pytest.approx(1.53)
    assert abs(info.alpha_deg) > 90.0
    assert command.steer == legacy.steer
    assert legacy_info.target_x == info.target_x


# ----------------------------------------------------------------------
# Safety behaviour
# ----------------------------------------------------------------------


def test_r2_nearest_point_does_not_report_stop_success() -> None:
    # R2 step 393: position error 0.002 m, heading error -2.028 deg.
    yaw_rad = ENDPOINT_YAW_RAD + math.radians(-2.028)
    monitor = SegmentMonitor(
        goal_x=ENDPOINT_X,
        goal_y=ENDPOINT_Y,
        start_t=0.0,
        start_progress_s=0.0,
        arrival_radius_m=0.05,
        max_sim_seconds=90.0,
        goal_heading_rad=ENDPOINT_YAW_RAD,
        heading_tolerance_rad=math.radians(1.5),
    )
    reason = monitor.update(
        t=1.0,
        x=ENDPOINT_X,
        y=ENDPOINT_Y + 0.002,
        speed_mps=0.1,
        progress_s=1.0,
        cross_track_m=0.002,
        blocked=False,
        yaw_rad=yaw_rad,
    )
    assert reason != STOP_SUCCESS
    assert reason is None
    assert abs(math.degrees(monitor.heading_error_rad)) == pytest.approx(
        2.028, abs=1e-3
    )


def test_existing_overshoot_threshold_is_unchanged() -> None:
    target = ApproachExecutionTarget(
        endpoint_id="btlc-test",
        x=ENDPOINT_X,
        y=ENDPOINT_Y,
        yaw_rad=ENDPOINT_YAW_RAD,
    )
    errors_at_tolerance = terminal_pose_errors(
        0.0, ENDPOINT_Y - 0.10, ENDPOINT_YAW_RAD, target
    )
    past_tolerance = terminal_pose_errors(
        0.0, ENDPOINT_Y - 0.1001, ENDPOINT_YAW_RAD, target
    )
    assert terminal_endpoint_passed(
        errors_at_tolerance, position_tolerance_m=0.10
    ) is False
    assert terminal_endpoint_passed(
        past_tolerance, position_tolerance_m=0.10
    ) is True


def test_btlc_steering_stays_inside_the_existing_limit() -> None:
    command, info = _terminal_command(0.1, heading_error_deg=30.0)
    assert info.btlc_active is True
    assert command.steer == pytest.approx(-0.9)
    assert -0.9 <= command.steer <= 0.9


def test_speed_control_uses_the_nominal_steering_magnitude() -> None:
    # At 6 deg heading error, nominal steer is ~0.31 while the corrected steer
    # is ~0.71 (above the 0.45 speed-schedule threshold). The throttle/brake
    # law must stay on the pre-BTLC steering magnitude.
    corrected, corrected_info = _terminal_command(
        1.0,
        lookahead_m=2.5,
        heading_error_deg=-6.0,
        speed_mps=3.0,
        distance_to_goal_m=10.0,
        goal_slowdown_distance_m=6.0,
    )
    legacy, legacy_info = _terminal_command(
        1.0,
        lookahead_m=2.5,
        heading_error_deg=-6.0,
        speed_mps=3.0,
        distance_to_goal_m=10.0,
        goal_slowdown_distance_m=6.0,
        connector_terminal=False,
    )
    assert corrected_info.btlc_active is True
    assert corrected.steer != legacy.steer
    assert corrected.throttle == legacy.throttle
    assert corrected.brake == legacy.brake
    assert legacy_info.v_target == pytest.approx(corrected_info.v_target)
