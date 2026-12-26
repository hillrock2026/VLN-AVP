"""Offline regression for the AB-02-02-07 Entry failure.

full-joint-02 stopped at ``(-9.4758, -16.3864, -168.8838 deg)`` with
``terminal_heading=11.1162`` and no terminal correction, because the live
worker used the bay03 default correction box. These tests replay that exact
pose against the measured bay11 route: the legacy box must refuse it, the
bay-derived box must accept it, and the bounded reverse/forward correction law
must finish inside the bay within the existing 0.25 m / 5 deg gate.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.entry_scene import build_bay11_entry_route
from vln.carla.entry_terminal import (
    TerminalCorrectionConfig,
    TerminalPhase,
    footprint_bay_penetration_m,
    terminal_box_for_bay,
    terminal_correction_config_for_bay,
    terminal_phase_command,
    terminal_phase_plan,
    terminal_reference_in_box,
)
from vln.carla.parking_geometry import point_in_polygon
from vln.carla.parking_verdict import (
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.refinement_plan import plan_refinement_path
from vln.parking.entry import EntryStability, measure_entry
from vln.parking.refinement import (
    CandidatePose,
    RefinementStability,
    RefinementTolerances,
    measure_refinement,
)

ALIGNMENT_POSE = (-4.2228, -10.9304, math.radians(-81.3826))
FAILED_POSE = (-9.4758, -16.3864, math.radians(-168.8838))
FAILED_ROUTE_S = 9.0802
FAILED_CROSS_TRACK_M = 0.2464


def _route():
    route, _audit = build_bay11_entry_route(
        task_id="ab02-02-08-regression",
        actual_pose=ALIGNMENT_POSE,
        obstacle_points=(),
    )
    return route


def _measurement(route, pose=FAILED_POSE):
    x, y, yaw = pose
    return measure_entry(
        route,
        x=x,
        y=y,
        yaw_rad=yaw,
        speed_mps=0.0,
        stopped=True,
        route_s=FAILED_ROUTE_S,
        cross_track_m=FAILED_CROSS_TRACK_M,
        stability=EntryStability(5, 0.0, 0.0, True),
    )


def test_legacy_bay03_box_refuses_the_bay11_failure_pose() -> None:
    config = TerminalCorrectionConfig()
    assert not terminal_reference_in_box(*FAILED_POSE[:2], config)


def test_bay_derived_box_matches_the_legacy_bay03_envelope() -> None:
    config = terminal_correction_config_for_bay(BAY03_POLYGON)
    assert (config.terminal_box_x_min, config.terminal_box_x_max) == (-10.8, -6.8)
    assert (config.terminal_box_y_min, config.terminal_box_y_max) == (-22.3, -19.6)


def test_bay11_box_is_placed_on_the_measured_bay() -> None:
    x_min, x_max, y_min, y_max = terminal_box_for_bay(BAY11_POLYGON)
    assert (x_min, x_max) == (-10.8, -6.8)
    assert y_min == pytest.approx(-17.3)
    assert y_max == pytest.approx(-14.6)


def test_bay11_box_accepts_the_failure_pose() -> None:
    config = terminal_correction_config_for_bay(BAY11_POLYGON)
    assert terminal_reference_in_box(*FAILED_POSE[:2], config)


def test_small_bay_has_no_validated_terminal_envelope() -> None:
    small = ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0))
    try:
        terminal_box_for_bay(small)
    except ValueError as error:
        assert "too small" in str(error)
    else:  # pragma: no cover - fail closed if the guard disappears
        raise AssertionError("a small bay must not inherit the bay03 envelope")


def test_penetration_is_zero_only_when_the_footprint_is_inside() -> None:
    inside = footprint_bay_penetration_m(
        -9.5, -16.14, math.pi, PARKING_FOOTPRINT, BAY11_POLYGON
    )
    assert inside == 0.0
    outside = footprint_bay_penetration_m(
        *FAILED_POSE, PARKING_FOOTPRINT, BAY11_POLYGON
    )
    assert outside > 0.4
    corners = PARKING_FOOTPRINT.corners(*FAILED_POSE)
    assert not all(point_in_polygon(px, py, BAY11_POLYGON) for px, py in corners)


def test_failure_trace_is_below_the_penetration_guard() -> None:
    # Start of the last Entry segment in full-joint-02. The real exit was
    # 0.694 m, so the 0.75 m bounded stop must not interrupt the approach that
    # the terminal correction then recovers.
    route = _route()
    x, y = -8.788, -16.401
    yaw = math.radians(-161.56)
    s = 8.40
    current = footprint_bay_penetration_m(
        x, y, yaw, PARKING_FOOTPRINT, BAY11_POLYGON
    )
    route_x, route_y = route.point_at_s(s)
    look_s = min(route.length_m, s + 0.30)
    look_x, look_y = route.point_at_s(look_s)
    predicted = footprint_bay_penetration_m(
        look_x + (x - route_x),
        look_y + (y - route_y),
        route.tangent_at_s(look_s),
        PARKING_FOOTPRINT,
        BAY11_POLYGON,
    )
    assert current == pytest.approx(0.694, abs=0.005)
    assert max(current, predicted) < 0.75


def test_deeper_exit_exceeds_the_bounded_stop() -> None:
    x, y = FAILED_POSE[0], FAILED_POSE[1] - 0.50
    depth = footprint_bay_penetration_m(
        x, y, FAILED_POSE[2], PARKING_FOOTPRINT, BAY11_POLYGON
    )
    assert depth > 0.75


def _simulate_phase(route, pose, phase, config, *, yaw_response_factor):
    x, y, yaw = pose
    measurement = _measurement(route, pose)
    plan = terminal_phase_plan(route, measurement, phase, config=config)
    speed = 0.0
    travelled = 0.0
    sim_seconds = 0.0
    for _ in range(4000):
        command = terminal_phase_command(
            plan,
            x=x,
            y=y,
            yaw_rad=yaw,
            speed_mps=speed,
            travelled_m=travelled,
            sim_seconds=sim_seconds,
            config=config,
        )
        if command.done:
            break
        if command.command.throttle > 0.0:
            speed = min(plan.speed_cap_mps, speed + 0.12 * 0.05)
        else:
            speed = max(0.0, speed - 0.5 * 0.05)
        if speed < 0.01:
            speed = plan.speed_cap_mps
        sign = -1.0 if plan.reverse else 1.0
        yaw += (
            yaw_response_factor
            * (math.tan(command.command.steer) / 3.0)
            * sign
            * speed
            * 0.05
        )
        x += math.cos(yaw) * sign * speed * 0.05
        y += math.sin(yaw) * sign * speed * 0.05
        travelled += speed * 0.05
        sim_seconds += 0.05
    return (x, y, yaw), travelled


def test_bay11_refinement_receives_the_same_bay_derived_box() -> None:
    current = measure_refinement(
        x=-9.412,
        y=-16.217,
        yaw_rad=math.radians(-179.26),
        speed_mps=0.0,
        stopped=True,
        center=BAY11_CENTER,
        bay_heading_rad=math.pi,
        bay_polygon=BAY11_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        stability=RefinementStability(3, 0.0, 0.0, True),
        collision_count=0,
    )
    target = CandidatePose(
        x=BAY11_CENTER[0],
        y=BAY11_CENTER[1],
        heading_rad=math.pi,
        heading_error_deg=0.0,
        distance_to_center_m=0.0,
        footprint_corners=PARKING_FOOTPRINT.corners(
            BAY11_CENTER[0], BAY11_CENTER[1], math.pi
        ),
        footprint_inside_bay=True,
        boundary_clearance_m=0.31,
        obstacle_clearance_m=None,
        accepted=True,
    )
    plan = plan_refinement_path(
        current,
        target,
        bay_polygon=BAY11_POLYGON,
        bay_center=BAY11_CENTER,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=RefinementTolerances(),
    )
    assert plan.ok, plan.reasons
    assert plan.config.terminal_box_x_min == -10.8
    assert plan.config.terminal_box_x_max == -6.8
    assert plan.config.terminal_box_y_min == pytest.approx(-17.3)
    assert plan.config.terminal_box_y_max == pytest.approx(-14.6)


def test_failed_pose_is_recoverable_inside_the_bay() -> None:
    route = _route()
    config = terminal_correction_config_for_bay(BAY11_POLYGON)
    for yaw_response_factor in (0.67, 1.0):
        pose = FAILED_POSE
        total = 0.0
        for phase in (
            TerminalPhase.REVERSE_ALIGN,
            TerminalPhase.FORWARD_RETURN,
        ):
            pose, travelled = _simulate_phase(
                route,
                pose,
                phase,
                config,
                yaw_response_factor=yaw_response_factor,
            )
            total += travelled
        x, y, yaw = pose
        assert total < 5.0
        assert math.hypot(x - route.target_pose[0], y - route.target_pose[1]) <= 0.25
        heading_error = abs(
            math.degrees(
                (yaw - route.target_heading_rad + math.pi) % (2.0 * math.pi)
                - math.pi
            )
        )
        assert heading_error <= 5.0
        assert all(
            point_in_polygon(px, py, BAY11_POLYGON)
            for px, py in PARKING_FOOTPRINT.corners(x, y, yaw)
        )
