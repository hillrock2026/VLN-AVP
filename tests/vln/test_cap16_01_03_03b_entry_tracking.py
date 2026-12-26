"""CAP-16-01-03-03B: Entry tracking regression tests (accepted baseline).

Two candidate controller changes were implemented, tested and then rejected on
the evidence before this file was finalised:

* a heading-priority gain schedule (cross 1.5 -> 0.5, heading 0.1 -> 0.5):
  reduced the real heading lag but grew the inside cross-track to 0.4725 m and
  tripped the production `segment_cross_track_worsened` progress rule
  (live run-01, PARTIAL);
* a delayed/asymmetric curvature window: kept the old route's production
  preview feasible only by changing the selected candidate route, and made the
  old route's preview worse (wall 0.635 -> 0.787 m).

The production Entry controller therefore remains the accepted baseline: the
shared `parking_track_command` with the validated 1.5/0.1 (arc) and 2.5/0.3
(final) gains, no override. These tests pin that baseline and its gates using
only the real production functions.

No CARLA, Kernel or model call is involved.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.bay_boundary import (
    entry_bay_boundary_for_route,
    evaluate_entry_boundary_guard,
)
from vln.carla.entry_control import entry_segment_command
from vln.carla.entry_route import build_segments
from vln.carla.parking_control import parking_track_command
from vln.carla.parking_geometry import path_curvature_at_s
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.route_control import (
    cumulative_lengths,
    project_to_path,
    wrap_angle,
)
from vln.parking.entry import (
    EntryRoute,
    EntryStability,
    EntryTolerances,
    entry_route_hash,
    measure_entry,
)

LIMIT_M = 0.75


def _make_route(
    points,
    *,
    target=(-9.5, -21.3),
    target_heading_rad=math.pi,
    max_segment_distance_m=4.2,
) -> EntryRoute:
    pts = tuple((float(x), float(y)) for x, y in points)
    cumulative = tuple(cumulative_lengths(pts))
    segments = build_segments(
        pts,
        cumulative,
        max_segment_distance_m=max_segment_distance_m,
        target_heading_rad=target_heading_rad,
    )
    route_hash = entry_route_hash(
        points=pts,
        segments=segments,
        target_pose=target,
        target_heading_rad=target_heading_rad,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return EntryRoute(
        task_id="cap16-01-03-03b",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=(pts[0][0], pts[0][1], segments[0].target_heading_rad),
        points=pts,
        cumulative=cumulative,
        segments=segments,
        target_pose=target,
        target_heading_rad=target_heading_rad,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id=f"bay03-entry-{route_hash[:12]}",
        source="cap16-01-03-03b test route",
    )


def _straight_route(length_m: float = 6.0, *, y: float = -20.0) -> EntryRoute:
    return _make_route(
        [(-4.0, y), (-4.0 - length_m, y)],
        target=(-4.0 - length_m, y),
        target_heading_rad=math.pi,
        max_segment_distance_m=3.0,
    )


def _arc_route(*, sweep_deg: float = -50.0, segments_m: float = 4.2) -> EntryRoute:
    """A clockwise (right) constant-radius 3.56 m route from (-4, -18)."""

    radius = 3.56
    center = (-4.0 - radius, -18.0)
    count = int(abs(sweep_deg) / 2.0)
    points = [
        (
            center[0] + radius * math.cos(math.radians(sweep_deg) * i / count),
            center[1] + radius * math.sin(math.radians(sweep_deg) * i / count),
        )
        for i in range(count + 1)
    ]
    end_heading = math.radians(sweep_deg) - math.pi / 2.0
    return _make_route(
        points,
        target=points[-1],
        target_heading_rad=end_heading,
        max_segment_distance_m=segments_m,
    )


def _straight_then_arc_route() -> EntryRoute:
    radius = 3.56
    center = (-4.0 - radius, -18.0)
    points = [(-4.0, -13.0), (-4.0, -16.0), (-4.0, -18.0)]
    for i in range(1, 26):
        phi = math.radians(-50.0) * i / 25.0
        points.append(
            (
                center[0] + radius * math.cos(phi),
                center[1] + radius * math.sin(phi),
            )
        )
    return _make_route(
        points,
        target=points[-1],
        target_heading_rad=math.radians(-140.0),
        max_segment_distance_m=3.0,
    )


def _pose_on_route(route: EntryRoute, s: float, *, lag_deg: float = 0.0):
    x, y = route.point_at_s(s)
    tangent = route.tangent_at_s(s)
    # On a right-hand arc a lagging vehicle has a less rotated (larger) yaw.
    yaw = tangent + math.radians(lag_deg)
    return x, y, yaw, tangent


def _command(route, segment, s, x, y, yaw, cross=0.0, speed=0.20):
    return entry_segment_command(
        route,
        segment,
        x=x,
        y=y,
        yaw_rad=yaw,
        speed_mps=speed,
        s=s,
        cross_track_m=cross,
    )


def _shared_law_command(route, s, x, y, yaw, *, final_leg, speed=0.20):
    px, py = route.point_at_s(s)
    tangent = route.tangent_at_s(s)
    signed = -((x - px) * math.sin(tangent) - (y - py) * math.cos(tangent))
    command, _info = parking_track_command(
        x=x,
        y=y,
        yaw_rad=yaw,
        speed_mps=speed,
        points=route.points,
        cumulative=route.cumulative,
        s=s,
        distance_to_slot_m=max(0.0, route.length_m - s),
        signed_lateral_m=signed,
        speed_cap_mps=0.35,
        cross_gain=2.5 if final_leg else 1.5,
        heading_gain=0.3 if final_leg else 0.1,
    )
    return command.steer


# 1. Straight route: neutral command.
def test_straight_route_command_is_neutral() -> None:
    route = _straight_route()
    x, y, yaw, _tangent = _pose_on_route(route, 1.0)
    command = _command(route, route.segments[0], 1.0, x, y, yaw)
    assert abs(command.command.steer) < 0.05


# 2. Constant curvature: the geometric feed-forward is the shared law.
def test_constant_curvature_uses_the_arc_feedforward() -> None:
    route = _arc_route()
    s = 2.0
    x, y, yaw, _tangent = _pose_on_route(route, s)
    command = _command(route, route.segments[0], s, x, y, yaw)
    expected = -math.degrees(math.atan(3.0 / 3.56)) / 45.0
    assert path_curvature_at_s(route.points, route.cumulative, s) == pytest.approx(
        -1.0 / 3.56, abs=0.02
    )
    assert command.command.steer == pytest.approx(expected, abs=0.02)
    assert abs(command.command.steer) <= 0.9


# 3. Curvature change is tracked without a command discontinuity.
def test_curvature_change_has_no_command_jumps() -> None:
    route = _straight_then_arc_route()
    previous = None
    s = 0.0
    steers = []
    while s <= min(route.length_m, 7.0):
        x, y, yaw, _tangent = _pose_on_route(route, s)
        command = _command(route, route.segment_for_s(s), s, x, y, yaw)
        steers.append(command.command.steer)
        if previous is not None:
            assert abs(command.command.steer - previous) <= 0.25
        previous = command.command.steer
        s += 0.05
    assert any(abs(value) > 0.5 for value in steers)
    assert all(abs(value) <= 0.9 for value in steers)


# 4. Heading lag: the validated gains are used, not a scheduled alternative.
def test_heading_lag_uses_the_validated_gain() -> None:
    route = _arc_route(segments_m=2.0)
    s = 1.5
    x, y, yaw, _tangent = _pose_on_route(route, s, lag_deg=15.0)
    command = _command(route, route.segments[0], s, x, y, yaw)
    expected = _shared_law_command(route, s, x, y, yaw, final_leg=False)
    assert command.command.steer == pytest.approx(expected, abs=1e-9)
    assert abs(command.command.steer) <= 0.9


# 5. High curvature command is bounded at the steering limit.
def test_high_curvature_command_is_bounded() -> None:
    route = _arc_route()
    s = 2.0
    x, y, yaw, tangent = _pose_on_route(route, s)
    yaw = tangent + math.radians(5.0)
    command = _command(route, route.segments[0], s, x, y, yaw)
    assert abs(command.command.steer) >= 0.85
    assert command.command.steer >= -0.9


# 6. Segment transition: command continuity and bound.
def test_segment_transition_command_is_continuous() -> None:
    route = _straight_route(length_m=6.0)
    boundary = route.segments[0].end_s
    x, y, yaw, _tangent = _pose_on_route(route, boundary, lag_deg=0.0)
    first = _command(route, route.segments[0], boundary, x, y, yaw)
    second = _command(route, route.segments[1], boundary, x, y, yaw)
    assert abs(first.command.steer - second.command.steer) <= 0.01
    x, y, yaw, _tangent = _pose_on_route(route, boundary, lag_deg=15.0)
    first = _command(route, route.segments[0], boundary, x, y, yaw, speed=0.10)
    second = _command(route, route.segments[1], boundary, x, y, yaw, speed=0.10)
    assert first.command.steer < 0.0
    assert second.command.steer < 0.0
    for value in (first.command.steer, second.command.steer):
        assert abs(value) <= 0.9


# 7. Heading-error sign: a right-turn lag asks for more right steer.
def test_heading_error_sign_is_production_consistent() -> None:
    route = _arc_route()
    s = 2.0
    x, y, yaw, tangent = _pose_on_route(route, s, lag_deg=10.0)
    assert math.degrees(wrap_angle(tangent - yaw)) < 0.0
    lagging = _command(route, route.segments[0], s, x, y, yaw).command.steer
    x, y, yaw, tangent = _pose_on_route(route, s, lag_deg=-10.0)
    assert math.degrees(wrap_angle(tangent - yaw)) > 0.0
    ahead = _command(route, route.segments[0], s, x, y, yaw).command.steer
    assert lagging < ahead


# 8. The Entry wrapper is exactly the shared law with the validated gains.
def test_wrapper_matches_the_shared_law() -> None:
    route = _arc_route(segments_m=4.2)
    s = 2.0
    x, y, yaw, _tangent = _pose_on_route(route, s, lag_deg=8.0)
    x += 0.10
    segment = route.segments[0]
    final_leg = segment.index == len(route.segments) or s >= route.length_m - 2.0
    command = _command(route, segment, s, x, y, yaw, cross=0.10)
    expected = _shared_law_command(
        route,
        s,
        x,
        y,
        yaw,
        final_leg=final_leg,
    )
    assert command.command.steer == pytest.approx(expected, abs=1e-9)


# 9. Route-deviation gate: unchanged tolerance and real projection.
def test_route_deviation_tolerance_is_unchanged() -> None:
    route = _straight_route()
    tolerances = EntryTolerances()
    assert tolerances.route_deviation_m == pytest.approx(0.50)
    s, _px, _py, cross = project_to_path(
        route.points, route.cumulative, -6.0, -19.4, 0.0, window_m=30.0
    )
    assert abs(cross) == pytest.approx(0.60, abs=1e-6)
    assert abs(cross) > tolerances.route_deviation_m
    measurement = measure_entry(
        route,
        x=-6.0,
        y=-19.4,
        yaw_rad=math.pi,
        speed_mps=0.1,
        stopped=False,
        route_s=s,
        cross_track_m=abs(cross),
        stability=EntryStability(0, 0.1, 0.0, False),
        collision_count=0,
    )
    assert measurement.cross_track_m == pytest.approx(0.60, abs=1e-6)


# 10. The accepted 03A boundary guard still stops the run-05 far-wall pose.
def test_boundary_penetration_guard_still_stops() -> None:
    route = _make_route(
        [
            (-4.0633, -17.1743),
            (-4.0305, -18.2047),
            (-4.6420, -19.7819),
            (-5.6784, -20.7614),
            (-7.5600, -21.3000),
            (-9.5000, -21.3000),
        ],
        target=(-9.5, -21.3),
        target_heading_rad=math.pi,
        max_segment_distance_m=4.2,
    )
    model = entry_bay_boundary_for_route(route)
    assert model.fail_closed_reason is None
    decision = evaluate_entry_boundary_guard(
        model,
        x=-5.7167,
        y=-20.6982,
        yaw_rad=math.radians(-122.5488),
        footprint=PARKING_FOOTPRINT,
        predicted_x=-5.9775,
        predicted_y=-20.8463,
        predicted_yaw_rad=math.radians(-154.577),
        limit_m=LIMIT_M,
    )
    assert decision.current.depth_m == pytest.approx(0.9238, abs=1e-3)
    assert decision.triggered is True