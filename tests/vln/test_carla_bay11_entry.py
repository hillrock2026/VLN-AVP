"""DEMO-05B regression: bay-11 entry convergence from the real stop poses.

The 05A bay-11 run stopped 1.515 m after selecting ``w7 -> bay11_turn``:
the old entry left w7 at -126.7 deg while the real car arrived at -66.3 deg,
so the parking controller could not follow the 60 deg corner inside its
0.6 m / 0.8 s off-route corridor.  These tests pin the rebuilt entry and run
the real ``parking_track_command`` law on a small kinematic bicycle model from
the two recorded real stop poses.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.parking_control import parking_track_command
from vln.carla.route_control import (
    MAX_STEER_EFF,
    WHEELBASE,
    cumulative_lengths,
    point_at_s,
    project_to_path,
)
from vln.carla.underground_carpark_parking import (
    BAY11_SLOT_NODE_ID,
    BAY11_SLOT_XY,
    BAY11_TURN_NODE_ID,
    BAY11_TURN_XY,
    underground_carpark_parking_graph,
)

# Real DEMO-05A stop poses after the first aisle segment (round 1 post_state).
RECORDED_STOPS = (
    ("C_bay11_yaw30", (-4.285, -11.064), -66.269),
    ("B_yaw30", (-4.218, -11.092), -64.715),
)


def _tangent(path, cumulative, s):
    s = max(0.0, min(float(cumulative[-1]), s))
    p0 = point_at_s(path, cumulative, s)
    p1 = point_at_s(path, cumulative, min(float(cumulative[-1]), s + 0.5))
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    length = math.hypot(dx, dy)
    if length < 1e-9:
        p0, p1 = path[-2], path[-1]
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        length = math.hypot(dx, dy)
    return dx / length, dy / length


def _simulate(
    path,
    start,
    heading_deg,
    *,
    speed_cap=0.35,
    steer_lag_s=0.45,
    dt=0.05,
    max_steps=1800,
):
    """Kinematic bicycle driven by the production parking law."""

    cumulative = cumulative_lengths(path)
    slot_x, slot_y = path[-1]
    x, y = start
    yaw = math.radians(heading_deg)
    speed = 0.0
    delta = 0.0
    s = 0.0
    off_since = None
    max_cross = 0.0
    max_off_seconds = 0.0
    for step in range(max_steps):
        s, px, py, cross = project_to_path(
            path, cumulative, x, y, s, window_m=4.0
        )
        tangent_x, tangent_y = _tangent(path, cumulative, s)
        signed_lateral = -(
            (x - px) * tangent_y - (y - py) * tangent_x
        )
        distance = math.hypot(x - slot_x, y - slot_y)
        cap = speed_cap
        if distance < 1.0:
            cap = min(cap, max(0.10, speed_cap * max(distance, 0.05)))
        final_leg = s >= cumulative[-1] - 2.0
        command, _ = parking_track_command(
            x=x,
            y=y,
            yaw_rad=yaw,
            speed_mps=speed,
            points=path,
            cumulative=cumulative,
            s=s,
            distance_to_slot_m=distance,
            signed_lateral_m=signed_lateral,
            speed_cap_mps=cap,
            cross_gain=2.5 if final_leg else 1.5,
            heading_gain=0.3 if final_leg else 0.1,
        )
        delta += (command.steer * MAX_STEER_EFF - delta) * min(
            1.0, dt / steer_lag_s
        )
        speed = max(
            0.0,
            speed
            + (1.2 * command.throttle - 4.0 * command.brake - 0.15 * speed)
            * dt,
        )
        yaw += speed / WHEELBASE * math.tan(delta) * dt
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        max_cross = max(max_cross, abs(cross))
        if abs(cross) > 0.60:
            off_since = off_since or step * dt
            max_off_seconds = max(max_off_seconds, step * dt - off_since)
        else:
            off_since = None
        heading_error = abs(
            math.degrees((yaw - math.pi + math.pi) % (2 * math.pi) - math.pi)
        )
        if (
            distance <= 0.20
            and abs(x - slot_x) <= 0.20
            and abs(y - slot_y) <= 0.50
            and s >= cumulative[-1] - 0.70
            and speed <= 0.25
        ):
            return {
                "aligned": True,
                "steps": step + 1,
                "x": x,
                "y": y,
                "heading_error_deg": heading_error,
                "max_cross_m": max_cross,
                "max_off_seconds": max_off_seconds,
            }
        if speed < 0.02 and step * dt > 10.0 and distance > 0.3:
            break
    return {
        "aligned": False,
        "steps": step + 1,
        "x": x,
        "y": y,
        "heading_error_deg": heading_error,
        "max_cross_m": max_cross,
        "max_off_seconds": max_off_seconds,
    }


def _bay11_path():
    graph = underground_carpark_parking_graph()
    return graph.points(
        ["w7", BAY11_TURN_NODE_ID, BAY11_SLOT_NODE_ID]
    )


def test_demo05b_entry_starts_along_the_aisle_not_the_old_chord() -> None:
    path = _bay11_path()
    first = math.degrees(
        math.atan2(path[1][1] - path[0][1], path[1][0] - path[0][0])
    )
    assert first == pytest.approx(-82.569, abs=0.01)
    # The old w7 -> (-4.9,-12.64) chord was about -126.7 deg. The rebuilt
    # entry must stay within 20 deg of the recorded -66 deg arrival instead.
    for _name, _pose, heading in RECORDED_STOPS:
        assert abs(first - heading) < 20.0
    assert BAY11_TURN_XY[1] == pytest.approx(BAY11_SLOT_XY[1])
    assert BAY11_TURN_XY[0] > BAY11_SLOT_XY[0]


@pytest.mark.parametrize("name,pose,heading", RECORDED_STOPS)
def test_demo05b_real_stop_pose_converges_inside_the_off_route_corridor(
    name, pose, heading
) -> None:
    result = _simulate(_bay11_path(), pose, heading)
    assert result["aligned"], (name, result)
    # The off-route guard is 0.6 m for 0.8 s; the initial clamped distance to
    # w7 is the only excursion and it must decay, not persist into the arc.
    assert result["max_cross_m"] <= 0.66, (name, result)
    assert result["max_off_seconds"] <= 0.80, (name, result)
    assert result["steps"] <= 1200, (name, result)
    assert math.hypot(
        result["x"] - BAY11_SLOT_XY[0], result["y"] - BAY11_SLOT_XY[1]
    ) <= 0.35
    assert result["heading_error_deg"] <= 15.0
