"""DEMO-07B: why the bay-11 obstacle scene has no executable forward bypass.

These tests pin the measured geometry that makes every candidate fail. They do
not replace a real CARLA motion run; they make the negative result
reproducible and prevent a later change from claiming a bypass without
re-measuring the mouth, the final lateral budget and the only kinematic
candidate found by the search.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.parking_geometry import Footprint, path_clearance, turn_metrics

FOOTPRINT = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)

# 07A cone: static.prop.trafficcone01 at (-5.0,-14.9), z=5.9, yaw 0.
CONE_CORNERS = (
    (-5.478, -15.378),
    (-5.478, -14.422),
    (-4.522, -15.378),
    (-4.522, -14.422),
)

# Measured static column corner east of the bay-11 row (probe_east_deck).
COLUMN_POINTS = (
    (-7.5, -18.57),
    (-7.5, -19.41),
    (-7.0, -18.57),
    (-7.0, -19.41),
)


def _straight(y: float, x0: float = -4.0, x1: float = -9.5):
    count = int(abs(x1 - x0) / 0.1) + 1
    return tuple((x0 + (x1 - x0) * index / (count - 1), y) for index in range(count))


def test_demo07b_cone_pinches_the_bay11_entry_to_under_the_guard() -> None:
    mouth = path_clearance(_straight(-16.14), FOOTPRINT, CONE_CORNERS)
    assert mouth["min_clearance_m"] < 0.2

    # The first straight line that clears the 0.2 m footprint guard is about
    # 0.4 m south of the calibrated centre line.
    offset = path_clearance(_straight(-16.60), FOOTPRINT, CONE_CORNERS)
    assert offset["min_clearance_m"] >= 0.2


def test_demo07b_final_lateral_budget_exceeds_the_turning_limit() -> None:
    """From the clear offset line the exact centre cannot be reached in time."""

    length = 9.5 - 7.607  # bay11_turn -> slot x distance
    lateral = 16.60 - 16.14
    # Symmetric two-arc lane change: lateral = length * tan(turn/2), and the
    # arc radius is length / (2 sin(turn)).  Solve for the radius required to
    # shift the full lateral distance over the remaining edge.
    half = math.atan(lateral / length)
    required_radius = length / (2.0 * math.sin(2.0 * half))
    assert required_radius < 3.0

    # With the production R3.5 limit the same edge can only shift this far.
    max_shift = 2.0 * 3.5 * (1.0 - math.cos(math.asin(length / (2.0 * 3.5))))
    assert max_shift < lateral


def test_demo07b_only_kinematic_candidate_hits_a_measured_column() -> None:
    """The R3.0 lattice search candidate is not safe and exceeds the controller."""

    def arc(x, y, heading, degrees, radius, step=2.0):
        angle = math.radians(degrees)
        sign = 1.0 if angle > 0 else -1.0
        cx = x - radius * math.sin(heading) if sign > 0 else x + radius * math.sin(heading)
        cy = y + radius * math.cos(heading) if sign > 0 else y - radius * math.cos(heading)
        a0 = math.atan2(y - cy, x - cx)
        steps = max(2, int(abs(degrees) / step))
        points = []
        for index in range(1, steps + 1):
            a = a0 + angle * index / steps
            points.append((cx + radius * math.cos(a), cy + radius * math.sin(a)))
        return points, (points[-1][0], points[-1][1], heading + angle)

    points = [(-4.2, -11.7)]
    x, y = points[0]
    heading = math.radians(-66.269)
    points_a, (x, y, heading) = arc(x, y, heading, 45.0, 3.0)
    points.extend(points_a)
    straight = 0.5
    points.extend(
        (x + straight * math.cos(heading) * index / 10,
         y + straight * math.sin(heading) * index / 10)
        for index in range(1, 11)
    )
    x += straight * math.cos(heading)
    y += straight * math.sin(heading)
    for degrees, radius in ((-60.0, 3.0), (-60.0, 3.0), (-90.0, 3.0), (15.0, 5.5), (15.0, 4.0)):
        points_a, (x, y, heading) = arc(x, y, heading, degrees, radius)
        points.extend(points_a)

    turn = turn_metrics(points)
    # 45 deg is the vehicle's hard steering limit; the production controller
    # caps at MAX_STEER_EFF (about 40.6 deg, R3.5), so this candidate cannot be
    # followed without changing the controller limit.
    assert turn["max_required_steer_deg"] == pytest.approx(45.0, abs=0.5)
    assert turn["min_radius_m"] == pytest.approx(3.0, abs=0.05)

    clearance = path_clearance(points, FOOTPRINT, COLUMN_POINTS)
    # The coarse search only sampled collision points; the exact footprint
    # check against the measured column corner is below the 0.2 m guard.
    assert clearance["min_clearance_m"] < 0.2
