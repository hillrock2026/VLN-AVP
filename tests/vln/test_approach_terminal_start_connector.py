"""CAP-12-03-01-01: terminal pose convergence from a measured start pose.

These tests exercise the production terminal planner, production geometry
audit and the production ``SegmentMonitor``. No CARLA, no model and no motion.

Failure being regression-tested (real evidence
``docs/evidence/vln-avp-cap-12-03-01/start01_lateral_r1``): a 0.70 m lateral
start left 0.25 m cross-track at the 1.5 m terminal straight; the car reached
the endpoint with -8.158 deg heading error and safely stopped after overshoot.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.approach_endpoint_execution import (
    APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    APPROACH_TERMINAL_POSITION_TOLERANCE_M,
    ApproachExecutionTarget,
    ApproachTerminalError,
    TerminalFailureCode,
    _StartConnector,
    _prefer_connector_candidate,
    _turn_min_radius_m,
    classify_terminal_failure,
    plan_approach_terminal,
    terminal_endpoint_passed,
    terminal_pose_errors,
    terminal_pose_reached,
)
from vln.carla.parking_geometry import Footprint, evaluate_path, turn_metrics
from vln.carla.route_control import STOP_SUCCESS, SegmentMonitor
from vln.carla.waypoints import UNDERGROUND_CARPARK_NODES

ROOT = Path(__file__).resolve().parents[2]
PROBE = ROOT / "docs" / "evidence" / "carla-07a" / "geometry_probe.json"
FOOTPRINT = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)

W7 = (UNDERGROUND_CARPARK_NODES["w7"].x, UNDERGROUND_CARPARK_NODES["w7"].y)
W8 = (UNDERGROUND_CARPARK_NODES["w8"].x, UNDERGROUND_CARPARK_NODES["w8"].y)
PARK_ENTRY = (-4.0, -17.74)
ROUTE = (W7, W8, PARK_ENTRY)
TARGET = ApproachExecutionTarget(
    endpoint_id="staging_s0.550_l+0.000",
    x=-4.0,
    y=-17.19,
    yaw_rad=math.radians(-90.0),
)


def _obstacles() -> tuple[tuple[float, float], ...]:
    payload = json.loads(PROBE.read_text(encoding="utf-8"))
    return tuple(
        (float(point[0]), float(point[1]))
        for point in payload["obstacle_points"]
    )


def _plan(start_pose=None):
    return plan_approach_terminal(
        ROUTE,
        approach_node_xy=PARK_ENTRY,
        target=TARGET,
        start_pose=start_pose,
        footprint=FOOTPRINT,
        obstacle_points=_obstacles(),
        required_clearance_m=0.2,
    )


def _final_heading_deg(plan) -> float:
    (x0, y0), (x1, y1) = plan.route_points[-2], plan.route_points[-1]
    return math.degrees(math.atan2(y1 - y0, x1 - x0))


def _min_distance_to(point: tuple[float, float], points) -> float:
    return min(
        math.hypot(x - point[0], y - point[1]) for x, y in points
    )


def test_on_route_baseline_plan_is_byte_for_byte_unchanged():
    without_pose = _plan()
    with_pose = _plan(
        (W7[0], W7[1], math.radians(-83.0))
    )

    assert with_pose.start_connector_used is False
    assert with_pose.lead_in_m == pytest.approx(1.5)
    assert with_pose.route_points == without_pose.route_points
    assert with_pose.route_points[0] == pytest.approx(W7)
    assert with_pose.route_points[1] == pytest.approx(W8)
    assert with_pose.terminal_path_feasibility["feasible"] is True
    assert with_pose.terminal_path_feasibility["clearance"][
        "min_clearance_m"
    ] >= 0.2


def test_start01_lateral_offset_gets_a_feasible_start_connector():
    start = (-3.5028, -11.6099, math.radians(-82.9927))
    plan = _plan(start)

    assert plan.start_connector_used is True
    assert plan.start_cross_track_m == pytest.approx(0.703, abs=0.01)
    assert plan.start_heading_error_deg == pytest.approx(-0.42, abs=0.1)
    assert plan.lead_in_m >= 1.75
    assert plan.lead_in_m <= 2.25
    assert plan.route_points[0] == pytest.approx(start[:2])
    assert plan.route_points[-1] == pytest.approx((TARGET.x, TARGET.y))
    assert _final_heading_deg(plan) == pytest.approx(-90.0, abs=1e-6)
    first_tangent = math.degrees(
        math.atan2(
            plan.route_points[1][1] - plan.route_points[0][1],
            plan.route_points[1][0] - plan.route_points[0][0],
        )
    )
    connector_end_tangent = math.degrees(
        math.atan2(
            plan.route_points[-2][1] - plan.route_points[-3][1],
            plan.route_points[-2][0] - plan.route_points[-3][0],
        )
    )
    assert first_tangent == pytest.approx(-82.99, abs=1.5)
    assert connector_end_tangent == pytest.approx(-90.0, abs=1.5)
    assert plan.terminal_path_feasibility["feasible"] is True
    assert plan.terminal_path_feasibility["turn"][
        "max_required_steer_deg"
    ] <= 45.0
    assert plan.terminal_path_feasibility["clearance"][
        "min_clearance_m"
    ] >= 0.2
    assert plan.start_connector_deviation_m <= 1.0
    # The route-localization contract still sees w8 on the transition.
    assert _min_distance_to(W8, plan.route_points) <= 1.5
    # The planned path itself passes the production footprint/steering audit.
    audit = evaluate_path(
        plan.route_points,
        FOOTPRINT,
        _obstacles(),
        required_clearance_m=0.2,
    )
    assert audit["feasible"] is True
    metadata = plan.to_metadata()
    json.dumps(metadata, ensure_ascii=False)
    assert metadata["start_connector"]["used"] is True
    assert metadata["start_connector"]["effective_lead_in_m"] == pytest.approx(
        plan.lead_in_m
    )


def test_start02_on_route_longitudinal_offset_keeps_baseline_plan():
    plan = _plan((-4.148, -12.097, math.radians(-83.0)))

    assert plan.start_connector_used is False
    assert plan.lead_in_m == pytest.approx(1.5)
    assert plan.route_points[0] == pytest.approx(W7)
    assert plan.route_points[-1] == pytest.approx((TARGET.x, TARGET.y))


def test_start03_heading_offset_gets_a_feasible_start_connector():
    plan = _plan((W7[0], W7[1], math.radians(-74.0)))

    assert plan.start_connector_used is True
    assert plan.start_cross_track_m == pytest.approx(0.0, abs=1e-6)
    assert plan.start_heading_error_deg == pytest.approx(8.57, abs=0.1)
    assert plan.route_points[0] == pytest.approx(W7)
    assert plan.terminal_path_feasibility["feasible"] is True
    assert plan.terminal_path_feasibility["turn"][
        "max_required_steer_deg"
    ] <= 45.0


def test_combined_lateral_and_heading_errors_use_one_connector():
    plan = _plan((-3.506, -11.609, math.radians(-80.0)))

    assert plan.start_connector_used is True
    assert plan.start_cross_track_m > 0.5
    assert abs(plan.start_heading_error_deg) > 2.0
    assert plan.terminal_path_feasibility["feasible"] is True
    assert plan.terminal_path_feasibility["turn"][
        "max_required_steer_deg"
    ] <= 45.0


def test_pose_too_far_off_the_route_is_refused_before_motion():
    with pytest.raises(ApproachTerminalError) as excinfo:
        _plan((-2.0, -11.7, math.radians(-83.0)))

    assert excinfo.value.code == TerminalFailureCode.TERMINAL_START_INFEASIBLE
    assert "off the approved route" in excinfo.value.reason


def test_no_curvature_bounded_connector_is_refused_before_motion():
    with pytest.raises(ApproachTerminalError) as excinfo:
        _plan((-3.0, -11.7, math.radians(30.0)))

    assert excinfo.value.code == TerminalFailureCode.TERMINAL_START_INFEASIBLE
    assert "no curvature-bounded" in excinfo.value.reason


def test_terminal_gate_still_requires_position_and_heading():
    target = TARGET
    position_only = terminal_pose_errors(
        -4.0, -17.19, math.radians(-82.0), target
    )

    assert terminal_pose_reached(
        position_only,
        position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
        heading_tolerance_deg=APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    ) is False
    assert classify_terminal_failure(
        position_only,
        position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
        heading_tolerance_deg=APPROACH_TERMINAL_HEADING_TOLERANCE_DEG,
    ) == TerminalFailureCode.TERMINAL_HEADING_NOT_REACHED

    monitor = SegmentMonitor(
        goal_x=target.x,
        goal_y=target.y,
        start_t=0.0,
        arrival_radius_m=0.05,
        max_sim_seconds=30.0,
        goal_heading_rad=target.yaw_rad,
        heading_tolerance_rad=math.radians(
            APPROACH_TERMINAL_HEADING_TOLERANCE_DEG
        ),
    )
    reason = monitor.update(
        t=0.1,
        x=-4.0,
        y=-17.19,
        speed_mps=0.05,
        progress_s=5.0,
        cross_track_m=0.0,
        blocked=False,
        yaw_rad=math.radians(-82.0),
    )
    assert reason != STOP_SUCCESS


def test_collinear_start_pose_plans_as_infinite_radius():
    # Production turn_metrics returns min_radius_m=None for a straight path.
    start = (-4.0, -12.5, math.radians(-90.0))
    plan = _plan(start)

    assert plan.start_connector_used is True
    assert plan.lead_in_m == pytest.approx(2.25)
    assert plan.route_points[-1] == pytest.approx((TARGET.x, TARGET.y))
    assert all(x == pytest.approx(-4.0, abs=1e-9) for x, _y in plan.route_points)
    assert _final_heading_deg(plan) == pytest.approx(-90.0, abs=1e-6)
    assert plan.terminal_path_feasibility["turn"]["min_radius_m"] is None
    assert _turn_min_radius_m(plan.terminal_path_feasibility["turn"]) == math.inf
    assert plan.terminal_path_feasibility["feasible"] is True
    assert plan.terminal_path_feasibility["clearance"][
        "min_clearance_m"
    ] >= 0.2
    audit = evaluate_path(
        plan.route_points,
        FOOTPRINT,
        _obstacles(),
        required_clearance_m=0.2,
    )
    assert audit["feasible"] is True


def _candidate(lead_in_m: float, turn: dict) -> _StartConnector:
    return _StartConnector(
        points=((-4.0, -12.0), (-4.0, -14.0)),
        lead_in_xy=(-4.0, -15.0),
        lead_in_m=lead_in_m,
        join_s_m=1.0,
        join_lateral_m=0.0,
        control_fraction=0.4,
        deviation_m=0.0,
        audit={"turn": turn},
    )


def test_straight_candidate_sorts_as_infinite_radius_at_equal_lead_in():
    # A natural plan cannot emit a straight and a curved candidate at the same
    # lead-in: a collinear start/end makes every Bezier fraction straight, and
    # a lateral offset makes every fraction curved. Feed two real
    # turn_metrics audits to the production sorter instead of mocking it.
    straight_turn = turn_metrics(
        [(-4.0, -12.0), (-4.0, -14.0), (-4.0, -16.0)]
    )
    curved_turn = turn_metrics(
        [(-4.0, -12.0), (-3.9, -14.0), (-4.0, -16.0)]
    )
    straight = _candidate(2.0, straight_turn)
    curved = _candidate(2.0, curved_turn)

    assert _turn_min_radius_m(straight_turn) == math.inf
    assert math.isfinite(_turn_min_radius_m(curved_turn))
    assert _prefer_connector_candidate(straight, curved) is True
    assert _prefer_connector_candidate(curved, straight) is False
    # Existing priority: a longer lead-in still wins over a straight shorter one.
    assert _prefer_connector_candidate(
        _candidate(2.25, curved_turn), straight
    ) is True
    assert _prefer_connector_candidate(
        straight, _candidate(2.25, curved_turn)
    ) is False


@pytest.mark.parametrize(
    "turn",
    (
        {
            "min_radius_m": None,
            "max_required_steer_deg": 10.0,
            "max_turn_deg": 5.0,
            "kinematically_feasible": True,
        },
        {
            "min_radius_m": float("nan"),
            "max_required_steer_deg": 0.0,
            "max_turn_deg": 0.0,
            "kinematically_feasible": True,
        },
        {
            "min_radius_m": float("inf"),
            "max_required_steer_deg": 0.0,
            "max_turn_deg": 0.0,
            "kinematically_feasible": True,
        },
        {
            "min_radius_m": 0.0,
            "max_required_steer_deg": 0.0,
            "max_turn_deg": 0.0,
            "kinematically_feasible": True,
        },
    ),
)
def test_non_straight_or_invalid_turn_radius_is_not_treated_as_infinite(turn):
    with pytest.raises(ApproachTerminalError) as excinfo:
        _turn_min_radius_m(turn)

    assert excinfo.value.code == TerminalFailureCode.ROUTE_PLANNING_FAILED


def test_endpoint_overshoot_is_detected_before_the_stuck_timeout():
    target = TARGET
    south_of_endpoint = terminal_pose_errors(
        -4.08, -17.735, math.radians(-98.158), target
    )
    north_of_endpoint = terminal_pose_errors(
        -4.00, -17.10, math.radians(-90.0), target
    )
    at_endpoint = terminal_pose_errors(
        -4.00, -17.19, math.radians(-90.0), target
    )

    assert terminal_endpoint_passed(
        south_of_endpoint,
        position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
    ) is True
    assert terminal_endpoint_passed(
        north_of_endpoint,
        position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
    ) is False
    assert terminal_endpoint_passed(
        at_endpoint,
        position_tolerance_m=APPROACH_TERMINAL_POSITION_TOLERANCE_M,
    ) is False
