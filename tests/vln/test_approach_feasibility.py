"""Focused tests for Entry-feasibility-aware Approach endpoint planning.

These tests exercise the production geometry directly: the measured bay-03
staging target, the validated 3.56 m parking arc, the real Entry route builder
and the real Alignment phase planner. No geometry or controller is mocked.
"""

from __future__ import annotations

import dataclasses
import math

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import (
    APPROACH_AREA_RADIUS_M,
    ApproachEndpoint,
    ApproachPlanStatus,
    endpoint_from_pose,
    evaluate_approach_endpoint,
    generate_approach_endpoints,
    plan_approach_endpoint,
)
from vln.carla.entry_scene import bay03_entry_route, build_bay03_entry_route
from vln.carla.parking_control import build_forward_right_arc
from vln.carla.underground_carpark_parking import (
    PARKING_ARC_RADIUS_M,
    PARKING_ENTRY_XY,
    PARKING_SLOT_XY,
)


def _target(obstacle_points=()):
    return bay03_alignment_target(task_id="test-feasibility", obstacle_points=obstacle_points)


def _reference_endpoint(target=None):
    target = target or _target()
    return ApproachEndpoint(
        endpoint_id="reference",
        x=target.reference_xy[0],
        y=target.reference_xy[1],
        yaw_rad=target.reference_heading_rad,
        standoff_m=target.standoff_m,
        lateral_m=0.0,
    )


def _staging_endpoint(standoff, lateral, endpoint_id="candidate"):
    target = _target()
    forward = target.forward
    left = target.left
    return ApproachEndpoint(
        endpoint_id=endpoint_id,
        x=target.entry_xy[0] - forward[0] * standoff + left[0] * lateral,
        y=target.entry_xy[1] - forward[1] * standoff + left[1] * lateral,
        yaw_rad=target.reference_heading_rad,
        standoff_m=standoff,
        lateral_m=lateral,
    )


def _arc_point(index):
    arc = build_forward_right_arc(
        PARKING_ENTRY_XY[0],
        PARKING_ENTRY_XY[1],
        PARKING_ARC_RADIUS_M,
        final_x=PARKING_SLOT_XY[0],
    )
    return arc[index], arc[index + 1]


def _offset_from_arc(index, distance):
    point, following = _arc_point(index)
    heading = math.atan2(following[1] - point[1], following[0] - point[0])
    normal = (-math.sin(heading), math.cos(heading))
    return (point[0] + normal[0] * distance, point[1] + normal[1] * distance)


def test_reference_endpoint_is_feasible_with_production_entry_route():
    target = _target()
    endpoint = _reference_endpoint(target)

    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id="test-feasibility"
    )

    assert evaluation.ok, evaluation.reasons
    assert evaluation.alignment_status == "ALREADY_ALIGNED"
    assert evaluation.entry_start_pose == pytest.approx(
        (target.reference_xy[0], target.reference_xy[1], target.reference_heading_rad)
    )
    # The validated 3.56 m arc needs atan(3.0 / 3.56) = 40.121 deg.
    assert evaluation.metrics["entry_required_steer_deg"] == pytest.approx(40.121)
    assert evaluation.metrics["entry_steer_margin_deg"] == pytest.approx(4.879)
    assert evaluation.entry_audit["ok"] is True
    assert evaluation.entry_audit["terminal_footprint_inside_bay"] is True

    # The feasibility check must evaluate the exact production Entry route.
    route, audit = bay03_entry_route(
        task_id="test-feasibility",
        actual_pose=evaluation.entry_start_pose,
    )
    assert audit["route_length_m"] == evaluation.entry_audit["route_length_m"]
    assert (
        audit["turn"]["max_required_steer_deg"]
        == evaluation.entry_audit["turn"]["max_required_steer_deg"]
    )
    assert route.route_hash


def test_historical_s4_pose_rejected_with_exact_56_908_demand():
    target = _target()
    endpoint = endpoint_from_pose(
        target=target,
        x=-3.8818,
        y=-17.1807,
        yaw_rad=math.radians(-89.0895),
    )

    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id="test-feasibility"
    )

    assert not evaluation.ok
    assert evaluation.alignment_status == "ALREADY_ALIGNED"
    assert evaluation.entry_start_pose == pytest.approx(
        (-3.8818, -17.1807, math.radians(-89.0895))
    )
    assert any("required_steer_exceeds_limit:56.908" in reason for reason in evaluation.reasons)
    assert evaluation.metrics["entry_required_steer_deg"] == pytest.approx(56.908)


@pytest.mark.parametrize(
    "pose",
    [
        (-3.9008, -17.1958, math.radians(-86.5541)),
        (-3.8932, -17.1759, math.radians(-86.5524)),
    ],
    ids=["s1_w6", "s3_w4"],
)
def test_historical_corrective_poses_are_rejected_at_the_endpoint_itself(pose):
    """The candidate pose is a hard gate; Alignment room is not a substitute.

    These historical poses would be corrected by Alignment, but the commanded
    endpoint itself exceeds the Entry steering limit. Selecting it would mean
    the vehicle stops at an Entry-infeasible pose and depends on recovery.
    """

    target = _target()
    endpoint = endpoint_from_pose(target=target, x=pose[0], y=pose[1], yaw_rad=pose[2])

    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id="test-feasibility"
    )

    assert not evaluation.ok
    # The endpoint itself is not Entry-feasible; Alignment can plan the
    # validated multi-phase correction but that cannot substitute the gate.
    assert evaluation.alignment_status == "CORRECTIVE_PHASE"
    assert evaluation.metrics["entry_required_steer_deg"] == pytest.approx(40.121)
    assert evaluation.metrics["endpoint_entry_required_steer_deg"] > 45.0
    assert evaluation.metrics["endpoint_entry_audit_ok"] is False
    assert any(
        reason.startswith("endpoint_entry:required_steer_exceeds_limit:")
        for reason in evaluation.reasons
    )


def test_excessive_lateral_offset_exceeds_steering_limit():
    target = _target()
    endpoint = _staging_endpoint(target.standoff_m, target.tolerances.lateral_m)

    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id="test-feasibility"
    )

    assert not evaluation.ok
    assert evaluation.alignment_status == "ALREADY_ALIGNED"
    assert evaluation.metrics["entry_required_steer_deg"] == pytest.approx(63.569)
    assert any("required_steer_exceeds_limit" in reason for reason in evaluation.reasons)


def test_endpoint_outside_alignment_region_is_rejected():
    target = _target()
    endpoint = ApproachEndpoint(
        endpoint_id="outside_region",
        x=target.region_x_max + 0.1,
        y=target.reference_xy[1],
        yaw_rad=target.reference_heading_rad,
        standoff_m=target.standoff_m,
        lateral_m=0.0,
    )

    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id="test-feasibility"
    )

    assert not evaluation.ok
    assert "alignment_pose_outside_region" in evaluation.reasons


def test_endpoint_outside_approach_area_is_rejected():
    target = _target()
    endpoint = ApproachEndpoint(
        endpoint_id="too_far",
        x=target.reference_xy[0],
        y=target.reference_xy[1] + APPROACH_AREA_RADIUS_M + 0.5,
        yaw_rad=target.reference_heading_rad,
        standoff_m=target.standoff_m + APPROACH_AREA_RADIUS_M + 0.5,
        lateral_m=0.0,
    )

    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id="test-feasibility"
    )

    assert not evaluation.ok
    assert any(reason.startswith("approach_area_distance:") for reason in evaluation.reasons)


def test_entry_path_collision_is_rejected():
    target = _target(obstacle_points=(_arc_point(20)[0],))
    endpoint = _reference_endpoint(target)

    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id="test-feasibility"
    )

    assert not evaluation.ok
    assert any(reason.startswith("entry:obstacle_clearance_at_s=") for reason in evaluation.reasons)


def test_obstacle_constrained_corridor_accepts_only_clear_path():
    endpoint = _reference_endpoint()
    near = _offset_from_arc(20, 1.0)
    far = _offset_from_arc(20, 2.0)

    near_target = _target(obstacle_points=(near,))
    far_target = _target(obstacle_points=(far,))

    near_evaluation = evaluate_approach_endpoint(
        endpoint, target=near_target, task_id="test-feasibility"
    )
    far_evaluation = evaluate_approach_endpoint(
        endpoint, target=far_target, task_id="test-feasibility"
    )

    assert not near_evaluation.ok
    assert near_evaluation.metrics["entry_min_obstacle_clearance_m"] < 0.2
    assert far_evaluation.ok, far_evaluation.reasons
    assert far_evaluation.metrics["entry_min_obstacle_clearance_m"] >= 0.2


def test_lateral_only_error_outside_alignment_tolerance_is_refused():
    target = _target()
    endpoint = _staging_endpoint(target.standoff_m, target.tolerances.lateral_m + 0.01)

    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id="test-feasibility"
    )

    assert not evaluation.ok
    assert evaluation.alignment_status.startswith("refused_")
    assert any(
        reason.startswith("alignment_refused:refused_no_phase")
        for reason in evaluation.reasons
    )


def test_no_feasible_candidate_returns_explicit_refusal():
    target = _target()
    lateral = target.tolerances.lateral_m
    endpoints = (
        _staging_endpoint(target.standoff_m, lateral, "east_edge"),
        _staging_endpoint(target.standoff_m, -lateral, "west_edge"),
        _staging_endpoint(target.standoff_m, 2.0 * lateral, "far_east"),
    )

    plan = plan_approach_endpoint(
        task_id="test-feasibility", target=target, endpoints=endpoints
    )

    assert plan.status == ApproachPlanStatus.NO_FEASIBLE_ENDPOINT
    assert plan.selected is None
    assert "no feasible approach endpoint" in plan.reason
    assert all(not item.ok and item.reasons for item in plan.evaluations)


def test_ranking_prefers_steering_margin_then_alignment_correction():
    target = _target()
    endpoints = (
        _staging_endpoint(target.standoff_m, 0.075, "lateral_075"),
        _staging_endpoint(target.standoff_m, 0.0, "reference"),
        _staging_endpoint(target.standoff_m + target.tolerances.longitudinal_m, 0.0, "north_standoff"),
    )

    plan = plan_approach_endpoint(
        task_id="test-feasibility", target=target, endpoints=endpoints
    )

    assert plan.status == ApproachPlanStatus.SELECTED
    assert plan.selected.endpoint.endpoint_id == "reference"
    assert len(plan.evaluations) == 3
    assert sum(1 for item in plan.evaluations if item.ok) == 3


def test_candidate_grid_is_bounded_and_derived_from_alignment_tolerance():
    target = _target()

    endpoints = generate_approach_endpoints(target)

    assert len(endpoints) == 15
    assert len({item.endpoint_id for item in endpoints}) == 15
    assert {round(item.standoff_m, 3) for item in endpoints} == {
        0.47,
        0.55,
        0.63,
    }
    assert {round(item.lateral_m, 3) for item in endpoints} == {
        -0.15,
        -0.075,
        0.0,
        0.075,
        0.15,
    }
    assert all(math.isfinite(item.x) and math.isfinite(item.y) for item in endpoints)


def test_build_bay03_entry_route_matches_validating_builder():
    target = _target()
    pose = (
        target.reference_xy[0],
        target.reference_xy[1],
        target.reference_heading_rad,
    )

    built_route, built_audit = build_bay03_entry_route(
        task_id="test-feasibility", actual_pose=pose
    )
    validated_route, validated_audit = bay03_entry_route(
        task_id="test-feasibility", actual_pose=pose
    )

    assert built_route.route_hash == validated_route.route_hash
    assert built_audit == validated_audit
    assert built_audit["ok"] is True


def test_invalid_inputs_are_rejected():
    target = _target()

    with pytest.raises(ValueError):
        ApproachEndpoint(
            endpoint_id="nan",
            x=float("nan"),
            y=0.0,
            yaw_rad=0.0,
            standoff_m=0.55,
            lateral_m=0.0,
        )

    with pytest.raises(TypeError):
        evaluate_approach_endpoint(  # type: ignore[arg-type]
            _reference_endpoint(), target=object(), task_id="test"
        )

    with pytest.raises(ValueError):
        plan_approach_endpoint(
            task_id="test-feasibility", target=target, endpoints=()
        )

    with pytest.raises(ValueError):
        evaluate_approach_endpoint(
            _reference_endpoint(),
            target=target,
            task_id="test-feasibility",
            approach_area_radius_m=0.0,
        )

    wrong_scene = dataclasses.replace(target, bay_id="bay11")
    with pytest.raises(ValueError):
        plan_approach_endpoint(task_id="test-feasibility", target=wrong_scene)
