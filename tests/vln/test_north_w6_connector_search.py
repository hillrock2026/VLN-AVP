"""Tests for the bounded analytic w6 connector search.

All tests are offline. Synthetic fixtures isolate validation behaviour; the
actual W6 evidence is only loaded for the grid metadata used by the synthetic
fixtures.
"""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.north_strip_approach_feasibility import ApproachStart
from vln.carla.north_strip_w6_reassessment import (
    Boundary,
    Obstacle,
    load_evidence,
)
from vln.carla.north_w6_connector_search import (
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    CellGrid,
    PathCandidate,
    Pose2D,
    SearchConfig,
    SearchInputs,
    arc_primitive,
    evaluate_candidate,
    line_primitive,
    run_search,
    sample_primitives,
)


@pytest.fixture(scope="module")
def real_inputs():
    from vln.carla.north_w6_connector_search import load_search_inputs

    return load_search_inputs()


def _all_clear_grid(*overrides: tuple[int, int, str]) -> CellGrid:
    nx, ny = 61, 76
    statuses = ["KNOWN_CLEAR_AT_TESTED_QUERY"] * (nx * ny)
    for ix, iy, status in overrides:
        statuses[iy * nx + ix] = status
    return CellGrid(
        origin_x=-5.0,
        origin_y=-5.0,
        step_m=0.2,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )


def _far_boundary() -> Boundary:
    return Boundary(
        boundary_id="far_wall",
        source="test",
        start=(-50.0, -50.0),
        end=(-50.0, -49.0),
        required_clearance_m=0.2,
        is_collision_boundary=True,
    )


def _synthetic_inputs(
    real_inputs,
    *,
    target: Pose2D = Pose2D(4.0, 0.0, 0.0),
    known: tuple = (),
    unknown: tuple = (),
    cells: CellGrid | None = None,
) -> SearchInputs:
    start = ApproachStart(
        start_id="test_start",
        x=0.0,
        y=0.0,
        yaw_rad=0.0,
        source="test",
    )
    w6 = replace(
        real_inputs.w6,
        start=start,
        target_center_xy=(target.x, target.y),
        target_heading_rad=target.yaw_rad,
        endpoints=(
            ApproachEndpoint(
                endpoint_id="test_endpoint",
                x=target.x,
                y=target.y,
                yaw_rad=target.yaw_rad,
                standoff_m=0.0,
                lateral_m=0.0,
                source="test",
            ),
        ),
        known_obstacles=known,
        unknown_obstacles=unknown,
        wheel_stop_polygon=(
            (-50.0, -50.0),
            (-49.0, -50.0),
            (-49.0, -49.0),
            (-50.0, -49.0),
        ),
        west_wall=_far_boundary(),
    )
    return SearchInputs(
        w6=w6,
        cells=cells or _all_clear_grid(),
        corridor_geometry={},
        source_hashes={},
        center_region=None,
        usable_region=None,
    )


def _line_candidate(length: float = 4.0) -> PathCandidate:
    start = Pose2D(0.0, 0.0, 0.0)
    line = line_primitive(start, length)
    return PathCandidate(
        candidate_id="LINE_test",
        family="LAL",
        endpoint_id="test_endpoint",
        target=line.end,
        primitives=(line,),
    )


def _obstacle(status: str) -> Obstacle:
    return Obstacle(
        object_id="test_obstacle",
        name="test_obstacle",
        x_span_m=(1.5, 2.5),
        y_span_m=(-0.5, 0.5),
        z_span_m=(5.8, 7.0),
        status=status,
        source_path="test",
        source_pointer="test",
        ray_confirmed=status == "KNOWN_OBSTACLE",
    )


def test_line_primitive_is_analytic():
    primitive = line_primitive(Pose2D(1.0, 2.0, math.radians(30.0)), 2.0)
    assert primitive.kind == "LINE"
    assert primitive.end.x == pytest.approx(1.0 + math.sqrt(3.0))
    assert primitive.end.y == pytest.approx(3.0)
    assert primitive.signed_curvature_1pm == 0.0
    assert primitive.required_steer_deg(3.0) == 0.0
    assert primitive.direction == "STRAIGHT"


def test_arc_primitive_is_analytic():
    primitive = arc_primitive(Pose2D(0.0, 0.0, 0.0), 3.0, math.radians(90.0))
    assert primitive.kind == "ARC"
    assert primitive.end.x == pytest.approx(3.0)
    assert primitive.end.y == pytest.approx(3.0)
    assert primitive.end.yaw_rad == pytest.approx(math.radians(90.0))
    assert primitive.length_m == pytest.approx(1.5 * math.pi)
    assert primitive.required_steer_deg(3.0) == pytest.approx(45.0)
    assert primitive.direction == "LEFT"
    right = arc_primitive(
        Pose2D(0.0, 0.0, 0.0), 3.0, math.radians(-90.0)
    )
    assert right.direction == "RIGHT"


def test_sample_primitives_keeps_joint_poses_continuous():
    start = Pose2D(0.0, 0.0, 0.0)
    first = line_primitive(start, 2.0)
    second = arc_primitive(first.end, 3.0, math.radians(45.0))
    third = line_primitive(second.end, 1.0)
    poses = sample_primitives((first, second, third), 0.1)
    assert poses[0].x == pytest.approx(0.0)
    assert poses[-1].x == pytest.approx(third.end.x)
    assert poses[-1].yaw_rad == pytest.approx(third.end.yaw_rad)
    # every adjacent sample is no farther than the requested step
    for previous, current in zip(poses, poses[1:]):
        assert math.hypot(
            current.x - previous.x, current.y - previous.y
        ) <= 0.1 + 1e-9


def test_multi_segment_candidate_has_continuous_connection(real_inputs):
    start = Pose2D(-5.1, -9.9, math.radians(-75.0))
    first = line_primitive(start, 1.0)
    right = arc_primitive(first.end, 3.0, math.radians(-60.0))
    middle = line_primitive(right.end, 1.0)
    left = arc_primitive(middle.end, 3.0, math.radians(-45.0))
    final = line_primitive(left.end, 1.0)
    candidate = PathCandidate(
        candidate_id="LALAL_test",
        family="LALAL_RR",
        endpoint_id="test_endpoint",
        target=final.end,
        primitives=(first, right, middle, left, final),
    )
    for previous, current in zip(
        candidate.primitives, candidate.primitives[1:]
    ):
        assert previous.end.x == pytest.approx(current.start.x, abs=1e-9)
        assert previous.end.y == pytest.approx(current.start.y, abs=1e-9)
        assert previous.end.yaw_rad == pytest.approx(
            current.start.yaw_rad, abs=1e-9
        )
    poses = sample_primitives(candidate.primitives, 0.1)
    assert poses[0].x == pytest.approx(start.x)
    assert poses[-1].x == pytest.approx(final.end.x)


def test_feasible_synthetic_line(real_inputs):
    inputs = _synthetic_inputs(real_inputs)
    candidate = _line_candidate()
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert evaluation.classification == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    assert evaluation.hard_failures == ()
    assert evaluation.unknown_reasons == ()
    assert evaluation.target_position_error_m == pytest.approx(0.0, abs=1e-9)


def test_steering_limit_is_rejected(real_inputs):
    start = Pose2D(0.0, 0.0, 0.0)
    first = line_primitive(start, 0.5)
    tight = arc_primitive(first.end, 2.0, math.radians(90.0))
    final = line_primitive(tight.end, 2.0)
    target = final.end
    candidate = PathCandidate(
        candidate_id="tight",
        family="LAL",
        endpoint_id="test_endpoint",
        target=target,
        primitives=(first, tight, final),
    )
    inputs = _synthetic_inputs(real_inputs, target=target)
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert evaluation.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert any(
        failure.startswith("steering_limit_exceeded")
        for failure in evaluation.hard_failures
    )


def test_target_position_error_is_rejected(real_inputs):
    inputs = _synthetic_inputs(real_inputs)
    candidate = _line_candidate(4.5)
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert evaluation.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert "target_longitudinal_error_exceeds_tolerance" in evaluation.hard_failures


def test_known_cell_is_rejected(real_inputs):
    # Cell centre (0.0, 2.6) lies inside the line footprint.
    cells = _all_clear_grid((35, 25, "KNOWN_OBSTACLE"))
    inputs = _synthetic_inputs(real_inputs, cells=cells)
    evaluation = evaluate_candidate(
        inputs, _line_candidate(), SearchConfig()
    )
    assert evaluation.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert "footprint_intersects_known_obstacle_cell" in evaluation.hard_failures
    assert evaluation.known_cell_pose_count > 0


def test_unknown_cell_is_rejected_not_clear(real_inputs):
    cells = _all_clear_grid((35, 25, "UNKNOWN"))
    inputs = _synthetic_inputs(real_inputs, cells=cells)
    evaluation = evaluate_candidate(
        inputs, _line_candidate(), SearchConfig()
    )
    assert evaluation.classification == CLASS_UNKNOWN
    assert "footprint_intersects_unknown_cell" in evaluation.unknown_reasons
    assert evaluation.unknown_pose_count > 0


def test_known_obstacle_clearance_is_rejected(real_inputs):
    inputs = _synthetic_inputs(
        real_inputs, known=(_obstacle("KNOWN_OBSTACLE"),)
    )
    evaluation = evaluate_candidate(
        inputs, _line_candidate(), SearchConfig()
    )
    assert evaluation.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert any(
        failure.startswith("obstacle_clearance_below_required")
        for failure in evaluation.hard_failures
    )


def test_unknown_obstacle_clearance_is_unknown(real_inputs):
    inputs = _synthetic_inputs(
        real_inputs, unknown=(_obstacle("UNKNOWN_OBSTACLE"),)
    )
    evaluation = evaluate_candidate(
        inputs, _line_candidate(), SearchConfig()
    )
    assert evaluation.classification == CLASS_UNKNOWN
    assert any(
        reason.startswith("unknown_obstacle_clearance_below_required")
        for reason in evaluation.unknown_reasons
    )


def test_search_is_deterministic(real_inputs):
    inputs = _synthetic_inputs(real_inputs)
    config = SearchConfig(
        lal_radii_m=(3.0,),
        lal_turn_modes=("short",),
        lal_lal_radii_m=(3.0,),
        lal_lal_leading_straight_m=(0.0,),
        lal_lal_angle_sets_deg=(("LALAL_RR", -30.0, -75.0),),
    )
    first = run_search(inputs, config)
    second = run_search(inputs, config)
    assert first.to_summary() == second.to_summary()
    assert [item.to_metadata() for item in first.candidates] == [
        item.to_metadata() for item in second.candidates
    ]
    assert first.classification == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY


def test_real_w6_expected_no_short_forward_lal(real_inputs):
    """Short-way LAL needs a negative leading straight at every endpoint."""

    start = Pose2D(
        real_inputs.w6.start.x,
        real_inputs.w6.start.y,
        real_inputs.w6.start.yaw_rad,
    )
    target = Pose2D(
        real_inputs.w6.target_center_xy[0],
        real_inputs.w6.target_center_xy[1],
        real_inputs.w6.target_heading_rad,
    )
    from vln.carla.north_w6_connector_search import solve_lal

    candidate, reason = solve_lal(start, target, 3.05, turn_mode="short")
    assert candidate is None
    assert reason == "negative_leading_straight"


def test_target_heading_error_is_rejected(real_inputs):
    inputs = _synthetic_inputs(
        real_inputs, target=Pose2D(4.0, 0.0, math.radians(90.0))
    )
    candidate = _line_candidate(4.0)
    evaluation = evaluate_candidate(inputs, candidate, SearchConfig())
    assert evaluation.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert "target_heading_error_exceeds_tolerance" in evaluation.hard_failures


def _single_line_config() -> SearchConfig:
    return SearchConfig(
        lal_radii_m=(3.0,),
        lal_turn_modes=("short",),
        lal_lal_radii_m=(3.0,),
        lal_lal_leading_straight_m=(0.0,),
        lal_lal_angle_sets_deg=(("LALAL_RR", -30.0, -75.0),),
    )


def test_search_is_unknown_when_only_unknown_cells(real_inputs):
    cells = _all_clear_grid((35, 25, "UNKNOWN"))
    inputs = _synthetic_inputs(real_inputs, cells=cells)
    result = run_search(inputs, _single_line_config())
    assert result.classification == CLASS_UNKNOWN
    assert result.best is None
    assert result.to_summary()["classification_counts"] == {"UNKNOWN": 1}


def test_search_is_infeasible_when_only_hard_failure(real_inputs):
    cells = _all_clear_grid((35, 25, "KNOWN_OBSTACLE"))
    inputs = _synthetic_inputs(real_inputs, cells=cells)
    result = run_search(inputs, _single_line_config())
    assert result.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert result.best is None
    assert result.to_summary()["classification_counts"] == {
        "INFEASIBLE_WITHIN_SEARCHED_FAMILY": 1
    }
