"""Tests for the independent w6 connector reassessment.

All tests are offline: they read the CAP-12-03-07-03-03-01 evidence files and use
the pure geometry helpers. No CARLA connection is made.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from vln.carla.north_strip_w6_reassessment import (
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE,
    CLASS_UNKNOWN,
    SAMPLE_STEP_M,
    _classification,
    _select_obstacles,
    analyze_fillet,
    analyze_single_arc,
    build_w6_endpoints,
    evaluate_candidate,
    footprint_boundary_clearance,
    footprint_obstacle_clearance,
    load_evidence,
    point_in_polygon,
    reassess_w6,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.alignment import AlignmentTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
EVIDENCE_DIR = (
    REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-01" / "run-01"
)


def test_select_obstacles_keeps_known_and_unknown_and_drops_above_ground():
    payload = {
        "objects": [
            {
                "object_id": "known",
                "name": "known",
                "world_bounding_box": {
                    "x_span_m": [-1.0, 1.0],
                    "y_span_m": [-1.0, 1.0],
                    "z_span_m": [5.8, 8.6],
                    "rotation_deg": [0.0, 0.0, 0.0],
                },
                "classification": {
                    "height_relation": "OVERLAPS_VEHICLE_BODY_Z",
                    "physical_evidence": "RAY_COLLISION_CONFIRMED",
                    "classification": "KNOWN_OBSTACLE",
                },
            },
            {
                "object_id": "unknown",
                "name": "unknown",
                "world_bounding_box": {
                    "x_span_m": [-2.0, -1.0],
                    "y_span_m": [-1.0, 1.0],
                    "z_span_m": [5.8, 9.0],
                    "rotation_deg": [0.0, 0.0, 0.0],
                },
                "classification": {
                    "height_relation": "OVERLAPS_VEHICLE_BODY_Z",
                    "physical_evidence": "GEOMETRY_ONLY",
                    "classification": "UNKNOWN",
                },
            },
            {
                "object_id": "above",
                "name": "above",
                "world_bounding_box": {
                    "x_span_m": [-1.0, 1.0],
                    "y_span_m": [-1.0, 1.0],
                    "z_span_m": [8.6, 9.0],
                    "rotation_deg": [0.0, 0.0, 0.0],
                },
                "classification": {
                    "height_relation": "ABOVE_VEHICLE_BODY_Z",
                    "physical_evidence": "RAY_COLLISION_CONFIRMED",
                    "classification": "UNKNOWN",
                },
            },
            {
                "object_id": "ground",
                "name": "ground",
                "world_bounding_box": {
                    "x_span_m": [-1.0, 1.0],
                    "y_span_m": [-1.0, 1.0],
                    "z_span_m": [5.7, 5.8],
                    "rotation_deg": [0.0, 0.0, 0.0],
                },
                "classification": {
                    "height_relation": "GROUND_SURFACE",
                    "physical_evidence": "GROUND_SURFACE",
                    "classification": "UNKNOWN",
                },
            },
        ]
    }
    known, unknown = _select_obstacles(payload, "test.json")
    assert [item.object_id for item in known] == ["known"]
    assert [item.object_id for item in unknown] == ["unknown"]
    assert known[0].polygon == ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0))


def test_point_in_polygon_and_obstacle_clearance():
    square = ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0))
    assert point_in_polygon(0.0, 0.0, square)
    assert not point_in_polygon(2.0, 0.0, square)

    inside = ((0.2, -0.2), (0.8, -0.2), (0.8, 0.2), (0.2, 0.2))
    distance, reason = footprint_obstacle_clearance(
        0.0, 0.0, 0.0, PARKING_FOOTPRINT, inside
    )
    assert distance == 0.0
    assert reason == "obstacle_vertex_inside_footprint"

    far = ((5.0, 5.0), (6.0, 5.0), (6.0, 6.0), (5.0, 6.0))
    distance, reason = footprint_obstacle_clearance(
        0.0, 0.0, 0.0, PARKING_FOOTPRINT, far
    )
    assert distance == pytest.approx(math.hypot(5.0 - 2.503, 5.0 - 0.94))
    assert reason == "edge_distance"


def test_boundary_clearance_for_lane_edge():
    distance = footprint_boundary_clearance(
        0.0,
        0.0,
        0.0,
        PARKING_FOOTPRINT,
        (-10.0, -1.0),
        (10.0, -1.0),
    )
    assert distance == pytest.approx(0.06, abs=1e-6)


def test_build_w6_endpoints_matches_legacy_grid():
    inputs = load_evidence(EVIDENCE_DIR)
    assert len(inputs.endpoints) == 15
    assert inputs.target_center_xy == (-8.97, -13.025)
    first = inputs.endpoints[0]
    assert first.lateral_m == -0.15
    assert first.y == pytest.approx(-12.875)
    center = [item for item in inputs.endpoints if item.endpoint_id.endswith("t+0.000")]
    assert len(center) == 3
    assert center[0].y == pytest.approx(-13.025)


def test_fillet_geometry_for_first_endpoint_is_hard_infeasible():
    inputs = load_evidence(EVIDENCE_DIR)
    result = analyze_fillet(inputs, inputs.endpoints[0])
    assert result["classification"] == CLASS_INFEASIBLE
    assert result["turn_angle_deg"] == pytest.approx(105.0)
    assert result["leg_in_m"] == pytest.approx(3.079947, abs=1e-6)
    assert result["max_fillet_radius_that_fits_legs_m"] == pytest.approx(
        2.363326, abs=1e-5
    )
    assert result["required_steer_at_max_fillet_deg"] == pytest.approx(
        51.76983, abs=1e-4
    )
    assert result["fillet_tangent_at_min_radius_m"] == pytest.approx(
        3.909676, abs=1e-5
    )
    assert "fillet_tangent_at_min_radius_exceeds_leg_length" in result["hard_failures"]
    assert any(
        "45.000deg" in item for item in result["hard_failures"]
    )


def test_single_arc_endpoint_error_for_first_endpoint():
    inputs = load_evidence(EVIDENCE_DIR)
    result = analyze_single_arc(inputs, inputs.endpoints[0])
    assert result["classification"] == CLASS_INFEASIBLE
    assert result["arc_end_m"] == pytest.approx([-7.997777, -13.676457], abs=1e-5)
    assert result["lateral_error_m"] == pytest.approx(0.801457, abs=1e-5)
    assert result["lateral_error_m"] > inputs.tolerances.lateral_m
    assert any(
        "single_arc_endpoint_lateral_error" in item
        for item in result["hard_failures"]
    )


def test_classification_precedence_never_promotes_unknown():
    assert _classification(["hard"], ["unknown"]) == CLASS_INFEASIBLE
    assert _classification([], ["unknown"]) == CLASS_UNKNOWN
    assert _classification([], []) == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY


def test_legacy_connector_hard_failure_survives_unknown_space():
    inputs = load_evidence(EVIDENCE_DIR)
    endpoint = inputs.endpoints[7]
    from vln.carla.north_strip_approach_feasibility import (
        _connector_path as legacy_connector_path,
    )

    path, reason = legacy_connector_path(inputs.start, endpoint)
    assert reason is None and path is not None
    result = evaluate_candidate(
        inputs,
        candidate_id="test_legacy",
        family="legacy_two_segment",
        path=path,
        endpoint=endpoint,
        kinematics_path=path,
    )
    assert result.classification == CLASS_INFEASIBLE
    assert any(
        failure.startswith("steering_limit_exceeded")
        for failure in result.hard_failures
    )
    assert result.unknown_pose_count > 0
    assert result.sample_step_m == SAMPLE_STEP_M


def test_reassess_w6_reproduces_old_failure_and_removes_only_north_reason():
    result = reassess_w6(EVIDENCE_DIR)
    assert result["counts"]["known_obstacle_count"] == 27
    assert result["counts"]["unknown_obstacle_count"] == 1
    assert result["classifications"]["legacy_connector_status"] == CLASS_INFEASIBLE
    assert result["classifications"]["fillet_family_status"] == CLASS_INFEASIBLE
    assert result["classifications"]["single_arc_family_status"] == CLASS_INFEASIBLE
    assert result["classifications"]["w6_overall_status"] == CLASS_UNKNOWN
    comparison = result["old_result_comparison"]
    assert "start_clearance_below_required:north:0.0" in comparison[
        "old_reasons_with_north"
    ]
    assert "path_clearance_below_required:north:0.0" in comparison[
        "old_reasons_with_north"
    ]
    assert comparison["north_clearance_failures_removed_by_discrete_geometry"] is True
    assert len(comparison["independent_hard_failures_after_reassessment"]) == 15
    assert comparison["old_infeasible_solely_due_to_continuous_north_assumption"] is False
    assert comparison["minimum_real_obstacle_clearance_on_legacy_paths_m"] > 0.2
    assert result["answers"]["steering_conflict_remains"] is True
    assert result["answers"]["curvature_feasible_legacy_connector_found"] is False
    assert result["answers"]["curvature_feasible_smooth_connector_found"] is False
    for candidate in result["legacy_candidates"]:
        assert candidate["classification"] == CLASS_INFEASIBLE
        assert candidate["min_known_obstacle_clearance_m"] > 0.2
        assert candidate["unknown_pose_count"] > 0
        assert not any(":north:" in item for item in candidate["hard_failures"])


def test_no_safety_threshold_was_relaxed():
    inputs = load_evidence(EVIDENCE_DIR)
    assert inputs.wheelbase_m == 3.0
    assert math.degrees(inputs.max_steer_rad) == pytest.approx(45.0)
    assert inputs.tolerances.obstacle_clearance_m == 0.20
    assert inputs.tolerances.lateral_m == 0.15
    assert inputs.tolerances.longitudinal_m == 0.08
    assert inputs.min_legal_radius_m == pytest.approx(3.0)


def test_north_continuous_segment_is_explicitly_discarded():
    inputs = load_evidence(EVIDENCE_DIR)
    assert "discarded" in inputs.stripped_north_segment_note
    assert "replaced" in inputs.stripped_north_segment_note
    assert len(inputs.known_obstacles) == 27
    assert len(inputs.unknown_obstacles) == 1
