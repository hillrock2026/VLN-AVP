"""Offline North Strip approach feasibility tests."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import (
    ApproachEndpoint,
    evaluate_approach_endpoint,
    generate_approach_endpoints,
    plan_approach_endpoint,
)
from vln.carla.north_strip_approach_feasibility import (
    APPROACH_SAMPLE_STEP_M,
    FEASIBLE_UNDER_KNOWN_GEOMETRY,
    INFEASIBLE,
    UNKNOWN,
    ApproachStart,
    assess_north_strip_approaches,
    evaluate_offline_approach_endpoint,
    generate_offline_approach_endpoints,
    load_scenario_starts,
    synthetic_starts,
)
from vln.carla.parking_entities import BAY_ENTITIES
from vln.carla.parking_geometry import footprint_clearance, footprint_polygon_clearance
from vln.carla.parking_scenarios import REGISTERED_BAY_IDS, SUPPORTED_TARGETS
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.target_slot_geometry import NORTH_STRIP_CANDIDATE
from vln.carla.target_slot_usability import assess_north_strip_usability

REPO_ROOT = Path(__file__).resolve().parents[2]
PRODUCTION_MODULES = (
    REPO_ROOT / "src/vln/carla/parking_entities.py",
    REPO_ROOT / "src/vln/carla/parking_scenarios.py",
    REPO_ROOT / "src/vln/carla/target_approach.py",
    REPO_ROOT / "src/vln/carla/approach_feasibility.py",
    REPO_ROOT / "src/vln/carla/kernel_bridge.py",
    REPO_ROOT / "src/vln/parking/entry.py",
    REPO_ROOT / "src/vln/parking/alignment.py",
    REPO_ROOT / "src/vln/parking/completion.py",
)


def _assessment():
    return assess_north_strip_approaches()


def _results_for(assessment, start_id):
    return tuple(
        result for result in assessment.results if result.start.start_id == start_id
    )


def _summary_for(assessment, start_id):
    return next(
        summary
        for summary in assessment.start_summaries
        if summary.start_id == start_id
    )


def test_production_planner_is_bay03_identity_gated() -> None:
    target = replace(
        bay03_alignment_target(task_id="test-identity"),
        bay_id="bay_w7_north_strip",
    )
    with pytest.raises(ValueError):
        generate_approach_endpoints(target)
    with pytest.raises(ValueError):
        plan_approach_endpoint(task_id="test-identity", target=target)


def test_scenario_starts_are_loaded_and_labeled() -> None:
    starts = load_scenario_starts()
    assert [start.start_id for start in starts] == [
        "config_w6",
        "config_w5",
        "config_w4",
        "config_w7",
        "config_w8",
    ]
    assert all(start.source == "scenario_config_cap10a01" for start in starts)
    by_id = {start.start_id: start for start in starts}
    assert by_id["config_w5"].x == pytest.approx(-6.3)
    assert by_id["config_w6"].x == pytest.approx(-5.1)
    assert by_id["config_w7"].x == pytest.approx(-4.2)
    assert by_id["config_w8"].x == pytest.approx(-3.9)
    assert by_id["config_w8"].yaw_rad == pytest.approx(math.radians(-90.0))


def test_synthetic_starts_are_clearly_labeled() -> None:
    usability = assess_north_strip_usability()
    starts = synthetic_starts(NORTH_STRIP_CANDIDATE, usability)
    assert len(starts) == 4
    assert all(start.source == "synthetic_test_fixture" for start in starts)
    by_id = {start.start_id: start for start in starts}
    assert by_id["synthetic_usable_region_east_edge"].x == pytest.approx(
        usability.center_region.max_x
    )
    assert by_id["synthetic_east_aisle"].x == pytest.approx(
        NORTH_STRIP_CANDIDATE.observed_envelope.max_x + 1.5
    )
    assert by_id["synthetic_north_aisle"].y == pytest.approx(
        NORTH_STRIP_CANDIDATE.observed_envelope.max_y + 2.0
    )
    assert by_id["synthetic_west_inside"].yaw_rad == pytest.approx(0.0)


def test_endpoint_grid_matches_alignment_tolerances_and_region() -> None:
    usability = assess_north_strip_usability()
    endpoints = generate_offline_approach_endpoints(
        NORTH_STRIP_CANDIDATE, usability
    )
    assert len(endpoints) == 15
    assert len({endpoint.endpoint_id for endpoint in endpoints}) == 15

    center_x, center_y = NORTH_STRIP_CANDIDATE.estimated_center
    heading = NORTH_STRIP_CANDIDATE.estimated_heading_rad.value
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    longitudinal = set()
    lateral = set()
    for endpoint in endpoints:
        assert usability.center_region.contains_point(endpoint.x, endpoint.y)
        assert endpoint.yaw_rad == pytest.approx(heading)
        assert endpoint.standoff_m > 0.0
        dx = endpoint.x - center_x
        dy = endpoint.y - center_y
        longitudinal.add(round(dx * forward[0] + dy * forward[1], 6))
        lateral.add(round(dx * left[0] + dy * left[1], 6))
    assert longitudinal == {-0.08, 0.0, 0.08}
    assert lateral == {-0.15, -0.075, 0.0, 0.075, 0.15}


def test_synthetic_east_edge_start_is_feasible_under_known_geometry() -> None:
    assessment = _assessment()
    results = _results_for(assessment, "synthetic_usable_region_east_edge")
    assert len(results) == 15
    assert all(item.classification == FEASIBLE_UNDER_KNOWN_GEOMETRY for item in results)
    assert _summary_for(assessment, "synthetic_usable_region_east_edge").status == (
        FEASIBLE_UNDER_KNOWN_GEOMETRY
    )

    result = next(
        item
        for item in results
        if item.endpoint.endpoint_id == "offline_l+0.000_t+0.000"
    )
    assert result.path is not None
    assert len(result.path) == 2
    for actual, expected in zip(
        result.path, ((-5.703, -13.025), (-8.97, -13.025))
    ):
        assert actual == pytest.approx(expected)
    assert result.metrics["path_length_m"] == pytest.approx(3.267)
    assert result.metrics["steering"]["max_required_steer_deg"] == pytest.approx(0.0)
    assert result.metrics["path_unknown_space_pose_count"] == 0
    assert result.metrics["path_min_clearances"]["north"]["measured_m"] == pytest.approx(
        1.085
    )
    assert result.metrics["path_min_clearances"]["south"]["measured_m"] == pytest.approx(
        1.085
    )
    assert result.metrics["path_min_clearances"]["east"]["measured_m"] == pytest.approx(
        0.2
    )
    assert result.metrics["path_min_clearances"]["west"]["measured_m"] >= 3.4
    assert (
        result.metrics["path_min_clearances"]["SM_Wheel_Stop9"]["measured_m"]
        >= 1.5
    )


def test_real_north_starts_do_not_produce_a_feasible_approach() -> None:
    assessment = _assessment()
    for start_id in ("config_w5", "config_w6", "config_w7"):
        summary = _summary_for(assessment, start_id)
        assert summary.feasible_count == 0
        assert summary.status == INFEASIBLE
        results = _results_for(assessment, start_id)
        assert all(item.classification == INFEASIBLE for item in results)
        assert any(
            any("path_clearance_below_required:north" in reason for reason in item.reasons)
            or any("start_clearance_below_required:north" in reason for reason in item.reasons)
            for item in results
        )

    w8 = _summary_for(assessment, "config_w8")
    assert w8.feasible_count == 0
    assert w8.status == UNKNOWN
    assert all(
        "connector_requires_reverse_or_overshoot" in item.reasons
        for item in _results_for(assessment, "config_w8")
    )

    assert assessment.real_start_feasible_count == 0
    assert assessment.real_start_status == UNKNOWN


def test_east_aisle_start_is_unknown_not_feasible() -> None:
    assessment = _assessment()
    results = _results_for(assessment, "synthetic_east_aisle")
    assert results
    assert all(item.classification == UNKNOWN for item in results)
    assert all(
        any(reason.startswith("path_enters_unscanned_space:") for reason in item.reasons)
        for item in results
    )
    assert _summary_for(assessment, "synthetic_east_aisle").status == UNKNOWN


def test_wheel_stop_solid_end_blocks_pose_that_clears_its_center_point() -> None:
    stop = NORTH_STRIP_CANDIDATE.wheel_stops[0]
    # Footprint spans y [-15.64, -13.76]; the wheel stop spans y [-13.804,
    # -11.996], so the footprint clips only the stop's south end and the stop
    # center point (-13.13, -12.90) remains outside the footprint.
    start = ApproachStart(
        start_id="wheel_stop_end_contact",
        x=-12.0,
        y=-14.7,
        yaw_rad=math.pi,
        source="synthetic_test_fixture",
        description="footprint clips the wheel-stop end, not its center point",
    )
    point = footprint_clearance(
        start.x, start.y, start.yaw_rad, PARKING_FOOTPRINT, (stop.center,)
    )
    solid = footprint_polygon_clearance(
        start.x, start.y, start.yaw_rad, PARKING_FOOTPRINT, stop.rectangle
    )
    assert point["min_clearance_m"] > 0.2
    assert solid["min_clearance_m"] == pytest.approx(0.0)

    assessment = assess_north_strip_approaches(starts=(start,))
    assert len(assessment.results) == 15
    assert all(item.classification == INFEASIBLE for item in assessment.results)
    for item in assessment.results:
        assert any(
            reason.startswith("start_clearance_below_required:SM_Wheel_Stop9:")
            for reason in item.reasons
        )
        assert item.metrics["start_clearances"]["SM_Wheel_Stop9"]["measured_m"] == 0.0


def test_footprint_sweep_detects_beam_when_center_is_clear() -> None:
    # Center is 0.5 m from the north beam, above the 0.2 m guard, but the
    # rotated footprint crosses y=-11.0.
    start = ApproachStart(
        start_id="beam_footprint_contact",
        x=-6.0,
        y=-11.5,
        yaw_rad=math.pi,
        source="synthetic_test_fixture",
        description="center clear of beam, footprint crosses it",
    )
    assert abs(start.y - (-11.0)) == pytest.approx(0.5)
    assessment = assess_north_strip_approaches(starts=(start,))
    assert all(item.classification == INFEASIBLE for item in assessment.results)
    first = assessment.results[0]
    assert first.metrics["start_clearances"]["north"]["measured_m"] == 0.0
    assert any(
        reason.startswith("start_clearance_below_required:north:")
        for reason in first.reasons
    )


def test_endpoint_outside_candidate_region_is_rejected() -> None:
    usability = assess_north_strip_usability()
    start = synthetic_starts(NORTH_STRIP_CANDIDATE, usability)[0]
    endpoint = ApproachEndpoint(
        endpoint_id="outside_center_region",
        x=usability.center_region.max_x + 0.5,
        y=usability.nominal_pose[1],
        yaw_rad=usability.nominal_pose[2],
        standoff_m=0.0,
        lateral_m=0.0,
        source="test",
    )
    result = evaluate_offline_approach_endpoint(start, endpoint)
    assert result.classification == INFEASIBLE
    assert "endpoint_outside_candidate_center_region" in result.reasons


def test_endpoint_heading_error_is_rejected() -> None:
    usability = assess_north_strip_usability()
    start = synthetic_starts(NORTH_STRIP_CANDIDATE, usability)[0]
    endpoint = ApproachEndpoint(
        endpoint_id="heading_error",
        x=usability.nominal_pose[0],
        y=usability.nominal_pose[1],
        yaw_rad=usability.nominal_pose[2] + math.radians(10.0),
        standoff_m=3.267,
        lateral_m=0.0,
        source="test",
    )
    result = evaluate_offline_approach_endpoint(start, endpoint)
    assert result.classification == INFEASIBLE
    assert any(
        reason.startswith("endpoint_heading_error_exceeds_alignment_tolerance:")
        for reason in result.reasons
    )


def test_insufficient_alignment_room_is_rejected() -> None:
    usability = assess_north_strip_usability()
    start = synthetic_starts(NORTH_STRIP_CANDIDATE, usability)[0]
    endpoint = ApproachEndpoint(
        endpoint_id="east_edge_no_room",
        x=usability.center_region.max_x - 0.02,
        y=usability.nominal_pose[1],
        yaw_rad=usability.nominal_pose[2],
        standoff_m=0.02,
        lateral_m=0.0,
        source="test",
    )
    result = evaluate_offline_approach_endpoint(start, endpoint)
    assert result.classification == INFEASIBLE
    assert any(
        reason.startswith("insufficient_alignment_longitudinal_room:")
        for reason in result.reasons
    )


def test_alignment_linkage_metrics_for_feasible_endpoints() -> None:
    assessment = _assessment()
    feasible = [
        item
        for item in assessment.results
        if item.classification == FEASIBLE_UNDER_KNOWN_GEOMETRY
    ]
    assert feasible
    for item in feasible:
        metrics = item.metrics
        assert abs(metrics["endpoint_longitudinal_offset_m"]) <= 0.08 + 1e-9
        assert abs(metrics["endpoint_lateral_offset_m"]) <= 0.15 + 1e-9
        assert abs(metrics["endpoint_heading_error_deg"]) <= 2.0 + 1e-9
        assert metrics["distance_to_target_center_m"] <= 0.17 + 1e-9
        assert metrics["alignment_room_longitudinal_m"] >= 0.08
        assert metrics["alignment_room_lateral_m"] >= 0.15
        assert metrics["endpoint_inside_center_region"] is True
        assert metrics["endpoint_footprint_inside_usable_region"] is True
        assert metrics["target_heading_is_estimate"] is True
        assert any("target heading pi is an estimate" in note for note in item.assumptions)
        assert item.path is not None


def test_all_results_are_retained_and_counted() -> None:
    assessment = _assessment()
    expected_starts = len(assessment.start_summaries)
    assert expected_starts == 9
    assert len(assessment.endpoints) == 15
    assert len(assessment.results) == expected_starts * 15
    for summary in assessment.start_summaries:
        assert summary.endpoint_count == 15
        assert (
            summary.feasible_count
            + summary.infeasible_count
            + summary.unknown_count
            == 15
        )


def test_unknown_evidence_and_production_isolation_are_explicit() -> None:
    assessment = _assessment()
    assert assessment.target_heading_is_estimate is True
    assert len(assessment.unknown_regions) >= 4
    assert assessment.production_ready is False
    assert assessment.conservative_polygon is None
    with pytest.raises(ValueError):
        assessment.require_production_ready()

    slot_id = NORTH_STRIP_CANDIDATE.slot_id
    assert slot_id not in REGISTERED_BAY_IDS
    assert all(slot_id != bay_id for bay_id, _ in SUPPORTED_TARGETS)
    assert {entity.bay_id for entity in BAY_ENTITIES} == {"bay03", "bay11"}
    for path in PRODUCTION_MODULES:
        assert "north_strip_approach_feasibility" not in path.read_text(
            encoding="utf-8"
        )


def test_bay03_approach_planner_behavior_is_unchanged() -> None:
    target = bay03_alignment_target(task_id="test-bay03-regression")
    endpoint = ApproachEndpoint(
        endpoint_id="reference",
        x=target.reference_xy[0],
        y=target.reference_xy[1],
        yaw_rad=target.reference_heading_rad,
        standoff_m=target.standoff_m,
        lateral_m=0.0,
    )
    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id="test-bay03-regression"
    )
    assert evaluation.ok, evaluation.reasons
    assert evaluation.alignment_status == "ALREADY_ALIGNED"


def test_invalid_inputs_fail_closed() -> None:
    with pytest.raises(ValueError):
        assess_north_strip_approaches(starts=())
    with pytest.raises(ValueError):
        assess_north_strip_approaches(
            starts=load_scenario_starts(), sample_step_m=0.0
        )
    with pytest.raises(TypeError):
        assess_north_strip_approaches(starts=(object(),))  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        ApproachStart(
            start_id="nan",
            x=float("nan"),
            y=0.0,
            yaw_rad=0.0,
            source="test",
        )
    assert APPROACH_SAMPLE_STEP_M == pytest.approx(0.25)
