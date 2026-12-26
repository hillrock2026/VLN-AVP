"""Tests for the North Strip conservative vehicle-usable region assessment."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.parking_entities import BAY_ENTITIES
from vln.carla.parking_geometry import Footprint
from vln.carla.parking_scenarios import REGISTERED_BAY_IDS, SUPPORTED_TARGETS
from vln.carla.parking_verdict import (
    BAY03_POLYGON,
    BAY11_POLYGON,
    evaluate_parking_verdict,
)
from vln.carla.target_slot_geometry import (
    BOUNDARY_PAINTED_LINE,
    BOUNDARY_STRUCTURAL_COLUMN_BEAM,
    BOUNDARY_STRUCTURAL_WALL,
    BOUNDARY_VISUAL_UNVERIFIED,
    NORTH_STRIP_CANDIDATE,
    VERIFICATION_PARTIAL,
    VERIFICATION_VERIFIED,
    BoundarySegment,
    GeometryEstimate,
    MeasuredDimensions,
    ObservedEnvelope,
)
from vln.carla.target_slot_usability import (
    PAINTED_BOUNDARY_CLEARANCE_M,
    PHYSICAL_OBSTACLE_CLEARANCE_M,
    REGION_FEASIBLE_CANDIDATE,
    REGION_INFEASIBLE,
    assess_north_strip_usability,
    assess_vehicle_usable_region,
)

REPO_ROOT = Path(__file__).resolve().parents[2]

PRODUCTION_MODULES = (
    REPO_ROOT / "src/vln/carla/parking_entities.py",
    REPO_ROOT / "src/vln/carla/parking_scenarios.py",
    REPO_ROOT / "src/vln/carla/target_approach.py",
    REPO_ROOT / "src/vln/carla/kernel_bridge.py",
    REPO_ROOT / "src/vln/parking/entry.py",
    REPO_ROOT / "src/vln/parking/alignment.py",
    REPO_ROOT / "src/vln/parking/completion.py",
)


def _checks(assessment) -> dict[str, object]:
    return {check.constraint_id: check for check in assessment.clearances}


def _synthetic_candidate():
    return replace(
        NORTH_STRIP_CANDIDATE,
        observed_envelope=ObservedEnvelope(0.0, 10.0, 0.0, 6.0),
        estimated_center=(5.0, 3.0),
        measured_dimensions=MeasuredDimensions(x_extent_m=10.0, y_extent_m=6.0),
        boundary_segments=(
            BoundarySegment(
                "south", BOUNDARY_PAINTED_LINE, (0.0, 0.0), (10.0, 0.0)
            ),
            BoundarySegment(
                "north",
                BOUNDARY_STRUCTURAL_COLUMN_BEAM,
                (0.0, 6.0),
                (10.0, 6.0),
            ),
            BoundarySegment(
                "west", BOUNDARY_STRUCTURAL_WALL, (0.0, 0.0), (0.0, 6.0)
            ),
            BoundarySegment(
                "east", BOUNDARY_VISUAL_UNVERIFIED, (10.0, 0.0), (10.0, 6.0)
            ),
        ),
        wheel_stops=(),
    )


def test_north_strip_is_feasible_candidate_but_not_production_geometry() -> None:
    assessment = assess_north_strip_usability()
    candidate = NORTH_STRIP_CANDIDATE

    assert assessment.region_status == REGION_FEASIBLE_CANDIDATE
    assert assessment.verification_status == VERIFICATION_PARTIAL
    assert assessment.production_ready is False
    assert assessment.conservative_polygon is None
    assert candidate.conservative_polygon is None
    assert assessment.usable_region_candidate is not None
    assert assessment.usable_region_candidate.polygon != candidate.observed_envelope.polygon

    with pytest.raises(ValueError):
        assessment.require_production_ready()


def test_north_strip_clearances_match_hand_calculation() -> None:
    assessment = assess_north_strip_usability()
    checks = _checks(assessment)

    assert assessment.footprint_half_length_m == pytest.approx(2.503)
    assert assessment.footprint_half_width_m == pytest.approx(0.94)
    assert assessment.footprint_front_margin_m == pytest.approx(0.3)
    assert PAINTED_BOUNDARY_CLEARANCE_M == pytest.approx(0.05)
    assert PHYSICAL_OBSTACLE_CLEARANCE_M == pytest.approx(0.20)

    assert checks["south"].measured_m == pytest.approx(1.085, abs=1e-6)
    assert checks["south"].required_m == pytest.approx(0.05)
    assert checks["north"].measured_m == pytest.approx(1.085, abs=1e-6)
    assert checks["north"].required_m == pytest.approx(0.20)
    assert checks["west"].measured_m == pytest.approx(3.467, abs=1e-6)
    assert checks["west"].required_m == pytest.approx(0.20)
    assert checks["east"].measured_m == pytest.approx(3.467, abs=1e-6)
    assert checks["east"].required_m == pytest.approx(0.20)
    assert checks["SM_Wheel_Stop9"].measured_m == pytest.approx(1.549, abs=1e-3)
    assert checks["SM_Wheel_Stop9"].required_m == pytest.approx(0.20)
    assert all(check.satisfied for check in assessment.clearances)
    assert assessment.footprint_inside_envelope is True

    center = assessment.center_region
    region = assessment.usable_region_candidate
    assert center is not None and region is not None
    assert center.min_x == pytest.approx(-10.31918994140625)
    assert center.max_x == pytest.approx(-5.703)
    assert center.min_y == pytest.approx(-14.06)
    assert center.max_y == pytest.approx(-12.14)
    assert region.min_x == pytest.approx(-12.82218994140625)
    assert region.max_x == pytest.approx(-3.2)
    assert region.min_y == pytest.approx(-15.0)
    assert region.max_y == pytest.approx(-11.2)


def test_wall_and_column_beam_bound_the_region_without_the_wheel_stop() -> None:
    candidate = replace(NORTH_STRIP_CANDIDATE, wheel_stops=())
    assessment = assess_vehicle_usable_region(candidate)
    center = assessment.center_region
    assert center is not None

    # West wall x=-14.94 + 0.20 + half_length 2.503.
    assert center.min_x == pytest.approx(-12.237)
    # North column/beam y=-11.0 - 0.20 - half_width 0.94.
    assert center.max_y == pytest.approx(-12.14)
    # South painted line uses the 0.05 margin.
    assert center.min_y == pytest.approx(-14.06)


def test_wheel_stop_is_a_solid_segment_constraint_not_a_point() -> None:
    assessment = assess_north_strip_usability()
    stop = NORTH_STRIP_CANDIDATE.wheel_stops[0]
    rectangle = stop.rectangle

    assert len(rectangle) == 4
    assert len(set(rectangle)) == 4
    assert max(x for x, _ in rectangle) - min(x for x, _ in rectangle) == pytest.approx(
        stop.width_m
    )
    assert max(y for _, y in rectangle) - min(y for _, y in rectangle) == pytest.approx(
        stop.length_m
    )
    area = 0.0
    for index, (x0, y0) in enumerate(rectangle):
        x1, y1 = rectangle[(index + 1) % len(rectangle)]
        area += x0 * y1 - x1 * y0
    assert abs(area) / 2.0 > 0.3

    center = assessment.center_region
    assert center is not None
    stop_max_x = max(x for x, _ in rectangle)
    assert center.min_x == pytest.approx(stop_max_x + 0.20 + 2.503)
    assert center.min_x > -12.237  # tighter than the west wall alone
    wheel_check = _checks(assessment)["SM_Wheel_Stop9"]
    assert wheel_check.satisfied is True


def test_unknown_east_boundary_is_not_silently_free_space() -> None:
    candidate = NORTH_STRIP_CANDIDATE
    assessment = assess_north_strip_usability()
    east = _checks(assessment)["east"]

    assert east.source == BOUNDARY_VISUAL_UNVERIFIED
    assert east.required_m == pytest.approx(0.20)
    assert assessment.center_region.max_x == pytest.approx(-5.703)

    painted_segments = tuple(
        replace(segment, source=BOUNDARY_PAINTED_LINE)
        if segment.edge_id == "east"
        else segment
        for segment in candidate.boundary_segments
    )
    painted = assess_vehicle_usable_region(
        replace(candidate, boundary_segments=painted_segments)
    )
    assert painted.center_region.max_x == pytest.approx(-5.553)
    assert painted.center_region.max_x > assessment.center_region.max_x


def test_unverified_boundary_blocks_a_verified_candidate() -> None:
    base = assess_north_strip_usability()
    assert base.usable_region_candidate is not None
    verified = replace(
        NORTH_STRIP_CANDIDATE,
        verification_status=VERIFICATION_VERIFIED,
        conservative_polygon=base.usable_region_candidate.polygon,
        production_ready=True,
    )
    verified.require_production_ready()

    assessment = assess_vehicle_usable_region(verified)
    assert assessment.verification_status == VERIFICATION_VERIFIED
    assert "east" in assessment.unverified_boundary_ids
    assert assessment.production_ready is False
    assert assessment.conservative_polygon is None
    with pytest.raises(ValueError):
        assessment.require_production_ready()


def test_region_too_small_for_footprint_cannot_be_productionized() -> None:
    assessment = assess_vehicle_usable_region(
        NORTH_STRIP_CANDIDATE,
        Footprint(half_length=10.0, half_width=10.0),
    )
    assert assessment.region_status == REGION_INFEASIBLE
    assert assessment.center_region is None
    assert assessment.usable_region_candidate is None
    assert assessment.production_ready is False
    with pytest.raises(ValueError):
        assessment.require_production_ready()


def test_synthetic_geometry_is_hand_calculable() -> None:
    assessment = assess_vehicle_usable_region(_synthetic_candidate())
    center = assessment.center_region
    assert center is not None

    # 10 x 6 envelope, 5.006 x 1.88 footprint, 0.20 physical / 0.05 painted.
    assert center.min_x == pytest.approx(0.20 + 2.503)
    assert center.max_x == pytest.approx(10.0 - 0.20 - 2.503)
    assert center.min_y == pytest.approx(0.05 + 0.94)
    assert center.max_y == pytest.approx(6.0 - 0.20 - 0.94)
    checks = _checks(assessment)
    assert checks["west"].measured_m == pytest.approx(2.497)
    assert checks["east"].measured_m == pytest.approx(2.497)
    assert checks["south"].measured_m == pytest.approx(2.06)
    assert checks["north"].measured_m == pytest.approx(2.06)
    assert assessment.production_ready is False  # east remains unverified


def test_missing_provenance_fails_closed() -> None:
    with pytest.raises(ValueError):
        assess_vehicle_usable_region(
            replace(NORTH_STRIP_CANDIDATE, geometry_provenance=())
        )


def test_missing_envelope_or_pose_fails_closed() -> None:
    with pytest.raises(ValueError):
        assess_vehicle_usable_region(
            replace(NORTH_STRIP_CANDIDATE, observed_envelope=None)
        )
    with pytest.raises(ValueError):
        assess_vehicle_usable_region(
            replace(NORTH_STRIP_CANDIDATE, estimated_center=None)
        )
    with pytest.raises(ValueError):
        assess_vehicle_usable_region(
            replace(NORTH_STRIP_CANDIDATE, estimated_heading_rad=None)
        )


def test_diagonal_boundary_fails_closed() -> None:
    diagonal = BoundarySegment(
        "diagonal", BOUNDARY_PAINTED_LINE, (0.0, 0.0), (1.0, 1.0)
    )
    with pytest.raises(ValueError):
        assess_vehicle_usable_region(
            replace(
                NORTH_STRIP_CANDIDATE,
                boundary_segments=NORTH_STRIP_CANDIDATE.boundary_segments + (diagonal,),
            )
        )


def test_boundary_outside_envelope_fails_closed() -> None:
    outside = BoundarySegment(
        "outside", BOUNDARY_PAINTED_LINE, (-20.0, -15.05), (-3.0, -15.05)
    )
    with pytest.raises(ValueError):
        assess_vehicle_usable_region(
            replace(
                NORTH_STRIP_CANDIDATE,
                boundary_segments=(outside,)
                + NORTH_STRIP_CANDIDATE.boundary_segments[1:],
            )
        )


def test_contradictory_boundary_id_fails_closed() -> None:
    segments = tuple(
        BoundarySegment("west", BOUNDARY_STRUCTURAL_WALL, (-2.0, -15.05), (-2.0, -11.0))
        if segment.edge_id == "west"
        else segment
        for segment in NORTH_STRIP_CANDIDATE.boundary_segments
    )
    with pytest.raises(ValueError):
        assess_vehicle_usable_region(
            replace(NORTH_STRIP_CANDIDATE, boundary_segments=segments)
        )


def test_non_cardinal_heading_fails_closed() -> None:
    heading = GeometryEstimate(
        value=math.pi / 4.0,
        unit="rad",
        source="synthetic diagonal heading",
    )
    with pytest.raises(ValueError):
        assess_vehicle_usable_region(
            replace(NORTH_STRIP_CANDIDATE, estimated_heading_rad=heading)
        )


def test_assessment_does_not_enter_binding_or_production_code() -> None:
    slot_id = NORTH_STRIP_CANDIDATE.slot_id
    assert slot_id not in REGISTERED_BAY_IDS
    assert all(slot_id != bay_id for bay_id, _ in SUPPORTED_TARGETS)
    for path in PRODUCTION_MODULES:
        assert "target_slot_usability" not in path.read_text(encoding="utf-8")


def test_bay03_and_bay11_geometry_and_verdict_are_unchanged() -> None:
    assert BAY03_POLYGON == (
        (-4.0, -19.89),
        (-14.4, -19.89),
        (-14.4, -22.39),
        (-4.0, -22.39),
    )
    assert BAY11_POLYGON == (
        (-4.0, -14.89),
        (-14.4, -14.89),
        (-14.4, -17.39),
        (-4.0, -17.39),
    )
    assert {entity.bay_id for entity in BAY_ENTITIES} == {"bay03", "bay11"}

    verdict = evaluate_parking_verdict(
        target_node_id="park_slot",
        target_bay_id="bay03",
        x=-9.5,
        y=-21.1,
        yaw_rad=math.pi,
        speed_mps=0.0,
        stop_stable=True,
        stable_position_drift_m=0.0,
        collision_count=0,
        safety_stop_reason="success",
        kernel_execution_status="completed",
    )
    assert verdict.ok is True
