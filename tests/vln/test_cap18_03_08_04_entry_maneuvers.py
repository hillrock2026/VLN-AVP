"""CAP-18.03-08-04: scene-derived Entry staging search tests.

Offline only. The real bay-03 geometry constants and a real footprint are used,
but no CARLA, Taichu or Kernel call is made. The obstacle points are far from
the route; they exist only to supply the clearance-evidence flag the production
audit requires. The fresh/expired evidence records are explicit fixtures.
"""

from __future__ import annotations

import math
from datetime import datetime, timezone

import pytest

from vln.carla import PARKING_FOOTPRINT
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.entry_maneuvers import (
    ENTRY_STAGING_SEARCH_SCHEMA,
    find_executable_entry_staging_pose,
)
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
)
from vln.carla.entry_scene import (
    BAY03_POLYGON,
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
    build_bay03_entry_route,
)
from vln.carla.entry_scene import select_profile_entry_route
from vln.carla.scene_entry_maneuvers import derive_entry_maneuvers
from vln.carla.target_profiles import require_target_profile
from vln.parking.entry import EntryBudget, EntryTolerances

START = (-4.0633, -17.1743, math.radians(-89.7109))
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
EXPECTATION = SteeringEvidenceExpectation(
    vehicle_id="vehicle.dodge.charger",
    map_name="Carla/Maps/UndergroundCarPark",
)


def _production_selector():
    profile = require_target_profile("bay03", "park_slot")

    def selector(**kwargs):
        return select_profile_entry_route(profile, **kwargs)

    return selector


def _evidence(captured_at: str | None = None) -> ClosedLoopEvidence:
    return ClosedLoopEvidence(
        source_id="cap18-03-08-03/run-02",
        provenance=("run-02",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.35),
        sample_count=1035,
        high_command_sample_count=132,
        response_ratio_low=0.80,
        response_ratio_median=0.86,
        response_ratio_high=0.92,
        max_observed_command=0.7575,
        notes="test fixture from the real run-02 response distribution",
        scope_notes="offline fixture; no motion",
        captured_at=captured_at or datetime.now(timezone.utc).isoformat(),
        source_episode_id="cap18-03-08-03-r2",
        source_telemetry_ref="kernel_bridge_transactions.jsonl",
        measurement_method=(
            "delta_eff = atan(wheelbase * yaw_rate / speed); "
            "ratio = |delta_eff| / (MAX_STEER_EFF * |steer|)"
        ),
        support_envelope_deg=0.80 * 45.0 * 0.9,
    )


def test_derived_maneuvers_include_large_radius_low_steer_family():
    maneuvers = derive_entry_maneuvers(
        entry_start_pose=(-2.0, -13.19, math.radians(-90.0)),
        terminal_pose=PARKING_SLOT_XY,
        terminal_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_xy=PARKING_ENTRY_XY,
        wheelbase_m=3.0,
        max_steer_rad=math.radians(45.0),
        radius_factors=(1.1, 1.5, 2.0, 2.5),
        max_route_length_m=float(EntryBudget().max_total_distance_m),
        max_maneuvers=500,
        include_reverse=True,
    )
    radii = {round(item.radius_m or 0.0, 2) for item in maneuvers}
    assert {6.0, 7.5} <= radii
    low_steer = [
        item
        for item in maneuvers
        if item.radius_m is not None and item.radius_m >= 6.0
    ]
    assert low_steer


def test_wide_search_finds_executable_staging_pose_with_fresh_evidence():
    production_route, _ = build_bay03_entry_route(
        task_id="cap18-03-08-04",
        actual_pose=START,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    target = bay03_alignment_target(
        task_id="cap18-03-08-04", obstacle_points=FAR_OBSTACLES
    )
    result = find_executable_entry_staging_pose(
        task_id="cap18-03-08-04",
        current_pose=START,
        production_route=production_route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=target.reference_xy,
        alignment_reference_heading_rad=target.reference_heading_rad,
        closed_loop_evidence=_evidence(),
        entry_route_selector=_production_selector(),
        entry_route_selector_source="select_profile_entry_route",
        evidence_expectation=EXPECTATION,
        max_poses=5,
        max_scene_maneuvers=240,
        longitudinal_offsets=(5.0, 4.0),
        lateral_offsets=(2.0, 1.0, 0.0),
    )
    assert result["schema"] == ENTRY_STAGING_SEARCH_SCHEMA
    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    selected = result["selected"]
    assert selected is not None
    assert selected["execution_ready"] is True
    assert selected["overall_reachability"] == "FEASIBLE_CLOSED_LOOP"
    assert selected["required_steer_deg"] < 32.0
    assert selected["required_command"] <= 0.9
    assert selected["min_obstacle_clearance_m"] >= 0.2
    assert selected["pose"]["yaw_deg"] == pytest.approx(-90.0, abs=1e-6)


def test_wide_search_rejects_expired_evidence():
    production_route, _ = build_bay03_entry_route(
        task_id="cap18-03-08-04",
        actual_pose=START,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    target = bay03_alignment_target(
        task_id="cap18-03-08-04", obstacle_points=FAR_OBSTACLES
    )
    result = find_executable_entry_staging_pose(
        task_id="cap18-03-08-04",
        current_pose=START,
        production_route=production_route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=target.reference_xy,
        alignment_reference_heading_rad=target.reference_heading_rad,
        closed_loop_evidence=_evidence("2020-01-01T00:00:00+00:00"),
        entry_route_selector=_production_selector(),
        entry_route_selector_source="select_profile_entry_route",
        evidence_expectation=EXPECTATION,
        max_poses=5,
        max_scene_maneuvers=240,
        longitudinal_offsets=(5.0, 4.0),
        lateral_offsets=(2.0, 1.0, 0.0),
    )
    assert result["status"] != "EXECUTABLE_STAGING_FOUND"
    assert result["selected"] is None
    assert result["executable_pose_count"] == 0
    assert result["evidence"]["validity"]["live_eligible"] is False
    assert "evidence_expired" in result["evidence"]["validity"]["reasons"]

def test_closed_loop_evidence_builder_uses_conservative_high_command_quantiles():
    from datetime import datetime, timezone

    from vln.carla.entry_reachability import closed_loop_evidence_from_analysis

    captured = datetime.now(timezone.utc).isoformat()
    samples = []
    for index in range(220):
        samples.append(
            {
                "physics": {"motion_direction": "FORWARD"},
                "status": "VALID",
                "flags": [],
                "usable": {"steer_response": True},
                "transaction": {"status": "CONSISTENT"},
                "provenance": {
                    "request_id": "t1",
                    "received_utc": captured,
                },
                "values": {
                    "steer_reference": {"value": 0.70},
                    "yaw_implied_steer_ratio": {"value": 0.60},
                    "speed_horizontal_pre_mps": {"value": 0.20},
                },
            }
        )
    report = {
        "sample_records": samples,
        "evidence": {
            "capture_provenance": {"last_captured_utc": captured},
            "source_files": ["run/approach/kernel_bridge_transactions.jsonl"],
        },
    }
    evidence = closed_loop_evidence_from_analysis(
        report,
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        source_episode_id="test-episode",
    )
    assert evidence.sample_count == 220
    assert evidence.high_command_sample_count == 220
    assert evidence.max_observed_command == pytest.approx(0.70)
    assert evidence.response_ratio_low == pytest.approx(0.60 / 0.70)
    assert evidence.response_ratio_median == pytest.approx(0.60 / 0.70)
    assert evidence.response_ratio_high == pytest.approx(0.60 / 0.70)
    assert evidence.support_envelope_deg == pytest.approx(
        (0.60 / 0.70) * 45.0 * 0.9
    )
    assert evidence.captured_at == captured
    assert evidence.source_telemetry_ref.endswith(
        "kernel_bridge_transactions.jsonl"
    )
