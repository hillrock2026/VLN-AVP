"""CAP-18.03-08-44: real-scene Entry planning / planning-only feasibility.

The fixtures are the measured bay geometry, the archived real obstacle probe
and the latest real bay-11 Alignment final pose. No CARLA, Kernel, Session or
motion is involved. PLANNING_ONLY never claims production feasibility.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay11_alignment_target
from vln.carla.entry_maneuvers import (
    ENTRY_EXECUTABLE_DIRECTIONS,
    ENTRY_PLANNING_STATE_PLANNING_ONLY,
    ENTRY_PLANNING_STATE_PRODUCTION_FEASIBLE,
    select_entry_route,
)
from vln.carla.entry_scene import build_bay11_entry_route
from vln.carla.parking_verdict import (
    BAY03_POLYGON,
    BAY11_ID,
    BAY11_POLYGON,
    BAY11_SLOT_NODE_ID,
)
from vln.carla.scene_entry_maneuvers import (
    MANEUVER_FORWARD_CUSP_REVERSE,
    MANEUVER_REVERSE_DUBINS,
    derive_entry_maneuvers,
    lead_in_distances,
)
from vln.carla.target_profiles import PARKING_TARGET_PROFILES
from vln.carla.underground_carpark_parking import (
    BAY11_ARC_START_XY,
    BAY11_SLOT_XY,
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
)
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_recovery import (
    EntryFeasibilityState,
    evaluate_entry_start_feasibility,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"

pytestmark = pytest.mark.skipif(
    not PROBE.is_file(),
    reason="real geometry probe evidence is absent",
)

# Latest real bay-11 Alignment final pose (CAP-18.03-08-43 phase3 run-01
# artifacts/cap-18-03-08-43-phase3-calibration-01/run-01/alignment/
# alignment_state_final.json): x=-4.2837 y=-10.9454 yaw=-81.5857 deg.
BAY11_REAL_POSE = (-4.2837, -10.9454, math.radians(-81.5857))
BAY03_EXACT_POSE = (-4.0, -17.11, -math.pi / 2.0)


@pytest.fixture(scope="module")
def obstacles() -> tuple[tuple[float, float], ...]:
    payload = json.loads(PROBE.read_text(encoding="utf-8"))
    return tuple(
        (float(point[0]), float(point[1]))
        for point in payload["obstacle_points"]
    )


def test_oblique_real_staging_heading_keeps_lead_depth_family():
    # Regression: the real heading (-81.6 deg) missed the bay edge segments
    # and returned only (0.0,), silently removing lead-in/cusp candidates.
    leads = lead_in_distances(
        bay_polygon=BAY11_POLYGON,
        entry_xy=BAY11_ARC_START_XY,
        start_pose=BAY11_REAL_POSE,
    )
    assert leads[0] == 0.0
    assert len(leads) > 1
    assert max(leads) > 4.0
    # The exact nominal bay03 fixture keeps its existing measured depths.
    assert lead_in_distances(
        bay_polygon=BAY03_POLYGON,
        entry_xy=PARKING_ENTRY_XY,
        start_pose=BAY03_EXACT_POSE,
    ) == pytest.approx((0.0, 2.78, 4.03, 5.28))


def test_bounded_maneuver_search_keeps_reverse_and_compound_families():
    maneuvers = derive_entry_maneuvers(
        entry_start_pose=BAY11_REAL_POSE,
        terminal_pose=BAY11_SLOT_XY,
        terminal_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY11_POLYGON,
        entry_xy=BAY11_ARC_START_XY,
        wheelbase_m=3.0,
        max_steer_rad=math.radians(45.0),
        max_route_length_m=None,
        max_maneuvers=12,
        include_reverse=True,
    )
    assert len(maneuvers) <= 12
    strategies = {maneuver.strategy for maneuver in maneuvers}
    assert MANEUVER_REVERSE_DUBINS in strategies
    assert MANEUVER_FORWARD_CUSP_REVERSE in strategies
    assert len({item.maneuver_id for item in maneuvers}) == len(maneuvers)


def test_real_bay11_planning_only_never_claims_production_feasibility(obstacles):
    assert ENTRY_EXECUTABLE_DIRECTIONS == frozenset({"FORWARD"})
    target = bay11_alignment_target(
        task_id="cap18-03-08-44-test", obstacle_points=obstacles
    )
    feasibility = evaluate_entry_start_feasibility(
        target=target,
        pose=BAY11_REAL_POSE,
        task_id="cap18-03-08-44-test",
        require_fresh_evidence=True,
    )
    metadata = feasibility.to_metadata()
    assert feasibility.ok is False
    assert feasibility.execution_ready is False
    assert feasibility.evidence_status == "UNAVAILABLE"
    assert feasibility.feasibility_state == EntryFeasibilityState.PLANNING_ONLY
    assert feasibility.planning_only is True
    assert feasibility.production_feasible is False
    assert any(
        reason.startswith("telemetry_evidence_unavailable")
        for reason in feasibility.reasons
    )
    # Real-scene planning still produces and selects a geometry candidate.
    assert feasibility.candidate_count > 0
    assert feasibility.selected_candidate_id is not None
    selected = next(
        row
        for row in metadata["candidate_states"]
        if row["candidate_id"] == feasibility.selected_candidate_id
    )
    assert selected["planning_state"] == ENTRY_PLANNING_STATE_PLANNING_ONLY
    assert selected["directions"] == ["FORWARD"]
    assert selected["execution_supported"] is True
    assert selected["required_steer_deg"] <= 40.5 + 1e-6
    assert selected["min_obstacle_clearance_m"] >= 0.20 - 1e-9
    assert selected["terminal_footprint_inside_bay"] is True
    assert selected["route_length_m"] <= EntryBudget().max_total_distance_m
    assert selected["tracking_preview"]["ok"] is True
    # The production profile route reports its real first blocking constraint.
    production = next(
        row
        for row in metadata["candidate_states"]
        if row["candidate_id"] == "PRODUCTION_ROUTE"
    )
    assert production["state"] == "INFEASIBLE"
    assert any(
        reason.startswith("required_command_exceeds_clamp:")
        for reason in production["reasons"]
    )
    # No candidate/selection claims PRODUCTION_FEASIBLE without evidence.
    assert all(
        row.get("planning_state") != ENTRY_PLANNING_STATE_PRODUCTION_FEASIBLE
        for row in metadata["candidate_states"]
    )
    assert metadata["selected_candidate_id"] != "PRODUCTION_ROUTE"


def test_real_scene_reverse_and_compound_candidates_are_direction_audited(obstacles):
    profile = PARKING_TARGET_PROFILES[(BAY11_ID, BAY11_SLOT_NODE_ID)]
    route, _audit = build_bay11_entry_route(
        task_id="cap18-03-08-44-test",
        actual_pose=BAY11_REAL_POSE,
        obstacle_points=obstacles,
    )
    selection = select_entry_route(
        task_id="cap18-03-08-44-test",
        start_pose=BAY11_REAL_POSE,
        production_route=route,
        entry_xy=profile.entry_xy,
        target_pose=profile.slot_pose[:2],
        target_heading_rad=profile.slot_pose[2],
        bay_polygon=profile.bay_polygon,
        footprint=route.footprint,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        planning_only=True,
    )
    assert selection.planning_only is True
    assert selection.execution_ready is False
    assert selection.feasibility_state == ENTRY_PLANNING_STATE_PLANNING_ONLY
    assert selection.selected is not None
    assert selection.selected.execution_supported is True
    assert selection.selected.directions == ("FORWARD",)
    non_forward = [
        item
        for item in selection.candidates
        if set(item.directions) != {"FORWARD"}
    ]
    families = {item.family for item in non_forward}
    assert MANEUVER_REVERSE_DUBINS in families
    assert MANEUVER_FORWARD_CUSP_REVERSE in families
    for item in non_forward:
        assert item.execution_supported is False
        assert item.selected is False
        audit = item.audit.get("direction_planning_audit")
        assert isinstance(audit, dict)
        assert audit["execution_supported"] is False
        assert audit["directions"] == list(item.directions)
        assert "terminal_footprint_inside_bay" in audit
        assert "terminal_boundary_clearance_m" in audit
        assert "max_required_steer_deg" in audit
        assert "min_obstacle_clearance_m" in audit
        assert "path_length_m" in audit
        assert "stop_corridor_clearance_m" in audit
        assert "budget_ok" in audit
        assert audit["planning_state"] in (
            EntryFeasibilityState.PLANNING_ONLY,
            EntryFeasibilityState.NOT_EVALUABLE,
            EntryFeasibilityState.SAFE_STOP,
        )
    # The production gate stays forward-only and no planning-only candidate
    # can be marked execution-ready.
    assert all(
        not item.execution_supported or item.directions == ("FORWARD",)
        for item in selection.candidates
    )
    assert selection.to_metadata()["planning_only"] is True
    assert selection.to_metadata()["execution_ready"] is False
