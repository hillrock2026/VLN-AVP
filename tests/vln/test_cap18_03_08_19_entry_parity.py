"""CAP-18.03-08-19 WP3: final Entry qualification parity and evidence snapshot.

The final gate qualification and the entry04 profile selection path must use
the same production selector on the same measured pose/evidence and agree on
the selected route and all production checks.
"""

from __future__ import annotations

import math
from datetime import datetime, timezone

import pytest

from vln.carla.entry_maneuvers import qualify_production_entry_route
from datetime import timedelta

from vln.carla.entry_reachability import (
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
    closed_loop_evidence_from_analysis,
)
from vln.carla.entry_scene import (
    ENTRY_ROUTE_SELECTORS,
    select_profile_entry_route,
)
from vln.carla.target_profiles import require_target_profile
from vln.parking.entry import EntryBudget, EntryTolerances

POSE = (-4.0, -17.19, math.radians(-90.0))
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
EXPECTATION = SteeringEvidenceExpectation(
    vehicle_id="vehicle.dodge.charger",
    map_name="Carla/Maps/UndergroundCarPark",
)


def _evidence():
    captured = datetime.now(timezone.utc).isoformat()
    ratio = 0.95
    return ClosedLoopEvidence(
        source_id="cap18-03-08-19/unit",
        provenance=("unit",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.50),
        sample_count=400,
        high_command_sample_count=100,
        response_ratio_low=ratio,
        response_ratio_median=0.96,
        response_ratio_high=0.97,
        max_observed_command=0.80,
        notes="unit parity fixture",
        scope_notes="offline",
        captured_at=captured,
        source_episode_id="cap18-03-08-19-unit",
        source_telemetry_ref="unit.jsonl",
        measurement_method="yaw_rate_inferred",
        support_envelope_deg=ratio * 45.0 * 0.9,
    )


def test_final_gate_and_entry04_profile_selector_are_identical():
    profile = require_target_profile("bay03", "park_slot")
    evidence = _evidence()
    tolerances = EntryTolerances()
    budget = EntryBudget()

    final_gate = qualify_production_entry_route(
        task_id="cap18-03-08-19",
        start_pose=POSE,
        entry_route_selector=ENTRY_ROUTE_SELECTORS[("bay03", "park_slot")],
        obstacle_points=FAR_OBSTACLES,
        closed_loop_evidence=evidence,
        evidence_expectation=EXPECTATION,
        tolerances=tolerances,
        budget=budget,
        require_tracking_preview=True,
        selector_source="ENTRY_ROUTE_SELECTORS",
    )
    route, audit = select_profile_entry_route(
        profile,
        task_id="cap18-03-08-19",
        actual_pose=POSE,
        obstacle_points=FAR_OBSTACLES,
        tolerances=tolerances,
        budget=budget,
        recover_from_rejection=True,
        recovery_closed_loop_evidence=evidence,
        recovery_evidence_expectation=EXPECTATION,
    )

    selection = audit.get("candidate_selection") or {}
    selected = selection.get("selected") or {}
    assert final_gate.ok is True, final_gate.reasons
    assert selection.get("status") == "SELECTED"
    assert audit.get("ok") is True
    assert audit.get("execution_ready") is True

    assert final_gate.candidate_id == selected.get("candidate_id")
    assert final_gate.route is not None
    assert final_gate.route.route_hash == route.route_hash
    assert final_gate.execution_ready is True
    assert final_gate.overall_reachability == "FEASIBLE_CLOSED_LOOP"
    assert 0.0 <= final_gate.start_offset_m <= 0.05
    assert 0.0 <= final_gate.start_heading_error_deg <= 5.0
    assert final_gate.min_obstacle_clearance_m == audit.get(
        "min_obstacle_clearance_m"
    )
    assert final_gate.audit.get("terminal_footprint_inside_bay") is True
    assert final_gate.audit.get("corridor_violations") == 0
    assert final_gate.tracking_preview is not None
    assert final_gate.tracking_preview.get("ok") is True
    assert final_gate.tracking_preview == audit.get("tracking_preview")


def test_final_gate_never_reuses_a_nominal_route_for_a_moved_pose():
    profile = require_target_profile("bay03", "park_slot")
    evidence = _evidence()
    measured = (POSE[0] + 0.18, POSE[1] - 0.05, POSE[2] + math.radians(-0.3))

    final_gate = qualify_production_entry_route(
        task_id="cap18-03-08-19",
        start_pose=measured,
        entry_route_selector=ENTRY_ROUTE_SELECTORS[("bay03", "park_slot")],
        obstacle_points=FAR_OBSTACLES,
        closed_loop_evidence=evidence,
        evidence_expectation=EXPECTATION,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        require_tracking_preview=True,
        selector_source="ENTRY_ROUTE_SELECTORS",
    )
    route, _ = select_profile_entry_route(
        profile,
        task_id="cap18-03-08-19",
        actual_pose=measured,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        recover_from_rejection=True,
        recovery_closed_loop_evidence=evidence,
        recovery_evidence_expectation=EXPECTATION,
    )

    assert final_gate.route is not None
    assert route.points[0] == pytest.approx(measured[:2], abs=1e-6)
    assert 0.0 <= final_gate.start_offset_m <= 0.05
    assert 0.0 <= final_gate.start_heading_error_deg <= 5.0


def test_same_task_evidence_snapshot_is_stable_between_gate_and_retry():
    captured = datetime(2026, 12, 14, 2, 0, 0, tzinfo=timezone.utc)
    samples = [
        {
            "physics": {"motion_direction": "FORWARD"},
            "status": "VALID",
            "flags": [],
            "usable": {"steer_response": True},
            "transaction": {"status": "CONSISTENT"},
            "provenance": {
                "request_id": "same-task",
                "received_utc": captured.isoformat(),
            },
            "values": {
                "steer_reference": {"value": 0.70},
                "yaw_implied_steer_ratio": {"value": 0.60},
                "speed_horizontal_pre_mps": {"value": 0.20},
            },
        }
        for _ in range(220)
    ]
    report = {
        "sample_records": samples,
        "evidence": {
            "capture_provenance": {"last_captured_utc": captured.isoformat()},
            "source_files": ["run/entry_restaging/alignment/kernel_bridge_transactions.jsonl"],
        },
    }

    first = closed_loop_evidence_from_analysis(
        report,
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        source_episode_id="cap18-03-08-19",
        require_forward_phases=True,
        max_phase_age_s=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s,
        now_utc=captured + timedelta(seconds=5),
    )
    second = closed_loop_evidence_from_analysis(
        report,
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        source_episode_id="cap18-03-08-19",
        require_forward_phases=True,
        max_phase_age_s=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s,
        now_utc=captured + timedelta(seconds=60),
    )

    assert DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s == 1800.0
    assert first.captured_at == second.captured_at == captured.isoformat()
    assert first.sample_count == second.sample_count == 220
    assert first.high_command_sample_count == second.high_command_sample_count
    assert first.support_envelope_deg == second.support_envelope_deg
