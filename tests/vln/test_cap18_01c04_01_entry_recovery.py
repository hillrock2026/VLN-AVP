"""CAP-18.01C-04-01: evidence-conditioned Entry reachability recovery.

The historical fixtures are the real CAP-18.01B bay-03 Entry rejections:

* ``required_command_exceeds_clamp:0.90178>0.900``
* ``required_steer_exceeds_observed_response:40.580>39.551``

Every test drives the production ``select_entry_route`` entry point or the
production recovery-evidence derivation used by it. No simplified planner is
substituted.
"""

from __future__ import annotations

import json
import math
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.entry_maneuver_extension import sample_primitives_points
from vln.carla.entry_maneuvers import (
    ENTRY_SELECTION_INFEASIBLE,
    ENTRY_SELECTION_SELECTED,
    ENTRY_SELECTION_UNKNOWN,
    ENTRY_RECOVERY_SCHEMA,
    RECOVERY_COMMAND_CLAMP,
    RECOVERY_EXHAUSTED,
    RECOVERY_GEOMETRIC,
    RECOVERY_OBSERVED_RESPONSE,
    RECOVERY_SELECTED,
    RECOVERY_SWEPT_PATH,
    EntryCandidate,
    build_entry_route_from_points,
    derive_entry_recovery_evidence,
    select_entry_route,
)
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    EVIDENCE_MODE_OFFLINE,
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    STATUS_FEASIBLE_CLOSED_LOOP,
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
    evaluate_entry_reachability,
)
from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.north_w6_alternative_connector import (
    DUBINS_WORDS,
    dubins_candidate,
)
from vln.carla.north_w6_connector_search import Pose2D
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import cumulative_lengths
from vln.carla.underground_carpark_parking import (
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
ENTRY_RESULT = (
    REPO_ROOT
    / "artifacts/cap-18-01/kernel-acquisition/phase-c/"
    "bay03_w7-cap12_w7_yaw90_scenario-remaining-r03/"
    "bay03_w7-cap12_w7_yaw90_scenario-remaining-r03/production/entry/result.json"
)
BAY03_POLYGON = (
    (-4.0, -19.89),
    (-14.4, -19.89),
    (-14.4, -22.39),
    (-4.0, -22.39),
)

# Real capture instant and identity of PRODUCTION_CLOSED_LOOP_EVIDENCE.
CAPTURED_AT = datetime(2026, 12, 2, 5, 3, 59, 577522, tzinfo=timezone.utc)
FRESH_NOW = CAPTURED_AT + timedelta(minutes=5)
PRODUCTION_EXPECTATION = SteeringEvidenceExpectation(
    vehicle_id=PRODUCTION_CLOSED_LOOP_EVIDENCE.vehicle,
    map_name=PRODUCTION_CLOSED_LOOP_EVIDENCE.map_name,
    episode_id=PRODUCTION_CLOSED_LOOP_EVIDENCE.source_episode_id,
)
FRESH_LIVE_KWARGS = {
    "recovery_evidence_mode": EVIDENCE_MODE_LIVE,
    "recovery_evidence_now_utc": FRESH_NOW,
    "recovery_evidence_expectation": PRODUCTION_EXPECTATION,
}


def _archived_case():
    payload = json.loads(ENTRY_RESULT.read_text(encoding="utf-8"))
    pose = payload["route"]["start_pose"]
    start = (float(pose["x"]), float(pose["y"]), math.radians(pose["yaw_deg"]))
    obstacles = tuple(tuple(point) for point in payload["obstacles"])
    route, _ = build_bay03_entry_route(
        task_id="cap18-01c04-01-archive",
        actual_pose=start,
        obstacle_points=obstacles,
    )
    return payload, start, obstacles, route


def _select_archive(recover: bool, *, live: bool = False):
    _, start, obstacles, route = _archived_case()
    kwargs = (
        FRESH_LIVE_KWARGS
        if live
        else {"recovery_evidence_mode": EVIDENCE_MODE_OFFLINE}
    )
    return select_entry_route(
        task_id="cap18-01c04-01-archive",
        start_pose=start,
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        recover_from_rejection=recover,
        **kwargs,
    )


def _synthetic_positive_case(*, obstacle_points=((20.0, 20.0),)):
    """A tight production entry with a larger-radius forward alternative."""

    start = (0.0, 0.0, 0.0)
    target = (5.0, 10.0)
    heading = math.pi / 2.0
    polygon = ((3.5, 7.0), (6.5, 7.0), (6.5, 13.0), (3.5, 13.0))
    start_pose = Pose2D(*start)
    target_pose = Pose2D(target[0], target[1], heading)
    tight = min(
        (
            candidate
            for candidate in (
                dubins_candidate(start_pose, target_pose, 3.56, word)
                for word in DUBINS_WORDS
            )
            if candidate is not None
        ),
        key=lambda item: item.path_length_m,
    )
    route = build_entry_route_from_points(
        task_id="cap18-01c04-01-synthetic",
        bay_id="synthetic_bay",
        slot_node_id="synthetic_slot",
        approach_node_id="synthetic_entry",
        start_pose=start,
        points=sample_primitives_points(tight.primitives),
        target_pose=target,
        target_heading_rad=heading,
        bay_polygon=polygon,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacle_points,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        source="synthetic tight production route",
    )
    return {
        "start": start,
        "target": target,
        "heading": heading,
        "polygon": polygon,
        "obstacles": obstacle_points,
        "route": route,
    }


def _select_synthetic(case, *, obstacles=None):
    return select_entry_route(
        task_id="cap18-01c04-01-synthetic",
        start_pose=case["start"],
        production_route=case["route"],
        entry_xy=case["target"],
        target_pose=case["target"],
        target_heading_rad=case["heading"],
        bay_polygon=case["polygon"],
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(
            case["obstacles"] if obstacles is None else obstacles
        ),
        recover_from_rejection=True,
        **FRESH_LIVE_KWARGS,
    )


def _parent_candidate(reachability: dict, *, candidate_id="PARENT"):
    return EntryCandidate(
        candidate_id=candidate_id,
        family="SYNTHETIC",
        status="REJECTED",
        reasons=tuple(reachability.get("reasons") or ()),
        execution_supported=True,
        route=None,
        audit={"reachability": reachability},
    )


def _reachability(
    *,
    command_status="FEASIBLE",
    closed_status="FEASIBLE",
    geometric_status="FEASIBLE",
    required_steer=40.5801,
    required_command=0.90178,
    support=31.3018,
    reasons=(),
):
    return {
        "geometric_status": geometric_status,
        "physical_steering_status": "FEASIBLE",
        "command_mapping_status": command_status,
        "closed_loop_status": closed_status,
        "overall_reachability": "INFEASIBLE",
        "required_steer_deg": required_steer,
        "required_command": required_command,
        "support_envelope_deg": support,
        "evidence_quality": "REAL_CARLA_INFERRED_FROM_YAW",
        "evidence_refs": list(PRODUCTION_CLOSED_LOOP_EVIDENCE.provenance),
        "reasons": list(reasons),
    }


# ---------------------------------------------------------------------------
# Historical CAP-18.01B rejection
# ---------------------------------------------------------------------------


def test_archived_command_and_steer_rejection_drive_recovery_and_stay_blocked():
    # Explicit offline replay: historical evidence may reproduce the original
    # recovery research, but this run is never live-eligible.
    selection = _select_archive(recover=True, live=False)

    assert selection.status == ENTRY_SELECTION_UNKNOWN
    assert selection.selected is None
    assert selection.execution_ready is False
    assert "entry_recovery_no_execution_ready_candidate" in selection.reasons
    assert any(
        row["candidate_id"] == "ARC_ADAPTIVE_SOLVED_R4.078"
        and row["state"] == "UNKNOWN"
        for row in selection.candidate_states
    )

    recovery = selection.recovery
    assert recovery is not None
    assert recovery["schema"] == ENTRY_RECOVERY_SCHEMA
    assert recovery["status"] == RECOVERY_EXHAUSTED
    assert recovery["parent_candidate_id"] == "PRODUCTION_ROUTE"
    assert recovery["original_selection_status"] == ENTRY_SELECTION_SELECTED
    assert recovery["original_selected_candidate_id"] == "PRODUCTION_ROUTE"

    evidence = recovery["rejection_evidence"]
    assert evidence["required_command"] == pytest.approx(0.90178, abs=1e-5)
    assert evidence["required_steer_deg"] == pytest.approx(40.5801, abs=1e-4)
    assert evidence["support_envelope_deg"] == pytest.approx(31.3018, abs=1e-4)
    assert recovery["strategies"] == [
        RECOVERY_COMMAND_CLAMP,
        RECOVERY_OBSERVED_RESPONSE,
    ]
    # The observed-response limit is the tighter bound, so the search radius
    # follows it rather than the looser command-clamp radius.
    assert evidence["target_steer_deg"] == pytest.approx(31.3018, abs=1e-4)
    assert evidence["target_radius_m"] == pytest.approx(4.9338, abs=1e-3)

    assert recovery["generated_count"] == len(recovery["candidate_ids"])
    assert recovery["generated_count"] > 0
    assert recovery["substantive_geometry_count"] == recovery["generated_count"]
    assert recovery["execution_ready_count"] == 0
    production = next(
        item
        for item in selection.candidates
        if item.candidate_id == "PRODUCTION_ROUTE"
    )
    assert production.parent_candidate_id is None
    validated = [
        outcome
        for outcome in recovery["candidate_outcomes"]
        if outcome["status"] == "VALIDATED"
    ]
    rejected = [
        outcome
        for outcome in recovery["candidate_outcomes"]
        if outcome["status"] == "REJECTED"
    ]
    assert validated and rejected
    for outcome in validated:
        assert outcome["overall_reachability"] != "FEASIBLE_CLOSED_LOOP"
    # The command-clamp branch must produce its own, genuinely different
    # geometry even though the tighter observed-response branch is also active.
    command_candidates = [
        outcome
        for outcome in validated
        if outcome["candidate_id"].startswith(
            "RECOVERY_COMMAND_CLAMP_RELIEF"
        )
    ]
    assert command_candidates
    assert all(
        outcome["required_steer_deg"] <= 40.5 + 1e-3
        for outcome in command_candidates
    )
    for outcome in recovery["candidate_outcomes"]:
        assert outcome["geometry_delta"]["substantive"] is True
    assert all(outcome["reasons"] for outcome in rejected)
    assert any(
        "route_length_exceeds_budget" in reason
        for outcome in rejected
        for reason in outcome["reasons"]
    )


def test_recovery_is_deterministic_for_the_historical_evidence():
    first = _select_archive(recover=True, live=False)
    second = _select_archive(recover=True, live=False)
    assert first.status == second.status == ENTRY_SELECTION_UNKNOWN
    assert first.candidate_states == second.candidate_states
    assert first.recovery["candidate_ids"] == second.recovery["candidate_ids"]
    assert (
        first.recovery["rejection_evidence"]
        == second.recovery["rejection_evidence"]
    )


# ---------------------------------------------------------------------------
# Positive, fully validated recovery
# ---------------------------------------------------------------------------


def test_observed_response_recovery_selects_a_new_execution_ready_geometry():
    case = _synthetic_positive_case()
    selection = _select_synthetic(case)

    assert selection.status == ENTRY_SELECTION_SELECTED
    assert selection.execution_ready is True
    selected = selection.selected
    assert selected is not None
    assert selected.candidate_id.startswith("RECOVERY_")
    assert selected.family == "RECOVERY_DUBINS"
    assert selected.parent_candidate_id == "PRODUCTION_ROUTE"
    assert selected.recovery_strategy == RECOVERY_OBSERVED_RESPONSE
    assert selected.rejection_evidence["strategies"] == [
        RECOVERY_OBSERVED_RESPONSE
    ]
    assert selected.geometry_delta["substantive"] is True
    assert selected.geometry_delta["route_hash_changed"] is True
    assert selected.geometry_delta["required_steer_delta_deg"] < 0.0
    assert selected.audit["reachability"]["overall_reachability"] == (
        STATUS_FEASIBLE_CLOSED_LOOP
    )
    assert selected.audit["reachability"]["execution_ready"] is True
    assert selected.required_steer_deg <= (
        selected.audit["reachability"]["support_envelope_deg"] + 1e-6
    )
    assert selected.route is not None
    assert selected.route.length_m <= EntryBudget().max_total_distance_m
    assert selected.audit["ok"] is True
    assert selected.min_clearance_m is not None

    recovery = selection.recovery
    assert recovery["status"] == RECOVERY_SELECTED
    assert recovery["selected_candidate_id"] == selected.candidate_id
    assert recovery["validated_count"] >= 1
    assert recovery["execution_ready_count"] >= 1
    assert recovery["strategies"] == [RECOVERY_OBSERVED_RESPONSE]
    assert (
        recovery["vehicle_response_evidence"]["source_id"]
        == PRODUCTION_CLOSED_LOOP_EVIDENCE.source_id
    )


def test_swept_path_rejection_blocks_every_recovery_candidate():
    case = _synthetic_positive_case()
    selected = _select_synthetic(case).selected
    assert selected is not None
    midpoint = selected.route.points[len(selected.route.points) // 2]

    selection = _select_synthetic(case, obstacles=(midpoint,))

    assert selection.status == ENTRY_SELECTION_INFEASIBLE
    assert selection.selected is None
    assert selection.execution_ready is False
    recovery = selection.recovery
    assert recovery["status"] == RECOVERY_EXHAUSTED
    assert RECOVERY_OBSERVED_RESPONSE in recovery["strategies"]
    assert recovery["execution_ready_count"] == 0
    assert any(
        "obstacle_clearance" in reason
        for outcome in recovery["candidate_outcomes"]
        for reason in outcome["reasons"]
    )


# ---------------------------------------------------------------------------
# Independent constraint handling
# ---------------------------------------------------------------------------


def test_command_clamp_and_observed_response_are_independent():
    command_only = derive_entry_recovery_evidence(
        _parent_candidate(
            _reachability(
                command_status="INFEASIBLE",
                closed_status="FEASIBLE",
                reasons=("required_command_exceeds_clamp:0.90178>0.900",),
            )
        )
    )
    assert command_only.valid is True
    assert command_only.strategies == (RECOVERY_COMMAND_CLAMP,)
    assert command_only.target_steer_deg == pytest.approx(40.5, abs=1e-9)
    assert command_only.target_radius_m == pytest.approx(3.5127, abs=1e-3)

    observed_only = derive_entry_recovery_evidence(
        _parent_candidate(
            _reachability(
                command_status="FEASIBLE",
                closed_status="INFEASIBLE",
                reasons=(
                    "required_steer_exceeds_observed_response:40.580>39.551",
                ),
            )
        ),
        evidence_now_utc=FRESH_NOW,
        evidence_expectation=PRODUCTION_EXPECTATION,
    )
    assert observed_only.valid is True
    assert observed_only.strategies == (RECOVERY_OBSERVED_RESPONSE,)
    assert observed_only.target_steer_deg == pytest.approx(31.3018, abs=1e-4)
    assert observed_only.target_radius_m == pytest.approx(4.9338, abs=1e-3)

    both = derive_entry_recovery_evidence(
        _parent_candidate(
            _reachability(
                command_status="INFEASIBLE",
                closed_status="INFEASIBLE",
                reasons=(
                    "required_command_exceeds_clamp:0.90178>0.900",
                    "required_steer_exceeds_observed_response:40.580>39.551",
                ),
            )
        ),
        evidence_now_utc=FRESH_NOW,
        evidence_expectation=PRODUCTION_EXPECTATION,
    )
    assert both.strategies == (
        RECOVERY_COMMAND_CLAMP,
        RECOVERY_OBSERVED_RESPONSE,
    )
    assert both.target_radius_m == pytest.approx(4.9338, abs=1e-3)


def test_geometric_and_swept_rejections_map_to_distinct_strategies():
    geometric = derive_entry_recovery_evidence(
        _parent_candidate(
            _reachability(
                geometric_status="INFEASIBLE",
                command_status="FEASIBLE",
                closed_status="FEASIBLE",
                reasons=("trajectory_sampling_inconsistent",),
            )
        )
    )
    assert RECOVERY_GEOMETRIC in geometric.strategies
    assert geometric.valid is True

    swept = derive_entry_recovery_evidence(
        _parent_candidate(
            _reachability(
                command_status="FEASIBLE",
                closed_status="FEASIBLE",
                reasons=("obstacle_clearance_at_s=1.00",),
            )
        )
    )
    assert RECOVERY_SWEPT_PATH in swept.strategies


def test_invalid_or_mismatched_vehicle_evidence_fails_closed():
    parent = _parent_candidate(
        _reachability(
            command_status="FEASIBLE",
            closed_status="INFEASIBLE",
            reasons=(
                "required_steer_exceeds_observed_response:40.580>39.551",
            ),
        )
    )
    synthetic = ClosedLoopEvidence(
        source_id="synthetic",
        provenance=("tests/vln/test_cap18_01c04_01_entry_recovery.py",),
        quality="SYNTHETIC",
        vehicle=PRODUCTION_CLOSED_LOOP_EVIDENCE.vehicle,
        map_name=PRODUCTION_CLOSED_LOOP_EVIDENCE.map_name,
        speed_range_mps=(0.1, 0.5),
        sample_count=10,
        high_command_sample_count=10,
        response_ratio_low=0.90,
        response_ratio_median=0.95,
        response_ratio_high=0.99,
        max_observed_command=0.8,
        notes="fixture",
        scope_notes="fixture only",
    )
    invalid = derive_entry_recovery_evidence(
        parent, closed_loop_evidence=synthetic
    )
    assert invalid.valid is False
    assert invalid.invalid_reason == (
        "recovery_vehicle_response_evidence_invalid"
    )

    mismatched = ClosedLoopEvidence(
        source_id="real-but-other-vehicle",
        provenance=("docs/evidence/somewhere",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.other",
        map_name=PRODUCTION_CLOSED_LOOP_EVIDENCE.map_name,
        speed_range_mps=(0.1, 0.5),
        sample_count=10,
        high_command_sample_count=10,
        response_ratio_low=0.80,
        response_ratio_median=0.85,
        response_ratio_high=0.90,
        max_observed_command=0.8,
        notes="fixture",
        scope_notes="fixture only",
    )
    mismatch = derive_entry_recovery_evidence(
        parent,
        closed_loop_evidence=mismatched,
        evidence_now_utc=FRESH_NOW,
        evidence_expectation=PRODUCTION_EXPECTATION,
    )
    assert mismatch.valid is False
    assert mismatch.invalid_reason == (
        "recovery_vehicle_response_evidence_mismatch"
    )

    missing = _parent_candidate(
        {
            **_reachability(
                command_status="FEASIBLE",
                closed_status="INFEASIBLE",
                reasons=(
                    "required_steer_exceeds_observed_response:"
                    "40.580>39.551",
                ),
            ),
            "evidence_quality": "MISSING",
            "evidence_refs": [],
        }
    )
    missing_evidence = derive_entry_recovery_evidence(missing)
    assert missing_evidence.valid is False
    assert missing_evidence.invalid_reason == (
        "recovery_vehicle_response_evidence_invalid"
    )


# ---------------------------------------------------------------------------
# Pure geometry validators and execution boundary
# ---------------------------------------------------------------------------


def test_minimum_radius_violation_is_rejected_by_the_production_audit():
    points = tuple(
        (
            2.5 * math.cos(index * math.pi / 180.0),
            2.5 * math.sin(index * math.pi / 180.0),
        )
        for index in range(0, 361, 5)
    )
    route = SimpleNamespace(
        points=points,
        cumulative=cumulative_lengths(points),
        length_m=cumulative_lengths(points)[-1],
    )
    reachability = evaluate_entry_reachability(route)
    assert reachability.physical_steering_status == "INFEASIBLE"
    assert reachability.overall_reachability == "INFEASIBLE"
    assert reachability.execution_ready is False


def test_recovery_never_changes_production_safety_thresholds():
    from vln.carla.route_control import MAX_STEER_EFF, STEER_COMMAND_LIMIT

    assert STEER_COMMAND_LIMIT == 0.9
    assert math.degrees(MAX_STEER_EFF) == 45.0
    assert EntryBudget().max_total_distance_m == 15.0
    assert EntryBudget().max_segment_distance_m == 4.2
    assert EntryTolerances().route_deviation_m == 0.50


def test_live_entry_stage_enables_recovery():
    text = (
        REPO_ROOT / "scripts" / "carla_cap07b04_entry.py"
    ).read_text(encoding="utf-8")
    assert "recover_from_rejection=True" in text