"""CAP-18.01C-04-02A: closed-loop steering evidence freshness and provenance.

The only real steering-response record in the repository is the CAP-16-01-04
run-01 Entry segment. Its capture instant is the Kernel transaction that
produced the per-tick records, not a filesystem timestamp:

    2026-12-02T05:03:59.577522+00:00

These tests exercise the production entry points
(``evaluate_steering_evidence_validity``, ``derive_entry_recovery_evidence`` and
``select_entry_route``). No CARLA connection, motion, Session or Permit is
created.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from vln.carla.entry_maneuver_extension import sample_primitives_points
from vln.carla.entry_maneuvers import (
    ENTRY_SELECTION_INFEASIBLE,
    ENTRY_SELECTION_SELECTED,
    ENTRY_SELECTION_UNKNOWN,
    RECOVERY_COMMAND_CLAMP,
    RECOVERY_EXHAUSTED,
    RECOVERY_OBSERVED_RESPONSE,
    EntryCandidate,
    build_entry_route_from_points,
    derive_entry_recovery_evidence,
    select_entry_route,
)
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    EVIDENCE_MODE_OFFLINE,
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.north_w6_alternative_connector import DUBINS_WORDS, dubins_candidate
from vln.carla.north_w6_connector_search import Pose2D
from vln.carla.parking_verdict import PARKING_FOOTPRINT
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
TRANSACTIONS = (
    REPO_ROOT
    / "docs/evidence/cap-16-01-04/carla/run-01-entry-only/"
    "kernel_bridge_transactions.jsonl"
)
BAY03_POLYGON = (
    (-4.0, -19.89),
    (-14.4, -19.89),
    (-14.4, -22.39),
    (-4.0, -22.39),
)

CAPTURED_AT = datetime(2026, 12, 2, 5, 3, 59, 577522, tzinfo=timezone.utc)
FRESH_NOW = CAPTURED_AT + timedelta(minutes=5)
EXPIRED_NOW = datetime(2026, 12, 7, 12, 0, 0, tzinfo=timezone.utc)
EXPECTATION = SteeringEvidenceExpectation(
    vehicle_id=PRODUCTION_CLOSED_LOOP_EVIDENCE.vehicle,
    map_name=PRODUCTION_CLOSED_LOOP_EVIDENCE.map_name,
    episode_id=PRODUCTION_CLOSED_LOOP_EVIDENCE.source_episode_id,
)


def _validity(
    *,
    evidence=None,
    mode: str = EVIDENCE_MODE_LIVE,
    now_utc: datetime = FRESH_NOW,
    expectation: SteeringEvidenceExpectation | None = EXPECTATION,
):
    return evaluate_steering_evidence_validity(
        PRODUCTION_CLOSED_LOOP_EVIDENCE if evidence is None else evidence,
        mode=mode,
        now_utc=now_utc,
        expectation=expectation,
    )


def _archived_case():
    payload = json.loads(ENTRY_RESULT.read_text(encoding="utf-8"))
    pose = payload["route"]["start_pose"]
    start = (float(pose["x"]), float(pose["y"]), math.radians(pose["yaw_deg"]))
    obstacles = tuple(tuple(point) for point in payload["obstacles"])
    route, _ = build_bay03_entry_route(
        task_id="cap18-01c04-02a-archive",
        actual_pose=start,
        obstacle_points=obstacles,
    )
    return start, obstacles, route


def _select_archive(*, now_utc: datetime, expectation=EXPECTATION):
    start, obstacles, route = _archived_case()
    return select_entry_route(
        task_id="cap18-01c04-02a-archive",
        start_pose=start,
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        recover_from_rejection=True,
        recovery_evidence_mode=EVIDENCE_MODE_LIVE,
        recovery_evidence_now_utc=now_utc,
        recovery_evidence_expectation=expectation,
    )


def _synthetic_positive_case():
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
        task_id="cap18-01c04-02a-synthetic",
        bay_id="synthetic_bay",
        slot_node_id="synthetic_slot",
        approach_node_id="synthetic_entry",
        start_pose=start,
        points=sample_primitives_points(tight.primitives),
        target_pose=target,
        target_heading_rad=heading,
        bay_polygon=polygon,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((20.0, 20.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        source="synthetic tight production route",
    )
    return {
        "start": start,
        "target": target,
        "heading": heading,
        "polygon": polygon,
        "route": route,
    }


def _select_synthetic(case):
    return select_entry_route(
        task_id="cap18-01c04-02a-synthetic",
        start_pose=case["start"],
        production_route=case["route"],
        entry_xy=case["target"],
        target_pose=case["target"],
        target_heading_rad=case["heading"],
        bay_polygon=case["polygon"],
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((20.0, 20.0),),
        recover_from_rejection=True,
        recovery_evidence_mode=EVIDENCE_MODE_LIVE,
        recovery_evidence_now_utc=FRESH_NOW,
        recovery_evidence_expectation=EXPECTATION,
    )


def _parent_candidate(reachability: dict) -> EntryCandidate:
    return EntryCandidate(
        candidate_id="PARENT",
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
    reasons=(),
):
    return {
        "geometric_status": "FEASIBLE",
        "physical_steering_status": "FEASIBLE",
        "command_mapping_status": command_status,
        "closed_loop_status": closed_status,
        "overall_reachability": "INFEASIBLE",
        "required_steer_deg": 40.5801,
        "required_command": 0.90178,
        "support_envelope_deg": 31.3018,
        "evidence_quality": "REAL_CARLA_INFERRED_FROM_YAW",
        "evidence_refs": list(PRODUCTION_CLOSED_LOOP_EVIDENCE.provenance),
        "reasons": list(reasons),
    }


# ---------------------------------------------------------------------------
# Record identity, provenance and freshness
# ---------------------------------------------------------------------------


def test_fresh_real_evidence_is_live_eligible_with_real_provenance():
    validity = _validity(now_utc=FRESH_NOW)

    assert validity.valid is True
    assert validity.live_eligible is True
    assert validity.structural_ok is True
    assert validity.freshness_ok is True
    assert validity.reasons == ()
    assert validity.age_s == pytest.approx(300.0, abs=0.001)

    evidence = PRODUCTION_CLOSED_LOOP_EVIDENCE
    assert evidence.captured_at == "2026-12-02T05:03:59.577522+00:00"
    assert evidence.vehicle_id == "vehicle.dodge.charger"
    assert evidence.map_name == "Carla/Maps/UndergroundCarPark"
    assert evidence.source_episode_id == "cap-16-01-04"
    assert evidence.source_telemetry_ref.endswith(
        "kernel_bridge_transactions.jsonl"
    )
    assert evidence.measurement_method
    assert evidence.support_envelope_deg == pytest.approx(
        evidence.response_ratio_low * 45.0 * 0.9, abs=1e-6
    )
    assert evidence.validity_policy == validity.policy_id


def test_capture_instant_matches_the_archived_kernel_transaction():
    if not TRANSACTIONS.is_file():
        pytest.skip("real CAP-16-01-04 telemetry is absent")
    first = json.loads(TRANSACTIONS.read_text(encoding="utf-8").splitlines()[0])
    assert first["received_utc"] == PRODUCTION_CLOSED_LOOP_EVIDENCE.captured_at


def test_expired_evidence_is_rejected_live_but_remains_offline_replayable():
    live = _validity(now_utc=EXPIRED_NOW)
    assert live.valid is False
    assert live.live_eligible is False
    assert "evidence_expired" in live.reasons

    offline = _validity(mode=EVIDENCE_MODE_OFFLINE, now_utc=EXPIRED_NOW)
    assert offline.valid is True
    assert offline.live_eligible is False
    assert offline.age_s is None  # offline replay does not evaluate wall clock


def test_missing_or_malformed_capture_time_is_rejected_live():
    missing = replace(PRODUCTION_CLOSED_LOOP_EVIDENCE, captured_at=None)
    missing_validity = _validity(evidence=missing)
    assert missing_validity.valid is False
    assert "evidence_captured_at_missing" in missing_validity.reasons

    date_only = replace(
        PRODUCTION_CLOSED_LOOP_EVIDENCE, captured_at="2026-12-02"
    )
    date_validity = _validity(evidence=date_only)
    assert date_validity.valid is False
    assert "evidence_captured_at_invalid" in date_validity.reasons

    malformed = replace(
        PRODUCTION_CLOSED_LOOP_EVIDENCE, captured_at="not-a-timestamp"
    )
    malformed_validity = _validity(evidence=malformed)
    assert malformed_validity.valid is False
    assert "evidence_captured_at_invalid" in malformed_validity.reasons

    offline = _validity(evidence=missing, mode=EVIDENCE_MODE_OFFLINE)
    assert offline.valid is True
    assert offline.live_eligible is False


def test_future_capture_time_is_rejected_live():
    validity = _validity(now_utc=CAPTURED_AT - timedelta(minutes=10))
    assert validity.valid is False
    assert "evidence_captured_at_future" in validity.reasons


# ---------------------------------------------------------------------------
# Identity, provenance and data quality
# ---------------------------------------------------------------------------


def test_wrong_vehicle_map_or_source_episode_is_rejected():
    wrong_vehicle = _validity(
        expectation=SteeringEvidenceExpectation(
            vehicle_id="vehicle.other",
            map_name=EXPECTATION.map_name,
            episode_id=EXPECTATION.episode_id,
        )
    )
    assert wrong_vehicle.valid is False
    assert "evidence_vehicle_mismatch" in wrong_vehicle.reasons

    wrong_map = _validity(
        expectation=SteeringEvidenceExpectation(
            vehicle_id=EXPECTATION.vehicle_id,
            map_name="Carla/Maps/Other",
            episode_id=EXPECTATION.episode_id,
        )
    )
    assert wrong_map.valid is False
    assert "evidence_map_mismatch" in wrong_map.reasons

    wrong_episode = _validity(
        expectation=SteeringEvidenceExpectation(
            vehicle_id=EXPECTATION.vehicle_id,
            map_name=EXPECTATION.map_name,
            episode_id="cap-99-99-99",
        )
    )
    assert wrong_episode.valid is False
    assert "evidence_source_episode_mismatch" in wrong_episode.reasons


def test_missing_provenance_episode_telemetry_method_or_support_is_rejected():
    cases = {
        "evidence_provenance_missing": {"provenance": ()},
        "evidence_source_episode_missing": {"source_episode_id": None},
        "evidence_telemetry_ref_missing": {"source_telemetry_ref": None},
        "evidence_measurement_method_missing": {"measurement_method": None},
        "evidence_support_envelope_missing": {"support_envelope_deg": None},
        "evidence_sample_count_insufficient": {"sample_count": 10},
    }
    for reason, override in cases.items():
        evidence = replace(PRODUCTION_CLOSED_LOOP_EVIDENCE, **override)
        validity = _validity(evidence=evidence)
        assert validity.valid is False, reason
        assert reason in validity.reasons, validity.reasons


def test_synthetic_evidence_is_rejected_in_both_modes():
    synthetic = replace(
        PRODUCTION_CLOSED_LOOP_EVIDENCE,
        source_id="synthetic",
        quality="SYNTHETIC",
    )
    assert _validity(evidence=synthetic).valid is False
    offline = _validity(evidence=synthetic, mode=EVIDENCE_MODE_OFFLINE)
    assert offline.valid is False
    assert offline.live_eligible is False
    assert "evidence_not_real" in offline.reasons


def test_live_mode_without_the_live_identity_fails_closed():
    validity = _validity(expectation=None)
    assert validity.structural_ok is True
    assert validity.valid is False
    assert validity.live_eligible is False
    assert "evidence_live_identity_unavailable" in validity.reasons


# ---------------------------------------------------------------------------
# Production recovery entry points
# ---------------------------------------------------------------------------


def test_command_clamp_recovery_is_independent_of_expired_observed_evidence():
    command_only = derive_entry_recovery_evidence(
        _parent_candidate(
            _reachability(
                command_status="INFEASIBLE",
                closed_status="FEASIBLE",
                reasons=("required_command_exceeds_clamp:0.90178>0.900",),
            )
        ),
        evidence_now_utc=EXPIRED_NOW,
        evidence_expectation=EXPECTATION,
    )
    assert command_only.valid is True
    assert command_only.strategies == (RECOVERY_COMMAND_CLAMP,)
    assert command_only.target_steer_deg == pytest.approx(40.5, abs=1e-9)
    assert "evidence_expired" in command_only.evidence_validity["reasons"]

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
        evidence_now_utc=EXPIRED_NOW,
        evidence_expectation=EXPECTATION,
    )
    assert both.valid is True
    assert both.strategies == (RECOVERY_COMMAND_CLAMP,)
    assert both.suppressed_strategies == (RECOVERY_OBSERVED_RESPONSE,)
    assert both.observed_target_steer_deg is None
    assert both.target_steer_deg == pytest.approx(40.5, abs=1e-9)


def test_observed_response_recovery_requires_fresh_evidence():
    parent = _parent_candidate(
        _reachability(
            command_status="FEASIBLE",
            closed_status="INFEASIBLE",
            reasons=(
                "required_steer_exceeds_observed_response:40.580>39.551",
            ),
        )
    )
    stale = derive_entry_recovery_evidence(
        parent,
        evidence_now_utc=EXPIRED_NOW,
        evidence_expectation=EXPECTATION,
    )
    assert stale.valid is False
    assert stale.invalid_reason == (
        "recovery_vehicle_response_evidence_expired"
    )

    fresh = derive_entry_recovery_evidence(
        parent,
        evidence_now_utc=FRESH_NOW,
        evidence_expectation=EXPECTATION,
    )
    assert fresh.valid is True
    assert fresh.strategies == (RECOVERY_OBSERVED_RESPONSE,)
    assert fresh.target_steer_deg == pytest.approx(31.3018, abs=1e-4)
    assert fresh.evidence_validity["live_eligible"] is True


def test_stale_evidence_blocks_live_entry_recovery_through_the_production_entry():
    selection = _select_archive(now_utc=EXPIRED_NOW)

    assert selection.status == ENTRY_SELECTION_UNKNOWN
    assert selection.selected is None
    assert selection.execution_ready is False
    assert all(
        row["state"] != "INFEASIBLE"
        for row in selection.candidate_states
        if row["status"] == "VALIDATED"
    )
    recovery = selection.recovery
    assert recovery is not None
    assert recovery["status"] == RECOVERY_EXHAUSTED
    assert recovery["execution_ready_count"] == 0
    assert RECOVERY_OBSERVED_RESPONSE not in recovery["strategies"]

    evidence = recovery["vehicle_response_evidence"]
    assert evidence["live_eligible"] is False
    assert "evidence_expired" in evidence["evidence_validity"]["reasons"]
    assert evidence["captured_at"] == PRODUCTION_CLOSED_LOOP_EVIDENCE.captured_at

    # Every generated candidate still went through the production validators,
    # but none may claim closed-loop execution readiness from stale evidence.
    for outcome in recovery["candidate_outcomes"]:
        assert outcome["overall_reachability"] != "FEASIBLE_CLOSED_LOOP"
    for candidate in selection.candidates:
        reachability = candidate.audit.get("reachability") or {}
        assert reachability.get("execution_ready") is not True
        if candidate.route is not None:
            assert isinstance(reachability, dict)
            assert reachability.get("evidence_validity") is not None
            # The production geometry audit is preserved; freshness gating
            # only downgrades the closed-loop layer.
            assert "turn" in candidate.audit
            assert "min_obstacle_clearance_m" in candidate.audit


def test_fresh_real_evidence_selects_an_execution_ready_recovery_through_the_entry():
    case = _synthetic_positive_case()
    selection = _select_synthetic(case)

    assert selection.status == ENTRY_SELECTION_SELECTED
    assert selection.execution_ready is True
    selected = selection.selected
    assert selected is not None
    assert selected.recovery_strategy == RECOVERY_OBSERVED_RESPONSE
    assert selected.audit["reachability"]["execution_ready"] is True
    assert selected.audit["reachability"]["evidence_validity"]["live_eligible"] is True
    assert selected.audit["ok"] is True
    assert selected.route.length_m <= EntryBudget().max_total_distance_m

    recovery = selection.recovery
    assert recovery["vehicle_response_evidence"]["live_eligible"] is True
    assert recovery["execution_ready_count"] >= 1


def test_freshness_does_not_change_production_safety_thresholds():
    from vln.carla.route_control import MAX_STEER_EFF, STEER_COMMAND_LIMIT

    assert STEER_COMMAND_LIMIT == 0.9
    assert math.isclose(math.degrees(MAX_STEER_EFF), 45.0, abs_tol=1e-9)
    assert EntryBudget().max_total_distance_m == 15.0
    assert EntryBudget().max_segment_distance_m == 4.2
    assert EntryTolerances().route_deviation_m == 0.50
    assert EntryTolerances().obstacle_clearance_m == 0.20


def test_offline_replay_never_grants_live_eligibility():
    start, obstacles, route = _archived_case()
    selection = select_entry_route(
        task_id="cap18-01c04-02a-offline",
        start_pose=start,
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        recover_from_rejection=True,
        recovery_evidence_mode=EVIDENCE_MODE_OFFLINE,
    )
    evidence = selection.recovery["vehicle_response_evidence"]
    assert selection.recovery["evidence_mode"] == EVIDENCE_MODE_OFFLINE
    assert selection.recovery["live_eligible"] is False
    assert evidence["live_eligible"] is False
    assert evidence["evidence_validity"]["mode"] == EVIDENCE_MODE_OFFLINE
    assert selection.execution_ready is False