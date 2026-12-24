"""CAP-18.03-08-40C: execution-coupled robust staging and Entry feasibility.

Pure offline tests: no CARLA server, Agent-Kernel Session/Permit/HMAC or
vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em  # noqa: F401 - import-order anchor
from vln.carla import joint_staging_feasibility as joint
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
    evaluate_entry_reachability,
    evaluate_post_execution_support,
    evaluate_steering_evidence_validity,
    closed_loop_evidence_from_analysis,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla import steering_response_analysis as sra
from vln.parking.alignment import AlignmentTolerances
from vln.parking.entry import EntryTolerances
from vln.parking.restage_lifecycle import (
    POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE,
    POST_RESTAGE_FEASIBILITY_DEFERRED,
    POST_RESTAGE_FEASIBILITY_FEASIBLE,
    classify_post_restage_entry_feasibility,
    finalize_restage_recovery,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
RUN01 = REPO_ROOT / "artifacts/cap-18-03-08-40b-live-01/run-01"
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))
CAPTURED = datetime(2026, 12, 16, 9, 44, 54, tzinfo=timezone.utc)
REPLAY_NOW = datetime(2026, 12, 16, 9, 47, 53, tzinfo=timezone.utc)


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP08 = _load_module(
    "cap40c_cap08_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)


def _replay_evidence(tmp_path):
    if not (
        (RUN01 / "alignment/entry_recovery.json").is_file()
        and (RUN01 / "approach/kernel_bridge_transactions.jsonl").is_file()
        and (RUN01 / "alignment/kernel_bridge_transactions.jsonl").is_file()
    ):
        pytest.skip("CAP-40B-LIVE-01 replay artifacts unavailable")
    transactions = []
    for name in (
        "approach/kernel_bridge_transactions.jsonl",
        "alignment/kernel_bridge_transactions.jsonl",
    ):
        for line in (RUN01 / name).read_text(encoding="utf-8").splitlines():
            payload = json.loads(line)
            if name.startswith("approach") or str(
                payload.get("request_id") or ""
            ).startswith("cap07b-03-r01"):
                transactions.append(payload)
    source = tmp_path / "cap40b_initial_transactions.jsonl"
    source.write_text(
        "\n".join(json.dumps(item) for item in transactions),
        encoding="utf-8",
    )
    report = sra.analyze_paths([str(source)])
    evidence = closed_loop_evidence_from_analysis(
        report,
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        source_episode_id="cap40b-live-01-replay",
        source_telemetry_ref=str(source),
        require_forward_phases=True,
        max_phase_age_s=1800.0,
        now_utc=REPLAY_NOW,
    )
    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
    )
    validity = evaluate_steering_evidence_validity(
        evidence, mode="live", expectation=expectation, now_utc=REPLAY_NOW
    )
    payload = json.loads(
        (RUN01 / "alignment/entry_recovery.json").read_text(encoding="utf-8")
    )
    selected = payload["selected_staging"]
    phases = payload["phases"]
    forward_length = sum(
        float(phase["length_m"])
        for phase in phases
        if phase.get("direction") == "FORWARD"
    )
    reverse_length = sum(
        float(phase["length_m"])
        for phase in phases
        if phase.get("direction") == "REVERSE"
    )
    duration = forward_length / 0.12 + reverse_length / 0.15
    radius = float(payload["selected_maneuver"]["radius_m"])
    max_steer = math.degrees(math.atan(3.0 / radius))
    profile = {
        "profile_source": "cap40b_replay_phases",
        "path_length_m": round(forward_length + reverse_length, 6),
        "forward_length_m": round(forward_length, 6),
        "reverse_length_m": round(reverse_length, 6),
        "predicted_duration_s": round(duration, 4),
        "high_command_threshold": 0.6,
        "high_command_length_m": round(forward_length, 6),
        "high_command_time_s": round(forward_length / 0.12, 4),
        "max_required_steer_deg": round(max_steer, 4),
        "max_required_command": round(max_steer / 45.0, 6),
        "gear_sequence": ["REVERSE", "FORWARD"],
        "topology": "FORWARD_S_CURVE",
    }
    restaging = joint.RestagingQualification(
        ok=True,
        status="FEASIBLE",
        maneuver_id=payload["selected_maneuver"]["maneuver_id"],
        topology="FORWARD_S_CURVE",
        gear_sequence=("REVERSE", "FORWARD"),
        path_length_m=profile["path_length_m"],
        endpoint_position_error_m=0.0,
        endpoint_heading_error_deg=0.112,
        min_obstacle_clearance_m=0.30,
        remaining_budget_m=3.4,
        maneuver_profile=profile,
    )
    nominal = joint.nominal_from_staging_candidate(selected)
    return evidence, expectation, validity, nominal, restaging, payload


def _fake_selector(*, required_steer_deg=26.6, support_deg=31.9916):
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        pose = tuple(float(value) for value in kwargs["actual_pose"])
        x, y, yaw = pose
        forward = (math.cos(yaw), math.sin(yaw))
        points = (
            (x, y),
            (x + forward[0] * 1.5, y + forward[1] * 1.5),
            (x + forward[0] * 3.0, y + forward[1] * 3.0),
        )
        route = SimpleNamespace(
            points=points,
            target_pose=points[-1],
            target_heading_rad=yaw,
            length_m=3.0,
            bay_id="bay03",
            slot_node_id="park_slot",
            approach_node_id="park_entry",
            route_hash=f"route-{x:.5f}-{y:.5f}-{yaw:.7f}",
            footprint=PARKING_FOOTPRINT,
            obstacle_points=(),
            segments=(),
        )
        audit = {
            "ok": True,
            "candidate_selection": {
                "status": "SELECTED",
                "selected": {"candidate_id": "FAKE", "family": "FAKE"},
                "reasons": [],
                "reachability_counts": {"FEASIBLE_CLOSED_LOOP": 1},
            },
            "execution_ready": True,
            "reachability": {
                "overall_reachability": "FEASIBLE_CLOSED_LOOP",
                "execution_ready": True,
                "required_command": round(required_steer_deg / 45.0, 5),
                "support_envelope_deg": support_deg,
                "support_upper_envelope_deg": 37.2,
                "reasons": [],
            },
            "turn": {
                "max_required_steer_deg": required_steer_deg,
                "min_radius_m": 6.0,
                "max_steer_deg": 45.0,
            },
            "min_obstacle_clearance_m": 0.30,
            "terminal_footprint_inside_bay": True,
            "corridor_violations": 0,
            "planned_max_wall_penetration_m": 0.10,
            "local_curvature_required_steer_deg": required_steer_deg,
            "tracking_preview": {
                "ok": True,
                "max_cross_track_m": 0.05,
                "min_obstacle_clearance_m": 0.30,
                "reached_route_end": True,
                "route_deviation_m": 0.5,
            },
        }
        return route, audit

    selector.calls = calls
    return selector


def _nominal_with_steer(nominal, required_steer_deg):
    return joint.replace(
        nominal,
        required_steer_deg=required_steer_deg,
        steer_margin_deg=45.0 - required_steer_deg,
        margins={
            **dict(nominal.margins or {}),
            "steer_margin_deg": 45.0 - required_steer_deg,
            "support_margin_deg": 31.9916 - required_steer_deg,
        },
    )


def test_cap40b_replay_rejects_r5028_before_selector_and_authorization(
    tmp_path,
):
    evidence, expectation, validity, nominal, restaging, payload = _replay_evidence(
        tmp_path
    )
    assert nominal.candidate_id == "ARC_ADAPTIVE_SOLVED_R5.028"
    assert nominal.required_steer_deg == pytest.approx(30.82)
    selector = _fake_selector(required_steer_deg=30.82)
    result = joint.evaluate_joint_candidate(
        task_id="cap40c-replay",
        nominal=nominal,
        current_pose=(-4.0344, -17.049, math.radians(-88.8152)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=evidence,
        evidence_expectation=expectation,
        evidence_validity=validity,
        restaging_qualification=restaging,
        endpoint_scenarios=(),
    )
    assert result.status == joint.JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT
    assert result.robust is False
    assert result.selector_calls == 0
    assert selector.calls == []
    assert result.reasons[0].startswith("execution_support_insufficient")
    bound = result.metrics["execution_support_bound"]
    assert bound["available"] is True
    assert bound["baseline_support_deg"] == pytest.approx(31.9916, abs=1e-3)
    assert bound["support_lower_deg"] < 30.82
    assert bound["support_margin_deg"] < 0.0
    assert bound["lower_tail_dispersion_deg"] > 0.0
    assert bound["quantile_uncertainty_deg"] > 0.0
    assert bound["evidence_timestamp"] == evidence.captured_at
    assert bound["evidence_provenance"]
    # Post-execution evidence from the same episode was even lower; the
    # predicted lower bound is already below the selected candidate demand.
    post_meta = (payload.get("steering_evidence_after_reposition") or {})
    assert float(post_meta.get("support_envelope_deg") or 0.0) > 0.0


def test_candidate_with_genuinely_sufficient_support_remains_robust(tmp_path):
    evidence, expectation, validity, nominal, restaging, _payload = (
        _replay_evidence(tmp_path)
    )
    selector = _fake_selector(required_steer_deg=26.6)
    result = joint.evaluate_joint_candidate(
        task_id="cap40c-replay-sufficient",
        nominal=_nominal_with_steer(nominal, 26.6),
        current_pose=(-4.0344, -17.049, math.radians(-88.8152)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=evidence,
        evidence_expectation=expectation,
        evidence_validity=validity,
        restaging_qualification=restaging,
        endpoint_scenarios=joint.production_endpoint_scenarios(),
    )
    assert result.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert result.robust is True
    assert result.selector_calls == len(result.endpoints)
    assert len(result.endpoints) == len(joint.production_endpoint_scenarios())
    assert result.metrics["support_lower_deg"] > 26.6
    assert result.metrics["support_margin_deg"] > 0.0
    # A candidate near the real lower bound with genuinely positive margin is
    # still selectable; the gate does not reject every candidate.
    near = joint.evaluate_joint_candidate(
        task_id="cap40c-replay-near",
        nominal=_nominal_with_steer(nominal, 29.0),
        current_pose=(-4.0344, -17.049, math.radians(-88.8152)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=_fake_selector(required_steer_deg=29.0),
        closed_loop_evidence=evidence,
        evidence_expectation=expectation,
        evidence_validity=validity,
        restaging_qualification=restaging,
        endpoint_scenarios=joint.production_endpoint_scenarios(),
    )
    assert near.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert near.metrics["support_margin_deg"] > 0.0


def test_endpoint_uncertainty_covers_upstream_alignment_envelope():
    tolerance = AlignmentTolerances()
    scenarios = joint.production_endpoint_scenarios()
    errors = [scenario.error for scenario in scenarios]
    assert max(item.lateral_m for item in errors) >= tolerance.lateral_m
    assert min(item.lateral_m for item in errors) <= -tolerance.lateral_m
    assert max(item.longitudinal_m for item in errors) >= tolerance.longitudinal_m
    assert min(item.longitudinal_m for item in errors) <= -tolerance.longitudinal_m
    assert max(item.heading_deg for item in errors) >= tolerance.heading_deg
    assert min(item.heading_deg for item in errors) <= -tolerance.heading_deg
    alignment_scenarios = [
        item
        for item in scenarios
        if item.evidence_grade == joint.ENDPOINT_EVIDENCE_ALIGNMENT_TOLERANCE
    ]
    assert alignment_scenarios
    assert all(
        item.provenance.get("source")
        == "vln.parking.alignment.AlignmentTolerances"
        for item in alignment_scenarios
    )
    # The observed-execution and alignment-tolerance scenarios stay distinct.
    observed = [
        item
        for item in scenarios
        if item.evidence_grade == joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED
    ]
    assert observed

    # A candidate that fails at the upstream lateral tolerance is not robust.
    lateral_only = [
        item
        for item in alignment_scenarios
        if item.error.lateral_m == pytest.approx(tolerance.lateral_m)
        and item.error.heading_deg == pytest.approx(0.0)
    ]
    assert lateral_only

    def selector(**kwargs):
        pose = tuple(float(value) for value in kwargs["actual_pose"])
        # Accept the nominal pose only; reject the lateral tolerance endpoint.
        if (
            abs(pose[0] - (-3.4)) > 0.05
            or abs(pose[1] - (-16.19)) > 0.05
        ):
            route, audit = _fake_selector()(**kwargs)
            audit["ok"] = False
            audit["execution_ready"] = False
            audit["candidate_selection"] = {
                "status": "INFEASIBLE",
                "selected": None,
                "reasons": ["no_feasible_executable_entry_candidate"],
            }
            audit["reachability"] = {
                "overall_reachability": "INFEASIBLE",
                "execution_ready": False,
                "reasons": ["lateral_tolerance_rejected"],
            }
            return route, audit
        return _fake_selector()(**kwargs)

    nominal = joint.NominalEntryEvidence(
        ok=True,
        pose=(-3.4, -16.19, math.radians(-90.0)),
        candidate_id="LATERAL_CANDIDATE",
        family="FAKE",
        route_length_m=8.5,
        preview_clearance_m=0.30,
        route_clearance_m=0.30,
        required_steer_deg=26.6,
        steer_margin_deg=18.4,
        execution_ready=True,
        overall_reachability="FEASIBLE_CLOSED_LOOP",
        margins={"steer_margin_deg": 18.4},
    )
    restaging = joint.RestagingQualification(
        ok=True,
        status="FEASIBLE",
        maneuver_id="TEST",
        topology="FORWARD_S_CURVE",
        gear_sequence=("FORWARD",),
        path_length_m=3.3,
        endpoint_position_error_m=0.0,
        endpoint_heading_error_deg=0.2,
        min_obstacle_clearance_m=0.30,
        remaining_budget_m=5.0,
        maneuver_profile={
            "predicted_duration_s": 27.5,
            "path_length_m": 3.3,
            "max_required_steer_deg": 26.6,
            "high_command_time_s": 27.5,
        },
    )
    result = joint.evaluate_joint_candidate(
        task_id="cap40c-envelope",
        nominal=nominal,
        current_pose=(-4.0, -17.2, math.radians(-90.0)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=None,
        evidence_expectation=None,
        evidence_validity=SimpleNamespace(live_eligible=True, reasons=()),
        endpoint_scenarios=lateral_only,
        restaging_qualification=restaging,
    )
    assert result.robust is False
    assert result.endpoints


def test_unknown_or_non_real_evidence_never_becomes_feasible_closed_loop(
    tmp_path,
):
    evidence, expectation, validity, nominal, restaging, _payload = (
        _replay_evidence(tmp_path)
    )
    synthetic = ClosedLoopEvidence(
        source_id="synthetic",
        provenance=("synthetic",),
        quality="SYNTHETIC",
        vehicle=evidence.vehicle,
        map_name=evidence.map_name,
        speed_range_mps=evidence.speed_range_mps,
        sample_count=evidence.sample_count,
        high_command_sample_count=evidence.high_command_sample_count,
        response_ratio_low=evidence.response_ratio_low,
        response_ratio_median=evidence.response_ratio_median,
        response_ratio_high=evidence.response_ratio_high,
        max_observed_command=evidence.max_observed_command,
        notes="synthetic",
        scope_notes="synthetic",
        captured_at=evidence.captured_at,
        source_episode_id="run-01",
        source_telemetry_ref="synthetic",
        measurement_method="synthetic",
        support_envelope_deg=evidence.support_envelope_deg,
    )
    bound = evaluate_post_execution_support(
        synthetic,
        required_steer_deg=20.0,
        maneuver_profile=restaging.maneuver_profile,
        evidence_validity=SimpleNamespace(live_eligible=True, reasons=()),
    )
    assert bound.available is False
    assert "not_real" in bound.reasons[0]
    selector = _fake_selector()
    result = joint.evaluate_joint_candidate(
        task_id="cap40c-unknown",
        nominal=_nominal_with_steer(nominal, 20.0),
        current_pose=(-4.0344, -17.049, math.radians(-88.8152)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=synthetic,
        evidence_expectation=expectation,
        evidence_validity=SimpleNamespace(live_eligible=True, reasons=()),
        restaging_qualification=restaging,
    )
    assert result.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert result.robust is False
    assert selector.calls == []
    # Stale validity is also never FEASIBLE_CLOSED_LOOP.
    stale_validity = evaluate_steering_evidence_validity(
        evidence,
        mode="live",
        expectation=expectation,
        now_utc=datetime(2026, 12, 16, 12, 0, 0, tzinfo=timezone.utc),
    )
    assert stale_validity.live_eligible is False
    stale_result = joint.evaluate_joint_candidate(
        task_id="cap40c-stale",
        nominal=_nominal_with_steer(nominal, 20.0),
        current_pose=(-4.0344, -17.049, math.radians(-88.8152)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=_fake_selector(),
        closed_loop_evidence=evidence,
        evidence_expectation=expectation,
        evidence_validity=stale_validity,
        restaging_qualification=restaging,
    )
    assert stale_result.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT


def test_post_execution_infeasibility_classification_and_deferral():
    valid = SimpleNamespace(live_eligible=True, reasons=())
    definitive = SimpleNamespace(
        ok=False,
        evidence_status="VALID",
        selection_status="INFEASIBLE",
        execution_ready=False,
        candidate_count=1,
        candidate_states=(
            {
                "candidate_id": "PRODUCTION_ROUTE",
                "family": "PRODUCTION_ROUTE",
                "status": "REJECTED",
                "state": "INFEASIBLE",
                "evaluation_complete": True,
                "reasons": [
                    "required_steer_exceeds_limit:46.507",
                    "entry_route_start_heading_error:19.749>5.0",
                ],
                "evidence_status": "VALID",
            },
        ),
        candidate_evaluation_complete=True,
        reasons=(
            "entry_recovery_no_execution_ready_candidate",
            "required_steer_exceeds_limit:46.507",
        ),
        reachability=None,
    )
    assert (
        classify_post_restage_entry_feasibility(
            definitive, {"source": "fresh_live_transactions"}
        )
        == POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE
    )
    ok, reason = finalize_restage_recovery(
        loop_status="RESTAGE_COMPLETE",
        final_verification_completed=True,
        entry_feasibility_ok=None,
        entry_feasibility_status=POST_RESTAGE_FEASIBILITY_DEFINITIVE_INFEASIBLE,
        stopped=True,
        collision_count=0,
    )
    assert ok is False
    assert reason == "entry_not_feasible_after_restage"

    unknown = SimpleNamespace(
        ok=False,
        evidence_status="UNAVAILABLE",
        selection_status=None,
        reasons=("telemetry_evidence_unavailable",),
        reachability=None,
    )
    assert (
        classify_post_restage_entry_feasibility(
            unknown, {"source": "unavailable", "error": "no telemetry"}
        )
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    ok, reason = finalize_restage_recovery(
        loop_status="RESTAGE_COMPLETE",
        final_verification_completed=True,
        entry_feasibility_ok=None,
        entry_feasibility_status=POST_RESTAGE_FEASIBILITY_DEFERRED,
        stopped=True,
        collision_count=0,
    )
    assert ok is True
    assert reason == "entry_feasibility_deferred_to_post_reobservation"

    stale = SimpleNamespace(
        ok=False,
        evidence_status="VALID",
        selection_status="INFEASIBLE",
        reasons=("closed_loop_evidence_expired",),
        reachability=None,
    )
    assert (
        classify_post_restage_entry_feasibility(
            stale, {"source": "fresh_live_transactions"}
        )
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    reach_unknown = SimpleNamespace(
        ok=False,
        evidence_status="VALID",
        selection_status=None,
        reasons=("entry_route_not_execution_ready",),
        reachability={"overall_reachability": "UNKNOWN"},
    )
    assert (
        classify_post_restage_entry_feasibility(
            reach_unknown, {"source": "fresh_live_transactions"}
        )
        == POST_RESTAGE_FEASIBILITY_DEFERRED
    )
    feasible = SimpleNamespace(
        ok=True,
        evidence_status="VALID",
        selection_status="SELECTED",
        reasons=(),
        reachability={"overall_reachability": "FEASIBLE_CLOSED_LOOP"},
    )
    assert (
        classify_post_restage_entry_feasibility(
            feasible, {"source": "fresh_live_transactions"}
        )
        == POST_RESTAGE_FEASIBILITY_FEASIBLE
    )


def _run_recovery_with_spies(
    monkeypatch, tmp_path, *, measured_pose=(2.25, -0.15, -0.04), revoke=False
):
    name = f"cap40c_recovery_{'revoke' if revoke else 'ok'}_{id(tmp_path)}"
    with CAP08._load_align(name) as align03:
        target = CAP08._RelocatableTarget()
        session, ego = CAP08._session(align03, dx=0.0)
        evidence = SimpleNamespace(
            support_envelope_deg=32.0,
            source_id="fixture",
            captured_at="2026-12-16T09:44:54+00:00",
        )
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: (evidence, {"source": "fixture"}),
        )
        monkeypatch.setattr(
            align03,
            "evaluate_steering_evidence_validity",
            lambda *args, **kwargs: SimpleNamespace(
                valid=True,
                live_eligible=True,
                reasons=(),
                to_metadata=lambda: {"valid": True, "live_eligible": True},
            ),
        )
        monkeypatch.setitem(
            align03.ENTRY_ROUTE_SELECTORS,
            (target.bay_id, target.slot_node_id),
            lambda **kwargs: (
                CAP08._fake_entry_route(kwargs["actual_pose"]),
                CAP08._fake_entry_audit(),
            ),
        )
        monkeypatch.setattr(
            align03,
            "find_executable_entry_staging_pose",
            lambda **kwargs: {
                "status": "EXECUTABLE_STAGING_FOUND",
                "candidates": [
                    {
                        "pose": {"x": 1.0, "y": 0.0, "yaw_deg": 0.0},
                        "route_length_m": 9.0,
                        "candidate_id": "c1",
                        "required_steer_deg": 5.0,
                        "distance_from_current_m": 1.0,
                    }
                ],
            },
        )
        maneuver = CAP08._straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        shared_plan = CAP08._plan(maneuver)
        monkeypatch.setattr(
            align03, "plan_reposition", lambda **kwargs: shared_plan
        )
        authorization = CAP08._valid_authorization(target)
        execution_calls = []

        def spy_execute(**kwargs):
            execution_calls.append(kwargs)
            if revoke:
                object.__setattr__(
                    authorization, "expires_at", "2026-01-01T00:00:00+00:00"
                )
            return {
                "ok": True,
                "reason": None,
                "failure_class": None,
                "record": {},
                "attempts": [{"phase_index": 0}],
                "recoveries": [],
                "replan_count": 0,
                "total_moved_m": 1.0,
                "trace_poses": [[0.0, 0.0, 0.0]],
                "state": {
                    "x": measured_pose[0],
                    "y": measured_pose[1],
                    "yaw_rad": measured_pose[2],
                    "speed": 0.0,
                },
            }

        monkeypatch.setattr(align03, "execute_reposition_plan", spy_execute)
        measurement = SimpleNamespace(
            lateral_error_m=0.0,
            heading_error_deg=0.0,
            longitudinal_error_m=0.0,
            stability=SimpleNamespace(stable=True),
            to_metadata=lambda: {},
        )
        state = {
            "x": measured_pose[0],
            "y": measured_pose[1],
            "yaw_rad": measured_pose[2],
            "yaw_deg": math.degrees(measured_pose[2]),
            "speed": 0.0,
            "frame": 123,
        }
        monkeypatch.setattr(
            align03, "_measure", lambda *a, **k: (measurement, state, [])
        )
        monkeypatch.setattr(
            align03,
            "plan_alignment_round",
            lambda *a, **k: SimpleNamespace(ok=True),
        )
        monkeypatch.setattr(
            align03, "_lateral_correction_required", lambda *a, **k: False
        )
        monkeypatch.setattr(
            align03,
            "_run_post_reposition_alignment",
            lambda **kwargs: {
                "ok": True,
                "loop_status": "RESTAGE_COMPLETE",
                "budget": {},
                "phases": [],
                "final_measurement": {},
            },
        )
        monkeypatch.setattr(
            align03,
            "verify_alignment",
            lambda *a, **k: SimpleNamespace(
                completed=True, reasons=(), stage="ALIGNMENT_COMPLETED"
            ),
        )
        feasibility_calls = []

        def fake_feasibility(**kwargs):
            feasibility_calls.append(kwargs)
            feasibility = SimpleNamespace(
                ok=True,
                evidence_status="VALID",
                selection_status="SELECTED",
                reasons=(),
                execution_ready=True,
                required_steer_deg=5.0,
                support_envelope_deg=32.0,
                to_metadata=lambda: {
                    "ok": True,
                    "evidence_status": "VALID",
                    "summary_route_source": "POINTS",
                    "reachability_counts": {"FEASIBLE_CLOSED_LOOP": 1},
                    "candidate_rejection_reasons": {},
                    "supported_steering_bounds_deg": {
                        "lower": 32.0,
                        "upper": 37.2,
                    },
                    "candidate_required_steer_deg": 5.0,
                    "support_margin_deg": 27.0,
                    "evidence_timestamp": "2026-12-16T09:44:54+00:00",
                    "evidence_provenance": {"source_id": "fixture"},
                },
            )
            return feasibility, {
                "source": "fresh_live_transactions",
                "captured_at": "2026-12-16T10:12:37+00:00",
            }

        monkeypatch.setattr(
            align03, "_evaluate_entry_feasibility_live", fake_feasibility
        )
        result = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            authorization=authorization,
            out_dir=tmp_path,
            measurement=measurement,
            state=state,
            samples=[],
            collision_events=[],
            round_records=[],
            all_trace_poses=[],
            host_client=None,
            bridge=CAP08._FakeBridge(),
            alignment_handler=lambda permit: {},
            max_attempts=1,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
        )
        return result, feasibility_calls, execution_calls


def test_post_execution_evaluation_uses_measured_pose_and_fresh_evidence(
    monkeypatch, tmp_path
):
    result, feasibility_calls, _ = _run_recovery_with_spies(
        monkeypatch, tmp_path
    )
    assert result["ok"] is True, result["reason"]
    assert len(feasibility_calls) == 1
    pose = feasibility_calls[0]["pose"]
    assert pose[0] == pytest.approx(2.25)
    assert pose[1] == pytest.approx(-0.15)
    assert pose[2] == pytest.approx(-0.04)
    revalidation = result["record"]["post_execution_revalidation"]
    assert revalidation["measured_pose"]["x"] == pytest.approx(2.25)
    assert revalidation["fresh_evidence"]["source"] == "fresh_live_transactions"
    assert revalidation["feasibility_decision"] == POST_RESTAGE_FEASIBILITY_FEASIBLE
    assert revalidation["evidence_status"] == "VALID"
    assert revalidation["gate_reason"] is None


def test_post_execution_authorization_revalidation_fails_closed(
    monkeypatch, tmp_path
):
    result, feasibility_calls, _ = _run_recovery_with_spies(
        monkeypatch, tmp_path, revoke=True
    )
    assert feasibility_calls
    assert result["ok"] is False
    assert result["reason"] == "alignment_authorization_inactive"
    assert result["record"]["restage_finalize_reason"] == (
        "alignment_authorization_inactive"
    )
    revalidation = result["record"]["post_execution_revalidation"]
    assert revalidation["authorization_active"] is False
    assert revalidation["gate_reason"] == "alignment_authorization_inactive"


def test_cap40b_post_restage_artifact_without_candidate_states_is_deferred():
    path = RUN01 / "alignment/entry_feasibility.json"
    if not path.is_file():
        pytest.skip("CAP-40B-LIVE-01 feasibility artifact unavailable")
    payload = json.loads(path.read_text(encoding="utf-8"))
    feasibility = SimpleNamespace(**payload)
    decision = classify_post_restage_entry_feasibility(
        feasibility, {"source": "fresh_live_transactions"}
    )
    assert decision == POST_RESTAGE_FEASIBILITY_DEFERRED
    ok, reason = finalize_restage_recovery(
        loop_status="RESTAGE_COMPLETE",
        final_verification_completed=True,
        entry_feasibility_ok=None,
        entry_feasibility_status=decision,
        stopped=True,
        collision_count=0,
    )
    assert ok is True
    assert reason == "entry_feasibility_deferred_to_post_reobservation"


def test_thresholds_and_source_hygiene_are_unchanged():
    tolerances = EntryTolerances()
    assert tolerances.obstacle_clearance_m == pytest.approx(0.20)
    alignment = AlignmentTolerances()
    assert alignment.lateral_m == pytest.approx(0.15)
    assert alignment.longitudinal_m == pytest.approx(0.08)
    assert alignment.heading_deg == pytest.approx(2.0)
    assert math.degrees(joint._MAX_STEER_EFF) == pytest.approx(45.0)
    from vln.carla.entry_reachability import (
        DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    )

    assert DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s == pytest.approx(
        1800.0
    )
    sources = [
        REPO_ROOT / "src/vln/carla/joint_staging_feasibility.py",
        REPO_ROOT / "src/vln/carla/entry_reachability.py",
        REPO_ROOT / "src/vln/parking/restage_lifecycle.py",
    ]
    for source in sources:
        text = source.read_text(encoding="utf-8")
        assert "R5.028" not in text
        assert "1.89" not in text
        assert "31.582" not in text
