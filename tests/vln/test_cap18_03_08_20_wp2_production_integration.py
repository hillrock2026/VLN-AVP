"""CAP-18.03-08-20 WP2: production integration of the joint staging gate.

These tests target ``select_robust_staging`` — the actual production decision
function used by ``_execute_wide_reposition_recovery`` in both the Alignment
recovery and the Entry-restaging lifecycle. A source-level guard also checks
that the orchestrator routes through that function and has no nominal-only
selection path.
"""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla import joint_staging_feasibility as joint
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
    evaluate_steering_evidence_validity,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.target_profiles import require_target_profile
from vln.carla.entry_scene import select_profile_entry_route
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import (
    ENTRY_STAGING_SEARCH_MAX_POSES,
    ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
    restaging_failure_class,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
CURRENT = (-4.0633, -17.1743, math.radians(-89.7112))
POSE_A = (-4.0, -16.19, math.radians(-87.0))
POSE_B = (-4.0, -16.69, math.radians(-93.0))
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))


# --------------------------------------------------------------------------- #
# Fakes
# --------------------------------------------------------------------------- #
def _fake_route(pose):
    x, y, yaw = pose
    forward = (math.cos(yaw), math.sin(yaw))
    points = (
        (x, y),
        (x + forward[0] * 1.5, y + forward[1] * 1.5),
        (x + forward[0] * 3.0, y + forward[1] * 3.0),
    )
    return SimpleNamespace(
        points=points,
        target_pose=points[-1],
        target_heading_rad=yaw,
        length_m=3.0,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        route_hash=f"route-{x:.4f}-{y:.4f}-{yaw:.6f}",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        segments=(),
    )


def _fake_audit(clearance, selected):
    return {
        "ok": bool(selected),
        "candidate_selection": {
            "status": "SELECTED" if selected else "INFEASIBLE",
            "selected": (
                {"candidate_id": "FAKE_CANDIDATE", "family": "FAKE"}
                if selected
                else None
            ),
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "execution_ready": bool(selected),
        "reachability": {
            "overall_reachability": (
                "FEASIBLE_CLOSED_LOOP" if selected else "INFEASIBLE"
            ),
            "execution_ready": bool(selected),
            "required_command": 0.6,
            "support_envelope_deg": 31.0,
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "turn": {"max_required_steer_deg": 26.6, "min_radius_m": 6.0, "max_steer_deg": 45.0},
        "min_obstacle_clearance_m": 0.45,
        "terminal_footprint_inside_bay": True,
        "corridor_violations": 0,
        "planned_max_wall_penetration_m": 0.10,
        "local_curvature_required_steer_deg": 26.6,
        "tracking_preview": {
            "ok": True,
            "max_cross_track_m": 0.05,
            "min_obstacle_clearance_m": clearance,
            "reached_route_end": True,
            "route_deviation_m": 0.5,
        },
    }


def _selector(clearance_for):
    calls: list[tuple] = []

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        calls.append(pose)
        clearance = float(clearance_for(pose))
        selected = clearance >= EntryTolerances().obstacle_clearance_m
        return _fake_route(pose), _fake_audit(clearance, selected)

    selector.calls = calls  # type: ignore[attr-defined]
    return selector


def _planner(*, ok=True, position_error=0.01, heading_error_deg=2.7112):
    maneuver = SimpleNamespace(
        maneuver_id="FORWARD_S_CURVE_TEST",
        topology="FORWARD_S_CURVE",
        gear_sequence=("REVERSE", "FORWARD"),
        path_length_m=3.3,
    )
    selected = SimpleNamespace(
        maneuver=maneuver,
        endpoint_position_error_m=position_error,
        endpoint_heading_error_deg=heading_error_deg,
        min_obstacle_clearance_m=0.30,
        remaining_budget_m=15.0,
    )
    plan = SimpleNamespace(
        ok=ok, status="FEASIBLE" if ok else "INFEASIBLE", reasons=(), selected=selected
    )

    def planner(**kwargs):  # noqa: A001
        return plan

    return planner


def _validity(live_eligible=True, reasons=()):
    reasons = tuple(reasons)
    return SimpleNamespace(
        live_eligible=live_eligible,
        reasons=reasons,
        to_metadata=lambda: {
            "valid": bool(live_eligible),
            "live_eligible": bool(live_eligible),
            "reasons": list(reasons),
        },
    )


def _row(pose, candidate_id):
    return {
        "pose": {"x": pose[0], "y": pose[1], "yaw_deg": math.degrees(pose[2])},
        "candidate_id": candidate_id,
        "family": "FAKE",
        "production_route_hash": f"route-{candidate_id}",
        "route_length_m": 8.5,
        "predicted_executed_clearance_m": 0.223,
        "min_obstacle_clearance_m": 0.45,
        "required_steer_deg": 31.7,
        "margins": {"steer_margin_deg": 13.3},
        "start_heading_error_deg": 0.3,
        "start_offset_m": 0.0,
        "execution_ready": True,
        "overall_reachability": "FEASIBLE_CLOSED_LOOP",
    }


def _select(selector, rows, **kwargs):
    base = dict(
        task_id="cap18-03-08-20-wp2",
        staging_result={
            "status": "EXECUTABLE_STAGING_FOUND",
            "candidates": rows,
            "selector_invocations": 8,
            "search_bounds": {"poses_enumerated": 105, "max_selector_invocations": 8},
        },
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        telemetry={"evidence_valid": True},
        restaging_planner=_planner(),
        endpoint_scenarios=[
            joint.EndpointScenario(
                "bounded_heading",
                joint.EndpointError(0.0, 0.0, 1.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
    )
    base.update(kwargs)
    return joint.select_robust_staging(**base)


# --------------------------------------------------------------------------- #
# 1. Nominal-only candidate is never returned as executable
# --------------------------------------------------------------------------- #
def test_nominal_only_candidate_is_not_returned_as_executable():
    def clearance_for(pose):
        yaw_err = abs(math.degrees(pose[2] - POSE_A[2]))
        return 0.30 if yaw_err < 0.5 else 0.15

    selector = _selector(clearance_for)
    selection = _select(selector, [_row(POSE_A, "A")])
    assert selection.status == joint.JOINT_STATUS_NOMINAL_ONLY
    assert selection.selected is None
    assert selection.robust_candidates == ()


# --------------------------------------------------------------------------- #
# 2. A robust candidate is selected and its exact plan is returned
# --------------------------------------------------------------------------- #
def test_robust_candidate_is_selected_with_its_plan():
    selector = _selector(lambda pose: 0.30)
    selection = _select(selector, [_row(POSE_A, "A")])
    assert selection.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert selection.selected is not None
    assert selection.selected.plan is not None
    assert selection.selected.plan.ok is True
    assert len(selection.robust_candidates) == 1


# --------------------------------------------------------------------------- #
# 3. No bypass: planner feasible + real observed endpoint fail -> not selected
# --------------------------------------------------------------------------- #
def test_no_bypass_when_planner_feasible_but_observed_entry_fails():
    selector = _selector(lambda pose: 0.15)  # every Entry rebuild fails
    selection = _select(
        selector,
        [_row(POSE_A, "A")],
        endpoint_scenarios=[
            joint.EndpointScenario(
                "observed_measured",
                joint.EndpointError(-0.07755, 0.004965, -0.929),
                joint.ENDPOINT_EVIDENCE_REAL_OBSERVED,
            )
        ],
    )
    assert selection.status == joint.JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
    assert selection.selected is None
    assert selection.robust_candidates == ()


# --------------------------------------------------------------------------- #
# 4. Evidence gate fails closed with no selector calls
# --------------------------------------------------------------------------- #
def test_evidence_gate_fails_closed_without_selector_calls():
    selector = _selector(lambda pose: 0.30)
    selection = _select(
        selector,
        [_row(POSE_A, "A")],
        evidence_validity=_validity(False, ("evidence_expired",)),
    )
    assert selection.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert selection.selected is None
    assert selector.calls == []  # type: ignore[attr-defined]


# --------------------------------------------------------------------------- #
# 5. Endpoint-selector budget is bounded and reported, not global infeasible
# --------------------------------------------------------------------------- #
def test_endpoint_selector_budget_is_bounded_and_reported():
    selector = _selector(lambda pose: 0.15)  # never robust
    scenarios = [
        joint.EndpointScenario(
            f"p{index}",
            joint.EndpointError(0.01 * (index + 1), 0.0, 0.2 * (index + 1)),
            joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
        )
        for index in range(2)
    ]
    selection = _select(
        selector,
        [_row(POSE_A, "A"), _row(POSE_B, "B"), _row(POSE_A, "C")],
        endpoint_scenarios=scenarios,
        max_candidates=3,
        max_endpoint_selector_calls=2,
    )
    assert selection.status == joint.JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
    assert selection.selected is None
    assert selection.stats["endpoint_selector_calls"] <= 2
    assert selection.stats["unevaluated_candidate_rows"] + selection.stats[
        "uninvoked_candidate_rows"
    ] >= 1


# --------------------------------------------------------------------------- #
# 6. Restaging-infeasible candidates are not selected (no Entry calls)
# --------------------------------------------------------------------------- #
def test_restaging_infeasible_is_not_selected():
    selector = _selector(lambda pose: 0.30)
    selection = _select(
        selector, [_row(POSE_A, "A")], restaging_planner=_planner(ok=False)
    )
    assert selection.status == joint.JOINT_STATUS_RESTAGING_INFEASIBLE
    assert selection.selected is None
    assert selector.calls == []  # type: ignore[attr-defined]


# --------------------------------------------------------------------------- #
# 7. Selection respects the caller's safety order
# --------------------------------------------------------------------------- #
def test_selection_respects_caller_order():
    selector = _selector(lambda pose: 0.30)
    selection = _select(selector, [_row(POSE_A, "FIRST"), _row(POSE_B, "SECOND")])
    assert selection.selected is not None
    assert selection.selected.row["candidate_id"] == "FIRST"
    assert len(selector.calls) == 1  # type: ignore[attr-defined]  # stop on first robust


# --------------------------------------------------------------------------- #
# 7b. Production endpoint model is explicitly labelled
# --------------------------------------------------------------------------- #
def test_production_endpoint_model_is_labelled_bounded():
    default = joint.production_endpoint_scenarios()
    assert default
    assert {
        scenario.evidence_grade for scenario in default
    } == {
        joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
        joint.ENDPOINT_EVIDENCE_ALIGNMENT_TOLERANCE,
    }
    observed = joint.production_endpoint_scenarios(
        joint.EndpointError(-0.02, 0.01, -0.5)
    )
    assert any(
        scenario.evidence_grade == joint.ENDPOINT_EVIDENCE_REAL_OBSERVED
        for scenario in observed
    )
    assert any(
        scenario.evidence_grade == joint.ENDPOINT_EVIDENCE_ALIGNMENT_TOLERANCE
        for scenario in observed
    )


# --------------------------------------------------------------------------- #
# 7c. The Restaging plan is computed once and reused by the joint layer
# --------------------------------------------------------------------------- #
def test_select_reuses_precomputed_plan_without_double_planning():
    calls = {"n": 0}
    base_planner = _planner()

    def counting_planner(**kwargs):
        calls["n"] += 1
        return base_planner(**kwargs)

    selector = _selector(lambda pose: 0.15)  # never robust -> evaluate both rows
    selection = _select(
        selector,
        [_row(POSE_A, "A"), _row(POSE_B, "B")],
        restaging_planner=counting_planner,
        stop_on_first_robust=False,
    )
    assert selection.selected is None
    assert selection.stats["restaging_plans"] == 2
    # One plan per candidate; the joint endpoint evaluation reuses it.
    assert calls["n"] == 2


# --------------------------------------------------------------------------- #
# 7d. Stratified ordering samples distinct spatial/direction strata, not the
#     nearest cluster, even when every pose is cheap-non-ready.
# --------------------------------------------------------------------------- #
def _pose_record(longitudinal, lateral, heading, tier=1, distance=1.0):
    return {
        "tier": tier,
        "longitudinal_offset_m": float(longitudinal),
        "lateral_offset_m": float(lateral),
        "heading_offset_deg": float(heading),
        "priority": (tier, 0.0, 0.0, 0.0, 0.0, float(heading), float(distance)),
    }


def test_stratified_order_covers_distinct_lateral_directions():
    records = [
        _pose_record(0.0, -1.0, 0.0, distance=1.0),
        _pose_record(0.0, 0.0, 0.0, distance=0.9),
        _pose_record(0.0, 1.0, 0.0, distance=0.8),
        _pose_record(1.0, 0.0, 0.0, distance=0.7),
        _pose_record(0.0, 0.0, 3.0, distance=0.6),
    ]
    order = em._stratified_pose_order(records)
    # The first pass visits distinct strata before repeating a region.
    first_four = order[:4]
    lateral_bands = {round(rec["lateral_offset_m"], 2) for rec in first_four}
    assert len(lateral_bands) >= 3
    # It is not a pure nearest-first order.
    distances = [rec["priority"][-1] for rec in order]
    assert distances != sorted(distances)


def test_stratified_order_does_not_need_any_ready_pose():
    records = [
        _pose_record(0.0, -0.5, 0.0, tier=1, distance=0.1),
        _pose_record(0.0, 0.5, 0.0, tier=1, distance=2.0),
    ]
    order = em._stratified_pose_order(records)
    assert len(order) == 2
    # Both lateral directions are represented in the first pass.
    assert {round(rec["lateral_offset_m"], 2) for rec in order} == {-0.5, 0.5}


def test_search_budget_is_shared_and_consistent():
    assert ENTRY_STAGING_SEARCH_MAX_POSES == 105
    assert ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS == 20
    align = (REPO_ROOT / "scripts/carla_cap07b03_align.py").read_text()
    entry = (REPO_ROOT / "scripts/carla_cap07b04_entry.py").read_text()
    assert "ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS" in align
    assert "ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS" in entry
    # The Entry-stage suggestion uses the same fine grid as the executor.
    assert "lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M" in entry


# --------------------------------------------------------------------------- #
# 8. Source guard: the orchestrator routes through the joint gate
# --------------------------------------------------------------------------- #
def test_align_orchestrator_uses_joint_gate_and_has_no_nominal_only_path():
    align = (REPO_ROOT / "scripts/carla_cap07b03_align.py").read_text()
    assert "from vln.carla.joint_staging_feasibility import" in align
    assert "select_robust_staging(" in align
    assert 'record["joint_staging_selection"]' in align
    assert "no_robust_staging:" in align
    assert "restaging_qualification_from_plan(" in align
    # The old nominal-only selection reason must be gone.
    assert "no_feasible_reposition_maneuver" not in align
    # The Entry-restaging lifecycle still exists and is fed by the executor.
    live = (REPO_ROOT / "scripts/carla_cap08c02_live_parking.py").read_text()
    assert "restaging_eligibility(" in live
    assert "_run_entry_restaging(" in live


# --------------------------------------------------------------------------- #
# 9. Lifecycle failure classification covers the joint statuses
# --------------------------------------------------------------------------- #
def test_restaging_failure_class_covers_joint_statuses():
    assert restaging_failure_class("no_robust_staging:EVIDENCE_INSUFFICIENT") == "EVIDENCE"
    assert (
        restaging_failure_class("no_robust_staging:ENTRY_INFEASIBLE_AFTER_EXECUTION")
        == "ENTRY_PLANNING"
    )
    assert restaging_failure_class("no_robust_staging:NOMINAL_ONLY") == "ENTRY_PLANNING"
    assert (
        restaging_failure_class("no_robust_staging:ENDPOINT_ROBUSTNESS_FAILED")
        == "ENTRY_PLANNING"
    )
    assert restaging_failure_class("no_robust_staging:SEARCH_BUDGET_EXHAUSTED") == "STAGING"
    assert restaging_failure_class("no_robust_staging:RESTAGING_INFEASIBLE") == "STAGING"


# --------------------------------------------------------------------------- #
# 10. run-03 real artifacts reproduce the known failure through the
#     production selector, not just the evaluator.
# --------------------------------------------------------------------------- #
RUN03_OFFLINE = (
    REPO_ROOT
    / "artifacts/cap-18-03-08-19/offline_discovery/run01_alignment_pose_search.json"
)
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"


def _pre_evidence():
    low = 0.7899152161911336
    return ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("run-03",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.15),
        sample_count=448,
        high_command_sample_count=66,
        response_ratio_low=low,
        response_ratio_median=low,
        response_ratio_high=low,
        max_observed_command=0.757488,
        notes="run-03 pre-restaging evidence replay",
        scope_notes="offline replay; no motion",
        captured_at=datetime.now(timezone.utc).isoformat(),
        source_episode_id="run-03",
        source_telemetry_ref="alignment/reposition.json",
        measurement_method="delta_eff = atan(wheelbase * yaw_rate / speed)",
        support_envelope_deg=31.991566255740914,
    )


@pytest.mark.skipif(
    not (RUN03_OFFLINE.is_file() and PROBE.is_file()),
    reason="run-03 artifacts unavailable",
)
def test_run03_artifacts_reproduce_failure_through_production_selector():
    offline = json.loads(RUN03_OFFLINE.read_text())
    probe = json.loads(PROBE.read_text())
    obstacles = tuple(tuple(point) for point in probe["obstacle_points"])
    evidence = _pre_evidence()
    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger", map_name="Carla/Maps/UndergroundCarPark"
    )
    validity = evaluate_steering_evidence_validity(
        evidence, mode="live", expectation=expectation
    )
    profile = require_target_profile("bay03", "park_slot")
    cache: dict = {}

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        key = (round(pose[0], 4), round(pose[1], 4), round(pose[2], 6))
        if key not in cache:
            cache[key] = select_profile_entry_route(profile, **kwargs)
        return cache[key]

    result = offline["result"]
    selection = joint.select_robust_staging(
        task_id="cap18-03-08-20-wp2-replay",
        staging_result={
            "status": result["status"],
            "candidates": result["candidates"],
            "selector_invocations": 8,
            "search_bounds": {
                "poses_enumerated": result.get("poses_checked", 105),
                "max_selector_invocations": 8,
            },
        },
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=evidence,
        evidence_expectation=expectation,
        evidence_validity=validity,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        # Exact production telemetry contract: reverse steering is unmeasured
        # by the recorder, so only straight reverse legs are selectable.
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 31.991566255740914,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
            "reverse_support_envelope_deg": None,
            "source_id": "paired_telemetry_analysis",
            "captured_at": "2026-12-14T06:02:29+00:00",
        },
        boundary_clearance_m=0.10,
        endpoint_scenarios=[
            joint.EndpointScenario(
                "run03_observed",
                joint.EndpointError(-0.07755, 0.004965, -0.929),
                joint.ENDPOINT_EVIDENCE_REAL_OBSERVED,
            )
        ],
        max_candidates=2,
    )
    assert selection.selected is None
    # CAP-18.03-08-22 corrected FORWARD_S_CURVE terminal-heading capability:
    # the 2.711 deg / 3.289 deg heading-request shortfall is now rejected at
    # maneuver construction, so the restaging plan is infeasible before any
    # endpoint selector call.
    assert selection.status == joint.JOINT_STATUS_RESTAGING_INFEASIBLE
    assert all(
        evaluation.status == joint.JOINT_STATUS_RESTAGING_INFEASIBLE
        for evaluation in selection.evaluations
    )
    assert selection.stats["endpoint_selector_calls"] == 0
