"""CAP-18.03-08-29: execution-error-aware robust staging and coverage tests."""

from __future__ import annotations

import json
import math
from datetime import datetime, timedelta, timezone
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
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import (
    ENTRY_STAGING_SEARCH_MAX_POSES,
    ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN01 = REPO_ROOT / "artifacts/cap-18-03-08-27/runs/run-01"
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
CURRENT = (-4.0633, -17.1743, math.radians(-89.7112))
POSE = (-3.4, -16.19, math.radians(-90.0))
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))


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


def _row(pose=POSE, candidate_id="NOMINAL"):
    return {
        "pose": {
            "x": pose[0],
            "y": pose[1],
            "yaw_deg": math.degrees(pose[2]),
        },
        "candidate_id": candidate_id,
        "family": "FAKE",
        "production_route_hash": f"route-{candidate_id}",
        "route_length_m": 8.5,
        "predicted_executed_clearance_m": 0.30,
        "min_obstacle_clearance_m": 0.30,
        "required_steer_deg": 31.0,
        "margins": {"steer_margin_deg": 14.0},
        "start_heading_error_deg": 0.3,
        "start_offset_m": 0.0,
        "execution_ready": True,
        "overall_reachability": "FEASIBLE_CLOSED_LOOP",
    }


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
        route_hash=f"route-{x:.5f}-{y:.5f}-{yaw:.7f}",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        segments=(),
    )


def _fake_audit(*, clearance):
    selected = clearance >= EntryTolerances().obstacle_clearance_m
    return {
        "ok": selected,
        "candidate_selection": {
            "status": "SELECTED" if selected else "INFEASIBLE",
            "selected": (
                {"candidate_id": "FAKE", "family": "FAKE"} if selected else None
            ),
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "execution_ready": selected,
        "reachability": {
            "overall_reachability": (
                "FEASIBLE_CLOSED_LOOP" if selected else "INFEASIBLE"
            ),
            "execution_ready": selected,
            "required_command": 0.6,
            "support_envelope_deg": 31.0,
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "turn": {
            "max_required_steer_deg": 26.6,
            "min_radius_m": 6.0,
            "max_steer_deg": 45.0,
        },
        "min_obstacle_clearance_m": clearance,
        "terminal_footprint_inside_bay": True,
        "corridor_violations": 0,
        "planned_max_wall_penetration_m": 0.10,
        "local_curvature_required_steer_deg": 26.6,
        "tracking_preview": {
            "ok": selected,
            "max_cross_track_m": 0.05,
            "min_obstacle_clearance_m": clearance,
            "reached_route_end": True,
            "route_deviation_m": 0.5,
        },
    }


def _selector(clearance_fn):
    calls = []

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        calls.append(pose)
        clearance = float(clearance_fn(pose))
        return _fake_route(pose), _fake_audit(clearance=clearance)

    selector.calls = calls
    return selector


def _planner(*, ok=True):
    maneuver = SimpleNamespace(
        maneuver_id="FORWARD_S_CURVE_TEST",
        topology="FORWARD_S_CURVE",
        gear_sequence=("REVERSE", "FORWARD"),
        path_length_m=3.3,
    )
    selected = SimpleNamespace(
        maneuver=maneuver,
        endpoint_position_error_m=0.0,
        endpoint_heading_error_deg=0.2,
        min_obstacle_clearance_m=0.30,
        remaining_budget_m=5.0,
    )
    plan = SimpleNamespace(
        ok=ok,
        status="FEASIBLE" if ok else "INFEASIBLE",
        reasons=() if ok else ("no_feasible",),
        selected=selected if ok else None,
    )

    def planner_fn(**kwargs):
        return plan

    return planner_fn


def _select(selector, rows, **overrides):
    base = dict(
        task_id="cap18-03-08-29",
        staging_result={
            "status": "EXECUTABLE_STAGING_FOUND",
            "candidates": rows,
            "selector_invocations": len(rows),
            "search_bounds": {"poses_enumerated": 105},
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
        endpoint_scenarios=[
            joint.EndpointScenario(
                "bounded_heading",
                joint.EndpointError(0.0, 0.0, 1.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        restaging_planner=_planner(),
        stop_on_first_robust=False,
    )
    base.update(overrides)
    return joint.select_robust_staging(**base)


def _evidence(captured_at):
    low = 0.7899152161911336
    return ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("run-01",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.15),
        sample_count=341,
        high_command_sample_count=66,
        response_ratio_low=low,
        response_ratio_median=low,
        response_ratio_high=low,
        max_observed_command=0.757488,
        notes="replay",
        scope_notes="offline",
        captured_at=captured_at.isoformat(),
        source_episode_id="run-01",
        source_telemetry_ref="alignment/kernel_bridge_transactions.live.jsonl",
        measurement_method="delta_eff = atan(wheelbase * yaw_rate / speed)",
        support_envelope_deg=31.991566255740914,
    )


def test_compensated_pose_inverse_transform_is_exact_with_heading_error():
    goal = (-3.4, -16.19, math.radians(-90.0))
    error = joint.RECORDED_RESTAGING_ENDPOINT_ERROR
    compensated = joint.compensated_pose_for_error(goal, error)
    restored = joint.perturb_pose(compensated, error)
    assert restored[0] == pytest.approx(goal[0], abs=1e-9)
    assert restored[1] == pytest.approx(goal[1], abs=1e-9)
    assert abs(
        math.degrees(
            math.atan2(
                math.sin(restored[2] - goal[2]),
                math.cos(restored[2] - goal[2]),
            )
        )
    ) <= 1e-9
    # Also verify a rotated goal frame: the translation must use the
    # compensated heading, not the original heading.
    rotated = (1.2, -3.4, math.radians(-37.0))
    err2 = joint.EndpointError(-0.08, 0.02, -1.25)
    comp2 = joint.compensated_pose_for_error(rotated, err2)
    back2 = joint.perturb_pose(comp2, err2)
    assert back2[0] == pytest.approx(rotated[0], abs=1e-9)
    assert back2[1] == pytest.approx(rotated[1], abs=1e-9)
    assert back2[2] == pytest.approx(rotated[2], abs=1e-9)


def test_execution_error_hypotheses_cover_axes_and_signs():
    observed = joint.EndpointError(-0.07755, 0.004965, -0.929)
    hypotheses = joint.execution_error_hypotheses(observed_error=observed)
    assert any(
        item.error.longitudinal_m == pytest.approx(0.0, abs=1e-12)
        and item.error.lateral_m == pytest.approx(0.0, abs=1e-12)
        and item.error.heading_deg == pytest.approx(-0.929)
        for item in hypotheses
    )
    assert any(
        item.error.longitudinal_m == pytest.approx(-0.07755)
        and item.error.lateral_m == pytest.approx(0.0, abs=1e-12)
        and item.error.heading_deg == pytest.approx(0.0, abs=1e-12)
        for item in hypotheses
    )
    assert any(
        item.error.longitudinal_m == pytest.approx(0.0, abs=1e-12)
        and item.error.lateral_m == pytest.approx(0.004965)
        and item.error.heading_deg == pytest.approx(0.0, abs=1e-12)
        for item in hypotheses
    )
    assert any(
        item.error.longitudinal_m == pytest.approx(-0.07755)
        and item.error.lateral_m == pytest.approx(0.004965)
        and item.error.heading_deg == pytest.approx(-0.929)
        for item in hypotheses
    )
    assert any(
        item.error.heading_deg == pytest.approx(0.929)
        and item.error.longitudinal_m == pytest.approx(0.0, abs=1e-12)
        and item.error.lateral_m == pytest.approx(0.0, abs=1e-12)
        for item in hypotheses
    )
    assert any(item.label.endswith("heading_only") for item in hypotheses)


def test_error_aware_generation_preserves_nominal_and_dedupes():
    rows = [_row(POSE, "A"), _row((-3.7, -16.19, math.radians(-90.0)), "B")]
    snapshot = json.loads(json.dumps(rows))
    scenarios = joint.production_endpoint_scenarios(
        joint.RECORDED_RESTAGING_ENDPOINT_ERROR
    )
    specs = joint.generate_error_aware_staging_candidates(
        rows, endpoint_scenarios=scenarios
    )
    assert rows == snapshot  # original nominal rows are preserved untouched
    assert specs
    nominal_poses = [
        (r["pose"]["x"], r["pose"]["y"], math.radians(r["pose"]["yaw_deg"]))
        for r in rows
    ]
    for spec in specs:
        for np in nominal_poses:
            assert not (
                abs(spec.pose[0] - np[0]) < 1e-5
                and abs(spec.pose[1] - np[1]) < 1e-5
                and abs(math.degrees(spec.pose[2] - np[2])) < 1e-4
            )
        restored = joint.perturb_pose(spec.pose, spec.hypothesis.error)
        assert restored[0] == pytest.approx(spec.nominal_pose[0], abs=1e-8)
        assert restored[1] == pytest.approx(spec.nominal_pose[1], abs=1e-8)
        assert restored[2] == pytest.approx(spec.nominal_pose[2], abs=1e-8)
    unique_poses = {
        (round(s.pose[0], 5), round(s.pose[1], 5), round(math.degrees(s.pose[2]), 4))
        for s in specs
    }
    assert len(unique_poses) == len(specs)
    # First candidate row gets its heading-component hypothesis first.
    assert specs[0].nominal_index == 0
    assert "heading_only" in specs[0].label
    limited = joint.generate_error_aware_staging_candidates(
        rows, endpoint_scenarios=scenarios, max_candidates=3
    )
    assert len(limited) == 3


def test_compensated_candidate_is_revalidated_and_selected_robust():
    # A fake selector accepts POSE and its exact compensated pose, but rejects
    # the uncompensated perturbed pose. Nominal candidate therefore remains
    # NOMINAL_ONLY while the compensated candidate must be fully re-qualified.
    error = joint.EndpointError(0.0, 0.0, 1.0)
    compensated = joint.compensated_pose_for_error(POSE, error)

    def near(a, b, tol=1e-3):
        return (
            math.hypot(a[0] - b[0], a[1] - b[1]) <= tol
            and abs(
                math.degrees(
                    math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))
                )
            )
            <= 0.05
        )

    def clearance_for(pose):
        if near(pose, POSE) or near(pose, compensated):
            return 0.30
        return 0.15

    selector = _selector(clearance_for)
    selection = _select(
        selector,
        [_row(POSE, "A")],
        restaging_planner=_planner(),
    )
    assert selection.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert selection.selected is not None
    assert selection.selected.joint.nominal.source == "execution_error_compensated"
    assert selection.selected.row["source"] == "execution_error_compensated"
    assert selection.selected.row["compensation"]["hypothesis"]["label"] == (
        "compensate_bounded_heading_heading_only"
    )
    # Original nominal evaluation preserved as NOMINAL_ONLY; compensated are separate.
    assert len(selection.evaluations) == 1
    assert selection.evaluations[0].status == joint.JOINT_STATUS_NOMINAL_ONLY
    assert selection.compensated_evaluations
    robust_comp = [
        item
        for item in selection.compensated_evaluations
        if item.robust
    ]
    assert robust_comp and robust_comp[0].nominal.source == "execution_error_compensated"
    # Selector was called for the compensated nominal pose and its perturbed
    # endpoint (which lands on POSE); nominal feasibility was not inherited.
    poses = selector.calls  # type: ignore[attr-defined]
    assert any(near(pose, compensated) for pose in poses)
    assert any(near(pose, POSE) for pose in poses)
    assert selection.stats["compensated_candidates_qualified"] >= 1
    assert selection.stats["compensation_nominal_selector_calls"] >= 1


def test_compensated_candidate_rejected_when_entry_route_fails_or_threshold():
    # Every compensated pose fails the Entry selector: it must show as rejected
    # and never evaluated as restaging-robust.
    selector = _selector(lambda pose: 0.19)  # below unchanged 0.20 m gate
    selection = _select(selector, [_row(POSE, "A")])
    assert selection.status == joint.JOINT_STATUS_NOMINAL_ONLY
    assert selection.selected is None
    assert selection.stats["compensated_candidates_rejected"] >= 1
    assert selection.compensated_evaluations
    assert all(
        item.status == joint.JOINT_STATUS_ENTRY_INFEASIBLE_AT_STAGING
        for item in selection.compensated_evaluations
    )
    assert len(selection.evaluations) == 1
    assert selection.evaluations[0].status == joint.JOINT_STATUS_NOMINAL_ONLY
    # Production thresholds unchanged.
    tolerances = EntryTolerances()
    assert tolerances.obstacle_clearance_m == pytest.approx(0.20)
    assert math.degrees(joint._MAX_STEER_EFF) == pytest.approx(45.0)


def test_small_nominal_set_evaluates_all_ten_run01_candidates():
    if not (RUN01 / "alignment/entry_recovery.json").is_file():
        pytest.skip("run-01 evidence unavailable")
    payload = json.loads(
        (RUN01 / "alignment/entry_recovery.json").read_text()
    )
    rows = payload["staging_search"]["candidates"]
    assert len(rows) == 10
    selector = _selector(lambda pose: 0.15)  # fails every endpoint
    selection = _select(
        selector,
        rows,
        restaging_planner=_planner(),
        endpoint_scenarios=[
            joint.EndpointScenario(
                "bounded",
                joint.EndpointError(0.0, 0.0, 1.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        max_candidates=None,
        max_endpoint_selector_calls=None,
        max_compensated_candidates=0,
        stop_on_first_robust=False,
    )
    assert len(selection.evaluations) == 10
    assert selection.stats["nominal_evaluations"] == 10
    assert selection.stats["nominal_candidate_rows"] == 10
    assert selection.stats["uninvoked_candidate_rows"] == 0
    assert selection.stats["unevaluated_candidate_rows"] == 0
    evaluated_poses = {
        (
            round(item.nominal.pose[0], 3),
            round(item.nominal.pose[1], 3),
            round(math.degrees(item.nominal.pose[2]), 1),
        )
        for item in selection.evaluations
    }
    assert len(evaluated_poses) == 10
    assert not [
        item
        for item in selection.stats["candidate_dispositions"]
        if item["disposition"] == em.STAGING_DISPOSITION_UNASSESSED
    ]


def test_unassessed_candidates_are_not_marked_infeasible():
    rows = [
        _row(POSE, "A"),
        _row((-4.0, -16.19, math.radians(-90.0)), "B"),
        _row((-3.0, -16.19, math.radians(-90.0)), "C"),
    ]
    selector = _selector(lambda pose: 0.15)
    selection = _select(
        selector,
        rows,
        restaging_planner=_planner(),
        max_candidates=1,
        max_endpoint_selector_calls=1,
        max_compensated_candidates=0,
        stop_on_first_robust=False,
    )
    assert selection.status == joint.JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
    dispositions = selection.stats["candidate_dispositions"]
    unassessed = [
        item
        for item in dispositions
        if item["disposition"] == em.STAGING_DISPOSITION_UNASSESSED
    ]
    assert len(unassessed) == 2
    assert selection.stats["unassessed_candidate_count"] >= 2
    assert selection.stats["unassessed_candidates"]
    assert all(
        item["assessment"] == joint.JOINT_STATUS_UNASSESSED
        for item in selection.stats["unassessed_candidates"]
    )
    # Not evaluated -> not falsely labelled RESTAGING_INFEASIBLE.
    assert all(
        item["disposition"] != joint.JOINT_STATUS_RESTAGING_INFEASIBLE
        for item in unassessed
    )


def test_105_pose_20_selector_budget_is_explicit_and_not_pruned_as_infeasible(monkeypatch):
    target = SimpleNamespace(
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        reference_xy=(-4.0, -16.19),
        reference_heading_rad=math.radians(-90.0),
        entry_xy=(-4.0, -17.74),
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        tolerances=EntryTolerances(),
    )
    production_route = SimpleNamespace(
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        points=(
            (-4.0, -16.19),
            (-4.0, -17.74),
            (-4.0, -18.6),
            (-6.0, -20.2),
            (-9.5, -21.3),
        ),
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        length_m=8.7,
    )

    def fake_screen(**kwargs):
        return {
            "generation_error": None,
            "validated_count": 0,
            "ready": False,
            "best": None,
            "gap": None,
            "reasons": [],
        }

    monkeypatch.setattr(em, "_screen_staging_pose", fake_screen)
    selector = _selector(lambda pose: 0.15)
    result = em.find_executable_entry_staging_pose(
        task_id="cap29-105-20",
        current_pose=CURRENT,
        production_route=production_route,
        entry_xy=target.entry_xy,
        target_pose=production_route.target_pose,
        target_heading_rad=production_route.target_heading_rad,
        bay_polygon=production_route.bay_polygon,
        footprint=production_route.footprint,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=target.reference_xy,
        alignment_reference_heading_rad=target.reference_heading_rad,
        closed_loop_evidence=SimpleNamespace(),
        entry_route_selector=selector,
        evidence_validity=_validity(),
        lateral_offsets=(-1.0, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0),
        longitudinal_offsets=(0.0, 0.5, 1.0, 2.0, 3.0),
        heading_offsets_deg=(0.0, -3.0, 3.0),
        max_poses=ENTRY_STAGING_SEARCH_MAX_POSES,
        max_selector_invocations=ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
        max_scene_maneuvers=0,
        max_reachable_maneuvers=0,
        require_tracking_preview=True,
        stop_on_first=False,
        max_candidates=None,
    )
    counts = result["disposition_counts"]
    assert result["poses_checked"] == 105
    assert result["selector_invocations"] == 20
    assert result["search_bounds"]["uninvoked_pose_count"] == 85
    assert result["search_bounds"]["domain_exhausted"] is False
    assert counts.get(em.STAGING_DISPOSITION_ENTRY_SELECTOR_REJECTED) == 20
    assert counts.get(em.STAGING_DISPOSITION_ORDERED_AFTER_BUDGET) == 85
    assert result["status"] == "SEARCH_BUDGET_EXHAUSTED"
    # The 85 uninvoked poses are explicitly recorded, never called infeasible.
    uninvoked = [
        item
        for item in result["pose_dispositions"]
        if item["disposition"] == em.STAGING_DISPOSITION_ORDERED_AFTER_BUDGET
    ]
    assert len(uninvoked) == 85
    assert all(item["selector_invoked"] is False for item in uninvoked)


def test_no_robust_candidate_preserves_safe_stop_without_fallback():
    # Neither nominal nor compensated staging survives the endpoint gate:
    # selection must fail closed, exposing no plan the caller could execute.
    selector = _selector(lambda pose: 0.15)  # below unchanged 0.20 m gate
    rows = [
        _row(POSE, "A"),
        _row((-3.7, -16.19, math.radians(-90.0)), "B"),
    ]
    selection = _select(
        selector,
        rows,
        restaging_planner=_planner(),
        max_candidates=None,
        max_endpoint_selector_calls=None,
        max_compensated_candidates=2,
        stop_on_first_robust=True,
    )
    assert selection.robust is False
    assert selection.selected is None
    assert selection.robust_candidates == ()
    assert selection.status == joint.JOINT_STATUS_NOMINAL_ONLY
    assert selection.termination_reason != "robust_found"
    assert selection.stats["robust_candidates"] == 0
    assert all(not item.robust for item in selection.evaluations)
    assert all(not item.robust for item in selection.compensated_evaluations)


def test_telemetry_expired_at_entry_fails_closed_without_selector_calls():
    base = datetime(2026, 12, 15, 7, 0, 0, tzinfo=timezone.utc)
    stale = _evidence(base)
    now = base + timedelta(seconds=1800.0 + 120.0)
    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
    )
    validity = evaluate_steering_evidence_validity(
        stale, mode="live", expectation=expectation, now_utc=now
    )
    assert validity.live_eligible is False
    assert "evidence_expired" in validity.reasons
    selector = _selector(lambda pose: 0.30)
    selection = _select(
        selector,
        [_row(POSE, "A")],
        closed_loop_evidence=stale,
        evidence_expectation=expectation,
        evidence_validity=validity,
        evidence_clock=lambda: now,
    )
    assert selection.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert selection.selected is None
    assert selector.calls == []  # type: ignore[attr-defined]
    assert "evidence_expired" in selection.evidence_gate["reasons"]


def test_telemetry_expiry_during_search_discards_evidence_in_memory():
    base = datetime(2026, 12, 15, 7, 0, 0, tzinfo=timezone.utc)
    evidence = _evidence(base)
    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
    )
    # First 3 clock reads are fresh; later reads exceed the unchanged 1800 s TTL.
    state = {"calls": 0}

    def clock():
        state["calls"] += 1
        if state["calls"] <= 3:
            return base + timedelta(seconds=10.0)
        return base + timedelta(seconds=1900.0)

    selector = _selector(lambda pose: 0.30)
    selection = _select(
        selector,
        [_row(POSE, "A"), _row((-3.7, -16.19, math.radians(-90.0)), "B")],
        closed_loop_evidence=evidence,
        evidence_expectation=expectation,
        evidence_validity=None,
        evidence_clock=clock,
        stop_on_first_robust=False,
    )
    assert selection.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert selection.selected is None
    assert selection.termination_reason == "evidence_expired_during_search"
    assert selection.stats["evidence_expired_during_search"] is True
    assert selection.stats["evidence_freshness_exit"]["live_eligible"] is False


def test_stale_validity_object_in_memory_is_never_reused():
    base = datetime(2026, 12, 15, 7, 0, 0, tzinfo=timezone.utc)
    stale = _evidence(base)
    now = base + timedelta(seconds=1800.0 + 60.0)
    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
    )
    # A stale in-memory validity object claiming live_eligible=True must not
    # override the real captured_at freshness check.
    selector = _selector(lambda pose: 0.30)
    selection = _select(
        selector,
        [_row(POSE, "A")],
        closed_loop_evidence=stale,
        evidence_expectation=expectation,
        evidence_validity=_validity(live_eligible=True),
        evidence_clock=lambda: now,
    )
    assert selection.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert selection.selected is None
    assert selector.calls == []  # type: ignore[attr-defined]
    assert selection.stats["evidence_freshness_entry"]["live_eligible"] is False


def test_telemetry_fresh_evidence_passes_requalification_and_selects():
    base = datetime(2026, 12, 15, 7, 0, 0, tzinfo=timezone.utc)
    evidence = _evidence(base)
    expectation = SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
    )
    now = base + timedelta(seconds=30.0)
    selector = _selector(lambda pose: 0.30)
    selection = _select(
        selector,
        [_row(POSE, "A")],
        closed_loop_evidence=evidence,
        evidence_expectation=expectation,
        evidence_validity=None,
        evidence_clock=lambda: now,
        stop_on_first_robust=True,
    )
    assert selection.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert selection.selected is not None
    assert selection.stats["evidence_freshness_entry"]["live_eligible"] is True
    assert selection.stats["evidence_freshness_exit"]["live_eligible"] is True
    assert selector.calls  # type: ignore[attr-defined]
