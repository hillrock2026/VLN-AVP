"""CAP-SIM-LOOP-13-WP3-A-R2: Entry clearance margin and live-readiness tests.

Offline only: no CARLA, Agent-Kernel session, permit or vehicle motion.
"""

from __future__ import annotations

import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla.bidirectional_staging_discovery import (
    discover_bidirectional_staging_pose,
)
from vln.carla.dynamic_obstacle_constraint import (
    build_dynamic_obstacle_constraint,
)
from vln.carla.entry_maneuvers import (
    ENTRY_TRACKING_HEADING_ALLOWANCE_DEG,
    ENTRY_TRACKING_PREVIEW_MARGIN_M,
    SMOOTH_ARC_ADAPTIVE_FAMILY,
    SMOOTH_ARC_ADAPTIVE_MIN_CONNECTOR_M,
    SMOOTH_ARC_ADAPTIVE_SAMPLE_STEP_M,
    _tracking_preview,
    build_smooth_adaptive_arc_points,
    preview_hard_reasons_from_audit,
    smooth_adaptive_radius_ladder,
)
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_OFFLINE,
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    SteeringEvidenceExpectation,
    evaluate_entry_reachability,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_route import route_geometry_audit
from vln.carla.entry_scene import build_bay03_entry_route_selected
from vln.carla.evidence_deadline import (
    build_evidence_deadline,
    deadline_snapshot,
)
from vln.carla.parking_geometry import Footprint
from vln.carla import wp2_live_integration as wli
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = REPO_ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import cap_sim_loop_13_wp3a_r2_analysis as r2a  # noqa: E402

WP2B_RUN = (
    REPO_ROOT / "artifacts" / "cap-sim-loop-13-wp2-b" / "run-20261219T115740Z"
)
REVERSE_PROFILE_DIR = REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"

BASELINE_POSE = (-3.7, -16.19, math.radians(-95.0))
BASELINE_RADIUS = 4.95378362
OPTIMIZED_POSE = (-3.7, -16.0, math.radians(-95.0))
OPTIMIZED_RADIUS = 4.97378362
BEST_CLEARANCE_POSE = (-3.7, -16.05, math.radians(-95.0))
BEST_CLEARANCE_RADIUS = 4.94378362


def _need_real_scene():
    if not (WP2B_RUN / "live_scene_geometry_input.json").is_file():
        pytest.skip("WP2-B real scene artifact run is absent")


def _load_scene():
    _need_real_scene()
    scene = json.loads(
        (WP2B_RUN / "live_scene_geometry_input.json").read_text(
            encoding="utf-8"
        )
    )
    target_bay, footprint, obstacle_points, polygon = r2a._load_scene_input(
        scene
    )
    return scene, target_bay, footprint, obstacle_points, polygon


def _build(pose, radius, footprint, obstacle_points, polygon):
    tolerances = EntryTolerances()
    budget = EntryBudget()
    route, geometry = r2a._build_smooth_route(
        pose=pose,
        radius=radius,
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
    )
    assert route is not None and geometry is not None
    return route, geometry, tolerances, budget


def _offline_expectation():
    return SteeringEvidenceExpectation(
        vehicle_id=PRODUCTION_CLOSED_LOOP_EVIDENCE.vehicle,
        map_name=PRODUCTION_CLOSED_LOOP_EVIDENCE.map_name,
    )


def test_safety_thresholds_and_heading_allowance_unchanged():
    assert ENTRY_TRACKING_HEADING_ALLOWANCE_DEG == 16.0
    assert EntryTolerances().obstacle_clearance_m == 0.20
    assert EntryTolerances().route_deviation_m == 0.50
    assert ENTRY_TRACKING_PREVIEW_MARGIN_M == 0.10
    assert SMOOTH_ARC_ADAPTIVE_SAMPLE_STEP_M == 0.05
    assert SMOOTH_ARC_ADAPTIVE_MIN_CONNECTOR_M == 0.02
    ladder = smooth_adaptive_radius_ladder()
    assert len(ladder) == 5
    assert ladder == pytest.approx(
        (4.93378362, 4.94378362, 4.95378362, 4.96378362, 4.97378362),
        abs=1e-6,
    )


def test_baseline_r1_route_metrics_and_dense_sampling():
    scene, _tb, footprint, obstacle_points, polygon = _load_scene()
    route, geometry, tolerances, budget = _build(
        BASELINE_POSE, BASELINE_RADIUS, footprint, obstacle_points, polygon
    )
    assert len(route.obstacle_points) == 217
    assert set(route.obstacle_points) == set(obstacle_points)
    analysis = r2a._dense_analysis(
        route, BASELINE_POSE, tolerances=tolerances, budget=budget
    )
    assert analysis["nominal_route_clearance_m"] == pytest.approx(0.274)
    preview = analysis["production_preview"]
    assert preview["ok"] is True
    assert preview["min_obstacle_clearance_m"] == pytest.approx(0.203)
    assert analysis[
        "production_witness_exact_clearance_m"
    ] == pytest.approx(0.203449, abs=1e-5)
    dense = analysis["dense_independent_preview"]
    assert dense["min_clearance_m"] >= 0.20
    assert dense["min_clearance_m"] < analysis[
        "production_witness_exact_clearance_m"
    ]
    assert dense["min_clearance_m"] == pytest.approx(0.202753, abs=1e-4)
    assert abs(dense["worst"]["heading_offset_deg"]) <= 16.0

    audit = route_geometry_audit(route)
    assert audit["ok"] is True
    assert preview_hard_reasons_from_audit(
        route, audit, preview, tolerances
    ) == ()
    reach = evaluate_entry_reachability(
        route,
        closed_loop_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_validity=evaluate_steering_evidence_validity(
            PRODUCTION_CLOSED_LOOP_EVIDENCE,
            mode=EVIDENCE_MODE_OFFLINE,
            expectation=_offline_expectation(),
        ),
    )
    assert reach.overall_reachability == "FEASIBLE_CLOSED_LOOP"
    assert reach.required_steer_deg <= reach.support_envelope_deg + 1e-9

    constraint = build_dynamic_obstacle_constraint(scene)
    assert constraint is not None and constraint.trusted is True
    dynamic = constraint.check_route(
        route,
        footprint,
        required_clearance_m=float(tolerances.obstacle_clearance_m),
        scope="entry_route",
        candidate_id="r2-baseline",
    )
    assert dynamic["status"] == "CLEAR"
    assert dynamic["min_clearance_m"] >= 0.20


def test_optimized_candidate_improves_clearance_and_steering_margin():
    scene, _tb, footprint, obstacle_points, polygon = _load_scene()
    tolerances = EntryTolerances()
    budget = EntryBudget()
    baseline = r2a._candidate_record(
        label="baseline",
        candidate_id="SMOOTH_ARC_ADAPTIVE_R4.9538",
        family=SMOOTH_ARC_ADAPTIVE_FAMILY,
        pose=BASELINE_POSE,
        radius=BASELINE_RADIUS,
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
        constraint=build_dynamic_obstacle_constraint(scene),
    )
    optimized = r2a._candidate_record(
        label="optimized",
        candidate_id="SMOOTH_ARC_ADAPTIVE_R4.9738",
        family=SMOOTH_ARC_ADAPTIVE_FAMILY,
        pose=OPTIMIZED_POSE,
        radius=OPTIMIZED_RADIUS,
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
        constraint=build_dynamic_obstacle_constraint(scene),
    )
    assert optimized["audit_ok"] is True
    assert optimized["candidate_status"] == "VALIDATED"
    assert optimized["reachability"] == "FEASIBLE_CLOSED_LOOP"
    assert optimized["preview_hard_reasons"] == []
    assert optimized["tracking_preview"]["ok"] is True
    assert optimized["tracking_preview"]["min_obstacle_clearance_m"] >= 0.20
    assert (
        optimized["tracking_preview"]["min_obstacle_clearance_m"]
        > baseline["tracking_preview"]["min_obstacle_clearance_m"]
    )
    assert optimized["steering_margin_deg"] > baseline["steering_margin_deg"]
    assert optimized["dense_independent_preview"]["min_clearance_m"] >= 0.20
    assert optimized["dynamic_actor_check"]["status"] == "CLEAR"

    # The absolute best preview clearance found in directed search trades
    # steering margin for clearance; it is reported, not hidden.
    best_clearance = r2a._candidate_record(
        label="best-clearance",
        candidate_id="SMOOTH_ARC_ADAPTIVE_R4.9438",
        family=SMOOTH_ARC_ADAPTIVE_FAMILY,
        pose=BEST_CLEARANCE_POSE,
        radius=BEST_CLEARANCE_RADIUS,
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
        constraint=build_dynamic_obstacle_constraint(scene),
    )
    assert best_clearance["tracking_preview"][
        "min_obstacle_clearance_m"
    ] >= 0.20
    assert best_clearance["tracking_preview"][
        "min_obstacle_clearance_m"
    ] >= optimized["tracking_preview"]["min_obstacle_clearance_m"]
    assert best_clearance["steering_margin_deg"] < optimized[
        "steering_margin_deg"
    ]
    assert best_clearance["dense_independent_preview"][
        "min_clearance_m"
    ] >= 0.20


def test_terminal_pose_corner_sweep_is_the_geometry_limit():
    _scene, _tb, footprint, obstacle_points, _polygon = _load_scene()
    exact, worst = r2a._exact_clearance(
        footprint,
        obstacle_points,
        -9.5,
        -21.3,
        math.pi + math.radians(16.0),
    )
    assert exact < 0.03
    assert worst == [-7.4, -19.7]
    nominal, _w = r2a._exact_clearance(
        footprint, obstacle_points, -9.5, -21.3, math.pi
    )
    assert nominal == pytest.approx(0.66, abs=0.02)


def test_authoritative_selector_selects_optimized_route_offline(monkeypatch):
    scene, _tb, footprint, obstacle_points, _polygon = _load_scene()
    tolerances = EntryTolerances()
    budget = EntryBudget()
    monkeypatch.setattr(em, "_arc_insertion_candidates", lambda **kw: [])
    monkeypatch.setattr(em, "_tangent_insertion_candidates", lambda **kw: [])
    monkeypatch.setattr(em, "_scene_family_candidates", lambda **kw: [])
    monkeypatch.setattr(em, "_scene_reachable_candidates", lambda **kw: [])
    monkeypatch.setattr(
        em, "_evidence_conditioned_candidates", lambda **kw: []
    )
    route, audit = build_bay03_entry_route_selected(
        task_id="wp3a-r2-selector",
        actual_pose=OPTIMIZED_POSE,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        recover_from_rejection=True,
        recovery_evidence_mode=EVIDENCE_MODE_OFFLINE,
        recovery_evidence_expectation=_offline_expectation(),
        include_alignment_replan=False,
    )
    selection = audit["candidate_selection"]
    assert selection["status"] == "SELECTED"
    assert selection["selected_candidate_id"] == (
        "SMOOTH_ARC_ADAPTIVE_R4.9738"
    )
    selected = selection["selected"]
    assert selected["family"] == SMOOTH_ARC_ADAPTIVE_FAMILY
    assert selected["route_hash"] == route.route_hash
    assert audit["ok"] is True
    assert audit["execution_ready"] is True
    assert audit["reasons"] == []
    assert audit["reachability"]["overall_reachability"] == (
        "FEASIBLE_CLOSED_LOOP"
    )
    validity = audit["reachability"]["evidence_validity"]
    assert validity["mode"] == "offline"
    assert validity["valid"] is True
    assert validity["live_eligible"] is False
    preview = audit["tracking_preview"]
    assert preview["ok"] is True
    assert preview["min_obstacle_clearance_m"] == pytest.approx(0.208)
    assert preview_hard_reasons_from_audit(
        route, route_geometry_audit(route), preview, tolerances
    ) == ()
    states = {
        item["candidate_id"]: item
        for item in selection["candidate_states"]
    }
    assert states["SMOOTH_ARC_ADAPTIVE_R4.9738"]["state"] == (
        "FEASIBLE"
    )
    assert states["SMOOTH_ARC_ADAPTIVE_R4.9338"]["state"] != "FEASIBLE"


def test_live_mode_stale_evidence_blocks_selector():
    scene, _tb, _footprint, _obstacles, _polygon = _load_scene()
    now = datetime.now(timezone.utc)
    expectation = _offline_expectation()
    result = wli.run_live_wp2_r2_staging_planning(
        task_id="wp3a-r2-live-stale",
        scene_input=scene,
        now_utc=now,
        forward_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_expectation=expectation,
        reverse_profile_path=str(REVERSE_PROFILE_DIR),
        max_generated_per_pose=4,
        max_evaluated_per_pose=2,
        max_poses=1,
        max_selector_invocations=1,
        allow_offline_evidence=False,
    )
    assert result["status"] == "UNKNOWN"
    assert result["decision"] == "SAFE_STOP"
    assert result["termination_reason"] == "evidence_not_live_eligible"
    assert result["forward_evidence"]["live_eligible"] is False
    assert "evidence_expired" in result["forward_evidence"]["validity"][
        "reasons"
    ]
    assert result["entry_route_selector"]["invocation_count"] == 0
    assert result["reverse_profile"]["live_eligible"] is False


def test_expired_evidence_deadline_safe_stops_before_selector_work():
    scene, _tb, footprint, _obstacles, polygon = _load_scene()
    now = datetime.now(timezone.utc)
    live = evaluate_steering_evidence_validity(
        PRODUCTION_CLOSED_LOOP_EVIDENCE,
        mode="live",
        now_utc=now,
        expectation=_offline_expectation(),
    )
    deadline = build_evidence_deadline(
        validity=live, evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE
    )
    assert deadline_snapshot(deadline, now)["expired"] is True
    live_fixture = SimpleNamespace(
        live_eligible=True,
        valid=True,
        reasons=(),
        mode="live",
        to_metadata=lambda: {
            "mode": "live",
            "valid": True,
            "live_eligible": True,
            "reasons": [],
        },
    )
    calls = []
    result = discover_bidirectional_staging_pose(
        task_id="wp3a-r2-expired-deadline",
        current_pose=(-4.2, -11.7, -math.pi / 2.0),
        production_route=None,
        entry_xy=(-4.0, -17.74),
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        bay_polygon=polygon,
        footprint=footprint,
        obstacle_points=(),
        closed_loop_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_validity=live_fixture,
        entry_route_selector=lambda **kwargs: calls.append(kwargs) or (None, {}),
        evidence_deadline=deadline,
        evidence_clock=lambda: now,
        allow_offline_evidence=False,
    )
    assert result["status"] == "UNKNOWN"
    assert result["decision"] == "SAFE_STOP"
    assert result["reasons"] == [
        "evidence_expired_before_bidirectional_staging_search"
    ]
    assert result["candidates"] == []
    assert calls == []
