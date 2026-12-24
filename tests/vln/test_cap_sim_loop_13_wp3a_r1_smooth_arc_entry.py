"""CAP-SIM-LOOP-13-WP3-A-R1: smooth adaptive Entry route tests.

Offline only: no CARLA, Agent-Kernel session, permit or vehicle motion.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import bidirectional_staging_discovery as bsd
from vln.carla import entry_maneuvers as em
from vln.carla.dynamic_obstacle_constraint import build_dynamic_obstacle_constraint
from vln.carla.entry_maneuvers import (
    ENTRY_CANDIDATE_STATE_FEASIBLE,
    ENTRY_CANDIDATE_STATE_INFEASIBLE,
    ENTRY_TRACKING_HEADING_ALLOWANCE_DEG,
    SMOOTH_ARC_ADAPTIVE_FAMILY,
    SMOOTH_ARC_ADAPTIVE_MIN_CONNECTOR_M,
    SMOOTH_ARC_ADAPTIVE_SAMPLE_STEP_M,
    _smooth_adaptive_precheck,
    _tracking_preview,
    build_entry_route_from_points,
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
from vln.carla.entry_scene import (
    build_bay03_entry_route,
    build_bay03_entry_route_selected,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.underground_carpark_parking import (
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
WP2B_RUN = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-wp2-b"
    / "run-20261219T115740Z"
)
WINNING_POSE = (-3.7, -16.19, math.radians(-95.0))
NOMINAL_POSE = (-4.0, -17.19, -math.pi / 2.0)
CURRENT_EGO_POSE = (-4.2, -11.7, -math.pi / 2.0)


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
    target_bay = scene["target_bay"]
    footprint_meta = target_bay["footprint"]
    footprint = Footprint(
        half_length=float(footprint_meta["half_length_m"]),
        half_width=float(footprint_meta["half_width_m"]),
        front_margin=float(footprint_meta.get("front_margin_m", 0.3)),
    )
    obstacle_points = tuple(
        (float(point[0]), float(point[1]))
        for point in scene["obstacle_points"]
    )
    polygon = tuple(
        (float(point[0]), float(point[1]))
        for point in target_bay["bay_polygon"]
    )
    return scene, footprint, obstacle_points, polygon


def _offline_expectation() -> SteeringEvidenceExpectation:
    return SteeringEvidenceExpectation(
        vehicle_id=PRODUCTION_CLOSED_LOOP_EVIDENCE.vehicle,
        map_name=PRODUCTION_CLOSED_LOOP_EVIDENCE.map_name,
    )


def _smooth_route(
    *,
    start_pose,
    radius_m,
    footprint,
    obstacle_points,
    polygon,
    tolerances,
    budget,
):
    production_route, _audit = build_bay03_entry_route(
        task_id="wp3a-r1-test",
        actual_pose=tuple(float(v) for v in start_pose),
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )
    geometry = build_smooth_adaptive_arc_points(
        start_pose=start_pose,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        radius_m=radius_m,
    )
    assert geometry is not None
    route = build_entry_route_from_points(
        task_id="wp3a-r1-test",
        bay_id=production_route.bay_id,
        slot_node_id=production_route.slot_node_id,
        approach_node_id=production_route.approach_node_id,
        start_pose=start_pose,
        points=geometry["points"],
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=polygon,
        footprint=footprint,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        source="wp3a-r1-test smooth adaptive arc",
    )
    return route, geometry


def test_smooth_adaptive_winning_route_passes_full_gate_chain():
    scene, footprint, obstacle_points, polygon = _load_scene()
    tolerances = EntryTolerances()
    budget = EntryBudget()
    assert ENTRY_TRACKING_HEADING_ALLOWANCE_DEG == 16.0
    assert tolerances.obstacle_clearance_m == 0.20
    assert SMOOTH_ARC_ADAPTIVE_SAMPLE_STEP_M == 0.05
    assert SMOOTH_ARC_ADAPTIVE_MIN_CONNECTOR_M == 0.02

    ladder = smooth_adaptive_radius_ladder()
    assert len(ladder) == 5
    assert ladder[0] == pytest.approx(4.93378362, abs=1e-6)
    assert ladder[2] == pytest.approx(4.95378362, abs=1e-6)
    assert all(
        ladder[index] < ladder[index + 1]
        for index in range(len(ladder) - 1)
    )

    winning_radius = ladder[2]
    route, geometry = _smooth_route(
        start_pose=WINNING_POSE,
        radius_m=winning_radius,
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
    )
    assert geometry["connector_m"] == pytest.approx(0.156216, abs=1e-6)
    assert geometry["final_straight_m"] == pytest.approx(0.846216, abs=1e-6)
    assert geometry["sample_step_m"] == 0.05
    assert geometry["start_heading_error_deg"] == pytest.approx(5.0, abs=1e-6)

    audit = route_geometry_audit(route)
    assert audit["ok"] is True
    assert audit["reasons"] == []
    assert audit["terminal_footprint_inside_bay"] is True
    assert audit["terminal_boundary_clearance_m"] >= 0.10
    assert audit["min_obstacle_clearance_m"] >= 0.20
    turn = audit["turn"]
    assert turn["kinematically_feasible"] is True
    assert turn["max_required_steer_deg"] <= 40.5 + 1e-9
    assert audit["min_curvature_radius_m"] >= 3.0
    assert audit["max_tangent_discontinuity_deg"] <= 1.0

    validity = evaluate_steering_evidence_validity(
        PRODUCTION_CLOSED_LOOP_EVIDENCE,
        mode=EVIDENCE_MODE_OFFLINE,
        expectation=_offline_expectation(),
    )
    assert validity.valid is True
    assert validity.live_eligible is False
    reachability = evaluate_entry_reachability(
        route,
        closed_loop_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_validity=validity,
    )
    assert reachability.overall_reachability == "FEASIBLE_CLOSED_LOOP"
    assert reachability.execution_ready is True
    assert reachability.required_steer_deg <= (
        reachability.support_envelope_deg + 1e-9
    )

    preview = _tracking_preview(
        route, WINNING_POSE, tolerances=tolerances, budget=budget
    )
    assert preview["ok"] is True
    assert preview["reached_route_end"] is True
    assert preview["min_obstacle_clearance_m"] >= 0.20
    assert preview_hard_reasons_from_audit(
        route, audit, preview, tolerances
    ) == ()
    worst = preview["worst_obstacle_pose"]
    assert abs(worst["heading_offset_deg"]) == 16.0
    assert worst["heading_offset_deg"] == pytest.approx(-16.0)
    assert worst["obstacle"] == [-7.0, -19.7]
    assert preview["max_wall_penetration_m"] < 0.75
    assert preview["max_cross_track_m"] < 0.40

    constraint = build_dynamic_obstacle_constraint(scene)
    assert constraint is not None and constraint.trusted is True
    dynamic_check = constraint.check_route(
        route,
        footprint,
        required_clearance_m=float(tolerances.obstacle_clearance_m),
        scope="entry_route",
        candidate_id="wp3a-r1-test",
    )
    assert dynamic_check["status"] == "CLEAR"
    assert dynamic_check["min_clearance_m"] >= 0.20

    # A larger radius is NOT silently accepted: the unchanged 0.20 m preview
    # clearance hard gate still rejects it (0.197 < 0.20).
    larger_route, _ = _smooth_route(
        start_pose=WINNING_POSE,
        radius_m=ladder[3],
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
    )
    larger_audit = route_geometry_audit(larger_route)
    larger_preview = _tracking_preview(
        larger_route, WINNING_POSE, tolerances=tolerances, budget=budget
    )
    larger_reasons = preview_hard_reasons_from_audit(
        larger_route, larger_audit, larger_preview, tolerances
    )
    assert any(
        reason.startswith("preview_obstacle_clearance:0.197<0.2")
        for reason in larger_reasons
    )


def test_smooth_adaptive_precheck_separates_winning_and_nominal_poses():
    _scene, footprint, obstacle_points, polygon = _load_scene()
    tolerances = EntryTolerances()
    budget = EntryBudget()

    def precheck(pose):
        return _smooth_adaptive_precheck(
            start_pose=pose,
            target_pose=PARKING_SLOT_XY,
            target_heading_rad=PARKING_SLOT_HEADING_RAD,
            bay_polygon=polygon,
            footprint=footprint,
            obstacle_points=obstacle_points,
            tolerances=tolerances,
            budget=budget,
        )

    winning = precheck(WINNING_POSE)
    assert winning["feasible"] is True
    assert winning["reasons"] == []
    assert winning["start_heading_error_deg"] == pytest.approx(5.0)
    assert winning["sampled_obstacle_clearance_m"] >= 0.20
    assert winning["radius_m"] == pytest.approx(4.95378362)

    nominal = precheck(NOMINAL_POSE)
    assert nominal["feasible"] is False
    assert "adaptive_arc_geometry_unreachable" in nominal["reasons"]

    invalid_heading = precheck((-3.7, -16.19, math.radians(-100.0)))
    assert invalid_heading["feasible"] is False
    assert "adaptive_arc_geometry_unreachable" in invalid_heading["reasons"]

    # Even the right x position and heading with zero lateral offset fails the
    # obstacle-clearance precheck when the connector geometry pinches the turn.
    tight = precheck((-4.0, -16.19, math.radians(-95.0)))
    assert tight["feasible"] is False
    assert "precheck_obstacle_clearance" in tight["reasons"]


def test_smooth_adaptive_geometry_rejects_incompatible_starts():
    target_pose = PARKING_SLOT_XY
    heading = PARKING_SLOT_HEADING_RAD
    radius = smooth_adaptive_radius_ladder()[2]

    heading_bad = build_smooth_adaptive_arc_points(
        start_pose=(-3.7, -16.19, math.radians(-100.0)),
        target_pose=target_pose,
        target_heading_rad=heading,
        radius_m=radius,
    )
    assert heading_bad is None

    too_close = build_smooth_adaptive_arc_points(
        start_pose=(-8.7, -19.851, math.radians(-90.0)),
        target_pose=target_pose,
        target_heading_rad=heading,
        radius_m=radius,
    )
    assert too_close is None


def test_discovery_prioritizes_adaptive_precheck_before_max_poses(
    monkeypatch,
):
    _scene, footprint, obstacle_points, polygon = _load_scene()
    tolerances = EntryTolerances()
    budget = EntryBudget()
    production_route, _audit = build_bay03_entry_route(
        task_id="wp3a-r1-order",
        actual_pose=CURRENT_EGO_POSE,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
    )
    poses = [NOMINAL_POSE, WINNING_POSE]
    monkeypatch.setattr(
        bsd,
        "_generate_pose_records",
        lambda **kwargs: [
            {
                "pose": tuple(pose),
                "pose_meta": bsd._pose_meta(pose),
                "staging_family": "manual",
            }
            for pose in poses
        ],
    )
    calls: list[tuple[float, ...]] = []

    def qualification(**kwargs):
        pose = tuple(float(v) for v in kwargs["start_pose"])
        calls.append(pose)
        return SimpleNamespace(
            ok=False,
            reasons=("entry_route_not_execution_ready",),
            pose=pose,
            route=SimpleNamespace(points=production_route.points),
            audit={},
            selected=None,
            candidate_id=None,
            family=None,
            required_steer_deg=40.121,
            required_command=0.89158,
            support_envelope_deg=31.301802,
            overall_reachability="INFEASIBLE",
            execution_ready=False,
            min_obstacle_clearance_m=1.0,
            route_length_m=8.0,
            start_offset_m=0.0,
            start_heading_error_deg=0.0,
            tracking_preview={"ok": True, "max_cross_track_m": 0.05},
        )

    validity = SimpleNamespace(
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
    evidence = SimpleNamespace(
        source_id="wp3a-r1-order-fixture",
        captured_at="2026-12-19T12:00:00+00:00",
        support_envelope_deg=31.301802,
    )
    result = bsd.discover_bidirectional_staging_pose(
        task_id="wp3a-r1-order",
        current_pose=CURRENT_EGO_POSE,
        production_route=production_route,
        entry_xy=(PARKING_SLOT_XY[0] + 5.5, PARKING_SLOT_XY[1] + 3.56),
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=polygon,
        footprint=footprint,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        boundary_clearance_m=0.10,
        closed_loop_evidence=evidence,
        evidence_validity=validity,
        entry_route_selector=lambda **kwargs: (production_route, {}),
        entry_qualification_fn=qualification,
        reverse_profile=None,
        allow_offline_evidence=True,
        obstacle_geometry_source="wp3a_r1_test",
        max_generated_per_pose=4,
        max_evaluated_per_pose=2,
        max_poses=1,
        require_tracking_preview=False,
    )
    assert len(result["pose_dispositions"]) == 1
    disposition = result["pose_dispositions"][0]
    assert disposition["pose"]["x"] == pytest.approx(WINNING_POSE[0])
    assert disposition["pose"]["y"] == pytest.approx(WINNING_POSE[1])
    assert disposition["pose"]["yaw_deg"] == pytest.approx(
        math.degrees(WINNING_POSE[2]), abs=1e-3
    )
    adaptive = disposition["adaptive_entry_precheck"]
    assert adaptive is not None and adaptive["feasible"] is True
    assert calls and calls[0][0] == pytest.approx(WINNING_POSE[0])
    assert calls[0][1] == pytest.approx(WINNING_POSE[1])


def test_authoritative_selector_selects_smooth_adaptive_route_offline(
    monkeypatch,
):
    scene, footprint, obstacle_points, _polygon = _load_scene()
    tolerances = EntryTolerances()
    budget = EntryBudget()
    # Keep the test fast by removing the unrelated heavy families while the
    # new family and every production validator stay untouched.
    monkeypatch.setattr(em, "_arc_insertion_candidates", lambda **kw: [])
    monkeypatch.setattr(em, "_tangent_insertion_candidates", lambda **kw: [])
    monkeypatch.setattr(em, "_scene_family_candidates", lambda **kw: [])
    monkeypatch.setattr(em, "_scene_reachable_candidates", lambda **kw: [])
    monkeypatch.setattr(
        em, "_evidence_conditioned_candidates", lambda **kw: []
    )
    route, audit = build_bay03_entry_route_selected(
        task_id="wp3a-r1-selector",
        actual_pose=WINNING_POSE,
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
        "SMOOTH_ARC_ADAPTIVE_R4.9538"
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
    assert audit["reachability"]["evidence_validity"]["mode"] == "offline"
    assert audit["reachability"]["evidence_validity"]["valid"] is True
    assert audit["reachability"]["evidence_validity"]["live_eligible"] is False
    assert audit["min_obstacle_clearance_m"] >= 0.20
    preview = audit["tracking_preview"]
    assert preview["ok"] is True
    assert preview["min_obstacle_clearance_m"] >= 0.20
    assert preview["min_obstacle_clearance_m"] == pytest.approx(0.203)
    assert abs(preview["worst_obstacle_pose"]["heading_offset_deg"]) == 16.0
    assert preview["max_wall_penetration_m"] < 0.75
    assert "smooth radius-adaptive arc entry" in audit["returned_route_source"]
    assert "R=4.9538" in audit["returned_route_source"]

    candidate_ids = [
        item["candidate_id"] for item in selection["candidates"]
    ]
    assert candidate_ids[0] == "PRODUCTION_ROUTE"
    assert "SMOOTH_ARC_ADAPTIVE_R4.9338" in candidate_ids
    assert "SMOOTH_ARC_ADAPTIVE_R4.9638" in candidate_ids
    # The larger-radius candidates are previewed and hard-rejected by the
    # unchanged 0.20 m clearance gate, never silently selected.
    states = {
        item["candidate_id"]: item for item in selection["candidate_states"]
    }
    assert states["SMOOTH_ARC_ADAPTIVE_R4.9738"]["state"] == (
        ENTRY_CANDIDATE_STATE_INFEASIBLE
    )
    assert states["SMOOTH_ARC_ADAPTIVE_R4.9538"]["state"] == (
        ENTRY_CANDIDATE_STATE_FEASIBLE
    )
    assert selection["selected_candidate_id"] != "SMOOTH_ARC_ADAPTIVE_R4.9738"

    constraint = build_dynamic_obstacle_constraint(scene)
    dynamic_check = constraint.check_route(
        route,
        footprint,
        required_clearance_m=float(tolerances.obstacle_clearance_m),
        scope="entry_route",
        candidate_id="wp3a-r1-selector",
    )
    assert dynamic_check["status"] == "CLEAR"
    assert dynamic_check["min_clearance_m"] >= 0.20
