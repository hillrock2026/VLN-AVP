"""CAP-18.03-08-20 WP1: execution-robust staging + joint Entry feasibility.

The nominal staging pose is only the first half of the decision. These tests
cover the post-Restaging endpoint perturbations that run-03 exposed: the Entry
route must be rebuilt and re-qualified by the production selector at every
perturbed endpoint, and a bounded / infeasible search must never be reported
as global scene infeasibility.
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
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.entry_maneuvers import (
    ENTRY_MAX_START_HEADING_ERROR_DEG,
    ENTRY_TRACKING_HEADING_ALLOWANCE_DEG,
    ENTRY_TRACKING_PREVIEW_MARGIN_M,
    ProductionEntryQualification,
    find_executable_entry_staging_pose,
    qualify_production_entry_route,
)
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
)
from vln.carla.entry_scene import (
    BAY03_POLYGON,
    select_profile_entry_route,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    _ENDPOINT_HEADING_TOL_DEG,
    _ENDPOINT_POSITION_TOL_M,
)
from vln.carla.route_control import MAX_STEER_EFF
from vln.carla.target_profiles import require_target_profile
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
POSE = (-4.0, -16.19, math.radians(-87.0))
CURRENT = (-4.0633, -17.1743, math.radians(-89.7112))
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))


# --------------------------------------------------------------------------- #
# Fakes (production-selector interface, no CARLA / no real search)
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


def _fake_audit(*, clearance=0.30, selected=True):
    status = "SELECTED" if selected else "INFEASIBLE"
    return {
        "ok": True if selected else False,
        "candidate_selection": {
            "status": status,
            "selected": (
                {"candidate_id": "FAKE_CANDIDATE", "family": "FAKE"} if selected else None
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


def _pose_key(pose):
    return (round(pose[0], 4), round(pose[1], 4), round(pose[2], 6))


def _selector(clearance_for):
    """Fake selector: clearance supplied per pose; records every call."""

    calls: list[tuple[float, float, float]] = []

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        calls.append(pose)
        clearance = float(clearance_for(pose))
        selected = clearance >= EntryTolerances().obstacle_clearance_m
        return _fake_route(pose), _fake_audit(clearance=clearance, selected=selected)

    return selector, calls


def _planner(
    *,
    position_error=0.01,
    heading_error_deg=2.7112,
    ok=True,
    predicted_endpoint_pose=None,
):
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
        predicted_endpoint_pose=predicted_endpoint_pose,
    )
    plan = SimpleNamespace(
        ok=ok, status="FEASIBLE" if ok else "INFEASIBLE", reasons=(), selected=selected
    )

    def planner(**kwargs):  # noqa: A001 - test double
        return plan

    return planner


def _measured_provenance():
    return {
        "source": "run-03 measured restaging endpoint",
        "captured_at": datetime.now(timezone.utc).isoformat(),
    }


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


def _nominal(ok=True, route_hash="nominal-route", pose=POSE):
    return joint.NominalEntryEvidence(
        ok=ok,
        pose=pose,
        candidate_id="FAKE_CANDIDATE" if ok else None,
        family="FAKE",
        route_hash=route_hash,
        route_length_m=8.5,
        preview_clearance_m=0.223,
        route_clearance_m=0.45,
        required_steer_deg=31.7,
        steer_margin_deg=13.3,
        margins={"steer_margin_deg": 13.3},
    )


def _joint(selector, **kwargs):
    base = dict(
        task_id="cap18-03-08-20",
        nominal=_nominal(),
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
    )
    base.update(kwargs)
    return joint.evaluate_joint_candidate(**base)


# --------------------------------------------------------------------------- #
# 1. Nominal PASS but disturbed endpoint FAIL -> NOMINAL_ONLY
# --------------------------------------------------------------------------- #
def test_nominal_pass_disturbed_endpoint_fail_is_nominal_only():
    selector, _ = _selector(lambda pose: 0.30 if _pose_key(pose) == _pose_key(POSE) else 0.15)
    scenarios = [
        joint.EndpointScenario(
            "bounded_heading", joint.EndpointError(0.0, 0.0, 1.0),
            joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
        )
    ]
    result = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=scenarios,
        restaging_planner=_planner(),
    )
    assert result.status == joint.JOINT_STATUS_NOMINAL_ONLY
    assert result.endpoints[0].ok is False


# --------------------------------------------------------------------------- #
# 2. Nominal clearance ok, measured-pose clearance not
#    -> ENTRY_INFEASIBLE_AFTER_EXECUTION
# --------------------------------------------------------------------------- #
def test_measured_endpoint_clearance_drop_is_entry_infeasible_after_execution():
    measured = (POSE[0], POSE[1] + 0.0777, math.radians(-87.929))

    def clearance_for(pose):
        return 0.223 if _pose_key(pose) == _pose_key(POSE) else 0.159

    selector, _ = _selector(clearance_for)
    result = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=(),
        measured_endpoint_pose=measured,
        measured_endpoint_provenance=_measured_provenance(),
        restaging_planner=_planner(),
    )
    assert result.status == joint.JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
    assert result.endpoints[0].scenario.evidence_grade == joint.ENDPOINT_EVIDENCE_REAL_OBSERVED
    assert result.endpoints[0].preview_clearance_m == pytest.approx(0.159)


# --------------------------------------------------------------------------- #
# 2b. Plan predicted endpoint is mandatory and evaluated before observed
# --------------------------------------------------------------------------- #
def test_plan_predicted_endpoint_is_mandatory_and_fails_first():
    predicted = (POSE[0], POSE[1], POSE[2] - math.radians(2.7112))

    def clearance_for(pose):
        # Only the ideal goal passes; the plan's predicted endpoint fails.
        return 0.223 if _pose_key(pose) == _pose_key(POSE) else 0.150

    selector, _ = _selector(clearance_for)
    result = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=[
            joint.EndpointScenario(
                "zero", joint.EndpointError(0.0, 0.0, 0.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        restaging_planner=_planner(predicted_endpoint_pose=predicted),
    )
    assert result.status == joint.JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE
    assert result.endpoints[0].scenario.label == "plan_predicted_endpoint"
    assert result.endpoints[0].ok is False
    assert result.metrics["plan_predicted_endpoint_entry_ok"] is False
    assert result.metrics["plan_predicted_heading_error_deg"] == pytest.approx(-2.7112, abs=1e-3)
    # Fail-fast: the passing zero scenario is never reached.
    assert result.selector_calls == 1


def test_plan_predicted_endpoint_aligned_is_robust():
    selector, _ = _selector(lambda pose: 0.223)
    result = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=[
            joint.EndpointScenario(
                "zero", joint.EndpointError(0.0, 0.0, 0.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        restaging_planner=_planner(predicted_endpoint_pose=POSE),
    )
    assert result.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert result.metrics["plan_predicted_endpoint_entry_ok"] is True


# --------------------------------------------------------------------------- #
# 2c. Measured endpoint requires strict provenance to be REAL_OBSERVED
# --------------------------------------------------------------------------- #
def test_measured_endpoint_requires_provenance():
    measured = (POSE[0], POSE[1] + 0.0777, math.radians(-87.929))

    def clearance_for(pose):
        return 0.223 if _pose_key(pose) == _pose_key(POSE) else 0.159

    selector, _ = _selector(clearance_for)
    missing = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=[
            joint.EndpointScenario(
                "zero", joint.EndpointError(0.0, 0.0, 0.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        measured_endpoint_pose=measured,
        measured_endpoint_provenance=None,
        restaging_planner=_planner(),
    )
    # Without provenance the measured endpoint is not upgraded to REAL_OBSERVED.
    assert missing.metrics["measured_endpoint_used"] is False
    assert missing.metrics["measured_endpoint_rejection"] == (
        "measured_endpoint_provenance_missing"
    )
    assert all(
        endpoint.scenario.label != "observed_measured_pose"
        for endpoint in missing.endpoints
    )

    selector2, _ = _selector(clearance_for)
    with_provenance = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector2,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=[],
        measured_endpoint_pose=measured,
        measured_endpoint_provenance=_measured_provenance(),
        restaging_planner=_planner(),
    )
    assert with_provenance.metrics["measured_endpoint_used"] is True
    assert with_provenance.status == joint.JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION


# --------------------------------------------------------------------------- #
# 3. Position error ok, heading perturbation alone makes Entry infeasible
# --------------------------------------------------------------------------- #
def test_heading_perturbation_alone_breaks_clearance():
    def clearance_for(pose):
        # Only a heading change (not an in-plane translation) is harmful here.
        yaw_err = abs(math.degrees(pose[2] - POSE[2]))
        return 0.30 if yaw_err < 0.25 else 0.15

    selector, _ = _selector(clearance_for)
    scenarios = [
        joint.EndpointScenario(
            "position_only_ok", joint.EndpointError(0.0777, 0.0, 0.0),
            joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
        ),
        joint.EndpointScenario(
            "heading_only_bad", joint.EndpointError(0.0, 0.0, 0.929),
            joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
        ),
    ]
    result = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=scenarios,
        restaging_planner=_planner(),
    )
    by_label = {item.scenario.label: item for item in result.endpoints}
    assert by_label["position_only_ok"].ok is True
    assert by_label["heading_only_bad"].ok is False
    assert result.status == joint.JOINT_STATUS_NOMINAL_ONLY


# --------------------------------------------------------------------------- #
# 4. Restaging route feasible but its own endpoint robustness fails
# --------------------------------------------------------------------------- #
def test_feasible_restaging_with_bad_planned_endpoint_is_robustness_failed():
    selector, calls = _selector(lambda pose: 0.30)
    result = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=[
            joint.EndpointScenario(
                "zero", joint.EndpointError(0.0, 0.0, 0.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        planned_endpoint_heading_limit_deg=5.0,
        restaging_planner=_planner(heading_error_deg=6.0),
    )
    assert result.status == joint.JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED
    assert calls == []  # rejected before any expensive Entry selector call


# --------------------------------------------------------------------------- #
# 5 & 6. Disturbed endpoints rebuild the Entry route; nominal never reused
# --------------------------------------------------------------------------- #
def test_every_disturbed_endpoint_rebuilds_entry_route_without_reuse():
    selector, calls = _selector(lambda pose: 0.30)
    scenarios = [
        joint.EndpointScenario(
            f"perturb_{index}",
            joint.EndpointError(0.02 * (index + 1), 0.01 * (index + 1), 0.2 * (index + 1)),
            joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
        )
        for index in range(3)
    ]
    result = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(route_hash="nominal-route"),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=scenarios,
        restaging_planner=_planner(),
    )
    # One selector call per disturbed endpoint, at the perturbed pose.
    assert len(calls) == len(scenarios)
    for scenario, pose in zip(scenarios, calls):
        expected = joint.perturb_pose(POSE, scenario.error)
        assert _pose_key(pose) == _pose_key(expected)
    route_hashes = {item.route_hash for item in result.endpoints}
    assert "nominal-route" not in route_hashes
    assert len(route_hashes) == len(scenarios)


# --------------------------------------------------------------------------- #
# 7. Cheap prioritization may reorder but must never veto a candidate
# --------------------------------------------------------------------------- #
def _route_for_search(pose):
    x, y, yaw = pose
    forward = (math.cos(yaw), math.sin(yaw))
    points = [(x, y)] + [
        (x + forward[0] * step, y + forward[1] * step) for step in (1.0, 2.0, 3.0)
    ]
    return SimpleNamespace(
        points=tuple(points),
        target_pose=points[-1],
        target_heading_rad=yaw,
        length_m=3.0,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        route_hash=f"route-{x:.4f}",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        segments=(),
    )


def test_cheap_priority_cannot_veto_an_unevaluated_pose(monkeypatch):
    stats = {"screens": 0}

    def fake_screen(**kwargs):
        stats["screens"] += 1
        return {
            "generation_error": None,
            "validated_count": 1,
            "ready": True,
            "best": {
                "candidate_id": "CHEAP",
                "margins": {
                    "preview_clearance_margin_m": 0.1,
                    "preview_cross_track_margin_m": 0.4,
                    "route_clearance_margin_m": 0.2,
                    "steer_margin_deg": 10.0,
                },
            },
            "gap": None,
            "reasons": [],
        }

    invoked = []

    def fake_qualify(**kwargs):
        invoked.append(tuple(kwargs["start_pose"]))
        return ProductionEntryQualification(
            ok=True,
            reasons=(),
            pose=tuple(kwargs["start_pose"]),
            candidate_id="FAKE_CANDIDATE",
            family="FAKE",
            required_steer_deg=26.6,
            overall_reachability="FEASIBLE_CLOSED_LOOP",
            execution_ready=True,
            min_obstacle_clearance_m=0.45,
            route_length_m=3.0,
            tracking_preview={"min_obstacle_clearance_m": 0.4, "ok": True},
            margins={"preview_clearance_margin_m": 0.2},
        )

    monkeypatch.setattr(em, "_screen_staging_pose", fake_screen)
    monkeypatch.setattr(em, "qualify_production_entry_route", fake_qualify)

    # The first pose is aggressively deprioritized; it must still be invoked
    # within budget because the cheap screen cannot prove a hard violation.
    def priority(pose):
        return (1e9,) if pose[1] > -16.5 else (0.0,)

    result = find_executable_entry_staging_pose(
        task_id="t",
        current_pose=(-4.0, -17.19, math.radians(-90.0)),
        production_route=_route_for_search((-4.0, -17.19, math.radians(-90.0))),
        entry_xy=(-4.0, -17.74),
        target_pose=(-9.5, -21.14),
        target_heading_rad=math.radians(-90.0),
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=(-4.0, -17.19),
        alignment_reference_heading_rad=math.radians(-90.0),
        closed_loop_evidence=SimpleNamespace(),
        entry_route_selector=lambda **kwargs: _fake_route(kwargs["actual_pose"]),
        evidence_validity=_validity(),
        lateral_offsets=(0.0,),
        longitudinal_offsets=(0.0, 1.0),
        heading_offsets_deg=(0.0,),
        max_poses=2,
        max_selector_invocations=2,
        max_candidates=None,
        pose_priority=priority,
    )
    assert stats["screens"] == 2
    assert len(invoked) == 2  # neither pose was vetoed by the cheap priority


def test_cheap_restaging_priority_is_analytic_and_prefers_straight_behind():
    priority = joint.make_cheap_restaging_priority(current_pose=(0.0, 0.0, 0.0))
    straight_behind = priority((-1.0, 0.0, 0.0))
    off_axis = priority((1.0, 0.0, math.radians(30.0)))
    assert straight_behind[0] == 0.0
    assert off_axis[0] == 1.0
    assert straight_behind < off_axis


# --------------------------------------------------------------------------- #
# 8. Budget exhaustion is never reported as global infeasibility
# --------------------------------------------------------------------------- #
def _candidate_row(pose=POSE, candidate_id="FAKE_CANDIDATE"):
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


def test_joint_budget_exhaustion_is_not_global_infeasibility():
    selector, _ = _selector(lambda pose: 0.15)  # every endpoint fails
    scenarios = [
        joint.EndpointScenario(
            "bounded", joint.EndpointError(0.0, 0.0, 1.0),
            joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
        )
    ]
    result = joint.evaluate_joint_staging(
        task_id="t",
        staging_result={
            "status": "EXECUTABLE_STAGING_FOUND",
            "candidates": [_candidate_row(candidate_id="A"), _candidate_row(candidate_id="B")],
            "selector_invocations": 8,
        },
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        endpoint_scenarios=scenarios,
        max_joint_evaluations=1,
        restaging_planner=_planner(),
    )
    assert result.status == joint.JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
    assert result.termination_reason == "joint_evaluation_budget_exhausted"
    assert result.stats["uninvoked_candidate_rows"] >= 1
    # An upstream bounded staging search is propagated, not upgraded to global.
    empty = joint.evaluate_joint_staging(
        task_id="t",
        staging_result={"status": "SEARCH_BUDGET_EXHAUSTED", "candidates": []},
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        restaging_planner=_planner(),
    )
    assert empty.status == joint.JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED


# --------------------------------------------------------------------------- #
# 9. EVIDENCE_INSUFFICIENT fails closed with no expensive selector calls
# --------------------------------------------------------------------------- #
def test_evidence_insufficient_fails_closed_without_selector_calls():
    selector, calls = _selector(lambda pose: 0.30)
    result = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(live_eligible=False, reasons=("evidence_expired",)),
        endpoint_scenarios=[
            joint.EndpointScenario(
                "zero", joint.EndpointError(0.0, 0.0, 0.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        restaging_planner=_planner(),
    )
    assert result.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert calls == []

    # Missing perturbation evidence is also fail-closed.
    missing = joint.evaluate_joint_candidate(
        task_id="t",
        nominal=_nominal(),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        restaging_planner=_planner(),
    )
    assert missing.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert calls == []


# --------------------------------------------------------------------------- #
# 10. Every production threshold is unchanged
# --------------------------------------------------------------------------- #
def test_production_thresholds_are_unchanged():
    tolerances = EntryTolerances()
    assert tolerances.obstacle_clearance_m == pytest.approx(0.20)
    assert tolerances.route_deviation_m == pytest.approx(0.50)
    assert tolerances.heading_deg == pytest.approx(5.0)
    assert math.degrees(MAX_STEER_EFF) == pytest.approx(45.0)
    assert ENTRY_MAX_START_HEADING_ERROR_DEG == pytest.approx(5.0)
    assert ENTRY_TRACKING_PREVIEW_MARGIN_M == pytest.approx(0.10)
    assert ENTRY_TRACKING_HEADING_ALLOWANCE_DEG == pytest.approx(16.0)
    assert _ENDPOINT_POSITION_TOL_M == pytest.approx(0.25)
    assert _ENDPOINT_HEADING_TOL_DEG == pytest.approx(5.0)


# --------------------------------------------------------------------------- #
# 11. Same inputs -> identical production selector result (deterministic)
# --------------------------------------------------------------------------- #
def test_same_evidence_snapshot_is_deterministic():
    def run():
        selector, _ = _selector(lambda pose: 0.30)
        result = _joint(
            selector,
            endpoint_scenarios=[
                joint.EndpointScenario(
                    "zero", joint.EndpointError(0.0, 0.0, 0.0),
                    joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
                )
            ],
        )
        metadata = result.to_metadata()
        metadata.pop("elapsed_s", None)
        return metadata

    assert run() == run()


# --------------------------------------------------------------------------- #
# run-03 offline regression replay (original real artifacts)
# --------------------------------------------------------------------------- #
RUN03 = REPO_ROOT / "artifacts/cap-18-03-08-19/runs/run-03"
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
NOMINAL_POSE = (-4.0, -16.19, math.radians(-87.0))
MEASURED_POSE = (-3.9991, -16.1123, math.radians(-87.929))
PRE_META = {
    "sample_count": 448,
    "high_command_sample_count": 66,
    "response_ratio_low": 0.7899152161911336,
    "support_envelope_deg": 31.991566255740914,
    "max_observed_command": 0.757488,
}
POST_META = {
    "sample_count": 545,
    "high_command_sample_count": 68,
    "response_ratio_low": 0.7794788683589738,
    "support_envelope_deg": 31.568894168538442,
    "max_observed_command": 0.757488,
}
EXPECTATION = SteeringEvidenceExpectation(
    vehicle_id="vehicle.dodge.charger", map_name="Carla/Maps/UndergroundCarPark"
)


def _evidence(meta):
    low = float(meta["response_ratio_low"])
    return ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("run-03",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.15),
        sample_count=int(meta["sample_count"]),
        high_command_sample_count=int(meta["high_command_sample_count"]),
        response_ratio_low=low,
        response_ratio_median=low,
        response_ratio_high=low,
        max_observed_command=float(meta["max_observed_command"]),
        notes="run-03 replay",
        scope_notes="offline replay of recorded run-03 evidence",
        captured_at=datetime.now(timezone.utc).isoformat(),
        source_episode_id="run-03",
        source_telemetry_ref="alignment/reposition.json",
        measurement_method="delta_eff = atan(wheelbase * yaw_rate / speed)",
        support_envelope_deg=float(meta["support_envelope_deg"]),
    )


def _caching_selector(profile):
    cache: dict[tuple, tuple] = {}

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        evidence = kwargs.get("recovery_closed_loop_evidence")
        key = (_pose_key(pose), id(evidence))
        if key not in cache:
            cache[key] = select_profile_entry_route(profile, **kwargs)
        return cache[key]

    return selector


@pytest.mark.skipif(not RUN03.is_dir(), reason="run-03 artifacts unavailable")
def test_run03_replay_endpoint_robustness_catches_real_failure():
    probe = json.loads(PROBE.read_text())
    obstacles = tuple(tuple(point) for point in probe["obstacle_points"])
    profile = require_target_profile("bay03", "park_slot")
    selector = _caching_selector(profile)
    pre_evidence = _evidence(PRE_META)
    post_evidence = _evidence(POST_META)

    def qualify(pose, evidence):
        return qualify_production_entry_route(
            task_id="cap18-03-08-20-replay",
            start_pose=pose,
            entry_route_selector=selector,
            obstacle_points=obstacles,
            closed_loop_evidence=evidence,
            evidence_expectation=EXPECTATION,
            tolerances=EntryTolerances(),
            budget=EntryBudget(),
            require_tracking_preview=True,
            include_alignment_replan=False,
        )

    nominal = qualify(NOMINAL_POSE, pre_evidence)
    assert nominal.ok is True
    assert nominal.candidate_id == "ARC_ADAPTIVE_SOLVED_R4.856"
    assert nominal.tracking_preview["min_obstacle_clearance_m"] == pytest.approx(0.223)

    measured = qualify(MEASURED_POSE, post_evidence)
    assert measured.ok is False
    assert any(
        reason.startswith(
            "production_selector_not_selected"
        )
        or "joint_hard_constraint" in reason
        for reason in measured.reasons
    )

    # Restaging plan from the recorded pre-restage pose reproduces the real
    # FORWARD_S_CURVE maneuver and its 2.711 deg planned heading shortfall.
    telemetry = {
        "evidence_valid": True,
        "support_envelope_deg": PRE_META["support_envelope_deg"],
        "forward_support_status": "MEASURED_AND_SUPPORTED",
        "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
        "reverse_support_envelope_deg": None,
        "source_id": "paired_telemetry_analysis",
        "captured_at": "2026-12-14T06:02:29+00:00",
    }
    restaging = joint.qualify_restaging(
        current_pose=CURRENT,
        staging_pose=NOMINAL_POSE,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_length_m=nominal.route_length_m,
        telemetry=telemetry,
        tolerances=EntryTolerances(),
        total_budget_m=EntryBudget().max_total_distance_m + 6.0,
    )
    # The FORWARD_S_CURVE family preserves heading and cannot deliver the
    # 2.711 deg heading change requested by this staging goal; the corrected
    # capability check must reject it before endpoint qualification.
    assert restaging.ok is False
    assert restaging.status == joint.JOINT_STATUS_RESTAGING_INFEASIBLE
    assert restaging.maneuver_id is None
    assert restaging.reasons

    # Joint evaluation re-qualifies the *measured* endpoint with the fresher
    # post-restaging evidence and must refuse it.
    synthetic_restaging = joint.RestagingQualification(
        ok=True,
        status="FEASIBLE",
        maneuver_id="FORWARD_S_CURVE_TEST",
        topology="FORWARD_S_CURVE",
        gear_sequence=("REVERSE", "FORWARD"),
        path_length_m=7.0,
        endpoint_position_error_m=0.0,
        endpoint_heading_error_deg=0.0,
        min_obstacle_clearance_m=0.30,
        remaining_budget_m=5.0,
    )
    result = joint.evaluate_joint_candidate(
        task_id="cap18-03-08-20-replay",
        nominal=joint.nominal_from_qualification(nominal, pose=NOMINAL_POSE),
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=post_evidence,
        evidence_expectation=EXPECTATION,
        evidence_validity=_validity(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        telemetry=telemetry,
        endpoint_scenarios=(),
        measured_endpoint_pose=MEASURED_POSE,
        measured_endpoint_provenance=_measured_provenance(),
        restaging_qualification=synthetic_restaging,
    )
    assert result.status == joint.JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
    endpoint = result.endpoints[0]
    assert endpoint.ok is False
    assert endpoint.route_hash != nominal.route.route_hash
    # The production selector rebuilt the adaptive-arc family at the measured
    # pose; the recorded rejection is the unchanged 0.159 m preview clearance.
    assert any(
        "ARC_ADAPTIVE_SOLVED_R5.007" in reason
        and "preview_obstacle_clearance:0.159<0.2" in reason
        for reason in endpoint.reasons
    ), endpoint.reasons
