"""CAP-18.03-08-19 WP1: recovery-only staging discovery and bounded search.

The cheap screen is a prioritizer, not an authoritative veto: the production
selector (including its Stage-2 evidence-conditioned recovery family) is
invoked before a pose is rejected. Bounded searches must not be reported as
global scene infeasibility.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla.entry_maneuvers import (
    ENTRY_CANDIDATE_VALIDATED,
    find_executable_entry_staging_pose,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.parking.entry import EntryBudget, EntryTolerances

POSE = (0.0, 0.0, math.radians(90.0))


def _route(start_pose):
    x, y, yaw = start_pose
    forward = (math.cos(yaw), math.sin(yaw))
    points = [(x, y)]
    for _ in range(3):
        points.append(
            (
                points[-1][0] + forward[0],
                points[-1][1] + forward[1],
            )
        )
    return SimpleNamespace(
        points=tuple(points),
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


def _audit(*, preview=0.40, preview_ok=True, selected=True):
    return {
        "ok": True,
        "candidate_selection": {
            "status": "SELECTED" if selected else "INFEASIBLE",
            "selected": (
                {
                    "candidate_id": "RECOVERY_CANDIDATE",
                    "family": "RECOVERY_DUBINS",
                }
                if selected
                else None
            ),
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "execution_ready": True if selected else False,
        "reachability": {
            "overall_reachability": (
                "FEASIBLE_CLOSED_LOOP" if selected else "INFEASIBLE"
            ),
            "execution_ready": selected,
            "required_command": 0.59,
            "support_envelope_deg": 31.0,
            "reasons": [],
        },
        "turn": {
            "max_required_steer_deg": 26.6,
            "min_radius_m": 6.0,
            "max_steer_deg": 45.0,
        },
        "min_obstacle_clearance_m": 0.47,
        "terminal_footprint_inside_bay": True,
        "corridor_violations": 0,
        "planned_max_wall_penetration_m": 0.10,
        "local_curvature_required_steer_deg": 26.6,
        "tracking_preview": {
            "ok": preview_ok,
            "max_cross_track_m": 0.05,
            "min_obstacle_clearance_m": preview,
            "reached_route_end": True,
            "route_deviation_m": 0.5,
        },
    }


def _install_cheap_rejection(monkeypatch):
    """Cheap candidates exist but are not execution-ready."""

    monkeypatch.setattr(
        em,
        "build_entry_route_from_points",
        lambda **kwargs: _route(kwargs["start_pose"]),
    )

    def fake_generate(**kwargs):
        return [
            SimpleNamespace(
                candidate_id="ORDINARY_CANDIDATE",
                family="DUBINS_DIRECT",
                route=_route(kwargs["start_pose"]),
                status=ENTRY_CANDIDATE_VALIDATED,
                audit={
                    "min_obstacle_clearance_m": 0.47,
                    "terminal_footprint_inside_bay": True,
                    "corridor_violations": 0,
                },
            )
        ]

    monkeypatch.setattr(em, "generate_entry_candidates", fake_generate)
    monkeypatch.setattr(
        em,
        "evaluate_entry_reachability",
        lambda *args, **kwargs: SimpleNamespace(
            execution_ready=False,
            required_steer_deg=33.7,
            required_command=0.75,
            overall_reachability="FEASIBLE_ACTUATOR",
            support_envelope_deg=31.0,
            reasons=("required_steer_inside_gap",),
        ),
    )


def _search(*, selector, max_poses=1, max_selector_invocations=16, labels=(0.0,)):
    return find_executable_entry_staging_pose(
        task_id="cap18-03-08-19",
        current_pose=POSE,
        production_route=_route(POSE),
        entry_xy=(0.0, 1.0),
        target_pose=(0.0, 2.0),
        target_heading_rad=POSE[2],
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((10.0, 10.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=(POSE[0], POSE[1]),
        alignment_reference_heading_rad=POSE[2],
        closed_loop_evidence=SimpleNamespace(support_envelope_deg=31.0),
        entry_route_selector=selector,
        evidence_validity=SimpleNamespace(
            live_eligible=True,
            reasons=(),
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        ),
        lateral_offsets=labels,
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
        max_poses=max_poses,
        max_selector_invocations=max_selector_invocations,
        require_tracking_preview=True,
        max_candidates=None,
    )


def test_recovery_only_pose_is_invoked_and_accepted(monkeypatch):
    _install_cheap_rejection(monkeypatch)
    calls = []

    def selector(**kwargs):
        calls.append(tuple(kwargs["actual_pose"]))
        return _route(kwargs["actual_pose"]), _audit()

    result = _search(selector=selector)

    assert len(calls) == 1
    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    assert result["selected"] is not None
    assert result["selected"]["candidate_id"] == "RECOVERY_CANDIDATE"
    assert result["selected"]["cheap_ready"] is False
    assert result["selector_invocations"] == 1
    assert result["search_bounds"]["domain_exhausted"] is True


def test_recovery_candidate_failing_production_preview_stays_rejected(monkeypatch):
    _install_cheap_rejection(monkeypatch)
    calls = []

    def selector(**kwargs):
        calls.append(tuple(kwargs["actual_pose"]))
        return _route(kwargs["actual_pose"]), _audit(preview=0.195)

    result = _search(selector=selector)

    assert len(calls) == 1
    assert result["status"] == "NO_EXECUTABLE_STAGING"
    assert result["selected"] is None
    assert result["rejections"][0]["stage"] == "production_entry"
    assert any(
        reason.startswith("preview_obstacle_clearance")
        for reason in result["rejections"][0]["reasons"]
    )


def test_stale_or_missing_evidence_fails_closed_without_selector_calls(monkeypatch):
    _install_cheap_rejection(monkeypatch)
    calls = []

    def selector(**kwargs):
        calls.append(kwargs)
        return _route(kwargs["actual_pose"]), _audit()

    result = find_executable_entry_staging_pose(
        task_id="cap18-03-08-19",
        current_pose=POSE,
        production_route=_route(POSE),
        entry_xy=(0.0, 1.0),
        target_pose=(0.0, 2.0),
        target_heading_rad=POSE[2],
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((10.0, 10.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=(POSE[0], POSE[1]),
        alignment_reference_heading_rad=POSE[2],
        closed_loop_evidence=None,
        entry_route_selector=selector,
        evidence_validity=SimpleNamespace(
            live_eligible=False,
            reasons=("evidence_expired",),
            to_metadata=lambda: {
                "valid": False,
                "live_eligible": False,
                "reasons": ["evidence_expired"],
            },
        ),
        lateral_offsets=(0.0,),
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
        max_poses=1,
        require_tracking_preview=True,
        max_candidates=None,
    )

    assert calls == []
    assert result["status"] == "EVIDENCE_INSUFFICIENT"
    assert result["selector_invocations"] == 0
    assert result["rejections"][0]["stage"] == "evidence"


def test_no_compatible_pose_in_fully_searched_domain_is_safe_stop(monkeypatch):
    _install_cheap_rejection(monkeypatch)
    calls = []

    def selector(**kwargs):
        calls.append(tuple(kwargs["actual_pose"]))
        return _route(kwargs["actual_pose"]), _audit(selected=False)

    result = _search(selector=selector)

    assert len(calls) == 1
    assert result["status"] == "NO_EXECUTABLE_STAGING"
    assert result["selected"] is None
    assert result["search_bounds"]["domain_exhausted"] is True
    assert result["completeness_claim"].startswith("fully searched")


def test_selector_budget_exhaustion_is_not_scene_infeasibility(monkeypatch):
    _install_cheap_rejection(monkeypatch)
    calls = []

    def selector(**kwargs):
        calls.append(tuple(kwargs["actual_pose"]))
        return _route(kwargs["actual_pose"]), _audit(selected=False)

    result = _search(
        selector=selector,
        max_poses=2,
        max_selector_invocations=1,
        labels=(0.0, -1.0),
    )

    assert len(calls) == 1
    assert result["status"] == "SEARCH_BUDGET_EXHAUSTED"
    assert result["search_bounds"]["domain_exhausted"] is False
    assert result["search_bounds"]["uninvoked_pose_count"] == 1
    assert any(
        rejection["stage"] == "selector_budget"
        for rejection in result["rejections"]
    )
    assert result["completeness_claim"].startswith("bounded search")


def test_recovery_only_pose_is_reached_even_when_a_cheap_ready_pose_exists(
    monkeypatch,
):
    _install_cheap_rejection(monkeypatch)
    # Make the x=0 pose cheap-ready, while x=1 remains recovery-only.
    monkeypatch.setattr(
        em,
        "evaluate_entry_reachability",
        lambda route, **kwargs: SimpleNamespace(
            execution_ready=route.points[0][0] < 0.5,
            required_steer_deg=26.6 if route.points[0][0] < 0.5 else 33.7,
            required_command=0.59,
            overall_reachability=(
                "FEASIBLE_CLOSED_LOOP"
                if route.points[0][0] < 0.5
                else "FEASIBLE_ACTUATOR"
            ),
            support_envelope_deg=31.0,
            reasons=(),
        ),
    )
    monkeypatch.setattr(
        em,
        "_tracking_preview",
        lambda *args, **kwargs: {
            "ok": True,
            "max_cross_track_m": 0.05,
            "min_obstacle_clearance_m": 0.40,
            "reached_route_end": True,
        },
    )
    monkeypatch.setattr(em, "_preview_hard_reasons", lambda *args, **kwargs: ())
    calls = []

    def selector(**kwargs):
        pose = tuple(kwargs["actual_pose"])
        calls.append(pose)
        if pose[0] < 0.5:
            return _route(pose), _audit(selected=False)
        return _route(pose), _audit()

    result = _search(
        selector=selector,
        max_poses=2,
        max_selector_invocations=2,
        labels=(0.0, -1.0),
    )

    assert len(calls) == 2
    assert any(pose[0] > 0.5 for pose in calls)
    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    selected = result["selected"]
    assert selected["pose"]["x"] > 0.5
    assert selected["cheap_ready"] is False
