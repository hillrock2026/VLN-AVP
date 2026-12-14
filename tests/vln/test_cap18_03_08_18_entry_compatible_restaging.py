"""CAP-18.03-08-18 WP1: production Entry-compatible staging qualification.

The production Entry selector is the only authority. A separately generated
Dubins candidate, a missing tracking preview, or the nominal staging route is
never accepted as proof that the production Entry is executable.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla.entry_maneuvers import (
    ENTRY_CANDIDATE_VALIDATED,
    find_executable_entry_staging_pose,
    qualify_production_entry_route,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import restaging_eligibility

POSE = (0.0, 0.0, math.radians(90.0))


def _route(start_pose, *, offset=(0.0, 0.0), heading_delta_deg=0.0):
    x, y, yaw = start_pose
    yaw = yaw + math.radians(heading_delta_deg)
    forward = (math.cos(yaw), math.sin(yaw))
    first = (x + offset[0], y + offset[1])
    middle = (first[0] + forward[0], first[1] + forward[1])
    middle2 = (middle[0] + forward[0], middle[1] + forward[1])
    last = (middle2[0] + forward[0], middle2[1] + forward[1])
    return SimpleNamespace(
        points=(first, middle, middle2, last),
        target_pose=last,
        target_heading_rad=yaw,
        length_m=3.0,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        route_hash=f"route-{x:.3f}-{y:.3f}-{math.degrees(yaw):.3f}",
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        segments=(),
    )


def _audit(
    *,
    selected=True,
    preview=0.40,
    preview_ok=True,
    include_preview=True,
    clearance=0.47,
    execution_ready=True,
    reachability="FEASIBLE_CLOSED_LOOP",
):
    block = {
        "ok": True,
        "candidate_selection": {
            "status": "SELECTED" if selected else "INFEASIBLE",
            "selected": (
                {"candidate_id": "PROD_CANDIDATE", "family": "DUBINS_DIRECT"}
                if selected
                else None
            ),
            "reasons": [] if selected else ["no_feasible_executable_entry_candidate"],
        },
        "execution_ready": execution_ready,
        "reachability": {
            "overall_reachability": reachability,
            "execution_ready": execution_ready,
            "required_command": 0.59,
            "support_envelope_deg": 31.0,
            "reasons": [] if execution_ready else ["required_steer_inside_gap"],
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
    }
    if include_preview:
        block["tracking_preview"] = {
            "ok": preview_ok,
            "max_cross_track_m": 0.05,
            "min_obstacle_clearance_m": preview,
            "reached_route_end": True,
            "route_deviation_m": 0.5,
        }
    return block


def _qualify(selector, pose=POSE, **kwargs):
    return qualify_production_entry_route(
        task_id="cap18-03-08-18",
        start_pose=pose,
        entry_route_selector=selector,
        obstacle_points=((10.0, 10.0),),
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        **kwargs,
    )


def test_selected_production_route_is_accepted_with_margins():
    selector = lambda **kwargs: (_route(kwargs["actual_pose"]), _audit())

    result = _qualify(selector)

    assert result.ok is True, result.reasons
    assert result.candidate_id == "PROD_CANDIDATE"
    assert result.execution_ready is True
    assert result.margins["preview_clearance_margin_m"] == pytest.approx(0.20)
    assert result.margins["start_heading_margin_deg"] == pytest.approx(5.0)


def test_dubins_candidate_cannot_substitute_a_rejected_production_route(
    monkeypatch,
):
    """A cheap candidate can pass while the production selector rejects."""

    def fake_build(**kwargs):
        return _route(kwargs["start_pose"])

    def fake_generate(**kwargs):
        route = _route(kwargs["start_pose"])
        return [
            SimpleNamespace(
                candidate_id="DUBINS_DIRECT_CHEAP",
                family="DUBINS_DIRECT",
                route=route,
                status=ENTRY_CANDIDATE_VALIDATED,
                audit={
                    "min_obstacle_clearance_m": 0.47,
                    "terminal_footprint_inside_bay": True,
                    "corridor_violations": 0,
                },
            )
        ]

    monkeypatch.setattr(em, "build_entry_route_from_points", fake_build)
    monkeypatch.setattr(em, "generate_entry_candidates", fake_generate)
    monkeypatch.setattr(
        em,
        "evaluate_entry_reachability",
        lambda *args, **kwargs: SimpleNamespace(
            execution_ready=True,
            required_steer_deg=26.6,
            required_command=0.59,
            overall_reachability="FEASIBLE_CLOSED_LOOP",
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
        },
    )
    monkeypatch.setattr(em, "_preview_hard_reasons", lambda *args, **kwargs: ())

    def rejecting_selector(**kwargs):
        return _route(kwargs["actual_pose"]), _audit(selected=False)

    result = find_executable_entry_staging_pose(
        task_id="cap18-03-08-18",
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
        entry_route_selector=rejecting_selector,
        evidence_validity=SimpleNamespace(
            live_eligible=True,
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        ),
        lateral_offsets=(0.0,),
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
        max_poses=1,
        require_tracking_preview=True,
        max_candidates=None,
    )

    assert result["status"] == "NO_EXECUTABLE_STAGING"
    assert result["selected"] is None
    assert result["executable_pose_count"] == 0
    stages = [item["stage"] for item in result["rejections"]]
    assert "production_entry" in stages
    production_rejection = next(
        item for item in result["rejections"] if item["stage"] == "production_entry"
    )
    assert any(
        "production_selector_not_selected" in reason
        for reason in production_rejection["reasons"]
    )


def test_production_route_start_offset_is_rejected():
    selector = lambda **kwargs: (
        _route(kwargs["actual_pose"], offset=(0.06, 0.0)),
        _audit(),
    )

    result = _qualify(selector)

    assert result.ok is False
    assert any("entry_route_start_offset" in reason for reason in result.reasons)


def test_production_route_start_heading_is_rejected():
    selector = lambda **kwargs: (
        _route(kwargs["actual_pose"], heading_delta_deg=10.0),
        _audit(),
    )

    result = _qualify(selector)

    assert result.ok is False
    assert any(
        "entry_route_start_heading_error" in reason for reason in result.reasons
    )


def test_missing_tracking_preview_is_rejected():
    selector = lambda **kwargs: (
        _route(kwargs["actual_pose"]),
        _audit(include_preview=False),
    )

    result = _qualify(selector)

    assert result.ok is False
    assert "tracking_preview_missing" in result.reasons


def test_preview_clearance_below_production_gate_is_rejected():
    selector = lambda **kwargs: (
        _route(kwargs["actual_pose"]),
        _audit(preview=0.195),
    )

    result = _qualify(selector)

    assert result.ok is False
    assert any(
        reason.startswith("preview_obstacle_clearance")
        for reason in result.reasons
    )


def test_nearest_rejected_pose_does_not_win_over_farther_compatible_pose(
    monkeypatch,
):
    current = (0.0, 0.0, math.radians(90.0))

    def fake_build(**kwargs):
        return _route(kwargs["start_pose"])

    def fake_generate(**kwargs):
        return [
            SimpleNamespace(
                candidate_id="CHEAP",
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

    monkeypatch.setattr(em, "build_entry_route_from_points", fake_build)
    monkeypatch.setattr(em, "generate_entry_candidates", fake_generate)
    monkeypatch.setattr(
        em,
        "evaluate_entry_reachability",
        lambda *args, **kwargs: SimpleNamespace(
            execution_ready=True,
            required_steer_deg=26.6,
            required_command=0.59,
            overall_reachability="FEASIBLE_CLOSED_LOOP",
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
        },
    )
    monkeypatch.setattr(em, "_preview_hard_reasons", lambda *args, **kwargs: ())

    def selector(**kwargs):
        pose = kwargs["actual_pose"]
        if abs(float(pose[0])) < 0.5:
            return _route(pose), _audit(selected=False)
        return _route(pose), _audit()

    result = find_executable_entry_staging_pose(
        task_id="cap18-03-08-18",
        current_pose=current,
        production_route=_route(current),
        entry_xy=(0.0, 1.0),
        target_pose=(0.0, 2.0),
        target_heading_rad=current[2],
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((10.0, 10.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=(current[0], current[1]),
        alignment_reference_heading_rad=current[2],
        closed_loop_evidence=SimpleNamespace(support_envelope_deg=31.0),
        entry_route_selector=selector,
        evidence_validity=SimpleNamespace(
            live_eligible=True,
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        ),
        lateral_offsets=(0.0, -1.0),
        longitudinal_offsets=(0.0,),
        heading_offsets_deg=(0.0,),
        max_poses=2,
        require_tracking_preview=True,
        max_candidates=None,
    )

    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    selected = result["selected"]
    assert selected is not None
    # The nearest (x=0) pose was rejected by the production selector, so the
    # farther x=1.0 pose must win even though it costs more movement.
    assert selected["pose"]["x"] == pytest.approx(1.0)
    assert selected["distance_from_current_m"] == pytest.approx(1.0)


def test_no_compatible_pose_does_not_enter_restaging():
    entry_result = {
        "decision": "ENTRY_REJECTED",
        "entry_completed": False,
        "kernel_executions": 0,
        "entry_staging_suggestion": {
            "status": "NO_EXECUTABLE_STAGING",
            "selected": None,
        },
    }

    eligible, reason, failure_class = restaging_eligibility(entry_result)

    assert eligible is False
    assert failure_class == "STAGING"
    assert "staging" in str(reason).lower()


def test_post_restaging_gate_rebuilds_from_the_measured_pose():
    calls = []

    def selector(**kwargs):
        calls.append(tuple(kwargs["actual_pose"]))
        return _route(kwargs["actual_pose"]), _audit()

    nominal = (0.0, 0.0, math.radians(90.0))
    measured = (0.18, -0.05, math.radians(89.7))

    assert _qualify(selector, pose=nominal).ok is True
    assert _qualify(selector, pose=measured).ok is True

    assert calls[0] == pytest.approx(nominal)
    assert calls[1] == pytest.approx(measured)


def test_post_restaging_pose_must_not_reuse_the_nominal_route():
    nominal = (0.0, 0.0, math.radians(90.0))
    measured = (0.18, -0.05, math.radians(89.7))

    def stale_selector(**kwargs):
        # Simulates reusing the nominal route after the real endpoint moved.
        return _route(nominal), _audit()

    result = _qualify(stale_selector, pose=measured)

    assert result.ok is False
    assert any("entry_route_start_offset" in reason for reason in result.reasons)
