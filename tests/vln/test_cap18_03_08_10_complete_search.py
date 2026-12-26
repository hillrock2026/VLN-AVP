"""CAP-18.03-08-10: complete Entry-executable staging enumeration.

The production search must be able to return every Entry-executable staging
pose (no silent ``[:10]`` truncation); the Alignment recovery must then run a
Current -> Staging connection evaluation for every returned row.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

from vln.carla import entry_maneuvers as em
from vln.carla.entry_maneuvers import (
    ENTRY_CANDIDATE_VALIDATED,
    find_executable_entry_staging_pose,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.parking.entry import EntryBudget, EntryTolerances

CURRENT = (-4.0, -17.0, 0.0)


class _Route:
    bay_id = "bay03"
    slot_node_id = "park_slot"
    approach_node_id = "park_entry"
    points = (
        (-4.0, -17.0),
        (-9.5, -21.0),
        (-9.5, -21.5),
        (-9.5, -22.0),
    )
    length_m = 10.0
    target_pose = (-9.5, -22.0)
    target_heading_rad = -math.pi / 2.0
    bay_polygon = tuple(BAY03_POLYGON)
    footprint = PARKING_FOOTPRINT


def _install_fakes(monkeypatch, per_pose: int):
    route = _Route()
    monkeypatch.setattr(
        em, "build_entry_route_from_points", lambda **kwargs: route
    )

    def fake_generate(**kwargs):
        return [
            SimpleNamespace(
                candidate_id=f"c{index:02d}",
                family="test",
                route=route,
                status=ENTRY_CANDIDATE_VALIDATED,
                audit={
                    "min_obstacle_clearance_m": 0.30,
                    "terminal_footprint_inside_bay": True,
                    "corridor_violations": 0,
                },
            )
            for index in range(per_pose)
        ]

    monkeypatch.setattr(em, "generate_entry_candidates", fake_generate)
    monkeypatch.setattr(
        em,
        "evaluate_entry_reachability",
        lambda *args, **kwargs: SimpleNamespace(
            execution_ready=True,
            required_steer_deg=5.0,
            required_command=0.1,
            overall_reachability="EXECUTION_READY",
            support_envelope_deg=30.0,
            reasons=(),
        ),
    )
    monkeypatch.setattr(
        em,
        "evaluate_steering_evidence_validity",
        lambda *args, **kwargs: SimpleNamespace(
            live_eligible=True,
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        ),
    )

    def fake_qualify(**kwargs):
        return SimpleNamespace(
            ok=True,
            candidate_id="qualified",
            family="test",
            required_steer_deg=5.0,
            required_command=0.1,
            overall_reachability="FEASIBLE_CLOSED_LOOP",
            execution_ready=True,
            support_envelope_deg=30.0,
            min_obstacle_clearance_m=0.30,
            route_length_m=10.0,
            route=route,
            tracking_preview={
                "ok": True,
                "max_cross_track_m": 0.01,
                "min_obstacle_clearance_m": 0.30,
            },
            margins={
                "preview_clearance_margin_m": 0.10,
                "preview_cross_track_margin_m": 0.49,
                "route_clearance_margin_m": 0.10,
                "start_heading_margin_deg": 5.0,
                "start_offset_margin_m": 0.05,
                "steer_margin_deg": 40.0,
            },
            start_offset_m=0.0,
            start_heading_error_deg=0.0,
        )

    monkeypatch.setattr(em, "qualify_production_entry_route", fake_qualify)
    return route


def _search(route, **overrides):
    arguments = dict(
        task_id="cap18-03-08-10",
        current_pose=CURRENT,
        production_route=route,
        entry_xy=route.points[1],
        target_pose=route.target_pose,
        target_heading_rad=route.target_heading_rad,
        bay_polygon=route.bay_polygon,
        footprint=route.footprint,
        obstacle_points=((100.0, 100.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=(CURRENT[0], CURRENT[1]),
        alignment_reference_heading_rad=CURRENT[2],
        closed_loop_evidence=SimpleNamespace(),
        entry_route_selector=lambda **kwargs: (None, {}),
        evidence_expectation=SimpleNamespace(),
        require_tracking_preview=False,
        lateral_offsets=(0.0,),
        longitudinal_offsets=tuple(float(value) for value in range(12)),
        heading_offsets_deg=(0.0,),
        max_poses=12,
        max_scene_maneuvers=8,
        stop_on_first=False,
    )
    arguments.update(overrides)
    return find_executable_entry_staging_pose(**arguments)


def test_full_enumeration_returns_every_executable_staging_pose(monkeypatch):
    route = _install_fakes(monkeypatch, per_pose=3)

    result = _search(route, max_candidates=None)

    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    assert result["executable_pose_count"] > 10
    assert result["candidates_returned"] == result["executable_pose_count"]
    assert len(result["candidates"]) == result["executable_pose_count"]
    assert result["candidate_capacity"] is None
    assert result["candidates_truncated"] is False


def test_explicit_capacity_reports_truncation_instead_of_hiding_it(monkeypatch):
    route = _install_fakes(monkeypatch, per_pose=3)

    result = _search(route, max_candidates=10)

    assert result["executable_pose_count"] > 10
    assert result["candidates_returned"] == 10
    assert len(result["candidates"]) == 10
    assert result["candidate_capacity"] == 10
    assert result["candidates_truncated"] is True


def test_default_capacity_stays_backward_compatible(monkeypatch):
    route = _install_fakes(monkeypatch, per_pose=3)

    result = _search(route)

    assert result["candidate_capacity"] == 10
    assert result["candidates_returned"] == min(
        10, result["executable_pose_count"]
    )