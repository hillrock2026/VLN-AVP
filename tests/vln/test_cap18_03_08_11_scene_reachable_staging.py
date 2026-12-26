"""CAP-18.03-08-11: scene-reachable Entry family in the staging search.

Run-02 of CAP-18.03-08-10 found 27 Entry-executable staging poses, all behind
the vehicle. The nearest same-heading pose was missing only because the wide
search disabled the radius-adaptive scene family. This test pins that
distinction: the pose is invisible with the family disabled and is returned
when the bounded family is enabled.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

from vln.carla import entry_maneuvers as em
from vln.carla.entry_maneuvers import ENTRY_CANDIDATE_VALIDATED
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import staging_pose_preference
from vln.parking.entry import EntryBudget, EntryTolerances

CURRENT = (-4.0, -17.0, math.radians(-90.0))


class _Route:
    bay_id = "bay03"
    slot_node_id = "park_slot"
    approach_node_id = "park_entry"
    points = (
        (-4.0, -17.0),
        (-4.0, -17.74),
        (-4.0, -18.0),
        (-5.0, -18.5),
    )
    length_m = 9.5
    target_pose = (-9.5, -22.0)
    target_heading_rad = -math.pi / 2.0
    bay_polygon = tuple(BAY03_POLYGON)
    footprint = PARKING_FOOTPRINT


def _candidate(candidate_id: str, scene: bool) -> SimpleNamespace:
    route = SimpleNamespace(
        points=_Route.points,
        cumulative=(0.0,),
        length_m=_Route.length_m,
        is_scene=scene,
    )
    return SimpleNamespace(
        candidate_id=candidate_id,
        family="ARC_ADAPTIVE" if scene else "DUBINS_DIRECT",
        route=route,
        status=ENTRY_CANDIDATE_VALIDATED,
        audit={
            "min_obstacle_clearance_m": 0.50,
            "terminal_footprint_inside_bay": True,
            "corridor_violations": 0,
        },
    )


def _install(monkeypatch):
    seen: dict = {}

    monkeypatch.setattr(
        em,
        "build_entry_route_from_points",
        lambda **kwargs: SimpleNamespace(
            bay_id=_Route.bay_id,
            slot_node_id=_Route.slot_node_id,
            approach_node_id=_Route.approach_node_id,
            points=tuple((x, y) for x, y, *_ in kwargs["points"]),
            cumulative=(0.0,),
            length_m=_Route.length_m,
            target_pose=_Route.target_pose,
            target_heading_rad=_Route.target_heading_rad,
            bay_polygon=_Route.bay_polygon,
            footprint=_Route.footprint,
        ),
    )

    def fake_generate(**kwargs):
        seen["include_scene_reachable"] = kwargs["include_scene_reachable"]
        seen["max_reachable_maneuvers"] = kwargs["max_reachable_maneuvers"]
        candidate = (
            _candidate("ARC_ADAPTIVE_TEST", scene=True)
            if kwargs["include_scene_reachable"]
            else _candidate("DUBINS_DIRECT_TEST", scene=False)
        )
        seen["last_candidate"] = candidate
        return [candidate]

    def fake_reach(route, **kwargs):
        executable = bool(getattr(route, "is_scene", False))
        return SimpleNamespace(
            execution_ready=executable,
            required_steer_deg=30.4 if executable else 33.7,
            required_command=0.68 if executable else 0.75,
            overall_reachability=(
                "FEASIBLE_CLOSED_LOOP" if executable else "FEASIBLE_ACTUATOR"
            ),
            support_envelope_deg=30.82,
            reasons=() if executable else ("required_steer_inside_gap",),
        )

    monkeypatch.setattr(em, "generate_entry_candidates", fake_generate)
    monkeypatch.setattr(em, "evaluate_entry_reachability", fake_reach)
    monkeypatch.setattr(
        em,
        "_tracking_preview",
        lambda *args, **kwargs: {
            "ok": True,
            "max_cross_track_m": 0.01,
            "min_obstacle_clearance_m": 0.50,
            "reached_route_end": True,
        },
    )
    monkeypatch.setattr(em, "_preview_hard_reasons", lambda *args, **kwargs: ())

    def fake_qualify(**kwargs):
        candidate = seen.get("last_candidate")
        preview = em._tracking_preview(
            candidate.route, kwargs["start_pose"]
        )
        reasons = em._preview_hard_reasons(
            candidate, preview, EntryTolerances()
        )
        if not getattr(candidate.route, "is_scene", False):
            return SimpleNamespace(
                ok=False,
                reasons=("production_selector_not_selected:INFEASIBLE",),
                candidate_id=candidate.candidate_id,
                family=candidate.family,
                required_steer_deg=33.7,
                required_command=0.75,
                overall_reachability="FEASIBLE_ACTUATOR",
                execution_ready=False,
                support_envelope_deg=30.82,
                min_obstacle_clearance_m=0.50,
                route_length_m=_Route.length_m,
                route=candidate.route,
                tracking_preview=preview,
                margins={},
                start_offset_m=0.0,
                start_heading_error_deg=0.0,
            )
        if not preview.get("ok") or reasons:
            return SimpleNamespace(
                ok=False,
                reasons=tuple(reasons) or ("entry_route_not_trackable",),
                candidate_id=candidate.candidate_id,
                family=candidate.family,
                required_steer_deg=30.4,
                required_command=0.68,
                overall_reachability="INFEASIBLE",
                execution_ready=False,
                support_envelope_deg=30.82,
                min_obstacle_clearance_m=0.50,
                route_length_m=_Route.length_m,
                route=candidate.route,
                tracking_preview=preview,
                margins={},
                start_offset_m=0.0,
                start_heading_error_deg=0.0,
            )
        return SimpleNamespace(
            ok=True,
            candidate_id=candidate.candidate_id,
            family=candidate.family,
            required_steer_deg=30.4,
            required_command=0.68,
            overall_reachability="FEASIBLE_CLOSED_LOOP",
            execution_ready=True,
            support_envelope_deg=30.82,
            min_obstacle_clearance_m=0.50,
            route_length_m=_Route.length_m,
            route=candidate.route,
            tracking_preview=preview,
            margins={
                "preview_clearance_margin_m": 0.10,
                "preview_cross_track_margin_m": 0.49,
                "route_clearance_margin_m": 0.30,
                "start_heading_margin_deg": 5.0,
                "start_offset_margin_m": 0.05,
                "steer_margin_deg": 14.6,
            },
            start_offset_m=0.0,
            start_heading_error_deg=0.0,
        )

    monkeypatch.setattr(em, "qualify_production_entry_route", fake_qualify)
    return seen


def _search(route, **overrides):
    arguments = dict(
        task_id="cap18-03-08-11",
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
        evidence_validity=SimpleNamespace(
            mode="live",
            live_eligible=True,
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        ),
        lateral_offsets=(0.0,),
        longitudinal_offsets=(1.0,),
        heading_offsets_deg=(0.0,),
        max_poses=1,
        max_scene_maneuvers=8,
        stop_on_first=False,
        max_candidates=None,
    )
    arguments.update(overrides)
    return em.find_executable_entry_staging_pose(**arguments)


def test_scene_reachable_family_exposes_nearest_same_heading_pose(monkeypatch):
    route = _Route()
    seen = _install(monkeypatch)

    result = _search(route, max_reachable_maneuvers=160)

    assert seen["include_scene_reachable"] is True
    assert seen["max_reachable_maneuvers"] == 160
    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    assert result["executable_pose_count"] == 1
    assert result["candidates"][0]["candidate_id"] == "ARC_ADAPTIVE_TEST"
    assert result["candidates"][0]["pose"]["yaw_deg"] == -90.0


def test_disabling_the_family_hides_the_pose(monkeypatch):
    route = _Route()
    seen = _install(monkeypatch)

    # Disable both the full family budget and the bounded ordering probe.
    result = _search(
        route, max_reachable_maneuvers=0, compatibility_probe_maneuvers=0
    )

    assert seen["include_scene_reachable"] is False
    assert result["status"] == "NO_EXECUTABLE_STAGING"
    assert result["executable_pose_count"] == 0


def test_collinear_reverse_straight_pose_ranks_first():
    current = (-4.001, -17.1133, math.radians(-88.8849))
    # Exact run-03 grid pose 5 m behind on the measured heading line.
    straight = (-4.098, -12.114, math.radians(-88.8849))
    # Nearer, but 1 m east of the heading line: needs a forward S connection.
    lateral = (-3.021, -16.094, math.radians(-88.8849))

    straight_rank = staging_pose_preference(current, straight)
    lateral_rank = staging_pose_preference(current, lateral)

    assert straight_rank[0] == 0
    assert abs(straight_rank[1] - 5.0) < 0.01
    assert lateral_rank[0] == 1


def test_tracking_preview_rejects_unsafe_executed_clearance(monkeypatch):
    route = _Route()
    _install(monkeypatch)
    monkeypatch.setattr(
        em,
        "_tracking_preview",
        lambda *args, **kwargs: {
            "ok": True,
            "min_obstacle_clearance_m": 0.196,
        },
    )
    monkeypatch.setattr(
        em,
        "_preview_hard_reasons",
        lambda *args, **kwargs: ("preview_obstacle_clearance:0.196<0.2",),
    )

    result = _search(
        route, max_reachable_maneuvers=160, require_tracking_preview=True
    )

    assert result["status"] == "NO_EXECUTABLE_STAGING"
    assert result["executable_pose_count"] == 0


def test_tracking_preview_attaches_predicted_clearance(monkeypatch):
    route = _Route()
    _install(monkeypatch)
    monkeypatch.setattr(
        em,
        "_tracking_preview",
        lambda *args, **kwargs: {
            "ok": True,
            "min_obstacle_clearance_m": 0.75,
        },
    )
    monkeypatch.setattr(
        em, "_preview_hard_reasons", lambda *args, **kwargs: ()
    )

    result = _search(
        route, max_reachable_maneuvers=160, require_tracking_preview=True
    )

    assert result["status"] == "EXECUTABLE_STAGING_FOUND"
    assert result["candidates"][0]["predicted_executed_clearance_m"] == 0.75