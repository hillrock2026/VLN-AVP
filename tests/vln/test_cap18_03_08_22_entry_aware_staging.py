"""CAP-18.03-08-22: entry-aware staging discovery and terminal-heading semantics.

All tests are offline: no CARLA, no Taichu, no Agent-Kernel session, no motion.
Case A composes the real production discovery/qualification/selection call
chain with a bounded fake selector boundary; the actual production-scene
selector run is recorded separately in the task evidence.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import entry_maneuvers as em
from vln.carla import joint_staging_feasibility as joint
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.entry_maneuvers import (
    DEFAULT_STAGING_COMPATIBILITY_PROBE_MANEUVERS,
    STAGING_DISPOSITION_DUPLICATE,
    STAGING_DISPOSITION_ENTRY_SELECTOR_ACCEPTED,
    STAGING_DISPOSITION_ENTRY_SELECTOR_REJECTED,
    STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED,
    STAGING_DISPOSITION_NOT_GENERATED,
    STAGING_DISPOSITION_ORDERED_AFTER_BUDGET,
    STAGING_DISPOSITION_SELECTED,
    STAGING_DISPOSITION_UNASSESSED,
    find_executable_entry_staging_pose,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    TERMINAL_HEADING_CONTROLLED,
    TERMINAL_HEADING_PRESERVED,
    TOPOLOGY_FORWARD_S_CURVE,
    TOPOLOGY_TERMINAL_HEADING_CAPABILITY,
    derive_reposition_maneuvers,
    plan_reposition,
    sample_maneuver,
)
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_restaging import (
    ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
    ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
    ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
    ENTRY_STAGING_SEARCH_MAX_POSES,
    ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
PROBE = REPO_ROOT / "docs" / "evidence" / "carla-07a" / "geometry_probe.json"
CURRENT = (-4.0633, -17.1743, math.radians(-89.7112))
KNOWN_POSE = (-3.7, -16.19, math.radians(-90.0))
POSE_B = (-4.0, -16.19, math.radians(-87.0))
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))


def _pose_key(pose):
    return (round(float(pose[0]), 4), round(float(pose[1]), 4), round(float(pose[2]), 6))


def _close(pose, expected, tol=1e-3):
    return (
        math.hypot(float(pose[0]) - expected[0], float(pose[1]) - expected[1]) <= tol
        and abs(
            math.degrees(
                math.atan2(
                    math.sin(float(pose[2]) - expected[2]),
                    math.cos(float(pose[2]) - expected[2]),
                )
            )
        )
        <= 0.05
    )


# --------------------------------------------------------------------------- #
# Production-selector boundary fakes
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


def _fake_audit(*, selected=True, clearance=0.40, heading_tol_ok=True):
    status = "SELECTED" if selected else "INFEASIBLE"
    return {
        "ok": bool(selected),
        "candidate_selection": {
            "status": status,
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
        "turn": {
            "max_required_steer_deg": 26.6,
            "min_radius_m": 6.0,
            "max_steer_deg": 45.0,
        },
        "min_obstacle_clearance_m": 0.45,
        "terminal_footprint_inside_bay": True,
        "corridor_violations": 0,
        "planned_max_wall_penetration_m": 0.10,
        "local_curvature_required_steer_deg": 26.6,
        "tracking_preview": {
            "ok": bool(heading_tol_ok),
            "max_cross_track_m": 0.05,
            "min_obstacle_clearance_m": clearance,
            "reached_route_end": True,
            "route_deviation_m": 0.5,
        },
    }


def _selector(accept_pose=None, *, clearance=0.40, calls=None):
    calls = calls if calls is not None else []

    def selector(**kwargs):
        pose = tuple(float(v) for v in kwargs["actual_pose"])
        calls.append(pose)
        selected = accept_pose is None or _close(pose, accept_pose, tol=5e-3)
        return _fake_route(pose), _fake_audit(selected=selected, clearance=clearance)

    selector.calls = calls  # type: ignore[attr-defined]
    return selector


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


def _probe_obstacles():
    payload = json.loads(PROBE.read_text())
    return tuple(tuple(point) for point in payload["obstacle_points"])


def _bay03_inputs():
    obstacles = _probe_obstacles()
    target = bay03_alignment_target(task_id="cap22", obstacle_points=obstacles)
    production_route = SimpleNamespace(
        bay_id=target.bay_id,
        slot_node_id=target.slot_node_id,
        approach_node_id="park_entry",
        points=(
            float(target.reference_xy[0]),
            float(target.reference_xy[1]),
        ),
        length_m=8.7,
    )
    # A full production arc shape is needed only for the grid entry-index
    # calculation; _screen_staging_pose is replaced by a deterministic screen
    # in these focused integration tests.
    production_route.points = (
        (float(target.reference_xy[0]), float(target.reference_xy[1])),
        (float(target.entry_xy[0]), float(target.entry_xy[1])),
        (-4.0, -18.6),
        (-6.0, -20.2),
        (-9.5, -21.3),
    )
    production_route.target_pose = (-9.5, -21.3)
    production_route.target_heading_rad = math.pi
    production_route.bay_polygon = tuple(target.bay_polygon)
    production_route.footprint = target.footprint
    return target, obstacles, production_route


def _fake_screen(*, ready_poses=()):
    ready_keys = {_pose_key(pose) for pose in ready_poses}

    def screen(**kwargs):
        pose = tuple(float(v) for v in kwargs["pose"])
        ready = _pose_key(pose) in ready_keys
        return {
            "generation_error": None,
            "validated_count": 1 if ready else 0,
            "ready": ready,
            "best": (
                {
                    "candidate_id": "FAKE_READY",
                    "margins": {
                        "preview_clearance_margin_m": 0.12,
                        "preview_cross_track_margin_m": 0.40,
                        "route_clearance_margin_m": 0.30,
                        "steer_margin_deg": 14.0,
                    },
                }
                if ready
                else None
            ),
            "gap": None,
            "reasons": [],
        }

    return screen


def _search(monkeypatch, *, target, obstacles, production_route, selector, **overrides):
    monkeypatch.setattr(em, "_screen_staging_pose", overrides.pop("screen", _fake_screen()))
    arguments = dict(
        task_id="cap18-03-08-22",
        current_pose=CURRENT,
        production_route=production_route,
        entry_xy=target.entry_xy,
        target_pose=production_route.target_pose,
        target_heading_rad=production_route.target_heading_rad,
        bay_polygon=production_route.bay_polygon,
        footprint=production_route.footprint,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=target.reference_xy,
        alignment_reference_heading_rad=target.reference_heading_rad,
        closed_loop_evidence=SimpleNamespace(),
        entry_route_selector=selector,
        evidence_validity=_validity(),
        lateral_offsets=ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M,
        longitudinal_offsets=ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M,
        heading_offsets_deg=ENTRY_RESTAGING_FINE_HEADING_OFFSETS_DEG,
        max_poses=ENTRY_STAGING_SEARCH_MAX_POSES,
        max_selector_invocations=ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS,
        max_scene_maneuvers=0,
        max_reachable_maneuvers=0,
        require_tracking_preview=True,
        stop_on_first=False,
        max_candidates=None,
    )
    arguments.update(overrides)
    return find_executable_entry_staging_pose(**arguments)


# --------------------------------------------------------------------------- #
# Case A: known candidate discovery through the production call chain
# --------------------------------------------------------------------------- #
def test_case_a_known_candidate_reaches_production_selector_and_joint_gate(monkeypatch):
    target, obstacles, production_route = _bay03_inputs()
    calls: list[tuple] = []
    selector = _selector(accept_pose=KNOWN_POSE, clearance=0.269, calls=calls)

    staging = _search(
        monkeypatch,
        target=target,
        obstacles=obstacles,
        production_route=production_route,
        selector=selector,
        screen=_fake_screen(),  # no cheap compatibility signal at all
    )

    assert staging["status"] == "EXECUTABLE_STAGING_FOUND"
    assert staging["selector_invocations"] <= ENTRY_STAGING_SEARCH_MAX_SELECTOR_INVOCATIONS
    invoked_known = [pose for pose in calls if _close(pose, KNOWN_POSE, tol=5e-3)]
    assert invoked_known, "known staging pose was not submitted to the selector"
    assert staging["selected"] is not None
    assert _close(
        (
            staging["selected"]["pose"]["x"],
            staging["selected"]["pose"]["y"],
            math.radians(staging["selected"]["pose"]["yaw_deg"]),
        ),
        KNOWN_POSE,
        tol=5e-3,
    )
    dispositions = {
        (
            item["pose"]["x"],
            item["pose"]["y"],
            item["pose"]["yaw_deg"],
            item["disposition"],
        )
        for item in staging["pose_dispositions"]
    }
    assert any(
        abs(item[0] + 3.7) < 1e-3
        and abs(item[1] + 16.19) < 1e-3
        and abs(item[2] + 90.0) < 1e-3
        and item[3] in (STAGING_DISPOSITION_SELECTED, STAGING_DISPOSITION_ENTRY_SELECTOR_ACCEPTED)
        for item in dispositions
    )

    # Joint qualification through the real final selector function.
    restaging_goal: list[tuple] = []
    maneuver = SimpleNamespace(
        maneuver_id="FORWARD_S_CURVE_L4.00_P14.23_r6.00",
        topology=TOPOLOGY_FORWARD_S_CURVE,
        gear_sequence=("REVERSE", "FORWARD"),
        path_length_m=7.048,
    )

    def restaging_planner(**kwargs):
        restaging_goal.append(tuple(kwargs["goal_pose"]))
        selected = SimpleNamespace(
            maneuver=maneuver,
            endpoint_position_error_m=0.0,
            endpoint_heading_error_deg=0.2888,
            min_obstacle_clearance_m=0.30,
            remaining_budget_m=5.0,
        )
        return SimpleNamespace(
            ok=True,
            status="FEASIBLE",
            reasons=(),
            selected=selected,
        )

    selection = joint.select_robust_staging(
        task_id="cap18-03-08-22",
        staging_result=staging,
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=_selector(accept_pose=None, clearance=0.35),
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        telemetry={"evidence_valid": True},
        endpoint_scenarios=[
            joint.EndpointScenario(
                "bounded",
                joint.EndpointError(-0.07755, 0.004965, -0.929),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        restaging_planner=restaging_planner,
        max_candidates=6,
        stop_on_first_robust=True,
    )

    assert selection.status == joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert selection.robust is True
    assert selection.selected is not None
    assert _close(selection.selected.pose, KNOWN_POSE, tol=5e-3)
    assert restaging_goal and _close(restaging_goal[0], KNOWN_POSE, tol=5e-3)
    assert selection.stats["joint_evaluations"] >= 1
    assert any(
        item["disposition"] == STAGING_DISPOSITION_SELECTED
        for item in selection.stats["candidate_dispositions"]
    )


# --------------------------------------------------------------------------- #
# Case B: maneuver terminal-heading capability
# --------------------------------------------------------------------------- #
def test_case_b_forward_s_curve_heading_preservation_capability():
    start = (-4.0633, -17.1743, math.radians(-89.7112))
    unchanged = (-3.7, -16.19, start[2])
    too_far_2 = (-3.7, -16.19, math.radians(-87.0))   # 2.7112 deg
    too_far_3 = (-3.7, -16.19, math.radians(-93.0))   # 3.2888 deg

    same_maneuvers = derive_reposition_maneuvers(
        start_pose=start,
        goal_pose=unchanged,
        radius_factors=(2.0,),
        max_candidates=120,
        include_reeds_shepp=False,
    )
    same_s = [m for m in same_maneuvers if m.topology == TOPOLOGY_FORWARD_S_CURVE]
    assert same_s, "same-heading S-curve must remain eligible"
    for maneuver in same_s:
        rows = sample_maneuver(maneuver)
        assert abs(math.degrees(rows[-1][3] - start[2])) < 1e-3

    for goal in (too_far_2, too_far_3):
        maneuvers = derive_reposition_maneuvers(
            start_pose=start,
            goal_pose=goal,
            radius_factors=(2.0,),
            max_candidates=120,
            include_reeds_shepp=False,
        )
        assert not any(
            m.topology == TOPOLOGY_FORWARD_S_CURVE for m in maneuvers
        ), "heading-preserving family must reject a heading change beyond its capability"


FAR_POLYGON = ((200.0, 200.0), (201.0, 200.0), (201.0, 201.0))


def test_case_b_position_only_success_cannot_hide_terminal_heading_failure():
    start = (-4.0633, -17.1743, math.radians(-89.7112))
    goal = (-4.0, -18.5, math.radians(-87.0))
    telemetry = {
        "evidence_valid": True,
        "support_envelope_deg": 31.99,
        "forward_support_status": "MEASURED_AND_SUPPORTED",
        "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
        "reverse_support_envelope_deg": None,
    }
    plan = plan_reposition(
        start_pose=start,
        goal_pose=goal,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_POLYGON,
        entry_route_length_m=4.0,
        total_budget_m=15.0,
        required_clearance_m=0.20,
        boundary_clearance_m=0.10,
        telemetry=telemetry,
        prefer_topologies=(TOPOLOGY_FORWARD_S_CURVE,),
        radius_factors=(2.0,),
        max_candidates=25,
    )
    assert plan.ok, plan.reasons
    assert plan.selected is not None
    assert plan.selected.maneuver.topology != TOPOLOGY_FORWARD_S_CURVE
    rows = sample_maneuver(plan.selected.maneuver)
    residual = abs(
        math.degrees(
            math.atan2(
                math.sin(rows[-1][3] - goal[2]),
                math.cos(rows[-1][3] - goal[2]),
            )
        )
    )
    assert residual <= 1e-3, "another family must deliver the requested heading"
    # Every accepted candidate is consistent with its family capability.
    for candidate in plan.candidates:
        if not candidate.feasible:
            continue
        rows = sample_maneuver(candidate.maneuver)
        terminal = rows[-1][3]
        residual = abs(
            math.degrees(
                math.atan2(
                    math.sin(terminal - goal[2]),
                    math.cos(terminal - goal[2]),
                )
            )
        )
        capability = TOPOLOGY_TERMINAL_HEADING_CAPABILITY[
            candidate.maneuver.topology
        ]
        if capability == TERMINAL_HEADING_CONTROLLED:
            assert residual <= 1e-3
        else:
            assert capability == TERMINAL_HEADING_PRESERVED
            assert residual <= 2.0 + 1e-6


def test_case_b_same_heading_s_curve_still_selectable():
    start = (-4.0633, -17.1743, math.radians(-89.7112))
    goal = (-4.0, -19.0, start[2])
    telemetry = {
        "evidence_valid": True,
        "support_envelope_deg": 31.99,
        "forward_support_status": "MEASURED_AND_SUPPORTED",
        "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
        "reverse_support_envelope_deg": None,
    }
    plan = plan_reposition(
        start_pose=start,
        goal_pose=goal,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=FAR_POLYGON,
        entry_route_length_m=4.0,
        total_budget_m=15.0,
        telemetry=telemetry,
        prefer_topologies=(TOPOLOGY_FORWARD_S_CURVE,),
        radius_factors=(2.0,),
        max_candidates=40,
    )
    assert plan.ok, plan.reasons
    assert plan.selected.maneuver.topology == TOPOLOGY_FORWARD_S_CURVE


# --------------------------------------------------------------------------- #
# Case C: search fairness, budget, duplicates, determinism
# --------------------------------------------------------------------------- #
def _synthetic_records():
    records = []
    index = 0
    for tier in (0, 1, 3):
        for lat in (-1.0, 0.0, 1.0):
            for lon in (0.0, 1.0):
                for hdg in (-3.0, 0.0, 3.0):
                    records.append(
                        {
                            "pose": (float(index), 0.0, 0.0),
                            "pose_meta": {"x": index, "y": 0.0, "yaw_deg": 0.0},
                            "tier": tier,
                            "lateral_offset_m": lat,
                            "longitudinal_offset_m": lon,
                            "heading_offset_deg": hdg,
                            "priority": (tier, float(index)),
                        }
                    )
                    index += 1
    return records


def test_case_c_fair_order_interleaves_tiers_headings_and_is_deterministic():
    records = _synthetic_records()
    first = em._fair_pose_order(records)
    second = em._fair_pose_order(list(reversed(records)))
    assert [item["pose"] for item in first] == [item["pose"] for item in second]
    first_nine = first[:9]
    assert {item["tier"] for item in first_nine} == {0, 1, 3}
    assert {item["heading_offset_deg"] for item in first_nine} == {-3.0, 0.0, 3.0}
    first_positions = {
        (item["lateral_offset_m"], item["longitudinal_offset_m"])
        for item in first[:27]
    }
    assert len(first_positions) >= 3
    assert len(first) == len(records)


def test_case_c_duplicates_and_budget_are_explicit_and_fair(monkeypatch):
    target, obstacles, production_route = _bay03_inputs()
    calls: list[tuple] = []
    selector = _selector(accept_pose=None, calls=calls)
    # lateral 0.0 is repeated: the duplicate grid cell must be diagnosed and
    # must not consume a selector invocation.
    staging = _search(
        monkeypatch,
        target=target,
        obstacles=obstacles,
        production_route=production_route,
        selector=selector,
        screen=_fake_screen(ready_poses=()),
        lateral_offsets=(0.0, 0.0, 1.0),
        longitudinal_offsets=(0.0, 1.0),
        heading_offsets_deg=(0.0,),
        max_poses=6,
        max_selector_invocations=1,
    )
    counts = staging["disposition_counts"]
    assert counts.get(STAGING_DISPOSITION_DUPLICATE) == 2
    assert staging["selector_invocations"] == 1
    assert len(calls) == 1
    assert counts.get(STAGING_DISPOSITION_ORDERED_AFTER_BUDGET, 0) >= 1
    # A two-tier grid with budget 2 must sample both compatibility groups.
    topo_calls: list[tuple] = []
    topo_selector = _selector(accept_pose=None, calls=topo_calls)

    def two_tier_screen(**kwargs):
        pose = tuple(float(v) for v in kwargs["pose"])
        ready = abs(pose[0] + 3.4) < 1e-3 and abs(pose[1] + 16.19) < 1e-3
        return {
            "generation_error": None,
            "validated_count": 1 if ready else 0,
            "ready": ready,
            "best": (
                {
                    "candidate_id": "READY",
                    "margins": {
                        "preview_clearance_margin_m": 0.10,
                        "preview_cross_track_margin_m": 0.4,
                        "route_clearance_margin_m": 0.3,
                        "steer_margin_deg": 14.0,
                    },
                }
                if ready
                else None
            ),
            "gap": None,
            "reasons": [],
        }

    staging2 = _search(
        monkeypatch,
        target=target,
        obstacles=obstacles,
        production_route=production_route,
        selector=topo_selector,
        screen=two_tier_screen,
        lateral_offsets=(-0.6, 0.0, 0.6),
        longitudinal_offsets=(0.0, 1.0),
        heading_offsets_deg=(0.0,),
        max_poses=6,
        max_selector_invocations=2,
    )
    assert staging2["selector_invocations"] == 2
    assert len(topo_calls) == 2


def test_case_c_compatibility_probe_is_bounded_and_explicit(monkeypatch):
    target, obstacles, production_route = _bay03_inputs()
    seen: list[int] = []

    def probe_screen(**kwargs):
        seen.append(int(kwargs["max_reachable_maneuvers"]))
        return {
            "generation_error": None,
            "validated_count": 0,
            "ready": False,
            "best": None,
            "gap": None,
            "reasons": [],
        }

    staging = _search(
        monkeypatch,
        target=target,
        obstacles=obstacles,
        production_route=production_route,
        selector=_selector(),
        screen=probe_screen,
        max_poses=1,
        max_selector_invocations=1,
    )
    assert seen == [DEFAULT_STAGING_COMPATIBILITY_PROBE_MANEUVERS]
    assert staging["search_bounds"]["compatibility_probe_maneuvers"] == (
        DEFAULT_STAGING_COMPATIBILITY_PROBE_MANEUVERS
    )
    assert staging["search_bounds"]["effective_reachable_maneuvers"] == (
        DEFAULT_STAGING_COMPATIBILITY_PROBE_MANEUVERS
    )

    seen.clear()
    staging = _search(
        monkeypatch,
        target=target,
        obstacles=obstacles,
        production_route=production_route,
        selector=_selector(),
        screen=probe_screen,
        max_poses=1,
        max_selector_invocations=1,
        compatibility_probe_maneuvers=0,
    )
    assert seen == [0]


def test_case_c_joint_selector_fair_subset_across_heading(monkeypatch):
    rows = []
    for heading in (-10.0, 0.0, 10.0):
        for lateral in (-0.5, 0.0, 0.5):
            row = _nominal_row(
                (-4.0 + lateral, -16.19, math.radians(-90.0 + heading)),
                candidate_id=f"H{heading:+.0f}L{lateral:+.1f}",
            )
            row["longitudinal_offset_m"] = 1.0
            row["lateral_offset_m"] = lateral
            row["heading_offset_deg"] = heading
            rows.append(row)

    def failing_planner(**kwargs):
        return SimpleNamespace(
            ok=False,
            status="INFEASIBLE",
            reasons=("no_feasible",),
            selected=None,
        )

    selections = []
    for _ in range(2):
        selections.append(
            joint.select_robust_staging(
                task_id="cap18-03-08-22-joint-fair",
                staging_result={
                    "status": "EXECUTABLE_STAGING_FOUND",
                    "candidates": rows,
                    "selector_invocations": 9,
                    "search_bounds": {"poses_enumerated": 9},
                },
                current_pose=CURRENT,
                footprint=PARKING_FOOTPRINT,
                obstacle_points=FAR_OBSTACLES,
                bay_polygon=tuple(BAY03_POLYGON),
                entry_route_selector=_selector(),
                closed_loop_evidence=SimpleNamespace(),
                evidence_expectation=SimpleNamespace(),
                evidence_validity=_validity(),
                tolerances=EntryTolerances(),
                budget=EntryBudget(),
                telemetry={"evidence_valid": True},
                endpoint_scenarios=[
                    joint.EndpointScenario(
                        "zero",
                        joint.EndpointError(0.0, 0.0, 0.0),
                        joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
                    )
                ],
                restaging_planner=failing_planner,
                max_candidates=3,
                stop_on_first_robust=False,
            )
        )
    first, second = selections
    assert first.status == joint.JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
    assert len(first.evaluations) == 3
    headings = [
        round(math.degrees(item.nominal.pose[2]) + 90.0, 1)
        for item in first.evaluations
    ]
    assert set(headings) == {-10.0, 0.0, 10.0}
    assert [item.nominal.candidate_id for item in first.evaluations] == [
        item.nominal.candidate_id for item in second.evaluations
    ]
    dispositions = first.stats["candidate_dispositions"]
    assert sum(
        1
        for item in dispositions
        if item["disposition"] == STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED
    ) == 3
    assert sum(
        1
        for item in dispositions
        if item["disposition"] == STAGING_DISPOSITION_UNASSESSED
    ) == 6


def test_case_c_budget_exhaustion_distinguishes_uninvoked(monkeypatch):
    target, obstacles, production_route = _bay03_inputs()
    calls: list[tuple] = []
    staging = _search(
        monkeypatch,
        target=target,
        obstacles=obstacles,
        production_route=production_route,
        selector=_selector(accept_pose=None, calls=calls),
        screen=_fake_screen(),
        max_poses=105,
        max_selector_invocations=3,
    )
    counts = staging["disposition_counts"]
    assert staging["selector_invocations"] == 3
    assert counts.get(STAGING_DISPOSITION_ORDERED_AFTER_BUDGET) == 102
    assert staging["search_bounds"]["uninvoked_pose_count"] == 102
    assert staging["search_bounds"]["domain_exhausted"] is False


def test_case_c_not_generated_is_distinguished_from_ordered_after_budget(monkeypatch):
    target, obstacles, production_route = _bay03_inputs()
    staging = _search(
        monkeypatch,
        target=target,
        obstacles=obstacles,
        production_route=production_route,
        selector=_selector(),
        screen=_fake_screen(),
        max_poses=4,
        max_selector_invocations=4,
    )
    counts = staging["disposition_counts"]
    assert staging["poses_checked"] == 4
    assert counts.get(STAGING_DISPOSITION_NOT_GENERATED) == 105 - 4


def test_case_c_selector_rejection_disposition(monkeypatch):
    target, obstacles, production_route = _bay03_inputs()
    staging = _search(
        monkeypatch,
        target=target,
        obstacles=obstacles,
        production_route=production_route,
        selector=_selector(accept_pose=(-999.0, -999.0, 0.0)),
        screen=_fake_screen(),
        max_poses=2,
        max_selector_invocations=2,
    )
    assert staging["status"] == "SEARCH_BUDGET_EXHAUSTED"
    counts = staging["disposition_counts"]
    assert counts.get(STAGING_DISPOSITION_ENTRY_SELECTOR_REJECTED) == 2


# --------------------------------------------------------------------------- #
# Case D: negative joint qualification stays fail-closed
# --------------------------------------------------------------------------- #
def _nominal_row(pose, candidate_id="NOMINAL"):
    return {
        "pose": {
            "x": pose[0],
            "y": pose[1],
            "yaw_deg": math.degrees(pose[2]),
        },
        "candidate_id": candidate_id,
        "family": "FAKE",
        "production_route_hash": f"route-{candidate_id}",
        "route_length_m": 8.0,
        "predicted_executed_clearance_m": 0.25,
        "min_obstacle_clearance_m": 0.4,
        "required_steer_deg": 30.0,
        "margins": {"steer_margin_deg": 15.0},
        "start_heading_error_deg": 0.2,
        "start_offset_m": 0.0,
        "execution_ready": True,
        "overall_reachability": "FEASIBLE_CLOSED_LOOP",
    }


def test_case_d_endpoint_failure_is_not_returned_robust():
    planner = SimpleNamespace(
        ok=True,
        status="FEASIBLE",
        reasons=(),
        selected=SimpleNamespace(
            maneuver=SimpleNamespace(
                maneuver_id="FORWARD_S_CURVE_TEST",
                topology=TOPOLOGY_FORWARD_S_CURVE,
                gear_sequence=("REVERSE", "FORWARD"),
                path_length_m=3.3,
            ),
            endpoint_position_error_m=0.0,
            endpoint_heading_error_deg=0.2,
            min_obstacle_clearance_m=0.3,
            remaining_budget_m=5.0,
        ),
    )
    selection = joint.select_robust_staging(
        task_id="cap18-03-08-22",
        staging_result={
            "status": "EXECUTABLE_STAGING_FOUND",
            "candidates": [_nominal_row(KNOWN_POSE)],
            "selector_invocations": 1,
            "search_bounds": {"poses_enumerated": 1},
        },
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=_selector(accept_pose=None, clearance=0.15),
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        telemetry={"evidence_valid": True},
        endpoint_scenarios=[
            joint.EndpointScenario(
                "bad_endpoint",
                joint.EndpointError(0.0, 0.0, 1.0),
                joint.ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
            )
        ],
        restaging_planner=lambda **kwargs: planner,
        stop_on_first_robust=False,
    )
    assert selection.status != joint.JOINT_STATUS_ROBUST_EXECUTABLE
    assert selection.robust is False
    assert selection.selected is None
    assert any(
        item["disposition"] == STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED
        for item in selection.stats["candidate_dispositions"]
    )


def test_case_d_evidence_gate_fails_closed_without_selector_calls():
    selector = _selector(accept_pose=None)
    selection = joint.select_robust_staging(
        task_id="cap18-03-08-22",
        staging_result={
            "status": "EXECUTABLE_STAGING_FOUND",
            "candidates": [_nominal_row(KNOWN_POSE)],
            "selector_invocations": 1,
            "search_bounds": {"poses_enumerated": 1},
        },
        current_pose=CURRENT,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        bay_polygon=tuple(BAY03_POLYGON),
        entry_route_selector=selector,
        closed_loop_evidence=SimpleNamespace(),
        evidence_expectation=SimpleNamespace(),
        evidence_validity=_validity(False, ("evidence_expired",)),
    )
    assert selection.status == joint.JOINT_STATUS_EVIDENCE_INSUFFICIENT
    assert selection.selected is None
    assert selector.calls == []  # type: ignore[attr-defined]


# --------------------------------------------------------------------------- #
# Case E: generalization to another scene position / target orientation
# --------------------------------------------------------------------------- #
def test_case_e_generalizes_to_another_reference_and_orientation(monkeypatch):
    reference = (2.0, 3.0)
    heading = math.radians(30.0)
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    target_pose = (
        reference[0] - forward[0] * 0.5,
        reference[1] - forward[1] * 0.5,
        heading,
    )
    calls: list[tuple] = []
    selector = _selector(accept_pose=target_pose, calls=calls)
    production_route = SimpleNamespace(
        bay_id="test_bay",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        points=(
            reference,
            (
                reference[0] + forward[0] * 1.5,
                reference[1] + forward[1] * 1.5,
            ),
            (
                reference[0] + forward[0] * 3.0,
                reference[1] + forward[1] * 3.0,
            ),
            (
                reference[0] + forward[0] * 4.5,
                reference[1] + forward[1] * 4.5,
            ),
        ),
        length_m=5.0,
        target_pose=(
            reference[0] + forward[0] * 4.5,
            reference[1] + forward[1] * 4.5,
        ),
        target_heading_rad=heading,
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
    )
    monkeypatch.setattr(em, "_screen_staging_pose", _fake_screen())
    result = find_executable_entry_staging_pose(
        task_id="cap18-03-08-22-general",
        current_pose=(
            reference[0] - forward[0] * 1.2,
            reference[1] - forward[1] * 1.2,
            heading,
        ),
        production_route=production_route,
        entry_xy=production_route.points[1],
        target_pose=production_route.target_pose,
        target_heading_rad=heading,
        bay_polygon=tuple(BAY03_POLYGON),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=FAR_OBSTACLES,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_reference_xy=reference,
        alignment_reference_heading_rad=heading,
        closed_loop_evidence=SimpleNamespace(),
        entry_route_selector=selector,
        evidence_validity=_validity(),
        lateral_offsets=(-0.6, 0.0, 0.6),
        longitudinal_offsets=(0.0, 0.5, 1.0),
        heading_offsets_deg=(0.0, -5.0, 5.0),
        max_poses=27,
        max_selector_invocations=8,
        max_scene_maneuvers=0,
        max_reachable_maneuvers=0,
        compatibility_probe_maneuvers=0,
        require_tracking_preview=True,
        stop_on_first=False,
        max_candidates=None,
    )
    assert result["selector_invocations"] <= 8
    assert result["pose_dispositions"]
    # The rotated reference pose exists in the generated domain and is invoked.
    expected_pose = (
        reference[0] + left[0] * 0.0 - forward[0] * 0.5,
        reference[1] + left[1] * 0.0 - forward[1] * 0.5,
        heading,
    )
    assert any(_close(pose, expected_pose, tol=5e-3) for pose in calls)
    assert result["selected"] is not None
    selected_pose = (
        result["selected"]["pose"]["x"],
        result["selected"]["pose"]["y"],
        math.radians(result["selected"]["pose"]["yaw_deg"]),
    )
    assert _close(selected_pose, expected_pose, tol=5e-3)


def test_case_e_heading_capability_generalizes_to_other_orientation():
    start = (1.0, 2.0, math.radians(30.0))
    same = (2.0, 2.5, start[2])
    rotated = (2.0, 2.5, math.radians(40.0))  # 10 deg change
    same_maneuvers = derive_reposition_maneuvers(
        start_pose=start,
        goal_pose=same,
        radius_factors=(2.0,),
        max_candidates=120,
        include_reeds_shepp=False,
    )
    assert any(m.topology == TOPOLOGY_FORWARD_S_CURVE for m in same_maneuvers)
    rotated_maneuvers = derive_reposition_maneuvers(
        start_pose=start,
        goal_pose=rotated,
        radius_factors=(2.0,),
        max_candidates=120,
        include_reeds_shepp=False,
    )
    assert not any(
        m.topology == TOPOLOGY_FORWARD_S_CURVE for m in rotated_maneuvers
    )
