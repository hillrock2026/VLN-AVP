"""CAP-16-01-03-01: scene-derived multi-candidate Entry planner tests.

The fixtures are the real CAP-16-01-02A run-04 Alignment poses and the
measured bay-03 obstacle probe. No CARLA, Kernel or motion is involved; the
real Entry execution is a separate authorized run and is not claimed here.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target, bay11_alignment_target
from vln.carla.entry_maneuvers import (
    ENTRY_CANDIDATE_NOT_EXECUTABLE,
    ENTRY_CANDIDATE_REJECTED,
    ENTRY_CANDIDATE_UNKNOWN,
    ENTRY_CANDIDATE_VALIDATED,
    ENTRY_SELECTION_INFEASIBLE,
    ENTRY_SELECTION_SELECTED,
    ENTRY_SELECTION_UNKNOWN,
    ENTRY_EXECUTABLE_DIRECTIONS,
    build_entry_route_from_points,
    generate_entry_candidates,
    select_entry_route,
)
from vln.carla.entry_route import route_geometry_audit
from vln.carla.entry_scene import (
    build_bay03_entry_route,
    build_bay03_entry_route_selected,
    build_bay11_entry_route,
    build_bay11_entry_route_selected,
)
from vln.carla.parking_verdict import (
    BAY03_ID,
    BAY03_POLYGON,
    BAY11_ID,
    BAY11_POLYGON,
    BAY11_SLOT_NODE_ID,
    PARKING_FOOTPRINT,
    PARKING_SLOT_NODE_ID,
)
from vln.carla.underground_carpark_parking import (
    BAY11_ARC_START_XY,
    BAY11_SLOT_XY,
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.entry_recovery import evaluate_entry_start_feasibility

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN04 = REPO_ROOT / "docs/evidence/cap-16-01-02a/carla/run-04-live-pipeline"
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"

pytestmark = pytest.mark.skipif(
    not (RUN04 / "alignment/alignment_state_final.json").is_file()
    or not PROBE.is_file(),
    reason="real CAP-16-01-02A run-04 / geometry-probe evidence is absent",
)

INITIAL_POSE = (-4.0344, -17.049, math.radians(-88.8152))
FINAL_POSE = (-4.0633, -17.1743, math.radians(-89.7109))
# CAP-16-02-03-01 widened candidate generation: the old south-facing
# "infeasible" pose (-4.7, -17.2, -90 deg) now has a feasible radius-adaptive
# arc. A north-facing pose at the same point needs a forward-only turn greater
# than 180 deg, which no bounded candidate can make, so it remains a genuine
# no-feasible-candidate case for the fail-closed tests.
INFEASIBLE_POSE = (-4.7, -17.2, math.pi / 2)


@pytest.fixture(scope="module")
def obstacles() -> tuple[tuple[float, float], ...]:
    payload = json.loads(PROBE.read_text(encoding="utf-8"))
    return tuple(
        (float(point[0]), float(point[1]))
        for point in payload["obstacle_points"]
    )


@pytest.fixture(scope="module")
def bay03_target(obstacles):
    return bay03_alignment_target(
        task_id="cap16-01-03-01-test", obstacle_points=obstacles
    )


@pytest.fixture(scope="module")
def final_fixed(obstacles):
    return build_bay03_entry_route(
        task_id="cap16-01-03-01-test",
        actual_pose=FINAL_POSE,
        obstacle_points=obstacles,
    )


@pytest.fixture(scope="module")
def final_selection(final_fixed, obstacles, bay03_target):
    route, _audit = final_fixed
    return select_entry_route(
        task_id="cap16-01-03-01-test",
        start_pose=FINAL_POSE,
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_target=bay03_target,
    )


# --------------------------------------------------------------------------- #
# Diagnosis regression
# --------------------------------------------------------------------------- #


def test_run04_diagnosis_is_locked_by_real_geometry(final_fixed):
    route, audit = final_fixed
    assert route.length_m == pytest.approx(8.1008, abs=5e-4)
    assert audit["ok"] is False
    assert audit["reasons"] == ["required_steer_exceeds_limit:47.774"]
    assert audit["turn"]["max_required_steer_deg"] == pytest.approx(47.774, abs=5e-3)
    assert audit["turn"]["min_radius_m"] == pytest.approx(2.723, abs=5e-3)
    worst = max(
        audit["turn"]["vertices"], key=lambda item: item["required_steer_deg"]
    )
    assert worst["index"] == 1
    assert worst["turn_deg"] == pytest.approx(7.635, abs=5e-3)
    # The validated arc itself is feasible at its first arc sample; the final
    # straight needs less steer. The kink at index 1 is the only violation.
    first_arc = next(
        vertex for vertex in audit["turn"]["vertices"] if vertex["index"] == 2
    )
    assert first_arc["required_steer_deg"] == pytest.approx(40.121, abs=5e-3)
    assert first_arc["radius_m"] == pytest.approx(3.56, abs=1e-3)
    assert audit["min_obstacle_clearance_m"] >= 0.20
    assert audit["terminal_footprint_inside_bay"] is True


def test_initial_alignment_pose_was_entry_feasible(obstacles, bay03_target):
    feasibility = evaluate_entry_start_feasibility(
        target=bay03_target, pose=INITIAL_POSE, task_id="cap16-01-03-01-test"
    )
    assert feasibility.ok is True
    assert feasibility.selected_candidate_id == "PRODUCTION_ROUTE"
    assert feasibility.required_steer_deg == pytest.approx(40.121, abs=5e-3)


# --------------------------------------------------------------------------- #
# 1-2. Multiple candidates and geometric diversity
# --------------------------------------------------------------------------- #


def test_multiple_candidates_generated_from_same_scene(final_selection):
    assert final_selection.status == ENTRY_SELECTION_SELECTED
    counts = final_selection.counts()
    assert counts["generated"] > 10
    families = {item.family for item in final_selection.candidates}
    assert "PRODUCTION_ROUTE" in families
    assert "ARC_INSERTION" in families
    insertions = [
        item
        for item in final_selection.candidates
        if item.family == "ARC_INSERTION"
    ]
    assert len(insertions) >= 5


def test_candidate_diversity_comes_from_geometric_parameters(final_selection):
    # CAP-16-01-04: the straight cut-in ARC_INSERTION family carries a tangent
    # kink whose local curvature demand exceeds the 45 deg limit, so the
    # validated geometric diversity now comes from the C1 tangent family.
    insertions = [
        item
        for item in final_selection.candidates
        if item.family == "ARC_INSERTION_TANGENT"
        and item.status == ENTRY_CANDIDATE_VALIDATED
    ]
    assert len(insertions) >= 3
    assert len({item.candidate_id for item in insertions}) == len(insertions)
    assert len({item.route.route_hash for item in insertions}) >= 3
    assert len({item.required_steer_deg for item in insertions}) >= 3
    assert len({item.route_length_m for item in insertions}) >= 3


# --------------------------------------------------------------------------- #
# 3-6. Rejection categories
# --------------------------------------------------------------------------- #


def test_steering_limit_violation_is_rejected(final_selection):
    production = next(
        item
        for item in final_selection.candidates
        if item.candidate_id == "PRODUCTION_ROUTE"
    )
    assert production.status == ENTRY_CANDIDATE_REJECTED
    assert any(
        reason.startswith("required_steer_exceeds_limit:47.774")
        for reason in production.reasons
    )
    for item in final_selection.candidates:
        if item.status == ENTRY_CANDIDATE_VALIDATED:
            assert item.required_steer_deg <= 45.0 + 1e-9
            assert item.min_radius_m >= 3.0 - 1e-9


def _synthetic_route(points, target_pose, target_heading, bay_polygon, obstacles):
    return build_entry_route_from_points(
        task_id="cap16-01-03-01-synthetic",
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        approach_node_id="park_entry",
        start_pose=(points[0][0], points[0][1], 0.0),
        points=points,
        target_pose=target_pose,
        target_heading_rad=target_heading,
        bay_polygon=bay_polygon,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        source="synthetic test route",
    )


def test_kinematically_infeasible_path_is_rejected():
    route = _synthetic_route(
        [(0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (1.0, 2.0)],
        target_pose=(1.0, 2.0),
        target_heading=math.pi / 2.0,
        bay_polygon=((-1.0, -1.0), (5.0, -1.0), (5.0, 5.0), (-1.0, 5.0)),
        obstacles=((100.0, 100.0),),
    )
    audit = route_geometry_audit(route)
    assert audit["ok"] is False
    assert any(
        reason.startswith("required_steer_exceeds_limit")
        for reason in audit["reasons"]
    )


def test_boundary_collision_is_rejected():
    route = _synthetic_route(
        [(0.0, 0.0), (0.0, 1.0), (0.0, 2.0)],
        target_pose=(0.0, 2.0),
        target_heading=math.pi / 2.0,
        bay_polygon=((10.0, 10.0), (11.0, 10.0), (11.0, 11.0), (10.0, 11.0)),
        obstacles=((100.0, 100.0),),
    )
    audit = route_geometry_audit(route)
    assert audit["ok"] is False
    assert "terminal_footprint_not_inside_bay" in audit["reasons"]


def test_obstacle_collision_is_rejected():
    route = _synthetic_route(
        [(0.0, 0.0), (0.0, 1.0), (0.0, 2.0)],
        target_pose=(0.0, 2.0),
        target_heading=math.pi / 2.0,
        bay_polygon=((-5.0, -5.0), (5.0, -5.0), (5.0, 8.0), (-5.0, 8.0)),
        obstacles=((1.1, 1.0),),
    )
    audit = route_geometry_audit(route)
    assert audit["ok"] is False
    assert any(
        reason.startswith("obstacle_clearance_at_s")
        for reason in audit["reasons"]
    )
    # The real scene also rejects the deepest arc insertions on clearance.
    final_route, _ = build_bay03_entry_route(
        task_id="cap16-01-03-01-test",
        actual_pose=FINAL_POSE,
        obstacle_points=tuple(
            (float(point[0]), float(point[1]))
            for point in json.loads(
                PROBE.read_text(encoding="utf-8")
            )["obstacle_points"]
        ),
    )
    candidates = generate_entry_candidates(
        task_id="cap16-01-03-01-test",
        start_pose=FINAL_POSE,
        production_route=final_route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=tuple(
            (float(point[0]), float(point[1]))
            for point in json.loads(
                PROBE.read_text(encoding="utf-8")
            )["obstacle_points"]
        ),
        max_scene_maneuvers=0,
    )
    rejected = [
        item
        for item in candidates
        if item.status == ENTRY_CANDIDATE_REJECTED
        and any(
            reason.startswith("obstacle_clearance")
            for reason in item.reasons
        )
    ]
    assert rejected


# --------------------------------------------------------------------------- #
# 7-8. Unknown evidence and no feasible candidate
# --------------------------------------------------------------------------- #


def test_unknown_clearance_is_never_safe(obstacles):
    route, _ = build_bay03_entry_route(
        task_id="cap16-01-03-01-test",
        actual_pose=FINAL_POSE,
        obstacle_points=(),
    )
    selection = select_entry_route(
        task_id="cap16-01-03-01-test",
        start_pose=FINAL_POSE,
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        include_alignment_replan=False,
    )
    assert selection.status == ENTRY_SELECTION_UNKNOWN
    assert selection.selected is None
    assert all(
        item.status == ENTRY_CANDIDATE_UNKNOWN
        for item in selection.candidates
    )
    assert "entry_clearance_evidence_incomplete" in selection.reasons


def test_no_feasible_candidate_returns_infeasible_without_fallback(bay03_target):
    route, _ = build_bay03_entry_route(
        task_id="cap16-01-03-01-test",
        actual_pose=INFEASIBLE_POSE,
        obstacle_points=bay03_target.obstacle_points,
    )
    selection = select_entry_route(
        task_id="cap16-01-03-01-test",
        start_pose=INFEASIBLE_POSE,
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=bay03_target.obstacle_points,
        alignment_target=bay03_target,
    )
    assert selection.status == ENTRY_SELECTION_INFEASIBLE
    assert selection.selected is None
    assert any(
        reason.startswith("no_feasible_executable_entry_candidate")
        for reason in selection.reasons
    )
    assert selection.counts()["rejected"] > 0


# --------------------------------------------------------------------------- #
# 9-10. Pose and bay-geometry dependence
# --------------------------------------------------------------------------- #


def test_different_ego_poses_produce_different_candidates(
    final_selection, obstacles, bay03_target
):
    initial_route, _ = build_bay03_entry_route(
        task_id="cap16-01-03-01-test",
        actual_pose=INITIAL_POSE,
        obstacle_points=obstacles,
    )
    initial = select_entry_route(
        task_id="cap16-01-03-01-test",
        start_pose=INITIAL_POSE,
        production_route=initial_route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        alignment_target=bay03_target,
    )
    assert initial.status == ENTRY_SELECTION_SELECTED
    assert initial.selected.candidate_id == "PRODUCTION_ROUTE"
    assert final_selection.selected.candidate_id != initial.selected.candidate_id
    assert (
        initial.selected.route.route_hash
        != final_selection.selected.route.route_hash
    )


def test_different_bay_geometry_produces_different_candidates(obstacles):
    target = bay11_alignment_target(task_id="cap16-01-03-01-bay11")
    start = (
        float(target.reference_xy[0]),
        float(target.reference_xy[1]),
        float(target.reference_heading_rad),
    )
    route, audit = build_bay11_entry_route(
        task_id="cap16-01-03-01-bay11",
        actual_pose=start,
        obstacle_points=obstacles,
    )
    assert route.bay_id == BAY11_ID
    assert route.slot_node_id == BAY11_SLOT_NODE_ID
    assert route.target_pose == BAY11_SLOT_XY
    selection = select_entry_route(
        task_id="cap16-01-03-01-bay11",
        start_pose=start,
        production_route=route,
        entry_xy=BAY11_ARC_START_XY,
        target_pose=BAY11_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY11_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        alignment_target=target,
    )
    bay11_ids = {item.candidate_id for item in selection.candidates}
    bay03_route, _ = build_bay03_entry_route(
        task_id="cap16-01-03-01-test",
        actual_pose=start,
        obstacle_points=obstacles,
    )
    assert all(
        item.route is None or item.route.bay_id == BAY11_ID
        for item in selection.candidates
    )
    assert bay11_ids
    assert bay03_route.bay_id == BAY03_ID
    if selection.selected is not None:
        assert selection.selected.route.bay_id == BAY11_ID
        assert selection.selected.route.points != bay03_route.points


# --------------------------------------------------------------------------- #
# 11. Explicit Alignment replanning requirement
# --------------------------------------------------------------------------- #


def test_infeasible_pose_exposes_alignment_replan_requirement(bay03_target):
    feasibility = evaluate_entry_start_feasibility(
        target=bay03_target,
        pose=INFEASIBLE_POSE,
        task_id="cap16-01-03-01-test",
    )
    assert feasibility.ok is False
    requirement = feasibility.alignment_replan_required
    assert requirement is not None
    assert requirement["required"] is True
    assert requirement["reason"] in (
        "entry_requires_a_different_alignment_terminal_pose",
        "no_feasible_alignment_terminal_pose_found",
    )
    assert requirement["current_pose"]["x"] == pytest.approx(
        INFEASIBLE_POSE[0], abs=1e-3
    )
    if requirement["reason"] == (
        "entry_requires_a_different_alignment_terminal_pose"
    ):
        suggested = requirement["suggested_pose"]
        # The requirement is evidence only: the current pose is unchanged.
        assert requirement["current_pose"]["x"] == pytest.approx(
            INFEASIBLE_POSE[0], abs=1e-3
        )
        # The suggested pose is inside the measured Alignment region.
        assert (
            bay03_target.region_x_min - 1e-6
            <= suggested["x"]
            <= bay03_target.region_x_max + 1e-6
        )
        assert (
            bay03_target.region_y_min - 1e-6
            <= suggested["y"]
            <= bay03_target.region_y_max + 1e-6
        )
        assert requirement["feasible_pose_count"] >= 1
        assert requirement["delta_from_current_m"] > 0.0


# --------------------------------------------------------------------------- #
# 12. Production-chain consistency and constraint satisfaction
# --------------------------------------------------------------------------- #


def test_selected_candidate_satisfies_existing_constraints(
    final_selection, bay03_target
):
    selected = final_selection.selected
    assert selected is not None
    assert selected.status == ENTRY_CANDIDATE_VALIDATED
    assert selected.execution_supported is True
    assert selected.required_steer_deg <= 45.0 + 1e-9
    assert selected.min_radius_m >= 3.0 - 1e-9
    assert selected.min_clearance_m >= 0.20 - 1e-9
    assert selected.audit["terminal_footprint_inside_bay"] is True
    assert selected.route.target_pose == pytest.approx(PARKING_SLOT_XY)
    assert selected.route.target_heading_rad == pytest.approx(
        PARKING_SLOT_HEADING_RAD
    )
    assert selected.route.start_pose == pytest.approx(FINAL_POSE)
    # The route is a production EntryRoute with the production audit contract.
    audit = route_geometry_audit(selected.route)
    assert audit["ok"] is True
    # The selected route is forward-only and within the Entry budget.
    assert ENTRY_EXECUTABLE_DIRECTIONS == frozenset({"FORWARD"})
    assert selected.directions == ("FORWARD",)
    assert selected.route.length_m <= EntryBudget().max_total_distance_m
    assert len(selected.route.segments) <= EntryBudget().max_segments
    # No candidate that is not execution-supported may be selected.
    assert all(
        not item.selected
        for item in final_selection.candidates
        if item.status == ENTRY_CANDIDATE_NOT_EXECUTABLE
    )


def test_alignment_feasibility_uses_the_selected_route(obstacles, bay03_target):
    initial = evaluate_entry_start_feasibility(
        target=bay03_target, pose=INITIAL_POSE, task_id="t1"
    )
    final = evaluate_entry_start_feasibility(
        target=bay03_target, pose=FINAL_POSE, task_id="t2"
    )
    assert initial.ok is True and initial.selected_candidate_id == "PRODUCTION_ROUTE"
    assert final.ok is True
    assert final.selected_candidate_id is not None
    # CAP-16-02-03-01: the final pose now selects a scene-derived radius-adaptive
    # arc (larger radius, command-feasible) instead of a cubic cut-in onto the
    # validated 3.56 m arc. The contract under test is that the selected route
    # is the one the Alignment feasibility check saw, not a specific family.
    assert final.selected_candidate_id.startswith(
        ("ARC_ADAPTIVE_", "ARC_LINE_ARC_", "ARC_INSERTION_")
    )
    assert final.required_steer_deg <= 45.0 + 1e-9
    assert final.selection_status == "SELECTED"
    assert final.candidate_count == len(
        generate_entry_candidates(
            task_id="t2",
            start_pose=FINAL_POSE,
            production_route=build_bay03_entry_route(
                task_id="t2",
                actual_pose=FINAL_POSE,
                obstacle_points=obstacles,
            )[0],
            entry_xy=PARKING_ENTRY_XY,
            target_pose=PARKING_SLOT_XY,
            target_heading_rad=PARKING_SLOT_HEADING_RAD,
            bay_polygon=BAY03_POLYGON,
            footprint=PARKING_FOOTPRINT,
            obstacle_points=obstacles,
        )
    )
    # The selected production wrapper returns the same route/audit contract.
    route, audit = build_bay03_entry_route_selected(
        task_id="t2", actual_pose=FINAL_POSE, obstacle_points=obstacles
    )
    assert audit["ok"] is True
    assert audit["candidate_selection"]["status"] == "SELECTED"
    assert audit["candidate_selection"]["selected_candidate_id"] == (
        final.selected_candidate_id
    )
    assert route.target_pose == pytest.approx(PARKING_SLOT_XY)


def test_selected_wrapper_is_byte_identical_when_profile_route_is_feasible(
    obstacles,
):
    fixed_route, fixed_audit = build_bay03_entry_route(
        task_id="t3", actual_pose=INITIAL_POSE, obstacle_points=obstacles
    )
    selected_route, selected_audit = build_bay03_entry_route_selected(
        task_id="t3", actual_pose=INITIAL_POSE, obstacle_points=obstacles
    )
    assert fixed_audit["ok"] is True
    assert selected_route.route_hash == fixed_route.route_hash
    assert selected_route.points == fixed_route.points
    assert selected_route.route_id == fixed_route.route_id
    assert selected_audit["ok"] is True
    assert (
        selected_audit["candidate_selection"]["selected_candidate_id"]
        == "PRODUCTION_ROUTE"
    )


def test_selected_wrapper_fails_closed_when_nothing_is_feasible(obstacles):
    route, audit = build_bay03_entry_route_selected(
        task_id="t4",
        actual_pose=INFEASIBLE_POSE,
        obstacle_points=obstacles,
    )
    assert audit["ok"] is False
    selection = audit["candidate_selection"]
    assert selection["status"] == ENTRY_SELECTION_INFEASIBLE
    assert selection["selected"] is None
    assert selection["counts"]["validated"] == 0
    assert any(
        reason.startswith("no_feasible_executable_entry_candidate")
        for reason in selection["reasons"]
    )
    # The profile route is returned only for evidence; its audit is not ok,
    # so the Entry executor's route-audit guard refuses to authorize it.
    assert audit["reasons"]