"""Focused tests for the CAP-12-03-07-03-03I-03-01 bounded Hybrid A* connector.

All scenes are synthetic and offline; the production evaluator is exercised
where a final verdict is required. No CARLA connection.
"""

from __future__ import annotations

import math
import random
import types
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.kinodynamic_connector_search import (
    MODE_EXPLORATORY,
    MODE_FAIL_CLOSED,
    STATUS_EXACT_CLOSURE_BLOCKED,
    STATUS_GOAL_REGION_BLOCKED,
    STATUS_NO_PATH,
    STATUS_PATH_FOUND,
    STATUS_SEARCH_LIMIT,
    TERMINATION_BUDGET_EXHAUSTED,
    TERMINATION_CLOSURE_BLOCKED,
    TERMINATION_FAILED,
    TERMINATION_GOAL_REGION_BLOCKED,
    TERMINATION_NO_PATH,
    TERMINATION_ROUTE_FOUND,
    ConnectorSearchConfig,
    _BlockedMask,
    _first_blocking_cell,
    plan_kinodynamic_connector,
)
from vln.carla.north_strip_w6_reassessment import Boundary, W6Inputs
from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    Pose2D,
    SearchInputs,
    sample_primitives,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_approach_planning import (
    CLASS_FEASIBLE,
    CLASS_UNKNOWN,
    ConnectorCandidate,
    evaluate_connector,
    plan_scene_approach,
    scene_from_search_inputs,
)
from vln.parking.alignment import AlignmentTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
GENERIC_MODULE = REPO_ROOT / "src/vln/carla/kinodynamic_connector_search.py"
F_MERGED = (
    REPO_ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c/03f-targeted-capture-01/merged_evidence"
)

_ORIGIN = (-40.0, -40.0)
_STEP = 0.2


def _cell(x: float, y: float) -> tuple[int, int]:
    return (
        int(round((x - _ORIGIN[0]) / _STEP)),
        int(round((y - _ORIGIN[1]) / _STEP)),
    )


def _box(x: float, y: float, half: float = 1.0) -> list[tuple[int, int]]:
    cells = []
    steps = int(round(2.0 * half / _STEP)) + 1
    for i in range(steps):
        for j in range(steps):
            cells.append(_cell(x - half + i * _STEP, y - half + j * _STEP))
    return cells


def _inputs(
    *,
    start=(-6.0, -8.0, -90.0),
    known_cells=(),
    unknown_cells=(),
    nx=400,
    ny=400,
):
    statuses = [STATUS_CLEAR] * (nx * ny)
    for ix, iy in known_cells:
        statuses[iy * nx + ix] = STATUS_KNOWN
    for ix, iy in unknown_cells:
        statuses[iy * nx + ix] = STATUS_UNKNOWN
    grid = CellGrid(
        origin_x=_ORIGIN[0],
        origin_y=_ORIGIN[1],
        step_m=_STEP,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )
    start_pose = types.SimpleNamespace(
        x=start[0],
        y=start[1],
        yaw_rad=math.radians(start[2]),
        to_metadata=lambda: {
            "x": start[0],
            "y": start[1],
            "yaw_rad": math.radians(start[2]),
            "start_id": "synthetic",
        },
    )
    w6 = W6Inputs(
        evidence_dir=Path("."),
        start=start_pose,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=types.SimpleNamespace(min_x=-30.0, max_x=30.0, min_y=-30.0, max_y=30.0),
        target_center_xy=(-6.0, -16.0),
        target_heading_rad=math.radians(-90.0),
        edge_y_m=-10.0,
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary("w", "TEST", (-35.0, -35.0), (-35.0, 5.0), 0.2, True),
        south_line=Boundary("s", "TEST", (-40.0, -39.0), (5.0, -39.0), 0.0, False),
        east_visual_boundary=Boundary("e", "TEST", (5.0, -30.0), (5.0, 0.0), 0.0, False),
        wheel_stop_polygon=(
            (-35.0, -40.0),
            (-35.0, -39.8),
            (-34.8, -39.8),
            (-34.8, -40.0),
        ),
        footprint=Footprint(half_length=2.503, half_width=0.94, front_margin=0.3),
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="synthetic test scene",
    )
    return SearchInputs(w6=w6, cells=grid, corridor_geometry={}, source_hashes={})


def _scene(**kwargs):
    return scene_from_search_inputs(_inputs(**kwargs), scene_id="synthetic")


class _Endpoint:
    def __init__(self, x: float, y: float, yaw_deg: float, endpoint_id="goal"):
        self.x = x
        self.y = y
        self.yaw_rad = math.radians(yaw_deg)
        self.endpoint_id = endpoint_id


def _scan(scene, primitives, *, block_unknown=True):
    """Independent re-scan of a merged connector with the production helper."""

    known = unknown = outside = 0
    for primitive in primitives:
        for pose in sample_primitives([primitive], 0.1)[1:]:
            cells = intersected_cells(scene.inputs, pose.x, pose.y, pose.yaw_rad)
            if cells is None:
                outside += 1
                continue
            if any(status == STATUS_KNOWN for _, _, status in cells):
                known += 1
            if any(status == STATUS_UNKNOWN for _, _, status in cells):
                unknown += 1
    return {"known": known, "unknown": unknown, "outside": outside}


def _search(scene, endpoint, **config_kwargs):
    return plan_kinodynamic_connector(
        scene, endpoint, ConnectorSearchConfig(**config_kwargs)
    )


def test_empty_scene_finds_path_and_exact_closure():
    scene = _scene()
    result = _search(scene, _Endpoint(-6.0, -16.0, -90.0))
    assert result.status == STATUS_PATH_FOUND
    assert result.closure_successes >= 1
    assert result.primitives
    assert result.path_length_m == pytest.approx(
        sum(item.length_m for item in result.primitives)
    )
    assert _scan(scene, result.primitives) == {
        "known": 0,
        "unknown": 0,
        "outside": 0,
    }
    end = result.primitives[-1].end
    assert (end.x, end.y) == pytest.approx((-6.0, -16.0))
    assert abs(math.degrees(math.remainder(end.yaw_rad - math.radians(-90.0), 2 * math.pi))) <= 1e-6


def test_single_obstacle_detours():
    known = _box(-6.0, -13.5, half=1.0)
    scene = _scene(known_cells=known)
    result = _search(scene, _Endpoint(-6.0, -20.0, -90.0), max_expansions=4000)
    assert result.status == STATUS_PATH_FOUND
    xs = [primitive.end.x for primitive in result.primitives]
    assert max(xs) - (-6.0) > 1.0 or (-6.0) - min(xs) > 1.0
    assert _scan(scene, result.primitives)["known"] == 0


def test_gate_side_flips_with_obstacle_position():
    def crossing_x(gate_x0, gate_x1):
        cells = []
        for x in [gate_x0 + i * _STEP for i in range(int((gate_x1 - gate_x0) / _STEP) + 1)]:
            for y in (-12.2, -12.0, -11.8):
                cells.append(_cell(x, y))
        scene = _scene(known_cells=cells)
        result = _search(scene, _Endpoint(-6.0, -16.0, -90.0), max_expansions=4000)
        if result.status != STATUS_PATH_FOUND:
            return None
        poses = [primitive.end for primitive in result.primitives]
        crossing = [pose.x for pose in poses if -12.4 <= pose.y <= -11.6]
        assert crossing
        return sum(crossing) / len(crossing)

    east_gap = crossing_x(-9.5, -6.3)
    west_gap = crossing_x(-5.7, -2.5)
    assert east_gap is not None and west_gap is not None
    assert east_gap > -6.0
    assert west_gap < -6.0


def test_known_wall_blocks_and_is_classified():
    cells = []
    for x in [-12.0 + i * _STEP for i in range(int(12.0 / _STEP) + 1)]:
        for y in (-11.2, -11.0, -10.8):
            cells.append(_cell(x, y))
    scene = _scene(known_cells=cells)
    result = _search(scene, _Endpoint(-6.0, -16.0, -90.0), max_expansions=400)
    assert result.status in (STATUS_NO_PATH, STATUS_SEARCH_LIMIT)
    assert result.blocked_known > 0
    assert result.primitives == ()


def test_unknown_fail_closed_blocks():
    unknown = []
    for x in [-12.0 + i * _STEP for i in range(int(12.0 / _STEP) + 1)]:
        for y in (-11.2, -11.0, -10.8):
            unknown.append(_cell(x, y))
    scene = _scene(unknown_cells=unknown)
    result = _search(scene, _Endpoint(-6.0, -16.0, -90.0), max_expansions=400)
    assert result.status in (STATUS_NO_PATH, STATUS_SEARCH_LIMIT)
    assert result.blocked_unknown > 0


def test_unknown_exploratory_allowed_but_never_clear():
    unknown = []
    for x in [-12.0 + i * _STEP for i in range(int(12.0 / _STEP) + 1)]:
        for y in (-11.2, -11.0, -10.8):
            unknown.append(_cell(x, y))
    scene = _scene(unknown_cells=unknown)
    endpoint = _Endpoint(-6.0, -16.0, -90.0)
    result = plan_kinodynamic_connector(
        scene,
        endpoint,
        ConnectorSearchConfig(mode=MODE_EXPLORATORY, max_expansions=4000),
    )
    assert result.status == STATUS_PATH_FOUND
    assert _scan(scene, result.primitives)["unknown"] > 0
    candidate = ConnectorCandidate(
        candidate_id="exploratory",
        family_id="HYBRID_ASTAR",
        start_pose=result.primitives[0].start,
        endpoint_id=endpoint.endpoint_id,
        target=Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad),
        primitives=tuple(result.primitives),
        parameters={"kind": "HYBRID_ASTAR"},
    )
    record = evaluate_connector(scene, candidate, endpoint)
    assert record["classification"] == CLASS_UNKNOWN
    assert record["classification"] != CLASS_FEASIBLE


def test_exact_closure_blocked_reports_reasons():
    known = _box(-6.0, -13.5, half=1.0)
    scene = _scene(known_cells=known)
    result = _search(
        scene,
        _Endpoint(-6.0, -18.0, -90.0),
        max_expansions=4000,
        max_closure_nodes=1,
    )
    assert result.status == STATUS_EXACT_CLOSURE_BLOCKED
    assert result.closure_successes == 0
    assert result.closure_failures
    assert any(
        "closure_footprint_blocked" in failure.get("reason", "")
        or "negative" in failure.get("reason", "")
        for failure in result.closure_failures
    )


def test_closure_rejected_by_evaluator_is_not_path_found():
    scene = _scene()
    seen = {"calls": 0}

    def reject(primitives):
        seen["calls"] += 1
        return {"accepted": False, "classification": "INFEASIBLE_GEOMETRY"}

    result = plan_kinodynamic_connector(
        scene,
        _Endpoint(-6.0, -16.0, -90.0),
        ConnectorSearchConfig(max_closure_nodes=2),
        evaluate=reject,
    )
    assert result.status == STATUS_EXACT_CLOSURE_BLOCKED
    assert result.closure_successes == 0
    assert seen["calls"] >= 1
    assert any(
        failure.get("reason") == "evaluator_rejected"
        for failure in result.closure_failures
    )


def test_goal_region_blocked():
    known = _box(-6.0, -16.0, half=0.4)
    scene = _scene(known_cells=known)
    result = _search(scene, _Endpoint(-6.0, -16.0, -90.0))
    assert result.status == STATUS_GOAL_REGION_BLOCKED
    assert result.goal_region["status"] == STATUS_GOAL_REGION_BLOCKED


def test_tiny_budget_returns_search_limit():
    scene = _scene()
    result = _search(scene, _Endpoint(-6.0, -26.0, -90.0), max_expansions=2)
    assert result.status == STATUS_SEARCH_LIMIT
    assert result.open_size > 0


def test_open_set_exhaustion_returns_no_path():
    # A wall 3.1 m ahead of the start blocks every 0.6 m first step while the
    # start footprint stays clear (front bumper is 2.5 m ahead).
    cells = []
    for x in [-9.0 + i * _STEP for i in range(int(6.0 / _STEP) + 1)]:
        for y in (-11.2, -11.0):
            cells.append(_cell(x, y))
    scene = _scene(known_cells=cells)
    result = _search(scene, _Endpoint(-6.0, -16.0, -90.0), max_expansions=50)
    assert result.status == STATUS_NO_PATH
    assert result.expansions <= 1
    assert result.blocked_known > 0


def test_deterministic_output():
    scene = _scene(known_cells=_box(-6.0, -13.5, half=1.0))
    endpoint = _Endpoint(-6.0, -20.0, -90.0)
    first = _search(scene, endpoint, max_expansions=4000)
    second = _search(scene, endpoint, max_expansions=4000)
    assert first.status == second.status
    assert first.expansions == second.expansions
    assert [item.to_metadata() for item in first.primitives] == [
        item.to_metadata() for item in second.primitives
    ]
    assert first.to_metadata() == second.to_metadata()


def test_start_change_changes_path():
    endpoint = _Endpoint(-6.0, -16.0, -90.0)
    first = _search(_scene(), endpoint)
    second = _search(_scene(start=(-8.0, -6.0, -90.0)), endpoint)
    assert first.status == second.status == STATUS_PATH_FOUND
    assert [item.to_metadata() for item in first.primitives] != [
        item.to_metadata() for item in second.primitives
    ]


def test_goal_change_changes_path():
    scene = _scene()
    near = _search(scene, _Endpoint(-6.0, -15.0, -90.0))
    far = _search(scene, _Endpoint(-6.0, -18.0, -90.0))
    assert near.status == far.status == STATUS_PATH_FOUND
    assert near.path_length_m < far.path_length_m


def test_obstacle_change_changes_result():
    endpoint = _Endpoint(-6.0, -20.0, -90.0)
    clear = _search(_scene(), endpoint, max_expansions=4000)
    blocked = _search(
        _scene(known_cells=_box(-6.0, -13.5, half=1.0)),
        endpoint,
        max_expansions=4000,
    )
    assert clear.status == blocked.status == STATUS_PATH_FOUND
    assert clear.path_length_m < blocked.path_length_m


def test_kinematic_limits_and_forward_only():
    scene = _scene(known_cells=_box(-6.0, -13.5, half=1.0))
    result = _search(scene, _Endpoint(-6.0, -20.0, -90.0), max_expansions=4000)
    assert result.status == STATUS_PATH_FOUND
    for primitive in result.primitives:
        assert primitive.length_m > 0.0
        assert primitive.required_steer_deg(WHEELBASE) <= math.degrees(MAX_STEER_EFF) + 1e-6
        if primitive.kind == "ARC":
            assert primitive.radius_m >= WHEELBASE / math.tan(MAX_STEER_EFF) - 1e-6


def test_primitive_continuity():
    scene = _scene()
    result = _search(scene, _Endpoint(-6.0, -16.0, -90.0))
    primitives = result.primitives
    assert primitives
    assert (
        primitives[0].start.x,
        primitives[0].start.y,
    ) == pytest.approx((-6.0, -8.0))
    for previous, current in zip(primitives, primitives[1:]):
        assert math.hypot(
            previous.end.x - current.start.x, previous.end.y - current.start.y
        ) <= 1e-9
        assert abs(
            math.remainder(previous.end.yaw_rad - current.start.yaw_rad, 2 * math.pi)
        ) <= 1e-9


def test_scanner_matches_production_cell_semantics():
    from vln.carla.north_w6_connector_search import load_search_inputs

    scene = scene_from_search_inputs(
        load_search_inputs(corridor_evidence_dir=str(F_MERGED)),
        scene_id="w6_semantics",
    )
    mask = _BlockedMask(scene.inputs, block_unknown=True)
    rng = random.Random(11)
    mismatches = 0
    for _ in range(600):
        x = rng.uniform(-15.0, 4.0)
        y = rng.uniform(-20.5, -6.0)
        yaw = rng.uniform(-math.pi, math.pi)
        pose = Pose2D(x, y, yaw)
        got = _first_blocking_cell(
            scene.inputs, scene.footprint, pose, mask, block_unknown=True
        )
        cells = intersected_cells(scene.inputs, x, y, yaw)
        if cells is None:
            expected = "OUTSIDE_GRID"
        elif any(status == STATUS_KNOWN for _, _, status in cells):
            expected = "KNOWN_OBSTACLE"
        elif any(status == STATUS_UNKNOWN for _, _, status in cells):
            expected = "UNKNOWN"
        else:
            expected = None
        actual = None if got is None else got[0]
        if actual != expected:
            mismatches += 1
    assert mismatches == 0


def test_no_scene_constants_in_search_module():
    text = GENERIC_MODULE.read_text(encoding="utf-8")
    for literal in (
        "-8.97",
        "-13.025",
        "-15.6",
        "-21.4",
        "x43_",
        "x81_",
        "bay03",
        "bay11",
        "north_strip",
        "offline_l",
    ):
        assert literal not in text, literal


def test_planner_topology_search_is_opt_in():
    inputs = _inputs()
    scene = scene_from_search_inputs(inputs, scene_id="planner")
    default_plan = plan_scene_approach(
        scene, max_endpoints=1, max_candidates=1, store_poses=False
    )
    assert default_plan.topology_search is False
    assert default_plan.topology_results == ()
    enabled = plan_scene_approach(
        scene,
        max_endpoints=1,
        max_candidates=1,
        store_poses=False,
        topology_search=True,
        topology_config=ConnectorSearchConfig(max_expansions=200),
    )
    assert enabled.topology_search is True
    assert len(enabled.topology_results) == 1
    assert enabled.topology_results[0]["status"] in (
        STATUS_PATH_FOUND,
        STATUS_SEARCH_LIMIT,
        STATUS_NO_PATH,
        STATUS_GOAL_REGION_BLOCKED,
        STATUS_EXACT_CLOSURE_BLOCKED,
    )
    analytic_default = [
        item["candidate_id"]
        for item in default_plan.evaluations
        if item["family_id"] != "HYBRID_ASTAR"
    ]
    analytic_enabled = [
        item["candidate_id"]
        for item in enabled.evaluations
        if item["family_id"] != "HYBRID_ASTAR"
    ]
    assert analytic_default == analytic_enabled
    for item in enabled.evaluations:
        if item["family_id"] == "HYBRID_ASTAR":
            assert item["parameters"]["kind"] == "HYBRID_ASTAR"
            assert item["primitive_sequence"]
            assert item["classification"] != CLASS_FEASIBLE or item[
                "known_obstacle_cell_count"
            ] == 0


# --------------------------------------------------------------------------- #
# CAP-18.03-02-05 bounded-search termination telemetry
# --------------------------------------------------------------------------- #


def test_route_found_termination_metadata():
    result = _search(_scene(), _Endpoint(-6.0, -16.0, -90.0))
    assert result.status == STATUS_PATH_FOUND
    metadata = result.to_metadata()
    termination = metadata["termination"]
    assert termination["reason"] == TERMINATION_ROUTE_FOUND
    assert termination["route_found"] is True
    assert termination["budget_exhausted"] is False
    assert termination["open_set_empty"] is False
    assert metadata["expansion_budget"] == result.expansion_budget
    assert result.expansion_budget == 6000


def test_budget_exhaustion_is_not_exhaustive_search():
    result = _search(_scene(), _Endpoint(-6.0, -26.0, -90.0), max_expansions=2)
    assert result.status == STATUS_SEARCH_LIMIT
    termination = result.termination_metadata()
    assert result.termination_reason == TERMINATION_BUDGET_EXHAUSTED
    assert termination["budget_exhausted"] is True
    assert termination["open_set_empty"] is False
    assert termination["expansions"] == 2
    assert termination["expansion_budget"] == 2


def test_open_set_exhaustion_termination_metadata():
    cells = []
    for x in [-9.0 + i * _STEP for i in range(int(6.0 / _STEP) + 1)]:
        for y in (-11.2, -11.0):
            cells.append(_cell(x, y))
    scene = _scene(known_cells=cells)
    result = _search(scene, _Endpoint(-6.0, -16.0, -90.0), max_expansions=50)
    assert result.status == STATUS_NO_PATH
    termination = result.termination_metadata()
    assert termination["reason"] == TERMINATION_NO_PATH
    assert termination["open_set_empty"] is True
    assert termination["budget_exhausted"] is False


def test_goal_blocked_and_closure_blocked_termination_metadata():
    known = _box(-6.0, -16.0, half=0.4)
    goal_blocked = _search(_scene(known_cells=known), _Endpoint(-6.0, -16.0, -90.0))
    assert goal_blocked.status == STATUS_GOAL_REGION_BLOCKED
    assert (
        goal_blocked.termination_reason == TERMINATION_GOAL_REGION_BLOCKED
    )
    closed = _search(
        _scene(), _Endpoint(-6.0, -16.0, -90.0), max_closure_nodes=1
    )
    if closed.status == STATUS_EXACT_CLOSURE_BLOCKED:
        assert closed.termination_reason == TERMINATION_CLOSURE_BLOCKED
        assert closed.termination_metadata()["route_found"] is False


def test_unknown_status_maps_to_search_failed():
    result = _search(_scene(), _Endpoint(-6.0, -16.0, -90.0))
    unknown = replace(result, status="UNMODELLED_STATUS")
    assert unknown.termination_reason == TERMINATION_FAILED
    assert unknown.route_found is False
    assert unknown.termination_metadata()["reason"] == TERMINATION_FAILED


def test_scene_approach_plan_aggregates_termination_telemetry():
    from vln.carla.scene_approach_planning import SceneApproachPlan

    first = _search(_scene(), _Endpoint(-6.0, -16.0, -90.0))
    budget = _search(_scene(), _Endpoint(-6.0, -26.0, -90.0), max_expansions=2)
    plan = SceneApproachPlan(
        scene=None,
        endpoints=(),
        searched_endpoints=(),
        endpoint_plans=(),
        evaluations=(),
        classification_counts={},
        feasible_candidate_ids=(),
        topology_search=True,
        topology_results=(
            first.to_metadata(),
            budget.to_metadata(),
        ),
    )
    telemetry = plan.search_telemetry
    assert telemetry["invocation_count"] == 2
    assert telemetry["route_found_count"] == 1
    assert telemetry["budget_exhausted_count"] == 1
    assert telemetry["open_set_empty_count"] == 0
    assert telemetry["termination_counts"] == {
        TERMINATION_BUDGET_EXHAUSTED: 1,
        TERMINATION_ROUTE_FOUND: 1,
    }
    assert telemetry["search_exhaustive_no_path"] is False
    assert telemetry["not_exhaustive_reason"] is not None
    assert telemetry["expansions_total"] == first.expansions + 2

    empty = SceneApproachPlan(
        scene=None,
        endpoints=(),
        searched_endpoints=(),
        endpoint_plans=(),
        evaluations=(),
        classification_counts={},
        feasible_candidate_ids=(),
        topology_search=False,
        topology_results=(),
    )
    assert empty.search_telemetry["invocation_count"] == 0
    assert empty.search_telemetry["not_exhaustive_reason"] == "no_search_invoked"
