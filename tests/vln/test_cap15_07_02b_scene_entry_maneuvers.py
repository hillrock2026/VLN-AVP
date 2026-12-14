"""CAP-15-07-02B: scene-derived Entry maneuvers.

The fixture geometry is the *measured* bay03 target of the CAP-15-07-01 live
run (archived ``live_planner_result.json`` ``planner_input.target``) and the
archived swept-cell evidence of that run (``live_candidate_grounding.json``).
No obstacle, ego pose or ground-evidence value is invented for the archive
tests.

Two completed grids are used and are called out where they appear:

* ``_archive_grid(unknown_rest=True)`` keeps every cell the archived swept
  assessment actually measured and marks the rest UNKNOWN (fail-closed);
* ``_archive_grid(unknown_rest=False)`` completes the rest as CLEAR so the
  *archived measured run* can be replayed (the archive stores the swept subset
  only). This completion is a fixture for the flag on/off comparison, not
  evidence.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.entry_clearance import (
    ENTRY_STAGE_APPROACH,
    ENTRY_STAGE_ENTRY,
    _entry_stage_from_maneuver,
    entry_trajectory_from_joint_candidate,
)
from vln.carla.entry_route import _pose_at
from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.joint_parking import (
    JointPlanningStatus,
    VehicleStartPose,
    build_joint_scene_inputs,
    plan_joint_parking,
)
from vln.carla.north_w6_alternative_connector import DUBINS_WORDS
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.scene_approach_planning import (
    ENTRY_MANEUVER_BUDGET_M,
    ENTRY_MANEUVER_MAX_SEGMENTS,
    _entry_maneuver_evaluation,
    _swept_entry_audit,
    derive_approach_endpoints,
    scene_from_alignment_target,
)
from vln.carla.scene_entry_maneuvers import (
    MANEUVER_DUBINS_DIRECT,
    MANEUVER_LEAD_IN,
    MANEUVER_MOUTH_ALIGNED,
    MANEUVER_PRODUCTION_ROUTE,
    build_entry_maneuver_route,
    derive_entry_maneuvers,
    lead_in_distances,
    maneuver_geometry_hash,
)
from vln.parking.alignment import AlignmentTarget, AlignmentTolerances
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
ARCHIVE = (
    REPO_ROOT
    / "docs/evidence/cap-15-07-01/carla/stage-a-readonly"
    / "graph/live_candidate_grounding.json"
)

# Measured bay03 target of the archived live run (planner_input.target).
ENTRY_XY = (-4.0, -17.74)
REFERENCE_XY = (-4.0, -17.19)
REFERENCE_HEADING = -math.pi / 2.0
STANDOFF_M = 0.55
BAY_POLYGON = (
    (-4.0, -19.89),
    (-14.4, -19.89),
    (-14.4, -22.39),
    (-4.0, -22.39),
)
BAY_CENTER = (-9.5, -21.14)
START_X, START_Y = -4.2, -11.7013
STAGING = (-4.0, -17.11, -math.pi / 2.0)
TERMINAL = (-9.5, -21.3)
TERMINAL_HEADING = math.pi
GRID_ORIGIN = (-15.2, -24.7)
GRID_STEP = 0.4
GRID_NX = 36
GRID_NY = 50
WHEELBASE = 3.0
MAX_STEER = math.radians(45.0)
RMIN = WHEELBASE / math.tan(MAX_STEER)
BARRIER_CELL_IDS = (
    "x19_y13",
    "x19_y14",
    "x19_y15",
    "x20_y13",
    "x20_y14",
    "x20_y15",
    "x21_y14",
)
_STATUS_OF = {
    "KNOWN_CLEAR_AT_TESTED_QUERY": STATUS_CLEAR,
    "KNOWN_OBSTACLE": STATUS_KNOWN,
    "UNKNOWN": STATUS_UNKNOWN,
}


def _load_archive_cells():
    if not ARCHIVE.exists():
        pytest.skip(f"archived evidence not present: {ARCHIVE}")
    data = json.loads(ARCHIVE.read_text(encoding="utf-8"))
    return data["evaluations"][0]["runtime_state"]["candidate_associations"][0][
        "entry_clearance"
    ]


def _archive_grid(*, unknown_rest: bool) -> CellGrid:
    entry_clearance = _load_archive_cells()
    default = STATUS_UNKNOWN if unknown_rest else STATUS_CLEAR
    values = [default] * (GRID_NX * GRID_NY)
    for cell in entry_clearance["cells"]:
        ix, iy = int(cell["ix"]), int(cell["iy"])
        if 0 <= ix < GRID_NX and 0 <= iy < GRID_NY:
            values[iy * GRID_NX + ix] = _STATUS_OF[cell["grid_status"]]
    return CellGrid(
        origin_x=GRID_ORIGIN[0],
        origin_y=GRID_ORIGIN[1],
        step_m=GRID_STEP,
        nx=GRID_NX,
        ny=GRID_NY,
        statuses=tuple(values),
    )


def _all_clear_grid() -> CellGrid:
    return CellGrid(
        origin_x=GRID_ORIGIN[0],
        origin_y=GRID_ORIGIN[1],
        step_m=GRID_STEP,
        nx=GRID_NX,
        ny=GRID_NY,
        statuses=(STATUS_CLEAR,) * (GRID_NX * GRID_NY),
    )


def _target() -> AlignmentTarget:
    return AlignmentTarget(
        task_id="cap15-07-02b-test",
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        entry_node_id="park_entry",
        entry_xy=ENTRY_XY,
        reference_xy=REFERENCE_XY,
        reference_heading_rad=REFERENCE_HEADING,
        standoff_m=STANDOFF_M,
        bay_polygon=BAY_POLYGON,
        bay_center=BAY_CENTER,
        footprint=PARKING_FOOTPRINT,
        region_x_min=-4.25,
        region_x_max=-2.75,
        region_y_min=-18.0,
        region_y_max=-15.6,
        tolerances=AlignmentTolerances(
            lateral_m=0.15,
            heading_deg=2.0,
            longitudinal_m=0.08,
            boundary_clearance_m=0.1,
            obstacle_clearance_m=0.2,
            stop_speed_mps=0.05,
            stable_drift_m=0.02,
            stable_samples=3,
        ),
        obstacle_points=(),
    )


def _start() -> VehicleStartPose:
    return VehicleStartPose(
        x=START_X,
        y=START_Y,
        z=5.7848,
        yaw_rad=REFERENCE_HEADING,
        speed_mps=0.0,
        source="archived CAP-15-07-01 live ego",
        captured_at_utc="2026-11-27T13:05:38.000290+00:00",
        frame=170554761,
    )


def _production_route(start_pose=STAGING):
    route, audit = build_bay03_entry_route(
        task_id="cap15-07-02b-test",
        actual_pose=start_pose,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    return route, audit


def _maneuvers(**overrides):
    kwargs = dict(
        entry_start_pose=STAGING,
        terminal_pose=TERMINAL,
        terminal_heading_rad=TERMINAL_HEADING,
        bay_polygon=BAY_POLYGON,
        entry_xy=ENTRY_XY,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER,
        production_points=_production_route()[0].points,
    )
    kwargs.update(overrides)
    return derive_entry_maneuvers(**kwargs)


def _planner_record(maneuver):
    """The hash-verifiable fields of a planner Entry maneuver record.

    Grounding now requires the recorded geometry hash to be present and to
    re-derive (CAP-15-07-03-01-FIX F2), so a record without one is refused.
    These records intentionally omit ``poses`` to keep exercising the
    forward points-only reconstruction branch.
    """

    return {
        "maneuver_id": maneuver.maneuver_id,
        "strategy": maneuver.strategy,
        "word": maneuver.word,
        "radius_m": maneuver.radius_m,
        "points": [[x, y] for x, y in maneuver.points],
        "start_pose": {
            "x_m": maneuver.start_pose[0],
            "y_m": maneuver.start_pose[1],
            "yaw_rad": maneuver.start_pose[2],
        },
        "terminal_pose": {
            "x_m": maneuver.terminal_pose[0],
            "y_m": maneuver.terminal_pose[1],
            "yaw_rad": maneuver.terminal_pose[2],
        },
        "cusp_poses": [list(pose) for pose in maneuver.cusp_poses],
        "primitive_directions": list(maneuver.directions),
        "geometry_hash": maneuver_geometry_hash(maneuver),
    }


def _scene(grid: CellGrid, *, flag: bool = True):
    target = _target()
    inputs = build_joint_scene_inputs(target, _start(), grid, scene_id="test")
    scene = scene_from_alignment_target(
        target,
        scene_id="cap15-07-02b-test",
        inputs=inputs,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER,
    )
    return replace(scene, entry_maneuver_search=flag), target


# --------------------------------------------------------------------------- #
# Generation from measured geometry
# --------------------------------------------------------------------------- #


def test_lead_in_distances_follow_the_measured_bay_depth():
    assert lead_in_distances(
        bay_polygon=BAY_POLYGON, entry_xy=ENTRY_XY, start_pose=STAGING
    ) == pytest.approx((0.0, 2.78, 4.03, 5.28))


def test_multiple_distinct_maneuvers_from_one_measured_geometry():
    maneuvers = _maneuvers()
    assert len(maneuvers) >= 10
    strategies = {item.strategy for item in maneuvers}
    assert {
        MANEUVER_PRODUCTION_ROUTE,
        MANEUVER_DUBINS_DIRECT,
        MANEUVER_LEAD_IN,
        MANEUVER_MOUTH_ALIGNED,
    } <= strategies
    # Every maneuver is a separate geometry, not the same path relabelled.
    signatures = {
        tuple((round(x, 3), round(y, 3)) for x, y in item.points)
        for item in maneuvers
    }
    assert len(signatures) == len(maneuvers)
    ids = [item.maneuver_id for item in maneuvers]
    assert len(ids) == len(set(ids))
    for item in maneuvers:
        assert item.start_pose == pytest.approx(STAGING)
        assert item.terminal_pose == pytest.approx(TERMINAL + (TERMINAL_HEADING,))
        assert math.hypot(
            item.points[-1][0] - TERMINAL[0],
            item.points[-1][1] - TERMINAL[1],
        ) <= 1e-3


def test_maneuvers_are_forward_only_and_inside_the_steering_limit():
    for item in _maneuvers():
        for primitive in item.primitives:
            assert primitive.length_m > 0.0
            if primitive.kind == "ARC":
                assert primitive.radius_m >= 1.1 * RMIN - 1e-9
            steer = primitive.required_steer_deg(WHEELBASE)
            assert steer <= math.degrees(MAX_STEER) + 1e-6


def test_every_word_and_both_radius_factors_are_considered():
    maneuvers = _maneuvers(max_route_length_m=None)
    direct = [
        item for item in maneuvers if item.strategy == MANEUVER_DUBINS_DIRECT
    ]
    assert {item.word for item in direct} == set(DUBINS_WORDS)
    radii = sorted({round(item.radius_m, 6) for item in direct})
    assert radii == pytest.approx([1.1 * RMIN, 1.5 * RMIN])


def test_maneuver_route_preserves_the_measured_terminal_and_bay():
    target = _target()
    maneuver = next(
        item for item in _maneuvers() if item.strategy == MANEUVER_DUBINS_DIRECT
    )
    route, audit = build_entry_maneuver_route(
        target, maneuver, task_id="cap15-07-02b-test"
    )
    assert route.target_pose == pytest.approx(TERMINAL)
    assert route.target_heading_rad == pytest.approx(TERMINAL_HEADING)
    assert route.bay_polygon == BAY_POLYGON
    assert route.route_id.startswith("bay03-scene-entry-")
    assert route.route_hash
    assert isinstance(audit, dict) and "ok" in audit
    # The production segmenter produced contiguous, bounded segments.
    previous = 0.0
    for segment in route.segments:
        assert segment.start_s == pytest.approx(previous, abs=1e-6)
        assert segment.length_m <= EntryBudget().max_segment_distance_m + 1e-9
        previous = segment.end_s
    assert previous == pytest.approx(route.length_m, abs=1e-6)


def test_connector_endpoint_and_terminal_constraints_are_enforced():
    target = _target()
    route, _audit = _production_route()
    maneuver = next(
        item for item in _maneuvers() if item.strategy == MANEUVER_DUBINS_DIRECT
    )
    record = _planner_record(maneuver)
    stage = _entry_stage_from_maneuver(
        record, entry_start=STAGING, production_route=route
    )
    assert stage.stage == ENTRY_STAGE_ENTRY
    assert len(stage.path_points) == len(maneuver.points)

    shifted_start = (STAGING[0] + 0.2, STAGING[1], STAGING[2])
    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            record, entry_start=shifted_start, production_route=route
        )

    # A moved terminal is refused on the terminal check itself: the record
    # carries a matching hash so the rejection is not merely a hash mismatch.
    wrong_points = tuple(maneuver.points[:-1]) + (
        (TERMINAL[0] + 0.5, TERMINAL[1]),
    )
    wrong_terminal = _planner_record(replace(maneuver, points=wrong_points))
    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            wrong_terminal, entry_start=STAGING, production_route=route
        )

    # An endpoint different from the declared staging pose is rejected too.
    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            record, entry_start=(STAGING[0], STAGING[1] - 0.3, STAGING[2]),
            production_route=route,
        )


# --------------------------------------------------------------------------- #
# Production gates on the archived measured scene
# --------------------------------------------------------------------------- #


def _cell_index(cell_id: str) -> tuple[int, int]:
    ix, iy = cell_id.split("_")
    return int(ix[1:]), int(iy[1:])


def test_archived_barrier_is_real_but_not_on_the_production_sweep():
    scene, _target_obj = _scene(_archive_grid(unknown_rest=False))
    production = next(
        item
        for item in _maneuvers()
        if item.strategy == MANEUVER_PRODUCTION_ROUTE
    )
    # The barrier is a real measured obstacle in the grid ...
    assert scene.inputs is not None
    for cell_id in BARRIER_CELL_IDS:
        ix, iy = _cell_index(cell_id)
        assert scene.inputs.cells.status(ix, iy) == STATUS_KNOWN
    # ... but the production Entry sweep does not reach it. CAP-15-DEMO-01-04
    # fixes a convex-hull SAT defect that previously treated an AABB overlap as
    # a swept intersection and falsely blocked these cells. The only genuinely
    # swept archived UNKNOWN cell left is the single bay-mouth cell x22_y12;
    # it stays UNKNOWN and is never promoted to CLEAR.
    swept = _swept_entry_audit(scene, production)
    assert swept["evaluated"]
    assert swept["known_cell_ids"] == []
    assert swept["unknown_cell_ids"] == ["x22_y12"]


def test_unknown_cells_are_never_treated_as_clear():
    scene, _target_obj = _scene(_archive_grid(unknown_rest=True))
    production = next(
        item
        for item in _maneuvers()
        if item.strategy == MANEUVER_PRODUCTION_ROUTE
    )
    swept = _swept_entry_audit(scene, production)
    assert swept["unknown_cell_ids"], "the archived ENTRY sweep has UNKNOWN cells"
    result = _entry_maneuver_evaluation(
        scene,
        next(
            item
            for item in derive_approach_endpoints(scene)
            if item.endpoint_id == "staging_s0.630_l+0.000"
        ),
    )
    # UNKNOWN is evidence, not clearance: with the barrier KNOWN the entry is
    # a hard rejection, and no record is ever marked ok on UNKNOWN cells.
    assert result["ok"] is False
    for record in result["maneuvers"]:
        if record.get("unknown_cell_count"):
            assert record["ok"] is False


def test_all_real_scene_maneuvers_are_rejected_with_traceable_reasons():
    scene, _target_obj = _scene(_archive_grid(unknown_rest=False))
    endpoint = next(
        item
        for item in derive_approach_endpoints(scene)
        if item.endpoint_id == "staging_s0.630_l+0.000"
    )
    result = _entry_maneuver_evaluation(scene, endpoint)
    assert result is not None
    assert result["ok"] is False
    assert result["status"] == "ENTRY_ROUTE_UNKNOWN"
    assert result["selected_maneuver"] is None
    assert result["maneuver_count"] >= 10
    production = next(
        item
        for item in result["maneuvers"]
        if item["maneuver_id"] == MANEUVER_PRODUCTION_ROUTE
    )
    assert production["status"] == "ENTRY_ROUTE_UNKNOWN"
    # The corrected convex-hull sweep no longer reports the AABB-only barrier
    # cells; the production route is still not executable because one measured
    # cell remains UNKNOWN (evidence, never promoted to CLEAR).
    assert production["known_obstacle_cell_count"] == 0
    assert production["unknown_cell_count"] == 1
    assert production["route_hash"]  # traceable to the production route
    assert any(
        "PRODUCTION_ROUTE:entry_unknown_cells=1" in reason
        for reason in result["reasons"]
    )
    # Every candidate carries its own verdict and reasons.
    for record in result["maneuvers"]:
        assert record["status"] in (
            "ENTRY_ROUTE_REJECTED",
            "ENTRY_ROUTE_UNKNOWN",
            "ENTRY_AUDIT_OK",
        )
        if record["status"] != "ENTRY_AUDIT_OK":
            assert record["reasons"]
        assert record["budget_ok"] in (True, False)


def test_over_budget_geometry_is_rejected_by_the_production_budget():
    assert ENTRY_MANEUVER_BUDGET_M == EntryBudget().max_total_distance_m
    assert ENTRY_MANEUVER_MAX_SEGMENTS == EntryBudget().max_segments
    scene, _target_obj = _scene(_all_clear_grid())
    endpoint = next(
        item
        for item in derive_approach_endpoints(scene)
        if item.endpoint_id == "staging_s0.630_l+0.000"
    )
    result = _entry_maneuver_evaluation(scene, endpoint)
    over = [
        item
        for item in result["maneuvers"]
        if item["path_length_m"] > ENTRY_MANEUVER_BUDGET_M + 1e-6
    ]
    assert over
    for record in over:
        assert record["budget_ok"] is False
        assert record["ok"] is False
        assert any(
            "exceeds_budget" in reason for reason in record["reasons"]
        )


def test_clear_evidence_selects_the_production_route_and_swaps_none():
    scene, _target_obj = _scene(_all_clear_grid())
    endpoint = next(
        item
        for item in derive_approach_endpoints(scene)
        if item.endpoint_id == "staging_s0.630_l+0.000"
    )
    result = _entry_maneuver_evaluation(scene, endpoint)
    assert result["ok"] is True
    assert result["status"] == "ENTRY_AUDIT_OK"
    assert result["selected_maneuver"]["maneuver_id"] == MANEUVER_PRODUCTION_ROUTE
    feasible = [
        item for item in result["maneuvers"] if item["ok"]
    ]
    assert feasible
    for record in feasible:
        assert record["budget_ok"] is True
        assert record["known_obstacle_cell_count"] == 0
        assert record["unknown_cell_count"] == 0
        assert record["outside_coverage_pair_count"] == 0
    # The selected payload is complete enough to execute/sweep.
    selected = result["selected_maneuver"]
    assert selected["points"]
    assert selected["route_id"]
    assert selected["terminal_pose"]["x_m"] == pytest.approx(TERMINAL[0])


# --------------------------------------------------------------------------- #
# Joint plan level
# --------------------------------------------------------------------------- #


def test_flag_off_reproduces_the_archived_feasible_plan():
    grid = _archive_grid(unknown_rest=False)
    plan = plan_joint_parking(
        _target(),
        _start(),
        grid,
        scene_id="cap15-07-02b-off",
        max_endpoints=5,
        max_candidates=40,
        store_poses=False,
        ego_self_exclusion=True,
        entry_maneuver_search=False,
    )
    assert plan.status == JointPlanningStatus.FEASIBLE
    assert plan.selected is not None
    assert plan.selected.candidate_id == (
        "I_staging_s0.630_l+0.000_DUBINS_LSR_r3.30"
    )
    assert plan.selected.entry["status"] == "ENTRY_AUDIT_OK"
    assert "maneuvers" not in plan.selected.entry


def test_flag_on_reports_no_legal_entry_on_the_measured_unknown_scene():
    grid = _archive_grid(unknown_rest=False)
    plan = plan_joint_parking(
        _target(),
        _start(),
        grid,
        scene_id="cap15-07-02b-on",
        max_endpoints=5,
        max_candidates=40,
        store_poses=False,
        ego_self_exclusion=True,
        entry_maneuver_search=True,
    )
    assert plan.status == JointPlanningStatus.INFEASIBLE
    assert plan.selected is None
    assert plan.candidates
    for candidate in plan.candidates:
        entry = candidate.entry
        assert entry["status"] in (
            "ENTRY_ROUTE_UNKNOWN",
            "ENTRY_ROUTE_REJECTED",
        )
        assert entry["ok"] is False
        assert entry["selected_maneuver"] is None
        assert entry["maneuver_count"] >= 10
        assert entry["production_route"]["ok"] is True  # old audit still passes
        assert any(
            "entry_unknown_cells" in reason or "entry_known_obstacle_cells" in reason
            for reason in entry["reasons"]
        )
    assert any("UNKNOWN" in reason for reason in plan.reasons)


def test_flag_on_selects_and_carries_the_maneuver_into_the_swept_trajectory():
    grid = _all_clear_grid()  # SYNTHETIC all-clear evidence (mechanism test)
    plan = plan_joint_parking(
        _target(),
        _start(),
        grid,
        scene_id="cap15-07-02b-clear",
        max_endpoints=5,
        max_candidates=40,
        store_poses=False,
        ego_self_exclusion=True,
        entry_maneuver_search=True,
    )
    assert plan.status == JointPlanningStatus.FEASIBLE
    selected = plan.selected
    assert selected is not None
    maneuver = selected.entry["selected_maneuver"]
    assert maneuver["maneuver_id"] == MANEUVER_PRODUCTION_ROUTE
    trajectory = entry_trajectory_from_joint_candidate(
        selected,
        _target(),
        plan_target_id=plan.target_id,
        plan_status=plan.status,
        scene_id="cap15-07-02b-clear",
        observation_revision="2026-11-27T13:05:38.000290+00:00",
        observation_frame=170554761,
        task_id="cap15-07-02b-clear",
        evidence_refs=("test",),
    )
    entry_stage = next(
        stage for stage in trajectory.stages if stage.stage == ENTRY_STAGE_ENTRY
    )
    assert "PRODUCTION_ROUTE" in entry_stage.source
    assert tuple(entry_stage.path_points) == tuple(
        (point[0], point[1]) for point in maneuver["points"]
    )
    assert tuple(stage.stage for stage in trajectory.stages)[0] == ENTRY_STAGE_APPROACH
    assert trajectory.poses[-1] == pytest.approx(
        (TERMINAL[0], TERMINAL[1], TERMINAL_HEADING)
    )


def test_scene_trajectory_entry_stage_uses_maneuver_tangents():
    route, _audit = _production_route()
    maneuver = next(
        item for item in _maneuvers() if item.strategy == MANEUVER_DUBINS_DIRECT
    )
    record = _planner_record(maneuver)
    stage = _entry_stage_from_maneuver(
        record, entry_start=STAGING, production_route=route
    )
    cumulative = [0.0]
    for index in range(1, len(maneuver.points)):
        cumulative.append(
            cumulative[-1]
            + math.hypot(
                maneuver.points[index][0] - maneuver.points[index - 1][0],
                maneuver.points[index][1] - maneuver.points[index - 1][1],
            )
        )
    expected = _pose_at(
        maneuver.points, cumulative, 0.05 * 10, TERMINAL_HEADING
    )
    assert stage.poses[10] == pytest.approx(expected)