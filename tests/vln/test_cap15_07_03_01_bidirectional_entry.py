"""CAP-15-07-03-01: bidirectional (forward / reverse) scene Entry maneuvers.

The measured bay03 geometry and the archived swept-cell evidence are the same
fixtures the CAP-15-07-02B tests use. The reverse families are derived from
that geometry only; the synthetic constructs in this file exist solely to
exercise the direction/gate logic and are labelled as such.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.entry_clearance import (
    ENTRY_STAGE_ENTRY,
    _directed_poses,
    _entry_stage_from_maneuver,
    entry_trajectory_from_joint_candidate,
)
from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.joint_parking import (
    JointPlanningStatus,
    VehicleStartPose,
    build_joint_scene_inputs,
    plan_joint_parking,
)
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    Pose2D,
    line_primitive,
    sample_primitives,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.scene_approach_planning import (
    CLASS_ENTRY_INCOMPATIBLE,
    CLASS_FEASIBLE,
    ENTRY_EXECUTABLE_DIRECTIONS,
    ENTRY_MANEUVER_BUDGET_M,
    _entry_maneuver_evaluation,
    _gate_maneuver_direction,
    _swept_entry_audit,
    build_connector_candidates,
    default_connector_families,
    derive_approach_endpoints,
    entry_direction_execution_supported,
    evaluate_connector,
    plan_scene_approach,
    scene_from_alignment_target,
)
from vln.carla.scene_entry_maneuvers import (
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
    MANEUVER_DUBINS_DIRECT,
    MANEUVER_FORWARD_CUSP_REVERSE,
    MANEUVER_PRODUCTION_ROUTE,
    MANEUVER_REVERSE_DUBINS,
    EntryManeuverGeometry,
    build_entry_maneuver_route,
    derive_entry_maneuvers,
    maneuver_geometry_hash,
    maneuver_poses,
)
from vln.parking.alignment import AlignmentTarget, AlignmentTolerances
from vln.parking.entry import EntryBudget, EntryTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
ARCHIVE = (
    REPO_ROOT
    / "docs/evidence/cap-15-07-01/carla/stage-a-readonly"
    / "graph/live_candidate_grounding.json"
)

ENTRY_XY = (-4.0, -17.74)
REFERENCE_XY = (-4.0, -17.19)
REFERENCE_HEADING = -math.pi / 2.0
BAY_POLYGON = (
    (-4.0, -19.89),
    (-14.4, -19.89),
    (-14.4, -22.39),
    (-4.0, -22.39),
)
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


def _wrap(value: float) -> float:
    return math.remainder(value, 2.0 * math.pi)


def _archive_cells() -> list[dict]:
    if not ARCHIVE.exists():
        pytest.skip(f"archived evidence not present: {ARCHIVE}")
    data = json.loads(ARCHIVE.read_text(encoding="utf-8"))
    return data["evaluations"][0]["runtime_state"]["candidate_associations"][0][
        "entry_clearance"
    ]["cells"]


def _archive_grid(*, unknown_rest: bool) -> CellGrid:
    default = STATUS_UNKNOWN if unknown_rest else STATUS_CLEAR
    values = [default] * (GRID_NX * GRID_NY)
    for cell in _archive_cells():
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
        task_id="cap15-07-03-01-test",
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        entry_node_id="park_entry",
        entry_xy=ENTRY_XY,
        reference_xy=REFERENCE_XY,
        reference_heading_rad=REFERENCE_HEADING,
        standoff_m=0.55,
        bay_polygon=BAY_POLYGON,
        bay_center=(-9.5, -21.14),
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
        x=-4.2,
        y=-11.7013,
        z=5.7848,
        yaw_rad=REFERENCE_HEADING,
        speed_mps=0.0,
        source="archived CAP-15-07-01 live ego",
        captured_at_utc="2026-11-27T13:05:38.000290+00:00",
        frame=170554761,
    )


def _production_route():
    return build_bay03_entry_route(
        task_id="cap15-07-03-01-test",
        actual_pose=STAGING,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )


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


def _scene(grid: CellGrid, *, flag: bool = True):
    target = _target()
    inputs = build_joint_scene_inputs(target, _start(), grid, scene_id="test")
    scene = scene_from_alignment_target(
        target,
        scene_id="cap15-07-03-01-test",
        inputs=inputs,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER,
    )
    return replace(scene, entry_maneuver_search=flag), target


def _archived_endpoint(scene):
    return next(
        item
        for item in derive_approach_endpoints(scene)
        if item.endpoint_id == "staging_s0.630_l+0.000"
    )


# --------------------------------------------------------------------------- #
# Generation from measured geometry
# --------------------------------------------------------------------------- #


def test_reverse_and_cusp_families_come_from_measured_geometry():
    maneuvers = _maneuvers()
    reverse = [
        item for item in maneuvers if item.strategy == MANEUVER_REVERSE_DUBINS
    ]
    cusp = [
        item
        for item in maneuvers
        if item.strategy == MANEUVER_FORWARD_CUSP_REVERSE
    ]
    assert reverse and cusp
    assert len({item.word for item in reverse}) >= 4
    assert {round(item.radius_m, 6) for item in reverse} == {
        round(1.1 * RMIN, 6),
        round(1.5 * RMIN, 6),
    }
    for item in reverse:
        assert set(item.directions) == {DIRECTION_REVERSE}
        assert item.motion_directions == (DIRECTION_REVERSE,)
        assert item.gear_transitions == 0
        assert item.start_pose == pytest.approx(STAGING)
        assert item.terminal_pose == pytest.approx(
            TERMINAL + (TERMINAL_HEADING,)
        )
    for item in cusp:
        assert item.motion_directions == (DIRECTION_FORWARD, DIRECTION_REVERSE)
        assert item.gear_transitions == 1
        assert len(item.cusp_poses) == 1
        # The cusp is the measured lead-in depth on the approach axis.
        lead = math.hypot(
            item.cusp_poses[0][0] - STAGING[0],
            item.cusp_poses[0][1] - STAGING[1],
        )
        assert lead == pytest.approx(2.78, abs=1e-6) or lead in (
            pytest.approx(4.03, abs=1e-6),
            pytest.approx(5.28, abs=1e-6),
        )
        assert item.cusp_poses[0][2] == pytest.approx(STAGING[2])


def test_reverse_vehicle_yaw_is_opposite_to_the_motion_direction():
    reverse = next(
        item for item in _maneuvers() if item.strategy == MANEUVER_REVERSE_DUBINS
    )
    poses = maneuver_poses(reverse, step_m=0.05)
    worst = 0.0
    for first, second in zip(poses, poses[1:]):
        dx, dy = second.x - first.x, second.y - first.y
        if math.hypot(dx, dy) <= 1e-9:
            continue
        expected = _wrap(math.atan2(dy, dx) + math.pi)
        worst = max(worst, abs(_wrap(second.yaw_rad - expected)))
    assert math.degrees(worst) <= 1.0
    # The vehicle yaws are exactly the required start/final vehicle headings.
    assert poses[0].yaw_rad == pytest.approx(STAGING[2])
    assert poses[-1].yaw_rad == pytest.approx(TERMINAL_HEADING)


def test_cusp_keeps_vehicle_heading_continuous_and_flips_motion():
    cusp = next(
        item
        for item in _maneuvers()
        if item.strategy == MANEUVER_FORWARD_CUSP_REVERSE
    )
    poses = maneuver_poses(cusp, step_m=0.05)
    forward = [
        sample
        for sample in poses
        if cusp.directions[sample.primitive_index] == DIRECTION_FORWARD
    ]
    reverse = [
        sample
        for sample in poses
        if cusp.directions[sample.primitive_index] == DIRECTION_REVERSE
    ]
    assert forward and reverse
    for first, second in zip(poses, poses[1:]):
        # A gear change stops the vehicle but never jumps its heading.
        assert abs(_wrap(second.yaw_rad - first.yaw_rad)) <= math.radians(2.0)
    for first, second in zip(forward, forward[1:]):
        dx, dy = second.x - first.x, second.y - first.y
        if math.hypot(dx, dy) <= 1e-9:
            continue
        assert abs(
            _wrap(second.yaw_rad - math.atan2(dy, dx))
        ) <= math.radians(1.0)
    for first, second in zip(reverse, reverse[1:]):
        dx, dy = second.x - first.x, second.y - first.y
        if math.hypot(dx, dy) <= 1e-9:
            continue
        assert abs(
            _wrap(second.yaw_rad - (math.atan2(dy, dx) + math.pi))
        ) <= math.radians(1.0)


def test_reverse_curvature_and_steering_stay_inside_production_limits():
    for item in _maneuvers():
        for primitive in item.primitives:
            if primitive.kind == "ARC":
                assert primitive.radius_m >= 1.1 * RMIN - 1e-9
                assert abs(primitive.signed_curvature_1pm) <= 1.0 / RMIN + 1e-9
            assert (
                primitive.required_steer_deg(WHEELBASE)
                <= math.degrees(MAX_STEER) + 1e-6
            )


def test_gear_change_can_not_be_disguised_as_one_curve():
    lead = line_primitive(Pose2D(*STAGING), 4.2)
    with pytest.raises(ValueError):
        EntryManeuverGeometry(
            maneuver_id="bad",
            strategy=MANEUVER_FORWARD_CUSP_REVERSE,
            word=None,
            radius_m=None,
            start_pose=STAGING,
            terminal_pose=TERMINAL + (TERMINAL_HEADING,),
            via_pose=None,
            primitives=(lead,),
            points=((STAGING[0], STAGING[1]), (lead.end.x, lead.end.y)),
            directions=(DIRECTION_FORWARD, DIRECTION_REVERSE),
        )
    # A π heading flip without a declared gear change is refused as well.
    reverse_cusp = next(
        item
        for item in _maneuvers()
        if item.strategy == MANEUVER_FORWARD_CUSP_REVERSE
    )
    with pytest.raises(ValueError):
        replace(
            reverse_cusp,
            directions=(DIRECTION_FORWARD,) * len(reverse_cusp.primitives),
            cusp_poses=(),
        )


def test_geometry_identity_records_the_direction():
    reverse = next(
        item for item in _maneuvers() if item.strategy == MANEUVER_REVERSE_DUBINS
    )
    assert maneuver_geometry_hash(reverse) == maneuver_geometry_hash(reverse)
    flipped = replace(
        reverse, directions=(DIRECTION_FORWARD,) * len(reverse.primitives)
    )
    assert maneuver_geometry_hash(flipped) != maneuver_geometry_hash(reverse)


# --------------------------------------------------------------------------- #
# Production gating
# --------------------------------------------------------------------------- #


def test_planner_budget_rejects_every_reverse_and_mixed_maneuver_on_bay03():
    scene, _target_obj = _scene(_archive_grid(unknown_rest=False))
    endpoint = _archived_endpoint(scene)
    result = _entry_maneuver_evaluation(scene, endpoint)
    assert result is not None
    assert result["reverse_maneuver_count"] >= 10
    assert result["mixed_gear_maneuver_count"] >= 10
    reverse = [
        item
        for item in result["maneuvers"]
        if item["directions"] == [DIRECTION_REVERSE]
    ]
    cusp = [
        item for item in result["maneuvers"] if len(item["directions"]) > 1
    ]
    assert reverse and cusp
    assert min(item["path_length_m"] for item in reverse) > (
        ENTRY_MANEUVER_BUDGET_M
    )
    for record in reverse + cusp:
        assert record["budget_ok"] is False
        assert record["ok"] is False
        assert any(
            "exceeds_budget" in reason for reason in record["reasons"]
        )
    assert ENTRY_MANEUVER_BUDGET_M == EntryBudget().max_total_distance_m


def test_archive_barrier_rejections_and_no_executable_candidate():
    scene, _target_obj = _scene(_archive_grid(unknown_rest=False))
    result = _entry_maneuver_evaluation(scene, _archived_endpoint(scene))
    assert result["ok"] is False
    # CAP-15-DEMO-01-04: the archived barrier cells were an AABB-only SAT false
    # positive. The production route now has no blocked cell; one genuinely
    # swept cell remains UNKNOWN and keeps the candidate non-executable.
    assert result["status"] == "ENTRY_ROUTE_UNKNOWN"
    assert result["selected_maneuver"] is None
    assert result["feasible_maneuver_ids"] == []
    assert result["executable_maneuver_count"] == 2  # the two forward routes
    assert result["executable_directions"] == [DIRECTION_FORWARD]
    production = next(
        item
        for item in result["maneuvers"]
        if item["maneuver_id"] == MANEUVER_PRODUCTION_ROUTE
    )
    assert production["known_obstacle_cell_count"] == 0
    assert production["unknown_cell_count"] == 1
    for record in result["maneuvers"]:
        if not record["execution_supported"]:
            assert record["ok"] is False


def test_unknown_and_outside_evidence_never_become_a_clear_reverse():
    # A short synthetic reverse straight (labelled mechanism test) inside the
    # measured grid, so it is under budget and can actually be swept.
    primitive = line_primitive(Pose2D(-13.0, -21.3, 0.0), 3.5)
    maneuver = EntryManeuverGeometry(
        maneuver_id="SYNTHETIC_REVERSE_STRAIGHT",
        strategy=MANEUVER_REVERSE_DUBINS,
        word=None,
        radius_m=None,
        start_pose=(-13.0, -21.3, math.pi),
        terminal_pose=TERMINAL + (TERMINAL_HEADING,),
        via_pose=None,
        primitives=(primitive,),
        points=tuple(
            (sample.x, sample.y)
            for sample in sample_primitives((primitive,), 0.1)
        ),
        directions=(DIRECTION_REVERSE,),
    )
    scene, _target_obj = _scene(_archive_grid(unknown_rest=True))
    swept = _swept_entry_audit(scene, maneuver)
    assert swept["evaluated"]
    assert swept["unknown_cell_ids"], "unknown evidence must stay unknown"
    # The same query on a covered/clear grid is clear (control).
    clear_scene, _ = _scene(_all_clear_grid())
    clear = _swept_entry_audit(clear_scene, maneuver)
    assert clear["known_cell_ids"] == []
    assert clear["unknown_cell_ids"] == []


def test_execution_gate_is_forward_only_and_fails_closed():
    maneuvers = _maneuvers()
    forward = next(
        item for item in maneuvers if item.strategy == MANEUVER_DUBINS_DIRECT
    )
    reverse = next(
        item for item in maneuvers if item.strategy == MANEUVER_REVERSE_DUBINS
    )
    cusp = next(
        item
        for item in maneuvers
        if item.strategy == MANEUVER_FORWARD_CUSP_REVERSE
    )
    assert ENTRY_EXECUTABLE_DIRECTIONS == frozenset({DIRECTION_FORWARD})
    assert entry_direction_execution_supported(forward) is True
    assert entry_direction_execution_supported(reverse) is False
    assert entry_direction_execution_supported(cusp) is False
    status, reasons, supported = _gate_maneuver_direction(
        "ENTRY_AUDIT_OK", [], reverse
    )
    assert status == "ENTRY_ROUTE_REJECTED"
    assert supported is False
    assert reasons == ["entry_direction_execution_unsupported:REVERSE"]
    status, reasons, supported = _gate_maneuver_direction(
        "ENTRY_AUDIT_OK", [], cusp
    )
    assert status == "ENTRY_ROUTE_REJECTED"
    assert reasons == [
        "entry_direction_execution_unsupported:FORWARD+REVERSE"
    ]
    # The gate never upgrades a weaker verdict.
    status, reasons, supported = _gate_maneuver_direction(
        "ENTRY_ROUTE_UNKNOWN", ["entry_unknown_cells=3"], reverse
    )
    assert status == "ENTRY_ROUTE_UNKNOWN"
    assert reasons == ["entry_unknown_cells=3"]
    assert supported is False


def test_production_final_pose_and_bay_identity_are_preserved():
    target = _target()
    for strategy in (
        MANEUVER_REVERSE_DUBINS,
        MANEUVER_FORWARD_CUSP_REVERSE,
    ):
        maneuver = next(
            item for item in _maneuvers() if item.strategy == strategy
        )
        assert maneuver.terminal_pose == pytest.approx(
            TERMINAL + (TERMINAL_HEADING,)
        )
        route, audit = build_entry_maneuver_route(
            target, maneuver, task_id="cap15-07-03-01-test"
        )
        assert route.bay_id == "bay03"
        assert route.slot_node_id == "park_slot"
        assert route.target_pose == pytest.approx(TERMINAL)
        assert route.target_heading_rad == pytest.approx(TERMINAL_HEADING)
        assert route.bay_polygon == BAY_POLYGON
        assert isinstance(audit, dict) and "ok" in audit


# --------------------------------------------------------------------------- #
# Planner -> grounding handoff
# --------------------------------------------------------------------------- #


def test_plan_never_selects_a_non_forward_maneuver():
    plan = plan_joint_parking(
        _target(),
        _start(),
        _archive_grid(unknown_rest=False),
        scene_id="cap15-07-03-01-plan",
        max_endpoints=5,
        max_candidates=40,
        store_poses=False,
        ego_self_exclusion=True,
        entry_maneuver_search=True,
    )
    assert plan.status == JointPlanningStatus.INFEASIBLE
    assert plan.selected is None
    for candidate in plan.candidates:
        entry = candidate.entry
        assert entry["selected_maneuver"] is None
        for record in entry["maneuvers"]:
            if record["directions"] != [DIRECTION_FORWARD]:
                assert record["execution_supported"] is False
                assert record["ok"] is False


def test_selected_forward_maneuver_is_swept_with_its_own_directed_poses():
    plan = plan_joint_parking(
        _target(),
        _start(),
        _all_clear_grid(),  # SYNTHETIC all-clear evidence (mechanism test)
        scene_id="cap15-07-03-01-clear",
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
    assert maneuver["directions"] == [DIRECTION_FORWARD]
    assert maneuver["direction_sections"] == [
        {
            "start_index": 0,
            "end_index": len(maneuver["poses"]) - 1,
            "direction": DIRECTION_FORWARD,
        }
    ]
    trajectory = entry_trajectory_from_joint_candidate(
        selected,
        _target(),
        plan_target_id=plan.target_id,
        plan_status=plan.status,
        scene_id="cap15-07-03-01-clear",
        observation_revision="2026-11-27T13:05:38.000290+00:00",
        observation_frame=170554761,
        task_id="cap15-07-03-01-clear",
        evidence_refs=("test",),
    )
    entry_stage = next(
        stage for stage in trajectory.stages if stage.stage == ENTRY_STAGE_ENTRY
    )
    expected = tuple(
        (round(pose[0], 9), round(pose[1], 9)) for pose in maneuver["poses"]
    )
    actual = tuple(
        (round(pose[0], 9), round(pose[1], 9)) for pose in entry_stage.poses
    )
    assert actual == expected
    assert entry_stage.poses[-1] == pytest.approx(
        (TERMINAL[0], TERMINAL[1], TERMINAL_HEADING)
    )
    assert entry_stage.path_points == tuple(
        (point[0], point[1]) for point in maneuver["points"]
    )


def test_reverse_maneuver_grounding_consumes_the_same_directed_poses():
    """If a reverse maneuver were selected, grounding sweeps that exact path.

    The planner gate prevents the selection (reverse execution is unsupported);
    this test injects the planner-shaped record into a real candidate and
    checks that the swept ENTRY stage is the same directed trajectory, so the
    handoff itself is direction-correct.
    """

    plan = plan_joint_parking(
        _target(),
        _start(),
        _all_clear_grid(),  # SYNTHETIC all-clear evidence (mechanism test)
        scene_id="cap15-07-03-01-reverse-handoff",
        max_endpoints=5,
        max_candidates=40,
        store_poses=False,
        ego_self_exclusion=True,
        entry_maneuver_search=True,
    )
    base = plan.selected
    assert base is not None
    reverse = next(
        item for item in _maneuvers() if item.strategy == MANEUVER_REVERSE_DUBINS
    )
    sampled = maneuver_poses(reverse, step_m=0.05)
    sampled_directions = [
        reverse.directions[sample.primitive_index] for sample in sampled
    ]
    sections: list[dict] = []
    for index, direction in enumerate(sampled_directions):
        if not sections or sections[-1]["direction"] != direction:
            sections.append(
                {
                    "start_index": index,
                    "end_index": index,
                    "direction": direction,
                }
            )
        else:
            sections[-1]["end_index"] = index
    record = {
        "maneuver_id": reverse.maneuver_id,
        "strategy": reverse.strategy,
        "word": reverse.word,
        "radius_m": reverse.radius_m,
        "start_pose": {
            "x_m": reverse.start_pose[0],
            "y_m": reverse.start_pose[1],
            "yaw_rad": reverse.start_pose[2],
        },
        "terminal_pose": {
            "x_m": reverse.terminal_pose[0],
            "y_m": reverse.terminal_pose[1],
            "yaw_rad": reverse.terminal_pose[2],
        },
        "via_pose": None,
        "target_heading_rad": TERMINAL_HEADING,
        "points": [[x, y] for x, y in reverse.points],
        "poses": [
            [sample.x, sample.y, sample.yaw_rad] for sample in sampled
        ],
        "direction_sections": sections,
        "primitive_directions": list(reverse.directions),
        "cusp_poses": [],
        "geometry_hash": maneuver_geometry_hash(reverse),
    }
    injected = replace(
        base,
        entry={**base.entry, "selected_maneuver": record},
    )
    trajectory = entry_trajectory_from_joint_candidate(
        injected,
        _target(),
        plan_target_id=plan.target_id,
        plan_status=plan.status,
        scene_id="cap15-07-03-01-reverse-handoff",
        observation_revision="2026-11-27T13:05:38.000290+00:00",
        observation_frame=170554761,
        task_id="cap15-07-03-01-reverse-handoff",
        evidence_refs=("test",),
    )
    entry_stage = next(
        stage for stage in trajectory.stages if stage.stage == ENTRY_STAGE_ENTRY
    )
    assert tuple(
        (round(pose[0], 9), round(pose[1], 9)) for pose in entry_stage.poses
    ) == tuple(
        (round(sample.x, 9), round(sample.y, 9)) for sample in sampled
    )
    assert entry_stage.poses[-1] == pytest.approx(
        (TERMINAL[0], TERMINAL[1], TERMINAL_HEADING)
    )
    # The reverse yaws are the vehicle orientation, not the motion tangent.
    for first, second in zip(entry_stage.poses, entry_stage.poses[1:]):
        dx, dy = second[0] - first[0], second[1] - first[1]
        if math.hypot(dx, dy) <= 1e-9:
            continue
        assert abs(
            _wrap(
                second[2] - (math.atan2(dy, dx) + math.pi)
            )
        ) <= math.radians(1.0)


def test_directed_pose_handoff_fails_closed_on_inconsistency():
    plan = plan_joint_parking(
        _target(),
        _start(),
        _all_clear_grid(),
        scene_id="cap15-07-03-01-clear",
        max_endpoints=5,
        max_candidates=40,
        store_poses=False,
        ego_self_exclusion=True,
        entry_maneuver_search=True,
    )
    maneuver = dict(plan.selected.entry["selected_maneuver"])
    route, _audit = _production_route()
    entry_start = (STAGING[0], STAGING[1], STAGING[2])

    stage = _entry_stage_from_maneuver(
        maneuver, entry_start=entry_start, production_route=route
    )
    assert len(stage.poses) == len(maneuver["poses"])

    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            maneuver,
            entry_start=(STAGING[0] + 0.05, STAGING[1], STAGING[2]),
            production_route=route,
        )

    wrong_terminal = dict(maneuver)
    wrong_terminal["poses"] = [list(pose) for pose in maneuver["poses"]]
    wrong_terminal["poses"][-1][0] += 0.5
    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            wrong_terminal, entry_start=entry_start, production_route=route
        )

    forged = dict(maneuver)
    forged["direction_sections"] = [
        {
            "start_index": 0,
            "end_index": len(maneuver["poses"]) - 1,
            "direction": DIRECTION_REVERSE,
        }
    ]
    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            forged, entry_start=entry_start, production_route=route
        )

    partial = dict(maneuver)
    partial["direction_sections"] = [
        {"start_index": 0, "end_index": 1, "direction": DIRECTION_FORWARD}
    ]
    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            partial, entry_start=entry_start, production_route=route
        )

    tampered_identity = dict(maneuver)
    tampered_identity["geometry_hash"] = "0" * 64
    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            tampered_identity, entry_start=entry_start, production_route=route
        )

    # A pose dragged off the recorded polyline is refused even when the
    # direction sections and end points are untouched.
    off_route = dict(maneuver)
    off_route["poses"] = [list(pose) for pose in maneuver["poses"]]
    middle = len(off_route["poses"]) // 2
    off_route["poses"][middle][0] += 0.6
    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            off_route, entry_start=entry_start, production_route=route
        )

    # A reverse gear sequence can not be reconstructed from points alone.
    reverse = next(
        item for item in _maneuvers() if item.strategy == MANEUVER_REVERSE_DUBINS
    )
    points_only = {
        "maneuver_id": reverse.maneuver_id,
        "strategy": reverse.strategy,
        "points": [[x, y] for x, y in reverse.points],
        "motion_directions": [DIRECTION_REVERSE],
        "start_pose": {
            "x_m": reverse.start_pose[0],
            "y_m": reverse.start_pose[1],
            "yaw_rad": reverse.start_pose[2],
        },
    }
    with pytest.raises(ValueError):
        _entry_stage_from_maneuver(
            points_only, entry_start=entry_start, production_route=route
        )


def test_forward_only_generation_is_preserved_when_reverse_is_disabled():
    forward_only = _maneuvers(include_reverse=False)
    assert all(
        item.strategy
        not in (MANEUVER_REVERSE_DUBINS, MANEUVER_FORWARD_CUSP_REVERSE)
        for item in forward_only
    )
    assert any(
        item.strategy == MANEUVER_PRODUCTION_ROUTE for item in forward_only
    )
    assert all(
        item.motion_directions == (DIRECTION_FORWARD,) for item in forward_only
    )

# --------------------------------------------------------------------------- #
# CAP-15-07-03-01-FIX: F1 cusp direction, F2 hash fail-closed, F3 propagation
# --------------------------------------------------------------------------- #


def _direction_sections(directions):
    sections: list[dict] = []
    for index, direction in enumerate(directions):
        if not sections or sections[-1]["direction"] != direction:
            sections.append(
                {
                    "start_index": index,
                    "end_index": index,
                    "direction": direction,
                }
            )
        else:
            sections[-1]["end_index"] = index
    return sections


def _directed(poses, directions, *, reference=None):
    return _directed_poses(
        poses,
        direction_sections=_direction_sections(directions),
        entry_start=poses[0],
        terminal_pose=poses[-1],
        reference_points=(
            tuple((pose[0], pose[1]) for pose in poses)
            if reference is None
            else reference
        ),
    )


def test_cusp_forward_to_reverse_is_accepted():
    """F1: a legal Forward -> Cusp -> Reverse sequence must not be rejected."""

    poses = [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (2.0, 0.0, 0.0),
        (1.5, 0.0, 0.0),
        (1.0, 0.0, 0.0),
    ]
    directions = [
        DIRECTION_FORWARD,
        DIRECTION_FORWARD,
        DIRECTION_FORWARD,
        DIRECTION_REVERSE,
        DIRECTION_REVERSE,
    ]
    assert _directed(poses, directions) == tuple(poses)


def test_cusp_reverse_to_forward_is_accepted():
    """F1: a legal Reverse -> Cusp -> Forward sequence must not be rejected."""

    poses = [
        (0.0, 0.0, 0.0),
        (-1.0, 0.0, 0.0),
        (-2.0, 0.0, 0.0),
        (-1.5, 0.0, 0.0),
        (-1.0, 0.0, 0.0),
    ]
    directions = [
        DIRECTION_REVERSE,
        DIRECTION_REVERSE,
        DIRECTION_REVERSE,
        DIRECTION_FORWARD,
        DIRECTION_FORWARD,
    ]
    assert _directed(poses, directions) == tuple(poses)


def test_same_direction_consecutive_sections_are_accepted():
    """F1: splitting one gear into adjacent same-direction sections is legal."""

    poses = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0), (3.0, 0.0, 0.0)]
    sections = [
        {"start_index": 0, "end_index": 1, "direction": DIRECTION_FORWARD},
        {"start_index": 2, "end_index": 3, "direction": DIRECTION_FORWARD},
    ]
    result = _directed_poses(
        poses,
        direction_sections=sections,
        entry_start=poses[0],
        terminal_pose=poses[-1],
        reference_points=((0.0, 0.0), (3.0, 0.0)),
    )
    assert result == tuple(poses)


def test_cusp_boundary_pose_is_explicit_and_uses_the_new_gear():
    """F1: the cusp pose is retained and the segment past it is the new gear."""

    poses = [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (2.0, 0.0, 0.0),
        (1.5, 0.0, 0.0),
        (1.0, 0.0, 0.0),
    ]
    directions = [
        DIRECTION_FORWARD,
        DIRECTION_FORWARD,
        DIRECTION_FORWARD,
        DIRECTION_REVERSE,
        DIRECTION_REVERSE,
    ]
    result = _directed(poses, directions)
    cusp = result[2]
    assert cusp == poses[2]
    assert cusp[0] == max(pose[0] for pose in poses)
    # Heading is continuous across the cusp; only the motion gear flips.
    assert math.isclose(result[2][2], result[3][2], abs_tol=1e-12)
    # Past the cusp the vehicle backs up (x decreases) despite facing east.
    assert result[3][0] < result[2][0]


def test_illegal_cusp_direction_switch_is_rejected():
    """F1: the fix must not allow a direction that contradicts the geometry."""

    poses = [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (2.0, 0.0, 0.0),
        (1.5, 0.0, 0.0),
        (1.0, 0.0, 0.0),
    ]
    entry_start = poses[0]
    terminal = poses[-1]
    reference = ((0.0, 0.0), (2.0, 0.0), (1.0, 0.0))

    # The whole path declared forward contradicts the reversal past the cusp.
    with pytest.raises(ValueError):
        _directed_poses(
            poses,
            direction_sections=[
                {
                    "start_index": 0,
                    "end_index": 4,
                    "direction": DIRECTION_FORWARD,
                }
            ],
            entry_start=entry_start,
            terminal_pose=terminal,
            reference_points=reference,
        )
    # Declaring the cross-cusp segment forward (the pre-fix reading) is refused.
    with pytest.raises(ValueError):
        _directed_poses(
            poses,
            direction_sections=[
                {"start_index": 0, "end_index": 2, "direction": DIRECTION_FORWARD},
                {"start_index": 3, "end_index": 4, "direction": DIRECTION_FORWARD},
            ],
            entry_start=entry_start,
            terminal_pose=terminal,
            reference_points=reference,
        )
    # Swapping the gears is refused by the first (forward) segment too.
    with pytest.raises(ValueError):
        _directed_poses(
            poses,
            direction_sections=[
                {"start_index": 0, "end_index": 2, "direction": DIRECTION_REVERSE},
                {"start_index": 3, "end_index": 4, "direction": DIRECTION_FORWARD},
            ],
            entry_start=entry_start,
            terminal_pose=terminal,
            reference_points=reference,
        )


@pytest.mark.parametrize(
    "sections",
    [
        None,
        (),
        [{"start_index": 0, "end_index": 1, "direction": DIRECTION_FORWARD}],
        [{"start_index": 0, "end_index": 2, "direction": "SIDEWAYS"}],
        [
            {"start_index": 0, "end_index": 0, "direction": DIRECTION_FORWARD},
            {"start_index": 2, "end_index": 2, "direction": DIRECTION_FORWARD},
        ],
        [{"start_index": "0", "end_index": 2, "direction": DIRECTION_FORWARD}],
        ["not-a-mapping"],
        [
            {"start_index": 0, "end_index": 2, "direction": DIRECTION_FORWARD},
            {"start_index": 2, "end_index": 2, "direction": DIRECTION_FORWARD},
        ],
    ],
)
def test_missing_or_incomplete_direction_information_is_rejected(sections):
    """F1: absent/partial/unknown direction sections fail closed."""

    poses = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0)]
    with pytest.raises(ValueError):
        _directed_poses(
            poses,
            direction_sections=sections,
            entry_start=poses[0],
            terminal_pose=poses[-1],
            reference_points=((0.0, 0.0), (2.0, 0.0)),
        )


def test_planner_cusp_record_is_accepted_end_to_end():
    """F1: a real planner Forward-Cusp-Reverse record now grounds a swept stage."""

    cusp = next(
        item
        for item in _maneuvers()
        if item.strategy == MANEUVER_FORWARD_CUSP_REVERSE
    )
    sampled = maneuver_poses(cusp, step_m=0.05)
    sampled_directions = [
        cusp.directions[sample.primitive_index] for sample in sampled
    ]
    assert set(sampled_directions) == {DIRECTION_FORWARD, DIRECTION_REVERSE}
    record = {
        "maneuver_id": cusp.maneuver_id,
        "strategy": cusp.strategy,
        "word": cusp.word,
        "radius_m": cusp.radius_m,
        "start_pose": {
            "x_m": cusp.start_pose[0],
            "y_m": cusp.start_pose[1],
            "yaw_rad": cusp.start_pose[2],
        },
        "terminal_pose": {
            "x_m": cusp.terminal_pose[0],
            "y_m": cusp.terminal_pose[1],
            "yaw_rad": cusp.terminal_pose[2],
        },
        "points": [[x, y] for x, y in cusp.points],
        "poses": [[sample.x, sample.y, sample.yaw_rad] for sample in sampled],
        "direction_sections": _direction_sections(sampled_directions),
        "primitive_directions": list(cusp.directions),
        "cusp_poses": [list(pose) for pose in cusp.cusp_poses],
        "geometry_hash": maneuver_geometry_hash(cusp),
    }
    stage = _entry_stage_from_maneuver(
        record, entry_start=STAGING, production_route=_production_route()[0]
    )
    assert stage.stage == ENTRY_STAGE_ENTRY
    assert len(stage.poses) == len(sampled)
    # Only the geometry handoff is fixed; production Entry execution stays
    # forward-only.
    assert entry_direction_execution_supported(cusp) is False


def _forward_maneuver_record():
    maneuver = next(
        item for item in _maneuvers() if item.strategy == MANEUVER_DUBINS_DIRECT
    )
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
        "cusp_poses": [],
        "primitive_directions": list(maneuver.directions),
        "geometry_hash": maneuver_geometry_hash(maneuver),
    }


def test_geometry_hash_missing_is_rejected():
    """F2: a record without a geometry hash is refused, never swept unverified."""

    record = _forward_maneuver_record()
    del record["geometry_hash"]
    with pytest.raises(ValueError, match="no recorded geometry hash"):
        _entry_stage_from_maneuver(
            record, entry_start=STAGING, production_route=_production_route()[0]
        )


def test_geometry_hash_mismatch_is_rejected():
    """F2: a tampered geometry hash is refused."""

    record = _forward_maneuver_record()
    record["geometry_hash"] = "0" * 64
    with pytest.raises(ValueError, match="does not match"):
        _entry_stage_from_maneuver(
            record, entry_start=STAGING, production_route=_production_route()[0]
        )


def test_geometry_hash_unverifiable_is_rejected():
    """F2: a record whose hash can not be re-derived is refused."""

    record = _forward_maneuver_record()
    del record["primitive_directions"]
    with pytest.raises(ValueError, match="can not be verified"):
        _entry_stage_from_maneuver(
            record, entry_start=STAGING, production_route=_production_route()[0]
        )


def test_geometry_hash_match_is_accepted():
    """F2: a matching hash preserves the existing verified behaviour."""

    record = _forward_maneuver_record()
    stage = _entry_stage_from_maneuver(
        record, entry_start=STAGING, production_route=_production_route()[0]
    )
    assert stage.stage == ENTRY_STAGE_ENTRY


def _entry_maneuver_set(status, ok):
    return {
        "status": status,
        "ok": ok,
        "alignment_status": "ALIGNED" if ok else "NOT_EVALUATED",
        "maneuver_count": 1 if ok else 0,
        "maneuvers": [],
        "selected_maneuver": None,
        "feasible_maneuver_ids": [],
        "reasons": [] if ok else ["RuntimeError:forced_search_failure"],
    }


def test_entry_maneuver_search_failure_is_a_hard_rejection():
    """F3: search failure is ENTRY_INCOMPATIBLE, never FEASIBLE."""

    scene, _target_obj = _scene(_all_clear_grid())
    endpoint = derive_approach_endpoints(scene)[0]
    families = default_connector_families(scene, endpoint)
    generated, _failures = build_connector_candidates(scene, endpoint, families)
    assert generated

    success = _entry_maneuver_set("ENTRY_AUDIT_OK", True)
    failure = _entry_maneuver_set("ENTRY_MANEUVER_SEARCH_FAILED", False)

    chosen = None
    baseline = None
    for candidate in generated:
        record = evaluate_connector(
            scene, candidate, endpoint, entry_maneuvers=success
        )
        if record["classification"] == CLASS_FEASIBLE:
            chosen = candidate
            baseline = record
            break
    assert chosen is not None, "the all-clear synthetic scene must yield a feasible connector"

    rejected = evaluate_connector(
        scene, chosen, endpoint, entry_maneuvers=failure
    )
    assert CLASS_ENTRY_INCOMPATIBLE not in baseline["blocking_reasons"]
    assert rejected["downstream"]["status"] == "ENTRY_AUDIT_FAILED"
    assert CLASS_ENTRY_INCOMPATIBLE in rejected["blocking_reasons"]
    assert rejected["classification"] == CLASS_ENTRY_INCOMPATIBLE
    assert rejected["classification"] != CLASS_FEASIBLE


def test_plan_scene_approach_never_reports_feasible_on_search_failure(monkeypatch):
    """F3: the failure survives to the plan's final classification."""

    import vln.carla.scene_approach_planning as sap

    def _raise(_scene_obj, _endpoint):
        raise RuntimeError("forced entry maneuver search failure")

    monkeypatch.setattr(sap, "_entry_maneuver_evaluation", _raise)
    scene, _target_obj = _scene(_all_clear_grid())
    plan = plan_scene_approach(scene, max_endpoints=1, max_candidates=6)

    assert plan.evaluations
    assert plan.feasible_candidate_ids == ()
    assert all(
        record["classification"] != CLASS_FEASIBLE
        for record in plan.evaluations
    )
    assert all(
        record["downstream"]["status"]
        != "FULL_CHAIN_GEOMETRIC_OK_PENDING_KINEMATICS"
        for record in plan.evaluations
    )
    assert plan.entry_maneuvers
    assert all(
        result["status"] == "ENTRY_MANEUVER_SEARCH_FAILED"
        for result in plan.entry_maneuvers.values()
    )
