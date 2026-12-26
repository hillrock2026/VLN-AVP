"""Focused tests for CAP-13-02-01 obstacle-aware connector topology planning.

Every scene is synthetic and offline. The production evaluator is exercised
where a final verdict is required. No CARLA connection, model call or vehicle
motion is involved.
"""

from __future__ import annotations

import math
import types
from pathlib import Path

import pytest

from vln.carla.connector_topology_planning import (
    CLASS_EXACT_CLOSURE_BLOCKED,
    CLOSURE_EXACT,
    GEOMETRY_CLEAR,
    GEOMETRY_INFEASIBLE,
    GEOMETRY_OUTSIDE,
    GEOMETRY_UNKNOWN,
    TOPOLOGY_DIRECT_ANALYTIC,
    TOPOLOGY_EASTWARD_SWEEP,
    TOPOLOGY_OBSTACLE_AWARE_LATTICE,
    TopologyConfig,
    check_connector_kinematics,
    check_exact_closure,
    plan_connector_topology,
    scan_connector_geometry,
)
from vln.carla.kinodynamic_connector_search import (
    STATUS_SEARCH_LIMIT,
    ConnectorSearchConfig,
)
from vln.carla.north_strip_w6_reassessment import Boundary, W6Inputs
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    Pose2D,
    SearchInputs,
    arc_primitive,
    line_primitive,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_approach_planning import (
    CLASS_FEASIBLE,
    CLASS_KINEMATICS,
    CLASS_KNOWN_OBSTACLE,
    CLASS_OUTSIDE_GRID,
    CLASS_UNKNOWN,
    HANDOFF_STAGING_ENTRY,
    ApproachScene,
    EntryHandoff,
    derive_approach_endpoints,
    scene_from_search_inputs,
    select_search_endpoints,
)
from vln.parking.alignment import AlignmentTolerances
from vln.skills.builtin import (
    build_default_registry,
    classify_topology_plan,
    skill_connector_topology,
)
from vln.skills.contract import FailureState

REPO_ROOT = Path(__file__).resolve().parents[2]
MODULE = REPO_ROOT / "src/vln/carla/connector_topology_planning.py"

_ORIGIN = (-30.0, -30.0)
_STEP = 0.2
_START = (-6.0, 2.0, -75.0)
_ENTRY_XY = (-6.0, -9.0)
_REFERENCE_XY = (-6.0, -6.0)
_HEADING = math.radians(-90.0)


def _cell(x: float, y: float) -> tuple[int, int]:
    return (
        int(round((x - _ORIGIN[0]) / _STEP)),
        int(round((y - _ORIGIN[1]) / _STEP)),
    )


def _band(
    x0: float, x1: float, y0: float, y1: float
) -> list[tuple[int, int]]:
    cells = []
    steps_x = int(round((x1 - x0) / _STEP)) + 1
    steps_y = int(round((y1 - y0) / _STEP)) + 1
    for i in range(steps_x):
        for j in range(steps_y):
            cells.append(_cell(x0 + i * _STEP, y0 + j * _STEP))
    return cells


def _inputs(
    *,
    known_cells=(),
    unknown_cells=(),
    nx=300,
    ny=300,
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
    start = types.SimpleNamespace(
        x=_START[0],
        y=_START[1],
        yaw_rad=math.radians(_START[2]),
        to_metadata=lambda: {
            "x": _START[0],
            "y": _START[1],
            "yaw_rad": math.radians(_START[2]),
            "start_id": "synthetic",
        },
    )
    w6 = W6Inputs(
        evidence_dir=Path("."),
        start=start,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=types.SimpleNamespace(
            min_x=-20.0, max_x=20.0, min_y=-20.0, max_y=20.0
        ),
        target_center_xy=_REFERENCE_XY,
        target_heading_rad=_HEADING,
        edge_y_m=-20.0,
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary(
            "west", "TEST", (-25.0, -25.0), (-25.0, 25.0), 0.2, True
        ),
        south_line=Boundary("south", "TEST", (-30.0, -29.0), (5.0, -29.0), 0.0, False),
        east_visual_boundary=Boundary(
            "east", "TEST", (20.0, -20.0), (20.0, 20.0), 0.0, False
        ),
        wheel_stop_polygon=(
            (-25.0, -25.0),
            (-25.0, -24.8),
            (-24.8, -24.8),
            (-24.8, -25.0),
        ),
        footprint=Footprint(half_length=2.503, half_width=0.94, front_margin=0.3),
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="synthetic topology test scene",
    )
    return SearchInputs(w6=w6, cells=grid, corridor_geometry={}, source_hashes={})


def _entry_evaluator(_endpoint):
    return {
        "status": "ENTRY_AUDIT_OK",
        "ok": True,
        "reasons": [],
        "geometry_status": "production_route",
        "unresolved": [],
    }


def _scene(**inputs_kwargs) -> ApproachScene:
    inputs = _inputs(**inputs_kwargs)
    handoff = EntryHandoff(
        entry_xy=_ENTRY_XY,
        approach_heading_rad=_HEADING,
        standoffs_m=(3.0,),
        lateral_offsets_m=(-0.15, 0.0, 0.15),
        source="synthetic staging handoff",
        production_route_defined=True,
        reference_xy=_REFERENCE_XY,
        entry_evaluator=_entry_evaluator,
    )
    w6 = inputs.w6
    return ApproachScene(
        scene_id="synthetic_staging",
        inputs=inputs,
        bay_center_xy=_REFERENCE_XY,
        bay_heading_rad=_HEADING,
        footprint=w6.footprint,
        tolerances=w6.tolerances,
        wheelbase_m=w6.wheelbase_m,
        max_steer_rad=w6.max_steer_rad,
        mode=HANDOFF_STAGING_ENTRY,
        source="synthetic staging scene",
        handoff=handoff,
    )


def _config(**kwargs) -> TopologyConfig:
    defaults = {
        "max_candidates": 8,
        "max_candidates_per_endpoint": 6,
        "max_endpoints": 1,
    }
    defaults.update(kwargs)
    return TopologyConfig(**defaults)


def _plan(scene=None, **config_kwargs):
    return plan_connector_topology(_scene() if scene is None else scene, config=_config(**config_kwargs))


def _topologies(plan):
    return {item.topology for item in plan.candidates}


def _straight_chain(x=-6.0, y=2.0, yaw=-90.0, length=8.0):
    start = Pose2D(x, y, math.radians(yaw))
    return (line_primitive(start, length),)


def test_clear_scene_produces_executable_candidate():
    plan = _plan(topologies=(TOPOLOGY_DIRECT_ANALYTIC, TOPOLOGY_EASTWARD_SWEEP))
    assert plan.candidates
    assert CLASS_FEASIBLE in plan.classification_counts
    assert plan.executable_candidate_ids
    assert plan.best_executable_candidate_id in plan.executable_candidate_ids
    assert plan.ranked_executable
    for result in plan.candidates:
        assert result.geometry["status"] in (
            GEOMETRY_CLEAR,
            GEOMETRY_UNKNOWN,
            GEOMETRY_OUTSIDE,
            GEOMETRY_INFEASIBLE,
        )
        if result.executable:
            assert result.geometry["status"] == GEOMETRY_CLEAR
            assert result.kinematics["status"] == "FORWARD_ONLY_VALID"
            assert result.closure["status"] == CLOSURE_EXACT
            assert result.evaluation is not None
            end = result.primitives[-1].end
            endpoint = next(
                item
                for item in plan.searched_endpoints
                if item.endpoint_id == result.endpoint_id
            )
            assert (end.x, end.y) == pytest.approx((endpoint.x, endpoint.y))
            assert abs(
                math.degrees(
                    math.remainder(end.yaw_rad - endpoint.yaw_rad, 2 * math.pi)
                )
            ) <= 1e-6


def test_unknown_cells_are_unknown_not_infeasible():
    unknown = _band(-20.0, 20.0, -2.7, -2.2)
    plan = _plan(scene=_scene(unknown_cells=unknown))
    assert plan.candidates
    assert plan.executable_candidate_ids == ()
    assert plan.classification_counts.get(CLASS_UNKNOWN, 0) > 0
    assert plan.classification_counts.get(CLASS_KNOWN_OBSTACLE, 0) == 0
    unknown_results = [
        item for item in plan.candidates if item.classification == CLASS_UNKNOWN
    ]
    assert unknown_results
    for result in unknown_results:
        assert result.geometry["status"] == GEOMETRY_UNKNOWN
        assert result.geometry["known_cell_count"] == 0
        assert result.kinematics["status"] == "NOT_CHECKED"
        assert result.evaluation is None


def test_known_obstacle_is_infeasible_and_stops_the_pipeline():
    known = _band(-20.0, 20.0, -2.7, -2.2)
    plan = _plan(scene=_scene(known_cells=known))
    assert plan.candidates
    assert plan.classification_counts == {CLASS_KNOWN_OBSTACLE: len(plan.candidates)}
    for result in plan.candidates:
        assert result.geometry["status"] == GEOMETRY_INFEASIBLE
        assert result.geometry["known_cell_count"] > 0
        assert result.evaluation is None
        assert CLASS_KNOWN_OBSTACLE in result.blocking_reasons


def test_geometry_clear_requires_the_complete_footprint():
    far = _scene(
        known_cells=_band(-4.5, -4.3, -4.0, -1.0)
    )
    near = _scene(
        known_cells=_band(-5.4, -5.2, -4.0, -1.0)
    )
    chain = _straight_chain()
    far_scan = scan_connector_geometry(far, chain)
    near_scan = scan_connector_geometry(near, chain)
    assert far_scan["status"] == GEOMETRY_CLEAR
    assert near_scan["status"] == GEOMETRY_INFEASIBLE
    # 1.5 m to the east is outside the 0.94 m half-width; 0.8 m is inside it.
    assert near_scan["known_pose_count"] > 0


def test_outside_coverage_is_distinct_from_unknown():
    plan = _plan(
        scene=_scene(nx=51),
        topologies=(TOPOLOGY_EASTWARD_SWEEP,),
    )
    assert plan.candidates
    outside = [
        item for item in plan.candidates if item.geometry["status"] == GEOMETRY_OUTSIDE
    ]
    assert outside
    assert plan.classification_counts.get(CLASS_OUTSIDE_GRID, 0) == len(outside)
    for result in outside:
        assert result.evaluation is None
        assert CLASS_OUTSIDE_GRID in result.blocking_reasons
        assert CLASS_UNKNOWN not in result.blocking_reasons


def test_kinematics_are_checked_after_clear_geometry():
    plan = _plan(topologies=(TOPOLOGY_DIRECT_ANALYTIC, TOPOLOGY_EASTWARD_SWEEP))
    for result in plan.candidates:
        if result.geometry["status"] != GEOMETRY_CLEAR:
            assert result.kinematics["status"] == "NOT_CHECKED"
            continue
        assert result.kinematics["status"] in (
            "FORWARD_ONLY_VALID",
            "FORWARD_ONLY_FAILED",
        )
        if result.classification == CLASS_KINEMATICS:
            assert result.evaluation is None
            assert CLASS_KINEMATICS in result.blocking_reasons


def test_kinematics_check_rejects_sub_minimum_radius_and_discontinuity():
    scene = _scene()
    start = Pose2D(-6.0, 2.0, math.radians(-75.0))
    tight = (arc_primitive(start, 0.5 * scene.min_radius_m, math.radians(20.0)),)
    record = check_connector_kinematics(scene, tight)
    assert record["status"] == "FORWARD_ONLY_FAILED"
    assert "steering_limit_exceeded" in record["reasons"]
    assert "radius_below_legal_minimum" in record["reasons"]

    line = line_primitive(start, 1.0)
    detached = arc_primitive(
        Pose2D(line.end.x + 0.5, line.end.y, line.end.yaw_rad),
        scene.min_radius_m,
        math.radians(20.0),
    )
    record = check_connector_kinematics(scene, (line, detached))
    assert record["status"] == "FORWARD_ONLY_FAILED"
    assert "primitive_position_discontinuity" in record["reasons"]

    legal = check_connector_kinematics(scene, _straight_chain())
    assert legal["status"] == "FORWARD_ONLY_VALID"


def test_exact_closure_blocked_is_its_own_status():
    chain = _straight_chain()
    target = Pose2D(-6.0, -6.0, math.radians(-90.0))
    record = check_exact_closure(chain, target)
    assert record["status"] == CLOSURE_EXACT

    # The straight ends 1.8 m short of the target: closure is not exact.
    blocked = check_exact_closure(chain, Pose2D(-6.0, -7.8, math.radians(-90.0)))
    assert blocked["status"] == CLASS_EXACT_CLOSURE_BLOCKED
    assert blocked["position_residual_m"] > 1.0
    assert blocked["status"] != CLASS_KNOWN_OBSTACLE


def test_search_exhaustion_is_not_infeasible():
    config = _config(
        topologies=(TOPOLOGY_OBSTACLE_AWARE_LATTICE,),
        lattice=ConnectorSearchConfig(max_expansions=1),
    )
    plan = plan_connector_topology(_scene(), config=config)
    assert plan.candidates == ()
    assert plan.executable_candidate_ids == ()
    assert plan.classification_counts == {}
    assert plan.failures
    failure = plan.failures[0]
    assert failure["topology"] == TOPOLOGY_OBSTACLE_AWARE_LATTICE
    assert failure["status"] == STATUS_SEARCH_LIMIT
    assert failure["kind"] == "search"
    assert "infeasible" not in str(failure["reason"]).lower()


def test_sweep_topology_leads_laterally_then_sweeps():
    plan = _plan(topologies=(TOPOLOGY_EASTWARD_SWEEP,))
    sweep = [item for item in plan.candidates if item.topology == TOPOLOGY_EASTWARD_SWEEP]
    assert sweep
    for result in sweep:
        parameters = result.parameters
        assert parameters["lead_angle_deg"] > 0.0
        assert parameters["lead_lateral_displacement_m"] > 0.0
        assert parameters["radius1_m"] >= plan.scene.min_radius_m - 1e-9
        assert parameters["radius2_m"] >= plan.scene.min_radius_m - 1e-9
        # The lead is Left(+angle) [straight] Right(-angle) and returns to the
        # start heading before the sweep begins.
        assert result.primitives[0].kind == "ARC"
        assert result.primitives[0].delta_psi_rad > 0.0
        lead_end_index = 2 if result.primitives[1].kind == "LINE" else 1
        lead_end = result.primitives[lead_end_index]
        assert lead_end.kind == "ARC"
        assert lead_end.delta_psi_rad < 0.0
        assert abs(
            math.remainder(
                lead_end.end.yaw_rad - result.primitives[0].start.yaw_rad,
                2.0 * math.pi,
            )
        ) <= 1e-9


def test_sweep_window_reports_no_clear_lead_when_blocked():
    known = _band(-20.0, 20.0, -2.7, -2.2)
    plan = _plan(
        scene=_scene(known_cells=known),
        topologies=(TOPOLOGY_EASTWARD_SWEEP,),
    )
    summary = next(
        item
        for item in plan.topology_summaries
        if item["topology"] == TOPOLOGY_EASTWARD_SWEEP
    )
    assert summary["lead_window"]
    assert summary["lead_window_empty"] is True
    assert all(
        entry["clear_candidate_count"] == 0
        for entry in summary["lead_window"]
    )
    assert all(
        entry["best_geometry_status"] == GEOMETRY_INFEASIBLE
        for entry in summary["lead_window"]
    )


def test_budget_is_bounded_and_reported():
    plan = _plan(max_candidates=4, max_candidates_per_endpoint=4)
    assert len(plan.candidates) <= 4
    assert plan.considered_candidate_count >= len(plan.candidates)
    assert plan.truncated is True
    with pytest.raises(ValueError):
        TopologyConfig(max_candidates=10_000)


def test_planner_is_deterministic():
    first = plan_connector_topology(
        _scene(), config=_config(topologies=(TOPOLOGY_EASTWARD_SWEEP,))
    )
    second = plan_connector_topology(
        _scene(), config=_config(topologies=(TOPOLOGY_EASTWARD_SWEEP,))
    )
    assert first.to_metadata() == second.to_metadata()
    assert [item.candidate_id for item in first.candidates] == [
        item.candidate_id for item in second.candidates
    ]


def test_endpoints_come_from_the_scene():
    scene = _scene()
    config = _config()
    plan = plan_connector_topology(scene, config=config)
    expected = select_search_endpoints(
        scene,
        derive_approach_endpoints(scene),
        max_endpoints=config.max_endpoints,
    )
    assert [item.endpoint_id for item in plan.searched_endpoints] == [
        item.endpoint_id for item in expected
    ]
    assert all(
        item.parameters["endpoint_lateral_m"] is not None
        for item in plan.candidates
        if item.topology == TOPOLOGY_EASTWARD_SWEEP
    )


def test_module_contains_no_scene_specific_constants():
    text = MODULE.read_text(encoding="utf-8")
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
    ):
        assert literal not in text, literal

# ----------------------------------------------------------------------
# Skill Framework integration
# ----------------------------------------------------------------------


def test_topology_skill_is_registered_and_executable():
    registry = build_default_registry()
    discovered = registry.discover_for_output("connector_topology_plan")
    assert [item.skill_id for item in discovered] == ["vln.connector.topology"]
    assert registry.is_executable("vln.connector.topology")
    contract = registry.get("vln.connector.topology")
    assert contract.implementation is skill_connector_topology
    assert contract.metadata["production_reference"] == (
        "vln.carla.connector_topology_planning:plan_connector_topology"
    )
    assert registry.verify_implementations() == ()


def test_topology_skill_reports_ok_only_for_executable_candidates():
    result = skill_connector_topology({"scene": _scene(), "config": _config()})
    plan = result["connector_topology_plan"]
    assert plan.executable_candidate_ids
    assert result["outcome"] == FailureState.OK
    assert result["failure_state"] is None
    assert result["summary"]["executable_candidate_ids"] == list(
        plan.executable_candidate_ids
    )


def test_topology_skill_keeps_evidence_gaps_and_infeasibility_distinct():
    # The direct family set has 11 candidates; a 12-candidate budget evaluates
    # all of them, so the verdict is not confounded by truncation.
    narrow = {
        "max_candidates": 12,
        "max_candidates_per_endpoint": 12,
        "topologies": (TOPOLOGY_DIRECT_ANALYTIC,),
    }
    unknown = skill_connector_topology(
        {
            "scene": _scene(unknown_cells=_band(-20.0, 20.0, -2.7, -2.2)),
            "config": _config(**narrow),
        }
    )
    assert unknown["outcome"] == FailureState.UNKNOWN
    assert unknown["outcome"] != FailureState.INFEASIBLE

    known = skill_connector_topology(
        {
            "scene": _scene(known_cells=_band(-20.0, 20.0, -2.7, -2.2)),
            "config": _config(**narrow),
        }
    )
    assert known["outcome"] == FailureState.INFEASIBLE


def test_truncated_topology_is_unknown_not_infeasible():
    config = _config(
        max_candidates=2,
        max_candidates_per_endpoint=2,
        topologies=(TOPOLOGY_EASTWARD_SWEEP,),
    )
    plan = plan_connector_topology(
        _scene(known_cells=_band(-20.0, 20.0, -2.7, -2.2)),
        config=config,
    )
    assert plan.truncated is True
    assert plan.classification_counts.get(CLASS_KNOWN_OBSTACLE)
    assert classify_topology_plan(plan) == FailureState.UNKNOWN

    result = skill_connector_topology(
        {
            "scene": _scene(known_cells=_band(-20.0, 20.0, -2.7, -2.2)),
            "config": config,
        }
    )
    assert result["outcome"] == FailureState.UNKNOWN
    assert result["failure_state"] == FailureState.UNKNOWN


def test_topology_skill_keeps_search_limit_distinct_from_infeasibility():
    config = _config(
        topologies=(TOPOLOGY_OBSTACLE_AWARE_LATTICE,),
        lattice=ConnectorSearchConfig(max_expansions=1),
    )
    result = skill_connector_topology({"scene": _scene(), "config": config})
    assert result["outcome"] == FailureState.SEARCH_LIMIT_REACHED
    assert result["failure_state"] == FailureState.SEARCH_LIMIT_REACHED
    assert result["connector_topology_plan"].candidates == ()


def test_topology_skill_does_not_claim_success_without_entry_geometry():
    scene = scene_from_search_inputs(_inputs(), scene_id="synthetic_in_bay")
    config = _config(
        max_candidates=2,
        max_candidates_per_endpoint=2,
        topologies=(TOPOLOGY_DIRECT_ANALYTIC,),
    )
    result = skill_connector_topology({"scene": scene, "config": config})
    plan = result["connector_topology_plan"]
    assert plan.executable_candidate_ids == ()
    assert result["outcome"] == FailureState.UNKNOWN
    assert classify_topology_plan(plan) == FailureState.UNKNOWN
