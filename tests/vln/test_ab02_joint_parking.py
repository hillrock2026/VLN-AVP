"""AB-02: start-pose-driven joint parking planning and composition."""

from __future__ import annotations

import json
import math
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from vln.carla.joint_parking import (
    InvalidVehicleStartError,
    JointParkingCandidate,
    VehicleStartPose,
    live_ego_start,
    obstacles_from_object_attribution,
    plan_joint_parking,
    start_from_scenario,
)
from vln.carla.approach_endpoint_execution import load_approach_endpoint_plan
from vln.carla.joint_execution import (
    fixed_route_from_plan,
    joint_connector_plan_from_candidate,
    load_joint_connector_plan,
    write_approach_endpoint_plan,
    write_joint_connector_plan,
)
from vln.carla.north_w6_connector_search import CellGrid, load_cell_grid
from vln.carla.route_arbitration import select_execution_route
from vln.skills import (
    CompositionRequest,
    CompositionStatus,
    ExistingExecutionPlanAdapter,
    JointCandidateEvidence,
    ParkingTaskSpec,
    PlanVerdict,
    PlanningEvidence,
    SceneFacts,
    SkillComposer,
    SkillGraphValidator,
    build_default_registry,
)
from vln.skills.production_stages import resolve_measured_alignment_target
from vln.skills.validator import IssueCode

REPO_ROOT = Path(__file__).resolve().parents[2]
CAPTURE = REPO_ROOT / "docs/evidence/ab-02/corridor-capture-02/capture_result.json"
ATTRIBUTION = (
    REPO_ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c/03i-03-02-capture-01/raw_capture/object_attribution.json"
)
EVIDENCE_AVAILABLE = CAPTURE.is_file() and ATTRIBUTION.is_file()

TASK = ParkingTaskSpec(
    task_id="ab02-test", target_id="bay03", slot_node_id="park_slot"
)
CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
OBSTACLE = "KNOWN_OBSTACLE"
UNKNOWN = "UNKNOWN"


def _target():
    target = resolve_measured_alignment_target(
        "bay03", "park_slot", task_id="ab02-test"
    )
    assert target is not None
    return target


def _clear_grid(
    *,
    origin_x: float = -8.0,
    origin_y: float = -20.0,
    nx: int = 40,
    ny: int = 80,
    step: float = 0.2,
    blocked: tuple[tuple[int, int], ...] = (),
) -> CellGrid:
    statuses = [CLEAR] * (nx * ny)
    for ix, iy in blocked:
        statuses[iy * nx + ix] = OBSTACLE
    return CellGrid(
        origin_x=origin_x,
        origin_y=origin_y,
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )


def _start(
    name: str,
    x: float,
    y: float,
    yaw_deg: float,
    *,
    speed: float = 0.0,
    age_s: float = 0.0,
) -> VehicleStartPose:
    return VehicleStartPose(
        x=x,
        y=y,
        z=6.7,
        yaw_rad=math.radians(yaw_deg),
        speed_mps=speed,
        source=f"synthetic recorded start {name}",
        captured_at_utc=(datetime.now(timezone.utc) - timedelta(seconds=age_s)).isoformat(),
    )


def _plan(start: VehicleStartPose, grid: CellGrid, **kwargs):
    return plan_joint_parking(
        _target(),
        start,
        grid,
        evidence_dir="synthetic-clear-corridor",
        scene_id="ab02-synthetic",
        max_endpoints=5,
        max_candidates=40,
        **kwargs,
    )


def _evidence(candidate: JointParkingCandidate) -> JointCandidateEvidence:
    meta = candidate.to_metadata()
    return JointCandidateEvidence(
        candidate_id=meta["candidate_id"],
        feasible=meta["feasible"],
        start_pose=meta["start_pose"],
        connector=meta["connector"],
        staging_pose=meta["staging_pose"],
        approach=meta["approach"],
        alignment=meta["alignment"],
        entry=meta["entry"],
        rejection_reasons=tuple(meta["rejection_reasons"]),
        soft_costs=meta["soft_costs"],
        connector_planner=meta["connector_planner"],
        source="ab02 test",
    )


def _wide_scene(**overrides) -> SceneFacts:
    values = dict(
        scene_id="ab02-wide-clear",
        occupancy_grid_available=True,
        alignment_target_available=True,
        measured_bay_geometry_available=True,
        geometry_complete=True,
        geometry_production_ready=True,
        boundary_unverified=False,
        direct_entry_approach=True,
        obstacle_count=0,
        unknown_cell_count=0,
        aisle_width_m=6.0,
    )
    values.update(overrides)
    return SceneFacts(**values)


def test_clear_measured_corridor_produces_a_complete_candidate():
    plan = _plan(_start("w7", -4.2, -11.7, -90.0), _clear_grid())
    assert plan.status == "FEASIBLE"
    assert plan.selected is not None
    candidate = plan.selected
    assert candidate.feasible
    assert candidate.start_pose["x"] == pytest.approx(-4.2)
    assert candidate.start_pose["yaw_deg"] == pytest.approx(-90.0)
    assert candidate.staging_pose["endpoint_id"]
    assert candidate.connector["path_length_m"] > 0.0
    assert candidate.approach["status"] == "GEOMETRIC_CONTINUITY_VALID"
    assert candidate.entry["status"] == "ENTRY_AUDIT_OK"
    assert candidate.alignment["heading_error_deg"] == pytest.approx(0.0)
    assert all(item.start_pose["x"] == pytest.approx(-4.2) for item in plan.candidates)


def test_different_start_and_heading_change_the_candidates():
    plan_a = _plan(_start("w7", -4.2, -11.7, -90.0), _clear_grid())
    plan_b = _plan(_start("w7_yaw75", -4.2, -11.7, -75.0), _clear_grid())
    plan_c = _plan(_start("w6", -5.1, -9.9, -75.0), _clear_grid())

    assert plan_a.status == plan_b.status == plan_c.status == "FEASIBLE"
    selected = [plan_a.selected, plan_b.selected, plan_c.selected]
    assert all(item is not None for item in selected)
    assert selected[0].candidate_id != selected[1].candidate_id or (
        selected[0].soft_costs["path_length_m"]
        != pytest.approx(selected[1].soft_costs["path_length_m"])
    )
    assert selected[2].soft_costs["path_length_m"] > selected[0].soft_costs[
        "path_length_m"
    ]
    assert selected[2].start_pose["y"] == pytest.approx(-9.9)
    assert selected[1].start_pose["yaw_deg"] == pytest.approx(-75.0)


def test_start_outside_measured_coverage_is_refused_not_replaced():
    plan = _plan(_start("outside", 20.0, 0.0, -90.0), _clear_grid())
    assert plan.status != "FEASIBLE"
    assert plan.selected is None
    assert any(
        "OUTSIDE_GRID" in reason or "UNKNOWN" in reason for reason in plan.reasons
    )


def test_moving_stale_or_invalid_start_is_refused():
    with pytest.raises(InvalidVehicleStartError) as moving:
        _plan(_start("moving", -4.2, -11.7, -90.0, speed=1.0), _clear_grid())
    assert moving.value.code == "start_pose_moving"

    with pytest.raises(InvalidVehicleStartError) as stale:
        _plan(
            _start("stale", -4.2, -11.7, -90.0, age_s=120.0),
            _clear_grid(),
            max_start_age_s=60.0,
        )
    assert stale.value.code == "start_pose_stale"

    with pytest.raises(ValueError):
        VehicleStartPose(
            x=float("nan"),
            y=-11.7,
            z=6.7,
            yaw_rad=0.0,
            speed_mps=0.0,
            source="bad",
            captured_at_utc=datetime.now(timezone.utc).isoformat(),
        )


def test_all_candidates_are_refused_when_an_obstacle_blocks_the_corridor():
    # A 2.4 m wide known-obstacle band across the only route.
    blocked = tuple(
        (ix, iy)
        for ix in range(15, 27)
        for iy in range(30, 33)
    )
    plan = _plan(_start("w7", -4.2, -11.7, -90.0), _clear_grid(blocked=blocked))
    assert plan.status == "INFEASIBLE"
    assert plan.selected is None
    assert any(
        "INFEASIBLE_KNOWN_OBSTACLE" in reason for reason in plan.reasons
    )


def test_composer_and_validator_consume_the_joint_candidate():
    plan = _plan(_start("w7", -4.2, -11.7, -90.0), _clear_grid())
    assert plan.selected is not None
    evidence = _evidence(plan.selected)
    planning = PlanningEvidence(joint=evidence)
    registry = build_default_registry()
    composition = SkillComposer().compose(
        CompositionRequest(task=TASK, scene=_wide_scene(), planning=planning),
        registry,
    )
    assert composition.graph is not None
    assert composition.graph.metadata["joint_candidate_id"] == evidence.candidate_id
    assert any("joint candidate" in item for item in composition.rationale)

    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning,
    ).validate(composition.graph)
    assert validation.ok
    assert validation.checks["joint_plan"] is True

    # A graph that records a different candidate is refused.
    mismatched = composition.graph.__class__(
        graph_id=composition.graph.graph_id,
        task_id=composition.graph.task_id,
        scene_id=composition.graph.scene_id,
        nodes=composition.graph.nodes,
        terminal_node_ids=composition.graph.terminal_node_ids,
        entry_node_ids=composition.graph.entry_node_ids,
        metadata={
            **dict(composition.graph.metadata),
            "joint_candidate_id": "different-candidate",
        },
    )
    mismatch = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning,
    ).validate(mismatched)
    assert not mismatch.ok
    assert IssueCode.JOINT_PLAN_CANDIDATE_MISMATCH in mismatch.error_codes()


def test_infeasible_joint_evidence_blocks_composition():
    infeasible = JointCandidateEvidence(
        candidate_id="I_none",
        feasible=False,
        start_pose={"x": -4.2, "y": -11.7, "yaw_rad": -1.57},
        connector={"path_length_m": None},
        staging_pose={"endpoint_id": "staging"},
        approach={"status": "GEOMETRIC_CONTINUITY_FAILED"},
        alignment={"status": "refused"},
        entry={"status": "ENTRY_AUDIT_FAILED"},
        rejection_reasons=("INFEASIBLE_KNOWN_OBSTACLE",),
        connector_planner="vln.connector.analytic",
    )
    composition = SkillComposer().compose(
        CompositionRequest(
            task=TASK,
            scene=_wide_scene(),
            planning=PlanningEvidence(joint=infeasible),
        ),
        build_default_registry(),
    )
    assert composition.status == CompositionStatus.INFEASIBLE
    assert composition.graph is None
    assert any(
        "joint_plan_infeasible" in item for item in composition.unresolved_constraints
    )


def test_joint_connector_skill_must_match_graph_node():
    plan = _plan(_start("w7", -4.2, -11.7, -90.0), _clear_grid())
    assert plan.selected is not None
    evidence = _evidence(plan.selected)
    planning = PlanningEvidence(
        joint=evidence,
        connectors={
            evidence.connector_planner: PlanVerdict(
                planner=evidence.connector_planner,
                status="FEASIBLE",
                candidate_count=1,
                feasible_count=1,
                feasible_ids=(evidence.candidate_id,),
            )
        },
    )
    registry = build_default_registry()
    composition = SkillComposer().compose(
        CompositionRequest(
            task=TASK,
            scene=_wide_scene(
                direct_entry_approach=False,
                obstacle_count=1,
                unknown_cell_count=0,
            ),
            planning=planning,
        ),
        registry,
    )
    assert composition.graph is not None
    connector_node = composition.graph.node("plan_connector")
    assert connector_node.skill_id == evidence.connector_planner


def test_start_from_scenario_converts_degrees_and_records_source():
    from vln.carla.parking_scenarios import ParkingScenario

    scenario = ParkingScenario.from_path(
        REPO_ROOT / "configs/cap12_w7_yaw90_scenario.json"
    )
    start = start_from_scenario(
        scenario,
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )
    assert start.x == pytest.approx(scenario.spawn["x"])
    assert start.y == pytest.approx(scenario.spawn["y"])
    assert start.yaw_rad == pytest.approx(math.radians(scenario.spawn["yaw_deg"]))
    assert "scenario" in start.source


def test_live_ego_start_reads_transform_velocity_and_frame():
    from types import SimpleNamespace

    actor = SimpleNamespace(
        get_transform=lambda: SimpleNamespace(
            location=SimpleNamespace(x=-4.2, y=-11.7, z=5.78),
            rotation=SimpleNamespace(yaw=-90.0),
        ),
        get_velocity=lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0),
        get_world=lambda: SimpleNamespace(
            get_snapshot=lambda: SimpleNamespace(frame=12345)
        ),
    )
    start = live_ego_start(actor, source="test live ego")
    assert start.x == pytest.approx(-4.2)
    assert start.y == pytest.approx(-11.7)
    assert start.z == pytest.approx(5.78)
    assert start.yaw_rad == pytest.approx(math.radians(-90.0))
    assert start.speed_mps == pytest.approx(0.0)
    assert start.frame == 12345
    assert start.stopped
    assert start.source == "test live ego"


def test_joint_identity_reaches_every_node_and_execution_plan():
    plan = _plan(_start("w7", -4.2, -11.7, -90.0), _clear_grid())
    assert plan.selected is not None
    evidence = _evidence(plan.selected)
    feasible = [item for item in plan.candidates if item.feasible]
    planning = PlanningEvidence(
        joint=evidence,
        connectors={
            evidence.connector_planner: PlanVerdict(
                planner=evidence.connector_planner,
                status="FEASIBLE",
                candidate_count=len(plan.candidates),
                feasible_count=len(feasible),
                feasible_ids=tuple(item.candidate_id for item in feasible),
                selected_id=evidence.candidate_id,
            )
        },
    )
    registry = build_default_registry()
    composition = SkillComposer().compose(
        CompositionRequest(
            task=TASK,
            scene=_wide_scene(
                direct_entry_approach=False,
                obstacle_count=1,
                unknown_cell_count=0,
            ),
            planning=planning,
        ),
        registry,
    )
    graph = composition.graph
    assert graph is not None
    assert graph.metadata["joint_candidate_id"] == evidence.candidate_id
    assert all(
        node.metadata.get("joint_candidate_id") == evidence.candidate_id
        for node in graph.nodes
    )
    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning,
    ).validate(graph)
    assert validation.ok
    execution = ExistingExecutionPlanAdapter().build(
        graph,
        validation,
        registry,
        session_id="ab02-joint-plan-session",
        expected_context_revision=0,
        motion_targets={
            "align_vehicle": (0.0, 0.0, 0.0),
            "enter_bay": (0.0, 0.0, 0.0),
            "refine_pose": (0.0, 0.0, 0.0),
        },
    )
    assert execution.kernel_authorization_granted is False
    assert execution.kernel_requests
    assert all(
        request.request.capability_id == "parking.move"
        and request.authorized is False
        and request.request.session_id == "ab02-joint-plan-session"
        for request in execution.kernel_requests
    )


def test_joint_connector_execution_plan_preserves_the_evaluated_path(tmp_path):
    plan = _plan(_start("w7", -4.2, -11.7, -90.0), _clear_grid())
    assert plan.selected is not None
    candidate = plan.selected
    raw_path = candidate.connector["path"]
    assert len(raw_path) >= 2

    execution = joint_connector_plan_from_candidate(candidate)
    assert execution.candidate_id == candidate.candidate_id
    assert execution.start_pose[0] == pytest.approx(-4.2)
    assert execution.staging_pose[0] == pytest.approx(
        candidate.staging_pose["x"]
    )
    assert execution.poses[0][0] == pytest.approx(raw_path[0][0])
    assert execution.poses[-1][0] == pytest.approx(raw_path[-1][0])

    endpoint_path = write_approach_endpoint_plan(
        execution, tmp_path / "approach_endpoint_plan.json"
    )
    target = load_approach_endpoint_plan(endpoint_path)
    assert target.x == pytest.approx(candidate.staging_pose["x"])
    assert target.y == pytest.approx(candidate.staging_pose["y"])
    assert target.yaw_rad == pytest.approx(
        candidate.staging_pose["yaw_rad"], abs=1e-9
    )

    path_path = write_joint_connector_plan(
        execution, tmp_path / "joint_connector_plan.json"
    )
    loaded = load_joint_connector_plan(path_path)
    assert loaded.candidate_id == execution.candidate_id
    assert len(loaded.poses) == len(execution.poses)
    for loaded_pose, source_pose in zip(loaded.poses, execution.poses):
        assert loaded_pose == pytest.approx(source_pose, abs=1e-8)

    node_ids, points = fixed_route_from_plan(
        execution, start_node_id="w7", goal_node_id="park_entry"
    )
    assert node_ids == ["w7", "park_entry"]
    assert points == [[pose[0], pose[1]] for pose in execution.poses]


def test_fixed_route_is_returned_verbatim_without_replanning():
    nodes, points = select_execution_route(
        None,
        None,
        fixed_route=(["w7", "park_entry"], [[-4.2, -11.7], [-4.0, -17.19]]),
    )
    assert nodes == ("w7", "park_entry")
    assert points == ((-4.2, -11.7), (-4.0, -17.19))


@pytest.mark.skipif(not EVIDENCE_AVAILABLE, reason="AB-02 corridor capture absent")
def test_real_captured_corridor_reports_the_actual_verdict():
    grid = load_cell_grid(CAPTURE)
    attribution = json.loads(ATTRIBUTION.read_text(encoding="utf-8"))
    obstacles = obstacles_from_object_attribution(
        attribution, source_path=str(ATTRIBUTION)
    )
    plan = plan_joint_parking(
        _target(),
        _start("w7", -4.2, -11.7, -90.0),
        grid,
        known_obstacles=obstacles,
        evidence_dir=str(CAPTURE.parent),
        scene_id="ab02-real-capture",
        max_endpoints=5,
        max_candidates=40,
    )
    assert plan.candidates
    assert all(item.start_pose["x"] == pytest.approx(-4.2) for item in plan.candidates)
    if plan.status == "FEASIBLE":
        assert plan.selected is not None
        assert plan.selected.entry["status"] == "ENTRY_AUDIT_OK"
    else:
        assert plan.selected is None
        assert any(
            marker in " ".join(plan.reasons)
            for marker in (
                "INFEASIBLE_KNOWN_OBSTACLE",
                "UNKNOWN",
                "ALIGNMENT_INCOMPATIBLE",
                "OUTSIDE_GRID",
            )
        )

def _synthetic_candidate(*, start_yaw=0.0, end_yaw=0.0):
    return {
        "candidate_id": "synthetic_joint_candidate",
        "connector_planner": "vln.connector.analytic",
        "feasible": True,
        "start_pose": {"x": 0.0, "y": 0.0, "yaw_rad": start_yaw},
        "staging_pose": {"endpoint_id": "staging", "x": 2.0, "y": 0.0, "yaw_rad": end_yaw},
        "connector": {
            "path": [[0.0, 0.0, start_yaw], [1.0, 0.0, start_yaw], [2.0, 0.0, end_yaw]],
            "terminal": {
                "kind": "LINE",
                "window_m": 1.5,
                "heading_change_deg": 0.0,
                "max_heading_deg": 5.0,
                "window_pose_count": 2,
            },
        },
    }


def test_joint_plan_reads_the_declared_start_and_rejects_a_yaw_mismatch():
    candidate = _synthetic_candidate()
    plan = joint_connector_plan_from_candidate(candidate)
    assert plan.start_pose == pytest.approx((0.0, 0.0, 0.0))

    # A trajectory whose first heading contradicts the recorded start pose is
    # refused; it is not silently treated as the start.
    candidate = _synthetic_candidate()
    candidate["connector"]["path"][0] = [0.0, 0.0, 0.1]
    with pytest.raises(ValueError, match="start heading"):
        joint_connector_plan_from_candidate(candidate)


def test_joint_plan_does_not_rewrite_the_evaluated_endpoint_yaw():
    candidate = _synthetic_candidate()
    candidate["staging_pose"]["yaw_rad"] = 0.1
    # The evaluated path ends at yaw 0.0, not at the declared 0.1.
    with pytest.raises(ValueError, match="end heading"):
        joint_connector_plan_from_candidate(candidate)


def test_joint_plan_completes_position_only_trajectory_from_declared_poses():
    candidate = _synthetic_candidate()
    candidate["start_pose"]["yaw_rad"] = 0.2
    candidate["staging_pose"]["yaw_rad"] = -0.3
    candidate["connector"]["path"] = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]
    # Completing the yaw from the declared poses makes the last segment turn
    # 28.6 deg, so the evaluated terminal is ARC, not the LINE default.
    candidate["connector"]["terminal"]["kind"] = "ARC"
    plan = joint_connector_plan_from_candidate(candidate)
    assert plan.poses[0][2] == pytest.approx(0.2)
    assert plan.poses[-1][2] == pytest.approx(-0.3)
    assert plan.terminal_kind == "ARC"


def test_require_live_start_accepts_the_recorded_pose_and_refuses_drift():
    from vln.carla.approach_endpoint_execution import ApproachTerminalError
    from vln.carla.joint_execution import require_live_start

    plan = joint_connector_plan_from_candidate(_synthetic_candidate())
    check = require_live_start(
        plan, x=0.02, y=-0.01, yaw_rad=0.005, speed_mps=0.0
    )
    assert check["ok"] is True
    assert check["position_error_m"] < 0.05

    with pytest.raises(ApproachTerminalError) as error:
        require_live_start(plan, x=0.5, y=0.0, yaw_rad=0.0, speed_mps=0.0)
    assert error.value.code == "TERMINAL_START_INFEASIBLE"

    with pytest.raises(ApproachTerminalError):
        require_live_start(plan, x=0.0, y=0.0, yaw_rad=0.2, speed_mps=0.0)

    with pytest.raises(ApproachTerminalError):
        require_live_start(plan, x=0.0, y=0.0, yaw_rad=0.0, speed_mps=0.5)


def test_bay11_target_registers_a_production_entry_route():
    from vln.carla.alignment_scene import bay11_alignment_target
    from vln.carla.approach_feasibility import (
        endpoint_from_pose,
        evaluate_approach_endpoint,
    )
    from vln.carla.entry_scene import ENTRY_ROUTE_BUILDERS, build_bay11_entry_route

    target = bay11_alignment_target(task_id="ab02-bay11")
    assert (target.bay_id, target.slot_node_id) in ENTRY_ROUTE_BUILDERS
    # AlignmentTarget.geometry_status is the Alignment validity flag; the
    # joint scene builder maps "valid" to the Entry "production_route"
    # vocabulary for the Entry handoff.
    assert target.geometry_status == "valid"

    route, audit = build_bay11_entry_route(
        task_id="ab02-bay11",
        actual_pose=(*target.reference_xy, target.reference_heading_rad),
    )
    assert audit["ok"] is True
    assert audit["terminal_footprint_inside_bay"] is True
    assert audit["turn"]["max_required_steer_deg"] < audit["turn"]["max_steer_deg"]

    evaluation = evaluate_approach_endpoint(
        endpoint=endpoint_from_pose(
            target=target,
            x=target.reference_xy[0],
            y=target.reference_xy[1],
            yaw_rad=target.reference_heading_rad,
            endpoint_id="bay11_reference",
        ),
        target=target,
        task_id="ab02-bay11",
    )
    # CAP-18.02-03: the node identity stays bay11_turn, but the terminal area
    # is the target's measured staging reference. The staging pose is exactly
    # where Alignment hands the vehicle to Entry, so both modes accept it.
    assert evaluation.ok is True
    assert evaluation.terminal_reference.approach_node_id == "bay11_turn"
    assert evaluation.terminal_reference.terminal_xy == pytest.approx(
        target.reference_xy
    )
    assert not any(
        reason.startswith("approach_area_distance:")
        for reason in evaluation.reasons
    )

    # The fixed-trajectory joint mode uses the same measured staging handoff;
    # disabling the area gate must not change the Alignment verdict.
    joint_mode = evaluate_approach_endpoint(
        endpoint=evaluation.endpoint,
        target=target,
        task_id="ab02-bay11-joint-mode",
        enforce_approach_area=False,
    )
    assert joint_mode.ok is True
    assert joint_mode.alignment_status == "ALREADY_ALIGNED"


def test_fixed_route_arbitration_is_a_selected_route_without_graph_planning():
    from vln.carla.joint_execution import fixed_route_arbitration

    result = fixed_route_arbitration(
        start_node_id="w6",
        goal_node_id="bay11_turn",
        points=[(-5.1, -9.9), (-4.2, -11.7), (-4.14, -12.19)],
    )
    assert result.status == "selected"
    assert result.selected_edge == ("w6", "bay11_turn")
    assert result.route_node_ids == ("w6", "bay11_turn")
    assert result.route_points == (
        (-5.1, -9.9),
        (-4.2, -11.7),
        (-4.14, -12.19),
    )
    nodes, points = select_execution_route(
        result, None, fixed_route=(result.route_node_ids, result.route_points)
    )
    assert nodes == ("w6", "bay11_turn")
    assert points == result.route_points


def test_short_bay11_connector_is_unlocked_by_the_short_dubins_family():
    from vln.carla.alignment_scene import bay11_alignment_target

    grid = _clear_grid(origin_x=-12.0, origin_y=-20.0, nx=55, ny=80, step=0.2)
    target = bay11_alignment_target(task_id="ab02-test")
    start = _start("w4", -7.6, -7.6, -35.0)

    without = plan_joint_parking(
        target,
        start,
        grid,
        scene_id="ab02-bay11-min-radius-off",
        max_endpoints=5,
        max_candidates=20,
        include_short_dubins=False,
    )
    assert without.status != "FEASIBLE"

    with_min = plan_joint_parking(
        target,
        start,
        grid,
        scene_id="ab02-bay11-min-radius-on",
        max_endpoints=5,
        max_candidates=20,
        include_short_dubins=True,
    )
    # The short Dubins family still unlocks the *approach* geometry, but the
    # AB-02-02-04 real terminal-arc stop (0.621 m lateral, 19.365 deg) is
    # outside the measured Alignment correction space, so the complete joint
    # candidate is correctly rejected by the Alignment reachability gate.
    lsr = [
        item
        for item in with_min.candidates
        if item.candidate_id.endswith("DUBINS_LSR_r3.30")
    ]
    assert len(lsr) == 1
    candidate = lsr[0]
    assert with_min.status != "FEASIBLE"
    assert candidate.classification == "FEASIBLE"
    assert candidate.approach.get("endpoint_footprint_status") == (
        "FEASIBLE_UNDER_KNOWN_GEOMETRY"
    )
    assert candidate.entry.get("status") == "ENTRY_AUDIT_OK"
    assert candidate.feasible is False
    assert candidate.alignment_reachability["ok"] is False
    assert candidate.alignment_reachability["terminal_kind"] == "ARC"
    assert any(
        reason.startswith("ALIGNMENT_UNREACHABLE")
        for reason in candidate.rejection_reasons
    )
