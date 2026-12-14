"""CAP-18.02-03: runtime descriptor safety and scene-derived Approach endpoint.

Uses the production descriptor, evidence builder, scene composer, endpoint
planner, terminal planner and CAP-17 re-observation helpers. No CARLA world,
Session, Permit or vehicle motion is created.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target, bay11_alignment_target
from vln.carla.approach_endpoint_execution import (
    ApproachExecutionTarget,
    load_approach_endpoint_plan,
    plan_approach_terminal,
)
from vln.carla.approach_feasibility import (
    ApproachEndpoint,
    ApproachPlanStatus,
    generate_route_terminal_endpoints,
    plan_approach_endpoint,
    resolve_approach_terminal_reference,
)
from vln.carla.parking_target_descriptor import require_target_descriptor
from vln.carla.target_profiles import require_target_profile
from vln.carla.underground_carpark_parking import (
    BAY11_TURN_NODE_ID,
    BAY11_TURN_XY,
    underground_carpark_parking_graph,
)
from vln.skills.builtin import build_default_registry
from vln.skills.composer import ParkingTaskSpec, PlanningEvidence
from vln.skills.scene_pipeline import plan_scene_skill_graph
from vln.skills.validator import SkillGraphValidator

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNNER = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"
REOBSERVE = REPO_ROOT / "scripts" / "cap17_02_03_02b_reobserve.py"
TASK = "cap18-02-03"


def _fake_carla() -> types.ModuleType:
    module = types.ModuleType("carla")
    for name in ("Location", "Rotation", "Transform", "VehicleControl"):
        setattr(
            module,
            name,
            type(name, (), {"__init__": lambda self, *args, **kwargs: None}),
        )
    return module


def _load_script(name: str, path: Path, module_name: str):
    original = sys.modules.get("carla")
    sys.modules["carla"] = _fake_carla()
    try:
        spec = importlib.util.spec_from_file_location(module_name, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        if original is None:
            sys.modules.pop("carla", None)
        else:
            sys.modules["carla"] = original


@pytest.fixture(scope="module")
def runner():
    return _load_script("cap130102_under_test", RUNNER, "cap130102_under_test")


@pytest.fixture(scope="module")
def reobserve():
    return _load_script(
        "cap17_02_03_02b_under_test", REOBSERVE, "cap17_02_03_02b_under_test"
    )


def _east11_target():
    return require_target_profile("east11", "east11_slot").alignment_target(
        task_id=TASK
    )


# ---------------------------------------------------------------------------
# A. Runtime descriptor propagation
# ---------------------------------------------------------------------------


def test_east11_runtime_evidence_keeps_unverified_boundary_and_partial_geometry(runner):
    descriptor = require_target_descriptor("east11")
    evidence = runner._measured_target_evidence(
        _east11_target(),
        descriptor=descriptor,
        obstacle_count=0,
        occupancy_grid_available=True,
        source="test:east11",
    )
    assert evidence.boundary_unverified is True
    assert evidence.geometry_production_ready is False
    assert descriptor.planning_ready is True
    assert descriptor.boundary_verified is False


def test_runtime_evidence_for_legacy_targets_does_not_regress(runner):
    for bay_id, builder in (
        ("bay03", bay03_alignment_target),
        ("bay11", bay11_alignment_target),
    ):
        descriptor = require_target_descriptor(bay_id)
        evidence = runner._measured_target_evidence(
            builder(task_id=TASK),
            descriptor=descriptor,
            obstacle_count=1,
            occupancy_grid_available=True,
            source=f"test:{bay_id}",
        )
        assert evidence.boundary_unverified is False
        assert evidence.geometry_production_ready is True


def test_missing_descriptor_fails_closed(runner):
    with pytest.raises(RuntimeError, match="target_descriptor_unavailable"):
        runner._require_target_descriptor(
            types.SimpleNamespace(bay_id="unregistered_target"),
            context="test",
        )
    with pytest.raises(RuntimeError, match="target_descriptor_unavailable"):
        runner._measured_target_evidence(
            types.SimpleNamespace(bay_id="unregistered_target"),
            descriptor=None,
            obstacle_count=0,
            occupancy_grid_available=False,
            source="test",
        )


def test_runtime_checkpoint_preserves_east11_flags(runner, monkeypatch):
    target = _east11_target()
    descriptor = require_target_descriptor("east11")
    monkeypatch.setattr(
        runner, "resolve_measured_alignment_target", lambda *a, **k: target
    )

    captured = {}

    class _Checkpoint:
        runtime_bundle = None
        decision = None

        def to_metadata(self):
            return {"checkpoint_id": "after_binding"}

    def _checkpoint(**kwargs):
        captured["evidence"] = kwargs["evidence"]
        return _Checkpoint()

    monkeypatch.setattr(runner, "run_runtime_observation_checkpoint", _checkpoint)
    monkeypatch.setattr(runner, "occupancy_grid_of", lambda bundle: None)
    monkeypatch.setattr(
        runner,
        "capture_target_region",
        lambda *a, **k: (_ for _ in ()).throw(RuntimeError("no carla")),
    )

    ego = types.SimpleNamespace(
        bounding_box=types.SimpleNamespace(
            location=types.SimpleNamespace(z=0.0),
            extent=types.SimpleNamespace(z=1.0),
        ),
        get_transform=lambda: types.SimpleNamespace(
            location=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
            rotation=types.SimpleNamespace(yaw=0.0),
        ),
    )
    bundle = types.SimpleNamespace(scene_id="test:east11")
    ctx = {
        "scenario": types.SimpleNamespace(parked_obstacle_bay=None),
        "scene_graph": types.SimpleNamespace(bundle=bundle),
        "ego": ego,
        "session": types.SimpleNamespace(world=None),
        "registry": build_default_registry(),
        "task_spec": ParkingTaskSpec(
            task_id=TASK,
            target_id="east11",
            slot_node_id="east11_slot",
        ),
        "composition": types.SimpleNamespace(graph=None),
    }
    binding = types.SimpleNamespace(bay_id="east11", slot_node_id="east11_slot")
    args = types.SimpleNamespace(runtime_observation_max_cells=1000)

    record, checkpoint, _evidence = runner._runtime_observation_record(
        ctx, binding, args, checkpoint_id="after_binding", role="baseline"
    )
    assert checkpoint is not None
    base = captured["evidence"].base
    assert base.boundary_unverified is True
    assert base.geometry_production_ready is False
    assert record["checkpoint_id"] == "after_binding"
    assert descriptor.boundary_verified is False


def test_scene_facts_receive_descriptor_flags_and_east11_stays_pending(runner):
    descriptor = require_target_descriptor("east11")
    evidence = runner._measured_target_evidence(
        _east11_target(),
        descriptor=descriptor,
        obstacle_count=0,
        occupancy_grid_available=False,
        source="test:east11",
    )
    result = plan_scene_skill_graph(
        "cap18-02-03:east11",
        evidence,
        None,
        build_default_registry(),
        task=ParkingTaskSpec(
            task_id=TASK,
            target_id="east11",
            slot_node_id="east11_slot",
        ),
        preferred_slot_id="east11_slot",
        target_identity_verified=True,
    )
    facts = result.bundle.facts
    assert facts.boundary_unverified is True
    assert facts.geometry_production_ready is False
    assert result.composition.status == "PENDING_EVIDENCE"
    validation = SkillGraphValidator(
        build_default_registry(),
        context_types=result.composition.context_types,
        facts=result.composition.facts,
        planning=PlanningEvidence(),
        require_executable=True,
    ).validate(result.composition.graph)
    assert validation.execution_ready is False


# ---------------------------------------------------------------------------
# B. bay11 scene-derived Approach endpoint
# ---------------------------------------------------------------------------


def _route(start_node: str, goal_node: str):
    graph = underground_carpark_parking_graph()
    path, status = graph.astar(start_node, goal_node)
    assert path is not None, status
    return tuple(graph.points(path))


def test_plan_metadata_carries_terminal_area_to_the_executor(tmp_path):
    target = bay11_alignment_target(task_id=TASK)
    route = _route("w4", BAY11_TURN_NODE_ID)
    plan = plan_approach_endpoint(
        task_id=TASK, target=target, route_points=route
    )
    assert plan.selected is not None
    metadata = plan.to_metadata()
    reference = metadata["approach_reference"]
    assert reference["approach_node_id"] == BAY11_TURN_NODE_ID
    assert reference["approach_node_xy"] == pytest.approx(list(BAY11_TURN_XY))
    assert reference["terminal_xy"] == pytest.approx(list(target.reference_xy))

    path = tmp_path / "approach_endpoint_plan.json"
    path.write_text(json.dumps(metadata), encoding="utf-8")
    loaded = load_approach_endpoint_plan(
        path,
        expected_approach_node_id=BAY11_TURN_NODE_ID,
        expected_approach_node_xy=BAY11_TURN_XY,
    )
    assert loaded.approach_terminal_xy == pytest.approx(target.reference_xy)
    assert loaded.terminal_xy == pytest.approx(target.reference_xy)


def test_runner_derives_the_route_to_the_target_approach_node(runner):
    target = bay11_alignment_target(task_id=TASK)
    scenario = types.SimpleNamespace(start_node="w4")
    points = runner._approach_route_points(target, scenario)
    assert points is not None and len(points) >= 2
    assert points[0] == pytest.approx((-7.6, -7.6))
    assert points[-1] == pytest.approx(BAY11_TURN_XY)
    assert runner._approach_route_points(
        types.SimpleNamespace(bay_id="unknown", approach_node_id=None), scenario
    ) is None


def test_bay11_endpoint_is_derived_from_route_and_measured_staging_area():
    target = bay11_alignment_target(task_id=TASK)
    reference = resolve_approach_terminal_reference(target)
    route = _route("w4", BAY11_TURN_NODE_ID)

    plan = plan_approach_endpoint(
        task_id=TASK, target=target, route_points=route
    )
    assert plan.status == ApproachPlanStatus.SELECTED
    selected = plan.selected
    assert selected is not None
    assert selected.endpoint.source == "scene_approach_route_terminal"
    assert selected.metrics["endpoint_reachable"] is True
    assert selected.metrics["approach_distance_m"] <= 1.5
    assert selected.metrics["entry_required_steer_deg"] < 45.0
    # The node identity stays bay11_turn while the terminal area is staging.
    assert plan.terminal_reference.approach_node_id == BAY11_TURN_NODE_ID
    assert plan.terminal_reference.approach_node_xy == pytest.approx(BAY11_TURN_XY)
    assert plan.terminal_reference.terminal_xy == pytest.approx(target.reference_xy)
    assert math.hypot(
        selected.endpoint.x - BAY11_TURN_XY[0],
        selected.endpoint.y - BAY11_TURN_XY[1],
    ) > 1.5


def test_bay11_approach_hands_off_to_alignment_and_entry():
    target = bay11_alignment_target(task_id=TASK)
    reference = resolve_approach_terminal_reference(target)
    route = _route("w4", BAY11_TURN_NODE_ID)
    plan = plan_approach_endpoint(
        task_id=TASK, target=target, route_points=route
    )
    assert plan.selected is not None
    selected = plan.selected

    # Alignment can correct from the chosen pose to the measured staging pose.
    assert selected.alignment_status == "CORRECTIVE_PHASE"
    assert selected.metrics["entry_required_steer_deg"] < 45.0
    assert selected.metrics["entry_terminal_footprint_inside_bay"] is True

    from vln.carla.approach_feasibility import predict_alignment

    prediction = predict_alignment(
        selected.endpoint, target=target, terminal_reference=reference
    )
    assert prediction.ok
    assert prediction.predicted_pose == pytest.approx(
        (*target.reference_xy, target.reference_heading_rad)
    )
    assert abs(prediction.predicted_measurement.lateral_error_m) <= (
        target.tolerances.lateral_m
    )
    assert abs(prediction.predicted_measurement.heading_error_deg) <= (
        target.tolerances.heading_deg
    )

    terminal = plan_approach_terminal(
        route,
        approach_node_xy=reference.approach_node_xy,
        approach_node_id=reference.approach_node_id,
        target=runner_endpoint_target(selected, reference),
    )
    assert terminal.approach_area_distance_m <= 1.5
    assert terminal.approach_terminal_xy == pytest.approx(reference.terminal_xy)


def runner_endpoint_target(selected, reference):
    from vln.carla.approach_endpoint_execution import ApproachExecutionTarget

    return ApproachExecutionTarget(
        endpoint_id=selected.endpoint.endpoint_id,
        x=selected.endpoint.x,
        y=selected.endpoint.y,
        yaw_rad=selected.endpoint.yaw_rad,
        source="cap18-02-03-test",
        approach_node_id=reference.approach_node_id,
        approach_node_xy=reference.approach_node_xy,
        approach_terminal_xy=reference.terminal_xy,
    )


def test_unreachable_envelope_is_not_selected_and_route_family_is_reachable():
    target = bay11_alignment_target(task_id=TASK)
    reference = resolve_approach_terminal_reference(target)
    route = _route("w6", BAY11_TURN_NODE_ID)

    # Every envelope pose needs a lead-in behind the w6 route start; none may
    # be reported reachable, and no fixed endpoint is invented.
    plan = plan_approach_endpoint(
        task_id=TASK, target=target, route_points=route
    )
    assert plan.status == ApproachPlanStatus.NO_FEASIBLE_ENDPOINT
    assert plan.selected is None
    assert all(
        item.metrics.get("endpoint_reachable") is not True
        for item in plan.evaluations
    )

    sampled = generate_route_terminal_endpoints(
        target, route, terminal_reference=reference
    )
    assert sampled
    assert all(
        math.hypot(point.x - reference.terminal_point[0], point.y - reference.terminal_point[1])
        <= 1.5
        for point in sampled
    )


def test_bay03_endpoint_and_entry_steering_are_unchanged():
    target = bay03_alignment_target(task_id=TASK)
    route = _route("w6", target.approach_node_id)
    plan = plan_approach_endpoint(
        task_id=TASK, target=target, route_points=route
    )
    assert plan.status == ApproachPlanStatus.SELECTED
    assert plan.selected.endpoint.endpoint_id == "staging_s0.550_l+0.000"
    assert plan.selected.metrics["entry_required_steer_deg"] == pytest.approx(
        40.121
    )
    assert plan.selected.metrics["endpoint_reachable"] is True


def test_route_terminal_candidates_are_scene_derived():
    target = bay11_alignment_target(task_id=TASK)
    reference = resolve_approach_terminal_reference(target)
    w4_route = _route("w4", BAY11_TURN_NODE_ID)
    shifted_route = tuple((x - 0.2, y) for x, y in w4_route)
    base_points = generate_route_terminal_endpoints(
        target, w4_route, terminal_reference=reference
    )
    shifted_points = generate_route_terminal_endpoints(
        target, shifted_route, terminal_reference=reference
    )
    assert base_points and shifted_points
    assert {(round(p.x, 4), round(p.y, 4)) for p in base_points} != {
        (round(p.x, 4), round(p.y, 4)) for p in shifted_points
    }


# ---------------------------------------------------------------------------
# C. CAP-17 observation region fail-closed
# ---------------------------------------------------------------------------


def test_cap17_missing_region_is_an_evidence_gap_not_a_foreign_polygon(reobserve):
    assert reobserve._validate_occupancy_polygon(None, target_id="other") is None
    gap = reobserve._occupancy_region_gap(target_id="other")
    assert gap["gap_type"] == "target_occupancy_region_unavailable"
    assert gap["occupancy_status"] == "UNKNOWN"
    assert gap["clear_or_vacant"] is False


def test_cap17_invalid_region_is_refused(reobserve):
    with pytest.raises(ValueError):
        reobserve._validate_occupancy_polygon(
            ((0.0, 0.0), (1.0, 0.0)), target_id="other"
        )
    with pytest.raises(ValueError):
        reobserve._validate_occupancy_polygon(
            ((0.0, 0.0), (1.0, 1.0), (2.0, 2.0)), target_id="other"
        )


def test_cap17_config_without_region_disables_observation(reobserve, tmp_path):
    payload = json.loads(
        (REPO_ROOT / "configs/parking_targets/east11.json").read_text(
            encoding="utf-8"
        )
    )
    payload.pop("live_region_polygon")
    config_path = tmp_path / "no_region.json"
    config_path.write_text(json.dumps(payload), encoding="utf-8")

    reobserve._apply_config(config_path)
    assert reobserve.OCC_POLYGON is None
    gap = reobserve._occupancy_region_gap(target_id=reobserve.TARGET_BAY_ID)
    assert gap["target_id"] == "east11"
    assert "clear" in gap["reason"] or gap["clear_or_vacant"] is False


def test_cap17_east11_config_keeps_its_own_polygon(reobserve):
    reobserve._apply_config(REPO_ROOT / "configs/parking_targets/east11.json")
    assert reobserve.OCC_POLYGON is not None
    assert reobserve.OCC_POLYGON[0] == pytest.approx((-14.0, -37.0))
    text = REOBSERVE.read_text(encoding="utf-8")
    assert "_DEFAULT_OCC_POLYGON" not in text