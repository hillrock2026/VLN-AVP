"""CAP-13-02-03-03-02-02-03-02: dynamic occupancy driven replanning.

Offline only: no CARLA process, no Actor spawn and no vehicle motion. The tests
use the production occupancy grid, the production Approach/Entry planners, and
the real canonical graph from the last passing run. They prove that a runtime
``free/unknown -> OCCUPIED`` cell becomes a world-space obstacle point, that
the point changes the production Entry/Alignment candidate plan, that a
blocking change leaves no safe candidate, and that a completed Approach motion
is inherited rather than replayed.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import plan_approach_endpoint
from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.north_w6_connector_search import (
    CellGrid,
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.target_region_capture import build_target_region_spec
from vln.skills.contract import FailureState, SkillMode
from vln.skills.graph import SkillGraph
from vln.skills.graph_update import TargetIdentity, UpdateSignature, update_graph_state
from vln.skills.live_observation import (
    DECISION_REPLAN,
    decision_blocks_execution,
)
from vln.skills.production_stages import build_production_registry
from vln.skills.session_runtime import (
    GraphRunState,
    GraphSessionStatus,
    NodeExecution,
    NodeState,
)
from vln.skills.validator import NodeReadiness, ValidationResult

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNNER = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"
GEOMETRY_PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
CANONICAL_GRAPH = (
    REPO_ROOT
    / "docs/evidence/cap-13-01-02/carla/run-04/graph/graph.json"
)
TASK = "cap13-02-dynamic"

#: The stopped post-Approach pose of the canonical W7 run.
EGO_POSE = (-4.0, -17.147, -1.552398)
#: The audited 01A candidate; the dynamic cells cover its traffic-cone outline.
SAFE_CENTER = (-9.0, -19.4)
#: A position on the shared Entry sweep; every staging candidate is lost.
BLOCKING_CENTER = (-6.5, -19.3)


def _load_runner_module():
    fake = types.ModuleType("carla")
    for name in ("Location", "Rotation", "Transform", "VehicleControl"):
        setattr(
            fake,
            name,
            type(name, (), {"__init__": lambda self, *a, **k: None}),
        )
    original = sys.modules.get("carla")
    sys.modules["carla"] = fake
    try:
        spec = importlib.util.spec_from_file_location(
            "cap130102_graph_parking_dynamic", RUNNER
        )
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
    return _load_runner_module()


def _target():
    return bay03_alignment_target(task_id=TASK)


def _template():
    return build_target_region_spec(
        BAY03_POLYGON,
        scene_id=TASK,
        ground_top_m=0.0,
        body_bottom_m=0.1,
        body_top_m=1.6,
        footprint=PARKING_FOOTPRINT,
    ).grid_template()


def _grid(marks=(), template=None):
    template = template or _template()
    statuses = [STATUS_CLEAR] * len(template.statuses)
    for x, y, status in marks:
        ix = int(round((x - template.origin_x) / template.step_m))
        iy = int(round((y - template.origin_y) / template.step_m))
        if 0 <= ix < template.nx and 0 <= iy < template.ny:
            statuses[iy * template.nx + ix] = status
    return CellGrid(
        template.origin_x,
        template.origin_y,
        template.step_m,
        template.nx,
        template.ny,
        tuple(statuses),
    )


def _obstacle_marks(center, offsets):
    return [
        (center[0] + dx, center[1] + dy, STATUS_KNOWN)
        for dx in offsets
        for dy in offsets
    ]


def _static_points():
    payload = json.loads(GEOMETRY_PROBE.read_text(encoding="utf-8"))
    return tuple((float(p[0]), float(p[1])) for p in payload["obstacle_points"])


def _dynamic(runner, center=SAFE_CENTER, offsets=(-0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6)):
    return runner._dynamic_obstacles_from_grids(
        baseline_grid=_grid(),
        runtime_grid=_grid(_obstacle_marks(center, offsets)),
        ego_pose=EGO_POSE,
        checkpoint_id="after_approach",
        capture_run_id="rt-after-approach",
        capture_frame=123,
    )


# ----------------------------------------------------------------------
# Occupancy -> world-space obstacle evidence
# ----------------------------------------------------------------------


def test_new_occupied_cell_becomes_a_world_obstacle(runner):
    evidence = runner._dynamic_obstacles_from_grids(
        baseline_grid=_grid(),
        runtime_grid=_grid([(-9.0, -19.4, STATUS_KNOWN)]),
        ego_pose=EGO_POSE,
        checkpoint_id="after_approach",
    )
    assert evidence["status"] == "DERIVED"
    assert evidence["new_occupied_cells"] == 1
    assert evidence["point_count"] == 4
    assert evidence["points"]
    assert evidence["checkpoint_id"] == "after_approach"
    assert evidence["baseline_grid_digest"] != evidence["runtime_grid_digest"]


def test_unknown_is_never_turned_into_free_or_an_obstacle(runner):
    evidence = runner._dynamic_obstacles_from_grids(
        baseline_grid=_grid(),
        runtime_grid=_grid([(-9.0, -19.4, STATUS_UNKNOWN)]),
        ego_pose=EGO_POSE,
        checkpoint_id="after_approach",
    )
    assert evidence["status"] == "NO_NEW_OCCUPIED_CELLS"
    assert evidence["points"] == []
    assert evidence["quality"]["runtime_unknown_cells"] == 1


def test_old_free_evidence_does_not_remove_a_known_obstacle(runner):
    baseline = _grid([(-9.0, -19.4, STATUS_KNOWN)])
    runtime = _grid()
    evidence = runner._dynamic_obstacles_from_grids(
        baseline_grid=baseline,
        runtime_grid=runtime,
        ego_pose=EGO_POSE,
        checkpoint_id="after_approach",
    )
    assert evidence["status"] == "NO_NEW_OCCUPIED_CELLS"
    assert evidence["points"] == []
    assert evidence["new_occupied_cells"] == 0


def test_ego_own_staged_cells_are_excluded(runner):
    evidence = runner._dynamic_obstacles_from_grids(
        baseline_grid=_grid(),
        runtime_grid=_grid([(-4.0, -19.0, STATUS_KNOWN)]),
        ego_pose=EGO_POSE,
        checkpoint_id="after_approach",
    )
    assert evidence["new_occupied_cells"] == 1
    assert evidence["excluded_ego_cells"] == 1
    assert evidence["status"] == "NO_NEW_OCCUPIED_CELLS"
    assert evidence["points"] == []


def test_grid_geometry_mismatch_fails_closed(runner):
    template = _template()
    shifted = CellGrid(
        template.origin_x + 0.2,
        template.origin_y,
        template.step_m,
        template.nx,
        template.ny,
        template.statuses,
    )
    evidence = runner._dynamic_obstacles_from_grids(
        baseline_grid=_grid(),
        runtime_grid=shifted,
        ego_pose=EGO_POSE,
        checkpoint_id="after_approach",
    )
    assert evidence["status"] == "GRID_GEOMETRY_MISMATCH"
    assert evidence["points"] == []


def test_dynamic_point_cap_fails_closed(runner, monkeypatch):
    monkeypatch.setattr(runner, "_DYNAMIC_OBSTACLE_POINT_CAP", 10)
    evidence = runner._dynamic_obstacles_from_grids(
        baseline_grid=_grid(),
        runtime_grid=_grid(_obstacle_marks(SAFE_CENTER, (-0.4, 0.0, 0.4))),
        ego_pose=EGO_POSE,
        checkpoint_id="after_approach",
    )
    assert evidence["status"] == "DYNAMIC_OBSTACLE_POINT_OVERFLOW"
    assert evidence["points"] == []


# ----------------------------------------------------------------------
# The dynamic points reach the production candidate planners
# ----------------------------------------------------------------------


def test_dynamic_points_change_the_unexecuted_entry_candidate(runner):
    evidence = _dynamic(runner)
    dynamic = tuple(tuple(point) for point in evidence["points"])
    static = _static_points()
    _, baseline = build_bay03_entry_route(
        task_id=TASK, actual_pose=EGO_POSE, obstacle_points=static
    )
    _, with_dynamic = build_bay03_entry_route(
        task_id=TASK, actual_pose=EGO_POSE, obstacle_points=static + dynamic
    )
    assert baseline["ok"] and with_dynamic["ok"]
    assert with_dynamic["min_obstacle_clearance_m"] < (
        baseline["min_obstacle_clearance_m"]
    )
    assert with_dynamic["min_obstacle_clearance_m"] >= 0.20

    plan = plan_approach_endpoint(
        task_id=TASK,
        target=replace(_target(), obstacle_points=static + dynamic),
        max_alignment_rounds=4,
    )
    feasible = [item.endpoint.endpoint_id for item in plan.evaluations if item.ok]
    assert plan.status == "selected"
    assert len(feasible) >= 1, "a safe follow-up candidate must remain"


def test_blocking_dynamic_obstacle_leaves_no_safe_candidate(runner):
    evidence = _dynamic(
        runner, center=BLOCKING_CENTER, offsets=(-0.4, -0.2, 0.0, 0.2, 0.4)
    )
    dynamic = tuple(tuple(point) for point in evidence["points"])
    static = _static_points()
    _, audit = build_bay03_entry_route(
        task_id=TASK, actual_pose=EGO_POSE, obstacle_points=static + dynamic
    )
    assert not audit["ok"]
    plan = plan_approach_endpoint(
        task_id=TASK,
        target=replace(_target(), obstacle_points=static + dynamic),
        max_alignment_rounds=4,
    )
    assert plan.status != "selected"
    assert not [item for item in plan.evaluations if item.ok]


def test_dynamic_points_accumulate_across_replans(runner):
    first = _dynamic(runner, center=SAFE_CENTER)
    second = runner._dynamic_obstacles_from_grids(
        baseline_grid=_grid(),
        runtime_grid=_grid(_obstacle_marks((-8.0, -20.0), (-0.2, 0.0, 0.2))),
        ego_pose=EGO_POSE,
        checkpoint_id="after_approach_r2",
    )
    merged = runner._accumulate_dynamic_evidence(first, second)
    first_points = {tuple(point) for point in first["points"]}
    second_points = {tuple(point) for point in second["points"]}
    merged_points = {tuple(point) for point in merged["points"]}
    assert first_points | second_points == merged_points
    assert merged["point_count"] == len(merged_points)
    assert merged["accumulated_from_checkpoint"] == "after_approach"


def test_merged_probe_carries_static_plus_dynamic_points(runner):
    evidence = _dynamic(runner)
    static_payload = json.loads(GEOMETRY_PROBE.read_text(encoding="utf-8"))
    merged = runner._merged_geometry_probe_payload(
        static_payload, evidence["points"], evidence
    )
    static = _static_points()
    assert len(merged["obstacle_points"]) == len(static) + len(evidence["points"])
    assert merged["dynamic_obstacles"]["status"] == "DERIVED"
    assert (
        merged["dynamic_obstacles"]["runtime_grid_digest"]
        == evidence["runtime_grid_digest"]
    )
    # The static evidence payload itself is not mutated.
    assert len(static_payload["obstacle_points"]) == len(static)


def test_alignment_and_entry_consumers_use_the_merged_probe():
    text = RUNNER.read_text(encoding="utf-8")
    assert "def _runtime_geometry_probe_path()" in text
    assert "geometry_probe=_runtime_geometry_probe_path()" in text
    assert '"--geometry-probe", _runtime_geometry_probe_path()' in text
    assert "Path(_runtime_geometry_probe_path())" in text


# ----------------------------------------------------------------------
# Canonical Graph Update: only the unexecuted part is reset
# ----------------------------------------------------------------------


def _canonical_update(occupancy_only=True):
    graph = SkillGraph.from_dict(
        json.loads(CANONICAL_GRAPH.read_text(encoding="utf-8"))
    )
    registry = build_production_registry()
    validation = ValidationResult(
        graph_id=graph.graph_id,
        ok=True,
        execution_ready=True,
        issues=(),
        node_statuses={
            node.node_id: NodeReadiness.READY for node in graph.nodes
        },
        checks={},
        context_types_checked=False,
    )
    completed = {
        "understand_task",
        "bind_target",
        "plan_approach",
        "execute_approach",
    }
    nodes = {}
    for node in graph.nodes:
        contract = registry.get(node.skill_id)
        if node.node_id in completed:
            record = NodeExecution(
                node_id=node.node_id,
                skill_id=node.skill_id,
                execution_mode=contract.execution_mode,
                state=NodeState.COMPLETED,
                outcome=FailureState.OK,
                attempts=1,
                kernel=(
                    {"status": "completed", "request_id": f"req-{node.node_id}"}
                    if contract.execution_mode == SkillMode.MOTION
                    else None
                ),
                output_summary={
                    port.name: "ok" for port in contract.output_schema
                },
                artifact_refs=("artifact.json",),
                started_at="2026-11-19T00:00:00+00:00",
                finished_at="2026-11-19T00:01:00+00:00",
            )
        else:
            record = NodeExecution(
                node_id=node.node_id,
                skill_id=node.skill_id,
                execution_mode=contract.execution_mode,
                state=NodeState.PENDING,
            )
        nodes[node.node_id] = record
    state = GraphRunState(
        graph_id=graph.graph_id,
        graph_revision=graph.fingerprint(),
        session_id="session",
        context_revision=1,
        status=GraphSessionStatus.BLOCKED,
        task_outcome=None,
        parking_completed=False,
        nodes=nodes,
    )

    def signature(occupancy, identity=("bay03", "park_slot")):
        return UpdateSignature(
            identity=TargetIdentity(*identity),
            geometry_digest="geometry",
            occupancy_digest=occupancy,
            task_digest="task",
            connector_required=False,
            target_occupancy="CLEAR",
        )

    result = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=signature("occ-1"),
        new_signature=(
            signature("occ-2")
            if occupancy_only
            else signature("occ-2", identity=("bay11", "bay11_slot"))
        ),
        registry=registry,
    )
    assert result.accepted
    return {item.node_id: item for item in result.decisions}, result.carried_state


def test_completed_approach_is_inherited_on_occupancy_change():
    decisions, carried = _canonical_update(occupancy_only=True)
    assert decisions["execute_approach"].action == "INHERIT"
    assert decisions["plan_approach"].action == "INHERIT"
    for pending in ("verify_target_occupancy", "align_vehicle", "enter_bay"):
        assert decisions[pending].action == "RESET"
    # The completed motion keeps its Kernel evidence; the reset motion nodes
    # carry no authorization and must pass the existing delegate again.
    assert carried.node("execute_approach").kernel["status"] == "completed"
    for motion in ("align_vehicle", "enter_bay"):
        assert carried.node(motion).state == NodeState.PENDING
        assert carried.node(motion).kernel is None


def test_completed_approach_still_resets_on_identity_change():
    decisions, _carried = _canonical_update(occupancy_only=False)
    assert decisions["execute_approach"].action == "RESET"
    assert "scene_changed:identity" in decisions["execute_approach"].reasons


def test_reset_motion_nodes_keep_the_kernel_authorization_contract():
    registry = build_production_registry()
    for skill_id in ("vln.motion.alignment", "vln.motion.entry"):
        contract = registry.get(skill_id)
        assert contract.execution_mode == SkillMode.MOTION
        assert contract.kernel_capability == "parking.move"


# ----------------------------------------------------------------------
# Evidence and advisory/enforce semantics
# ----------------------------------------------------------------------


def test_updater_refuses_non_derived_dynamic_evidence():
    text = RUNNER.read_text(encoding="utf-8")
    start = text.index("def _graph_updater(")
    updater = text[
        start : text.index("runner = GraphSessionRunner(", start)
    ]
    assert 'dynamic.get("status") != "DERIVED"' in updater
    assert "dynamic_occupancy_evidence_missing" in updater
    assert "GraphUpdateApplication(" in updater
    assert 'session_context["dynamic_obstacles"] = {' in updater
    assert '"applied": True' in updater


def test_advisory_records_but_enforce_is_the_only_replanning_policy():
    assert decision_blocks_execution("advisory", DECISION_REPLAN) is False
    assert decision_blocks_execution("enforce", DECISION_REPLAN) is True
    text = RUNNER.read_text(encoding="utf-8")
    verify = text[
        text.index("def verify_target(inputs):") : text.index("def align_vehicle(inputs):")
    ]
    # The evidence is derived outside the blocked branch (advisory records it),
    # while the graph update request exists only in the blocked branch.
    assert verify.index('run["dynamic_obstacles"] = dynamic_obstacles') < (
        verify.index("if blocked:")
    )
    assert verify.index('update_request["dynamic_obstacles"]') > (
        verify.index("if blocked:")
    )