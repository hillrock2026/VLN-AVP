"""Focused tests for CAP-13-02-03-01 scene-to-skill-graph integration.

The pipeline is exercised end to end offline: measured scene evidence ->
derived target inventory -> composer graph -> validator. No CARLA, model or
Kernel call is involved, and no motion authorization is produced.
"""

from __future__ import annotations

import math
import types
from pathlib import Path

from vln.carla.connector_topology_planning import (
    TOPOLOGY_DIRECT_ANALYTIC,
    TopologyConfig,
)
from vln.carla.north_strip_w6_reassessment import Boundary, W6Inputs
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    SearchInputs,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.target_entry_geometry import BOUNDARY_PAINTED
from vln.carla.target_slot_geometry import NORTH_STRIP_CANDIDATE
from vln.parking.alignment import AlignmentTolerances
from vln.skills.builtin import build_default_registry, skill_connector_topology
from vln.skills.composer import (
    CompositionStatus,
    ParkingTaskSpec,
    SkillComposer,
)
from vln.skills.contract import FailureState, SkillMode
from vln.skills.scene_pipeline import (
    SceneEvidence,
    compose_scene_graph,
    derive_scene_target_bundle,
    plan_scene_skill_graph,
    scene_evidence_from_slot_candidate,
)
from vln.carla.scene_target_geometry import (
    SLOT_ENTRY_DERIVED,
    SLOT_OCCUPANCY_CLEAR,
    SceneBoundary,
)
from vln.skills.validator import SkillGraphValidator

_ORIGIN = (-40.0, -40.0)
_STEP = 0.2
_TASK = ParkingTaskSpec(
    task_id="cap13-02-03-01",
    target_id="slot_d1__d2",
    slot_node_id="slot_d1__d2_slot",
)


def _cell(x: float, y: float) -> tuple[int, int]:
    return (
        int(round((x - _ORIGIN[0]) / _STEP)),
        int(round((y - _ORIGIN[1]) / _STEP)),
    )


def _band(x0: float, x1: float, y0: float, y1: float) -> list[tuple[int, int]]:
    return [
        _cell(x0 + i * _STEP, y0 + j * _STEP)
        for i in range(int(round((x1 - x0) / _STEP)) + 1)
        for j in range(int(round((y1 - y0) / _STEP)) + 1)
    ]


def _inputs(*, unknown_cells=(), start=(-8.75, 5.0, -90.0)):
    nx = ny = 400
    statuses = [STATUS_CLEAR] * (nx * ny)
    for ix, iy in _band(-12.0, 0.0, -16.6, -16.0):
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
        envelope=types.SimpleNamespace(
            min_x=-30.0, max_x=30.0, min_y=-30.0, max_y=30.0
        ),
        target_center_xy=(-8.75, -12.75),
        target_heading_rad=math.radians(-90.0),
        edge_y_m=-25.0,
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary(
            "west", "TEST", (-35.0, -35.0), (-35.0, 30.0), 0.2, True
        ),
        south_line=Boundary("south", "TEST", (-35.0, -35.0), (30.0, -35.0), 0.0, False),
        east_visual_boundary=Boundary(
            "east", "TEST", (30.0, -30.0), (30.0, 30.0), 0.0, False
        ),
        wheel_stop_polygon=(
            (-35.0, -35.0),
            (-35.0, -34.8),
            (-34.8, -34.8),
            (-34.8, -35.0),
        ),
        footprint=Footprint(half_length=2.503, half_width=0.94, front_margin=0.3),
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="synthetic scene pipeline scene",
    )
    return SearchInputs(w6=w6, cells=grid, corridor_geometry={}, source_hashes={})


def _row_evidence() -> SceneEvidence:
    return SceneEvidence(
        boundaries=(
            SceneBoundary("aisle", (-12.0, -10.0), (0.0, -10.0), BOUNDARY_PAINTED, "test"),
            SceneBoundary("back", (-12.0, -15.5), (0.0, -15.5), BOUNDARY_PAINTED, "test"),
            SceneBoundary("d1", (-10.0, -15.5), (-10.0, -10.0), BOUNDARY_PAINTED, "test"),
            SceneBoundary("d2", (-7.5, -15.5), (-7.5, -10.0), BOUNDARY_PAINTED, "test"),
            SceneBoundary("d3", (-5.0, -15.5), (-5.0, -10.0), BOUNDARY_PAINTED, "test"),
        ),
        source="synthetic_measured_row",
    )


def _ambiguous_evidence() -> SceneEvidence:
    return SceneEvidence(
        boundaries=tuple(
            item for item in _row_evidence().boundaries if item.edge_id.startswith("d")
        ),
        source="synthetic_dividers_only",
    )


def _validate(registry, bundle, composition):
    return SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
    ).validate(composition.graph)


def test_scene_evidence_to_skill_graph_end_to_end():
    registry = build_default_registry()
    unknown_cells = _band(8.0, 14.0, -6.0, -4.0)  # in-scene evidence gap
    result = plan_scene_skill_graph(
        "cap13-scene",
        _row_evidence(),
        _inputs(unknown_cells=unknown_cells),
        registry,
        task=_TASK,
        target_identity_verified=True,
    )
    bundle = result.bundle
    composition = result.composition

    # 1. The inventory is derived automatically from measured evidence.
    assert len(bundle.inventory.slots) == 2
    assert bundle.slot is not None
    assert bundle.slot.slot_id == "slot_d1__d2"
    assert bundle.slot.entry_status == SLOT_ENTRY_DERIVED
    assert bundle.slot.occupancy_status == SLOT_OCCUPANCY_CLEAR
    assert bundle.approach_scene is not None
    assert bundle.approach_scene.mode == "staging_entry"

    # 2. The derived facts drive the composer.
    assert bundle.facts.geometry_complete is True
    assert bundle.facts.geometry_production_ready is True
    assert bundle.facts.alignment_target_available is True
    assert bundle.facts.unknown_cell_count > 0
    assert bundle.facts.direct_entry_approach is False
    assert bundle.facts.connector_required() is True
    assert composition.status == CompositionStatus.READY

    # 3. The connector is present because the scene needs it, and the
    #    obstacle-aware topology planner is the selected variant.
    assert composition.selected_skills["plan_connector"] == "vln.connector.topology"
    assert (
        composition.selected_skills["alternative_connector"]
        == "vln.connector.analytic"
    )
    assert [
        contract.skill_id
        for contract in registry.discover_for_output("connector_topology_plan")
    ] == ["vln.connector.topology"]
    assert {
        "vln.connector.analytic",
        "vln.connector.kinodynamic",
        "vln.connector.topology",
    } <= set(composition.capability_discovery["connector_topology_plan"])

    # 4. Typed inputs, outputs and dependencies are preserved.
    connector = composition.graph.node("plan_connector")
    assert connector.depends_on == ("plan_approach",)
    scene_binding = connector.binding("scene")
    assert scene_binding is not None
    assert scene_binding.kind == "context"
    assert scene_binding.ref == "scene.approach_scene"
    assert composition.context_types["scene.approach_scene"] == "approach_scene"
    # The derived inventory, geometry, occupancy inputs and staging poses are
    # the runtime context the graph binds against.
    context = result.context
    assert context["scene"]["approach_scene"] is bundle.approach_scene
    assert context["scene"]["target_inventory"] is bundle.inventory
    assert context["scene"]["selected_target"] is bundle.slot
    assert context["scene"]["bay_geometry"] is bundle.slot.bay
    assert context["scene"]["search_inputs"] is bundle.inventory.inputs
    assert bundle.slot.approach_endpoints
    contract = registry.get("vln.connector.topology")
    assert contract.output_port("connector_topology_plan") is not None
    assert (
        "plan_connector"
        in composition.graph.node("verify_target_occupancy").depends_on
    )
    assert "plan_connector" in composition.graph.node("align_vehicle").depends_on

    # 5. Failure paths: UNKNOWN re-observes, no path alternates, search limit
    #    retries, and infeasibility stops the plan.
    branches = {
        (branch.on_failure, branch.action, branch.target_node_id)
        for branch in connector.branches
    }
    assert (
        FailureState.UNKNOWN,
        "reobserve",
        "reobserve_scene",
    ) in branches
    assert (
        FailureState.NO_PATH,
        "alt_plan",
        "alternative_connector",
    ) in branches
    assert (
        FailureState.SEARCH_LIMIT_REACHED,
        "retry",
        "plan_connector",
    ) in branches
    assert (FailureState.INFEASIBLE, "safe_stop", None) in branches
    assert "reobserve_scene" in composition.selected_skills

    # 6. Structural validation passes for the connector node, and a passing
    #    graph still grants no motion authorization.
    validation = _validate(registry, bundle, composition)
    connector_issues = [
        issue for issue in validation.issues if issue.node_id == "plan_connector"
    ]
    assert connector_issues == []
    assert composition.graph.metadata["kernel_authorization_granted"] is False

    # 7. The composed node's real adapter executes on the derived scene.
    executed = skill_connector_topology(
        {
            "scene": bundle.approach_scene,
            "config": TopologyConfig(
                max_candidates=6,
                max_candidates_per_endpoint=6,
                max_endpoints=1,
                topologies=(TOPOLOGY_DIRECT_ANALYTIC,),
            ),
        }
    )
    assert executed["outcome"] == FailureState.OK
    assert executed["connector_topology_plan"].executable_candidate_ids


def test_clear_scene_omits_the_connector_stage():
    registry = build_default_registry()
    bundle = derive_scene_target_bundle(
        "clear-scene",
        _row_evidence(),
        _inputs(),
        target_identity_verified=True,
    )
    assert bundle.facts.direct_entry_approach is True
    assert bundle.facts.connector_required() is False
    result = compose_scene_graph(bundle, registry, task=_TASK)
    composition = result.composition
    assert composition.status == CompositionStatus.READY
    assert "plan_connector" not in composition.selected_skills
    assert "alternative_connector" not in composition.selected_skills
    node_ids = {node.node_id for node in composition.graph.nodes}
    assert "plan_connector" not in node_ids
    assert "plan_approach" in node_ids

    with_gap = plan_scene_skill_graph(
        "connector-scene",
        _row_evidence(),
        _inputs(unknown_cells=_band(8.0, 14.0, -6.0, -4.0)),
        registry,
        task=_TASK,
        target_identity_verified=True,
    )
    assert "plan_connector" in {
        node.node_id for node in with_gap.composition.graph.nodes
    }
    assert (
        composition.graph.structure_fingerprint()
        != with_gap.composition.graph.structure_fingerprint()
    )


def test_no_derivable_slot_holds_the_graph_pending_evidence():
    registry = build_default_registry()
    result = plan_scene_skill_graph(
        "ambiguous-scene",
        _ambiguous_evidence(),
        _inputs(),
        registry,
        task=_TASK,
        target_identity_verified=True,
    )
    bundle = result.bundle
    assert bundle.slot is None
    assert bundle.approach_scene is None
    assert bundle.facts.geometry_complete is False
    assert bundle.facts.entry_direction_ambiguous is True
    assert bundle.facts.alignment_target_available is False
    assert bundle.facts.measured_bay_geometry_available is False
    assert bundle.facts.connector_required() is True

    composition = result.composition
    assert composition.status == CompositionStatus.PENDING_EVIDENCE
    assert "entry_direction_ambiguous" in composition.evidence_gaps
    assert bundle.facts.measured_bay_geometry_available is False
    assert "reobserve_scene" in composition.selected_skills
    assert composition.unmet_preconditions

    validation = _validate(registry, bundle, composition)
    assert not validation.ok
    assert not validation.execution_ready
    assert validation.node_statuses["plan_approach"] != "READY"


def test_production_evidence_adapter_refuses_to_invent_a_slot():
    evidence = scene_evidence_from_slot_candidate(NORTH_STRIP_CANDIDATE)
    assert evidence.source.startswith("vln.carla.target_slot_geometry:")
    bundle = derive_scene_target_bundle(
        "north-strip", evidence, _inputs(), target_identity_verified=True
    )
    assert bundle.inventory.slots == ()
    assert bundle.slot is None
    assert bundle.facts.measured_bay_geometry_available is False
    assert bundle.facts.entry_direction_ambiguous is True
    rejections = bundle.inventory.detection["rejected_pairs"]
    assert rejections
    assert {item["reason"] for item in rejections} >= {"width_out_of_bounds"}


def test_unverified_identity_is_composed_but_held_pending_evidence():
    registry = build_default_registry()
    bundle = derive_scene_target_bundle(
        "unbound-scene",
        _row_evidence(),
        _inputs(),
        target_identity_verified=False,
    )
    result = compose_scene_graph(bundle, registry, task=_TASK)
    composition = result.composition
    assert composition.status == CompositionStatus.PENDING_EVIDENCE
    assert "target_identity_unverified" in composition.evidence_gaps
    assert composition.selected_skills["bind_target"] == "vln.binding.target"
    assert "bind_target" in {node.node_id for node in composition.graph.nodes}
    # The geometry/approach planning nodes are composed behind the binding.
    assert "plan_approach" in {node.node_id for node in composition.graph.nodes}


def test_motion_nodes_stay_kernel_delegated_and_unauthorized():
    registry = build_default_registry()
    bundle = derive_scene_target_bundle(
        "delegation-scene",
        _row_evidence(),
        _inputs(unknown_cells=_band(8.0, 14.0, -6.0, -4.0)),
        target_identity_verified=True,
    )
    result = compose_scene_graph(bundle, registry, task=_TASK)
    composition = result.composition
    node_ids = {node.node_id for node in composition.graph.nodes}
    motion_nodes = [
        node_id
        for node_id in ("align_vehicle", "enter_bay", "refine_pose", "execute_approach")
        if node_id in node_ids
    ]
    assert motion_nodes
    for node_id in motion_nodes:
        contract = registry.get(composition.graph.node(node_id).skill_id)
        assert contract.execution_mode == SkillMode.MOTION
        assert contract.implementation is None
    # The approach motion contract exists only in the live-session registry.
    assert "execute_approach" not in node_ids
    from vln.skills.production_stages import build_production_registry

    live = build_production_registry()
    assert (
        live.get("vln.motion.approach").execution_mode == SkillMode.MOTION
    )
    assert composition.graph.metadata["kernel_authorization_granted"] is False


def test_pipeline_is_deterministic():
    registry = build_default_registry()
    first = plan_scene_skill_graph(
        "same",
        _row_evidence(),
        _inputs(unknown_cells=_band(8.0, 14.0, -6.0, -4.0)),
        registry,
        task=_TASK,
        target_identity_verified=True,
    )
    second = plan_scene_skill_graph(
        "same",
        _row_evidence(),
        _inputs(unknown_cells=_band(8.0, 14.0, -6.0, -4.0)),
        registry,
        task=_TASK,
        target_identity_verified=True,
    )
    assert first.bundle.to_metadata() == second.bundle.to_metadata()
    assert (
        first.composition.graph.fingerprint()
        == second.composition.graph.fingerprint()
    )


def test_composer_still_works_without_the_pipeline():
    """The new entry is additive; the composer contract is unchanged."""

    registry = build_default_registry()
    from vln.skills.composer import CompositionRequest, SceneFacts

    composition = SkillComposer().compose(
        CompositionRequest(task=_TASK, scene=SceneFacts(scene_id="direct")),
        registry,
    )
    assert composition.status == CompositionStatus.READY
    assert "plan_connector" not in composition.selected_skills