"""CAP-13-02-03-02: production runner integration of the scene pipeline.

The live CARLA runner composes its graph through
``plan_scene_skill_graph`` and passes ``SceneGraphResult.context`` to the
SessionRuntime. These tests exercise the same production entry and the same
registry the runner uses; they never start CARLA or Agent-Kernel.
"""

from __future__ import annotations

import types
from pathlib import Path

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.parking_verdict import BAY03_POLYGON
from vln.skills.composer import (
    CompositionStatus,
    ParkingTaskSpec,
    SceneFacts,
    SkillComposer,
    TaskConstraints,
)
from vln.skills.contract import SkillMode
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.production_stages import (
    MeasuredTargetEvidence,
    attach_stage_executors,
    build_production_registry,
    plan_scene_skill_graph,
)
from vln.skills.validator import SkillGraphValidator

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNNER = REPO_ROOT / "scripts/cap130102_graph_parking.py"
TASK = ParkingTaskSpec(
    task_id="cap13-01-02",
    target_id="bay03",
    slot_node_id="park_slot",
)
CANONICAL_NODES = (
    "understand_task",
    "bind_target",
    "plan_approach",
    "execute_approach",
    "verify_target_occupancy",
    "align_vehicle",
    "verify_alignment",
    "enter_bay",
    "verify_entry",
    "refine_pose",
    "verify_final",
    "completion_gate",
    "reobserve_scene",
)


def _production_run():
    registry = build_production_registry()
    result = plan_scene_skill_graph(
        "cap12_w7_yaw90:w7",
        MeasuredTargetEvidence(
            target=bay03_alignment_target(task_id="cap13-01-02"),
            obstacle_count=1,
            occupancy_grid_available=False,
            source=(
                "vln.skills.production_stages.resolve_measured_alignment_target"
            ),
        ),
        None,
        registry,
        task=TASK,
        constraints=TaskConstraints(require_refinement=True),
        target_identity_verified=False,
        extra_facts={"carla_session": "SATISFIED"},
    )
    return registry, result


def test_production_runner_calls_plan_scene_skill_graph():
    text = RUNNER.read_text(encoding="utf-8")
    assert "plan_scene_skill_graph(" in text
    assert "MeasuredTargetEvidence(" in text
    assert "SceneFacts(" not in text
    assert "SkillComposer()" not in text
    assert '**scene_context_from_evidence["scene"]' in text
    assert "resolve_measured_alignment_target(" in text


def test_measured_target_becomes_inventory_and_graph():
    registry, result = _production_run()
    bundle = result.bundle
    composition = result.composition

    # Inventory derived from the production measured target, not hand-built.
    assert len(bundle.inventory.slots) == 1
    slot = bundle.slot
    assert slot is not None
    assert slot.slot_id == "bay03:park_slot"
    assert slot.geometry_status == "MEASURED_GEOMETRY"
    assert slot.entry_status == "ENTRY_PLAN_DERIVED"
    assert slot.alignment_target is bundle.inventory.slots[0].alignment_target
    assert len(slot.slot_polygon) == len(BAY03_POLYGON)
    assert bundle.evidence_source.startswith(
        "vln.skills.production_stages.resolve_measured_alignment_target"
    )
    assert bundle.inventory.detection["source"] == bundle.evidence_source

    # Deterministic production facts (no occupancy grid before CARLA).
    assert bundle.facts.occupancy_grid_available is False
    assert bundle.facts.geometry_complete is True
    assert bundle.facts.entry_direction_ambiguous is False
    assert bundle.facts.alignment_target_available is True
    assert bundle.facts.connector_required() is True
    assert composition.status == CompositionStatus.PENDING_EVIDENCE
    assert set(composition.evidence_gaps) == {
        "occupancy_grid_unavailable",
        "target_identity_unverified",
        "connector_required_unavailable",
    }

    # The canonical graph shape is preserved; the live endpoint planner is
    # selected when a live session capability is declared.
    assert tuple(composition.graph.node_ids) == CANONICAL_NODES
    assert (
        composition.selected_skills["plan_approach"]
        == "vln.approach.endpoint_plan"
    )
    assert "plan_connector" not in composition.selected_skills
    assert composition.graph.metadata["kernel_authorization_granted"] is False

    # Only the not-yet-attached motion executors are unavailable at this point.
    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
    ).validate(composition.graph)
    motion_nodes = {
        node.node_id
        for node in composition.graph.nodes
        if registry.get(node.skill_id).execution_mode == SkillMode.MOTION
    }
    assert motion_nodes == {
        "execute_approach",
        "align_vehicle",
        "enter_bay",
        "refine_pose",
    }
    errors = [issue for issue in validation.issues if issue.severity == "error"]
    assert errors
    assert all(
        issue.code == "SKILL_UNAVAILABLE" and issue.node_id in motion_nodes
        for issue in errors
    )


def test_derived_context_is_passed_to_the_session_runtime():
    _registry, result = _production_run()
    scene_context = result.context["scene"]
    assert scene_context["target_inventory"] is result.bundle.inventory
    assert scene_context["selected_target"] is result.bundle.slot
    assert scene_context["approach_scene"] is None
    assert scene_context["bay_geometry"] is None
    assert scene_context["search_inputs"] is None

    # The runner merges the live scenario after the derived entries; both are
    # visible to the stage executors.
    scenario = types.SimpleNamespace(scenario_id="cap12_w7_yaw90")
    merged = {**scene_context, "scenario": scenario}
    assert merged["scenario"] is scenario
    assert merged["selected_target"] is result.bundle.slot


def test_connector_required_without_capability_is_never_ready():
    registry = build_production_registry()
    composition = SkillComposer().compose(
        _request(
            SceneFacts(
                scene_id="connector-unavailable",
                obstacle_count=1,
                occupancy_grid_available=False,
                facts={"carla_session": "SATISFIED"},
            )
        ),
        registry,
    )
    assert composition.status != CompositionStatus.READY
    assert composition.status == CompositionStatus.PENDING_EVIDENCE
    assert "connector_required_unavailable" in composition.evidence_gaps
    assert "plan_connector" not in composition.selected_skills
    node_ids = {node.node_id for node in composition.graph.nodes}
    assert "plan_connector" not in node_ids


def test_three_scene_shapes_produce_distinct_graphs():
    registry = _default_registry()
    direct = SkillComposer().compose(
        _request(SceneFacts(scene_id="direct", aisle_width_m=6.0)), registry
    )
    connector = SkillComposer().compose(
        _request(
            SceneFacts(
                scene_id="connector",
                obstacle_count=2,
                unknown_cell_count=3,
                direct_entry_approach=False,
            )
        ),
        registry,
    )
    insufficient = SkillComposer().compose(
        _request(
            SceneFacts(
                scene_id="insufficient",
                geometry_complete=False,
                entry_direction_ambiguous=True,
            )
        ),
        registry,
    )

    assert direct.status == CompositionStatus.READY
    assert connector.status == CompositionStatus.READY
    assert insufficient.status == CompositionStatus.PENDING_EVIDENCE

    assert "plan_connector" not in direct.selected_skills
    assert connector.selected_skills["plan_connector"] == "vln.connector.topology"
    assert "reobserve_scene" in insufficient.selected_skills

    fingerprints = {
        direct.graph.structure_fingerprint(),
        connector.graph.structure_fingerprint(),
        insufficient.graph.structure_fingerprint(),
    }
    assert len(fingerprints) == 3


def test_after_stage_executors_validate_the_same_graph():
    """Mirror the runner: attach Kernel delegates, then validate the graph."""

    registry, result = _production_run()
    link = KernelSessionLink(
        object(), session_id="cap13-02-03-02-test", context_revision=0
    )
    executors = {}
    for node in result.composition.graph.nodes:
        contract = registry.get(node.skill_id)
        if contract.execution_mode == SkillMode.MOTION:
            executors[node.skill_id] = KernelMotionDelegate(
                link,
                lambda inputs: {"outcome": "OK"},
                stage_name=node.skill_id,
            )
        else:
            executors[node.skill_id] = lambda inputs: {"outcome": "OK"}
    attached = attach_stage_executors(registry, executors)
    assert set(executors) <= set(attached)

    validation = SkillGraphValidator(
        registry,
        context_types=result.composition.context_types,
        facts=result.composition.facts,
    ).validate(result.composition.graph)
    assert validation.ok is True
    assert validation.execution_ready is True
    assert validation.errors == ()
    assert result.composition.graph.metadata["kernel_authorization_granted"] is False


def test_motion_nodes_stay_kernel_delegated_without_authorization():
    registry, result = _production_run()
    composition = result.composition
    for node in composition.graph.nodes:
        contract = registry.get(node.skill_id)
        if contract.execution_mode != SkillMode.MOTION:
            continue
        assert contract.kernel_capability == "parking.move"
        assert contract.implementation is None
        assert contract.status == "unavailable"  # until a live delegate attaches
    assert composition.graph.metadata["kernel_authorization_granted"] is False


def _default_registry():
    from vln.skills.builtin import build_default_registry

    return build_default_registry()


def _request(scene: SceneFacts):
    from vln.skills.composer import CompositionRequest, VehicleSnapshot

    return CompositionRequest(task=TASK, scene=scene, vehicle=VehicleSnapshot())