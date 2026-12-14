"""CAP-13-02-03-03-02-02-01: graph update and progress inheritance.

Every check is offline: graphs are composed/validated with the production
registry, run states are synthesized execution records, and no Kernel session
or vehicle motion is created.
"""

from __future__ import annotations

import math
import types
from pathlib import Path

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.north_w6_connector_search import STATUS_CLEAR, CellGrid
from vln.carla.runtime_occupancy import snapshot_from_cell_grid, ObservationView
from vln.carla.scene_target_geometry import DerivedSlot
from vln.skills.builtin import build_default_registry
from vln.skills.composer import (
    CompositionRequest,
    ParkingTaskSpec,
    SceneFacts,
    SkillComposer,
)
from vln.skills.contract import FailureState, PortSpec, SkillContract, SkillMode, SkillStatus
from vln.skills.graph import SkillGraph, SkillNode
from vln.skills.graph_update import (
    ACTION_INHERIT,
    ACTION_RESET,
    GRAPH_UPDATE_REJECTED,
    GRAPH_UPDATE_UPDATED,
    TargetIdentity,
    UpdateSignature,
    signature_from_bundle,
    update_graph_state,
)
from vln.skills.live_observation import (
    DECISION_CONTINUE,
    DECISION_REOBSERVE,
    DECISION_REPLAN,
    DECISION_SAFE_STOP,
    decision_blocks_execution,
    decision_node_outcome,
)
from vln.skills.production_stages import MeasuredTargetEvidence, RuntimeObservationEvidence
from vln.skills.registry import SkillRegistry
from vln.skills.scene_pipeline import derive_scene_target_bundle
from vln.skills.session_runtime import (
    GraphRunState,
    GraphSessionStatus,
    NodeExecution,
    NodeState,
)
from vln.skills.validator import NodeReadiness, SkillGraphValidator, ValidationResult
from vln.parking.alignment import AlignmentTolerances
from vln.carla.parking_geometry import Footprint

TASK = ParkingTaskSpec(task_id="t", target_id="bay03", slot_node_id="park_slot")
IDENTITY = TargetIdentity("bay03", "park_slot")


def _wide_scene():
    return SceneFacts(scene_id="wide", aisle_width_m=6.0)


def _narrow_scene():
    return SceneFacts(
        scene_id="narrow",
        aisle_width_m=3.0,
        obstacle_count=2,
        unknown_cell_count=3,
        direct_entry_approach=False,
    )


def _compose(scene):
    registry = build_default_registry()
    composition = SkillComposer().compose(
        CompositionRequest(task=TASK, scene=scene), registry
    )
    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
    ).validate(composition.graph)
    return registry, composition, validation


def _signature(**overrides):
    values = {
        "identity": IDENTITY,
        "geometry_digest": "geo-1",
        "occupancy_digest": "occ-1",
        "task_digest": "task-1",
        "connector_required": False,
        "target_occupancy": "CLEAR",
    }
    values.update(overrides)
    return UpdateSignature(**values)


def _completed_record(node, contract, *, state=NodeState.COMPLETED, kernel=True):
    completed = state == NodeState.COMPLETED
    return NodeExecution(
        node_id=node.node_id,
        skill_id=node.skill_id,
        execution_mode=contract.execution_mode,
        state=state,
        outcome=FailureState.OK if completed else None,
        attempts=1 if completed else 0,
        kernel=(
            {"status": "completed", "request_id": f"req-{node.node_id}"}
            if completed and kernel and contract.execution_mode == SkillMode.MOTION
            else None
        ),
        output_summary=(
            {port.name: "ok" for port in contract.output_schema}
            if completed and contract.output_schema
            else {}
        ),
        artifact_refs=("artifact.json",) if completed else (),
        started_at="2026-11-18T10:00:00+00:00" if completed else None,
        finished_at="2026-11-18T10:01:00+00:00" if completed else None,
    )


def _state(graph, registry, *, session="sess-1", revision=4, overrides=None, no_kernel=()):
    overrides = overrides or {}
    nodes = {}
    for node in graph.nodes:
        contract = registry.get(node.skill_id)
        state = overrides.get(node.node_id, NodeState.COMPLETED)
        nodes[node.node_id] = _completed_record(
            node,
            contract,
            state=state,
            kernel=node.node_id not in no_kernel,
        )
    return GraphRunState(
        graph_id=graph.graph_id,
        graph_revision=graph.fingerprint(),
        session_id=session,
        context_revision=revision,
        status=GraphSessionStatus.COMPLETED,
        task_outcome="PARKING_COMPLETED",
        parking_completed=True,
        nodes=nodes,
        started_at="2026-11-18T10:00:00+00:00",
        finished_at="2026-11-18T10:05:00+00:00",
    )


def _decisions(result):
    return {item.node_id: item for item in result.decisions}


def test_same_graph_inherits_every_valid_completed_node():
    registry, composition, validation = _compose(_wide_scene())
    graph = composition.graph
    state = _state(graph, registry)
    result = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=_signature(),
        new_signature=_signature(),
        registry=registry,
    )
    assert result.accepted
    assert result.status == GRAPH_UPDATE_UPDATED
    assert set(result.inherited_node_ids) == set(graph.node_ids)
    assert result.reset_node_ids == ()
    assert result.carried_state is not None
    assert result.carried_state.parking_completed is True
    assert result.carried_state.status == GraphSessionStatus.COMPLETED
    assert result.carried_state.graph_revision == graph.fingerprint()
    assert result.session_id == "sess-1"
    assert result.context_revision == 4
    assert any(
        event.get("event") == "graph_update"
        for event in result.carried_state.recovery_events
    )


def test_new_graph_nodes_stay_pending_and_changed_dependencies_reset():
    registry, wide, wide_validation = _compose(_wide_scene())
    state = _state(wide.graph, registry)
    _, narrow, narrow_validation = _compose(_narrow_scene())

    result = update_graph_state(
        wide.graph,
        state,
        narrow.graph,
        narrow_validation,
        old_signature=_signature(),
        new_signature=_signature(),
        registry=registry,
    )
    assert result.accepted
    decisions = _decisions(result)
    for new_node in ("plan_connector", "alternative_connector", "reobserve_scene"):
        assert new_node in decisions
        assert decisions[new_node].action == ACTION_RESET
        assert "node_not_in_old_graph" in decisions[new_node].reasons or (
            "no_prior_execution" in decisions[new_node].reasons
        )
        assert result.carried_state.node(new_node).state == NodeState.PENDING
    assert decisions["align_vehicle"].action == ACTION_RESET
    assert any(
        reason.startswith("dependencies_changed")
        for reason in decisions["align_vehicle"].reasons
    )
    # The new graph also adds UNKNOWN->reobserve branches to planning nodes,
    # which is an execution-semantics change and must reset them.
    assert decisions["derive_entry_geometry"].action == ACTION_RESET
    assert "failure_branches_changed" in decisions["derive_entry_geometry"].reasons
    assert decisions["plan_approach"].action == ACTION_RESET
    assert "failure_branches_changed" in decisions["plan_approach"].reasons
    assert result.carried_state.status == GraphSessionStatus.UPDATED
    assert result.carried_state.parking_completed is False


def test_target_identity_change_resets_target_planning_and_motion():
    registry, composition, validation = _compose(_wide_scene())
    graph = composition.graph
    state = _state(graph, registry)
    result = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=_signature(),
        new_signature=_signature(identity=TargetIdentity("bay11", "bay11_slot")),
        registry=registry,
    )
    assert result.accepted
    assert result.inherited_node_ids == ()
    decisions = _decisions(result)
    for node_id in ("derive_entry_geometry", "plan_approach", "align_vehicle", "enter_bay"):
        assert decisions[node_id].action == ACTION_RESET
        assert "scene_changed:identity" in decisions[node_id].reasons
    assert result.carried_state.parking_completed is False


def test_geometry_change_resets_planning_nodes_and_dependents():
    registry, composition, validation = _compose(_wide_scene())
    graph = composition.graph
    state = _state(graph, registry)
    result = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=_signature(),
        new_signature=_signature(geometry_digest="geo-2"),
        registry=registry,
    )
    decisions = _decisions(result)
    assert decisions["derive_entry_geometry"].action == ACTION_RESET
    assert "scene_changed:geometry" in decisions["derive_entry_geometry"].reasons
    assert decisions["plan_approach"].action == ACTION_RESET
    assert decisions["verify_target_occupancy"].action == ACTION_RESET
    assert "upstream_reset:plan_approach" in decisions["verify_target_occupancy"].reasons
    assert decisions["verify_alignment"].action == ACTION_RESET
    assert decisions["completion_gate"].action == ACTION_RESET


def test_connector_path_change_invalidates_connector_and_downstream():
    registry, composition, validation = _compose(_narrow_scene())
    graph = composition.graph
    state = _state(graph, registry)
    result = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=_signature(connector_required=True),
        new_signature=_signature(connector_required=True, occupancy_digest="occ-2"),
        registry=registry,
    )
    decisions = _decisions(result)
    assert decisions["plan_connector"].action == ACTION_RESET
    assert "scene_changed:occupancy" in decisions["plan_connector"].reasons
    for dependent in (
        "verify_target_occupancy",
        "align_vehicle",
        "alternative_connector",
        "completion_gate",
    ):
        assert decisions[dependent].action == ACTION_RESET
    assert decisions["verify_target_occupancy"].reasons


def test_inflight_authorization_pending_and_uncertain_motion_never_inherits():
    registry, composition, validation = _compose(_wide_scene())
    graph = composition.graph
    state = _state(
        graph,
        registry,
        overrides={
            "align_vehicle": NodeState.WAITING_KERNEL,
            "enter_bay": NodeState.UNKNOWN,
            "verify_entry": NodeState.RUNNING,
        },
    )
    result = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=_signature(),
        new_signature=_signature(),
        registry=registry,
    )
    decisions = _decisions(result)
    for motion in ("align_vehicle", "enter_bay"):
        assert decisions[motion].action == ACTION_RESET
        assert result.carried_state.node(motion).state == NodeState.PENDING
        assert result.carried_state.node(motion).kernel is None
    assert decisions["verify_entry"].action == ACTION_RESET
    assert decisions["derive_entry_geometry"].action == ACTION_INHERIT
    assert decisions["plan_approach"].action == ACTION_INHERIT
    assert "motion_evidence_missing" not in decisions["verify_entry"].reasons


def test_completed_motion_without_kernel_evidence_is_reset():
    registry, composition, validation = _compose(_wide_scene())
    graph = composition.graph
    state = _state(graph, registry, no_kernel=("align_vehicle",))
    result = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=_signature(),
        new_signature=_signature(),
        registry=registry,
    )
    decision = _decisions(result)["align_vehicle"]
    assert decision.action == ACTION_RESET
    assert "motion_evidence_missing" in decision.reasons
    assert result.carried_state.node("align_vehicle").state == NodeState.PENDING


def test_new_graph_validation_failure_is_fail_closed():
    registry, composition, validation = _compose(_wide_scene())
    graph = composition.graph
    state = _state(graph, registry)
    invalid = ValidationResult(
        graph_id=graph.graph_id,
        ok=False,
        execution_ready=False,
        issues=(),
        node_statuses={},
        checks={},
        context_types_checked=False,
    )
    result = update_graph_state(
        graph,
        state,
        graph,
        invalid,
        old_signature=_signature(),
        new_signature=_signature(),
        registry=registry,
    )
    assert not result.accepted
    assert result.status == GRAPH_UPDATE_REJECTED
    assert result.carried_state is None
    assert result.inherited_node_ids == ()
    assert result.reasons == ("new_graph_validation_failed",)


def test_session_identity_is_preserved_and_a_changed_session_is_rejected():
    registry, composition, validation = _compose(_wide_scene())
    graph = composition.graph
    state = _state(graph, registry)
    preserved = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=_signature(),
        new_signature=_signature(),
        registry=registry,
    )
    assert preserved.accepted
    assert preserved.session_id == "sess-1"
    assert preserved.carried_state.session_id == "sess-1"

    rejected = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=_signature(),
        new_signature=_signature(),
        registry=registry,
        session_id="sess-2",
    )
    assert not rejected.accepted
    assert rejected.reasons == ("session_changed",)
    assert rejected.carried_state is None


def test_independent_non_motion_node_inherits_on_scene_change():
    """A node that only consumes task input is not tied to scene geometry."""

    registry = SkillRegistry()

    def implementation(inputs):
        return {"outcome": "OK"}

    registry.register(
        SkillContract(
            skill_id="test.task_only",
            name="task-only compute",
            version="1.0.0",
            description="test-only task node",
            input_schema=(PortSpec("instruction", "string"),),
            output_schema=(PortSpec("echo", "string"),),
            failure_states=frozenset(
                {
                    FailureState.OK,
                    FailureState.UNKNOWN,
                    FailureState.SAFE_STOP,
                    FailureState.INVALID_INPUT,
                    FailureState.EXECUTION_FAILED,
                }
            ),
            execution_mode=SkillMode.COMPUTE,
            implementation_reference="tests:implementation",
            implementation=implementation,
            status=SkillStatus.IMPLEMENTED,
        )
    )
    from vln.skills.graph import InputBinding

    node = SkillNode(
        node_id="task",
        skill_id="test.task_only",
        skill_version="1.0.0",
        inputs=(InputBinding.from_context("instruction", "task.instruction"),),
        depends_on=(),
    )
    graph = SkillGraph(
        graph_id="synthetic-update",
        task_id="t",
        scene_id="s",
        nodes=(node,),
        terminal_node_ids=("task",),
    )
    state = GraphRunState(
        graph_id=graph.graph_id,
        graph_revision=graph.fingerprint(),
        session_id="sess-1",
        context_revision=1,
        status=GraphSessionStatus.COMPLETED,
        task_outcome="OK",
        parking_completed=False,
        nodes={"task": _completed_record(node, registry.get("test.task_only"))},
    )
    validation = ValidationResult(
        graph_id=graph.graph_id,
        ok=True,
        execution_ready=True,
        issues=(),
        node_statuses={"task": NodeReadiness.READY},
        checks={},
        context_types_checked=False,
    )
    result = update_graph_state(
        graph,
        state,
        graph,
        validation,
        old_signature=_signature(),
        new_signature=_signature(geometry_digest="geo-changed", occupancy_digest="occ-changed"),
        registry=registry,
    )
    assert result.inherited_node_ids == ("task",)


def test_signature_from_bundle_tracks_measured_vs_runtime_occupancy():
    target = bay03_alignment_target(task_id="sig")
    baseline = derive_scene_target_bundle(
        "sig-scene",
        MeasuredTargetEvidence(target=target, obstacle_count=0),
        target_identity_verified=True,
    )
    base_signature = signature_from_bundle(
        baseline, identity=IDENTITY, task_id="t", instruction="park"
    )
    assert base_signature.occupancy_digest == "unmeasured"

    grid = CellGrid(
        origin_x=-20.0,
        origin_y=-24.0,
        step_m=0.2,
        nx=160,
        ny=161,
        statuses=(STATUS_CLEAR,) * (160 * 161),
    )
    snapshot = snapshot_from_cell_grid(
        grid,
        scene_id="sig-scene",
        view=ObservationView(
            observation_id="sig-obs",
            source="test",
            timestamp_utc="2026-11-18T14:00:00+00:00",
            coverage_bounds_m=(-20.0, 12.0, -24.0, 8.2),
            cell_count=160 * 161,
        ),
        source_run_id="sig-run",
        captured_at_utc="2026-11-18T14:00:00+00:00",
    )
    runtime = derive_scene_target_bundle(
        "sig-scene",
        RuntimeObservationEvidence(
            base=MeasuredTargetEvidence(
                target=target, obstacle_count=0, occupancy_grid_available=True
            ),
            snapshot=snapshot,
            bound_bay_id="bay03",
            bound_slot_node_id="park_slot",
        ),
        target_identity_verified=True,
    )
    runtime_signature = signature_from_bundle(
        runtime, identity=IDENTITY, task_id="t", instruction="park"
    )
    assert runtime_signature.occupancy_digest != "unmeasured"
    assert (
        runtime_signature.occupancy_digest != base_signature.occupancy_digest
    )


def test_enforce_advisory_decision_mapping():
    assert decision_blocks_execution("advisory", DECISION_REOBSERVE) is False
    assert decision_blocks_execution("advisory", DECISION_SAFE_STOP) is False
    assert decision_blocks_execution("enforce", DECISION_CONTINUE) is False
    assert decision_blocks_execution("enforce", DECISION_REOBSERVE) is True
    assert decision_blocks_execution("enforce", DECISION_REPLAN) is True
    assert decision_blocks_execution("enforce", DECISION_SAFE_STOP) is True
    assert decision_node_outcome(DECISION_CONTINUE) == "OK"
    assert decision_node_outcome(DECISION_REOBSERVE) == "UNKNOWN"
    assert decision_node_outcome(DECISION_REPLAN) == "SAFE_STOP"
    assert decision_node_outcome(DECISION_SAFE_STOP) == "SAFE_STOP"
    try:
        decision_blocks_execution("unknown", DECISION_CONTINUE)
    except ValueError:
        pass
    else:  # pragma: no cover
        raise AssertionError("unknown policy must be rejected")
