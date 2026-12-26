"""CAP-13-01-01 automatic skill framework: discovery, composition, validation,
execution-plan conversion and real production-skill invocation."""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

import vln.skills.builtin as builtin
from vln.carla.north_w6_connector_search import load_search_inputs
from vln.carla.north_strip_entry_geometry import (
    derive_north_strip_entry_plan,
    entry_geometry_handoff,
    load_north_strip_bay_geometry,
)
from vln.carla.scene_approach_planning import (
    SceneApproachPlan,
    scene_from_search_inputs,
)
from vln.carla.target_entry_geometry import EntryPlan
from vln.skills import (
    CompositionRequest,
    CompositionStatus,
    ConditionalBranch,
    ExistingExecutionPlanAdapter,
    FailureState,
    GraphCycleError,
    GraphRunStatus,
    GraphValidationError,
    InputBinding,
    ParkingTaskSpec,
    PortSpec,
    Requirement,
    SceneFacts,
    SkillComposer,
    SkillContract,
    SkillGraph,
    SkillGraphEpisode,
    SkillGraphRunner,
    SkillGraphValidator,
    SkillMode,
    SkillNode,
    SkillRegistry,
    SkillStatus,
    TaskConstraints,
    UnknownSkillError,
    VehicleSnapshot,
    build_default_registry,
    scene_facts_from_production,
)
from vln.skills.builtin import (
    classify_approach_counts,
    classify_connector_status,
)
from vln.skills.execution import NodeRunStatus
from vln.skills.validator import IssueCode, NodeReadiness

REPO_ROOT = Path(__file__).resolve().parents[2]
EVIDENCE_AVAILABLE = (
    REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03a/run-01/path_corridor_classification.json"
).is_file()

TASK = ParkingTaskSpec(task_id="cap13-task", target_id="target-1", slot_node_id="slot-1")


def _wide_scene(scene_id: str = "wide-clear") -> SceneFacts:
    return SceneFacts(scene_id=scene_id, aisle_width_m=6.0)


def _narrow_scene(scene_id: str = "narrow-obstacle") -> SceneFacts:
    return SceneFacts(
        scene_id=scene_id,
        aisle_width_m=3.0,
        obstacle_count=2,
        unknown_cell_count=3,
        direct_entry_approach=False,
    )


def _incomplete_scene(scene_id: str = "geometry-incomplete") -> SceneFacts:
    return SceneFacts(
        scene_id=scene_id,
        geometry_complete=False,
        entry_direction_ambiguous=True,
    )


def _compose(registry: SkillRegistry, scene: SceneFacts, *, advisor=None, **kwargs):
    return SkillComposer().compose(
        CompositionRequest(task=TASK, scene=scene, **kwargs),
        registry,
        advisor=advisor,
    )


def _validate(registry: SkillRegistry, composition, **kwargs):
    return SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        **kwargs,
    ).validate(composition.graph)


# ----------------------------------------------------------------------
# Test A: capability discovery
# ----------------------------------------------------------------------


def test_registry_discovers_real_capabilities_and_rejects_unknowns():
    registry = build_default_registry()

    geometry = registry.discover_for_output("entry_plan")
    assert [item.skill_id for item in geometry] == ["vln.geometry.entry_plan"]
    approach = registry.query(output_type="approach_plan") + registry.query(
        output_type="approach_audit"
    )
    assert {item.skill_id for item in approach} == {
        "vln.approach.scene_plan",
        "vln.approach.endpoint_audit",
        "vln.approach.endpoint_feasibility",
    }
    connectors = registry.discover_for_output("connector_result")
    assert {item.skill_id for item in connectors} == {
        "vln.connector.analytic",
        "vln.connector.kinodynamic",
    }

    with pytest.raises(UnknownSkillError):
        registry.get("vln.not.a.real.skill")

    # A declared algorithm can never masquerade as executable.
    assert registry.is_executable("vln.geometry.entry_plan")
    assert not registry.is_executable("vln.binding.target")
    executable = registry.discover_for_output("binding", executable_only=True)
    assert executable == ()
    assert registry.try_get("vln.binding.target").status == SkillStatus.DECLARED
    assert registry.verify_implementations() == ()


def test_composition_uses_registry_discovery_not_a_fixed_skill_list():
    registry = build_default_registry()

    def alternative_geometry(inputs):
        return {"outcome": FailureState.OK, "entry_plan": "alternative"}

    registry.register(
        SkillContract(
            skill_id="vln.aaa.entry_geometry",
            name="Alternative entry geometry",
            version="1.0.0",
            description="Test-only replacement used to prove discovery order.",
            input_schema=(
                PortSpec("bay_geometry", "bay_geometry"),
                PortSpec("search_inputs", "search_inputs"),
            ),
            output_schema=(PortSpec("entry_plan", "entry_plan"),),
            required_capabilities=("measured_bay_geometry_available",),
            execution_mode=SkillMode.COMPUTE,
            implementation_reference="vln.skills.builtin:skill_entry_geometry",
            implementation=alternative_geometry,
            status=SkillStatus.IMPLEMENTED,
        )
    )
    composition = _compose(registry, _wide_scene())
    assert composition.selected_skills["derive_entry_geometry"] == "vln.aaa.entry_geometry"
    assert "vln.aaa.entry_geometry" in composition.capability_discovery["entry_plan"]


# ----------------------------------------------------------------------
# Test B: automatic graph generation for three constraint combinations
# ----------------------------------------------------------------------


def test_three_scene_constraints_generate_different_graphs():
    registry = build_default_registry()
    wide = _compose(registry, _wide_scene())
    narrow = _compose(registry, _narrow_scene())
    incomplete = _compose(registry, _incomplete_scene())

    assert wide.status == CompositionStatus.READY
    assert narrow.status == CompositionStatus.READY
    assert incomplete.status == CompositionStatus.PENDING_EVIDENCE

    wide_skills = set(wide.selected_skills.values())
    narrow_skills = set(narrow.selected_skills.values())
    incomplete_skills = set(incomplete.selected_skills.values())

    # Wide clear aisle: direct entry, no connector planner at all.
    assert "plan_connector" not in wide.selected_skills
    assert "vln.connector.kinodynamic" not in wide_skills

    # Narrow aisle with obstacles/unknowns: a connector is composed, and the
    # obstacle-aware topology planner is selected with an analytic fallback.
    assert narrow.selected_skills["plan_connector"] == "vln.connector.topology"
    assert narrow.selected_skills["alternative_connector"] == "vln.connector.analytic"
    connector_node = narrow.graph.node("plan_connector")
    assert {
        (branch.on_failure, branch.action, branch.target_node_id)
        for branch in connector_node.branches
    } >= {
        (FailureState.NO_PATH, "alt_plan", "alternative_connector"),
        (FailureState.SEARCH_LIMIT_REACHED, "retry", "plan_connector"),
    }

    # Incomplete geometry: a re-observation sink and blocked planning nodes.
    assert "reobserve_scene" in incomplete.selected_skills
    assert set(incomplete.evidence_gaps) == {
        "target_geometry_incomplete",
        "entry_direction_ambiguous",
    }
    assert incomplete.unmet_preconditions
    validation = _validate(registry, incomplete)
    assert not validation.ok
    assert IssueCode.UNRESOLVED_UNKNOWN in validation.error_codes()
    assert validation.node_statuses["derive_entry_geometry"] == NodeReadiness.BLOCKED_EVIDENCE
    assert validation.node_statuses["plan_approach"] != NodeReadiness.READY

    # The three graphs are structurally distinct.
    fingerprints = {
        wide.graph.structure_fingerprint(),
        narrow.graph.structure_fingerprint(),
        incomplete.graph.structure_fingerprint(),
    }
    assert len(fingerprints) == 3


def test_scene_id_never_selects_the_graph():
    registry = build_default_registry()
    first = _compose(registry, _wide_scene("bay03-like-name"))
    second = _compose(registry, _wide_scene("bay11-like-name"))
    assert first.graph.structure_fingerprint() == second.graph.structure_fingerprint()
    assert first.selected_skills == second.selected_skills
    assert first.graph.graph_id != second.graph.graph_id


def test_constraints_change_parameters_not_scene_names():
    registry = build_default_registry()
    default = _compose(registry, _wide_scene())
    reduced = _compose(
        registry,
        _wide_scene(),
        constraints=TaskConstraints(approach_max_candidates=4, approach_max_endpoints=1),
    )

    def literals(composition):
        node = composition.graph.node("plan_approach")
        return {
            binding.port: binding.ref
            for binding in node.inputs
            if binding.kind == "literal"
        }

    assert literals(reduced)["max_candidates"] == 4
    assert literals(reduced)["max_endpoints"] == 1
    assert literals(default)["max_candidates"] == 12
    assert literals(default)["max_endpoints"] == 3


def test_no_occupancy_grid_selects_the_endpoint_audit_variant():
    registry = build_default_registry()
    scene = SceneFacts(
        scene_id="no-grid",
        occupancy_grid_available=False,
        alignment_target_available=True,
    )
    composition = _compose(registry, scene)
    assert composition.selected_skills["plan_approach"] == "vln.approach.endpoint_audit"
    assert "observe_scene" in composition.selected_skills
    assert "plan_connector" not in composition.selected_skills


def test_advisor_advice_is_structured_and_cannot_inject_code_or_unknown_skills():
    registry = build_default_registry()

    class MaliciousAdvisor:
        def suggest(self, request, registry):
            return {
                "schema": "vln.skill.plan_advice.v1",
                "skill_sequence": ["vln.connector.analytic", "os.system", "vln.evil"],
                "parameters": {
                    "vln.connector.analytic": {"max_candidates": 9999},
                },
            }

    composition = _compose(
        registry, _narrow_scene(), advisor=MaliciousAdvisor()
    )
    # The eligible variant is honoured, unknown skills and out-of-range
    # parameters are rejected and recorded.
    assert composition.selected_skills["plan_connector"] == "vln.connector.analytic"
    assert any("os.system" in item for item in composition.rejected_advice)
    assert any("vln.evil" in item for item in composition.rejected_advice)
    assert any("outside" in item for item in composition.rejected_advice)
    assert composition.graph.metadata["kernel_authorization_granted"] is False


# ----------------------------------------------------------------------
# Test C: input/output compatibility and structural validation
# ----------------------------------------------------------------------


def test_valid_graph_passes_and_records_checks():
    registry = build_default_registry()
    composition = _compose(registry, _wide_scene())
    validation = _validate(registry, composition)
    assert validation.ok
    assert validation.execution_ready
    assert not validation.errors
    assert all(
        status == NodeReadiness.READY for status in validation.node_statuses.values()
    )
    assert validation.checks["terminal_completion_gate"] is True


def test_graph_is_machine_readable_and_round_trips():
    registry = build_default_registry()
    composition = _compose(registry, _narrow_scene())
    payload = composition.graph.to_dict()
    assert payload["schema"] == "vln.skill.graph.v1"
    node = next(item for item in payload["nodes"] if item["node_id"] == "plan_connector")
    assert node["skill_id"] == "vln.connector.topology"
    assert node["branches"]

    reloaded = SkillGraph.from_dict(json.loads(json.dumps(payload)))
    assert reloaded.fingerprint() == composition.graph.fingerprint()

    manifest = {item["skill_id"]: item for item in registry.manifests()}
    entry = manifest["vln.geometry.entry_plan"]
    assert entry["execution_mode"] == SkillMode.COMPUTE
    assert entry["status"] == SkillStatus.IMPLEMENTED
    assert entry["failure_states"]


def test_input_type_mismatch_is_rejected():
    registry = build_default_registry()
    composition = _compose(registry, _wide_scene())
    graph = composition.graph
    node = graph.node("plan_approach")
    tampered_inputs = tuple(
        InputBinding.from_node("scene", "derive_entry_geometry", "entry_plan")
        if binding.port == "scene"
        else binding
        for binding in node.inputs
    )
    tampered_node = replace(node, inputs=tampered_inputs)
    tampered = replace(
        graph, nodes=tuple(tampered_node if item.node_id == node.node_id else item for item in graph.nodes)
    )
    validation = SkillGraphValidator(
        registry, context_types=composition.context_types, facts=composition.facts
    ).validate(tampered)
    assert not validation.ok
    assert IssueCode.INPUT_TYPE_MISMATCH in validation.error_codes()


def test_missing_required_input_is_rejected():
    registry = build_default_registry()
    composition = _compose(registry, _wide_scene())
    graph = composition.graph
    node = graph.node("derive_entry_geometry")
    tampered_node = replace(
        node,
        inputs=tuple(
            binding for binding in node.inputs if binding.port != "search_inputs"
        ),
    )
    tampered = replace(
        graph, nodes=tuple(tampered_node if item.node_id == node.node_id else item for item in graph.nodes)
    )
    validation = SkillGraphValidator(
        registry, context_types=composition.context_types, facts=composition.facts
    ).validate(tampered)
    assert not validation.ok
    assert IssueCode.INPUT_MISSING in validation.error_codes()
    assert validation.node_statuses["derive_entry_geometry"] in {
        NodeReadiness.BLOCKED_PRECONDITION,
        NodeReadiness.BLOCKED_DEPENDENCY,
    }


def test_cycle_is_rejected():
    node_a = SkillNode(
        node_id="a",
        skill_id="vln.geometry.entry_plan",
        skill_version="1.0.0",
        depends_on=("b",),
    )
    node_b = SkillNode(
        node_id="b",
        skill_id="vln.approach.scene_plan",
        skill_version="1.0.0",
        depends_on=("a",),
    )
    with pytest.raises(GraphCycleError):
        SkillGraph(
            graph_id="cycle",
            task_id="t",
            scene_id="s",
            nodes=(node_a, node_b),
            terminal_node_ids=("b",),
        )


def test_illegal_binding_order_is_rejected():
    registry = build_default_registry()
    composition = _compose(registry, _wide_scene())
    graph = composition.graph
    node = graph.node("plan_approach")
    tampered_node = replace(
        node,
        inputs=tuple(
            InputBinding.from_node("scene", "verify_final", "final_verification")
            if binding.port == "scene"
            else binding
            for binding in node.inputs
        ),
    )
    tampered = replace(
        graph, nodes=tuple(tampered_node if item.node_id == node.node_id else item for item in graph.nodes)
    )
    validation = SkillGraphValidator(
        registry, context_types=composition.context_types, facts=composition.facts
    ).validate(tampered)
    assert not validation.ok
    assert IssueCode.ILLEGAL_BINDING_ORDER in validation.error_codes()


def test_version_mismatch_is_rejected():
    registry = build_default_registry()
    composition = _compose(registry, _wide_scene())
    graph = composition.graph
    node = graph.node("derive_entry_geometry")
    tampered = replace(
        graph,
        nodes=tuple(
            replace(node, skill_version="2.0.0") if item.node_id == node.node_id else item
            for item in graph.nodes
        ),
    )
    validation = SkillGraphValidator(
        registry, context_types=composition.context_types, facts=composition.facts
    ).validate(tampered)
    assert IssueCode.VERSION_MISMATCH in validation.error_codes()


def test_unsatisfied_precondition_blocks_node_and_adapter():
    registry = build_default_registry()
    composition = _compose(registry, _incomplete_scene())
    validation = _validate(registry, composition)
    assert not validation.ok
    assert IssueCode.PRECONDITION_UNKNOWN in validation.error_codes()
    with pytest.raises(GraphValidationError):
        ExistingExecutionPlanAdapter().build(composition.graph, validation, registry)


# ----------------------------------------------------------------------
# Test D: failure semantics
# ----------------------------------------------------------------------


def test_status_vocabulary_is_never_collapsed():
    assert classify_connector_status(
        "SEARCH_LIMIT_REACHED", validated_by_evaluator=False
    ) == FailureState.SEARCH_LIMIT_REACHED
    assert classify_connector_status(
        "SEARCH_LIMIT_REACHED", validated_by_evaluator=False
    ) != FailureState.NO_PATH
    assert classify_connector_status(
        "NO_PATH_IN_SEARCHED_LATTICE", validated_by_evaluator=False
    ) == FailureState.NO_PATH
    assert classify_connector_status(
        "GOAL_REGION_BLOCKED", validated_by_evaluator=False
    ) == FailureState.BLOCKED
    assert classify_connector_status(
        "EXACT_CLOSURE_BLOCKED", validated_by_evaluator=False
    ) == FailureState.UNKNOWN
    assert classify_connector_status(
        "PATH_FOUND", validated_by_evaluator=False
    ) == FailureState.UNKNOWN
    assert classify_connector_status(
        "PATH_FOUND", validated_by_evaluator=True
    ) == FailureState.OK

    assert classify_approach_counts({"UNKNOWN": 3}) == FailureState.UNKNOWN
    assert classify_approach_counts(
        {"SEARCH_LIMIT_REACHED": 1}
    ) == FailureState.SEARCH_LIMIT_REACHED
    assert classify_approach_counts(
        {"INFEASIBLE_GEOMETRY": 2}
    ) == FailureState.INFEASIBLE
    assert classify_approach_counts({"INFEASIBLE_GEOMETRY": 2}) != FailureState.OK


def _custom_contract(
    skill_id: str,
    implementation,
    *,
    mode: str = SkillMode.COMPUTE,
    status: str = SkillStatus.IMPLEMENTED,
    failure_states=None,
) -> SkillContract:
    return SkillContract(
        skill_id=skill_id,
        name=skill_id,
        version="1.0.0",
        description="test skill",
        input_schema=(PortSpec("value", "number"),),
        output_schema=(PortSpec("value", "number"),),
        failure_states=frozenset(
            failure_states
            or {
                FailureState.OK,
                FailureState.UNKNOWN,
                FailureState.SAFE_STOP,
                FailureState.INVALID_INPUT,
                FailureState.EXECUTION_FAILED,
            }
        ),
        execution_mode=mode,
        implementation_reference="vln.skills.builtin:skill_entry_geometry",
        implementation=implementation,
        status=status,
    )


def _run_single_outcome(registry, contract, outcome):
    def implementation(inputs):
        return {"outcome": outcome, "value": inputs["value"]}

    registry.register(
        replace(contract, implementation=implementation, status=SkillStatus.IMPLEMENTED)
    )
    node = SkillNode(
        node_id="task",
        skill_id=contract.skill_id,
        skill_version="1.0.0",
        inputs=(InputBinding.literal("value", 1),),
        branches=(
            ConditionalBranch(
                on_failure=FailureState.UNKNOWN,
                action="safe_stop",
            ),
        ),
        default_failure_policy="safe_stop",
    )
    graph = SkillGraph(
        graph_id="g-" + contract.skill_id,
        task_id="t",
        scene_id="s",
        nodes=(node,),
        terminal_node_ids=("task",),
    )
    validation = SkillGraphValidator(
        registry, require_completion_gate=False
    ).validate(graph)
    assert validation.ok
    return SkillGraphRunner(registry).execute(graph, validation, {})


def test_unknown_never_becomes_success():
    registry = SkillRegistry()
    contract = _custom_contract("vln.test.unknown", lambda inputs: {})
    result = _run_single_outcome(registry, contract, FailureState.UNKNOWN)
    assert result.status == GraphRunStatus.SAFE_STOP
    assert result.task_outcome != "PARKING_COMPLETED"
    assert result.parking_completed is False
    assert result.node_record("task").outcome == FailureState.UNKNOWN


def test_safe_stop_is_not_completion():
    registry = SkillRegistry()
    contract = _custom_contract("vln.test.safe_stop", lambda inputs: {})
    result = _run_single_outcome(registry, contract, FailureState.SAFE_STOP)
    assert result.status == GraphRunStatus.SAFE_STOP
    assert result.task_outcome == "SAFE_STOP"
    assert result.parking_completed is False


def test_unverified_identity_composes_binding_and_reobserve_but_cannot_execute():
    registry = build_default_registry()
    scene = SceneFacts(scene_id="identity-unknown", target_identity_verified=False)
    composition = _compose(registry, scene)
    assert composition.status == CompositionStatus.PENDING_EVIDENCE
    assert "target_identity_unverified" in composition.evidence_gaps
    assert composition.selected_skills["bind_target"] == "vln.binding.target"
    binding_node = composition.graph.node("bind_target")
    assert any(
        branch.on_failure == FailureState.UNKNOWN
        and branch.action == "reobserve"
        and branch.target_node_id == "reobserve_scene"
        for branch in binding_node.branches
    )
    validation = _validate(registry, composition)
    assert validation.ok  # structurally valid
    assert not validation.execution_ready  # binding is only declared
    assert IssueCode.SKILL_NOT_EXECUTABLE in {
        issue.code for issue in validation.warnings
    }
    result = SkillGraphRunner(registry).execute(composition.graph, validation, {})
    assert result.status == GraphRunStatus.BLOCKED
    assert result.node_record("bind_target").status == NodeRunStatus.NOT_EXECUTABLE
    assert result.parking_completed is False


def test_evidence_gap_blocks_downstream_nodes():
    registry = build_default_registry()
    composition = _compose(registry, _incomplete_scene())
    validation = _validate(registry, composition)
    for node_id in ("derive_entry_geometry", "plan_approach"):
        assert validation.node_statuses[node_id] != NodeReadiness.READY
    assert validation.node_statuses["align_vehicle"] in {
        NodeReadiness.BLOCKED_DEPENDENCY,
        NodeReadiness.BLOCKED_EVIDENCE,
    }
    result = SkillGraphRunner(registry).execute(composition.graph, validation, {})
    assert result.status == GraphRunStatus.INVALID_GRAPH
    assert result.parking_completed is False


def test_gate_refusal_is_not_completion():
    from vln.parking.completion import CompletionRequest, CompletionSource

    registry = build_default_registry()
    composition = _compose(registry, _wide_scene())
    request = CompletionRequest(
        source=CompletionSource.TAICHU,
        verifier_result=None,
        task_id=TASK.task_id,
        bay_id=TASK.target_id,
        slot_node_id=TASK.slot_node_id,
        vehicle_actor_id=1,
        current_frame=10,
    )
    invocation = SkillGraphRunner(registry).invoke_node(
        composition.graph,
        "completion_gate",
        {"verification": {"completion_request": request}},
    )
    assert invocation.result["decision"] == "NOT_COMPLETED"
    assert invocation.result["parking_completed"] is False
    assert invocation.record.outcome == FailureState.OK


# ----------------------------------------------------------------------
# Test E: Kernel boundary
# ----------------------------------------------------------------------


def test_motion_contracts_must_be_delegated_and_declare_kernel_capability():
    with pytest.raises(ValueError):
        SkillContract(
            skill_id="vln.bad.motion",
            name="Bad motion",
            version="1.0.0",
            description="motion without a kernel capability",
            input_schema=(PortSpec("value", "number"),),
            output_schema=(PortSpec("value", "number"),),
            execution_mode=SkillMode.MOTION,
            implementation_reference="vln.skills.builtin:skill_entry_geometry",
            status=SkillStatus.DELEGATED,
        )
    with pytest.raises(ValueError):
        SkillContract(
            skill_id="vln.bad.motion2",
            name="Bad motion",
            version="1.0.0",
            description="in-process motion is forbidden",
            input_schema=(PortSpec("value", "number"),),
            output_schema=(PortSpec("value", "number"),),
            execution_mode=SkillMode.MOTION,
            implementation_reference="vln.skills.builtin:skill_entry_geometry",
            implementation=lambda inputs: inputs,
            status=SkillStatus.IMPLEMENTED,
            kernel_capability="parking.move",
        )


def test_motion_nodes_declare_authorization_and_validation_grants_nothing():
    registry = build_default_registry()
    composition = _compose(registry, _wide_scene())
    validation = _validate(registry, composition)

    motion_nodes = [
        node
        for node in composition.graph.nodes
        if registry.get(node.skill_id).execution_mode == SkillMode.MOTION
    ]
    assert motion_nodes
    for node in motion_nodes:
        contract = registry.get(node.skill_id)
        assert contract.requires_kernel_authorization
        assert contract.kernel_capability == "parking.move"
        assert contract.status == SkillStatus.DELEGATED
        assert contract.implementation is None

    plan = ExistingExecutionPlanAdapter().build(
        composition.graph,
        validation,
        registry,
        session_id="sess-cap13",
        expected_context_revision=0,
        motion_targets={
            "align_vehicle": (1.0, 2.0, 0.1),
            "enter_bay": (1.5, 2.0, 0.1),
        },
    )
    assert plan.kernel_authorization_granted is False
    assert plan.kernel_requests
    for request in plan.kernel_requests:
        assert request.capability_id == "parking.move"
        assert request.authorized is False
        assert request.submitted is False
        assert request.request.session_id == "sess-cap13"
        assert request.request.expected_context_revision == 0


def test_runner_refuses_motion_and_never_creates_a_session():
    registry = SkillRegistry()
    registry.register(
        _custom_contract("vln.test.prep", lambda inputs: {"outcome": "OK", "value": 1})
    )
    motion = SkillContract(
        skill_id="vln.test.motion",
        name="Test motion",
        version="1.0.0",
        description="delegated motion sentinel",
        input_schema=(PortSpec("value", "number"),),
        output_schema=(PortSpec("motion_result", "object"),),
        failure_states=frozenset(
            {
                FailureState.OK,
                FailureState.SAFE_STOP,
                FailureState.INVALID_INPUT,
                FailureState.EXECUTION_FAILED,
                FailureState.AWAITING_KERNEL_AUTHORIZATION,
            }
        ),
        execution_mode=SkillMode.MOTION,
        implementation_reference="vln.carla.kernel_bridge:CarlaExecutionBridge.register_permit",
        status=SkillStatus.DELEGATED,
        kernel_capability="parking.move",
    )
    registry.register(motion)
    prep = SkillNode(
        node_id="prep",
        skill_id="vln.test.prep",
        skill_version="1.0.0",
        inputs=(InputBinding.literal("value", 1),),
    )
    move = SkillNode(
        node_id="move",
        skill_id="vln.test.motion",
        skill_version="1.0.0",
        inputs=(InputBinding.from_node("value", "prep", "value"),),
        depends_on=("prep",),
    )
    graph = SkillGraph(
        graph_id="motion-boundary",
        task_id="t",
        scene_id="s",
        nodes=(prep, move),
        terminal_node_ids=("move",),
    )
    validation = SkillGraphValidator(
        registry, require_completion_gate=False
    ).validate(graph)
    assert validation.ok
    runner = SkillGraphRunner(registry)
    with pytest.raises(PermissionError):
        runner.invoke_node(graph, "move", {})

    result = runner.execute(graph, validation, {})
    assert result.status == GraphRunStatus.AWAITING_KERNEL_AUTHORIZATION
    assert result.kernel_authorization_refs == ()
    assert result.parking_completed is False
    motion_record = result.node_record("move")
    assert motion_record.status == NodeRunStatus.AWAITING_KERNEL_AUTHORIZATION
    assert motion_record.kernel_authorization_required is True
    assert motion_record.kernel_authorization_ref is None

    plan = ExistingExecutionPlanAdapter().build(graph, validation, registry)
    assert plan.session_id is None
    assert plan.kernel_requests == ()
    assert plan.ready_for_session is False
    assert any("session_id" in gap for gap in plan.integration_gaps)


def test_authorization_preclaim_is_rejected():
    registry = build_default_registry()
    composition = _compose(registry, _wide_scene())
    graph = replace(
        composition.graph,
        metadata={**composition.graph.metadata, "kernel_authorization_granted": True},
    )
    validation = SkillGraphValidator(
        registry, context_types=composition.context_types, facts=composition.facts
    ).validate(graph)
    assert not validation.ok
    assert IssueCode.AUTHORIZATION_PRECLAIMED in validation.error_codes()


def test_framework_has_no_carla_or_second_runtime_import():
    """The framework never imports CARLA, a driver script, or session lifecycle.

    Contract metadata may *name* a production entry point as a string (that is
    documentation of where the real capability lives); what is forbidden is an
    import that would put CARLA control or a second session runtime inside the
    framework.
    """

    import re

    root = REPO_ROOT / "src/vln/skills"
    forbidden_imports = (
        r"^\s*import\s+carla\b",
        r"^\s*from\s+carla\b",
        r"^\s*import\s+carla_",
        r"^\s*from\s+carla_",
        r"^\s*import\s+scripts\b",
    )
    forbidden_literals = ('"session.create"', '"session.close"', '"session.context.update"')
    for path in sorted(root.glob("*.py")):
        text = path.read_text(encoding="utf-8")
        for pattern in forbidden_imports:
            assert re.search(pattern, text, re.MULTILINE) is None, (
                f"{pattern!r} matched in {path.name}"
            )
        for literal in forbidden_literals:
            assert literal not in text, f"{literal} found in {path.name}"


# ----------------------------------------------------------------------
# Test F: two real production capabilities are registered and invoked
# ----------------------------------------------------------------------


@pytest.mark.skipif(not EVIDENCE_AVAILABLE, reason="measured north-strip evidence absent")
def test_real_entry_geometry_and_approach_planning_are_invoked(monkeypatch):
    registry = build_default_registry()
    search_inputs = load_search_inputs()
    bay = load_north_strip_bay_geometry(search_inputs, task_id="cap13")
    entry_plan = derive_north_strip_entry_plan(search_inputs, task_id="cap13")
    assert isinstance(entry_plan, EntryPlan)
    handoff = entry_geometry_handoff(bay, entry_plan.candidates[0], search_inputs)
    scene = scene_from_search_inputs(
        search_inputs, scene_id="measured-north-strip", handoff=handoff
    )

    facts = scene_facts_from_production(
        search_inputs, bay, entry_plan, scene_id="measured-north-strip", aisle_width_m=3.0
    )
    composition = SkillComposer().compose(
        CompositionRequest(
            task=TASK,
            scene=facts,
            vehicle=VehicleSnapshot(),
            constraints=TaskConstraints(approach_max_candidates=6, approach_max_endpoints=1),
        ),
        registry,
    )
    assert "derive_entry_geometry" in composition.selected_skills

    geometry_calls = {"count": 0}
    original_geometry = builtin.derive_entry_plan

    def geometry_spy(*args, **kwargs):
        geometry_calls["count"] += 1
        return original_geometry(*args, **kwargs)

    monkeypatch.setattr(builtin, "derive_entry_plan", geometry_spy)
    runner = SkillGraphRunner(registry)
    context = {
        "scene": {"bay_geometry": bay, "search_inputs": search_inputs},
    }
    geometry = runner.invoke_node(composition.graph, "derive_entry_geometry", context)
    assert geometry_calls["count"] == 1
    assert isinstance(geometry.result["entry_plan"], EntryPlan)
    # The measured north strip has no production-ready boundary; the skill must
    # report UNKNOWN rather than promoting estimated geometry to a pass.
    assert geometry.record.outcome == FailureState.UNKNOWN

    approach_calls = {"count": 0}
    original_approach = builtin.plan_scene_approach

    def approach_spy(*args, **kwargs):
        approach_calls["count"] += 1
        return original_approach(*args, **kwargs)

    monkeypatch.setattr(builtin, "plan_scene_approach", approach_spy)
    approach_context = {"scene": {"approach_scene": scene}}
    approach = runner.invoke_node(composition.graph, "plan_approach", approach_context)
    assert approach_calls["count"] == 1
    assert isinstance(approach.result["approach_plan"], SceneApproachPlan)
    assert approach.record.outcome in {
        FailureState.OK,
        FailureState.UNKNOWN,
        FailureState.INFEASIBLE,
        FailureState.SEARCH_LIMIT_REACHED,
        FailureState.BLOCKED,
    }
    assert approach.record.outcome != FailureState.OK or approach.result[
        "approach_plan"
    ].feasible_candidate_ids


# ----------------------------------------------------------------------
# Test G: real scene -> composer -> validator -> existing execution plan
# ----------------------------------------------------------------------


@pytest.mark.skipif(not EVIDENCE_AVAILABLE, reason="measured north-strip evidence absent")
def test_real_scene_reaches_existing_execution_plan_without_motion(tmp_path):
    registry = build_default_registry()
    search_inputs = load_search_inputs()
    bay = load_north_strip_bay_geometry(search_inputs, task_id="cap13")
    entry_plan = derive_north_strip_entry_plan(search_inputs, task_id="cap13")
    facts = scene_facts_from_production(
        search_inputs, bay, entry_plan, scene_id="measured-north-strip", aisle_width_m=3.0
    )
    composition = SkillComposer().compose(
        CompositionRequest(task=TASK, scene=facts), registry
    )
    assert composition.graph is not None
    validation = _validate(registry, composition)

    plan = ExistingExecutionPlanAdapter().build(
        composition.graph,
        validation,
        registry,
        session_id="sess-cap13-real",
        expected_context_revision=2,
        motion_targets={
            "align_vehicle": (0.0, 0.0, 0.0),
            "enter_bay": (0.0, 0.0, 0.0),
        },
    )
    assert plan.session_id == "sess-cap13-real"
    assert plan.kernel_authorization_granted is False
    for stage in plan.stages:
        if stage.requires_kernel_authorization:
            assert stage.kernel_capability == "parking.move"
    for request in plan.kernel_requests:
        assert request.request.capability_id == "parking.move"
        assert request.request.session_id == "sess-cap13-real"
        assert request.request.expected_context_revision == 2
        assert request.authorized is False
    assert any("single-use permit" in gap for gap in plan.integration_gaps)

    # Non-motion integration: one real compute skill ran in this scene.
    runner = SkillGraphRunner(registry)
    invocation = runner.invoke_node(
        composition.graph,
        "derive_entry_geometry",
        {"scene": {"bay_geometry": bay, "search_inputs": search_inputs}},
    )
    assert isinstance(invocation.result["entry_plan"], EntryPlan)

    episode = SkillGraphEpisode.from_artifacts(
        composition, validation, session_id="sess-cap13-real"
    )
    target = tmp_path / "skill_episode.json"
    episode.write(target)
    payload = json.loads(target.read_text(encoding="utf-8"))
    assert payload["graph_id"] == composition.graph.graph_id
    assert payload["graph"]["nodes"]
    assert payload["session_id"] == "sess-cap13-real"
    assert payload["parking_completed"] is False
    assert payload["facts"] == dict(composition.facts)
    metadata = episode.to_episode_metadata()
    assert metadata["source_session_id"] == "sess-cap13-real"
    assert metadata["graph_ref"]["graph_sha256"] == episode.graph_sha256
    assert metadata["execution"]["task_outcome"] == "UNKNOWN"
