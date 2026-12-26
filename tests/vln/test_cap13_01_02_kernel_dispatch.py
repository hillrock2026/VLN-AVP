"""CAP-13-01-02: Graph → existing Agent-Kernel session dispatch, resume safety
and production-stage wiring. Offline tests: no CARLA, no vehicle motion."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping, Optional

import pytest

from vln.intent.agent_intent import AgentIntent, Target
from vln.ipc.errors import UncertainOutcomeError
from vln.ipc.envelope import Response
from vln.skills import (
    CompositionRequest,
    FailureState,
    ParkingTaskSpec,
    PortSpec,
    SceneFacts,
    SkillComposer,
    SkillContract,
    SkillGraph,
    SkillGraphValidator,
    SkillMode,
    SkillNode,
    SkillRegistry,
    SkillStatus,
    InputBinding,
    TaskConstraints,
)
from vln.skills.kernel_dispatch import (
    KernelAuthorizationStatus,
    KernelMotionDelegate,
    KernelSessionLink,
    MotionLedger,
    MotionOutcome,
    classify_kernel_outcome,
)
from vln.skills.production_stages import (
    MEASURED_TARGET_GEOMETRY,
    attach_stage_executors,
    build_production_registry,
    resolve_measured_alignment_target,
)
from vln.skills.session_runtime import (
    GraphSessionRunner,
    GraphSessionStatus,
    GraphRunState,
    NodeState,
    RecoveryBudget,
)


# ----------------------------------------------------------------------
# Test doubles
# ----------------------------------------------------------------------


@dataclass
class FakeBridge:
    """Mimics CarlaExecutionBridge's permit/transaction surface."""

    permits: dict = field(default_factory=dict)
    transactions: dict = field(default_factory=dict)
    refuse_duplicate: bool = True

    def register_permit(self, *, request_id, intent_id, target, payload, context=None):
        if self.refuse_duplicate and request_id in self.permits:
            raise RuntimeError(f"permit already registered for {request_id!r}")
        self.permits[request_id] = {
            "intent_id": intent_id,
            "target": target,
            "payload": payload,
        }
        return {"request_id": request_id}

    def get_transaction(self, request_id):
        return self.transactions.get(request_id)


class FakeHostClient:
    """Returns canned responses and records every request it was asked to send.

    ``session.get`` is served from ``session_context`` (the Kernel-side record of
    what was executed); every other capability consumes the queued responses.
    """

    def __init__(self, responses=None, raise_on=None, session_context=None):
        self.responses = list(responses or [])
        self.raise_on = raise_on or {}
        self.sent = []
        self.session_context = {"history": []} if session_context is None else session_context
        self.revision = 0

    def send(self, request):
        self.sent.append(request)
        if request.capability_id == "session.get":
            return _response(
                request.request_id,
                output={
                    "session_id": "sess-1",
                    "context_revision": self.revision,
                    "context": self.session_context,
                },
                session_revision=self.revision,
            )
        error = self.raise_on.get(request.capability_id)
        if error is not None:
            raise error
        if self.responses:
            item = self.responses.pop(0)
            if isinstance(item, Exception):
                raise item
            if callable(item):
                return item(request)
            return item
        return _response(request.request_id, session_revision=self.revision)

    @property
    def capability_ids(self):
        return [request.capability_id for request in self.sent]


def _response(
    request_id: str,
    *,
    accepted: bool = True,
    submission_status: str = "completed",
    observation_status: str = "success",
    execution_status: Optional[str] = "completed",
    output: Optional[Mapping[str, Any]] = None,
    error: Optional[Mapping[str, str]] = None,
    session_id: str = "sess-1",
    session_revision: int = 1,
):
    return Response(
        request_id=request_id,
        host_kind="kernel",
        accepted=accepted,
        submission_status=submission_status,
        observation_status=observation_status,
        execution_status=execution_status,
        output=None if output is None else json.dumps(output),
        error=error,
        session_id=session_id,
        session_state="READY",
        context_revision=session_revision,
    )


def _transaction(
    status="completed", *, authorized=True, started=True, finished=True, reason=None
):
    return {
        "index": 1,
        "request_id": "req-1",
        "authorized": authorized,
        "handler_started": started,
        "handler_finished": finished,
        "status": status,
        "reason": "executed" if reason is None else reason,
        "vehicle": {
            "status": status,
            "pre_state": {"x": 0.0, "y": 0.0, "speed": 0.0},
            "post_state": {"x": 1.0, "y": 0.0, "speed": 0.0},
            "stopped": True,
            "stop_reason": "target_reached",
            "moved_m": 1.0,
        },
    }


def _intent(intent_id="intent-1"):
    return AgentIntent(intent_id=intent_id, target=Target(x=1.0, y=2.0, heading=0.5))


def _carla_output():
    return {
        "output_version": "2",
        "status": "carla_completed",
        "execution_mode": "carla",
        "action": "parking.move",
        "vehicle": {"stopped": True, "moved_m": 1.0, "stop_reason": "target_reached"},
    }


# ----------------------------------------------------------------------
# Outcome classification (Kernel + bridge evidence)
# ----------------------------------------------------------------------


def test_authorization_and_submission_are_never_treated_as_execution():
    denied = _response(
        "req-1", accepted=False, submission_status="rejected", execution_status=None
    )
    outcome, auth, reason = classify_kernel_outcome(
        response=denied, transaction=None, output=None
    )
    assert outcome == MotionOutcome.DENIED
    assert auth == KernelAuthorizationStatus.DENIED
    assert reason


def test_context_revision_mismatch_is_denied_before_execution():
    response = _response(
        "req-1",
        accepted=False,
        submission_status="rejected",
        execution_status=None,
        error={"code": "context-revision-mismatch", "message": "stale"},
    )
    outcome, auth, _ = classify_kernel_outcome(
        response=response, transaction=None, output=None
    )
    assert outcome == MotionOutcome.DENIED
    assert auth == KernelAuthorizationStatus.DENIED


def test_completed_requires_bridge_and_kernel_agreement():
    response = _response("req-1", output=_carla_output())
    outcome, auth, reason = classify_kernel_outcome(
        response=response, transaction=_transaction("completed"), output=_carla_output()
    )
    assert outcome == MotionOutcome.COMPLETED
    assert auth == KernelAuthorizationStatus.GRANTED
    assert reason is None


def test_bridge_stop_is_safe_stop_not_completion():
    response = _response(
        "req-1",
        submission_status="failed",
        observation_status="failure",
        execution_status="failed",
        error={"code": "capability-invocation-failed", "message": "stopped"},
    )
    outcome, _, _ = classify_kernel_outcome(
        response=response,
        transaction=_transaction("stopped"),
        output=None,
    )
    assert outcome == MotionOutcome.SAFE_STOP


def test_moved_but_unconfirmed_by_kernel_stays_unknown():
    response = _response(
        "req-1",
        observation_status="failure",
        execution_status="failed",
        error={"code": "context-update-failed", "message": "boom"},
    )
    outcome, _, reason = classify_kernel_outcome(
        response=response, transaction=_transaction("completed"), output=None
    )
    assert outcome == MotionOutcome.UNKNOWN
    assert "never" in reason or "did not confirm" in reason


def test_handler_started_without_finish_is_unknown():
    response = _response("req-1", output=_carla_output())
    outcome, _, _ = classify_kernel_outcome(
        response=response,
        transaction=_transaction("completed", finished=False),
        output=_carla_output(),
    )
    assert outcome == MotionOutcome.UNKNOWN


def test_unauthorized_bridge_request_is_denied():
    response = _response(
        "req-1",
        submission_status="failed",
        observation_status="failure",
        execution_status="failed",
        error={"code": "capability-invocation-failed", "message": "no_execution_permit"},
    )
    outcome, auth, reason = classify_kernel_outcome(
        response=response,
        transaction=_transaction(
            "rejected", authorized=False, reason="no_execution_permit"
        ),
        output=None,
    )
    assert outcome == MotionOutcome.DENIED
    assert auth == KernelAuthorizationStatus.DENIED
    assert "no_execution_permit" in (reason or "")


# ----------------------------------------------------------------------
# Dispatch through one existing session
# ----------------------------------------------------------------------


def _link(
    responses=None, *, bridge=None, raise_on=None, ledger_path=None, session_context=None
):
    bridge = bridge if bridge is not None else FakeBridge()
    host = FakeHostClient(
        responses=responses, raise_on=raise_on, session_context=session_context
    )
    ledger = MotionLedger(ledger_path)
    return (
        KernelSessionLink(
            host,
            session_id="sess-1",
            task_id="cap13-01-02",
            bridge=bridge,
            context_revision=0,
            ledger=ledger,
        ),
        host,
        bridge,
    )


def test_dispatch_uses_existing_session_and_revision_and_records_evidence():
    link, host, bridge = _link([_response("sg-move", output=_carla_output(), session_revision=3)])
    bridge.transactions["sg-move"] = _transaction("completed")
    result = link.dispatch_motion(
        node_id="move", skill_id="vln.motion.entry", intent=_intent()
    )
    assert result.outcome == MotionOutcome.COMPLETED
    assert result.session_id == "sess-1"
    request = next(
        item for item in host.sent if item.capability_id == "parking.move"
    )
    assert request.capability_id == "parking.move"
    assert request.session_id == "sess-1"
    assert request.expected_context_revision == 0
    assert link.context_revision == 3
    assert result.actual_state_reference == "bridge_transaction#1"
    assert result.kernel_authorization_status == KernelAuthorizationStatus.GRANTED
    # the session link never creates or closes a session
    assert set(host.capability_ids) == {"parking.move", "session.get"}
    assert host.capability_ids.count("parking.move") == 1


def test_replayed_request_id_is_never_submitted_twice():
    link, host, bridge = _link([_response("sg-move", output=_carla_output())])
    bridge.transactions["sg-move"] = _transaction("completed")
    first = link.dispatch_motion(node_id="move", skill_id="vln.motion.entry", intent=_intent())
    second = link.dispatch_motion(node_id="move", skill_id="vln.motion.entry", intent=_intent())
    assert first.outcome == MotionOutcome.COMPLETED
    assert second.outcome == MotionOutcome.COMPLETED
    assert host.capability_ids.count("parking.move") == 1
    assert second.redispatched is False


def test_unconfirmed_dispatch_is_resolved_from_kernel_history_not_resubmitted():
    link, host, bridge = _link([UncertainOutcomeError("host vanished")])
    first = link.dispatch_motion(node_id="move", skill_id="vln.motion.entry", intent=_intent())
    assert first.outcome == MotionOutcome.UNKNOWN
    assert host.capability_ids.count("parking.move") == 1

    # the Kernel later records the execution in its own session context
    host.session_context = {
        "history": [
            {
                "kind": "execution",
                "request_id": "sg-move",
                "status": "completed",
                "moved_m": 1.25,
                "stop_reason": "target_reached",
            }
        ]
    }
    second = link.dispatch_motion(node_id="move", skill_id="vln.motion.entry", intent=_intent())
    assert second.verified_via_session_history is True
    assert second.outcome == MotionOutcome.COMPLETED
    assert second.moved_m == 1.25
    # the motion was never submitted a second time
    assert host.capability_ids.count("parking.move") == 1


def test_unconfirmed_dispatch_without_kernel_evidence_stays_unknown():
    link, host, bridge = _link([UncertainOutcomeError("host vanished")])
    first = link.dispatch_motion(node_id="move", skill_id="vln.motion.entry", intent=_intent())
    second = link.dispatch_motion(node_id="move", skill_id="vln.motion.entry", intent=_intent())
    assert first.outcome == MotionOutcome.UNKNOWN
    assert second.outcome == MotionOutcome.UNKNOWN
    assert second.failure_reason
    assert host.capability_ids.count("parking.move") == 1


def test_existing_permit_for_request_id_is_not_consumed():
    link, host, bridge = _link([_response("sg-move", output=_carla_output())])
    bridge.register_permit(
        request_id="sg-move", intent_id="other", target={"x": 0, "y": 0, "heading": 0}, payload="{}"
    )
    result = link.dispatch_motion(node_id="move", skill_id="vln.motion.entry", intent=_intent())
    assert result.outcome == MotionOutcome.UNKNOWN
    assert "parking.move" not in host.capability_ids
    assert bridge.permits["sg-move"]["intent_id"] == "other"


def test_dispatch_requires_session_and_revision():
    link, host, bridge = _link([])
    link.context_revision = None
    with pytest.raises(Exception):
        link.dispatch_motion(node_id="move", skill_id="vln.motion.entry", intent=_intent())
    assert "parking.move" not in host.capability_ids


def test_ledger_persists_across_instances(tmp_path):
    path = tmp_path / "ledger.json"
    link, host, bridge = _link(
        [_response("sg-move", output=_carla_output())], ledger_path=path
    )
    bridge.transactions["sg-move"] = _transaction("completed")
    link.dispatch_motion(node_id="move", skill_id="vln.motion.entry", intent=_intent())
    assert path.is_file()

    resumed_link, resumed_host, resumed_bridge = _link([], ledger_path=path)
    result = resumed_link.dispatch_motion(
        node_id="move", skill_id="vln.motion.entry", intent=_intent()
    )
    assert result.outcome == MotionOutcome.COMPLETED
    assert resumed_host.sent == []


# ----------------------------------------------------------------------
# Motion delegates and production-stage wiring
# ----------------------------------------------------------------------


def test_motion_contract_refuses_a_plain_callable():
    with pytest.raises(ValueError):
        SkillContract(
            skill_id="vln.motion.test",
            name="test motion",
            version="1.0.0",
            description="test",
            input_schema=(PortSpec("value", "number"),),
            output_schema=(PortSpec("motion_result", "object"),),
            execution_mode=SkillMode.MOTION,
            implementation_reference="vln.carla.kernel_bridge:CarlaExecutionBridge.register_permit",
            implementation=lambda inputs: {"outcome": "OK"},
            status=SkillStatus.DELEGATED,
            kernel_capability="parking.move",
        )


def test_production_motion_skills_are_unavailable_until_a_delegate_is_attached():
    registry = build_production_registry()
    for skill_id in (
        "vln.motion.approach",
        "vln.motion.alignment",
        "vln.motion.entry",
        "vln.motion.refinement",
    ):
        assert registry.get(skill_id).status == SkillStatus.UNAVAILABLE
        assert registry.get(skill_id).kernel_capability == "parking.move"

    with pytest.raises(TypeError):
        attach_stage_executors(
            registry, {"vln.motion.entry": lambda inputs: {"outcome": "OK"}}
        )

    link, _, _ = _link([])
    attach_stage_executors(
        registry,
        {
            "vln.motion.entry": KernelMotionDelegate(
                link, lambda inputs: {"outcome": "OK"}, stage_name="entry"
            )
        },
    )
    contract = registry.get("vln.motion.entry")
    assert contract.status == SkillStatus.DELEGATED
    assert isinstance(contract.implementation, KernelMotionDelegate)


def test_measured_target_geometry_lookup_is_identity_keyed():
    assert MEASURED_TARGET_GEOMETRY
    known = next(iter(MEASURED_TARGET_GEOMETRY))
    target = resolve_measured_alignment_target(
        known[0], known[1], task_id="cap13-01-02"
    )
    assert target is not None
    assert resolve_measured_alignment_target(
        "bay_that_was_never_measured", "park_slot", task_id="cap13-01-02"
    ) is None


def test_attached_delegated_stages_are_not_reported_as_integration_gaps():
    from vln.skills.execution import ExistingExecutionPlanAdapter

    registry = build_production_registry()
    composition = SkillComposer().compose(
        CompositionRequest(
            task=ParkingTaskSpec(
                task_id="cap13-01-02", target_id="t", slot_node_id="s", instruction="park"
            ),
            scene=SceneFacts(
                scene_id="live-session",
                target_identity_verified=False,
                occupancy_grid_available=False,
                measured_bay_geometry_available=False,
                obstacle_count=1,
                facts={"carla_session": "SATISFIED"},
            ),
            constraints=TaskConstraints(require_refinement=True),
        ),
        registry,
    )
    # before attaching: motion skills are unavailable, so validation fails
    before = SkillGraphValidator(
        registry, context_types=composition.context_types, facts=composition.facts
    ).validate(composition.graph)
    assert not before.ok

    link, _, _ = _link([])
    executors = {}
    for skill_id in composition.selected_skills.values():
        contract = registry.get(skill_id)
        if contract.execution_mode == SkillMode.MOTION:
            executors[skill_id] = KernelMotionDelegate(
                link, lambda inputs: {"outcome": "OK"}, stage_name=skill_id
            )
        else:
            executors[skill_id] = lambda inputs: {"outcome": "OK"}
    attach_stage_executors(registry, executors)

    after = SkillGraphValidator(
        registry, context_types=composition.context_types, facts=composition.facts
    ).validate(composition.graph)
    assert after.ok and after.execution_ready
    plan = ExistingExecutionPlanAdapter().build(
        composition.graph, after, registry, session_id="sess-1", expected_context_revision=0
    )
    assert plan.ready_for_session is True
    assert plan.kernel_authorization_granted is False
    statuses = {stage.node_id: stage.status for stage in plan.stages}
    assert statuses["bind_target"] == "delegated_stage"
    assert statuses["enter_bay"] == "delegated_kernel"
    assert plan.integration_gaps


def test_live_graph_composes_from_the_production_registry():
    registry = build_production_registry()
    composition = SkillComposer().compose(
        CompositionRequest(
            task=ParkingTaskSpec(
                task_id="cap13-01-02",
                target_id="target",
                slot_node_id="slot",
                instruction="park",
            ),
            scene=SceneFacts(
                scene_id="live-session",
                target_identity_verified=False,
                occupancy_grid_available=False,
                measured_bay_geometry_available=False,
                obstacle_count=1,
                facts={"carla_session": "SATISFIED"},
            ),
            constraints=TaskConstraints(require_refinement=True),
        ),
        registry,
    )
    assert composition.graph is not None
    node_ids = composition.graph.node_ids
    assert node_ids[:4] == (
        "understand_task",
        "bind_target",
        "plan_approach",
        "execute_approach",
    )
    assert composition.selected_skills["plan_approach"] == "vln.approach.endpoint_plan"
    assert composition.selected_skills["bind_target"] == "vln.binding.scene"
    # the graph is not executable before the session attaches real executors
    validation = SkillGraphValidator(
        registry, context_types=composition.context_types, facts=composition.facts
    ).validate(composition.graph)
    assert not validation.ok
    assert "SKILL_UNAVAILABLE" in validation.error_codes()


# ----------------------------------------------------------------------
# Graph session runner: statuses, resume and bounded recovery
# ----------------------------------------------------------------------


def _compute_contract(skill_id, implementation, *, outputs=("value",), mode=SkillMode.COMPUTE):
    return SkillContract(
        skill_id=skill_id,
        name=skill_id,
        version="1.0.0",
        description="test skill",
        input_schema=(PortSpec("value", "number", required=False),),
        output_schema=tuple(PortSpec(name, "number") for name in outputs),
        failure_states=frozenset(
            {
                FailureState.OK,
                FailureState.UNKNOWN,
                FailureState.SAFE_STOP,
                FailureState.SEARCH_LIMIT_REACHED,
                FailureState.INVALID_INPUT,
                FailureState.EXECUTION_FAILED,
            }
        ),
        execution_mode=mode,
        implementation_reference="vln.skills.builtin:skill_entry_geometry",
        implementation=implementation,
        status=SkillStatus.IMPLEMENTED,
    )


def _validation_for(registry, graph):
    return SkillGraphValidator(
        registry,
        require_completion_gate=False,
        facts={"vehicle_stopped": "SATISFIED"},
    ).validate(graph)


def test_runner_completes_nodes_and_reports_gate_authority_only():
    calls = {"a": 0}

    def skill_a(inputs):
        calls["a"] += 1
        return {"outcome": FailureState.OK, "value": 1}

    registry = SkillRegistry()
    registry.register(_compute_contract("vln.test.a", skill_a))
    node = SkillNode(
        node_id="a",
        skill_id="vln.test.a",
        skill_version="1.0.0",
        inputs=(InputBinding.literal("value", 1),),
    )
    graph = SkillGraph(
        graph_id="g1", task_id="t", scene_id="s", nodes=(node,), terminal_node_ids=("a",)
    )
    state = GraphSessionRunner(registry).run(graph, _validation_for(registry, graph), {})
    assert state.status == GraphSessionStatus.COMPLETED
    assert state.node("a").state == NodeState.COMPLETED
    assert calls["a"] == 1
    # no completion gate in this graph, so no completion may be claimed
    assert state.parking_completed is False
    assert state.task_outcome == "UNKNOWN"


def test_resume_does_not_re_execute_completed_nodes(tmp_path):
    calls = {"a": 0, "b": 0}

    def skill_a(inputs):
        calls["a"] += 1
        return {"outcome": FailureState.OK, "value": 1}

    def skill_b(inputs):
        calls["b"] += 1
        return {"outcome": FailureState.OK, "value": 2}

    registry = SkillRegistry()
    registry.register(_compute_contract("vln.test.a", skill_a))
    registry.register(_compute_contract("vln.test.b", skill_b))
    nodes = (
        SkillNode(
            node_id="a",
            skill_id="vln.test.a",
            skill_version="1.0.0",
            inputs=(InputBinding.literal("value", 1),),
        ),
        SkillNode(
            node_id="b",
            skill_id="vln.test.b",
            skill_version="1.0.0",
            inputs=(InputBinding.from_node("value", "a", "value"),),
            depends_on=("a",),
        ),
    )
    graph = SkillGraph(
        graph_id="g2", task_id="t", scene_id="s", nodes=nodes, terminal_node_ids=("b",)
    )
    validation = _validation_for(registry, graph)
    state_path = tmp_path / "graph_run_state.json"
    runner = GraphSessionRunner(registry, state_path=state_path)
    first = runner.run(graph, validation, {})
    assert first.status == GraphSessionStatus.COMPLETED
    assert (calls["a"], calls["b"]) == (1, 1)
    assert state_path.is_file()

    resumed = GraphSessionRunner(registry).run(
        graph, validation, {}, prior_state=GraphRunState.read(state_path)
    )
    assert resumed.status == GraphSessionStatus.COMPLETED
    assert (calls["a"], calls["b"]) == (1, 1), "completed nodes must not run twice"


def test_interrupted_motion_is_verified_against_the_kernel_not_repeated():
    link, host, bridge = _link(
        [],
        session_context={
            "history": [{"request_id": "req-motion", "status": "completed", "moved_m": 0.5}]
        },
    )
    host.revision = 7
    calls = {"stage": 0}

    def stage(inputs):
        calls["stage"] += 1
        return {"outcome": FailureState.OK, "motion_result": {}}

    registry = build_production_registry()
    attach_stage_executors(
        registry,
        {"vln.motion.entry": KernelMotionDelegate(link, stage, stage_name="entry")},
    )
    graph = _single_motion_graph(registry)
    validation = _validation_for(registry, graph)

    prior = GraphRunState(
        graph_id=graph.graph_id,
        graph_revision=graph.fingerprint(),
        session_id="sess-1",
        context_revision=0,
        status=GraphSessionStatus.UNKNOWN,
        task_outcome="UNKNOWN",
        parking_completed=False,
        nodes={},
    )
    from vln.skills.session_runtime import NodeExecution

    prior.nodes["move"] = NodeExecution(
        node_id="move",
        skill_id="vln.motion.entry",
        execution_mode=SkillMode.MOTION,
        state=NodeState.WAITING_KERNEL,
        kernel={"request_id": "req-motion"},
    )
    state = GraphSessionRunner(registry, link=link).run(
        graph, validation, {"run": {"session_context": {}}}, prior_state=prior
    )
    assert calls["stage"] == 0, "an interrupted motion must never be re-executed blindly"
    assert state.node("move").state == NodeState.COMPLETED
    assert state.node("move").kernel["verified_via_session_history"] is True
    assert [request.capability_id for request in host.sent] == ["session.get"]


def test_interrupted_motion_without_kernel_evidence_stays_unknown():
    link, host, bridge = _link([], session_context={"history": []})
    host.revision = 2
    registry = build_production_registry()
    attach_stage_executors(
        registry,
        {
            "vln.motion.entry": KernelMotionDelegate(
                link, lambda inputs: {"outcome": "OK", "motion_result": {}}, stage_name="entry"
            )
        },
    )
    graph = _single_motion_graph(registry)
    validation = _validation_for(registry, graph)
    from vln.skills.session_runtime import NodeExecution

    prior = GraphRunState(
        graph_id=graph.graph_id,
        graph_revision=graph.fingerprint(),
        session_id="sess-1",
        context_revision=0,
        status=GraphSessionStatus.UNKNOWN,
        task_outcome="UNKNOWN",
        parking_completed=False,
        nodes={
            "move": NodeExecution(
                node_id="move",
                skill_id="vln.motion.entry",
                execution_mode=SkillMode.MOTION,
                state=NodeState.WAITING_KERNEL,
                kernel={"request_id": "req-motion"},
            )
        },
    )
    state = GraphSessionRunner(registry, link=link).run(
        graph, validation, {"run": {"session_context": {}}}, prior_state=prior
    )
    assert state.status == GraphSessionStatus.UNKNOWN
    assert state.node("move").state == NodeState.UNKNOWN
    assert state.parking_completed is False


def _single_motion_graph(registry):
    """A minimal valid graph: one compute node then one delegated motion node."""

    if registry.try_get("vln.test.prep") is None:
        registry.register(
            _compute_contract(
                "vln.test.prep", lambda inputs: {"outcome": "OK", "value": 1}
            )
        )
    contract = registry.get("vln.motion.entry")
    prep = SkillNode(
        node_id="prep",
        skill_id="vln.test.prep",
        skill_version="1.0.0",
        inputs=(InputBinding.literal("value", 1),),
    )
    move = SkillNode(
        node_id="move",
        skill_id=contract.skill_id,
        skill_version=contract.version,
        inputs=tuple(
            InputBinding.from_context(port.name, "run.session_context")
            for port in contract.input_schema
        ),
        depends_on=("prep",),
    )
    return SkillGraph(
        graph_id="g-motion",
        task_id="t",
        scene_id="s",
        nodes=(prep, move),
        terminal_node_ids=("move",),
    )


def test_unknown_evidence_triggers_bounded_reobserve_then_safe_stop():
    attempts = {"node": 0, "reobserve": 0}

    def failing(inputs):
        attempts["node"] += 1
        return {"outcome": FailureState.UNKNOWN, "failure_reason": "observation stale"}

    def reobserve(inputs):
        attempts["reobserve"] += 1
        return {"outcome": FailureState.OK, "observation": {"views": 2}}

    registry = SkillRegistry()
    registry.register(_compute_contract("vln.test.unknown", failing))
    registry.register(
        SkillContract(
            skill_id="vln.test.reobserve",
            name="reobserve",
            version="1.0.0",
            description="test re-observation",
            input_schema=(PortSpec("value", "number", required=False),),
            output_schema=(PortSpec("observation", "object"),),
            failure_states=frozenset(
                {FailureState.OK, FailureState.UNKNOWN, FailureState.INVALID_INPUT, FailureState.EXECUTION_FAILED}
            ),
            execution_mode=SkillMode.OBSERVE,
            implementation_reference="vln.skills.builtin:skill_entry_geometry",
            implementation=reobserve,
            status=SkillStatus.IMPLEMENTED,
        )
    )
    from vln.skills.graph import ConditionalBranch

    nodes = (
        SkillNode(
            node_id="a",
            skill_id="vln.test.unknown",
            skill_version="1.0.0",
            branches=(
                ConditionalBranch(
                    on_failure=FailureState.UNKNOWN,
                    action="reobserve",
                    target_node_id="reobserve",
                ),
            ),
        ),
        SkillNode(
            node_id="reobserve",
            skill_id="vln.test.reobserve",
            skill_version="1.0.0",
        ),
    )
    graph = SkillGraph(
        graph_id="g3", task_id="t", scene_id="s", nodes=nodes, terminal_node_ids=("a",)
    )
    validation = _validation_for(registry, graph)
    state = GraphSessionRunner(registry, budget=RecoveryBudget(max_reobserve=1)).run(
        graph, validation, {}
    )
    assert attempts["reobserve"] == 1
    assert state.node("a").state == NodeState.UNKNOWN
    assert state.status == GraphSessionStatus.UNKNOWN
    assert len(state.recovery_events) == 1
    assert state.recovery_events[0]["kind"] == "reobserve"


def test_branch_sink_is_not_executed_eagerly():
    """A recovery sink must run only when a branch targets it."""

    calls = {"main": 0, "sink": 0}

    def main_skill(inputs):
        calls["main"] += 1
        return {"outcome": FailureState.OK, "value": 1}

    def sink_skill(inputs):
        calls["sink"] += 1
        return {"outcome": FailureState.OK, "observation": {}}

    registry = SkillRegistry()
    registry.register(_compute_contract("vln.test.main", main_skill))
    registry.register(
        SkillContract(
            skill_id="vln.test.sink",
            name="sink",
            version="1.0.0",
            description="recovery sink",
            input_schema=(PortSpec("value", "number", required=False),),
            output_schema=(PortSpec("observation", "object"),),
            failure_states=frozenset(
                {FailureState.OK, FailureState.UNKNOWN, FailureState.INVALID_INPUT, FailureState.EXECUTION_FAILED}
            ),
            execution_mode=SkillMode.OBSERVE,
            implementation_reference="vln.skills.builtin:skill_entry_geometry",
            implementation=sink_skill,
            status=SkillStatus.IMPLEMENTED,
        )
    )
    from vln.skills.graph import ConditionalBranch

    nodes = (
        # the sink sorts first alphabetically: eager execution would run it
        SkillNode(node_id="aaa_sink", skill_id="vln.test.sink", skill_version="1.0.0"),
        SkillNode(
            node_id="main",
            skill_id="vln.test.main",
            skill_version="1.0.0",
            inputs=(InputBinding.literal("value", 1),),
            branches=(
                ConditionalBranch(
                    on_failure=FailureState.UNKNOWN,
                    action="reobserve",
                    target_node_id="aaa_sink",
                ),
            ),
        ),
    )
    graph = SkillGraph(
        graph_id="g-sink",
        task_id="t",
        scene_id="s",
        nodes=nodes,
        terminal_node_ids=("main",),
    )
    state = GraphSessionRunner(registry).run(graph, _validation_for(registry, graph), {})
    assert calls == {"main": 1, "sink": 0}
    assert state.node("aaa_sink").state == NodeState.SKIPPED
    assert state.node("main").state == NodeState.COMPLETED
    assert state.status == GraphSessionStatus.COMPLETED


def test_safe_stop_never_reports_completion():
    def stopper(inputs):
        return {"outcome": FailureState.SAFE_STOP, "failure_reason": "safety gate blocked"}

    registry = SkillRegistry()
    registry.register(_compute_contract("vln.test.stop", stopper))
    graph = SkillGraph(
        graph_id="g4",
        task_id="t",
        scene_id="s",
        nodes=(SkillNode(node_id="a", skill_id="vln.test.stop", skill_version="1.0.0"),),
        terminal_node_ids=("a",),
    )
    state = GraphSessionRunner(registry).run(graph, _validation_for(registry, graph), {})
    assert state.status == GraphSessionStatus.SAFE_STOP
    assert state.node("a").state == NodeState.SAFE_STOP
    assert state.task_outcome == "SAFE_STOP"
    assert state.parking_completed is False


def test_declared_skill_blocks_instead_of_pretending_to_run():
    registry = SkillRegistry()
    registry.register(
        SkillContract(
            skill_id="vln.test.declared",
            name="declared",
            version="1.0.0",
            description="declared only",
            input_schema=(PortSpec("value", "number", required=False),),
            output_schema=(PortSpec("value", "number"),),
            execution_mode=SkillMode.COMPUTE,
            implementation_reference="vln.nav.target_binding:resolve_target_binding",
            status=SkillStatus.DECLARED,
        )
    )
    graph = SkillGraph(
        graph_id="g5",
        task_id="t",
        scene_id="s",
        nodes=(SkillNode(node_id="a", skill_id="vln.test.declared", skill_version="1.0.0"),),
        terminal_node_ids=("a",),
    )
    state = GraphSessionRunner(registry).run(graph, _validation_for(registry, graph), {})
    assert state.status == GraphSessionStatus.BLOCKED
    assert state.node("a").state == NodeState.BLOCKED
    assert "declared" in (state.node("a").failure_reason or "")
