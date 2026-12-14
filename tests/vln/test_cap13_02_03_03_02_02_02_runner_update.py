"""CAP-13-02-03-03-02-02-02: production Runner integration of graph updates.

Two layers are exercised offline (no CARLA, no model, no vehicle motion):

* the production replan function: runtime evidence -> derived bundle ->
  composition -> validation -> bundle-derived signatures -> graph update;
* the session runner main loop: INHERIT/RESET application, reset motion
  re-authorization, same-session continuation, fail-closed rejection.

Kernel interactions use a fake host client; every response is canned and no
Agent-Kernel process is started.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Optional

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.runtime_occupancy import ObservationView, snapshot_from_cell_grid
from vln.ipc.envelope import Response
from vln.skills.composer import ParkingTaskSpec, TaskConstraints
from vln.skills.contract import (
    FailureState,
    PortSpec,
    SkillContract,
    SkillMode,
    SkillStatus,
)
from vln.skills.graph import InputBinding, SkillGraph, SkillNode
from vln.skills.graph_update import TargetIdentity, UpdateSignature, update_graph_state
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.production_stages import (
    MeasuredTargetEvidence,
    RuntimeObservationEvidence,
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.registry import SkillRegistry
from vln.skills.runtime_replan import (
    replan_after_runtime_observation,
    runtime_replan_request,
)
from vln.skills.scene_pipeline import (
    compose_scene_graph,
    derive_scene_target_bundle,
)
from vln.skills.session_runtime import (
    GraphRunState,
    GraphSessionRunner,
    GraphSessionStatus,
    GraphUpdateApplication,
    NodeExecution,
    NodeState,
)
from vln.skills.validator import SkillGraphValidator

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNNER = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"

SCENE_ID = "cap13-update-scene:w7"
TASK = ParkingTaskSpec(
    task_id="cap13-update",
    target_id="bay03",
    slot_node_id="park_slot",
    instruction="park in bay 03",
)
IDENTITY = TargetIdentity("bay03", "park_slot")

_GRID = dict(origin_x=-20.0, origin_y=-24.0, step_m=0.2, nx=160, ny=161)


# ----------------------------------------------------------------------
# Production scene evidence helpers
# ----------------------------------------------------------------------


def _measured_target():
    return bay03_alignment_target(task_id=TASK.task_id)


def _baseline_bundle():
    return derive_scene_target_bundle(
        SCENE_ID,
        MeasuredTargetEvidence(
            target=_measured_target(),
            obstacle_count=0,
            occupancy_grid_available=False,
            source="tests:measured_alignment_target",
        ),
        target_identity_verified=False,
        extra_facts={"carla_session": "SATISFIED"},
    )


def _grid(status: str, *, nx: int = _GRID["nx"], ny: int = _GRID["ny"]) -> CellGrid:
    return CellGrid(
        origin_x=_GRID["origin_x"],
        origin_y=_GRID["origin_y"],
        step_m=_GRID["step_m"],
        nx=nx,
        ny=ny,
        statuses=(status,) * (nx * ny),
    )


def _runtime_evidence(
    grid: CellGrid,
    *,
    bound_bay_id: str = "bay03",
    bound_slot_node_id: str = "park_slot",
) -> RuntimeObservationEvidence:
    snapshot = snapshot_from_cell_grid(
        grid,
        scene_id=SCENE_ID,
        view=ObservationView(
            observation_id="obs-update-1",
            source="test",
            timestamp_utc="2026-11-18T15:00:00+00:00",
            coverage_bounds_m=(
                _GRID["origin_x"],
                _GRID["origin_x"] + _GRID["step_m"] * (_GRID["nx"] - 1),
                _GRID["origin_y"],
                _GRID["origin_y"] + _GRID["step_m"] * (_GRID["ny"] - 1),
            ),
            cell_count=_GRID["nx"] * _GRID["ny"],
        ),
        source_run_id="run-update-1",
        captured_at_utc="2026-11-18T15:00:00+00:00",
    )
    return RuntimeObservationEvidence(
        base=MeasuredTargetEvidence(
            target=_measured_target(),
            obstacle_count=0,
            occupancy_grid_available=True,
            source="tests:measured_alignment_target",
        ),
        snapshot=snapshot,
        bound_bay_id=bound_bay_id,
        bound_slot_node_id=bound_slot_node_id,
    )


def _attach_fake_executors(registry: SkillRegistry, graph: SkillGraph) -> None:
    link = KernelSessionLink(
        _FakeHostClient(), session_id="sess-update", context_revision=1
    )
    executors = {}
    for node in graph.nodes:
        contract = registry.get(node.skill_id)
        if contract.execution_mode == SkillMode.MOTION:
            executors[node.skill_id] = KernelMotionDelegate(
                link,
                lambda inputs: {
                    "outcome": "OK",
                    "kernel_executions": [
                        {"request_id": "req-fake", "status": "completed"}
                    ],
                },
                stage_name=node.skill_id,
            )
        else:
            executors[node.skill_id] = lambda inputs: {
                "outcome": "OK",
                "task_understanding": {"intent": "park"},
                "binding_instruction": "park in bay 03",
                "binding": {"bay_id": "bay03", "slot_node_id": "park_slot"},
                "binding_path": "binding.json",
                "approach_plan": {"status": "SELECTED"},
                "endpoint_plan_path": "plan.json",
                "motion_result": {},
                "approach_result": {},
                "approach_result_path": "approach.json",
                "verification": {},
                "verification_path": "verification.json",
                "entry_authorization": {},
                "entry_authorization_path": "authorization.json",
                "alignment_result": {},
                "alignment_result_path": "alignment.json",
                "alignment_authorization_path": "alignment-authorization.json",
                "entry_result": {},
                "entry_result_path": "entry.json",
                "after_entry_bundle": {},
                "refinement_result": {},
                "final_verification": {},
                "decision": "NOT_COMPLETED",
                "parking_completed": False,
            }
    attach_stage_executors(registry, executors)




def _state(
    graph: SkillGraph,
    registry: SkillRegistry,
    *,
    session_id: str = "sess-update",
    revision: int = 3,
) -> GraphRunState:
    nodes: dict[str, NodeExecution] = {}
    for node in graph.nodes:
        contract = registry.get(node.skill_id)
        if node.node_id == "understand_task":
            nodes[node.node_id] = NodeExecution(
                node_id=node.node_id,
                skill_id=node.skill_id,
                execution_mode=contract.execution_mode,
                state=NodeState.COMPLETED,
                outcome=FailureState.OK,
                attempts=1,
                output_summary={
                    "task_understanding": {"intent": "park"},
                    "binding_instruction": "park in bay 03",
                },
                artifact_refs=("goal_understanding/result.json",),
            )
        elif node.node_id == "bind_target":
            nodes[node.node_id] = NodeExecution(
                node_id=node.node_id,
                skill_id=node.skill_id,
                execution_mode=contract.execution_mode,
                state=NodeState.SAFE_STOP,
                outcome=FailureState.SAFE_STOP,
                failure_reason="runtime observation REPLAN",
                attempts=1,
            )
        elif node.node_id == "verify_target_occupancy":
            # A completed downstream verification whose upstream binding node
            # is being reset: it must be reset with it, never inherited.
            nodes[node.node_id] = NodeExecution(
                node_id=node.node_id,
                skill_id=node.skill_id,
                execution_mode=contract.execution_mode,
                state=NodeState.COMPLETED,
                outcome=FailureState.OK,
                attempts=1,
                output_summary={
                    "verification": {"stage": "TARGET_VERIFICATION"},
                    "verification_path": "verification.json",
                    "entry_authorization": {"decision": "ENTRY_AUTHORIZED"},
                    "entry_authorization_path": "authorization.json",
                },
                artifact_refs=("target_verification/verification.json",),
            )
    return GraphRunState(
        graph_id=graph.graph_id,
        graph_revision=graph.fingerprint(),
        session_id=session_id,
        context_revision=revision,
        status=GraphSessionStatus.SAFE_STOP,
        task_outcome="SAFE_STOP",
        parking_completed=False,
        nodes=nodes,
        started_at="2026-11-18T15:00:00+00:00",
    )


def _request(bundle, evidence, *, scene_id: str = SCENE_ID, **extra):
    request = runtime_replan_request(
        scene_id=scene_id,
        evidence=evidence,
        baseline_bundle=bundle,
        checkpoint={"decision": {"action": "REPLAN"}},
    )
    request.update(extra)
    return request


def _production_context() -> dict:
    return {
        "run": {"session_context": {"session_id": "sess-update"}},
        "task": {"task_id": TASK.task_id, "instruction": TASK.instruction},
        "scene": {"scenario": {"scenario_id": "cap13-update-scene"}},
        "vehicle": {"stopped": True},
    }


def _replan(bundle, evidence, *, state=None, request=None, registry=None, graph=None):
    registry = registry or build_production_registry()
    bundle = bundle or _baseline_bundle()
    if graph is None:
        graph = compose_scene_graph(
            bundle,
            registry,
            task=TASK,
            constraints=TaskConstraints(require_refinement=True),
        ).composition.graph
        _attach_fake_executors(registry, graph)
    state = state or _state(graph, registry)
    return replan_after_runtime_observation(
        old_graph=graph,
        old_state=state,
        registry=registry,
        context=_production_context(),
        request=request or _request(bundle, evidence),
        task=TASK,
        constraints=TaskConstraints(require_refinement=True),
        expected_identity=IDENTITY,
        session_id="sess-update",
        context_revision=3,
    )


# ----------------------------------------------------------------------
# Production replan function
# ----------------------------------------------------------------------


def test_replan_derives_bundle_validates_graph_and_inherits_only_valid_nodes():
    registry = build_production_registry()
    baseline = _baseline_bundle()
    composition = compose_scene_graph(
        baseline,
        registry,
        task=TASK,
        constraints=TaskConstraints(require_refinement=True),
    ).composition
    graph = composition.graph
    _attach_fake_executors(registry, graph)
    state = _state(graph, registry)

    outcome = _replan(
        baseline,
        _runtime_evidence(_grid(STATUS_CLEAR)),
        registry=registry,
        graph=graph,
        state=state,
    )

    assert outcome.accepted, outcome.reasons
    assert outcome.status == "UPDATED"
    assert outcome.update is not None and outcome.update.carried_state is not None
    assert outcome.validation is not None and outcome.validation.ok
    assert outcome.bundle is not None and outcome.bundle.slot is not None
    assert outcome.bundle.slot.occupancy_status == "CLEAR"

    # The new graph was composed from the runtime bundle, not hand-built.
    assert outcome.composition is not None
    assert outcome.composition.graph is not None
    assert outcome.composition.graph.scene_id == SCENE_ID

    # INHERIT/RESET decisions: the completed task node survives, the failing
    # binding node and everything downstream is reset.
    assert "understand_task" in outcome.update.inherited_node_ids
    assert "bind_target" in outcome.update.reset_node_ids
    motion_nodes = {
        node.node_id
        for node in graph.nodes
        if registry.get(node.skill_id).execution_mode == SkillMode.MOTION
    }
    assert motion_nodes
    assert motion_nodes <= set(outcome.update.reset_node_ids)
    # A completed downstream verification is reset with its reset upstream,
    # even though its own target identity did not change.
    decisions = {item.node_id: item for item in outcome.update.decisions}
    assert decisions["verify_target_occupancy"].action == "RESET"
    assert any(
        reason.startswith("upstream_reset:")
        for reason in decisions["verify_target_occupancy"].reasons
    )

    carried = outcome.update.carried_state
    assert carried.session_id == "sess-update"
    assert carried.graph_revision == outcome.composition.graph.fingerprint()
    assert any(
        event.get("event") == "runtime_replan"
        for event in carried.recovery_events
    )

    metadata = outcome.to_metadata()
    assert metadata["schema"] == "vln.skills.runtime_replan.v1"
    assert metadata["accepted"] is True
    assert metadata["old_signature"]["occupancy_digest"] == "unmeasured"
    assert metadata["new_signature"]["occupancy_digest"] != "unmeasured"
    assert metadata["inherited_node_ids"] == list(outcome.update.inherited_node_ids)
    assert metadata["reset_node_ids"] == list(outcome.update.reset_node_ids)
    assert metadata["decisions"]

    application = outcome.application
    assert application.accepted is True
    assert application.graph is outcome.composition.graph
    assert application.state is carried
    assert application.context is not None
    assert application.context["scene"]["selected_target"] is outcome.bundle.slot
    assert application.context["scene"]["scenario"] == {
        "scenario_id": "cap13-update-scene"
    }


def test_signatures_are_derived_from_bundles_not_from_the_request():
    registry = build_production_registry()
    baseline = _baseline_bundle()
    graph = compose_scene_graph(
        baseline,
        registry,
        task=TASK,
        constraints=TaskConstraints(require_refinement=True),
    ).composition.graph
    _attach_fake_executors(registry, graph)
    state = _state(graph, registry)

    forged = {
        "old_signature": UpdateSignature(
            identity=IDENTITY,
            geometry_digest="forged-old",
            occupancy_digest="forged-old",
            task_digest="forged-old",
            connector_required=False,
            target_occupancy="CLEAR",
        ).to_metadata(),
        "new_signature": UpdateSignature(
            identity=IDENTITY,
            geometry_digest="forged-new",
            occupancy_digest="forged-new",
            task_digest="forged-new",
            connector_required=False,
            target_occupancy="CLEAR",
        ).to_metadata(),
    }
    outcome = _replan(
        baseline,
        _runtime_evidence(_grid(STATUS_CLEAR)),
        registry=registry,
        graph=graph,
        state=state,
        request=_request(
            baseline, _runtime_evidence(_grid(STATUS_CLEAR)), **forged
        ),
    )
    assert outcome.accepted, outcome.reasons
    metadata = outcome.to_metadata()
    assert "forged" not in json.dumps(metadata["old_signature"])
    assert "forged" not in json.dumps(metadata["new_signature"])
    assert metadata["old_signature"]["geometry_digest"] == metadata["new_signature"][
        "geometry_digest"
    ]
    assert metadata["old_signature"]["identity"] == {
        "bay_id": "bay03",
        "slot_node_id": "park_slot",
    }


def test_target_identity_conflict_is_rejected():
    baseline = _baseline_bundle()
    # Evidence bound to another bay: the derived bundle carries a conflict and
    # no target, so nothing may be inherited or executed.
    outcome = _replan(
        baseline,
        _runtime_evidence(_grid(STATUS_CLEAR), bound_bay_id="bay11"),
    )
    assert outcome.accepted is False
    assert outcome.status == "REJECTED"
    assert any(
        "runtime_evidence_conflict" in reason for reason in outcome.reasons
    )
    # Expected identity mismatch is also a conflict, even without a bundle
    # conflict.
    registry = build_production_registry()
    graph = compose_scene_graph(
        baseline, registry, task=TASK, constraints=TaskConstraints(require_refinement=True)
    ).composition.graph
    _attach_fake_executors(registry, graph)
    mismatch = replan_after_runtime_observation(
        old_graph=graph,
        old_state=_state(graph, registry),
        registry=registry,
        context=_production_context(),
        request=_request(baseline, _runtime_evidence(_grid(STATUS_CLEAR))),
        task=TASK,
        constraints=TaskConstraints(require_refinement=True),
        expected_identity=TargetIdentity("bay11", "bay11_slot"),
        session_id="sess-update",
        context_revision=3,
    )
    assert mismatch.accepted is False
    assert any("target_identity_conflict" in reason for reason in mismatch.reasons)


def test_unmeasured_occupancy_and_baseline_scene_mismatch_are_rejected():
    unknown = _replan(_baseline_bundle(), _runtime_evidence(_grid(STATUS_UNKNOWN)))
    assert unknown.accepted is False
    assert any(
        "runtime_target_occupancy_unmeasured" in reason for reason in unknown.reasons
    )

    baseline = _baseline_bundle()
    wrong_scene = _replan(
        baseline,
        _runtime_evidence(_grid(STATUS_CLEAR)),
        request=_request(
            baseline, _runtime_evidence(_grid(STATUS_CLEAR)), scene_id="other-scene"
        ),
    )
    assert wrong_scene.accepted is False
    assert any(
        "graph_update_baseline_scene_mismatch" in reason
        for reason in wrong_scene.reasons
    )


def test_new_graph_validation_failure_is_rejected():
    registry = build_production_registry()
    baseline = _baseline_bundle()
    graph = compose_scene_graph(
        baseline, registry, task=TASK, constraints=TaskConstraints(require_refinement=True)
    ).composition.graph
    # No executors are attached: the new graph cannot execute its motion nodes.
    state = _state(graph, registry)
    outcome = replan_after_runtime_observation(
        old_graph=graph,
        old_state=state,
        registry=registry,
        context=_production_context(),
        request=_request(baseline, _runtime_evidence(_grid(STATUS_CLEAR))),
        task=TASK,
        constraints=TaskConstraints(require_refinement=True),
        expected_identity=IDENTITY,
        session_id="sess-update",
        context_revision=3,
    )
    assert outcome.accepted is False
    assert any(
        "new_graph_validation_failed" in reason for reason in outcome.reasons
    )
    assert outcome.update is None


# ----------------------------------------------------------------------
# Session runner main loop
# ----------------------------------------------------------------------


class _FakeHostClient:
    """Canned Kernel transport: only ``session.get`` is meaningful."""

    def __init__(self, session_context=None):
        self.session_context = (
            {"history": []} if session_context is None else session_context
        )
        self.sent = []
        self.revision = 1

    def send(self, request):
        self.sent.append(request)
        if request.capability_id == "session.get":
            return Response(
                request_id=request.request_id,
                host_kind="kernel",
                accepted=True,
                submission_status="completed",
                observation_status="success",
                execution_status="completed",
                output=json.dumps(
                    {
                        "session_id": "sess-1",
                        "context_revision": self.revision,
                        "context": self.session_context,
                    }
                ),
                error=None,
                session_id="sess-1",
                session_state="READY",
                context_revision=self.revision,
            )
        return Response(
            request_id=request.request_id,
            host_kind="kernel",
            accepted=True,
            submission_status="completed",
            observation_status="success",
            execution_status="completed",
            output=None,
            error=None,
            session_id="sess-1",
            session_state="READY",
            context_revision=self.revision,
        )

    @property
    def capability_ids(self):
        return [request.capability_id for request in self.sent]


@dataclass
class _KernelStage:
    calls: list = field(default_factory=list)

    def __call__(self, inputs):
        request_id = f"req-motion-{len(self.calls) + 1}"
        self.calls.append(request_id)
        return {
            "outcome": FailureState.OK,
            "value": 3,
            "kernel_executions": [
                {"request_id": request_id, "status": "completed"}
            ],
        }


def _contract(
    skill_id: str,
    implementation,
    *,
    mode: str = SkillMode.COMPUTE,
    status: str = SkillStatus.IMPLEMENTED,
):
    return SkillContract(
        skill_id=skill_id,
        name=skill_id,
        version="1.0.0",
        description="test skill",
        input_schema=(PortSpec("value", "number", required=False),),
        output_schema=(PortSpec("value", "number"),),
        failure_states=frozenset(
            {
                FailureState.OK,
                FailureState.UNKNOWN,
                FailureState.SAFE_STOP,
                FailureState.INVALID_INPUT,
                FailureState.EXECUTION_FAILED,
            }
        ),
        execution_mode=mode,
        implementation_reference="tests:implementation",
        implementation=implementation,
        status=status,
        kernel_capability="parking.move" if mode == SkillMode.MOTION else None,
    )


def _signature(**overrides):
    values = {
        "identity": TargetIdentity("bay03", "park_slot"),
        "geometry_digest": "geo-1",
        "occupancy_digest": "occ-1",
        "task_digest": "task-1",
        "connector_required": False,
        "target_occupancy": "CLEAR",
    }
    values.update(overrides)
    return UpdateSignature(**values)


def _runner_graph() -> SkillGraph:
    nodes = (
        SkillNode(
            node_id="a",
            skill_id="vln.test.update.a",
            skill_version="1.0.0",
            inputs=(InputBinding.literal("value", 1),),
        ),
        SkillNode(
            node_id="b",
            skill_id="vln.test.update.move",
            skill_version="1.0.0",
            inputs=(InputBinding.from_node("value", "a", "value"),),
            depends_on=("a",),
        ),
        SkillNode(
            node_id="c",
            skill_id="vln.test.update.branch",
            skill_version="1.0.0",
            inputs=(InputBinding.from_node("value", "b", "value"),),
            depends_on=("b",),
        ),
        SkillNode(
            node_id="d",
            skill_id="vln.test.update.finish",
            skill_version="1.0.0",
            inputs=(InputBinding.from_node("value", "c", "value"),),
            depends_on=("c",),
        ),
    )
    return SkillGraph(
        graph_id="runner-update",
        task_id="t",
        scene_id="s",
        nodes=nodes,
        terminal_node_ids=("d",),
    )


def _runner_fixture(*, reject: bool = False, session_override: Optional[str] = None):
    calls = {"a": 0, "c": 0, "d": 0}
    stage = _KernelStage()
    host = _FakeHostClient()
    link = KernelSessionLink(host, session_id="sess-1", context_revision=1)

    def a(inputs):
        calls["a"] += 1
        return {"outcome": FailureState.OK, "value": 1}

    def c(inputs):
        calls["c"] += 1
        if calls["c"] == 1:
            return {
                "outcome": FailureState.SAFE_STOP,
                "failure_reason": "runtime REPLAN requested",
                "value": 0,
                "graph_update_request": {"kind": "test.update"},
            }
        return {"outcome": FailureState.OK, "value": 9}

    def d(inputs):
        calls["d"] += 1
        return {"outcome": FailureState.OK, "value": 11}

    registry = SkillRegistry()
    registry.register(_contract("vln.test.update.a", a))
    registry.register(
        _contract(
            "vln.test.update.move",
            KernelMotionDelegate(link, stage, stage_name="test-motion"),
            mode=SkillMode.MOTION,
            status=SkillStatus.DELEGATED,
        )
    )
    registry.register(_contract("vln.test.update.branch", c))
    registry.register(_contract("vln.test.update.finish", d))

    graph = _runner_graph()
    validation = SkillGraphValidator(
        registry,
        require_completion_gate=False,
        facts={"vehicle_stopped": "SATISFIED"},
    ).validate(graph)
    assert validation.ok, validation.error_codes()

    def updater(old_graph, old_state, context, request):
        result = update_graph_state(
            old_graph,
            old_state,
            old_graph,
            validation,
            old_signature=_signature(),
            new_signature=_signature(geometry_digest="geo-2"),
            registry=registry,
            session_id="sess-1",
        )
        if reject:
            return GraphUpdateApplication(
                accepted=False,
                reasons=("synthetic_update_rejection",),
                metadata={"synthetic": True},
            )
        state = result.carried_state
        if session_override is not None and state is not None:
            state = replace(state, session_id=session_override)
        return GraphUpdateApplication(
            accepted=result.accepted,
            graph=graph if result.accepted else None,
            validation=validation if result.accepted else None,
            state=state,
            reasons=result.reasons,
            metadata=result.to_metadata(),
        )

    runner = GraphSessionRunner(registry, link=link, updater=updater)
    return runner, graph, validation, calls, stage, host, link


def test_runner_applies_update_without_repeating_inherited_nodes():
    runner, graph, validation, calls, stage, host, link = _runner_fixture()

    state = runner.run(graph, validation, {})

    assert state.status == GraphSessionStatus.COMPLETED
    # a was inherited; b/c/d were reset and executed again.
    assert calls == {"a": 1, "c": 2, "d": 1}
    assert state.node("a").state == NodeState.COMPLETED
    assert state.node("a").attempts == 1
    assert state.node("d").state == NodeState.COMPLETED

    # Reset motion node re-authorized through the Kernel delegate: two
    # executions, two distinct request ids, the final record is the new one.
    assert len(stage.calls) == 2
    assert stage.calls[0] != stage.calls[1]
    final_motion = state.node("b").kernel
    assert isinstance(final_motion, list) and final_motion
    assert final_motion[0]["request_id"] == stage.calls[1]

    # One session, no second session, no session control at all.
    assert state.session_id == "sess-1"
    assert set(host.capability_ids) == {"session.get"}
    assert link.session_id == "sess-1"

    events = [
        event for event in state.recovery_events
        if event.get("event") == "graph_update"
    ]
    assert events and events[-1]["accepted"] is True
    metadata = events[-1]["metadata"]
    assert metadata["inherited_node_ids"] == ["a"]
    assert "b" in metadata["reset_node_ids"]
    assert metadata["old_signature"]["geometry_digest"] == "geo-1"
    assert metadata["new_signature"]["geometry_digest"] == "geo-2"


def test_rejected_update_stops_the_run_and_blocks_the_old_graph():
    runner, graph, validation, calls, _stage, _host, _link = _runner_fixture(
        reject=True
    )

    state = runner.run(graph, validation, {})

    assert state.status == GraphSessionStatus.SAFE_STOP
    assert "graph update rejected" in (state.error or "")
    assert "synthetic_update_rejection" in (state.error or "")
    # The node after the replan request never ran.
    assert calls["d"] == 0
    assert state.node("c").state == NodeState.SAFE_STOP
    assert state.node("d").state == NodeState.BLOCKED
    assert state.parking_completed is False
    events = [
        event for event in state.recovery_events
        if event.get("event") == "graph_update"
    ]
    assert events and events[-1]["accepted"] is False
    assert events[-1]["reasons"] == ["synthetic_update_rejection"]


def test_application_from_another_session_is_refused():
    runner, graph, validation, calls, _stage, _host, _link = _runner_fixture(
        session_override="sess-2"
    )

    state = runner.run(graph, validation, {})

    assert state.status == GraphSessionStatus.SAFE_STOP
    assert "graph_update_session_changed" in (state.error or "")
    assert calls["d"] == 0
    assert state.node("d").state == NodeState.BLOCKED


def test_missing_updater_fails_closed_without_continuing_the_old_graph():
    runner, graph, validation, calls, _stage, _host, _link = _runner_fixture()
    runner.updater = None

    state = runner.run(graph, validation, {})

    assert state.status == GraphSessionStatus.SAFE_STOP
    assert "no_graph_updater_configured" in (state.error or "")
    assert calls["d"] == 0


def test_runner_maps_a_real_identity_conflict_to_safe_stop():
    """The production replanner's rejection stops the runner before bind_target."""

    registry = build_production_registry()
    baseline = _baseline_bundle()
    composition = compose_scene_graph(
        baseline,
        registry,
        task=TASK,
        constraints=TaskConstraints(require_refinement=True),
    ).composition
    graph = composition.graph
    calls = {"bind": 0}
    link = KernelSessionLink(
        _FakeHostClient(session_context={"history": []}),
        session_id="sess-update",
        context_revision=1,
    )
    request = _request(
        baseline,
        _runtime_evidence(_grid(STATUS_CLEAR), bound_bay_id="bay11"),
    )

    def understand(inputs):
        return {
            "outcome": FailureState.SAFE_STOP,
            "failure_reason": "runtime observation REPLAN",
            "task_understanding": {"intent": "park"},
            "binding_instruction": "park in bay 03",
            "graph_update_request": request,
        }

    def bind(inputs):
        calls["bind"] += 1
        return {"outcome": FailureState.OK}

    executors = {}
    for node in graph.nodes:
        contract = registry.get(node.skill_id)
        if node.node_id == "understand_task":
            executors[node.skill_id] = understand
        elif node.node_id == "bind_target":
            executors[node.skill_id] = bind
        elif contract.execution_mode == SkillMode.MOTION:
            executors[node.skill_id] = KernelMotionDelegate(
                link,
                lambda inputs: {"outcome": FailureState.OK},
                stage_name=node.skill_id,
            )
        else:
            executors[node.skill_id] = lambda inputs: {
                "outcome": FailureState.OK
            }
    attach_stage_executors(registry, executors)
    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
    ).validate(graph)
    assert validation.ok, validation.error_codes()

    def updater(old_graph, old_state, context, update_request):
        outcome = replan_after_runtime_observation(
            old_graph=old_graph,
            old_state=old_state,
            registry=registry,
            context=context,
            request=update_request,
            task=TASK,
            constraints=TaskConstraints(require_refinement=True),
            expected_identity=IDENTITY,
            session_id="sess-update",
            context_revision=link.context_revision,
        )
        return outcome.application

    state = GraphSessionRunner(registry, link=link, updater=updater).run(
        graph, validation, _production_context()
    )

    assert state.status == GraphSessionStatus.SAFE_STOP
    assert calls["bind"] == 0, "the old graph must not continue after rejection"
    assert "graph update rejected" in (state.error or "")
    assert "runtime_evidence_conflict" in (state.error or "")
    assert state.parking_completed is False


def test_production_script_wires_replan_and_episode_recording():
    text = RUNNER.read_text(encoding="utf-8")
    assert "replan_after_runtime_observation(" in text
    assert "runtime_replan_request(" in text
    assert "updater=_graph_updater" in text
    assert 'episode_payload["graph_updates"]' in text
    assert 'result["graph_updates"]' in text
    assert "DECISION_REPLAN" in text
    assert "SceneGraphResult(" in text