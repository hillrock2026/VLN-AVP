"""Graph execution and the adapter to the existing Kernel execution path.

Two separate things live here on purpose:

* :class:`SkillGraphRunner` executes **in-process compute/verify/observe**
  skills. It refuses to execute motion skills and never imports CARLA.
* :class:`ExistingExecutionPlanAdapter` converts a validated graph into the
  stage plan and ``parking.move`` requests the existing driver/Kernel already
  consumes. It creates no session, registers no permit and grants no
  authorization; those remain the existing components' jobs.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Optional

from vln.intent.agent_intent import AgentIntent, Target
from vln.client.request_builder import build_request
from vln.ipc.envelope import Request

from .contract import (
    BranchAction,
    FailureState,
    SkillContract,
    SkillMode,
    SkillStatus,
    normalize_outcome,
    summarize,
)
from .graph import FailurePolicy, SkillGraph, SkillNode
from .registry import SkillRegistry
from .validator import ValidationResult

__all__ = [
    "ExistingExecutionPlan",
    "ExistingExecutionPlanAdapter",
    "GraphExecutionResult",
    "GraphRunStatus",
    "KernelMotionRequest",
    "NodeRunRecord",
    "SkillGraphRunner",
    "SkillInvocation",
    "StagePlan",
]


class GraphRunStatus:
    EXECUTED = "EXECUTED"
    SAFE_STOP = "SAFE_STOP"
    FAILED = "FAILED"
    BLOCKED = "BLOCKED"
    AWAITING_KERNEL_AUTHORIZATION = "AWAITING_KERNEL_AUTHORIZATION"
    INVALID_GRAPH = "INVALID_GRAPH"

    ALL = frozenset(
        {
            EXECUTED,
            SAFE_STOP,
            FAILED,
            BLOCKED,
            AWAITING_KERNEL_AUTHORIZATION,
            INVALID_GRAPH,
        }
    )


class NodeRunStatus:
    SUCCEEDED = "SUCCEEDED"
    FAILED = "FAILED"
    SKIPPED = "SKIPPED"
    BLOCKED = "BLOCKED"
    NOT_EXECUTABLE = "NOT_EXECUTABLE"
    AWAITING_KERNEL_AUTHORIZATION = "AWAITING_KERNEL_AUTHORIZATION"
    BRANCHED = "BRANCHED"

    ALL = frozenset(
        {
            SUCCEEDED,
            FAILED,
            SKIPPED,
            BLOCKED,
            NOT_EXECUTABLE,
            AWAITING_KERNEL_AUTHORIZATION,
            BRANCHED,
        }
    )


TaskOutcome = str
TASK_COMPLETED = "PARKING_COMPLETED"
TASK_NOT_COMPLETED = "NOT_COMPLETED"
TASK_UNKNOWN = "UNKNOWN"
TASK_SAFE_STOP = "SAFE_STOP"


@dataclass(frozen=True)
class NodeRunRecord:
    node_id: str
    skill_id: str
    execution_mode: str
    status: str
    outcome: Optional[str]
    failure_state: Optional[str]
    inputs_summary: Mapping[str, Any]
    output_summary: Mapping[str, Any]
    error: Optional[str] = None
    branch_action: Optional[str] = None
    branch_target: Optional[str] = None
    attempts: int = 1
    kernel_authorization_required: bool = False
    kernel_authorization_ref: Optional[str] = None

    def to_dict(self) -> dict:
        return {
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "execution_mode": self.execution_mode,
            "status": self.status,
            "outcome": self.outcome,
            "failure_state": self.failure_state,
            "inputs_summary": summarize(self.inputs_summary, max_depth=3),
            "output_summary": summarize(self.output_summary, max_depth=3),
            "error": self.error,
            "branch_action": self.branch_action,
            "branch_target": self.branch_target,
            "attempts": self.attempts,
            "kernel_authorization_required": self.kernel_authorization_required,
            "kernel_authorization_ref": self.kernel_authorization_ref,
        }


@dataclass(frozen=True)
class GraphExecutionResult:
    graph_id: str
    status: str
    task_outcome: TaskOutcome
    parking_completed: bool
    node_records: tuple[NodeRunRecord, ...]
    kernel_authorization_refs: tuple[str, ...]
    error: Optional[str] = None

    def node_record(self, node_id: str) -> NodeRunRecord:
        for record in self.node_records:
            if record.node_id == node_id:
                return record
        raise KeyError(node_id)

    def to_dict(self) -> dict:
        return {
            "schema": "vln.skill.execution.v1",
            "graph_id": self.graph_id,
            "status": self.status,
            "task_outcome": self.task_outcome,
            "parking_completed": self.parking_completed,
            "kernel_authorization_refs": list(self.kernel_authorization_refs),
            "error": self.error,
            "nodes": [record.to_dict() for record in self.node_records],
        }


def _resolve_context(context: Mapping[str, Any], path: str) -> Any:
    current: Any = context
    for part in path.split("."):
        if isinstance(current, Mapping) and part in current:
            current = current[part]
        else:
            raise KeyError(path)
    return current


def _input_summary(inputs: Mapping[str, Any]) -> dict:
    return {name: summarize(value, max_depth=2) for name, value in inputs.items()}


def _output_summary(result: Mapping[str, Any], contract: SkillContract) -> dict:
    summary: dict[str, Any] = {}
    for port in contract.output_schema:
        if port.name in result:
            summary[port.name] = summarize(result[port.name], max_depth=2)
    if "summary" in result:
        summary["skill_summary"] = summarize(result["summary"], max_depth=3)
    if "failure_state" in result:
        summary["reported_failure_state"] = result["failure_state"]
    return summary


@dataclass(frozen=True)
class SkillInvocation:
    """The raw result of one explicitly-invoked, non-motion skill."""

    record: NodeRunRecord
    result: Optional[Mapping[str, Any]]


class SkillGraphRunner:
    """Execute compute/verify/observe nodes; stop at any motion node."""

    def __init__(self, registry: SkillRegistry) -> None:
        if not isinstance(registry, SkillRegistry):
            raise TypeError("registry must be a SkillRegistry")
        self.registry = registry

    def invoke_node(
        self,
        graph: SkillGraph,
        node_id: str,
        context: Mapping[str, Any],
    ) -> SkillInvocation:
        """Invoke one implemented, non-motion node from context-bound inputs.

        This is the explicit production-integration entry point used when a
        caller wants to run a single planning skill (for example Entry geometry)
        without a full graph run. It refuses motion and declared skills.
        """

        node = graph.node(node_id)
        contract = self.registry.get(node.skill_id)
        if contract.execution_mode == SkillMode.MOTION:
            raise PermissionError(
                "motion skills cannot be invoked by the graph runner; they are "
                "executed only by Agent-Kernel"
            )
        if contract.status != SkillStatus.IMPLEMENTED:
            record = NodeRunRecord(
                node_id=node_id,
                skill_id=node.skill_id,
                execution_mode=contract.execution_mode,
                status=NodeRunStatus.NOT_EXECUTABLE,
                outcome=FailureState.PENDING_EVIDENCE,
                failure_state=FailureState.PENDING_EVIDENCE,
                inputs_summary={},
                output_summary={},
                error=f"skill status is {contract.status}",
            )
            return SkillInvocation(record=record, result=None)
        inputs = self._resolve_inputs(node, contract, {}, context)
        result, error = self._invoke(contract, inputs)
        outcome = (
            FailureState.EXECUTION_FAILED
            if result is None
            else normalize_outcome(result.get("outcome"))
        )
        if result is not None and outcome == FailureState.OK:
            missing = [
                port.name
                for port in contract.output_schema
                if port.required and port.name not in result
            ]
            if missing:
                outcome = FailureState.EXECUTION_FAILED
                error = f"skill omitted declared outputs: {missing}"
        record = NodeRunRecord(
            node_id=node_id,
            skill_id=node.skill_id,
            execution_mode=contract.execution_mode,
            status=(
                NodeRunStatus.SUCCEEDED
                if outcome == FailureState.OK
                else NodeRunStatus.FAILED
            ),
            outcome=outcome,
            failure_state=None if outcome == FailureState.OK else outcome,
            inputs_summary=_input_summary(inputs),
            output_summary=(
                {} if result is None else _output_summary(result, contract)
            ),
            error=error,
        )
        return SkillInvocation(record=record, result=result)

    def execute(
        self,
        graph: SkillGraph,
        validation: ValidationResult,
        context: Mapping[str, Any],
        *,
        stop_after: Optional[str] = None,
    ) -> GraphExecutionResult:
        if validation.graph_id != graph.graph_id:
            raise ValueError("validation result belongs to a different graph")
        if not validation.graph_fingerprint or (
            validation.graph_fingerprint != graph.fingerprint()
        ):
            return GraphExecutionResult(
                graph_id=graph.graph_id,
                status=GraphRunStatus.INVALID_GRAPH,
                task_outcome=TASK_UNKNOWN,
                parking_completed=False,
                node_records=(),
                kernel_authorization_refs=(),
                error=(
                    "validation result is not bound to this graph content "
                    "(graph fingerprint mismatch)"
                ),
            )
        if not validation.ok:
            return GraphExecutionResult(
                graph_id=graph.graph_id,
                status=GraphRunStatus.INVALID_GRAPH,
                task_outcome=TASK_UNKNOWN,
                parking_completed=False,
                node_records=(),
                kernel_authorization_refs=(),
                error="graph validation failed: " + ", ".join(validation.error_codes()),
            )

        order = graph.topological_order()
        outputs: dict[str, dict[str, Any]] = {}
        records: list[NodeRunRecord] = []
        halted_status: Optional[str] = None
        halted_error: Optional[str] = None

        for index, node_id in enumerate(order):
            node = graph.node(node_id)
            contract = self.registry.get(node.skill_id)
            if halted_status is not None:
                records.append(
                    NodeRunRecord(
                        node_id=node_id,
                        skill_id=node.skill_id,
                        execution_mode=contract.execution_mode,
                        status=NodeRunStatus.BLOCKED,
                        outcome=None,
                        failure_state=None,
                        inputs_summary={},
                        output_summary={},
                        error=f"upstream halt: {halted_status}",
                    )
                )
                continue

            if contract.execution_mode == SkillMode.MOTION:
                records.append(
                    NodeRunRecord(
                        node_id=node_id,
                        skill_id=node.skill_id,
                        execution_mode=contract.execution_mode,
                        status=NodeRunStatus.AWAITING_KERNEL_AUTHORIZATION,
                        outcome=FailureState.AWAITING_KERNEL_AUTHORIZATION,
                        failure_state=FailureState.AWAITING_KERNEL_AUTHORIZATION,
                        inputs_summary={},
                        output_summary={},
                        error=(
                            "motion is delegated to Agent-Kernel; the graph runner "
                            "does not execute it"
                        ),
                        kernel_authorization_required=True,
                    )
                )
                halted_status = GraphRunStatus.AWAITING_KERNEL_AUTHORIZATION
                halted_error = (
                    "stopped at motion node "
                    f"{node_id!r}: Agent-Kernel authorization is required"
                )
                continue

            if contract.status != SkillStatus.IMPLEMENTED:
                records.append(
                    NodeRunRecord(
                        node_id=node_id,
                        skill_id=node.skill_id,
                        execution_mode=contract.execution_mode,
                        status=NodeRunStatus.NOT_EXECUTABLE,
                        outcome=FailureState.PENDING_EVIDENCE,
                        failure_state=FailureState.PENDING_EVIDENCE,
                        inputs_summary={},
                        output_summary={},
                        error=(
                            f"skill {node.skill_id!r} status is {contract.status}; "
                            "no callable implementation exists in this repository"
                        ),
                    )
                )
                halted_status = GraphRunStatus.BLOCKED
                halted_error = f"node {node_id!r} is not executable ({contract.status})"
                continue

            try:
                inputs = self._resolve_inputs(node, contract, outputs, context)
            except Exception as error:
                records.append(
                    NodeRunRecord(
                        node_id=node_id,
                        skill_id=node.skill_id,
                        execution_mode=contract.execution_mode,
                        status=NodeRunStatus.FAILED,
                        outcome=FailureState.INVALID_INPUT,
                        failure_state=FailureState.INVALID_INPUT,
                        inputs_summary={},
                        output_summary={},
                        error=f"{type(error).__name__}: {error}",
                    )
                )
                halted_status = GraphRunStatus.FAILED
                halted_error = f"cannot bind inputs for {node_id!r}: {error}"
                continue

            attempts = 0
            max_attempts = 1
            while True:
                attempts += 1
                result, error = self._invoke(contract, inputs)
                outcome = FailureState.EXECUTION_FAILED if result is None else normalize_outcome(
                    result.get("outcome")
                )
                if result is not None and outcome == FailureState.OK:
                    missing = [
                        port.name
                        for port in contract.output_schema
                        if port.required and port.name not in result
                    ]
                    if missing:
                        outcome = FailureState.EXECUTION_FAILED
                        error = f"skill omitted declared outputs: {missing}"
                if outcome == FailureState.OK:
                    node_outputs = {
                        port.name: result[port.name]
                        for port in contract.output_schema
                        if port.name in result
                    }
                    outputs[node_id] = node_outputs
                    records.append(
                        NodeRunRecord(
                            node_id=node_id,
                            skill_id=node.skill_id,
                            execution_mode=contract.execution_mode,
                            status=NodeRunStatus.SUCCEEDED,
                            outcome=FailureState.OK,
                            failure_state=None,
                            inputs_summary=_input_summary(inputs),
                            output_summary=_output_summary(result, contract),
                            attempts=attempts,
                        )
                    )
                    break

                branch = node.branch_for(outcome)
                if (
                    branch is not None
                    and branch.action == BranchAction.RETRY
                    and attempts <= branch.max_attempts
                ):
                    max_attempts = max(max_attempts, attempts + branch.max_attempts)
                    continue
                nodes = self._handle_failure(
                    graph,
                    node,
                    contract,
                    outcome,
                    error,
                    inputs,
                    result,
                    branch,
                    attempts,
                    outputs,
                    context,
                    records,
                )
                halted_status, halted_error = nodes
                break

            if stop_after is not None and node.node_id == stop_after:
                halted_status = GraphRunStatus.BLOCKED
                halted_error = f"stopped after requested node {node_id!r}"
                break

        # -- task outcome: only the gate may claim completion --------
        parking_completed = False
        task_outcome = TASK_UNKNOWN
        if halted_status == GraphRunStatus.SAFE_STOP:
            task_outcome = TASK_SAFE_STOP
        gate_record = next(
            (
                record
                for record in reversed(records)
                if record.node_id == "completion_gate"
                and record.status == NodeRunStatus.SUCCEEDED
            ),
            None,
        )
        if gate_record is not None:
            gate_output = gate_record.output_summary
            parking_completed = bool(gate_output.get("parking_completed")) is True
            task_outcome = TASK_COMPLETED if parking_completed else TASK_NOT_COMPLETED
        elif halted_status is None:
            task_outcome = TASK_UNKNOWN

        status = halted_status or GraphRunStatus.EXECUTED
        return GraphExecutionResult(
            graph_id=graph.graph_id,
            status=status,
            task_outcome=task_outcome,
            parking_completed=parking_completed,
            node_records=tuple(records),
            kernel_authorization_refs=(),
            error=halted_error,
        )

    # -- internals -----------------------------------------------------

    def _resolve_inputs(
        self,
        node: SkillNode,
        contract: SkillContract,
        outputs: Mapping[str, Mapping[str, Any]],
        context: Mapping[str, Any],
    ) -> dict[str, Any]:
        from .graph import BindingKind

        resolved: dict[str, Any] = {}
        for binding in node.inputs:
            port = contract.input_port(binding.port)
            if port is None:
                raise ValueError(f"unknown port {binding.port!r}")
            if binding.kind == BindingKind.LITERAL:
                resolved[binding.port] = binding.ref
            elif binding.kind == BindingKind.CONTEXT:
                try:
                    resolved[binding.port] = _resolve_context(context, str(binding.ref))
                except KeyError:
                    if port.required:
                        raise
                    continue
            else:
                source_id = binding.source_node_id or ""
                output_name = binding.source_output or ""
                if source_id not in outputs:
                    raise KeyError(f"missing outputs of node {source_id!r}")
                if output_name not in outputs[source_id]:
                    raise KeyError(
                        f"node {source_id!r} has no output {output_name!r}"
                    )
                resolved[binding.port] = outputs[source_id][output_name]
        return resolved

    def _invoke(
        self, contract: SkillContract, inputs: Mapping[str, Any]
    ) -> tuple[Optional[Mapping[str, Any]], Optional[str]]:
        implementation = contract.implementation or contract.resolve_implementation()
        try:
            result = implementation(dict(inputs))
        except Exception as error:
            return None, f"{type(error).__name__}: {error}"
        if not isinstance(result, Mapping):
            return None, (
                f"skill returned {type(result).__name__}, not a mapping"
            )
        return result, None

    def _handle_failure(
        self,
        graph: SkillGraph,
        node: SkillNode,
        contract: SkillContract,
        outcome: str,
        error: Optional[str],
        inputs: Mapping[str, Any],
        result: Optional[Mapping[str, Any]],
        branch: Any,
        attempts: int,
        outputs: dict[str, dict[str, Any]],
        context: Mapping[str, Any],
        records: list[NodeRunRecord],
    ) -> tuple[str, Optional[str]]:
        if branch is None:
            if node.default_failure_policy in (
                "safe_stop",
                "fail_graph",
                "retry_bounded",
                "branch",
            ):
                status = (
                    GraphRunStatus.SAFE_STOP
                    if node.default_failure_policy == "safe_stop"
                    else GraphRunStatus.FAILED
                )
                records.append(
                    NodeRunRecord(
                        node_id=node.node_id,
                        skill_id=node.skill_id,
                        execution_mode=contract.execution_mode,
                        status=NodeRunStatus.FAILED,
                        outcome=outcome,
                        failure_state=outcome,
                        inputs_summary=_input_summary(inputs),
                        output_summary=(
                            {} if result is None else _output_summary(result, contract)
                        ),
                        error=error or f"skill returned {outcome}",
                        attempts=attempts,
                    )
                )
                return status, f"node {node.node_id!r} returned {outcome}"
            records.append(
                NodeRunRecord(
                    node_id=node.node_id,
                    skill_id=node.skill_id,
                    execution_mode=contract.execution_mode,
                    status=NodeRunStatus.FAILED,
                    outcome=outcome,
                    failure_state=outcome,
                    inputs_summary=_input_summary(inputs),
                    output_summary={},
                    error=f"unknown failure policy {node.default_failure_policy!r}",
                    attempts=attempts,
                )
            )
            return GraphRunStatus.FAILED, "unknown failure policy"

        if branch.action == BranchAction.SAFE_STOP:
            records.append(
                NodeRunRecord(
                    node_id=node.node_id,
                    skill_id=node.skill_id,
                    execution_mode=contract.execution_mode,
                    status=NodeRunStatus.FAILED,
                    outcome=outcome,
                    failure_state=outcome,
                    inputs_summary=_input_summary(inputs),
                    output_summary={} if result is None else _output_summary(result, contract),
                    error=error or f"skill returned {outcome}",
                    branch_action=branch.action,
                    attempts=attempts,
                )
            )
            return GraphRunStatus.SAFE_STOP, f"node {node.node_id!r} returned {outcome}"

        if branch.action == BranchAction.ABORT:
            records.append(
                NodeRunRecord(
                    node_id=node.node_id,
                    skill_id=node.skill_id,
                    execution_mode=contract.execution_mode,
                    status=NodeRunStatus.FAILED,
                    outcome=outcome,
                    failure_state=outcome,
                    inputs_summary=_input_summary(inputs),
                    output_summary={},
                    error=error or f"skill returned {outcome}",
                    branch_action=branch.action,
                    attempts=attempts,
                )
            )
            return GraphRunStatus.FAILED, f"node {node.node_id!r} aborted on {outcome}"

        if branch.action == BranchAction.RETRY:
            # The bounded retry budget is exhausted (or the retry did not
            # change the outcome). Fall back to the node's fail-safe policy;
            # a retry branch is never a success path.
            status = (
                GraphRunStatus.SAFE_STOP
                if node.default_failure_policy == FailurePolicy.SAFE_STOP
                else GraphRunStatus.FAILED
            )
            records.append(
                NodeRunRecord(
                    node_id=node.node_id,
                    skill_id=node.skill_id,
                    execution_mode=contract.execution_mode,
                    status=NodeRunStatus.FAILED,
                    outcome=outcome,
                    failure_state=outcome,
                    inputs_summary=_input_summary(inputs),
                    output_summary={} if result is None else _output_summary(result, contract),
                    error=error or f"skill returned {outcome} after bounded retry",
                    branch_action=branch.action,
                    attempts=attempts,
                )
            )
            return status, (
                f"node {node.node_id!r} returned {outcome} after "
                f"{attempts} attempt(s)"
            )

        # REOBSERVE / ALT_PLAN: execute exactly the recovery sink, then stop.
        target = graph.node(str(branch.target_node_id))
        records.append(
            NodeRunRecord(
                node_id=node.node_id,
                skill_id=node.skill_id,
                execution_mode=contract.execution_mode,
                status=NodeRunStatus.BRANCHED,
                outcome=outcome,
                failure_state=outcome,
                inputs_summary=_input_summary(inputs),
                output_summary={} if result is None else _output_summary(result, contract),
                error=error or f"skill returned {outcome}",
                branch_action=branch.action,
                branch_target=target.node_id,
                attempts=attempts,
            )
        )
        target_contract = self.registry.get(target.skill_id)
        if target_contract.status != SkillStatus.IMPLEMENTED:
            records.append(
                NodeRunRecord(
                    node_id=target.node_id,
                    skill_id=target.skill_id,
                    execution_mode=target_contract.execution_mode,
                    status=NodeRunStatus.NOT_EXECUTABLE,
                    outcome=FailureState.PENDING_EVIDENCE,
                    failure_state=FailureState.PENDING_EVIDENCE,
                    inputs_summary={},
                    output_summary={},
                    error=(
                        f"recovery skill {target.skill_id!r} is "
                        f"{target_contract.status}; the graph cannot resolve "
                        f"{outcome} without that integration"
                    ),
                )
            )
            return (
                GraphRunStatus.BLOCKED,
                f"{outcome} -> {branch.action} {target.node_id!r} is not executable",
            )
        try:
            target_inputs = self._resolve_inputs(
                target, target_contract, outputs, context
            )
        except Exception as binding_error:
            records.append(
                NodeRunRecord(
                    node_id=target.node_id,
                    skill_id=target.skill_id,
                    execution_mode=target_contract.execution_mode,
                    status=NodeRunStatus.FAILED,
                    outcome=FailureState.INVALID_INPUT,
                    failure_state=FailureState.INVALID_INPUT,
                    inputs_summary={},
                    output_summary={},
                    error=f"{type(binding_error).__name__}: {binding_error}",
                )
            )
            return GraphRunStatus.FAILED, "cannot bind recovery node inputs"
        target_result, target_error = self._invoke(target_contract, target_inputs)
        target_outcome = (
            FailureState.EXECUTION_FAILED
            if target_result is None
            else normalize_outcome(target_result.get("outcome"))
        )
        records.append(
            NodeRunRecord(
                node_id=target.node_id,
                skill_id=target.skill_id,
                execution_mode=target_contract.execution_mode,
                status=(
                    NodeRunStatus.SUCCEEDED
                    if target_outcome == FailureState.OK
                    else NodeRunStatus.FAILED
                ),
                outcome=target_outcome,
                failure_state=(
                    None if target_outcome == FailureState.OK else target_outcome
                ),
                inputs_summary=_input_summary(target_inputs),
                output_summary=(
                    {}
                    if target_result is None
                    else _output_summary(target_result, target_contract)
                ),
                error=target_error,
            )
        )
        return (
            GraphRunStatus.BLOCKED,
            f"{outcome} handled by {branch.action}; graph execution does not "
            "resume automatically after a recovery sink",
        )


# ----------------------------------------------------------------------
# Adapter to the existing execution plan / Kernel request path
# ----------------------------------------------------------------------


@dataclass(frozen=True)
class KernelMotionRequest:
    node_id: str
    skill_id: str
    capability_id: str
    request: Request
    authorization_required: bool = True
    authorized: bool = False
    submitted: bool = False

    def to_dict(self) -> dict:
        return {
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "capability_id": self.capability_id,
            "request": self.request.to_object(),
            "authorization_required": self.authorization_required,
            "authorized": self.authorized,
            "submitted": self.submitted,
            "note": (
                "converted only; Agent-Kernel authorization and the bridge "
                "single-use permit are still required"
            ),
        }


@dataclass(frozen=True)
class StagePlan:
    node_id: str
    skill_id: str
    execution_mode: str
    existing_stage: Optional[str]
    status: str
    requires_kernel_authorization: bool
    kernel_capability: Optional[str]
    depends_on: tuple[str, ...]

    def to_dict(self) -> dict:
        return {
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "execution_mode": self.execution_mode,
            "existing_stage": self.existing_stage,
            "status": self.status,
            "requires_kernel_authorization": self.requires_kernel_authorization,
            "kernel_capability": self.kernel_capability,
            "depends_on": list(self.depends_on),
        }


class StageStatus:
    COMPUTE_READY = "compute_ready"
    DELEGATED_KERNEL = "delegated_kernel"
    #: A non-motion skill whose real production entry point is attached to the
    #: session (for example a stage runner). Executable, but not in-process.
    DELEGATED_STAGE = "delegated_stage"
    INTEGRATION_GAP = "integration_gap"
    BLOCKED = "blocked"
    VERIFY_READY = "verify_ready"


@dataclass(frozen=True)
class ExistingExecutionPlan:
    graph_id: str
    task_id: str
    session_id: Optional[str]
    expected_context_revision: Optional[int]
    stages: tuple[StagePlan, ...]
    kernel_requests: tuple[KernelMotionRequest, ...]
    integration_gaps: tuple[str, ...]
    ready_for_session: bool
    kernel_authorization_granted: bool = False

    def to_dict(self) -> dict:
        return {
            "schema": "vln.skill.execution_plan.v1",
            "graph_id": self.graph_id,
            "task_id": self.task_id,
            "session_id": self.session_id,
            "expected_context_revision": self.expected_context_revision,
            "ready_for_session": self.ready_for_session,
            "kernel_authorization_granted": self.kernel_authorization_granted,
            "stages": [stage.to_dict() for stage in self.stages],
            "kernel_requests": [item.to_dict() for item in self.kernel_requests],
            "integration_gaps": list(self.integration_gaps),
        }


class ExistingExecutionPlanAdapter:
    """Convert a validated graph into the existing stage/Kernel request plan."""

    def build(
        self,
        graph: SkillGraph,
        validation: ValidationResult,
        registry: SkillRegistry,
        *,
        session_id: Optional[str] = None,
        expected_context_revision: Optional[int] = None,
        motion_targets: Optional[Mapping[str, Any]] = None,
        request_id_prefix: str = "sg",
        domain: Optional[Mapping[str, Any]] = None,
    ) -> ExistingExecutionPlan:
        if not isinstance(graph, SkillGraph):
            raise TypeError("graph must be a SkillGraph")
        if not isinstance(registry, SkillRegistry):
            raise TypeError("registry must be a SkillRegistry")
        if validation.graph_id != graph.graph_id:
            raise ValueError("validation result belongs to a different graph")
        if validation.graph_fingerprint != graph.fingerprint():
            raise ValueError(
                "validation result is not bound to this graph content"
            )
        validation.raise_if_not_ok()

        if session_id is not None and (
            type(session_id) is not str or not session_id.strip()
        ):
            raise ValueError("session_id must be a non-blank string")
        if expected_context_revision is not None and (
            type(expected_context_revision) is not int
            or expected_context_revision < 0
        ):
            raise ValueError("expected_context_revision must be a non-negative int")

        stages: list[StagePlan] = []
        kernel_requests: list[KernelMotionRequest] = []
        gaps: list[str] = []

        for node_id in graph.topological_order():
            node = graph.node(node_id)
            contract = registry.get(node.skill_id)
            if contract.execution_mode == SkillMode.MOTION:
                if contract.kernel_capability is None:  # pragma: no cover - contract guard
                    gaps.append(f"{node_id}: motion skill has no kernel capability")
                    status = StageStatus.BLOCKED
                else:
                    status = StageStatus.DELEGATED_KERNEL
                    if session_id is None:
                        gaps.append(
                            f"{node_id}: motion requires an existing Kernel "
                            "session_id (the adapter never creates one)"
                        )
                    if expected_context_revision is None:
                        gaps.append(
                            f"{node_id}: motion requires the current "
                            "expected_context_revision"
                        )
                    target = None if motion_targets is None else motion_targets.get(node_id)
                    if target is None:
                        gaps.append(
                            f"{node_id}: no motion target was supplied for the "
                            "AgentIntent; no request was built"
                        )
                    if session_id is not None and target is not None:
                        agent_target = (
                            target
                            if isinstance(target, Target)
                            else Target(
                                x=float(target[0]),
                                y=float(target[1]),
                                heading=float(target[2]),
                            )
                        )
                        intent = AgentIntent(
                            intent_id=f"{request_id_prefix}-{node_id}-intent",
                            target=agent_target,
                        )
                        request = build_request(
                            intent,
                            request_id=f"{request_id_prefix}-{node_id}",
                            session_id=session_id,
                            expected_context_revision=expected_context_revision,
                            domain=dict(domain) if domain is not None else None,
                        )
                        kernel_requests.append(
                            KernelMotionRequest(
                                node_id=node_id,
                                skill_id=node.skill_id,
                                capability_id=request.capability_id,
                                request=request,
                            )
                        )
                gaps.append(
                    f"{node_id}: Agent-Kernel authorization and the "
                    "CarlaExecutionBridge single-use permit are still required"
                )
            elif contract.status == SkillStatus.IMPLEMENTED:
                status = (
                    StageStatus.VERIFY_READY
                    if contract.execution_mode == SkillMode.VERIFY
                    else StageStatus.COMPUTE_READY
                )
            elif (
                contract.status == SkillStatus.DELEGATED
                and contract.implementation is not None
            ):
                status = StageStatus.DELEGATED_STAGE
            else:
                status = StageStatus.INTEGRATION_GAP
                gaps.append(
                    f"{node_id}: skill {node.skill_id!r} is {contract.status}; "
                    "no executable integration exists"
                )
            stages.append(
                StagePlan(
                    node_id=node_id,
                    skill_id=node.skill_id,
                    execution_mode=contract.execution_mode,
                    existing_stage=contract.existing_stage,
                    status=status,
                    requires_kernel_authorization=contract.execution_mode == SkillMode.MOTION,
                    kernel_capability=contract.kernel_capability,
                    depends_on=node.depends_on,
                )
            )

        hard_gaps = any(
            "no executable integration" in gap for gap in gaps
        )
        has_motion = any(
            stage.requires_kernel_authorization for stage in stages
        )
        ready_for_session = (
            validation.ok
            and not hard_gaps
            and (not has_motion or session_id is not None)
        )
        return ExistingExecutionPlan(
            graph_id=graph.graph_id,
            task_id=graph.task_id,
            session_id=session_id,
            expected_context_revision=expected_context_revision,
            stages=tuple(stages),
            kernel_requests=tuple(kernel_requests),
            integration_gaps=tuple(gaps),
            ready_for_session=ready_for_session,
            kernel_authorization_granted=False,
        )
