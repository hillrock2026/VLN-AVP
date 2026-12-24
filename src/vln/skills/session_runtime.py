"""Resumable, Kernel-aware execution of a validated skill graph.

The CAP-13-01-01 runner executes in-process compute skills and *stops* at the
first motion node. This module is the execution scheduler that a real session
uses: it walks the same graph, executes compute/observe/verify skills through
their real production adapters, dispatches motion skills through the existing
Agent-Kernel session (:mod:`vln.skills.kernel_dispatch`), records the Kernel and
vehicle evidence per node, and can be resumed after an interruption without
moving the vehicle twice.

It owns **no** vehicle control, **no** session lifecycle and **no** completion
authority: task completion is read from the existing ``ParkingCompletionGate``
node output and nothing else.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Optional

from vln.parking.completion import CompletionStage

from .contract import (
    FailureState,
    SkillContract,
    SkillMode,
    SkillStatus,
    TerminalRole,
    summarize,
)
from .graph import BindingKind, BranchAction, SkillGraph, SkillNode
from .kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from .registry import SkillRegistry
from .validator import ValidationResult

__all__ = [
    "GraphRunState",
    "GraphSessionRunner",
    "GraphSessionStatus",
    "GraphUpdateApplication",
    "NodeExecution",
    "NodeState",
    "RecoveryAction",
    "RecoveryBudget",
    "NODE_STATE_FROM_RUN_STATUS",
]


class NodeState:
    PENDING = "PENDING"
    READY = "READY"
    RUNNING = "RUNNING"
    WAITING_KERNEL = "WAITING_KERNEL"
    COMPLETED = "COMPLETED"
    FAILED = "FAILED"
    BLOCKED = "BLOCKED"
    RECOVERY_REQUIRED = "RECOVERY_REQUIRED"
    UNKNOWN = "UNKNOWN"
    SAFE_STOP = "SAFE_STOP"
    SKIPPED = "SKIPPED"

    ALL = frozenset(
        {
            PENDING,
            READY,
            RUNNING,
            WAITING_KERNEL,
            COMPLETED,
            FAILED,
            BLOCKED,
            RECOVERY_REQUIRED,
            UNKNOWN,
            SAFE_STOP,
            SKIPPED,
        }
    )
    #: Terminal, non-successful states that stop the run.
    HALT = frozenset({FAILED, BLOCKED, UNKNOWN, SAFE_STOP})


#: Compatibility mapping from the CAP-13-01-01 offline runner statuses.
NODE_STATE_FROM_RUN_STATUS = {
    "SUCCEEDED": NodeState.COMPLETED,
    "FAILED": NodeState.FAILED,
    "SKIPPED": NodeState.SKIPPED,
    "BLOCKED": NodeState.BLOCKED,
    "NOT_EXECUTABLE": NodeState.BLOCKED,
    "AWAITING_KERNEL_AUTHORIZATION": NodeState.WAITING_KERNEL,
    "BRANCHED": NodeState.RECOVERY_REQUIRED,
}


class GraphSessionStatus:
    COMPLETED = "EXECUTED"
    UPDATED = "GRAPH_UPDATED"
    SAFE_STOP = "SAFE_STOP"
    FAILED = "FAILED"
    BLOCKED = "BLOCKED"
    UNKNOWN = "UNKNOWN"
    INVALID_GRAPH = "INVALID_GRAPH"


class RecoveryAction:
    NONE = "none"
    REOBSERVE = "reobserve"
    REPLAN = "replan"
    RETRY = "retry"
    BLOCK = "block"
    SAFE_STOP = "safe_stop"


@dataclass(frozen=True)
class RecoveryBudget:
    """Hard, finite recovery limits. Exhaustion means SAFE_STOP."""

    max_reobserve: int = 1
    max_replan: int = 1
    max_retry: int = 1

    def __post_init__(self) -> None:
        for name in ("max_reobserve", "max_replan", "max_retry"):
            value = getattr(self, name)
            if type(value) is not int or value < 0 or value > 3:
                raise ValueError(f"{name} must be an int in [0, 3]")


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass
class NodeExecution:
    node_id: str
    skill_id: str
    execution_mode: str
    state: str = NodeState.PENDING
    outcome: Optional[str] = None
    failure_reason: Optional[str] = None
    attempts: int = 0
    kernel: Optional[Any] = None
    inputs_summary: Mapping[str, Any] = field(default_factory=dict)
    output_summary: Mapping[str, Any] = field(default_factory=dict)
    artifact_refs: tuple[str, ...] = ()
    recovery_action: Optional[str] = None
    started_at: Optional[str] = None
    finished_at: Optional[str] = None
    note: str = ""

    def to_dict(self) -> dict:
        return {
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "execution_mode": self.execution_mode,
            "state": self.state,
            "outcome": self.outcome,
            "failure_reason": self.failure_reason,
            "attempts": self.attempts,
            "kernel": self.kernel,
            "inputs_summary": summarize(self.inputs_summary, max_depth=3),
            "output_summary": summarize(self.output_summary, max_depth=3),
            "artifact_refs": list(self.artifact_refs),
            "recovery_action": self.recovery_action,
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "note": self.note,
        }

    @classmethod
    def from_dict(cls, payload: Mapping[str, Any]) -> "NodeExecution":
        return cls(
            node_id=payload["node_id"],
            skill_id=payload["skill_id"],
            execution_mode=payload.get("execution_mode", ""),
            state=payload.get("state", NodeState.PENDING),
            outcome=payload.get("outcome"),
            failure_reason=payload.get("failure_reason"),
            attempts=int(payload.get("attempts", 0)),
            kernel=payload.get("kernel"),
            inputs_summary=dict(payload.get("inputs_summary") or {}),
            output_summary=dict(payload.get("output_summary") or {}),
            artifact_refs=tuple(payload.get("artifact_refs") or ()),
            recovery_action=payload.get("recovery_action"),
            started_at=payload.get("started_at"),
            finished_at=payload.get("finished_at"),
            note=payload.get("note", ""),
        )


@dataclass
class GraphRunState:
    graph_id: str
    graph_revision: str
    session_id: Optional[str]
    context_revision: Optional[int]
    status: str
    task_outcome: str
    parking_completed: bool
    nodes: dict[str, NodeExecution]
    recovery_events: tuple[dict, ...] = ()
    error: Optional[str] = None
    started_at: Optional[str] = None
    finished_at: Optional[str] = None

    def node(self, node_id: str) -> NodeExecution:
        return self.nodes[node_id]

    @property
    def completed_node_ids(self) -> tuple[str, ...]:
        return tuple(
            node_id
            for node_id, item in self.nodes.items()
            if item.state == NodeState.COMPLETED
        )

    def to_dict(self) -> dict:
        return {
            "schema": "vln.skill.graph_run_state.v1",
            "graph_id": self.graph_id,
            "graph_revision": self.graph_revision,
            "session_id": self.session_id,
            "context_revision": self.context_revision,
            "status": self.status,
            "task_outcome": self.task_outcome,
            "parking_completed": self.parking_completed,
            "nodes": {
                node_id: self.nodes[node_id].to_dict()
                for node_id in sorted(self.nodes)
            },
            "recovery_events": list(self.recovery_events),
            "error": self.error,
            "started_at": self.started_at,
            "finished_at": self.finished_at,
        }

    @classmethod
    def from_dict(cls, payload: Mapping[str, Any]) -> "GraphRunState":
        nodes = {
            node_id: NodeExecution.from_dict(item)
            for node_id, item in (payload.get("nodes") or {}).items()
        }
        return cls(
            graph_id=payload["graph_id"],
            graph_revision=payload.get("graph_revision", ""),
            session_id=payload.get("session_id"),
            context_revision=payload.get("context_revision"),
            status=payload.get("status", GraphSessionStatus.BLOCKED),
            task_outcome=payload.get("task_outcome", "UNKNOWN"),
            parking_completed=bool(payload.get("parking_completed", False)),
            nodes=nodes,
            recovery_events=tuple(payload.get("recovery_events") or ()),
            error=payload.get("error"),
            started_at=payload.get("started_at"),
            finished_at=payload.get("finished_at"),
        )

    def write(self, path: str | Path) -> Path:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(
            json.dumps(self.to_dict(), indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        return target

    @classmethod
    def read(cls, path: str | Path) -> "GraphRunState":
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


@dataclass(frozen=True)
class GraphUpdateApplication:
    """A runtime replanner's answer to a node's ``graph_update_request``.

    It is data produced by the graph-update layer, not an execution record:
    the runner re-checks the graph/validation/state identity and the session
    before it applies anything, and it fails closed when the application is
    incomplete or belongs to another session.
    """

    accepted: bool
    graph: Optional[SkillGraph] = None
    validation: Optional[ValidationResult] = None
    state: Optional[GraphRunState] = None
    context: Optional[Mapping[str, Any]] = None
    reasons: tuple[str, ...] = ()
    metadata: Mapping[str, Any] = field(default_factory=dict)


def _resolve_context(context: Mapping[str, Any], path: str) -> Any:
    current: Any = context
    for part in path.split("."):
        if isinstance(current, Mapping) and part in current:
            current = current[part]
        else:
            raise KeyError(path)
    return current


class GraphSessionRunner:
    """Schedule one graph inside one existing Agent-Kernel session."""

    def __init__(
        self,
        registry: SkillRegistry,
        *,
        link: Optional[KernelSessionLink] = None,
        executors: Optional[Mapping[str, Callable[[Mapping[str, Any]], Mapping[str, Any]]]] = None,
        budget: Optional[RecoveryBudget] = None,
        state_path: Optional[str | Path] = None,
        updater: Optional[
            Callable[
                [
                    SkillGraph,
                    GraphRunState,
                    Mapping[str, Any],
                    Mapping[str, Any],
                ],
                GraphUpdateApplication,
            ]
        ] = None,
    ) -> None:
        if not isinstance(registry, SkillRegistry):
            raise TypeError("registry must be a SkillRegistry")
        self.registry = registry
        self.link = link
        self.executors = dict(executors or {})
        self.budget = budget or RecoveryBudget()
        self.state_path = None if state_path is None else Path(state_path)
        self.updater = updater

    # -- public API ----------------------------------------------------

    def run(
        self,
        graph: SkillGraph,
        validation: ValidationResult,
        context: Mapping[str, Any],
        *,
        prior_state: Optional[GraphRunState] = None,
    ) -> GraphRunState:
        if (
            validation.graph_id != graph.graph_id
            or validation.graph_fingerprint != graph.fingerprint()
        ):
            raise ValueError(
                "validation result does not belong to this graph content "
                f"(graph {graph.graph_id}/{graph.fingerprint()[:16]}, "
                f"validation {validation.graph_id}/"
                f"{validation.graph_fingerprint[:16]})"
            )
        if not validation.ok:
            return GraphRunState(
                graph_id=graph.graph_id,
                graph_revision=graph.fingerprint(),
                session_id=None if self.link is None else self.link.session_id,
                context_revision=None if self.link is None else self.link.context_revision,
                status=GraphSessionStatus.INVALID_GRAPH,
                task_outcome="UNKNOWN",
                parking_completed=False,
                nodes={},
                error="graph validation failed",
            )

        revision = graph.fingerprint()
        state = prior_state
        if state is not None and (
            state.graph_id != graph.graph_id or state.graph_revision != revision
        ):
            # A different graph or a different revision of the same graph: the
            # prior node results no longer describe this plan.
            state = None
        if state is None:
            state = GraphRunState(
                graph_id=graph.graph_id,
                graph_revision=revision,
                session_id=None if self.link is None else self.link.session_id,
                context_revision=None if self.link is None else self.link.context_revision,
                status=GraphSessionStatus.COMPLETED,
                task_outcome="UNKNOWN",
                parking_completed=False,
                nodes={},
                started_at=_utc_now(),
            )
        else:
            state.session_id = None if self.link is None else self.link.session_id
            state.context_revision = (
                None if self.link is None else self.link.context_revision
            )

        used = {"reobserve": 0, "replan": 0, "retry": 0}
        outputs: dict[str, dict[str, Any]] = {}
        halt: Optional[str] = None
        halt_reason: Optional[str] = None

        while True:
            order = graph.topological_order()
            # Branch sinks (re-observation, alternative planner) are recovery
            # entry points. They are never part of the forward flow: executing
            # them eagerly would burn evidence-capture budget for nothing.
            branch_sinks = {
                str(branch.target_node_id)
                for node in graph.nodes
                for branch in node.branches
                if branch.target_node_id is not None
                and branch.action != BranchAction.RETRY
            }
            updated = False

            for node_id in order:
                node = graph.node(node_id)
                contract = self.registry.get(node.skill_id)
                record = state.nodes.get(node_id)
                if record is None:
                    record = NodeExecution(
                        node_id=node_id,
                        skill_id=node.skill_id,
                        execution_mode=contract.execution_mode,
                    )
                    state.nodes[node_id] = record

                if node_id in branch_sinks and record.state == NodeState.PENDING:
                    record.state = NodeState.SKIPPED
                    record.note = (
                        "branch sink: only executed when a failure branch targets it"
                    )
                    record.finished_at = _utc_now()
                    continue

                if record.state == NodeState.COMPLETED:
                    self._restore_outputs(node, contract, record, outputs)
                    continue

                if record.state in (NodeState.WAITING_KERNEL, NodeState.RUNNING):
                    record = self._resolve_interrupted(record, contract)
                    state.nodes[node_id] = record
                    if record.state != NodeState.COMPLETED:
                        halt = self._halt_status(record.state)
                        halt_reason = record.failure_reason or record.note
                        self._block_downstream(graph, order, node_id, state, halt_reason)
                        break
                    self._restore_outputs(node, contract, record, outputs)
                    continue

                if record.state == NodeState.UNKNOWN:
                    halt = GraphSessionStatus.UNKNOWN
                    halt_reason = record.failure_reason or "unconfirmed prior motion"
                    self._block_downstream(graph, order, node_id, state, halt_reason)
                    break

                blocked_by = [
                    dependency
                    for dependency in node.depends_on
                    if state.nodes.get(dependency) is None
                    or state.nodes[dependency].state != NodeState.COMPLETED
                ]
                if blocked_by:
                    record.state = NodeState.BLOCKED
                    record.failure_reason = (
                        "dependency not completed: " + ", ".join(sorted(blocked_by))
                    )
                    record.finished_at = _utc_now()
                    halt = GraphSessionStatus.BLOCKED
                    halt_reason = record.failure_reason
                    self._block_downstream(graph, order, node_id, state, halt_reason)
                    break

                record.state = NodeState.READY
                outcome, failure_reason, extra = self._execute_node(
                    graph, node, contract, context, outputs, used, state
                )
                record.attempts += 1
                record.outcome = outcome
                record.failure_reason = failure_reason
                record.kernel = extra.get("kernel")
                record.inputs_summary = extra.get("inputs_summary", {})
                record.output_summary = extra.get("output_summary", {})
                record.artifact_refs = tuple(extra.get("artifact_refs", ()))
                record.recovery_action = extra.get("recovery_action")
                record.note = extra.get("note", "")
                record.finished_at = _utc_now()
                if self.link is not None:
                    state.context_revision = self.link.context_revision
                if outcome == FailureState.OK:
                    record.state = NodeState.COMPLETED
                    result = extra.get("result")
                    if isinstance(result, Mapping):
                        outputs[node_id] = {
                            key: value
                            for key, value in result.items()
                            if contract.output_port(key) is not None
                        }
                    self._persist(state)
                    continue

                record.state = self._failure_state(outcome)
                request = extra.get("graph_update_request")
                if request is not None:
                    application, event = self._apply_graph_update(
                        graph, state, context, request, used
                    )
                    if application is not None:
                        # INHERIT/RESET were decided by the graph-update layer:
                        # completed nodes keep their evidence, reset nodes are
                        # PENDING and must execute (and re-authorize) normally.
                        state = application.state
                        state.recovery_events += (event,)
                        graph = application.graph
                        validation = application.validation
                        if application.context is not None:
                            context = application.context
                        outputs = {
                            key: value
                            for key, value in outputs.items()
                            if key in state.completed_node_ids
                        }
                        self._persist(state)
                        updated = True
                        break
                    state.recovery_events += (event,)
                    halt = GraphSessionStatus.SAFE_STOP
                    halt_reason = "graph update rejected: " + ", ".join(
                        event.get("reasons") or ("unknown_reason",)
                    )
                    self._block_downstream(graph, order, node_id, state, halt_reason)
                    break

                halt = self._halt_status(record.state)
                halt_reason = failure_reason or f"node {node_id!r} returned {outcome}"
                self._block_downstream(graph, order, node_id, state, halt_reason)
                break

            if not updated:
                break

        state.status = halt or GraphSessionStatus.COMPLETED
        state.error = halt_reason
        state.context_revision = (
            None if self.link is None else self.link.context_revision
        )
        self._resolve_task_outcome(graph, state)
        state.finished_at = _utc_now()
        self._persist(state)
        return state

    # -- internals -----------------------------------------------------

    def _persist(self, state: GraphRunState) -> None:
        if self.state_path is not None:
            state.write(self.state_path)

    def _apply_graph_update(
        self,
        graph: SkillGraph,
        state: GraphRunState,
        context: Mapping[str, Any],
        request: Mapping[str, Any],
        used: dict[str, int],
    ) -> tuple[Optional[GraphUpdateApplication], dict[str, Any]]:
        """Run the configured replanner; anything unexpected fails closed."""

        event: dict[str, Any] = {
            "event": "graph_update",
            "at": _utc_now(),
            "accepted": False,
        }
        if used["replan"] >= self.budget.max_replan:
            event["reasons"] = ["replan_budget_exhausted"]
            return None, event
        if self.updater is None:
            event["reasons"] = ["no_graph_updater_configured"]
            return None, event
        try:
            application = self.updater(graph, state, context, request)
        except Exception as error:  # noqa: BLE001 - an update must never raise into the run
            event["reasons"] = [
                f"graph_updater_error:{type(error).__name__}: {error}"
            ]
            return None, event
        if not isinstance(application, GraphUpdateApplication):
            event["reasons"] = ["graph_updater_returned_invalid_application"]
            return None, event
        event["metadata"] = dict(application.metadata)
        if not application.accepted:
            event["reasons"] = list(application.reasons) or ["graph_update_rejected"]
            return None, event
        problems = self._update_application_problems(graph, state, application)
        if problems:
            event["reasons"] = problems
            return None, event
        used["replan"] += 1
        event["accepted"] = True
        return application, event

    def _update_application_problems(
        self,
        graph: SkillGraph,
        state: GraphRunState,
        application: GraphUpdateApplication,
    ) -> list[str]:
        """Re-check the application independently of the updater."""

        problems: list[str] = []
        if (
            application.graph is None
            or application.validation is None
            or application.state is None
        ):
            return ["graph_update_application_incomplete"]
        if (
            application.validation.graph_id != application.graph.graph_id
            or application.validation.graph_fingerprint
            != application.graph.fingerprint()
        ):
            problems.append("graph_update_validation_graph_mismatch")
        elif not application.validation.ok:
            problems.append("graph_update_validation_failed")
        if application.state.graph_id != application.graph.graph_id:
            problems.append("graph_update_state_graph_mismatch")
        elif application.state.graph_revision != application.graph.fingerprint():
            problems.append("graph_update_state_revision_mismatch")
        expected_session = (
            self.link.session_id if self.link is not None else state.session_id
        )
        if (
            expected_session is not None
            and application.state.session_id != expected_session
        ):
            problems.append("graph_update_session_changed")
        return problems

    def _halt_status(self, node_state: str) -> str:
        return {
            NodeState.SAFE_STOP: GraphSessionStatus.SAFE_STOP,
            NodeState.UNKNOWN: GraphSessionStatus.UNKNOWN,
            NodeState.FAILED: GraphSessionStatus.FAILED,
            NodeState.BLOCKED: GraphSessionStatus.BLOCKED,
            NodeState.RECOVERY_REQUIRED: GraphSessionStatus.BLOCKED,
        }.get(node_state, GraphSessionStatus.BLOCKED)

    def _failure_state(self, outcome: str) -> str:
        return {
            FailureState.SAFE_STOP: NodeState.SAFE_STOP,
            FailureState.UNKNOWN: NodeState.UNKNOWN,
            FailureState.BLOCKED: NodeState.BLOCKED,
            FailureState.PENDING_EVIDENCE: NodeState.BLOCKED,
            FailureState.AWAITING_KERNEL_AUTHORIZATION: NodeState.WAITING_KERNEL,
            FailureState.EXECUTION_FAILED: NodeState.FAILED,
            FailureState.INVALID_INPUT: NodeState.FAILED,
        }.get(outcome, NodeState.SAFE_STOP)

    def _block_downstream(
        self,
        graph: SkillGraph,
        order: tuple[str, ...],
        node_id: str,
        state: GraphRunState,
        reason: Optional[str],
    ) -> None:
        for other in order:
            if other == node_id:
                continue
            record = state.nodes.get(other)
            if record is not None and record.state in (
                NodeState.COMPLETED,
                NodeState.UNKNOWN,
                NodeState.SAFE_STOP,
                NodeState.FAILED,
            ):
                continue
            if node_id in graph.transitive_dependencies(other):
                if record is None:
                    record = NodeExecution(
                        node_id=other,
                        skill_id=graph.node(other).skill_id,
                        execution_mode=self.registry.get(graph.node(other).skill_id).execution_mode,
                    )
                    state.nodes[other] = record
                record.state = NodeState.BLOCKED
                record.failure_reason = f"upstream halt at {node_id!r}: {reason}"
                record.finished_at = _utc_now()

    def _restore_outputs(
        self,
        node: SkillNode,
        contract: SkillContract,
        record: NodeExecution,
        outputs: dict[str, dict[str, Any]],
    ) -> None:
        restored = {
            port.name: record.output_summary.get(port.name)
            for port in contract.output_schema
            if port.name in record.output_summary
        }
        if restored:
            # Live outputs of inherited nodes are richer than their persisted
            # summaries; keep them when the run continues after an update.
            outputs.setdefault(node.node_id, restored)

    def _resolve_interrupted(
        self, record: NodeExecution, contract: SkillContract
    ) -> NodeExecution:
        """A node was RUNNING/WAITING_KERNEL when the process stopped."""

        kernel = record.kernel
        request_id = None
        if isinstance(kernel, Mapping):
            request_id = kernel.get("request_id")
        elif isinstance(kernel, (list, tuple)) and kernel:
            first = kernel[0]
            request_id = first.get("request_id") if isinstance(first, Mapping) else None
        record.note = (
            "interrupted before the node result was recorded; resolved against "
            "the Kernel session instead of being re-executed"
        )
        if request_id is None or self.link is None:
            record.state = NodeState.UNKNOWN
            record.outcome = FailureState.UNKNOWN
            record.failure_reason = (
                "the node was in flight and no Kernel request id is recorded; "
                "the outcome cannot be confirmed, so it is never re-executed"
            )
            record.finished_at = _utc_now()
            return record
        evidence = self.link.find_execution(str(request_id))
        if evidence is not None and evidence.get("status") == "completed":
            record.state = NodeState.COMPLETED
            record.outcome = FailureState.OK
            record.failure_reason = None
            record.kernel = {
                **(kernel if isinstance(kernel, Mapping) else {}),
                "verified_via_session_history": True,
                "kernel_evidence": evidence,
            }
            record.finished_at = _utc_now()
            return record
        record.state = NodeState.UNKNOWN
        record.outcome = FailureState.UNKNOWN
        record.failure_reason = (
            f"request {request_id!r} has no completed Kernel execution record; "
            "refusing to resubmit a motion whose state is unknown"
        )
        record.kernel = {
            **(kernel if isinstance(kernel, Mapping) else {}),
            "kernel_evidence": evidence,
        }
        record.finished_at = _utc_now()
        return record

    def _executor_for(self, contract: SkillContract) -> Optional[Callable[[Mapping[str, Any]], Mapping[str, Any]]]:
        executor = self.executors.get(contract.skill_id)
        if executor is not None:
            return executor
        # DELEGATED skills carry the real production entry point attached by the
        # session (a KernelMotionDelegate for motion, a stage adapter otherwise).
        if (
            contract.status in (SkillStatus.IMPLEMENTED, SkillStatus.DELEGATED)
            and contract.implementation is not None
        ):
            return contract.implementation
        return None

    def _execute_node(
        self,
        graph: SkillGraph,
        node: SkillNode,
        contract: SkillContract,
        context: Mapping[str, Any],
        outputs: Mapping[str, Mapping[str, Any]],
        used: dict[str, int],
        state: GraphRunState,
    ) -> tuple[str, Optional[str], dict]:
        executor = self._executor_for(contract)
        if executor is None:
            return (
                FailureState.PENDING_EVIDENCE,
                f"skill {contract.skill_id!r} is {contract.status} and has no "
                "executor attached in this session",
                {"note": "integration gap"},
            )
        if contract.execution_mode == SkillMode.MOTION:
            from vln.simulation_motion import SimulationMotionDelegate

            kernel_delegate = isinstance(executor, KernelMotionDelegate)
            simulation_delegate = isinstance(
                executor, SimulationMotionDelegate
            ) and bool(getattr(self.link, "is_simulation_motion_link", False))
            if not (kernel_delegate or simulation_delegate):
                return (
                    FailureState.AWAITING_KERNEL_AUTHORIZATION,
                    "a motion skill may only be executed by a Kernel motion "
                    "delegate or an explicit simulation motion delegate bound "
                    "to a simulation session link",
                    {},
                )
        if contract.execution_mode == SkillMode.MOTION and self.link is None:
            return (
                FailureState.AWAITING_KERNEL_AUTHORIZATION,
                "no Agent-Kernel session link was supplied",
                {},
            )

        try:
            inputs = self._resolve_inputs(node, contract, outputs, context)
        except Exception as error:
            return (
                FailureState.INVALID_INPUT,
                f"cannot bind inputs: {type(error).__name__}: {error}",
                {},
            )
        # Execution-time graph identity for delegates that record the Kernel
        # domain. It is read-only context, never a skill input port.
        inputs = dict(inputs)
        inputs.setdefault("__graph_id__", graph.graph_id)

        attempts = 0
        max_attempts = 1
        retry_branch = node.branch_for(FailureState.SEARCH_LIMIT_REACHED)
        if retry_branch is not None and retry_branch.action == BranchAction.RETRY:
            max_attempts = 1 + max(0, retry_branch.max_attempts)

        while True:
            attempts += 1
            if contract.execution_mode == SkillMode.MOTION:
                state_record = state.nodes.get(node.node_id)
                if state_record is not None:
                    state_record.state = NodeState.WAITING_KERNEL
                    state_record.started_at = _utc_now()
                    self._persist(state)
            try:
                result = executor(dict(inputs))
            except Exception as error:
                return (
                    FailureState.EXECUTION_FAILED,
                    f"{type(error).__name__}: {error}",
                    {"inputs_summary": self._summarize_inputs(inputs)},
                )
            if not isinstance(result, Mapping):
                return (
                    FailureState.EXECUTION_FAILED,
                    f"skill returned {type(result).__name__}, not a mapping",
                    {"inputs_summary": self._summarize_inputs(inputs)},
                )
            outcome = result.get("outcome")
            if not isinstance(outcome, str) or outcome not in FailureState.ALL:
                outcome = FailureState.EXECUTION_FAILED
            if outcome == FailureState.OK:
                missing = [
                    port.name
                    for port in contract.output_schema
                    if port.required and port.name not in result
                ]
                if missing:
                    return (
                        FailureState.EXECUTION_FAILED,
                        f"skill omitted declared outputs: {missing}",
                        {"result": result},
                    )
            extra = {
                "result": result,
                "inputs_summary": self._summarize_inputs(inputs),
                "output_summary": self._summarize_outputs(result, contract),
                "artifact_refs": tuple(result.get("artifact_refs") or ()),
                "kernel": result.get("kernel") or result.get("kernel_executions"),
                "graph_update_request": result.get("graph_update_request"),
                "attempts": attempts,
            }
            if outcome == FailureState.OK:
                return FailureState.OK, None, extra

            failure_reason = result.get("failure_reason") or result.get("reason")
            if isinstance(failure_reason, (list, tuple)):
                failure_reason = "; ".join(str(item) for item in failure_reason)
            if (
                outcome == FailureState.SEARCH_LIMIT_REACHED
                and attempts < max_attempts
            ):
                used["retry"] += 1
                if used["retry"] <= self.budget.max_retry:
                    continue
            handled, handled_reason, handled_extra = self._handle_failure(
                graph, node, contract, outcome, failure_reason, inputs, outputs,
                context, used, state, extra,
            )
            if handled is not None:
                return handled, handled_reason, handled_extra
            return outcome, failure_reason or f"{contract.skill_id} returned {outcome}", extra

    def _handle_failure(
        self,
        graph: SkillGraph,
        node: SkillNode,
        contract: SkillContract,
        outcome: str,
        failure_reason: Optional[str],
        inputs: Mapping[str, Any],
        outputs: Mapping[str, Mapping[str, Any]],
        context: Mapping[str, Any],
        used: dict[str, int],
        state: GraphRunState,
        extra: dict,
    ) -> tuple[Optional[str], Optional[str], dict]:
        """Apply a declared branch or classify the failure into a recovery."""

        branch = node.branch_for(outcome)
        record = state.nodes.get(node.node_id)
        if record is not None:
            record.kernel = extra.get("kernel")

        if branch is not None and branch.action in (
            BranchAction.REOBSERVE,
            BranchAction.ALT_PLAN,
        ):
            key = "reobserve" if branch.action == BranchAction.REOBSERVE else "replan"
            if used[key] >= (
                self.budget.max_reobserve if key == "reobserve" else self.budget.max_replan
            ):
                return (
                    FailureState.SAFE_STOP,
                    f"{outcome}: recovery budget for {key} exhausted",
                    {**extra, "recovery_action": RecoveryAction.SAFE_STOP},
                )
            used[key] += 1
            target = graph.node(str(branch.target_node_id))
            target_contract = self.registry.get(target.skill_id)
            target_executor = self._executor_for(target_contract)
            event = {
                "kind": key,
                "node_id": node.node_id,
                "outcome": outcome,
                "target_node_id": target.node_id,
                "target_skill_id": target.skill_id,
                "reason": failure_reason,
                "context_revision_before": (
                    None if self.link is None else self.link.context_revision
                ),
                "at": _utc_now(),
            }
            if target_executor is None:
                event["status"] = "unavailable"
                state.recovery_events += (event,)
                return (
                    FailureState.SAFE_STOP,
                    f"{outcome}: recovery skill {target.skill_id!r} is "
                    f"{target_contract.status} with no executor",
                    {**extra, "recovery_action": RecoveryAction.SAFE_STOP},
                )
            if record is not None:
                record.state = NodeState.RECOVERY_REQUIRED
                record.recovery_action = key
                self._persist(state)
            try:
                target_inputs = self._resolve_inputs(
                    target, target_contract, outputs, context
                )
                target_result = target_executor(dict(target_inputs))
            except Exception as error:
                event["status"] = "failed"
                event["error"] = f"{type(error).__name__}: {error}"
                state.recovery_events += (event,)
                return (
                    FailureState.SAFE_STOP,
                    f"{outcome}: recovery {key} failed: {event['error']}",
                    {**extra, "recovery_action": RecoveryAction.SAFE_STOP},
                )
            target_outcome = (
                target_result.get("outcome")
                if isinstance(target_result, Mapping)
                else None
            )
            event["status"] = (
                "ok" if target_outcome == FailureState.OK else str(target_outcome)
            )
            event["target_outcome"] = target_outcome
            event["target_artifacts"] = list(
                (target_result or {}).get("artifact_refs") or ()
            )
            revision_after = None
            if self.link is not None:
                try:
                    session_record = self.link.session_get()
                    revision_after = session_record.get("context_revision")
                    self.link.context_revision = revision_after
                except Exception as error:
                    event["session_get_error"] = f"{type(error).__name__}: {error}"
            event["context_revision_after"] = revision_after
            state.recovery_events += (event,)
            if target_outcome != FailureState.OK:
                return (
                    FailureState.SAFE_STOP,
                    f"{outcome}: recovery {key} did not produce new evidence "
                    f"({target_outcome})",
                    {**extra, "recovery_action": RecoveryAction.SAFE_STOP},
                )
            # Re-observation produced new evidence: invalidate verification
            # results that were established under the older context revision.
            invalidated = self._invalidate_stale_verifications(graph, node, state)
            event["invalidated_nodes"] = invalidated
            self._persist(state)
            return (
                FailureState.UNKNOWN if key == "reobserve" else FailureState.SAFE_STOP,
                (
                    f"{outcome}: re-observed; the node must be recomposed and "
                    "revalidated before another attempt"
                    if key == "reobserve"
                    else f"{outcome}: alternative plan produced but not adopted "
                    "without revalidation"
                ),
                {**extra, "recovery_action": key},
            )

        if branch is not None and branch.action == BranchAction.RETRY:
            return (
                FailureState.SAFE_STOP,
                f"{outcome}: bounded retry exhausted",
                {**extra, "recovery_action": RecoveryAction.SAFE_STOP},
            )

        action = self._classify_recovery(contract, outcome, failure_reason)
        return (
            None,
            None,
            {**extra, "recovery_action": action},
        ) if action == RecoveryAction.NONE else (
            self._outcome_for_action(action, outcome),
            failure_reason or f"{outcome} -> {action}",
            {**extra, "recovery_action": action},
        )

    def _outcome_for_action(self, action: str, outcome: str) -> str:
        if action == RecoveryAction.BLOCK:
            return FailureState.BLOCKED
        if outcome in FailureState.FAILURES:
            return outcome
        return FailureState.SAFE_STOP

    def _classify_recovery(
        self, contract: SkillContract, outcome: str, failure_reason: Optional[str]
    ) -> str:
        """Map a real failure onto a bounded recovery action."""

        reason = (failure_reason or "").lower()
        if contract.execution_mode == SkillMode.MOTION:
            if outcome == FailureState.UNKNOWN:
                return RecoveryAction.NONE  # never retry an unconfirmed motion
            if "denied" in reason or "revision" in reason or "permit" in reason:
                return RecoveryAction.BLOCK
            if "stale" in reason or "frame" in reason or "observation" in reason:
                return RecoveryAction.REOBSERVE
            return RecoveryAction.SAFE_STOP
        if outcome == FailureState.UNKNOWN and (
            "observation" in reason or "frame" in reason or "evidence" in reason
        ):
            return RecoveryAction.REOBSERVE
        if outcome in (FailureState.NO_PATH, FailureState.INFEASIBLE):
            return RecoveryAction.REPLAN
        return RecoveryAction.NONE

    def _invalidate_stale_verifications(
        self, graph: SkillGraph, node: SkillNode, state: GraphRunState
    ) -> list[str]:
        invalidated: list[str] = []
        pending = {
            node_id
            for node_id, record in state.nodes.items()
            if record.state not in (NodeState.COMPLETED,)
        }
        for node_id, record in state.nodes.items():
            if record.state != NodeState.COMPLETED:
                continue
            contract = self.registry.try_get(record.skill_id)
            if contract is None or contract.execution_mode != SkillMode.VERIFY:
                continue
            dependents = graph.dependents_of(node_id)
            if not (dependents & pending):
                continue
            record.state = NodeState.PENDING
            record.outcome = None
            record.note = (
                "invalidated: new observation evidence changed the session "
                "context revision after this verification completed"
            )
            invalidated.append(node_id)
        return invalidated

    def _resolve_inputs(
        self,
        node: SkillNode,
        contract: SkillContract,
        outputs: Mapping[str, Mapping[str, Any]],
        context: Mapping[str, Any],
    ) -> dict[str, Any]:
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
            else:
                source_id = binding.source_node_id or ""
                output_name = binding.source_output or ""
                if source_id not in outputs or output_name not in outputs[source_id]:
                    raise KeyError(f"missing output {binding.ref!r}")
                resolved[binding.port] = outputs[source_id][output_name]
        return resolved

    def _summarize_inputs(self, inputs: Mapping[str, Any]) -> dict:
        return {name: summarize(value, max_depth=2) for name, value in inputs.items()}

    def _summarize_outputs(
        self, result: Mapping[str, Any], contract: SkillContract
    ) -> dict:
        summary: dict[str, Any] = {}
        for port in contract.output_schema:
            if port.name in result:
                summary[port.name] = summarize(result[port.name], max_depth=3)
        if "summary" in result:
            summary["skill_summary"] = summarize(result["summary"], max_depth=3)
        return summary

    def _resolve_task_outcome(self, graph: SkillGraph, state: GraphRunState) -> None:
        """Only the completion gate may report PARKING_COMPLETED."""

        state.parking_completed = False
        if state.status == GraphSessionStatus.SAFE_STOP:
            state.task_outcome = "SAFE_STOP"
            return
        gate_node_id = None
        for node in graph.nodes:
            contract = self.registry.try_get(node.skill_id)
            if contract is not None and contract.terminal_role == TerminalRole.COMPLETION_GATE:
                gate_node_id = node.node_id
        if gate_node_id is None:
            state.task_outcome = "UNKNOWN"
            return
        record = state.nodes.get(gate_node_id)
        if record is None or record.state != NodeState.COMPLETED:
            state.task_outcome = "UNKNOWN"
            return
        summary = record.output_summary or {}
        decision = summary.get("decision")
        # Mirrors the ParkingCompletionGate decision; it never originates here.
        completed = bool(summary.get("parking_completed")) and bool(
            decision == CompletionStage.COMPLETED
        )
        state.parking_completed = completed
        state.task_outcome = str(decision or "NOT_COMPLETED")
