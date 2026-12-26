"""CAP-15-03-04-02-01: dependency-driven incremental graph execution.

A full requirement graph cannot be parameter-instantiated before its upstream
motion outputs exist: CAP-15-03-03 correctly refuses ``from_node`` bindings whose
producer has not run. This module executes the same plan in real dependency
frontiers instead of loosening that rule:

    full validated graph → ready frontier → stage composition (frontier only)
    → instantiate (upstream produced outputs become deferred context evidence)
    → dispatch_instantiated_graph → existing GraphSessionRunner
    → real node states/outputs → next frontier

Each stage is a genuine sub-composition of the *same* extraction provenance
(target identity and plan digest are carried unchanged and cross-checked). The
module owns no session, no vehicle control and no completion authority; it only
selects the next executable frontier and feeds the existing production chain.

Known boundary: cross-stage values are the runtime's persisted
``output_summary`` (the same representation the existing CAP-13 resume path
restores). Full in-process objects are not re-created; callers that need them
must keep the producing process alive, exactly as before.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Optional

from .graph import BindingKind, SkillGraph
from .kernel_dispatch import KernelSessionLink
from .parameter_instantiation import (
    IDENTITY_FIELDS,
    InstantiationStatus,
    ParameterEvidence,
    ParameterSourceKind,
    instantiate_requirement_graph,
)
from .production_dispatch import (
    ProductionDispatchDecision,
    dispatch_instantiated_graph,
)
from .registry import SkillRegistry
from .requirement_composition import (
    RequirementComposition,
    RequirementCompositionStatus,
    compose_requirement_graph,
)
from .requirement_extraction import (
    RequirementExtraction,
    RequirementExtractionStatus,
)
from .session_runtime import GraphRunState, GraphSessionStatus, NodeState

__all__ = [
    "IncrementalExecutionResult",
    "IncrementalExecutionStatus",
    "IncrementalStage",
    "execute_incremental_graph",
]


class IncrementalExecutionStatus:
    #: Every node of the plan graph completed with a real execution result.
    COMPLETED = "GRAPH_COMPLETED"
    #: Not finished and not failed: a stage limit stopped the run.
    INCOMPLETE = "INCOMPLETE"
    #: The plan/frontier/session/evidence cannot be executed as-is.
    BLOCKED = "BLOCKED"
    FAILED = "FAILED"
    SAFE_STOP = "SAFE_STOP"
    UNKNOWN = "UNKNOWN"

    ALL = frozenset(
        {COMPLETED, INCOMPLETE, BLOCKED, FAILED, SAFE_STOP, UNKNOWN}
    )


_NODE_STATE_TO_STATUS = {
    NodeState.SAFE_STOP: IncrementalExecutionStatus.SAFE_STOP,
    NodeState.UNKNOWN: IncrementalExecutionStatus.UNKNOWN,
    NodeState.BLOCKED: IncrementalExecutionStatus.BLOCKED,
    NodeState.FAILED: IncrementalExecutionStatus.FAILED,
}

_RUN_STATUS_TO_STATUS = {
    GraphSessionStatus.SAFE_STOP: IncrementalExecutionStatus.SAFE_STOP,
    GraphSessionStatus.UNKNOWN: IncrementalExecutionStatus.UNKNOWN,
    GraphSessionStatus.BLOCKED: IncrementalExecutionStatus.BLOCKED,
    GraphSessionStatus.FAILED: IncrementalExecutionStatus.FAILED,
    GraphSessionStatus.INVALID_GRAPH: IncrementalExecutionStatus.BLOCKED,
}

_SESSION_LEVEL_KINDS = frozenset(
    {
        ParameterSourceKind.SESSION_OBSERVATION,
        ParameterSourceKind.RUNTIME_QUERY,
    }
)


@dataclass(frozen=True)
class IncrementalStage:
    """One executed dependency frontier and its production dispatch record."""

    index: int
    frontier: tuple[str, ...]
    graph_id: str
    graph_fingerprint: str
    parent_graph_id: str
    parent_graph_fingerprint: str
    session_id: str
    context_revision: Optional[int]
    decision: ProductionDispatchDecision
    node_states: Mapping[str, str]
    outputs: Mapping[str, Mapping[str, Any]]
    parameters: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    parameter_sources: Mapping[str, Mapping[str, str]] = field(
        default_factory=dict
    )

    def to_metadata(self) -> dict:
        return {
            "index": self.index,
            "frontier": list(self.frontier),
            "graph_id": self.graph_id,
            "graph_fingerprint": self.graph_fingerprint,
            "parent_graph_id": self.parent_graph_id,
            "parent_graph_fingerprint": self.parent_graph_fingerprint,
            "session_id": self.session_id,
            "context_revision": self.context_revision,
            "node_states": dict(self.node_states),
            "outputs": {
                node_id: dict(values) for node_id, values in self.outputs.items()
            },
            "parameters": {
                node_id: dict(values) for node_id, values in self.parameters.items()
            },
            "parameter_sources": {
                node_id: dict(values)
                for node_id, values in self.parameter_sources.items()
            },
            "dispatch": self.decision.to_metadata(),
        }


@dataclass(frozen=True)
class IncrementalExecutionResult:
    """The whole incremental run; never a parking-completion claim."""

    status: str
    graph_id: str
    graph_fingerprint: str
    session_id: str
    stages: tuple[IncrementalStage, ...] = ()
    completed_nodes: tuple[str, ...] = ()
    pending_nodes: tuple[str, ...] = ()
    outputs: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    reasons: tuple[str, ...] = ()
    parking_completed: bool = False

    def __post_init__(self) -> None:
        if self.status not in IncrementalExecutionStatus.ALL:
            raise ValueError(f"unknown incremental status {self.status!r}")
        if self.parking_completed:
            raise ValueError(
                "incremental execution never issues a parking completion claim"
            )

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.incremental_execution.v1",
            "status": self.status,
            "graph_id": self.graph_id,
            "graph_fingerprint": self.graph_fingerprint,
            "session_id": self.session_id,
            "completed_nodes": list(self.completed_nodes),
            "pending_nodes": list(self.pending_nodes),
            "outputs": {
                node_id: dict(values) for node_id, values in self.outputs.items()
            },
            "stages": [stage.to_metadata() for stage in self.stages],
            "reasons": list(self.reasons),
            "parking_completed": False,
            "kernel_authorization_granted": False,
            "semantic_note": (
                "dependency-frontier execution only; final verification and "
                "PARKING_COMPLETED stay with the existing completion chain"
            ),
        }


# --------------------------------------------------------------------------- #
# Small helpers
# --------------------------------------------------------------------------- #


def _reasons(values) -> tuple[str, ...]:
    return tuple(dict.fromkeys(str(item) for item in values))


def _text(value: Any) -> str:
    return "" if value is None else str(value).strip()


def _resolve(context: Mapping[str, Any], path: str) -> Any:
    current: Any = context
    for part in path.split("."):
        if not isinstance(current, Mapping) or part not in current:
            raise KeyError(path)
        current = current[part]
    return current


def _copy_context(value: Any) -> Any:
    if isinstance(value, Mapping):
        return {key: _copy_context(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_copy_context(item) for item in value]
    return value


def _unwrap(value: Any) -> Any:
    if isinstance(value, ParameterEvidence):
        return _unwrap(value.value)
    if isinstance(value, Mapping):
        return {key: _unwrap(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_unwrap(item) for item in value]
    return value


def _refresh_session_evidence(
    value: Any, *, session_id: str, revision: int
) -> Any:
    """Re-stamp session-level evidence onto the live Kernel revision.

    Only the revision stamp changes; the identity, plan digest and value are
    kept. Scene/plan evidence is deliberately *not* refreshed: the plan digest
    is what pins it, and any real re-observation must go through the recovery
    path instead of this module.
    """

    if isinstance(value, ParameterEvidence):
        if (
            value.source_kind in _SESSION_LEVEL_KINDS
            and value.observation_revision is not None
        ):
            return replace(
                value,
                observation_revision=revision,
                evidence_ref=f"live-session:{session_id}:{revision}",
            )
        return value
    if isinstance(value, Mapping):
        return {
            key: _refresh_session_evidence(
                item, session_id=session_id, revision=revision
            )
            for key, item in value.items()
        }
    if isinstance(value, (list, tuple)):
        return [
            _refresh_session_evidence(
                item, session_id=session_id, revision=revision
            )
            for item in value
        ]
    return value


def _with_upstream_outputs(
    context: Mapping[str, Any],
    outputs: Mapping[str, Mapping[str, Any]],
    *,
    identity: Mapping[str, str],
    digest: str,
    stage_index: int,
) -> dict:
    copied = _copy_context(context)
    upstream = copied.setdefault("upstream", {})
    for node_id, produced in outputs.items():
        bucket = upstream.setdefault(node_id, {})
        for port, value in produced.items():
            bucket[port] = ParameterEvidence(
                value=value,
                source_kind=ParameterSourceKind.EXECUTION_OUTPUT,
                source=f"incremental-stage:{stage_index}:{node_id}",
                evidence_ref=f"graph-run:{stage_index}:{node_id}.{port}",
                target_identity=dict(identity),
                plan_digest=digest,
            )
    return copied


def _trusted_provenance(
    extraction: RequirementExtraction,
    composition: RequirementComposition,
    *,
    expected_identity: Mapping[str, str],
    expected_digest: str,
) -> tuple[str, ...]:
    reasons: list[str] = []
    if not isinstance(expected_identity, Mapping):
        reasons.append("EXPECTED_IDENTITY_INVALID")
        expected_identity = {}
    for item in IDENTITY_FIELDS:
        if not _text(expected_identity.get(item)):
            reasons.append(f"EXPECTED_IDENTITY_INCOMPLETE:{item}")
    if not _text(expected_digest):
        reasons.append("EXPECTED_DIGEST_MISSING")

    for label, identity in (
        ("EXTRACTION", extraction.target_identity),
        (
            "COMPOSITION",
            composition.provenance.get("target_identity") or {},
        ),
    ):
        for item in IDENTITY_FIELDS:
            if _text(identity.get(item)) != _text(expected_identity.get(item)):
                reasons.append(f"TRUSTED_IDENTITY_MISMATCH:{label}:{item}")
    if _text(extraction.source_plan_digest) != _text(expected_digest):
        reasons.append("TRUSTED_DIGEST_MISMATCH:EXTRACTION")
    if _text(composition.provenance.get("source_plan_digest")) != _text(
        expected_digest
    ):
        reasons.append("TRUSTED_DIGEST_MISMATCH:COMPOSITION")
    return _reasons(reasons)


def _prior_completed(
    graph: SkillGraph, prior_state: Optional[GraphRunState]
) -> tuple[tuple[str, ...], dict[str, dict[str, Any]], tuple[str, ...]]:
    """Validate a supplied prior state and return completed nodes + outputs."""

    if prior_state is None:
        return (), {}, ()
    if not isinstance(prior_state, GraphRunState):
        return (), {}, ("PRIOR_STATE_INVALID",)
    if (
        prior_state.graph_id != graph.graph_id
        or prior_state.graph_revision != graph.fingerprint()
    ):
        return (), {}, ("PRIOR_STATE_GRAPH_MISMATCH",)

    records = prior_state.nodes or {}
    if not isinstance(records, Mapping):
        return (), {}, ("PRIOR_STATE_INVALID",)

    reasons: list[str] = []
    completed: list[str] = []
    outputs: dict[str, dict[str, Any]] = {}
    known = set(graph.node_ids)
    for node_id, record in records.items():
        if node_id not in known:
            reasons.append(f"PRIOR_STATE_UNKNOWN_NODE:{node_id}")
            continue
        if getattr(record, "state", None) != NodeState.COMPLETED:
            continue
        completed.append(node_id)
        outputs[node_id] = dict(getattr(record, "output_summary", {}) or {})

    completed_set = set(completed)
    for node_id in completed:
        for dependency in graph.node(node_id).depends_on:
            if dependency not in completed_set:
                reasons.append(
                    f"PRIOR_STATE_DEPENDENCY_GAP:{node_id}:{dependency}"
                )

    return tuple(completed), outputs, _reasons(reasons)


def _frontier(
    graph: SkillGraph, completed: set[str]
) -> tuple[str, ...]:
    """Nodes whose every declared dependency is really completed."""

    order = graph.topological_order()
    return tuple(
        node_id
        for node_id in order
        if node_id not in completed
        and all(
            dependency in completed
            for dependency in graph.node(node_id).depends_on
        )
    )


def _missing_upstream_outputs(
    graph: SkillGraph,
    nodes: tuple[str, ...],
    completed: set[str],
    outputs: Mapping[str, Mapping[str, Any]],
) -> tuple[str, ...]:
    reasons: list[str] = []
    for node_id in nodes:
        node = graph.node(node_id)
        for binding in node.inputs:
            if binding.kind != BindingKind.NODE:
                continue
            source_id = binding.source_node_id or ""
            source_output = binding.source_output or ""
            if source_id not in completed:
                reasons.append(
                    f"UPSTREAM_NOT_COMPLETED:{node_id}:{source_id}"
                )
                continue
            if source_output not in outputs.get(source_id, {}):
                reasons.append(
                    f"UPSTREAM_OUTPUT_MISSING:{node_id}:"
                    f"{source_id}.{source_output}"
                )
    return _reasons(reasons)


def _stage_extraction(
    extraction: RequirementExtraction,
    frontier: tuple[str, ...],
    graph: SkillGraph,
) -> RequirementExtraction:
    requirement_ids = {
        graph.node(node_id).metadata.get("requirement_id")
        for node_id in frontier
    }
    requirements = tuple(
        item
        for item in extraction.requirements
        if item.requirement_id in requirement_ids
    )
    kept = {item.requirement_id for item in requirements}
    dependencies = tuple(
        (before, after)
        for before, after in extraction.dependencies
        if before in kept and after in kept
    )
    return replace(
        extraction, requirements=requirements, dependencies=dependencies
    )


def _stage_provenance_reasons(
    stage_composition: RequirementComposition,
    *,
    expected_identity: Mapping[str, str],
    expected_digest: str,
) -> tuple[str, ...]:
    """The stage must keep the parent plan's identity and digest, not re-derive it."""

    reasons: list[str] = []
    provenance = stage_composition.provenance or {}
    identity = provenance.get("target_identity") or {}
    for item in IDENTITY_FIELDS:
        if _text(identity.get(item)) != _text(expected_identity.get(item)):
            reasons.append(f"STAGE_IDENTITY_MISMATCH:{item}")
    if _text(provenance.get("source_plan_digest")) != _text(expected_digest):
        reasons.append("STAGE_DIGEST_MISMATCH")
    return _reasons(reasons)


def _stage_fidelity_reasons(
    parent: SkillGraph,
    stage_graph: SkillGraph,
    frontier: tuple[str, ...],
    completed: set[str],
) -> tuple[str, ...]:
    reasons: list[str] = []
    stage_ids = set(stage_graph.node_ids)
    if stage_ids != set(frontier):
        missing = sorted(set(frontier) - stage_ids)
        extra = sorted(stage_ids - set(frontier))
        reasons.append(
            f"STAGE_GRAPH_NODE_SET_MISMATCH:missing={missing},extra={extra}"
        )
    for node_id in sorted(stage_ids & set(parent.node_ids)):
        parent_node = parent.node(node_id)
        stage_node = stage_graph.node(node_id)
        if parent_node.skill_id != stage_node.skill_id:
            reasons.append(f"STAGE_GRAPH_SKILL_MISMATCH:{node_id}")
        if parent_node.skill_version != stage_node.skill_version:
            reasons.append(f"STAGE_GRAPH_VERSION_MISMATCH:{node_id}")
        if (
            parent_node.metadata.get("requirement_id")
            != stage_node.metadata.get("requirement_id")
        ):
            reasons.append(f"STAGE_GRAPH_REQUIREMENT_MISMATCH:{node_id}")
        unmet = [
            dependency
            for dependency in parent_node.depends_on
            if dependency not in completed
        ]
        if unmet:
            reasons.append(
                f"STAGE_GRAPH_UNMET_DEPENDENCY:{node_id}:"
                + ",".join(sorted(unmet))
            )
    return _reasons(reasons)


# --------------------------------------------------------------------------- #
# Production incremental entry
# --------------------------------------------------------------------------- #


def execute_incremental_graph(
    extraction: RequirementExtraction,
    composition: RequirementComposition,
    registry: SkillRegistry,
    runtime: Any,
    *,
    link: KernelSessionLink,
    context: Mapping[str, Any],
    expected_identity: Mapping[str, str],
    expected_digest: str,
    expected_session_id: str,
    observation_revision: Optional[int],
    facts: Optional[Mapping[str, str]] = None,
    context_types: Optional[Mapping[str, str]] = None,
    prior_state: Optional[GraphRunState] = None,
    max_stages: Optional[int] = None,
) -> IncrementalExecutionResult:
    """Execute a fresh or resumed plan graph frontier by frontier.

    ``context`` is the evidence-wrapped production context (plan artifacts,
    session evidence, ...). Actual outputs of already executed nodes are added
    as ``EXECUTION_OUTPUT`` evidence and are the only source of ``upstream.*``
    execution values. Every stage goes through
    :func:`dispatch_instantiated_graph`; this function never dispatches a
    motion skill itself.
    """

    if not isinstance(extraction, RequirementExtraction):
        raise TypeError("extraction must be a RequirementExtraction")
    if not isinstance(composition, RequirementComposition):
        raise TypeError("composition must be a RequirementComposition")
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    if not isinstance(link, KernelSessionLink):
        raise TypeError("link must be a KernelSessionLink")
    if not isinstance(context, Mapping):
        raise TypeError("context must be a mapping")
    if max_stages is not None and (
        type(max_stages) is not int or max_stages < 1
    ):
        raise ValueError("max_stages must be a positive int or None")

    graph = composition.graph
    graph_id = "" if graph is None else graph.graph_id
    graph_fingerprint = "" if graph is None else graph.fingerprint()

    early: list[str] = []
    if extraction.status != RequirementExtractionStatus.READY:
        early.append(f"EXTRACTION_NOT_READY:{extraction.status}")
    if composition.status != RequirementCompositionStatus.VALIDATED:
        early.append(f"COMPOSITION_NOT_VALIDATED:{composition.status}")
    if graph is None:
        early.append("COMPOSITION_GRAPH_MISSING")
    if early:
        return IncrementalExecutionResult(
            status=IncrementalExecutionStatus.BLOCKED,
            graph_id=graph_id,
            graph_fingerprint=graph_fingerprint,
            session_id=link.session_id,
            reasons=_reasons(early),
        )

    early = list(_trusted_provenance(
        extraction,
        composition,
        expected_identity=expected_identity,
        expected_digest=expected_digest,
    ))
    if _text(expected_session_id) != link.session_id:
        early.append(
            f"SESSION_IDENTITY_MISMATCH:"
            f"{_text(expected_session_id)}!={link.session_id}"
        )
    runtime_link = getattr(runtime, "link", None)
    if runtime_link is not link:
        early.append("RUNTIME_SESSION_MISMATCH")
    if type(observation_revision) is not int:
        early.append("OBSERVATION_REVISION_NOT_DECLARED")

    try:
        record = link.session_get()
    except Exception as error:  # noqa: BLE001 - reported, never hidden
        early.append(f"SESSION_UNAVAILABLE:{type(error).__name__}")
        record = None
    if record is not None:
        if not record.get("accepted"):
            early.append("SESSION_NOT_ACTIVE")
        if record.get("session_state") != "READY":
            early.append(
                f"SESSION_STATE_NOT_READY:{record.get('session_state')}"
            )
        live_revision = record.get("context_revision")
        if type(live_revision) is not int:
            early.append("SESSION_REVISION_UNAVAILABLE")
        elif type(observation_revision) is int and observation_revision != live_revision:
            early.append(
                f"OBSERVATION_REVISION_STALE:"
                f"{observation_revision}!={live_revision}"
            )
    if early:
        return IncrementalExecutionResult(
            status=IncrementalExecutionStatus.BLOCKED,
            graph_id=graph_id,
            graph_fingerprint=graph_fingerprint,
            session_id=link.session_id,
            reasons=_reasons(early),
        )

    completed_nodes, outputs, prior_reasons = _prior_completed(
        graph, prior_state
    )
    if prior_state is not None:
        prior_session = getattr(prior_state, "session_id", None)
        if prior_session is None:
            prior_reasons = prior_reasons + (
                "PRIOR_STATE_SESSION_UNVERIFIABLE",
            )
        elif prior_session != link.session_id:
            prior_reasons = prior_reasons + (
                f"PRIOR_STATE_SESSION_MISMATCH:"
                f"{prior_session}!={link.session_id}",
            )
    if prior_reasons:
        return IncrementalExecutionResult(
            status=IncrementalExecutionStatus.BLOCKED,
            graph_id=graph_id,
            graph_fingerprint=graph_fingerprint,
            session_id=link.session_id,
            completed_nodes=completed_nodes,
            pending_nodes=tuple(
                node_id
                for node_id in graph.node_ids
                if node_id not in set(completed_nodes)
            ),
            outputs=dict(outputs),
            reasons=_reasons(prior_reasons),
        )

    completed = set(completed_nodes)
    accumulated_outputs: dict[str, dict[str, Any]] = {
        node_id: dict(values) for node_id, values in outputs.items()
    }
    stages: list[IncrementalStage] = []
    last_revision: Optional[int] = None

    while True:
        remaining = [item for item in graph.node_ids if item not in completed]
        if not remaining:
            return IncrementalExecutionResult(
                status=IncrementalExecutionStatus.COMPLETED,
                graph_id=graph_id,
                graph_fingerprint=graph_fingerprint,
                session_id=link.session_id,
                stages=tuple(stages),
                completed_nodes=tuple(
                    item for item in graph.node_ids if item in completed
                ),
                pending_nodes=(),
                outputs={node_id: dict(values) for node_id, values in accumulated_outputs.items()},
                reasons=(),
            )

        if max_stages is not None and len(stages) >= max_stages:
            return IncrementalExecutionResult(
                status=IncrementalExecutionStatus.INCOMPLETE,
                graph_id=graph_id,
                graph_fingerprint=graph_fingerprint,
                session_id=link.session_id,
                stages=tuple(stages),
                completed_nodes=tuple(
                    item for item in graph.node_ids if item in completed
                ),
                pending_nodes=tuple(remaining),
                outputs={node_id: dict(values) for node_id, values in accumulated_outputs.items()},
                reasons=(f"STAGE_LIMIT_REACHED:{max_stages}",),
            )

        try:
            record = link.session_get()
        except Exception as error:  # noqa: BLE001
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                (f"SESSION_UNAVAILABLE:{type(error).__name__}",),
            )
        if not record.get("accepted") or record.get("session_state") != "READY":
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                (
                    "SESSION_NOT_ACTIVE"
                    if not record.get("accepted")
                    else f"SESSION_STATE_NOT_READY:{record.get('session_state')}",
                ),
            )
        current_revision = record.get("context_revision")
        if type(current_revision) is not int:
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                ("SESSION_REVISION_UNAVAILABLE",),
            )
        if last_revision is not None and current_revision < last_revision:
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                (
                    f"SESSION_REVISION_REGRESSED:"
                    f"{current_revision}<{last_revision}",
                ),
            )
        last_revision = current_revision

        frontier = _frontier(graph, completed)
        if not frontier:
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                ("NO_EXECUTABLE_FRONTIER",),
            )
        missing = _missing_upstream_outputs(
            graph, frontier, completed, accumulated_outputs
        )
        if missing:
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                missing,
            )

        stage_extraction = _stage_extraction(extraction, frontier, graph)
        stage_composition = compose_requirement_graph(
            stage_extraction,
            registry,
            facts=facts,
            context_types=context_types,
        )
        if (
            stage_composition.status
            != RequirementCompositionStatus.VALIDATED
            or stage_composition.graph is None
        ):
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                _reasons(
                    (
                        f"STAGE_COMPOSITION_NOT_VALIDATED:"
                        f"{stage_composition.status}",
                        *stage_composition.unresolved_requirements,
                    )
                ),
            )
        stage_graph = stage_composition.graph
        fidelity = _stage_fidelity_reasons(
            graph, stage_graph, frontier, completed
        ) + _stage_provenance_reasons(
            stage_composition,
            expected_identity=expected_identity,
            expected_digest=expected_digest,
        )
        if fidelity:
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs, fidelity,
            )

        stage_evidence = _with_upstream_outputs(
            _refresh_session_evidence(
                context,
                session_id=link.session_id,
                revision=current_revision,
            ),
            accumulated_outputs,
            identity=expected_identity,
            digest=expected_digest,
            stage_index=len(stages),
        )
        stage_runner_context = _unwrap(stage_evidence)

        try:
            stage_instantiation = instantiate_requirement_graph(
                stage_composition,
                registry,
                context=stage_evidence,
                node_outputs={},
                facts=facts,
                context_types=context_types,
            )
        except Exception as error:  # noqa: BLE001
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                (f"STAGE_INSTANTIATION_ERROR:{type(error).__name__}",),
            )
        if stage_instantiation.status != InstantiationStatus.READY_FOR_EXECUTION:
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                _reasons(
                    (
                        f"STAGE_INSTANTIATION_NOT_READY:"
                        f"{stage_instantiation.status}",
                        *stage_instantiation.unresolved_required,
                    )
                ),
            )

        decision = dispatch_instantiated_graph(
            stage_composition,
            stage_instantiation,
            registry,
            runtime,
            link=link,
            context=stage_runner_context,
            expected_identity=expected_identity,
            expected_digest=expected_digest,
            expected_session_id=expected_session_id,
            observation_revision=current_revision,
            facts=facts,
            context_types=context_types,
            prior_state=None,
            session_record=record,
        )

        parameters = {
            node.node_id: {
                item.port: item.value for item in node.parameters
            }
            for node in stage_instantiation.nodes
        }
        parameter_sources = {
            node.node_id: {
                item.port: item.source_kind for item in node.parameters
            }
            for node in stage_instantiation.nodes
        }

        if not decision.accepted or decision.submission is None:
            stages.append(
                IncrementalStage(
                    index=len(stages),
                    frontier=frontier,
                    graph_id=stage_graph.graph_id,
                    graph_fingerprint=stage_graph.fingerprint(),
                    parent_graph_id=graph_id,
                    parent_graph_fingerprint=graph_fingerprint,
                    session_id=link.session_id,
                    context_revision=current_revision,
                    decision=decision,
                    node_states={},
                    outputs={},
                    parameters=parameters,
                    parameter_sources=parameter_sources,
                )
            )
            return _stop(
                IncrementalExecutionStatus.BLOCKED,
                graph, link, stages, completed, accumulated_outputs,
                decision.reasons or ("PREDISPATCH_REJECTED",),
            )

        run_state = decision.submission.run_state
        node_states: dict[str, str] = {}
        stage_outputs: dict[str, dict[str, Any]] = {}
        failed_status: Optional[str] = None
        for node_id in frontier:
            record_node = None if run_state is None else (
                getattr(run_state, "nodes", {}) or {}
            ).get(node_id)
            state = (
                NodeState.PENDING
                if record_node is None
                else getattr(record_node, "state", NodeState.UNKNOWN)
            )
            node_states[node_id] = state
            if state == NodeState.COMPLETED:
                stage_outputs[node_id] = dict(
                    getattr(record_node, "output_summary", {}) or {}
                )
            elif failed_status is None:
                failed_status = _NODE_STATE_TO_STATUS.get(
                    state, IncrementalExecutionStatus.BLOCKED
                )

        stages.append(
            IncrementalStage(
                index=len(stages),
                frontier=frontier,
                graph_id=stage_graph.graph_id,
                graph_fingerprint=stage_graph.fingerprint(),
                parent_graph_id=graph_id,
                parent_graph_fingerprint=graph_fingerprint,
                session_id=link.session_id,
                context_revision=current_revision,
                decision=decision,
                node_states=node_states,
                outputs=stage_outputs,
                parameters=parameters,
                parameter_sources=parameter_sources,
            )
        )

        if failed_status is not None:
            run_status = _RUN_STATUS_TO_STATUS.get(
                getattr(run_state, "status", None), failed_status
            )
            return _stop(
                run_status,
                graph, link, stages, completed, accumulated_outputs,
                _reasons(
                    (
                        f"STAGE_NODE_NOT_COMPLETED:{node_id}"
                        for node_id in frontier
                        if node_states.get(node_id) != NodeState.COMPLETED
                    )
                )
                or (f"STAGE_FAILED:{failed_status}",),
            )

        for node_id, produced in stage_outputs.items():
            accumulated_outputs[node_id] = produced
            completed.add(node_id)


def _stop(
    status: str,
    graph: SkillGraph,
    link: KernelSessionLink,
    stages: list[IncrementalStage],
    completed: set[str],
    outputs: Mapping[str, Mapping[str, Any]],
    reasons,
) -> IncrementalExecutionResult:
    return IncrementalExecutionResult(
        status=status,
        graph_id=graph.graph_id,
        graph_fingerprint=graph.fingerprint(),
        session_id=link.session_id,
        stages=tuple(stages),
        completed_nodes=tuple(
            item for item in graph.node_ids if item in completed
        ),
        pending_nodes=tuple(
            item for item in graph.node_ids if item not in completed
        ),
        outputs={node_id: dict(values) for node_id, values in outputs.items()},
        reasons=_reasons(reasons),
    )