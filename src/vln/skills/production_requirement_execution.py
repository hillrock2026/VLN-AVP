"""CAP-15-03-04-02-02: production requirement graph execution.

This module is the production seam between the CAP-15 requirement framework and
the existing Agent-Kernel graph runtime. It does **not** plan, dispatch motion,
create a session or decide parking completion; it only:

* extracts requirements from the real scene-derived plan;
* composes/validates the requirement graph;
* executes it frontier by frontier through the existing
  :func:`~vln.skills.incremental_execution.execute_incremental_graph`, which
  itself instantiates each stage and goes through
  :func:`~vln.skills.production_dispatch.dispatch_instantiated_graph` and the
  existing :class:`~vln.skills.session_runtime.GraphSessionRunner`;
* carries the *real* parent run state between rounds so a downstream frontier
  is unlocked only by a completed upstream node's real outputs.

The requirement vocabulary deliberately does not model target verification, but
the live Alignment stage requires the verification/entry-authorization
artifacts produced after Approach. The caller supplies an ``after_approach``
hook that runs the existing production verification stage and returns the
evidence to merge into the next round. A verification failure stops the chain
before Alignment; no downstream stage runs.

``PARKING_COMPLETED`` is never written here. The result is always
``parking_completed=False``; the existing final verification + completion gate
remain the only completion authority.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field, replace
from typing import Any, Callable, Mapping, Optional

from vln.carla.scene_derived_planning import SceneDerivedParkingPlan
from vln.runtime_mode import RunMode

from .incremental_execution import (
    IncrementalExecutionResult,
    IncrementalExecutionStatus,
    execute_incremental_graph,
)
from .kernel_dispatch import KernelSessionLink
from .parameter_instantiation import (
    IDENTITY_FIELDS,
    ParameterEvidence,
    ParameterSourceKind,
)
from .requirement_composition import (
    RequirementComposition,
    RequirementCompositionStatus,
    compose_requirement_graph,
)
from .requirement_extraction import (
    PlannerRequirementEvidence,
    RequirementExtraction,
    RequirementExtractionStatus,
    extract_skill_requirements,
)
from .registry import SkillRegistry
from .session_runtime import GraphRunState, NodeExecution, NodeState

__all__ = [
    "ProductionRequirementResult",
    "ProductionRequirementStatus",
    "ProductionStageStop",
    "build_requirement_context",
    "execute_production_requirement_graph",
    "plan_trust",
    "upstream_evidence",
]


class ProductionRequirementStatus:
    #: Every requirement node completed; this is not a parking completion.
    COMPLETED = "REQUIREMENT_GRAPH_COMPLETED"
    INCOMPLETE = "REQUIREMENT_GRAPH_INCOMPLETE"
    BLOCKED = "REQUIREMENT_GRAPH_BLOCKED"
    FAILED = "REQUIREMENT_GRAPH_FAILED"
    SAFE_STOP = "REQUIREMENT_GRAPH_SAFE_STOP"
    UNKNOWN = "REQUIREMENT_GRAPH_UNKNOWN"
    EXTRACTION_NOT_READY = "EXTRACTION_NOT_READY"
    COMPOSITION_NOT_VALIDATED = "COMPOSITION_NOT_VALIDATED"
    TRUST_MISMATCH = "TRUSTED_PLAN_PROVENANCE_MISMATCH"

    ALL = frozenset(
        {
            COMPLETED,
            INCOMPLETE,
            BLOCKED,
            FAILED,
            SAFE_STOP,
            UNKNOWN,
            EXTRACTION_NOT_READY,
            COMPOSITION_NOT_VALIDATED,
            TRUST_MISMATCH,
        }
    )


_INCREMENTAL_TO_STATUS = {
    IncrementalExecutionStatus.COMPLETED: ProductionRequirementStatus.COMPLETED,
    IncrementalExecutionStatus.INCOMPLETE: ProductionRequirementStatus.INCOMPLETE,
    IncrementalExecutionStatus.BLOCKED: ProductionRequirementStatus.BLOCKED,
    IncrementalExecutionStatus.FAILED: ProductionRequirementStatus.FAILED,
    IncrementalExecutionStatus.SAFE_STOP: ProductionRequirementStatus.SAFE_STOP,
    IncrementalExecutionStatus.UNKNOWN: ProductionRequirementStatus.UNKNOWN,
}

_PLANNER_UPSTREAM = frozenset({"plan_approach"})
_EXECUTION_UPSTREAM = frozenset({"bind_target", "verify_target_occupancy"})


class ProductionStageStop(RuntimeError):
    """A production boundary stage refused to continue the graph."""

    def __init__(
        self,
        status: str,
        reasons: Any,
        *,
        details: Optional[Mapping[str, Any]] = None,
    ) -> None:
        self.status = status
        self.reasons = tuple(str(item) for item in reasons)
        self.details = dict(details or {})
        super().__init__("; ".join(self.reasons) or status)


@dataclass(frozen=True)
class ProductionRequirementResult:
    """The requirement-graph execution; never a parking completion claim."""

    status: str
    extraction: Optional[RequirementExtraction]
    composition: Optional[RequirementComposition]
    rounds: tuple[IncrementalExecutionResult, ...] = ()
    completed_nodes: tuple[str, ...] = ()
    pending_nodes: tuple[str, ...] = ()
    outputs: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    reasons: tuple[str, ...] = ()
    verification: Mapping[str, Any] = field(default_factory=dict)
    final_state: Optional[GraphRunState] = None
    parking_completed: bool = False

    def __post_init__(self) -> None:
        if self.status not in ProductionRequirementStatus.ALL:
            raise ValueError(f"unknown production status {self.status!r}")
        if self.parking_completed:
            raise ValueError(
                "requirement execution never issues a parking completion claim"
            )

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.production_requirement_execution.v1",
            "status": self.status,
            "extraction_status": (
                None if self.extraction is None else self.extraction.status
            ),
            "composition_status": (
                None if self.composition is None else self.composition.status
            ),
            "graph_id": (
                None
                if self.composition is None or self.composition.graph is None
                else self.composition.graph.graph_id
            ),
            "graph_fingerprint": (
                None
                if self.composition is None or self.composition.graph is None
                else self.composition.graph.fingerprint()
            ),
            "rounds": [round_result.to_metadata() for round_result in self.rounds],
            "completed_nodes": list(self.completed_nodes),
            "pending_nodes": list(self.pending_nodes),
            "outputs": {
                node_id: dict(values) for node_id, values in self.outputs.items()
            },
            "reasons": list(self.reasons),
            "verification": dict(self.verification),
            "parking_completed": False,
            "kernel_authorization_granted": False,
            "semantic_note": (
                "requirement extraction/composition + incremental graph "
                "execution only; final verification and PARKING_COMPLETED stay "
                "with the existing completion chain"
            ),
        }


def _digest_plan(plan: SceneDerivedParkingPlan) -> str:
    return hashlib.sha256(
        json.dumps(
            plan.to_metadata(), sort_keys=True, ensure_ascii=False, default=str
        ).encode("utf-8")
    ).hexdigest()


def _trusted_plan_identity(
    plan: SceneDerivedParkingPlan,
) -> tuple[dict[str, str], str]:
    planning_input = plan.planning_input
    selected = None if plan.joint_plan is None else plan.joint_plan.selected
    identity = {
        "scene_id": planning_input.scene_id,
        "bay_id": planning_input.bay_id,
        "slot_node_id": planning_input.slot_node_id,
        "target_id": (
            ""
            if planning_input.alignment_target is None
            else str(planning_input.alignment_target.target_id)
        ),
        "planner_candidate_id": "" if selected is None else selected.candidate_id,
    }
    return identity, _digest_plan(plan)


def plan_trust(
    plan: SceneDerivedParkingPlan,
) -> tuple[dict[str, str], str]:
    """Trusted identity/digest of one plan, derived from the plan itself."""

    if not isinstance(plan, SceneDerivedParkingPlan):
        raise TypeError("plan must be a SceneDerivedParkingPlan")
    return _trusted_plan_identity(plan)


def _trust_reasons(
    plan: SceneDerivedParkingPlan,
    extraction: RequirementExtraction,
    composition: RequirementComposition,
) -> tuple[str, ...]:
    identity, digest = _trusted_plan_identity(plan)
    reasons: list[str] = []
    for field_name in IDENTITY_FIELDS:
        if not str(identity.get(field_name, "")).strip():
            reasons.append(f"TRUSTED_IDENTITY_INCOMPLETE:{field_name}")
    if not digest:
        reasons.append("TRUSTED_DIGEST_MISSING")
    for label, value in (
        ("EXTRACTION", extraction.target_identity),
        (
            "COMPOSITION",
            composition.provenance.get("target_identity") or {},
        ),
    ):
        for field_name in IDENTITY_FIELDS:
            if str(value.get(field_name, "")).strip() != str(
                identity.get(field_name, "")
            ).strip():
                reasons.append(f"TRUSTED_IDENTITY_MISMATCH:{label}:{field_name}")
    if extraction.source_plan_digest != digest:
        reasons.append("TRUSTED_DIGEST_MISMATCH:EXTRACTION")
    if composition.provenance.get("source_plan_digest") != digest:
        reasons.append("TRUSTED_DIGEST_MISMATCH:COMPOSITION")
    return tuple(dict.fromkeys(reasons))


def _merge_context(
    base: Mapping[str, Any], extra: Mapping[str, Any]
) -> dict[str, Any]:
    """Merge hook evidence, refusing to overwrite existing values."""

    merged = dict(base)
    for key, value in extra.items():
        if (
            key in merged
            and isinstance(merged[key], Mapping)
            and isinstance(value, Mapping)
        ):
            merged[key] = _merge_context(merged[key], value)
            continue
        if key in merged and merged[key] not in (None, {}, ()):
            raise ValueError(f"context evidence already present: {key}")
        merged[key] = value
    return merged


def _evidence_values(value: Any) -> Any:
    """Unwrap evidence for JSON metadata, keeping the real produced values."""

    if isinstance(value, ParameterEvidence):
        return _evidence_values(value.value)
    if isinstance(value, Mapping):
        return {key: _evidence_values(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_evidence_values(item) for item in value]
    return value


def _live_revision(link: KernelSessionLink) -> int:
    record = link.session_get()
    if not record.get("accepted"):
        raise ValueError("SESSION_NOT_ACTIVE")
    if record.get("session_state") != "READY":
        raise ValueError(
            f"SESSION_STATE_NOT_READY:{record.get('session_state')}"
        )
    revision = record.get("context_revision")
    if type(revision) is not int:
        raise ValueError("SESSION_REVISION_UNAVAILABLE")
    return revision


def _stage_run_state(result: IncrementalExecutionResult) -> GraphRunState:
    if not result.stages:
        raise ValueError("incremental round produced no stage")
    submission = result.stages[-1].decision.submission
    if submission is None or submission.run_state is None:
        raise ValueError("incremental stage produced no runtime state")
    return submission.run_state


def _accumulate_records(
    records: dict[str, NodeExecution],
    result: IncrementalExecutionResult,
) -> None:
    if not result.stages:
        return
    stage = result.stages[-1]
    run_state = _stage_run_state(result)
    for node_id in stage.frontier:
        record = (run_state.nodes or {}).get(node_id)
        if record is None:
            raise ValueError(f"stage has no record for {node_id}")
        if record.state != NodeState.COMPLETED:
            continue
        records[node_id] = replace(record)


def _parent_state(
    records: Mapping[str, NodeExecution],
    *,
    graph: Any,
    link: KernelSessionLink,
    revision: Optional[int],
) -> GraphRunState:
    return GraphRunState(
        graph_id=graph.graph_id,
        graph_revision=graph.fingerprint(),
        session_id=link.session_id,
        context_revision=revision,
        status="EXECUTED",
        task_outcome="UNKNOWN",
        parking_completed=False,
        nodes={node_id: replace(record) for node_id, record in records.items()},
    )


# --------------------------------------------------------------------------- #
# Evidence context
# --------------------------------------------------------------------------- #


def _evidence(
    value: Any,
    kind: str,
    *,
    identity: Mapping[str, str],
    digest: str,
    source: str,
    revision: Optional[int] = None,
    type_name: Optional[str] = None,
) -> ParameterEvidence:
    return ParameterEvidence(
        value=value,
        source_kind=kind,
        source=source,
        evidence_ref=source,
        target_identity=dict(identity),
        plan_digest=digest,
        observation_revision=revision,
        type_name=type_name,
    )


def upstream_evidence(
    alias: str,
    ports: Mapping[str, Any],
    *,
    identity: Mapping[str, str],
    digest: str,
    planner_output: bool = False,
) -> dict[str, dict[str, Any]]:
    """Evidence bucket for one already executed upstream production stage."""

    if type(alias) is not str or not alias.strip():
        raise ValueError("alias must be a non-blank string")
    kind = (
        ParameterSourceKind.PLANNER_OUTPUT
        if planner_output
        else ParameterSourceKind.EXECUTION_OUTPUT
    )
    bucket: dict[str, Any] = {}
    for port, value in ports.items():
        if value is None:
            continue
        bucket[port] = _evidence(
            value,
            kind,
            identity=identity,
            digest=digest,
            source=f"production:{alias}.{port}",
            type_name=(
                "object"
                if isinstance(value, Mapping)
                else "string"
                if isinstance(value, str)
                else None
            ),
        )
    return {alias: bucket}


def build_requirement_context(
    *,
    session_context: Mapping[str, Any],
    instruction: str,
    scenario: Any,
    identity: Mapping[str, str],
    digest: str,
    observation_revision: int,
    upstream: Mapping[str, Mapping[str, Any]],
    reobserve_request: Optional[Mapping[str, Any]] = None,
    runtime_mode: str = RunMode.PRODUCTION_EXECUTION,
) -> dict[str, Any]:
    """Assemble the evidence-wrapped context the requirement graph consumes.

    ``upstream`` holds the already executed production stages' real artifacts
    (``plan_approach`` and ``bind_target``). Identity-bearing evidence declares
    the trusted plan identity/digest; session/query evidence carries the live
    revision, which the incremental executor refreshes per stage. The explicit
    ``runtime_mode`` lets the production dispatch gate fail closed; a context
    carrying simulation provenance is never stamped as production.
    """

    if type(observation_revision) is not int:
        raise ValueError("observation_revision must be an int")
    if runtime_mode not in RunMode.ALL:
        raise ValueError(f"unknown runtime_mode {runtime_mode!r}")
    if (
        isinstance(session_context, Mapping)
        and (
            session_context.get("simulation_motion") is not None
            or getattr(
                session_context.get("host_client"),
                "is_simulation_motion_client",
                False,
            )
        )
    ):
        runtime_mode = RunMode.SIMULATION_DEVELOPMENT
    scene: dict[str, Any] = {
        "scenario": _evidence(
            scenario,
            ParameterSourceKind.RUNTIME_QUERY,
            identity=identity,
            digest=digest,
            source="production:scene.scenario",
            revision=observation_revision,
            type_name="object",
        )
    }
    if reobserve_request is not None:
        scene["reobserve_request"] = _evidence(
            dict(reobserve_request),
            ParameterSourceKind.DERIVED,
            identity=identity,
            digest=digest,
            source="production:scene.reobserve_request",
            type_name="object",
        )
    resolved_upstream: dict[str, dict[str, Any]] = {}
    for alias, ports in upstream.items():
        kind = (
            ParameterSourceKind.PLANNER_OUTPUT
            if alias in _PLANNER_UPSTREAM
            else ParameterSourceKind.EXECUTION_OUTPUT
            if alias in _EXECUTION_UPSTREAM
            else ParameterSourceKind.EXECUTION_OUTPUT
        )
        bucket: dict[str, Any] = {}
        for port, value in ports.items():
            if value is None:
                continue
            bucket[port] = _evidence(
                value,
                kind,
                identity=identity,
                digest=digest,
                source=f"production:{alias}.{port}",
                type_name="object"
                if isinstance(value, Mapping)
                else "string"
                if isinstance(value, str)
                else None,
            )
        if bucket:
            resolved_upstream[alias] = bucket
    return {
        "runtime_mode": runtime_mode,
        "run": {
            "session_context": _evidence(
                dict(session_context),
                ParameterSourceKind.SESSION_OBSERVATION,
                identity=identity,
                digest=digest,
                source="production:run.session_context",
                revision=observation_revision,
                type_name="object",
            )
        },
        "task": {
            "instruction": _evidence(
                instruction,
                ParameterSourceKind.RUNTIME_QUERY,
                identity=identity,
                digest=digest,
                source="production:task.instruction",
                revision=observation_revision,
                type_name="string",
            )
        },
        "scene": scene,
        "upstream": resolved_upstream,
    }


# --------------------------------------------------------------------------- #
# Production entry
# --------------------------------------------------------------------------- #


def execute_production_requirement_graph(
    plan: SceneDerivedParkingPlan,
    registry: SkillRegistry,
    runtime: Any,
    *,
    link: KernelSessionLink,
    context: Mapping[str, Any],
    facts: Mapping[str, str],
    context_types: Optional[Mapping[str, str]] = None,
    planner_evidence: Optional[PlannerRequirementEvidence] = None,
    prior_state: Optional[GraphRunState] = None,
    after_approach: Optional[
        Callable[[IncrementalExecutionResult], Mapping[str, Any]]
    ] = None,
    max_rounds: Optional[int] = None,
) -> ProductionRequirementResult:
    """Extract, compose and incrementally execute one production plan graph.

    ``after_approach`` must return the evidence needed by the next frontier
    (for the live Alignment stage: ``upstream.verify_target_occupancy.*``)
    produced by the existing production verification stage. Raising
    :class:`ProductionStageStop` stops the chain with that status.
    """

    if not isinstance(plan, SceneDerivedParkingPlan):
        raise TypeError("plan must be a SceneDerivedParkingPlan")
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    if not isinstance(link, KernelSessionLink):
        raise TypeError("link must be a KernelSessionLink")
    if not isinstance(context, Mapping):
        raise TypeError("context must be a mapping")
    if not isinstance(facts, Mapping):
        raise TypeError("facts must be a mapping")

    extraction = extract_skill_requirements(
        plan,
        evidence=planner_evidence or PlannerRequirementEvidence(),
        registry=registry,
    )
    composition = compose_requirement_graph(
        extraction,
        registry,
        facts=facts,
        context_types=context_types,
    )
    if extraction.status != RequirementExtractionStatus.READY:
        return ProductionRequirementResult(
            status=ProductionRequirementStatus.EXTRACTION_NOT_READY,
            extraction=extraction,
            composition=composition,
            reasons=tuple(extraction.unresolved_reasons)
            or (f"EXTRACTION_STATUS:{extraction.status}",),
        )
    if (
        composition.status != RequirementCompositionStatus.VALIDATED
        or composition.graph is None
    ):
        return ProductionRequirementResult(
            status=ProductionRequirementStatus.COMPOSITION_NOT_VALIDATED,
            extraction=extraction,
            composition=composition,
            reasons=tuple(composition.unresolved_requirements)
            or (f"COMPOSITION_STATUS:{composition.status}",),
        )
    trust = _trust_reasons(plan, extraction, composition)
    if trust:
        return ProductionRequirementResult(
            status=ProductionRequirementStatus.TRUST_MISMATCH,
            extraction=extraction,
            composition=composition,
            reasons=trust,
        )

    graph = composition.graph
    identity, digest = _trusted_plan_identity(plan)
    expected_session_id = link.session_id
    rounds: list[IncrementalExecutionResult] = []
    records: dict[str, NodeExecution] = {}
    if prior_state is not None and isinstance(prior_state, GraphRunState):
        if (
            prior_state.graph_id == graph.graph_id
            and prior_state.graph_revision == graph.fingerprint()
        ):
            records.update(
                {
                    node_id: replace(record)
                    for node_id, record in (prior_state.nodes or {}).items()
                    if getattr(record, "state", None) == NodeState.COMPLETED
                }
            )
    current_prior = prior_state
    current_context: Mapping[str, Any] = context
    verification: dict[str, Any] = {}
    verification_done = "align_vehicle" not in graph.node_ids
    if not verification_done and "execute_approach" not in graph.node_ids:
        # The live Alignment stage requires verification artifacts produced
        # after Approach. A graph with no Approach frontier cannot satisfy
        # that precondition, so it is refused instead of dispatching Alignment
        # with invented evidence.
        return ProductionRequirementResult(
            status=ProductionRequirementStatus.BLOCKED,
            extraction=extraction,
            composition=composition,
            reasons=("PRODUCTION_VERIFICATION_WITHOUT_APPROACH",),
        )
    limit = max_rounds or (len(graph.node_ids) + 2)
    last_result: Optional[IncrementalExecutionResult] = None

    def _finalize(
        status: str,
        *,
        reasons: Any = (),
        verification_value: Optional[Mapping[str, Any]] = None,
    ) -> ProductionRequirementResult:
        return ProductionRequirementResult(
            status=status,
            extraction=extraction,
            composition=composition,
            rounds=tuple(rounds),
            completed_nodes=(
                () if last_result is None else last_result.completed_nodes
            ),
            pending_nodes=(
                tuple(graph.node_ids)
                if last_result is None
                else last_result.pending_nodes
            ),
            outputs={} if last_result is None else last_result.outputs,
            reasons=tuple(dict.fromkeys(str(item) for item in reasons)),
            verification=dict(
                verification if verification_value is None else verification_value
            ),
            final_state=_parent_state(
                records, graph=graph, link=link, revision=link.context_revision
            )
            if records
            else None,
        )

    for _round in range(limit):
        try:
            revision = _live_revision(link)
        except Exception as error:  # noqa: BLE001 - reported, never hidden
            return _finalize(
                ProductionRequirementStatus.BLOCKED,
                reasons=(f"{type(error).__name__}:{error}",),
            )
        # The live Alignment stage consumes verification evidence produced
        # *after* Approach. The hook must run BEFORE the Alignment frontier is
        # dispatched, not after the previous round: a resumed execution (this
        # process or a supplied prior_state) starts with Approach already
        # completed, so its first dispatched frontier is Alignment itself.
        # ``records`` holds the completed nodes of this pass and of the adopted
        # prior state, which is exactly the "Approach is done, Alignment is
        # still pending" boundary the hook guards.
        if not verification_done:
            done_ids = set(records)
            if "align_vehicle" in graph.node_ids and (
                "align_vehicle" not in done_ids
                and "execute_approach" in done_ids
            ):
                if after_approach is None:
                    return _finalize(
                        ProductionRequirementStatus.BLOCKED,
                        reasons=("VERIFICATION_EVIDENCE_HOOK_MISSING",),
                    )
                try:
                    extra = after_approach(last_result)
                except ProductionStageStop as stop:
                    return _finalize(
                        stop.status,
                        reasons=stop.reasons,
                        verification_value={**verification, **stop.details},
                    )
                if not isinstance(extra, Mapping) or not extra:
                    return _finalize(
                        ProductionRequirementStatus.BLOCKED,
                        reasons=("VERIFICATION_EVIDENCE_MISSING",),
                    )
                try:
                    current_context = _merge_context(current_context, extra)
                except ValueError as error:
                    return _finalize(
                        ProductionRequirementStatus.BLOCKED,
                        reasons=(f"EVIDENCE_CONFLICT:{error}",),
                    )
                verification = {
                    **verification,
                    **_evidence_values(
                        (extra.get("upstream") or {}).get(
                            "verify_target_occupancy"
                        )
                        or {}
                    ),
                }
                verification_done = True
        result = execute_incremental_graph(
            extraction,
            composition,
            registry,
            runtime,
            link=link,
            context=current_context,
            expected_identity=identity,
            expected_digest=digest,
            expected_session_id=expected_session_id,
            observation_revision=revision,
            facts=facts,
            context_types=context_types,
            prior_state=current_prior,
            max_stages=1,
        )
        rounds.append(result)
        last_result = result
        try:
            _accumulate_records(records, result)
        except ValueError as error:
            return _finalize(
                ProductionRequirementStatus.BLOCKED, reasons=(str(error),)
            )
        if result.status != IncrementalExecutionStatus.INCOMPLETE:
            status = _INCREMENTAL_TO_STATUS.get(
                result.status, ProductionRequirementStatus.UNKNOWN
            )
            return _finalize(status, reasons=result.reasons)

        current_prior = _parent_state(
            records, graph=graph, link=link, revision=revision
        )

    return _finalize(
        ProductionRequirementStatus.INCOMPLETE,
        reasons=(f"ROUND_LIMIT_REACHED:{limit}",),
    )