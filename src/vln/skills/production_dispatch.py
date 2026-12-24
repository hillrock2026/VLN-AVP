"""CAP-15-03-04-01: pre-dispatch gate for an instantiated requirement graph.

CAP-15-03-01/02/03 produce a validated requirement composition and a READY
parameter instantiation. This module is the single production entry that turns
that result into a graph dispatch: it re-checks the *current* graph, identity,
plan digest, live Kernel session, observation revision, skill contracts and
execution inputs, and only then hands the graph to the existing
``GraphSessionRunner`` via :func:`vln.skills.planner_graph_adapter.hand_graph_to_runtime`.

It is a gate, not an executor: it owns no session, no vehicle control and no
completion authority, and it never sets ``parking_completed``. A motion skill
still reaches the vehicle only through the existing Agent-Kernel
``parking.move`` authorization performed by its stage executor.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Optional

from .contract import SkillMode, literal_type_ok
from .graph import BindingKind, SkillGraph
from .kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from .parameter_instantiation import (
    IDENTITY_BEARING_SOURCE_KINDS,
    IDENTITY_FIELDS,
    InstantiationStatus,
    ParameterEvidence,
    ParameterInstantiation,
    ParameterSourceKind,
)
from .planner_graph_adapter import RuntimeSubmission, hand_graph_to_runtime
from .registry import SkillRegistry
from .requirement_composition import (
    RequirementComposition,
    RequirementCompositionStatus,
)
from .session_runtime import NodeState
from .validator import SkillGraphValidator, ValidationResult
from vln.runtime_mode import production_dispatch_decision

__all__ = [
    "PreDispatchCheck",
    "ProductionDispatchDecision",
    "dispatch_instantiated_graph",
]

_SCALAR_TYPES = frozenset({"string", "integer", "number", "boolean"})

#: Agent-Kernel session states that may accept a graph dispatch.
_ACTIVE_SESSION_STATES = frozenset({"READY"})


@dataclass(frozen=True)
class PreDispatchCheck:
    """One named pre-dispatch check and its outcome."""

    name: str
    ok: bool
    reasons: tuple[str, ...] = ()

    def to_dict(self) -> dict:
        return {"name": self.name, "ok": self.ok, "reasons": list(self.reasons)}


@dataclass(frozen=True)
class ProductionDispatchDecision:
    """The pre-dispatch outcome plus the existing runtime submission."""

    accepted: bool
    reasons: tuple[str, ...]
    checks: tuple[PreDispatchCheck, ...]
    validation: Optional[ValidationResult] = None
    submission: Optional[RuntimeSubmission] = None
    graph_fingerprint: Optional[str] = None

    def check(self, name: str) -> PreDispatchCheck:
        for item in self.checks:
            if item.name == name:
                return item
        raise KeyError(name)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.production_dispatch.v1",
            "accepted": self.accepted,
            "reasons": list(self.reasons),
            "checks": [item.to_dict() for item in self.checks],
            "graph_fingerprint": self.graph_fingerprint,
            "validation_ok": None if self.validation is None else self.validation.ok,
            "runtime_accepted": (
                None if self.submission is None else self.submission.accepted
            ),
            "kernel_authorization_granted": False,
            "parking_completed": (
                None
                if self.submission is None
                else bool(self.submission.parking_completed)
            ),
        }


def _resolve(context: Mapping[str, Any], path: str) -> Any:
    current: Any = context
    for part in path.split("."):
        if not isinstance(current, Mapping) or part not in current:
            raise KeyError(path)
        current = current[part]
    return current


def _reasons(values) -> tuple[str, ...]:
    return tuple(dict.fromkeys(str(item) for item in values))


def _text(value: Any) -> str:
    return "" if value is None else str(value).strip()


def _session_id_from_value(value: Any) -> Optional[str]:
    if isinstance(value, Mapping):
        sid = value.get("session_id")
        return sid if isinstance(sid, str) and sid.strip() else None
    if isinstance(value, str) and value.strip():
        return value
    return None


def _parameter_label(parameter) -> str:
    return f"{parameter.node_id}.{parameter.port}"


# --------------------------------------------------------------------------- #
# A. composition / instantiation readiness
# --------------------------------------------------------------------------- #


def _check_composition_and_instantiation(
    composition: RequirementComposition,
    instantiation: ParameterInstantiation,
) -> tuple[PreDispatchCheck, Optional[SkillGraph]]:
    reasons: list[str] = []

    if composition.status != RequirementCompositionStatus.VALIDATED:
        reasons.append(f"COMPOSITION_NOT_VALIDATED:{composition.status}")
    if composition.graph is None:
        reasons.append("COMPOSITION_GRAPH_MISSING")
    if instantiation.graph is None:
        reasons.append("INSTANTIATION_GRAPH_MISSING")
    if instantiation.status != InstantiationStatus.READY_FOR_EXECUTION:
        reasons.append(f"INSTANTIATION_NOT_READY:{instantiation.status}")
    # The five states stay separate; a forged READY status must not hide one.
    for label, value in (
        ("structurally_validated", instantiation.structurally_validated),
        ("parameters_instantiated", instantiation.parameters_instantiated),
        ("provenance_validated", instantiation.provenance_validated),
        ("preconditions_satisfied", instantiation.preconditions_satisfied),
        ("ready_for_execution", instantiation.ready_for_execution),
    ):
        if value is not True:
            reasons.append(f"INSTANTIATION_STATE_FALSE:{label}")

    graph = None
    if composition.graph is not None and instantiation.graph is not None:
        if composition.graph.fingerprint() != instantiation.graph.fingerprint():
            reasons.append("INSTANTIATION_COMPOSITION_GRAPH_MISMATCH")
        else:
            graph = instantiation.graph

    return (
        PreDispatchCheck(
            name="composition_and_instantiation",
            ok=not reasons,
            reasons=_reasons(reasons),
        ),
        graph,
    )


# --------------------------------------------------------------------------- #
# B. fresh validation of the graph actually being dispatched
# --------------------------------------------------------------------------- #


def _check_fresh_validation(
    graph: SkillGraph,
    registry: SkillRegistry,
    *,
    facts: Mapping[str, str],
    context_types: Mapping[str, str],
) -> tuple[PreDispatchCheck, Optional[ValidationResult]]:
    validation = SkillGraphValidator(
        registry,
        context_types=dict(context_types),
        facts=dict(facts),
        require_completion_gate=False,
    ).validate(graph)
    reasons: list[str] = []
    if validation.graph_fingerprint != graph.fingerprint():
        reasons.append("FRESH_VALIDATION_GRAPH_MISMATCH")
    for issue in validation.errors:
        suffix = "" if issue.node_id is None else f":{issue.node_id}"
        reasons.append(f"FRESH_VALIDATION_FAILED:{issue.code}{suffix}")
    if not validation.ok and not reasons:
        reasons.append("FRESH_VALIDATION_FAILED")
    if validation.ok and not validation.execution_ready:
        reasons.append("FRESH_VALIDATION_NOT_EXECUTION_READY")
    ok = not reasons
    return (
        PreDispatchCheck(
            name="fresh_graph_validation", ok=ok, reasons=_reasons(reasons)
        ),
        validation,
    )


# --------------------------------------------------------------------------- #
# C. trusted identity / plan digest
# --------------------------------------------------------------------------- #


def _identity_reasons(
    declared: Mapping[str, str],
    expected: Mapping[str, str],
) -> tuple[str, ...]:
    reasons: list[str] = []
    for item in IDENTITY_FIELDS:
        have = _text(declared.get(item))
        want = _text(expected.get(item))
        if not have:
            reasons.append(f"IDENTITY_INCOMPLETE:{item}")
        elif not want:
            reasons.append(f"IDENTITY_UNVERIFIABLE:{item}")
        elif have != want:
            reasons.append(f"IDENTITY_MISMATCH:{item}:{have}!={want}")
    return tuple(reasons)


def _check_identity_and_digest(
    instantiation: ParameterInstantiation,
    composition: RequirementComposition,
    *,
    expected_identity: Mapping[str, str],
    expected_digest: str,
) -> PreDispatchCheck:
    reasons: list[str] = []

    if not isinstance(expected_identity, Mapping):
        reasons.append("EXPECTED_IDENTITY_INVALID")
        expected_identity = {}
    for item in IDENTITY_FIELDS:
        if not _text(expected_identity.get(item)):
            reasons.append(f"EXPECTED_IDENTITY_INCOMPLETE:{item}")
    if not _text(expected_digest):
        reasons.append("EXPECTED_DIGEST_MISSING")

    # The trusted expectation must be the composed plan's own identity/digest,
    # never something re-derived from the evidence under test.
    composed_identity = composition.provenance.get("target_identity") or {}
    if not isinstance(composed_identity, Mapping):
        reasons.append("TRUSTED_IDENTITY_INVALID")
        composed_identity = {}
    for item in IDENTITY_FIELDS:
        if _text(composed_identity.get(item)) != _text(expected_identity.get(item)):
            reasons.append(f"TRUSTED_IDENTITY_MISMATCH:{item}")
    if _text(composition.provenance.get("source_plan_digest")) != _text(
        expected_digest
    ):
        reasons.append("TRUSTED_DIGEST_MISMATCH")

    for node in instantiation.nodes:
        for parameter in node.parameters:
            if not parameter.required:
                continue
            if (
                parameter.source_kind not in IDENTITY_BEARING_SOURCE_KINDS
                and not parameter.target_identity
                and not parameter.plan_digest
            ):
                continue
            prefix = f"{node.node_id}.{parameter.port}"
            for reason in _identity_reasons(
                parameter.target_identity, expected_identity
            ):
                reasons.append(f"PARAMETER_IDENTITY:{prefix}:{reason}")
            if not parameter.plan_digest:
                reasons.append(f"PARAMETER_DIGEST_NOT_DECLARED:{prefix}")
            elif parameter.plan_digest != expected_digest:
                reasons.append(f"PARAMETER_DIGEST_MISMATCH:{prefix}")

    return PreDispatchCheck(
        name="target_identity_and_digest",
        ok=not reasons,
        reasons=_reasons(reasons),
    )


# --------------------------------------------------------------------------- #
# D. live Kernel session and observation revision
# --------------------------------------------------------------------------- #


def _check_session_and_revision(
    instantiation: ParameterInstantiation,
    *,
    link: KernelSessionLink,
    expected_session_id: str,
    observation_revision: Optional[int],
    session_record: Optional[Mapping[str, Any]],
    prior_state: Any,
) -> tuple[PreDispatchCheck, Optional[int]]:
    reasons: list[str] = []

    if not isinstance(link, KernelSessionLink):
        return (
            PreDispatchCheck(
                name="session_and_revision",
                ok=False,
                reasons=("KERNEL_SESSION_LINK_REQUIRED",),
            ),
            None,
        )
    if _text(expected_session_id) != link.session_id:
        reasons.append(
            f"SESSION_IDENTITY_MISMATCH:{_text(expected_session_id)}!={link.session_id}"
        )
    if prior_state is not None:
        prior_session = getattr(prior_state, "session_id", None)
        if prior_session not in (None, link.session_id):
            reasons.append(
                f"PRIOR_STATE_SESSION_MISMATCH:{prior_session}!={link.session_id}"
            )

    record: Optional[Mapping[str, Any]] = session_record
    if record is None:
        try:
            record = link.session_get()
        except Exception as error:  # noqa: BLE001 - reported, never hidden
            reasons.append(f"SESSION_UNAVAILABLE:{type(error).__name__}")
            record = None
    if record is not None:
        if not record.get("accepted"):
            reasons.append("SESSION_NOT_ACTIVE")
        state = record.get("session_state")
        if state not in _ACTIVE_SESSION_STATES:
            reasons.append(f"SESSION_STATE_NOT_READY:{state}")
        response_session = record.get("session_id")
        if response_session not in (None, link.session_id):
            reasons.append(
                f"SESSION_RESPONSE_ID_MISMATCH:{response_session}!={link.session_id}"
            )

    current: Optional[int] = None
    if record is not None and type(record.get("context_revision")) is int:
        current = record["context_revision"]
    elif type(link.context_revision) is int:
        current = link.context_revision
    if current is None:
        reasons.append("SESSION_REVISION_UNAVAILABLE")
    if type(observation_revision) is not int:
        reasons.append("OBSERVATION_REVISION_NOT_DECLARED")
    elif current is not None and observation_revision != current:
        reasons.append(
            f"OBSERVATION_REVISION_STALE:{observation_revision}!={current}"
        )

    session_parameters = [
        parameter
        for node in instantiation.nodes
        for parameter in node.parameters
        if parameter.required
        and parameter.source_kind == ParameterSourceKind.SESSION_OBSERVATION
    ]
    if not session_parameters:
        reasons.append("SESSION_EVIDENCE_MISSING")
    for parameter in session_parameters:
        prefix = _parameter_label(parameter)
        if parameter.observation_revision is None:
            reasons.append(f"SESSION_EVIDENCE_REVISION_MISSING:{prefix}")
        elif current is not None and parameter.observation_revision != current:
            reasons.append(
                f"SESSION_EVIDENCE_REVISION_STALE:{prefix}:"
                f"{parameter.observation_revision}!={current}"
            )
        sid = _session_id_from_value(parameter.value)
        if sid is None:
            reasons.append(f"SESSION_EVIDENCE_IDENTITY_UNVERIFIABLE:{prefix}")
        elif sid != link.session_id:
            reasons.append(
                f"SESSION_EVIDENCE_IDENTITY_MISMATCH:{prefix}:{sid}!={link.session_id}"
            )

    # Every resolved value that carries a revision must match the live one, not
    # just the parameters that happen to declare a session identity.
    for node in instantiation.nodes:
        for parameter in node.parameters:
            if not parameter.required or parameter.observation_revision is None:
                continue
            if current is not None and parameter.observation_revision != current:
                prefix = _parameter_label(parameter)
                reasons.append(
                    f"OBSERVATION_REVISION_STALE_PARAMETER:{prefix}:"
                    f"{parameter.observation_revision}!={current}"
                )

    return (
        PreDispatchCheck(
            name="session_and_revision", ok=not reasons, reasons=_reasons(reasons)
        ),
        current,
    )


# --------------------------------------------------------------------------- #
# E. skill contract and execution inputs
# --------------------------------------------------------------------------- #


def _check_contracts_and_inputs(
    instantiation: ParameterInstantiation,
    graph: SkillGraph,
    registry: SkillRegistry,
    *,
    context: Mapping[str, Any],
    link: KernelSessionLink,
    runtime: Any,
    prior_state: Any,
) -> PreDispatchCheck:
    reasons: list[str] = []

    prior_graph_id = getattr(prior_state, "graph_id", None)
    prior_revision = getattr(prior_state, "graph_revision", None)
    if prior_state is not None and (
        prior_graph_id != graph.graph_id
        or prior_revision != graph.fingerprint()
    ):
        reasons.append("PRIOR_STATE_GRAPH_MISMATCH")

    runtime_executors = getattr(runtime, "executors", None) or {}

    for node in graph.nodes:
        contract = registry.try_get(node.skill_id)
        if contract is None:
            reasons.append(f"SKILL_NOT_REGISTERED:{node.node_id}:{node.skill_id}")
            continue
        if contract.version != node.skill_version:
            reasons.append(
                f"SKILL_VERSION_MISMATCH:{node.node_id}:"
                f"{node.skill_version}!={contract.version}"
            )
        try:
            instantiated = instantiation.node(node.node_id)
        except KeyError:
            reasons.append(f"NODE_NOT_INSTANTIATED:{node.node_id}")
            continue
        resolved = {item.port: item for item in instantiated.parameters}

        for port in contract.required_inputs:
            parameter = resolved.get(port.name)
            if parameter is None:
                reasons.append(
                    f"REQUIRED_INPUT_UNRESOLVED:{node.node_id}:{port.name}"
                )
                continue
            binding = node.binding(port.name)
            if binding is None:
                reasons.append(f"INPUT_BINDING_MISSING:{node.node_id}:{port.name}")
                continue
            if binding.kind == BindingKind.CONTEXT:
                path = str(binding.ref)
                try:
                    value = _resolve(context, path)
                except KeyError:
                    reasons.append(
                        f"CONTEXT_PATH_MISSING:{node.node_id}:{port.name}:{path}"
                    )
                    continue
                if isinstance(value, ParameterEvidence):
                    # The runner consumes raw values; an evidence wrapper here
                    # means the dispatch context was never unwrapped.
                    reasons.append(
                        f"CONTEXT_VALUE_NOT_EXECUTABLE:"
                        f"{node.node_id}:{port.name}:{path}"
                    )
                    continue
                if value is None:
                    reasons.append(
                        f"CONTEXT_VALUE_NONE:{node.node_id}:{port.name}:{path}"
                    )
                    continue
                if port.type in _SCALAR_TYPES and not literal_type_ok(
                    value, port.type
                ):
                    reasons.append(
                        f"CONTEXT_VALUE_TYPE_MISMATCH:"
                        f"{node.node_id}:{port.name}:{path}"
                    )
            elif binding.kind == BindingKind.LITERAL:
                if parameter.value != binding.ref:
                    reasons.append(
                        f"LITERAL_VALUE_MISMATCH:{node.node_id}:{port.name}"
                    )
            else:  # node output
                source_id = binding.source_node_id or ""
                source_output = binding.source_output or ""
                source = f"{source_id}.{source_output}"
                try:
                    source_node = graph.node(source_id)
                except KeyError:
                    reasons.append(
                        f"UPSTREAM_OUTPUT_UNDECLARED:{node.node_id}:{source}"
                    )
                    continue
                source_contract = registry.try_get(source_node.skill_id)
                if (
                    source_contract is None
                    or source_contract.output_port(source_output) is None
                ):
                    reasons.append(
                        f"UPSTREAM_OUTPUT_UNDECLARED:{node.node_id}:{source}"
                    )
                    continue
                completed = getattr(prior_state, "nodes", None) or {}
                record = completed.get(source_id)
                if record is None or getattr(record, "state", None) != (
                    NodeState.COMPLETED
                ):
                    # A not-yet-produced upstream output may never be treated
                    # as an available input.
                    reasons.append(
                        f"UPSTREAM_OUTPUT_NOT_PRODUCED:{node.node_id}:{source}"
                    )

        if contract.execution_mode == SkillMode.MOTION:
            executor = runtime_executors.get(node.skill_id)
            if executor is None:
                executor = contract.implementation
            if not isinstance(executor, KernelMotionDelegate):
                reasons.append(
                    f"MOTION_SKILL_NOT_KERNEL_DELEGATED:{node.node_id}"
                )
            elif executor.link is not link:
                reasons.append(
                    f"MOTION_DELEGATE_SESSION_MISMATCH:{node.node_id}"
                )

    return PreDispatchCheck(
        name="contracts_and_inputs", ok=not reasons, reasons=_reasons(reasons)
    )


# --------------------------------------------------------------------------- #
# F. CARLA session binding
# --------------------------------------------------------------------------- #


def _check_carla_session_binding(
    *,
    runtime: Any,
    link: KernelSessionLink,
    context: Mapping[str, Any],
) -> PreDispatchCheck:
    reasons: list[str] = []

    runtime_link = getattr(runtime, "link", None)
    if runtime_link is None:
        reasons.append("RUNTIME_SESSION_UNBOUND")
    elif runtime_link is not link:
        reasons.append(
            "RUNTIME_SESSION_MISMATCH:"
            f"{getattr(runtime_link, 'session_id', None)}!={link.session_id}"
        )

    try:
        run_context = _resolve(context, "run.session_context")
    except KeyError:
        reasons.append("RUN_SESSION_CONTEXT_MISSING")
    else:
        if not isinstance(run_context, Mapping):
            reasons.append("RUN_SESSION_CONTEXT_INVALID")
        else:
            bound_session = _session_id_from_value(run_context)
            if bound_session is None:
                reasons.append("RUN_SESSION_ID_UNVERIFIABLE")
            elif bound_session != link.session_id:
                reasons.append(
                    f"RUN_SESSION_ID_MISMATCH:{bound_session}!={link.session_id}"
                )

    return PreDispatchCheck(
        name="carla_session_binding", ok=not reasons, reasons=_reasons(reasons)
    )


# --------------------------------------------------------------------------- #
# Production entry
# --------------------------------------------------------------------------- #


def dispatch_instantiated_graph(
    composition: RequirementComposition,
    instantiation: ParameterInstantiation,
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
    prior_state: Any = None,
    session_record: Optional[Mapping[str, Any]] = None,
) -> ProductionDispatchDecision:
    """Validate one instantiated graph and hand it to the existing runtime.

    ``expected_identity``/``expected_digest``/``expected_session_id``/
    ``observation_revision`` are the *trusted current* planning and session
    values. They are never read from the evidence being validated. The graph is
    handed only to ``runtime.run(...)`` through the existing
    :func:`hand_graph_to_runtime`; no second execution path is created.
    """

    if not isinstance(composition, RequirementComposition):
        raise TypeError("composition must be a RequirementComposition")
    if not isinstance(instantiation, ParameterInstantiation):
        raise TypeError("instantiation must be a ParameterInstantiation")
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    if not isinstance(context, Mapping):
        raise TypeError("context must be a mapping")

    mode_refusal = production_dispatch_decision(context)
    if mode_refusal is not None:
        return ProductionDispatchDecision(
            accepted=False,
            reasons=(mode_refusal,),
            checks=(
                PreDispatchCheck(
                    name="runtime_mode",
                    ok=False,
                    reasons=(mode_refusal,),
                ),
            ),
        )

    checks: list[PreDispatchCheck] = []

    # A. Never touch execution parameters before readiness is established.
    readiness, graph = _check_composition_and_instantiation(
        composition, instantiation
    )
    checks.append(readiness)
    if not readiness.ok or graph is None:
        return ProductionDispatchDecision(
            accepted=False,
            reasons=readiness.reasons,
            checks=tuple(checks),
            graph_fingerprint=(
                None if graph is None else graph.fingerprint()
            ),
        )

    resolved_facts = dict(composition.provenance.get("facts") or {})
    resolved_facts.update(dict(facts or {}))
    validation_check, validation = _check_fresh_validation(
        graph,
        registry,
        facts=resolved_facts,
        context_types=dict(context_types or {}),
    )
    checks.append(validation_check)
    if not validation_check.ok or validation is None:
        return ProductionDispatchDecision(
            accepted=False,
            reasons=validation_check.reasons,
            checks=tuple(checks),
            validation=validation,
            graph_fingerprint=graph.fingerprint(),
        )

    identity_check = _check_identity_and_digest(
        instantiation,
        composition,
        expected_identity=expected_identity,
        expected_digest=expected_digest,
    )
    checks.append(identity_check)
    if not identity_check.ok:
        return ProductionDispatchDecision(
            accepted=False,
            reasons=identity_check.reasons,
            checks=tuple(checks),
            validation=validation,
            graph_fingerprint=graph.fingerprint(),
        )

    session_check, _ = _check_session_and_revision(
        instantiation,
        link=link,
        expected_session_id=expected_session_id,
        observation_revision=observation_revision,
        session_record=session_record,
        prior_state=prior_state,
    )
    checks.append(session_check)
    if not session_check.ok:
        return ProductionDispatchDecision(
            accepted=False,
            reasons=session_check.reasons,
            checks=tuple(checks),
            validation=validation,
            graph_fingerprint=graph.fingerprint(),
        )

    inputs_check = _check_contracts_and_inputs(
        instantiation,
        graph,
        registry,
        context=context,
        link=link,
        runtime=runtime,
        prior_state=prior_state,
    )
    checks.append(inputs_check)
    if not inputs_check.ok:
        return ProductionDispatchDecision(
            accepted=False,
            reasons=inputs_check.reasons,
            checks=tuple(checks),
            validation=validation,
            graph_fingerprint=graph.fingerprint(),
        )

    binding_check = _check_carla_session_binding(
        runtime=runtime, link=link, context=context
    )
    checks.append(binding_check)
    if not binding_check.ok:
        return ProductionDispatchDecision(
            accepted=False,
            reasons=binding_check.reasons,
            checks=tuple(checks),
            validation=validation,
            graph_fingerprint=graph.fingerprint(),
        )

    submission = hand_graph_to_runtime(
        graph, validation, runtime, context, prior_state=prior_state
    )
    reasons = () if submission.accepted else tuple(submission.reasons)
    return ProductionDispatchDecision(
        accepted=submission.accepted,
        reasons=reasons,
        checks=tuple(checks),
        validation=validation,
        submission=submission,
        graph_fingerprint=graph.fingerprint(),
    )