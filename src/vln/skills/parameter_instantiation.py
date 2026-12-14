"""CAP-15-03-03: contract-driven skill parameter instantiation.

CAP-15-03-02 composes a validated :class:`~vln.skills.graph.SkillGraph` whose
nodes still describe *bindings*, not values: context paths, node-output
references and literal slots. This module resolves those declarations against
real production context and real upstream execution outputs, keeps the value
provenance, and validates identity, types and preconditions.

The contract is the authority:

* every required input port must resolve to a real value; an absent binding or
  an absent context path is a blocking reason, never a default;
* a ``from_node`` binding needs an actually produced upstream output value, not
  just a node in the graph;
* ``upstream.<alias>.<port>`` (planner outputs outside the requirement node set)
  is resolved from the supplied real context and stays unresolved when absent;
* an identity-bearing value must carry the current candidate/target identity and
  the current plan digest; a mismatch is rejected, never "corrected";
* raw context values may resolve a parameter, but they do not satisfy parameter
  provenance validation. The output keeps those five states separate.

No SkillGraphValidator replacement, no Kernel authorization, no vehicle motion.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from .contract import (
    SkillContract,
    literal_type_ok,
    summarize,
    types_compatible,
)
from .graph import BindingKind, SkillGraph
from .registry import SkillRegistry
from .requirement_composition import RequirementComposition
from .validator import IssueCode, SkillGraphValidator, ValidationResult

__all__ = [
    "IDENTITY_BEARING_SOURCE_KINDS",
    "IDENTITY_FIELDS",
    "InstantiatedNode",
    "InstantiationStatus",
    "ParameterEvidence",
    "ParameterInstantiation",
    "ParameterSourceKind",
    "ResolvedParameter",
    "instantiate_requirement_graph",
]


class ParameterSourceKind:
    """Where one resolved parameter value came from."""

    CONTRACT_LITERAL = "CONTRACT_LITERAL"
    CONTEXT = "CONTEXT"
    DEFERRED_CONTEXT = "DEFERRED_CONTEXT"
    NODE_OUTPUT = "NODE_OUTPUT"
    PLANNER_OUTPUT = "PLANNER_OUTPUT"
    SCENE_GEOMETRY = "SCENE_GEOMETRY"
    SESSION_OBSERVATION = "SESSION_OBSERVATION"
    EXECUTION_OUTPUT = "EXECUTION_OUTPUT"
    RUNTIME_QUERY = "RUNTIME_QUERY"
    DERIVED = "DERIVED"
    TEST_FIXTURE = "TEST_FIXTURE"
    CONTEXT_RAW = "CONTEXT_RAW"
    NODE_OUTPUT_RAW = "NODE_OUTPUT_RAW"

    ALL = frozenset(
        {
            CONTRACT_LITERAL,
            CONTEXT,
            DEFERRED_CONTEXT,
            NODE_OUTPUT,
            PLANNER_OUTPUT,
            SCENE_GEOMETRY,
            SESSION_OBSERVATION,
            EXECUTION_OUTPUT,
            RUNTIME_QUERY,
            DERIVED,
            TEST_FIXTURE,
            CONTEXT_RAW,
            NODE_OUTPUT_RAW,
        }
    )


#: Kinds whose values are bound to one candidate/scene and must declare the
#: current identity and plan digest.
_IDENTITY_BEARING = frozenset(
    {
        ParameterSourceKind.PLANNER_OUTPUT,
        ParameterSourceKind.SCENE_GEOMETRY,
        ParameterSourceKind.EXECUTION_OUTPUT,
        ParameterSourceKind.DERIVED,
    }
)

_VERIFIED_KINDS = frozenset(
    set(_IDENTITY_BEARING) | {ParameterSourceKind.SESSION_OBSERVATION,
                              ParameterSourceKind.RUNTIME_QUERY,
                              ParameterSourceKind.TEST_FIXTURE,
                              ParameterSourceKind.CONTRACT_LITERAL}
)

#: The complete identity an identity-bearing value must declare. Expected
#: values are taken from the trusted composition provenance; a missing field is
#: a rejection, never a default or a value remembered from elsewhere.
_IDENTITY_FIELDS = (
    "scene_id",
    "bay_id",
    "slot_node_id",
    "target_id",
    "planner_candidate_id",
)

#: Public aliases for downstream pre-dispatch integration. They describe the
#: same values this module already enforces; they add no new requirement here.
IDENTITY_FIELDS = _IDENTITY_FIELDS
IDENTITY_BEARING_SOURCE_KINDS = _IDENTITY_BEARING

_SCALAR_TYPES = frozenset({"string", "integer", "number", "boolean"})


class InstantiationStatus:
    COMPOSITION_NOT_VALIDATED = "COMPOSITION_NOT_VALIDATED"
    PARAMETERS_INCOMPLETE = "PARAMETERS_INCOMPLETE"
    PROVENANCE_INCOMPLETE = "PROVENANCE_INCOMPLETE"
    PRECONDITIONS_UNSATISFIED = "PRECONDITIONS_UNSATISFIED"
    STRUCTURALLY_INVALID = "STRUCTURALLY_INVALID"
    READY_FOR_EXECUTION = "READY_FOR_EXECUTION"

    ALL = frozenset(
        {
            COMPOSITION_NOT_VALIDATED,
            PARAMETERS_INCOMPLETE,
            PROVENANCE_INCOMPLETE,
            PRECONDITIONS_UNSATISFIED,
            STRUCTURALLY_INVALID,
            READY_FOR_EXECUTION,
        }
    )


@dataclass(frozen=True)
class ParameterEvidence:
    """A real value plus the provenance the caller measured for it."""

    value: Any
    source_kind: str
    source: str
    evidence_ref: str = ""
    target_identity: Mapping[str, str] = field(default_factory=dict)
    plan_digest: str = ""
    observation_revision: Optional[int] = None
    type_name: Optional[str] = None

    def __post_init__(self) -> None:
        if isinstance(self.value, ParameterEvidence):
            raise ValueError("ParameterEvidence cannot wrap another ParameterEvidence")
        if self.source_kind not in ParameterSourceKind.ALL:
            raise ValueError(f"unknown source_kind {self.source_kind!r}")
        if type(self.source) is not str or not self.source.strip():
            raise ValueError("source must be a non-blank string")
        for key, value in self.target_identity.items():
            if type(key) is not str or type(value) is not str:
                raise ValueError("target_identity must map strings to strings")
        if type(self.plan_digest) is not str:
            raise ValueError("plan_digest must be a string")
        if self.observation_revision is not None and (
            type(self.observation_revision) is not int
            or self.observation_revision < 0
        ):
            raise ValueError("observation_revision must be a non-negative int")
        if self.type_name is not None and (
            type(self.type_name) is not str or not self.type_name.strip()
        ):
            raise ValueError("type_name must be a non-blank string or None")

    def to_metadata(self) -> dict:
        return {
            "source_kind": self.source_kind,
            "source": self.source,
            "evidence_ref": self.evidence_ref,
            "target_identity": dict(self.target_identity),
            "plan_digest": self.plan_digest,
            "observation_revision": self.observation_revision,
            "type_name": self.type_name,
        }


@dataclass(frozen=True)
class ResolvedParameter:
    """One resolved input port with its value, source and checks."""

    node_id: str
    skill_id: str
    port: str
    port_type: str
    required: bool
    binding_kind: str
    source_path: str
    value: Any
    value_digest: str
    source_kind: str
    evidence_ref: str = ""
    target_identity: Mapping[str, str] = field(default_factory=dict)
    plan_digest: str = ""
    observation_revision: Optional[int] = None
    type_verified: bool = False
    provenance_verified: bool = False

    def to_metadata(self) -> dict:
        return {
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "port": self.port,
            "port_type": self.port_type,
            "required": self.required,
            "binding_kind": self.binding_kind,
            "source_path": self.source_path,
            "value_digest": self.value_digest,
            "value_preview": summarize(self.value, max_depth=2, max_items=5),
            "source_kind": self.source_kind,
            "evidence_ref": self.evidence_ref,
            "target_identity": dict(self.target_identity),
            "plan_digest": self.plan_digest,
            "observation_revision": self.observation_revision,
            "type_verified": self.type_verified,
            "provenance_verified": self.provenance_verified,
        }


@dataclass(frozen=True)
class InstantiatedNode:
    """One graph node with its resolved parameters and preserved identity."""

    node_id: str
    skill_id: str
    skill_version: str
    depends_on: tuple[str, ...]
    requirement_id: Optional[str]
    capability: Optional[str]
    parameters: tuple[ResolvedParameter, ...] = ()
    unresolved_required: tuple[str, ...] = ()
    unresolved_optional: tuple[str, ...] = ()
    preconditions: tuple[str, ...] = ()

    @property
    def complete(self) -> bool:
        return not self.unresolved_required

    def parameters_by_port(self) -> dict[str, Any]:
        return {item.port: item.value for item in self.parameters}

    def to_metadata(self) -> dict:
        return {
            "node_id": self.node_id,
            "skill_id": self.skill_id,
            "skill_version": self.skill_version,
            "depends_on": list(self.depends_on),
            "requirement_id": self.requirement_id,
            "capability": self.capability,
            "complete": self.complete,
            "parameters": [item.to_metadata() for item in self.parameters],
            "unresolved_required": list(self.unresolved_required),
            "unresolved_optional": list(self.unresolved_optional),
            "preconditions": list(self.preconditions),
        }


@dataclass(frozen=True)
class ParameterInstantiation:
    """The instantiated graph plus the five separate readiness states."""

    status: str
    graph: Optional[SkillGraph]
    nodes: tuple[InstantiatedNode, ...]
    validation: Optional[ValidationResult]
    structurally_validated: bool
    parameters_instantiated: bool
    provenance_validated: bool
    preconditions_satisfied: bool
    ready_for_execution: bool
    unresolved_required: tuple[str, ...] = ()
    unresolved_optional: tuple[str, ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.status not in InstantiationStatus.ALL:
            raise ValueError(f"unknown instantiation status {self.status!r}")

    def node(self, node_id: str) -> InstantiatedNode:
        for item in self.nodes:
            if item.node_id == node_id:
                return item
        raise KeyError(node_id)

    def execution_parameters(self) -> dict[str, dict[str, Any]]:
        """Node id -> resolved port values for the downstream execution layer."""

        return {
            item.node_id: item.parameters_by_port()
            for item in self.nodes
            if item.complete
        }

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.parameter_instantiation.v1",
            "status": self.status,
            "states": {
                "structurally_validated": self.structurally_validated,
                "parameters_instantiated": self.parameters_instantiated,
                "provenance_validated": self.provenance_validated,
                "preconditions_satisfied": self.preconditions_satisfied,
                "ready_for_execution": self.ready_for_execution,
            },
            "graph": None if self.graph is None else self.graph.to_dict(),
            "nodes": [item.to_metadata() for item in self.nodes],
            "validation": (
                None
                if self.validation is None
                else {
                    "ok": self.validation.ok,
                    "execution_ready": self.validation.execution_ready,
                    "issues": [
                        {
                            "code": item.code,
                            "message": item.message,
                            "node_id": item.node_id,
                            "severity": item.severity,
                        }
                        for item in self.validation.issues
                    ],
                    "node_statuses": dict(self.validation.node_statuses),
                    "graph_fingerprint": self.validation.graph_fingerprint,
                }
            ),
            "unresolved_required": list(self.unresolved_required),
            "unresolved_optional": list(self.unresolved_optional),
            "provenance": dict(self.provenance),
            "kernel_authorization_granted": False,
        }


def _digest(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(summarize(value, max_depth=4), sort_keys=True, default=str).encode(
            "utf-8"
        )
    ).hexdigest()


_MISSING = object()


def _resolve_path(context: Mapping[str, Any], path: str) -> Any:
    current: Any = context
    for part in path.split("."):
        if isinstance(current, ParameterEvidence):
            return _MISSING
        if not isinstance(current, Mapping) or part not in current:
            return _MISSING
        current = current[part]
    return current


def _value_type_name(value: Any) -> str:
    if value is None:
        return "null"
    if type(value) is bool:
        return "boolean"
    if type(value) is int:
        return "integer"
    if type(value) is float:
        return "number"
    if isinstance(value, str):
        return "string"
    if isinstance(value, (list, tuple)):
        return "array"
    if isinstance(value, Mapping):
        return "object"
    return type(value).__name__


def _type_ok(value: Any, port_type: str, type_name: Optional[str]) -> tuple[bool, str]:
    if type_name is not None and not types_compatible(type_name, port_type):
        return False, f"{type_name}!={port_type}"
    if port_type in _SCALAR_TYPES:
        if not literal_type_ok(value, port_type):
            return False, f"{_value_type_name(value)}!={port_type}"
        return True, port_type
    if port_type == "any":
        return True, "any"
    if type_name is not None:
        return True, type_name
    # No structural schema for the high-level object types: presence is the
    # only check the contract allows here and it is recorded as such.
    return True, f"PRESENCE_ONLY:{_value_type_name(value)}"


def _identity_checks(
    evidence: ParameterEvidence,
    expected_identity: Mapping[str, str],
    expected_digest: str,
) -> tuple[str, ...]:
    reasons: list[str] = []
    declared_identity = evidence.target_identity
    for key, declared in declared_identity.items():
        expected = expected_identity.get(key)
        if expected is None:
            reasons.append(f"IDENTITY_KEY_NOT_EXPECTED:{key}")
        elif declared != expected:
            reasons.append(f"TARGET_IDENTITY_MISMATCH:{key}:{declared}!={expected}")
    # Completeness is checked against the full expected field set, not only the
    # keys the evidence happened to declare.
    for field in _IDENTITY_FIELDS:
        declared = str(declared_identity.get(field, "")).strip()
        if not declared:
            reasons.append(f"IDENTITY_INCOMPLETE:{field}")
        elif not str(expected_identity.get(field, "")).strip():
            # The trusted context cannot confirm this field: fail closed rather
            # than inferring a value from a default or a previous run.
            reasons.append(f"IDENTITY_UNVERIFIABLE:{field}")
    if expected_digest:
        if not evidence.plan_digest:
            reasons.append("DIGEST_NOT_DECLARED")
        elif evidence.plan_digest != expected_digest:
            reasons.append(
                f"PLAN_DIGEST_MISMATCH:{evidence.plan_digest[:12]}"
                f"!={expected_digest[:12]}"
            )
    elif evidence.plan_digest:
        reasons.append("PLAN_DIGEST_UNVERIFIABLE")
    return tuple(reasons)


def _provenance_verified(
    evidence: Optional[ParameterEvidence],
    *,
    expected_identity: Mapping[str, str],
    expected_digest: str,
) -> tuple[bool, tuple[str, ...]]:
    if evidence is None:
        return False, ()
    reasons: list[str] = []
    if evidence.source_kind in _IDENTITY_BEARING:
        if not evidence.target_identity:
            reasons.append("IDENTITY_NOT_DECLARED")
        reasons.extend(
            _identity_checks(evidence, expected_identity, expected_digest)
        )
    verified = evidence.source_kind in _VERIFIED_KINDS and not reasons
    return verified, tuple(reasons)


def _resolve_binding_value(
    node,
    contract: SkillContract,
    port,
    binding,
    *,
    context: Mapping[str, Any],
    node_outputs: Mapping[str, Mapping[str, Any]],
    expected_identity: Mapping[str, str],
    expected_digest: str,
) -> tuple[Optional[ResolvedParameter], Optional[str], bool]:
    """Resolve one input; return (parameter, blocking reason, optional_missing)."""

    if binding.kind == BindingKind.LITERAL:
        ok, detail = _type_ok(binding.ref, port.type, None)
        if not ok:
            return None, f"INPUT_TYPE_MISMATCH:{port.name}:{detail}", False
        value = binding.ref
        evidence = None
        source_kind = ParameterSourceKind.CONTRACT_LITERAL
        source_path = f"literal:{port.name}"
        evidence_ref = ""
        identity: Mapping[str, str] = {}
        digest = ""
        revision = None
        type_verified = True
        provenance_verified = True
        source_reasons: tuple[str, ...] = ()
    elif binding.kind == BindingKind.CONTEXT:
        path = str(binding.ref)
        deferred = path.startswith("upstream.")
        raw = _resolve_path(context, path)
        if raw is _MISSING or raw is None:
            reason = (
                f"MISSING_DEFERRED_CONTEXT:{path}"
                if deferred
                else f"MISSING_CONTEXT:{path}"
            )
            return None, reason, not port.required
        evidence = raw if isinstance(raw, ParameterEvidence) else None
        value = evidence.value if evidence is not None else raw
        source_kind = (
            evidence.source_kind
            if evidence is not None
            else ParameterSourceKind.CONTEXT_RAW
        )
        source_path = path
        evidence_ref = "" if evidence is None else evidence.evidence_ref
        identity = {} if evidence is None else evidence.target_identity
        digest = "" if evidence is None else evidence.plan_digest
        revision = None if evidence is None else evidence.observation_revision
        type_verified, detail = _type_ok(
            value, port.type, None if evidence is None else evidence.type_name
        )
        if not type_verified:
            return None, f"INPUT_TYPE_MISMATCH:{port.name}:{detail}", False
        provenance_verified, source_reasons = _provenance_verified(
            evidence,
            expected_identity=expected_identity,
            expected_digest=expected_digest,
        )
        if source_reasons:
            return (
                None,
                f"PARAMETER_PROVENANCE_REJECTED:{port.name}:"
                + ",".join(source_reasons),
                False,
            )
    else:  # node output
        source_node_id = binding.source_node_id or ""
        source_output = binding.source_output or ""
        source_node = next(
            (item for item in node.graph_nodes if item.node_id == source_node_id),
            None,
        )
        if source_node is None:
            return None, f"UPSTREAM_NODE_MISSING:{source_node_id}", False
        source_contract = node.registry.get(source_node.skill_id)
        if source_contract.output_port(source_output) is None:
            return (
                None,
                f"UPSTREAM_OUTPUT_PORT_UNDECLARED:{source_node_id}.{source_output}",
                False,
            )
        outputs = node_outputs.get(source_node_id) or {}
        raw = outputs.get(source_output, _MISSING)
        if raw is _MISSING or raw is None:
            reason = f"UPSTREAM_OUTPUT_NOT_PRODUCED:{source_node_id}.{source_output}"
            return None, reason, not port.required
        evidence = raw if isinstance(raw, ParameterEvidence) else None
        value = evidence.value if evidence is not None else raw
        source_kind = (
            evidence.source_kind
            if evidence is not None
            else ParameterSourceKind.NODE_OUTPUT_RAW
        )
        source_path = f"{source_node_id}.{source_output}"
        evidence_ref = "" if evidence is None else evidence.evidence_ref
        identity = {} if evidence is None else evidence.target_identity
        digest = "" if evidence is None else evidence.plan_digest
        revision = None if evidence is None else evidence.observation_revision
        type_verified, detail = _type_ok(
            value, port.type, None if evidence is None else evidence.type_name
        )
        if not type_verified:
            return None, f"INPUT_TYPE_MISMATCH:{port.name}:{detail}", False
        provenance_verified, source_reasons = _provenance_verified(
            evidence,
            expected_identity=expected_identity,
            expected_digest=expected_digest,
        )
        if source_reasons:
            return (
                None,
                f"PARAMETER_PROVENANCE_REJECTED:{port.name}:"
                + ",".join(source_reasons),
                False,
            )

    parameter = ResolvedParameter(
        node_id=node.node.node_id,
        skill_id=node.node.skill_id,
        port=port.name,
        port_type=port.type,
        required=port.required,
        binding_kind=binding.kind,
        source_path=source_path,
        value=value,
        value_digest=_digest(value),
        source_kind=source_kind,
        evidence_ref=evidence_ref,
        target_identity=dict(identity),
        plan_digest=digest,
        observation_revision=revision,
        type_verified=type_verified,
        provenance_verified=provenance_verified,
    )
    return parameter, None, False


@dataclass
class _NodeLookup:
    """Small adapter so binding resolution can see the graph and registry."""

    node: Any
    graph_nodes: Sequence[Any]
    registry: SkillRegistry


def instantiate_requirement_graph(
    composition: RequirementComposition,
    registry: Optional[SkillRegistry] = None,
    *,
    context: Optional[Mapping[str, Any]] = None,
    node_outputs: Optional[Mapping[str, Mapping[str, Any]]] = None,
    facts: Optional[Mapping[str, str]] = None,
    context_types: Optional[Mapping[str, str]] = None,
) -> ParameterInstantiation:
    """Resolve every node input of a validated requirement composition."""

    if not isinstance(composition, RequirementComposition):
        raise TypeError("composition must be a RequirementComposition")
    if registry is None:
        from .production_stages import build_production_registry

        registry = build_production_registry()
    context = dict(context or {})
    node_outputs = dict(node_outputs or {})
    resolved_facts = dict(composition.provenance.get("facts") or {})
    resolved_facts.update(dict(facts or {}))
    expected_identity = dict(composition.provenance.get("target_identity") or {})
    expected_digest = str(composition.provenance.get("source_plan_digest") or "")
    provenance = {
        "source": "vln.skills.parameter_instantiation:instantiate_requirement_graph",
        "composition_status": composition.status,
        "composition_data_class": composition.provenance.get("data_class"),
        "target_identity": expected_identity,
        "source_plan_digest": expected_digest,
        "facts": resolved_facts,
        "context_paths": sorted(_context_paths(context)),
        "node_output_nodes": sorted(node_outputs),
        "semantic_note": (
            "parameter resolution and provenance validation only; no Kernel "
            "authorization, no motion and no parking completion"
        ),
    }

    if composition.status != "GRAPH_VALIDATED" or composition.graph is None:
        return ParameterInstantiation(
            status=InstantiationStatus.COMPOSITION_NOT_VALIDATED,
            graph=composition.graph,
            nodes=(),
            validation=composition.validation,
            structurally_validated=bool(
                composition.validation is not None
                and composition.validation.ok
            ),
            parameters_instantiated=False,
            provenance_validated=False,
            preconditions_satisfied=False,
            ready_for_execution=False,
            unresolved_required=(
                f"COMPOSITION_NOT_VALIDATED:{composition.status}",
                *composition.unresolved_requirements,
            ),
            provenance=provenance,
        )

    graph = composition.graph
    nodes: list[InstantiatedNode] = []
    unresolved_required: list[str] = []
    unresolved_optional: list[str] = []
    for node in graph.nodes:
        contract = registry.get(node.skill_id)
        lookup = _NodeLookup(
            node=node, graph_nodes=graph.nodes, registry=registry
        )
        parameters: list[ResolvedParameter] = []
        node_required: list[str] = []
        node_optional: list[str] = []
        for port in contract.input_schema:
            binding = node.binding(port.name)
            if binding is None:
                reason = f"INPUT_NOT_BOUND:{node.node_id}:{port.name}"
                if port.required:
                    node_required.append(reason)
                    unresolved_required.append(reason)
                else:
                    node_optional.append(reason)
                    unresolved_optional.append(reason)
                continue
            parameter, reason, optional_missing = _resolve_binding_value(
                lookup,
                contract,
                port,
                binding,
                context=context,
                node_outputs=node_outputs,
                expected_identity=expected_identity,
                expected_digest=expected_digest,
            )
            if parameter is not None:
                parameters.append(parameter)
                continue
            if optional_missing:
                node_optional.append(str(reason))
                unresolved_optional.append(str(reason))
                continue
            if reason is None:
                continue
            if reason.startswith("PARAMETER_PROVENANCE_REJECTED"):
                node_required.append(reason)
                unresolved_required.append(reason)
            elif reason.startswith("INPUT_TYPE_MISMATCH"):
                node_required.append(reason)
                unresolved_required.append(reason)
            elif reason.startswith(
                (
                    "MISSING_CONTEXT",
                    "MISSING_DEFERRED_CONTEXT",
                    "UPSTREAM_OUTPUT_NOT_PRODUCED",
                    "UPSTREAM_NODE_MISSING",
                    "UPSTREAM_OUTPUT_PORT_UNDECLARED",
                )
            ):
                node_required.append(reason)
                unresolved_required.append(reason)
            else:
                node_required.append(reason)
                unresolved_required.append(reason)
        nodes.append(
            InstantiatedNode(
                node_id=node.node_id,
                skill_id=node.skill_id,
                skill_version=node.skill_version,
                depends_on=tuple(node.depends_on),
                requirement_id=node.metadata.get("requirement_id"),
                capability=node.metadata.get("capability"),
                parameters=tuple(parameters),
                unresolved_required=tuple(dict.fromkeys(node_required)),
                unresolved_optional=tuple(dict.fromkeys(node_optional)),
                preconditions=tuple(item.code for item in contract.preconditions),
            )
        )

    parameters_instantiated = not unresolved_required
    provenance_validated = parameters_instantiated and all(
        item.provenance_verified
        for node in nodes
        for item in node.parameters
        if item.required
    )

    validation = SkillGraphValidator(
        registry,
        context_types=dict(context_types or {}),
        facts=resolved_facts,
        require_completion_gate=False,
    ).validate(graph)
    structurally_validated = bool(validation.ok)
    precondition_codes = {
        IssueCode.PRECONDITION_UNKNOWN,
        IssueCode.PRECONDITION_UNSATISFIED,
        IssueCode.UNRESOLVED_UNKNOWN,
    }
    preconditions_satisfied = bool(
        composition.validation is not None
        and composition.validation.ok
        and not any(item.code in precondition_codes for item in validation.issues)
    )
    if not structurally_validated:
        # Keep the validator's own error codes as explicit blocking reasons;
        # do not narrow them to precondition codes only.
        for issue in validation.errors:
            reason = f"VALIDATION_ERROR:{issue.code}"
            if issue.node_id:
                reason += f":{issue.node_id}"
            unresolved_required.append(reason)
    ready = bool(
        structurally_validated
        and parameters_instantiated
        and provenance_validated
        and preconditions_satisfied
    )

    if not parameters_instantiated:
        status = InstantiationStatus.PARAMETERS_INCOMPLETE
    elif not provenance_validated:
        status = InstantiationStatus.PROVENANCE_INCOMPLETE
    elif not preconditions_satisfied:
        status = InstantiationStatus.PRECONDITIONS_UNSATISFIED
    elif not structurally_validated:
        status = InstantiationStatus.STRUCTURALLY_INVALID
    else:
        status = InstantiationStatus.READY_FOR_EXECUTION

    return ParameterInstantiation(
        status=status,
        graph=graph,
        nodes=tuple(nodes),
        validation=validation,
        structurally_validated=structurally_validated,
        parameters_instantiated=parameters_instantiated,
        provenance_validated=provenance_validated,
        preconditions_satisfied=preconditions_satisfied,
        ready_for_execution=ready,
        unresolved_required=tuple(dict.fromkeys(unresolved_required)),
        unresolved_optional=tuple(dict.fromkeys(unresolved_optional)),
        provenance=provenance,
    )


def _context_paths(value: Any, prefix: str = "") -> list[str]:
    paths: list[str] = []
    if isinstance(value, Mapping):
        for key, item in value.items():
            path = f"{prefix}.{key}" if prefix else str(key)
            if isinstance(item, Mapping) and item:
                paths.extend(_context_paths(item, path))
            else:
                paths.append(path)
    return paths