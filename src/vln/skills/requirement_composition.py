"""CAP-15-03-02: requirement extraction -> skill selection and composition.

CAP-15-03-01 records, per required capability, the *first* executable contract
found by stage. That is an initial capability binding, not a selection: it does
not compare all candidates, does not evaluate the declared input bindings of a
requirement's evidence, and silently keeps the first candidate when several
exist. This module performs the real selection and then composes the required
capabilities into the existing :class:`~vln.skills.graph.SkillGraph`, reusing
:class:`~vln.skills.validator.SkillGraphValidator` for validation.

Rules:

* only ``REQUIRED_EXECUTABLE`` requirements can become executable nodes;
  ``REQUIRED_BLOCKED`` requirements are reported with their original blocker
  and never enter an executable graph;
* a candidate must be executable, declare every required input, be recoverable
  from its declared context bindings, and satisfy its declared capability
  requirements under the supplied facts;
* re-observation and recovery are matched by their actual role (re-observation
  binding / legal branch sink and recovery action), never by "an observation
  skill exists";
* when several candidates remain equally suitable the result is ``AMBIGUOUS``;
  the module does not pick one by name;
* requirement dependency edges become ``depends_on`` edges and their node-output
  bindings; an upstream planner output that is not part of the requirement set
  is bound to an explicit ``upstream.<node>.<port>`` context path and reported
  as deferred, not fabricated.

No vehicle motion, Kernel call, model call or Task runtime is created here.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from .contract import SkillContract, SkillMode, SkillStatus
from .graph import FailurePolicy, InputBinding, SkillGraph, SkillNode
from .planner_graph_adapter import PlannerGraphStatus
from .registry import SkillRegistry
from .requirement_extraction import (
    CAPABILITY_ALIGNMENT,
    CAPABILITY_APPROACH,
    CAPABILITY_ENTRY,
    CAPABILITY_POSE_REFINEMENT,
    CAPABILITY_RECOVERY,
    CAPABILITY_REOBSERVATION,
    CAPABILITIES,
    RequirementExtraction,
    RequirementExtractionStatus,
    RequirementStatus,
    SkillRequirement,
)
from .validator import SkillGraphValidator, ValidationResult

__all__ = [
    "RequirementComposition",
    "RequirementCompositionStatus",
    "RequirementSelectionStatus",
    "RequirementSkillSelection",
    "compose_requirement_graph",
    "requirement_report_payloads",
    "requirement_report_composition",
    "select_skill_for_requirement",
]

#: Stable role names for the capability nodes. They match the aliases the
#: production contracts already use for their node-output bindings; they are
#: role names, not a fixed task sequence (only required roles are emitted).
_NODE_IDS = {
    CAPABILITY_APPROACH: "execute_approach",
    CAPABILITY_ALIGNMENT: "align_vehicle",
    CAPABILITY_ENTRY: "enter_bay",
    CAPABILITY_POSE_REFINEMENT: "refine_pose",
    CAPABILITY_REOBSERVATION: "reobserve_scene",
    CAPABILITY_RECOVERY: "recover_branch",
}

_RECOVERY_SINK_STAGES = frozenset({"recovery", "observation", "planning"})


class RequirementSelectionStatus:
    """One requirement's skill selection outcome.

    ``SELECTED`` is used only when the requirement is executable and exactly
    one candidate survives every check. ``BLOCKED`` keeps the requirement's own
    blocker even if a skill exists; it can never become an executable node.
    """

    SELECTED = "SELECTED"
    AMBIGUOUS = "AMBIGUOUS"
    UNAVAILABLE = "UNAVAILABLE"
    NOT_FOUND = "NOT_FOUND"
    BLOCKED = "BLOCKED"
    NOT_REQUIRED = "NOT_REQUIRED"

    ALL = frozenset(
        {
            SELECTED,
            AMBIGUOUS,
            UNAVAILABLE,
            NOT_FOUND,
            BLOCKED,
            NOT_REQUIRED,
        }
    )


class RequirementCompositionStatus:
    """Composition outcome; values reuse the existing planner graph vocabulary."""

    VALIDATED = PlannerGraphStatus.GRAPH_VALIDATED
    EVIDENCE_PENDING = PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE
    INFEASIBLE = PlannerGraphStatus.COMPOSITION_INFEASIBLE
    NOT_READY = PlannerGraphStatus.COMPOSITION_NOT_READY
    UNSUPPORTED = PlannerGraphStatus.PLANNING_STAGE_UNSUPPORTED
    FAILED = PlannerGraphStatus.COMPOSITION_FAILED
    GRAPH_INVALID = PlannerGraphStatus.GRAPH_INVALID

    ALL = frozenset(
        {
            VALIDATED,
            EVIDENCE_PENDING,
            INFEASIBLE,
            NOT_READY,
            UNSUPPORTED,
            FAILED,
            GRAPH_INVALID,
        }
    )


def _digest(value: Any) -> str:
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, default=str).encode("utf-8")
    ).hexdigest()


def _declared_bindings(contract: SkillContract) -> dict[str, Any]:
    return dict(contract.metadata.get("context_bindings") or {})


def _binding_paths(contract: SkillContract) -> tuple[str, ...]:
    return tuple(str(value) for value in _declared_bindings(contract).values())


def _has_reobservation_binding(contract: SkillContract) -> bool:
    return any("reobserve" in path for path in _binding_paths(contract))


def _has_capture_binding(contract: SkillContract) -> bool:
    return any("capture_request" in path for path in _binding_paths(contract))


def _unsatisfied_capabilities(
    contract: SkillContract, facts: Mapping[str, str]
) -> tuple[str, ...]:
    return tuple(
        f"{capability}={facts.get(capability, 'UNKNOWN')}"
        for capability in contract.required_capabilities
        if facts.get(capability) != "SATISFIED"
    )


def _recovery_action(requirement: SkillRequirement) -> Optional[str]:
    source = requirement.evidence_provenance.get("evidence_source")
    if isinstance(source, Mapping):
        action = source.get("recovery_action")
        if isinstance(action, str) and action.strip():
            return action
    return None


def _role_match(
    requirement: SkillRequirement,
    contract: SkillContract,
    facts: Mapping[str, str],
) -> tuple[bool, tuple[str, ...]]:
    """Capability-role checks that stage/mode alone cannot express."""

    reasons: list[str] = []
    bindings = _declared_bindings(contract)
    for port in contract.input_schema:
        if port.required and port.name not in bindings:
            reasons.append(f"INPUT_BINDING_MISSING:{port.name}")

    if requirement.capability == CAPABILITY_REOBSERVATION:
        if contract.execution_mode != SkillMode.OBSERVE:
            reasons.append(f"REOBSERVATION_REQUIRES_OBSERVE_MODE:{contract.execution_mode}")
        if not _has_reobservation_binding(contract):
            reasons.append("RE_OBSERVATION_BINDING_MISMATCH")
        if _has_capture_binding(contract) and not _has_reobservation_binding(contract):
            reasons.append("GENERIC_OBSERVATION_SKILL_NOT_A_REOBSERVATION_SINK")

    if requirement.capability == CAPABILITY_RECOVERY:
        if contract.existing_stage not in _RECOVERY_SINK_STAGES:
            reasons.append(
                f"RECOVERY_SKILL_NOT_A_BRANCH_SINK:{contract.existing_stage}"
            )
        action = _recovery_action(requirement)
        if action == "reobserve":
            if contract.execution_mode != SkillMode.OBSERVE or not _has_reobservation_binding(
                contract
            ):
                reasons.append("RECOVERY_ACTION_REOBSERVE_NOT_SERVED")
        elif action in ("alt_plan", "alternative_plan"):
            if (
                contract.execution_mode != SkillMode.COMPUTE
                or contract.existing_stage != "planning"
            ):
                reasons.append("RECOVERY_ACTION_ALT_PLAN_NOT_SERVED")
        elif action is None:
            if contract.existing_stage != "recovery":
                reasons.append("RECOVERY_ACTION_UNSPECIFIED_NOT_A_RECOVERY_STAGE")
        else:
            reasons.append(f"RECOVERY_ACTION_UNSUPPORTED:{action}")

    unmet = _unsatisfied_capabilities(contract, facts)
    reasons.extend(f"CAPABILITY_UNMET:{item}" for item in unmet)
    return not reasons, tuple(reasons)


def _candidate_pool(
    requirement: SkillRequirement, registry: SkillRegistry
) -> tuple[SkillContract, ...]:
    if requirement.capability == CAPABILITY_RECOVERY:
        return tuple(registry.get(item) for item in registry.skill_ids)
    return tuple(
        registry.get(item)
        for item in registry.skill_ids
        if registry.get(item).existing_stage == requirement.stage
    )


@dataclass(frozen=True)
class RequirementSkillSelection:
    """The result of selecting a skill for one requirement."""

    requirement_id: str
    capability: str
    status: str
    skill_id: Optional[str] = None
    skill_version: Optional[str] = None
    candidate_skill_ids: tuple[str, ...] = ()
    reasons: tuple[str, ...] = ()
    candidate_assessments: tuple[Mapping[str, Any], ...] = ()
    binding_plan: tuple[Mapping[str, Any], ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.capability not in CAPABILITIES:
            raise ValueError(f"unknown capability {self.capability!r}")
        if self.status not in RequirementSelectionStatus.ALL:
            raise ValueError(f"unknown selection status {self.status!r}")
        if self.status == RequirementSelectionStatus.SELECTED and not self.skill_id:
            raise ValueError("a selected requirement needs a skill id")
        if (
            self.status
            in (
                RequirementSelectionStatus.AMBIGUOUS,
                RequirementSelectionStatus.UNAVAILABLE,
                RequirementSelectionStatus.NOT_FOUND,
                RequirementSelectionStatus.BLOCKED,
            )
            and not self.reasons
        ):
            raise ValueError(f"{self.status} selection needs reasons")

    @property
    def selected(self) -> bool:
        return self.status == RequirementSelectionStatus.SELECTED

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.requirement_selection.v1",
            "requirement_id": self.requirement_id,
            "capability": self.capability,
            "status": self.status,
            "skill_id": self.skill_id,
            "skill_version": self.skill_version,
            "candidate_skill_ids": list(self.candidate_skill_ids),
            "reasons": list(self.reasons),
            "candidate_assessments": [
                dict(item) for item in self.candidate_assessments
            ],
            "binding_plan": [dict(item) for item in self.binding_plan],
            "provenance": dict(self.provenance),
        }


def select_skill_for_requirement(
    requirement: SkillRequirement,
    registry: SkillRegistry,
    *,
    facts: Optional[Mapping[str, str]] = None,
) -> RequirementSkillSelection:
    """Select exactly one suitable registered skill, or report why not."""

    if not isinstance(requirement, SkillRequirement):
        raise TypeError("requirement must be a SkillRequirement")
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    facts = dict(facts or {})
    provenance = {
        "source": "vln.skills.requirement_composition:select_skill_for_requirement",
        "requirement_status": requirement.status,
        "requirement_blocking_state": requirement.blocking_state,
        "stage": requirement.stage,
        "capability": requirement.capability,
        "facts": dict(facts),
    }

    if requirement.status == RequirementStatus.NOT_REQUIRED:
        return RequirementSkillSelection(
            requirement_id=requirement.requirement_id,
            capability=requirement.capability,
            status=RequirementSelectionStatus.NOT_REQUIRED,
            provenance=provenance,
        )

    if requirement.status == RequirementStatus.REQUIRED_BLOCKED:
        return RequirementSkillSelection(
            requirement_id=requirement.requirement_id,
            capability=requirement.capability,
            status=RequirementSelectionStatus.BLOCKED,
            reasons=(
                f"REQUIREMENT_BLOCKED:{requirement.blocking_state}",
                *requirement.unresolved_reasons,
            ),
            provenance=provenance,
        )

    pool = _candidate_pool(requirement, registry)
    if not pool:
        return RequirementSkillSelection(
            requirement_id=requirement.requirement_id,
            capability=requirement.capability,
            status=RequirementSelectionStatus.NOT_FOUND,
            reasons=(f"NO_REGISTERED_SKILL_FOR_STAGE:{requirement.stage}",),
            provenance=provenance,
        )

    assessments: list[dict[str, Any]] = []
    eligible: list[SkillContract] = []
    unavailable: list[str] = []
    for contract in pool:
        reasons: list[str] = []
        if contract.status not in SkillStatus.EXECUTABLE:
            reasons.append(f"SKILL_NOT_EXECUTABLE:{contract.status}")
            unavailable.append(contract.skill_id)
        ok, role_reasons = _role_match(requirement, contract, facts)
        reasons.extend(role_reasons)
        decision = "ELIGIBLE" if not reasons else "REJECTED"
        if not reasons:
            eligible.append(contract)
        assessments.append(
            {
                "skill_id": contract.skill_id,
                "version": contract.version,
                "status": contract.status,
                "execution_mode": contract.execution_mode,
                "decision": decision,
                "reasons": reasons,
            }
        )

    pool_ids = tuple(item.skill_id for item in pool)
    if len(eligible) == 1:
        contract = eligible[0]
        bindings = _declared_bindings(contract)
        binding_plan = tuple(
            {
                "port": port.name,
                "type": port.type,
                "required": port.required,
                "declared": bindings.get(port.name),
            }
            for port in contract.input_schema
        )
        return RequirementSkillSelection(
            requirement_id=requirement.requirement_id,
            capability=requirement.capability,
            status=RequirementSelectionStatus.SELECTED,
            skill_id=contract.skill_id,
            skill_version=contract.version,
            candidate_skill_ids=pool_ids,
            reasons=(),
            candidate_assessments=tuple(assessments),
            binding_plan=binding_plan,
            provenance=provenance,
        )

    if len(eligible) > 1:
        return RequirementSkillSelection(
            requirement_id=requirement.requirement_id,
            capability=requirement.capability,
            status=RequirementSelectionStatus.AMBIGUOUS,
            candidate_skill_ids=tuple(item.skill_id for item in eligible),
            reasons=(
                "MULTIPLE_EQUALLY_SUITABLE_SKILLS:"
                + ",".join(sorted(item.skill_id for item in eligible)),
            ),
            candidate_assessments=tuple(assessments),
            provenance=provenance,
        )

    rejected = tuple(
        f"NO_ELIGIBLE_SKILL:{item['skill_id']}:" + ",".join(item["reasons"])
        for item in assessments
        if item["decision"] == "REJECTED"
    )
    status = (
        RequirementSelectionStatus.UNAVAILABLE
        if unavailable or assessments
        else RequirementSelectionStatus.NOT_FOUND
    )
    return RequirementSkillSelection(
        requirement_id=requirement.requirement_id,
        capability=requirement.capability,
        status=status,
        candidate_skill_ids=pool_ids,
        reasons=rejected,
        candidate_assessments=tuple(assessments),
        provenance=provenance,
    )


@dataclass(frozen=True)
class RequirementComposition:
    """The validated requirement graph, or the explicit reason it was not built."""

    status: str
    graph: Optional[SkillGraph]
    selections: tuple[RequirementSkillSelection, ...]
    validation: Optional[ValidationResult]
    unresolved_requirements: tuple[str, ...] = ()
    deferred_inputs: tuple[Mapping[str, Any], ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.status not in RequirementCompositionStatus.ALL:
            raise ValueError(f"unknown composition status {self.status!r}")

    def selection(self, capability: str) -> RequirementSkillSelection:
        for item in self.selections:
            if item.capability == capability:
                return item
        raise KeyError(capability)

    @property
    def validated(self) -> bool:
        return self.status == RequirementCompositionStatus.VALIDATED

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.requirement_composition.v1",
            "status": self.status,
            "graph": None if self.graph is None else self.graph.to_dict(),
            "selections": [item.to_metadata() for item in self.selections],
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
                    "checks": dict(self.validation.checks),
                    "graph_fingerprint": self.validation.graph_fingerprint,
                }
            ),
            "unresolved_requirements": list(self.unresolved_requirements),
            "deferred_inputs": [dict(item) for item in self.deferred_inputs],
            "provenance": dict(self.provenance),
        }


def _base_facts(extraction: RequirementExtraction) -> dict[str, str]:
    facts: dict[str, str] = {}
    pose = extraction.evidence.get("current_pose")
    if isinstance(pose, Mapping) and "stopped" in pose:
        facts["vehicle_stopped"] = (
            "SATISFIED" if pose.get("stopped") else "UNSATISFIED"
        )
    entry = next(
        (item for item in extraction.requirements if item.capability == CAPABILITY_ENTRY),
        None,
    )
    if entry is not None:
        grid_available = entry.occupancy_evidence_requirements.get("grid_available")
        if grid_available is True:
            facts["occupancy_grid_available"] = "SATISFIED"
        elif grid_available is False:
            facts["occupancy_grid_available"] = "UNSATISFIED"
    return facts


def _resolve_binding(
    port_name: str,
    declared: Any,
    *,
    node_by_capability: Mapping[str, str],
) -> tuple[InputBinding, Optional[dict]]:
    """Bind a declared slot; node outputs outside the set stay deferred."""

    if isinstance(declared, str) and declared.startswith("@"):
        alias, _, output = declared[1:].partition(".")
        target_capability = next(
            (
                capability
                for capability, node_id in node_by_capability.items()
                if node_id == alias
            ),
            None,
        )
        if target_capability is not None:
            return (
                InputBinding.from_node(port_name, alias, output),
                None,
            )
        return (
            InputBinding.from_context(port_name, f"upstream.{alias}.{output}"),
            {
                "port": port_name,
                "declared_node_output": declared,
                "context_path": f"upstream.{alias}.{output}",
                "reason": "UPSTREAM_OUTPUT_OUTSIDE_REQUIREMENT_SET",
            },
        )
    if isinstance(declared, str) and declared.strip():
        return InputBinding.from_context(port_name, declared), None
    return InputBinding.literal(port_name, declared), None


def _node_metadata(
    requirement: SkillRequirement,
    selection: RequirementSkillSelection,
    extraction: RequirementExtraction,
) -> dict:
    return {
        "requirement_id": requirement.requirement_id,
        "capability": requirement.capability,
        "requirement_status": requirement.status,
        "selection_status": selection.status,
        "source_planner_candidate_id": requirement.source_planner_candidate_id,
        "target_identity": dict(requirement.target_identity),
        "scene_id": extraction.scene_id,
        "source_plan_digest": extraction.source_plan_digest,
    }


def compose_requirement_graph(
    extraction: RequirementExtraction,
    registry: Optional[SkillRegistry] = None,
    *,
    facts: Optional[Mapping[str, str]] = None,
    context_types: Optional[Mapping[str, str]] = None,
    task_id: Optional[str] = None,
) -> RequirementComposition:
    """Select skills for an extraction and compose/validate the SkillGraph."""

    if not isinstance(extraction, RequirementExtraction):
        raise TypeError("extraction must be a RequirementExtraction")
    if registry is None:
        from .production_stages import build_production_registry

        registry = build_production_registry()

    resolved_facts = _base_facts(extraction)
    resolved_facts.update(dict(facts or {}))
    provenance = {
        "source": "vln.skills.requirement_composition:compose_requirement_graph",
        "extraction_status": extraction.status,
        "source_plan_status": extraction.source_plan_status,
        "source_plan_digest": extraction.source_plan_digest,
        "scene_id": extraction.scene_id,
        "task_id": task_id or extraction.task_id,
        "target_identity": dict(extraction.target_identity),
        "data_class": extraction.evidence.get(
            "data_class", "UNSPECIFIED_REQUIREMENT_EXTRACTION"
        ),
        "facts": dict(resolved_facts),
        "registry_skill_ids": list(registry.skill_ids),
        "semantic_note": (
            "skill selection and graph composition only; no Kernel authorization, "
            "no motion and no parking completion"
        ),
    }

    selections = tuple(
        select_skill_for_requirement(item, registry, facts=resolved_facts)
        for item in extraction.requirements
    )
    by_capability = {item.capability: item for item in selections}
    required = tuple(item for item in extraction.requirements if item.required)

    def finish(
        status: str,
        *,
        graph: Optional[SkillGraph] = None,
        validation: Optional[ValidationResult] = None,
        unresolved: Sequence[str] = (),
        deferred: Sequence[Mapping[str, Any]] = (),
        extra: Optional[Mapping[str, Any]] = None,
    ) -> RequirementComposition:
        return RequirementComposition(
            status=status,
            graph=graph,
            selections=selections,
            validation=validation,
            unresolved_requirements=tuple(unresolved),
            deferred_inputs=tuple(deferred),
            provenance={**provenance, **dict(extra or {})},
        )

    # -- dependency integrity (before building anything) -------------------
    dependency_problems: list[str] = []
    seen_edges: set[tuple[str, str]] = set()
    required_ids = {item.requirement_id for item in required}
    for before, after in extraction.dependencies:
        if (before, after) in seen_edges:
            dependency_problems.append(
                f"DUPLICATE_REQUIREMENT_DEPENDENCY:{before}->{after}"
            )
            continue
        seen_edges.add((before, after))
        if before not in required_ids:
            dependency_problems.append(f"DEPENDENCY_ON_NOT_REQUIRED:{before}")
        if after not in required_ids:
            dependency_problems.append(f"DEPENDENCY_ON_NOT_REQUIRED:{after}")
    if dependency_problems:
        return finish(
            RequirementCompositionStatus.FAILED,
            unresolved=dependency_problems,
            extra={"dependency_problems": dependency_problems},
        )

    # -- extraction state gate --------------------------------------------
    if extraction.status != RequirementExtractionStatus.READY:
        unresolved = tuple(
            f"REQUIREMENT_NOT_EXECUTABLE:{item.capability}:{item.status}"
            for item in required
            if not item.executable
        )
        status = (
            RequirementCompositionStatus.INFEASIBLE
            if extraction.status == RequirementExtractionStatus.INFEASIBLE
            else RequirementCompositionStatus.EVIDENCE_PENDING
        )
        return finish(status, unresolved=unresolved)

    # -- selection gate ----------------------------------------------------
    unresolved: list[str] = []
    for requirement in required:
        selection = by_capability[requirement.capability]
        if selection.selected:
            continue
        unresolved.append(
            f"REQUIREMENT_SKILL_{selection.status}:"
            f"{requirement.capability}:{';'.join(selection.reasons)}"
        )
    if unresolved:
        statuses = {by_capability[item.capability].status for item in required}
        if RequirementSelectionStatus.NOT_FOUND in statuses:
            status = RequirementCompositionStatus.UNSUPPORTED
        elif (
            RequirementSelectionStatus.UNAVAILABLE in statuses
            or RequirementSelectionStatus.AMBIGUOUS in statuses
        ):
            status = RequirementCompositionStatus.NOT_READY
        else:
            status = RequirementCompositionStatus.EVIDENCE_PENDING
        return finish(status, unresolved=unresolved)

    # -- build nodes -------------------------------------------------------
    node_by_capability = {
        requirement.capability: _NODE_IDS[requirement.capability]
        for requirement in required
    }
    requirement_node = {
        requirement.requirement_id: node_by_capability[requirement.capability]
        for requirement in required
    }
    dependency_map: dict[str, list[str]] = {
        requirement.requirement_id: [] for requirement in required
    }
    for before, after in extraction.dependencies:
        dependency_map[after].append(requirement_node[before])

    nodes: list[SkillNode] = []
    deferred: list[dict[str, Any]] = []
    for requirement in required:
        selection = by_capability[requirement.capability]
        contract = registry.get(selection.skill_id)
        declarations = _declared_bindings(contract)
        inputs: list[InputBinding] = []
        for port in contract.input_schema:
            declared = declarations.get(port.name)
            if declared is None:
                if port.required:
                    return finish(
                        RequirementCompositionStatus.FAILED,
                        unresolved=(
                            f"INPUT_BINDING_MISSING:{requirement.capability}:{port.name}",
                        ),
                    )
                continue
            binding, deferred_record = _resolve_binding(
                port.name,
                declared,
                node_by_capability=node_by_capability,
            )
            inputs.append(binding)
            if deferred_record is not None:
                deferred.append(
                    {
                        **deferred_record,
                        "capability": requirement.capability,
                        "requirement_id": requirement.requirement_id,
                    }
                )
        nodes.append(
            SkillNode(
                node_id=node_by_capability[requirement.capability],
                skill_id=contract.skill_id,
                skill_version=contract.version,
                inputs=tuple(inputs),
                depends_on=tuple(dict.fromkeys(dependency_map[requirement.requirement_id])),
                default_failure_policy=(
                    FailurePolicy.SAFE_STOP
                    if contract.execution_mode == SkillMode.MOTION
                    else FailurePolicy.FAIL_GRAPH
                ),
                rationale=(
                    f"required by {requirement.capability} requirement "
                    f"{requirement.requirement_id}; planner candidate "
                    f"{requirement.source_planner_candidate_id}"
                ),
                metadata={
                    **_node_metadata(requirement, selection, extraction),
                    "execution_mode": contract.execution_mode,
                },
            )
        )

    node_ids = {node.node_id for node in nodes}
    depended_on = {dep for node in nodes for dep in node.depends_on}
    terminal_ids = tuple(
        sorted(node_id for node_id in node_ids if node_id not in depended_on)
    )
    graph_id = "requirements:" + _digest(
        {
            "scene_id": extraction.scene_id,
            "candidate": extraction.target_identity.get("planner_candidate_id"),
            "requirements": [item.requirement_id for item in required],
            "dependencies": [list(edge) for edge in extraction.dependencies],
        }
    )[:16]
    try:
        graph = SkillGraph(
            graph_id=graph_id,
            task_id=task_id or extraction.task_id,
            scene_id=extraction.scene_id,
            nodes=tuple(nodes),
            terminal_node_ids=terminal_ids,
            entry_node_ids=(),
            metadata={
                "schema": "vln.skill.requirement_composition.v1",
                "source": "vln.skills.requirement_composition",
                "extraction_status": extraction.status,
                "source_plan_status": extraction.source_plan_status,
                "source_plan_digest": extraction.source_plan_digest,
                "target_identity": dict(extraction.target_identity),
                "data_class": extraction.evidence.get(
                    "data_class", "UNSPECIFIED_REQUIREMENT_EXTRACTION"
                ),
                "requirement_ids": [item.requirement_id for item in required],
                "deferred_inputs": [dict(item) for item in deferred],
                "kernel_authorization_granted": False,
            },
        )
    except Exception as error:  # noqa: BLE001 - reported, never hidden
        return finish(
            RequirementCompositionStatus.FAILED,
            unresolved=(f"GRAPH_STRUCTURE_INVALID:{type(error).__name__}:{error}",),
            deferred=deferred,
        )

    validation = SkillGraphValidator(
        registry,
        context_types=dict(context_types or {}),
        facts=resolved_facts,
        require_completion_gate=False,
    ).validate(graph)
    status = (
        RequirementCompositionStatus.VALIDATED
        if validation.ok
        else RequirementCompositionStatus.GRAPH_INVALID
    )
    return finish(
        status,
        graph=graph,
        validation=validation,
        deferred=deferred,
        extra={
            "deferred_inputs": [dict(item) for item in deferred],
            "graph_fingerprint": graph.fingerprint(),
        },
    )

def requirement_report_composition(composition: RequirementComposition) -> dict:
    """Serialise a composition for the runner's result/report path.

    ``RequirementComposition`` exposes ``to_metadata()``, not ``to_dict()``.
    The requirement-mode report path dereferenced the wrong method and crashed
    after a blocked run had already been executed; this single serialiser keeps
    normal and blocked compositions on the same, real method.
    """

    if not isinstance(composition, RequirementComposition):
        raise TypeError("composition must be a RequirementComposition")
    return composition.to_metadata()


def requirement_report_payloads(
    composition: RequirementComposition | None,
    validation: object | None,
) -> dict:
    """The graph/validation/composition payloads written by the report path.

    A blocked composition has ``graph is None`` and may have no validation.
    The report must still archive the real status instead of dereferencing
    absent graph objects.
    """

    if composition is None:
        return {"graph": None, "validation": None, "composition": None}
    if not isinstance(composition, RequirementComposition):
        raise TypeError("composition must be a RequirementComposition or None")
    graph = composition.graph
    return {
        "graph": None if graph is None else graph.to_dict(),
        "validation": (
            None
            if validation is None
            else validation.to_dict()
        ),
        "composition": composition.to_metadata(),
    }
