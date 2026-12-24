"""AB-03-03-01: grounded planning result -> composed, validated Skill Graph.

This module is the production seam between the AB-03 planner adapter
(:mod:`vln.carla.planner_adapter`) and the CAP-13 skill framework. It owns no
planner, no registry and no runtime of its own:

1. it accepts one real :class:`~vln.carla.planner_adapter.PlannerAdapterResult`;
2. it refuses everything that is not a *ready gate plus a feasible joint plan*;
3. it maps the real planning stages (connector / alignment / entry) onto the
   capabilities that are actually registered, by querying the registry -- never
   by naming a fixed skill sequence;
4. it converts the planner result into the composer's existing
   :class:`~vln.skills.planning.PlanningEvidence` and derived
   :class:`~vln.skills.composer.SceneFacts`;
5. it lets the existing :class:`~vln.skills.composer.SkillComposer` compose the
   graph and the existing :class:`~vln.skills.validator.SkillGraphValidator`
   validate it;
6. it only then hands the graph to the existing CAP-13 graph runtime
   (:meth:`vln.skills.session_runtime.GraphSessionRunner.run`), and only when
   the caller explicitly asks for it.

Hard rules enforced here:

* a blocked gate, an infeasible/unknown plan, a missing stage capability or a
  failed validation never yields an executable graph;
* UNKNOWN / OCCUPIED / CONFLICT / CLEAR_AT_TESTED_QUERY occupancy states are
  preserved as blocking gate reasons; they are never promoted to VACANT;
* composition success, graph validation, runtime acceptance, Agent-Kernel
  authorization and parking completion are separate reported states;
* no Agent-Kernel session is created, no permit is registered and no motion is
  authorized by this module.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional

from vln.carla.joint_execution import (
    JointConnectorExecutionPlan,
    joint_connector_plan_from_candidate,
)
from vln.carla.planner_adapter import (
    REPLAY_GATE_CHECKS,
    STATUS_PLANNED,
    PlannerAdapterResult,
)
from vln.carla.joint_parking import JointParkingPlan

from .builtin import build_default_registry
from .composer import (
    CompositionRequest,
    CompositionResult,
    CompositionStatus,
    ParkingTaskSpec,
    PlannerAdvisor,
    SceneFacts,
    SkillComposer,
    TaskConstraints,
    VehicleSnapshot,
    capability_facts,
)
from .contract import SkillContract, SkillMode, SkillStatus
from .graph import BindingKind, SkillGraph
from .planning import JointCandidateEvidence, PlanVerdict, PlanningEvidence
from .production_context import ProductionGraphContext
from .registry import SkillRegistry
from .validator import SkillGraphValidator, ValidationResult

__all__ = [
    "JOINT_CANDIDATE_CONTEXT_PATH",
    "JOINT_EXECUTION_PLAN_OUTPUT",
    "PLANNER_GRAPH_SCHEMA_VERSION",
    "EvidenceSource",
    "GeometryEvidence",
    "PlannerGraphStatus",
    "StageBindingStatus",
    "PlanningStageName",
    "PlannerStageBinding",
    "PlannerGraphResult",
    "RuntimeSubmission",
    "classify_evidence_source",
    "compose_planner_graph",
    "derive_geometry_evidence",
    "derive_joint_execution_plan",
    "derive_planning_evidence",
    "derive_scene_facts",
    "hand_graph_to_runtime",
    "submit_to_runtime",
]

PLANNER_GRAPH_SCHEMA_VERSION = "1"

#: The context path the live approach endpoint skill reads the selected joint
#: candidate from. The graph binds it explicitly; the runtime therefore cannot
#: substitute a freshly-ranked endpoint.
JOINT_CANDIDATE_CONTEXT_PATH = "scene.joint_candidate"
#: The output port of the approach planning node that carries the exact
#: evaluated connector trajectory into the motion/verification nodes.
JOINT_EXECUTION_PLAN_OUTPUT = "joint_execution_plan"


class EvidenceSource:
    """Where a graph input or precondition came from.

    The label is metadata, not evidence: it never upgrades a state. A source
    that cannot be identified stays ``UNKNOWN_SOURCE`` and synthetically
    produced inputs stay ``SYNTHETIC_TEST_FIXTURE``.
    """

    CARLA_OBSERVATION = "CARLA_OBSERVATION"
    SCENE_GEOMETRY = "SCENE_GEOMETRY"
    RUNTIME_QUERY = "RUNTIME_QUERY"
    PLANNER_DERIVED = "PLANNER_DERIVED"
    SYNTHETIC_TEST_FIXTURE = "SYNTHETIC_TEST_FIXTURE"
    UNKNOWN_SOURCE = "UNKNOWN_SOURCE"

    ALL = frozenset(
        {
            CARLA_OBSERVATION,
            SCENE_GEOMETRY,
            RUNTIME_QUERY,
            PLANNER_DERIVED,
            SYNTHETIC_TEST_FIXTURE,
            UNKNOWN_SOURCE,
        }
    )


_SOURCE_KEYWORDS = (
    (EvidenceSource.SYNTHETIC_TEST_FIXTURE, ("SYNTHETIC",)),
    (EvidenceSource.CARLA_OBSERVATION, ("OBSERVATION", "CAMERA", "CAPTURE", "IMAGE")),
    (
        EvidenceSource.SCENE_GEOMETRY,
        (
            "MEASURED",
            "SCENE_GEOMETRY",
            "PARKING_VERDICT",
            "ALIGNMENT_TARGET",
            "POLYGON",
        ),
    ),
    (EvidenceSource.RUNTIME_QUERY, ("RUNTIME", "SNAPSHOT", "QUERY")),
    (EvidenceSource.PLANNER_DERIVED, ("PLANNER", "JOINT", "PLAN")),
)


def classify_evidence_source(value: object) -> str:
    """Classify a production source string; unknown stays unknown."""

    if not isinstance(value, str) or not value.strip():
        return EvidenceSource.UNKNOWN_SOURCE
    text = value.upper()
    for label, keywords in _SOURCE_KEYWORDS:
        if any(keyword in text for keyword in keywords):
            return label
    return EvidenceSource.UNKNOWN_SOURCE


@dataclass(frozen=True)
class GeometryEvidence:
    """The measured-target provenance record used before composition.

    ``production_valid`` is the only flag that may enable measured geometry in
    the graph. It requires a present ``geometry_status == 'valid'``, matching
    bay/slot/target identity, a non-empty polygon and an identified
    ``SCENE_GEOMETRY`` source. A missing status or an unknown/synthetic source
    fails closed.
    """

    geometry_status: Optional[str]
    source: Optional[str]
    source_label: str
    bay_id: Optional[str]
    slot_node_id: Optional[str]
    target_id: Optional[str]
    identity_match: bool
    polygon_present: bool
    production_valid: bool
    reasons: tuple[str, ...] = ()

    def to_dict(self) -> dict:
        return {
            "geometry_status": self.geometry_status,
            "source": self.source,
            "source_label": self.source_label,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "target_id": self.target_id,
            "identity_match": self.identity_match,
            "polygon_present": self.polygon_present,
            "production_valid": self.production_valid,
            "reasons": list(self.reasons),
        }


class PlannerGraphStatus:
    """The composition/validation outcome; never an execution claim."""

    PLANNER_NOT_READY = "PLANNER_NOT_READY"
    PLANNER_NOT_PLANNED = "PLANNER_NOT_PLANNED"
    PLANNER_EVIDENCE_INCOMPLETE = "PLANNER_EVIDENCE_INCOMPLETE"
    PLANNING_STAGE_UNSUPPORTED = "PLANNING_STAGE_UNSUPPORTED"
    COMPOSITION_NOT_READY = "COMPOSITION_NOT_READY"
    COMPOSITION_INFEASIBLE = "COMPOSITION_INFEASIBLE"
    COMPOSITION_FAILED = "COMPOSITION_FAILED"
    GRAPH_INVALID = "GRAPH_INVALID"
    GRAPH_VALIDATED = "GRAPH_VALIDATED"

    ALL = frozenset(
        {
            PLANNER_NOT_READY,
            PLANNER_NOT_PLANNED,
            PLANNER_EVIDENCE_INCOMPLETE,
            PLANNING_STAGE_UNSUPPORTED,
            COMPOSITION_NOT_READY,
            COMPOSITION_INFEASIBLE,
            COMPOSITION_FAILED,
            GRAPH_INVALID,
            GRAPH_VALIDATED,
        }
    )


class StageBindingStatus:
    MATCHED = "MATCHED"
    NO_REGISTERED_SKILL = "NO_REGISTERED_SKILL"
    NO_EXECUTABLE_SKILL = "NO_EXECUTABLE_SKILL"
    CAPABILITY_UNMET = "CAPABILITY_UNMET"
    NOT_COMPOSED = "NOT_COMPOSED"

    ALL = frozenset(
        {
            MATCHED,
            NO_REGISTERED_SKILL,
            NO_EXECUTABLE_SKILL,
            CAPABILITY_UNMET,
            NOT_COMPOSED,
        }
    )


class PlanningStageName:
    CONNECTOR = "connector"
    ALIGNMENT = "alignment"
    ALIGNMENT_VERIFICATION = "alignment_verification"
    ENTRY = "entry"
    ENTRY_VERIFICATION = "entry_verification"

    ALL = frozenset(
        {
            CONNECTOR,
            ALIGNMENT,
            ALIGNMENT_VERIFICATION,
            ENTRY,
            ENTRY_VERIFICATION,
        }
    )


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _digest(value: Any) -> str:
    payload = json.dumps(value, sort_keys=True, ensure_ascii=False, default=str)
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def _satisfied(facts: Mapping[str, str], capability: str) -> bool:
    return facts.get(capability) == "SATISFIED"


def _unmet_capabilities(
    contract: SkillContract, facts: Mapping[str, str]
) -> tuple[str, ...]:
    return tuple(
        capability
        for capability in contract.required_capabilities
        if not _satisfied(facts, capability)
    )


# --------------------------------------------------------------------------- #
# Stage capability mapping (registry-driven, no fixed skill sequence)
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class _StageSpec:
    """What a real planning stage must be served by.

    ``discovered_from_planner`` means the connector stage is resolved through
    the planner id recorded by the joint plan, not through a fixed skill id.
    """

    stage: str
    source_stage: str
    node_ids: tuple[str, ...]
    planning_evidence: tuple[str, ...]
    execution_mode: str
    output_types: tuple[str, ...] = ()
    existing_stage: Optional[str] = None
    discovered_from_planner: bool = False
    #: Live-session realization. The production registry has no connector planner
    #: skill: the recorded connector path is executed by the existing approach
    #: planning/motion chain, which is what the live contracts declare.
    production_node_ids: tuple[str, ...] = ()
    production_execution_mode: Optional[str] = None
    production_existing_stage: Optional[str] = None

    def present(self, candidate: Any) -> bool:
        value = getattr(candidate, self.source_stage, None)
        return isinstance(value, Mapping) and bool(value)

    def resolution(self, production: bool) -> "_StageResolution":
        if production and self.production_node_ids:
            return _StageResolution(
                node_ids=self.production_node_ids,
                execution_mode=self.production_execution_mode or self.execution_mode,
                existing_stage=self.production_existing_stage,
                discovered_from_planner=False,
            )
        return _StageResolution(
            node_ids=self.node_ids,
            execution_mode=self.execution_mode,
            existing_stage=self.existing_stage,
            discovered_from_planner=self.discovered_from_planner,
        )


@dataclass(frozen=True)
class _StageResolution:
    node_ids: tuple[str, ...]
    execution_mode: str
    existing_stage: Optional[str]
    discovered_from_planner: bool


_STAGE_SPECS: tuple[_StageSpec, ...] = (
    _StageSpec(
        stage=PlanningStageName.CONNECTOR,
        source_stage="connector",
        node_ids=("plan_connector",),
        planning_evidence=("connector", "staging_pose"),
        execution_mode=SkillMode.COMPUTE,
        output_types=("connector_result", "connector_topology_plan"),
        discovered_from_planner=True,
        production_node_ids=("execute_approach",),
        production_execution_mode=SkillMode.MOTION,
        production_existing_stage="approach",
    ),
    _StageSpec(
        stage=PlanningStageName.ALIGNMENT,
        source_stage="alignment",
        node_ids=("align_vehicle",),
        planning_evidence=("alignment",),
        execution_mode=SkillMode.MOTION,
        existing_stage="alignment",
    ),
    _StageSpec(
        stage=PlanningStageName.ALIGNMENT_VERIFICATION,
        source_stage="alignment",
        node_ids=("verify_alignment",),
        planning_evidence=("alignment",),
        execution_mode=SkillMode.VERIFY,
        existing_stage="alignment_verification",
    ),
    _StageSpec(
        stage=PlanningStageName.ENTRY,
        source_stage="entry",
        node_ids=("enter_bay",),
        planning_evidence=("entry",),
        execution_mode=SkillMode.MOTION,
        existing_stage="entry",
    ),
    _StageSpec(
        stage=PlanningStageName.ENTRY_VERIFICATION,
        source_stage="entry",
        node_ids=("verify_entry",),
        planning_evidence=("entry",),
        execution_mode=SkillMode.VERIFY,
        existing_stage="entry_verification",
    ),
)


@dataclass(frozen=True)
class PlannerStageBinding:
    """One planning stage and the registered capability that must serve it."""

    stage: str
    planning_evidence: tuple[str, ...]
    node_ids: tuple[str, ...]
    required_execution_mode: str
    status: str
    candidate_skill_ids: tuple[str, ...] = ()
    selected_skill_id: Optional[str] = None
    selected_skill_version: Optional[str] = None
    execution_mode: Optional[str] = None
    kernel_capability: Optional[str] = None
    requires_kernel_authorization: bool = False
    reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.stage not in PlanningStageName.ALL:
            raise ValueError(f"unknown planning stage {self.stage!r}")
        if self.status not in StageBindingStatus.ALL:
            raise ValueError(f"unknown stage binding status {self.status!r}")

    @property
    def matched(self) -> bool:
        return self.status == StageBindingStatus.MATCHED

    def to_dict(self) -> dict:
        return {
            "stage": self.stage,
            "planning_evidence": list(self.planning_evidence),
            "node_ids": list(self.node_ids),
            "required_execution_mode": self.required_execution_mode,
            "status": self.status,
            "candidate_skill_ids": list(self.candidate_skill_ids),
            "selected_skill_id": self.selected_skill_id,
            "selected_skill_version": self.selected_skill_version,
            "execution_mode": self.execution_mode,
            "kernel_capability": self.kernel_capability,
            "requires_kernel_authorization": self.requires_kernel_authorization,
            "reasons": list(self.reasons),
        }


def _discover_stage_contracts(
    spec: _StageSpec,
    registry: SkillRegistry,
    candidate: Any,
    *,
    production: bool,
) -> tuple[SkillContract, ...]:
    resolution = spec.resolution(production)
    if resolution.discovered_from_planner:
        planner_id = str(getattr(candidate, "connector_planner", "") or "")
        found: dict[str, SkillContract] = {}
        for output_type in spec.output_types:
            for contract in registry.query(output_type=output_type):
                found.setdefault(contract.skill_id, contract)
        match = found.get(planner_id)
        return () if match is None else (match,)
    contracts = [
        contract
        for contract in registry.query(execution_mode=resolution.execution_mode)
        if contract.existing_stage == resolution.existing_stage
    ]
    return tuple(sorted(contracts, key=lambda item: item.skill_id))


def _resolve_stage_binding(
    spec: _StageSpec,
    registry: SkillRegistry,
    facts: Mapping[str, str],
    candidate: Any,
    *,
    production: bool = False,
) -> PlannerStageBinding:
    resolution = spec.resolution(production)
    contracts = _discover_stage_contracts(
        spec, registry, candidate, production=production
    )
    if not contracts:
        if resolution.discovered_from_planner:
            reason = (
                "CONNECTOR_PLANNER_NOT_REGISTERED:"
                f"{getattr(candidate, 'connector_planner', '')}"
            )
        else:
            reason = (
                f"NO_REGISTERED_SKILL:{resolution.execution_mode}:"
                f"{resolution.existing_stage}"
            )
        return PlannerStageBinding(
            stage=spec.stage,
            planning_evidence=spec.planning_evidence,
            node_ids=resolution.node_ids,
            required_execution_mode=resolution.execution_mode,
            status=StageBindingStatus.NO_REGISTERED_SKILL,
            reasons=(reason,),
        )

    executable = tuple(
        contract
        for contract in contracts
        if contract.status in SkillStatus.EXECUTABLE
    )
    if not executable:
        return PlannerStageBinding(
            stage=spec.stage,
            planning_evidence=spec.planning_evidence,
            node_ids=resolution.node_ids,
            required_execution_mode=resolution.execution_mode,
            status=StageBindingStatus.NO_EXECUTABLE_SKILL,
            candidate_skill_ids=tuple(
                contract.skill_id for contract in contracts
            ),
            reasons=tuple(
                f"SKILL_NOT_EXECUTABLE:{contract.skill_id}:{contract.status}"
                for contract in contracts
            ),
        )

    capable = tuple(
        contract
        for contract in executable
        if not _unmet_capabilities(contract, facts)
    )
    if not capable:
        unmet = sorted(
            {
                capability
                for contract in executable
                for capability in _unmet_capabilities(contract, facts)
            }
        )
        return PlannerStageBinding(
            stage=spec.stage,
            planning_evidence=spec.planning_evidence,
            node_ids=resolution.node_ids,
            required_execution_mode=resolution.execution_mode,
            status=StageBindingStatus.CAPABILITY_UNMET,
            candidate_skill_ids=tuple(
                contract.skill_id for contract in executable
            ),
            reasons=tuple(
                f"CAPABILITY_UNMET:{capability}={facts.get(capability, 'UNKNOWN')}"
                for capability in unmet
            ),
        )

    return PlannerStageBinding(
        stage=spec.stage,
        planning_evidence=spec.planning_evidence,
        node_ids=resolution.node_ids,
        required_execution_mode=resolution.execution_mode,
        status=StageBindingStatus.MATCHED,
        candidate_skill_ids=tuple(
            contract.skill_id for contract in capable
        ),
    )


def _finalize_stage_binding(
    binding: PlannerStageBinding,
    graph: Optional[SkillGraph],
    registry: SkillRegistry,
) -> PlannerStageBinding:
    """Confirm the composed graph actually realizes the matched capability."""

    if binding.status != StageBindingStatus.MATCHED:
        return binding
    if graph is None:
        return replace(
            binding,
            status=StageBindingStatus.NOT_COMPOSED,
            reasons=("GRAPH_NOT_COMPOSED",),
        )
    node_ids = set(graph.node_ids)
    for node_id in binding.node_ids:
        if node_id not in node_ids:
            return replace(
                binding,
                status=StageBindingStatus.NOT_COMPOSED,
                reasons=(f"NODE_NOT_COMPOSED:{node_id}",),
            )
        node = graph.node(node_id)
        contract = registry.try_get(node.skill_id)
        if contract is None:
            return replace(
                binding,
                status=StageBindingStatus.NOT_COMPOSED,
                reasons=(f"NODE_SKILL_NOT_REGISTERED:{node_id}:{node.skill_id}",),
            )
        if (
            binding.candidate_skill_ids
            and node.skill_id not in binding.candidate_skill_ids
        ):
            return replace(
                binding,
                status=StageBindingStatus.NOT_COMPOSED,
                reasons=(
                    f"NODE_SKILL_NOT_MATCHED:{node_id}:{node.skill_id}",
                ),
            )
        if contract.status not in SkillStatus.EXECUTABLE:
            return replace(
                binding,
                status=StageBindingStatus.NOT_COMPOSED,
                reasons=(
                    f"NODE_SKILL_NOT_EXECUTABLE:{node_id}:{contract.status}",
                ),
            )

    primary_node = graph.node(binding.node_ids[0])
    primary_contract = registry.get(primary_node.skill_id)
    return replace(
        binding,
        selected_skill_id=primary_node.skill_id,
        selected_skill_version=primary_contract.version,
        execution_mode=primary_contract.execution_mode,
        kernel_capability=primary_contract.kernel_capability,
        requires_kernel_authorization=(
            primary_contract.execution_mode == SkillMode.MOTION
        ),
    )


# --------------------------------------------------------------------------- #
# Planner result -> composer inputs
# --------------------------------------------------------------------------- #


def derive_joint_execution_plan(
    adapter_result: PlannerAdapterResult,
) -> JointConnectorExecutionPlan:
    """Convert the selected joint candidate into its execution plan.

    This is the hand-off the graph runtime executes: the same evaluated
    connector trajectory, staging pose, start pose and terminal kind that the
    joint planner audited. It is never re-planned and never replaced by a
    freshly ranked endpoint. An unusable candidate raises instead of being
    normalised into a different plan.
    """

    plan = adapter_result.plan
    if not isinstance(plan, JointParkingPlan) or plan.selected is None:
        raise ValueError("the planner result carries no selected joint candidate")
    return joint_connector_plan_from_candidate(plan.selected)


def derive_planning_evidence(
    adapter_result: PlannerAdapterResult,
) -> PlanningEvidence:
    """Convert the real joint plan into composer/validator evidence.

    Only values recorded by the joint planner are used; nothing is normalised
    into a better state than the planner reported.
    """

    plan = adapter_result.plan
    if plan is None or plan.selected is None:
        return PlanningEvidence()
    selected = plan.selected
    feasible = tuple(
        candidate for candidate in plan.candidates if candidate.feasible
    )
    joint = JointCandidateEvidence(
        candidate_id=selected.candidate_id,
        feasible=bool(selected.feasible),
        start_pose=dict(selected.start_pose),
        connector=dict(selected.connector),
        staging_pose=dict(selected.staging_pose),
        approach=dict(selected.approach),
        alignment=dict(selected.alignment),
        entry=dict(selected.entry),
        rejection_reasons=tuple(selected.rejection_reasons),
        soft_costs=dict(selected.soft_costs),
        connector_planner=selected.connector_planner,
        source="vln.carla.joint_parking:plan_joint_parking",
    )
    verdict = PlanVerdict(
        planner=selected.connector_planner,
        status="FEASIBLE",
        candidate_count=len(plan.candidates),
        feasible_count=len(feasible),
        feasible_ids=tuple(
            candidate.candidate_id for candidate in feasible
        )[:12],
        selected_id=selected.candidate_id,
        blocking_reasons=(),
        joint_entry_ok=bool(selected.feasible),
        metrics={
            "connector": {
                key: selected.connector.get(key)
                for key in (
                    "family_id",
                    "path_length_m",
                    "min_obstacle_clearance_m",
                    "min_boundary_clearance_m",
                    "unknown_pose_count",
                    "outside_coverage_pose_count",
                )
            },
            "staging_pose": dict(selected.staging_pose),
            "alignment": dict(selected.alignment),
            "entry": dict(selected.entry),
        },
        source="vln.carla.joint_parking:plan_joint_parking",
    )
    return PlanningEvidence(
        connectors={selected.connector_planner: verdict},
        joint=joint,
    )


def derive_geometry_evidence(
    adapter_result: PlannerAdapterResult,
) -> GeometryEvidence:
    """Read the measured-target provenance that the planner actually used.

    ``geometry_status`` is a real production flag on ``AlignmentTarget``; a
    missing value is not a default. Identity must match the grounded bay/slot,
    and the source must be identifiable as scene geometry. Anything else fails
    closed (``production_valid=False``) and is never promoted to a measured
    fact.
    """

    planner_input = dict(adapter_result.planner_input or {})
    target_meta = planner_input.get("target")
    if not isinstance(target_meta, Mapping) or not target_meta:
        return GeometryEvidence(
            geometry_status=None,
            source=None,
            source_label=EvidenceSource.UNKNOWN_SOURCE,
            bay_id=None,
            slot_node_id=None,
            target_id=None,
            identity_match=False,
            polygon_present=False,
            production_valid=False,
            reasons=("TARGET_GEOMETRY_METADATA_MISSING",),
        )

    status = target_meta.get("geometry_status")
    source = target_meta.get("source")
    source_label = classify_evidence_source(source)
    bay_id = target_meta.get("bay_id")
    slot_node_id = target_meta.get("slot_node_id")
    target_id = target_meta.get("target_id")
    polygon_present = bool(target_meta.get("bay_polygon"))
    identity_match = bool(
        bay_id == adapter_result.bay_id
        and slot_node_id == adapter_result.slot_node_id
        and (target_id is None or target_id == adapter_result.bay_id)
    )

    reasons: list[str] = []
    if not isinstance(status, str) or not status.strip():
        reasons.append("GEOMETRY_STATUS_MISSING")
    elif status != "valid":
        reasons.append(f"GEOMETRY_STATUS_NOT_VALID:{status}")
    if not identity_match:
        reasons.append("TARGET_GEOMETRY_IDENTITY_MISMATCH")
    if not polygon_present:
        reasons.append("TARGET_GEOMETRY_POLYGON_MISSING")
    if source_label != EvidenceSource.SCENE_GEOMETRY:
        reasons.append(f"TARGET_GEOMETRY_SOURCE_NOT_MEASURED:{source_label}")

    production_valid = not reasons
    return GeometryEvidence(
        geometry_status=status if isinstance(status, str) else None,
        source=source if isinstance(source, str) else None,
        source_label=source_label,
        bay_id=bay_id if isinstance(bay_id, str) else None,
        slot_node_id=slot_node_id if isinstance(slot_node_id, str) else None,
        target_id=target_id if isinstance(target_id, str) else None,
        identity_match=identity_match,
        polygon_present=polygon_present,
        production_valid=production_valid,
        reasons=tuple(reasons),
    )


def derive_scene_facts(
    adapter_result: PlannerAdapterResult,
    *,
    geometry: Optional[GeometryEvidence] = None,
    production: bool = False,
    extra_facts: Optional[Mapping[str, str]] = None,
) -> SceneFacts:
    """Derive composer facts from the gate checks and the joint plan.

    Offline profile: the graph binds the target identity, consumes an occupancy
    grid and a derived bay geometry, so those facts come from the planner
    inputs.

    Production profile: the live graph acquires identity/occupancy at runtime.
    The target geometry fact still requires the measured-target provenance to
    be production-valid; an unverified or synthetic geometry can never reach
    the composer.
    """

    checks = dict(adapter_result.gate.checks or {})
    planner_input = dict(adapter_result.planner_input or {})
    plan = adapter_result.plan
    selected = None if plan is None else plan.selected
    connector = {} if selected is None else dict(selected.connector or {})
    geometry = derive_geometry_evidence(adapter_result) if geometry is None else geometry
    geometry_usable = geometry.production_valid

    caller_facts = dict(extra_facts or {})
    if production:
        base_facts = {
            "no_collision": "UNKNOWN",
            "carla_session": "SATISFIED",
            "connector_scene_available": "UNSATISFIED",
            "planner_target_geometry_verified": (
                "SATISFIED" if geometry_usable else "UNSATISFIED"
            ),
        }
        base_facts.update(caller_facts)
        # The live graph performs binding/verification/occupancy itself; these
        # facts describe the plan inputs only, not the in-session state.
        return SceneFacts(
            scene_id=adapter_result.scene_id,
            target_identity_verified=False,
            occupancy_grid_available=False,
            alignment_target_available=geometry_usable,
            measured_bay_geometry_available=False,
            geometry_complete=geometry_usable,
            geometry_production_ready=geometry_usable,
            boundary_unverified=False,
            entry_direction_ambiguous=not geometry_usable,
            direct_entry_approach=True,
            requires_connector=False,
            obstacle_count=0,
            unknown_cell_count=0,
            facts=base_facts,
        )

    cells_present = bool(planner_input.get("cells"))
    occupancy_grid_available = bool(
        cells_present and checks.get("cells_match_runtime", True)
    )
    # The joint plan contains a connector, so a connector stage is required.
    requires_connector = bool(connector)
    # The connector record counts *evaluated poses*, not grid cells; the fact is
    # only used to keep the obstacle-aware connector preference fail-closed.
    unknown_pose_count = int(connector.get("unknown_pose_count") or 0)
    obstacle_count = int(planner_input.get("known_obstacle_count") or 0)

    facts = {
        # The planner adapter has no collision record; leaving this UNKNOWN
        # keeps collision-gated capabilities fail-closed.
        "no_collision": "UNKNOWN",
        "carla_session": "UNKNOWN",
        "planner_target_geometry_verified": (
            "SATISFIED" if geometry_usable else "UNSATISFIED"
        ),
    }
    facts.update(caller_facts)

    return SceneFacts(
        scene_id=adapter_result.scene_id,
        target_identity_verified=bool(checks.get("identity_confirmed") is True),
        occupancy_grid_available=occupancy_grid_available,
        alignment_target_available=geometry_usable,
        measured_bay_geometry_available=geometry_usable,
        geometry_complete=geometry_usable,
        geometry_production_ready=geometry_usable,
        boundary_unverified=not geometry_usable,
        entry_direction_ambiguous=not geometry_usable,
        direct_entry_approach=not requires_connector,
        requires_connector=requires_connector,
        obstacle_count=max(0, obstacle_count),
        unknown_cell_count=max(0, unknown_pose_count),
        facts=facts,
    )


# --------------------------------------------------------------------------- #
# Result
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class PlannerGraphResult:
    """One composition attempt from one real planner result.

    The five states below are independent and must not be conflated:

    * ``composition_succeeded`` -- the composer produced a READY graph;
    * ``graph_validated`` -- the validator accepted that graph;
    * ``execution_ready`` -- composition READY and every node READY;
    * ``kernel_authorization_granted`` -- always False here;
    * ``parking_completed`` -- always False here.
    """

    schema_version: str
    status: str
    task_id: str
    scene_id: str
    target_id: Optional[str]
    slot_node_id: Optional[str]
    planner_gate_status: str
    planner_status: Optional[str]
    planner_invoked: bool
    planner_call_count: int
    planner_blocking_reasons: tuple[str, ...]
    scene_facts: Optional[SceneFacts]
    planning_evidence: PlanningEvidence
    stage_bindings: tuple[PlannerStageBinding, ...]
    composition: Optional[CompositionResult]
    graph: Optional[SkillGraph]
    validation: Optional[ValidationResult]
    composition_succeeded: bool
    graph_validated: bool
    execution_ready: bool
    blocking_reasons: tuple[str, ...]
    planner_adapter_summary: Mapping[str, Any]
    provenance: Mapping[str, Any]
    created_at_utc: str
    geometry_evidence: Optional[GeometryEvidence] = None
    vehicle: Optional[VehicleSnapshot] = None
    vehicle_provenance: Mapping[str, Any] = field(default_factory=dict)
    evidence_sources: Mapping[str, str] = field(default_factory=dict)
    execution_profile: str = "offline"
    joint_candidate: Optional[Mapping[str, Any]] = None
    joint_execution_plan: Optional[Mapping[str, Any]] = None

    def __post_init__(self) -> None:
        if self.schema_version != PLANNER_GRAPH_SCHEMA_VERSION:
            raise ValueError("unexpected planner graph schema version")
        if self.status not in PlannerGraphStatus.ALL:
            raise ValueError(f"unknown planner graph status {self.status!r}")
        if self.execution_profile not in (
            "offline",
            "production",
            "simulation_development",
        ):
            raise ValueError(
                f"unknown execution profile {self.execution_profile!r}"
            )
        if self.execution_ready and not self.graph_validated:
            raise ValueError("execution readiness requires a validated graph")

    @property
    def kernel_authorization_granted(self) -> bool:
        return False

    @property
    def parking_completed(self) -> bool:
        return False

    @property
    def vehicle_executed(self) -> bool:
        return False

    def stage_binding(self, stage: str) -> PlannerStageBinding:
        for binding in self.stage_bindings:
            if binding.stage == stage:
                return binding
        raise KeyError(stage)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.planner_graph.v1",
            "schema_version": self.schema_version,
            "status": self.status,
            "task_id": self.task_id,
            "scene_id": self.scene_id,
            "target_id": self.target_id,
            "slot_node_id": self.slot_node_id,
            "planner_gate_status": self.planner_gate_status,
            "planner_status": self.planner_status,
            "planner_invoked": self.planner_invoked,
            "planner_call_count": self.planner_call_count,
            "planner_blocking_reasons": list(self.planner_blocking_reasons),
            "stage_bindings": [binding.to_dict() for binding in self.stage_bindings],
            "composition": (
                None if self.composition is None else self.composition.to_dict()
            ),
            "graph": None if self.graph is None else self.graph.to_dict(),
            "validation": (
                None if self.validation is None else self.validation.to_dict()
            ),
            "composition_succeeded": self.composition_succeeded,
            "graph_validated": self.graph_validated,
            "execution_ready": self.execution_ready,
            "runtime_accepted": False,
            "kernel_authorization_granted": self.kernel_authorization_granted,
            "parking_completed": self.parking_completed,
            "vehicle_executed": self.vehicle_executed,
            "blocking_reasons": list(self.blocking_reasons),
            "scene_facts": (
                None
                if self.scene_facts is None
                else {
                    "scene_id": self.scene_facts.scene_id,
                    "target_identity_verified": self.scene_facts.target_identity_verified,
                    "occupancy_grid_available": self.scene_facts.occupancy_grid_available,
                    "alignment_target_available": self.scene_facts.alignment_target_available,
                    "measured_bay_geometry_available": (
                        self.scene_facts.measured_bay_geometry_available
                    ),
                    "geometry_complete": self.scene_facts.geometry_complete,
                    "geometry_production_ready": (
                        self.scene_facts.geometry_production_ready
                    ),
                    "boundary_unverified": self.scene_facts.boundary_unverified,
                    "boundary_semantics": [
                        item.to_metadata() if hasattr(item, "to_metadata") else item
                        for item in self.scene_facts.boundary_semantics
                    ],
                    "entry_direction_ambiguous": (
                        self.scene_facts.entry_direction_ambiguous
                    ),
                    "direct_entry_approach": self.scene_facts.direct_entry_approach,
                    "connector_required": self.scene_facts.connector_required(),
                    "obstacle_count": self.scene_facts.obstacle_count,
                    "unknown_cell_count": self.scene_facts.unknown_cell_count,
                    "facts": dict(self.scene_facts.facts),
                }
            ),
            "planning_evidence": self.planning_evidence.to_dict(),
            "planner_adapter": dict(self.planner_adapter_summary),
            "execution_profile": self.execution_profile,
            "geometry_evidence": (
                None
                if self.geometry_evidence is None
                else self.geometry_evidence.to_dict()
            ),
            "vehicle": (
                None
                if self.vehicle is None
                else {
                    "stopped": self.vehicle.stopped,
                    "speed_mps": self.vehicle.speed_mps,
                    "collision_count": self.vehicle.collision_count,
                    "provenance": dict(self.vehicle_provenance),
                }
            ),
            "evidence_sources": dict(self.evidence_sources),
            "joint_candidate": (
                None if self.joint_candidate is None else dict(self.joint_candidate)
            ),
            "joint_execution_plan": (
                None
                if self.joint_execution_plan is None
                else dict(self.joint_execution_plan)
            ),
            "provenance": dict(self.provenance),
            "created_at_utc": self.created_at_utc,
            "semantic_note": (
                "graph composition and validation only; no runtime execution, "
                "no Agent-Kernel authorization and no parking completion"
            ),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination


@dataclass(frozen=True)
class RuntimeSubmission:
    """The explicit hand-off of a validated graph to the graph runtime."""

    graph_id: Optional[str]
    accepted: bool
    validation_ok: bool
    execution_ready: bool
    reasons: tuple[str, ...] = ()
    run_state: Optional[Any] = None
    kernel_authorization_granted: bool = False
    parking_completed: bool = False

    def to_dict(self) -> dict:
        return {
            "graph_id": self.graph_id,
            "accepted": self.accepted,
            "validation_ok": self.validation_ok,
            "execution_ready": self.execution_ready,
            "reasons": list(self.reasons),
            "run_state": (
                None
                if self.run_state is None
                else (
                    self.run_state.to_dict()
                    if hasattr(self.run_state, "to_dict")
                    else self.run_state
                )
            ),
            "kernel_authorization_granted": self.kernel_authorization_granted,
            "parking_completed": self.parking_completed,
        }


# --------------------------------------------------------------------------- #
# Composition
# --------------------------------------------------------------------------- #


def _adapter_summary(adapter_result: PlannerAdapterResult) -> dict:
    plan = adapter_result.plan
    selected = None if plan is None else plan.selected
    return {
        "gate": adapter_result.gate.to_metadata(),
        "status": adapter_result.status,
        "grounding_status": adapter_result.grounding_status,
        "grounding_planning_readiness": adapter_result.grounding_planning_readiness,
        "planner_status": adapter_result.planner_status,
        "planner_invoked": adapter_result.planner_invoked,
        "planner_call_count": adapter_result.planner_call_count,
        "selected_plan_candidate_id": adapter_result.selected_plan_candidate_id,
        "stage_results": dict(adapter_result.stage_results),
        "plan": (
            None
            if plan is None
            else {
                "status": plan.status,
                "scene_id": plan.scene_id,
                "target_id": plan.target_id,
                "start_pose": plan.start_pose.to_metadata(),
                "candidate_count": len(plan.candidates),
                "feasible_count": sum(
                    1 for candidate in plan.candidates if candidate.feasible
                ),
                "selected_candidate_id": (
                    None if selected is None else selected.candidate_id
                ),
                "reasons": list(plan.reasons),
            }
        ),
        "planner_input": {
            "scene_id": (adapter_result.planner_input or {}).get("scene_id"),
            "task_id": (adapter_result.planner_input or {}).get("task_id"),
            "source_constraint_candidate_key": (
                adapter_result.planner_input or {}
            ).get("source_constraint_candidate_key"),
            "known_obstacle_count": (
                adapter_result.planner_input or {}
            ).get("known_obstacle_count"),
            "unknown_obstacle_count": (
                adapter_result.planner_input or {}
            ).get("unknown_obstacle_count"),
            "cells": (adapter_result.planner_input or {}).get("cells"),
        },
    }


def _base_provenance(
    adapter_result: PlannerAdapterResult, registry: SkillRegistry
) -> dict:
    return {
        "adapter": "vln.skills.planner_graph_adapter.compose_planner_graph",
        "adapter_version": PLANNER_GRAPH_SCHEMA_VERSION,
        "source": "vln.carla.planner_adapter.PlannerAdapterResult",
        "composer": "vln.skills.composer.SkillComposer",
        "validator": "vln.skills.validator.SkillGraphValidator",
        "registry_size": len(registry),
        "planner_gate_digest": _digest(adapter_result.gate.to_metadata()),
        "identity_reconstructed": False,
        "occupancy_reassessed": False,
        "ego_fabricated": False,
        "kernel_session_created": False,
        "kernel_permit_registered": False,
    }


def _make_result(
    adapter_result: PlannerAdapterResult,
    *,
    status: str,
    scene_facts: Optional[SceneFacts],
    planning: PlanningEvidence,
    stage_bindings: tuple[PlannerStageBinding, ...] = (),
    composition: Optional[CompositionResult] = None,
    validation: Optional[ValidationResult] = None,
    blocking_reasons: tuple[str, ...] = (),
    provenance: Optional[Mapping[str, Any]] = None,
    geometry: Optional[GeometryEvidence] = None,
    vehicle: Optional[VehicleSnapshot] = None,
    vehicle_provenance: Optional[Mapping[str, Any]] = None,
    evidence_sources: Optional[Mapping[str, str]] = None,
    execution_profile: str = "offline",
    joint_candidate: Optional[Mapping[str, Any]] = None,
    joint_execution_plan: Optional[Mapping[str, Any]] = None,
) -> PlannerGraphResult:
    graph = None if composition is None else composition.graph
    # A PENDING_EVIDENCE graph is a *composed* graph whose evidence is acquired
    # in-session; the live graph runtime is the component that resolves it.
    composition_succeeded = bool(
        composition is not None
        and composition.status
        in (CompositionStatus.READY, CompositionStatus.PENDING_EVIDENCE)
        and composition.graph is not None
    )
    graph_validated = bool(
        composition_succeeded and validation is not None and validation.ok
    )
    execution_ready = bool(
        graph_validated and validation is not None and validation.execution_ready
    )
    return PlannerGraphResult(
        schema_version=PLANNER_GRAPH_SCHEMA_VERSION,
        status=status,
        task_id=adapter_result.task_id,
        scene_id=adapter_result.scene_id,
        target_id=adapter_result.bay_id,
        slot_node_id=adapter_result.slot_node_id,
        planner_gate_status=adapter_result.gate.status,
        planner_status=adapter_result.planner_status,
        planner_invoked=adapter_result.planner_invoked,
        planner_call_count=adapter_result.planner_call_count,
        planner_blocking_reasons=tuple(adapter_result.blocking_reasons),
        scene_facts=scene_facts,
        planning_evidence=planning,
        stage_bindings=stage_bindings,
        composition=composition,
        graph=graph,
        validation=validation,
        composition_succeeded=composition_succeeded,
        graph_validated=graph_validated,
        execution_ready=execution_ready,
        blocking_reasons=blocking_reasons,
        planner_adapter_summary=_adapter_summary(adapter_result),
        provenance=dict(provenance or {}),
        created_at_utc=_utc_now(),
        geometry_evidence=geometry,
        vehicle=vehicle,
        vehicle_provenance=dict(vehicle_provenance or {}),
        evidence_sources=dict(evidence_sources or {}),
        execution_profile=execution_profile,
        joint_candidate=joint_candidate,
        joint_execution_plan=joint_execution_plan,
    )


_REPLAY_REQUIRED_CHECKS = tuple(REPLAY_GATE_CHECKS)
_REPLAY_CONSISTENCY_FIELDS = (
    "current_ego_pose",
    "archived_start_pose",
    "target_identity",
    "map_name",
    "checked_at_utc",
)


def _is_replay(adapter_result: PlannerAdapterResult) -> bool:
    """Whether this adapter result is a replay of an archived joint plan."""

    return bool((adapter_result.provenance or {}).get("replay_handoff"))


def _replay_consistency_reasons(value: Any) -> tuple[str, ...]:
    """Reasons the archived plan is not consistent with the live session.

    A replay may never execute without an explicit, complete live-state
    record: the current ego pose, the archived start pose, the bound target
    identity, the map name and the check timestamp must all be present, and
    the caller must report ``consistent=True`` with no reasons.
    """

    if not isinstance(value, Mapping):
        return ("REPLAY_STATE_CONSISTENCY_MISSING",)
    reasons: list[str] = []
    if value.get("consistent") is not True:
        reasons.append("REPLAY_STATE_NOT_CONSISTENT")
    reasons.extend(str(item) for item in value.get("reasons") or ())
    for key in _REPLAY_CONSISTENCY_FIELDS:
        if key not in value:
            reasons.append(f"REPLAY_CONSISTENCY_FIELD_MISSING:{key}")
    return tuple(dict.fromkeys(reasons))


def _evidence_gaps(adapter_result: PlannerAdapterResult) -> tuple[str, ...]:
    """Gate checks that must hold before a graph may be composed at all.

    A replay handoff only asserts the facts the archived joint planner
    recorded; the live identity/occupancy/runtime checks are replaced by the
    mandatory ``replay_consistency`` record (see
    :func:`_replay_consistency_reasons`).
    """

    checks = dict(adapter_result.gate.checks or {})
    if _is_replay(adapter_result):
        required = _REPLAY_REQUIRED_CHECKS
    else:
        required = (
            "task_link",
            "scene_link",
            "planner_target_present",
            "identity_confirmed",
            "identity_registered",
            "slot_node_match",
            "identity_evidence",
            "planner_target_matches_selection",
            "occupancy_vacant",
            "visual_vacancy_sufficient",
            "runtime_occupancy_not_conflicting",
            "runtime_state_valid",
            "runtime_id_match",
            "ego_available",
            "ego_start_matches_runtime",
            "ego_start_valid",
            "cells_match_runtime",
            "candidate_link",
            "geometry_link",
            "geometry_identity",
            "obstacles_valid",
            "unique_qualified_target",
            "grounding_ready_flag",
        )
    return tuple(
        f"GATE_CHECK_NOT_CONFIRMED:{key}"
        for key in required
        if checks.get(key) is not True
    )


def _registry_is_live(registry: SkillRegistry) -> bool:
    """Whether the registry carries the live-session contracts."""

    contract = registry.try_get("vln.motion.alignment")
    return contract is not None and "carla_session" in contract.required_capabilities


def _synthetic_inputs(
    adapter_result: PlannerAdapterResult, plan: Optional[JointParkingPlan]
) -> bool:
    """Whether the planner result declares itself a synthetic fixture."""

    provenance = adapter_result.provenance or {}
    if any("SYNTHETIC" in str(key).upper() for key in provenance):
        return True
    if plan is not None and "SYNTHETIC" in plan.start_pose.source.upper():
        return True
    text = f"{adapter_result.scene_id} {adapter_result.task_id}".upper()
    return "SYNTHETIC" in text


def _vehicle_snapshot(
    plan: JointParkingPlan,
    vehicle: Optional[VehicleSnapshot],
    *,
    production: bool,
) -> tuple[Optional[VehicleSnapshot], dict]:
    """Resolve the vehicle state; production never falls back to a default.

    A caller-supplied snapshot is the current session Ego state. Offline the
    recorded planner start pose is the only honest measurement available and is
    used as-is (its speed decides ``stopped``); nothing is defaulted.
    """

    if vehicle is not None:
        if not isinstance(vehicle, VehicleSnapshot):
            raise TypeError("vehicle must be a VehicleSnapshot or None")
        return vehicle, {
            "source": "CALLER_SESSION_EGO_SNAPSHOT",
            "stopped": vehicle.stopped,
            "speed_mps": vehicle.speed_mps,
            "collision_count": vehicle.collision_count,
        }
    if production:
        # The live graph must be given the current Ego state; substituting the
        # planning-time start pose would make motion capabilities look
        # executable from stale evidence.
        return None, {"source": "MISSING"}
    start = plan.start_pose
    return (
        VehicleSnapshot(
            stopped=bool(start.stopped),
            speed_mps=float(start.speed_mps),
            collision_count=0,
        ),
        {
            "source": "PLANNER_EGO_START_POSE",
            "stopped": bool(start.stopped),
            "speed_mps": float(start.speed_mps),
            "captured_at_utc": start.captured_at_utc,
            "frame": start.frame,
            "pose_source": start.source,
        },
    )


def compose_planner_graph(
    adapter_result: PlannerAdapterResult,
    registry: Optional[SkillRegistry] = None,
    *,
    task: Optional[ParkingTaskSpec] = None,
    constraints: Optional[TaskConstraints] = None,
    vehicle: Optional[VehicleSnapshot] = None,
    advisor: Optional[PlannerAdvisor] = None,
    validation_registry: Optional[SkillRegistry] = None,
    execution_profile: str = "auto",
    session_available: bool = False,
    extra_facts: Optional[Mapping[str, str]] = None,
    replay_consistency: Optional[Mapping[str, Any]] = None,
) -> PlannerGraphResult:
    """Compose, validate and report one planner-driven skill graph.

    ``execution_profile`` is ``auto`` (live contracts -> production, offline
    contracts -> offline), ``offline`` or ``production``. The production profile
    composes the live staged chain (task understanding -> binding -> approach ->
    verification -> Alignment -> Entry -> refinement -> final gate) and requires
    an attached live registry, a real session and a real VehicleSnapshot; it
    never defaults any of them.

    The graph is never executed here. Use :func:`submit_to_runtime` to hand a
    validated graph to the existing graph runtime explicitly.

    A replay handoff (``adapter_result.provenance['replay_handoff']``) must
    carry ``replay_consistency``: the live ego pose, archived start pose,
    bound target identity, map name and check timestamp. Absent or
    inconsistent state refuses composition; an archived plan never executes
    against a scene it was not produced from.
    """

    if not isinstance(adapter_result, PlannerAdapterResult):
        raise TypeError("adapter_result must be a PlannerAdapterResult")
    registry = build_default_registry() if registry is None else registry
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    if validation_registry is not None and not isinstance(
        validation_registry, SkillRegistry
    ):
        raise TypeError("validation_registry must be a SkillRegistry or None")
    validation_registry = validation_registry or registry
    if execution_profile not in (
        "auto",
        "offline",
        "production",
        "simulation_development",
    ):
        raise ValueError(
            "execution_profile must be 'auto', 'offline', 'production' or "
            "'simulation_development'"
        )
    profile = (
        ("production" if _registry_is_live(registry) else "offline")
        if execution_profile == "auto"
        else execution_profile
    )
    production = profile in ("production", "simulation_development")
    simulation_development = profile == "simulation_development"
    replay = _is_replay(adapter_result)
    provenance = _base_provenance(adapter_result, registry)
    provenance["execution_profile"] = profile
    if simulation_development:
        provenance["runtime_mode"] = "simulation_development"
        provenance["simulation_development"] = True
        provenance["simulation_motion"] = True
        provenance["production_evidence_allowed"] = False
    provenance["planner_source"] = "REPLAY" if replay else "PLANNER_RESULT"
    if replay:
        provenance["replay_source_path"] = (
            (adapter_result.provenance or {}).get("source_path")
        )
    evidence_sources: dict[str, str] = {
        "planner_result": EvidenceSource.PLANNER_DERIVED,
        "grounding_gate": EvidenceSource.RUNTIME_QUERY,
        "joint_plan": EvidenceSource.PLANNER_DERIVED,
        "target_geometry": EvidenceSource.UNKNOWN_SOURCE,
        "target_identity": EvidenceSource.UNKNOWN_SOURCE,
        "occupancy": EvidenceSource.UNKNOWN_SOURCE,
        "vehicle": EvidenceSource.UNKNOWN_SOURCE,
        "session": EvidenceSource.UNKNOWN_SOURCE,
    }
    geometry: Optional[GeometryEvidence] = None
    vehicle_snapshot: Optional[VehicleSnapshot] = None
    vehicle_provenance: dict = {"source": "MISSING"}
    joint_candidate_metadata: Optional[Mapping[str, Any]] = None
    joint_execution_metadata: Optional[Mapping[str, Any]] = None

    def make(**kwargs: Any) -> PlannerGraphResult:
        kwargs.setdefault("provenance", provenance)
        kwargs.setdefault("geometry", geometry)
        kwargs.setdefault("vehicle", vehicle_snapshot)
        kwargs.setdefault("vehicle_provenance", vehicle_provenance)
        kwargs.setdefault("evidence_sources", evidence_sources)
        kwargs.setdefault("execution_profile", profile)
        kwargs.setdefault("joint_candidate", joint_candidate_metadata)
        kwargs.setdefault("joint_execution_plan", joint_execution_metadata)
        return _make_result(adapter_result, **kwargs)

    if production and not session_available:
        return make(
            status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=("SESSION_NOT_AVAILABLE_FOR_PRODUCTION_GRAPH",),
        )

    # -- 1. the planner gate must be ready ------------------------------
    if not adapter_result.gate.ready:
        return make(
            status=PlannerGraphStatus.PLANNER_NOT_READY,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=tuple(adapter_result.blocking_reasons)
            or tuple(adapter_result.gate.reasons),
        )

    # -- 2. the planner must have produced a feasible plan --------------
    if adapter_result.status != STATUS_PLANNED:
        return make(
            status=PlannerGraphStatus.PLANNER_NOT_PLANNED,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=(
                tuple(adapter_result.blocking_reasons)
                or (f"PLANNER_STATUS:{adapter_result.status}",)
            ),
        )

    plan = adapter_result.plan
    selected = None if plan is None else plan.selected
    if not isinstance(plan, JointParkingPlan) or selected is None:
        return make(
            status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=("SELECTED_PLAN_CANDIDATE_MISSING",),
        )
    if not selected.feasible:
        return make(
            status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=("SELECTED_CANDIDATE_NOT_FEASIBLE",),
        )

    if replay:
        # A replay is only a handoff: the archived plan must be consistent with
        # the live session that will execute it. Without a complete record the
        # graph is refused before any node can be composed.
        replay_reasons = _replay_consistency_reasons(replay_consistency)
        if replay_reasons:
            return make(
                status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
                scene_facts=None,
                planning=PlanningEvidence(),
                blocking_reasons=tuple(
                    f"REPLAY_STATE_INCONSISTENT:{reason}"
                    for reason in replay_reasons
                ),
            )
        provenance["replay_consistency"] = dict(replay_consistency)

    # -- 2b. the selected candidate must be executable and belong to the
    #        exact target the graph will drive to. A planner result that only
    #        supports composition (no evaluated trajectory/terminal) or that
    #        was produced for another bay is refused here, before any graph.
    plan_target = str(plan.target_id or "")
    adapter_target = str(adapter_result.bay_id or "")
    if plan_target and adapter_target and plan_target != adapter_target:
        return make(
            status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=(
                "JOINT_PLAN_TARGET_MISMATCH:"
                f"{plan_target}!={adapter_target}",
            ),
        )
    try:
        joint_execution = derive_joint_execution_plan(adapter_result)
    except (TypeError, ValueError) as error:
        return make(
            status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=(
                "JOINT_EXECUTION_PLAN_UNUSABLE:"
                f"{type(error).__name__}:{error}",
            ),
        )
    joint_candidate_metadata = selected.to_metadata()
    joint_execution_metadata = joint_execution.to_metadata()

    gaps = _evidence_gaps(adapter_result)
    if gaps:
        return make(
            status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=gaps,
        )

    # -- 3. derive real facts, geometry and vehicle provenance ----------
    synthetic = _synthetic_inputs(adapter_result, plan)
    if synthetic:
        evidence_sources["planner_result"] = (
            EvidenceSource.SYNTHETIC_TEST_FIXTURE
        )
        evidence_sources["joint_plan"] = EvidenceSource.SYNTHETIC_TEST_FIXTURE
    geometry = derive_geometry_evidence(adapter_result)
    evidence_sources["target_geometry"] = geometry.source_label
    if not geometry.production_valid:
        return make(
            status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=tuple(
                f"GEOMETRY_NOT_PRODUCTION_VALID:{reason}"
                for reason in geometry.reasons
            )
            or ("MEASURED_TARGET_GEOMETRY_MISSING_OR_INVALID",),
        )

    vehicle_snapshot, vehicle_provenance = _vehicle_snapshot(
        plan, vehicle, production=production
    )
    if vehicle_snapshot is None:
        return make(
            status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
            scene_facts=None,
            planning=PlanningEvidence(),
            blocking_reasons=("VEHICLE_SNAPSHOT_MISSING",),
        )
    vehicle_source = str(vehicle_provenance.get("source") or "UNKNOWN_SOURCE")
    if synthetic or "SYNTHETIC" in vehicle_source.upper():
        evidence_sources["vehicle"] = EvidenceSource.SYNTHETIC_TEST_FIXTURE
    else:
        evidence_sources["vehicle"] = (
            EvidenceSource.RUNTIME_QUERY
            if vehicle_source == "CALLER_SESSION_EGO_SNAPSHOT"
            else EvidenceSource.PLANNER_DERIVED
        )
    if production:
        evidence_sources["session"] = EvidenceSource.RUNTIME_QUERY

    planning = derive_planning_evidence(adapter_result)
    scene_facts = derive_scene_facts(
        adapter_result,
        geometry=geometry,
        production=production,
        extra_facts=extra_facts,
    )
    if not scene_facts.alignment_target_available:
        return make(
            status=PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE,
            scene_facts=scene_facts,
            planning=planning,
            blocking_reasons=(
                "MEASURED_TARGET_GEOMETRY_MISSING_OR_INVALID",
            ),
        )

    # -- 4. map the real planning stages onto registered capabilities ---
    facts = scene_facts_facts(scene_facts, vehicle_snapshot)
    bindings = tuple(
        _resolve_stage_binding(
            spec, registry, facts, selected, production=production
        )
        for spec in _STAGE_SPECS
        if spec.present(selected)
    )
    unmatched = tuple(
        binding for binding in bindings if binding.status != StageBindingStatus.MATCHED
    )
    if unmatched:
        return make(
            status=PlannerGraphStatus.PLANNING_STAGE_UNSUPPORTED,
            scene_facts=scene_facts,
            planning=planning,
            stage_bindings=bindings,
            blocking_reasons=tuple(
                f"{binding.stage}:{binding.status}:" + ",".join(binding.reasons)
                for binding in unmatched
            ),
        )

    # -- 5. compose with the existing composer --------------------------
    if task is None:
        task = ParkingTaskSpec(
            task_id=adapter_result.task_id,
            target_id=str(adapter_result.bay_id),
            slot_node_id=str(adapter_result.slot_node_id),
        )
    composition = SkillComposer().compose(
        CompositionRequest(
            task=task,
            scene=scene_facts,
            vehicle=vehicle_snapshot,
            constraints=constraints or TaskConstraints(),
            planning=planning,
        ),
        registry,
        advisor=advisor,
    )

    if composition.graph is None:
        status = (
            PlannerGraphStatus.COMPOSITION_INFEASIBLE
            if composition.status == CompositionStatus.INFEASIBLE
            else PlannerGraphStatus.COMPOSITION_FAILED
        )
        return make(
            status=status,
            scene_facts=scene_facts,
            planning=planning,
            stage_bindings=bindings,
            composition=composition,
            blocking_reasons=(
                tuple(composition.unresolved_constraints)
                or tuple(composition.rationale)
                or (f"COMPOSITION_STATUS:{composition.status}",)
            ),
        )

    finalized = tuple(
        _finalize_stage_binding(binding, composition.graph, registry)
        for binding in bindings
    )
    missing_nodes = tuple(
        binding for binding in finalized if binding.status != StageBindingStatus.MATCHED
    )
    if missing_nodes:
        return make(
            status=PlannerGraphStatus.PLANNING_STAGE_UNSUPPORTED,
            scene_facts=scene_facts,
            planning=planning,
            stage_bindings=finalized,
            composition=composition,
            blocking_reasons=tuple(
                f"{binding.stage}:{binding.status}:" + ",".join(binding.reasons)
                for binding in missing_nodes
            ),
        )

    if production:
        # The live approach planner must consume the selected candidate rather
        # than rank a fresh endpoint. Refuse a graph that silently drops it.
        approach_node = next(
            (
                node
                for node in composition.graph.nodes
                if node.node_id == "plan_approach"
            ),
            None,
        )
        approach_binding = (
            None
            if approach_node is None
            else approach_node.binding("joint_candidate")
        )
        if (
            approach_binding is None
            or approach_binding.kind != BindingKind.CONTEXT
            or approach_binding.ref != JOINT_CANDIDATE_CONTEXT_PATH
        ):
            return make(
                status=PlannerGraphStatus.COMPOSITION_FAILED,
                scene_facts=scene_facts,
                planning=planning,
                stage_bindings=finalized,
                composition=composition,
                blocking_reasons=(
                    "JOINT_CANDIDATE_NOT_CONSUMED_BY_GRAPH:plan_approach",
                ),
            )

    if composition.status != CompositionStatus.READY and not (
        production and composition.status == CompositionStatus.PENDING_EVIDENCE
    ):
        status = (
            PlannerGraphStatus.COMPOSITION_INFEASIBLE
            if composition.status == CompositionStatus.INFEASIBLE
            else PlannerGraphStatus.COMPOSITION_NOT_READY
        )
        return make(
            status=status,
            scene_facts=scene_facts,
            planning=planning,
            stage_bindings=finalized,
            composition=composition,
            blocking_reasons=(
                tuple(composition.unresolved_constraints)
                + tuple(composition.unmet_preconditions)
                + tuple(composition.evidence_gaps)
                or (f"COMPOSITION_STATUS:{composition.status}",)
            ),
        )

    # -- 6. validate with the existing validator ------------------------
    validation = SkillGraphValidator(
        validation_registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning,
    ).validate(composition.graph)
    if not validation.ok:
        return make(
            status=PlannerGraphStatus.GRAPH_INVALID,
            scene_facts=scene_facts,
            planning=planning,
            stage_bindings=finalized,
            composition=composition,
            validation=validation,
            blocking_reasons=validation.error_codes(),
        )

    return make(
        status=PlannerGraphStatus.GRAPH_VALIDATED,
        scene_facts=scene_facts,
        planning=planning,
        stage_bindings=finalized,
        composition=composition,
        validation=validation,
        blocking_reasons=(),
    )


def scene_facts_facts(
    scene: SceneFacts,
    vehicle: Optional[VehicleSnapshot] = None,
) -> Mapping[str, str]:
    """The capability facts the composer will evaluate, for stage matching.

    The composer's own private fact derivation is not duplicated: the stage
    matcher only needs the scene-exposed capabilities, and the composer remains
    the authority for the final capability decision. ``vehicle`` must be the
    same snapshot handed to the composer; a missing snapshot makes motion
    capabilities fail closed instead of defaulting to ``stopped=True``.
    """

    if vehicle is None:
        vehicle = VehicleSnapshot(stopped=False, speed_mps=0.0, collision_count=0)
    request = CompositionRequest(
        task=ParkingTaskSpec(
            task_id="stage-capability-check",
            target_id="stage-capability-check",
            slot_node_id="stage-capability-check",
        ),
        scene=scene,
        vehicle=vehicle,
    )
    return capability_facts(request)


# --------------------------------------------------------------------------- #
# Runtime hand-off
# --------------------------------------------------------------------------- #


def hand_graph_to_runtime(
    graph: Optional[SkillGraph],
    validation: Optional[ValidationResult],
    runtime: Any,
    context: Optional[Mapping[str, Any]] = None,
    *,
    prior_state: Optional[Any] = None,
) -> RuntimeSubmission:
    """Hand a validated graph to the existing CAP-13 graph runtime.

    The runtime is duck-typed on ``run(graph, validation, context, *,
    prior_state=None)`` which is the interface of
    :class:`vln.skills.session_runtime.GraphSessionRunner`. A failed validation
    never reaches it.
    """

    if not callable(getattr(runtime, "run", None)):
        raise TypeError(
            "runtime must expose run(graph, validation, context, *, prior_state=None)"
        )
    if graph is None:
        return RuntimeSubmission(
            graph_id=None,
            accepted=False,
            validation_ok=False,
            execution_ready=False,
            reasons=("NO_GRAPH",),
        )
    if validation is None:
        return RuntimeSubmission(
            graph_id=graph.graph_id,
            accepted=False,
            validation_ok=False,
            execution_ready=False,
            reasons=("NO_VALIDATION_RESULT",),
        )
    if not validation.ok:
        return RuntimeSubmission(
            graph_id=graph.graph_id,
            accepted=False,
            validation_ok=False,
            execution_ready=False,
            reasons=tuple(
                f"GRAPH_VALIDATION_FAILED:{code}"
                for code in validation.error_codes()
            ),
        )
    if not validation.execution_ready:
        return RuntimeSubmission(
            graph_id=graph.graph_id,
            accepted=False,
            validation_ok=True,
            execution_ready=False,
            reasons=("GRAPH_NOT_EXECUTION_READY",),
        )
    run_state = runtime.run(
        graph,
        validation,
        dict(context or {}),
        prior_state=prior_state,
    )
    return RuntimeSubmission(
        graph_id=graph.graph_id,
        accepted=True,
        validation_ok=True,
        execution_ready=True,
        run_state=run_state,
        # The runtime owns motion dispatch; this hand-off grants nothing.
        kernel_authorization_granted=False,
        parking_completed=bool(getattr(run_state, "parking_completed", False)),
    )


def submit_to_runtime(
    result: PlannerGraphResult,
    runtime: Any,
    context: Optional[Mapping[str, Any]] = None,
    *,
    context_binding: Optional[ProductionGraphContext] = None,
    prior_state: Optional[Any] = None,
) -> RuntimeSubmission:
    """Explicitly hand a composed result's graph to the runtime.

    A production graph requires an explicit, ready
    :class:`ProductionGraphContext`; a raw ``context`` mapping, an empty
    mapping or an implicit default never satisfies that requirement. Offline
    results keep the previous optional-binding behaviour. When a binding is
    supplied it must be ready and belong to this exact graph content; its
    context is what the runtime reads.
    """

    if not isinstance(result, PlannerGraphResult):
        raise TypeError("result must be a PlannerGraphResult")
    if context_binding is not None and not isinstance(
        context_binding, ProductionGraphContext
    ):
        raise TypeError(
            "context_binding must be a ProductionGraphContext or None"
        )
    if result.execution_profile == "production" and context_binding is None:
        # Fail before any runtime/validation side effect. The positional
        # ``context`` argument is intentionally ignored for production: only a
        # context that was assembled and audited against this graph counts.
        return RuntimeSubmission(
            graph_id=None if result.graph is None else result.graph.graph_id,
            accepted=False,
            validation_ok=bool(
                result.validation is not None and result.validation.ok
            ),
            execution_ready=result.execution_ready,
            reasons=("CONTEXT_BINDING_REQUIRED",),
        )
    if context_binding is not None:
        if result.graph is None or (
            context_binding.graph_fingerprint != result.graph.fingerprint()
        ):
            return RuntimeSubmission(
                graph_id=None if result.graph is None else result.graph.graph_id,
                accepted=False,
                validation_ok=bool(
                    result.validation is not None and result.validation.ok
                ),
                execution_ready=result.execution_ready,
                reasons=("CONTEXT_BINDING_GRAPH_MISMATCH",),
            )
        if not context_binding.ready:
            return RuntimeSubmission(
                graph_id=result.graph.graph_id,
                accepted=False,
                validation_ok=bool(
                    result.validation is not None and result.validation.ok
                ),
                execution_ready=result.execution_ready,
                reasons=("CONTEXT_BINDING_NOT_READY",)
                + tuple(context_binding.missing)
                + tuple(context_binding.invalid),
            )
        context = context_binding.context
    return hand_graph_to_runtime(
        result.graph,
        result.validation,
        runtime,
        context,
        prior_state=prior_state,
    )