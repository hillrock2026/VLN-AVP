"""Deterministic, capability-driven skill graph composer.

The composer owns no fixed parking recipe and no scene/bay identity rule. It is
given a scene assessment, a task and a skill registry, and it:

1. walks a generic capability pipeline (task understanding → observation →
   binding → geometry → approach → connector → verification → motion →
   verification → completion gate);
2. discovers, for every pipeline step, which registered skills can produce the
   step's output type and which of them is *capable* under the scene facts;
3. binds each node's inputs from the contract's own declared
   ``context_bindings`` metadata (or from upstream node outputs);
4. wires dependencies, conditional failure branches and bounded retries;
5. reports unmet preconditions, unresolved constraints, evidence gaps and
   rejected planner advice.

A planner (Taichu or any other advisor) may *suggest* a preference among the
eligible variants and bounded numeric parameters. Advice is parsed as data,
every skill id is resolved against the registry, every parameter is range
checked, and advice can never add code, grant authorization or remove the final
verification/gate nodes.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Optional, Protocol, Sequence

from .contract import (
    BranchAction,
    FailureState,
    SkillContract,
    SkillMode,
    SkillStatus,
    TerminalRole,
)
from .graph import (
    ConditionalBranch,
    FailurePolicy,
    InputBinding,
    SkillGraph,
    SkillNode,
)
from .planning import PlanVerdict, PlanningEvidence
from .registry import SkillRegistry

__all__ = [
    "CompositionRequest",
    "CompositionResult",
    "CompositionStatus",
    "ParkingTaskSpec",
    "PlanVerdict",
    "PlannerAdvisor",
    "PlanningEvidence",
    "SceneFacts",
    "SkillComposer",
    "TaskConstraints",
    "VehicleSnapshot",
    "capability_facts",
    "SKILL_COMPLETION_GATE",
    "SKILL_CONNECTOR_ANALYTIC",
    "SKILL_CONNECTOR_KINODYNAMIC",
    "SKILL_ENTRY_MOTION",
    "SKILL_GEOMETRY",
    "SKILL_OBSERVE",
    "SKILL_REOBSERVE",
    "SKILL_TARGET_BINDING",
    "SKILL_VERIFY_ENTRY",
    "SKILL_VERIFY_FINAL",
    "SKILL_VERIFY_OCCUPANCY",
]


# -- canonical skill ids -------------------------------------------------

SKILL_OBSERVE = "vln.scene.observe"
SKILL_REOBSERVE = "vln.scene.reobserve"
SKILL_TARGET_BINDING = "vln.binding.target"
SKILL_GEOMETRY = "vln.geometry.entry_plan"
SKILL_APPROACH_SCENE = "vln.approach.scene_plan"
SKILL_APPROACH_AUDIT = "vln.approach.endpoint_audit"
SKILL_APPROACH_ENDPOINT_PLAN = "vln.approach.endpoint_plan"
SKILL_CONNECTOR_KINODYNAMIC = "vln.connector.kinodynamic"
SKILL_CONNECTOR_ANALYTIC = "vln.connector.analytic"
SKILL_CONNECTOR_TOPOLOGY = "vln.connector.topology"
SKILL_VERIFY_OCCUPANCY = "vln.verification.target"
SKILL_APPROACH_MOTION = "vln.motion.approach"
SKILL_ALIGNMENT_MOTION = "vln.motion.alignment"
#: Reserved id for a verified reverse/gear-transition contract.  No such
#: contract is registered in this repository; the composer must report the
#: missing contract rather than fabricate one (CAP-18.03-03-01).
SKILL_REVERSE_MOTION = "vln.motion.reverse"
SKILL_VERIFY_ALIGNMENT = "vln.verification.alignment"
SKILL_ENTRY_MOTION = "vln.motion.entry"
SKILL_VERIFY_ENTRY = "vln.verification.entry"
SKILL_REFINEMENT_MOTION = "vln.motion.refinement"
SKILL_VERIFY_FINAL = "vln.verification.final"
SKILL_COMPLETION_GATE = "vln.verification.completion_gate"

#: Numeric literal overrides an advisor may propose, with hard bounds. These
#: bounds match the existing production planner caps.
_ADVISOR_PARAMETER_BOUNDS: Mapping[str, tuple[float, float, bool]] = {
    "max_candidates": (1, 80, True),
    "max_endpoints": (1, 5, True),
    "max_expansions": (1, 6000, True),
}

#: Ports that are bound from task constraints instead of the session context.
_CONSTRAINT_LITERALS: Mapping[str, str] = {
    "max_candidates": "approach_max_candidates",
    "max_endpoints": "approach_max_endpoints",
    "max_expansions": "connector_max_expansions",
}


class CompositionStatus:
    READY = "READY"
    PENDING_EVIDENCE = "PENDING_EVIDENCE"
    NO_CANDIDATE_SKILL = "NO_CANDIDATE_SKILL"
    #: The registered planners ran and every candidate failed a hard
    #: (geometry, kinematics, Alignment or Entry) constraint.
    INFEASIBLE = "INFEASIBLE"

    ALL = frozenset({READY, PENDING_EVIDENCE, NO_CANDIDATE_SKILL, INFEASIBLE})


@dataclass(frozen=True)
class ParkingTaskSpec:
    task_id: str
    target_id: str
    slot_node_id: str
    instruction: str = ""
    requires_full_parking: bool = True
    must_verify_occupancy: bool = True

    def __post_init__(self) -> None:
        for name in ("task_id", "target_id", "slot_node_id"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be a non-blank string")


@dataclass(frozen=True)
class VehicleSnapshot:
    stopped: bool = True
    speed_mps: float = 0.0
    collision_count: int = 0

    def __post_init__(self) -> None:
        if type(self.stopped) is not bool:
            raise ValueError("stopped must be a bool")
        if type(self.speed_mps) not in (int, float) or not math.isfinite(float(self.speed_mps)):
            raise ValueError("speed_mps must be finite")
        if type(self.collision_count) is not int or self.collision_count < 0:
            raise ValueError("collision_count must be a non-negative int")


@dataclass(frozen=True)
class SceneFacts:
    """Measured scene capabilities. No scene/bay identity is encoded here."""

    scene_id: str
    target_identity_verified: bool = True
    occupancy_grid_available: bool = True
    alignment_target_available: bool = False
    measured_bay_geometry_available: bool = True
    geometry_complete: bool = True
    geometry_production_ready: bool = True
    boundary_unverified: bool = False
    entry_direction_ambiguous: bool = False
    direct_entry_approach: bool = True
    requires_connector: Optional[bool] = None
    obstacle_count: int = 0
    unknown_cell_count: int = 0
    aisle_width_m: Optional[float] = None
    narrow_aisle_threshold_m: float = 4.5
    boundary_semantics: tuple[Any, ...] = ()
    facts: Mapping[str, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if type(self.scene_id) is not str or not self.scene_id.strip():
            raise ValueError("scene_id must be non-blank")
        if type(self.obstacle_count) is not int or self.obstacle_count < 0:
            raise ValueError("obstacle_count must be a non-negative int")
        if type(self.unknown_cell_count) is not int or self.unknown_cell_count < 0:
            raise ValueError("unknown_cell_count must be a non-negative int")
        if type(self.boundary_semantics) is not tuple:
            raise ValueError("boundary_semantics must be a tuple")
        if self.aisle_width_m is not None:
            if (
                type(self.aisle_width_m) not in (int, float)
                or not math.isfinite(float(self.aisle_width_m))
                or float(self.aisle_width_m) < 0.0
            ):
                raise ValueError("aisle_width_m must be a finite non-negative number")
        if (
            type(self.narrow_aisle_threshold_m) not in (int, float)
            or not math.isfinite(float(self.narrow_aisle_threshold_m))
            or float(self.narrow_aisle_threshold_m) <= 0.0
        ):
            raise ValueError("narrow_aisle_threshold_m must be positive")
        for key, value in self.facts.items():
            if type(key) is not str or not key.strip():
                raise ValueError("fact codes must be non-blank strings")
            if value not in ("SATISFIED", "UNSATISFIED", "UNKNOWN"):
                raise ValueError(f"fact {key!r} has invalid value {value!r}")

    @property
    def narrow_aisle(self) -> bool:
        return (
            self.aisle_width_m is not None
            and float(self.aisle_width_m) < float(self.narrow_aisle_threshold_m)
        )

    def connector_required(self) -> bool:
        if self.requires_connector is not None:
            return bool(self.requires_connector)
        return (
            not self.direct_entry_approach
            or self.obstacle_count > 0
            or self.unknown_cell_count > 0
            or self.narrow_aisle
        )


@dataclass(frozen=True)
class TaskConstraints:
    allow_reverse: bool = False
    prefer_kinodynamic: bool = False
    require_refinement: bool = False
    approach_max_candidates: int = 12
    approach_max_endpoints: int = 3
    connector_max_expansions: int = 6000

    def __post_init__(self) -> None:
        if not 1 <= int(self.approach_max_candidates) <= 80:
            raise ValueError("approach_max_candidates must be within [1, 80]")
        if not 1 <= int(self.approach_max_endpoints) <= 5:
            raise ValueError("approach_max_endpoints must be within [1, 5]")
        if not 1 <= int(self.connector_max_expansions) <= 6000:
            raise ValueError("connector_max_expansions must be within [1, 6000]")


@dataclass(frozen=True)
class CompositionRequest:
    task: ParkingTaskSpec
    scene: SceneFacts
    vehicle: VehicleSnapshot = field(default_factory=VehicleSnapshot)
    constraints: TaskConstraints = field(default_factory=TaskConstraints)
    #: Real planner verdicts. When supplied they are hard evidence: a planner
    #: that found no feasible candidate cannot be papered over by the facts.
    planning: PlanningEvidence = field(default_factory=PlanningEvidence)

    def __post_init__(self) -> None:
        if not isinstance(self.task, ParkingTaskSpec):
            raise TypeError("task must be a ParkingTaskSpec")
        if not isinstance(self.scene, SceneFacts):
            raise TypeError("scene must be SceneFacts")
        if not isinstance(self.vehicle, VehicleSnapshot):
            raise TypeError("vehicle must be a VehicleSnapshot")
        if not isinstance(self.constraints, TaskConstraints):
            raise TypeError("constraints must be TaskConstraints")
        if not isinstance(self.planning, PlanningEvidence):
            raise TypeError("planning must be a PlanningEvidence")


class PlannerAdvisor(Protocol):
    """Optional structured advice from a high-level planner (e.g. Taichu)."""

    def suggest(
        self, request: CompositionRequest, registry: SkillRegistry
    ) -> Optional[Mapping[str, Any]]:
        ...


@dataclass(frozen=True)
class CompositionResult:
    status: str
    graph: Optional[SkillGraph]
    rationale: tuple[str, ...]
    unmet_preconditions: tuple[str, ...]
    unresolved_constraints: tuple[str, ...]
    evidence_gaps: tuple[str, ...]
    rejected_advice: tuple[str, ...]
    capability_discovery: Mapping[str, tuple[str, ...]]
    facts: Mapping[str, str]
    context_types: Mapping[str, str]
    selected_skills: Mapping[str, str]
    #: One bounded record per discovered candidate: selected or the concrete
    #: rejection reason.
    selection_trace: tuple[Mapping[str, Any], ...] = ()
    planning: Mapping[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {
            "schema": "vln.skill.composition.v1",
            "status": self.status,
            "graph": None if self.graph is None else self.graph.to_dict(),
            "rationale": list(self.rationale),
            "unmet_preconditions": list(self.unmet_preconditions),
            "unresolved_constraints": list(self.unresolved_constraints),
            "evidence_gaps": list(self.evidence_gaps),
            "rejected_advice": list(self.rejected_advice),
            "capability_discovery": {
                key: list(value) for key, value in self.capability_discovery.items()
            },
            "facts": dict(self.facts),
            "context_types": dict(self.context_types),
            "selected_skills": dict(self.selected_skills),
            "selection_trace": [dict(item) for item in self.selection_trace],
            "planning": dict(self.planning),
        }


def _capability_facts(request: CompositionRequest) -> dict[str, str]:
    scene = request.scene
    facts = {
        "target_identity_bound": (
            "SATISFIED" if scene.target_identity_verified else "UNKNOWN"
        ),
        "target_geometry_measured": (
            "SATISFIED" if scene.geometry_complete else "UNKNOWN"
        ),
        "measured_bay_geometry_available": (
            "SATISFIED" if scene.measured_bay_geometry_available else "UNSATISFIED"
        ),
        "entry_geometry_resolved": (
            "UNSATISFIED"
            if scene.entry_direction_ambiguous
            else (
                "SATISFIED"
                if scene.geometry_complete or not scene.measured_bay_geometry_available
                else "UNKNOWN"
            )
        ),
        "occupancy_grid_available": (
            "SATISFIED" if scene.occupancy_grid_available else "UNSATISFIED"
        ),
        # A connector planner consumes the derived ApproachScene; a measured
        # target without one cannot be handed to it.
        "connector_scene_available": (
            "SATISFIED"
            if scene.measured_bay_geometry_available
            else "UNSATISFIED"
        ),
        "alignment_target_available": (
            "SATISFIED" if scene.alignment_target_available else "UNKNOWN"
        ),
        "vehicle_stopped": "SATISFIED" if request.vehicle.stopped else "UNSATISFIED",
        "no_collision": (
            "SATISFIED" if request.vehicle.collision_count == 0 else "UNSATISFIED"
        ),
        "completion_authority": "SATISFIED",
    }
    facts.update(dict(scene.facts))
    return facts


def capability_facts(request: CompositionRequest) -> dict[str, str]:
    """The capability facts the composer evaluates for skill selection.

    Exposed for adapters that must match planner stages onto registered
    capabilities *before* composition; the composer remains the only component
    that decides which candidate is selected.
    """

    if not isinstance(request, CompositionRequest):
        raise TypeError("request must be a CompositionRequest")
    return _capability_facts(request)


def _satisfied(facts: Mapping[str, str], capability: str) -> bool:
    return facts.get(capability) == "SATISFIED"


def _contract_capabilities_met(contract: SkillContract, facts: Mapping[str, str]) -> bool:
    return all(_satisfied(facts, item) for item in contract.required_capabilities)


def _specificity(contract: SkillContract) -> int:
    return len(contract.required_capabilities)


def _choose_variant(
    candidates: Sequence[SkillContract],
    *,
    facts: Mapping[str, str],
    preferred: Sequence[str] = (),
) -> Optional[SkillContract]:
    """Pick one discovered candidate.

    Ordering: capability-satisfied first, then the most specific contract (the
    one that declares the most satisfied requirements), then the advisor
    preference, then ``skill_id`` for determinism.
    """

    if not candidates:
        return None
    capable = [item for item in candidates if _contract_capabilities_met(item, facts)]
    pool = capable or list(candidates)
    pool.sort(key=lambda item: (-_specificity(item), item.skill_id))
    for skill_id in preferred:
        for item in pool:
            if item.skill_id == skill_id:
                return item
    return pool[0]


def _capable_only(
    candidates: Sequence[SkillContract], facts: Mapping[str, str]
) -> tuple[SkillContract, ...]:
    return tuple(
        item for item in candidates if _contract_capabilities_met(item, facts)
    )


def _other_variant(
    candidates: Sequence[SkillContract], chosen: Optional[SkillContract]
) -> Optional[SkillContract]:
    if chosen is None:
        return None
    for item in sorted(candidates, key=lambda value: value.skill_id):
        if item.skill_id != chosen.skill_id:
            return item
    return None


def _provides(contract: Optional[SkillContract], code: str) -> bool:
    if contract is None:
        return False
    return any(item.code == code for item in contract.postconditions)


def _verdict_summary(verdict: PlanVerdict) -> str:
    detail = ""
    if verdict.blocking_reasons:
        detail = ": " + "; ".join(verdict.blocking_reasons[:4])
    return (
        f"{verdict.planner} {verdict.status} "
        f"({verdict.feasible_count}/{verdict.candidate_count} feasible){detail}"
    )


def _planning_blocks(planning: PlanningEvidence) -> list[str]:
    """Hard infeasibility reported by the real planners.

    An empty approach candidate set is a proof that no staging pose can carry
    the task; a joint Entry audit failure on the selected pose is the same.
    An empty connector set is only blocking when the graph would need a
    connector, which is decided after discovery; the caller keeps it as a
    constraint instead of an unconditional block.
    """

    blocks: list[str] = []
    if planning.approach is not None:
        approach = planning.approach
        if not approach.feasible:
            blocks.append("approach_no_feasible_endpoint: " + _verdict_summary(approach))
        elif approach.joint_entry_ok is False:
            blocks.append(
                "approach_selected_endpoint_fails_joint_alignment_entry: "
                + _verdict_summary(approach)
            )
    if planning.joint is not None:
        joint = planning.joint
        if not joint.feasible:
            blocks.append(
                "joint_plan_infeasible: "
                f"{joint.candidate_id}: "
                + (", ".join(joint.rejection_reasons) or "no feasible candidate")
            )
        elif not joint.complete:
            blocks.append(
                "joint_plan_incomplete: "
                f"{joint.candidate_id} is missing a stage result"
            )
    return blocks


@dataclass(frozen=True)
class _Step:
    """One generic capability slot in the pipeline."""

    node_id: str
    output_types: tuple[str, ...] = ()
    skill_id: Optional[str] = None
    required: bool = False
    depends_on: tuple[str, ...] = ()
    branches: tuple[str, ...] = ()
    literals: Mapping[str, Any] = field(default_factory=dict)
    default_failure_policy: str = FailurePolicy.SAFE_STOP
    rationale: str = ""


#: The generic pipeline. Node ids name *roles*, never scenes or bays.
_PIPELINE: tuple[_Step, ...] = (
    _Step(
        node_id="understand_task",
        output_types=("task_understanding",),
        branches=("unsafe",),
        rationale="task understanding produces the instruction used for binding",
    ),
    _Step(
        node_id="observe_scene",
        output_types=("observation",),
        depends_on=("understand_task",),
        branches=("unsafe",),
        default_failure_policy=FailurePolicy.FAIL_GRAPH,
        rationale="scene evidence is missing; observe before planning",
    ),
    _Step(
        node_id="bind_target",
        output_types=("binding",),
        depends_on=("understand_task", "observe_scene"),
        branches=("evidence", "unsafe"),
        rationale="target identity is not yet bound",
    ),
    _Step(
        node_id="derive_entry_geometry",
        output_types=("entry_plan",),
        depends_on=("observe_scene", "bind_target"),
        branches=("evidence", "infeasible_stop"),
        rationale="derive Entry directions and staging geometry from measured facts",
    ),
    _Step(
        node_id="plan_approach",
        output_types=("approach_plan", "approach_audit"),
        required=True,
        depends_on=("derive_entry_geometry", "bind_target"),
        literals={"store_poses": False},
        branches=("evidence", "search_retry", "infeasible_stop"),
        rationale="approach planning",
    ),
    _Step(
        node_id="plan_connector",
        output_types=("connector_result", "connector_topology_plan"),
        depends_on=("plan_approach",),
        branches=("evidence", "search_retry", "alt_plan", "infeasible_stop"),
        rationale="connector planning",
    ),
    _Step(
        node_id="execute_approach",
        skill_id=SKILL_APPROACH_MOTION,
        depends_on=("plan_connector", "plan_approach"),
        branches=("unsafe",),
        rationale="drive to the selected approach endpoint under Kernel authorization",
    ),
    _Step(
        node_id="verify_target_occupancy",
        output_types=("target_verification",),
        depends_on=("execute_approach", "plan_connector", "plan_approach", "bind_target"),
        branches=("evidence", "unsafe"),
        rationale="two-view occupancy verification before any bay motion",
    ),
    _Step(
        node_id="align_vehicle",
        skill_id=SKILL_ALIGNMENT_MOTION,
        depends_on=(
            "verify_target_occupancy",
            "execute_approach",
            "plan_connector",
            "plan_approach",
        ),
        branches=("unsafe",),
        rationale="motion is delegated to Agent-Kernel parking.move",
    ),
    _Step(
        node_id="verify_alignment",
        skill_id=SKILL_VERIFY_ALIGNMENT,
        depends_on=("align_vehicle",),
        branches=("unsafe",),
        rationale="production Alignment verification",
    ),
    _Step(
        node_id="enter_bay",
        skill_id=SKILL_ENTRY_MOTION,
        depends_on=("verify_alignment", "align_vehicle"),
        branches=("unsafe",),
        rationale="motion is delegated to Agent-Kernel parking.move",
    ),
    _Step(
        node_id="verify_entry",
        skill_id=SKILL_VERIFY_ENTRY,
        depends_on=("enter_bay",),
        branches=("unsafe",),
        rationale="production Entry verification",
    ),
    _Step(
        node_id="refine_pose",
        skill_id=SKILL_REFINEMENT_MOTION,
        depends_on=("verify_entry", "enter_bay"),
        branches=("unsafe",),
        rationale="bounded final pose refinement before final verification",
    ),
    _Step(
        node_id="verify_final",
        output_types=("final_verification",),
        required=True,
        depends_on=("refine_pose", "verify_entry", "enter_bay"),
        branches=("evidence", "unsafe"),
        rationale="the verifier can never set parking_completed",
    ),
    _Step(
        node_id="completion_gate",
        skill_id=SKILL_COMPLETION_GATE,
        required=True,
        depends_on=("verify_final",),
        branches=("unsafe",),
        rationale="the gate is the only component that may issue PARKING_COMPLETED",
    ),
)

#: Branch sinks: composed only when a branch needs them.
_REOBSERVE_NODE = "reobserve_scene"
_ALTERNATIVE_NODE = "alternative_connector"


def _graph_identity_digest(
    task_id: str,
    scene_id: str,
    nodes: Sequence[SkillNode],
    terminal_node_ids: Sequence[str],
    entry_node_ids: Sequence[str],
) -> str:
    """Content identity of one composed graph.

    Two graphs that differ in skill, dependency, binding, branch or
    terminal/entry structure must never share a ``graph_id``; node count and
    the task/scene ids alone are not a graph identity. The payload deliberately
    mirrors :meth:`SkillGraph.structure_fingerprint` (topology only) and adds
    the task/scene scope.
    """

    payload = {
        "task_id": task_id,
        "scene_id": scene_id,
        "nodes": [
            {
                "node_id": node.node_id,
                "skill_id": node.skill_id,
                "skill_version": node.skill_version,
                "inputs": [
                    {"port": binding.port, "kind": binding.kind, "ref": binding.ref}
                    for binding in node.inputs
                ],
                "depends_on": list(node.depends_on),
                "branches": [branch.to_dict() for branch in node.branches],
                "default_failure_policy": node.default_failure_policy,
            }
            for node in sorted(nodes, key=lambda item: item.node_id)
        ],
        "terminal_node_ids": sorted(terminal_node_ids),
        "entry_node_ids": sorted(entry_node_ids),
    }
    encoded = json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        default=str,
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()[:16]


def _node(
    node_id: str,
    contract: SkillContract,
    *,
    inputs: Sequence[InputBinding] = (),
    depends_on: Sequence[str] = (),
    branches: Sequence[ConditionalBranch] = (),
    default_failure_policy: str = FailurePolicy.FAIL_GRAPH,
    rationale: str = "",
) -> SkillNode:
    return SkillNode(
        node_id=node_id,
        skill_id=contract.skill_id,
        skill_version=contract.version,
        inputs=tuple(inputs),
        depends_on=tuple(depends_on),
        branches=tuple(branches),
        default_failure_policy=default_failure_policy,
        rationale=rationale,
        metadata={"execution_mode": contract.execution_mode},
    )


class SkillComposer:
    """Compose a graph from scene facts and the registry's real capabilities."""

    def compose(
        self,
        request: CompositionRequest,
        registry: SkillRegistry,
        *,
        advisor: Optional[PlannerAdvisor] = None,
    ) -> CompositionResult:
        if not isinstance(request, CompositionRequest):
            raise TypeError("request must be a CompositionRequest")
        if not isinstance(registry, SkillRegistry):
            raise TypeError("registry must be a SkillRegistry")

        facts = _capability_facts(request)
        scene = request.scene
        task = request.task
        constraints = request.constraints
        planning = request.planning
        rationale: list[str] = []
        evidence_gaps: list[str] = []
        rejected_advice: list[str] = []
        discovery: dict[str, tuple[str, ...]] = {}

        # -- discovery (never a caller-supplied skill list) ------------
        def discover(*output_types: str) -> tuple[SkillContract, ...]:
            found: list[SkillContract] = []
            seen: set[str] = set()
            for output_type in output_types:
                for contract in registry.discover_for_output(output_type):
                    if contract.skill_id in seen:
                        continue
                    seen.add(contract.skill_id)
                    found.append(contract)
                discovery.setdefault(output_type, ())
                discovery[output_type] = tuple(
                    sorted(set(discovery[output_type]) | {item.skill_id for item in found})
                )
            return tuple(found)

        candidates_by_step: dict[str, tuple[SkillContract, ...]] = {}
        for step in _PIPELINE:
            if step.skill_id is not None:
                contract = registry.try_get(step.skill_id)
                candidates_by_step[step.node_id] = () if contract is None else (contract,)
            else:
                candidates_by_step[step.node_id] = discover(*step.output_types)

        observation_candidates = discover("observation")
        reobserve_contract = registry.try_get(SKILL_REOBSERVE)
        gate_candidates = registry.query(terminal_role=TerminalRole.COMPLETION_GATE)
        discovery["completion_gate"] = tuple(item.skill_id for item in gate_candidates)

        # -- optional planner advice, validated as data ----------------
        advice_selection: list[str] = []
        advice_parameters: dict[str, Any] = {}
        if advisor is not None:
            try:
                advice = advisor.suggest(request, registry)
            except Exception as error:
                advice = None
                rejected_advice.append(f"advisor raised {type(error).__name__}: {error}")
            if isinstance(advice, Mapping):
                advice_parameters, advice_selection, problems = self._validate_advice(
                    advice, registry, candidates_by_step
                )
                rejected_advice.extend(problems)
                if advice_selection:
                    rationale.append(
                        "planner advice selected variant(s): " + ", ".join(advice_selection)
                    )
            elif advice is not None:
                rejected_advice.append("advisor returned a non-mapping payload")

        # -- selection -------------------------------------------------
        feasible_connector_planners = tuple(
            verdict.planner for verdict in planning.feasible_connectors
        )
        joint_connector_planner = (
            planning.joint.connector_planner
            if planning.joint is not None and planning.joint.feasible
            else None
        )
        if joint_connector_planner:
            feasible_connector_planners = tuple(
                dict.fromkeys((*feasible_connector_planners, joint_connector_planner))
            )
        connector_evidence_missing = (
            bool(planning.connectors) and not feasible_connector_planners
        )
        if connector_evidence_missing:
            rationale.append(
                "real connector planners found no feasible candidate: "
                + "; ".join(
                    _verdict_summary(verdict)
                    for _, verdict in sorted(planning.connectors.items())
                )
            )

        selected: dict[str, Optional[SkillContract]] = {}
        for step in _PIPELINE:
            pool = candidates_by_step[step.node_id]
            if step.node_id == "plan_approach":
                preferred = tuple(advice_selection)
                if planning.approach is not None and planning.approach.feasible:
                    # The planner that actually produced the joint-feasible
                    # evidence is the only honest choice for this slot.
                    preferred = (planning.approach.planner,) + tuple(
                        item
                        for item in preferred
                        if item != planning.approach.planner
                    )
                    rationale.append(
                        "approach planner evidence: "
                        + _verdict_summary(planning.approach)
                        + (
                            f"; selected endpoint {planning.approach.selected_id}"
                            if planning.approach.selected_id is not None
                            else ""
                        )
                        + (
                            "; joint Alignment/Entry audit passed"
                            if planning.approach.joint_entry_ok
                            else ""
                        )
                    )
                if facts.get("carla_session") == "SATISFIED":
                    # A live session prefers its real endpoint planner over the
                    # offline geometry/audit variants.
                    preferred += (SKILL_APPROACH_ENDPOINT_PLAN,)
                preferred += (SKILL_APPROACH_SCENE,)
            elif step.node_id == "plan_connector":
                preferred = tuple(advice_selection)
                if feasible_connector_planners:
                    # Only planners with a real feasible candidate may be
                    # selected, in evidence order.
                    pool = tuple(
                        contract
                        for contract in pool
                        if contract.skill_id in feasible_connector_planners
                    )
                    preferred = tuple(
                        dict.fromkeys(
                            (*preferred, *feasible_connector_planners)
                        )
                    )
                if not any(
                    item
                    in (
                        SKILL_CONNECTOR_TOPOLOGY,
                        SKILL_CONNECTOR_KINODYNAMIC,
                        SKILL_CONNECTOR_ANALYTIC,
                    )
                    for item in advice_selection
                ):
                    # Obstacle-aware discovery is preferred exactly when the
                    # measured scene has obstacle or unknown evidence, or the
                    # caller asks for the kinodynamic planner. A measured-clear
                    # direct entry keeps the cheapest analytic planner. This is
                    # a scene decision, not a fixed pipeline position.
                    prefer_topology = (
                        constraints.prefer_kinodynamic
                        or scene.narrow_aisle
                        or scene.unknown_cell_count > 0
                        or scene.obstacle_count > 0
                    )
                    preferred = (
                        (
                            SKILL_CONNECTOR_TOPOLOGY,
                            SKILL_CONNECTOR_KINODYNAMIC,
                            SKILL_CONNECTOR_ANALYTIC,
                        )
                        if prefer_topology
                        else (SKILL_CONNECTOR_ANALYTIC, SKILL_CONNECTOR_KINODYNAMIC)
                    )
            else:
                preferred = tuple(advice_selection)
            if step.required:
                # A required step must be served by a *capable* skill; a
                # contract whose capabilities the scene does not satisfy is not
                # a candidate for a mandatory slot.
                capable = _capable_only(pool, facts)
                chosen = _choose_variant(capable or pool, facts=facts, preferred=preferred)
            else:
                capable = _capable_only(pool, facts)
                chosen = _choose_variant(capable, facts=facts, preferred=preferred)
            selected[step.node_id] = chosen

        missing = [
            step.node_id
            for step in _PIPELINE
            if step.required and selected.get(step.node_id) is None
        ]
        if task.requires_full_parking and not gate_candidates:
            missing.append("completion_gate")
        if missing:
            return CompositionResult(
                status=CompositionStatus.NO_CANDIDATE_SKILL,
                graph=None,
                rationale=(
                    "no capable registered skill for: " + ", ".join(sorted(set(missing))),
                ),
                unmet_preconditions=(),
                unresolved_constraints=tuple(sorted(set(missing))),
                evidence_gaps=(),
                rejected_advice=tuple(rejected_advice),
                capability_discovery=discovery,
                facts=facts,
                context_types={},
                selected_skills={},
                selection_trace=self._selection_trace(
                    candidates_by_step, selected, facts, planning
                ),
                planning=planning.to_dict(),
            )

        # -- inclusion decisions (scene facts only) --------------------
        include: dict[str, bool] = {}
        needs_binding = not scene.target_identity_verified
        needs_geometry = scene.measured_bay_geometry_available
        needs_connector = (
            bool(scene.connector_required())
            and scene.occupancy_grid_available
            and selected.get("plan_connector") is not None
        )
        binding_provides_observation = _provides(
            selected.get("bind_target"), "scene_observation"
        )
        needs_observation = (
            not scene.occupancy_grid_available
            and not binding_provides_observation
            and selected.get("observe_scene") is not None
        )
        needs_understanding = selected.get("understand_task") is not None
        needs_refinement = bool(scene.boundary_unverified or constraints.require_refinement)

        include["understand_task"] = needs_understanding
        include["observe_scene"] = needs_observation
        include["bind_target"] = needs_binding and selected.get("bind_target") is not None
        # Observation performed *inside* the selected binding skill counts only
        # when that binding node is actually part of the graph.
        if include["bind_target"] and binding_provides_observation:
            include["observe_scene"] = False
            needs_observation = False
        include["derive_entry_geometry"] = (
            needs_geometry and selected.get("derive_entry_geometry") is not None
        )
        include["plan_approach"] = True
        include["plan_connector"] = needs_connector
        include["execute_approach"] = selected.get("execute_approach") is not None
        include["verify_target_occupancy"] = (
            task.must_verify_occupancy
            and selected.get("verify_target_occupancy") is not None
        )
        include["align_vehicle"] = selected.get("align_vehicle") is not None
        include["verify_alignment"] = (
            include["align_vehicle"] and selected.get("verify_alignment") is not None
        )
        include["enter_bay"] = selected.get("enter_bay") is not None
        include["verify_entry"] = (
            include["enter_bay"] and selected.get("verify_entry") is not None
        )
        include["refine_pose"] = (
            needs_refinement
            and include.get("verify_entry", False)
            and selected.get("refine_pose") is not None
        )
        include["verify_final"] = True
        include["completion_gate"] = True

        # -- real planner evidence is a hard gate ----------------------
        planning_blocks = _planning_blocks(planning)
        if include["plan_connector"] and connector_evidence_missing:
            planning_blocks.append(
                "connector_no_feasible_candidate: the scene requires a connector "
                "and no registered planner produced a feasible candidate"
            )
        if (
            include["plan_connector"]
            and feasible_connector_planners
            and selected.get("plan_connector") is None
        ):
            planning_blocks.append(
                "connector_evidence_planner_unavailable: "
                + ", ".join(feasible_connector_planners)
            )
        if (
            planning.approach is not None
            and planning.approach.feasible
            and selected.get("plan_approach") is not None
            and selected["plan_approach"].skill_id != planning.approach.planner
        ):
            planning_blocks.append(
                "approach_evidence_planner_unavailable: "
                f"evidence planner {planning.approach.planner!r} is not a "
                "registered candidate for this scene"
            )
        # Gear-transition requirements are recorded even when the joint
        # candidate is not executable (for example PENDING_BOUNDARY): the
        # production evidence may describe a geometrically valid reverse
        # route that still lacks a verified reverse skill contract.
        joint_evidence = planning.joint or planning.candidate_source
        connector_evidence = (
            {} if joint_evidence is None else dict(joint_evidence.connector)
        )
        gear_count = int(connector_evidence.get("gear_transitions") or 0)
        reverse_count = int(
            connector_evidence.get("reverse_segment_count") or 0
        )
        gear_constraints: list[str] = []
        reverse_contract = registry.try_get(SKILL_REVERSE_MOTION)
        reverse_verified = (
            reverse_contract is not None
            and reverse_contract.status in SkillStatus.EXECUTABLE
        )
        if (gear_count > 0 or reverse_count > 0) and constraints.allow_reverse:
            if not reverse_verified:
                gear_constraints.append(
                    "reverse_gear_transition_requires_verified_skill_contract:"
                    f"{SKILL_REVERSE_MOTION} is not a verified executable contract"
                )
            else:
                gear_constraints.append(
                    "reverse_skill_contract_registered_but_not_composed"
                )
        if planning_blocks:
            trace = self._selection_trace(
                candidates_by_step, selected, facts, planning
            )
            return CompositionResult(
                status=CompositionStatus.INFEASIBLE,
                graph=None,
                rationale=tuple(rationale) + tuple(planning_blocks),
                unmet_preconditions=(),
                unresolved_constraints=tuple(planning_blocks) + tuple(gear_constraints),
                evidence_gaps=(),
                rejected_advice=tuple(rejected_advice),
                capability_discovery=discovery,
                facts=facts,
                context_types={},
                selected_skills={
                    node_id: contract.skill_id
                    for node_id, contract in selected.items()
                    if contract is not None
                },
                selection_trace=trace,
                planning=planning.to_dict(),
            )

        if (
            planning.geometry is not None
            and not planning.geometry.feasible
            and include["derive_entry_geometry"]
        ):
            evidence_gaps.append("geometry_not_production_ready")
            rationale.append(
                "the real Entry geometry planner produced no production-ready "
                f"candidate: {_verdict_summary(planning.geometry)}"
            )

        needs_reobserve = bool(
            needs_observation
            or include["bind_target"]
            or (include["derive_entry_geometry"] and not scene.geometry_complete)
            or scene.obstacle_count > 0
            or scene.unknown_cell_count > 0
            or scene.entry_direction_ambiguous
        ) and (reobserve_contract is not None or observation_candidates)

        # -- evidence gaps ---------------------------------------------
        if not scene.occupancy_grid_available:
            evidence_gaps.append("occupancy_grid_unavailable")
            if needs_observation:
                rationale.append(
                    "no occupancy grid: an observation node precedes geometry and "
                    "the graph is held pending evidence"
                )
            elif binding_provides_observation:
                rationale.append(
                    "scene observation is performed inside the selected binding "
                    "skill, so no separate observation node is composed"
                )
        if not scene.geometry_complete and needs_geometry:
            evidence_gaps.append("target_geometry_incomplete")
            rationale.append(
                "target geometry is incomplete: geometry/approach are composed "
                "but cannot execute until the measurement is closed"
            )
        if needs_binding:
            evidence_gaps.append("target_identity_unverified")
            rationale.append(
                "target identity is not verified: a binding node precedes geometry"
            )
        if scene.entry_direction_ambiguous:
            evidence_gaps.append("entry_direction_ambiguous")
        if scene.boundary_unverified:
            rationale.append(
                "the measured boundary is unverified: a bounded refinement motion "
                "node is included before final verification"
            )
        if needs_connector:
            rationale.append(
                "the approach is not a direct clear entry "
                f"(obstacles={scene.obstacle_count}, "
                f"unknown_cells={scene.unknown_cell_count}, "
                f"narrow_aisle={scene.narrow_aisle}): a connector plan is required"
            )
        elif scene.connector_required():
            evidence_gaps.append("connector_required_unavailable")
            rationale.append(
                "a connector would be required but no capable connector skill "
                "or occupancy grid is available: the graph is held pending "
                "evidence and can never be READY"
            )
        else:
            rationale.append(
                "the aisle is measured clear and wide enough for a direct entry: "
                "no connector node is composed"
            )

        if planning.joint is not None and planning.joint.feasible:
            joint = planning.joint
            rationale.append(
                "joint candidate "
                f"{joint.candidate_id}: start "
                f"({joint.start_pose.get('x')}, {joint.start_pose.get('y')}, "
                f"{joint.start_pose.get('yaw_deg')} deg) -> staging "
                f"({joint.staging_pose.get('x')}, {joint.staging_pose.get('y')}, "
                f"{joint.staging_pose.get('yaw_rad')} rad), "
                f"connector {joint.connector_planner}, Alignment/Entry audit ok"
            )

        # -- build nodes ------------------------------------------------
        nodes: list[SkillNode] = []
        included: list[str] = []
        context_types: dict[str, str] = {}

        def record_context(path: str, port_type: str) -> None:
            context_types.setdefault(path, port_type)

        joint_plan_available = (
            planning.joint is not None and planning.joint.feasible
        )

        def build_inputs(
            contract: SkillContract, node_id: str, included_nodes: Sequence[str]
        ) -> tuple[InputBinding, ...]:
            declared = contract.metadata.get("context_bindings") or {}
            bindings: list[InputBinding] = []
            for port in contract.input_schema:
                # The live planner hand-off only exists when a joint plan was
                # selected. Without it the port stays unbound; the executor
                # must then use its own evidence path, never a fabricated
                # candidate.
                if port.name == "joint_candidate" and not joint_plan_available:
                    continue
                if port.name in _CONSTRAINT_LITERALS or port.name in step_literals.get(
                    node_id, {}
                ):
                    continue
                spec = declared.get(port.name)
                if spec is None:
                    continue
                alternatives = spec if isinstance(spec, (list, tuple)) else (spec,)
                for reference in alternatives:
                    if isinstance(reference, str) and reference.startswith("@"):
                        source_node, _, output = reference[1:].partition(".")
                        if source_node in included_nodes:
                            bindings.append(
                                InputBinding.from_node(port.name, source_node, output)
                            )
                            break
                        continue
                    record_context(str(reference), port.type)
                    bindings.append(InputBinding.from_context(port.name, str(reference)))
                    break
            for port_name, value in step_literals.get(node_id, {}).items():
                if contract.input_port(port_name) is not None:
                    bindings.append(InputBinding.literal(port_name, value))
            return tuple(bindings)

        step_literals: dict[str, dict[str, Any]] = {}
        for step in _PIPELINE:
            literals: dict[str, Any] = dict(step.literals)
            for port_name, constraint_field in _CONSTRAINT_LITERALS.items():
                contract = selected.get(step.node_id)
                if contract is not None and contract.input_port(port_name) is not None:
                    value = getattr(constraints, constraint_field)
                    if port_name in advice_parameters:
                        value = advice_parameters[port_name]
                    literals[port_name] = int(value)
            if literals:
                step_literals[step.node_id] = literals

        for step in _PIPELINE:
            if not include.get(step.node_id):
                continue
            contract = selected.get(step.node_id)
            if contract is None:
                continue
            depends_on = tuple(
                name for name in step.depends_on if include.get(name)
            )
            nodes.append(
                _node(
                    step.node_id,
                    contract,
                    inputs=build_inputs(contract, step.node_id, included),
                    depends_on=depends_on,
                    default_failure_policy=step.default_failure_policy,
                    rationale=step.rationale,
                )
            )
            included.append(step.node_id)

        # -- branch sinks ----------------------------------------------
        reobserve_node_id: Optional[str] = None
        if needs_reobserve:
            sink_contract = reobserve_contract
            if sink_contract is None and observation_candidates:
                sink_contract = _choose_variant(observation_candidates, facts=facts)
            if sink_contract is not None:
                reobserve_node_id = _REOBSERVE_NODE
                nodes.append(
                    _node(
                        reobserve_node_id,
                        sink_contract,
                        inputs=build_inputs(sink_contract, reobserve_node_id, included),
                        depends_on=(),
                        default_failure_policy=FailurePolicy.SAFE_STOP,
                        rationale=(
                            "sink for UNKNOWN evidence; never resumes planning "
                            "on its own"
                        ),
                    )
                )
                record_context("scene.reobserve_request", "object")

        alternative_node_id: Optional[str] = None
        if include.get("plan_connector"):
            primary = selected.get("plan_connector")
            alternative_pool = candidates_by_step["plan_connector"]
            if feasible_connector_planners:
                # A fallback planner with a real infeasible verdict is not a
                # fallback; only evidence-feasible variants may be composed.
                alternative_pool = tuple(
                    contract
                    for contract in alternative_pool
                    if contract.skill_id in feasible_connector_planners
                )
            alternative = _other_variant(alternative_pool, primary)
            if alternative is not None:
                alternative_node_id = _ALTERNATIVE_NODE
                nodes.append(
                    _node(
                        alternative_node_id,
                        alternative,
                        inputs=tuple(
                            binding
                            for binding in build_inputs(
                                alternative, alternative_node_id, included
                            )
                            if alternative.input_port(binding.port) is not None
                        ),
                        depends_on=("plan_approach",),
                        branches=(
                            ConditionalBranch(
                                on_failure=FailureState.NO_PATH,
                                action=BranchAction.SAFE_STOP,
                                note="the alternative planner also found no path",
                            ),
                            ConditionalBranch(
                                on_failure=FailureState.INFEASIBLE,
                                action=BranchAction.SAFE_STOP,
                                note="no feasible connector remains",
                            ),
                        ),
                        default_failure_policy=FailurePolicy.SAFE_STOP,
                        rationale=f"fallback discovered variant {alternative.skill_id}",
                    )
                )

        # -- attach declared branches ----------------------------------
        branch_nodes: list[SkillNode] = []
        for node in nodes:
            step = next(
                (item for item in _PIPELINE if item.node_id == node.node_id), None
            )
            if step is None:
                # Branch sinks (re-observation, alternative planner) keep the
                # branches they were created with.
                branch_nodes.append(node)
                continue
            contract = selected.get(node.node_id) or registry.get(node.skill_id)
            branches: list[ConditionalBranch] = []
            for template in step.branches:
                if template == "evidence" and reobserve_node_id is not None:
                    if FailureState.UNKNOWN in contract.failure_states:
                        branches.append(
                            ConditionalBranch(
                                on_failure=FailureState.UNKNOWN,
                                action=BranchAction.REOBSERVE,
                                target_node_id=reobserve_node_id,
                                note=(
                                    "UNKNOWN evidence means capture again; it is "
                                    "never treated as clear"
                                ),
                            )
                        )
                elif template == "unsafe":
                    for state in (FailureState.SAFE_STOP, FailureState.BLOCKED):
                        if state in contract.failure_states:
                            branches.append(
                                ConditionalBranch(
                                    on_failure=state,
                                    action=BranchAction.SAFE_STOP,
                                    note=f"{state} stops the task; never mapped to success",
                                )
                            )
                elif template == "search_retry":
                    if FailureState.SEARCH_LIMIT_REACHED in contract.failure_states:
                        branches.append(
                            ConditionalBranch(
                                on_failure=FailureState.SEARCH_LIMIT_REACHED,
                                action=BranchAction.RETRY,
                                target_node_id=node.node_id,
                                max_attempts=1,
                                note=(
                                    "bounded retry; a search limit is not a proof "
                                    "of infeasibility"
                                ),
                            )
                        )
                elif template == "alt_plan" and alternative_node_id is not None:
                    if FailureState.NO_PATH in contract.failure_states:
                        branches.append(
                            ConditionalBranch(
                                on_failure=FailureState.NO_PATH,
                                action=BranchAction.ALT_PLAN,
                                target_node_id=alternative_node_id,
                                note="try the other registered connector planner",
                            )
                        )
                elif template == "infeasible_stop":
                    for state in (
                        FailureState.NO_PATH,
                        FailureState.INFEASIBLE,
                        FailureState.BLOCKED,
                    ):
                        if state in contract.failure_states:
                            branches.append(
                                ConditionalBranch(
                                    on_failure=state,
                                    action=BranchAction.SAFE_STOP,
                                    note=f"{state} stops the plan; never mapped to success",
                                )
                            )
            seen_states: set[str] = set()
            unique: list[ConditionalBranch] = []
            for branch in branches:
                if branch.on_failure in seen_states:
                    continue
                seen_states.add(branch.on_failure)
                unique.append(branch)
            branch_nodes.append(
                _node(
                    node.node_id,
                    contract,
                    inputs=node.inputs,
                    depends_on=node.depends_on,
                    branches=tuple(unique),
                    default_failure_policy=node.default_failure_policy,
                    rationale=node.rationale,
                )
            )
        nodes = branch_nodes
        if planning.joint is not None and planning.joint.feasible:
            # The joint candidate identity is carried by every node, not only
            # by the graph, so no stage can silently lose it.
            joint_candidate_id = planning.joint.candidate_id
            nodes = [
                replace(
                    node,
                    metadata={
                        **dict(node.metadata),
                        "joint_candidate_id": joint_candidate_id,
                    },
                )
                for node in nodes
            ]

        # CAP-17.02-03-01: the final candidate's typed parameter/geometry
        # contract is carried by every node (identity) and by the relevant
        # APPROACH/ALIGNMENT/ENTRY nodes (parameters + canonical geometry).
        # This is independent of a session and applies to pending plans too.
        candidate_contract = planning.candidate_contract
        if candidate_contract is not None:
            identity = candidate_contract.identity_metadata()
            nodes = [
                replace(
                    node,
                    metadata={
                        **dict(node.metadata),
                        **identity,
                        **candidate_contract.node_parameter_metadata(
                            node.node_id, node.skill_id
                        ),
                    },
                )
                for node in nodes
            ]

        entry_binding = planning.entry_candidate_binding
        if entry_binding is not None:
            binding_metadata = entry_binding.to_metadata()
            entry_binding_nodes = {
                "enter_bay",
                "verify_entry",
                "refine_pose",
            }
            updated_nodes = []
            for node in nodes:
                node_metadata = dict(node.metadata)
                if (
                    node.node_id in entry_binding_nodes
                    or node.skill_id == "vln.motion.entry"
                ):
                    node_metadata.update(
                        {
                            "entry_candidate_binding": binding_metadata,
                            "entry_candidate_binding_id": (
                                entry_binding.binding_id
                            ),
                            "entry_candidate_binding_feasibility_state": (
                                entry_binding.feasibility_state
                            ),
                        }
                    )
                node_inputs = node.inputs
                contract = registry.try_get(node.skill_id)
                if (
                    contract is not None
                    and contract.input_port("entry_candidate_binding") is not None
                    and node.binding("entry_candidate_binding") is None
                ):
                    node_inputs = (
                        *node_inputs,
                        InputBinding.literal(
                            "entry_candidate_binding", binding_metadata
                        ),
                    )
                updated_nodes.append(
                    replace(
                        node,
                        metadata=node_metadata,
                        inputs=node_inputs,
                    )
                )
            nodes = updated_nodes

        # -- graph ------------------------------------------------------
        node_ids = tuple(node.node_id for node in nodes)
        depended_on = {dependency for node in nodes for dependency in node.depends_on}
        entry_node_ids = tuple(item for item in node_ids if item not in depended_on)
        graph_id = "sg-" + _graph_identity_digest(
            task.task_id,
            scene.scene_id,
            nodes,
            ("completion_gate",),
            entry_node_ids,
        )

        unmet_preconditions: list[str] = []
        for node in nodes:
            contract = registry.try_get(node.skill_id)
            if contract is None:
                continue
            for requirement in contract.preconditions:
                if facts.get(requirement.code) != "SATISFIED":
                    unmet_preconditions.append(
                        f"{node.node_id}:{requirement.code}="
                        f"{facts.get(requirement.code, 'UNKNOWN')}"
                    )

        unresolved_constraints: list[str] = []
        joint_evidence = planning.joint or planning.candidate_source
        connector_evidence = (
            {} if joint_evidence is None else dict(joint_evidence.connector)
        )
        gear_transitions = int(connector_evidence.get("gear_transitions") or 0)
        reverse_segment_count = int(
            connector_evidence.get("reverse_segment_count") or 0
        )
        motion_directions = list(
            connector_evidence.get("motion_directions") or ()
        )
        reverse_contract = registry.try_get(SKILL_REVERSE_MOTION)
        reverse_verified = (
            reverse_contract is not None
            and reverse_contract.status in SkillStatus.EXECUTABLE
        )
        if reverse_segment_count > 0 or gear_transitions > 0:
            if not constraints.allow_reverse:
                unresolved_constraints.append(
                    "reverse_segments_not_permitted_by_task_constraints"
                )
            elif not reverse_verified:
                unresolved_constraints.append(
                    "reverse_gear_transition_requires_verified_skill_contract:"
                    f"{SKILL_REVERSE_MOTION} is not a verified executable "
                    "contract, so the geometrically validated gear transition "
                    "is not executable"
                )
            else:
                # A registered contract would still have to be composed into
                # the graph and pass the validator; this task must not claim
                # that from a name alone.
                unresolved_constraints.append(
                    "reverse_skill_contract_registered_but_not_composed"
                )
        elif constraints.allow_reverse:
            rationale.append(
                "reverse allowance requested; the selected route has no gear "
                "transition, so no reverse contract is required"
            )

        status = (
            CompositionStatus.READY
            if not evidence_gaps and not unmet_preconditions and not unresolved_constraints
            else CompositionStatus.PENDING_EVIDENCE
        )
        rationale.append(
            "all discovered preconditions are satisfied by the measured scene"
            if status == CompositionStatus.READY
            else "the graph is composed but held pending the reported evidence gaps"
        )

        # Identity and boundary gaps have a node that resolves/handles them
        # (binding, refinement). Only gaps with no in-graph resolution are
        # "unresolved unknowns" and block execution outright.
        blocking_gaps = tuple(
            gap
            for gap in evidence_gaps
            if gap in ("target_geometry_incomplete", "entry_direction_ambiguous")
        )

        graph = SkillGraph(
            graph_id=graph_id,
            task_id=task.task_id,
            scene_id=scene.scene_id,
            nodes=tuple(nodes),
            terminal_node_ids=("completion_gate",),
            entry_node_ids=entry_node_ids,
            metadata={
                "composition_status": status,
                "rationale": list(rationale),
                "evidence_gaps": list(evidence_gaps),
                "unmet_preconditions": list(unmet_preconditions),
                "unresolved_unknowns": list(blocking_gaps),
                "facts": dict(facts),
                "constraints": {
                    "allow_reverse": constraints.allow_reverse,
                    "prefer_kinodynamic": constraints.prefer_kinodynamic,
                    "approach_max_candidates": constraints.approach_max_candidates,
                    "approach_max_endpoints": constraints.approach_max_endpoints,
                },
                "gear_transitions": {
                    "count": gear_transitions,
                    "reverse_segment_count": reverse_segment_count,
                    "motion_directions": motion_directions,
                    "reverse_skill_contract": (
                        "MISSING"
                        if reverse_contract is None
                        else "REGISTERED_NOT_COMPOSED"
                    ),
                },
                "advisor": {
                    "used": bool(advice_selection or advice_parameters),
                    "selection": list(advice_selection),
                    "parameters": dict(advice_parameters),
                    "rejected": list(rejected_advice),
                },
                "planning_evidence": planning.to_dict(),
                "planner_infeasible": [],
                "joint_candidate_id": (
                    None
                    if planning.joint is None or not planning.joint.feasible
                    else planning.joint.candidate_id
                ),
                "candidate_contract_id": (
                    None
                    if planning.candidate_contract is None
                    else planning.candidate_contract.contract_id
                ),
                "candidate_id": (
                    None
                    if planning.candidate_contract is None
                    else planning.candidate_contract.candidate_id
                ),
                "candidate_generation_round": (
                    None
                    if planning.candidate_contract is None
                    else planning.candidate_contract.generation_round
                ),
                "candidate_geometry_sha256": (
                    None
                    if planning.candidate_contract is None
                    else planning.candidate_contract.geometry_sha256
                ),
                "candidate_provenance_sha256": (
                    None
                    if planning.candidate_contract is None
                    else planning.candidate_contract.provenance.sha256
                ),
                "candidate_contract": (
                    None
                    if planning.candidate_contract is None
                    else planning.candidate_contract.to_metadata(
                        include_geometry=False
                    )
                ),
                "entry_candidate_binding_id": (
                    None
                    if planning.entry_candidate_binding is None
                    else planning.entry_candidate_binding.binding_id
                ),
                "entry_candidate_id": (
                    None
                    if planning.entry_candidate_binding is None
                    else planning.entry_candidate_binding.candidate_id
                ),
                "entry_candidate_feasibility_state": (
                    None
                    if planning.entry_candidate_binding is None
                    else planning.entry_candidate_binding.feasibility_state
                ),
                "entry_candidate_execution_ready": (
                    None
                    if planning.entry_candidate_binding is None
                    else bool(
                        planning.entry_candidate_binding.execution_ready
                    )
                ),
                "kernel_authorization_granted": False,
            },
        )

        return CompositionResult(
            status=status,
            graph=graph,
            rationale=tuple(rationale),
            unmet_preconditions=tuple(unmet_preconditions),
            unresolved_constraints=tuple(unresolved_constraints),
            evidence_gaps=tuple(evidence_gaps),
            rejected_advice=tuple(rejected_advice),
            capability_discovery=discovery,
            facts=facts,
            context_types=context_types,
            selected_skills={node.node_id: node.skill_id for node in nodes},
            selection_trace=self._selection_trace(
                candidates_by_step, selected, facts, planning
            ),
            planning=planning.to_dict(),
        )

    # -- candidate decisions ------------------------------------------

    def _selection_trace(
        self,
        candidates_by_step: Mapping[str, Sequence[SkillContract]],
        selected: Mapping[str, Optional[SkillContract]],
        facts: Mapping[str, str],
        planning: PlanningEvidence,
    ) -> tuple[Mapping[str, Any], ...]:
        """Record why every discovered candidate was chosen or rejected."""

        trace: list[Mapping[str, Any]] = []
        for step in _PIPELINE:
            chosen = selected.get(step.node_id)
            for contract in candidates_by_step.get(step.node_id, ()):
                unmet = [
                    capability
                    for capability in contract.required_capabilities
                    if not _satisfied(facts, capability)
                ]
                verdict: Optional[PlanVerdict] = None
                if (
                    step.node_id == "plan_approach"
                    and planning.approach is not None
                    and planning.approach.planner == contract.skill_id
                ):
                    verdict = planning.approach
                elif step.node_id == "plan_connector":
                    verdict = planning.connectors.get(contract.skill_id)
                record: dict[str, Any] = {
                    "node_id": step.node_id,
                    "skill_id": contract.skill_id,
                    "version": contract.version,
                    "contract_status": contract.status,
                }
                if chosen is not None and contract.skill_id == chosen.skill_id:
                    record["decision"] = "SELECTED"
                    record["reason"] = "declared capabilities satisfied"
                else:
                    record["decision"] = "REJECTED"
                    if unmet:
                        record["reason"] = "capabilities unmet: " + ", ".join(unmet)
                    elif verdict is not None and not verdict.feasible:
                        record["reason"] = (
                            "real planner found no feasible candidate: "
                            + _verdict_summary(verdict)
                        )
                    elif (
                        step.node_id == "plan_connector"
                        and planning.connectors
                        and verdict is None
                    ):
                        record["reason"] = (
                            "no real planner verdict for this variant; only "
                            "evidence-feasible planners may be selected"
                        )
                    elif contract.status not in SkillStatus.EXECUTABLE:
                        record["reason"] = (
                            f"contract status {contract.status} has no executor"
                        )
                    else:
                        record["reason"] = "not the preferred variant for this scene"
                if verdict is not None:
                    record["planner_verdict"] = {
                        "status": verdict.status,
                        "candidate_count": verdict.candidate_count,
                        "feasible_count": verdict.feasible_count,
                        "selected_id": verdict.selected_id,
                        "blocking_reasons": list(verdict.blocking_reasons[:4]),
                    }
                trace.append(record)
        return tuple(trace)

    # -- advisor validation -------------------------------------------

    def _validate_advice(
        self,
        advice: Mapping[str, Any],
        registry: SkillRegistry,
        candidates_by_step: Mapping[str, Sequence[SkillContract]],
    ) -> tuple[dict[str, Any], list[str], list[str]]:
        problems: list[str] = []
        selection: list[str] = []
        parameters: dict[str, Any] = {}
        if advice.get("schema") != "vln.skill.plan_advice.v1":
            problems.append("advisor payload has an unknown schema")
            return parameters, selection, problems

        eligible = {
            contract.skill_id
            for contracts in candidates_by_step.values()
            for contract in contracts
        }
        sequence = advice.get("skill_sequence", ())
        if not isinstance(sequence, (list, tuple)):
            problems.append("skill_sequence must be a list")
            sequence = ()
        for item in sequence:
            if not isinstance(item, str):
                problems.append(f"skill id {item!r} is not a string")
                continue
            if registry.try_get(item) is None:
                problems.append(f"unknown skill {item!r} in advisor sequence")
                continue
            if item not in eligible:
                problems.append(
                    f"skill {item!r} is not an eligible variant for this scene"
                )
                continue
            selection.append(item)

        proposed = advice.get("parameters", {})
        if not isinstance(proposed, Mapping):
            problems.append("parameters must be an object")
            proposed = {}
        for skill_id, values in proposed.items():
            if not isinstance(skill_id, str) or skill_id not in eligible:
                problems.append(f"parameters target ineligible skill {skill_id!r}")
                continue
            if not isinstance(values, Mapping):
                problems.append(f"parameters for {skill_id!r} must be an object")
                continue
            for port, value in values.items():
                bounds = _ADVISOR_PARAMETER_BOUNDS.get(str(port))
                if bounds is None:
                    problems.append(
                        f"parameter {port!r} is not an advisor-settable parameter"
                    )
                    continue
                low, high, integer = bounds
                if type(value) is bool or type(value) not in (int, float):
                    problems.append(f"parameter {port!r} must be numeric")
                    continue
                if integer and float(value) != int(value):
                    problems.append(f"parameter {port!r} must be an integer")
                    continue
                if not low <= float(value) <= high:
                    problems.append(
                        f"parameter {port!r}={value!r} is outside [{low}, {high}]"
                    )
                    continue
                parameters[str(port)] = int(value) if integer else float(value)
        return parameters, selection, problems
