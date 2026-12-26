"""CAP-15-03-01: planner output -> autonomous skill requirement extraction.

The extractor reads the *real* output of the CAP-15 scene-derived joint planner
(:class:`~vln.carla.scene_derived_planning.SceneDerivedParkingPlan`) and states
which execution capabilities the current plan and state actually need. It does
not plan, compose a graph, call a model, move a vehicle or create a Kernel
session.

Rules that are deliberately *not* configurable:

* a capability is only ``REQUIRED_EXECUTABLE`` when the planner evidence for it
  is sufficient, the target/geometry/occupancy preconditions hold and the
  registry has an executable contract for its stage;
* the requirement order (approach -> alignment -> entry -> refinement) is a
  dependency, not a fixed task sequence: a vehicle already at the staging pose
  produces no Approach requirement, and an already-satisfied Alignment pose
  produces no Alignment requirement;
* a blocked planner stage stays blocked (``UNKNOWN``/``INFEASIBLE``/
  ``BLOCKED``/``EVIDENCE_CONFLICT``) and is never turned into a normal
  requirement;
* a re-observation requirement needs an actual observation opportunity, and a
  known evidence conflict is never "resolved" by re-observation;
* a recovery requirement needs both a real need and a registered, executable
  recovery capability.

Skill ids, ports and capability requirements are read from the existing
:class:`~vln.skills.registry.SkillRegistry`; nothing is hard-coded to a fixed
skill sequence.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.connector_assessment import (
    EVIDENCE_FRESH,
    EVIDENCE_STATIC_MEASURED,
    EVIDENCE_UNKNOWN,
    ConnectorEvidenceContext,
    JointPlanConnectorAssessment,
    assess_joint_plan,
    occupancy_assessment_inputs,
)
from vln.carla.joint_parking import VehicleStartPose
from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_KNOWN,
    STATUS_UNKNOWN,
)
from vln.carla.scene_derived_planning import (
    INPUT_READY,
    STATUS_BLOCKED,
    STATUS_CANDIDATES_ONLY,
    STATUS_CONNECTOR_GEOMETRIC_ONLY,
    STATUS_ENTRY_REJECTED,
    STATUS_EVIDENCE_PENDING,
    STATUS_NO_CANDIDATES,
    STATUS_PRODUCTION_EXECUTABLE,
    SceneDerivedParkingPlan,
    SceneDerivedPlanningInput,
)
from vln.carla.scene_target_geometry import (
    SLOT_GEOMETRY_MEASURED,
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_OCCUPIED,
    SLOT_OCCUPANCY_UNKNOWN,
)
from vln.carla.target_entry_geometry import GEOMETRY_STATUS_PRODUCTION

from .contract import SkillContract, SkillMode, SkillStatus
from .registry import SkillRegistry

__all__ = [
    "CAPABILITY_ALIGNMENT",
    "CAPABILITY_APPROACH",
    "CAPABILITY_ENTRY",
    "CAPABILITY_POSE_REFINEMENT",
    "CAPABILITY_RECOVERY",
    "CAPABILITY_REOBSERVATION",
    "PlannerRequirementEvidence",
    "RequirementBlockingState",
    "RequirementExtraction",
    "RequirementExtractionStatus",
    "RequirementStatus",
    "SkillRequirement",
    "assess_complete_route_feasibility",
    "extract_skill_requirements",
]

CAPABILITY_APPROACH = "APPROACH"
CAPABILITY_ALIGNMENT = "ALIGNMENT"
CAPABILITY_ENTRY = "ENTRY"
CAPABILITY_POSE_REFINEMENT = "POSE_REFINEMENT"
CAPABILITY_REOBSERVATION = "REOBSERVATION"
CAPABILITY_RECOVERY = "RECOVERY"

CAPABILITIES = (
    CAPABILITY_APPROACH,
    CAPABILITY_ALIGNMENT,
    CAPABILITY_ENTRY,
    CAPABILITY_POSE_REFINEMENT,
    CAPABILITY_REOBSERVATION,
    CAPABILITY_RECOVERY,
)

_REQUIRED_STAGE = {
    CAPABILITY_APPROACH: "approach",
    CAPABILITY_ALIGNMENT: "alignment",
    CAPABILITY_ENTRY: "entry",
    CAPABILITY_POSE_REFINEMENT: "refinement",
    CAPABILITY_REOBSERVATION: "observation",
}

_DIRECTIONAL_FEASIBLE = "FEASIBLE_CANDIDATE"
_RECOVERY_SINK_STAGES = frozenset({"recovery", "observation", "planning"})
_EPS = 1e-9
_NORMAL_TOLERANCE_M = 0.25
_NORMAL_HEADING_TOLERANCE_DEG = 5.0
_NORMAL_BOUNDARY_MARGIN_M = 0.05


class RequirementStatus:
    """Whether one capability is needed, and if it can be executed now."""

    REQUIRED_EXECUTABLE = "REQUIRED_EXECUTABLE"
    REQUIRED_BLOCKED = "REQUIRED_BLOCKED"
    NOT_REQUIRED = "NOT_REQUIRED"

    ALL = frozenset({REQUIRED_EXECUTABLE, REQUIRED_BLOCKED, NOT_REQUIRED})


class RequirementBlockingState:
    """The planner/evidence state that blocks a requirement.

    These are the existing fail-closed vocabulary values; no new "soft" state
    is invented and nothing here is a success value.
    """

    UNKNOWN = "UNKNOWN"
    BLOCKED = "BLOCKED"
    INFEASIBLE = "INFEASIBLE"
    SAFE_STOP = "SAFE_STOP"
    EVIDENCE_CONFLICT = "EVIDENCE_CONFLICT"

    ALL = frozenset({UNKNOWN, BLOCKED, INFEASIBLE, SAFE_STOP, EVIDENCE_CONFLICT})


class RequirementExtractionStatus:
    """Overall extraction outcome; never an execution or parking claim."""

    READY = "REQUIREMENTS_READY"
    RECOVERY_REQUIRED = "RECOVERY_REQUIRED"
    EVIDENCE_PENDING = "EVIDENCE_PENDING"
    BLOCKED = "BLOCKED"
    INFEASIBLE = "INFEASIBLE"

    ALL = frozenset({READY, RECOVERY_REQUIRED, EVIDENCE_PENDING, BLOCKED, INFEASIBLE})


@dataclass(frozen=True)
class PlannerRequirementEvidence:
    """Runtime evidence that is not part of the planner output.

    Every field defaults to the fail-closed value: no observation opportunity,
    no recovery path, no measured final pose and no task-level refinement
    demand. A caller that has a real measurement supplies it explicitly.
    """

    observation_opportunity: bool = False
    observation_source: str = ""
    recovery_path_available: bool = False
    recovery_skill_id: Optional[str] = None
    recovery_action: Optional[str] = None
    recovery_source: str = ""
    evidence_conflicts: tuple[str, ...] = ()
    failed_stage: Optional[str] = None
    require_refinement: bool = False
    final_pose_error_m: Optional[float] = None
    final_heading_error_deg: Optional[float] = None
    final_boundary_margin_m: Optional[float] = None
    final_pose_source: str = ""
    final_tolerance_m: float = _NORMAL_TOLERANCE_M
    final_heading_tolerance_deg: float = _NORMAL_HEADING_TOLERANCE_DEG
    final_boundary_tolerance_m: float = _NORMAL_BOUNDARY_MARGIN_M

    def __post_init__(self) -> None:
        if type(self.observation_opportunity) is not bool:
            raise ValueError("observation_opportunity must be a bool")
        if type(self.recovery_path_available) is not bool:
            raise ValueError("recovery_path_available must be a bool")
        if type(self.require_refinement) is not bool:
            raise ValueError("require_refinement must be a bool")
        for name in (
            "final_pose_error_m",
            "final_heading_error_deg",
            "final_boundary_margin_m",
        ):
            value = getattr(self, name)
            if value is not None and (
                type(value) not in (int, float)
                or not math.isfinite(float(value))
                or float(value) < 0.0
            ):
                raise ValueError(f"{name} must be a finite non-negative number")
        for name in (
            "final_tolerance_m",
            "final_heading_tolerance_deg",
            "final_boundary_tolerance_m",
        ):
            value = getattr(self, name)
            if (
                type(value) not in (int, float)
                or not math.isfinite(float(value))
                or float(value) < 0.0
            ):
                raise ValueError(f"{name} must be a finite non-negative number")
        for name in ("evidence_conflicts",):
            value = getattr(self, name)
            if type(value) is not tuple or any(
                type(item) is not str or not item.strip() for item in value
            ):
                raise ValueError(f"{name} must be a tuple of non-blank strings")
        if self.recovery_skill_id is not None and (
            type(self.recovery_skill_id) is not str
            or not self.recovery_skill_id.strip()
        ):
            raise ValueError("recovery_skill_id must be a non-blank string or None")

    def to_metadata(self) -> dict:
        return {
            "observation_opportunity": self.observation_opportunity,
            "observation_source": self.observation_source,
            "recovery_path_available": self.recovery_path_available,
            "recovery_skill_id": self.recovery_skill_id,
            "recovery_action": self.recovery_action,
            "recovery_source": self.recovery_source,
            "evidence_conflicts": list(self.evidence_conflicts),
            "failed_stage": self.failed_stage,
            "require_refinement": self.require_refinement,
            "final_pose_error_m": self.final_pose_error_m,
            "final_heading_error_deg": self.final_heading_error_deg,
            "final_boundary_margin_m": self.final_boundary_margin_m,
            "final_pose_source": self.final_pose_source,
            "final_tolerance_m": self.final_tolerance_m,
            "final_heading_tolerance_deg": self.final_heading_tolerance_deg,
            "final_boundary_tolerance_m": self.final_boundary_tolerance_m,
        }


@dataclass(frozen=True)
class SkillRequirement:
    """One required execution capability with its real evidence and order."""

    requirement_id: str
    capability: str
    stage: str
    status: str
    source_planner_candidate_id: Optional[str]
    target_identity: Mapping[str, str]
    skill_id: Optional[str] = None
    skill_version: Optional[str] = None
    candidate_skill_ids: tuple[str, ...] = ()
    required_input: tuple[str, ...] = ()
    expected_output: tuple[str, ...] = ()
    preconditions: tuple[str, ...] = ()
    postconditions: tuple[str, ...] = ()
    geometric_constraints: Mapping[str, Any] = field(default_factory=dict)
    occupancy_evidence_requirements: Mapping[str, Any] = field(
        default_factory=dict
    )
    execution_constraints: Mapping[str, Any] = field(default_factory=dict)
    dependencies: tuple[str, ...] = ()
    evidence_provenance: Mapping[str, Any] = field(default_factory=dict)
    blocking_state: Optional[str] = None
    unresolved_reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.capability not in CAPABILITIES:
            raise ValueError(f"unknown capability {self.capability!r}")
        if self.status not in RequirementStatus.ALL:
            raise ValueError(f"unknown requirement status {self.status!r}")
        if not self.requirement_id.strip():
            raise ValueError("requirement_id must be non-blank")
        if self.status == RequirementStatus.REQUIRED_EXECUTABLE and not self.skill_id:
            raise ValueError("an executable requirement needs a skill_id")
        if self.status == RequirementStatus.REQUIRED_BLOCKED:
            if self.blocking_state not in RequirementBlockingState.ALL:
                raise ValueError("a blocked requirement needs a blocking state")
            if not self.unresolved_reasons:
                raise ValueError("a blocked requirement needs unresolved reasons")
        if self.status == RequirementStatus.NOT_REQUIRED:
            if self.blocking_state is not None or self.unresolved_reasons:
                raise ValueError("a not-required capability carries no blockers")

    @property
    def executable(self) -> bool:
        return self.status == RequirementStatus.REQUIRED_EXECUTABLE

    @property
    def required(self) -> bool:
        return self.status != RequirementStatus.NOT_REQUIRED

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.requirement.v1",
            "requirement_id": self.requirement_id,
            "capability": self.capability,
            "stage": self.stage,
            "status": self.status,
            "source_planner_candidate_id": self.source_planner_candidate_id,
            "target_identity": dict(self.target_identity),
            "skill_id": self.skill_id,
            "skill_version": self.skill_version,
            "candidate_skill_ids": list(self.candidate_skill_ids),
            "required_input": list(self.required_input),
            "expected_output": list(self.expected_output),
            "preconditions": list(self.preconditions),
            "postconditions": list(self.postconditions),
            "geometric_constraints": dict(self.geometric_constraints),
            "occupancy_evidence_requirements": dict(
                self.occupancy_evidence_requirements
            ),
            "execution_constraints": dict(self.execution_constraints),
            "dependencies": list(self.dependencies),
            "evidence_provenance": dict(self.evidence_provenance),
            "blocking_state": self.blocking_state,
            "unresolved_reasons": list(self.unresolved_reasons),
        }


@dataclass(frozen=True)
class RequirementExtraction:
    """The extracted requirement set and its planner provenance."""

    status: str
    task_id: str
    scene_id: str
    target_identity: Mapping[str, str]
    requirements: tuple[SkillRequirement, ...]
    dependencies: tuple[tuple[str, str], ...]
    source_plan_status: str
    source_plan_digest: str
    unresolved_reasons: tuple[str, ...] = ()
    evidence: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.status not in RequirementExtractionStatus.ALL:
            raise ValueError(f"unknown extraction status {self.status!r}")
        if not self.scene_id.strip():
            raise ValueError("scene_id must be non-blank")
        known = {item.requirement_id for item in self.requirements}
        if len(known) != len(self.requirements):
            raise ValueError("requirement ids must be unique")
        for before, after in self.dependencies:
            if before not in known or after not in known:
                raise ValueError(
                    f"dependency {before!r}->{after!r} names an unknown requirement"
                )
            if before == after:
                raise ValueError("a requirement cannot depend on itself")
        # The dependency graph must stay a DAG; a cycle is a composition bug.
        indegree = {item: 0 for item in known}
        dependents: dict[str, list[str]] = {item: [] for item in known}
        for before, after in self.dependencies:
            indegree[after] += 1
            dependents[before].append(after)
        ready = [item for item, count in indegree.items() if count == 0]
        visited = 0
        while ready:
            current = ready.pop()
            visited += 1
            for dependent in dependents[current]:
                indegree[dependent] -= 1
                if indegree[dependent] == 0:
                    ready.append(dependent)
        if visited != len(known):
            raise ValueError("requirement dependencies contain a cycle")

    def requirement(self, capability: str) -> SkillRequirement:
        for item in self.requirements:
            if item.capability == capability:
                return item
        raise KeyError(capability)

    @property
    def executable_requirements(self) -> tuple[SkillRequirement, ...]:
        return tuple(item for item in self.requirements if item.executable)

    @property
    def blocked_requirements(self) -> tuple[SkillRequirement, ...]:
        return tuple(
            item
            for item in self.requirements
            if item.status == RequirementStatus.REQUIRED_BLOCKED
        )

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.requirement_extraction.v1",
            "status": self.status,
            "task_id": self.task_id,
            "scene_id": self.scene_id,
            "target_identity": dict(self.target_identity),
            "source_plan_status": self.source_plan_status,
            "source_plan_digest": self.source_plan_digest,
            "requirements": [item.to_metadata() for item in self.requirements],
            "dependencies": [list(item) for item in self.dependencies],
            "unresolved_reasons": list(self.unresolved_reasons),
            "evidence": dict(self.evidence),
        }


# --------------------------------------------------------------------------- #
# Pose / occupancy helpers
# --------------------------------------------------------------------------- #


def _wrap(angle: float) -> float:
    return math.remainder(angle, 2.0 * math.pi)


def _pose_occupancy(
    planning_input: SceneDerivedPlanningInput,
    x: float,
    y: float,
    yaw_rad: float,
) -> str:
    inputs = planning_input.inputs
    if inputs is None:
        return "UNAVAILABLE"
    proxy = SimpleNamespace(
        cells=inputs.cells,
        w6=SimpleNamespace(footprint=inputs.w6.footprint),
    )
    cells = intersected_cells(proxy, x, y, yaw_rad)
    if cells is None:
        return "OUTSIDE"
    if any(status == STATUS_KNOWN for _ix, _iy, status in cells):
        return "OCCUPIED"
    if any(status == STATUS_UNKNOWN for _ix, _iy, status in cells):
        return "UNKNOWN"
    return "CLEAR"


def _pose_offsets(
    pose: VehicleStartPose, x: float, y: float, yaw_rad: float
) -> tuple[float, float, float]:
    dx = pose.x - x
    dy = pose.y - y
    cos_yaw = math.cos(yaw_rad)
    sin_yaw = math.sin(yaw_rad)
    longitudinal = dx * cos_yaw + dy * sin_yaw
    lateral = -dx * sin_yaw + dy * cos_yaw
    heading = _wrap(pose.yaw_rad - yaw_rad)
    return (longitudinal, lateral, heading)


def _staging_satisfied(
    pose: VehicleStartPose,
    staging_pose: Mapping[str, Any],
    tolerances: Any,
) -> tuple[bool, dict]:
    x = float(staging_pose.get("x", float("nan")))
    y = float(staging_pose.get("y", float("nan")))
    yaw = float(staging_pose.get("yaw_rad", float("nan")))
    if not all(math.isfinite(value) for value in (x, y, yaw)):
        return False, {"reason": "staging_pose_incomplete"}
    longitudinal, lateral, heading = _pose_offsets(pose, x, y, yaw)
    ok = (
        abs(lateral) <= tolerances.lateral_m + _EPS
        and abs(longitudinal) <= tolerances.longitudinal_m + _EPS
        and abs(math.degrees(heading)) <= tolerances.heading_deg + _EPS
    )
    return ok, {
        "staging_pose": {
            "x": round(x, 6),
            "y": round(y, 6),
            "yaw_rad": round(yaw, 9),
        },
        "longitudinal_error_m": round(longitudinal, 6),
        "lateral_error_m": round(lateral, 6),
        "heading_error_deg": round(math.degrees(heading), 6),
        "tolerances": {
            "lateral_m": tolerances.lateral_m,
            "longitudinal_m": tolerances.longitudinal_m,
            "heading_deg": tolerances.heading_deg,
        },
    }


def _alignment_satisfied(
    planning_input: SceneDerivedPlanningInput,
    pose: VehicleStartPose,
) -> tuple[bool, dict]:
    target = planning_input.alignment_target
    if target is None:
        return False, {"reason": "alignment_target_unavailable"}
    inside = (
        float(target.region_x_min) - _EPS
        <= pose.x
        <= float(target.region_x_max) + _EPS
        and float(target.region_y_min) - _EPS
        <= pose.y
        <= float(target.region_y_max) + _EPS
    )
    heading = _wrap(pose.yaw_rad - float(target.reference_heading_rad))
    heading_ok = abs(math.degrees(heading)) <= target.tolerances.heading_deg + _EPS
    occupancy = _pose_occupancy(planning_input, pose.x, pose.y, pose.yaw_rad)
    ok = bool(inside and heading_ok and occupancy == "CLEAR")
    return ok, {
        "reference_xy_m": [
            round(float(target.reference_xy[0]), 6),
            round(float(target.reference_xy[1]), 6),
        ],
        "region_m": [
            float(target.region_x_min),
            float(target.region_x_max),
            float(target.region_y_min),
            float(target.region_y_max),
        ],
        "heading_error_deg": round(math.degrees(heading), 6),
        "inside_region": inside,
        "heading_within_tolerance": heading_ok,
        "pose_occupancy": occupancy,
    }


def _occupancy_gaps(
    planning_input: SceneDerivedPlanningInput,
    selected: Any,
) -> tuple[dict[str, str], ...]:
    gaps: list[dict[str, str]] = []
    slot = planning_input.slot
    if slot is not None and slot.occupancy_status == SLOT_OCCUPANCY_UNKNOWN:
        gaps.append(
            {
                "code": "slot_occupancy_unknown",
                "kind": "unknown",
                "source": "DerivedSlot.occupancy_status",
            }
        )
    for region in planning_input.directional_regions:
        if region.unknown_occupancy:
            gaps.append(
                {
                    "code": f"directional_unknown_occupancy:{region.direction_id}",
                    "kind": "unknown",
                    "source": "DirectionalUsableRegion.unknown_occupancy",
                }
            )
        if region.outside_coverage:
            gaps.append(
                {
                    "code": f"directional_outside_coverage:{region.direction_id}",
                    "kind": "outside",
                    "source": "DirectionalUsableRegion.outside_coverage",
                }
            )
    if selected is not None:
        stage = dict(selected.stage_evidence or {})
        if stage.get("connector_unknown_occupancy"):
            gaps.append(
                {
                    "code": "connector_unknown_occupancy",
                    "kind": "unknown",
                    "source": "JointParkingCandidate.stage_evidence",
                }
            )
    return tuple(gaps)


# --------------------------------------------------------------------------- #
# Skill lookup (registry-driven)
# --------------------------------------------------------------------------- #


def _skill_binding(
    registry: SkillRegistry,
    *,
    stage: Optional[str],
    skill_id: Optional[str] = None,
    context_hint: Optional[str] = None,
) -> tuple[Optional[SkillContract], tuple[SkillContract, ...], tuple[str, ...]]:
    """Find the contract that can serve a stage; never guess a skill id."""

    if skill_id is not None:
        contract = registry.try_get(skill_id)
        if contract is None:
            return None, (), (f"SKILL_NOT_REGISTERED:{skill_id}",)
        candidates = (contract,)
    elif stage is not None:
        candidates = tuple(
            registry.get(item)
            for item in registry.skill_ids
            if registry.get(item).existing_stage == stage
        )
        if not candidates:
            return None, (), (f"NO_REGISTERED_SKILL_FOR_STAGE:{stage}",)
    else:
        return None, (), ("SKILL_STAGE_UNDEFINED",)

    executable = tuple(
        item for item in candidates if item.status in SkillStatus.EXECUTABLE
    )
    if not executable:
        return (
            None,
            candidates,
            tuple(
                f"SKILL_NOT_EXECUTABLE:{item.skill_id}:{item.status}"
                for item in candidates
            ),
        )
    if context_hint is not None:
        hinted = tuple(
            item
            for item in executable
            if context_hint
            in " ".join(
                str(path)
                for path in (item.metadata.get("context_bindings") or {}).values()
            )
        )
        if hinted:
            executable = hinted
    selected = executable[0]
    reasons: tuple[str, ...] = ()
    if len(executable) > 1:
        reasons = (
            f"MULTIPLE_EXECUTABLE_SKILLS:"
            f"{','.join(item.skill_id for item in executable)}",
        )
    return selected, candidates, reasons


def _contract_inputs(contract: Optional[SkillContract]) -> tuple[str, ...]:
    if contract is None:
        return ()
    bindings = dict(contract.metadata.get("context_bindings") or {})
    return tuple(
        f"{port.name}<-{bindings.get(port.name, port.name)}"
        for port in contract.input_schema
    )


def _contract_outputs(contract: Optional[SkillContract]) -> tuple[str, ...]:
    if contract is None:
        return ()
    return tuple(port.name for port in contract.output_schema)


# --------------------------------------------------------------------------- #
# Requirement construction
# --------------------------------------------------------------------------- #


def _requirement_id(capability: str, candidate_id: Optional[str], bay_id: str) -> str:
    anchor = candidate_id or bay_id or "unknown-target"
    return f"req:{capability.lower()}:{anchor}"


def _make_requirement(
    *,
    capability: str,
    plan: SceneDerivedParkingPlan,
    evidence: PlannerRequirementEvidence,
    contract: Optional[SkillContract],
    candidate_skills: Sequence[SkillContract],
    status: str,
    blocking_state: Optional[str],
    reasons: Sequence[str],
    dependencies: Sequence[str],
    geometric_constraints: Mapping[str, Any],
    occupancy_requirements: Mapping[str, Any],
    planner_candidate_id: Optional[str],
) -> SkillRequirement:
    planning_input = plan.planning_input
    stage = _REQUIRED_STAGE.get(capability, "recovery")
    identity = {
        "scene_id": planning_input.scene_id,
        "bay_id": planning_input.bay_id,
        "slot_node_id": planning_input.slot_node_id,
        "target_id": (
            ""
            if planning_input.alignment_target is None
            else str(planning_input.alignment_target.target_id)
        ),
    }
    preconditions = ()
    postconditions = ()
    if contract is not None:
        preconditions = tuple(item.code for item in contract.preconditions)
        postconditions = tuple(item.code for item in contract.postconditions)
    execution_constraints = {
        "execution_mode": None if contract is None else contract.execution_mode,
        "stage": stage,
        "kernel_capability": None if contract is None else contract.kernel_capability,
        "requires_kernel_authorization": bool(
            contract is not None and contract.execution_mode == SkillMode.MOTION
        ),
        "vehicle_stopped_required": capability
        in (
            CAPABILITY_APPROACH,
            CAPABILITY_ALIGNMENT,
            CAPABILITY_ENTRY,
            CAPABILITY_POSE_REFINEMENT,
        ),
    }
    provenance = {
        "source": "vln.carla.scene_derived_planning:plan_scene_derived_parking",
        "plan_status": plan.status,
        "joint_plan_status": (
            None
            if plan.joint_plan is None
            else plan.joint_plan.status
        ),
        "planner_candidate_id": planner_candidate_id,
        "planning_input_status": planning_input.status,
        "planning_input_production_ready": planning_input.production_ready,
        "production_blockers": list(planning_input.production_blockers),
        "live_geometry_provenance": dict(
            planning_input.evidence.get("live_geometry_provenance") or {}
        ),
        "evidence_source": dict(evidence.to_metadata()),
    }
    return SkillRequirement(
        requirement_id=_requirement_id(
            capability, planner_candidate_id, planning_input.bay_id
        ),
        capability=capability,
        stage=stage,
        status=status,
        source_planner_candidate_id=planner_candidate_id,
        target_identity=identity,
        skill_id=None if contract is None else contract.skill_id,
        skill_version=None if contract is None else contract.version,
        candidate_skill_ids=tuple(item.skill_id for item in candidate_skills),
        required_input=_contract_inputs(contract),
        expected_output=_contract_outputs(contract),
        preconditions=preconditions,
        postconditions=postconditions,
        geometric_constraints=dict(geometric_constraints),
        occupancy_evidence_requirements=dict(occupancy_requirements),
        execution_constraints=execution_constraints,
        dependencies=tuple(dependencies),
        evidence_provenance=provenance,
        blocking_state=blocking_state,
        unresolved_reasons=tuple(reasons),
    )


def _plan_blocking_state(plan: SceneDerivedParkingPlan) -> str:
    if plan.status == STATUS_BLOCKED:
        return RequirementBlockingState.BLOCKED
    if plan.status in (
        STATUS_NO_CANDIDATES,
        STATUS_CANDIDATES_ONLY,
        STATUS_CONNECTOR_GEOMETRIC_ONLY,
        STATUS_ENTRY_REJECTED,
    ):
        return RequirementBlockingState.INFEASIBLE
    if plan.status == STATUS_EVIDENCE_PENDING:
        return RequirementBlockingState.UNKNOWN
    if plan.status == STATUS_PRODUCTION_EXECUTABLE:
        return RequirementBlockingState.UNKNOWN
    return RequirementBlockingState.UNKNOWN


#: A plan's route evidence is produced for one measured start pose. A caller
#: that asks about a different current pose has no route proof for that pose.
ROUTE_START_POSITION_TOLERANCE_M = 0.05
ROUTE_START_HEADING_TOLERANCE_DEG = 2.0


def _wrap_degrees(value: float) -> float:
    return (float(value) + 180.0) % 360.0 - 180.0


def _route_feasibility_assessment(
    joint_plan: Any,
    selected: Any,
    current_pose: VehicleStartPose,
    *,
    scene_id: str,
    bay_id: str,
) -> tuple[bool, Optional[str], tuple[str, ...]]:
    """Whether the joint planner proved the *complete* Ego-to-staging route.

    This is deliberately stricter than local endpoint geometry. The joint
    candidate already stores the production connector sweep, unknown/outside
    coverage counts, Alignment continuity/reachability and Entry audit. Only a
    candidate whose evidence covers all of them is ROUTE_FEASIBLE; an unknown
    cell or a stale start pose stays UNKNOWN/blocked instead of being read as
    clear.
    """

    if selected is None:
        return False, RequirementBlockingState.UNKNOWN, (
            "NO_SELECTED_JOINT_CANDIDATE",
        )
    if joint_plan is not None:
        if str(joint_plan.scene_id) != str(scene_id):
            return False, RequirementBlockingState.BLOCKED, (
                "ROUTE_EVIDENCE_SCENE_MISMATCH",)
        if str(joint_plan.target_id) != str(bay_id):
            return False, RequirementBlockingState.BLOCKED, (
                "ROUTE_EVIDENCE_TARGET_MISMATCH",)
    stage = dict(getattr(selected, "stage_evidence", None) or {})
    if not stage:
        return False, RequirementBlockingState.UNKNOWN, (
            "ROUTE_EVIDENCE_UNAVAILABLE",
        )

    start = getattr(selected, "start_pose", None)
    if not isinstance(start, Mapping):
        return False, RequirementBlockingState.UNKNOWN, (
            "ROUTE_START_POSE_UNAVAILABLE",
        )
    try:
        start_x = float(start["x"])
        start_y = float(start["y"])
        start_yaw = float(start["yaw_rad"])
    except (KeyError, TypeError, ValueError):
        return False, RequirementBlockingState.UNKNOWN, (
            "ROUTE_START_POSE_INVALID",
        )
    position_error = math.hypot(
        current_pose.x - start_x, current_pose.y - start_y
    )
    heading_error = abs(
        _wrap_degrees(
            math.degrees(current_pose.yaw_rad - start_yaw)
        )
    )
    if (
        position_error > ROUTE_START_POSITION_TOLERANCE_M
        or heading_error > ROUTE_START_HEADING_TOLERANCE_DEG
    ):
        return False, RequirementBlockingState.UNKNOWN, (
            "ROUTE_EVIDENCE_STALE_FOR_CURRENT_POSE:"
            f"position={position_error:.3f}m,heading={heading_error:.3f}deg",
        )

    connector = getattr(selected, "connector", None)
    path = None if not isinstance(connector, Mapping) else connector.get("path")
    if not path:
        return False, RequirementBlockingState.UNKNOWN, (
            "ROUTE_SWEPT_PATH_UNAVAILABLE",
        )

    unknown_pose_count = int(stage.get("connector_unknown_pose_count") or 0)
    outside_pose_count = int(
        stage.get("connector_outside_coverage_pose_count") or 0
    )
    if (
        bool(stage.get("connector_unknown_occupancy"))
        or unknown_pose_count
        or outside_pose_count
    ):
        return False, RequirementBlockingState.UNKNOWN, (
            "ROUTE_CLEARANCE_UNKNOWN:"
            f"unknown_pose_count={unknown_pose_count},"
            f"outside_coverage_pose_count={outside_pose_count}",
        )

    if not bool(getattr(selected, "feasible", False)):
        return False, RequirementBlockingState.INFEASIBLE, (
            "JOINT_CANDIDATE_NOT_FEASIBLE",
        )
    if stage.get("connector_geometry_ok") is not True:
        return False, RequirementBlockingState.INFEASIBLE, (
            "ROUTE_CONNECTOR_GEOMETRY_NOT_OK",
        )
    if stage.get("alignment_continuity_ok") is not True:
        return False, RequirementBlockingState.INFEASIBLE, (
            "ROUTE_ALIGNMENT_CONTINUITY_NOT_OK",
        )
    if stage.get("alignment_reachability_ok") is not True:
        return False, RequirementBlockingState.INFEASIBLE, (
            "ROUTE_ALIGNMENT_REACHABILITY_NOT_OK",
        )
    entry_ok = stage.get("entry_ok")
    if entry_ok is None:
        return False, RequirementBlockingState.UNKNOWN, (
            "ROUTE_ENTRY_EVIDENCE_PENDING",
        )
    if entry_ok is not True:
        return False, RequirementBlockingState.INFEASIBLE, (
            "ROUTE_ENTRY_REJECTED",
        )
    if stage.get("evidence_sufficient") is not True:
        return False, RequirementBlockingState.UNKNOWN, (
            "ROUTE_EVIDENCE_INSUFFICIENT",
        )
    return True, None, ()


#: The occupancy capture is part of the same planning observation.  A capture
#: older than this is reported as stale by the connector assessment; it is not
#: silently treated as current.
DEFAULT_OCCUPANCY_MAX_AGE_S = 300.0


def _connector_assessment_for_plan(
    plan: Any,
    *,
    scene_evidence: Optional[ConnectorEvidenceContext] = None,
    now_utc: Optional["datetime"] = None,
) -> Optional[JointPlanConnectorAssessment]:
    """Build the connector assessment from the evidence the plan carries."""

    joint_plan = getattr(plan, "joint_plan", None)
    if joint_plan is None:
        return None
    planning_input = getattr(plan, "planning_input", None)
    inputs = None
    evidence = scene_evidence
    identity: dict[str, Any] = {}
    if planning_input is not None:
        inputs = getattr(planning_input, "inputs", None)
        identity = {
            "bay_id": planning_input.bay_id,
            "slot_node_id": planning_input.slot_node_id,
        }
        if evidence is None:
            provenance = dict(
                (getattr(planning_input, "evidence", {}) or {}).get(
                    "live_geometry_provenance", {}
                )
                or {}
            )
            evidence = ConnectorEvidenceContext(
                scene_id=planning_input.scene_id,
                observation_id=str(
                    provenance.get("observation_id")
                    or provenance.get("source_run_id")
                    or f"{planning_input.scene_id}:planning-input"
                ),
                frame=(
                    None
                    if provenance.get("frame") is None
                    else int(provenance["frame"])
                ),
                captured_at_utc=provenance.get("captured_at_utc"),
                source="vln.carla.scene_derived_planning live geometry",
                freshness=(
                    EVIDENCE_STATIC_MEASURED
                    if provenance.get("captured_at_utc") is None
                    else None
                ),
                max_age_s=DEFAULT_OCCUPANCY_MAX_AGE_S,
                now_utc=now_utc,
                target_identity=identity,
                target_verified_boundary=bool(
                    getattr(
                        getattr(planning_input, "bay", None),
                        "verified_boundary",
                        False,
                    )
                ),
            )
    if inputs is None:
        occupancy = getattr(plan, "occupancy", None)
        target = getattr(plan, "target", None)
        footprint = getattr(
            getattr(target, "alignment_target", None), "footprint", None
        )
        if occupancy is not None and footprint is not None:
            inputs = occupancy_assessment_inputs(occupancy, footprint)
            if evidence is None:
                evidence = ConnectorEvidenceContext(
                    scene_id=str(getattr(occupancy, "scene_id", "")),
                    observation_id=str(
                        getattr(occupancy, "source_run_id", "")
                        or f"{getattr(occupancy, 'scene_id', '')}:occupancy"
                    ),
                    frame=getattr(occupancy, "frame_after", None),
                    captured_at_utc=getattr(occupancy, "captured_at_utc", None),
                    source=str(
                        getattr(occupancy, "source", "")
                        or "vln.carla.scene_adaptive_planning occupancy"
                    ),
                    freshness=(
                        EVIDENCE_FRESH
                        if getattr(occupancy, "captured_at_utc", None)
                        else EVIDENCE_UNKNOWN
                    ),
                    target_identity=identity,
                )
    return assess_joint_plan(
        joint_plan,
        inputs=inputs,
        evidence=evidence,
        target_identity=identity,
        generation_round=getattr(plan, "generation_round", None),
    )


def assess_complete_route_feasibility(
    plan: SceneDerivedParkingPlan,
    *,
    current_pose: Optional[VehicleStartPose] = None,
    now_utc: Optional["datetime"] = None,
    max_start_age_s: Optional[float] = None,
    scene_evidence: Optional[ConnectorEvidenceContext] = None,
    connector_assessment: Optional[JointPlanConnectorAssessment] = None,
) -> dict:
    """Public route-level assessment used by planning readiness reports.

    It consumes the same joint candidate evidence as requirement extraction;
    it does not plan a second route and never returns True from local Entry
    geometry alone.
    """

    # Accept the production SceneDerivedParkingPlan and the pose-conditioned
    # plan wrapper used by the regeneration path; both expose the same joint
    # candidate evidence and a measured start pose.
    planning_input = getattr(plan, "planning_input", None)
    joint_plan = getattr(plan, "joint_plan", None)
    if planning_input is not None:
        planning_start = planning_input.start
        scene_id = str(planning_input.scene_id)
        bay_id = str(planning_input.bay_id)
    else:
        planning_start = getattr(plan, "start", None)
        if planning_start is None:
            planning_start = getattr(plan, "start_pose", None)
        scene_id = str(
            getattr(plan, "scene_id", None)
            or (getattr(plan, "scene_metadata", {}) or {}).get("scene_id")
            or ""
        )
        target = getattr(plan, "target", None)
        bay_id = str(
            (None if target is None else getattr(target, "bay_id", None))
            or (None if target is None else getattr(target, "target_id", None))
            or getattr(plan, "target_id", None)
            or ""
        )
    if planning_start is None:
        raise TypeError("plan exposes neither planning_input.start nor start")
    pose = planning_start
    if current_pose is not None:
        if not isinstance(current_pose, VehicleStartPose):
            raise TypeError("current_pose must be a VehicleStartPose")
        pose = current_pose
    selected = None if joint_plan is None else joint_plan.selected
    assessment = connector_assessment
    if assessment is None:
        assessment = _connector_assessment_for_plan(
            plan, scene_evidence=scene_evidence, now_utc=now_utc
        )
    assessment_metadata = (
        None if assessment is None else assessment.to_metadata()
    )
    age = (
        None
        if max_start_age_s is None
        else float(pose.age_seconds(now_utc))
    )
    if max_start_age_s is not None and age is not None and age > float(max_start_age_s):
        reasons = (f"ROUTE_EVIDENCE_STALE_AGE:{age:.3f}s",)
        if assessment is not None and assessment.route_state:
            reasons = (
                *reasons,
                f"CONNECTOR_ROUTE_STATE:{assessment.route_state}",
            )
        return {
            "ok": False,
            "state": RequirementBlockingState.UNKNOWN,
            "reasons": reasons,
            "selected_candidate_id": (
                None if selected is None else selected.candidate_id
            ),
            "start_pose_age_s": age,
            "connector_assessment": assessment_metadata,
            "connector_route_state": (
                None if assessment is None else assessment.route_state
            ),
        }
    ok, state, reasons = _route_feasibility_assessment(
        joint_plan,
        selected,
        pose,
        scene_id=scene_id,
        bay_id=bay_id,
    )
    route_reasons = list(reasons)
    if assessment is not None:
        if selected is not None and not assessment.selected_observed_clear:
            route_reasons.append(
                f"CONNECTOR_ROUTE_STATE:{assessment.route_state}"
            )
            route_reasons.extend(
                f"CONNECTOR_REQUIRED_EVIDENCE:{item}"
                for item in assessment.required_evidence
            )
        elif selected is None and assessment.route_state != "NO_CANDIDATES":
            route_reasons.append(
                f"CONNECTOR_ROUTE_STATE:{assessment.route_state}"
            )
    reasons = tuple(dict.fromkeys(route_reasons))
    return {
        "ok": bool(ok),
        "state": state,
        "reasons": tuple(reasons),
        "selected_candidate_id": (
            None if selected is None else selected.candidate_id
        ),
        "joint_plan_status": (
            None if joint_plan is None else joint_plan.status
        ),
        "start_pose_age_s": age,
        "start_pose_matches_planned": bool(
            abs(pose.x - planning_start.x) <= ROUTE_START_POSITION_TOLERANCE_M
            and abs(pose.y - planning_start.y) <= ROUTE_START_POSITION_TOLERANCE_M
        ),
        "stage_evidence": (
            {} if selected is None else dict(selected.stage_evidence or {})
        ),
        "connector_assessment": assessment_metadata,
        "connector_route_state": (
            None if assessment is None else assessment.route_state
        ),
        "connector_required_evidence": (
            () if assessment is None else assessment.required_evidence
        ),
    }


def _entry_assessment(
    plan: SceneDerivedParkingPlan,
    evidence: PlannerRequirementEvidence,
    selected: Any,
) -> tuple[str, Optional[str], tuple[str, ...]]:
    """Entry executability from real geometry/occupancy/planner evidence."""

    planning_input = plan.planning_input
    blockers: list[tuple[str, str]] = []

    if not planning_input.bay_id.strip() or not planning_input.slot_node_id.strip():
        blockers.append(("TARGET_IDENTITY_UNAVAILABLE", RequirementBlockingState.BLOCKED))
    target = planning_input.alignment_target
    if (
        target is not None
        and planning_input.bay_id
        and str(target.target_id) != planning_input.bay_id
    ):
        blockers.append(
            ("TARGET_IDENTITY_MISMATCH", RequirementBlockingState.BLOCKED)
        )
    if planning_input.status != INPUT_READY:
        blockers.append(
            (
                f"PLANNING_INPUT_NOT_READY:{planning_input.status}",
                RequirementBlockingState.BLOCKED,
            )
        )
    if planning_input.bay is None:
        blockers.append(("MEASURED_BAY_GEOMETRY_UNAVAILABLE", RequirementBlockingState.BLOCKED))
    if planning_input.slot is None:
        blockers.append(("DERIVED_SLOT_UNAVAILABLE", RequirementBlockingState.BLOCKED))
    candidate = planning_input.entry_candidate
    if candidate is None:
        blockers.append(("ENTRY_CANDIDATE_UNAVAILABLE", RequirementBlockingState.BLOCKED))
    if evidence.evidence_conflicts:
        blockers.extend(
            (f"EVIDENCE_CONFLICT:{item}", RequirementBlockingState.EVIDENCE_CONFLICT)
            for item in evidence.evidence_conflicts
        )

    slot = planning_input.slot
    if slot is not None:
        if slot.geometry_status != SLOT_GEOMETRY_MEASURED:
            blockers.append(
                (
                    f"SLOT_GEOMETRY_NOT_MEASURED:{slot.geometry_status}",
                    RequirementBlockingState.INFEASIBLE,
                )
            )
        if slot.occupancy_status == SLOT_OCCUPANCY_OCCUPIED:
            blockers.append(("SLOT_OCCUPIED", RequirementBlockingState.INFEASIBLE))
        elif slot.occupancy_status == SLOT_OCCUPANCY_UNKNOWN:
            blockers.append(("SLOT_OCCUPANCY_UNKNOWN", RequirementBlockingState.UNKNOWN))

    if candidate is not None:
        if candidate.geometry_status != GEOMETRY_STATUS_PRODUCTION:
            blockers.append(
                (
                    f"ENTRY_GEOMETRY_NOT_PRODUCTION:{candidate.geometry_status}",
                    RequirementBlockingState.INFEASIBLE,
                )
            )
        region = next(
            (
                item
                for item in planning_input.directional_regions
                if item.direction_id == candidate.direction.direction_id
            ),
            None,
        )
        if region is None:
            blockers.append(
                ("DIRECTIONAL_REGION_MISSING", RequirementBlockingState.INFEASIBLE)
            )
        else:
            if region.status != _DIRECTIONAL_FEASIBLE:
                blockers.append(
                    (
                        f"DIRECTIONAL_REGION_{region.status}",
                        RequirementBlockingState.INFEASIBLE,
                    )
                )
            if not region.production_ready:
                blockers.append(
                    (
                        "DIRECTIONAL_REGION_NOT_PRODUCTION_READY",
                        RequirementBlockingState.INFEASIBLE,
                    )
                )
            if region.unknown_occupancy:
                blockers.append(
                    (
                        f"DIRECTIONAL_REGION_UNKNOWN_OCCUPANCY:{region.direction_id}",
                        RequirementBlockingState.UNKNOWN,
                    )
                )
            if region.outside_coverage:
                blockers.append(
                    (
                        f"DIRECTIONAL_REGION_OUTSIDE_COVERAGE:{region.direction_id}",
                        RequirementBlockingState.UNKNOWN,
                    )
                )

    if selected is None:
        blockers.append(
            (
                "NO_SELECTED_JOINT_CANDIDATE",
                _plan_blocking_state(plan),
            )
        )
    else:
        stage = dict(selected.stage_evidence or {})
        if not selected.feasible:
            blockers.append(
                ("JOINT_CANDIDATE_NOT_FEASIBLE", RequirementBlockingState.INFEASIBLE)
            )
        connector_unknown = bool(stage.get("connector_unknown_occupancy"))
        if connector_unknown:
            blockers.append(
                ("CONNECTOR_UNKNOWN_OCCUPANCY", RequirementBlockingState.UNKNOWN)
            )
        if stage.get("connector_geometry_ok") is not True:
            blockers.append(
                (
                    "CONNECTOR_GEOMETRY_NOT_OK",
                    RequirementBlockingState.UNKNOWN
                    if connector_unknown
                    else RequirementBlockingState.INFEASIBLE,
                )
            )
        entry_ok = stage.get("entry_ok")
        if entry_ok is None:
            blockers.append(
                ("ENTRY_EVIDENCE_PENDING", RequirementBlockingState.UNKNOWN)
            )
        elif entry_ok is not True:
            blockers.append(("ENTRY_REJECTED", RequirementBlockingState.INFEASIBLE))

    if not blockers:
        return RequirementStatus.REQUIRED_EXECUTABLE, None, ()
    precedence = (
        RequirementBlockingState.INFEASIBLE,
        RequirementBlockingState.EVIDENCE_CONFLICT,
        RequirementBlockingState.BLOCKED,
        RequirementBlockingState.SAFE_STOP,
        RequirementBlockingState.UNKNOWN,
    )
    state = next(
        (item for item in precedence if item in {value for _code, value in blockers}),
        RequirementBlockingState.BLOCKED,
    )
    return (
        RequirementStatus.REQUIRED_BLOCKED,
        state,
        tuple(code for code, _state in blockers),
    )


def _refinement_required(
    evidence: PlannerRequirementEvidence,
) -> tuple[bool, tuple[str, ...]]:
    reasons: list[str] = []
    if evidence.require_refinement:
        reasons.append("TASK_REQUIRES_POSE_REFINEMENT")
    if evidence.final_pose_error_m is not None and (
        evidence.final_pose_error_m > evidence.final_tolerance_m + _EPS
        or (
            evidence.final_heading_error_deg is not None
            and evidence.final_heading_error_deg
            > evidence.final_heading_tolerance_deg + _EPS
        )
        or (
            evidence.final_boundary_margin_m is not None
            and evidence.final_boundary_margin_m
            < evidence.final_boundary_tolerance_m - _EPS
        )
    ):
        reasons.append("MEASURED_FINAL_POSE_EXCEEDS_TOLERANCE")
    return bool(reasons), tuple(reasons)


# --------------------------------------------------------------------------- #
# Public entry point
# --------------------------------------------------------------------------- #


def extract_skill_requirements(
    plan: SceneDerivedParkingPlan,
    *,
    current_pose: Optional[VehicleStartPose] = None,
    evidence: Optional[PlannerRequirementEvidence] = None,
    registry: Optional[SkillRegistry] = None,
    task_id: Optional[str] = None,
) -> RequirementExtraction:
    """Extract the execution requirements of one scene-derived planner result.

    ``current_pose`` defaults to the measured planning start pose. ``registry``
    defaults to the production registry, so a capability that a live session
    has not attached is reported as not executable instead of assumed.
    """

    if not isinstance(plan, SceneDerivedParkingPlan):
        raise TypeError("plan must be a SceneDerivedParkingPlan")
    planning_input = plan.planning_input
    if current_pose is None:
        current_pose = planning_input.start
    if not isinstance(current_pose, VehicleStartPose):
        raise TypeError("current_pose must be a VehicleStartPose")
    if evidence is None:
        evidence = PlannerRequirementEvidence()
    if registry is None:
        from .production_stages import build_production_registry

        registry = build_production_registry()

    selected = None if plan.joint_plan is None else plan.joint_plan.selected
    candidate_id = None if selected is None else selected.candidate_id
    source_digest = hashlib.sha256(
        json.dumps(
            plan.to_metadata(), sort_keys=True, ensure_ascii=False, default=str
        ).encode("utf-8")
    ).hexdigest()

    # Skill bindings (registry-driven; no fixed sequence).
    bindings: dict[str, tuple[Optional[SkillContract], tuple[SkillContract, ...], tuple[str, ...]]] = {}
    for capability in CAPABILITIES:
        if capability == CAPABILITY_RECOVERY:
            bindings[capability] = _skill_binding(
                registry,
                stage="recovery",
                skill_id=evidence.recovery_skill_id,
            )
        else:
            bindings[capability] = _skill_binding(
                registry,
                stage=_REQUIRED_STAGE[capability],
                context_hint=(
                    "reobserve"
                    if capability == CAPABILITY_REOBSERVATION
                    else None
                ),
            )

    entry_status, entry_state, entry_reasons = _entry_assessment(
        plan, evidence, selected
    )
    occupancy_gaps = _occupancy_gaps(planning_input, selected)
    gap_codes = tuple(item["code"] for item in occupancy_gaps)

    # Re-observation: only when a real evidence gap exists.
    reobs_contract, reobs_candidates, reobs_skill_reasons = bindings[CAPABILITY_REOBSERVATION]
    if evidence.evidence_conflicts:
        reobs_status = RequirementStatus.REQUIRED_BLOCKED
        reobs_state = RequirementBlockingState.EVIDENCE_CONFLICT
        reobs_reasons = tuple(
            f"EVIDENCE_CONFLICT_UNRESOLVED:{item}"
            for item in evidence.evidence_conflicts
        )
    elif occupancy_gaps:
        if not evidence.observation_opportunity:
            reobs_status = RequirementStatus.REQUIRED_BLOCKED
            reobs_state = RequirementBlockingState.UNKNOWN
            reobs_reasons = ("NO_OBSERVATION_OPPORTUNITY", *gap_codes)
        elif reobs_contract is None:
            reobs_status = RequirementStatus.REQUIRED_BLOCKED
            reobs_state = RequirementBlockingState.BLOCKED
            reobs_reasons = (*reobs_skill_reasons, *gap_codes)
        else:
            reobs_status = RequirementStatus.REQUIRED_EXECUTABLE
            reobs_state = None
            reobs_reasons = ()
    else:
        reobs_status = RequirementStatus.NOT_REQUIRED
        reobs_state = None
        reobs_reasons = ()

    # Approach / Alignment necessity from the measured current pose.
    tolerances = (
        planning_input.bay.tolerances
        if planning_input.bay is not None
        else planning_input.alignment_target.tolerances
        if planning_input.alignment_target is not None
        else None
    )
    staging_ok = False
    staging_detail: dict = {"reason": "no_selected_staging_pose"}
    if selected is not None and tolerances is not None:
        staging_ok, staging_detail = _staging_satisfied(
            current_pose, selected.staging_pose, tolerances
        )
    alignment_ok, alignment_detail = _alignment_satisfied(
        planning_input, current_pose
    )

    approach_contract, approach_candidates, approach_skill_reasons = bindings[CAPABILITY_APPROACH]
    alignment_contract, alignment_candidates, alignment_skill_reasons = bindings[CAPABILITY_ALIGNMENT]
    entry_contract, entry_candidates, entry_skill_reasons = bindings[CAPABILITY_ENTRY]
    refine_contract, refine_candidates, refine_skill_reasons = bindings[CAPABILITY_POSE_REFINEMENT]

    pose_occupancy = _pose_occupancy(
        planning_input, current_pose.x, current_pose.y, current_pose.yaw_rad
    )
    route_ok, route_state, route_reasons = _route_feasibility_assessment(
        plan.joint_plan,
        selected,
        current_pose,
        scene_id=plan.planning_input.scene_id,
        bay_id=plan.planning_input.bay_id,
    )

    def upstream_reasons() -> tuple[str, ...]:
        if entry_status == RequirementStatus.REQUIRED_EXECUTABLE:
            return ()
        return ("UPSTREAM_ENTRY_NOT_EXECUTABLE", *entry_reasons)

    # Approach
    if staging_ok:
        approach_status = RequirementStatus.NOT_REQUIRED
        approach_state = None
        approach_reasons: tuple[str, ...] = ()
    elif entry_status != RequirementStatus.REQUIRED_EXECUTABLE:
        approach_status = RequirementStatus.REQUIRED_BLOCKED
        approach_state = entry_state or RequirementBlockingState.BLOCKED
        approach_reasons = upstream_reasons()
    elif approach_contract is None:
        approach_status = RequirementStatus.REQUIRED_BLOCKED
        approach_state = RequirementBlockingState.BLOCKED
        approach_reasons = approach_skill_reasons
    elif pose_occupancy == "OCCUPIED":
        approach_status = RequirementStatus.REQUIRED_BLOCKED
        approach_state = RequirementBlockingState.INFEASIBLE
        approach_reasons = ("CURRENT_POSE_OCCUPIED",)
    elif pose_occupancy in ("UNKNOWN", "OUTSIDE", "UNAVAILABLE"):
        approach_status = RequirementStatus.REQUIRED_BLOCKED
        approach_state = RequirementBlockingState.UNKNOWN
        approach_reasons = (f"CURRENT_POSE_OCCUPANCY_{pose_occupancy}",)
    elif not route_ok:
        # Local endpoint/Entry feasibility is not a route proof. Without the
        # joint connector sweep, coverage and Alignment/Entry evidence the
        # Approach requirement stays out of the executable graph.
        approach_status = RequirementStatus.REQUIRED_BLOCKED
        approach_state = route_state or RequirementBlockingState.UNKNOWN
        approach_reasons = route_reasons or ("ROUTE_FEASIBILITY_NOT_PROVEN",)
    else:
        approach_status = RequirementStatus.REQUIRED_EXECUTABLE
        approach_state = None
        approach_reasons = ()

    # Alignment
    if alignment_ok:
        alignment_status = RequirementStatus.NOT_REQUIRED
        alignment_state = None
        alignment_reasons: tuple[str, ...] = ()
    elif entry_status != RequirementStatus.REQUIRED_EXECUTABLE:
        alignment_status = RequirementStatus.REQUIRED_BLOCKED
        alignment_state = entry_state or RequirementBlockingState.BLOCKED
        alignment_reasons = upstream_reasons()
    elif alignment_contract is None:
        alignment_status = RequirementStatus.REQUIRED_BLOCKED
        alignment_state = RequirementBlockingState.BLOCKED
        alignment_reasons = alignment_skill_reasons
    elif pose_occupancy == "OCCUPIED":
        alignment_status = RequirementStatus.REQUIRED_BLOCKED
        alignment_state = RequirementBlockingState.INFEASIBLE
        alignment_reasons = ("CURRENT_POSE_OCCUPIED",)
    elif alignment_detail.get("pose_occupancy") in ("UNKNOWN", "OUTSIDE", "UNAVAILABLE"):
        alignment_status = RequirementStatus.REQUIRED_BLOCKED
        alignment_state = RequirementBlockingState.UNKNOWN
        alignment_reasons = (
            f"CURRENT_POSE_OCCUPANCY_{alignment_detail.get('pose_occupancy')}",
        )
    else:
        alignment_status = RequirementStatus.REQUIRED_EXECUTABLE
        alignment_state = None
        alignment_reasons = ()

    # Entry
    if entry_status == RequirementStatus.REQUIRED_EXECUTABLE and entry_contract is None:
        entry_status = RequirementStatus.REQUIRED_BLOCKED
        entry_state = RequirementBlockingState.BLOCKED
        entry_reasons = entry_skill_reasons

    # Refinement
    refinement_needed, refinement_reasons = _refinement_required(evidence)
    if not refinement_needed:
        refine_status = RequirementStatus.NOT_REQUIRED
        refine_state = None
        refine_reasons: tuple[str, ...] = ()
    elif entry_status != RequirementStatus.REQUIRED_EXECUTABLE:
        refine_status = RequirementStatus.REQUIRED_BLOCKED
        refine_state = entry_state or RequirementBlockingState.BLOCKED
        refine_reasons = ("UPSTREAM_ENTRY_NOT_EXECUTABLE", *entry_reasons)
    elif refine_contract is None:
        refine_status = RequirementStatus.REQUIRED_BLOCKED
        refine_state = RequirementBlockingState.BLOCKED
        refine_reasons = refine_skill_reasons
    else:
        refine_status = RequirementStatus.REQUIRED_EXECUTABLE
        refine_state = None
        refine_reasons = ()

    # Recovery
    recovery_contract, recovery_candidates, recovery_skill_reasons = bindings[
        CAPABILITY_RECOVERY
    ]
    if (
        recovery_contract is not None
        and recovery_contract.existing_stage not in _RECOVERY_SINK_STAGES
    ):
        recovery_skill_reasons = (
            f"RECOVERY_SKILL_NOT_A_BRANCH_SINK:"
            f"{recovery_contract.skill_id}:{recovery_contract.existing_stage}",
        )
        recovery_contract = None
    recovery_needed = (
        entry_status != RequirementStatus.REQUIRED_EXECUTABLE
        and entry_state in (
            RequirementBlockingState.BLOCKED,
            RequirementBlockingState.INFEASIBLE,
            RequirementBlockingState.SAFE_STOP,
            RequirementBlockingState.UNKNOWN,
        )
    ) or evidence.failed_stage is not None
    if not recovery_needed:
        recovery_status = RequirementStatus.NOT_REQUIRED
        recovery_state = None
        recovery_reasons: tuple[str, ...] = ()
    elif not evidence.recovery_path_available:
        recovery_status = RequirementStatus.REQUIRED_BLOCKED
        recovery_state = RequirementBlockingState.SAFE_STOP
        recovery_reasons = ("NO_LEGAL_RECOVERY_PATH",)
        if evidence.failed_stage is not None:
            recovery_reasons = (
                *recovery_reasons,
                f"FAILED_STAGE:{evidence.failed_stage}",
            )
    elif recovery_contract is None:
        recovery_status = RequirementStatus.REQUIRED_BLOCKED
        recovery_state = RequirementBlockingState.BLOCKED
        recovery_reasons = recovery_skill_reasons
    else:
        recovery_status = RequirementStatus.REQUIRED_EXECUTABLE
        recovery_state = None
        recovery_reasons = ()

    ids = {
        capability: _requirement_id(capability, candidate_id, planning_input.bay_id)
        for capability in CAPABILITIES
    }

    # Dependencies are edges between requirements that are actually needed.
    approach_deps: list[str] = []
    alignment_deps: list[str] = []
    entry_deps: list[str] = []
    refine_deps: list[str] = []

    if reobs_status != RequirementStatus.NOT_REQUIRED:
        if approach_status != RequirementStatus.NOT_REQUIRED:
            approach_deps.append(ids[CAPABILITY_REOBSERVATION])
        entry_deps.append(ids[CAPABILITY_REOBSERVATION])
    if approach_status != RequirementStatus.NOT_REQUIRED:
        entry_deps.append(ids[CAPABILITY_APPROACH])
        if alignment_status != RequirementStatus.NOT_REQUIRED:
            alignment_deps.append(ids[CAPABILITY_APPROACH])
    if alignment_status != RequirementStatus.NOT_REQUIRED:
        entry_deps.append(ids[CAPABILITY_ALIGNMENT])
    if refine_status != RequirementStatus.NOT_REQUIRED:
        refine_deps.append(ids[CAPABILITY_ENTRY])

    geometric = {
        "staging_pose": staging_detail,
        "alignment_target": alignment_detail,
        "entry_candidate_id": (
            None
            if planning_input.entry_candidate is None
            else planning_input.entry_candidate.candidate_id
        ),
        "entry_reference_xy_m": (
            None
            if planning_input.entry_candidate is None
            else [
                round(float(value), 6)
                for value in planning_input.entry_candidate.reference_xy
            ]
        ),
        "entry_heading_deg": (
            None
            if planning_input.entry_candidate is None
            else round(
                math.degrees(
                    planning_input.entry_candidate.direction.entry_heading_rad
                ),
                6,
            )
        ),
        "alignment_region_m": (
            None
            if planning_input.entry_candidate is None
            else [
                float(value)
                for value in planning_input.entry_candidate.alignment_region
            ]
        ),
        "candidate_target_pose": (
            None
            if planning_input.entry_candidate is None
            else [
                round(float(value), 6)
                for value in planning_input.entry_candidate.target_pose
            ]
        ),
    }
    occupancy = {
        "grid_available": planning_input.inputs is not None,
        "grid_cell_count": (
            None
            if planning_input.inputs is None
            else len(planning_input.inputs.cells.statuses)
        ),
        "slot_occupancy_status": (
            None if planning_input.slot is None else planning_input.slot.occupancy_status
        ),
        "evidence_gaps": [dict(item) for item in occupancy_gaps],
        "evidence_conflicts": list(evidence.evidence_conflicts),
        "connector_unknown_occupancy": (
            False
            if selected is None
            else bool((selected.stage_evidence or {}).get("connector_unknown_occupancy"))
        ),
        "entry_evidence_pending": (
            False
            if selected is None
            else (selected.stage_evidence or {}).get("entry_ok") is None
        ),
    }

    requirements = (
        _make_requirement(
            capability=CAPABILITY_APPROACH,
            plan=plan,
            evidence=evidence,
            contract=approach_contract,
            candidate_skills=approach_candidates,
            status=approach_status,
            blocking_state=approach_state,
            reasons=approach_reasons,
            dependencies=approach_deps,
            geometric_constraints=geometric,
            occupancy_requirements=occupancy,
            planner_candidate_id=candidate_id,
        ),
        _make_requirement(
            capability=CAPABILITY_ALIGNMENT,
            plan=plan,
            evidence=evidence,
            contract=alignment_contract,
            candidate_skills=alignment_candidates,
            status=alignment_status,
            blocking_state=alignment_state,
            reasons=alignment_reasons,
            dependencies=alignment_deps,
            geometric_constraints=geometric,
            occupancy_requirements=occupancy,
            planner_candidate_id=candidate_id,
        ),
        _make_requirement(
            capability=CAPABILITY_ENTRY,
            plan=plan,
            evidence=evidence,
            contract=entry_contract,
            candidate_skills=entry_candidates,
            status=entry_status,
            blocking_state=entry_state,
            reasons=entry_reasons,
            dependencies=entry_deps,
            geometric_constraints=geometric,
            occupancy_requirements=occupancy,
            planner_candidate_id=candidate_id,
        ),
        _make_requirement(
            capability=CAPABILITY_POSE_REFINEMENT,
            plan=plan,
            evidence=evidence,
            contract=refine_contract,
            candidate_skills=refine_candidates,
            status=refine_status,
            blocking_state=refine_state,
            reasons=refine_reasons,
            dependencies=refine_deps,
            geometric_constraints=geometric,
            occupancy_requirements=occupancy,
            planner_candidate_id=candidate_id,
        ),
        _make_requirement(
            capability=CAPABILITY_REOBSERVATION,
            plan=plan,
            evidence=evidence,
            contract=reobs_contract,
            candidate_skills=reobs_candidates,
            status=reobs_status,
            blocking_state=reobs_state,
            reasons=reobs_reasons,
            dependencies=(),
            geometric_constraints=geometric,
            occupancy_requirements=occupancy,
            planner_candidate_id=candidate_id,
        ),
        _make_requirement(
            capability=CAPABILITY_RECOVERY,
            plan=plan,
            evidence=evidence,
            contract=recovery_contract,
            candidate_skills=recovery_candidates,
            status=recovery_status,
            blocking_state=recovery_state,
            reasons=recovery_reasons,
            dependencies=(),
            geometric_constraints=geometric,
            occupancy_requirements=occupancy,
            planner_candidate_id=candidate_id,
        ),
    )

    dependency_edges: list[tuple[str, str]] = []
    for item in requirements:
        for upstream in item.dependencies:
            edge = (upstream, item.requirement_id)
            if edge not in dependency_edges:
                dependency_edges.append(edge)

    required = [item for item in requirements if item.required]
    blocked_states = {
        item.blocking_state
        for item in required
        if item.status == RequirementStatus.REQUIRED_BLOCKED
    }
    recovery_executable = any(
        item.capability == CAPABILITY_RECOVERY and item.executable
        for item in requirements
    )
    if recovery_executable and (
        evidence.failed_stage is not None
        or any(
            item.status == RequirementStatus.REQUIRED_BLOCKED
            and item.capability != CAPABILITY_RECOVERY
            for item in required
        )
    ):
        status = RequirementExtractionStatus.RECOVERY_REQUIRED
    elif all(item.executable for item in required):
        status = RequirementExtractionStatus.READY
    elif RequirementBlockingState.INFEASIBLE in blocked_states:
        status = RequirementExtractionStatus.INFEASIBLE
    elif blocked_states & {
        RequirementBlockingState.UNKNOWN,
        RequirementBlockingState.EVIDENCE_CONFLICT,
    }:
        status = RequirementExtractionStatus.EVIDENCE_PENDING
    elif blocked_states:
        status = RequirementExtractionStatus.BLOCKED
    else:
        status = RequirementExtractionStatus.BLOCKED

    unresolved: list[str] = []
    for item in requirements:
        for reason in item.unresolved_reasons:
            if reason not in unresolved:
                unresolved.append(reason)
    unresolved.extend(
        f"PRODUCTION_BLOCKER:{item}"
        for item in planning_input.production_blockers
        if f"PRODUCTION_BLOCKER:{item}" not in unresolved
    )

    target_identity = {
        "scene_id": planning_input.scene_id,
        "bay_id": planning_input.bay_id,
        "slot_node_id": planning_input.slot_node_id,
        "target_id": (
            ""
            if planning_input.alignment_target is None
            else str(planning_input.alignment_target.target_id)
        ),
        "planner_candidate_id": "" if candidate_id is None else candidate_id,
    }
    task = task_id or f"park:{planning_input.scene_id}"
    return RequirementExtraction(
        status=status,
        task_id=task,
        scene_id=planning_input.scene_id or "scene-derived:unknown",
        target_identity=target_identity,
        requirements=requirements,
        dependencies=tuple(dependency_edges),
        source_plan_status=plan.status,
        source_plan_digest=source_digest,
        unresolved_reasons=tuple(unresolved),
        evidence={
            "current_pose": current_pose.to_metadata(),
            "pose_occupancy": pose_occupancy,
            "staging_satisfied": staging_ok,
            "alignment_satisfied": alignment_ok,
            "occupancy_gaps": [dict(item) for item in occupancy_gaps],
            "planner_evidence": evidence.to_metadata(),
            "registry_skill_ids": list(registry.skill_ids),
            "source_plan_digest": source_digest,
        },
    )