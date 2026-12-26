"""Pre-execution validation of a skill graph.

The validator answers a narrower question than "will parking succeed": is the
graph structurally executable and internally consistent *before* anything runs?
A passing validation never grants Agent-Kernel authorization and never claims a
vehicle action happened.

Checks include node/skill existence, version compatibility, input binding
completeness and type compatibility, dependency ordering and cycles,
preconditions, declared failure branches, motion authorization declaration and
the terminal verification/gate relationship.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Sequence

from .contract import (
    BranchAction,
    SkillContract,
    SkillMode,
    SkillStatus,
    TerminalRole,
    literal_type_ok,
    types_compatible,
)
from .candidate_contract import EntryRouteGeometry, node_parameter_names
from .entry_candidate_binding import EntryCandidateBinding
from .evidence_requirement import (
    EvidenceRequirement,
    EvidenceRequirementStatus,
)
from .graph import BindingKind, SkillGraph, SkillNode
from .planning import PlanningEvidence
from .registry import SkillRegistry

__all__ = [
    "GraphValidationError",
    "NodeReadiness",
    "VALIDATOR_VERSION",
    "ValidationIssue",
    "ValidationResult",
    "SkillGraphValidator",
]

#: Identity of the validator implementation recorded by revalidation results.
VALIDATOR_VERSION = "vln.skills.validator.v1"


class GraphValidationError(ValueError):
    """A graph was refused by the validator."""

    def __init__(self, result: "ValidationResult") -> None:
        self.result = result
        codes = ", ".join(issue.code for issue in result.errors)
        super().__init__(f"skill graph validation failed: {codes}")


class NodeReadiness:
    READY = "READY"
    BLOCKED_PRECONDITION = "BLOCKED_PRECONDITION"
    BLOCKED_DEPENDENCY = "BLOCKED_DEPENDENCY"
    BLOCKED_EVIDENCE = "BLOCKED_EVIDENCE"
    NOT_EXECUTABLE = "NOT_EXECUTABLE"


class IssueCode:
    UNKNOWN_SKILL = "UNKNOWN_SKILL"
    VERSION_MISMATCH = "VERSION_MISMATCH"
    SKILL_UNAVAILABLE = "SKILL_UNAVAILABLE"
    SKILL_NOT_EXECUTABLE = "SKILL_NOT_EXECUTABLE"
    MOTION_ENTRY_NODE = "MOTION_ENTRY_NODE"
    AUTHORIZATION_PRECLAIMED = "AUTHORIZATION_PRECLAIMED"
    INPUT_MISSING = "INPUT_MISSING"
    INPUT_UNKNOWN_PORT = "INPUT_UNKNOWN_PORT"
    INPUT_TYPE_MISMATCH = "INPUT_TYPE_MISMATCH"
    INPUT_LITERAL_TYPE = "INPUT_LITERAL_TYPE"
    CONTEXT_TYPE_UNKNOWN = "CONTEXT_TYPE_UNKNOWN"
    BINDING_NODE_UNKNOWN = "BINDING_NODE_UNKNOWN"
    BINDING_OUTPUT_UNKNOWN = "BINDING_OUTPUT_UNKNOWN"
    ILLEGAL_BINDING_ORDER = "ILLEGAL_BINDING_ORDER"
    PRECONDITION_UNSATISFIED = "PRECONDITION_UNSATISFIED"
    PRECONDITION_UNKNOWN = "PRECONDITION_UNKNOWN"
    PLAN_INFEASIBLE = "PLAN_INFEASIBLE"
    PLAN_JOINT_ENTRY_FAILED = "PLAN_JOINT_ENTRY_FAILED"
    PLAN_SELECTED_SKILL_MISMATCH = "PLAN_SELECTED_SKILL_MISMATCH"
    PLAN_CONNECTOR_NOT_EVALUATED = "PLAN_CONNECTOR_NOT_EVALUATED"
    PLAN_GEOMETRY_NOT_PRODUCTION = "PLAN_GEOMETRY_NOT_PRODUCTION"
    JOINT_PLAN_INFEASIBLE = "JOINT_PLAN_INFEASIBLE"
    JOINT_PLAN_INCOMPLETE = "JOINT_PLAN_INCOMPLETE"
    JOINT_PLAN_MISSING_APPROACH = "JOINT_PLAN_MISSING_APPROACH"
    JOINT_PLAN_CANDIDATE_MISMATCH = "JOINT_PLAN_CANDIDATE_MISMATCH"
    JOINT_PLAN_SKILL_MISMATCH = "JOINT_PLAN_SKILL_MISMATCH"
    JOINT_PLAN_NOT_CONSUMED = "JOINT_PLAN_NOT_CONSUMED"
    JOINT_EXECUTION_PLAN_NOT_CONSUMED = "JOINT_EXECUTION_PLAN_NOT_CONSUMED"
    CANDIDATE_CONTRACT_INVALID = "CANDIDATE_CONTRACT_INVALID"
    CANDIDATE_PROVENANCE_MISSING = "CANDIDATE_PROVENANCE_MISSING"
    CANDIDATE_IDENTITY_MISMATCH = "CANDIDATE_IDENTITY_MISMATCH"
    CANDIDATE_ROUND_MIX = "CANDIDATE_ROUND_MIX"
    CANDIDATE_PARAMETER_MISSING = "CANDIDATE_PARAMETER_MISSING"
    CANDIDATE_PARAMETER_MISMATCH = "CANDIDATE_PARAMETER_MISMATCH"
    CANDIDATE_DEFAULT_VALUE_USED = "CANDIDATE_DEFAULT_VALUE_USED"
    CANDIDATE_GEOMETRY_MISSING = "CANDIDATE_GEOMETRY_MISSING"
    CANDIDATE_GEOMETRY_INVALID = "CANDIDATE_GEOMETRY_INVALID"
    CANDIDATE_GEOMETRY_MISMATCH = "CANDIDATE_GEOMETRY_MISMATCH"
    CANDIDATE_WAYPOINT_MISMATCH = "CANDIDATE_WAYPOINT_MISMATCH"
    CANDIDATE_HEADING_MISMATCH = "CANDIDATE_HEADING_MISMATCH"
    CANDIDATE_GEOMETRY_HASH_MISMATCH = "CANDIDATE_GEOMETRY_HASH_MISMATCH"
    CANDIDATE_NODE_HASH_MISMATCH = "CANDIDATE_NODE_HASH_MISMATCH"
    CANDIDATE_SOURCE_GEOMETRY_MISMATCH = "CANDIDATE_SOURCE_GEOMETRY_MISMATCH"
    CANDIDATE_SOURCE_GEOMETRY_INVALID = "CANDIDATE_SOURCE_GEOMETRY_INVALID"
    CANDIDATE_EVIDENCE_MISMATCH = "CANDIDATE_EVIDENCE_MISMATCH"
    CANDIDATE_NOT_EXECUTABLE_BUT_GRAPH_READY = (
        "CANDIDATE_NOT_EXECUTABLE_BUT_GRAPH_READY"
    )
    ENTRY_CANDIDATE_BINDING_MISSING = "ENTRY_CANDIDATE_BINDING_MISSING"
    ENTRY_CANDIDATE_BINDING_INVALID = "ENTRY_CANDIDATE_BINDING_INVALID"
    ENTRY_CANDIDATE_BINDING_MISMATCH = "ENTRY_CANDIDATE_BINDING_MISMATCH"
    ENTRY_CANDIDATE_NOT_EXECUTION_READY = (
        "ENTRY_CANDIDATE_NOT_EXECUTION_READY"
    )
    BRANCH_UNKNOWN_STATE = "BRANCH_UNKNOWN_STATE"
    BRANCH_TARGET_UNKNOWN = "BRANCH_TARGET_UNKNOWN"
    BRANCH_ACTION_MISMATCH = "BRANCH_ACTION_MISMATCH"
    BRANCH_BACKWARD_EDGE = "BRANCH_BACKWARD_EDGE"
    BRANCH_TARGET_HAS_DEPENDENTS = "BRANCH_TARGET_HAS_DEPENDENTS"
    UNRESOLVED_UNKNOWN = "UNRESOLVED_UNKNOWN"
    EVIDENCE_REQUIREMENT_UNRESOLVED = "EVIDENCE_REQUIREMENT_UNRESOLVED"
    EVIDENCE_REQUIREMENT_UNKNOWN_NODE = "EVIDENCE_REQUIREMENT_UNKNOWN_NODE"
    EVIDENCE_REQUIREMENT_DUPLICATE = "EVIDENCE_REQUIREMENT_DUPLICATE"
    MISSING_COMPLETION_GATE = "MISSING_COMPLETION_GATE"
    COMPLETION_GATE_NOT_TERMINAL = "COMPLETION_GATE_NOT_TERMINAL"
    COMPLETION_GATE_WITHOUT_VERIFICATION = "COMPLETION_GATE_WITHOUT_VERIFICATION"
    MULTIPLE_COMPLETION_GATES = "MULTIPLE_COMPLETION_GATES"


@dataclass(frozen=True)
class ValidationIssue:
    code: str
    message: str
    node_id: Optional[str] = None
    severity: str = "error"

    def to_dict(self) -> dict:
        return {
            "code": self.code,
            "message": self.message,
            "node_id": self.node_id,
            "severity": self.severity,
        }


@dataclass(frozen=True)
class ValidationResult:
    graph_id: str
    ok: bool
    execution_ready: bool
    issues: tuple[ValidationIssue, ...]
    node_statuses: Mapping[str, str]
    checks: Mapping[str, bool]
    context_types_checked: bool
    #: Content identity of the graph this result validated. A runner must refuse
    #: a graph whose fingerprint differs, even when the ``graph_id`` matches.
    graph_fingerprint: str = ""

    @property
    def errors(self) -> tuple[ValidationIssue, ...]:
        return tuple(issue for issue in self.issues if issue.severity == "error")

    @property
    def warnings(self) -> tuple[ValidationIssue, ...]:
        return tuple(issue for issue in self.issues if issue.severity == "warning")

    def error_codes(self) -> tuple[str, ...]:
        return tuple(issue.code for issue in self.errors)

    def blocker_codes(self) -> tuple[str, ...]:
        return tuple(
            issue.code for issue in self.errors
            if issue.code not in (IssueCode.SKILL_NOT_EXECUTABLE,)
        )

    @property
    def validation_id(self) -> str:
        """Content identity for persistence and revalidation provenance."""

        encoded = json.dumps(
            self.to_dict(), sort_keys=True, separators=(",", ":")
        ).encode("utf-8")
        return "val-" + hashlib.sha256(encoded).hexdigest()[:20]

    def to_dict(self) -> dict:
        return {
            "schema": "vln.skill.validation.v1",
            "graph_id": self.graph_id,
            "graph_fingerprint": self.graph_fingerprint,
            "ok": self.ok,
            "execution_ready": self.execution_ready,
            "context_types_checked": self.context_types_checked,
            "checks": dict(self.checks),
            "node_statuses": dict(self.node_statuses),
            "issues": [issue.to_dict() for issue in self.issues],
        }

    @classmethod
    def from_dict(cls, payload: Mapping[str, Any]) -> "ValidationResult":
        schema = payload.get("schema")
        if schema not in (None, "vln.skill.validation.v1"):
            raise ValueError(f"unexpected validation schema {schema!r}")
        for key in ("graph_id", "ok", "execution_ready"):
            if key not in payload:
                raise ValueError(f"persisted validation is missing {key!r}")
        return cls(
            graph_id=str(payload["graph_id"]),
            ok=bool(payload["ok"]),
            execution_ready=bool(payload["execution_ready"]),
            issues=tuple(
                ValidationIssue(
                    code=str(item["code"]),
                    message=str(item.get("message", "")),
                    node_id=(
                        None
                        if item.get("node_id") is None
                        else str(item["node_id"])
                    ),
                    severity=str(item.get("severity", "error")),
                )
                for item in payload.get("issues", ())
                if isinstance(item, Mapping)
            ),
            node_statuses={
                str(key): str(value)
                for key, value in (payload.get("node_statuses") or {}).items()
            },
            checks={
                str(key): bool(value)
                for key, value in (payload.get("checks") or {}).items()
            },
            context_types_checked=bool(
                payload.get("context_types_checked", False)
            ),
            graph_fingerprint=str(payload.get("graph_fingerprint", "")),
        )

    def raise_if_not_ok(self) -> None:
        if not self.ok:
            raise GraphValidationError(self)


def _satisfied(fact_value: Optional[str]) -> bool:
    return fact_value == "SATISFIED"


class SkillGraphValidator:
    """Validate one graph against one registry and one declared context."""

    def __init__(
        self,
        registry: SkillRegistry,
        *,
        context_types: Optional[Mapping[str, str]] = None,
        facts: Optional[Mapping[str, str]] = None,
        planning: Optional[PlanningEvidence] = None,
        evidence_requirements: Optional[Sequence[EvidenceRequirement]] = None,
        require_executable: bool = True,
        require_completion_gate: bool = True,
    ) -> None:
        if not isinstance(registry, SkillRegistry):
            raise TypeError("registry must be a SkillRegistry")
        if planning is not None and not isinstance(planning, PlanningEvidence):
            raise TypeError("planning must be a PlanningEvidence or None")
        requirements = tuple(evidence_requirements or ())
        for requirement in requirements:
            if not isinstance(requirement, EvidenceRequirement):
                raise TypeError(
                    "evidence_requirements must contain EvidenceRequirement "
                    "records"
                )
        self.registry = registry
        self.context_types = dict(context_types or {})
        self.facts = dict(facts or {})
        self.planning = planning
        self.evidence_requirements = requirements
        self.require_executable = require_executable
        self.require_completion_gate = require_completion_gate

    @staticmethod
    def _geometry_issue_code(field: str) -> str:
        if "heading" in field:
            return IssueCode.CANDIDATE_HEADING_MISMATCH
        if (
            "waypoint" in field
            or "point_count" in field
            or "segment_count" in field
        ):
            return IssueCode.CANDIDATE_WAYPOINT_MISMATCH
        return IssueCode.CANDIDATE_GEOMETRY_MISMATCH

    @staticmethod
    def _metadata_difference_keys(expected: Any, actual: Any) -> list[str]:
        if isinstance(expected, Mapping) and isinstance(actual, Mapping):
            keys = [
                str(key)
                for key in set(expected) | set(actual)
                if expected.get(key) != actual.get(key)
            ]
            return sorted(keys)
        return ["value"]

    def _entry_candidate_binding_issues(
        self,
        graph: SkillGraph,
    ) -> tuple[list[tuple[str, str, Optional[str], str]], dict[str, bool]]:
        """Independently validate the CAP-45 EntryCandidate -> graph binding."""

        issues: list[tuple[str, str, Optional[str], str]] = []
        checks: dict[str, bool] = {}
        planning = self.planning
        binding = (
            None if planning is None else planning.entry_candidate_binding
        )
        bound_nodes = [
            node
            for node in graph.nodes
            if node.metadata.get("entry_candidate_binding") is not None
            or node.metadata.get("entry_candidate_binding_id") is not None
        ]
        if binding is None:
            for node in bound_nodes:
                issues.append(
                    (
                        IssueCode.ENTRY_CANDIDATE_BINDING_MISSING,
                        "node carries an Entry candidate binding but the "
                        "planning evidence has none",
                        node.node_id,
                        "error",
                    )
                )
            if bound_nodes:
                checks["entry_candidate_binding"] = False
            return issues, checks

        checks["entry_candidate_binding"] = True
        geometry_issues = binding.geometry_issues()
        for item in geometry_issues:
            issues.append(
                (
                    IssueCode.ENTRY_CANDIDATE_BINDING_INVALID,
                    f"Entry candidate binding geometry: {item}",
                    "enter_bay",
                    "error",
                )
            )
        runtime = binding.validate_runtime(
            current_pose=binding.staging_pose,
            require_execution_ready=True,
        )
        for reason in runtime.get("reasons") or ():
            if reason in geometry_issues:
                continue
            if (
                reason.startswith("entry_candidate_not_")
                or reason in (
                    "entry_direction_not_executable",
                    "obstacle_clearance_unknown",
                    "terminal_footprint_not_confirmed_inside_bay",
                    "terminal_boundary_clearance_unknown",
                )
            ):
                issues.append(
                    (
                        IssueCode.ENTRY_CANDIDATE_NOT_EXECUTION_READY,
                        f"Entry candidate binding is not execution-ready: {reason}",
                        "enter_bay",
                        "error",
                    )
                )
            else:
                issues.append(
                    (
                        IssueCode.ENTRY_CANDIDATE_BINDING_INVALID,
                        f"Entry candidate binding invariant: {reason}",
                        "enter_bay",
                        "error",
                    )
                )
        recorded_id = graph.metadata.get("entry_candidate_binding_id")
        if recorded_id != binding.binding_id:
            issues.append(
                (
                    IssueCode.ENTRY_CANDIDATE_BINDING_MISMATCH,
                    f"graph records Entry candidate binding {recorded_id!r}, "
                    f"planning evidence is {binding.binding_id!r}",
                    None,
                    "error",
                )
            )
            checks["entry_candidate_binding"] = False
        if graph.metadata.get("entry_candidate_id") != binding.candidate_id:
            issues.append(
                (
                    IssueCode.ENTRY_CANDIDATE_BINDING_MISMATCH,
                    "graph Entry candidate id does not match the binding",
                    None,
                    "error",
                )
            )
            checks["entry_candidate_binding"] = False
        if (
            graph.metadata.get("entry_candidate_feasibility_state")
            != binding.feasibility_state
        ):
            issues.append(
                (
                    IssueCode.ENTRY_CANDIDATE_BINDING_MISMATCH,
                    "graph Entry feasibility state does not match the binding",
                    None,
                    "error",
                )
            )
            checks["entry_candidate_binding"] = False
        if bool(graph.metadata.get("entry_candidate_execution_ready")) != bool(
            binding.execution_ready
        ):
            issues.append(
                (
                    IssueCode.ENTRY_CANDIDATE_BINDING_MISMATCH,
                    "graph Entry execution_ready does not match the binding",
                    None,
                    "error",
                )
            )
            checks["entry_candidate_binding"] = False

        required_nodes = [
            node
            for node in graph.nodes
            if node.node_id in ("enter_bay", "verify_entry", "refine_pose")
            or node.skill_id == "vln.motion.entry"
        ]
        expected_metadata = binding.to_metadata()
        compare_fields = (
            "candidate_id",
            "bay_id",
            "slot_node_id",
            "approach_node_id",
            "directions",
            "gear_transitions",
            "execution_supported",
            "staging_pose",
            "path_start_pose",
            "path_start_offset_m",
            "path_start_heading_error_deg",
            "target_pose",
            "target_heading_rad",
            "terminal_pose",
            "terminal_tolerances",
            "stop_conditions",
            "route_id",
            "route_hash",
            "points",
            "cumulative",
            "segments",
            "required_steer_deg",
            "required_command",
            "max_curvature_m1",
            "min_curvature_radius_m",
            "min_obstacle_clearance_m",
            "terminal_footprint_inside_bay",
            "terminal_boundary_clearance_m",
            "planning_state",
            "feasibility_state",
            "execution_ready",
            "production_feasible",
        )
        for node in required_nodes:
            payload = node.metadata.get("entry_candidate_binding")
            if payload is None:
                issues.append(
                    (
                        IssueCode.ENTRY_CANDIDATE_BINDING_MISSING,
                        "Entry node carries no entry_candidate_binding metadata",
                        node.node_id,
                        "error",
                    )
                )
                checks["entry_candidate_binding"] = False
                continue
            try:
                node_binding = EntryCandidateBinding.from_metadata(payload)
            except Exception as error:  # noqa: BLE001
                issues.append(
                    (
                        IssueCode.ENTRY_CANDIDATE_BINDING_INVALID,
                        "node entry_candidate_binding is invalid: "
                        f"{type(error).__name__}: {error}",
                        node.node_id,
                        "error",
                    )
                )
                checks["entry_candidate_binding"] = False
                continue
            if node_binding.binding_id != binding.binding_id:
                issues.append(
                    (
                        IssueCode.ENTRY_CANDIDATE_BINDING_MISMATCH,
                        f"node binding id {node_binding.binding_id!r} differs "
                        f"from planning binding {binding.binding_id!r}",
                        node.node_id,
                        "error",
                    )
                )
                checks["entry_candidate_binding"] = False
            for field_name in compare_fields:
                if payload.get(field_name) != expected_metadata.get(
                    field_name
                ):
                    issues.append(
                        (
                            IssueCode.ENTRY_CANDIDATE_BINDING_MISMATCH,
                            f"node binding differs at {field_name!r}",
                            node.node_id,
                            "error",
                        )
                    )
                    checks["entry_candidate_binding"] = False
            if (
                node.metadata.get("entry_candidate_binding_id")
                != binding.binding_id
            ):
                issues.append(
                    (
                        IssueCode.ENTRY_CANDIDATE_BINDING_MISMATCH,
                        "node entry_candidate_binding_id does not match",
                        node.node_id,
                        "error",
                    )
                )
                checks["entry_candidate_binding"] = False
        return issues, checks

    def _candidate_contract_issues(
        self,
        graph: SkillGraph,
        contracts: Mapping[str, SkillContract],
    ) -> tuple[list[tuple[str, str, Optional[str], str]], dict[str, bool]]:
        """Independently check the final candidate against its contract/nodes.

        The contract object is not trusted because it was created earlier: its
        canonical geometry hash is recomputed, it is compared to the independent
        candidate source evidence, and every candidate-bearing graph node is
        compared to both. UNKNOWN/pending candidates may be structurally
        consistent but can never make the graph execution-ready.
        """

        issues: list[tuple[str, str, Optional[str], str]] = []
        checks: dict[str, bool] = {}
        planning = self.planning
        contract = None if planning is None else planning.candidate_contract
        if contract is None:
            return issues, checks
        source = (
            None
            if planning is None
            else (planning.candidate_source or planning.joint)
        )
        contract_issues = contract.validate()
        for item in contract_issues:
            issues.append(
                (IssueCode.CANDIDATE_CONTRACT_INVALID, item, None, "error")
            )
        checks["candidate_contract"] = not contract_issues
        provenance_ok = True
        round_ok = True
        parameter_ok = True
        geometry_ok = True

        expected_graph = {
            "candidate_contract_id": contract.contract_id,
            "candidate_id": contract.candidate_id,
            "candidate_generation_round": contract.generation_round,
            "candidate_geometry_sha256": contract.geometry_sha256,
        }
        for key, expected in expected_graph.items():
            recorded = graph.metadata.get(key)
            if recorded != expected:
                issues.append(
                    (
                        IssueCode.CANDIDATE_PROVENANCE_MISSING,
                        f"graph records {key}={recorded!r}, expected {expected!r}",
                        None,
                        "error",
                    )
                )
                provenance_ok = False

        if source is None:
            issues.append(
                (
                    IssueCode.CANDIDATE_PROVENANCE_MISSING,
                    "no independent candidate source evidence is available",
                    None,
                    "error",
                )
            )
            provenance_ok = False
        else:
            if source.candidate_id != contract.candidate_id:
                issues.append(
                    (
                        IssueCode.CANDIDATE_IDENTITY_MISMATCH,
                        f"candidate source is {source.candidate_id!r}, contract "
                        f"is {contract.candidate_id!r}",
                        None,
                        "error",
                    )
                )
                provenance_ok = False
            if source.generation_round != contract.generation_round:
                issues.append(
                    (
                        IssueCode.CANDIDATE_ROUND_MIX,
                        f"candidate source round is {source.generation_round}, "
                        f"contract round is {contract.generation_round}",
                        None,
                        "error",
                    )
                )
                round_ok = False
            if (
                contract.geometry_sha256 is not None
                and source.geometry_sha256 != contract.geometry_sha256
            ):
                issues.append(
                    (
                        IssueCode.CANDIDATE_SOURCE_GEOMETRY_MISMATCH,
                        f"candidate source geometry hash is "
                        f"{source.geometry_sha256!r}, contract is "
                        f"{contract.geometry_sha256!r}",
                        None,
                        "error",
                    )
                )
                geometry_ok = False
            for field_name, source_value, contract_value in (
                (
                    "connector_family",
                    source.connector_family,
                    contract.entry.connector_family,
                ),
                (
                    "staging_endpoint_id",
                    source.staging_endpoint_id,
                    contract.entry.staging_endpoint_id,
                ),
            ):
                if source_value != contract_value:
                    issues.append(
                        (
                            IssueCode.CANDIDATE_PARAMETER_MISMATCH,
                            f"candidate source {field_name}={source_value!r}, "
                            f"contract={contract_value!r}",
                            None,
                            "error",
                        )
                    )
                    parameter_ok = False
            for field_name, source_value, contract_value in (
                (
                    "turn_radius_m",
                    source.turn_radius_m,
                    contract.entry.turn_radius_m,
                ),
                (
                    "entry_direction_deg",
                    source.entry_direction_deg,
                    contract.entry.entry_direction_deg,
                ),
            ):
                if (
                    source_value is None
                    or contract_value is None
                    or abs(float(source_value) - float(contract_value)) > 1e-6
                ):
                    issues.append(
                        (
                            IssueCode.CANDIDATE_PARAMETER_MISMATCH,
                            f"candidate source {field_name}={source_value!r}, "
                            f"contract={contract_value!r}",
                            None,
                            "error",
                        )
                    )
                    parameter_ok = False
            if source.entry_route is None:
                issues.append(
                    (
                        IssueCode.CANDIDATE_GEOMETRY_MISSING,
                        "candidate source carries no EntryRoute geometry",
                        None,
                        "error",
                    )
                )
                geometry_ok = False
            else:
                try:
                    source_geometry = EntryRouteGeometry.from_metadata(
                        source.entry_route
                    )
                except Exception as error:  # noqa: BLE001 - explicit evidence failure
                    issues.append(
                        (
                            IssueCode.CANDIDATE_SOURCE_GEOMETRY_INVALID,
                            f"candidate source EntryRoute is invalid: "
                            f"{type(error).__name__}: {error}",
                            None,
                            "error",
                        )
                    )
                    geometry_ok = False
                else:
                    if source_geometry.canonical_sha256 != contract.geometry_sha256:
                        issues.append(
                            (
                                IssueCode.CANDIDATE_SOURCE_GEOMETRY_MISMATCH,
                                "the independent candidate source geometry does "
                                "not match the contract geometry hash",
                                None,
                                "error",
                            )
                        )
                        geometry_ok = False
                    if contract.entry.geometry is not None:
                        for difference in contract.entry.geometry.differences(
                            source_geometry
                        ):
                            issues.append(
                                (
                                    self._geometry_issue_code(difference),
                                    f"candidate source geometry differs at "
                                    f"{difference!r}",
                                    None,
                                    "error",
                                )
                            )
                            geometry_ok = False
            provenance = contract.provenance.to_metadata()
            source_evidence = dict(source.evidence or {})
            for key in (
                "scene_id",
                "ego_actor_id",
                "ego_frame",
                "occupancy_source_run_id",
                "occupancy_frame_before",
                "occupancy_frame_after",
                "occupancy_status_digest",
                "target_registration_id",
                "generation_round",
            ):
                if source_evidence.get(key) != provenance.get(key):
                    issues.append(
                        (
                            IssueCode.CANDIDATE_EVIDENCE_MISMATCH,
                            f"candidate source evidence {key}="
                            f"{source_evidence.get(key)!r}, contract="
                            f"{provenance.get(key)!r}",
                            None,
                            "error",
                        )
                    )
                    provenance_ok = False

        for node in graph.nodes:
            if node.metadata.get("candidate_contract_id") != contract.contract_id:
                issues.append(
                    (
                        IssueCode.CANDIDATE_PROVENANCE_MISSING,
                        f"node records candidate contract "
                        f"{node.metadata.get('candidate_contract_id')!r}, "
                        f"expected {contract.contract_id!r}",
                        node.node_id,
                        "error",
                    )
                )
                provenance_ok = False
            if node.metadata.get("candidate_id") != contract.candidate_id:
                issues.append(
                    (
                        IssueCode.CANDIDATE_IDENTITY_MISMATCH,
                        f"node candidate id is "
                        f"{node.metadata.get('candidate_id')!r}, expected "
                        f"{contract.candidate_id!r}",
                        node.node_id,
                        "error",
                    )
                )
                provenance_ok = False
            if (
                node.metadata.get("candidate_generation_round")
                != contract.generation_round
            ):
                issues.append(
                    (
                        IssueCode.CANDIDATE_ROUND_MIX,
                        f"node generation round is "
                        f"{node.metadata.get('candidate_generation_round')!r}, "
                        f"contract round is {contract.generation_round}",
                        node.node_id,
                        "error",
                    )
                )
                round_ok = False
            if (
                contract.geometry_sha256 is not None
                and node.metadata.get("candidate_geometry_sha256")
                != contract.geometry_sha256
            ):
                issues.append(
                    (
                        IssueCode.CANDIDATE_NODE_HASH_MISMATCH,
                        "node-stored candidate geometry hash does not match the "
                        "contract hash",
                        node.node_id,
                        "error",
                    )
                )
                geometry_ok = False

            names = node_parameter_names(node.node_id, node.skill_id)
            if not names:
                continue
            parameters = node.metadata.get("candidate_parameters")
            if not isinstance(parameters, Mapping):
                issues.append(
                    (
                        IssueCode.CANDIDATE_PARAMETER_MISSING,
                        "candidate-bearing node carries no candidate_parameters",
                        node.node_id,
                        "error",
                    )
                )
                parameter_ok = False
            else:
                for name in names:
                    expected = getattr(contract, name).to_metadata()
                    actual = parameters.get(name)
                    if actual is None:
                        issues.append(
                            (
                                IssueCode.CANDIDATE_PARAMETER_MISSING,
                                f"node carries no {name!r} candidate parameters",
                                node.node_id,
                                "error",
                            )
                        )
                        parameter_ok = False
                    elif actual != expected:
                        differing = self._metadata_difference_keys(expected, actual)
                        issues.append(
                            (
                                IssueCode.CANDIDATE_PARAMETER_MISMATCH,
                                f"node {name!r} candidate parameters differ at "
                                f"{differing}",
                                node.node_id,
                                "error",
                            )
                        )
                        parameter_ok = False
            if "entry" in names or node.node_id in (
                "plan_approach",
                "plan_connector",
            ):
                node_geometry_payload = node.metadata.get(
                    "candidate_entry_geometry"
                )
                if node_geometry_payload is None:
                    issues.append(
                        (
                            IssueCode.CANDIDATE_GEOMETRY_MISSING,
                            "node carries no candidate_entry_geometry",
                            node.node_id,
                            "error",
                        )
                    )
                    geometry_ok = False
                else:
                    try:
                        node_geometry = EntryRouteGeometry.from_metadata(
                            node_geometry_payload
                        )
                    except Exception as error:  # noqa: BLE001
                        issues.append(
                            (
                                IssueCode.CANDIDATE_GEOMETRY_INVALID,
                                f"node EntryRoute is invalid: "
                                f"{type(error).__name__}: {error}",
                                node.node_id,
                                "error",
                            )
                        )
                        geometry_ok = False
                    else:
                        if contract.entry.geometry is None:
                            issues.append(
                                (
                                    IssueCode.CANDIDATE_GEOMETRY_MISSING,
                                    "the contract has no EntryRoute geometry",
                                    node.node_id,
                                    "error",
                                )
                            )
                            geometry_ok = False
                        else:
                            for difference in contract.entry.geometry.differences(
                                node_geometry
                            ):
                                issues.append(
                                    (
                                        self._geometry_issue_code(difference),
                                        f"node EntryRoute differs at "
                                        f"{difference!r}",
                                        node.node_id,
                                        "error",
                                    )
                                )
                                geometry_ok = False
                            if (
                                node_geometry.canonical_sha256
                                != contract.geometry_sha256
                            ):
                                issues.append(
                                    (
                                        IssueCode.CANDIDATE_NODE_HASH_MISMATCH,
                                        "node EntryRoute canonical hash does not "
                                        "match the contract geometry hash",
                                        node.node_id,
                                        "error",
                                    )
                                )
                                geometry_ok = False

        checks["candidate_parameter_consistency"] = parameter_ok
        checks["candidate_geometry_consistency"] = geometry_ok
        checks["candidate_provenance"] = provenance_ok
        checks["candidate_round_consistency"] = round_ok
        return issues, checks

    def validate(self, graph: SkillGraph) -> ValidationResult:
        if not isinstance(graph, SkillGraph):
            raise TypeError("graph must be a SkillGraph")
        issues: list[ValidationIssue] = []
        checks: dict[str, bool] = {}
        node_errors: dict[str, list[str]] = {}

        def add(
            code: str,
            message: str,
            *,
            node_id: Optional[str] = None,
            severity: str = "error",
        ) -> None:
            issues.append(
                ValidationIssue(code=code, message=message, node_id=node_id, severity=severity)
            )
            if severity == "error" and node_id is not None:
                node_errors.setdefault(node_id, []).append(code)

        contracts: dict[str, SkillContract] = {}

        # -- 1. structural DAG -----------------------------------------
        try:
            order = graph.topological_order()
            checks["dag"] = True
        except Exception as error:
            checks["dag"] = False
            add("DAG_INVALID", str(error))
            order = graph.node_ids

        # -- 2. skill existence / version / status ---------------------
        for node in graph.nodes:
            contract = self.registry.try_get(node.skill_id)
            if contract is None:
                add(
                    IssueCode.UNKNOWN_SKILL,
                    f"skill {node.skill_id!r} is not registered",
                    node_id=node.node_id,
                )
                continue
            contracts[node.node_id] = contract
            if not self.registry.supports_version(node.skill_id, node.skill_version):
                add(
                    IssueCode.VERSION_MISMATCH,
                    f"node requests {node.skill_id}@{node.skill_version}; "
                    f"registry has {contract.version}",
                    node_id=node.node_id,
                )
            if contract.status == SkillStatus.UNAVAILABLE:
                add(
                    IssueCode.SKILL_UNAVAILABLE,
                    f"skill {node.skill_id!r} is unavailable",
                    node_id=node.node_id,
                )
            elif contract.status == SkillStatus.DECLARED:
                add(
                    IssueCode.SKILL_NOT_EXECUTABLE,
                    f"skill {node.skill_id!r} is declared but has no callable "
                    "implementation; the graph cannot execute this node",
                    node_id=node.node_id,
                    severity="warning",
                )
            if (
                contract.execution_mode == SkillMode.MOTION
                and node.node_id in graph.entry_node_ids
            ):
                add(
                    IssueCode.MOTION_ENTRY_NODE,
                    "a motion node may not be a graph entry node",
                    node_id=node.node_id,
                )

        # -- 3. graph-level authorization claim ------------------------
        gear = graph.metadata.get("gear_transitions") or {}
        if int(gear.get("count") or 0) > 0:
            reverse_contract = self.registry.try_get("vln.motion.reverse")
            reverse_verified = (
                reverse_contract is not None
                and reverse_contract.status in SkillStatus.EXECUTABLE
            )
            if not reverse_verified:
                add(
                    IssueCode.SKILL_NOT_EXECUTABLE,
                    "the route contains a gear transition but no verified "
                    "executable reverse skill contract is registered "
                    "(vln.motion.reverse); the graph is not executable",
                )
            elif (
                str(gear.get("reverse_skill_contract") or "")
                != "REGISTERED_COMPOSED"
            ):
                add(
                    IssueCode.SKILL_NOT_EXECUTABLE,
                    "the route contains a gear transition and the registered "
                    "reverse contract is not composed into this graph",
                )
        if graph.metadata.get("kernel_authorization_granted"):
            add(
                IssueCode.AUTHORIZATION_PRECLAIMED,
                "a composed graph may not pre-claim Agent-Kernel authorization",
            )
        for node in graph.nodes:
            if node.metadata.get("kernel_authorization_granted"):
                add(
                    IssueCode.AUTHORIZATION_PRECLAIMED,
                    "a node may not pre-claim Agent-Kernel authorization",
                    node_id=node.node_id,
                )

        # -- 4. input bindings -----------------------------------------
        context_types_checked = bool(self.context_types)
        for node in graph.nodes:
            contract = contracts.get(node.node_id)
            if contract is None:
                continue
            bound_ports = {binding.port for binding in node.inputs}
            for port in contract.required_inputs:
                if port.name not in bound_ports:
                    add(
                        IssueCode.INPUT_MISSING,
                        f"required input {port.name!r} ({port.type}) is not bound",
                        node_id=node.node_id,
                    )
            for binding in node.inputs:
                port = contract.input_port(binding.port)
                if port is None:
                    add(
                        IssueCode.INPUT_UNKNOWN_PORT,
                        f"port {binding.port!r} is not declared by the skill",
                        node_id=node.node_id,
                    )
                    continue
                if binding.kind == BindingKind.LITERAL:
                    if not literal_type_ok(binding.ref, port.type):
                        add(
                            IssueCode.INPUT_LITERAL_TYPE,
                            f"literal for {binding.port!r} does not satisfy "
                            f"{port.type}",
                            node_id=node.node_id,
                        )
                elif binding.kind == BindingKind.CONTEXT:
                    if self.context_types:
                        declared = self.context_types.get(str(binding.ref))
                        if declared is None:
                            add(
                                IssueCode.CONTEXT_TYPE_UNKNOWN,
                                f"context path {binding.ref!r} has no declared type",
                                node_id=node.node_id,
                                severity="warning",
                            )
                            context_types_checked = False
                        elif not types_compatible(declared, port.type):
                            add(
                                IssueCode.INPUT_TYPE_MISMATCH,
                                f"context {binding.ref!r} is {declared}, port "
                                f"{binding.port!r} requires {port.type}",
                                node_id=node.node_id,
                            )
                else:  # node output
                    source_id = binding.source_node_id or ""
                    source_output = binding.source_output or ""
                    source_node = next(
                        (item for item in graph.nodes if item.node_id == source_id),
                        None,
                    )
                    if source_node is None:
                        add(
                            IssueCode.BINDING_NODE_UNKNOWN,
                            f"binding references unknown node {source_id!r}",
                            node_id=node.node_id,
                        )
                        continue
                    dependencies = graph.transitive_dependencies(node.node_id)
                    if source_id not in dependencies:
                        add(
                            IssueCode.ILLEGAL_BINDING_ORDER,
                            f"node binds {binding.ref!r} but does not depend on "
                            f"{source_id!r}",
                            node_id=node.node_id,
                        )
                    source_contract = contracts.get(source_id)
                    if source_contract is None:
                        continue
                    output_port = source_contract.output_port(source_output)
                    if output_port is None:
                        add(
                            IssueCode.BINDING_OUTPUT_UNKNOWN,
                            f"node {source_id!r} has no output {source_output!r}",
                            node_id=node.node_id,
                        )
                        continue
                    if not types_compatible(output_port.type, port.type):
                        add(
                            IssueCode.INPUT_TYPE_MISMATCH,
                            f"{binding.ref!r} produces {output_port.type}, port "
                            f"{binding.port!r} requires {port.type}",
                            node_id=node.node_id,
                        )

        # -- 5. preconditions -----------------------------------------
        for node in graph.nodes:
            contract = contracts.get(node.node_id)
            if contract is None:
                continue
            for requirement in contract.preconditions:
                fact = self.facts.get(requirement.code)
                if fact is None or fact == "UNKNOWN":
                    add(
                        IssueCode.PRECONDITION_UNKNOWN,
                        f"precondition {requirement.code!r} is not established",
                        node_id=node.node_id,
                    )
                elif not _satisfied(fact):
                    add(
                        IssueCode.PRECONDITION_UNSATISFIED,
                        f"precondition {requirement.code!r} is {fact}",
                        node_id=node.node_id,
                    )

        # -- 5a. scoped evidence requirements -------------------------
        # Only an explicitly SATISFIED requirement may be ignored. Unknown,
        # unresolved, conflicting and untrusted-clear claims keep the graph
        # blocked. Requirements are scoped to named nodes; a malformed scope is
        # itself a validation error (fail closed).
        requirement_ids: set[str] = set()
        for requirement in self.evidence_requirements:
            requirement_id = requirement.requirement_id
            if requirement_id in requirement_ids:
                add(
                    IssueCode.EVIDENCE_REQUIREMENT_DUPLICATE,
                    f"evidence requirement {requirement_id!r} is declared more "
                    "than once",
                )
                continue
            requirement_ids.add(requirement_id)
            unknown_nodes = [
                node_id
                for node_id in requirement.node_ids
                if node_id not in graph.node_ids
            ]
            if unknown_nodes:
                add(
                    IssueCode.EVIDENCE_REQUIREMENT_UNKNOWN_NODE,
                    f"evidence requirement {requirement_id!r} targets unknown "
                    f"nodes {sorted(unknown_nodes)}",
                )
            if requirement.status == EvidenceRequirementStatus.SATISFIED:
                continue
            reason_text = ", ".join(requirement.reasons) or requirement.status
            if requirement.node_ids:
                for node_id in requirement.node_ids:
                    if node_id not in graph.node_ids:
                        continue
                    add(
                        IssueCode.EVIDENCE_REQUIREMENT_UNRESOLVED,
                        f"evidence requirement {requirement_id!r} is "
                        f"{requirement.status}: {reason_text}",
                        node_id=node_id,
                    )
            else:
                add(
                    IssueCode.EVIDENCE_REQUIREMENT_UNRESOLVED,
                    f"evidence requirement {requirement_id!r} is "
                    f"{requirement.status}: {reason_text}",
                )
        if self.evidence_requirements:
            checks["evidence_requirements"] = all(
                requirement.status == EvidenceRequirementStatus.SATISFIED
                for requirement in self.evidence_requirements
            )

        # -- 5b. real planner evidence --------------------------------
        if self.planning is not None:
            approach = self.planning.approach
            approach_node = next(
                (node for node in graph.nodes if node.node_id == "plan_approach"),
                None,
            )
            if approach is not None and approach_node is not None:
                if approach.planner != approach_node.skill_id:
                    add(
                        IssueCode.PLAN_SELECTED_SKILL_MISMATCH,
                        f"planner evidence was produced by {approach.planner!r} "
                        f"but the graph uses {approach_node.skill_id!r}",
                        node_id=approach_node.node_id,
                    )
                if not approach.feasible:
                    add(
                        IssueCode.PLAN_INFEASIBLE,
                        f"{approach.planner} found no feasible endpoint "
                        f"({approach.feasible_count}/{approach.candidate_count})",
                        node_id=approach_node.node_id,
                    )
                elif approach.joint_entry_ok is False:
                    add(
                        IssueCode.PLAN_JOINT_ENTRY_FAILED,
                        "the selected approach endpoint did not pass the joint "
                        "Alignment/Entry audit",
                        node_id=approach_node.node_id,
                    )
            connector_node = next(
                (node for node in graph.nodes if node.node_id == "plan_connector"),
                None,
            )
            if connector_node is not None and self.planning.connectors:
                verdict = self.planning.connectors.get(connector_node.skill_id)
                if verdict is None:
                    add(
                        IssueCode.PLAN_CONNECTOR_NOT_EVALUATED,
                        f"no real planner verdict exists for "
                        f"{connector_node.skill_id!r}",
                        node_id=connector_node.node_id,
                    )
                elif not verdict.feasible:
                    add(
                        IssueCode.PLAN_INFEASIBLE,
                        f"{verdict.planner} found no feasible connector "
                        f"({verdict.feasible_count}/{verdict.candidate_count})",
                        node_id=connector_node.node_id,
                    )
            geometry_node = next(
                (
                    node
                    for node in graph.nodes
                    if node.node_id == "derive_entry_geometry"
                ),
                None,
            )
            if (
                geometry_node is not None
                and self.planning.geometry is not None
                and not self.planning.geometry.feasible
            ):
                add(
                    IssueCode.PLAN_GEOMETRY_NOT_PRODUCTION,
                    "the Entry geometry planner produced no production-ready "
                    f"candidate ({self.planning.geometry.feasible_count}/"
                    f"{self.planning.geometry.candidate_count})",
                    node_id=geometry_node.node_id,
                )
            joint = self.planning.joint
            if joint is not None:
                if not joint.feasible:
                    add(
                        IssueCode.JOINT_PLAN_INFEASIBLE,
                        f"joint candidate {joint.candidate_id} is infeasible: "
                        + (", ".join(joint.rejection_reasons) or "no reason recorded"),
                    )
                if not joint.complete:
                    add(
                        IssueCode.JOINT_PLAN_INCOMPLETE,
                        f"joint candidate {joint.candidate_id} is missing a "
                        "connector/approach/alignment/entry result",
                    )
                if approach_node is None:
                    add(
                        IssueCode.JOINT_PLAN_MISSING_APPROACH,
                        "a joint candidate requires a plan_approach node",
                    )
                recorded = graph.metadata.get("joint_candidate_id")
                if recorded != joint.candidate_id:
                    add(
                        IssueCode.JOINT_PLAN_CANDIDATE_MISMATCH,
                        f"the graph records joint candidate {recorded!r}, "
                        f"evidence is {joint.candidate_id!r}",
                    )
                for node in graph.nodes:
                    if node.metadata.get("joint_candidate_id") != joint.candidate_id:
                        add(
                            IssueCode.JOINT_PLAN_CANDIDATE_MISMATCH,
                            f"node records joint candidate "
                            f"{node.metadata.get('joint_candidate_id')!r}, "
                            f"evidence is {joint.candidate_id!r}",
                            node_id=node.node_id,
                        )
                if joint.connector_planner and connector_node is not None:
                    if connector_node.skill_id != joint.connector_planner:
                        add(
                            IssueCode.JOINT_PLAN_SKILL_MISMATCH,
                            f"joint connector planner is "
                            f"{joint.connector_planner!r}, graph uses "
                            f"{connector_node.skill_id!r}",
                            node_id=connector_node.node_id,
                        )
                # A skill that declares the planner hand-off port must receive
                # the selected candidate; composition may not silently fall
                # back to ranking another endpoint.
                approach_contract = (
                    None
                    if approach_node is None
                    else contracts.get(approach_node.node_id)
                )
                if approach_contract is not None and any(
                    port.name == "joint_candidate"
                    for port in approach_contract.input_schema
                ):
                    handoff = approach_node.binding("joint_candidate")
                    if (
                        handoff is None
                        or handoff.kind != BindingKind.CONTEXT
                        or handoff.ref != "scene.joint_candidate"
                    ):
                        add(
                            IssueCode.JOINT_PLAN_NOT_CONSUMED,
                            "plan_approach declares a joint candidate hand-off "
                            "but is not bound to scene.joint_candidate",
                            node_id=approach_node.node_id,
                        )
                motion_node = next(
                    (
                        node
                        for node in graph.nodes
                        if node.node_id == "execute_approach"
                    ),
                    None,
                )
                motion_contract = (
                    None
                    if motion_node is None
                    else contracts.get(motion_node.node_id)
                )
                if motion_contract is not None and any(
                    port.name == "joint_execution_plan_path"
                    for port in motion_contract.input_schema
                ):
                    trajectory = motion_node.binding("joint_execution_plan_path")
                    if (
                        trajectory is None
                        or trajectory.kind != BindingKind.NODE
                        or trajectory.ref
                        != "plan_approach.joint_execution_plan_path"
                    ):
                        add(
                            IssueCode.JOINT_EXECUTION_PLAN_NOT_CONSUMED,
                            "execute_approach declares a joint execution plan "
                            "input but does not consume the selected candidate "
                            "trajectory from plan_approach",
                            node_id=motion_node.node_id,
                        )
            checks["joint_plan"] = (
                self.planning.joint is not None
                and self.planning.joint.feasible
                and self.planning.joint.complete
            )
            candidate_issues, candidate_checks = self._candidate_contract_issues(
                graph, contracts
            )
            for code, message, node_id, severity in candidate_issues:
                add(code, message, node_id=node_id, severity=severity)
            checks.update(candidate_checks)
            binding_issues, binding_checks = (
                self._entry_candidate_binding_issues(graph)
            )
            for code, message, node_id, severity in binding_issues:
                add(code, message, node_id=node_id, severity=severity)
            checks.update(binding_checks)

        # -- 6. failure branches --------------------------------------
        for node in graph.nodes:
            contract = contracts.get(node.node_id)
            if contract is None:
                continue
            for branch in node.branches:
                if branch.on_failure not in contract.failure_states:
                    add(
                        IssueCode.BRANCH_UNKNOWN_STATE,
                        f"branch handles {branch.on_failure!r}, which the skill "
                        "does not declare",
                        node_id=node.node_id,
                    )
                if branch.target_node_id is not None:
                    target = next(
                        (item for item in graph.nodes if item.node_id == branch.target_node_id),
                        None,
                    )
                    if target is None:
                        add(
                            IssueCode.BRANCH_TARGET_UNKNOWN,
                            f"branch target {branch.target_node_id!r} is not in "
                            "the graph",
                            node_id=node.node_id,
                        )
                    else:
                        target_contract = contracts.get(target.node_id)
                        if branch.action == BranchAction.REOBSERVE:
                            if (
                                target_contract is not None
                                and target_contract.execution_mode != SkillMode.OBSERVE
                            ):
                                add(
                                    IssueCode.BRANCH_ACTION_MISMATCH,
                                    "a reobserve branch must target an observation "
                                    "skill",
                                    node_id=node.node_id,
                                )
                        elif branch.action == BranchAction.ALT_PLAN:
                            if (
                                target_contract is not None
                                and target_contract.execution_mode != SkillMode.COMPUTE
                            ):
                                add(
                                    IssueCode.BRANCH_ACTION_MISMATCH,
                                    "an alt_plan branch must target a compute skill",
                                    node_id=node.node_id,
                                )
                        elif branch.action == BranchAction.RETRY:
                            if target.node_id != node.node_id:
                                add(
                                    IssueCode.BRANCH_ACTION_MISMATCH,
                                    "a retry branch must target its own node",
                                    node_id=node.node_id,
                                )
                        if branch.target_node_id in graph.transitive_dependencies(node.node_id):
                            add(
                                IssueCode.BRANCH_BACKWARD_EDGE,
                                f"branch target {branch.target_node_id!r} is an "
                                "ancestor of this node",
                                node_id=node.node_id,
                            )
                        if (
                            branch.action != BranchAction.RETRY
                            and graph.dependents_of(target.node_id)
                        ):
                            add(
                                IssueCode.BRANCH_TARGET_HAS_DEPENDENTS,
                                f"branch target {target.node_id!r} has dependents; "
                                "a branch may only enter a sink recovery node",
                                node_id=node.node_id,
                            )

        # -- 7. unresolved evidence -----------------------------------
        unresolved = tuple(graph.metadata.get("unresolved_unknowns", ()))
        if unresolved:
            add(
                IssueCode.UNRESOLVED_UNKNOWN,
                "unresolved evidence gaps: " + ", ".join(str(item) for item in unresolved),
            )

        # -- 8. terminal verification / completion gate ---------------
        gate_nodes = [
            node
            for node in graph.nodes
            if contracts.get(node.node_id) is not None
            and contracts[node.node_id].terminal_role == TerminalRole.COMPLETION_GATE
        ]
        verification_nodes = [
            node
            for node in graph.nodes
            if contracts.get(node.node_id) is not None
            and contracts[node.node_id].terminal_role == TerminalRole.VERIFICATION
        ]
        if self.require_completion_gate:
            if not gate_nodes:
                add(
                    IssueCode.MISSING_COMPLETION_GATE,
                    "the graph has no terminal completion gate",
                )
            elif len(gate_nodes) > 1:
                add(
                    IssueCode.MULTIPLE_COMPLETION_GATES,
                    "the graph has more than one completion gate",
                )
            for gate in gate_nodes:
                if gate.node_id not in graph.terminal_node_ids:
                    add(
                        IssueCode.COMPLETION_GATE_NOT_TERMINAL,
                        "the completion gate must be a terminal node",
                        node_id=gate.node_id,
                    )
                dependencies = graph.transitive_dependencies(gate.node_id)
                if not any(item.node_id in dependencies for item in verification_nodes):
                    add(
                        IssueCode.COMPLETION_GATE_WITHOUT_VERIFICATION,
                        "the completion gate must depend on a final verification node",
                        node_id=gate.node_id,
                    )
        checks["terminal_completion_gate"] = bool(gate_nodes)
        checks["terminal_verification"] = bool(verification_nodes)

        # -- 9. per-node readiness ------------------------------------
        node_statuses: dict[str, str] = {}
        for node_id in order:
            node = graph.node(node_id)
            contract = contracts.get(node_id)
            if node_id in node_errors:
                codes = set(node_errors[node_id])
                if codes & {IssueCode.SKILL_NOT_EXECUTABLE}:
                    node_statuses[node_id] = NodeReadiness.NOT_EXECUTABLE
                elif codes & {
                    IssueCode.PRECONDITION_UNKNOWN,
                    IssueCode.PRECONDITION_UNSATISFIED,
                    IssueCode.EVIDENCE_REQUIREMENT_UNRESOLVED,
                }:
                    node_statuses[node_id] = NodeReadiness.BLOCKED_EVIDENCE
                else:
                    node_statuses[node_id] = NodeReadiness.BLOCKED_PRECONDITION
                continue
            if contract is not None and contract.status not in SkillStatus.EXECUTABLE:
                node_statuses[node_id] = NodeReadiness.NOT_EXECUTABLE
                continue
            blocked = [
                dependency
                for dependency in node.depends_on
                if node_statuses.get(dependency) != NodeReadiness.READY
            ]
            if blocked:
                node_statuses[node_id] = NodeReadiness.BLOCKED_DEPENDENCY
            else:
                node_statuses[node_id] = NodeReadiness.READY

        candidate_contract = (
            None if self.planning is None else self.planning.candidate_contract
        )
        if candidate_contract is not None and (
            not candidate_contract.feasible
            or not candidate_contract.parameter_complete
        ):
            if node_statuses and all(
                status == NodeReadiness.READY
                for status in node_statuses.values()
            ):
                add(
                    IssueCode.CANDIDATE_NOT_EXECUTABLE_BUT_GRAPH_READY,
                    "the final candidate is not feasible/parameter-complete "
                    "but every graph node is READY",
                )

        ok = not any(issue.severity == "error" for issue in issues)
        execution_ready = (
            ok
            and all(
                status == NodeReadiness.READY for status in node_statuses.values()
            )
        )
        checks["no_unresolved_unknowns"] = not unresolved
        checks["all_nodes_ready"] = all(
            status == NodeReadiness.READY for status in node_statuses.values()
        )
        checks["no_authorization_claim"] = not graph.metadata.get(
            "kernel_authorization_granted"
        )
        return ValidationResult(
            graph_id=graph.graph_id,
            ok=ok,
            execution_ready=execution_ready,
            issues=tuple(issues),
            node_statuses=node_statuses,
            checks=checks,
            context_types_checked=context_types_checked,
            graph_fingerprint=graph.fingerprint(),
        )
