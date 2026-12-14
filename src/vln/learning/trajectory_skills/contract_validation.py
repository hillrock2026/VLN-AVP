"""CAP-LEARN-02-04-02-02: validate evidence-only contract candidates with
the existing SkillGraphValidator.

The input is the CAP-LEARN-02-04-02-01 ``contract_candidates.json``. Each
candidate contract is reconstructed as the existing
:class:`vln.skills.contract.SkillContract` (not a parallel type), placed in a
minimal single-candidate :class:`vln.skills.graph.SkillGraph`, registered only
in an ephemeral in-memory :class:`vln.skills.registry.SkillRegistry`, and
validated by the real :class:`vln.skills.validator.SkillGraphValidator`.

Contract validity and execution availability are deliberately separated:

* a motion candidate has ``SkillStatus.UNAVAILABLE`` (no production
  interpreter/dispatch yet), so the validator reports ``SKILL_UNAVAILABLE``;
  that is an execution-availability note, not a structural contract error;
* an observation/non-motion candidate has ``SkillStatus.DECLARED``, so the
  validator reports ``SKILL_NOT_EXECUTABLE`` as a warning;
* a candidate is only ``VALIDATED`` when the real validator reports both
  ``ok`` and ``execution_ready`` with no note; otherwise the result is
  ``VALIDATED_WITH_NOTES`` or an explicit failure.

No production registry, Skill Library, Kernel session or vehicle motion is
touched.
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
from typing import Any, Mapping, Optional

from vln.skills.builtin import build_default_registry
from vln.skills.contract import (
    FailureState,
    PortSpec,
    Requirement,
    SkillContract,
    SkillContractError,
    SkillMode,
    SkillStatus,
    TerminalRole,
)
from vln.skills.graph import GraphStructureError, InputBinding, SkillGraph, SkillNode
from vln.skills.registry import SkillRegistry
from vln.skills.validator import SkillGraphValidator, ValidationResult

from .features import FEATURE_COLLECTION_SCHEMA
from .schema import (
    CONTRACT_VALIDATION_ALGORITHM,
    CONTRACT_VALIDATION_VERSION,
    SCHEMA_CANDIDATE_GENERATION_REPORT,
    SCHEMA_CANDIDATE_VALIDATION,
    SCHEMA_CANDIDATE_VALIDATION_REPORT,
    SCHEMA_CONTRACT_CANDIDATE,
    read_json,
    sha256_payload,
    utc_now,
    write_json_atomic,
)

VALIDATION_CONSTRUCTION_FAILED = "CONSTRUCTION_FAILED"
VALIDATION_CONTRACT_INVALID = "CONTRACT_INVALID"
VALIDATION_GRAPH_INVALID = "GRAPH_INVALID"
VALIDATION_VALIDATED = "VALIDATED"
VALIDATION_VALIDATED_WITH_NOTES = "VALIDATED_WITH_NOTES"
VALIDATION_UNSUPPORTED = "VALIDATION_UNSUPPORTED"
VALIDATION_STATUSES = (
    VALIDATION_CONSTRUCTION_FAILED,
    VALIDATION_CONTRACT_INVALID,
    VALIDATION_GRAPH_INVALID,
    VALIDATION_VALIDATED,
    VALIDATION_VALIDATED_WITH_NOTES,
    VALIDATION_UNSUPPORTED,
)

SOURCE_STATUSES = ("DISCOVERED", "PENDING_EVIDENCE", "BLOCKED")
_MOTION_CLASSES = ("MOTION", "NON_MOTION", "OBSERVATION")
_AVAILABILITY_CODES = {"SKILL_UNAVAILABLE", "SKILL_NOT_EXECUTABLE"}
_REQUIRED_FAILURE_STATES = {
    FailureState.OK,
    FailureState.INVALID_INPUT,
    FailureState.EXECUTION_FAILED,
}
_OBSERVE_SKILL_ID = "vln.scene.observe"
_GRAPH_TEMPLATE_SINGLE = "single_candidate_node"
_GRAPH_TEMPLATE_MOTION = "observe_then_motion"

_METRIC_ACCESSORS = {
    "path_length_m": lambda feature: feature["geometry"].get("path_length_m"),
    "displacement_m": lambda feature: feature["geometry"].get("displacement_m"),
    "heading_change_deg": lambda feature: feature["geometry"].get("heading_change_deg"),
    "duration_s": lambda feature: feature["geometry"].get("duration_s"),
    "mean_speed_mps": lambda feature: feature["geometry"].get("mean_speed_mps"),
    "max_speed_mps": lambda feature: feature["geometry"].get("max_speed_mps"),
    "min_boundary_clearance_m": lambda feature: _environment_min(
        feature, "boundary_clearance_m"
    ),
    "min_obstacle_clearance_m": lambda feature: _environment_min(
        feature, "obstacle_clearance_m"
    ),
    "max_bay_penetration_m": lambda feature: _environment_max(
        feature, "bay_penetration_m"
    ),
}


class ContractValidationError(ValueError):
    """The contract-candidate artifact cannot be validated."""


def _environment_min(feature: Mapping[str, Any], name: str) -> Optional[float]:
    entry = feature["environment"]["samples"].get(name) or {}
    return entry.get("min") if entry.get("available") else None


def _environment_max(feature: Mapping[str, Any], name: str) -> Optional[float]:
    entry = feature["environment"]["samples"].get(name) or {}
    return entry.get("max") if entry.get("available") else None


@lru_cache(maxsize=1)
def _builtin_observe_contract() -> SkillContract:
    contract = build_default_registry().try_get(_OBSERVE_SKILL_ID)
    if contract is None:
        raise ContractValidationError(
            f"builtin observation contract {_OBSERVE_SKILL_ID!r} is not available"
        )
    if contract.execution_mode != SkillMode.OBSERVE:
        raise ContractValidationError(
            f"{_OBSERVE_SKILL_ID!r} is not an observation skill"
        )
    return contract


# ----------------------------------------------------------------------
# Loading
# ----------------------------------------------------------------------


def _load_artifact(path: Path, schema: str, label: str) -> dict:
    payload = read_json(path)
    if not isinstance(payload, Mapping):
        raise ContractValidationError(f"{label} is missing or unreadable: {path}")
    if payload.get("schema") != schema:
        raise ContractValidationError(
            f"{label} schema mismatch at {path}: {payload.get('schema')!r}"
        )
    return dict(payload)


def load_contract_candidates(input_root: str | Path) -> dict:
    """Load and cross-check the 02-04-02-01 contract candidate artifact."""

    root = Path(input_root).resolve()
    if not root.is_dir():
        raise ContractValidationError(f"input root does not exist: {root}")
    payload = _load_artifact(
        root / "contract_candidates.json", SCHEMA_CONTRACT_CANDIDATE, "contract_candidates.json"
    )
    records = payload.get("candidates")
    if not isinstance(records, list) or not records:
        raise ContractValidationError("contract_candidates.json contains no candidates")
    dataset_sha = payload.get("input_dataset_sha256")
    if not isinstance(dataset_sha, str) or not dataset_sha:
        raise ContractValidationError("contract_candidates.json has no input_dataset_sha256")
    candidate_ids: set[str] = set()
    for record in records:
        if not isinstance(record, Mapping):
            raise ContractValidationError("contract candidate entry is not an object")
        if record.get("schema") != SCHEMA_CONTRACT_CANDIDATE:
            raise ContractValidationError(
                f"candidate schema mismatch: {record.get('schema')!r}"
            )
        candidate_id = record.get("source_candidate_id")
        if not isinstance(candidate_id, str) or not candidate_id:
            raise ContractValidationError("candidate has no source_candidate_id")
        if candidate_id in candidate_ids:
            raise ContractValidationError(f"duplicate source_candidate_id {candidate_id!r}")
        candidate_ids.add(candidate_id)
        if record.get("input_dataset_sha256") != dataset_sha:
            raise ContractValidationError(
                f"candidate {candidate_id} input_dataset_sha256 does not match the artifact"
            )

    generation_report = read_json(root / "candidate_generation_report.json")
    report_checked = False
    if isinstance(generation_report, Mapping):
        if generation_report.get("schema") != SCHEMA_CANDIDATE_GENERATION_REPORT:
            raise ContractValidationError(
                "candidate_generation_report.json schema mismatch"
            )
        report_sha = (generation_report.get("input") or {}).get("dataset_sha256")
        if report_sha != dataset_sha:
            raise ContractValidationError(
                "candidate_generation_report dataset_sha256 does not match "
                "contract_candidates.json"
            )
        report_checked = True

    return {
        "root": root,
        "payload": payload,
        "records": [dict(item) for item in records],
        "dataset_sha256": dataset_sha,
        "generation_report": dict(generation_report) if isinstance(generation_report, Mapping) else None,
        "generation_report_checked": report_checked,
    }


@lru_cache(maxsize=8)
def _source_features(source_root: str) -> Optional[dict[str, dict]]:
    path = Path(source_root) / "features.json"
    payload = read_json(path)
    if not isinstance(payload, Mapping):
        return None
    if payload.get("schema") != FEATURE_COLLECTION_SCHEMA:
        return None
    features = payload.get("features")
    if not isinstance(features, list):
        return None
    return {
        feature["feature_id"]: dict(feature)
        for feature in features
        if isinstance(feature, Mapping) and isinstance(feature.get("feature_id"), str)
    }


# ----------------------------------------------------------------------
# Contract adapter and evidence audits
# ----------------------------------------------------------------------


def contract_from_candidate_spec(spec: Mapping[str, Any]) -> SkillContract:
    """Build the existing SkillContract type from a candidate contract spec."""

    return SkillContract(
        skill_id=str(spec["skill_id"]),
        name=str(spec["name"]),
        version=str(spec["version"]),
        description=str(spec["description"]),
        input_schema=tuple(
            PortSpec(
                name=str(item["name"]),
                type=str(item["type"]),
                required=bool(item.get("required", True)),
                description=str(item.get("description", "")),
            )
            for item in spec.get("input_schema", [])
        ),
        output_schema=tuple(
            PortSpec(
                name=str(item["name"]),
                type=str(item["type"]),
                required=bool(item.get("required", True)),
                description=str(item.get("description", "")),
            )
            for item in spec.get("output_schema", [])
        ),
        preconditions=tuple(
            Requirement(
                code=str(item["code"]),
                description=str(item.get("description", "")),
            )
            for item in spec.get("preconditions", [])
        ),
        postconditions=tuple(
            Requirement(
                code=str(item["code"]),
                description=str(item.get("description", "")),
            )
            for item in spec.get("postconditions", [])
        ),
        failure_states=frozenset(str(item) for item in spec.get("failure_states", [])),
        required_capabilities=tuple(
            str(item) for item in spec.get("required_capabilities", [])
        ),
        execution_mode=str(spec.get("execution_mode", SkillMode.COMPUTE)),
        implementation_reference=str(spec.get("implementation_reference", "")),
        implementation=None,
        status=str(spec.get("status", SkillStatus.DECLARED)),
        existing_stage=spec.get("existing_stage"),
        terminal_role=str(spec.get("terminal_role", TerminalRole.NONE)),
        kernel_capability=spec.get("kernel_capability"),
        metadata=dict(spec.get("metadata") or {}),
    )


def _audit_parameters(
    record: Mapping[str, Any], warnings: list[dict]
) -> dict:
    errors: list[dict] = []
    parameters = record.get("parameters")
    if not isinstance(parameters, list):
        return {"ok": False, "errors": [{"code": "parameters_missing", "detail": ""}], "warnings": warnings}
    ranges = record.get("parameter_ranges") or {}
    if ranges.get("validated") != "NOT_ESTABLISHED":
        errors.append(
            {
                "code": "validated_range_overclaimed",
                "detail": repr(ranges.get("validated")),
            }
        )
    if ranges.get("safe_operating") != "NOT_ESTABLISHED":
        errors.append(
            {
                "code": "safe_range_overclaimed",
                "detail": repr(ranges.get("safe_operating")),
            }
        )
    evidence = record.get("evidence") or {}
    evidence_refs = set(evidence.get("feature_refs") or [])
    source_root = record.get("source_artifact_root")
    source_features = _source_features(str(source_root)) if source_root else None
    if source_features is None:
        warnings.append(
            {
                "code": "source_features_unavailable",
                "detail": "parameter values were not re-read from 02-04-01 features.json",
            }
        )
    for parameter in parameters:
        if not isinstance(parameter, Mapping):
            errors.append({"code": "parameter_not_an_object", "detail": ""})
            continue
        name = parameter.get("name")
        if name not in _METRIC_ACCESSORS:
            errors.append({"code": "unknown_parameter", "detail": repr(name)})
            continue
        if parameter.get("validated_range") is not None:
            errors.append({"code": "validated_range_overclaimed", "detail": str(name)})
        if parameter.get("safe_operating_range") is not None:
            errors.append({"code": "safe_range_overclaimed", "detail": str(name)})
        observed_min = parameter.get("observed_min")
        observed_max = parameter.get("observed_max")
        representative = parameter.get("observed_representative")
        count = parameter.get("observed_member_count")
        if not all(isinstance(value, (int, float)) for value in (observed_min, observed_max, representative)):
            errors.append({"code": "parameter_value_missing", "detail": str(name)})
            continue
        if not isinstance(count, int) or count < 1:
            errors.append({"code": "parameter_count_invalid", "detail": str(name)})
            continue
        if not (float(observed_min) <= float(representative) <= float(observed_max)):
            errors.append({"code": "parameter_representative_out_of_range", "detail": str(name)})
        parameterizable = parameter.get("parameterizable")
        expected_parameterizable = count >= 2 and float(observed_max) > float(observed_min)
        if parameterizable is not expected_parameterizable:
            errors.append(
                {
                    "code": "parameterizable_flag_inconsistent",
                    "detail": f"{name}: {parameterizable!r}",
                }
            )
        refs = set(parameter.get("source_feature_refs") or [])
        if not refs or not refs <= evidence_refs:
            errors.append(
                {"code": "parameter_source_refs_not_in_evidence", "detail": str(name)}
            )
        if refs and len(refs) != count:
            errors.append(
                {"code": "parameter_source_ref_count_mismatch", "detail": str(name)}
            )
        if source_features is not None and refs:
            values = [
                _METRIC_ACCESSORS[name](source_features[feature_id])
                for feature_id in refs
                if feature_id in source_features
                and _METRIC_ACCESSORS[name](source_features[feature_id]) is not None
            ]
            if len(values) != count:
                errors.append(
                    {"code": "parameter_feature_values_missing", "detail": str(name)}
                )
            elif (
                abs(min(values) - float(observed_min)) > 1e-6
                or abs(max(values) - float(observed_max)) > 1e-6
            ):
                errors.append(
                    {"code": "parameter_range_not_supported_by_features", "detail": str(name)}
                )
    return {"ok": not errors, "errors": errors, "warnings": warnings}


def _audit_contract(
    record: Mapping[str, Any], contract: SkillContract
) -> dict:
    errors: list[dict] = []
    warnings: list[dict] = []
    if contract.skill_id != record.get("proposed_skill_id"):
        errors.append({"code": "skill_id_mismatch", "detail": contract.skill_id})
    if contract.version != record.get("version"):
        errors.append({"code": "version_mismatch", "detail": contract.version})
    if contract.terminal_role != TerminalRole.NONE:
        errors.append({"code": "unexpected_terminal_role", "detail": contract.terminal_role})
    motion_class = record.get("motion_class")
    if motion_class not in _MOTION_CLASSES:
        errors.append({"code": "unsupported_motion_class", "detail": repr(motion_class)})
    if motion_class == "MOTION":
        if contract.execution_mode != SkillMode.MOTION:
            errors.append({"code": "motion_mode_mismatch", "detail": contract.execution_mode})
        if not contract.kernel_capability:
            errors.append({"code": "motion_kernel_capability_missing", "detail": ""})
        if contract.status not in (SkillStatus.UNAVAILABLE, SkillStatus.DELEGATED):
            errors.append({"code": "motion_status_not_evidence_only", "detail": contract.status})
    elif motion_class in ("NON_MOTION", "OBSERVATION"):
        if contract.execution_mode != SkillMode.OBSERVE:
            errors.append({"code": "non_motion_mode_mismatch", "detail": contract.execution_mode})
        if contract.kernel_capability is not None:
            errors.append({"code": "non_motion_kernel_capability_present", "detail": ""})
        if contract.status not in (SkillStatus.DECLARED, SkillStatus.UNAVAILABLE):
            errors.append({"code": "non_motion_status_not_evidence_only", "detail": contract.status})

    required = set(contract.failure_states)
    if not _REQUIRED_FAILURE_STATES <= required:
        errors.append(
            {
                "code": "required_failure_states_missing",
                "detail": sorted(_REQUIRED_FAILURE_STATES - required),
            }
        )
    post = record.get("postconditions") or {}
    motion = record.get("motion_contract") or {}
    families = post.get("outcome_family_counts") or {}
    raw = post.get("observed_outcome_counts") or {}
    complete = post.get("complete_behavior_success")
    if families.get("PARTIAL") and complete is not False:
        errors.append({"code": "partial_promoted_to_complete_success", "detail": ""})
    if not families.get("SUCCESS") and complete is not False:
        errors.append({"code": "success_claimed_without_success_outcome", "detail": ""})
    if motion_class != "MOTION" and complete is not False:
        errors.append({"code": "non_motion_complete_success_claimed", "detail": ""})
    if motion_class != "MOTION" and motion.get("produces_vehicle_motion") is not False:
        errors.append({"code": "non_motion_contract_claims_motion", "detail": ""})
    if motion_class == "MOTION" and motion.get("produces_vehicle_motion") is not True:
        errors.append({"code": "motion_contract_missing_motion", "detail": ""})
    if "SUCCEEDED_SATISFIED_ZERO_MOTION" in raw and motion.get("produces_vehicle_motion") is True:
        errors.append({"code": "zero_motion_claimed_as_motion", "detail": ""})
    if families.get("SAFE_STOP") and FailureState.SAFE_STOP not in required:
        errors.append({"code": "safe_stop_failure_state_missing", "detail": ""})
    semantics = (record.get("description") or {}).get("observed_semantics") or {}
    if semantics.get("motion_completion_claimed") and not families.get("SUCCESS"):
        errors.append({"code": "motion_completion_claimed_without_success", "detail": ""})
    if record.get("status") != record.get("source_status"):
        errors.append({"code": "candidate_status_was_promoted", "detail": ""})
    if record.get("production_eligible") is not False:
        errors.append({"code": "production_eligible_not_false", "detail": ""})
    if record.get("kernel_authorization_granted") is not False:
        errors.append({"code": "kernel_authorization_not_false", "detail": ""})
    safety = record.get("safety_constraints") or {}
    clearance = (safety.get("observed_clearance") or {}).get("boundary_clearance_m") or {}
    if clearance.get("observed_min") == 0.0:
        if safety.get("validated_safe_thresholds") != "NOT_ESTABLISHED":
            errors.append({"code": "zero_clearance_used_as_threshold", "detail": ""})
        if safety.get("inferred_safety_thresholds"):
            errors.append({"code": "safety_threshold_inferred", "detail": ""})
        if clearance.get("usable_as_safety_threshold") is True:
            errors.append({"code": "zero_clearance_marked_usable", "detail": ""})
    if post.get("parking_completed") == "OBSERVED_TRUE":
        warnings.append(
            {"code": "parking_completed_observed_but_not_claimed", "detail": ""}
        )
    return {"ok": not errors, "errors": errors, "warnings": warnings}


# ----------------------------------------------------------------------
# Graph construction and validator execution
# ----------------------------------------------------------------------


def _facts_from_record(record: Mapping[str, Any]) -> dict[str, str]:
    preconditions = record.get("preconditions") or {}
    conditions = {
        item.get("code"): item
        for item in preconditions.get("observed_conditions") or []
        if isinstance(item, Mapping)
    }
    evidence = record.get("evidence") or {}
    facts: dict[str, str] = {}
    if evidence.get("feature_refs"):
        facts["observed_behavior_evidence_available"] = "SATISFIED"
    if evidence.get("episodes") or evidence.get("scene_refs"):
        facts["observed_scene_evidence_available"] = "SATISFIED"
    for requirement, condition_code in (
        ("start_pose_observed", "start_pose_evidence"),
        ("per_sample_control_observed", "per_sample_control_evidence"),
    ):
        condition = conditions.get(condition_code)
        if (
            condition is not None
            and condition.get("evidence_status") == "OBSERVED"
            and condition.get("observed_member_count") == condition.get("member_count")
        ):
            facts[requirement] = "SATISFIED"
    return facts


def build_validation_graph(
    record: Mapping[str, Any], contract: SkillContract
) -> tuple[SkillGraph, dict[str, str], dict[str, str], str]:
    """Build a minimal single-candidate graph with typed context bindings."""

    candidate_id = str(record.get("source_candidate_id"))
    motion = contract.execution_mode == SkillMode.MOTION
    context_types: dict[str, str] = {}
    bindings: list[InputBinding] = []
    for port in contract.input_schema:
        path = f"scene.{port.name}"
        bindings.append(InputBinding.from_context(port.name, path))
        context_types[path] = port.type

    metadata = {
        "kernel_authorization_granted": False,
        "validation_only": True,
        "source_candidate_id": candidate_id,
    }
    candidate_node = SkillNode(
        node_id="candidate_node",
        skill_id=contract.skill_id,
        skill_version=contract.version,
        inputs=tuple(bindings),
        rationale="evidence-only candidate contract; no production execution",
        metadata=metadata,
    )
    nodes: list[SkillNode] = [candidate_node]
    entry_node_ids: tuple[str, ...] = ("candidate_node",)
    template = _GRAPH_TEMPLATE_SINGLE
    if motion:
        observe = _builtin_observe_contract()
        observe_node = SkillNode(
            node_id="observe_scene",
            skill_id=observe.skill_id,
            skill_version=observe.version,
            inputs=(InputBinding.from_context("capture_request", "scene.capture_request"),),
            rationale="existing observation skill used only to keep the motion node non-entry",
            metadata={"kernel_authorization_granted": False, "validation_only": True},
        )
        context_types["scene.capture_request"] = "object"
        candidate_node = SkillNode(
            node_id="candidate_node",
            skill_id=contract.skill_id,
            skill_version=contract.version,
            inputs=tuple(bindings),
            depends_on=("observe_scene",),
            rationale="evidence-only candidate contract; no production execution",
            metadata=metadata,
        )
        nodes = [observe_node, candidate_node]
        entry_node_ids = ("observe_scene",)
        template = _GRAPH_TEMPLATE_MOTION

    graph_id = "cv-" + sha256_payload(
        {
            "source_candidate_id": candidate_id,
            "skill_id": contract.skill_id,
            "version": contract.version,
            "template": template,
            "algorithm": CONTRACT_VALIDATION_VERSION,
        }
    )[:16]
    scene_id = str((record.get("evidence") or {}).get("scene_refs") or ["observed_scene"])[0]
    graph = SkillGraph(
        graph_id=graph_id,
        task_id=candidate_id,
        scene_id=scene_id,
        nodes=tuple(nodes),
        terminal_node_ids=("candidate_node",),
        entry_node_ids=entry_node_ids,
        metadata={
            "kernel_authorization_granted": False,
            "validation_only": True,
            "source_candidate_id": candidate_id,
            "graph_template": template,
        },
    )
    return graph, context_types, _facts_from_record(record), template


def _validation_registry(contract: SkillContract, graph: SkillGraph) -> SkillRegistry:
    registry = SkillRegistry()
    skill_ids = {node.skill_id for node in graph.nodes}
    observe = _builtin_observe_contract()
    if observe.skill_id in skill_ids:
        registry.register(observe)
    if contract.skill_id in skill_ids:
        registry.register(contract)
    return registry


def _run_validator(
    record: Mapping[str, Any],
    contract: SkillContract,
    graph: SkillGraph,
    context_types: Mapping[str, str],
    facts: Mapping[str, str],
) -> tuple[ValidationResult, dict]:
    registry = _validation_registry(contract, graph)
    validator = SkillGraphValidator(
        registry,
        context_types=dict(context_types),
        facts=dict(facts),
        require_executable=False,
        require_completion_gate=False,
    )
    result = validator.validate(graph)
    return result, registry


def _issue_dict(issue) -> dict:
    return issue.to_dict()


def _classify_result(result: ValidationResult) -> tuple[str, list[dict], list[dict]]:
    errors = list(result.errors)
    availability: list[dict] = []
    non_availability: list[dict] = []
    for issue in errors:
        if issue.code in _AVAILABILITY_CODES:
            availability.append(_issue_dict(issue))
        else:
            non_availability.append(_issue_dict(issue))
    warnings = [_issue_dict(issue) for issue in result.warnings]
    if non_availability:
        return VALIDATION_GRAPH_INVALID, availability, non_availability
    if result.ok and result.execution_ready:
        return VALIDATION_VALIDATED, availability, non_availability
    return VALIDATION_VALIDATED_WITH_NOTES, availability, non_availability


def _execution_binding(contract: SkillContract) -> dict:
    if contract.status == SkillStatus.UNAVAILABLE:
        availability = "UNAVAILABLE"
    elif contract.status == SkillStatus.DECLARED:
        availability = "DECLARED_NOT_EXECUTABLE"
    elif contract.status in SkillStatus.EXECUTABLE:
        availability = "EXECUTABLE_CONTRACT_ONLY"
    else:
        availability = "UNKNOWN"
    return {
        "implementation_present": contract.implementation is not None,
        "implementation_reference": contract.implementation_reference,
        "contract_status": contract.status,
        "status_executable": contract.status in SkillStatus.EXECUTABLE,
        "execution_availability": availability,
        "kernel_dispatch_permitted": False,
        "kernel_authorization_state": "NOT_GRANTED",
        "contract_validity_independent_of_execution": True,
        "note": (
            "A missing interpreter/dispatch binding is reported as execution "
            "availability, not as a contract structure error."
        ),
    }


# ----------------------------------------------------------------------
# Per-candidate validation
# ----------------------------------------------------------------------


def validate_candidate_record(
    record: Mapping[str, Any],
    *,
    graph_override: SkillGraph | Mapping[str, Any] | None = None,
) -> dict:
    """Validate one candidate contract/graph with the real validator."""

    source_candidate_id = record.get("source_candidate_id")
    base = {
        "candidate_id": source_candidate_id,
        "contract_candidate_id": record.get("contract_candidate_id"),
        "behavior_type": record.get("behavior_type"),
        "motion_class": record.get("motion_class"),
        "candidate_kind": record.get("candidate_kind"),
        "original_outcome": {
            "raw_outcome_counts": (record.get("postconditions") or {}).get(
                "observed_outcome_counts"
            ),
            "outcome_family_counts": (record.get("postconditions") or {}).get(
                "outcome_family_counts"
            ),
            "source_candidate_status": record.get("source_status"),
        },
        "source_status": record.get("source_status"),
        "contract_identity": {
            "proposed_skill_id": record.get("proposed_skill_id"),
            "version": record.get("version"),
        },
        "evidence_provenance": dict(record.get("evidence") or {}),
        "production_eligible": False,
        "kernel_authorization_state": "NOT_GRANTED",
        "limitations": list(record.get("limitations") or []),
        "validation_scope": {
            "scope": "single_candidate_contract_graph",
            "validator": "vln.skills.validator.SkillGraphValidator",
            "require_executable": False,
            "require_completion_gate": False,
            "registry": "ephemeral_validation_registry",
            "production_registration": False,
        },
    }
    failure_reasons: list[dict] = []
    warnings: list[dict] = list((record.get("binding") or {}).get("warnings") or [])
    warnings.append(
        {
            "code": "production_registration_not_performed",
            "detail": "validation registry is ephemeral and local to this function",
        }
    )
    contract_result: dict = {"attempted": False, "ok": False}
    contract_checks: dict = {"ok": False, "errors": [], "warnings": []}
    parameter_audit: dict = {"ok": False, "errors": [], "warnings": []}
    graph_result: dict = {"attempted": False, "ok": False}
    validator_result: dict = {"attempted": False, "ok": None, "execution_ready": None}

    def finish(status: str, reason: str) -> dict:
        deduped: list[dict] = []
        seen_warnings: set[tuple] = set()
        for item in warnings:
            key = (item.get("code"), item.get("node_id"), item.get("detail") or item.get("message"))
            if key in seen_warnings:
                continue
            seen_warnings.add(key)
            deduped.append(item)
        if graph_result.get("ok"):
            base["graph_identity"] = {
                "graph_id": graph_result.get("graph_id"),
                "graph_fingerprint": graph_result.get("graph_fingerprint"),
                "node_ids": graph_result.get("node_ids"),
            }
        base.update(
            {
                "status": status,
                "status_reason": reason,
                "contract_construction": contract_result,
                "parameter_evidence": parameter_audit,
                "contract_checks": contract_checks,
                "graph_construction": graph_result,
                "validator": validator_result,
                "failure_reasons": failure_reasons,
                "warnings": deduped,
            }
        )
        return base

    spec = record.get("contract_spec")
    if (
        record.get("contract_spec") is None
        or record.get("status") == "BLOCKED"
        or (record.get("binding") or {}).get("ok") is False
    ):
        failure_reasons.append(
            {
                "stage": "candidate_envelope",
                "code": "candidate_contract_not_constructible",
                "message": "contract_spec missing or upstream binding failed",
            }
        )
        return finish(
            VALIDATION_CONSTRUCTION_FAILED, "candidate_contract_not_constructible"
        )
    if not isinstance(spec, Mapping):
        failure_reasons.append(
            {
                "stage": "candidate_envelope",
                "code": "contract_spec_not_an_object",
                "message": type(spec).__name__,
            }
        )
        return finish(VALIDATION_CONSTRUCTION_FAILED, "contract_spec_not_an_object")
    if record.get("source_status") not in SOURCE_STATUSES or record.get("status") != record.get("source_status"):
        failure_reasons.append(
            {
                "stage": "candidate_envelope",
                "code": "candidate_lifecycle_inconsistent",
                "message": f"{record.get('source_status')!r} -> {record.get('status')!r}",
            }
        )
        return finish(VALIDATION_CONSTRUCTION_FAILED, "candidate_lifecycle_inconsistent")

    mode = spec.get("execution_mode")
    if mode not in SkillMode.ALL:
        failure_reasons.append(
            {
                "stage": "contract_construction",
                "code": "unsupported_skill_mode",
                "message": repr(mode),
            }
        )
        return finish(VALIDATION_UNSUPPORTED, f"unsupported_skill_mode:{mode!r}")

    parameter_audit = _audit_parameters(record, warnings)
    if not parameter_audit["ok"]:
        failure_reasons.extend(
            {
                "stage": "parameter_evidence",
                "code": item["code"],
                "message": item.get("detail", ""),
            }
            for item in parameter_audit["errors"]
        )
        return finish(VALIDATION_CONTRACT_INVALID, "parameter_evidence_invalid")

    contract_result = {
        "attempted": True,
        "ok": False,
        "skill_id": spec.get("skill_id"),
        "version": spec.get("version"),
        "execution_mode": mode,
        "status": spec.get("status"),
    }
    try:
        contract = contract_from_candidate_spec(spec)
        contract_result.update(
            {
                "ok": True,
                "implementation_present": contract.implementation is not None,
                "kernel_capability": contract.kernel_capability,
            }
        )
    except (SkillContractError, KeyError, TypeError, ValueError) as error:
        contract_result["error"] = f"{type(error).__name__}: {error}"
        failure_reasons.append(
            {
                "stage": "contract_construction",
                "code": "skill_contract_construction_failed",
                "message": contract_result["error"],
            }
        )
        return finish(VALIDATION_CONTRACT_INVALID, "skill_contract_construction_failed")

    contract_checks = _audit_contract(record, contract)
    base["execution_binding"] = _execution_binding(contract)
    warnings.extend(contract_checks["warnings"])
    if not contract_checks["ok"]:
        failure_reasons.extend(
            {
                "stage": "contract_checks",
                "code": item["code"],
                "message": item.get("detail", ""),
            }
            for item in contract_checks["errors"]
        )
        return finish(VALIDATION_CONTRACT_INVALID, "contract_checks_failed")

    graph_result = {"attempted": False, "ok": False}
    try:
        if graph_override is None:
            graph, context_types, facts, template = build_validation_graph(record, contract)
        else:
            graph = (
                graph_override
                if isinstance(graph_override, SkillGraph)
                else SkillGraph.from_dict(dict(graph_override))
            )
            context_types = {
                f"scene.{port.name}": port.type for port in contract.input_schema
            }
            context_types["scene.capture_request"] = "object"
            facts = _facts_from_record(record)
            template = "override"
        graph_result = {
            "attempted": True,
            "ok": True,
            "graph_id": graph.graph_id,
            "node_ids": list(graph.node_ids),
            "entry_node_ids": list(graph.entry_node_ids),
            "terminal_node_ids": list(graph.terminal_node_ids),
            "graph_fingerprint": graph.fingerprint(),
            "template": template,
        }
    except GraphStructureError as error:
        graph_result = {
            "attempted": True,
            "ok": False,
            "error": f"{type(error).__name__}: {error}",
            "template": "override" if graph_override is not None else "builder",
        }
        failure_reasons.append(
            {
                "stage": "graph_construction",
                "code": "skill_graph_construction_failed",
                "message": graph_result["error"],
            }
        )
        return finish(VALIDATION_GRAPH_INVALID, "skill_graph_construction_failed")

    result, _registry = _run_validator(record, contract, graph, context_types, facts)
    status, availability_issues, non_availability_errors = _classify_result(result)
    validator_result = {
        "attempted": True,
        "ok": result.ok,
        "execution_ready": result.execution_ready,
        "availability_notes": availability_issues,
        "errors": non_availability_errors,
        "structural_semantic_ok": not non_availability_errors,
        "availability_only": bool(availability_issues) and not non_availability_errors,
        "warnings": [_issue_dict(issue) for issue in result.warnings],
        "issues": [_issue_dict(issue) for issue in result.issues],
        "checks": dict(result.checks),
        "node_statuses": dict(result.node_statuses),
        "context_types_checked": result.context_types_checked,
        "graph_id": result.graph_id,
        "graph_fingerprint": result.graph_fingerprint,
        "availability_node_status_note": (
            "BLOCKED_PRECONDITION on a motion node reflects the existing "
            "SKILL_UNAVAILABLE branch in node-readiness mapping; the validator "
            "reported no PRECONDITION_UNKNOWN/UNSATISFIED issue."
            if "BLOCKED_PRECONDITION" in result.node_statuses.values()
            else None
        ),
        "raw": result.to_dict(),
    }
    warnings.extend(availability_issues)
    warnings.extend(validator_result["warnings"])
    if status == VALIDATION_GRAPH_INVALID:
        failure_reasons.extend(
            {
                "stage": "skill_graph_validator",
                "code": item["code"],
                "message": item.get("message", ""),
            }
            for item in non_availability_errors
        )
        base.update(
            {
                "validator": validator_result,
                "graph_construction": graph_result,
            }
        )
        return finish(VALIDATION_GRAPH_INVALID, "validator_reported_structural_errors")
    if status == VALIDATION_VALIDATED:
        reason = "validator_ok_and_execution_ready"
    else:
        reason = "structure_and_semantics_valid_with_execution_notes"
        warnings.append(
            {
                "code": "execution_unavailable_not_a_contract_error",
                "detail": "interpreter/dispatch is not implemented for this candidate",
            }
        )
    base["execution_binding"] = _execution_binding(contract)
    return finish(status, reason)


# ----------------------------------------------------------------------
# Orchestration and artifacts
# ----------------------------------------------------------------------


def validate_contract_candidates(input_root: str | Path, output_root: str | Path) -> dict:
    bundle = load_contract_candidates(input_root)
    output = Path(output_root).resolve()
    results = [
        validate_candidate_record(record)
        for record in sorted(bundle["records"], key=lambda item: str(item["source_candidate_id"]))
    ]
    status_counts: dict[str, int] = {}
    class_counts: dict[str, dict[str, int]] = {}
    for result in results:
        status_counts[result["status"]] = status_counts.get(result["status"], 0) + 1
        motion_class = str(result.get("motion_class"))
        entry = class_counts.setdefault(motion_class, {})
        entry[result["status"]] = entry.get(result["status"], 0) + 1
    validator_runs = sum(1 for result in results if result["validator"].get("attempted"))
    production_registrations = 0
    kernel_authorizations = sum(
        1
        for result in results
        if result.get("kernel_authorization_state") != "NOT_GRANTED"
    )
    report = {
        "schema": SCHEMA_CANDIDATE_VALIDATION_REPORT,
        "created_at_utc": utc_now(),
        "algorithm": CONTRACT_VALIDATION_ALGORITHM,
        "algorithm_version": CONTRACT_VALIDATION_VERSION,
        "input": {
            "root": str(bundle["root"]),
            "dataset_sha256": bundle["dataset_sha256"],
            "candidate_count": len(bundle["records"]),
            "generation_report_checked": bundle["generation_report_checked"],
        },
        "validation_scope": {
            "validator": "vln.skills.validator.SkillGraphValidator",
            "require_executable": False,
            "require_completion_gate": False,
            "registry": "ephemeral_validation_registry",
            "production_registration": False,
            "note": (
                "A single-candidate graph is validated for structure, ports, "
                "dependencies, failure states and semantics. Production execution "
                "readiness is reported separately and is not granted."
            ),
        },
        "summary": {
            "candidate_count": len(results),
            "status_counts": status_counts,
            "class_status_counts": class_counts,
            "contract_constructed_count": sum(
                1 for result in results if result["contract_construction"].get("ok")
            ),
            "graph_constructed_count": sum(
                1 for result in results if result["graph_construction"].get("ok")
            ),
            "validator_run_count": validator_runs,
            "validated_count": status_counts.get(VALIDATION_VALIDATED, 0),
            "validated_with_notes_count": status_counts.get(
                VALIDATION_VALIDATED_WITH_NOTES, 0
            ),
            "contract_invalid_count": status_counts.get(VALIDATION_CONTRACT_INVALID, 0),
            "graph_invalid_count": status_counts.get(VALIDATION_GRAPH_INVALID, 0),
            "construction_failed_count": status_counts.get(
                VALIDATION_CONSTRUCTION_FAILED, 0
            ),
            "unsupported_count": status_counts.get(VALIDATION_UNSUPPORTED, 0),
            "production_registration_count": production_registrations,
            "kernel_authorization_count": kernel_authorizations,
        },
        "validator_capability": {
            "motion_unavailable": (
                "SkillGraphValidator reports SKILL_UNAVAILABLE as an error because the "
                "candidate has no production interpreter/dispatch binding; this is an "
                "execution-availability note, not a structural contract failure."
            ),
            "observe_declared": (
                "SkillGraphValidator reports SKILL_NOT_EXECUTABLE as a warning; the "
                "graph is structurally ok but execution_ready is false."
            ),
            "completion_gate": (
                "require_completion_gate=false because a single behaviour candidate is "
                "not a full parking task graph."
            ),
            "terminal_role": (
                "All candidates use terminal_role=none; no candidate is a completion gate "
                "or verification terminal."
            ),
            "graph_templates": {
                "motion": (
                    "observe_then_motion: the existing vln.scene.observe contract is the "
                    "entry node and the candidate motion node depends on it; the observation "
                    "node is a structural validation fixture, not a new runtime."
                ),
                "non_motion_observation": (
                    "single_candidate_node: one observation/non-motion node is entry and "
                    "terminal."
                ),
            },
            "separation": (
                "validator.ok/execution_ready are reported raw; validation status only "
                "treats availability codes as notes when no structural error exists."
            ),
        },
        "outputs": {
            "candidate_validation": "candidate_validation.json",
            "report": "validation_report.json",
            "markdown_report": "REPORT.md",
        },
        "limitations": [
            "No production SkillRegistry registration.",
            "No LearnedSkillLibrary publication or handoff.",
            "No Kernel authorization, session or vehicle motion.",
            "Execution readiness is false for all evidence-only candidates.",
            "Single-candidate graphs validate contract structure, not a full parking task graph.",
        ],
    }
    candidate_validation = {
        "schema": SCHEMA_CANDIDATE_VALIDATION,
        "created_at_utc": utc_now(),
        "algorithm": CONTRACT_VALIDATION_ALGORITHM,
        "algorithm_version": CONTRACT_VALIDATION_VERSION,
        "input_root": str(bundle["root"]),
        "input_dataset_sha256": bundle["dataset_sha256"],
        "validator": "vln.skills.validator.SkillGraphValidator",
        "validation_scope": report["validation_scope"],
        "candidates": results,
        "limitations": report["limitations"],
    }
    write_json_atomic(output / "candidate_validation.json", candidate_validation)
    write_json_atomic(output / "validation_report.json", report)
    output.mkdir(parents=True, exist_ok=True)
    (output / "REPORT.md").write_text(_render_markdown(results, report), encoding="utf-8")
    return {
        "output_root": str(output),
        "paths": {
            "candidate_validation": str(output / "candidate_validation.json"),
            "report": str(output / "validation_report.json"),
            "markdown_report": str(output / "REPORT.md"),
        },
        "summary": report["summary"],
        "report": report,
    }


def _render_markdown(results: list[Mapping[str, Any]], report: Mapping[str, Any]) -> str:
    lines = [
        "# CAP-LEARN-02-04-02-02 — Skill Contract Candidate Validation",
        "",
        f"- Input root: `{report['input']['root']}`",
        f"- Dataset sha256: `{report['input']['dataset_sha256']}`",
        f"- Validator: `{report['validation_scope']['validator']}`",
        f"- Candidates: {report['summary']['candidate_count']}",
        "",
        "Validation is structural/semantic only. No production registry registration, "
        "Skill Library publication, Kernel authorization or vehicle motion occurred.",
        "",
        "## Results",
        "",
        "| candidate | behavior | class | outcome | contract | graph | validator | status |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for result in results:
        outcome = result.get("original_outcome", {}).get("raw_outcome_counts")
        validator = result.get("validator") or {}
        validator_text = (
            f"ok={validator.get('ok')}, execution_ready={validator.get('execution_ready')}"
            if validator.get("attempted")
            else "not_run"
        )
        lines.append(
            "| {cid} | {behavior} | {klass} | {outcome} | {contract} | {graph} | {validator} | {status} |".format(
                cid=result.get("candidate_id"),
                behavior=result.get("behavior_type"),
                klass=result.get("motion_class"),
                outcome=outcome,
                contract="ok" if result["contract_construction"].get("ok") else "failed",
                graph="ok" if result["graph_construction"].get("ok") else "not_ok",
                validator=validator_text,
                status=result.get("status"),
            )
        )
    lines.extend(["", "## Failure / warning detail", ""])
    for result in results:
        lines.append(f"### `{result.get('candidate_id')}`")
        lines.append("")
        lines.append(f"- Status: `{result.get('status')}` ({result.get('status_reason')})")
        if result.get("failure_reasons"):
            for item in result["failure_reasons"]:
                lines.append(
                    f"- Failure: `{item.get('stage')}` / `{item.get('code')}`: {item.get('message')}"
                )
        if result.get("warnings"):
            for item in result["warnings"]:
                lines.append(
                    f"- Warning: `{item.get('code')}`: {item.get('detail', item.get('message', ''))}"
                )
        execution = result.get("execution_binding") or {}
        if execution:
            lines.append(
                f"- Execution availability: `{execution.get('execution_availability')}`; "
                f"kernel authorization: `{execution.get('kernel_authorization_state')}`."
            )
        lines.append("")
    lines.extend(
        [
            "## Validator capability",
            "",
            f"- Motion candidates: {report['validator_capability']['motion_unavailable']}",
            f"- Observation/non-motion candidates: {report['validator_capability']['observe_declared']}",
            f"- Completion gate: {report['validator_capability']['completion_gate']}",
            f"- Motion graph: {report['validator_capability']['graph_templates']['motion']}",
            f"- Observation/non-motion graph: {report['validator_capability']['graph_templates']['non_motion_observation']}",
            "",
            "## Artifacts",
            "",
            "- `candidate_validation.json`",
            "- `validation_report.json`",
            "- `REPORT.md`",
            "",
            "## Limitations",
            "",
        ]
    )
    lines.extend(f"- {item}" for item in report["limitations"])
    lines.append("")
    return "\n".join(lines)