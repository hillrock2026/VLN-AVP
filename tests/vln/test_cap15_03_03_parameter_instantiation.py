"""CAP-15-03-03: contract-driven parameter instantiation.

Controlled fixtures exercise the resolution rules; one test drives the real
measured North Strip CAP-15 chain and asserts the current evidence still cannot
be instantiated into an executable Entry graph.

No CARLA, model or Kernel call is involved.
"""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.directional_usability import assess_directional_usable_region
from vln.carla.live_bay_geometry import LiveBayGeometryResult
from vln.carla.measured_entry_geometry import derive_measured_entry_faces
from vln.carla.north_strip_entry_geometry import load_north_strip_bay_geometry
from vln.carla.north_w6_connector_search import load_search_inputs
from vln.carla.scene_derived_planning import (
    build_scene_derived_planning_input,
    plan_scene_derived_parking,
    vehicle_start_from_scene_inputs,
)
from vln.carla.scene_target_geometry import derive_slot_from_bay_geometry
from vln.skills import (
    CAPABILITY_ALIGNMENT,
    CAPABILITY_APPROACH,
    CAPABILITY_ENTRY,
    CAPABILITY_POSE_REFINEMENT,
    InstantiationStatus,
    ParameterEvidence,
    ParameterSourceKind,
    RequirementBlockingState,
    RequirementCompositionStatus,
    RequirementExtraction,
    RequirementExtractionStatus,
    RequirementStatus,
    SkillRegistry,
    compose_requirement_graph,
    extract_skill_requirements,
    instantiate_requirement_graph,
)
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)

ROOT = Path(__file__).resolve().parents[2]
NORTH_CORRIDOR = (
    ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c/"
    "03f-targeted-capture-01/merged_evidence"
)
NORTH_INVENTORY = ROOT / "docs/evidence/cap-12-03-07-03-03-01/run-01"
NORTH_REASSESSMENT = ROOT / "docs/evidence/cap-12-03-07-03-03-02/run-01"

CANDIDATE_ID = "candidate:controlled"
SCENE_ID = "cap15-03-03-controlled"
DATA_CLASS = "CONTROLLED_REQUIREMENT_FIXTURE"
PLAN_DIGEST = "digest:controlled-fixture"

_CAPABILITY_SKILL = {
    CAPABILITY_APPROACH: "vln.motion.approach",
    CAPABILITY_ALIGNMENT: "vln.motion.alignment",
    CAPABILITY_ENTRY: "vln.motion.entry",
    CAPABILITY_POSE_REFINEMENT: "vln.motion.refinement",
}

_CAPABILITY_STAGE = {
    CAPABILITY_APPROACH: "approach",
    CAPABILITY_ALIGNMENT: "alignment",
    CAPABILITY_ENTRY: "entry",
    CAPABILITY_POSE_REFINEMENT: "refinement",
}


# --------------------------------------------------------------------------- #
# Controlled requirement extraction / composition (from CAP-15-03-02)
# --------------------------------------------------------------------------- #


def _requirement(capability: str):
    from vln.skills.requirement_extraction import SkillRequirement

    return SkillRequirement(
        requirement_id=f"req:{capability.lower()}:{CANDIDATE_ID}",
        capability=capability,
        stage=_CAPABILITY_STAGE[capability],
        status=RequirementStatus.REQUIRED_EXECUTABLE,
        source_planner_candidate_id=CANDIDATE_ID,
        target_identity={
            "scene_id": SCENE_ID,
            "bay_id": "fixture_bay",
            "slot_node_id": "fixture_slot",
            "target_id": "fixture_bay",
        },
        skill_id=_CAPABILITY_SKILL[capability],
        occupancy_evidence_requirements={"grid_available": True},
        evidence_provenance={"source": DATA_CLASS},
    )


def _requirements():
    approach = _requirement(CAPABILITY_APPROACH)
    alignment = _requirement(CAPABILITY_ALIGNMENT)
    entry = _requirement(CAPABILITY_ENTRY)
    refinement = _requirement(CAPABILITY_POSE_REFINEMENT)
    dependencies = (
        (approach.requirement_id, alignment.requirement_id),
        (approach.requirement_id, entry.requirement_id),
        (alignment.requirement_id, entry.requirement_id),
        (entry.requirement_id, refinement.requirement_id),
    )
    return (approach, alignment, entry, refinement), dependencies


def _extraction():
    requirements, dependencies = _requirements()
    return RequirementExtraction(
        status=RequirementExtractionStatus.READY,
        task_id="task:cap15-03-03",
        scene_id=SCENE_ID,
        target_identity={
            "scene_id": SCENE_ID,
            "bay_id": "fixture_bay",
            "slot_node_id": "fixture_slot",
            "target_id": "fixture_bay",
            "planner_candidate_id": CANDIDATE_ID,
        },
        requirements=requirements,
        dependencies=dependencies,
        source_plan_status="PRODUCTION_EXECUTABLE",
        source_plan_digest=PLAN_DIGEST,
        evidence={
            "current_pose": {"stopped": True, "x": 0.0, "y": 0.0},
            "pose_occupancy": "CLEAR",
            "data_class": DATA_CLASS,
        },
    )


def _facts() -> dict[str, str]:
    return {
        "vehicle_stopped": "SATISFIED",
        "carla_session": "SATISFIED",
        "occupancy_grid_available": "SATISFIED",
    }


def _registry(*, attach: bool = True) -> SkillRegistry:
    registry = build_production_registry()
    if not attach:
        return registry
    link = KernelSessionLink(
        SimpleNamespace(send=lambda request: None),
        session_id="cap15-03-03-test-session",
    )
    delegates = {
        skill_id: KernelMotionDelegate(
            link, lambda inputs: {"outcome": "OK"}, stage_name=skill_id
        )
        for skill_id in (
            "vln.motion.approach",
            "vln.motion.alignment",
            "vln.motion.entry",
            "vln.motion.refinement",
        )
    }
    attach_stage_executors(registry, delegates)
    return registry


def _composition(registry=None, extraction=None):
    return compose_requirement_graph(
        _extraction() if extraction is None else extraction,
        _registry() if registry is None else registry,
        facts=_facts(),
    )


def _identity() -> dict[str, str]:
    return {
        "scene_id": SCENE_ID,
        "bay_id": "fixture_bay",
        "slot_node_id": "fixture_slot",
        "target_id": "fixture_bay",
        "planner_candidate_id": CANDIDATE_ID,
    }


IDENTITY_FIELDS = (
    "scene_id",
    "bay_id",
    "slot_node_id",
    "target_id",
    "planner_candidate_id",
)


def _identity_without(*fields: str) -> dict[str, str]:
    identity = _identity()
    for field in fields:
        identity.pop(field, None)
    return identity


def _evidence(
    value,
    kind,
    *,
    identity: bool = False,
    digest: bool = False,
    type_name=None,
    source: str = "test-context",
):
    return ParameterEvidence(
        value=value,
        source_kind=kind,
        source=source,
        evidence_ref=f"test:{source}",
        target_identity=_identity() if identity else {},
        plan_digest=PLAN_DIGEST if digest else "",
        type_name=type_name,
    )


def _context(
    *,
    identity: dict[str, str] | None = None,
    digest: str = PLAN_DIGEST,
    omit: tuple[str, ...] = (),
) -> dict:
    """A wrapped context with truthful identity/digest provenance."""

    def planner(value, type_name=None):
        return ParameterEvidence(
            value=value,
            source_kind=ParameterSourceKind.PLANNER_OUTPUT,
            source="test:planner",
            evidence_ref="test:planner",
            target_identity=_identity() if identity is None else identity,
            plan_digest=digest,
            type_name=type_name,
        )

    def session(value, kind=ParameterSourceKind.SESSION_OBSERVATION):
        return ParameterEvidence(
            value=value,
            source_kind=kind,
            source="test:session",
            evidence_ref="test:session",
            observation_revision=7,
        )

    context = {
        "runtime_mode": "production_execution",
        "run": {"session_context": session({"session_id": "s-01"})},
        "task": {
            "task_id": CANDIDATE_ID,
            "instruction": session("park in the bound bay", ParameterSourceKind.RUNTIME_QUERY),
        },
        "scene": {
            "scenario": ParameterEvidence(
                value={"scenario_id": "cap15-03-03"},
                source_kind=ParameterSourceKind.SCENE_GEOMETRY,
                source="test:scene",
                evidence_ref="test:scene",
                target_identity=_identity() if identity is None else identity,
                plan_digest=digest,
                type_name="object",
            )
        },
        "upstream": {
            "plan_approach": {
                "endpoint_plan_path": planner("endpoint_plan.json"),
                "joint_execution_plan_path": planner("joint_plan.json"),
                "joint_execution_plan": planner({"candidate_id": CANDIDATE_ID}, "object"),
            },
            "bind_target": {"binding_path": planner("binding.json")},
            "verify_target_occupancy": {
                "verification_path": planner("verification.json"),
                "entry_authorization_path": planner("entry_authorization.json"),
            },
        },
    }
    for path in omit:
        parts = path.split(".")
        current = context
        for part in parts[:-1]:
            current = current[part]
        current.pop(parts[-1], None)
    return context


def _node_outputs(
    *,
    omit: tuple[str, ...] = (),
    identity_omit: tuple[str, ...] = (),
    digest: str = PLAN_DIGEST,
) -> dict:
    def produced(value, type_name=None):
        return ParameterEvidence(
            value=value,
            source_kind=ParameterSourceKind.EXECUTION_OUTPUT,
            source="test:execution",
            evidence_ref="test:execution",
            target_identity=_identity_without(*identity_omit),
            plan_digest=digest,
            type_name=type_name,
        )

    outputs = {
        "execute_approach": {
            "approach_result_path": produced("approach_result.json"),
            "approach_result": produced({"status": "OK"}, "object"),
        },
        "align_vehicle": {
            "alignment_result_path": produced("alignment_result.json"),
            "alignment_authorization_path": produced("alignment_authorization.json"),
        },
        "enter_bay": {
            "entry_result": produced({"status": "OK"}, "object"),
            "entry_result_path": produced("entry_result.json"),
            "after_entry_bundle": produced({"status": "OK"}, "object"),
        },
    }
    for path in omit:
        node_id, port = path.split(".", 1)
        outputs[node_id].pop(port, None)
    return outputs


# --------------------------------------------------------------------------- #
# 1-7. Contract-driven resolution
# --------------------------------------------------------------------------- #


def test_required_inputs_resolve_with_their_contract_declarations() -> None:
    composition = _composition()
    assert composition.status == RequirementCompositionStatus.VALIDATED
    graph_before = composition.graph.fingerprint()

    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(),
    )

    assert result.status == InstantiationStatus.READY_FOR_EXECUTION
    assert result.structurally_validated
    assert result.parameters_instantiated
    assert result.provenance_validated
    assert result.preconditions_satisfied
    assert result.ready_for_execution
    assert result.graph is not None
    assert result.graph.fingerprint() == graph_before
    approach = result.node("execute_approach")
    assert approach.complete
    ports = {item.port for item in approach.parameters}
    assert {
        "session_context",
        "endpoint_plan_path",
        "binding_path",
        "scenario",
        "instruction",
    } <= ports
    assert result.node("enter_bay").depends_on == (
        "execute_approach",
        "align_vehicle",
    )


def test_optional_input_may_stay_unresolved_without_blocking() -> None:
    composition = _composition()
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(omit=("upstream.plan_approach.joint_execution_plan_path",)),
        node_outputs=_node_outputs(),
    )

    assert result.parameters_instantiated
    assert result.status == InstantiationStatus.READY_FOR_EXECUTION
    assert any(
        "joint_execution_plan_path" in item for item in result.unresolved_optional
    )


def test_missing_required_deferred_context_blocks() -> None:
    composition = _composition()
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(omit=("upstream.bind_target.binding_path",)),
        node_outputs=_node_outputs(),
    )

    assert result.status == InstantiationStatus.PARAMETERS_INCOMPLETE
    assert not result.parameters_instantiated
    assert not result.ready_for_execution
    assert any(
        "MISSING_DEFERRED_CONTEXT:upstream.bind_target.binding_path" in item
        for item in result.unresolved_required
    )


def test_from_node_resolves_only_real_upstream_outputs() -> None:
    composition = _composition()
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(),
    )
    entry = result.node("enter_bay")
    resolution = {
        item.port: item for item in entry.parameters
    }
    assert resolution["alignment_result_path"].source_kind == (
        ParameterSourceKind.EXECUTION_OUTPUT
    )
    assert resolution["alignment_result_path"].value == "alignment_result.json"
    assert resolution["alignment_result_path"].provenance_verified

    missing = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(omit=("align_vehicle.alignment_result_path",)),
    )
    assert missing.status == InstantiationStatus.PARAMETERS_INCOMPLETE
    assert any(
        "UPSTREAM_OUTPUT_NOT_PRODUCED:align_vehicle.alignment_result_path" in item
        for item in missing.unresolved_required
    )


def test_deferred_planner_context_resolves_with_provenance() -> None:
    composition = _composition()
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(),
    )
    approach = {
        item.port: item for item in result.node("execute_approach").parameters
    }
    assert approach["endpoint_plan_path"].source_kind == (
        ParameterSourceKind.PLANNER_OUTPUT
    )
    assert approach["endpoint_plan_path"].source_path == (
        "upstream.plan_approach.endpoint_plan_path"
    )
    assert approach["endpoint_plan_path"].target_identity["planner_candidate_id"] == (
        CANDIDATE_ID
    )
    assert approach["endpoint_plan_path"].plan_digest == PLAN_DIGEST
    assert approach["endpoint_plan_path"].provenance_verified


def test_raw_context_values_instantiate_but_do_not_validate_provenance() -> None:
    composition = _composition()
    raw_context = {
        "run": {"session_context": {"session_id": "s-01"}},
        "task": {"task_id": CANDIDATE_ID, "instruction": "park"},
        "scene": {"scenario": {"scenario_id": "raw"}},
        "upstream": {
            "plan_approach": {
                "endpoint_plan_path": "endpoint.json",
                "joint_execution_plan_path": "joint.json",
                "joint_execution_plan": {"candidate_id": CANDIDATE_ID},
            },
            "bind_target": {"binding_path": "binding.json"},
            "verify_target_occupancy": {
                "verification_path": "verification.json",
                "entry_authorization_path": "entry_authorization.json",
            },
        },
    }
    raw_outputs = {
        "execute_approach": {
            "approach_result_path": "approach.json",
            "approach_result": {"status": "OK"},
        },
        "align_vehicle": {
            "alignment_result_path": "alignment.json",
            "alignment_authorization_path": "alignment_auth.json",
        },
        "enter_bay": {
            "entry_result": {"status": "OK"},
            "entry_result_path": "entry.json",
            "after_entry_bundle": {"status": "OK"},
        },
    }
    result = instantiate_requirement_graph(
        composition, _registry(), context=raw_context, node_outputs=raw_outputs
    )

    assert result.parameters_instantiated
    assert not result.provenance_validated
    assert result.status == InstantiationStatus.PROVENANCE_INCOMPLETE
    assert not result.ready_for_execution


# --------------------------------------------------------------------------- #
# 8-11. Identity, digest, types and blocked evidence
# --------------------------------------------------------------------------- #


def test_target_identity_mismatch_is_rejected() -> None:
    composition = _composition()
    wrong = _identity()
    wrong["bay_id"] = "other_bay"
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(identity=wrong),
        node_outputs=_node_outputs(),
    )

    assert not result.parameters_instantiated
    assert any(
        "TARGET_IDENTITY_MISMATCH" in item for item in result.unresolved_required
    )
    assert not result.ready_for_execution


def test_plan_digest_mismatch_is_rejected() -> None:
    composition = _composition()
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(digest="digest:other-plan"),
        node_outputs=_node_outputs(),
    )

    assert not result.parameters_instantiated
    assert any("PLAN_DIGEST_MISMATCH" in item for item in result.unresolved_required)


@pytest.mark.parametrize("field", IDENTITY_FIELDS)
def test_identity_bearing_evidence_must_declare_complete_identity(field: str) -> None:
    composition = _composition()
    partial = _identity_without(field)
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(identity=partial),
        node_outputs=_node_outputs(identity_omit=(field,)),
    )

    assert not result.provenance_validated
    assert not result.ready_for_execution
    assert result.status == InstantiationStatus.PARAMETERS_INCOMPLETE
    assert any(
        f"IDENTITY_INCOMPLETE:{field}" in item
        for item in result.unresolved_required
    )


def test_identity_bearing_evidence_must_declare_plan_digest() -> None:
    composition = _composition()
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(digest=""),
        node_outputs=_node_outputs(digest=""),
    )

    assert not result.provenance_validated
    assert not result.ready_for_execution
    assert result.status == InstantiationStatus.PARAMETERS_INCOMPLETE
    assert any("DIGEST_NOT_DECLARED" in item for item in result.unresolved_required)


def test_matching_identity_and_digest_still_validate() -> None:
    composition = _composition()
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(),
    )

    assert result.provenance_validated
    assert result.ready_for_execution
    assert result.status == InstantiationStatus.READY_FOR_EXECUTION


def test_digest_is_unverifiable_when_plan_declares_no_digest() -> None:
    from dataclasses import replace

    extraction = replace(_extraction(), source_plan_digest="")
    composition = _composition(extraction=extraction)
    assert composition.provenance["source_plan_digest"] == ""

    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(),
    )

    assert not result.provenance_validated
    assert any(
        "PLAN_DIGEST_UNVERIFIABLE" in item for item in result.unresolved_required
    )


def test_type_mismatch_is_rejected() -> None:
    composition = _composition()
    context = _context()
    context["task"]["instruction"] = ParameterEvidence(
        value=42,
        source_kind=ParameterSourceKind.RUNTIME_QUERY,
        source="test:session",
        observation_revision=1,
    )
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=context,
        node_outputs=_node_outputs(),
    )

    assert not result.parameters_instantiated
    assert any("INPUT_TYPE_MISMATCH:instruction" in item for item in result.unresolved_required)


def test_blocked_evidence_is_never_instantiated_as_executable() -> None:
    requirements, dependencies = _requirements()
    from dataclasses import replace

    blocked = tuple(
        replace(
            item,
            status=RequirementStatus.REQUIRED_BLOCKED,
            blocking_state=RequirementBlockingState.EVIDENCE_CONFLICT,
            unresolved_reasons=("EVIDENCE_CONFLICT:cell",),
        )
        if item.capability == CAPABILITY_ENTRY
        else item
        for item in requirements
    )
    extraction = replace(
        _extraction(),
        requirements=blocked,
        status=RequirementExtractionStatus.EVIDENCE_PENDING,
    )
    composition = _composition(extraction=extraction)
    result = instantiate_requirement_graph(
        composition, _registry(), context=_context(), node_outputs=_node_outputs()
    )

    assert result.status == InstantiationStatus.COMPOSITION_NOT_VALIDATED
    assert not result.ready_for_execution
    assert result.nodes == ()
    assert any(
        "COMPOSITION_NOT_VALIDATED" in item for item in result.unresolved_required
    )


# --------------------------------------------------------------------------- #
# 12-13. Non-ready extraction / non-validated composition
# --------------------------------------------------------------------------- #


def test_non_ready_extraction_cannot_be_instantiated() -> None:
    from dataclasses import replace

    composition = _composition()
    forged = replace(
        composition,
        status=RequirementCompositionStatus.EVIDENCE_PENDING,
        unresolved_requirements=("REQUIREMENT_NOT_EXECUTABLE:ENTRY",),
    )
    result = instantiate_requirement_graph(
        forged, _registry(), context=_context(), node_outputs=_node_outputs()
    )
    assert result.status == InstantiationStatus.COMPOSITION_NOT_VALIDATED
    assert "REQUIREMENT_NOT_EXECUTABLE:ENTRY" in result.unresolved_required


def test_non_validated_composition_cannot_be_instantiated() -> None:
    composition = _composition(registry=SkillRegistry())
    assert composition.status != RequirementCompositionStatus.VALIDATED
    result = instantiate_requirement_graph(
        composition, SkillRegistry(), context=_context()
    )
    assert result.status == InstantiationStatus.COMPOSITION_NOT_VALIDATED
    assert result.graph is None
    assert not result.parameters_instantiated


# --------------------------------------------------------------------------- #
# 14-16. Consistency, authorization boundary and validator reuse
# --------------------------------------------------------------------------- #


def test_multi_node_parameters_and_dependencies_stay_consistent() -> None:
    composition = _composition()
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(),
    )
    assert result.graph is not None
    assert result.execution_parameters().keys() == {
        "execute_approach",
        "align_vehicle",
        "enter_bay",
        "refine_pose",
    }
    for node in result.graph.nodes:
        instantiated = result.node(node.node_id)
        assert instantiated.depends_on == node.depends_on
        assert instantiated.skill_id == node.skill_id
        assert instantiated.requirement_id == node.metadata["requirement_id"]
        assert all(
            parameter.provenance_verified for parameter in instantiated.parameters
        )
    assert result.node("refine_pose").parameters_by_port()["after_entry_bundle"] == {
        "status": "OK"
    }


def test_instantiation_never_claims_kernel_authorization() -> None:
    result = instantiate_requirement_graph(
        _composition(),
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(),
    )
    metadata = result.to_metadata()
    assert metadata["kernel_authorization_granted"] is False
    assert "parking_completed" not in metadata
    assert "vehicle_executed" not in metadata
    assert result.graph is not None
    assert result.graph.metadata.get("kernel_authorization_granted") is False


def test_existing_validator_semantics_are_reused_not_reimplemented() -> None:
    composition = _composition()
    result = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(),
    )
    assert composition.validation is not None and composition.validation.ok
    assert result.validation is not None
    assert result.validation.graph_fingerprint == composition.graph.fingerprint()
    assert result.validation.ok
    assert composition.validation.ok

    # A precondition that is not satisfied must show up through the same
    # validator, not a private readiness flag.
    weaker = instantiate_requirement_graph(
        composition,
        _registry(),
        context=_context(),
        node_outputs=_node_outputs(),
        facts={"vehicle_stopped": "UNSATISFIED"},
    )
    assert weaker.status == InstantiationStatus.PRECONDITIONS_UNSATISFIED
    assert weaker.parameters_instantiated and weaker.provenance_validated
    assert not weaker.ready_for_execution
    assert weaker.validation is not None
    assert any(
        item.code in ("PRECONDITION_UNSATISFIED", "PRECONDITION_UNKNOWN")
        for item in weaker.validation.issues
    )


def test_fresh_structural_validation_failure_blocks_ready() -> None:
    """A GRAPH_VALIDATED composition is not enough if the fresh validation fails."""

    from dataclasses import replace

    composition = _composition()
    assert composition.status == RequirementCompositionStatus.VALIDATED

    registry = _registry()
    approach = registry.get("vln.motion.approach")
    trimmed = replace(
        approach,
        input_schema=tuple(
            item for item in approach.input_schema if item.name != "scenario"
        ),
    )
    registry.register(trimmed, replace=True)

    result = instantiate_requirement_graph(
        composition,
        registry,
        context=_context(),
        node_outputs=_node_outputs(),
    )

    assert result.validation is not None
    assert not result.validation.ok
    assert any(
        item.code == "INPUT_UNKNOWN_PORT" for item in result.validation.issues
    )
    assert result.structurally_validated is False
    assert result.ready_for_execution is False
    assert result.status == InstantiationStatus.STRUCTURALLY_INVALID
    assert result.status != InstantiationStatus.READY_FOR_EXECUTION
    assert any(
        "VALIDATION_ERROR:INPUT_UNKNOWN_PORT" in item
        for item in result.unresolved_required
    )


# --------------------------------------------------------------------------- #
# Real CAP-15 planner data
# --------------------------------------------------------------------------- #


def _live_geometry(bay, inputs) -> LiveBayGeometryResult:
    face_plan = derive_measured_entry_faces(bay)
    directions = face_plan.to_directions()
    regions = tuple(
        assess_directional_usable_region(bay, direction, inputs=inputs)
        for direction in directions
    )
    slot = derive_slot_from_bay_geometry(
        bay,
        inputs,
        slot_id=f"{bay.bay_id}:slot",
        entry_directions=directions,
        directional_regions={region.direction_id: region for region in regions},
    )
    return LiveBayGeometryResult(
        bay=bay,
        slot=slot,
        inventory=None,
        boundaries=(),
        wheel_stops=(),
        entry_faces=directions,
        directional_regions=regions,
        provenance={"source": "CAP-15 measured North Strip record"},
        unresolved=tuple(bay.unresolved),
        production_eligible=False,
    )


@pytest.mark.skipif(
    not (NORTH_CORRIDOR / "path_corridor_classification.json").is_file(),
    reason="missing measured North Strip evidence",
)
def test_real_cap15_plan_cannot_be_instantiated_for_entry() -> None:
    north_inputs = load_search_inputs(
        NORTH_CORRIDOR, NORTH_INVENTORY, NORTH_REASSESSMENT
    )
    bay = load_north_strip_bay_geometry(
        north_inputs, task_id="cap15-03-03-real"
    )
    geometry = _live_geometry(bay, north_inputs)
    start = vehicle_start_from_scene_inputs(north_inputs)
    planning_input = build_scene_derived_planning_input(
        geometry,
        start,
        north_inputs.cells,
        evidence_dir=str(ROOT),
        scene_id="cap15-03-03-real-north",
    )
    plan = plan_scene_derived_parking(planning_input, max_candidates=16)
    extraction = extract_skill_requirements(plan, registry=_registry())
    composition = compose_requirement_graph(
        extraction, _registry(), facts=_facts()
    )
    result = instantiate_requirement_graph(
        composition, _registry(), context=_context(), node_outputs=_node_outputs()
    )

    assert extraction.status != RequirementExtractionStatus.READY
    assert composition.status != RequirementCompositionStatus.VALIDATED
    assert result.status == InstantiationStatus.COMPOSITION_NOT_VALIDATED
    assert result.nodes == ()
    assert not result.ready_for_execution
    assert composition.provenance["data_class"] != DATA_CLASS