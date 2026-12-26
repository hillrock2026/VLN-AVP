"""CAP-15-03-02: requirement extraction -> skill selection -> SkillGraph.

The composition tests consume a ``RequirementExtraction``:
``CONTROLLED_REQUIREMENT_FIXTURE`` extractions exercise selection/composition
rules, and one test drives the real measured North Strip CAP-15 chain through
the real extraction and asserts that the current evidence still cannot produce
an executable Entry graph.

No CARLA, model or Kernel call is involved.
"""

from __future__ import annotations

from dataclasses import replace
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
    CAPABILITY_RECOVERY,
    CAPABILITY_REOBSERVATION,
    RequirementBlockingState,
    RequirementCompositionStatus,
    RequirementExtraction,
    RequirementExtractionStatus,
    RequirementSelectionStatus,
    RequirementStatus,
    SkillContract,
    SkillMode,
    SkillRegistry,
    SkillStatus,
    compose_requirement_graph,
    extract_skill_requirements,
    select_skill_for_requirement,
)
from vln.skills.contract import PortSpec
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.validator import IssueCode

ROOT = Path(__file__).resolve().parents[2]
NORTH_CORRIDOR = (
    ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c/"
    "03f-targeted-capture-01/merged_evidence"
)
NORTH_INVENTORY = ROOT / "docs/evidence/cap-12-03-07-03-03-01/run-01"
NORTH_REASSESSMENT = ROOT / "docs/evidence/cap-12-03-07-03-03-02/run-01"

CANDIDATE_ID = "candidate:controlled"
SCENE_ID = "cap15-03-02-controlled"
DATA_CLASS = "CONTROLLED_REQUIREMENT_FIXTURE"

_CAPABILITY_SKILL = {
    CAPABILITY_APPROACH: "vln.motion.approach",
    CAPABILITY_ALIGNMENT: "vln.motion.alignment",
    CAPABILITY_ENTRY: "vln.motion.entry",
    CAPABILITY_POSE_REFINEMENT: "vln.motion.refinement",
    CAPABILITY_REOBSERVATION: "vln.scene.reobserve",
    CAPABILITY_RECOVERY: "vln.scene.reobserve",
}

_CAPABILITY_STAGE = {
    CAPABILITY_APPROACH: "approach",
    CAPABILITY_ALIGNMENT: "alignment",
    CAPABILITY_ENTRY: "entry",
    CAPABILITY_POSE_REFINEMENT: "refinement",
    CAPABILITY_REOBSERVATION: "observation",
    CAPABILITY_RECOVERY: "recovery",
}


def _requirement(
    capability: str,
    *,
    status: str = RequirementStatus.REQUIRED_EXECUTABLE,
    deps: tuple[str, ...] = (),
    blocking_state: str | None = None,
    reasons: tuple[str, ...] = (),
    recovery_action: str | None = None,
    grid_available: bool = True,
):
    from vln.skills.requirement_extraction import SkillRequirement

    return SkillRequirement(
        requirement_id=f"req:{capability.lower()}:{CANDIDATE_ID}",
        capability=capability,
        stage=_CAPABILITY_STAGE[capability],
        status=status,
        source_planner_candidate_id=CANDIDATE_ID,
        target_identity={
            "scene_id": SCENE_ID,
            "bay_id": "fixture_bay",
            "slot_node_id": "fixture_slot",
            "target_id": "fixture_bay",
        },
        skill_id=_CAPABILITY_SKILL[capability],
        dependencies=deps,
        occupancy_evidence_requirements={"grid_available": grid_available},
        evidence_provenance={
            "source": DATA_CLASS,
            "evidence_source": {"recovery_action": recovery_action},
        },
        blocking_state=blocking_state,
        unresolved_reasons=reasons,
    )


def _full_requirements(*, with_approach: bool = True, with_alignment: bool = True):
    approach = _requirement(
        CAPABILITY_APPROACH,
        status=(
            RequirementStatus.REQUIRED_EXECUTABLE
            if with_approach
            else RequirementStatus.NOT_REQUIRED
        ),
    )
    alignment = _requirement(
        CAPABILITY_ALIGNMENT,
        status=(
            RequirementStatus.REQUIRED_EXECUTABLE
            if with_alignment
            else RequirementStatus.NOT_REQUIRED
        ),
    )
    entry = _requirement(CAPABILITY_ENTRY)
    refinement = _requirement(CAPABILITY_POSE_REFINEMENT)
    dependencies = []
    if with_approach and with_alignment:
        dependencies.append(
            (approach.requirement_id, alignment.requirement_id)
        )
    if with_approach:
        dependencies.append((approach.requirement_id, entry.requirement_id))
    if with_alignment:
        dependencies.append((alignment.requirement_id, entry.requirement_id))
    dependencies.append((entry.requirement_id, refinement.requirement_id))
    return (
        (approach, alignment, entry, refinement),
        tuple(dependencies),
    )


def _extraction(
    requirements,
    dependencies,
    *,
    status: str = RequirementExtractionStatus.READY,
    data_class: str = DATA_CLASS,
) -> RequirementExtraction:
    return RequirementExtraction(
        status=status,
        task_id="task:cap15-03-02",
        scene_id=SCENE_ID,
        target_identity={
            "scene_id": SCENE_ID,
            "bay_id": "fixture_bay",
            "slot_node_id": "fixture_slot",
            "target_id": "fixture_bay",
            "planner_candidate_id": CANDIDATE_ID,
        },
        requirements=tuple(requirements),
        dependencies=tuple(dependencies),
        source_plan_status="PRODUCTION_EXECUTABLE",
        source_plan_digest="digest:controlled-fixture",
        evidence={
            "current_pose": {"stopped": True, "x": 0.0, "y": 0.0},
            "pose_occupancy": "CLEAR",
            "data_class": data_class,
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
        session_id="cap15-03-02-test-session",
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
    delegates["vln.scene.reobserve"] = lambda inputs: {"observation": {}}
    attach_stage_executors(registry, delegates)
    return registry


def _observation_contract(
    skill_id: str,
    *,
    capabilities: tuple[str, ...] = (),
    bindings: dict[str, str] | None = None,
) -> SkillContract:
    return SkillContract(
        skill_id=skill_id,
        name=skill_id,
        version="1.0.0",
        description="controlled observation contract",
        input_schema=(PortSpec("capture_request", "object"),),
        output_schema=(PortSpec("observation", "observation"),),
        required_capabilities=capabilities,
        execution_mode=SkillMode.OBSERVE,
        implementation=lambda inputs: {"observation": {}},
        implementation_reference=(
            "tests/vln/test_cap15_03_02_skill_composition.py:_observation_contract"
        ),
        status=SkillStatus.IMPLEMENTED,
        existing_stage="observation",
        metadata={
            "context_bindings": bindings
            or {"capture_request": "scene.reobserve_request"}
        },
    )


# --------------------------------------------------------------------------- #
# 1-4. Composition from complete / shorter requirement sets
# --------------------------------------------------------------------------- #


def test_complete_requirements_compose_and_validate() -> None:
    requirements, dependencies = _full_requirements()
    extraction = _extraction(requirements, dependencies)

    composition = compose_requirement_graph(
        extraction, _registry(), facts=_facts()
    )

    assert composition.status == RequirementCompositionStatus.VALIDATED
    assert composition.validated
    assert composition.validation is not None and composition.validation.ok
    graph = composition.graph
    assert graph is not None
    assert set(graph.node_ids) == {
        "execute_approach",
        "align_vehicle",
        "enter_bay",
        "refine_pose",
    }
    assert graph.node("execute_approach").skill_id == "vln.motion.approach"
    assert graph.node("align_vehicle").skill_id == "vln.motion.alignment"
    assert graph.node("enter_bay").skill_id == "vln.motion.entry"
    assert graph.node("refine_pose").skill_id == "vln.motion.refinement"
    assert graph.entry_node_ids == ()
    assert graph.metadata["kernel_authorization_granted"] is False
    assert composition.validation.checks["no_authorization_claim"] is True


def test_staging_satisfied_omits_approach_node() -> None:
    requirements, dependencies = _full_requirements(with_approach=False)
    extraction = _extraction(requirements, dependencies)

    composition = compose_requirement_graph(
        extraction, _registry(), facts=_facts()
    )

    assert composition.status == RequirementCompositionStatus.VALIDATED
    graph = composition.graph
    assert graph is not None
    assert "execute_approach" not in graph.node_ids
    assert composition.selection(CAPABILITY_APPROACH).status == (
        RequirementSelectionStatus.NOT_REQUIRED
    )
    assert graph.node("align_vehicle").depends_on == ()


def test_alignment_satisfied_omits_alignment_node() -> None:
    requirements, dependencies = _full_requirements(with_alignment=False)
    extraction = _extraction(requirements, dependencies)

    composition = compose_requirement_graph(
        extraction, _registry(), facts=_facts()
    )

    assert composition.status == RequirementCompositionStatus.VALIDATED
    graph = composition.graph
    assert graph is not None
    assert "align_vehicle" not in graph.node_ids
    assert graph.node("enter_bay").depends_on == ("execute_approach",)
    assert composition.selection(CAPABILITY_ALIGNMENT).status == (
        RequirementSelectionStatus.NOT_REQUIRED
    )


def test_different_requirements_produce_different_graphs() -> None:
    full_req, full_deps = _full_requirements()
    short_req, short_deps = _full_requirements(with_approach=False)
    first = compose_requirement_graph(
        _extraction(full_req, full_deps), _registry(), facts=_facts()
    )
    second = compose_requirement_graph(
        _extraction(short_req, short_deps), _registry(), facts=_facts()
    )
    other_candidate = _extraction(full_req, full_deps)
    other_candidate = replace(
        other_candidate,
        target_identity={
            **other_candidate.target_identity,
            "planner_candidate_id": "candidate:other",
        },
    )
    third = compose_requirement_graph(
        other_candidate, _registry(), facts=_facts()
    )

    assert first.graph is not None and second.graph is not None
    assert first.graph.fingerprint() != second.graph.fingerprint()
    assert first.graph.node_ids != second.graph.node_ids
    assert third.graph is not None
    assert third.graph.graph_id != first.graph.graph_id


# --------------------------------------------------------------------------- #
# 5-7. Selection: multiple candidates, ambiguity, wrong observation binding
# --------------------------------------------------------------------------- #


def test_multiple_matching_skills_are_selected_by_capability_satisfaction() -> None:
    registry = SkillRegistry()
    registry.register_all(
        (
            _observation_contract(
                "test.reobs.capable",
                capabilities=("occupancy_grid_available",),
            ),
            _observation_contract(
                "test.reobs.incapable",
                capabilities=("never_satisfied_capability",),
            ),
        )
    )
    requirement = _requirement(CAPABILITY_REOBSERVATION)

    selection = select_skill_for_requirement(
        requirement, registry, facts={"occupancy_grid_available": "SATISFIED"}
    )

    assert selection.status == RequirementSelectionStatus.SELECTED
    assert selection.skill_id == "test.reobs.capable"
    rejected = {
        item["skill_id"]: item
        for item in selection.candidate_assessments
        if item["decision"] == "REJECTED"
    }
    assert "never_satisfied_capability" in " ".join(
        rejected["test.reobs.incapable"]["reasons"]
    )


def test_ambiguous_candidates_are_not_selected_arbitrarily() -> None:
    registry = SkillRegistry()
    registry.register_all(
        (
            _observation_contract("test.reobs.alpha"),
            _observation_contract("test.reobs.beta"),
        )
    )
    selection = select_skill_for_requirement(
        _requirement(CAPABILITY_REOBSERVATION), registry
    )

    assert selection.status == RequirementSelectionStatus.AMBIGUOUS
    assert selection.skill_id is None
    assert selection.candidate_skill_ids == (
        "test.reobs.alpha",
        "test.reobs.beta",
    )

    extraction = _extraction(
        (_requirement(CAPABILITY_REOBSERVATION),), ()
    )
    composition = compose_requirement_graph(extraction, registry)
    assert composition.status == RequirementCompositionStatus.NOT_READY
    assert composition.graph is None
    assert any(
        "REQUIREMENT_SKILL_AMBIGUOUS" in item
        for item in composition.unresolved_requirements
    )


def test_generic_observation_skill_is_not_a_reobservation_sink() -> None:
    registry = build_production_registry()
    attach_stage_executors(
        registry, {"vln.scene.observe": lambda inputs: {"observation": {}}}
    )
    selection = select_skill_for_requirement(
        _requirement(CAPABILITY_REOBSERVATION), registry
    )

    assert selection.status == RequirementSelectionStatus.UNAVAILABLE
    assert selection.skill_id != "vln.scene.observe"
    assert selection.skill_id is None
    joined = " ".join(selection.reasons)
    assert "RE_OBSERVATION_BINDING_MISMATCH" in joined


# --------------------------------------------------------------------------- #
# 8-10. Missing/unavailable/blocked capabilities
# --------------------------------------------------------------------------- #


def test_missing_skill_keeps_the_requirement_unresolved() -> None:
    requirements, dependencies = _full_requirements()
    composition = compose_requirement_graph(
        _extraction(requirements, dependencies),
        SkillRegistry(),
        facts=_facts(),
    )

    assert composition.status == RequirementCompositionStatus.UNSUPPORTED
    assert composition.graph is None
    assert any(
        "REQUIREMENT_SKILL_NOT_FOUND" in item
        for item in composition.unresolved_requirements
    )
    assert composition.selection(CAPABILITY_ENTRY).status == (
        RequirementSelectionStatus.NOT_FOUND
    )


def test_unavailable_skill_is_not_turned_into_an_executable_node() -> None:
    requirements, dependencies = _full_requirements()
    composition = compose_requirement_graph(
        _extraction(requirements, dependencies),
        _registry(attach=False),
        facts=_facts(),
    )

    assert composition.status == RequirementCompositionStatus.NOT_READY
    assert composition.graph is None
    selection = composition.selection(CAPABILITY_ENTRY)
    assert selection.status == RequirementSelectionStatus.UNAVAILABLE
    assert selection.skill_id is None
    assert any("SKILL_NOT_EXECUTABLE" in item for item in selection.reasons)


def test_blocked_entry_requirement_never_enters_a_graph() -> None:
    requirements, dependencies = _full_requirements()
    requirements = tuple(
        replace(
            item,
            status=RequirementStatus.REQUIRED_BLOCKED,
            blocking_state=RequirementBlockingState.UNKNOWN,
            unresolved_reasons=("ENTRY_EVIDENCE_PENDING",),
        )
        if item.capability == CAPABILITY_ENTRY
        else item
        for item in requirements
    )
    extraction = _extraction(
        requirements,
        dependencies,
        status=RequirementExtractionStatus.EVIDENCE_PENDING,
    )
    composition = compose_requirement_graph(
        extraction, _registry(), facts=_facts()
    )

    assert composition.status == RequirementCompositionStatus.EVIDENCE_PENDING
    assert composition.graph is None
    entry = composition.selection(CAPABILITY_ENTRY)
    assert entry.status == RequirementSelectionStatus.BLOCKED
    assert entry.skill_id is None
    assert entry.reasons[0] == "REQUIREMENT_BLOCKED:UNKNOWN"


# --------------------------------------------------------------------------- #
# 11. Re-observation and recovery roles
# --------------------------------------------------------------------------- #


def test_reobservation_and_recovery_match_their_real_roles() -> None:
    registry = _registry()
    reobs = select_skill_for_requirement(
        _requirement(CAPABILITY_REOBSERVATION), registry
    )
    assert reobs.status == RequirementSelectionStatus.SELECTED
    assert reobs.skill_id == "vln.scene.reobserve"

    reobserve_recovery = select_skill_for_requirement(
        _requirement(CAPABILITY_RECOVERY, recovery_action="reobserve"),
        registry,
    )
    assert reobserve_recovery.status == RequirementSelectionStatus.SELECTED
    assert reobserve_recovery.skill_id == "vln.scene.reobserve"

    alt_plan_recovery = select_skill_for_requirement(
        _requirement(CAPABILITY_RECOVERY, recovery_action="alt_plan"),
        registry,
    )
    assert alt_plan_recovery.status != RequirementSelectionStatus.SELECTED
    assert alt_plan_recovery.skill_id is None
    assert any(
        "RECOVERY_ACTION_ALT_PLAN_NOT_SERVED" in item
        for item in alt_plan_recovery.reasons
    ) or any(
        "SKILL_NOT_EXECUTABLE" in item for item in alt_plan_recovery.reasons
    )

    unspecified = select_skill_for_requirement(
        _requirement(CAPABILITY_RECOVERY), registry
    )
    assert unspecified.status != RequirementSelectionStatus.SELECTED
    assert any(
        "RECOVERY_ACTION_UNSPECIFIED" in item for item in unspecified.reasons
    )


# --------------------------------------------------------------------------- #
# 12-13. Dependency mapping and invalid dependencies
# --------------------------------------------------------------------------- #


def test_requirement_dependencies_become_graph_edges() -> None:
    requirements, dependencies = _full_requirements()
    composition = compose_requirement_graph(
        _extraction(requirements, dependencies), _registry(), facts=_facts()
    )
    graph = composition.graph
    assert graph is not None
    assert graph.node("align_vehicle").depends_on == ("execute_approach",)
    assert graph.node("enter_bay").depends_on == (
        "execute_approach",
        "align_vehicle",
    )
    assert graph.node("refine_pose").depends_on == ("enter_bay",)
    assert IssueCode.ILLEGAL_BINDING_ORDER not in composition.validation.error_codes()

    # A missing dependency edge would make the Alignment node bind an output
    # it does not depend on; the existing validator must reject it.
    broken = replace(_extraction(requirements, dependencies), dependencies=())
    invalid = compose_requirement_graph(broken, _registry(), facts=_facts())
    assert invalid.status == RequirementCompositionStatus.GRAPH_INVALID
    assert invalid.validation is not None
    assert IssueCode.ILLEGAL_BINDING_ORDER in invalid.validation.error_codes()


def test_duplicate_and_dangling_dependencies_are_rejected() -> None:
    requirements, dependencies = _full_requirements()
    base = _extraction(requirements, dependencies)
    edge = dependencies[0]
    duplicated = replace(base, dependencies=(edge, edge))
    composition = compose_requirement_graph(
        duplicated, _registry(), facts=_facts()
    )
    assert composition.status == RequirementCompositionStatus.FAILED
    assert composition.graph is None
    assert any(
        "DUPLICATE_REQUIREMENT_DEPENDENCY" in item
        for item in composition.unresolved_requirements
    )

    short_requirements, _ = _full_requirements(with_approach=False)
    not_required = replace(
        _extraction(short_requirements, ()),
        dependencies=((f"req:approach:{CANDIDATE_ID}", f"req:alignment:{CANDIDATE_ID}"),),
    )
    composition = compose_requirement_graph(
        not_required, _registry(), facts=_facts()
    )
    assert composition.status == RequirementCompositionStatus.FAILED
    assert any(
        "DEPENDENCY_ON_NOT_REQUIRED" in item
        for item in composition.unresolved_requirements
    )

    with pytest.raises(ValueError):
        RequirementExtraction(
            status=RequirementExtractionStatus.READY,
            task_id="task:cycle",
            scene_id=SCENE_ID,
            target_identity={},
            requirements=tuple(requirements),
            dependencies=(
                (requirements[0].requirement_id, requirements[1].requirement_id),
                (requirements[1].requirement_id, requirements[0].requirement_id),
            ),
            source_plan_status="PRODUCTION_EXECUTABLE",
            source_plan_digest="digest",
        )

    with pytest.raises(ValueError):
        RequirementExtraction(
            status=RequirementExtractionStatus.READY,
            task_id="task:dangling",
            scene_id=SCENE_ID,
            target_identity={},
            requirements=tuple(requirements),
            dependencies=(("req:unknown:target", requirements[0].requirement_id),),
            source_plan_status="PRODUCTION_EXECUTABLE",
            source_plan_digest="digest",
        )


# --------------------------------------------------------------------------- #
# 14-16. Identity, provenance and real CAP-15 input
# --------------------------------------------------------------------------- #


def test_identity_and_provenance_are_preserved() -> None:
    requirements, dependencies = _full_requirements()
    composition = compose_requirement_graph(
        _extraction(requirements, dependencies), _registry(), facts=_facts()
    )
    graph = composition.graph
    assert graph is not None
    assert graph.metadata["source_plan_digest"] == "digest:controlled-fixture"
    assert graph.metadata["target_identity"]["planner_candidate_id"] == CANDIDATE_ID
    assert graph.metadata["data_class"] == DATA_CLASS
    for node in graph.nodes:
        assert node.metadata["source_planner_candidate_id"] == CANDIDATE_ID
        assert node.metadata["target_identity"]["bay_id"] == "fixture_bay"
        assert node.metadata["requirement_id"].startswith("req:")
    entry = composition.selection(CAPABILITY_ENTRY)
    assert entry.provenance["requirement_status"] == RequirementStatus.REQUIRED_EXECUTABLE
    assert entry.provenance["facts"]["carla_session"] == "SATISFIED"


def test_controlled_fixture_never_claims_execution() -> None:
    requirements, dependencies = _full_requirements()
    composition = compose_requirement_graph(
        _extraction(requirements, dependencies), _registry(), facts=_facts()
    )
    assert composition.provenance["data_class"] == DATA_CLASS
    assert composition.graph is not None
    assert composition.graph.metadata.get("kernel_authorization_granted") is False
    assert "parking_completed" not in composition.graph.metadata
    assert composition.validation is not None
    assert composition.validation.checks["no_authorization_claim"] is True
    assert composition.validation.execution_ready is True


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
    not (
        NORTH_CORRIDOR / "path_corridor_classification.json"
    ).is_file(),
    reason="missing measured North Strip evidence",
)
def test_real_cap15_plan_cannot_produce_an_executable_entry() -> None:
    north_inputs = load_search_inputs(
        NORTH_CORRIDOR, NORTH_INVENTORY, NORTH_REASSESSMENT
    )
    bay = load_north_strip_bay_geometry(
        north_inputs, task_id="cap15-03-02-real"
    )
    geometry = _live_geometry(bay, north_inputs)
    start = vehicle_start_from_scene_inputs(north_inputs)
    planning_input = build_scene_derived_planning_input(
        geometry,
        start,
        north_inputs.cells,
        evidence_dir=str(ROOT),
        scene_id="cap15-03-02-real-north",
    )
    plan = plan_scene_derived_parking(planning_input, max_candidates=16)
    extraction = extract_skill_requirements(plan, registry=_registry())

    composition = compose_requirement_graph(
        extraction, _registry(), facts=_facts()
    )

    assert extraction.status != RequirementExtractionStatus.READY
    assert composition.status != RequirementCompositionStatus.VALIDATED
    assert composition.graph is None
    assert composition.selection(CAPABILITY_ENTRY).status != (
        RequirementSelectionStatus.SELECTED
    )
    assert composition.provenance["data_class"] != DATA_CLASS
    assert composition.provenance["data_class"] == (
        "UNSPECIFIED_REQUIREMENT_EXTRACTION"
    )