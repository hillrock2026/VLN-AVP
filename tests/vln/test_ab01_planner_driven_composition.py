"""AB-01: real planner verdicts drive composition and pre-execution refusal."""

from __future__ import annotations

from pathlib import Path

import pytest

from vln.carla.approach_feasibility import plan_approach_endpoint
from vln.carla.north_w6_connector_search import load_search_inputs
from vln.carla.north_strip_entry_geometry import (
    derive_north_strip_entry_plan,
    entry_geometry_handoff,
    load_north_strip_bay_geometry,
)
from vln.carla.scene_approach_planning import (
    plan_scene_approach,
    scene_from_search_inputs,
)
from vln.skills import (
    CompositionRequest,
    CompositionStatus,
    ParkingTaskSpec,
    PlanVerdict,
    PlanningEvidence,
    SceneFacts,
    SkillComposer,
    SkillGraphValidator,
    approach_verdict_from_endpoint_plan,
    build_default_registry,
    connector_verdict_from_scene_plan,
    geometry_verdict_from_entry_plan,
    scene_facts_from_production,
)
from vln.skills.production_stages import resolve_measured_alignment_target
from vln.skills.validator import IssueCode

REPO_ROOT = Path(__file__).resolve().parents[2]
EVIDENCE_AVAILABLE = (
    REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03a/run-01/path_corridor_classification.json"
).is_file()

TASK = ParkingTaskSpec(
    task_id="ab01-test", target_id="target", slot_node_id="slot"
)


def _measured_scene(**overrides) -> SceneFacts:
    values = dict(
        scene_id="measured-target",
        occupancy_grid_available=False,
        alignment_target_available=True,
        measured_bay_geometry_available=False,
        geometry_complete=True,
        direct_entry_approach=True,
    )
    values.update(overrides)
    return SceneFacts(**values)


def _narrow_grid_scene() -> SceneFacts:
    return SceneFacts(
        scene_id="narrow-grid",
        occupancy_grid_available=True,
        alignment_target_available=True,
        measured_bay_geometry_available=True,
        geometry_complete=True,
        geometry_production_ready=True,
        boundary_unverified=False,
        direct_entry_approach=False,
        obstacle_count=2,
        unknown_cell_count=3,
        aisle_width_m=3.0,
    )


def _approach_verdict(
    *,
    planner: str = "vln.approach.endpoint_feasibility",
    feasible: int = 4,
    joint_entry_ok: bool = True,
) -> PlanVerdict:
    return PlanVerdict(
        planner=planner,
        status="selected" if feasible else "no_feasible_endpoint",
        candidate_count=15,
        feasible_count=feasible,
        feasible_ids=tuple(f"staging-{index}" for index in range(feasible)),
        selected_id="staging-0" if feasible else None,
        blocking_reasons=() if feasible else ("staging-0:entry_route_geometry",),
        joint_entry_ok=joint_entry_ok if feasible else False,
        metrics={"entry_steer_margin_deg": 4.879},
        source="test",
    )


def _compose(scene: SceneFacts, planning: PlanningEvidence):
    registry = build_default_registry()
    composition = SkillComposer().compose(
        CompositionRequest(task=TASK, scene=scene, planning=planning),
        registry,
    )
    return registry, composition


def _validate(registry, composition, planning):
    return SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning,
    ).validate(composition.graph)


def test_joint_planner_evidence_selects_planner_and_validates():
    planning = PlanningEvidence(approach=_approach_verdict())
    registry, composition = _compose(_measured_scene(), planning)

    assert composition.status == CompositionStatus.PENDING_EVIDENCE
    assert (
        composition.selected_skills["plan_approach"]
        == "vln.approach.endpoint_feasibility"
    )
    rejected = {
        item["skill_id"]: item
        for item in composition.selection_trace
        if item["node_id"] == "plan_approach" and item["decision"] == "REJECTED"
    }
    assert "vln.approach.endpoint_audit" in rejected
    assert "not the preferred variant" in rejected[
        "vln.approach.endpoint_audit"
    ]["reason"]

    validation = _validate(registry, composition, planning)
    assert validation.ok
    assert IssueCode.PLAN_INFEASIBLE not in validation.error_codes()
    assert IssueCode.PLAN_SELECTED_SKILL_MISMATCH not in validation.error_codes()


def test_no_feasible_approach_endpoint_refuses_composition():
    planning = PlanningEvidence(approach=_approach_verdict(feasible=0))
    _, composition = _compose(_measured_scene(), planning)

    assert composition.status == CompositionStatus.INFEASIBLE
    assert composition.graph is None
    assert any(
        "approach_no_feasible_endpoint" in item
        for item in composition.unresolved_constraints
    )


def test_selected_endpoint_that_fails_joint_entry_audit_is_refused():
    verdict = PlanVerdict(
        planner="vln.approach.endpoint_feasibility",
        status="selected",
        candidate_count=15,
        feasible_count=1,
        feasible_ids=("staging-0",),
        selected_id="staging-0",
        joint_entry_ok=False,
        source="test",
    )
    _, composition = _compose(
        _measured_scene(), PlanningEvidence(approach=verdict)
    )

    assert composition.status == CompositionStatus.INFEASIBLE
    assert composition.graph is None
    assert any(
        "joint_alignment_entry" in item
        for item in composition.unresolved_constraints
    )


def test_validator_refuses_candidate_graph_when_planner_evidence_is_infeasible():
    candidate_planning = PlanningEvidence()
    registry, candidate = _compose(_measured_scene(), candidate_planning)
    assert candidate.status == CompositionStatus.PENDING_EVIDENCE
    assert candidate.graph is not None

    infeasible = PlanningEvidence(approach=_approach_verdict(feasible=0))
    validation = _validate(registry, candidate, infeasible)
    assert not validation.ok
    assert IssueCode.PLAN_INFEASIBLE in validation.error_codes()


def test_validator_rejects_graph_that_ignores_the_evidence_planner():
    registry, candidate = _compose(_measured_scene(), PlanningEvidence())
    assert (
        candidate.selected_skills["plan_approach"]
        == "vln.approach.endpoint_audit"
    )
    planning = PlanningEvidence(approach=_approach_verdict())
    validation = _validate(registry, candidate, planning)
    assert not validation.ok
    assert IssueCode.PLAN_SELECTED_SKILL_MISMATCH in validation.error_codes()


def test_connector_selection_is_restricted_to_evidence_feasible_planners():
    planning = PlanningEvidence(
        connectors={
            "vln.connector.topology": PlanVerdict(
                planner="vln.connector.topology",
                status="NO_FEASIBLE_CANDIDATE",
                candidate_count=8,
                feasible_count=0,
                blocking_reasons=("INFEASIBLE_KNOWN_OBSTACLE",),
                source="test",
            ),
            "vln.connector.analytic": PlanVerdict(
                planner="vln.connector.analytic",
                status="FEASIBLE",
                candidate_count=8,
                feasible_count=2,
                feasible_ids=("c1", "c2"),
                source="test",
            ),
        }
    )
    _, composition = _compose(_narrow_grid_scene(), planning)

    assert composition.selected_skills["plan_connector"] == "vln.connector.analytic"
    # The evidence-infeasible topology variant may not be composed as fallback.
    assert "alternative_connector" not in composition.selected_skills
    assert composition.status == CompositionStatus.READY


def test_connector_fallback_uses_only_a_second_feasible_planner():
    planning = PlanningEvidence(
        connectors={
            "vln.connector.topology": PlanVerdict(
                planner="vln.connector.topology",
                status="FEASIBLE",
                candidate_count=8,
                feasible_count=2,
                feasible_ids=("t1", "t2"),
                source="test",
            ),
            "vln.connector.analytic": PlanVerdict(
                planner="vln.connector.analytic",
                status="FEASIBLE",
                candidate_count=8,
                feasible_count=1,
                feasible_ids=("c1",),
                source="test",
            ),
        }
    )
    _, composition = _compose(_narrow_grid_scene(), planning)

    assert composition.selected_skills["plan_connector"] == "vln.connector.topology"
    assert (
        composition.selected_skills["alternative_connector"]
        == "vln.connector.analytic"
    )


def test_verdict_counts_cannot_be_inflated():
    with pytest.raises(ValueError):
        PlanVerdict(
            planner="p",
            status="FEASIBLE",
            candidate_count=2,
            feasible_count=3,
        )


def test_real_bay03_joint_planner_evidence_is_harnessed_end_to_end():
    target = resolve_measured_alignment_target(
        "bay03", "park_slot", task_id=TASK.task_id
    )
    assert target is not None
    plan = plan_approach_endpoint(task_id=TASK.task_id, target=target)
    verdict = approach_verdict_from_endpoint_plan(
        plan, planner="vln.approach.endpoint_feasibility"
    )
    assert verdict.candidate_count > 0
    assert verdict.feasible_count >= 1
    assert verdict.joint_entry_ok is True
    assert verdict.selected_id is not None
    assert "entry_steer_margin_deg" in verdict.metrics

    planning = PlanningEvidence(approach=verdict)
    registry, composition = _compose(_measured_scene(), planning)
    assert (
        composition.selected_skills["plan_approach"]
        == "vln.approach.endpoint_feasibility"
    )
    validation = _validate(registry, composition, planning)
    assert validation.ok
    assert not [
        issue
        for issue in validation.errors
        if issue.code.startswith("PLAN_")
    ]


@pytest.mark.skipif(not EVIDENCE_AVAILABLE, reason="north-strip evidence absent")
def test_real_north_strip_planner_verdict_gates_the_candidate_graph():
    search_inputs = load_search_inputs()
    bay = load_north_strip_bay_geometry(search_inputs, task_id=TASK.task_id)
    entry_plan = derive_north_strip_entry_plan(search_inputs, task_id=TASK.task_id)
    handoff = entry_geometry_handoff(bay, entry_plan.candidates[0], search_inputs)
    scene = scene_from_search_inputs(
        search_inputs, scene_id="north-strip", handoff=handoff
    )
    facts = scene_facts_from_production(
        search_inputs, bay, entry_plan, scene_id="north-strip", aisle_width_m=3.0
    )
    registry = build_default_registry()

    candidate = SkillComposer().compose(
        CompositionRequest(
            task=TASK, scene=facts, planning=PlanningEvidence()
        ),
        registry,
    )
    assert candidate.graph is not None
    assert "plan_connector" in candidate.selected_skills

    plan = plan_scene_approach(
        scene, max_endpoints=1, max_candidates=4, store_poses=False
    )
    verdict = connector_verdict_from_scene_plan(
        plan, planner="vln.approach.scene_plan"
    )
    assert verdict.candidate_count == len(plan.evaluations)
    assert verdict.feasible_count == len(plan.feasible_candidate_ids)

    evidence = PlanningEvidence(
        approach=verdict,
        connectors={"vln.connector.analytic": verdict},
        geometry=geometry_verdict_from_entry_plan(entry_plan),
    )
    gated = SkillComposer().compose(
        CompositionRequest(task=TASK, scene=facts, planning=evidence),
        registry,
    )
    if verdict.feasible_count == 0:
        assert gated.status == CompositionStatus.INFEASIBLE
        assert gated.graph is None
        validation = SkillGraphValidator(
            registry,
            context_types=candidate.context_types,
            facts=candidate.facts,
            planning=evidence,
        ).validate(candidate.graph)
        assert not validation.ok
        assert IssueCode.PLAN_INFEASIBLE in validation.error_codes()
    else:
        assert gated.status != CompositionStatus.INFEASIBLE