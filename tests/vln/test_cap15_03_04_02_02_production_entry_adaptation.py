"""CAP-15-03-04-02-02: real production planner output -> scene-derived plan.

The planner invocation here is the deterministic production
``plan_joint_parking`` on the measured bay03 profile and a measured occupancy
grid. No CARLA, model or Kernel call is involved; the joint plan is a real
planner result, not a hand-built candidate.
"""

from __future__ import annotations

import math
from dataclasses import replace
from datetime import datetime, timezone
from types import SimpleNamespace

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.joint_parking import VehicleStartPose, plan_joint_parking
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.planner_adapter import (
    GATE_NOT_GROUNDED,
    GATE_READY_FOR_PLANNER,
    PLANNER_ADAPTER_SCHEMA_VERSION,
    STATUS_PLANNED,
    PlannerAdapterResult,
    PlannerReadinessGate,
)
from vln.carla.production_entry_adaptation import build_production_scene_plan
from vln.carla.scene_derived_planning import (
    STATUS_ENTRY_REJECTED,
    STATUS_EVIDENCE_PENDING,
    STATUS_PRODUCTION_EXECUTABLE,
)
from vln.carla.target_profiles import require_target_profile
from vln.skills import (
    PlannerRequirementEvidence,
    RequirementCompositionStatus,
    RequirementExtractionStatus,
    compose_requirement_graph,
    extract_skill_requirements,
)
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)

SESSION_ID = "cap15-03-04-02-02-adapt-session"
TASK_ID = "cap15-03-04-02-02"
SCENE_ID = "cap15-03-04-02-02:bay03"
START_XY = (-4.2, -11.7)


def _grid(status: str = STATUS_CLEAR) -> CellGrid:
    nx = int(round(40.0 / 0.4)) + 1
    ny = int(round(30.0 / 0.4)) + 1
    return CellGrid(
        -20.0,
        -30.0,
        0.4,
        nx,
        ny,
        (status,) * (nx * ny),
    )


def _start() -> VehicleStartPose:
    return VehicleStartPose(
        x=START_XY[0],
        y=START_XY[1],
        z=6.7,
        yaw_rad=math.radians(-90.0),
        speed_mps=0.0,
        source="configs/cap12_w7_yaw90_scenario.json spawn",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )


def _profile():
    return require_target_profile("bay03", "park_slot")


def _target():
    return bay03_alignment_target(task_id=TASK_ID)


def _real_joint_plan(*, cells: CellGrid | None = None):
    return plan_joint_parking(
        _target(),
        _start(),
        _grid() if cells is None else cells,
        scene_id=SCENE_ID,
        max_endpoints=5,
        max_candidates=40,
        now_utc=datetime.now(timezone.utc),
        max_start_age_s=600.0,
    )


def _adapter_result(plan) -> PlannerAdapterResult:
    gate = PlannerReadinessGate(
        status=GATE_READY_FOR_PLANNER,
        reasons=(),
        checks={"grounding": "GROUNDED", "runtime": "READY"},
    )
    return PlannerAdapterResult(
        schema_version=PLANNER_ADAPTER_SCHEMA_VERSION,
        status=STATUS_PLANNED,
        task_id=TASK_ID,
        scene_id=SCENE_ID,
        grounding_status="GROUNDED",
        grounding_planning_readiness="READY",
        gate=gate,
        selected_candidate_key="cap15-03-04-02-02:candidate",
        bay_id="bay03",
        slot_node_id="park_slot",
        planner_invoked=True,
        planner_call_count=1,
        planner_input={},
        plan=plan,
        planner_status=plan.status,
        selected_plan_candidate_id=plan.selected.candidate_id,
        stage_results={},
        planner_error=None,
        blocking_reasons=(),
        source_references={},
        provenance={"source": "test real planner"},
        created_at_utc=datetime.now(timezone.utc).isoformat(),
    )


def _blocked_adapter_result(reason: str) -> PlannerAdapterResult:
    gate = PlannerReadinessGate(
        status=GATE_NOT_GROUNDED,
        reasons=(reason,),
        checks={"grounding": "NOT_GROUNDED"},
    )
    return PlannerAdapterResult(
        schema_version=PLANNER_ADAPTER_SCHEMA_VERSION,
        status=GATE_NOT_GROUNDED,
        task_id=TASK_ID,
        scene_id=SCENE_ID,
        grounding_status="NOT_GROUNDED",
        grounding_planning_readiness="INVALID",
        gate=gate,
        selected_candidate_key=None,
        bay_id=None,
        slot_node_id=None,
        planner_invoked=False,
        planner_call_count=0,
        planner_input=None,
        plan=None,
        planner_status=None,
        selected_plan_candidate_id=None,
        stage_results={},
        planner_error=None,
        blocking_reasons=(reason,),
        source_references={},
        provenance={},
        created_at_utc=datetime.now(timezone.utc).isoformat(),
    )


def _registry():
    registry = build_production_registry()
    link = KernelSessionLink(
        SimpleNamespace(send=lambda request: None),
        session_id=SESSION_ID,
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


def _facts() -> dict[str, str]:
    return {
        "vehicle_stopped": "SATISFIED",
        "occupancy_grid_available": "SATISFIED",
        "carla_session": "SATISFIED",
    }


# --------------------------------------------------------------------------- #
# 1. Real planner output -> executable scene-derived plan
# --------------------------------------------------------------------------- #


def test_real_planner_output_becomes_a_production_executable_plan() -> None:
    result = build_production_scene_plan(
        _adapter_result(_real_joint_plan()),
        _profile(),
        _target(),
        _start(),
        _grid(),
        scene_id=SCENE_ID,
        task_id=TASK_ID,
    )

    assert result.status == STATUS_PRODUCTION_EXECUTABLE
    assert result.joint_plan.selected is not None
    planning_input = result.planning_input
    assert planning_input.production_ready is True
    assert planning_input.production_blockers == ()
    candidate = planning_input.entry_candidate
    assert candidate.geometry_status == "production_route"
    assert candidate.direction.entry_heading_rad == pytest.approx(-math.pi / 2)
    region = planning_input.directional_regions[0]
    assert region.status == "FEASIBLE_CANDIDATE"
    assert region.production_ready is True
    assert region.unknown_occupancy is False
    assert region.outside_coverage is False
    assert result.stage_status["entry_route_audit_ok"] is True
    assert result.stage_status["entry_ok"] is True


def test_requirement_extraction_is_ready_for_the_real_planner_output() -> None:
    plan = build_production_scene_plan(
        _adapter_result(_real_joint_plan()),
        _profile(),
        _target(),
        _start(),
        _grid(),
        scene_id=SCENE_ID,
        task_id=TASK_ID,
    )
    registry = _registry()
    extraction = extract_skill_requirements(
        plan,
        evidence=PlannerRequirementEvidence(require_refinement=True),
        registry=registry,
    )
    assert extraction.status == RequirementExtractionStatus.READY
    composition = compose_requirement_graph(
        extraction, registry, facts=_facts()
    )
    assert composition.status == RequirementCompositionStatus.VALIDATED
    assert composition.graph is not None
    assert composition.graph.node_ids == (
        "execute_approach",
        "align_vehicle",
        "enter_bay",
        "refine_pose",
    )


# --------------------------------------------------------------------------- #
# 2. Fail-closed adaptation
# --------------------------------------------------------------------------- #


def test_non_planned_adapter_output_is_blocked() -> None:
    result = build_production_scene_plan(
        _blocked_adapter_result("NOT_GROUNDED"),
        _profile(),
        _target(),
        _start(),
        _grid(),
        scene_id=SCENE_ID,
        task_id=TASK_ID,
    )
    assert result.status != STATUS_PRODUCTION_EXECUTABLE
    assert result.planning_input.status == "BLOCKED"
    assert result.planning_input.production_ready is False
    assert "NOT_GROUNDED" in " ".join(result.reasons)


def test_planner_target_mismatch_is_blocked() -> None:
    adapter = replace(
        _adapter_result(_real_joint_plan()),
        bay_id="bay11",
        slot_node_id="bay11_slot",
    )
    result = build_production_scene_plan(
        adapter,
        _profile(),
        _target(),
        _start(),
        _grid(),
        scene_id=SCENE_ID,
        task_id=TASK_ID,
    )
    assert result.status != STATUS_PRODUCTION_EXECUTABLE
    assert any(
        reason.startswith("PLANNER_TARGET_MISMATCH")
        for reason in result.reasons
    )


def test_unknown_route_occupancy_stays_evidence_pending() -> None:
    # The planner result is feasible; the adapter's live occupancy evidence is
    # UNKNOWN along the production Entry route, which must stay unresolved.
    plan = build_production_scene_plan(
        _adapter_result(_real_joint_plan()),
        _profile(),
        _target(),
        _start(),
        _grid(STATUS_UNKNOWN),
        scene_id=SCENE_ID,
        task_id=TASK_ID,
    )
    assert plan.status == STATUS_EVIDENCE_PENDING
    region = plan.planning_input.directional_regions[0]
    assert region.status == "UNRESOLVED"
    assert region.unknown_occupancy is True
    assert region.production_ready is False
    registry = _registry()
    extraction = extract_skill_requirements(plan, registry=registry)
    assert extraction.status != RequirementExtractionStatus.READY


def test_occupied_route_is_infeasible() -> None:
    plan = build_production_scene_plan(
        _adapter_result(_real_joint_plan()),
        _profile(),
        _target(),
        _start(),
        _grid(STATUS_KNOWN),
        scene_id=SCENE_ID,
        task_id=TASK_ID,
    )
    assert plan.status == STATUS_ENTRY_REJECTED
    assert any(
        reason == "ENTRY_ROUTE_OCCUPIED" for reason in plan.reasons
    )
    registry = _registry()
    extraction = extract_skill_requirements(plan, registry=registry)
    assert extraction.status != RequirementExtractionStatus.READY


def test_non_production_planner_entry_evidence_is_infeasible() -> None:
    plan = _real_joint_plan()
    selected = replace(
        plan.selected,
        stage_evidence={
            **dict(plan.selected.stage_evidence),
            "entry_ok": False,
            "entry_status": "ENTRY_REJECTED",
        },
    )
    plan = replace(plan, selected=selected, candidates=(selected,))
    result = build_production_scene_plan(
        _adapter_result(plan),
        _profile(),
        _target(),
        _start(),
        _grid(),
        scene_id=SCENE_ID,
        task_id=TASK_ID,
    )
    assert result.status == STATUS_ENTRY_REJECTED
    assert result.planning_input.entry_candidate.geometry_status != (
        "production_route"
    )
    assert result.planning_input.directional_regions[0].status == "INFEASIBLE"


def test_failed_entry_route_audit_is_infeasible() -> None:
    plan = build_production_scene_plan(
        _adapter_result(_real_joint_plan()),
        _profile(),
        _target(),
        _start(),
        _grid(),
        scene_id=SCENE_ID,
        task_id=TASK_ID,
        obstacle_points=((-9.5, -21.14),),
    )
    assert plan.status == STATUS_ENTRY_REJECTED
    assert any(
        reason.startswith("ENTRY_ROUTE_AUDIT_FAILED")
        for reason in plan.reasons
    )