"""AB-03-03-01: real planner result -> composer -> validator -> runtime seam.

All fixtures in this file are explicitly synthetic (``SYNTHETIC_TEST_FIXTURE``).
They exercise the real ``PlannerAdapterResult`` dataclass, the real
``SkillComposer``/``SkillGraphValidator`` and the real CAP-13 graph runtime
interface; they are not CARLA results.
"""

from __future__ import annotations

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.automatic_target_grounding import (
    GROUNDING_GROUNDED,
    PLANNING_NOT_READY,
    PLANNING_READY,
)
from vln.carla.joint_parking import (
    JointParkingCandidate,
    JointParkingPlan,
    JointPlanningStatus,
    VehicleStartPose,
)
from vln.carla.north_w6_connector_search import STATUS_CLEAR, CellGrid
from vln.carla.parking_verdict import BAY03_ID, PARKING_SLOT_NODE_ID
from vln.carla.planner_adapter import (
    GATE_GROUNDED_NOT_READY,
    GATE_OCCUPANCY_NOT_CONFIRMED,
    GATE_READY_FOR_PLANNER,
    PLANNER_ADAPTER_SCHEMA_VERSION,
    STATUS_PLANNED,
    STATUS_PLANNING_FAILED,
    PlannerAdapterResult,
    PlannerReadinessGate,
)
from vln.skills import (
    PlannerGraphStatus,
    StageBindingStatus,
    compose_planner_graph,
    build_default_registry,
)
from vln.skills.contract import (
    FailureState,
    PortSpec,
    SkillContract,
    SkillMode,
    SkillStatus,
)
from vln.skills.graph import SkillGraph, SkillNode
from vln.skills.planner_graph_adapter import (
    hand_graph_to_runtime,
    submit_to_runtime,
)
from vln.skills.registry import SkillRegistry
from vln.skills.session_runtime import GraphSessionRunner
from vln.skills.validator import SkillGraphValidator

TS = "2026-01-01T00:00:00+00:00"
TASK_ID = "task-ab030301"
SCENE_ID = "TestMap:snap-static-00"
MODEL_ID = "SYNTHETIC_TEST_FIXTURE"
TARGET = bay03_alignment_target(task_id=TASK_ID)

CELLS = CellGrid(
    origin_x=-20.0,
    origin_y=-30.0,
    step_m=1.0,
    nx=40,
    ny=40,
    statuses=(STATUS_CLEAR,) * (40 * 40),
)

START = VehicleStartPose(
    x=-4.0,
    y=-10.0,
    z=0.0,
    yaw_rad=0.0,
    speed_mps=0.0,
    source="SYNTHETIC_TEST_FIXTURE:measured start",
    captured_at_utc=TS,
    frame=10,
)

_READY_CHECKS = {
    "task_link": True,
    "scene_link": True,
    "planner_target_present": True,
    "identity_confirmed": True,
    "identity_registered": True,
    "slot_node_match": True,
    "identity_evidence": True,
    "planner_target_matches_selection": True,
    "occupancy_vacant": True,
    "visual_vacancy_sufficient": True,
    "runtime_occupancy_not_conflicting": True,
    "runtime_state_valid": True,
    "runtime_id_match": True,
    "ego_available": True,
    "ego_start_matches_runtime": True,
    "ego_start_valid": True,
    "cells_match_runtime": True,
    "candidate_link": True,
    "geometry_link": True,
    "geometry_identity": True,
    "obstacles_valid": True,
    "unique_qualified_target": True,
    "grounding_ready_flag": True,
    "grounding_status": True,
}


_JOINT_PATH = [
    [-4.0, -10.0, 0.0],
    [-4.2, -11.7, -math.pi / 2],
]


def _connector(family_id="HYBRID_01") -> dict:
    return {
        "family_id": family_id,
        "path_length_m": 6.2,
        "max_required_steer_deg": 20.0,
        "steering_limit_deg": 38.0,
        "min_obstacle_clearance_m": 0.8,
        "min_boundary_clearance_m": 0.4,
        "known_obstacle_pose_count": 0,
        "unknown_pose_count": 0,
        "outside_coverage_pose_count": 0,
        "forward_only": True,
        "hard_failures": [],
        "blocking_reasons": [],
        "terminal": {"kind": "ARC"},
        "path": [list(pose) for pose in _JOINT_PATH],
    }


def _candidate(connector_planner="vln.connector.analytic") -> JointParkingCandidate:
    return JointParkingCandidate(
        candidate_id="SYNTH-conn-01",
        connector_planner=connector_planner,
        start_pose=START.to_metadata(),
        connector=_connector(),
        staging_pose={
            "endpoint_id": "e-01",
            "x": -4.2,
            "y": -11.7,
            "yaw_rad": -math.pi / 2,
            "standoff_m": 0.5,
            "lateral_m": 0.05,
        },
        approach={"status": "OK", "family_id": "HYBRID_01"},
        alignment={
            "status": "OK",
            "phase": "FINAL",
            "lateral_error_m": 0.02,
            "longitudinal_error_m": 0.03,
            "heading_error_deg": 0.4,
            "correction_m": 0.0,
        },
        entry={
            "status": "OK",
            "metrics": {
                "alignment_status": "OK",
                "entry_steer_margin_deg": 12.0,
                "entry_route_length_m": 2.3,
                "entry_terminal_boundary_clearance_m": 0.3,
            },
        },
        feasible=True,
        classification="FEASIBLE",
        soft_costs={"path_length_m": 6.2},
    )


def _plan(
    *,
    connector_planner="vln.connector.analytic",
    status=JointPlanningStatus.FEASIBLE,
) -> JointParkingPlan:
    candidate = _candidate(connector_planner) if status == JointPlanningStatus.FEASIBLE else None
    return JointParkingPlan(
        status=status,
        scene_id=SCENE_ID,
        target_id=BAY03_ID,
        start_pose=START,
        selected=candidate,
        candidates=() if candidate is None else (candidate,),
        reasons=() if candidate is not None else ("no complete candidate",),
        inputs_metadata={"SYNTHETIC_TEST_FIXTURE": True},
        config={},
    )


def _planner_input() -> dict:
    return {
        "scene_id": SCENE_ID,
        "task_id": TASK_ID,
        "target": TARGET.to_metadata(),
        "start": START.to_metadata(),
        "cells": CELLS.to_metadata(),
        "known_obstacle_count": 0,
        "unknown_obstacle_count": 0,
        "evidence_dir": "SYNTHETIC_TEST_FIXTURE",
        "config": {},
        "source_constraint_candidate_key": "key-a",
        "source_bay_id": BAY03_ID,
        "source_slot_node_id": PARKING_SLOT_NODE_ID,
    }


def _planned_result(
    *,
    connector_planner="vln.connector.analytic",
) -> PlannerAdapterResult:
    plan = _plan(connector_planner=connector_planner)
    gate = PlannerReadinessGate(
        status=GATE_READY_FOR_PLANNER,
        reasons=(),
        checks=dict(_READY_CHECKS),
    )
    selected_id = None if plan.selected is None else plan.selected.candidate_id
    return PlannerAdapterResult(
        schema_version=PLANNER_ADAPTER_SCHEMA_VERSION,
        status=STATUS_PLANNED,
        task_id=TASK_ID,
        scene_id=SCENE_ID,
        grounding_status=GROUNDING_GROUNDED,
        grounding_planning_readiness=PLANNING_READY,
        gate=gate,
        selected_candidate_key="key-a",
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        planner_invoked=True,
        planner_call_count=1,
        planner_input=_planner_input(),
        plan=plan,
        planner_status=plan.status,
        selected_plan_candidate_id=selected_id,
        stage_results={"connector": dict(plan.selected.connector) if plan.selected else None},
        planner_error=None,
        blocking_reasons=(),
        source_references={},
        provenance={"SYNTHETIC_TEST_FIXTURE": True},
        created_at_utc=TS,
    )


def _blocked_result(
    *,
    gate_status: str,
    reasons: tuple,
    checks: dict | None = None,
) -> PlannerAdapterResult:
    gate = PlannerReadinessGate(
        status=gate_status,
        reasons=tuple(reasons),
        checks=dict(_READY_CHECKS if checks is None else checks),
    )
    return PlannerAdapterResult(
        schema_version=PLANNER_ADAPTER_SCHEMA_VERSION,
        status=gate_status,
        task_id=TASK_ID,
        scene_id=SCENE_ID,
        grounding_status=GROUNDING_GROUNDED,
        grounding_planning_readiness=PLANNING_NOT_READY,
        gate=gate,
        selected_candidate_key="key-a",
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        planner_invoked=False,
        planner_call_count=0,
        planner_input=None,
        plan=None,
        planner_status=None,
        selected_plan_candidate_id=None,
        stage_results={},
        planner_error=None,
        blocking_reasons=tuple(reasons),
        source_references={},
        provenance={"SYNTHETIC_TEST_FIXTURE": True},
        created_at_utc=TS,
    )


def _failed_plan_result(status: str) -> PlannerAdapterResult:
    plan = _plan(status=status)
    return PlannerAdapterResult(
        schema_version=PLANNER_ADAPTER_SCHEMA_VERSION,
        status=STATUS_PLANNING_FAILED,
        task_id=TASK_ID,
        scene_id=SCENE_ID,
        grounding_status=GROUNDING_GROUNDED,
        grounding_planning_readiness=PLANNING_READY,
        gate=PlannerReadinessGate(
            status=GATE_READY_FOR_PLANNER,
            reasons=(),
            checks=dict(_READY_CHECKS),
        ),
        selected_candidate_key="key-a",
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        planner_invoked=True,
        planner_call_count=1,
        planner_input=_planner_input(),
        plan=plan,
        planner_status=status,
        selected_plan_candidate_id=None,
        stage_results={},
        planner_error=None,
        blocking_reasons=tuple(plan.reasons),
        source_references={},
        provenance={"SYNTHETIC_TEST_FIXTURE": True},
        created_at_utc=TS,
    )


def _registry_without(*excluded: str) -> SkillRegistry:
    source = build_default_registry()
    subset = SkillRegistry()
    for skill_id in source.skill_ids:
        if skill_id in excluded:
            continue
        subset.register(source.get(skill_id))
    return subset


class _StubRuntime:
    def __init__(self) -> None:
        self.calls = []

    def run(self, graph, validation, context, *, prior_state=None):
        self.calls.append(
            {
                "graph": graph,
                "validation": validation,
                "context": dict(context),
                "prior_state": prior_state,
            }
        )
        return SimpleNamespace(parking_completed=False, status="EXECUTED")


# --------------------------------------------------------------------------- #
# 1. FEASIBLE planner result -> composer -> validator -> graph
# --------------------------------------------------------------------------- #


def test_feasible_planner_result_composes_and_validates_graph():
    result = compose_planner_graph(_planned_result())

    assert result.status == PlannerGraphStatus.GRAPH_VALIDATED
    assert result.composition_succeeded is True
    assert result.graph_validated is True
    assert result.execution_ready is True
    assert result.graph is not None
    assert result.validation is not None and result.validation.ok
    node_ids = set(result.graph.node_ids)
    assert {
        "plan_approach",
        "plan_connector",
        "align_vehicle",
        "verify_alignment",
        "enter_bay",
        "verify_entry",
        "verify_final",
        "completion_gate",
    } <= node_ids
    # The joint plan evidence reached the composer and the validator.
    assert result.composition.planning["joint"]["candidate_id"] == "SYNTH-conn-01"
    assert result.validation.checks["joint_plan"] is True
    # A validated graph is not an authorization or a completion.
    assert result.kernel_authorization_granted is False
    assert result.parking_completed is False
    assert result.vehicle_executed is False
    metadata = result.to_metadata()
    assert metadata["runtime_accepted"] is False
    assert metadata["kernel_authorization_granted"] is False
    assert metadata["parking_completed"] is False


# --------------------------------------------------------------------------- #
# 2./3. real stage -> registered capability mapping, including variants
# --------------------------------------------------------------------------- #


def test_connector_alignment_entry_map_to_registered_capabilities():
    result = compose_planner_graph(_planned_result())
    connector = result.stage_binding("connector")
    alignment = result.stage_binding("alignment")
    alignment_verify = result.stage_binding("alignment_verification")
    entry = result.stage_binding("entry")
    entry_verify = result.stage_binding("entry_verification")

    assert connector.status == StageBindingStatus.MATCHED
    assert connector.selected_skill_id == "vln.connector.analytic"
    assert connector.execution_mode == "compute"
    assert connector.requires_kernel_authorization is False

    assert alignment.selected_skill_id == "vln.motion.alignment"
    assert alignment.execution_mode == "motion"
    assert alignment.kernel_capability == "parking.move"
    assert alignment.requires_kernel_authorization is True

    assert alignment_verify.selected_skill_id == "vln.verification.alignment"
    assert alignment_verify.execution_mode == "verify"

    assert entry.selected_skill_id == "vln.motion.entry"
    assert entry.execution_mode == "motion"
    assert entry.kernel_capability == "parking.move"

    assert entry_verify.selected_skill_id == "vln.verification.entry"
    assert entry_verify.execution_mode == "verify"

    # The composed graph uses the same capabilities the stages matched.
    assert result.graph.node("plan_connector").skill_id == "vln.connector.analytic"
    assert result.graph.node("align_vehicle").skill_id == "vln.motion.alignment"
    assert result.graph.node("verify_alignment").skill_id == "vln.verification.alignment"
    assert result.graph.node("enter_bay").skill_id == "vln.motion.entry"
    assert result.graph.node("verify_entry").skill_id == "vln.verification.entry"


def test_stage_matching_uses_registry_capabilities_not_a_fixed_skill_id():
    registry = build_default_registry()
    registry.register(
        SkillContract(
            skill_id="tests.synthetic.alignment_motion",
            name="SYNTHETIC_TEST_FIXTURE alignment motion",
            version="1.0.0",
            description=(
                "SYNTHETIC_TEST_FIXTURE: a second declared alignment-stage "
                "capability that the composer did not select"
            ),
            input_schema=(
                PortSpec("staging_pose", "pose"),
                PortSpec("target", "object", required=False),
            ),
            output_schema=(PortSpec("motion_result", "object"),),
            required_capabilities=("vehicle_stopped",),
            execution_mode=SkillMode.MOTION,
            implementation_reference="vln.carla.kernel_bridge:CarlaExecutionBridge.register_permit",
            status=SkillStatus.DELEGATED,
            existing_stage="alignment",
            kernel_capability="parking.move",
        )
    )
    result = compose_planner_graph(_planned_result(), registry=registry)
    assert result.status == PlannerGraphStatus.GRAPH_VALIDATED
    alignment = result.stage_binding("alignment")
    assert set(alignment.candidate_skill_ids) == {
        "tests.synthetic.alignment_motion",
        "vln.motion.alignment",
    }
    # The composer's selection is authoritative and stayed on the registered
    # production capability.
    assert alignment.selected_skill_id == "vln.motion.alignment"


def test_topology_connector_planner_selects_topology_capability():
    result = compose_planner_graph(
        _planned_result(connector_planner="vln.connector.topology")
    )
    assert result.status == PlannerGraphStatus.GRAPH_VALIDATED
    connector = result.stage_binding("connector")
    assert connector.selected_skill_id == "vln.connector.topology"
    assert result.graph.node("plan_connector").skill_id == "vln.connector.topology"
    assert result.validation.checks["joint_plan"] is True


# --------------------------------------------------------------------------- #
# 4. missing / unregistered stage capability -> explicit failure
# --------------------------------------------------------------------------- #


def test_unregistered_connector_planner_is_composition_failure():
    result = compose_planner_graph(
        _planned_result(connector_planner="vln.connector.unregistered")
    )
    assert result.status == PlannerGraphStatus.PLANNING_STAGE_UNSUPPORTED
    assert result.graph is None
    assert result.graph_validated is False
    connector = result.stage_binding("connector")
    assert connector.status == StageBindingStatus.NO_REGISTERED_SKILL
    assert any(
        "CONNECTOR_PLANNER_NOT_REGISTERED" in reason
        for reason in result.blocking_reasons
    )


def test_registry_without_completion_gate_is_a_composition_failure():
    registry = _registry_without("vln.verification.completion_gate")
    result = compose_planner_graph(_planned_result(), registry=registry)
    assert result.status == PlannerGraphStatus.COMPOSITION_FAILED
    assert result.graph is None
    assert result.composition is not None
    assert result.composition_succeeded is False
    assert any(
        "completion_gate" in reason for reason in result.blocking_reasons
    )


def test_registry_without_entry_motion_refuses_before_composition():
    registry = _registry_without("vln.motion.entry")
    result = compose_planner_graph(_planned_result(), registry=registry)
    assert result.status == PlannerGraphStatus.PLANNING_STAGE_UNSUPPORTED
    assert result.graph is None
    entry = result.stage_binding("entry")
    assert entry.status == StageBindingStatus.NO_REGISTERED_SKILL
    assert any("NO_REGISTERED_SKILL" in reason for reason in entry.reasons)


# --------------------------------------------------------------------------- #
# 5. infeasible plan -> no executable graph
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "status",
    [JointPlanningStatus.INFEASIBLE, JointPlanningStatus.UNKNOWN],
)
def test_non_feasible_plan_never_produces_a_graph(status):
    composed = compose_planner_graph(_failed_plan_result(status))
    assert composed.status == PlannerGraphStatus.PLANNER_NOT_PLANNED
    assert composed.graph is None
    assert composed.composition is None
    assert composed.composition_succeeded is False
    assert composed.graph_validated is False


# --------------------------------------------------------------------------- #
# 6. NOT_READY grounding -> no executable graph
# --------------------------------------------------------------------------- #


def test_grounding_not_ready_never_composes():
    result = _blocked_result(
        gate_status=GATE_GROUNDED_NOT_READY,
        reasons=("GROUNDING_NOT_READY:NOT_READY",),
    )
    composed = compose_planner_graph(result)
    assert composed.status == PlannerGraphStatus.PLANNER_NOT_READY
    assert composed.graph is None
    assert composed.planner_invoked is False
    assert composed.planner_blocking_reasons == ("GROUNDING_NOT_READY:NOT_READY",)
    assert "GROUNDING_NOT_READY:NOT_READY" in composed.to_metadata()[
        "planner_adapter"
    ]["gate"]["reasons"]


# --------------------------------------------------------------------------- #
# 7. UNKNOWN / CONFLICT / CLEAR_AT_TESTED_QUERY are preserved
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "occupancy_reason",
    [
        "OCCUPANCY_NOT_VACANT:UNKNOWN",
        "OCCUPANCY_NOT_VACANT:OCCUPIED",
        "RUNTIME_OCCUPANCY_CONFLICTS:CONFLICT",
        "OCCUPANCY_NOT_VACANT:CLEAR_AT_TESTED_QUERY",
    ],
)
def test_occupancy_states_are_preserved_and_block(occupancy_reason):
    checks = dict(_READY_CHECKS)
    checks["occupancy_vacant"] = False
    if "CONFLICT" in occupancy_reason:
        checks["runtime_occupancy_not_conflicting"] = False
    result = _blocked_result(
        gate_status=GATE_OCCUPANCY_NOT_CONFIRMED,
        reasons=(occupancy_reason,),
        checks=checks,
    )
    composed = compose_planner_graph(result)
    assert composed.status == PlannerGraphStatus.PLANNER_NOT_READY
    assert composed.graph is None
    assert occupancy_reason in composed.planner_blocking_reasons
    gate_checks = composed.to_metadata()["planner_adapter"]["gate"]["checks"]
    assert gate_checks["occupancy_vacant"] is False
    if "CONFLICT" in occupancy_reason:
        assert gate_checks["runtime_occupancy_not_conflicting"] is False


# --------------------------------------------------------------------------- #
# 8./9. contract incompatibility -> validator rejects -> runtime not reached
# --------------------------------------------------------------------------- #


def _registry_with_bumped_version(skill_id: str, version: str) -> SkillRegistry:
    source = build_default_registry()
    bumped = SkillRegistry()
    for current_id in source.skill_ids:
        contract = source.get(current_id)
        if current_id == skill_id:
            contract = replace(contract, version=version)
        bumped.register(contract)
    return bumped


def test_contract_version_incompatibility_is_rejected_before_runtime():
    validation_registry = _registry_with_bumped_version("vln.motion.alignment", "2.0.0")
    result = compose_planner_graph(
        _planned_result(), validation_registry=validation_registry
    )
    assert result.status == PlannerGraphStatus.GRAPH_INVALID
    assert result.composition_succeeded is True
    assert result.graph_validated is False
    assert result.execution_ready is False
    assert "VERSION_MISMATCH" in result.validation.error_codes()

    runtime = _StubRuntime()
    submission = submit_to_runtime(result, runtime)
    assert submission.accepted is False
    assert runtime.calls == []


def test_failed_validation_never_reaches_runtime():
    validation_registry = _registry_with_bumped_version("vln.motion.entry", "2.0.0")
    result = compose_planner_graph(
        _planned_result(), validation_registry=validation_registry
    )
    runtime = _StubRuntime()
    submission = hand_graph_to_runtime(
        result.graph, result.validation, runtime, {}
    )
    assert submission.accepted is False
    assert submission.validation_ok is False
    assert any(
        reason.startswith("GRAPH_VALIDATION_FAILED:")
        for reason in submission.reasons
    )
    assert runtime.calls == []


# --------------------------------------------------------------------------- #
# 10. graph generation does not authorize Kernel motion
# --------------------------------------------------------------------------- #


def test_graph_generation_does_not_request_kernel_authorization():
    result = compose_planner_graph(_planned_result())
    assert result.graph_validated is True
    assert result.kernel_authorization_granted is False
    assert result.provenance["kernel_session_created"] is False
    assert result.provenance["kernel_permit_registered"] is False
    assert result.graph.metadata.get("kernel_authorization_granted") is False
    for node in result.graph.nodes:
        assert node.metadata.get("kernel_authorization_granted") is None
    assert result.to_metadata()["kernel_authorization_granted"] is False


# --------------------------------------------------------------------------- #
# 11. existing CAP-13 graph runtime interface compatibility
# --------------------------------------------------------------------------- #


def test_validated_graph_is_accepted_by_real_graph_session_runner():
    def _compute(inputs):
        return {"outcome": FailureState.OK, "result": 1}

    registry = SkillRegistry()
    registry.register(
        SkillContract(
            skill_id="tests.synthetic.compute",
            name="SYNTHETIC_TEST_FIXTURE compute",
            version="1.0.0",
            description="SYNTHETIC_TEST_FIXTURE: one executable compute node",
            input_schema=(PortSpec("value", "number", required=False),),
            output_schema=(PortSpec("result", "number"),),
            execution_mode=SkillMode.COMPUTE,
            implementation_reference="vln.skills.builtin:classify_approach_counts",
            implementation=_compute,
            status=SkillStatus.IMPLEMENTED,
        )
    )
    graph = SkillGraph(
        graph_id="sg-synthetic-runtime",
        task_id="task-synthetic",
        scene_id="scene-synthetic",
        nodes=(
            SkillNode(
                node_id="compute",
                skill_id="tests.synthetic.compute",
                skill_version="1.0.0",
            ),
        ),
        terminal_node_ids=("compute",),
        entry_node_ids=("compute",),
    )
    validation = SkillGraphValidator(
        registry, require_completion_gate=False
    ).validate(graph)
    assert validation.ok and validation.execution_ready

    runner = GraphSessionRunner(registry)
    submission = hand_graph_to_runtime(graph, validation, runner, {})
    assert submission.accepted is True
    assert submission.validation_ok is True
    assert submission.execution_ready is True
    assert submission.kernel_authorization_granted is False
    assert submission.run_state is not None
    assert submission.run_state.status == "EXECUTED"
    assert submission.run_state.node("compute").state == "COMPLETED"


# --------------------------------------------------------------------------- #
# 12. AB-03-08-01: the selected candidate is the execution hand-off
# --------------------------------------------------------------------------- #


def test_selected_candidate_becomes_the_execution_handoff():
    result = compose_planner_graph(_planned_result())
    assert result.status == PlannerGraphStatus.GRAPH_VALIDATED
    selected = result.planning_evidence.joint
    assert selected is not None
    assert result.joint_candidate is not None
    assert result.joint_candidate["candidate_id"] == selected.candidate_id
    execution = result.joint_execution_plan
    assert execution is not None
    assert execution["candidate_id"] == selected.candidate_id
    assert execution["staging_pose"]["x"] == pytest.approx(
        selected.staging_pose["x"]
    )
    assert execution["staging_pose"]["y"] == pytest.approx(
        selected.staging_pose["y"]
    )
    assert execution["staging_pose"]["yaw_rad"] == pytest.approx(
        selected.staging_pose["yaw_rad"]
    )
    assert execution["terminal_kind"] == "ARC"
    # The exact evaluated trajectory, not a re-sampled one.
    assert execution["poses"] == [
        [round(x, 6), round(y, 6), round(yaw, 9)]
        for x, y, yaw in selected.connector["path"]
    ]
    metadata = result.to_metadata()
    assert metadata["joint_candidate"]["candidate_id"] == selected.candidate_id
    assert metadata["joint_execution_plan"]["candidate_id"] == selected.candidate_id


def _plan_with_two_feasible_candidates() -> JointParkingPlan:
    chosen = _candidate()
    other = replace(
        chosen,
        candidate_id="SYNTH-conn-00",
        staging_pose={
            "endpoint_id": "e-00",
            "x": -4.0,
            "y": -11.5,
            "yaw_rad": -math.pi / 2,
            "standoff_m": 0.7,
            "lateral_m": 0.0,
        },
    )
    return replace(
        _plan(),
        selected=chosen,
        candidates=(other, chosen),
    )


def test_handoff_uses_the_selected_candidate_not_another_feasible_one():
    result = compose_planner_graph(
        replace(
            _planned_result(),
            plan=_plan_with_two_feasible_candidates(),
            selected_plan_candidate_id="SYNTH-conn-01",
        )
    )
    assert result.status == PlannerGraphStatus.GRAPH_VALIDATED
    assert result.joint_execution_plan["candidate_id"] == "SYNTH-conn-01"
    assert result.graph.metadata["joint_candidate_id"] == "SYNTH-conn-01"
    assert result.graph.node("plan_approach").metadata["joint_candidate_id"] == (
        "SYNTH-conn-01"
    )


@pytest.mark.parametrize(
    "mutate",
    [
        lambda connector: {**connector, "path": []},
        lambda connector: {**connector, "terminal": None},
        lambda connector: {**connector, "terminal": {"kind": "NONE"}},
        # The declared terminal must match the evaluated trajectory.
        lambda connector: {**connector, "terminal": {"kind": "LINE"}},
    ],
)
def test_candidate_without_an_executable_trajectory_never_produces_a_graph(mutate):
    candidate = _candidate()
    broken = replace(
        candidate, connector=mutate(dict(candidate.connector))
    )
    plan = replace(_plan(), selected=broken, candidates=(broken,))
    composed = compose_planner_graph(
        replace(_planned_result(), plan=plan)
    )
    assert composed.status == PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE
    assert composed.graph is None
    assert any(
        reason.startswith("JOINT_EXECUTION_PLAN_UNUSABLE:")
        for reason in composed.blocking_reasons
    )


def test_joint_plan_for_another_target_is_refused():
    plan = replace(_plan(), target_id="bay11")
    composed = compose_planner_graph(replace(_planned_result(), plan=plan))
    assert composed.status == PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE
    assert composed.graph is None
    assert any(
        reason.startswith("JOINT_PLAN_TARGET_MISMATCH:")
        for reason in composed.blocking_reasons
    )