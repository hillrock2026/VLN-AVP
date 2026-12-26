"""AB-03-03-02: production context, evidence provenance and graph identity.

All planner/session fixtures here are explicitly synthetic
(``SYNTHETIC_TEST_FIXTURE``); they exercise the real contracts, composer,
validator, production registry, executor attachment and CAP-13 runtime
interface. They are not a CARLA run.
"""

from __future__ import annotations

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.automatic_target_grounding import (
    GROUNDING_GROUNDED,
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
    GATE_READY_FOR_PLANNER,
    PLANNER_ADAPTER_SCHEMA_VERSION,
    STATUS_PLANNED,
    PlannerAdapterResult,
    PlannerReadinessGate,
)
from vln.skills import (
    CompositionStatus,
    EvidenceSource,
    PlannerGraphStatus,
    StageBindingStatus,
    TaskConstraints,
    VehicleSnapshot,
    build_default_registry,
    build_production_graph_context,
    compose_planner_graph,
    derive_geometry_evidence,
    submit_to_runtime,
)
from vln.skills.contract import SkillStatus
from vln.skills.graph import SkillGraph, SkillNode
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.production_context import ContextBindingStatus
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.session_runtime import GraphSessionRunner
from vln.skills.validator import SkillGraphValidator

TS = "2026-01-01T00:00:00+00:00"
TASK_ID = "task-ab030302"
SCENE_ID = "TestMap:snap-static-00"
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
VEHICLE = VehicleSnapshot(stopped=True, speed_mps=0.0, collision_count=0)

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


def _connector() -> dict:
    return {
        "family_id": "HYBRID_01",
        "path_length_m": 6.2,
        "min_obstacle_clearance_m": 0.8,
        "min_boundary_clearance_m": 0.4,
        "known_obstacle_pose_count": 0,
        "unknown_pose_count": 0,
        "outside_coverage_pose_count": 0,
        "hard_failures": [],
        "blocking_reasons": [],
        "terminal": {"kind": "ARC"},
        "path": [list(pose) for pose in _JOINT_PATH],
    }


def _plan(connector_planner="vln.connector.analytic") -> JointParkingPlan:
    candidate = JointParkingCandidate(
        candidate_id="SYNTH-conn-01",
        connector_planner=connector_planner,
        start_pose=START.to_metadata(),
        connector=_connector(),
        staging_pose={
            "endpoint_id": "e-01",
            "x": -4.2,
            "y": -11.7,
            "yaw_rad": -math.pi / 2,
        },
        approach={"status": "OK"},
        alignment={"status": "OK", "phase": "FINAL"},
        entry={"status": "OK", "metrics": {"alignment_status": "OK"}},
        feasible=True,
        classification="FEASIBLE",
        soft_costs={"path_length_m": 6.2},
    )
    return JointParkingPlan(
        status=JointPlanningStatus.FEASIBLE,
        scene_id=SCENE_ID,
        target_id=BAY03_ID,
        start_pose=START,
        selected=candidate,
        candidates=(candidate,),
        inputs_metadata={"SYNTHETIC_TEST_FIXTURE": True},
        config={},
    )


def _planner_input(target_meta=None) -> dict:
    return {
        "scene_id": SCENE_ID,
        "task_id": TASK_ID,
        "target": TARGET.to_metadata() if target_meta is None else target_meta,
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
    planner_input=None,
) -> PlannerAdapterResult:
    plan = _plan(connector_planner)
    return PlannerAdapterResult(
        schema_version=PLANNER_ADAPTER_SCHEMA_VERSION,
        status=STATUS_PLANNED,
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
        planner_input=planner_input or _planner_input(),
        plan=plan,
        planner_status=plan.status,
        selected_plan_candidate_id=plan.selected.candidate_id,
        stage_results={"connector": dict(plan.selected.connector)},
        planner_error=None,
        blocking_reasons=(),
        source_references={},
        provenance={"SYNTHETIC_TEST_FIXTURE": True},
        created_at_utc=TS,
    )


def _live_registry(*, attach: bool = True):
    registry = build_production_registry()
    if not attach:
        return registry
    link = KernelSessionLink(object(), session_id="sess-synthetic")

    def dummy_stage(inputs):
        return {"outcome": "OK"}

    def dummy_executor(inputs):
        return {"outcome": "OK"}

    executors: dict = {}
    for skill_id in registry.skill_ids:
        contract = registry.get(skill_id)
        if contract.execution_mode == "motion":
            executors[skill_id] = KernelMotionDelegate(
                link, dummy_stage, stage_name="synthetic"
            )
        elif contract.status == SkillStatus.DECLARED:
            executors[skill_id] = dummy_executor
    attach_stage_executors(registry, executors)
    return registry


def _session_context() -> dict:
    """Synthetic stand-ins for the live session objects (identity only)."""

    return {
        "session": SimpleNamespace(world=object()),
        "ego": SimpleNamespace(id=7),
        "session_id": "sess-synthetic",
        "scenario": SimpleNamespace(scenario_id="scenario-synthetic"),
        "instruction": "SYNTHETIC_TEST_FIXTURE: park in bay03",
        "state": {},
    }


def _scene_context(**overrides):
    values = {
        "scene_id": SCENE_ID,
        "approach_scene": SimpleNamespace(source="SYNTHETIC_TEST_FIXTURE"),
        "selected_target": SimpleNamespace(source="SYNTHETIC_TEST_FIXTURE"),
        "bay_geometry": SimpleNamespace(source="SYNTHETIC_TEST_FIXTURE"),
        "search_inputs": SimpleNamespace(source="SYNTHETIC_TEST_FIXTURE"),
        "scenario": SimpleNamespace(scenario_id="scenario-synthetic"),
        "reobserve_request": SimpleNamespace(source="SYNTHETIC_TEST_FIXTURE"),
        "joint_candidate": _plan().selected.to_metadata(),
    }
    values.update(overrides)
    return values


class _StubRuntime:
    def __init__(self, parking_completed=False):
        self.calls = []
        self.parking_completed = parking_completed

    def run(self, graph, validation, context, *, prior_state=None):
        self.calls.append((graph, validation, context, prior_state))
        return SimpleNamespace(
            parking_completed=self.parking_completed,
            status="EXECUTED",
            to_dict=lambda: {"status": "EXECUTED"},
        )


# --------------------------------------------------------------------------- #
# 1./2. production graph composition and per-contract context binding
# --------------------------------------------------------------------------- #


def test_production_profile_composes_live_chain_from_planner_evidence():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    assert result.execution_profile == "production"
    assert result.status == PlannerGraphStatus.GRAPH_VALIDATED
    assert result.composition.status == CompositionStatus.PENDING_EVIDENCE
    assert result.composition_succeeded is True
    assert result.graph_validated is True
    assert result.execution_ready is True
    assert result.validation.graph_fingerprint == result.graph.fingerprint()
    nodes = set(result.graph.node_ids)
    assert {
        "understand_task",
        "bind_target",
        "plan_approach",
        "execute_approach",
        "verify_target_occupancy",
        "align_vehicle",
        "verify_alignment",
        "enter_bay",
        "verify_entry",
        "refine_pose",
        "verify_final",
        "completion_gate",
    } <= nodes
    # The recorded connector path is executed by the live approach chain.
    connector = result.stage_binding("connector")
    assert connector.status == StageBindingStatus.MATCHED
    assert connector.selected_skill_id == "vln.motion.approach"
    assert connector.requires_kernel_authorization is True
    assert result.stage_binding("alignment").selected_skill_id == "vln.motion.alignment"
    assert result.stage_binding("entry").selected_skill_id == "vln.motion.entry"


def test_production_context_binds_every_node_against_its_contract():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    binding = build_production_graph_context(
        result.graph,
        registry,
        task_id=TASK_ID,
        instruction="SYNTHETIC_TEST_FIXTURE: park in bay03",
        session_context=_session_context(),
        scene_context=_scene_context(),
        vehicle=result.vehicle,
        vehicle_source="SESSION_EGO_SNAPSHOT",
        synthetic=True,
    )
    assert binding.ready is True
    assert binding.missing == ()
    assert binding.invalid == ()
    assert all(
        node.status == ContextBindingStatus.READY
        for node in binding.node_bindings
    )
    # Each node resolves only the paths its own contract declares.
    approach = binding.node("plan_approach")
    approach_paths = {item["path"] for item in approach.context_bindings}
    assert "run.session_context" in approach_paths
    assert "task.task_id" in approach_paths
    final = binding.node("verify_final")
    final_paths = {item["path"] for item in final.context_bindings}
    assert final_paths == {"run.session_context"}
    assert final.deferred_node_outputs
    assert binding.provenance["vehicle_source"] == "SESSION_EGO_SNAPSHOT"
    assert binding.provenance["synthetic_inputs"] is True


def test_missing_required_context_blocks_runtime_handoff():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    scene = _scene_context()
    scene.pop("scenario")
    binding = build_production_graph_context(
        result.graph,
        registry,
        task_id=TASK_ID,
        session_context=_session_context(),
        scene_context=scene,
        vehicle=result.vehicle,
    )
    assert binding.ready is False
    approach = binding.node("execute_approach")
    assert approach.status == ContextBindingStatus.MISSING_CONTEXT
    assert any("scene.scenario" in item for item in approach.missing)

    runtime = _StubRuntime()
    submission = submit_to_runtime(
        result, runtime, context_binding=binding
    )
    assert submission.accepted is False
    assert "CONTEXT_BINDING_NOT_READY" in submission.reasons
    assert runtime.calls == []


def test_production_requires_an_explicit_context_binding():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    assert result.execution_profile == "production"
    assert result.execution_ready is True

    runtime = _StubRuntime()
    submission = submit_to_runtime(result, runtime)
    assert submission.accepted is False
    assert submission.reasons == ("CONTEXT_BINDING_REQUIRED",)
    assert runtime.calls == []

    # A raw/empty context mapping is not an implicit binding either.
    runtime = _StubRuntime()
    submission = submit_to_runtime(result, runtime, context={})
    assert submission.accepted is False
    assert submission.reasons == ("CONTEXT_BINDING_REQUIRED",)
    assert runtime.calls == []


def test_wrong_context_type_is_rejected():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    binding = build_production_graph_context(
        result.graph,
        registry,
        task_id=TASK_ID,
        session_context=_session_context(),
        scene_context=_scene_context(),
        vehicle=result.vehicle,
        extra_context={"task": {"task_id": 123}},
    )
    assert binding.ready is False
    invalid = " ".join(binding.invalid)
    assert "TYPE" in invalid


# --------------------------------------------------------------------------- #
# 3./4. vehicle provenance
# --------------------------------------------------------------------------- #


def test_production_requires_a_real_vehicle_snapshot():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=None,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    assert result.status == PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE
    assert "VEHICLE_SNAPSHOT_MISSING" in result.blocking_reasons
    assert result.graph is None


def test_offline_vehicle_comes_from_the_recorded_start_pose():
    result = compose_planner_graph(_planned_result())
    assert result.vehicle is not None
    assert result.vehicle.stopped is True
    assert result.vehicle_provenance["source"] == "PLANNER_EGO_START_POSE"
    assert result.evidence_sources["vehicle"] == EvidenceSource.SYNTHETIC_TEST_FIXTURE


def test_moving_start_pose_keeps_motion_capabilities_unmet():
    moving = replace(START, speed_mps=1.0)
    result = compose_planner_graph(
        _planned_result(), vehicle=VehicleSnapshot(stopped=False, speed_mps=1.0)
    )
    # The composer must not select motion skills from a moving vehicle.
    assert result.status == PlannerGraphStatus.PLANNING_STAGE_UNSUPPORTED
    assert result.graph is None
    alignment = result.stage_binding("alignment")
    assert alignment.status in (
        StageBindingStatus.CAPABILITY_UNMET,
        StageBindingStatus.NO_REGISTERED_SKILL,
        StageBindingStatus.NOT_COMPOSED,
    )
    assert moving.speed_mps == 1.0


# --------------------------------------------------------------------------- #
# 5. geometry provenance fails closed
# --------------------------------------------------------------------------- #


def test_missing_geometry_status_is_rejected():
    target = TARGET.to_metadata()
    target.pop("geometry_status", None)
    result = compose_planner_graph(
        _planned_result(planner_input=_planner_input(target))
    )
    assert result.status == PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE
    assert any(
        "GEOMETRY_STATUS_MISSING" in reason
        for reason in result.blocking_reasons
    )
    assert result.graph is None


def test_unknown_geometry_source_is_not_promoted():
    target = TARGET.to_metadata()
    target["source"] = "mystery provider"
    evidence = derive_geometry_evidence(
        _planned_result(planner_input=_planner_input(target))
    )
    assert evidence.production_valid is False
    assert evidence.source_label == EvidenceSource.UNKNOWN_SOURCE
    result = compose_planner_graph(
        _planned_result(planner_input=_planner_input(target))
    )
    assert result.status == PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE
    assert any(
        "TARGET_GEOMETRY_SOURCE_NOT_MEASURED" in reason
        for reason in result.blocking_reasons
    )


def test_synthetic_geometry_source_is_not_production_geometry():
    target = TARGET.to_metadata()
    target["source"] = "SYNTHETIC_TEST_FIXTURE: fake polygon"
    result = compose_planner_graph(
        _planned_result(planner_input=_planner_input(target))
    )
    assert result.status == PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE
    assert any(
        "SYNTHETIC_TEST_FIXTURE" in reason
        for reason in result.blocking_reasons
    )


def test_synthetic_planner_inputs_are_labelled_not_promoted():
    result = compose_planner_graph(_planned_result())
    assert result.status == PlannerGraphStatus.GRAPH_VALIDATED
    assert (
        result.evidence_sources["planner_result"]
        == EvidenceSource.SYNTHETIC_TEST_FIXTURE
    )
    assert result.to_metadata()["evidence_sources"]["vehicle"] == (
        EvidenceSource.SYNTHETIC_TEST_FIXTURE
    )


# --------------------------------------------------------------------------- #
# 6. graph identity: content fingerprint binds validation and runtime
# --------------------------------------------------------------------------- #


def test_graph_id_and_fingerprint_differ_for_different_skill_content():
    analytic = compose_planner_graph(_planned_result())
    topology = compose_planner_graph(
        _planned_result(connector_planner="vln.connector.topology")
    )
    assert len(analytic.graph.nodes) == len(topology.graph.nodes)
    assert analytic.graph.graph_id != topology.graph.graph_id
    assert analytic.graph.fingerprint() != topology.graph.fingerprint()


def test_validation_cannot_be_reused_for_different_graph_content():
    registry = build_default_registry()
    first = compose_planner_graph(_planned_result())
    second = compose_planner_graph(
        _planned_result(connector_planner="vln.connector.topology")
    )
    # Force the same graph_id to reproduce the reported collision.
    collided = replace(second.graph, graph_id=first.graph.graph_id)
    runner = GraphSessionRunner(registry)
    with pytest.raises(ValueError, match="does not belong to this graph content"):
        runner.run(collided, first.validation, {})


def test_same_node_count_and_ids_cannot_share_a_validation_when_binding_differs():
    registry = build_default_registry()
    result = compose_planner_graph(_planned_result())
    graph = result.graph
    node = graph.node("plan_approach")
    inputs = list(node.inputs)
    changed_inputs = []
    for binding in inputs:
        if binding.port == "store_poses":
            changed_inputs.append(replace(binding, ref=True))
        else:
            changed_inputs.append(binding)
    assert changed_inputs != inputs
    changed_node = replace(node, inputs=tuple(changed_inputs))
    changed = replace(
        graph,
        nodes=tuple(
            changed_node if item.node_id == node.node_id else item
            for item in graph.nodes
        ),
    )
    assert changed.graph_id == graph.graph_id
    assert changed.fingerprint() != graph.fingerprint()
    runner = GraphSessionRunner(registry)
    with pytest.raises(ValueError, match="does not belong to this graph content"):
        runner.run(changed, result.validation, {})


def test_runner_requires_validation_bound_to_graph_fingerprint():
    registry = build_default_registry()
    first = compose_planner_graph(_planned_result())
    validation = first.validation
    assert validation.graph_fingerprint == first.graph.fingerprint()
    tampered = replace(first.graph, graph_id=first.graph.graph_id)
    # Same content and id is accepted structurally, but any content change is
    # rejected even with the same id.
    changed_node = replace(
        tampered.nodes[0],
        skill_version="9.9.9",
    )
    changed = replace(
        tampered,
        nodes=(changed_node,) + tuple(tampered.nodes[1:]),
    )
    runner = GraphSessionRunner(registry)
    with pytest.raises(ValueError, match="does not belong to this graph content"):
        runner.run(changed, validation, {})


# --------------------------------------------------------------------------- #
# 7. executor availability and Kernel motion delegation
# --------------------------------------------------------------------------- #


def test_missing_live_executors_cannot_report_an_executable_graph():
    unattached = _live_registry(attach=False)
    result = compose_planner_graph(
        _planned_result(),
        unattached,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    assert result.status == PlannerGraphStatus.PLANNING_STAGE_UNSUPPORTED
    assert result.graph is None
    assert any(
        "NO_EXECUTABLE_SKILL" in reason
        for reason in result.blocking_reasons
    )


def test_motion_nodes_still_use_kernel_motion_delegates():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    for skill_id in (
        "vln.motion.approach",
        "vln.motion.alignment",
        "vln.motion.entry",
        "vln.motion.refinement",
    ):
        contract = registry.get(skill_id)
        assert isinstance(contract.implementation, KernelMotionDelegate)
        assert contract.implementation.requires_kernel_session is True
        assert contract.status == SkillStatus.DELEGATED
    for node_id in ("execute_approach", "align_vehicle", "enter_bay", "refine_pose"):
        contract = registry.get(result.graph.node(node_id).skill_id)
        assert isinstance(contract.implementation, KernelMotionDelegate)


# --------------------------------------------------------------------------- #
# 8. runtime acceptance vs execution vs completion
# --------------------------------------------------------------------------- #


def test_planner_adapter_result_round_trips_for_session_wiring():
    original = _planned_result()
    loaded = PlannerAdapterResult.from_metadata(original.to_metadata())
    assert loaded.status == original.status
    assert loaded.gate.status == original.gate.status
    assert loaded.task_id == original.task_id
    assert loaded.bay_id == original.bay_id
    assert loaded.slot_node_id == original.slot_node_id
    assert loaded.planner_status == original.planner_status
    assert loaded.selected_plan_candidate_id == original.selected_plan_candidate_id
    assert loaded.plan is not None and loaded.plan.selected is not None
    assert loaded.plan.status == original.plan.status
    assert (
        loaded.plan.selected.candidate_id
        == original.plan.selected.candidate_id
    )
    assert (
        loaded.plan.selected.connector_planner
        == original.plan.selected.connector_planner
    )
    assert loaded.plan.start_pose.speed_mps == 0.0


def test_real_blocked_planner_evidence_loads_for_session_wiring():
    from pathlib import Path

    path = (
        Path(__file__).resolve().parents[2]
        / "docs"
        / "evidence"
        / "ab-03-02-05"
        / "run-01"
        / "adapter-01.json"
    )
    if not path.is_file():
        pytest.skip("real AB-03-02-05 adapter evidence is absent")
    loaded = PlannerAdapterResult.load(path)
    assert loaded.status == "NOT_GROUNDED"
    assert loaded.gate.ready is False
    assert loaded.planner_invoked is False
    assert loaded.plan is None


def test_offline_submission_keeps_the_optional_binding_behaviour():
    result = compose_planner_graph(_planned_result())
    assert result.execution_profile == "offline"
    assert result.graph_validated is True
    assert result.execution_ready is True

    runtime = _StubRuntime()
    submission = submit_to_runtime(result, runtime)
    assert submission.accepted is True
    assert submission.validation_ok is True
    assert submission.execution_ready is True
    assert submission.parking_completed is False
    assert len(runtime.calls) == 1
    graph, validation, _, _ = runtime.calls[0]
    assert graph.fingerprint() == validation.graph_fingerprint


def test_validated_production_graph_does_not_authorize_kernel_motion():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    assert result.graph_validated is True
    assert result.kernel_authorization_granted is False
    assert result.parking_completed is False
    assert result.vehicle_executed is False
    assert result.provenance["kernel_session_created"] is False
    assert result.provenance["kernel_permit_registered"] is False
    metadata = result.to_metadata()
    assert metadata["runtime_accepted"] is False
    assert metadata["kernel_authorization_granted"] is False
    assert metadata["parking_completed"] is False


def test_runtime_acceptance_is_separate_from_parking_completion():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    binding = build_production_graph_context(
        result.graph,
        registry,
        task_id=TASK_ID,
        session_context=_session_context(),
        scene_context=_scene_context(),
        vehicle=result.vehicle,
    )
    runtime = _StubRuntime(parking_completed=False)
    submission = submit_to_runtime(
        result, runtime, context_binding=binding
    )
    assert submission.accepted is True
    assert submission.validation_ok is True
    assert submission.execution_ready is True
    assert submission.parking_completed is False
    assert submission.kernel_authorization_granted is False
    assert len(runtime.calls) == 1
    # The runtime received the exact graph content the validator accepted.
    graph, validation, context, _ = runtime.calls[0]
    assert graph.fingerprint() == validation.graph_fingerprint
    assert context["run"]["session_context"]["session_id"] == "sess-synthetic"


def test_context_binding_must_match_the_submitted_graph():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    # A context assembled for different graph content must not be accepted for
    # this graph, even when every context path itself resolves.
    other_graph = replace(result.graph, graph_id="sg-other-content")
    binding = build_production_graph_context(
        other_graph,
        registry,
        task_id=TASK_ID,
        session_context=_session_context(),
        scene_context=_scene_context(),
        vehicle=result.vehicle,
    )
    runtime = _StubRuntime()
    submission = submit_to_runtime(result, runtime, context_binding=binding)
    assert submission.accepted is False
    assert "CONTEXT_BINDING_GRAPH_MISMATCH" in submission.reasons
    assert runtime.calls == []


# --------------------------------------------------------------------------- #
# 9. offline path still refuses synthetic geometry as measured geometry
# --------------------------------------------------------------------------- #


def test_offline_profile_never_uses_synthetic_geometry():
    scene = {
        "target": TARGET.to_metadata(),
    }
    scene["target"]["source"] = "SYNTHETIC_TEST_FIXTURE"
    result = compose_planner_graph(
        _planned_result(planner_input=_planner_input(scene["target"]))
    )
    assert result.status == PlannerGraphStatus.PLANNER_EVIDENCE_INCOMPLETE
    assert result.graph is None


# --------------------------------------------------------------------------- #
# 10. AB-03-08-01: selected candidate -> production graph -> runtime context
# --------------------------------------------------------------------------- #


def test_production_graph_binds_the_selected_candidate_into_every_stage():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    assert result.status == PlannerGraphStatus.GRAPH_VALIDATED
    graph = result.graph
    approach = graph.node("plan_approach")
    binding = approach.binding("joint_candidate")
    assert binding is not None
    assert binding.kind == "context"
    assert binding.ref == "scene.joint_candidate"
    motion = graph.node("execute_approach")
    trajectory = motion.binding("joint_execution_plan_path")
    assert trajectory is not None
    assert trajectory.ref == "plan_approach.joint_execution_plan_path"
    alignment = graph.node("align_vehicle")
    margin = alignment.binding("joint_execution_plan")
    assert margin is not None
    assert margin.ref == "plan_approach.joint_execution_plan"
    # The hand-off graph is not a claim of authorization or completion.
    assert result.kernel_authorization_granted is False
    assert result.parking_completed is False


def test_production_context_binds_the_exact_selected_candidate():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    binding = build_production_graph_context(
        result.graph,
        registry,
        task_id=TASK_ID,
        instruction="SYNTHETIC_TEST_FIXTURE: park in bay03",
        session_context=_session_context(),
        scene_context=_scene_context(),
        vehicle=result.vehicle,
        vehicle_source="SESSION_EGO_SNAPSHOT",
    )
    assert binding.ready is True
    approach = binding.node("plan_approach")
    candidate_binding = next(
        item
        for item in approach.context_bindings
        if item["path"] == "scene.joint_candidate"
    )
    assert candidate_binding["source_label"] == "SCENE_GEOMETRY"
    runtime = _StubRuntime()
    submission = submit_to_runtime(result, runtime, context_binding=binding)
    assert submission.accepted is True
    _, _, context, _ = runtime.calls[0]
    assert context["scene"]["joint_candidate"]["candidate_id"] == (
        result.joint_candidate["candidate_id"]
    )
    assert context["scene"]["joint_candidate"]["staging_pose"]["x"] == (
        pytest.approx(result.joint_execution_plan["staging_pose"]["x"])
    )
    assert context["scene"]["joint_candidate"]["staging_pose"]["y"] == (
        pytest.approx(result.joint_execution_plan["staging_pose"]["y"])
    )
    assert context["scene"]["joint_candidate"]["staging_pose"]["yaw_rad"] == (
        pytest.approx(result.joint_execution_plan["staging_pose"]["yaw_rad"])
    )


def test_production_context_refuses_missing_or_wrong_joint_candidate():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    missing_scene = _scene_context()
    missing_scene.pop("joint_candidate")
    missing = build_production_graph_context(
        result.graph,
        registry,
        task_id=TASK_ID,
        session_context=_session_context(),
        scene_context=missing_scene,
        vehicle=result.vehicle,
    )
    assert missing.ready is False
    assert any("scene.joint_candidate" in item for item in missing.missing)

    wrong_candidate = dict(result.joint_candidate)
    wrong_candidate["candidate_id"] = "SYNTH-other-candidate"
    wrong = build_production_graph_context(
        result.graph,
        registry,
        task_id=TASK_ID,
        session_context=_session_context(),
        scene_context=_scene_context(joint_candidate=wrong_candidate),
        vehicle=result.vehicle,
    )
    assert wrong.ready is False
    assert any(
        item.startswith("JOINT_CANDIDATE_MISMATCH:")
        for item in wrong.invalid
    )

    infeasible = dict(result.joint_candidate)
    infeasible["feasible"] = False
    refused = build_production_graph_context(
        result.graph,
        registry,
        task_id=TASK_ID,
        session_context=_session_context(),
        scene_context=_scene_context(joint_candidate=infeasible),
        vehicle=result.vehicle,
    )
    assert refused.ready is False
    assert "JOINT_CANDIDATE_NOT_FEASIBLE" in refused.invalid


def test_validator_rejects_a_graph_that_drops_the_selected_candidate():
    registry = _live_registry()
    result = compose_planner_graph(
        _planned_result(),
        registry,
        vehicle=VEHICLE,
        constraints=TaskConstraints(require_refinement=True),
        session_available=True,
    )
    graph = result.graph
    approach = graph.node("plan_approach")
    stripped = replace(
        approach,
        inputs=tuple(
            binding
            for binding in approach.inputs
            if binding.port != "joint_candidate"
        ),
    )
    dropped = replace(
        graph,
        nodes=tuple(
            stripped if node.node_id == approach.node_id else node
            for node in graph.nodes
        ),
    )
    validation = SkillGraphValidator(
        registry,
        context_types=result.composition.context_types,
        facts=result.composition.facts,
        planning=result.planning_evidence,
    ).validate(dropped)
    assert validation.ok is False
    assert "JOINT_PLAN_NOT_CONSUMED" in validation.error_codes()

    motion = graph.node("execute_approach")
    stripped_motion = replace(
        motion,
        inputs=tuple(
            binding
            for binding in motion.inputs
            if binding.port != "joint_execution_plan_path"
        ),
    )
    dropped_motion = replace(
        graph,
        nodes=tuple(
            stripped_motion if node.node_id == motion.node_id else node
            for node in graph.nodes
        ),
    )
    validation = SkillGraphValidator(
        registry,
        context_types=result.composition.context_types,
        facts=result.composition.facts,
        planning=result.planning_evidence,
    ).validate(dropped_motion)
    assert validation.ok is False
    assert "JOINT_EXECUTION_PLAN_NOT_CONSUMED" in validation.error_codes()