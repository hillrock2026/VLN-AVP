"""CAP-14-01: archived joint plan -> production skill graph replay handoff.

The archived plan is a real planner record; the replay builder is explicitly
marked ``replay_handoff`` and composition refuses without a live-state
consistency record. These tests use the real composer/validator/registry and
dummy Kernel delegates, not CARLA.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.parking_verdict import BAY03_ID, PARKING_SLOT_NODE_ID
from vln.carla.planner_adapter import (
    replay_adapter_result_from_joint_plan,
)
from vln.skills import TaskConstraints, VehicleSnapshot, compose_planner_graph
from vln.skills.composer import ParkingTaskSpec
from vln.skills.contract import SkillMode
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)

TS = "2026-01-01T00:00:00+00:00"
TARGET = bay03_alignment_target(task_id="cap14-replay-test")
START_X = -4.5
START_Y = -9.0
START_YAW = -math.radians(80.0)
STAGING = (START_X + 0.05, START_Y - 0.5, START_YAW)


def _archived_plan() -> dict:
    return {
        "schema": "vln.carla.joint_parking_plan.v1",
        "status": "FEASIBLE",
        "scene_id": "archived-replay-scene",
        "target_id": BAY03_ID,
        "start_pose": {
            "x": START_X,
            "y": START_Y,
            "z": 5.78,
            "yaw_rad": START_YAW,
            "speed_mps": 0.0,
            "stopped": True,
            "source": "ARCHIVED_JOINT_PLAN:declared aisle spawn",
            "captured_at_utc": TS,
            "frame": 12,
        },
        "selected": {
            "candidate_id": "I_archived_replay_01",
            "connector_planner": "vln.connector.analytic",
            "start_pose": {
                "x": START_X,
                "y": START_Y,
                "z": 5.78,
                "yaw_rad": START_YAW,
                "speed_mps": 0.0,
                "source": "ARCHIVED_JOINT_PLAN:declared aisle spawn",
                "captured_at_utc": TS,
                "frame": 12,
            },
            "connector": {
                "family_id": "I_staging",
                "path_length_m": 0.5,
                "max_required_steer_deg": 0.0,
                "steering_limit_deg": 45.0,
                "min_obstacle_clearance_m": 1.0,
                "min_boundary_clearance_m": 0.5,
                "known_obstacle_pose_count": 0,
                "unknown_pose_count": 0,
                "outside_coverage_pose_count": 0,
                "forward_only": True,
                "hard_failures": [],
                "blocking_reasons": [],
                "terminal": {"kind": "LINE"},
                "path": [
                    [START_X, START_Y, START_YAW],
                    [START_X + 0.02, START_Y - 0.2, START_YAW],
                    [STAGING[0], STAGING[1], STAGING[2]],
                ],
            },
            "staging_pose": {
                "endpoint_id": "staging_archived",
                "x": STAGING[0],
                "y": STAGING[1],
                "yaw_rad": STAGING[2],
                "standoff_m": 1.0,
                "lateral_m": 0.0,
            },
            "approach": {"status": "OK"},
            "alignment": {"status": "ALREADY_ALIGNED"},
            "entry": {
                "status": "ENTRY_AUDIT_OK",
                "metrics": {
                    "entry_steer_margin_deg": 12.0,
                    "entry_route_length_m": 2.0,
                    "entry_terminal_boundary_clearance_m": 0.3,
                },
            },
            "feasible": True,
            "classification": "FEASIBLE",
            "rejection_reasons": [],
            "soft_costs": {"path_length_m": 0.5},
        },
        "candidates": [],
        "reasons": [],
        "inputs": {
            "reassessment": {
                "known_obstacle_count": 1,
                "unknown_obstacle_count": 0,
                "target_center_xy_m": list(TARGET.to_metadata()["bay_center"]),
            }
        },
        "config": {},
    }


def _adapter():
    return replay_adapter_result_from_joint_plan(
        _archived_plan(),
        task_id="cap14-replay-test",
        scene_id="archived-replay-scene",
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        target_geometry=TARGET,
        source_path="docs/evidence/archived/joint_plan.json",
    )


def _consistency(consistent: bool = True) -> dict:
    return {
        "consistent": consistent,
        "reasons": [] if consistent else ["EGO_START_POSITION_DELTA_M:9.0"],
        "current_ego_pose": {"x": START_X, "y": START_Y},
        "archived_start_pose": {"x": START_X, "y": START_Y},
        "target_identity": f"{BAY03_ID}/{PARKING_SLOT_NODE_ID}",
        "map_name": "Carla/Maps/UndergroundCarPark",
        "checked_at_utc": TS,
    }


def _production_registry():
    registry = build_production_registry()
    link = KernelSessionLink(object(), session_id="cap14-replay-test")
    executors = {}
    for skill_id in list(registry.skill_ids):
        contract = registry.get(skill_id)
        if contract.execution_mode == SkillMode.MOTION:
            executors[skill_id] = KernelMotionDelegate(
                link,
                lambda inputs: {"outcome": "OK"},
                stage_name=skill_id,
            )
        else:
            executors[skill_id] = lambda inputs: {"outcome": "OK"}
    attach_stage_executors(registry, executors)
    return registry


def test_replay_builder_preserves_trajectory_and_marks_replay() -> None:
    adapter = _adapter()

    assert adapter.status == "PLANNED"
    assert adapter.provenance["replay_handoff"] is True
    assert adapter.provenance["live_planning"] is False
    assert adapter.plan.selected.candidate_id == "I_archived_replay_01"
    connector = adapter.plan.selected.connector
    assert connector["terminal"]["kind"] == "LINE"
    assert len(connector["path"]) == 3


def test_replay_composition_requires_live_consistency() -> None:
    result = compose_planner_graph(
        _adapter(),
        _production_registry(),
        vehicle=VehicleSnapshot(stopped=True, speed_mps=0.0, collision_count=0),
        constraints=TaskConstraints(require_refinement=True),
        execution_profile="production",
        session_available=True,
    )
    assert result.status == "PLANNER_EVIDENCE_INCOMPLETE"
    assert any(
        "REPLAY_STATE_CONSISTENCY_MISSING" in reason
        for reason in result.blocking_reasons
    )


def test_replay_composition_refuses_inconsistent_state() -> None:
    result = compose_planner_graph(
        _adapter(),
        _production_registry(),
        vehicle=VehicleSnapshot(stopped=True, speed_mps=0.0, collision_count=0),
        constraints=TaskConstraints(require_refinement=True),
        execution_profile="production",
        session_available=True,
        replay_consistency=_consistency(consistent=False),
    )
    assert result.status == "PLANNER_EVIDENCE_INCOMPLETE"
    assert any(
        "REPLAY_STATE_NOT_CONSISTENT" in reason
        for reason in result.blocking_reasons
    )


def test_replay_composition_consumes_joint_candidate_and_trajectory() -> None:
    result = compose_planner_graph(
        _adapter(),
        _production_registry(),
        vehicle=VehicleSnapshot(stopped=True, speed_mps=0.0, collision_count=0),
        constraints=TaskConstraints(require_refinement=True),
        execution_profile="production",
        session_available=True,
        replay_consistency=_consistency(),
    )

    assert result.status == "GRAPH_VALIDATED"
    assert result.graph_validated is True
    assert result.provenance["planner_source"] == "REPLAY"
    assert result.graph.metadata["joint_candidate_id"] == "I_archived_replay_01"

    bound = [
        (node.node_id, binding.ref)
        for node in result.graph.nodes
        for binding in node.inputs
        if binding.ref == "scene.joint_candidate"
    ]
    assert ("plan_approach", "scene.joint_candidate") in bound

    execution = result.joint_execution_plan
    assert execution is not None
    assert execution["terminal_kind"] == "LINE"
    archived = _archived_plan()["selected"]["connector"]["path"]
    assert len(execution["poses"]) == len(archived)
    for expected, actual in zip(archived, execution["poses"]):
        assert actual == pytest.approx(expected, abs=1e-6)