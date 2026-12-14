"""Tests for AB-03-02-05 planner adapter.

Every blocked case asserts that the planner spy was never called. The positive
cases use explicitly synthetic fixtures and a real JointParkingPlan wrapper.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

import vln.carla.planner_adapter as adapter_module
from vln.carla.auto_task_understanding import (
    ELIGIBLE_FOR_VERIFICATION,
    GROUNDING_CANDIDATE_SET_READY,
    READY_FOR_TARGET_GROUNDING,
    UNDERSTANDING_COMPLETE,
    AutonomousParkingTask,
    CandidateTaskGrounding,
    ParkingTaskFilters,
    load_autonomous_parking_task,
)
from vln.carla.automatic_target_grounding import (
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    OCCUPANCY_CONFLICT,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_OUTSIDE,
    OCCUPANCY_UNKNOWN,
    PLANNING_NOT_READY,
    GROUNDING_AMBIGUOUS,
    GROUNDING_NOT_GROUNDED,
    IDENTITY_NOT_MAPPED,
    ProductionIdentityMapping,
    ground_targets,
    load_automatic_target_grounding,
)
from vln.carla.alignment_scene import bay03_alignment_target, bay11_alignment_target
from vln.carla.joint_parking import (
    JointParkingCandidate,
    JointParkingPlan,
    JointPlanningStatus,
    VehicleStartPose,
)
from vln.carla.north_w6_connector_search import STATUS_CLEAR, CellGrid
from vln.carla.parking_verdict import (
    BAY03_CENTER,
    BAY03_ID,
    BAY03_POLYGON,
    PARKING_SLOT_NODE_ID,
)
from vln.carla.planner_adapter import (
    GATE_AMBIGUOUS,
    GATE_EGO_UNAVAILABLE,
    GATE_GROUNDED_NOT_READY,
    GATE_IDENTITY_UNCONFIRMED,
    GATE_NOT_GROUNDED,
    GATE_OCCUPANCY_NOT_CONFIRMED,
    GATE_PLANNER_INPUT_INVALID,
    GATE_READY_FOR_PLANNER,
    GATE_RUNTIME_STATE_INVALID,
    STATUS_PLANNED,
    STATUS_PLANNING_FAILED,
    adapt_and_plan_joint_parking,
)
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    ASSOCIATION_EGO_UNAVAILABLE,
    ConstraintSetReference,
    EgoAssociation,
    IdentityAssociation,
    OccupancyReference,
    RuntimeFloorEvidence,
    RuntimeSceneState,
    RuntimeSnapshotReference,
    TemporalAssociation,
)
from vln.carla.scene_constraints import (
    ENTRY_FEASIBILITY_NOT_EVALUATED,
    TARGET_BINDING_NOT_BOUND,
    CandidateConstraint,
    SceneConstraintSet,
    load_scene_constraints,
)
from vln.carla.scene_geometry import FloorLevelCandidate
from vln.carla.scene_snapshot import COORDINATE_FRAME, UNITS
from vln.nav.binding_recovery import (
    IDENTITY_CONFIRMED,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
)
from vln.nav.parking_request import OCCUPANCY_UNSPECIFIED, SIDE_UNSPECIFIED
from vln.parking.goal_understanding import (
    TARGET_SELECTION_EXPLICIT_BAY,
    ParkingGoal,
)
from vln.parking.session_decision import AUTONOMOUS_VALET_PARKING

TS = "2026-01-01T00:00:00+00:00"
MAP = "TestMap"
SCENE_ID = f"{MAP}:snap-static-00"
STATIC_SNAPSHOT = "snap-static-00"
RUNTIME_SNAPSHOT = "snap-runtime-02"
RUNTIME_SCENE_ID = f"{MAP}:{RUNTIME_SNAPSHOT}"
MODEL_ID = "scene-geometry-snap-static-00"
CELLS = CellGrid(
    origin_x=-20.0,
    origin_y=-30.0,
    step_m=1.0,
    nx=40,
    ny=40,
    statuses=(STATUS_CLEAR,) * (40 * 40),
)
COVERAGE = CELLS.coverage_bounds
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
REAL_EVIDENCE = (
    Path(__file__).resolve().parents[2] / "docs" / "evidence" / "ab-03-02-04" / "run-01"
)
REAL_TASK_EVIDENCE = (
    Path(__file__).resolve().parents[2] / "docs" / "evidence" / "ab-03-02-03" / "run-01"
)
REAL_CONSTRAINTS = (
    Path(__file__).resolve().parents[2]
    / "docs"
    / "evidence"
    / "ab-03-02-01"
    / "run-01"
    / "scene_constraints.json"
)
REAL_RUNTIME = (
    Path(__file__).resolve().parents[2]
    / "docs"
    / "evidence"
    / "ab-03-02-02"
    / "run-01"
    / "runtime_state_cand-L5.785--1998-550-h0-l541x238.json"
)


def _candidate(
    key="key-a",
    candidate_id="cand:a",
    *,
    center=(*BAY03_CENTER, 0.0),
    polygon=BAY03_POLYGON,
    heading=0.0,
    level="L1",
    status="DISCOVERED",
    length=5.0,
    width=2.4,
):
    return CandidateConstraint(
        constraint_candidate_key=key,
        original_candidate_id=candidate_id,
        level_id=level,
        candidate_status=status,
        center_world_m=center,
        heading_deg=heading,
        length_m=length,
        width_m=width,
        polygon_xy_m=tuple((float(x), float(y)) for x, y in polygon),
        supported_sides=(),
        supported_side_count=0,
        physical_support_count=0,
        open_side="left",
        boundary_object_ids=(),
        source_object_ids=(),
        source_snapshot_id=STATIC_SNAPSHOT,
        source_model_id=MODEL_ID,
        approach=None,
        geometry_evidence=(),
        uncertainty=(),
        not_occupancy_note="SYNTHETIC_TEST_FIXTURE",
        occupancy_status="UNKNOWN",
        target_binding_status=TARGET_BINDING_NOT_BOUND,
        entry_feasibility_status=ENTRY_FEASIBILITY_NOT_EVALUATED,
        is_effective_constraint_candidate=(status == "DISCOVERED"),
        is_executable_maneuver=False,
    )


def _constraints(candidates):
    return SceneConstraintSet(
        schema_version="1",
        scene_id=SCENE_ID,
        snapshot_id=STATIC_SNAPSHOT,
        model_id=MODEL_ID,
        model_status="PARTIAL",
        timestamp_utc=TS,
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        world_identity={"map_name": MAP, "carla_endpoint": "127.0.0.1:2000"},
        floor_levels=(
            FloorLevelCandidate(
                level_id="L1",
                z_m=0.0,
                support_object_count=4,
                support_area_m2=100.0,
                bounds_m=(-40.0, 40.0, -40.0, 40.0),
                level_status="DOMINANT",
                evidence=("SYNTHETIC_TEST_FIXTURE",),
                limitations=(),
            ),
        ),
        dominant_level_id="L1",
        ego_level_association="UNKNOWN",
        ego_level_id=None,
        candidates=tuple(candidates),
        candidate_status_counts={
            "DISCOVERED": sum(
                1 for item in candidates if item.candidate_status == "DISCOVERED"
            ),
            "PARTIAL": sum(
                1 for item in candidates if item.candidate_status == "PARTIAL"
            ),
            "UNKNOWN": sum(
                1 for item in candidates if item.candidate_status == "UNKNOWN"
            ),
            "REJECTED": sum(
                1 for item in candidates if item.candidate_status == "REJECTED"
            ),
        },
        static_obstacles=(),
        dynamic_obstacles=(),
        obstacle_status_counts={"KNOWN_OBSTACLE": 0, "UNKNOWN_OBSTACLE": 0},
        geometry_complete_obstacle_count=0,
        open_regions=(),
        relation_summary={},
        scene_bounds_summary={},
        extraction_status="PARTIAL",
        extraction_reasons=("SYNTHETIC_TEST_FIXTURE",),
        source_provenance={},
        limitations=(),
    )


def _task(candidates):
    filters = ParkingTaskFilters(
        target_selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id=BAY03_ID,
        floor_requirement=None,
        floor_requirement_status="UNKNOWN",
        side_requirement=SIDE_UNSPECIFIED,
        side_requirement_source="unavailable",
        occupancy_requirement=OCCUPANCY_UNSPECIFIED,
        landmark_requirement="",
        preferred_entry_side="UNKNOWN",
        vehicle_length_m=None,
        vehicle_width_m=None,
        ego_heading_deg=0.0,
    )
    grounding = tuple(
        CandidateTaskGrounding(
            constraint_candidate_key=item.constraint_candidate_key,
            original_candidate_id=item.original_candidate_id,
            level_id=item.level_id,
            candidate_status=item.candidate_status,
            eligibility=ELIGIBLE_FOR_VERIFICATION,
            occupancy_status="UNKNOWN",
            tested_query_status="UNKNOWN",
            coverage_status="FULL",
            conflict=False,
            floor_match=None,
            side_match=None,
            vehicle_size_match=True,
            entry_side_match=None,
            runtime_association_status=None,
            reasons=(),
        )
        for item in candidates
    )
    return AutonomousParkingTask(
        schema_version="1",
        task_id="task-test-01",
        task_type=AUTONOMOUS_VALET_PARKING,
        instruction="SYNTHETIC_TEST_FIXTURE: park in bay03",
        understanding_status=UNDERSTANDING_COMPLETE,
        model_understanding=None,
        parking_goal=ParkingGoal(
            raw_instruction="SYNTHETIC_TEST_FIXTURE: park in bay03",
            target_selection=TARGET_SELECTION_EXPLICIT_BAY,
            target_bay_id=BAY03_ID,
            occupancy=OCCUPANCY_UNSPECIFIED,
            side=SIDE_UNSPECIFIED,
            landmark="",
        ),
        parking_instruction=None,
        filters=filters,
        candidate_grounding=grounding,
        scene_reference={"scene_id": SCENE_ID},
        runtime_reference={"state": "AVAILABLE_VALID"},
        confirmed_conditions=(),
        unconfirmed_conditions=(),
        unknown_conditions=(),
        conflicts=(),
        missing_evidence=(),
        grounding_status=GROUNDING_CANDIDATE_SET_READY,
        grounding_readiness=READY_FOR_TARGET_GROUNDING,
        planning_readiness="BLOCKED_TARGET_BINDING_REQUIRED",
        reasons=(),
        taichu_called=False,
        model_duration_ms=None,
        raw_model_output="",
        prompt_metadata={},
        source_paths={},
        created_at_utc=TS,
        limitations=(),
    )


def _runtime(*, ego_available=True, ego_xy=(-4.0, -10.0, 0.0), ego_yaw=0.0):
    return RuntimeSceneState(
        schema_version="1",
        runtime_scene_id=RUNTIME_SCENE_ID,
        constraints=ConstraintSetReference(
            scene_id=SCENE_ID,
            snapshot_id=STATIC_SNAPSHOT,
            model_id=MODEL_ID,
            timestamp_utc=TS,
            coordinate_frame=COORDINATE_FRAME,
        ),
        runtime_snapshot=RuntimeSnapshotReference(
            snapshot_id=RUNTIME_SNAPSHOT,
            timestamp_utc=TS,
            coordinate_frame=COORDINATE_FRAME,
            map_name=MAP,
            frame_start=10,
            frame_end=10,
            collection_overall="PARTIAL",
            ego_available=ego_available,
        ),
        occupancy=OccupancyReference(
            scene_id=RUNTIME_SCENE_ID,
            run_id="run-01",
            captured_at_utc=TS,
            coverage_bounds_m=tuple(COVERAGE),
            status_counts={},
            observation_ids=("obs-01",),
            declared_view_coverage_bounds_m=(tuple(COVERAGE),),
            merge_notes=(),
        ),
        ego=EgoAssociation(
            available=ego_available,
            actor_id=7 if ego_available else None,
            frame=10,
            location_xyz_m=ego_xy if ego_available else None,
            yaw_deg=ego_yaw if ego_available else None,
            captured_at_utc=TS,
            source=(
                "SYNTHETIC_TEST_FIXTURE:live ego"
                if ego_available
                else "SYNTHETIC_TEST_FIXTURE:no ego"
            ),
        ),
        identity_association=IdentityAssociation(
            status=ASSOCIATION_ASSOCIATED,
            coordinate_frame_match=True,
            map_name_match=True,
            endpoint_match=True,
            runtime_scene_id_match=True,
            static_snapshot_id=STATIC_SNAPSHOT,
            runtime_snapshot_id=RUNTIME_SNAPSHOT,
            snapshot_relationship="DISTINCT_RUNTIME_SNAPSHOT",
            static_coordinate_frame=COORDINATE_FRAME,
            runtime_coordinate_frame=COORDINATE_FRAME,
            static_map_name=MAP,
            runtime_map_name=MAP,
            reasons=(),
        ),
        temporal_association=TemporalAssociation(
            status=(
                ASSOCIATION_ASSOCIATED
                if ego_available
                else ASSOCIATION_EGO_UNAVAILABLE
            ),
            ego_frame=10,
            occupancy_frame_before=10,
            occupancy_frame_after=10,
            frames_advanced=0,
            occupancy_captured_at_utc=TS,
            observation_timestamps=(TS,),
            reasons=(),
        ),
        runtime_floor_evidence=RuntimeFloorEvidence(
            status="AVAILABLE",
            level_id="L1",
            z_m=0.0,
            source="SYNTHETIC_TEST_FIXTURE:independent floor",
            independent_of_candidate_geometry=True,
        ),
        candidate_associations=(),
        association_status=(
            ASSOCIATION_ASSOCIATED if ego_available else ASSOCIATION_EGO_UNAVAILABLE
        ),
        is_valid_runtime_state=ego_available,
        provenance={"read_only": True},
        limitations=(),
    )


def _visual_identity(frame, sha):
    return TargetIdentityObservation(
        parking_bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        label="A",
        frame_id=frame,
        image_sha256=sha,
        viewpoint=f"v-{frame}",
        identity_status=IDENTITY_CONFIRMED,
        all_corners_in_frame=True,
        image_bbox=(10.0, 20.0, 100.0, 80.0),
        side="LEFT",
        bearing_deg=-45.0,
        distance_m=10.0,
    )


def _visual_evidence(frame, sha):
    return TargetOccupancyEvidence(
        observation_id=f"obs-{frame}-{sha[:4]}",
        frame_id=frame,
        timestamp=TS,
        parking_bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        label="A",
        viewpoint=f"v-{frame}",
        camera_pose={
            "x": -4.0 - float(frame - 10),
            "y": -10.0,
            "z": 7.4,
            "yaw": -100.0 + float(frame - 10) * 15.0,
            "pitch": -20.0,
        },
        image_ref=f"/tmp/{frame}.png",
        image_sha256=sha,
        visibility="VISIBLE",
        occupancy="vacant",
        supporting_text="A: vacant",
        model_text="A: vacant\nSelected: A",
        quality_score=1.0,
    )


def _mapping(key="key-a"):
    return ProductionIdentityMapping(
        constraint_candidate_key=key,
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        source="SYNTHETIC_TEST_FIXTURE:surveyed mapping",
        evidence_ref=f"registry:{BAY03_ID}:{key}",
    )


def _base_case(candidate=None):
    candidate = _candidate() if candidate is None else candidate
    constraints = _constraints([candidate])
    task = _task([candidate])
    runtime = _runtime()
    grounding = ground_targets(
        task,
        constraints,
        runtime,
        identity_mappings=[_mapping()],
        occupancy_evidence=(
            _visual_evidence(10, "a" * 64),
            _visual_evidence(11, "b" * 64),
        ),
        identity_observations=(
            _visual_identity(10, "a" * 64),
            _visual_identity(11, "b" * 64),
        ),
        current_frame=11,
    )
    target = bay03_alignment_target(task_id=task.task_id)
    return {
        "candidate": candidate,
        "constraints": constraints,
        "task": task,
        "runtime": runtime,
        "grounding": grounding,
        "target": target,
        "start": START,
        "cells": CELLS,
    }


def _fake_plan(status=JointPlanningStatus.FEASIBLE):
    if status == JointPlanningStatus.FEASIBLE:
        candidate = JointParkingCandidate(
            candidate_id="conn-01",
            connector_planner="SYNTHETIC_TEST_FIXTURE",
            start_pose=START.to_metadata(),
            connector={"family_id": "SYNTH", "path": []},
            staging_pose={"x": -3.5, "y": -12.0, "yaw_rad": -math.pi / 2},
            approach={"status": "OK"},
            alignment={"status": "OK"},
            entry={"status": "OK", "metrics": {"alignment_status": "OK"}},
            feasible=True,
            classification="FEASIBLE",
        )
    else:
        candidate = None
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


def _run(monkeypatch, case, **overrides):
    calls = []
    planned = overrides.pop("plan", None)

    def fake_planner(*args, **kwargs):
        calls.append((args, kwargs))
        return planned if planned is not None else _fake_plan()

    monkeypatch.setattr(adapter_module, "plan_joint_parking", fake_planner)
    result = adapt_and_plan_joint_parking(
        overrides.pop("task", case["task"]),
        overrides.pop("grounding", case["grounding"]),
        overrides.pop("constraints", case["constraints"]),
        overrides.pop("runtime", case["runtime"]),
        target_geometry=overrides.pop("target", case["target"]),
        ego_start=overrides.pop("start", case["start"]),
        cells=overrides.pop("cells", case["cells"]),
        **overrides,
    )
    return result, calls


def _tamper(obj, **changes):
    for key, value in changes.items():
        object.__setattr__(obj, key, value)
    return obj


def _tamper_selected(grounding, **changes):
    selected = grounding.selected_candidate
    assert selected is not None
    _tamper(selected, **changes)
    return selected


# --------------------------------------------------------------------------- #
# Blocked cases: planner call count must be zero
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "grounding_status, expected",
    [
        (GROUNDING_NOT_GROUNDED, GATE_NOT_GROUNDED),
        (GROUNDING_AMBIGUOUS, GATE_AMBIGUOUS),
    ],
)
def test_not_grounded_and_ambiguous_never_call_planner(
    monkeypatch, grounding_status, expected
):
    case = _base_case()
    _tamper(
        case["grounding"],
        grounding_status=grounding_status,
        selected_candidate_key=None,
        selected_bay_id=None,
        selected_slot_node_id=None,
        planner_target=None,
    )
    result, calls = _run(monkeypatch, case)
    assert result.status == expected
    assert result.planner_call_count == 0
    assert calls == []


def test_missing_planner_target_never_calls_planner(monkeypatch):
    case = _base_case()
    _tamper(case["grounding"], planner_target=None)
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert "PLANNER_TARGET_MISSING" in result.blocking_reasons
    assert calls == []


def test_multiple_qualified_targets_never_calls_planner(monkeypatch):
    case = _base_case()
    selected = case["grounding"].selected_candidate
    assert selected is not None
    duplicate = replace(selected, constraint_candidate_key="key-dup")
    _tamper(case["grounding"], candidates=case["grounding"].candidates + (duplicate,))
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_GROUNDED_NOT_READY
    assert any("TARGET_NOT_UNIQUE" in reason for reason in result.blocking_reasons)
    assert calls == []


def test_grounded_not_ready_never_calls_planner(monkeypatch):
    case = _base_case()
    _tamper(case["grounding"], planning_readiness=PLANNING_NOT_READY)
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_GROUNDED_NOT_READY
    assert calls == []


def test_ready_flag_inconsistent_with_occupancy_never_calls_planner(monkeypatch):
    case = _base_case()
    _tamper_selected(case["grounding"], occupancy_status=OCCUPANCY_UNKNOWN)
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_OCCUPANCY_NOT_CONFIRMED
    assert any("OCCUPANCY_NOT_VACANT" in item for item in result.blocking_reasons)
    assert calls == []


@pytest.mark.parametrize(
    "occupancy_status",
    [
        OCCUPANCY_UNKNOWN,
        OCCUPANCY_OCCUPIED,
        OCCUPANCY_CONFLICT,
        OCCUPANCY_OUTSIDE,
        OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    ],
)
def test_non_vacant_occupancy_never_calls_planner(monkeypatch, occupancy_status):
    case = _base_case()
    _tamper_selected(case["grounding"], occupancy_status=occupancy_status)
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_OCCUPANCY_NOT_CONFIRMED
    assert calls == []


def test_insufficient_visual_vacancy_never_calls_planner(monkeypatch):
    case = _base_case()
    selected = case["grounding"].selected_candidate
    assert selected is not None
    evidence = json.loads(json.dumps(selected.occupancy_evidence))
    evidence["visual"]["assessment"]["sufficient"] = False
    _tamper(selected, occupancy_evidence=evidence)
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_OCCUPANCY_NOT_CONFIRMED
    assert "VISUAL_VACANCY_EVIDENCE_INSUFFICIENT" in result.blocking_reasons
    assert calls == []


def test_unconfirmed_identity_never_calls_planner(monkeypatch):
    case = _base_case()
    _tamper_selected(
        case["grounding"],
        production_identity_status=IDENTITY_NOT_MAPPED,
        production_bay_id=None,
        slot_node_id=None,
    )
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_IDENTITY_UNCONFIRMED
    assert calls == []


def test_unregistered_bay_never_calls_planner(monkeypatch):
    case = _base_case()
    selected = _tamper_selected(
        case["grounding"],
        production_bay_id="bay99",
        slot_node_id="slot99",
    )
    assert selected is not None
    evidence = dict(selected.identity_evidence)
    evidence.update({"bay_id": "bay99", "slot_node_id": "slot99"})
    _tamper(selected, identity_evidence=evidence)
    _tamper(
        case["grounding"],
        selected_bay_id="bay99",
        selected_slot_node_id="slot99",
        planner_target={
            **case["grounding"].planner_target,
            "bay_id": "bay99",
            "slot_node_id": "slot99",
        },
    )
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_IDENTITY_UNCONFIRMED
    assert any("PRODUCTION_BAY_UNREGISTERED" in item for item in result.blocking_reasons)
    assert calls == []


def test_slot_mismatch_never_calls_planner(monkeypatch):
    case = _base_case()
    selected = _tamper_selected(case["grounding"], slot_node_id="wrong_slot")
    assert selected is not None
    evidence = dict(selected.identity_evidence)
    evidence["slot_node_id"] = "wrong_slot"
    _tamper(selected, identity_evidence=evidence)
    _tamper(
        case["grounding"],
        selected_slot_node_id="wrong_slot",
        planner_target={
            **case["grounding"].planner_target,
            "slot_node_id": "wrong_slot",
        },
    )
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_IDENTITY_UNCONFIRMED
    assert any("SLOT_NODE_MISMATCH" in item for item in result.blocking_reasons)
    assert calls == []


def test_missing_or_invalid_runtime_never_calls_planner(monkeypatch):
    case = _base_case()
    result, calls = _run(monkeypatch, case, runtime=None)
    assert result.status == GATE_RUNTIME_STATE_INVALID
    assert calls == []

    case = _base_case()
    result, calls = _run(monkeypatch, case, runtime=_runtime(ego_available=False))
    assert result.status == GATE_RUNTIME_STATE_INVALID
    assert calls == []


def test_missing_or_mismatched_ego_never_calls_planner(monkeypatch):
    case = _base_case()
    result, calls = _run(monkeypatch, case, start=None)
    assert result.status == GATE_EGO_UNAVAILABLE
    assert calls == []

    case = _base_case()
    displaced = replace(START, x=START.x + 5.0)
    result, calls = _run(monkeypatch, case, start=displaced)
    assert result.status == GATE_EGO_UNAVAILABLE
    assert "EGO_START_MISMATCH" in result.blocking_reasons
    assert calls == []

    moving = replace(START, speed_mps=1.0)
    result, calls = _run(monkeypatch, _base_case(), start=moving)
    assert result.status == GATE_EGO_UNAVAILABLE
    assert any("EGO_START_INVALID" in item for item in result.blocking_reasons)
    assert calls == []


def test_candidate_link_missing_never_calls_planner(monkeypatch):
    case = _base_case()
    _tamper_selected(case["grounding"], original_candidate_id="cand:other")
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert "CANDIDATE_ID_MISMATCH" in result.blocking_reasons
    assert calls == []


def test_missing_or_mismatched_geometry_never_calls_planner(monkeypatch):
    case = _base_case()
    result, calls = _run(monkeypatch, case, target=None)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert "TARGET_GEOMETRY_MISSING" in result.blocking_reasons
    assert calls == []

    case = _base_case()
    result, calls = _run(
        monkeypatch,
        case,
        target=bay11_alignment_target(task_id=case["task"].task_id),
    )
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert "TARGET_GEOMETRY_IDENTITY_MISMATCH" in result.blocking_reasons
    assert calls == []


def test_missing_or_mismatched_cells_never_calls_planner(monkeypatch):
    case = _base_case()
    result, calls = _run(monkeypatch, case, cells=None)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert "CELLS_MISSING" in result.blocking_reasons
    assert calls == []

    case = _base_case()
    shifted = CellGrid(
        origin_x=10.0,
        origin_y=10.0,
        step_m=1.0,
        nx=10,
        ny=10,
        statuses=(STATUS_CLEAR,) * 100,
    )
    result, calls = _run(monkeypatch, case, cells=shifted)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert "CELLS_COVERAGE_MISMATCH" in result.blocking_reasons
    assert calls == []


def test_task_or_scene_mismatch_never_calls_planner(monkeypatch):
    case = _base_case()
    other_task = replace(case["task"], task_id="other-task")
    result, calls = _run(monkeypatch, case, task=other_task)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert "TASK_ID_MISMATCH" in result.blocking_reasons
    assert calls == []

    case = _base_case()
    _tamper(case["grounding"], scene_id="OtherScene")
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert "SCENE_ID_MISMATCH" in result.blocking_reasons
    assert calls == []


# --------------------------------------------------------------------------- #
# Positive cases
# --------------------------------------------------------------------------- #


def test_ready_case_calls_planner_once_and_wraps_feasible_plan(monkeypatch):
    case = _base_case()
    result, calls = _run(monkeypatch, case)
    assert result.status == STATUS_PLANNED
    assert result.gate.status == GATE_READY_FOR_PLANNER
    assert result.planner_invoked is True
    assert result.planner_call_count == 1
    assert len(calls) == 1
    assert result.bay_id == BAY03_ID
    assert result.slot_node_id == PARKING_SLOT_NODE_ID
    assert result.selected_plan_candidate_id == "conn-01"
    assert result.stage_results["connector"]["family_id"] == "SYNTH"
    assert result.stage_results["alignment"]["status"] == "OK"
    assert result.stage_results["entry"]["status"] == "OK"
    assert result.to_metadata()["parking_completed"] is False
    assert result.to_metadata()["vehicle_executed"] is False
    planner_input = result.planner_input
    assert planner_input["target"]["bay_id"] == BAY03_ID
    assert planner_input["source_constraint_candidate_key"] == "key-a"
    assert planner_input["task_id"] == case["task"].task_id


def test_infeasible_planner_result_is_planning_failed(monkeypatch):
    case = _base_case()
    result, calls = _run(
        monkeypatch,
        case,
        plan=_fake_plan(JointPlanningStatus.INFEASIBLE),
    )
    assert result.status == STATUS_PLANNING_FAILED
    assert result.planner_call_count == 1
    assert len(calls) == 1
    assert result.planner_status == JointPlanningStatus.INFEASIBLE
    assert result.plan is not None
    assert "no complete candidate" in result.blocking_reasons
    assert result.to_metadata()["parking_completed"] is False


def test_planner_exception_is_captured_and_visible(monkeypatch):
    case = _base_case()

    def failing(*args, **kwargs):
        raise RuntimeError("planner exploded")

    monkeypatch.setattr(adapter_module, "plan_joint_parking", failing)
    result = adapt_and_plan_joint_parking(
        case["task"],
        case["grounding"],
        case["constraints"],
        case["runtime"],
        target_geometry=case["target"],
        ego_start=case["start"],
        cells=case["cells"],
    )
    assert result.status == STATUS_PLANNING_FAILED
    assert result.planner_call_count == 1
    assert result.planner_error == {
        "type": "RuntimeError",
        "message": "planner exploded",
    }
    assert result.blocking_reasons == ("PLANNER_EXCEPTION:RuntimeError",)


def test_real_planner_interface_compatibility(tmp_path):
    """One real plan_joint_parking call through the adapter (synthetic inputs)."""

    case = _base_case()
    result = adapt_and_plan_joint_parking(
        case["task"],
        case["grounding"],
        case["constraints"],
        case["runtime"],
        target_geometry=case["target"],
        ego_start=case["start"],
        cells=case["cells"],
        evidence_dir=tmp_path,
        max_endpoints=2,
        max_candidates=5,
    )
    assert result.planner_call_count == 1
    assert result.planner_invoked is True
    assert result.plan is not None
    assert result.status in (STATUS_PLANNED, STATUS_PLANNING_FAILED)
    if result.status == STATUS_PLANNING_FAILED:
        assert result.plan.status != JointPlanningStatus.FEASIBLE
    assert result.to_metadata()["parking_completed"] is False


# --------------------------------------------------------------------------- #
# Real AB-03-02-04 run-01 data is correctly blocked
# --------------------------------------------------------------------------- #


@pytest.mark.skipif(
    not (
        REAL_EVIDENCE.is_dir()
        and REAL_TASK_EVIDENCE.is_dir()
        and REAL_CONSTRAINTS.is_file()
        and REAL_RUNTIME.is_file()
    ),
    reason="AB-03 evidence not present",
)
def test_real_grounding_run01_is_blocked_without_planner_call(monkeypatch):
    calls = []

    def spy(*args, **kwargs):
        calls.append((args, kwargs))
        return _fake_plan()

    monkeypatch.setattr(adapter_module, "plan_joint_parking", spy)
    constraints = load_scene_constraints(REAL_CONSTRAINTS)
    from vln.carla.runtime_scene_state import load_runtime_scene_state

    runtime = load_runtime_scene_state(REAL_RUNTIME)
    for case_index, task_name in ((1, "case-01-parking-task.json"), (2, "case-04-parking-task.json")):
        task = load_autonomous_parking_task(REAL_TASK_EVIDENCE / task_name)
        grounding = load_automatic_target_grounding(
            REAL_EVIDENCE / f"grounding-{case_index:02d}.json"
        )
        result = adapt_and_plan_joint_parking(
            task,
            grounding,
            constraints,
            runtime,
            target_geometry=None,
            ego_start=None,
            cells=None,
        )
        assert result.status in (
            GATE_NOT_GROUNDED,
            GATE_IDENTITY_UNCONFIRMED,
        )
        assert result.planner_invoked is False
        assert result.planner_call_count == 0
        assert result.plan is None
        assert result.planner_input is None
        assert result.blocking_reasons
    assert calls == []


# --------------------------------------------------------------------------- #
# CAP-15-06-03-03: measured candidate <-> production bay representation
# consistency. The stage-a-r2 scene candidate is the measured parking region
# (painted row span); the production profile is the complete declared bay and
# its bay_center is the calibrated parking-pose anchor. These two centroids do
# not coincide even for the same bay, so the gate must compare comparable
# geometry (candidate centroid vs. shared measured region), not the anchor.
# --------------------------------------------------------------------------- #

#: Measured stage-a-r2 row candidate polygon / centroid (8.056 x 2.38 m).
_STAGE_A_R2_ROW_POLYGON = (
    (-7.038715, -22.193217),
    (-7.038715, -19.813217),
    (-15.094876, -19.813217),
    (-15.094876, -22.193217),
)
_STAGE_A_R2_ROW_CENTER = (-11.066795, -21.003217, 0.0)


def _measured_row_candidate(**overrides):
    options = {
        "polygon": _STAGE_A_R2_ROW_POLYGON,
        "center": _STAGE_A_R2_ROW_CENTER,
        "length": 8.056161,
        "width": 2.38,
    }
    options.update(overrides)
    return _candidate(**options)


def test_measured_row_candidate_is_consistent_and_plans(monkeypatch):
    """The real bay03 measured row passes the geometry gate and plans once."""

    case = _base_case(_measured_row_candidate())
    result, calls = _run(monkeypatch, case)
    assert result.status == STATUS_PLANNED
    assert result.gate.status == GATE_READY_FOR_PLANNER
    assert result.gate.checks["geometry_center"] is True
    assert result.gate.checks["geometry_centroid_inside"] is True
    assert result.gate.checks["geometry_polygon"] is True
    assert result.planner_call_count == 1
    assert len(calls) == 1


def test_candidate_for_a_different_location_is_rejected(monkeypatch):
    """A large centre displacement cannot pass as bay03."""

    displaced = tuple((x + 8.0, y) for x, y in _STAGE_A_R2_ROW_POLYGON)
    case = _base_case(
        _measured_row_candidate(
            polygon=displaced,
            center=(
                _STAGE_A_R2_ROW_CENTER[0] + 8.0,
                _STAGE_A_R2_ROW_CENTER[1],
                0.0,
            ),
        )
    )
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert result.planner_call_count == 0
    assert calls == []
    assert any(
        reason.startswith("TARGET_GEOMETRY_OVERLAP_LOW")
        or reason.startswith("TARGET_GEOMETRY_CENTER_MISMATCH")
        or reason == "TARGET_GEOMETRY_CENTROID_OUTSIDE_BAY"
        for reason in result.blocking_reasons
    )


def test_partial_overlap_with_adjacent_bay_is_rejected(monkeypatch):
    """A candidate straddling the adjacent bay cannot qualify as bay03."""

    from vln.carla.parking_verdict import BAY11_POLYGON

    straddling = tuple((x, y - 3.0) for x, y in BAY11_POLYGON)
    xs = [point[0] for point in straddling]
    ys = [point[1] for point in straddling]
    case = _base_case(
        _measured_row_candidate(
            polygon=straddling,
            center=(
                0.5 * (min(xs) + max(xs)),
                0.5 * (min(ys) + max(ys)),
                0.0,
            ),
            length=max(xs) - min(xs),
            width=max(ys) - min(ys),
        )
    )
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert result.planner_call_count == 0
    assert calls == []
    assert result.gate.checks["geometry_link"] is False


def test_coordinate_frame_mismatch_fails_closed(monkeypatch):
    """A scene declared in another frame is never compared with bay constants."""

    case = _base_case(_measured_row_candidate())
    case["constraints"] = replace(
        case["constraints"], coordinate_frame="SOME OTHER FRAME"
    )
    result, calls = _run(monkeypatch, case)
    assert result.status == GATE_PLANNER_INPUT_INVALID
    assert "TARGET_GEOMETRY_FRAME_MISMATCH" in result.blocking_reasons
    assert result.planner_call_count == 0
    assert calls == []