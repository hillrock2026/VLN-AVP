"""Tests for AB-03-02-04 automatic target grounding.

The tests keep identity, semantic match, constraint qualification, occupancy
and planning readiness separate. No test lowers the evidence bar.
"""

from __future__ import annotations

import json
import math

from vln.carla.auto_task_understanding import (
    ELIGIBLE_FOR_VERIFICATION,
    EXCLUDED_FLOOR_MISMATCH,
    GROUNDING_CANDIDATE_SET_READY,
    READY_FOR_TARGET_GROUNDING,
    UNDERSTANDING_COMPLETE,
    AutonomousParkingTask,
    CandidateTaskGrounding,
    ParkingTaskFilters,
)
from vln.carla.automatic_target_grounding import (
    CONSTRAINT_NOT_QUALIFIED,
    CONSTRAINT_QUALIFIED,
    GROUNDING_AMBIGUOUS,
    GROUNDING_GROUNDED,
    GROUNDING_NO_CANDIDATES,
    GROUNDING_NOT_GROUNDED,
    IDENTITY_CONFIRMED_PRODUCTION,
    IDENTITY_CONFLICT,
    IDENTITY_NOT_MAPPED,
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    OCCUPANCY_CONFLICT,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_OUTSIDE,
    OCCUPANCY_UNKNOWN,
    OCCUPANCY_VACANT,
    PLANNING_NOT_READY,
    PLANNING_READY,
    ProductionIdentityMapping,
    ground_targets,
)
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    ASSOCIATION_EGO_UNAVAILABLE,
    COVERAGE_FULL,
    COVERAGE_OUTSIDE,
    CandidateOccupancyAssociation,
    ConstraintSetReference,
    EgoAssociation,
    IdentityAssociation,
    OccupancyReference,
    RuntimeFloorEvidence,
    RuntimeSceneState,
    RuntimeSnapshotReference,
    STATE_CLEAR_AT_TESTED_QUERY,
    STATE_OCCUPIED,
    STATE_OUTSIDE,
    STATE_UNKNOWN,
    TemporalAssociation,
)
from vln.carla.scene_constraints import (
    ENTRY_FEASIBILITY_NOT_EVALUATED,
    TARGET_BINDING_NOT_BOUND,
    CandidateConstraint,
    SceneConstraintSet,
)
from vln.carla.scene_geometry import FloorLevelCandidate
from vln.carla.scene_snapshot import COORDINATE_FRAME, UNITS
from vln.nav.binding_recovery import (
    IDENTITY_CONFIRMED,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
)
from vln.nav.parking_request import (
    OCCUPANCY_UNSPECIFIED,
    SIDE_UNSPECIFIED,
)
from vln.parking.goal_understanding import (
    TARGET_SELECTION_ANY_AVAILABLE,
    TARGET_SELECTION_EXPLICIT_BAY,
    TARGET_SELECTION_NEAREST_AVAILABLE,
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

BAY03_SLOT = "park_slot"
BAY11_SLOT = "bay11_slot"


def _candidate(
    key,
    candidate_id,
    *,
    center=(0.0, 0.0, 0.0),
    heading=0.0,
    level="L1",
    status="DISCOVERED",
    length=5.4,
    width=2.4,
    open_side="left",
):
    half_length, half_width = length / 2.0, width / 2.0
    x, y = center[0], center[1]
    c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    corners = tuple(
        (x + lx * c - ly * s, y + lx * s + ly * c)
        for lx, ly in (
            (half_length, half_width),
            (half_length, -half_width),
            (-half_length, -half_width),
            (-half_length, half_width),
        )
    )
    return CandidateConstraint(
        constraint_candidate_key=key,
        original_candidate_id=candidate_id,
        level_id=level,
        candidate_status=status,
        center_world_m=center,
        heading_deg=heading,
        length_m=length,
        width_m=width,
        polygon_xy_m=corners,
        supported_sides=(),
        supported_side_count=0,
        physical_support_count=0,
        open_side=open_side,
        boundary_object_ids=(),
        source_object_ids=(),
        source_snapshot_id=STATIC_SNAPSHOT,
        source_model_id=MODEL_ID,
        approach=None,
        geometry_evidence=(),
        uncertainty=(),
        not_occupancy_note="test fixture",
        occupancy_status="UNKNOWN",
        target_binding_status=TARGET_BINDING_NOT_BOUND,
        entry_feasibility_status=ENTRY_FEASIBILITY_NOT_EVALUATED,
        is_effective_constraint_candidate=(status == "DISCOVERED"),
        is_executable_maneuver=False,
    )


def _constraints(candidates, *, floors=("L1",)):
    levels = tuple(
        FloorLevelCandidate(
            level_id=level_id,
            z_m=0.0 if level_id == "L1" else 3.0,
            support_object_count=4,
            support_area_m2=100.0,
            bounds_m=(-20.0, 20.0, -20.0, 20.0),
            level_status="DOMINANT" if index == 0 else "SECONDARY",
            evidence=("test fixture",),
            limitations=(),
        )
        for index, level_id in enumerate(floors)
    )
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
        floor_levels=levels,
        dominant_level_id=floors[0] if floors else None,
        ego_level_association="UNKNOWN",
        ego_level_id=None,
        candidates=tuple(candidates),
        candidate_status_counts={
            status: sum(1 for item in candidates if item.candidate_status == status)
            for status in ("DISCOVERED", "PARTIAL", "UNKNOWN", "REJECTED")
        },
        static_obstacles=(),
        dynamic_obstacles=(),
        obstacle_status_counts={"KNOWN_OBSTACLE": 0, "UNKNOWN_OBSTACLE": 0},
        geometry_complete_obstacle_count=0,
        open_regions=(),
        relation_summary={},
        scene_bounds_summary={},
        extraction_status="PARTIAL",
        extraction_reasons=("test fixture",),
        source_provenance={},
        limitations=(),
    )


def _task(
    candidates,
    *,
    selection=TARGET_SELECTION_ANY_AVAILABLE,
    target_bay_id=None,
    floor=None,
    side=SIDE_UNSPECIFIED,
    entry="UNKNOWN",
    floor_matches=None,
    side_matches=None,
    entry_matches=None,
    eligibility_by_key=None,
    runtime_status="AVAILABLE_PARTIAL_OR_INVALID",
    planning_task="BLOCKED_TARGET_BINDING_REQUIRED",
):
    floor_matches = floor_matches or {}
    side_matches = side_matches or {}
    entry_matches = entry_matches or {}
    eligibility_by_key = eligibility_by_key or {}
    filters = ParkingTaskFilters(
        target_selection=selection,
        target_bay_id=target_bay_id,
        floor_requirement=floor,
        floor_requirement_status="CONFIRMED" if floor else "UNKNOWN",
        side_requirement=side,
        side_requirement_source=(
            "deterministic_instruction"
            if side != SIDE_UNSPECIFIED
            else "unavailable"
        ),
        occupancy_requirement=OCCUPANCY_UNSPECIFIED,
        landmark_requirement="",
        preferred_entry_side=entry,
        vehicle_length_m=None,
        vehicle_width_m=None,
        ego_heading_deg=None,
    )
    grounding = tuple(
        CandidateTaskGrounding(
            constraint_candidate_key=item.constraint_candidate_key,
            original_candidate_id=item.original_candidate_id,
            level_id=item.level_id,
            candidate_status=item.candidate_status,
            eligibility=eligibility_by_key.get(
                item.constraint_candidate_key, ELIGIBLE_FOR_VERIFICATION
            ),
            occupancy_status=STATE_UNKNOWN,
            tested_query_status=STATE_UNKNOWN,
            coverage_status="FULL",
            conflict=False,
            floor_match=(
                floor_matches.get(item.constraint_candidate_key)
                if floor is not None
                else None
            ),
            side_match=(
                side_matches.get(item.constraint_candidate_key)
                if side != SIDE_UNSPECIFIED
                else None
            ),
            vehicle_size_match=True,
            entry_side_match=(
                entry_matches.get(item.constraint_candidate_key)
                if entry not in ("", "UNKNOWN")
                else None
            ),
            runtime_association_status=None,
            reasons=(),
        )
        for item in candidates
    )
    goal = ParkingGoal(
        raw_instruction="test instruction",
        target_selection=selection,
        target_bay_id=target_bay_id,
        occupancy=OCCUPANCY_UNSPECIFIED,
        side=side,
        landmark="",
    )
    return AutonomousParkingTask(
        schema_version="1",
        task_id="task-test-01",
        task_type=AUTONOMOUS_VALET_PARKING,
        instruction="test instruction",
        understanding_status=UNDERSTANDING_COMPLETE,
        model_understanding=None,
        parking_goal=goal,
        parking_instruction=None,
        filters=filters,
        candidate_grounding=grounding,
        scene_reference={
            "scene_id": SCENE_ID,
            "snapshot_id": STATIC_SNAPSHOT,
            "model_id": MODEL_ID,
            "candidate_count": len(candidates),
        },
        runtime_reference={"state": runtime_status},
        confirmed_conditions=(),
        unconfirmed_conditions=("target_identity_is_not_bound",),
        unknown_conditions=(),
        conflicts=(),
        missing_evidence=("target_identity_binding",),
        grounding_status=GROUNDING_CANDIDATE_SET_READY,
        grounding_readiness=READY_FOR_TARGET_GROUNDING,
        planning_readiness=planning_task,
        reasons=(),
        taichu_called=False,
        model_duration_ms=None,
        raw_model_output="",
        prompt_metadata={},
        source_paths={},
        created_at_utc=TS,
        limitations=(),
    )


def _candidate_association(candidate, status, *, issues=()):
    if status == STATE_OUTSIDE:
        total, clear, known, unknown = 0, 0, 0, 0
        coverage = COVERAGE_OUTSIDE
    elif status == STATE_OCCUPIED:
        total, clear, known, unknown = 4, 3, 1, 0
        coverage = COVERAGE_FULL
    elif status == STATE_CLEAR_AT_TESTED_QUERY:
        total, clear, known, unknown = 4, 4, 0, 0
        coverage = COVERAGE_FULL
    else:
        total, clear, known, unknown = 4, 0, 0, 4
        coverage = COVERAGE_FULL
    return CandidateOccupancyAssociation(
        constraint_candidate_key=candidate.constraint_candidate_key,
        original_candidate_id=candidate.original_candidate_id,
        candidate_status=candidate.candidate_status,
        level_id=candidate.level_id,
        query_center_world_m=candidate.center_world_m,
        query_yaw_deg=candidate.heading_deg,
        capture_plane_z_m=0.0,
        capture_plane_source="test",
        coverage_status=coverage,
        coverage_bounds_used_m=(-10.0, 10.0, -10.0, 10.0),
        intersected_cell_count=total,
        clear_cell_count=clear,
        known_obstacle_cell_count=known,
        unknown_cell_count=unknown,
        known_cell_ids=(),
        unknown_cell_ids=(),
        conflict_cell_ids=(),
        tested_query_status=(
            STATE_OUTSIDE if status == STATE_OUTSIDE else status
        ),
        occupancy_status=status,
        trusted_clear=status == STATE_CLEAR_AT_TESTED_QUERY,
        static_floor_level_id=candidate.level_id,
        static_floor_z_m=0.0,
        runtime_floor_status="AVAILABLE",
        candidate_floor_association="ASSOCIATED",
        association_status=ASSOCIATION_ASSOCIATED,
        association_issues=tuple(issues),
    )


def _runtime(associations=(), *, ego_available=True, ego_xy=(0.0, 0.0)):
    ego = EgoAssociation(
        available=ego_available,
        actor_id=7 if ego_available else None,
        frame=10,
        location_xyz_m=(ego_xy[0], ego_xy[1], 0.0) if ego_available else None,
        yaw_deg=0.0 if ego_available else None,
        captured_at_utc=TS,
        source="test:live-ego" if ego_available else "test:no-ego",
    )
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
            coverage_bounds_m=(-10.0, 10.0, -10.0, 10.0),
            status_counts={},
            observation_ids=("obs-01",),
            declared_view_coverage_bounds_m=((-10.0, 10.0, -10.0, 10.0),),
            merge_notes=(),
        ),
        ego=ego,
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
            source="test:independent floor",
            independent_of_candidate_geometry=True,
        ),
        candidate_associations=tuple(associations),
        association_status=(
            ASSOCIATION_ASSOCIATED if ego_available else ASSOCIATION_EGO_UNAVAILABLE
        ),
        is_valid_runtime_state=ego_available,
        provenance={"read_only": True},
        limitations=(),
    )


def _mapping(key, bay_id, slot, *, source="surveyed-map:test"):
    return ProductionIdentityMapping(
        constraint_candidate_key=key,
        bay_id=bay_id,
        slot_node_id=slot,
        source=source,
        evidence_ref=f"registry:{bay_id}:{key}",
    )


def _visual_identity(bay, slot, *, frame, sha, status=IDENTITY_CONFIRMED):
    return TargetIdentityObservation(
        parking_bay_id=bay,
        slot_node_id=slot,
        label="A",
        frame_id=frame,
        image_sha256=sha,
        viewpoint=f"v-{frame}",
        identity_status=status,
        all_corners_in_frame=True,
        image_bbox=(10.0, 20.0, 100.0, 80.0),
        side="LEFT",
        bearing_deg=-45.0,
        distance_m=10.0,
    )


def _visual_evidence(bay, slot, occupancy, *, frame, sha):
    return TargetOccupancyEvidence(
        observation_id=f"obs-{frame}-{sha[:4]}",
        frame_id=frame,
        timestamp=TS,
        parking_bay_id=bay,
        slot_node_id=slot,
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
        occupancy=occupancy,
        supporting_text=f"A: {occupancy}",
        model_text=f"A: {occupancy}\nSelected: A",
        quality_score=1.0,
    )


def _vacant_visual(bay, slot):
    return (
        _visual_evidence(bay, slot, "vacant", frame=10, sha="a" * 64),
        _visual_evidence(bay, slot, "vacant", frame=11, sha="b" * 64),
    )


def _vacant_identities(bay, slot):
    return (
        _visual_identity(bay, slot, frame=10, sha="a" * 64),
        _visual_identity(bay, slot, frame=11, sha="b" * 64),
    )


# --------------------------------------------------------------------------- #
# Identity and qualification
# --------------------------------------------------------------------------- #


def test_multiple_geometry_candidates_get_independent_grounding():
    a = _candidate("key-a", "cand:a", center=(0.0, 0.0, 0.0))
    b = _candidate("key-b", "cand:b", center=(10.0, 0.0, 0.0))
    c = _candidate("key-c", "cand:c", center=(20.0, 0.0, 0.0))
    constraints = _constraints([a, b, c])
    runtime = _runtime(
        [
            _candidate_association(a, STATE_CLEAR_AT_TESTED_QUERY),
            _candidate_association(b, STATE_UNKNOWN),
            _candidate_association(c, STATE_OCCUPIED),
        ]
    )
    task = _task([a, b, c])
    result = ground_targets(task, constraints, runtime)
    assert len(result.candidates) == 3
    assert {item.constraint_candidate_key for item in result.candidates} == {
        "key-a",
        "key-b",
        "key-c",
    }
    assert all(
        item.production_identity_status == IDENTITY_NOT_MAPPED
        for item in result.candidates
    )
    assert result.candidate("key-a").occupancy_status == (
        OCCUPANCY_CLEAR_AT_TESTED_QUERY
    )
    assert result.candidate("key-b").occupancy_status == OCCUPANCY_UNKNOWN
    assert result.candidate("key-c").occupancy_status == OCCUPANCY_OCCUPIED
    assert result.grounding_status == GROUNDING_NOT_GROUNDED
    assert result.selected_candidate_key is None


def test_explicit_b03_with_mapping_and_vacant_evidence_is_grounded():
    candidate = _candidate("key-b03", "cand:b03", center=(-9.5, -21.14, 0.0))
    constraints = _constraints([candidate])
    task = _task(
        [candidate],
        selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id="bay03",
    )
    result = ground_targets(
        task,
        constraints,
        _runtime(),
        identity_mappings=[_mapping("key-b03", "bay03", BAY03_SLOT)],
        occupancy_evidence=_vacant_visual("bay03", BAY03_SLOT),
        identity_observations=_vacant_identities("bay03", BAY03_SLOT),
        current_frame=11,
    )
    assert result.grounding_status == GROUNDING_GROUNDED
    assert result.selected_bay_id == "bay03"
    assert result.selected_slot_node_id == BAY03_SLOT
    assert result.planning_readiness == PLANNING_READY
    assert result.planner_target["bay_id"] == "bay03"
    assert result.planner_target["occupancy_status"] == OCCUPANCY_VACANT
    item = result.selected_candidate
    assert item is not None
    assert item.production_identity_status == IDENTITY_CONFIRMED_PRODUCTION
    assert item.semantic_intent_match is True
    assert item.constraint_qualification == CONSTRAINT_QUALIFIED
    assert item.occupancy_status == OCCUPANCY_VACANT


def test_explicit_b03_without_mapping_does_not_fabricate_identity():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task(
        [candidate],
        selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id="bay03",
    )
    result = ground_targets(
        task,
        constraints,
        _runtime(),
        occupancy_evidence=_vacant_visual("bay03", BAY03_SLOT),
        identity_observations=_vacant_identities("bay03", BAY03_SLOT),
        current_frame=11,
    )
    assert result.grounding_status == GROUNDING_NOT_GROUNDED
    assert result.selected_bay_id is None
    item = result.candidate("key-a")
    assert item.production_identity_status == IDENTITY_NOT_MAPPED
    assert item.production_bay_id is None
    assert item.semantic_intent_match is None
    assert item.occupancy_evidence["visual"]["status"] == "IGNORED"
    assert any(
        "REQUESTED_TARGET_IDENTITY_NOT_FOUND:bay03" == reason
        for reason in result.blocking_reasons
    )


def test_requested_target_absent_from_scene_is_reported():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task(
        [candidate],
        selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id="bay03",
    )
    result = ground_targets(
        task,
        constraints,
        _runtime(),
        identity_mappings=[_mapping("key-a", "bay11", BAY11_SLOT)],
    )
    assert result.grounding_status == GROUNDING_NOT_GROUNDED
    assert result.selected_bay_id is None
    assert any(
        "REQUESTED_TARGET_IDENTITY_NOT_FOUND:bay03" == reason
        for reason in result.blocking_reasons
    )


def test_duplicate_identity_mapping_is_conflict():
    a = _candidate("key-a", "cand:a", center=(0.0, 0.0, 0.0))
    b = _candidate("key-b", "cand:b", center=(10.0, 0.0, 0.0))
    constraints = _constraints([a, b])
    task = _task([a, b])
    result = ground_targets(
        task,
        constraints,
        _runtime(),
        identity_mappings=[
            _mapping("key-a", "bay03", BAY03_SLOT),
            _mapping("key-b", "bay03", BAY03_SLOT),
        ],
    )
    assert result.grounding_status == GROUNDING_NOT_GROUNDED
    assert result.candidate("key-a").production_identity_status == IDENTITY_CONFLICT
    assert result.candidate("key-b").production_identity_status == IDENTITY_CONFLICT
    assert result.identity_summary["duplicate_bay_ids"]["bay03"] == [
        "key-a",
        "key-b",
    ]
    assert "PRODUCTION_IDENTITY_CONFLICT" in result.blocking_reasons


# --------------------------------------------------------------------------- #
# Occupancy semantics
# --------------------------------------------------------------------------- #


def test_nearest_unknown_is_not_treated_as_vacant():
    near = _candidate("key-near", "cand:near", center=(1.0, 0.0, 0.0))
    far = _candidate("key-far", "cand:far", center=(10.0, 0.0, 0.0))
    constraints = _constraints([near, far])
    task = _task([near, far], selection=TARGET_SELECTION_NEAREST_AVAILABLE)
    result = ground_targets(
        task,
        constraints,
        _runtime(),
        identity_mappings=[
            _mapping("key-near", "bay03", BAY03_SLOT),
            _mapping("key-far", "bay11", BAY11_SLOT),
        ],
        occupancy_evidence=_vacant_visual("bay11", BAY11_SLOT),
        identity_observations=_vacant_identities("bay11", BAY11_SLOT),
        current_frame=11,
    )
    assert result.candidate("key-near").occupancy_status == OCCUPANCY_UNKNOWN
    assert result.candidate("key-near").target_qualified is False
    assert result.grounding_status == GROUNDING_GROUNDED
    assert result.selected_candidate_key == "key-far"
    assert result.selected_bay_id == "bay11"


def test_occupied_evidence_is_preserved():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task([candidate], selection=TARGET_SELECTION_EXPLICIT_BAY, target_bay_id="bay03")
    result = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate, STATE_OCCUPIED)]),
        identity_mappings=[_mapping("key-a", "bay03", BAY03_SLOT)],
    )
    item = result.candidate("key-a")
    assert item.occupancy_status == OCCUPANCY_OCCUPIED
    assert result.grounding_status == GROUNDING_NOT_GROUNDED


def test_unknown_evidence_is_preserved():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task([candidate])
    result = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate, STATE_UNKNOWN)]),
        identity_mappings=[_mapping("key-a", "bay03", BAY03_SLOT)],
    )
    item = result.candidate("key-a")
    assert item.occupancy_status == OCCUPANCY_UNKNOWN
    assert item.target_qualified is False


def test_visual_conflict_blocks_target_qualification():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task([candidate], selection=TARGET_SELECTION_EXPLICIT_BAY, target_bay_id="bay03")
    evidence = (
        _visual_evidence("bay03", BAY03_SLOT, "occupied", frame=10, sha="a" * 64),
        _visual_evidence("bay03", BAY03_SLOT, "vacant", frame=11, sha="b" * 64),
    )
    identities = (
        _visual_identity("bay03", BAY03_SLOT, frame=10, sha="a" * 64),
        _visual_identity("bay03", BAY03_SLOT, frame=11, sha="b" * 64),
    )
    result = ground_targets(
        task,
        constraints,
        _runtime(),
        identity_mappings=[_mapping("key-a", "bay03", BAY03_SLOT)],
        occupancy_evidence=evidence,
        identity_observations=identities,
        current_frame=11,
    )
    item = result.candidate("key-a")
    assert item.occupancy_status == OCCUPANCY_CONFLICT
    assert item.target_qualified is False
    assert result.grounding_status == GROUNDING_NOT_GROUNDED


def test_single_vacant_view_is_insufficient_for_vacant():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task([candidate], selection=TARGET_SELECTION_EXPLICIT_BAY, target_bay_id="bay03")
    result = ground_targets(
        task,
        constraints,
        _runtime(),
        identity_mappings=[_mapping("key-a", "bay03", BAY03_SLOT)],
        occupancy_evidence=(
            _visual_evidence("bay03", BAY03_SLOT, "vacant", frame=10, sha="a" * 64),
        ),
        identity_observations=(
            _visual_identity("bay03", BAY03_SLOT, frame=10, sha="a" * 64),
        ),
        current_frame=10,
    )
    item = result.candidate("key-a")
    assert item.occupancy_status == OCCUPANCY_UNKNOWN
    assert item.target_qualified is False
    assert result.grounding_status == GROUNDING_NOT_GROUNDED


def test_runtime_occupied_contradicts_visual_vacant():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task([candidate], selection=TARGET_SELECTION_EXPLICIT_BAY, target_bay_id="bay03")
    result = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate, STATE_OCCUPIED)]),
        identity_mappings=[_mapping("key-a", "bay03", BAY03_SLOT)],
        occupancy_evidence=_vacant_visual("bay03", BAY03_SLOT),
        identity_observations=_vacant_identities("bay03", BAY03_SLOT),
        current_frame=11,
    )
    item = result.candidate("key-a")
    assert item.occupancy_status == OCCUPANCY_CONFLICT
    assert item.target_qualified is False
    assert result.grounding_status == GROUNDING_NOT_GROUNDED


def test_runtime_clear_is_not_vacant():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task([candidate], selection=TARGET_SELECTION_EXPLICIT_BAY, target_bay_id="bay03")
    result = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate, STATE_CLEAR_AT_TESTED_QUERY)]),
        identity_mappings=[_mapping("key-a", "bay03", BAY03_SLOT)],
    )
    item = result.candidate("key-a")
    assert item.occupancy_status == OCCUPANCY_CLEAR_AT_TESTED_QUERY
    assert item.target_qualified is False
    assert result.selected_bay_id is None


def test_outside_is_not_a_valid_free_candidate():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task([candidate])
    result = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate, STATE_OUTSIDE)]),
        identity_mappings=[_mapping("key-a", "bay03", BAY03_SLOT)],
    )
    item = result.candidate("key-a")
    assert item.occupancy_status == OCCUPANCY_OUTSIDE
    assert item.target_qualified is False


# --------------------------------------------------------------------------- #
# No ego, no candidates, task constraints
# --------------------------------------------------------------------------- #


def test_no_ego_can_ground_but_planning_is_not_ready():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task(
        [candidate],
        selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id="bay03",
        runtime_status="UNAVAILABLE",
    )
    result = ground_targets(
        task,
        constraints,
        _runtime(ego_available=False),
        identity_mappings=[_mapping("key-a", "bay03", BAY03_SLOT)],
        occupancy_evidence=_vacant_visual("bay03", BAY03_SLOT),
        identity_observations=_vacant_identities("bay03", BAY03_SLOT),
        current_frame=11,
    )
    assert result.grounding_status == GROUNDING_GROUNDED
    assert result.selected_bay_id == "bay03"
    assert result.planning_readiness == PLANNING_NOT_READY
    assert "EGO_UNAVAILABLE" in result.blocking_reasons
    assert "RUNTIME_STATE_INVALID" in result.blocking_reasons
    assert result.candidates[0].planning_readiness == PLANNING_NOT_READY


def test_no_scene_candidates_is_explicit():
    constraints = _constraints([])
    task = _task([], selection=TARGET_SELECTION_ANY_AVAILABLE)
    result = ground_targets(task, constraints, None)
    assert result.grounding_status == GROUNDING_NO_CANDIDATES
    assert result.candidates == ()
    assert result.planning_readiness == PLANNING_NOT_READY
    assert "NO_SCENE_CANDIDATES" in result.blocking_reasons


def test_floor_mismatch_is_preserved():
    low = _candidate("key-a", "cand:a", level="L1")
    high = _candidate("key-b", "cand:b", level="L2")
    constraints = _constraints([low, high], floors=("L1", "L2"))
    task = _task(
        [low, high],
        selection=TARGET_SELECTION_ANY_AVAILABLE,
        floor="L2",
        floor_matches={"key-a": False, "key-b": True},
        eligibility_by_key={"key-a": EXCLUDED_FLOOR_MISMATCH},
    )
    result = ground_targets(task, constraints, _runtime())
    assert result.candidate("key-a").semantic_intent_match is False
    assert result.candidate("key-a").constraint_qualification == (
        CONSTRAINT_NOT_QUALIFIED
    )
    assert result.candidate("key-b").semantic_intent_match is True


def test_entry_side_preference_mismatch_is_preserved():
    a = _candidate("key-a", "cand:a")
    constraints = _constraints([a])
    task = _task(
        [a],
        selection=TARGET_SELECTION_ANY_AVAILABLE,
        entry="LEFT",
        entry_matches={"key-a": False},
    )
    result = ground_targets(task, constraints, _runtime())
    item = result.candidate("key-a")
    assert item.semantic_intent_match is False
    assert "entry_side_mismatch" in item.semantic_reasons


def test_task_json_round_trip_feeds_grounding():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task(
        [candidate],
        selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id="bay03",
    )
    restored = AutonomousParkingTask.from_metadata(task.to_metadata())
    assert restored.to_metadata() == task.to_metadata()
    result = ground_targets(
        restored,
        constraints,
        _runtime(),
        identity_mappings=[_mapping("key-a", "bay03", BAY03_SLOT)],
        occupancy_evidence=_vacant_visual("bay03", BAY03_SLOT),
        identity_observations=_vacant_identities("bay03", BAY03_SLOT),
        current_frame=11,
    )
    assert result.grounding_status == GROUNDING_GROUNDED


def test_multiple_qualified_targets_are_ambiguous_not_arbitrarily_selected():
    a = _candidate("key-a", "cand:a", center=(0.0, 0.0, 0.0))
    b = _candidate("key-b", "cand:b", center=(10.0, 0.0, 0.0))
    constraints = _constraints([a, b])
    task = _task([a, b])
    evidence = _vacant_visual("bay03", BAY03_SLOT) + _vacant_visual(
        "bay11", BAY11_SLOT
    )
    identities = _vacant_identities("bay03", BAY03_SLOT) + _vacant_identities(
        "bay11", BAY11_SLOT
    )
    result = ground_targets(
        task,
        constraints,
        _runtime(),
        identity_mappings=[
            _mapping("key-a", "bay03", BAY03_SLOT),
            _mapping("key-b", "bay11", BAY11_SLOT),
        ],
        occupancy_evidence=evidence,
        identity_observations=identities,
        current_frame=11,
    )
    assert result.grounding_status == GROUNDING_AMBIGUOUS
    assert result.selected_candidate_key is None
    assert result.planner_target is None
    assert any("MULTIPLE_QUALIFIED_CANDIDATES" in reason for reason in result.blocking_reasons)


def test_output_never_promotes_clear_or_claims_execution(tmp_path):
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task = _task([candidate])
    result = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate, STATE_CLEAR_AT_TESTED_QUERY)]),
    )
    payload = json.dumps(result.to_metadata(), ensure_ascii=False)
    assert '"VACANT"' not in payload
    assert result.planning_readiness == PLANNING_NOT_READY
    assert result.planner_target is None
    saved = result.save(tmp_path / "grounding.json")
    assert json.loads(saved.read_text(encoding="utf-8"))["task_id"] == task.task_id