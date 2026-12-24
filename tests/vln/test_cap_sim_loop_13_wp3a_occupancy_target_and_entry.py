"""CAP-SIM-LOOP-13-WP3-A: occupancy-guided target selection and Entry candidate tests.

Offline only: no CARLA, Agent-Kernel session, permit or vehicle motion.
"""

from __future__ import annotations

import dataclasses
import hashlib
import importlib.util
import json
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import bidirectional_staging_discovery as bsd
from vln.carla import forward_staging_discovery as fsd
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
    GROUNDING_GROUNDED,
    IDENTITY_CONFIRMED_PRODUCTION,
    OCCUPANCY_CONFLICT,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_UNKNOWN,
    OCCUPANCY_VACANT,
    PLANNING_READY,
    ProductionIdentityMapping,
    ground_targets,
)
from vln.carla.dynamic_hit_attribution import canonical_json_bytes
from vln.carla.dynamic_obstacle_constraint import (
    STATUS_CONFLICT,
    build_dynamic_obstacle_constraint,
)
from vln.carla.entry_reachability import PRODUCTION_CLOSED_LOOP_EVIDENCE
from vln.carla.entry_scene import (
    build_bay03_entry_route,
)
from vln.carla.live_planning import (
    derive_live_bay_identities,
    qualified_identity_mappings,
)
from vln.carla.parking_entities import bay_entity
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    COVERAGE_FULL,
    STATE_OCCUPIED,
    STATE_UNKNOWN,
    CandidateOccupancyAssociation,
    ConstraintSetReference,
    EgoAssociation,
    IdentityAssociation,
    OccupancyReference,
    RuntimeFloorEvidence,
    RuntimeSceneState,
    RuntimeSnapshotReference,
    TemporalAssociation,
    load_runtime_scene_state,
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
from vln.carla.underground_carpark_parking import PARKING_ENTRY_XY
from vln.nav.binding_recovery import (
    IDENTITY_CONFIRMED,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
)
from vln.nav.parking_request import (
    OCCUPANCY_UNSPECIFIED,
    SIDE_UNSPECIFIED,
)
from vln.parking.entry import EntryBudget, EntryTolerances
from vln.parking.goal_understanding import (
    TARGET_SELECTION_ANY_AVAILABLE,
    TARGET_SELECTION_EXPLICIT_BAY,
    ParkingGoal,
)
from vln.parking.session_decision import AUTONOMOUS_VALET_PARKING

TS = "2026-12-19T12:00:00+00:00"
MAP = "Carla/Maps/UndergroundCarPark"
SCENE_ID = f"{MAP}:snap-static-00"
STATIC_SNAPSHOT = "snap-static-00"
RUNTIME_SNAPSHOT = "snap-runtime-02"
RUNTIME_SCENE_ID = f"{MAP}:{RUNTIME_SNAPSHOT}"
MODEL_ID = "scene-geometry-snap-static-00"
BAY03_SLOT = "park_slot"
BAY11_SLOT = "bay11_slot"
REPO_ROOT = Path(__file__).resolve().parents[2]
WP2B_RUN = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-wp2-b"
    / "run-20261219T115740Z"
)


# --------------------------------------------------------------------------- #
# Shared Geometry / Target Grounding Fixtures
# --------------------------------------------------------------------------- #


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
    polygon=None,
    snapshot_id=STATIC_SNAPSHOT,
    model_id=MODEL_ID,
):
    half_length, half_width = length / 2.0, width / 2.0
    x, y = center[0], center[1]
    c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    corners = (
        tuple(
            (
                x + lx * c - ly * s,
                y + lx * s + ly * c,
            )
            for lx, ly in (
                (half_length, half_width),
                (half_length, -half_width),
                (-half_length, -half_width),
                (-half_length, half_width),
            )
        )
        if polygon is None
        else tuple((float(p[0]), float(p[1])) for p in polygon)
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
        source_snapshot_id=snapshot_id,
        source_model_id=model_id,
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


def _constraints(candidates):
    levels = (
        FloorLevelCandidate(
            level_id="L1",
            z_m=0.0,
            support_object_count=4,
            support_area_m2=100.0,
            bounds_m=(-20.0, 20.0, -20.0, 20.0),
            level_status="DOMINANT",
            evidence=("test fixture",),
            limitations=(),
        ),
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
        dominant_level_id="L1",
        ego_level_association="UNKNOWN",
        ego_level_id=None,
        candidates=tuple(candidates),
        candidate_status_counts={
            status: sum(
                1 for item in candidates if item.candidate_status == status
            )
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
):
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
        preferred_entry_side="UNKNOWN",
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
            eligibility=ELIGIBLE_FOR_VERIFICATION,
            occupancy_status=STATE_UNKNOWN,
            tested_query_status=STATE_UNKNOWN,
            coverage_status="FULL",
            conflict=False,
            floor_match=None if floor is None else True,
            side_match=None if side == SIDE_UNSPECIFIED else True,
            vehicle_size_match=True,
            entry_side_match=None,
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
        task_id="task-wp3a-01",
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
        runtime_reference={"state": "AVAILABLE_PARTIAL_OR_INVALID"},
        confirmed_conditions=(),
        unconfirmed_conditions=("target_identity_is_not_bound",),
        unknown_conditions=(),
        conflicts=(),
        missing_evidence=("target_identity_binding",),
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


def _runtime(associations=()):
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
            ego_available=True,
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
        ego=EgoAssociation(
            available=True,
            actor_id=7,
            frame=10,
            location_xyz_m=(0.0, 0.0, 0.0),
            yaw_deg=0.0,
            captured_at_utc=TS,
            source="test:live-ego",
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
            status=ASSOCIATION_ASSOCIATED,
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
        association_status=ASSOCIATION_ASSOCIATED,
        is_valid_runtime_state=True,
        provenance={"read_only": True},
        limitations=(),
    )


def _candidate_association(candidate):
    return CandidateOccupancyAssociation(
        constraint_candidate_key=candidate.constraint_candidate_key,
        original_candidate_id=candidate.original_candidate_id,
        candidate_status=candidate.candidate_status,
        level_id=candidate.level_id,
        query_center_world_m=candidate.center_world_m,
        query_yaw_deg=candidate.heading_deg,
        capture_plane_z_m=0.0,
        capture_plane_source="test",
        coverage_status=COVERAGE_FULL,
        coverage_bounds_used_m=(-10.0, 10.0, -10.0, 10.0),
        intersected_cell_count=4,
        clear_cell_count=4,
        known_obstacle_cell_count=0,
        unknown_cell_count=0,
        known_cell_ids=(),
        unknown_cell_ids=(),
        conflict_cell_ids=(),
        tested_query_status="CLEAR_AT_TESTED_QUERY",
        occupancy_status="CLEAR_AT_TESTED_QUERY",
        trusted_clear=True,
        static_floor_level_id="L1",
        static_floor_z_m=0.0,
        runtime_floor_status="AVAILABLE",
        candidate_floor_association="ASSOCIATED",
        association_status=ASSOCIATION_ASSOCIATED,
        association_issues=(),
    )


def _mapping(key, bay_id, slot):
    return ProductionIdentityMapping(
        constraint_candidate_key=key,
        bay_id=bay_id,
        slot_node_id=slot,
        source="test:registered",
        evidence_ref=f"registry:{bay_id}:{key}",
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


def _visual_identity(bay, slot, *, frame, sha):
    return TargetIdentityObservation(
        parking_bay_id=bay,
        slot_node_id=slot,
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


def _vacant_identities(bay, slot):
    return (
        _visual_identity(bay, slot, frame=10, sha="a" * 64),
        _visual_identity(bay, slot, frame=11, sha="b" * 64),
    )


def _actor_record(
    actor_id,
    footprint,
    *,
    is_ego=False,
    geometry_complete=True,
    frame=1786957,
):
    xs = [float(p[0]) for p in footprint]
    ys = [float(p[1]) for p in footprint]
    return {
        "actor_id": int(actor_id),
        "type_id": "vehicle.dodge.charger",
        "role_name": "vln_ego" if is_ego else f"vln_parked_{actor_id}",
        "kind": "VEHICLE",
        "is_ego": is_ego,
        "frame": frame,
        "captured_at_utc": TS,
        "world_location_m": [sum(xs) / len(xs), sum(ys) / len(ys), 5.78],
        "world_rotation_deg": [0.0, 0.0, 0.0],
        "world_bounding_box": {
            "center_m": [sum(xs) / len(xs), sum(ys) / len(ys), 6.5],
            "half_extent_m": [
                (max(xs) - min(xs)) / 2.0,
                (max(ys) - min(ys)) / 2.0,
                0.78,
            ],
            "rotation_deg": [0.0, 0.0, 0.0],
            "x_span_m": [min(xs), max(xs)],
            "y_span_m": [min(ys), max(ys)],
            "z_span_m": [5.77, 7.33],
        },
        "ground_footprint_xy_m": [list(map(float, p)) for p in footprint],
        "linear_velocity_mps": [0.0, 0.0, 0.0],
        "angular_velocity_deg_s": [0.0, 0.0, 0.0],
        "geometry_ref": f"actor:{actor_id}",
        "geometry_complete": geometry_complete,
        "identity_complete": True,
        "semantic_hits": 0,
    }


def _scene_input(actors, *, probe_valid=True, provenance_status="VALID"):
    identity = {
        "schema": "vln.carla.live_scene_dynamic_identity.v1",
        "status": "PROVIDED",
        "evidence_present": True,
        "probe_valid": probe_valid,
        "probe_frame_before": 1786891,
        "probe_frame_after": 1786957,
        "probe_captured_at_utc": TS,
        "capture_frame_before": 1786957,
        "capture_frame_after": 1786957,
        "frame_provenance": {"status": provenance_status},
        "evidence_reference": {"evidence_digest": "a" * 64},
        "actor_geometry": actors,
        "hit_evidence_summary": {"hit_actor_counts": {}},
    }
    attribution = {
        "schema": "vln.carla.live_scene_dynamic_attribution.v1",
        "status": "PROVIDED",
        "evidence_present": True,
        "evidence_frame_before": 1786891,
        "evidence_frame_after": 1786957,
        "evidence_captured_at_utc": TS,
        "capture_frame_before": 1786957,
        "capture_frame_after": 1786957,
        "frame_provenance": {"status": provenance_status},
        "evidence_reference": {"evidence_digest": "a" * 64},
        "aabb_overlap_confirmed_cell_count": 0,
        "semantic_hit_attributed_cell_count": 0,
        "identity_evidence_state_counts": {},
        "dynamic_hit_attribution_classification_counts": {},
        "remaining_unknown_cell_count": 0,
        "unknown_preserved": True,
        "cells": [],
    }
    attribution["digest"] = hashlib.sha256(
        canonical_json_bytes(attribution)
    ).hexdigest()
    return {
        "dynamic_actor_identity": identity,
        "dynamic_actor_to_cell_attribution": attribution,
        "dynamic_attribution_evidence_digest": attribution["digest"],
    }


def _bay11_footprint():
    entity = bay_entity("bay11")
    return tuple(entity.polygon)


def _bay11_candidate(
    *,
    snapshot_id=STATIC_SNAPSHOT,
    model_id=MODEL_ID,
    level_id="L1",
):
    entity = bay_entity("bay11")
    return _candidate(
        "key-b11",
        "cand:b11",
        center=(entity.center[0], entity.center[1], 0.0),
        heading=0.0,
        length=10.4,
        width=2.5,
        polygon=entity.polygon,
        level=level_id,
        snapshot_id=snapshot_id,
        model_id=model_id,
    )


# --------------------------------------------------------------------------- #
# Target Selection Tests
# --------------------------------------------------------------------------- #


def test_actor_footprint_inside_bay11_blocks_target_selection():
    candidate = _bay11_candidate()
    constraints = _constraints([candidate])
    task = _task([candidate])
    scene = _scene_input(
        [_actor_record("557", _bay11_footprint(), is_ego=False)]
    )
    constraint = build_dynamic_obstacle_constraint(scene)
    assert constraint is not None and constraint.trusted is True
    baseline = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate)]),
        identity_mappings=[_mapping("key-b11", "bay11", BAY11_SLOT)],
        occupancy_evidence=_vacant_visual("bay11", BAY11_SLOT),
        identity_observations=_vacant_identities("bay11", BAY11_SLOT),
        current_frame=11,
    )
    assert baseline.grounding_status == GROUNDING_GROUNDED
    assert baseline.candidate("key-b11").occupancy_status == OCCUPANCY_VACANT

    blocked = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate)]),
        identity_mappings=[_mapping("key-b11", "bay11", BAY11_SLOT)],
        occupancy_evidence=_vacant_visual("bay11", BAY11_SLOT),
        identity_observations=_vacant_identities("bay11", BAY11_SLOT),
        current_frame=11,
        dynamic_obstacle_constraint=constraint,
    )
    item = blocked.candidate("key-b11")
    assert item.occupancy_status == OCCUPANCY_CONFLICT
    assert item.target_qualified is False
    assert blocked.grounding_status == "NOT_GROUNDED"
    assert blocked.selected_candidate_key is None
    assert "OCCUPANCY_CONFLICT" in blocked.blocking_reasons
    assert "DYNAMIC_ACTOR_OCCUPIES_TARGET:557" in item.blocking_reasons
    dynamic = item.occupancy_evidence["dynamic"]
    assert dynamic["status"] == OCCUPANCY_OCCUPIED
    assert dynamic["matched_actor_ids"] == ["557"]
    assert dynamic["evidence_digest"] == constraint.evidence_digest
    assert dynamic["frame_provenance_status"] == "VALID"
    assert "actor:557" in dynamic["evidence_ids"]
    assert any(
        reason.startswith("dynamic_actor_footprint_overlaps_target_bay:actor:557")
        for reason in dynamic["reasons"]
    )
    provenance = blocked.provenance["dynamic_obstacle_evidence"]
    assert provenance["trusted"] is True
    assert provenance["evidence_digest"] == constraint.evidence_digest
    assert provenance["checked_actor_ids"] == ["557"]


def test_aabb_only_overlap_does_not_imply_bay_occupancy():
    candidate = _candidate(
        "key-b03",
        "cand:b03",
        center=(-9.5, -21.14, 0.0),
        heading=0.0,
        length=10.4,
        width=2.5,
        polygon=bay_entity("bay03").polygon,
    )
    constraints = _constraints([candidate])
    task = _task(
        [candidate],
        selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id="bay03",
    )
    # Diamond outside the bay-03 rectangle whose AABB still overlaps the bay.
    diamond = (
        (-3.0, -17.4),
        (-1.5, -18.9),
        (-3.0, -20.4),
        (-4.5, -18.9),
    )
    scene = _scene_input([_actor_record("557", diamond)])
    constraint = build_dynamic_obstacle_constraint(scene)
    result = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate)]),
        identity_mappings=[_mapping("key-b03", "bay03", BAY03_SLOT)],
        occupancy_evidence=_vacant_visual("bay03", BAY03_SLOT),
        identity_observations=_vacant_identities("bay03", BAY03_SLOT),
        current_frame=11,
        dynamic_obstacle_constraint=constraint,
    )
    item = result.candidate("key-b03")
    assert item.occupancy_status == OCCUPANCY_VACANT
    assert result.selected_bay_id == "bay03"
    dynamic = item.occupancy_evidence["dynamic"]
    assert dynamic["status"] == "CLEAR"
    assert dynamic["matched_actor_ids"] == []
    assert dynamic["aabb_only_overlap_actor_ids"] == ["557"]
    assert dynamic["actor_checks"][0]["aabb_overlap"] is True
    assert dynamic["actor_checks"][0]["footprint_overlap"] is False


def test_unverified_dynamic_evidence_keeps_target_unknown_fail_closed():
    candidate = _bay11_candidate()
    constraints = _constraints([candidate])
    task = _task([candidate])
    scene = _scene_input(
        [_actor_record("557", _bay11_footprint())],
        probe_valid=False,
    )
    constraint = build_dynamic_obstacle_constraint(scene)
    assert constraint is not None and constraint.trusted is False
    result = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate)]),
        identity_mappings=[_mapping("key-b11", "bay11", BAY11_SLOT)],
        occupancy_evidence=_vacant_visual("bay11", BAY11_SLOT),
        identity_observations=_vacant_identities("bay11", BAY11_SLOT),
        current_frame=11,
        dynamic_obstacle_constraint=constraint,
    )
    item = result.candidate("key-b11")
    assert item.occupancy_status == OCCUPANCY_UNKNOWN
    assert item.target_qualified is False
    assert result.selected_candidate_key is None
    assert "DYNAMIC_TARGET_OCCUPANCY_UNKNOWN" in item.blocking_reasons
    dynamic = item.occupancy_evidence["dynamic"]
    assert dynamic["status"] == OCCUPANCY_UNKNOWN
    assert any(
        "dynamic_target_evidence_untrusted" in reason
        for reason in dynamic["reasons"]
    )


def test_unresolved_actor_geometry_keeps_target_unknown():
    candidate = _bay11_candidate()
    constraints = _constraints([candidate])
    task = _task([candidate])
    scene = _scene_input(
        [
            _actor_record(
                "557", _bay11_footprint(), geometry_complete=False
            )
        ]
    )
    constraint = build_dynamic_obstacle_constraint(scene)
    result = ground_targets(
        task,
        constraints,
        _runtime([_candidate_association(candidate)]),
        identity_mappings=[_mapping("key-b11", "bay11", BAY11_SLOT)],
        occupancy_evidence=_vacant_visual("bay11", BAY11_SLOT),
        identity_observations=_vacant_identities("bay11", BAY11_SLOT),
        current_frame=11,
        dynamic_obstacle_constraint=constraint,
    )
    item = result.candidate("key-b11")
    assert item.occupancy_status == OCCUPANCY_UNKNOWN
    assert item.target_qualified is False
    assert item.occupancy_evidence["dynamic"]["status"] == OCCUPANCY_UNKNOWN


def test_user_side_constraint_mismatch_blocks_vacant_target():
    candidate = _bay11_candidate()
    constraints = _constraints([candidate])
    task = _task([candidate], side="LEFT")
    # The fixture task grounding declares side_match=True; forcing a semantic
    # mismatch on the candidate must still block the vacant target.
    mismatched_task = replace(
        task,
        candidate_grounding=tuple(
            replace(entry, side_match=False)
            if entry.constraint_candidate_key == candidate.constraint_candidate_key
            else entry
            for entry in task.candidate_grounding
        ),
    )
    result = ground_targets(
        mismatched_task,
        constraints,
        _runtime([_candidate_association(candidate)]),
        identity_mappings=[_mapping("key-b11", "bay11", BAY11_SLOT)],
        occupancy_evidence=_vacant_visual("bay11", BAY11_SLOT),
        identity_observations=_vacant_identities("bay11", BAY11_SLOT),
        current_frame=11,
    )
    assert result.selected_candidate_key is None
    assert result.candidate("key-b11").semantic_intent_match is False
    assert "SEMANTIC_INTENT_MISMATCH" in result.candidate(
        "key-b11"
    ).blocking_reasons


# --------------------------------------------------------------------------- #
# Entry Candidate Generation Tests
# --------------------------------------------------------------------------- #


def test_reference_pose_grid_orders_nominal_pose_first():
    records = fsd._generate_pose_records(
        current_pose=(-4.2, -11.7, -math.pi / 2.0),
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        reference_xy=(-4.0, -17.19),
        reference_heading_rad=-math.pi / 2.0,
        lateral_offsets=(-1.0, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0),
        longitudinal_offsets=(0.0, 0.5, 1.0, 2.0, 3.0),
        heading_offsets_deg=(0.0, -3.0, 3.0),
        region_y_min=-18.0,
        region_y_max=-15.6,
    )
    first = records[0]
    assert first["staging_family"] == "reference_grid"
    assert first["pose"][0] == pytest.approx(-4.0)
    assert first["pose"][1] == pytest.approx(-17.19)
    assert first["pose"][2] == pytest.approx(-math.pi / 2.0)
    assert first["lateral_offset_m"] == 0.0
    assert first["longitudinal_offset_m"] == 0.0
    assert first["heading_offset_deg"] == 0.0
    # The first five include the nominal line and heading variants, not only
    # extreme lateral offsets as in the WP2-B bounded run.
    first_five = records[:5]
    assert any(
        item["pose"][0] == pytest.approx(-4.0)
        and item["heading_offset_deg"] == 0.0
        for item in first_five
    )


def test_entry_kinematic_precheck_separates_heading_and_steer_reasons():
    route, _audit = build_bay03_entry_route(
        task_id="wp3a-precheck",
        actual_pose=(-4.2, -11.7, -math.pi / 2.0),
        obstacle_points=(),
    )
    nominal = bsd._entry_kinematic_precheck(
        route,
        PARKING_ENTRY_XY,
        (-4.0, -17.19, -math.pi / 2.0),
        SimpleNamespace(support_envelope_deg=31.301802),
    )
    assert nominal is not None
    assert nominal["feasible_fixed_route_kinematics"] is True
    assert nominal["start_heading_error_deg"] == pytest.approx(0.0, abs=1e-6)
    assert nominal["max_required_steer_deg"] == pytest.approx(
        40.121, abs=5e-3
    )
    assert nominal["reasons"] == []

    offset = bsd._entry_kinematic_precheck(
        route,
        PARKING_ENTRY_XY,
        (-5.0, -17.19, -math.pi / 2.0),
        SimpleNamespace(support_envelope_deg=31.301802),
    )
    assert offset is not None
    assert offset["feasible_fixed_route_kinematics"] is False
    assert offset["heading_compatible"] is False
    assert offset["start_heading_error_deg"] == pytest.approx(61.189, abs=1e-2)
    assert offset["max_required_steer_deg"] == pytest.approx(77.073, abs=1e-2)
    assert any(
        reason.startswith("entry_start_heading_incompatible:")
        for reason in offset["reasons"]
    )
    assert any(
        reason.startswith("entry_required_steer_exceeds_limit:")
        for reason in offset["reasons"]
    )
    assert any(
        reason.startswith("entry_required_command_exceeds_clamp:")
        for reason in offset["reasons"]
    )


def _real_bay03_scene_input():
    scene = json.loads(
        (WP2B_RUN / "live_scene_geometry_input.json").read_text(
            encoding="utf-8"
        )
    )
    return scene


def test_discovery_precheck_prioritizes_compatible_pose_within_max_poses(
    monkeypatch,
):
    route, _audit = build_bay03_entry_route(
        task_id="wp3a-order",
        actual_pose=(-4.2, -11.7, -math.pi / 2.0),
        obstacle_points=(),
    )
    poses = [
        (-5.0, -17.19, -math.pi / 2.0),
        (-4.0, -17.19, -math.pi / 2.0),
    ]
    monkeypatch.setattr(
        bsd,
        "_generate_pose_records",
        lambda **kwargs: [
            {
                "pose": tuple(pose),
                "pose_meta": bsd._pose_meta(pose),
                "staging_family": "manual",
            }
            for pose in poses
        ],
    )
    calls: list[tuple[float, ...]] = []

    def qualification(**kwargs):
        pose = tuple(float(v) for v in kwargs["start_pose"])
        calls.append(pose)
        return SimpleNamespace(
            ok=False,
            reasons=("entry_route_not_execution_ready",),
            pose=pose,
            route=SimpleNamespace(points=route.points),
            audit={},
            selected=None,
            candidate_id=None,
            family=None,
            required_steer_deg=40.121,
            required_command=0.89158,
            support_envelope_deg=31.301802,
            overall_reachability="INFEASIBLE",
            execution_ready=False,
            min_obstacle_clearance_m=1.0,
            route_length_m=8.0,
            start_offset_m=0.0,
            start_heading_error_deg=0.0,
            tracking_preview={"ok": True, "max_cross_track_m": 0.05},
        )

    validity = SimpleNamespace(
        live_eligible=True,
        valid=True,
        reasons=(),
        mode="live",
        to_metadata=lambda: {
            "mode": "live",
            "valid": True,
            "live_eligible": True,
            "reasons": [],
        },
    )
    evidence = SimpleNamespace(
        source_id="wp3a-order-fixture",
        captured_at=TS,
        support_envelope_deg=31.301802,
    )
    result = bsd.discover_bidirectional_staging_pose(
        task_id="wp3a-order",
        current_pose=(-4.2, -11.7, -math.pi / 2.0),
        production_route=route,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        bay_polygon=bay_entity("bay03").polygon,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=((100.0, 100.0),),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        boundary_clearance_m=0.10,
        closed_loop_evidence=evidence,
        evidence_validity=validity,
        entry_route_selector=lambda **kwargs: (route, {}),
        entry_qualification_fn=qualification,
        reverse_profile=None,
        allow_offline_evidence=True,
        obstacle_geometry_source="test",
        max_generated_per_pose=4,
        max_evaluated_per_pose=2,
        max_poses=1,
    )
    assert len(result["pose_dispositions"]) == 1
    disposition = result["pose_dispositions"][0]
    assert disposition["pose"]["x"] == pytest.approx(-4.0)
    precheck = disposition["entry_kinematic_precheck"]
    assert precheck is not None
    assert precheck["feasible_fixed_route_kinematics"] is True
    assert calls and calls[0][0] == pytest.approx(-4.0)


def test_forward_reverse_mixed_evaluation_budget_is_symmetric(monkeypatch):
    spec = importlib.util.spec_from_file_location(
        "wp2r1_fixtures",
        REPO_ROOT
        / "tests"
        / "vln"
        / "test_cap_sim_loop_12_wp2_r1_bidirectional_staging.py",
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    profile = module._profile()
    result = module._discover(
        monkeypatch,
        [(-5.0, -10.0, math.radians(-90.0))],
        reverse_profile=profile,
        max_generated_per_pose=12,
        max_evaluated_per_pose=2,
    )
    reverse_meta = result["pose_dispositions"][0][
        "reverse_maneuver_generation"
    ]
    assert reverse_meta["evaluation_limit"] == 12
    assert reverse_meta["evaluated_total"] == reverse_meta["generated_total"]
    assert reverse_meta["evaluated_total"] > 2
    # The cap still bounds the declared generation limit.
    bounded = module._discover(
        monkeypatch,
        [(-5.0, -10.0, math.radians(-90.0))],
        reverse_profile=profile,
        max_generated_per_pose=2,
        max_evaluated_per_pose=2,
    )
    bounded_meta = bounded["pose_dispositions"][0][
        "reverse_maneuver_generation"
    ]
    assert bounded_meta["evaluation_limit"] == 2
    assert bounded_meta["evaluated_total"] <= 2


def test_dynamic_actor_conflict_is_reported_separately_from_steering(
    monkeypatch,
):
    scene = _real_bay03_scene_input()
    constraint = build_dynamic_obstacle_constraint(scene)
    assert constraint is not None and constraint.trusted is True
    pose = (-5.0, -17.19, -math.pi / 2.0)
    route, _audit = build_bay03_entry_route(
        task_id="wp3a-entry",
        actual_pose=pose,
        obstacle_points=(),
    )
    qualification = SimpleNamespace(
        ok=False,
        reasons=(
            "production_route_audit_not_ok",
            "required_steer_exceeds_limit:77.073",
            "entry_route_start_heading_error:61.189>5.0",
        ),
        pose=pose,
        route=route,
        audit={},
        selected=None,
        candidate_id=None,
        family=None,
        required_steer_deg=77.073,
        support_envelope_deg=31.301802,
        overall_reachability=None,
        execution_ready=False,
        min_obstacle_clearance_m=0.581,
        route_length_m=8.672863,
        start_offset_m=0.0,
        start_heading_error_deg=61.189,
        tracking_preview=None,
    )
    validity = SimpleNamespace(
        live_eligible=True,
        valid=True,
        reasons=(),
        mode="live",
        to_metadata=lambda: {
            "mode": "live",
            "valid": True,
            "live_eligible": True,
            "reasons": [],
        },
    )
    entry = bsd._evaluate_entry_endpoint(
        task_id="wp3a-entry",
        pose=pose,
        entry_route_selector=lambda **kwargs: (route, {}),
        obstacle_points=(),
        closed_loop_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_expectation=None,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        require_tracking_preview=True,
        selector_source="test",
        qualification_fn=lambda **kwargs: qualification,
        obstacle_geometry_missing=False,
        footprint=PARKING_FOOTPRINT,
        dynamic_obstacle_constraint=constraint,
    )
    assert entry["status"] == bsd.ENTRY_STATUS_INFEASIBLE
    assert any(
        reason.startswith("required_steer_exceeds_limit:")
        for reason in entry["reasons"]
    )
    assert any(
        "entry_route_start_heading_error:" in reason
        for reason in entry["reasons"]
    )
    assert any(
        reason.startswith("dynamic_obstacle_clearance:actor:557:")
        for reason in entry["reasons"]
    )
    assert entry["dynamic_obstacle_check"]["status"] == STATUS_CONFLICT
    assert entry["dynamic_obstacle_check"]["conflicting_actor_ids"] == ["557"]
    assert "actor:557" in entry["dynamic_obstacle_check"]["evidence_ids"]
    assert entry["start_existing_compatibility"]["ok"] is False
    assert entry["start_existing_compatibility"][
        "start_heading_error_deg"
    ] == pytest.approx(61.189, abs=1e-2)


# --------------------------------------------------------------------------- #
# Real WP2-B Scene Artifact Replay
# --------------------------------------------------------------------------- #


def _load_real_grounding_inputs():
    task = load_autonomous_parking_task(WP2B_RUN / "live_parking_task.json")
    constraints = load_scene_constraints(
        WP2B_RUN / "graph" / "live_scene_constraints.json"
    )
    runtime = load_runtime_scene_state(
        WP2B_RUN / "graph" / "live_runtime_state.json"
    )
    all_evidence = json.loads(
        (
            WP2B_RUN
            / "target_binding"
            / "live_grounding"
            / "all_evidence.json"
        ).read_text(encoding="utf-8")
    )
    acquisitions = json.loads(
        (
            WP2B_RUN
            / "target_binding"
            / "targeted_observation"
            / "acquisitions.json"
        ).read_text(encoding="utf-8")
    )
    evidence_dicts = list(all_evidence["normal_evidence"]) + list(
        all_evidence["recovery_evidence"]
    )
    identity_dicts = list(all_evidence["identity_observations"])
    for item in acquisitions.get("acquisitions", ()):
        if item.get("status") == "ACQUIRED" and item.get("evidence"):
            evidence_dicts.append(item["evidence"])
        if item.get("status") == "ACQUIRED" and item.get("identity"):
            identity_dicts.append(item["identity"])
    ev_fields = {f.name for f in dataclasses.fields(TargetOccupancyEvidence)}
    id_fields = {f.name for f in dataclasses.fields(TargetIdentityObservation)}
    evidence = tuple(
        TargetOccupancyEvidence(
            **{key: value for key, value in payload.items() if key in ev_fields}
        )
        for payload in evidence_dicts
    )
    identities = tuple(
        TargetIdentityObservation(
            **{key: value for key, value in payload.items() if key in id_fields}
        )
        for payload in identity_dicts
    )
    scene_input = _real_bay03_scene_input()
    constraint = build_dynamic_obstacle_constraint(scene_input)
    return (
        task,
        constraints,
        runtime,
        evidence,
        identities,
        scene_input,
        constraint,
    )


@pytest.mark.skipif(
    not (WP2B_RUN / "live_scene_geometry_input.json").is_file(),
    reason="WP2-B real scene artifact run is absent",
)
def test_real_scene_target_selection_consumes_dynamic_evidence():
    (
        task,
        constraints,
        runtime,
        evidence,
        identities,
        scene_input,
        constraint,
    ) = _load_real_grounding_inputs()
    mappings = qualified_identity_mappings(
        derive_live_bay_identities(constraints)
    )
    current_frame = max(item.frame_id for item in evidence)
    result = ground_targets(
        task,
        constraints,
        runtime,
        identity_mappings=mappings,
        occupancy_evidence=evidence,
        identity_observations=identities,
        current_frame=current_frame,
        min_views=2,
        dynamic_obstacle_constraint=constraint,
    )
    saved = json.loads(
        (WP2B_RUN / "graph" / "live_grounding_after_reobserve.json").read_text(
            encoding="utf-8"
        )
    )
    assert result.grounding_status == saved["grounding_status"] == GROUNDING_GROUNDED
    assert result.selected_bay_id == saved["selected_bay_id"] == "bay03"
    assert result.planning_readiness == PLANNING_READY
    item = result.candidate(result.selected_candidate_key)
    assert item.occupancy_status == OCCUPANCY_VACANT
    dynamic = item.occupancy_evidence["dynamic"]
    assert dynamic["status"] == "CLEAR"
    assert dynamic["checked_actor_ids"] == ["557"]
    assert dynamic["evidence_digest"] == scene_input[
        "dynamic_attribution_evidence_digest"
    ]
    assert dynamic["frame_provenance_status"] == "VALID"
    assert dynamic["min_clearance_m"] > 2.0
    assert dynamic["aabb_only_overlap_actor_ids"] == []

    # Counterfactual bay-11 candidate: the real actor 557 footprint lies inside
    # the registered bay-11 polygon, so occupancy must be OCCUPIED and the
    # candidate must never be selected.
    bay11 = _bay11_candidate(
        snapshot_id=constraints.snapshot_id,
        model_id=constraints.model_id,
        level_id=constraints.candidates[0].level_id,
    )
    new_candidates = constraints.candidates + (bay11,)
    counterfactual_constraints = replace(
        constraints,
        candidates=new_candidates,
        candidate_status_counts={
            status: sum(
                1 for item in new_candidates if item.candidate_status == status
            )
            for status in ("DISCOVERED", "PARTIAL", "UNKNOWN", "REJECTED")
        },
    )
    ctg = CandidateTaskGrounding(
        constraint_candidate_key=bay11.constraint_candidate_key,
        original_candidate_id=bay11.original_candidate_id,
        level_id=bay11.level_id,
        candidate_status=bay11.candidate_status,
        eligibility=ELIGIBLE_FOR_VERIFICATION,
        occupancy_status=STATE_UNKNOWN,
        tested_query_status=STATE_UNKNOWN,
        coverage_status="FULL",
        conflict=False,
        floor_match=None,
        side_match=True,
        vehicle_size_match=True,
        entry_side_match=None,
        runtime_association_status=None,
        reasons=(),
    )
    counterfactual_task = replace(
        task, candidate_grounding=task.candidate_grounding + (ctg,)
    )
    counterfactual_mappings = mappings + (
        _mapping(
            bay11.constraint_candidate_key, "bay11", BAY11_SLOT
        ),
    )
    cf = ground_targets(
        counterfactual_task,
        counterfactual_constraints,
        runtime,
        identity_mappings=counterfactual_mappings,
        occupancy_evidence=evidence,
        identity_observations=identities,
        current_frame=current_frame,
        min_views=2,
        dynamic_obstacle_constraint=constraint,
    )
    bay11_item = cf.candidate(bay11.constraint_candidate_key)
    assert bay11_item.occupancy_status == OCCUPANCY_OCCUPIED
    assert bay11_item.target_qualified is False
    assert "DYNAMIC_ACTOR_OCCUPIES_TARGET:557" in bay11_item.blocking_reasons
    bay11_dynamic = bay11_item.occupancy_evidence["dynamic"]
    assert bay11_dynamic["status"] == OCCUPANCY_OCCUPIED
    assert bay11_dynamic["matched_actor_ids"] == ["557"]
    assert bay11_dynamic["actor_checks"][0]["footprint_overlap"] is True
    assert "actor:557" in bay11_dynamic["evidence_ids"]
    assert cf.selected_bay_id != "bay11"
