"""Tests for AB-03-02-02 runtime scene association.

The tests cover the fail-closed gates directly: clear, occupied, unknown,
outside coverage, sticky conflicts, identity/world mismatch, floor evidence,
frame mismatch, ego unavailability and multi-candidate independence.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.north_corridor_inventory import Rotation, Vec3
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.runtime_occupancy import ObservationView, RuntimeOccupancySnapshot
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    ASSOCIATION_EGO_UNAVAILABLE,
    ASSOCIATION_IDENTITY_MISMATCH,
    ASSOCIATION_TEMPORAL_MISMATCH,
    COVERAGE_FULL,
    COVERAGE_OUTSIDE,
    FLOOR_ASSOCIATED,
    FLOOR_MISMATCH,
    FLOOR_STATIC_ONLY,
    FLOOR_EVIDENCE_AVAILABLE,
    FORBIDDEN_RUNTIME_OCCUPANCY_STATUSES,
    OccupancyCaptureClock,
    RuntimeFloorEvidence,
    RuntimeSceneState,
    STATE_CLEAR_AT_TESTED_QUERY,
    STATE_OCCUPIED,
    STATE_OUTSIDE,
    STATE_UNKNOWN,
    associate_runtime_scene_state,
    load_runtime_scene_state,
)
from vln.carla.scene_constraints import (
    ENTRY_FEASIBILITY_NOT_EVALUATED,
    TARGET_BINDING_NOT_BOUND,
    CandidateConstraint,
    SceneConstraintSet,
)
from vln.carla.scene_geometry import FloorLevelCandidate
from vln.carla.scene_snapshot import (
    COORDINATE_FRAME,
    UNITS,
    CollectionStatus,
    EgoState,
    GeometryEvidence,
    OccupancyEvidence,
    RoadTopology,
    SceneSnapshot,
    load_scene_snapshot,
)

TS = "2026-01-01T00:00:00+00:00"
MAP = "TestMap"
ENDPOINT = "127.0.0.1:2000"
STATIC_SNAPSHOT = "snap-static-00"
RUNTIME_SNAPSHOT = "snap-runtime-02"
RUNTIME_SCENE_ID = f"{MAP}:{RUNTIME_SNAPSHOT}"
MODEL_ID = "scene-geometry-snap-static-00"

REAL_CONSTRAINTS = (
    Path(__file__).resolve().parents[2]
    / "docs"
    / "evidence"
    / "ab-03-02-01"
    / "run-01"
    / "scene_constraints.json"
)
REAL_SNAPSHOT = (
    Path(__file__).resolve().parents[2]
    / "docs"
    / "evidence"
    / "ab-03-01-01"
    / "run-01"
    / "scene_snapshot.json"
)


def _candidate(
    key: str,
    candidate_id: str,
    center=(0.0, 0.0, 0.0),
    heading=0.0,
    level="L1",
    status="DISCOVERED",
):
    half_length, half_width = 2.5, 1.2
    x, y = center[0], center[1]
    c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    corners = tuple(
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
    return CandidateConstraint(
        constraint_candidate_key=key,
        original_candidate_id=candidate_id,
        level_id=level,
        candidate_status=status,
        center_world_m=center,
        heading_deg=heading,
        length_m=2.0 * half_length,
        width_m=2.0 * half_width,
        polygon_xy_m=corners,
        supported_sides=(),
        supported_side_count=0,
        physical_support_count=0,
        open_side=None,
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


def _constraint_set(candidates, *, map_name=MAP):
    floor = FloorLevelCandidate(
        level_id="L1",
        z_m=0.0,
        support_object_count=4,
        support_area_m2=100.0,
        bounds_m=(-20.0, 20.0, -20.0, 20.0),
        level_status="DOMINANT",
        evidence=("test fixture",),
        limitations=(),
    )
    return SceneConstraintSet(
        schema_version="1",
        scene_id=f"{map_name}:{STATIC_SNAPSHOT}",
        snapshot_id=STATIC_SNAPSHOT,
        model_id=MODEL_ID,
        model_status="PARTIAL",
        timestamp_utc=TS,
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        world_identity={"map_name": map_name, "carla_endpoint": ENDPOINT},
        floor_levels=(floor,),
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
        extraction_reasons=("test fixture",),
        source_provenance={},
        limitations=(),
    )


def _ego_state(available=True, frame=10, x=1.0, y=2.0, z=0.0, yaw=0.0):
    if not available:
        return EgoState(
            available=False,
            actor_id=None,
            role_name="",
            type_id="",
            world_location=None,
            world_rotation=None,
            linear_velocity=None,
            angular_velocity=None,
            acceleration=None,
            speed_mps=None,
            bounding_box=None,
            bounding_box_status="UNKNOWN",
            ground_footprint=(),
            length_m=None,
            width_m=None,
            height_m=None,
            waypoint=None,
            lane_samples=(),
            frame=frame,
            captured_at_utc=TS,
            source="test:no-ego",
            errors=("no live ego",),
        )
    return EgoState(
        available=True,
        actor_id=7,
        role_name="vln_ego_test",
        type_id="vehicle.test",
        world_location=Vec3(x, y, z),
        world_rotation=Rotation(yaw_deg=yaw),
        linear_velocity=Vec3(0.0, 0.0, 0.0),
        angular_velocity=Vec3(0.0, 0.0, 0.0),
        acceleration=Vec3(0.0, 0.0, 0.0),
        speed_mps=0.0,
        bounding_box=None,
        bounding_box_status="UNKNOWN",
        ground_footprint=(),
        length_m=5.0,
        width_m=1.9,
        height_m=1.4,
        waypoint=None,
        lane_samples=(),
        frame=frame,
        captured_at_utc=TS,
        source="test:live-ego",
    )


def _snapshot(*, ego=None, frame=10, map_name=MAP):
    ego_state = ego or _ego_state(frame=frame)
    return SceneSnapshot(
        snapshot_id=RUNTIME_SNAPSHOT,
        timestamp_utc=TS,
        world_identity={
            "map_name": map_name,
            "carla_endpoint": ENDPOINT,
            "frame_start": frame,
            "frame_end": frame,
        },
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        ego_state=ego_state,
        actors=(),
        dynamic_obstacles=(),
        static_obstacles=(),
        road_topology=RoadTopology(
            map_name=map_name,
            map_available=True,
            projection_lane_type=None,
            topology_segment_count=0,
            ego_waypoint=None,
            ego_lane_samples=(),
            adjacent_lanes=(),
            drivable_area_status="TOPOLOGY_ONLY_NOT_VERIFIED",
            limitations=(),
            errors=(),
            captured_at_utc=TS,
            frame=frame,
        ),
        geometry_evidence=GeometryEvidence(
            available=True,
            environment_objects_total=0,
            environment_objects_selected=0,
            level_bounding_box_count=None,
            actor_world_box_count=0,
            region=None,
            sources=("test",),
            errors=(),
            limitations=(),
        ),
        occupancy_evidence=OccupancyEvidence(
            status="UNKNOWN",
            decision=None,
            reason="test",
            sources=(),
            limitations=(),
        ),
        collection_status=CollectionStatus(
            overall="PARTIAL" if ego_state.available else "INCOMPLETE",
            ego="COMPLETE" if ego_state.available else "UNAVAILABLE",
            actors="COMPLETE",
            static_objects="COMPLETE",
            road_topology="COMPLETE",
            geometry="COMPLETE",
            occupancy="UNKNOWN",
            frame_start=frame,
            frame_end=frame,
            captured_at_utc=TS,
            errors=(),
            warnings=(),
        ),
        source_provenance={"read_only": True},
    )


def _grid(statuses=None, *, nx=11, ny=11, origin=-5.0, step=1.0):
    values = statuses or (STATUS_CLEAR,) * (nx * ny)
    assert len(values) == nx * ny
    return CellGrid(
        origin_x=origin,
        origin_y=origin,
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(values),
    )


def _occupancy(
    grid=None,
    *,
    merge_notes=(),
    scene_id=RUNTIME_SCENE_ID,
    view_bounds=(-5.5, 5.5, -5.5, 5.5),
):
    return RuntimeOccupancySnapshot(
        scene_id=scene_id,
        cells=grid or _grid(),
        views=(
            ObservationView(
                observation_id="obs-01",
                source="test:read-only-capture",
                timestamp_utc=TS,
                coverage_bounds_m=view_bounds,
                cell_count=(grid or _grid()).nx * (grid or _grid()).ny,
            ),
        ),
        captured_at_utc=TS,
        source_run_id="run-01",
        merge_notes=tuple(merge_notes),
    )


def _clock(frame_before=10, frame_after=10):
    return OccupancyCaptureClock(
        frame_before=frame_before,
        frame_after=frame_after,
        captured_at_utc=TS,
        source="test:world.get_snapshot().frame",
    )


def _floor(level_id="L1", z=0.0):
    return RuntimeFloorEvidence(
        status=FLOOR_EVIDENCE_AVAILABLE,
        level_id=level_id,
        z_m=z,
        source="test:independent floor measurement",
        independent_of_candidate_geometry=True,
    )


def _associate(
    *,
    candidates=None,
    grid=None,
    snapshot=None,
    occupancy=None,
    clock=None,
    floor=_floor(),
    footprint=None,
    **kwargs,
):
    candidates = candidates or [_candidate("key-a", "cand:a")]
    constraints = _constraint_set(candidates)
    return associate_runtime_scene_state(
        constraints,
        snapshot or _snapshot(),
        occupancy or _occupancy(grid),
        footprint=footprint or Footprint(2.5, 1.2, 0.0),
        capture_clock=clock or _clock(),
        runtime_scene_id=RUNTIME_SCENE_ID,
        runtime_floor_evidence=floor,
        capture_plane_z_m=0.0,
        capture_plane_source="test:measured floor plane",
        **kwargs,
    )


def _single(state):
    assert len(state.candidate_associations) == 1
    return state.candidate_associations[0]


# --------------------------------------------------------------------------- #
# Normal association and clear
# --------------------------------------------------------------------------- #


def test_normal_association_and_tested_query_clear():
    state = _associate()
    assert state.association_status == ASSOCIATION_ASSOCIATED
    assert state.is_valid_runtime_state is True
    assert state.identity_association.status == ASSOCIATION_ASSOCIATED
    assert (
        state.identity_association.snapshot_relationship
        == "DISTINCT_RUNTIME_SNAPSHOT"
    )
    assert state.temporal_association.status == ASSOCIATION_ASSOCIATED
    result = _single(state)
    assert result.coverage_status == COVERAGE_FULL
    assert result.intersected_cell_count == result.clear_cell_count
    assert result.tested_query_status == STATE_CLEAR_AT_TESTED_QUERY
    assert result.occupancy_status == STATE_CLEAR_AT_TESTED_QUERY
    assert result.trusted_clear is True
    assert result.candidate_floor_association == FLOOR_ASSOCIATED
    assert result.association_issues == ()


def test_observation_view_coverage_is_not_used_as_proof():
    # The view declares a tiny coverage; the actual cell grid is authoritative.
    state = _associate(occupancy=_occupancy(view_bounds=(-0.1, 0.1, -0.1, 0.1)))
    assert _single(state).occupancy_status == STATE_CLEAR_AT_TESTED_QUERY


def test_occupied_is_never_downgraded_to_clear():
    statuses = [STATUS_CLEAR] * (11 * 11)
    statuses[5 * 11 + 5] = STATUS_KNOWN
    state = _associate(grid=_grid(statuses))
    result = _single(state)
    assert result.tested_query_status == STATE_OCCUPIED
    assert result.occupancy_status == STATE_OCCUPIED
    assert result.trusted_clear is False
    assert result.known_obstacle_cell_count == 1


def test_unknown_cells_stay_unknown():
    statuses = [STATUS_CLEAR] * (11 * 11)
    statuses[5 * 11 + 5] = STATUS_UNKNOWN
    state = _associate(grid=_grid(statuses))
    result = _single(state)
    assert result.tested_query_status == STATE_UNKNOWN
    assert result.occupancy_status == STATE_UNKNOWN
    assert result.unknown_cell_count >= 1
    assert result.trusted_clear is False


def test_outside_coverage_is_not_clear():
    candidate = _candidate("key-a", "cand:a", center=(100.0, 100.0, 0.0))
    state = _associate(candidates=[candidate])
    result = _single(state)
    assert result.coverage_status == COVERAGE_OUTSIDE
    assert result.intersected_cell_count == 0
    assert result.tested_query_status == STATE_OUTSIDE
    assert result.occupancy_status == STATE_OUTSIDE
    assert result.trusted_clear is False


def test_partially_outside_footprint_is_conservatively_outside():
    # The footprint overlaps the captured grid but its bbox overhangs the
    # coverage edge; the shared intersected_cells helper fails closed.
    candidate = _candidate("key-a", "cand:a", center=(5.0, 0.0, 0.0))
    state = _associate(candidates=[candidate])
    result = _single(state)
    assert result.coverage_status == COVERAGE_OUTSIDE
    assert result.occupancy_status == STATE_OUTSIDE
    assert result.trusted_clear is False


# --------------------------------------------------------------------------- #
# Conflict, identity, temporal, floor and ego gates
# --------------------------------------------------------------------------- #


def test_sticky_conflict_cell_blocks_clear():
    state = _associate(
        occupancy=_occupancy(merge_notes=("conflicting_duplicate:x5_y5",))
    )
    result = _single(state)
    assert result.tested_query_status == STATE_CLEAR_AT_TESTED_QUERY
    assert result.occupancy_status == STATE_UNKNOWN
    assert result.conflict_cell_ids == ("x5_y5",)
    assert "CONFLICT_CELL_INTERSECTED" in result.association_issues
    assert result.trusted_clear is False


def test_world_identity_mismatch_blocks_trusted_clear():
    state = _associate(snapshot=_snapshot(map_name="OtherMap"))
    assert state.identity_association.status == ASSOCIATION_IDENTITY_MISMATCH
    assert state.is_valid_runtime_state is False
    result = _single(state)
    assert result.tested_query_status == STATE_CLEAR_AT_TESTED_QUERY
    assert result.occupancy_status == STATE_UNKNOWN
    assert result.trusted_clear is False


def test_occupancy_scene_source_mismatch_blocks_trusted_clear():
    state = _associate(occupancy=_occupancy(scene_id="OtherMap:other-snapshot"))
    assert state.identity_association.runtime_scene_id_match is False
    assert state.is_valid_runtime_state is False
    assert _single(state).occupancy_status == STATE_UNKNOWN


def test_frame_advance_during_capture_is_temporal_mismatch():
    state = _associate(clock=_clock(10, 11))
    assert state.temporal_association.status == ASSOCIATION_TEMPORAL_MISMATCH
    assert state.is_valid_runtime_state is False
    assert _single(state).occupancy_status == STATE_UNKNOWN


def test_ego_and_occupancy_frame_mismatch_is_temporal_mismatch():
    state = _associate(snapshot=_snapshot(ego=_ego_state(frame=9)))
    assert state.temporal_association.status == ASSOCIATION_TEMPORAL_MISMATCH
    assert _single(state).occupancy_status == STATE_UNKNOWN


def test_missing_capture_frame_is_unknown():
    state = _associate(clock=_clock(None, None))
    assert state.temporal_association.status == "UNKNOWN"
    assert state.is_valid_runtime_state is False


def test_floor_evidence_unknown_is_static_only_and_not_trusted():
    state = _associate(floor=None)
    result = _single(state)
    assert result.candidate_floor_association == FLOOR_STATIC_ONLY
    assert result.tested_query_status == STATE_CLEAR_AT_TESTED_QUERY
    assert result.occupancy_status == STATE_UNKNOWN
    assert result.trusted_clear is False


def test_floor_level_mismatch_blocks_trusted_clear():
    state = _associate(floor=_floor("L2", 3.0))
    result = _single(state)
    assert result.candidate_floor_association == FLOOR_MISMATCH
    assert result.occupancy_status == STATE_UNKNOWN


def test_ego_unavailable_is_explicit_and_creates_no_start():
    state = _associate(snapshot=_snapshot(ego=_ego_state(available=False)))
    assert state.association_status == ASSOCIATION_EGO_UNAVAILABLE
    assert state.temporal_association.status == ASSOCIATION_EGO_UNAVAILABLE
    assert state.ego.available is False
    assert state.ego.planner_start_created is False
    assert state.is_valid_runtime_state is False
    result = _single(state)
    assert result.tested_query_status == STATE_CLEAR_AT_TESTED_QUERY
    assert result.occupancy_status == STATE_UNKNOWN
    assert "EGO_UNAVAILABLE" in result.association_issues


def test_ego_in_dynamic_actors_is_preserved_and_blocks_clear():
    state = _associate(dynamic_actor_ids=(7, "12"))
    assert state.provenance["ego_in_dynamic_actors"] is True
    result = _single(state)
    assert result.occupancy_status == STATE_UNKNOWN
    assert "EGO_IN_OCCUPANCY_DYNAMIC_ACTORS" in result.association_issues


# --------------------------------------------------------------------------- #
# Identity preservation, independence and serialization
# --------------------------------------------------------------------------- #


def test_candidate_identity_and_geometry_are_preserved():
    candidate = _candidate("key-a", "cand:a", center=(0.5, -0.25, 0.0), heading=30.0)
    constraints = _constraint_set([candidate])
    state = associate_runtime_scene_state(
        constraints,
        _snapshot(),
        _occupancy(),
        footprint=Footprint(2.5, 1.2, 0.0),
        capture_clock=_clock(),
        runtime_scene_id=RUNTIME_SCENE_ID,
        runtime_floor_evidence=_floor(),
        capture_plane_z_m=0.0,
        capture_plane_source="test",
    )
    result = _single(state)
    assert result.constraint_candidate_key == candidate.constraint_candidate_key
    assert result.original_candidate_id == candidate.original_candidate_id
    assert result.query_center_world_m == candidate.center_world_m
    assert result.query_yaw_deg == candidate.heading_deg
    assert state.candidate_by_key("key-a") is result


def test_multiple_candidates_are_independent():
    clear_candidate = _candidate(
        "key-clear", "cand:clear", center=(-2.0, 0.0, 0.0)
    )
    occupied_candidate = _candidate(
        "key-occupied", "cand:occupied", center=(2.0, 0.0, 0.0)
    )
    statuses = [STATUS_CLEAR] * (11 * 11)
    statuses[5 * 11 + 7] = STATUS_KNOWN  # cell near (2, 0)
    state = _associate(
        candidates=[clear_candidate, occupied_candidate],
        grid=_grid(statuses),
    )
    assert [item.constraint_candidate_key for item in state.candidate_associations] == [
        "key-clear",
        "key-occupied",
    ]
    assert state.candidate_by_key("key-clear").occupancy_status == (
        STATE_CLEAR_AT_TESTED_QUERY
    )
    assert state.candidate_by_key("key-occupied").occupancy_status == STATE_OCCUPIED


def test_state_round_trips_through_metadata(tmp_path):
    state = _associate()
    path = state.save(tmp_path / "runtime_scene_state.json")
    loaded = load_runtime_scene_state(path)
    assert loaded.to_metadata() == state.to_metadata()


def test_metadata_never_claims_vacancy():
    payload = json.dumps(_associate().to_metadata())
    for forbidden in FORBIDDEN_RUNTIME_OCCUPANCY_STATUSES:
        assert f'"{forbidden}"' not in payload
    assert "vacant_supported" not in payload


# --------------------------------------------------------------------------- #
# Real captured evidence (offline)
# --------------------------------------------------------------------------- #


@pytest.mark.skipif(
    not (REAL_CONSTRAINTS.is_file() and REAL_SNAPSHOT.is_file()),
    reason="AB-03-01-01/AB-03-02-01 evidence not present",
)
def test_real_capture_without_ego_is_ego_unavailable():
    constraints = SceneConstraintSet.from_metadata(
        json.loads(REAL_CONSTRAINTS.read_text(encoding="utf-8"))
    )
    snapshot = load_scene_snapshot(REAL_SNAPSHOT)
    candidate = constraints.effective_candidates()[0]
    cx, cy, _cz = candidate.center_world_m
    grid = CellGrid(
        origin_x=cx - 10.0,
        origin_y=cy - 10.0,
        step_m=0.5,
        nx=41,
        ny=41,
        statuses=(STATUS_CLEAR,) * (41 * 41),
    )
    bounds = grid.coverage_bounds
    occupancy = _occupancy(
        grid,
        scene_id=constraints.scene_id,
        view_bounds=bounds,
    )
    state = associate_runtime_scene_state(
        constraints,
        snapshot,
        occupancy,
        footprint=Footprint(candidate.length_m / 2.0, candidate.width_m / 2.0, 0.0),
        capture_clock=_clock(0, 0),
        runtime_scene_id=constraints.scene_id,
        candidate_keys=(candidate.constraint_candidate_key,),
        capture_plane_z_m=0.0,
        capture_plane_source="test:real static floor plane",
    )
    assert snapshot.ego_state.available is False
    assert state.association_status == ASSOCIATION_EGO_UNAVAILABLE
    assert state.is_valid_runtime_state is False
    result = _single(state)
    assert result.constraint_candidate_key == candidate.constraint_candidate_key
    assert result.tested_query_status == STATE_CLEAR_AT_TESTED_QUERY
    assert result.occupancy_status == STATE_UNKNOWN
    assert result.trusted_clear is False
