"""Offline tests for AB-03-02-01 scene constraint extraction.

Synthetic models are built through the real AB-03-01-02 reconstruction path; a
real run-01 test is skipped when the evidence file is absent.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.north_corridor_inventory import OrientedBox, Rotation, Vec3
from vln.carla.scene_constraints import (
    ENTRY_FEASIBILITY_NOT_EVALUATED,
    EXTRACTION_COMPLETE,
    EXTRACTION_INCOMPLETE,
    EXTRACTION_PARTIAL,
    FORBIDDEN_OCCUPANCY_STATUSES,
    OCCUPANCY_UNKNOWN,
    TARGET_BINDING_NOT_BOUND,
    SceneConstraintSet,
    extract_scene_constraints,
    load_scene_constraints,
)
from vln.carla.scene_geometry import (
    CANDIDATE_DISCOVERED,
    CANDIDATE_PARTIAL,
    CANDIDATE_REJECTED,
    DiscoveryConfig,
    load_scene_geometry,
    reconstruct_scene_geometry,
    to_unknown_obstacles,
)
from vln.carla.scene_snapshot import (
    COORDINATE_FRAME,
    UNITS,
    CollectionStatus,
    EgoState,
    GeometryEvidence,
    OccupancyEvidence,
    RoadTopology,
    SceneSnapshot,
    StaticObstacle,
    ground_footprint_polygon,
    load_scene_snapshot,
)

TS = "2026-01-01T00:00:00+00:00"
REAL_MODEL = (
    Path(__file__).resolve().parents[2]
    / "docs"
    / "evidence"
    / "ab-03-01-02"
    / "run-01"
    / "scene_geometry_model.json"
)
REAL_SNAPSHOT = (
    Path(__file__).resolve().parents[2]
    / "docs"
    / "evidence"
    / "ab-03-01-01"
    / "run-01"
    / "scene_snapshot.json"
)


def _box(center, half, rotation=None):
    return OrientedBox(
        center=Vec3(*center),
        half_extent=Vec3(*half),
        rotation=rotation or Rotation(),
    )


def _static(object_id, box, kind="STATIC_PROP", status="COMPLETE"):
    return StaticObstacle(
        object_id=object_id,
        name=f"obj_{object_id}",
        object_type="Static",
        kind=kind,
        source_api="test",
        status=status,
        transform_location=box.center,
        transform_rotation=box.rotation,
        world_box=box,
        ground_footprint=ground_footprint_polygon(box),
        frame=0,
        captured_at_utc=TS,
        errors=(),
    )


def _static_unknown(object_id, location):
    return StaticObstacle(
        object_id=object_id,
        name=f"obj_{object_id}",
        object_type=None,
        kind="UNKNOWN",
        source_api="test",
        status="UNKNOWN",
        transform_location=Vec3(*location),
        transform_rotation=Rotation(),
        world_box=None,
        ground_footprint=(),
        frame=0,
        captured_at_utc=TS,
        errors=("geometry unavailable",),
    )


def _ego_state(available=False, x=2.5, y=1.0, z=5.8, yaw=0.0):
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
            frame=0,
            captured_at_utc=TS,
            source="test",
            errors=(),
        )
    box = _box((x, y, z + 0.7), (2.5, 0.94, 0.7), Rotation(yaw_deg=yaw))
    return EgoState(
        available=True,
        actor_id=1,
        role_name="vln_ego_test",
        type_id="vehicle.test",
        world_location=Vec3(x, y, z),
        world_rotation=Rotation(yaw_deg=yaw),
        linear_velocity=Vec3(0.0, 0.0, 0.0),
        angular_velocity=Vec3(0.0, 0.0, 0.0),
        acceleration=Vec3(0.0, 0.0, 0.0),
        speed_mps=0.0,
        bounding_box=box,
        bounding_box_status="COMPLETE",
        ground_footprint=ground_footprint_polygon(box),
        length_m=5.0,
        width_m=1.88,
        height_m=1.4,
        waypoint=None,
        lane_samples=(),
        frame=0,
        captured_at_utc=TS,
        source="test",
    )


def _snapshot(statics, *, ego=None, snapshot_id="snap-test-01", map_name="TestMap"):
    ego_state = ego or _ego_state(False)
    road = RoadTopology(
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
        frame=0,
    )
    geometry = GeometryEvidence(
        available=True,
        environment_objects_total=len(statics),
        environment_objects_selected=len(statics),
        level_bounding_box_count=None,
        actor_world_box_count=0,
        region=None,
        sources=("test",),
        errors=(),
        limitations=(),
    )
    occupancy = OccupancyEvidence(
        status="UNKNOWN", decision=None, reason="test", sources=(), limitations=()
    )
    status = CollectionStatus(
        overall="PARTIAL",
        ego="COMPLETE" if ego_state.available else "UNAVAILABLE",
        actors="COMPLETE",
        static_objects="COMPLETE",
        road_topology="COMPLETE" if ego_state.available else "PARTIAL",
        geometry="COMPLETE",
        occupancy="UNKNOWN",
        frame_start=0,
        frame_end=0,
        captured_at_utc=TS,
        errors=(),
        warnings=(),
    )
    return SceneSnapshot(
        snapshot_id=snapshot_id,
        timestamp_utc=TS,
        world_identity={"map_name": map_name},
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        ego_state=ego_state,
        actors=(),
        dynamic_obstacles=(),
        static_obstacles=tuple(statics),
        road_topology=road,
        geometry_evidence=geometry,
        occupancy_evidence=occupancy,
        collection_status=status,
        source_provenance={"read_only": True},
    )


def _bay_scene():
    ground = _static("ground", _box((3.0, 3.0, 5.8), (7.0, 7.5, 0.05)))
    back = _static("back_wall", _box((2.5, -0.8, 6.9), (3.0, 0.1, 1.1)))
    left = _static("left_wall", _box((-0.7, 1.0, 6.9), (0.1, 3.0, 1.1)))
    right = _static("right_wall", _box((5.9, 1.0, 6.9), (0.1, 3.0, 1.1)))
    return [ground, back, left, right]


def _ground_only():
    return [_static("ground", _box((3.0, 3.0, 5.8), (7.0, 7.5, 0.05)))]


def _wall_only():
    return [_static("wall", _box((0.0, 0.0, 6.9), (3.0, 0.1, 1.1)))]


def _multi_level_scene():
    ground_a = _static("ground_a", _box((0.0, 3.0, 5.8), (5.0, 7.5, 0.05)))
    ground_b = _static("ground_b", _box((8.0, 3.0, 5.8), (5.0, 7.5, 0.05)))
    upper = _static("upper_ground", _box((3.0, 3.0, 9.0), (8.0, 8.0, 0.05)))
    wall = _static("wall_low", _box((2.5, -0.8, 6.9), (3.0, 0.1, 1.1)))
    return [ground_a, ground_b, upper, wall]


def _config(**overrides):
    values = dict(
        min_floor_support_objects=1,
        min_floor_area_m2=10.0,
        max_floor_levels=3,
        center_step_cells=1,
        max_candidates=80,
        max_regions_per_level=20,
    )
    values.update(overrides)
    return DiscoveryConfig(**values)


def _model(statics, *, ego=None, snapshot_id="snap-test-01", config=None):
    snapshot = _snapshot(statics, ego=ego, snapshot_id=snapshot_id)
    return reconstruct_scene_geometry(snapshot, config=config or _config())


def _walk_status_values(value, path="root"):
    found = []
    if isinstance(value, dict):
        for key, item in value.items():
            if (
                isinstance(key, str)
                and (key == "status" or key.endswith("_status"))
                and isinstance(item, str)
            ):
                found.append((f"{path}.{key}", item))
            found.extend(_walk_status_values(item, f"{path}.{key}"))
    elif isinstance(value, list):
        for index, item in enumerate(value):
            found.extend(_walk_status_values(item, f"{path}[{index}]"))
    return found


def _expected_obstacle_ids(model):
    ego_ids = {
        item.geometry_id for item in model.objects if item.source_kind == "EGO"
    }
    return {
        item.object_id
        for item in to_unknown_obstacles(model)
        if item.object_id not in ego_ids
    }


# --------------------------------------------------------------------------- #
# Full extraction and semantics
# --------------------------------------------------------------------------- #


def test_full_model_constraint_extraction():
    # Ego is on the same floor but away from the bay so it neither blocks the
    # candidate nor changes its level association.
    model = _model(_bay_scene(), ego=_ego_state(True, x=10.0, y=8.0, z=5.8))
    constraints = extract_scene_constraints(model)
    assert constraints.snapshot_id == model.snapshot_id
    assert constraints.model_id == model.model_id
    assert constraints.model_status == model.model_status
    assert constraints.extraction_status == EXTRACTION_COMPLETE
    assert constraints.candidate_count == len(model.candidates)
    assert constraints.candidate_status_counts == {
        CANDIDATE_DISCOVERED: sum(
            1 for item in model.candidates if item.status == CANDIDATE_DISCOVERED
        ),
        CANDIDATE_PARTIAL: sum(
            1 for item in model.candidates if item.status == CANDIDATE_PARTIAL
        ),
        "UNKNOWN": sum(1 for item in model.candidates if item.status == "UNKNOWN"),
        CANDIDATE_REJECTED: sum(
            1 for item in model.candidates if item.status == CANDIDATE_REJECTED
        ),
    }
    assert constraints.effective_candidate_count == sum(
        1
        for item in constraints.candidates
        if item.candidate_status == CANDIDATE_DISCOVERED
    )
    assert constraints.floor_levels
    assert constraints.static_obstacles
    assert constraints.relation_summary["total"] == len(model.relations)
    assert constraints.scene_bounds_summary["scene_object_count"] == len(
        [item for item in model.objects if item.has_geometry]
    )


def test_multi_level_and_ego_association():
    model = _model(_multi_level_scene(), ego=_ego_state(True, x=0.0, y=3.0, z=5.8))
    constraints = extract_scene_constraints(model)
    assert len(constraints.floor_levels) >= 2
    assert constraints.dominant_level_id is not None
    assert constraints.ego_level_association == "ASSOCIATED"
    assert constraints.ego_level_id is not None
    level_ids = {item.level_id for item in constraints.floor_levels}
    assert constraints.ego_level_id in level_ids
    for candidate in constraints.candidates:
        assert candidate.level_id in level_ids


def test_candidate_statuses_are_preserved_and_not_promoted():
    if not REAL_MODEL.is_file():
        pytest.skip("real run-01 model is absent")
    model = load_scene_geometry(REAL_MODEL)
    constraints = extract_scene_constraints(model)
    expected = {
        status: sum(1 for item in model.candidates if item.status == status)
        for status in (
            CANDIDATE_DISCOVERED,
            CANDIDATE_PARTIAL,
            "UNKNOWN",
            CANDIDATE_REJECTED,
        )
    }
    assert constraints.candidate_status_counts == expected
    for item in constraints.candidates:
        assert item.candidate_status == next(
            candidate.status
            for candidate in model.candidates
            if candidate.candidate_id == item.original_candidate_id
        )
        assert item.occupancy_status == OCCUPANCY_UNKNOWN
        assert item.target_binding_status == TARGET_BINDING_NOT_BOUND
        assert item.entry_feasibility_status == ENTRY_FEASIBILITY_NOT_EVALUATED
        assert item.is_executable_maneuver is False
        assert item.is_effective_constraint_candidate == (
            item.candidate_status == CANDIDATE_DISCOVERED
        )


def test_approach_fields_are_preserved_and_not_executable():
    model = _model(_bay_scene())
    constraints = extract_scene_constraints(model)
    source = next(
        item
        for item in constraints.candidates
        if item.candidate_status == CANDIDATE_DISCOVERED
        and item.approach is not None
    )
    original = next(
        item
        for item in model.candidates
        if item.candidate_id == source.original_candidate_id
    )
    assert original.approach is not None
    assert source.approach.side == original.approach.side
    assert source.approach.approach_status == original.approach.status
    assert source.approach.polygon_xy_m == original.approach.polygon_xy_m
    assert source.approach.depth_m == pytest.approx(original.approach.depth_m)
    assert source.approach.width_m == pytest.approx(original.approach.width_m)
    assert source.approach.clear_depth_m == pytest.approx(
        original.approach.clear_depth_m
    )
    assert source.approach.is_executable_corridor is False
    assert "not a verified executable corridor" in source.approach.semantic_note


def test_obstacle_semantics_are_preserved():
    model = _model(_bay_scene())
    constraints = extract_scene_constraints(model)
    expected_ids = _expected_obstacle_ids(model)
    actual_ids = {
        item.obstacle_id
        for item in tuple(constraints.static_obstacles)
        + tuple(constraints.dynamic_obstacles)
    }
    assert actual_ids == expected_ids
    model_ids = {item.geometry_id for item in model.objects}
    for item in tuple(constraints.static_obstacles) + tuple(
        constraints.dynamic_obstacles
    ):
        assert item.obstacle_status == "UNKNOWN_OBSTACLE"
        assert item.occupancy_status == OCCUPANCY_UNKNOWN
        assert item.ray_confirmed is False
        assert item.source_geometry_id in model_ids
        assert item.source_kind != "EGO"
    assert constraints.geometry_complete_obstacle_count == constraints.obstacle_count


# --------------------------------------------------------------------------- #
# Identity and failure modes
# --------------------------------------------------------------------------- #


def test_candidate_identity_repeatable_and_isolated():
    model = _model(_bay_scene())
    first = extract_scene_constraints(model)
    second = extract_scene_constraints(model)
    assert [item.constraint_candidate_key for item in first.candidates] == [
        item.constraint_candidate_key for item in second.candidates
    ]
    only = {item.original_candidate_id: item for item in first.candidates}
    for key, item in only.items():
        assert model.snapshot_id in item.constraint_candidate_key
        assert model.model_id in item.constraint_candidate_key or (
            item.constraint_candidate_key.count(":") >= 4
        )
        assert key in item.constraint_candidate_key
        assert "bay_id" not in item.constraint_candidate_key
        assert "slot_node_id" not in item.constraint_candidate_key

    other_snapshot = _model(_bay_scene(), snapshot_id="snap-test-02")
    other = extract_scene_constraints(other_snapshot)
    other_ids = {item.original_candidate_id for item in other.candidates}
    common = set(only) & other_ids
    assert common
    for candidate_id in common:
        assert (
            only[candidate_id].constraint_candidate_key
            != next(
                item.constraint_candidate_key
                for item in other.candidates
                if item.original_candidate_id == candidate_id
            )
        )


def test_candidate_identity_isolated_across_model_configs():
    snapshot = _snapshot(_bay_scene())
    model_a = reconstruct_scene_geometry(snapshot, config=_config())
    model_b = reconstruct_scene_geometry(snapshot, config=_config(max_candidates=20))
    constraints_a = extract_scene_constraints(model_a)
    constraints_b = extract_scene_constraints(model_b)
    by_id_a = {
        item.original_candidate_id: item.constraint_candidate_key
        for item in constraints_a.candidates
    }
    by_id_b = {
        item.original_candidate_id: item.constraint_candidate_key
        for item in constraints_b.candidates
    }
    common = set(by_id_a) & set(by_id_b)
    assert common
    for candidate_id in common:
        assert by_id_a[candidate_id] != by_id_b[candidate_id]


def test_missing_data_empty_candidates_and_incomplete_model():
    empty = extract_scene_constraints(_model(_ground_only()))
    assert empty.candidates == ()
    assert empty.effective_candidate_count == 0
    assert empty.extraction_status == EXTRACTION_PARTIAL
    assert any("no geometric parking candidate" in item for item in empty.extraction_reasons)

    incomplete = extract_scene_constraints(_model(_wall_only()))
    assert incomplete.candidates == ()
    assert incomplete.floor_levels == ()
    assert incomplete.extraction_status == EXTRACTION_INCOMPLETE

    with_unknown = extract_scene_constraints(
        _model(_bay_scene() + [_static_unknown("unknown_near", (2.5, 1.0, 6.5))])
    )
    assert with_unknown.candidates
    assert any(
        item.candidate_status == CANDIDATE_PARTIAL
        for item in with_unknown.candidates
    )
    assert all(
        item.is_effective_constraint_candidate
        == (item.candidate_status == CANDIDATE_DISCOVERED)
        for item in with_unknown.candidates
    )


# --------------------------------------------------------------------------- #
# Serialization and non-claims
# --------------------------------------------------------------------------- #


def test_serialization_roundtrip(tmp_path: Path):
    model = _model(_bay_scene(), ego=_ego_state(True, x=10.0, y=8.0, z=5.8))
    constraints = extract_scene_constraints(model, source_model_path="<memory>")
    path = constraints.save(tmp_path / "constraints.json")
    loaded = load_scene_constraints(path)
    assert loaded.scene_id == constraints.scene_id
    assert loaded.snapshot_id == constraints.snapshot_id
    assert loaded.model_id == constraints.model_id
    assert loaded.extraction_status == constraints.extraction_status
    assert [item.constraint_candidate_key for item in loaded.candidates] == [
        item.constraint_candidate_key for item in constraints.candidates
    ]
    assert [item.obstacle_id for item in loaded.static_obstacles] == [
        item.obstacle_id for item in constraints.static_obstacles
    ]
    assert loaded.floor_levels == constraints.floor_levels
    assert loaded.to_metadata() == constraints.to_metadata()
    assert SceneConstraintSet.from_metadata(loaded.to_metadata()).to_metadata() == (
        loaded.to_metadata()
    )


def test_no_forbidden_occupancy_or_planner_claims():
    model = _model(_bay_scene(), ego=_ego_state(True, x=10.0, y=8.0, z=5.8))
    constraints = extract_scene_constraints(model)
    payload = constraints.to_metadata()
    for path, value in _walk_status_values(payload):
        assert value not in FORBIDDEN_OCCUPANCY_STATUSES, (path, value)
    text = json.dumps(payload, ensure_ascii=False)
    for token in (
        "alignment_target",
        "bay_geometry",
        "joint_parking_plan",
        "plan_joint_parking",
        "bay_id",
        "slot_node_id",
        "approach_node_id",
        "entry_node_id",
    ):
        assert token not in text
    assert payload["source_provenance"]["occupancy_assessed"] is False
    assert payload["source_provenance"]["target_binding_performed"] is False
    assert payload["source_provenance"]["entry_feasibility_evaluated"] is False
    assert payload["source_provenance"]["planner_plan_generated"] is False
    assert payload["source_provenance"]["production_bay_slot_identity_created"] is False
    for candidate in constraints.candidates:
        assert candidate.occupancy_status == OCCUPANCY_UNKNOWN
        assert candidate.target_binding_status == TARGET_BINDING_NOT_BOUND
        assert candidate.entry_feasibility_status == ENTRY_FEASIBILITY_NOT_EVALUATED
        assert candidate.is_executable_maneuver is False
        if candidate.approach is not None:
            assert candidate.approach.is_executable_corridor is False
    for region in payload["open_regions"]:
        assert region["status"] == "NO_STATIC_GEOMETRY_OBSERVED"
        assert region["status"] not in FORBIDDEN_OCCUPANCY_STATUSES


# --------------------------------------------------------------------------- #
# Real run-01
# --------------------------------------------------------------------------- #


@pytest.mark.skipif(not REAL_MODEL.is_file(), reason="AB-03-01-02 run-01 model is absent")
def test_real_run01_constraint_extraction_is_honest():
    model = load_scene_geometry(REAL_MODEL)
    constraints = extract_scene_constraints(
        model, source_model_path=str(REAL_MODEL)
    )
    assert constraints.snapshot_id == model.snapshot_id
    assert constraints.model_id == model.model_id
    assert constraints.candidate_count == len(model.candidates) == 250
    assert constraints.candidate_status_counts == {
        CANDIDATE_DISCOVERED: sum(
            1 for item in model.candidates if item.status == CANDIDATE_DISCOVERED
        ),
        CANDIDATE_PARTIAL: sum(
            1 for item in model.candidates if item.status == CANDIDATE_PARTIAL
        ),
        "UNKNOWN": sum(1 for item in model.candidates if item.status == "UNKNOWN"),
        CANDIDATE_REJECTED: sum(
            1 for item in model.candidates if item.status == CANDIDATE_REJECTED
        ),
    }
    expected_obstacle_ids = _expected_obstacle_ids(model)
    actual_obstacle_ids = {
        item.obstacle_id
        for item in tuple(constraints.static_obstacles)
        + tuple(constraints.dynamic_obstacles)
    }
    assert actual_obstacle_ids == expected_obstacle_ids
    assert len(expected_obstacle_ids) == 1637
    assert constraints.dynamic_obstacles == ()
    assert all(
        item.obstacle_status == "UNKNOWN_OBSTACLE"
        for item in constraints.static_obstacles
    )
    assert all(item.ray_confirmed is False for item in constraints.static_obstacles)
    assert len(constraints.floor_levels) == 3
    assert constraints.dominant_level_id == "L5.785"
    assert constraints.ego_level_association == "UNKNOWN"
    assert constraints.extraction_status == EXTRACTION_PARTIAL
    assert any(
        "source model status is PARTIAL" in item
        for item in constraints.extraction_reasons
    )
    assert any(
        "ego level association is UNKNOWN" in item
        for item in constraints.extraction_reasons
    )

    source_candidate = next(
        item for item in model.candidates if item.status == CANDIDATE_DISCOVERED
    )
    extracted = next(
        item
        for item in constraints.candidates
        if item.original_candidate_id == source_candidate.candidate_id
    )
    assert extracted.level_id == source_candidate.level_id
    assert extracted.center_world_m == pytest.approx(source_candidate.center_world_m)
    assert extracted.heading_deg == pytest.approx(source_candidate.heading_deg)
    assert extracted.length_m == pytest.approx(source_candidate.length_m)
    assert extracted.width_m == pytest.approx(source_candidate.width_m)
    assert extracted.polygon_xy_m == source_candidate.polygon_xy_m
    assert extracted.supported_side_count == source_candidate.supported_side_count
    assert extracted.physical_support_count == source_candidate.physical_support_count
    assert extracted.boundary_object_ids == source_candidate.boundary_object_ids
    if source_candidate.approach is not None:
        assert extracted.approach is not None
        assert extracted.approach.side == source_candidate.approach.side
        assert extracted.approach.approach_status == source_candidate.approach.status
        assert extracted.approach.is_executable_corridor is False
    assert extracted.occupancy_status == OCCUPANCY_UNKNOWN
    assert extracted.target_binding_status == TARGET_BINDING_NOT_BOUND
    assert extracted.entry_feasibility_status == ENTRY_FEASIBILITY_NOT_EVALUATED
    assert extracted.is_executable_maneuver is False

    payload = constraints.to_metadata()
    for path, value in _walk_status_values(payload):
        assert value not in FORBIDDEN_OCCUPANCY_STATUSES, (path, value)

    loaded = SceneConstraintSet.from_metadata(payload)
    assert loaded.to_metadata() == payload
    assert constraints.source_provenance["read_only"] is True
    assert constraints.source_provenance["carla_connected"] is False
    assert constraints.source_provenance["planner_plan_generated"] is False
