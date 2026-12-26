"""Offline tests for AB-03-01-02 scene-geometry reconstruction and discovery.

Synthetic snapshots are built directly from the AB-03-01-01 dataclasses so the
tests do not need CARLA. A real run-01 test is skipped when the evidence file is
absent.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from vln.carla.north_corridor_inventory import OrientedBox, Rotation, Vec3
from vln.carla.scene_geometry import (
    CANDIDATE_DISCOVERED,
    CANDIDATE_PARTIAL,
    CANDIDATE_REJECTED,
    CLASS_WALL,
    CLASS_UNKNOWN,
    DiscoveryConfig,
    ParkingCandidate,
    SceneGeometryModel,
    load_scene_geometry,
    reconstruct_scene_geometry,
    to_planning_payload,
    to_scene_bounds,
    to_scene_objects,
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


def _snapshot(statics, *, ego=None, map_name="TestMap"):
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
        snapshot_id="snap-test-01",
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
    """A ground slab with a three-sided bay opening to +y."""

    ground = _static("ground", _box((3.0, 3.0, 5.8), (7.0, 7.5, 0.05)))
    back = _static("back_wall", _box((2.5, -0.8, 6.9), (3.0, 0.1, 1.1)))
    left = _static("left_wall", _box((-0.7, 1.0, 6.9), (0.1, 3.0, 1.1)))
    right = _static("right_wall", _box((5.9, 1.0, 6.9), (0.1, 3.0, 1.1)))
    return [ground, back, left, right]


def _config(**overrides):
    values = dict(
        min_floor_support_objects=1,
        min_floor_area_m2=10.0,
        max_floor_levels=1,
        center_step_cells=1,
        max_candidates=80,
        max_regions_per_level=20,
    )
    values.update(overrides)
    return DiscoveryConfig(**values)


# --------------------------------------------------------------------------- #
# Geometry reconstruction
# --------------------------------------------------------------------------- #


def test_object_geometry_identity_and_footprint():
    wall = _static("wall", _box((0.0, 0.0, 6.9), (3.0, 0.1, 1.1)))
    model = reconstruct_scene_geometry(_snapshot([wall]), config=_config())
    assert len(model.objects) == 1
    item = model.objects[0]
    assert item.source_kind == "STATIC_ENVIRONMENT"
    assert item.source_object_id == "wall"
    assert model.snapshot_id in item.geometry_id
    assert item.world_box is not None
    assert item.z_span_m == pytest.approx((5.8, 8.0))
    assert item.dimensions_m == pytest.approx((6.0, 0.2, 2.2))
    assert item.footprint_xy_m
    assert item.status == "COMPLETE"


def test_degenerate_vertical_plane_is_wall_not_unknown():
    # A thin vertical wall has a 2-point line footprint (zero local y extent);
    # it must be a wall candidate, not an UNKNOWN object.
    ground = _static("ground", _box((0.0, 0.0, 5.8), (10.0, 10.0, 0.05)))
    plane = _static(
        "plane",
        _box((0.0, 0.0, 6.9), (1.7, 0.0, 1.4)),
    )
    model = reconstruct_scene_geometry(_snapshot([ground, plane]), config=_config())
    item = next(item for item in model.objects if item.source_object_id == "plane")
    assert len(item.footprint_xy_m) == 2
    classification = item.classification_for_level(model.dominant_level_id)
    assert classification is not None
    assert classification.geometry_class == CLASS_WALL
    assert classification.blocks_vehicle_body is True
    assert classification.geometry_class != CLASS_UNKNOWN


def test_floor_detection_and_ego_association():
    scene = _bay_scene()
    without_ego = reconstruct_scene_geometry(_snapshot(scene), config=_config())
    assert without_ego.dominant_level_id is not None
    assert without_ego.ego_level_association == "UNKNOWN"
    with_ego = reconstruct_scene_geometry(
        _snapshot(scene, ego=_ego_state(True, z=5.8)), config=_config()
    )
    assert with_ego.ego_level_association == "ASSOCIATED"
    assert with_ego.ego_level_id == with_ego.dominant_level_id


def test_synthetic_bay_is_discovered_with_source_and_approach():
    model = reconstruct_scene_geometry(_snapshot(_bay_scene()), config=_config())
    near = [
        item
        for item in model.candidates
        if math.hypot(
            item.center_world_m[0] - 2.5, item.center_world_m[1] - 1.0
        )
        <= 0.75
        and abs(item.heading_deg) < 1.0
    ]
    assert near, [item.to_metadata() for item in model.candidates]
    best = max(near, key=lambda item: item.score)
    assert best.status == CANDIDATE_DISCOVERED
    assert best.supported_side_count >= 3
    assert best.physical_support_count >= 2
    assert best.approach_depth_m >= 3.0
    assert best.approach is not None
    assert best.approach.status == "CLEAR_OF_STATIC_GEOMETRY"
    assert best.source_snapshot_id == model.snapshot_id
    assert best.boundary_object_ids
    assert "not FREE" in best.not_occupancy_note
    assert best.level_id == model.dominant_level_id


def test_observation_ego_is_not_a_blocking_obstacle():
    # A stationary observation ego parked in the approach corridor must not
    # change measured candidate geometry: it is the observer, not scene
    # evidence. Previously it entered blocking and shortened approach depth,
    # which changed candidate scores and the NMS-selected envelope.
    scene = _bay_scene()

    def bay_candidates(model):
        return [
            (
                item.candidate_id,
                item.status,
                item.center_world_m,
                item.length_m,
                item.width_m,
                item.approach_depth_m,
            )
            for item in model.candidates
            if math.hypot(
                item.center_world_m[0] - 2.5, item.center_world_m[1] - 1.0
            )
            <= 0.75
            and abs(item.heading_deg) < 1.0
        ]

    without_ego = reconstruct_scene_geometry(_snapshot(scene), config=_config())
    with_ego = reconstruct_scene_geometry(
        _snapshot(scene, ego=_ego_state(True, x=2.5, y=4.0, z=5.8)),
        config=_config(),
    )
    assert bay_candidates(without_ego)
    # The ego object is still recorded for downstream consumers that filter it.
    assert any(item.source_kind == "EGO" for item in with_ego.objects)
    assert bay_candidates(with_ego) == bay_candidates(without_ego)


def test_no_boundary_geometry_produces_no_candidate():
    ground = _static("ground", _box((3.0, 3.0, 5.8), (7.0, 7.5, 0.05)))
    model = reconstruct_scene_geometry(_snapshot([ground]), config=_config())
    assert model.floor_levels
    assert model.candidates == ()
    assert model.model_status == "PARTIAL"
    assert any("no parking candidate" in item for item in model.limitations)


def test_unknown_geometry_near_candidate_downgrades_to_partial():
    scene = _bay_scene() + [_static_unknown("unknown_near", (2.5, 1.0, 6.5))]
    model = reconstruct_scene_geometry(_snapshot(scene), config=_config())
    near = [
        item
        for item in model.candidates
        if math.hypot(
            item.center_world_m[0] - 2.5, item.center_world_m[1] - 1.0
        )
        <= 0.75
        and abs(item.heading_deg) < 1.0
    ]
    assert near
    assert any(item.status == CANDIDATE_PARTIAL for item in near)
    assert any(
        any("unknown geometry" in reason for reason in item.uncertainty)
        for item in near
    )
    unknown = next(item for item in model.objects if item.source_object_id == "unknown_near")
    assert unknown.status == "UNKNOWN"
    assert unknown.world_box is None
    assert unknown.classification_for_level(
        model.dominant_level_id
    ).geometry_class == CLASS_UNKNOWN


def test_candidate_status_model_refuses_free_or_vacant():
    with pytest.raises(ValueError):
        ParkingCandidate(
            candidate_id="x",
            level_id="L5.800",
            level_z_m=5.8,
            status="FREE",
            center_world_m=(0.0, 0.0, 5.8),
            heading_deg=0.0,
            length_m=5.4,
            width_m=2.4,
            polygon_xy_m=(),
            supported_sides=(),
            supported_side_count=0,
            physical_support_count=0,
            open_side=None,
            approach=None,
            approach_depth_m=0.0,
            boundary_object_ids=(),
            source_snapshot_id="snap-test-01",
            score=0.0,
            evidence=(),
            uncertainty=(),
            rejection_reasons=(),
        )
    model = reconstruct_scene_geometry(_snapshot(_bay_scene()), config=_config())
    assert all(
        item.status in (CANDIDATE_DISCOVERED, CANDIDATE_PARTIAL, "UNKNOWN", CANDIDATE_REJECTED)
        for item in model.candidates
    )


# --------------------------------------------------------------------------- #
# Serialization and adapters
# --------------------------------------------------------------------------- #


def test_serialization_roundtrip(tmp_path: Path):
    model = reconstruct_scene_geometry(_snapshot(_bay_scene()), config=_config())
    path = model.save(tmp_path / "model.json")
    loaded = load_scene_geometry(path)
    assert loaded.model_id == model.model_id
    assert loaded.snapshot_id == model.snapshot_id
    assert loaded.model_status == model.model_status
    assert len(loaded.objects) == len(model.objects)
    assert [item.geometry_id for item in loaded.objects] == [
        item.geometry_id for item in model.objects
    ]
    assert [item.candidate_id for item in loaded.candidates] == [
        item.candidate_id for item in model.candidates
    ]
    assert [item.status for item in loaded.candidates] == [
        item.status for item in model.candidates
    ]
    assert loaded.floor_levels == model.floor_levels
    assert SceneGeometryModel.from_metadata(loaded.to_metadata()).to_metadata() == (
        loaded.to_metadata()
    )


def test_downstream_adapters_keep_provenance_and_unknown_status():
    model = reconstruct_scene_geometry(_snapshot(_bay_scene()), config=_config())
    scene_objects = to_scene_objects(model, level_id=model.dominant_level_id)
    assert scene_objects
    assert all(item.world_box is not None for item in scene_objects)
    assert all(item.object_id.startswith("geom:") for item in scene_objects)

    obstacles = to_unknown_obstacles(model, level_id=model.dominant_level_id)
    assert obstacles
    assert all(item.status == "UNKNOWN_OBSTACLE" for item in obstacles)
    assert all(item.ray_confirmed is False for item in obstacles)
    assert all(
        item.object_id.startswith("geom:") for item in obstacles
    )

    payload = to_planning_payload(model)
    assert payload["snapshot_id"] == model.snapshot_id
    assert payload["coordinate_frame"] == COORDINATE_FRAME
    assert payload["candidates_discovered"]
    assert payload["geometry_summary"]["candidate_count"] == len(model.candidates)
    assert payload["static_obstacles_unknown_dominant_level"]
    assert payload["provenance"]["read_only"] is True
    assert payload["provenance"]["bay_specific_inputs"] is False
    assert "FREE" in payload["candidate_status_note"]
    assert "VACANT" in payload["candidate_status_note"]

    bounds = to_scene_bounds(model)
    assert bounds["snapshot_id"] == model.snapshot_id
    assert bounds["floor_levels"]
    assert bounds["structural_objects"]


# --------------------------------------------------------------------------- #
# Real evidence smoke test
# --------------------------------------------------------------------------- #


@pytest.mark.skipif(
    not REAL_SNAPSHOT.is_file(), reason="AB-03-01-01 run-01 evidence is absent"
)
def test_real_run01_reconstruction_is_honest():
    snapshot = load_scene_snapshot(REAL_SNAPSHOT)
    # Use the reconstruction configuration of the saved AB-03-01-02 evidence.
    # The earlier reduced configuration is too coarse to produce a candidate
    # with three validated boundary supports after class-aware validation.
    model = reconstruct_scene_geometry(
        snapshot,
        config=DiscoveryConfig(
            grid_resolution_m=0.5,
            center_step_cells=2,
            max_center_samples=6000,
            max_candidates=200,
            max_regions_per_level=50,
        ),
        source_snapshot_path=str(REAL_SNAPSHOT),
    )
    assert len(model.objects) == 3372
    assert model.snapshot_id == snapshot.snapshot_id
    assert model.model_status in ("PARTIAL", "INCOMPLETE")
    assert model.floor_levels
    assert model.ego_level_association == "UNKNOWN"
    assert model.candidates
    assert any(item.status == CANDIDATE_DISCOVERED for item in model.candidates)
    assert all(
        item.status in (CANDIDATE_DISCOVERED, CANDIDATE_PARTIAL, CANDIDATE_REJECTED, "UNKNOWN")
        for item in model.candidates
    )
    # Every effective side support is class-aware validated; a DISCOVERED
    # candidate has three or more of them and no stale invalid association.
    for item in model.candidates:
        for support in item.supported_sides:
            assert support.validation in ("VALID", "REJECTED", "OPEN")
            if support.validation == "VALID":
                assert support.object_ids
                assert support.support_kind != "OPEN"
            else:
                assert not support.object_ids
        if item.status == CANDIDATE_DISCOVERED:
            valid = [
                support
                for support in item.supported_sides
                if support.validation == "VALID"
            ]
            assert len(valid) >= 3
    assert all(
        item.status not in ("FREE", "VACANT", "EMPTY", "OCCUPIED")
        for item in model.candidates
    )
    assert model.source_provenance["read_only"] is True
    assert model.source_provenance["bay_specific_inputs"] is False
    assert model.source_provenance["source_snapshot_id"] == snapshot.snapshot_id
