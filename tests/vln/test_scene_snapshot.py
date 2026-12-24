"""Offline tests for AB-03-01-01 automatic CARLA scene snapshots.

No test connects to CARLA. Small duck-typed fakes implement only the read-only
APIs the collector uses, in the style of the existing CARLA test fixtures.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from vln.carla.north_corridor_inventory import (
    OrientedBox,
    Rotation,
    Vec3,
    cast_ray_query,
)
from vln.carla.parking_geometry import point_in_polygon
from vln.carla.scene_snapshot import (
    COORDINATE_FRAME,
    KIND_PEDESTRIAN,
    KIND_UNKNOWN,
    KIND_VEHICLE,
    SNAPSHOT_SCHEMA_VERSION,
    CollectionStatus,
    OccupancyEvidence,
    SceneSnapshot,
    SnapshotFormatError,
    SnapshotIncompleteError,
    classify_actor_kind,
    collect_scene_snapshot,
    find_ego_actor,
    ground_footprint_polygon,
    load_scene_snapshot,
    scene_snapshot_from_metadata,
    to_planning_payload,
    to_scene_objects,
    to_unknown_obstacles,
    to_vehicle_start_pose,
)


# --------------------------------------------------------------------------- #
# Fakes
# --------------------------------------------------------------------------- #


class FakeVector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)


class FakeRotation:
    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
        self.pitch = float(pitch)
        self.yaw = float(yaw)
        self.roll = float(roll)


class FakeTransform:
    def __init__(self, x=0.0, y=0.0, z=0.0, yaw=0.0, pitch=0.0, roll=0.0):
        self.location = FakeVector(x, y, z)
        self.rotation = FakeRotation(pitch, yaw, roll)


class FakeBox:
    def __init__(self, x=0.0, y=0.0, z=0.0, hx=1.0, hy=1.0, hz=1.0):
        self.location = FakeVector(x, y, z)
        self.extent = FakeVector(hx, hy, hz)
        self.rotation = FakeRotation()


class FakeLaneType:
    def __init__(self, name):
        self.name = name


class FakeActor:
    def __init__(
        self,
        actor_id,
        type_id="vehicle.test",
        role_name="",
        x=0.0,
        y=0.0,
        z=5.8,
        yaw=0.0,
        box=None,
        velocity=(0.0, 0.0, 0.0),
        angular=(0.0, 0.0, 0.0),
        alive=True,
        fail_velocity=False,
        fail_transform=False,
    ):
        self.id = actor_id
        self.type_id = type_id
        self.attributes = {"role_name": role_name}
        self.bounding_box = box if box is not None else FakeBox(0.0, 0.0, 0.7, 2.5, 1.0, 0.7)
        self._transform = FakeTransform(x, y, z, yaw)
        self._velocity = velocity
        self._angular = angular
        self.is_alive = alive
        self._fail_velocity = fail_velocity
        self._fail_transform = fail_transform

    def get_transform(self):
        if self._fail_transform:
            raise RuntimeError("transform unavailable")
        return self._transform

    def get_velocity(self):
        if self._fail_velocity:
            raise RuntimeError("velocity unavailable")
        return FakeVector(*self._velocity)

    def get_angular_velocity(self):
        return FakeVector(*self._angular)

    def get_acceleration(self):
        return FakeVector(0.0, 0.0, 0.0)

    def get_physics_control(self):
        return object()


class FakeEnvironmentObject:
    def __init__(
        self,
        object_id,
        name,
        object_type,
        x=0.0,
        y=0.0,
        z=5.8,
        hx=0.5,
        hy=0.5,
        hz=0.5,
        box=None,
    ):
        self.id = object_id
        self.name = name
        self.type = object_type
        self.transform = FakeTransform(x, y, z)
        self.bounding_box = (
            box if box is not None else FakeBox(x, y, z, hx, hy, hz)
        )


class FakeWaypoint:
    def __init__(self, road_id, lane_id, s, x=0.0, y=0.0, yaw=0.0, lane_type="Driving"):
        self.road_id = road_id
        self.lane_id = lane_id
        self.s = s
        self.lane_width = 3.5
        self.is_junction = False
        self.lane_type = FakeLaneType(lane_type)
        self.transform = FakeTransform(x, y, 0.0, yaw)
        self._next = []
        self._previous = []
        self._left = None
        self._right = None

    def next(self, distance):
        return list(self._next)

    def previous(self, distance):
        return list(self._previous)

    def get_left_lane(self):
        return self._left

    def get_right_lane(self):
        return self._right


class FakeMap:
    def __init__(self, name="FakeMap", ego_waypoint=None, topology_segments=3):
        self.name = name
        self._ego_waypoint = ego_waypoint
        self._topology_segments = topology_segments
        self.waypoint_error = None

    def get_waypoint(self, location, project_to_road=True, lane_type=None):
        if self.waypoint_error is not None:
            raise self.waypoint_error
        return self._ego_waypoint

    def get_topology(self):
        return list(range(self._topology_segments))


class FakeSnapshot:
    def __init__(self, frame=42, elapsed=1.0):
        self.frame = frame
        self.timestamp = type("Timestamp", (), {"elapsed_seconds": elapsed})()


class FakeSettings:
    synchronous_mode = True
    fixed_delta_seconds = 0.1
    no_rendering_mode = False
    substepping = False
    max_substeps = 10
    max_substep_delta_time = 0.01


class FakeCarlaModule:
    class CityObjectLabel:
        Any = 0

    class LaneType:
        Driving = 1
        Any = 0

    Location = staticmethod(lambda x=0.0, y=0.0, z=0.0: FakeVector(x, y, z))


class FakeWorld:
    def __init__(
        self,
        actors=(),
        environment_objects=(),
        level_bbs=None,
        carla_map=None,
        frame=42,
        fail_actors=False,
        fail_map=False,
        fail_environment=False,
        fail_level_bbs=False,
        ray_hits=(),
    ):
        self._actors = list(actors)
        self._environment_objects = list(environment_objects)
        self._level_bbs = [] if level_bbs is None else list(level_bbs)
        self._map = carla_map if carla_map is not None else FakeMap()
        self._frame = frame
        self._fail_actors = fail_actors
        self._fail_map = fail_map
        self._fail_environment = fail_environment
        self._fail_level_bbs = fail_level_bbs
        self._ray_hits = list(ray_hits)

    def get_actors(self):
        if self._fail_actors:
            raise RuntimeError("actors unavailable")
        return list(self._actors)

    def get_environment_objects(self, label):
        if self._fail_environment:
            raise RuntimeError("environment objects unavailable")
        return list(self._environment_objects)

    def get_level_bbs(self, label):
        if self._fail_level_bbs:
            raise RuntimeError("level bbs unavailable")
        return list(self._level_bbs)

    def get_map(self):
        if self._fail_map:
            raise RuntimeError("map unavailable")
        return self._map

    def get_snapshot(self):
        return FakeSnapshot(frame=self._frame)

    def get_settings(self):
        return FakeSettings()

    def cast_ray(self, origin, endpoint):
        return list(self._ray_hits)


class FakeRayHit:
    def __init__(self, x, y, z, label=0):
        self.location = FakeVector(x, y, z)
        self.label = label


def _ego(actor_id=1, x=-8.0, y=-13.0, yaw=0.0, role="vln_ego_test", velocity=(0.0, 0.0, 0.0), **kwargs):
    return FakeActor(
        actor_id,
        type_id="vehicle.dodge.charger",
        role_name=role,
        x=x,
        y=y,
        z=5.8,
        yaw=yaw,
        velocity=velocity,
        **kwargs,
    )


def _lane_chain():
    ego_wp = FakeWaypoint(7, -2, 12.5, x=1.0, y=2.0, yaw=10.0)
    wp1 = FakeWaypoint(7, -2, 14.5, x=3.0, y=2.0, yaw=11.0)
    wp2 = FakeWaypoint(7, -2, 16.5, x=5.0, y=2.0, yaw=12.0)
    prev1 = FakeWaypoint(7, -2, 10.5, x=-1.0, y=2.0, yaw=9.0)
    prev2 = FakeWaypoint(7, -2, 8.5, x=-3.0, y=2.0, yaw=8.0)
    ego_wp._next = [wp1]
    wp1._next = [wp2]
    ego_wp._previous = [prev1]
    prev1._previous = [prev2]
    ego_wp._left = FakeWaypoint(7, -1, 12.5, x=1.0, y=4.5, yaw=10.0)
    return ego_wp


def _snapshot(world, *, ego_actor_id=None, captured_at_utc="2026-01-01T00:00:00+00:00", **kwargs):
    return collect_scene_snapshot(
        world,
        FakeCarlaModule,
        ego_actor_id=ego_actor_id,
        captured_at_utc=captured_at_utc,
        server_version="0.10.0",
        client_version="0.10.0",
        endpoint="127.0.0.1:2000",
        **kwargs,
    )


# --------------------------------------------------------------------------- #
# 1. different ego starts -> different real ego state
# --------------------------------------------------------------------------- #


def test_different_ego_starts_produce_different_state():
    first = _snapshot(FakeWorld([_ego(1, x=-8.0, y=-13.0, yaw=0.0)]))
    second = _snapshot(FakeWorld([_ego(2, x=-4.0, y=-23.0, yaw=90.0)]))

    assert first.ego_state.available and second.ego_state.available
    assert first.ego_state.actor_id == 1
    assert second.ego_state.actor_id == 2
    assert first.ego_state.world_location.as_list() != second.ego_state.world_location.as_list()
    assert first.ego_state.world_rotation.yaw_deg != second.ego_state.world_rotation.yaw_deg
    assert first.ego_state.ground_footprint != second.ego_state.ground_footprint


# --------------------------------------------------------------------------- #
# 2. add / remove actors and obstacles
# --------------------------------------------------------------------------- #


def test_actor_add_and_remove_are_reflected():
    ego = _ego()
    parked = FakeActor(2, type_id="vehicle.audi.a2", role_name="parked", x=-5.0, y=-10.0)
    walker = FakeActor(3, type_id="walker.pedestrian.0001", role_name="ped", x=-6.0, y=-11.0)

    one = _snapshot(FakeWorld([ego, parked]))
    assert [a.actor_id for a in one.actors] == [2]
    assert [a.actor_id for a in one.dynamic_obstacles] == [2]

    none = _snapshot(FakeWorld([ego]))
    assert none.actors == ()
    assert none.dynamic_obstacles == ()

    two = _snapshot(FakeWorld([ego, parked, walker]))
    assert [a.actor_id for a in two.actors] == [2, 3]
    kinds = {a.actor_id: a.kind for a in two.actors}
    assert kinds[2] == KIND_VEHICLE
    assert kinds[3] == KIND_PEDESTRIAN
    assert {a.actor_id for a in two.dynamic_obstacles} == {2, 3}


def test_static_environment_objects_are_captured_and_region_filtered():
    ego = _ego(x=0.0, y=0.0)
    near = FakeEnvironmentObject(10, "column", "Static", x=5.0, y=0.0)
    far = FakeEnvironmentObject(11, "far", "Static", x=1000.0, y=1000.0)
    snapshot = _snapshot(
        FakeWorld([ego], environment_objects=[near, far]), static_region_radius_m=30.0
    )
    ids = {item.object_id for item in snapshot.static_obstacles}
    assert "10" in ids
    assert "11" not in ids
    assert snapshot.geometry_evidence.environment_objects_total == 2
    assert snapshot.geometry_evidence.environment_objects_selected == 1
    assert snapshot.geometry_evidence.region["radius_m"] == 30.0


# --------------------------------------------------------------------------- #
# 3. world-space bounding box conversion
# --------------------------------------------------------------------------- #


def test_bounding_box_world_conversion_with_yaw_and_offset():
    actor = FakeActor(
        5,
        type_id="vehicle.test",
        role_name="other",
        x=10.0,
        y=20.0,
        z=5.0,
        yaw=90.0,
        box=FakeBox(x=1.0, y=0.0, z=0.7, hx=2.5, hy=1.0, hz=0.7),
    )
    snapshot = _snapshot(FakeWorld([_ego(), actor]))
    record = next(item for item in snapshot.actors if item.actor_id == 5)
    assert record.status == "COMPLETE"
    # yaw=90 maps local +x to world +y: the local +1 m offset lands at y=21.
    assert record.world_box.center.as_list() == pytest.approx([10.0, 21.0, 5.7])
    assert record.world_box.x_span == pytest.approx((9.0, 11.0))
    assert record.world_box.y_span == pytest.approx((18.5, 23.5))
    assert record.local_box_center.as_list() == pytest.approx([1.0, 0.0, 0.7])
    assert record.local_half_extent.as_list() == pytest.approx([2.5, 1.0, 0.7])
    # footprint is the XY projection of the bottom face
    xs = sorted({round(point[0], 6) for point in record.ground_footprint})
    ys = sorted({round(point[1], 6) for point in record.ground_footprint})
    assert xs == pytest.approx([9.0, 11.0])
    assert ys == pytest.approx([18.5, 23.5])


def test_ground_footprint_matches_ego_box_projection():
    ego = _ego(x=-8.0, y=-13.0, yaw=90.0)
    snapshot = _snapshot(FakeWorld([ego]))
    footprint = snapshot.ego_state.ground_footprint
    assert len(footprint) == 4
    xs = sorted({round(p[0], 6) for p in footprint})
    ys = sorted({round(p[1], 6) for p in footprint})
    # 5.0 m along local x becomes 5.0 m along world y at yaw=90.
    assert xs == pytest.approx([-9.0, -7.0])
    assert ys == pytest.approx([-15.5, -10.5])
    # helper agrees with the stored footprint
    assert ground_footprint_polygon(snapshot.ego_state.bounding_box) == footprint


# --------------------------------------------------------------------------- #
# 4. ego identity is never confused with other actors
# --------------------------------------------------------------------------- #


def test_ego_identity_is_not_confused_with_other_actors():
    ego = _ego(actor_id=10, role="vln_ego_01")
    other = FakeActor(11, type_id="vehicle.audi.a2", role_name="traffic_01", x=-5.0, y=-10.0)
    walker = FakeActor(12, type_id="walker.pedestrian.0001", role_name="ped", x=-6.0, y=-11.0)
    snapshot = _snapshot(FakeWorld([other, ego, walker]))

    assert snapshot.ego_state.actor_id == 10
    assert 10 not in [a.actor_id for a in snapshot.actors]
    assert 10 not in [a.actor_id for a in snapshot.dynamic_obstacles]
    assert sorted(a.actor_id for a in snapshot.actors) == [11, 12]
    assert snapshot.actors[0].relative_to_ego is not None


def test_explicit_ego_actor_id_selects_a_real_actor():
    hero = _ego(actor_id=20, role="hero")
    other = FakeActor(21, type_id="vehicle.audi.a2", role_name="vln_ego_02", x=0.0, y=0.0)
    snapshot = _snapshot(FakeWorld([other, hero]), ego_actor_id=20)
    assert snapshot.ego_state.actor_id == 20
    assert snapshot.source_provenance["identity_source"] == "explicit actor id 20"


def test_ambiguous_ego_candidates_are_deterministic_and_warned():
    hero = _ego(actor_id=30, role="hero")
    vln_ego = FakeActor(31, type_id="vehicle.audi.a2", role_name="vln_ego_03", x=0.0, y=0.0)
    snapshot = _snapshot(FakeWorld([vln_ego, hero]))
    assert snapshot.ego_state.actor_id == 30
    assert any("multiple ego candidates" in w for w in snapshot.collection_status.warnings)


def test_find_ego_actor_prefers_hero_and_requires_a_vehicle():
    hero = _ego(actor_id=1, role="hero")
    walker = FakeActor(2, type_id="walker.pedestrian.0001", role_name="hero_walker")
    actor, source, warnings = find_ego_actor([walker, hero])
    assert actor is hero
    assert warnings == ()
    missing, source, warnings = find_ego_actor([walker])
    assert missing is None
    assert warnings == ()


# --------------------------------------------------------------------------- #
# 5. road / lane / waypoint matches the map
# --------------------------------------------------------------------------- #


def test_road_lane_and_waypoint_match_the_map():
    ego_wp = _lane_chain()
    carla_map = FakeMap(name="TestMap", ego_waypoint=ego_wp, topology_segments=4)
    snapshot = _snapshot(FakeWorld([_ego()], carla_map=carla_map))

    road = snapshot.road_topology
    assert road.map_name == "TestMap"
    assert road.map_available is True
    assert road.topology_segment_count == 4
    assert road.ego_waypoint is not None
    assert road.ego_waypoint.road_id == 7
    assert road.ego_waypoint.lane_id == -2
    assert road.ego_waypoint.s == pytest.approx(12.5)
    assert road.ego_waypoint.lane_width == pytest.approx(3.5)
    assert road.ego_waypoint.lane_type == "Driving"
    assert [lane.lane_id for lane in road.adjacent_lanes] == [-1]

    next_samples = [s for s in snapshot.ego_state.lane_samples if s.direction == "next"]
    prev_samples = [s for s in snapshot.ego_state.lane_samples if s.direction == "previous"]
    assert [round(s.distance_m) for s in next_samples] == [2, 4]
    assert [round(s.distance_m) for s in prev_samples] == [2, 4]
    assert next_samples[0].reference.s == pytest.approx(14.5)
    assert prev_samples[0].reference.s == pytest.approx(10.5)
    assert road.drivable_area_status == "TOPOLOGY_ONLY_NOT_VERIFIED"


def test_zero_topology_map_is_recorded_honestly():
    carla_map = FakeMap(name="SparseMap", ego_waypoint=_lane_chain(), topology_segments=0)
    snapshot = _snapshot(FakeWorld([_ego()], carla_map=carla_map))
    assert snapshot.road_topology.topology_segment_count == 0
    assert any("zero topology segments" in w for w in snapshot.collection_status.warnings)


# --------------------------------------------------------------------------- #
# 6. repeated capture is structurally consistent
# --------------------------------------------------------------------------- #


def test_ego_only_world_is_complete():
    snapshot = _snapshot(FakeWorld([_ego()]))
    assert snapshot.actors == ()
    assert snapshot.dynamic_obstacles == ()
    assert snapshot.collection_status.actors == "COMPLETE"
    assert snapshot.collection_status.overall == "COMPLETE"


def test_repeated_capture_is_structurally_consistent():
    def build():
        return FakeWorld(
            [_ego(actor_id=1, x=-8.0, y=-13.0, yaw=30.0), FakeActor(2, x=-5.0, y=-10.0)],
            environment_objects=[FakeEnvironmentObject(9, "column", "Static", x=5.0, y=0.0)],
            carla_map=FakeMap(ego_waypoint=_lane_chain()),
        )

    first = _snapshot(build(), captured_at_utc="2026-01-01T00:00:00+00:00")
    second = _snapshot(build(), captured_at_utc="2026-01-01T00:00:05+00:00")

    assert first.snapshot_id != second.snapshot_id
    assert first.ego_state.actor_id == second.ego_state.actor_id
    assert first.ego_state.world_location.as_list() == second.ego_state.world_location.as_list()
    assert [a.actor_id for a in first.actors] == [a.actor_id for a in second.actors]
    assert [a.world_box.center.as_list() for a in first.actors] == [
        a.world_box.center.as_list() for a in second.actors
    ]
    assert first.road_topology.ego_waypoint.to_metadata() == second.road_topology.ego_waypoint.to_metadata()
    assert first.collection_status.overall == second.collection_status.overall == "COMPLETE"


# --------------------------------------------------------------------------- #
# 7. UNKNOWN / INCOMPLETE are preserved, never fabricated
# --------------------------------------------------------------------------- #


def test_missing_ego_is_incomplete_not_a_fake_pose():
    snapshot = _snapshot(FakeWorld([]))
    assert snapshot.ego_state.available is False
    assert snapshot.ego_state.world_location is None
    assert snapshot.collection_status.overall == "INCOMPLETE"
    assert snapshot.collection_status.ego == "UNAVAILABLE"
    assert snapshot.collection_status.road_topology == "PARTIAL"
    assert snapshot.occupancy_evidence.status == "UNKNOWN"
    assert snapshot.occupancy_evidence.decision is None
    assert any("ego unavailable" in e for e in snapshot.collection_status.errors)
    with pytest.raises(SnapshotIncompleteError):
        to_vehicle_start_pose(snapshot)


def test_unusable_actor_box_stays_unknown_and_is_kept():
    bad = FakeActor(
        3,
        type_id="vehicle.weird",
        role_name="weird",
        box=FakeBox(0.0, 0.0, 0.0, -1.0, 1.0, 1.0),
    )
    snapshot = _snapshot(FakeWorld([_ego(), bad]))
    record = next(item for item in snapshot.actors if item.actor_id == 3)
    assert record.status == "UNKNOWN"
    assert record.world_box is None
    assert record.kind == KIND_VEHICLE  # raw type_id is still classified
    assert record.errors
    assert snapshot.collection_status.overall == "PARTIAL"
    assert snapshot.collection_status.actors == "PARTIAL"
    # An UNKNOWN actor is still exposed for downstream use.
    assert 3 in [a.actor_id for a in snapshot.dynamic_obstacles]


def test_unknown_type_prefix_is_not_downgraded_to_ignorable():
    odd = FakeActor(4, type_id="construction.barrier", role_name="odd", x=0.0, y=0.0)
    snapshot = _snapshot(FakeWorld([_ego(), odd]))
    record = next(item for item in snapshot.actors if item.actor_id == 4)
    assert record.kind == KIND_UNKNOWN
    assert record.type_id == "construction.barrier"
    assert 4 in [a.actor_id for a in snapshot.dynamic_obstacles]


def test_environment_failure_is_partial_not_complete():
    snapshot = _snapshot(FakeWorld([_ego()], fail_environment=True))
    assert snapshot.collection_status.static_objects == "UNAVAILABLE"
    assert snapshot.collection_status.overall == "PARTIAL"
    assert snapshot.geometry_evidence.available is True


def test_map_failure_is_incomplete():
    snapshot = _snapshot(FakeWorld([_ego()], fail_map=True))
    assert snapshot.road_topology.map_available is False
    assert snapshot.collection_status.road_topology == "UNAVAILABLE"
    assert snapshot.collection_status.overall == "INCOMPLETE"


def test_unknown_speed_is_not_replaced_with_zero():
    ego = _ego(fail_velocity=True)
    snapshot = _snapshot(FakeWorld([ego]))
    assert snapshot.ego_state.available is True
    assert snapshot.ego_state.speed_mps is None
    with pytest.raises(SnapshotIncompleteError):
        to_vehicle_start_pose(snapshot)


def test_occupancy_model_refuses_a_fabricated_decision():
    with pytest.raises(ValueError):
        OccupancyEvidence(
            status="FREE", decision=None, reason="x", sources=(), limitations=()
        )
    with pytest.raises(ValueError):
        OccupancyEvidence(
            status="UNKNOWN", decision={"free": True}, reason="x", sources=(), limitations=()
        )


def test_collection_status_rejects_unknown_labels():
    with pytest.raises(ValueError):
        CollectionStatus(
            overall="MAYBE",
            ego="COMPLETE",
            actors="COMPLETE",
            static_objects="COMPLETE",
            road_topology="COMPLETE",
            geometry="COMPLETE",
            occupancy="UNKNOWN",
            frame_start=0,
            frame_end=0,
            captured_at_utc="2026-01-01T00:00:00+00:00",
            errors=(),
            warnings=(),
        )


# --------------------------------------------------------------------------- #
# 8. serialize -> save -> load preserves geometry and identity
# --------------------------------------------------------------------------- #


def test_serialization_roundtrip_preserves_key_data(tmp_path: Path):
    ego_wp = _lane_chain()
    world = FakeWorld(
        [
            _ego(actor_id=1, x=-8.0, y=-13.0, yaw=30.0),
            FakeActor(2, x=-5.0, y=-10.0, yaw=15.0),
        ],
        environment_objects=[FakeEnvironmentObject(9, "column", "Static", x=5.0, y=0.0)],
        carla_map=FakeMap(name="RoundTripMap", ego_waypoint=ego_wp),
    )
    snapshot = _snapshot(world, captured_at_utc="2026-01-01T12:00:00+00:00")
    path = snapshot.save(tmp_path / "snapshot.json")
    loaded = load_scene_snapshot(path)

    assert loaded.snapshot_id == snapshot.snapshot_id
    assert loaded.timestamp_utc == snapshot.timestamp_utc
    assert loaded.world_identity["map_name"] == "RoundTripMap"
    assert loaded.coordinate_frame == COORDINATE_FRAME
    assert loaded.ego_state.actor_id == snapshot.ego_state.actor_id
    assert loaded.ego_state.world_location.as_list() == snapshot.ego_state.world_location.as_list()
    assert loaded.ego_state.world_rotation.as_list() == snapshot.ego_state.world_rotation.as_list()
    assert loaded.ego_state.ground_footprint == snapshot.ego_state.ground_footprint
    assert [a.actor_id for a in loaded.actors] == [a.actor_id for a in snapshot.actors]
    assert loaded.actors[0].world_box.center.as_list() == snapshot.actors[0].world_box.center.as_list()
    assert loaded.actors[0].world_box.x_span == snapshot.actors[0].world_box.x_span
    assert loaded.road_topology.ego_waypoint.to_metadata() == snapshot.road_topology.ego_waypoint.to_metadata()
    assert loaded.collection_status.overall == snapshot.collection_status.overall
    assert loaded.occupancy_evidence.status == "UNKNOWN"
    assert loaded.source_provenance["read_only"] is True
    assert scene_snapshot_from_metadata(loaded.to_metadata()).to_metadata() == loaded.to_metadata()


def test_serialization_rejects_other_schema(tmp_path: Path):
    snapshot = _snapshot(FakeWorld([_ego()]))
    payload = snapshot.to_metadata()
    payload["schema_version"] = "999"
    with pytest.raises(SnapshotFormatError):
        SceneSnapshot.from_metadata(payload)
    bad = tmp_path / "bad.json"
    bad.write_text('{"schema_version": "1"}', encoding="utf-8")
    with pytest.raises(SnapshotFormatError):
        load_scene_snapshot(bad)


# --------------------------------------------------------------------------- #
# 9. existing geometry probe keeps accepting the snapshot geometry
# --------------------------------------------------------------------------- #


def test_snapshot_geometry_feeds_existing_cast_ray_query():
    ego = _ego(x=-8.0, y=-13.0)
    other = FakeActor(2, type_id="vehicle.audi.a2", role_name="parked", x=-5.0, y=-10.0)
    snapshot = _snapshot(FakeWorld([ego, other]))
    objects = to_scene_objects(snapshot)
    assert any(obj.object_id == "actor:2" for obj in objects)

    center = next(obj.world_box.center for obj in objects if obj.object_id == "actor:2")
    world = FakeWorld([], ray_hits=[FakeRayHit(center.x, center.y, center.z)])
    query = cast_ray_query(
        world,
        FakeCarlaModule,
        query_id="probe-1",
        purpose="snapshot_geometry",
        origin=Vec3(-20.0, -20.0, center.z),
        endpoint=Vec3(20.0, 20.0, center.z),
        z_m=center.z,
        floor_z_m=5.8,
        timestamp_utc=snapshot.timestamp_utc,
        objects=objects,
    )
    assert query.hit is True
    assert query.classification == "KNOWN_OBSTACLE"
    assert "actor:2" in query.first_hit.candidate_object_ids
    # environment objects and the ego are also present as probe inputs
    assert any(obj.object_id.startswith("ego:") for obj in objects)


# --------------------------------------------------------------------------- #
# Adapters and provenance
# --------------------------------------------------------------------------- #


def test_vehicle_start_pose_adapter_uses_live_ego():
    ego = _ego(actor_id=7, x=-8.0, y=-13.0, yaw=45.0, velocity=(1.0, 0.0, 0.0))
    snapshot = _snapshot(FakeWorld([ego]))
    pose = to_vehicle_start_pose(snapshot)
    assert pose.x == pytest.approx(-8.0)
    assert pose.y == pytest.approx(-13.0)
    assert pose.yaw_rad == pytest.approx(math.radians(45.0))
    assert pose.speed_mps == pytest.approx(1.0)
    assert snapshot.snapshot_id in pose.source
    assert pose.captured_at_utc == snapshot.timestamp_utc
    assert pose.frame == 42


def test_unknown_obstacle_adapter_never_claims_confirmation():
    ego = _ego()
    other = FakeActor(2, type_id="vehicle.audi.a2", role_name="parked", x=-5.0, y=-10.0)
    snapshot = _snapshot(FakeWorld([ego, other]))
    obstacles = to_unknown_obstacles(snapshot)
    assert obstacles
    assert all(item.status == "UNKNOWN_OBSTACLE" for item in obstacles)
    assert all(item.ray_confirmed is False for item in obstacles)
    assert {item.object_id for item in obstacles} == {"actor:2"}


def test_planning_payload_preserves_source_and_time():
    snapshot = _snapshot(FakeWorld([_ego()]), captured_at_utc="2026-02-03T04:05:06+00:00")
    payload = to_planning_payload(snapshot)
    assert payload["snapshot_id"] == snapshot.snapshot_id
    assert payload["timestamp_utc"] == "2026-02-03T04:05:06+00:00"
    assert payload["coordinate_frame"] == COORDINATE_FRAME
    assert payload["world_identity"]["map_name"] == "FakeMap"
    assert payload["ego"]["actor_id"] == 1
    assert payload["ego"]["start_pose"] is not None
    assert payload["provenance"]["read_only"] is True
    assert payload["provenance"]["spawned_actors"] == 0
    assert payload["occupancy_evidence"]["status"] == "UNKNOWN"


def test_source_provenance_records_no_mutation():
    snapshot = _snapshot(FakeWorld([_ego()]))
    provenance = snapshot.source_provenance
    assert provenance["read_only"] is True
    assert provenance["spawned_actors"] == 0
    assert provenance["world_settings_changed"] is False
    assert provenance["tick_calls"] == 0
    assert provenance["vehicle_motion_executed"] is False
    assert provenance["parking_session_created"] is False
    assert provenance["taichu_invoked"] is False
    assert provenance["kernel_motion_authorized"] is False


def test_classify_actor_kind_keeps_unknown_raw():
    assert classify_actor_kind("vehicle.dodge.charger") == KIND_VEHICLE
    assert classify_actor_kind("walker.pedestrian.0001") == KIND_PEDESTRIAN
    assert classify_actor_kind("sensor.camera.rgb") == "SENSOR"
    assert classify_actor_kind("controller.ai.walker") == "CONTROLLER"
    assert classify_actor_kind("spectator") == "SPECTATOR"
    assert classify_actor_kind("traffic.traffic_light") == "TRAFFIC_INFRASTRUCTURE"
    assert classify_actor_kind("static.prop.streetbarrier") == "STATIC_PROP"
    assert classify_actor_kind("mystery.actor") == KIND_UNKNOWN
    assert classify_actor_kind("") == KIND_UNKNOWN


# --------------------------------------------------------------------------- #
# AB-03-01-01 review fixes: footprint, identity, bbox rotation, item failures
# --------------------------------------------------------------------------- #


def _polygon_area(polygon):
    area = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        area += x0 * y1 - x1 * y0
    return abs(area) / 2.0


def _point_on_or_inside(x, y, polygon, tolerance=1e-6):
    if point_in_polygon(x, y, polygon):
        return True
    for index, (ax, ay) in enumerate(polygon):
        bx, by = polygon[(index + 1) % len(polygon)]
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-12:
            if math.hypot(x - ax, y - ay) <= tolerance:
                return True
            continue
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
        if math.hypot(x - (ax + t * dx), y - (ay + t * dy)) <= tolerance:
            return True
    return False


def test_pitch_projection_does_not_degenerate():
    box = OrientedBox(
        center=Vec3(0.0, 0.0, 0.0),
        half_extent=Vec3(2.0, 1.0, 0.5),
        rotation=Rotation(pitch_deg=90.0),
    )
    hull = ground_footprint_polygon(box)
    assert len(hull) == 4
    xs = sorted({round(p[0], 6) for p in hull})
    ys = sorted({round(p[1], 6) for p in hull})
    # Local x (±2) rotates into world z; only local z (±0.5) and y (±1) remain.
    assert xs == pytest.approx([-0.5, 0.5])
    assert ys == pytest.approx([-1.0, 1.0])
    assert _polygon_area(hull) == pytest.approx(2.0)


def test_roll_projection_does_not_degenerate():
    box = OrientedBox(
        center=Vec3(0.0, 0.0, 0.0),
        half_extent=Vec3(2.0, 1.0, 0.5),
        rotation=Rotation(roll_deg=90.0),
    )
    hull = ground_footprint_polygon(box)
    assert len(hull) == 4
    xs = sorted({round(p[0], 6) for p in hull})
    ys = sorted({round(p[1], 6) for p in hull})
    assert xs == pytest.approx([-2.0, 2.0])
    assert ys == pytest.approx([-0.5, 0.5])
    assert _polygon_area(hull) == pytest.approx(4.0)


def test_footprint_hull_contains_all_eight_vertices():
    rng = [
        Rotation(pitch_deg=30.0, yaw_deg=45.0, roll_deg=20.0),
        Rotation(pitch_deg=-25.0, yaw_deg=10.0, roll_deg=60.0),
        Rotation(pitch_deg=15.0, yaw_deg=-70.0, roll_deg=-35.0),
    ]
    for rotation in rng:
        box = OrientedBox(
            center=Vec3(3.0, -4.0, 5.8),
            half_extent=Vec3(2.5, 1.0, 0.7),
            rotation=rotation,
        )
        hull = ground_footprint_polygon(box)
        assert 4 <= len(hull) <= 6
        for vertex in box.vertices():
            assert _point_on_or_inside(vertex.x, vertex.y, hull)
        # bottom-face projection (old behaviour) is a subset of the true hull
        bottom = [
            (box.center + box.rotation.rotate(Vec3(sx * 2.5, sy * 1.0, -0.7)))
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
        ]
        for point in bottom:
            assert _point_on_or_inside(point.x, point.y, hull)
        assert _polygon_area(hull) >= _polygon_area([(p.x, p.y) for p in bottom]) - 1e-6


def test_footprint_hull_is_consistent_with_yaw_only_rectangle():
    box = OrientedBox(
        center=Vec3(10.0, 20.0, 5.0),
        half_extent=Vec3(2.5, 1.0, 0.7),
        rotation=Rotation(yaw_deg=90.0),
    )
    hull = ground_footprint_polygon(box)
    assert len(hull) == 4
    assert sorted({round(p[0], 6) for p in hull}) == pytest.approx([9.0, 11.0])
    assert sorted({round(p[1], 6) for p in hull}) == pytest.approx([17.5, 22.5])


def test_non_obstacle_sensor_without_box_does_not_block_scene_completeness():
    sensor = FakeActor(
        5,
        type_id="sensor.other.collision",
        role_name="vln_collision",
        box=FakeBox(0.0, 0.0, 0.0, -1.0, 1.0, 1.0),
    )
    spectator = FakeActor(
        20,
        type_id="spectator",
        role_name="",
        box=FakeBox(0.0, 0.0, 0.0, -1.0, 1.0, 1.0),
    )
    snapshot = _snapshot(FakeWorld([_ego(), sensor, spectator]))
    by_id = {item.actor_id: item for item in snapshot.actors}
    assert by_id[5].kind == "SENSOR"
    assert by_id[5].status == "UNKNOWN"
    assert by_id[5].counts_as_obstacle() is False
    assert by_id[20].kind == "SPECTATOR"
    assert by_id[20].status == "UNKNOWN"
    assert by_id[20].counts_as_obstacle() is False
    assert snapshot.collection_status.actors == "COMPLETE"
    assert snapshot.collection_status.overall == "COMPLETE"


def test_unknown_actor_ids_do_not_collide():
    first = FakeActor(None, type_id="vehicle.audi.a2", role_name="a", x=0.0, y=0.0)
    second = FakeActor(None, type_id="vehicle.audi.a2", role_name="a", x=1.0, y=1.0)
    snapshot = _snapshot(FakeWorld([_ego(), first, second]))
    assert len(snapshot.actors) == 2
    assert all(item.actor_id is None for item in snapshot.actors)
    assert all(item.identity_status == "UNKNOWN" for item in snapshot.actors)
    keys = [item.identity_key for item in snapshot.actors]
    assert len(keys) == len(set(keys))
    assert snapshot.collection_status.actors == "PARTIAL"
    probe_ids = [obj.object_id for obj in to_scene_objects(snapshot) if obj.object_id.startswith("actor:")]
    obstacle_ids = [obj.object_id for obj in to_unknown_obstacles(snapshot)]
    assert len(probe_ids) == len(set(probe_ids))
    assert len(obstacle_ids) == len(set(obstacle_ids))


def test_environment_item_failure_and_missing_id_are_not_hidden():
    good = FakeEnvironmentObject(10, "good", "Static", x=0.0, y=0.0)
    bad = FakeEnvironmentObject(
        11,
        "bad",
        "Static",
        box=FakeBox(0.0, 0.0, 5.8, -1.0, 1.0, 1.0),
    )
    no_id_a = FakeEnvironmentObject(None, "no_id_a", "Static", x=2.0, y=0.0)
    no_id_b = FakeEnvironmentObject(None, "no_id_b", "Static", x=3.0, y=0.0)
    snapshot = _snapshot(
        FakeWorld([_ego()], environment_objects=[good, bad, no_id_a, no_id_b])
    )
    ids = [item.object_id for item in snapshot.static_obstacles]
    assert "10" in ids and "11" in ids
    assert len(ids) == len(set(ids))
    assert "unknown-env:2" in ids and "unknown-env:3" in ids
    bad_record = next(item for item in snapshot.static_obstacles if item.object_id == "11")
    assert bad_record.status == "UNKNOWN"
    assert bad_record.world_box is None
    assert bad_record.errors
    assert snapshot.collection_status.static_objects == "PARTIAL"
    assert snapshot.collection_status.overall == "PARTIAL"
    assert any("environment object 11" in error for error in snapshot.collection_status.errors)


def test_obstacle_bbox_rotation_is_yaw_pitch_roll():
    actor = FakeActor(
        5,
        type_id="vehicle.test",
        role_name="other",
        x=0.0,
        y=0.0,
        yaw=20.0,
    )
    actor._transform.rotation = FakeRotation(pitch=10.0, yaw=20.0, roll=30.0)
    snapshot = _snapshot(FakeWorld([_ego(), actor]))
    record = next(item for item in snapshot.actors if item.actor_id == 5)
    assert record.world_rotation.as_list() == [10.0, 20.0, 30.0]
    obstacle = next(item for item in to_unknown_obstacles(snapshot) if item.object_id == "actor:5")
    # Existing Obstacle consumer expects [yaw, pitch, roll].
    assert obstacle.bbox_rotation_deg == (20.0, 10.0, 30.0)
    payload = to_planning_payload(snapshot)
    assert payload["rotation_order"]["snapshot_rotation_deg"].startswith("pitch")
    assert payload["rotation_order"]["obstacle_bbox_rotation_deg"].startswith("yaw")
