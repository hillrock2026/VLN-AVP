"""CAP-16.03.06-02-PREP offline tests for Alignment scene preflight.

All fixtures are synthetic. No CARLA server, RPC, tick, apply_control, Kernel
session, permit or vehicle motion is created. The live capture wrapper is only
exercised against the duck-typed fake world already used by the scene snapshot
tests; that fake raises if a write API is called.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import alignment_scene_preflight as preflight
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.north_corridor_inventory import (
    OrientedBox,
    Rotation,
    Vec3,
    world_box_from_local,
)
from vln.carla.scene_snapshot import (
    COLLECTION_COMPLETE,
    COORDINATE_FRAME,
    KIND_STATIC_PROP,
    KIND_VEHICLE,
    OCCUPANCY_UNKNOWN,
    SECTION_COMPLETE,
    SECTION_UNKNOWN,
    UNITS,
    ActorRecord,
    CollectionStatus,
    EgoState,
    GeometryEvidence,
    OccupancyEvidence,
    RoadTopology,
    SceneSnapshot,
    StaticObstacle,
    ground_footprint_polygon,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
FRAME = 100
MAP_NAME = "Carla/Maps/TestMap"
CAPTURED_AT = "2026-12-04T00:00:00Z"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


SCENE_TESTS = _load_module(
    "cap16_0306_scene_fixtures", REPO_ROOT / "tests" / "vln" / "test_scene_snapshot.py"
)


# --------------------------------------------------------------------------- #
# Synthetic snapshot helpers
# --------------------------------------------------------------------------- #


def _ego_state(
    *,
    x: float = -4.0,
    y: float = -16.5,
    yaw_deg: float = -90.0,
    speed_mps: float = 0.0,
    bbox: bool = True,
    frame: int = FRAME,
    half_length: float = 2.503,
    half_width: float = 0.94,
    length_m: float | None = None,
    width_m: float | None = None,
) -> EgoState:
    box = None
    footprint = ()
    length = width = height = None
    box_status = SECTION_UNKNOWN
    if bbox:
        box = OrientedBox(
            center=Vec3(x, y, 5.8),
            half_extent=Vec3(half_length, half_width, 0.7),
            rotation=Rotation(0.0, yaw_deg, 0.0),
        )
        footprint = ground_footprint_polygon(box)
        length = 2.0 * half_length if length_m is None else length_m
        width = 2.0 * half_width if width_m is None else width_m
        height = 1.4
        box_status = SECTION_COMPLETE
    return EgoState(
        available=True,
        actor_id=7,
        role_name="vln_ego_test",
        type_id="vehicle.dodge.charger",
        world_location=Vec3(x, y, 5.8),
        world_rotation=Rotation(0.0, yaw_deg, 0.0),
        linear_velocity=Vec3(speed_mps, 0.0, 0.0),
        angular_velocity=Vec3(0.0, 0.0, 0.0),
        acceleration=Vec3(0.0, 0.0, 0.0),
        speed_mps=speed_mps,
        bounding_box=box,
        bounding_box_status=box_status,
        ground_footprint=footprint,
        length_m=length,
        width_m=width,
        height_m=height,
        waypoint=None,
        lane_samples=(),
        frame=frame,
        captured_at_utc=CAPTURED_AT,
        source="synthetic test ego",
    )


def _road_topology(
    *,
    map_name: str = MAP_NAME,
    available: bool = True,
    frame: int = FRAME,
) -> RoadTopology:
    return RoadTopology(
        map_name=map_name,
        map_available=available,
        projection_lane_type="Driving",
        topology_segment_count=3,
        ego_waypoint=None,
        ego_lane_samples=(),
        adjacent_lanes=(),
        drivable_area_status="TOPOLOGY_ONLY_NOT_VERIFIED",
        limitations=(),
        errors=(),
        captured_at_utc=CAPTURED_AT,
        frame=frame,
    )


def _collection_status(
    *,
    overall: str = COLLECTION_COMPLETE,
    frame_start: int = FRAME,
    frame_end: int = FRAME,
) -> CollectionStatus:
    return CollectionStatus(
        overall=overall,
        ego=SECTION_COMPLETE,
        actors=SECTION_COMPLETE,
        static_objects=SECTION_COMPLETE,
        road_topology=SECTION_COMPLETE,
        geometry=SECTION_COMPLETE,
        occupancy=OCCUPANCY_UNKNOWN,
        frame_start=frame_start,
        frame_end=frame_end,
        captured_at_utc=CAPTURED_AT,
        errors=(),
        warnings=(),
    )


def _snapshot(
    *,
    ego: EgoState | None = None,
    actors: tuple[ActorRecord, ...] = (),
    dynamic: tuple[ActorRecord, ...] = (),
    static: tuple[StaticObstacle, ...] = (),
    overall: str = COLLECTION_COMPLETE,
    frame_start: int = FRAME,
    frame_end: int = FRAME,
    map_available: bool = True,
    map_name: str = MAP_NAME,
) -> SceneSnapshot:
    return SceneSnapshot(
        snapshot_id=f"snap-{frame_start}",
        timestamp_utc=CAPTURED_AT,
        world_identity={
            "map_name": map_name,
            "frame_start": frame_start,
            "frame_end": frame_end,
            "sim_time_s": 1.0,
        },
        coordinate_frame=COORDINATE_FRAME,
        units=UNITS,
        ego_state=ego or _ego_state(),
        actors=actors,
        dynamic_obstacles=dynamic,
        static_obstacles=static,
        road_topology=_road_topology(
            map_name=map_name, available=map_available, frame=frame_start
        ),
        geometry_evidence=GeometryEvidence(
            available=True,
            environment_objects_total=len(static),
            environment_objects_selected=len(static),
            level_bounding_box_count=0,
            actor_world_box_count=len(actors),
            region=None,
            sources=("synthetic",),
            errors=(),
            limitations=(),
        ),
        occupancy_evidence=OccupancyEvidence(
            status=OCCUPANCY_UNKNOWN,
            decision=None,
            reason="synthetic preflight test",
            sources=(),
            limitations=(),
        ),
        collection_status=_collection_status(
            overall=overall, frame_start=frame_start, frame_end=frame_end
        ),
        source_provenance={"collector": "synthetic test fixture"},
    )


def _actor(
    *,
    actor_id: int = 11,
    x: float = -4.0,
    y: float = -18.0,
    yaw_deg: float = 0.0,
    kind: str = KIND_VEHICLE,
    geometry: bool = True,
    identity_status: str = SECTION_COMPLETE,
    frame: int = FRAME,
) -> ActorRecord:
    box = None
    footprint = ()
    status = SECTION_UNKNOWN
    if geometry:
        box = OrientedBox(
            center=Vec3(x, y, 0.7),
            half_extent=Vec3(0.5, 0.5, 0.7),
            rotation=Rotation(0.0, yaw_deg, 0.0),
        )
        footprint = ground_footprint_polygon(box)
        status = SECTION_COMPLETE
    return ActorRecord(
        actor_id=actor_id,
        identity_status=identity_status,
        record_index=actor_id,
        type_id="vehicle.test",
        role_name="test_actor",
        kind=kind,
        is_alive=True,
        status=status,
        world_location=Vec3(x, y, 0.7),
        world_rotation=Rotation(0.0, yaw_deg, 0.0),
        local_box_center=Vec3(0.0, 0.0, 0.0),
        local_half_extent=Vec3(0.5, 0.5, 0.7) if geometry else None,
        local_box_rotation=Rotation(),
        world_box=box,
        ground_footprint=footprint,
        linear_velocity=Vec3(0.0, 0.0, 0.0),
        angular_velocity=Vec3(0.0, 0.0, 0.0),
        acceleration=Vec3(0.0, 0.0, 0.0),
        speed_mps=0.0,
        relative_to_ego=None,
        physics_control_available=None,
        frame=frame,
        captured_at_utc=CAPTURED_AT,
        source="synthetic test actor",
    )


def _static(
    *,
    object_id: str = "wall-1",
    x: float = -4.0,
    y: float = -18.0,
    hx: float = 0.5,
    hy: float = 0.5,
    geometry: bool = True,
    frame: int = FRAME,
) -> StaticObstacle:
    box = None
    footprint = ()
    status = SECTION_UNKNOWN
    if geometry:
        box = OrientedBox(
            center=Vec3(x, y, 0.7),
            half_extent=Vec3(hx, hy, 0.7),
            rotation=Rotation(),
        )
        footprint = ground_footprint_polygon(box)
        status = SECTION_COMPLETE
    return StaticObstacle(
        object_id=object_id,
        name=object_id,
        object_type="wall",
        kind=KIND_STATIC_PROP,
        source_api="synthetic",
        status=status,
        transform_location=Vec3(x, y, 0.7),
        transform_rotation=Rotation(),
        world_box=box,
        ground_footprint=footprint,
        frame=frame,
        captured_at_utc=CAPTURED_AT,
    )


def _config_payload(
    *,
    missing_physics: bool = False,
    missing_fields: tuple[str, ...] = (),
    actor_id: int = 7,
    blueprint: str = "vehicle.dodge.charger",
    map_name: str = MAP_NAME,
    synchronous: bool = True,
) -> dict:
    physics = None
    if not missing_physics:
        wheel = {
            "index": 0,
            "wheel_index_raw": 0,
            "max_steer_angle_deg": 70.0,
            "affected_by_steering": True,
        }
        physics = {
            "wheels": [wheel] * 4,
            "steering_curve": [{"x": 0.0, "y": 1.0}],
            "use_sweep_wheel_collision": False,
            "mass_raw": 1000.0,
        }
    configuration = {
        "vehicle_type_id": blueprint,
        "physics_control": physics,
        "world_settings": {
            "synchronous_mode": synchronous,
            "fixed_delta_seconds_s": 0.05,
        },
        "map_name": map_name,
        "controller_parameters": {"law": "test"},
    }
    return {
        "configuration": configuration,
        "configuration_hash": "hash-1",
        "missing_fields": list(missing_fields),
        "vehicle_actor_id": actor_id,
        "vehicle_blueprint_id": blueprint,
    }


def _target():
    return bay03_alignment_target(task_id="cap16-0306-prep")


def _envelope(direction: str, *, yaw: float = 3.0, forward: float = 0.4):
    return preflight.SteeringEnvelope(
        direction=direction,
        yaw_delta_deg=yaw,
        forward_m=forward,
        samples=5,
    )


def _preflight_config(**overrides):
    kwargs = {
        "positive_envelope": _envelope(preflight.ENVELOPE_POSITIVE),
        "negative_envelope": _envelope(preflight.ENVELOPE_NEGATIVE),
        "stopping_decel_mps2": 0.5,
        "max_speed_mps": 0.15,
        "trackability_assumption": (
            preflight.TRACKABILITY_UNVERIFIED_BOUND_ONLY
        ),
        "dynamic_uncertainty_m": 0.5,
        "dynamic_obstacle_clearance_m": 0.3,
        "max_forward_scan_m": 8.0,
        "forward_scan_step_m": 0.25,
    }
    kwargs.update(overrides)
    return preflight.AlignmentPreflightConfig(**kwargs)


def _capture(
    snapshot: SceneSnapshot,
    *,
    config: dict | None = None,
    expected_frame: int | None = FRAME,
    expected_map: str | None = MAP_NAME,
):
    return preflight.build_alignment_scene_capture(
        snapshot,
        vehicle_configuration=(
            _config_payload() if config is None else config
        ),
        expected_frame=expected_frame,
        expected_map_name=expected_map,
    )


def _statuses(assessment) -> set[str]:
    return {check.name: check.status for check in assessment.checks}


def _reasons(assessment) -> set[str]:
    return set(assessment.reasons)


# --------------------------------------------------------------------------- #
# Capture and association
# --------------------------------------------------------------------------- #


def test_capture_associates_live_ego_frame_map_and_vehicle_configuration():
    capture = _capture(_snapshot())
    assert capture.capture_status == preflight.CAPTURE_COMPLETE
    assert capture.frame_consistency == preflight.CAPTURE_COMPLETE
    assert capture.map_identity_status == preflight.CAPTURE_COMPLETE
    assert capture.ego.actor_id == 7
    assert capture.association["ego_actor_id"] == 7
    assert capture.association["vehicle_actor_id"] == 7
    assert capture.association["vehicle_configuration_hash"] == "hash-1"
    assert capture.association["frame_start"] == FRAME
    assert capture.association["map_name"] == MAP_NAME
    assert capture.association["vehicle_blueprint_id"] == (
        "vehicle.dodge.charger"
    )


def test_frame_mismatch_is_invalid_and_assessment_is_unknown():
    snapshot = _snapshot(frame_start=FRAME, frame_end=FRAME + 1)
    capture = _capture(snapshot)
    assert capture.frame_consistency == preflight.CAPTURE_INVALID
    assert capture.capture_status == preflight.CAPTURE_INVALID

    assessment = preflight.assess_alignment_region(
        capture, _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "FRAME_MISMATCH" in _reasons(assessment)
    assert _statuses(assessment)["capture"] == preflight.CHECK_INVALID


def test_actor_frame_mismatch_fails_closed():
    actor = _actor(frame=FRAME - 1)
    snapshot = _snapshot(actors=(actor,), dynamic=(actor,))
    assessment = preflight.assess_alignment_region(
        _capture(snapshot), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "ACTOR_FRAME_MISMATCH" in _reasons(assessment)


def test_actor_identity_unknown_near_ego_is_unknown():
    actor = _actor(identity_status=SECTION_UNKNOWN)
    snapshot = _snapshot(actors=(actor,), dynamic=())
    assessment = preflight.assess_alignment_region(
        _capture(snapshot), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "ACTOR_IDENTITY_UNKNOWN" in _reasons(assessment)


def test_world_space_bounding_box_transformation_matches_world_box():
    box = world_box_from_local(
        Vec3(1.0, 0.0, 0.0),
        Vec3(0.5, 0.25, 0.5),
        location=Vec3(10.0, 20.0, 5.8),
        rotation=Rotation(0.0, 90.0, 0.0),
    )
    expected = ground_footprint_polygon(box)
    assert box.center.x == pytest.approx(10.0)
    assert box.center.y == pytest.approx(21.0)
    assert len(expected) == 4
    xs = sorted({round(x, 6) for x, _ in expected})
    ys = sorted({round(y, 6) for _, y in expected})
    assert xs == [9.75, 10.25]
    assert ys == [20.5, 21.5]

    actor = _actor(geometry=False)
    actor = ActorRecord(
        **{
            **actor.__dict__,
            "world_box": box,
            "ground_footprint": (),
            "status": SECTION_COMPLETE,
        }
    )
    assert preflight._actor_polygon(actor) == expected


def test_ego_footprint_extraction_and_dimension_mismatch():
    capture = _capture(_snapshot())
    assessment = preflight.assess_alignment_region(
        capture, _target(), _preflight_config()
    )
    assert _statuses(assessment)["ego_footprint"] == preflight.CHECK_PASS

    mismatched = _snapshot(
        ego=_ego_state(
            half_length=2.25,
            half_width=0.75,
            length_m=4.5,
            width_m=1.5,
        )
    )
    capture = _capture(mismatched)
    assessment = preflight.assess_alignment_region(
        capture, _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_BLOCKED
    assert "FOOTPRINT_CONFIGURATION_MISMATCH" in _reasons(assessment)


def test_missing_ego_bbox_fails_closed():
    snapshot = _snapshot(ego=_ego_state(bbox=False))
    assessment = preflight.assess_alignment_region(
        _capture(snapshot), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "EGO_BBOX_UNKNOWN" in _reasons(assessment)


# --------------------------------------------------------------------------- #
# Clearance and region
# --------------------------------------------------------------------------- #


def test_clean_declared_envelopes_pass():
    assessment = preflight.assess_alignment_region(
        _capture(_snapshot()), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_PASS
    assert assessment.reasons == ()
    assert set(assessment.envelopes) == {
        preflight.ENVELOPE_POSITIVE,
        preflight.ENVELOPE_NEGATIVE,
    }
    for name in assessment.envelopes:
        assert _statuses(assessment)[f"{name.lower()}_region"] == preflight.CHECK_PASS
        assert _statuses(assessment)[f"{name.lower()}_boundary"] == preflight.CHECK_PASS
        assert _statuses(assessment)[f"{name.lower()}_static"] == preflight.CHECK_PASS
    assert "does not certify" in " ".join(assessment.non_claims)


def test_static_obstacle_clearance_blocks():
    obstacle = _static(x=-4.0, y=-18.0, hx=0.5, hy=0.5)
    snapshot = _snapshot(static=(obstacle,))
    assessment = preflight.assess_alignment_region(
        _capture(snapshot), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_BLOCKED
    assert "STATIC_OBSTACLE_CLEARANCE" in _reasons(assessment)


def test_unknown_static_obstacle_geometry_propagates_unknown():
    obstacle = _static(x=-4.0, y=-18.0, geometry=False)
    snapshot = _snapshot(static=(obstacle,))
    assessment = preflight.assess_alignment_region(
        _capture(snapshot), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "STATIC_OBSTACLE_GEOMETRY_UNKNOWN" in _reasons(assessment)


def test_dynamic_obstacle_inside_envelope_blocks():
    actor = _actor(actor_id=21, x=-4.0, y=-17.19)
    snapshot = _snapshot(actors=(actor,), dynamic=(actor,))
    assessment = preflight.assess_alignment_region(
        _capture(snapshot), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_BLOCKED
    assert "DYNAMIC_OBSTACLE_IN_ENVELOPE" in _reasons(assessment)


def test_dynamic_obstacle_unknown_geometry_is_unknown():
    actor = _actor(actor_id=22, x=-4.0, y=-17.19, geometry=False)
    snapshot = _snapshot(actors=(actor,), dynamic=(actor,))
    assessment = preflight.assess_alignment_region(
        _capture(snapshot), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "DYNAMIC_OBSTACLE_GEOMETRY_UNKNOWN" in _reasons(assessment)


def test_envelope_outside_declared_region_is_infeasible():
    config = _preflight_config(
        positive_envelope=_envelope(
            preflight.ENVELOPE_POSITIVE, yaw=0.0, forward=8.0
        )
    )
    assessment = preflight.assess_alignment_region(
        _capture(_snapshot()), _target(), config
    )
    assert assessment.outcome == preflight.PREFLIGHT_INFEASIBLE
    assert "ENVELOPE_OUTSIDE_REGION" in _reasons(assessment)


def test_ego_outside_region_blocks():
    snapshot = _snapshot(ego=_ego_state(x=-10.0, y=-17.19))
    assessment = preflight.assess_alignment_region(
        _capture(snapshot), _target(), _preflight_config()
    )
    # The declared envelopes also leave the region from that pose, so the
    # structural outcome is INFEASIBLE; the concrete ego violation is still
    # recorded in the reasons.
    assert assessment.outcome == preflight.PREFLIGHT_INFEASIBLE
    assert "EGO_OUTSIDE_EXPERIMENT_REGION" in _reasons(assessment)


# --------------------------------------------------------------------------- #
# Vehicle configuration and stopping distance
# --------------------------------------------------------------------------- #


def test_missing_physics_configuration_is_unknown():
    config = _config_payload(
        missing_physics=True, missing_fields=("physics_control",)
    )
    assessment = preflight.assess_alignment_region(
        _capture(_snapshot(), config=config), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "VEHICLE_PHYSICS_CONFIGURATION_MISSING" in _reasons(assessment)
    assert "CAPTURE_INCOMPLETE" in _reasons(assessment)


def test_missing_stopping_deceleration_is_unknown():
    config = _preflight_config(stopping_decel_mps2=None)
    assessment = preflight.assess_alignment_region(
        _capture(_snapshot()), _target(), config
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "STOPPING_DECELERATION_UNVERIFIED" in _reasons(assessment)


def test_insufficient_stopping_distance_blocks():
    # The declared envelopes barely move (0.05 m) so the static clearance
    # remains valid; the unverified high speed cap is what exceeds the
    # available distance to the painted bay boundary.
    config = _preflight_config(
        positive_envelope=_envelope(
            preflight.ENVELOPE_POSITIVE, yaw=0.0, forward=0.05
        ),
        negative_envelope=_envelope(
            preflight.ENVELOPE_NEGATIVE, yaw=0.0, forward=0.05
        ),
        stopping_decel_mps2=0.1,
        max_speed_mps=0.5,
    )
    assessment = preflight.assess_alignment_region(
        _capture(_snapshot()), _target(), config
    )
    assert assessment.outcome == preflight.PREFLIGHT_BLOCKED
    assert "INSUFFICIENT_STOPPING_DISTANCE" in _reasons(assessment)


def test_stopping_scan_horizon_without_evidence_is_unknown():
    config = _preflight_config(
        positive_envelope=_envelope(
            preflight.ENVELOPE_POSITIVE, yaw=0.0, forward=0.05
        ),
        negative_envelope=_envelope(
            preflight.ENVELOPE_NEGATIVE, yaw=0.0, forward=0.05
        ),
        max_forward_scan_m=1.0,
        forward_scan_step_m=0.25,
    )
    # Facing north, away from the bay, with no obstacle in the short scan.
    snapshot = _snapshot(ego=_ego_state(yaw_deg=90.0))
    assessment = preflight.assess_alignment_region(
        _capture(snapshot), _target(), config
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "STOPPING_DISTANCE_SCAN_HORIZON" in _reasons(assessment)


def test_vehicle_actor_id_and_blueprint_mismatch_block():
    payload = _config_payload(actor_id=99, blueprint="vehicle.other")
    assessment = preflight.assess_alignment_region(
        _capture(_snapshot(), config=payload), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_BLOCKED
    assert "VEHICLE_ACTOR_ID_MISMATCH" in _reasons(assessment)


def test_non_synchronous_world_blocks():
    payload = _config_payload(synchronous=False)
    assessment = preflight.assess_alignment_region(
        _capture(_snapshot(), config=payload), _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_BLOCKED
    assert "WORLD_NOT_SYNCHRONOUS" in _reasons(assessment)


# --------------------------------------------------------------------------- #
# Fail-closed semantics
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("capture", [None, {}, "not-a-capture"])
def test_malformed_capture_is_unknown(capture):
    assessment = preflight.assess_alignment_region(
        capture, _target(), _preflight_config()
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "CAPTURE_MISSING_NOT_ALIGNMENT_CAPTURE" in _reasons(assessment)


def test_malformed_target_or_config_is_unknown():
    capture = _capture(_snapshot())
    target_assessment = preflight.assess_alignment_region(
        capture, None, _preflight_config()
    )
    assert target_assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "TARGET_INVALID" in _reasons(target_assessment)

    config_assessment = preflight.assess_alignment_region(
        capture, _target(), None
    )
    assert config_assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "PREFLIGHT_CONFIG_INVALID" in _reasons(config_assessment)


def test_unknown_never_becomes_pass():
    obstacle = _static(x=-4.0, y=-18.0, geometry=False)
    assessment = preflight.assess_alignment_region(
        _capture(_snapshot(static=(obstacle,))), _target(), _preflight_config()
    )
    assert assessment.outcome != preflight.PREFLIGHT_PASS
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN


def test_declared_bound_trackability_is_explicit():
    config = _preflight_config(
        trackability_assumption="MEASURED"
    )
    assessment = preflight.assess_alignment_region(
        _capture(_snapshot()), _target(), config
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert (
        "TRACKABILITY_ASSUMPTION_NOT_DECLARED_AS_BOUND"
        in _reasons(assessment)
    )


# --------------------------------------------------------------------------- #
# Live wrapper: synthetic fake world, no CARLA, no motion
# --------------------------------------------------------------------------- #


class _PhysicsActor(SCENE_TESTS.FakeActor):
    def get_physics_control(self):
        wheel = SimpleNamespace(
            wheel_index=0,
            max_steer_angle=70.0,
            affected_by_steering=True,
            affected_by_brake=True,
            affected_by_engine=False,
            axle_type=0,
            wheel_radius=30.0,
            wheel_width=30.0,
            cornering_stiffness=1000.0,
        )
        return SimpleNamespace(
            wheels=[wheel] * 4,
            steering_curve=[SimpleNamespace(x=0.0, y=1.0)],
            use_sweep_wheel_collision=False,
            mass=1000.0,
            drag_coefficient=0.3,
        )


class _NoWriteWorld(SCENE_TESTS.FakeWorld):
    def tick(self, *args, **kwargs):
        raise AssertionError("capture must not call world.tick")

    def apply_settings(self, *args, **kwargs):
        raise AssertionError("capture must not call world.apply_settings")

    def get_actor(self, actor_id):
        return next(
            actor for actor in self._actors if getattr(actor, "id", None) == actor_id
        )


def _fake_carla_module():
    module = SCENE_TESTS.FakeCarlaModule()
    module.__version__ = "0.10.0"
    return module


def test_live_capture_wrapper_is_read_only():
    ego_actor = _PhysicsActor(
        1,
        type_id="vehicle.dodge.charger",
        role_name="vln_ego_test",
        x=-4.0,
        y=-17.19,
        z=5.8,
        yaw=-90.0,
    )
    waypoint = SCENE_TESTS.FakeWaypoint(
        7, -2, 12.5, x=-4.0, y=-17.19, yaw=-90.0
    )
    world = _NoWriteWorld(
        actors=[ego_actor],
        carla_map=SCENE_TESTS.FakeMap(
            name=MAP_NAME, ego_waypoint=waypoint, topology_segments=3
        ),
        frame=FRAME,
    )
    # The fake has no apply_control; add one that fails loudly if ever called.
    ego_actor.apply_control = lambda control: (_ for _ in ()).throw(
        AssertionError("capture must not call apply_control")
    )

    capture = preflight.capture_alignment_scene(
        world,
        _fake_carla_module(),
        ego=ego_actor,
        expected_frame=FRAME,
        expected_map_name=MAP_NAME,
        captured_at_utc=CAPTURED_AT,
        static_region_radius_m=10.0,
        fixed_dt=0.05,
        controller_parameters={"law": "synthetic"},
        run_id="synthetic-preflight",
    )

    assert capture.ego.actor_id == 1
    assert capture.frame_consistency == preflight.CAPTURE_COMPLETE
    assert capture.vehicle_configuration is not None
    assert capture.vehicle_configuration["configuration_hash"]
    assert capture.association["vehicle_actor_id"] == 1
    assert capture.association["vehicle_blueprint_id"] == (
        "vehicle.dodge.charger"
    )

# --------------------------------------------------------------------------- #
# Open-region mode (no bay assumption)
# --------------------------------------------------------------------------- #


def _open_config(**overrides):
    kwargs = {
        "positive_envelope": _envelope(preflight.ENVELOPE_POSITIVE),
        "negative_envelope": _envelope(preflight.ENVELOPE_NEGATIVE),
        "stopping_decel_mps2": 0.5,
        "max_speed_mps": 0.15,
        "trackability_assumption": (
            preflight.TRACKABILITY_UNVERIFIED_BOUND_ONLY
        ),
        "dynamic_uncertainty_m": 0.5,
        "dynamic_obstacle_clearance_m": 0.3,
        "required_obstacle_clearance_m": 0.2,
        "max_forward_scan_m": 8.0,
        "forward_scan_step_m": 0.25,
    }
    kwargs.update(overrides)
    return preflight.AlignmentPreflightConfig(**kwargs)


def _open_assess(capture, config=None, **bounds):
    region = {
        "x_min": -5.0,
        "x_max": -3.0,
        "y_min": -19.0,
        "y_max": -15.0,
    }
    region.update(bounds)
    return preflight.assess_open_region(
        capture,
        x_min=region["x_min"],
        x_max=region["x_max"],
        y_min=region["y_min"],
        y_max=region["y_max"],
        footprint=_target().footprint,
        config=_open_config() if config is None else config,
        expected_frame=FRAME,
        expected_map_name=MAP_NAME,
    )


def test_open_region_clean_passes_with_verified_deceleration_and_speed():
    assessment = _open_assess(_capture(_snapshot()))
    assert assessment.outcome == preflight.PREFLIGHT_PASS
    assert assessment.reasons == ()
    assert _statuses(assessment)["open_region"] == preflight.CHECK_PASS
    assert _statuses(assessment)["stopping_distance"] == preflight.CHECK_PASS
    for name in (preflight.ENVELOPE_POSITIVE, preflight.ENVELOPE_NEGATIVE):
        assert _statuses(assessment)[f"{name.lower()}_static"] == preflight.CHECK_PASS
        assert _statuses(assessment)[f"{name.lower()}_dynamic"] == preflight.CHECK_PASS
    assert "no painted bay boundary" in " ".join(assessment.non_claims)


def test_open_region_missing_deceleration_is_unknown():
    config = _open_config(stopping_decel_mps2=None)
    assessment = _open_assess(_capture(_snapshot()), config=config)
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "STOPPING_DECELERATION_UNVERIFIED" in _reasons(assessment)


def test_open_region_requires_explicit_obstacle_clearance():
    config = _open_config(required_obstacle_clearance_m=None)
    assessment = _open_assess(_capture(_snapshot()), config=config)
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    # Envelope checks fall back to the production tolerance, but the stopping
    # check refuses to invent a clearance value.
    assert "OBSTACLE_CLEARANCE_UNVERIFIED" in _reasons(assessment)


def test_open_region_static_obstacle_blocks():
    obstacle = _static(x=-4.0, y=-18.0, hx=0.5, hy=0.5)
    assessment = _open_assess(_capture(_snapshot(static=(obstacle,))))
    assert assessment.outcome == preflight.PREFLIGHT_BLOCKED
    assert "STATIC_OBSTACLE_CLEARANCE" in _reasons(assessment)


def test_open_region_envelope_outside_region_is_infeasible():
    assessment = _open_assess(
        _capture(_snapshot()),
        y_min=-16.8,
        y_max=-15.0,
    )
    assert assessment.outcome == preflight.PREFLIGHT_INFEASIBLE
    assert "ENVELOPE_OUTSIDE_REGION" in _reasons(assessment)


def test_open_region_scan_horizon_is_unknown():
    config = _open_config(max_forward_scan_m=1.0, forward_scan_step_m=0.25)
    assessment = _open_assess(
        _capture(_snapshot()),
        config=config,
        x_min=-20.0,
        x_max=20.0,
        y_min=-30.0,
        y_max=20.0,
    )
    assert assessment.outcome == preflight.PREFLIGHT_UNKNOWN
    assert "STOPPING_DISTANCE_SCAN_HORIZON" in _reasons(assessment)
