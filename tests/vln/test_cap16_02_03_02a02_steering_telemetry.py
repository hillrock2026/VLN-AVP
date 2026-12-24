"""CAP-16-02-03-02A-02: per-tick steering telemetry recorder tests.

All tests are offline: fake CARLA objects are used for the telemetry module and
the real Entry/Alignment drive loops are exercised with stubbed CARLA modules
and fake sessions/egos. No CARLA server, Kernel session, permit or motion is
created. The bridge test calls the internal request handler directly, which
performs no network I/O.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import steering_telemetry as telemetry
from vln.carla.kernel_bridge import CarlaExecutionBridge
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.learning.trajectory_skills import ingest

REPO_ROOT = Path(__file__).resolve().parents[2]


# ---------------------------------------------------------------------------
# Fake CARLA surface
# ---------------------------------------------------------------------------


class _Vector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


class _Rotation:
    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
        self.pitch, self.yaw, self.roll = float(pitch), float(yaw), float(roll)


class _Location:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


class _Transform:
    def __init__(self, x=0.0, y=0.0, z=0.0, yaw=0.0, pitch=0.0, roll=0.0):
        self.location = _Location(x, y, z)
        self.rotation = _Rotation(pitch, yaw, roll)


class _VehicleControl:
    def __init__(self, **kwargs):
        self.throttle = 0.0
        self.steer = 0.0
        self.brake = 0.0
        self.reverse = False
        self.hand_brake = False
        self.manual_gear_shift = False
        self.gear = 0
        self.__dict__.update(kwargs)


class _WheelLocationEnum:
    """Mirrors CARLA 0.10: FL_Wheel==Front_Wheel==0, FR_Wheel==Back_Wheel==1."""

    Front_Wheel = 0
    Back_Wheel = 1
    BL_Wheel = 2
    BR_Wheel = 3
    FL_Wheel = 0
    FR_Wheel = 1
    values = {
        0: SimpleNamespace(name="Front_Wheel"),
        1: SimpleNamespace(name="Back_Wheel"),
        2: SimpleNamespace(name="BL_Wheel"),
        3: SimpleNamespace(name="BR_Wheel"),
    }


def _fake_carla_module():
    module = types.ModuleType("carla")
    module.VehicleControl = _VehicleControl
    module.VehicleWheelLocation = _WheelLocationEnum
    module.Location = _Location
    module.Rotation = _Rotation
    module.Transform = _Transform
    module.Vector3D = _Vector
    return module


class _ActorSnapshot:
    def __init__(
        self,
        transform,
        velocity,
        angular=_Vector(0.0, 0.0, 0.0),
        acceleration=_Vector(0.0, 0.0, 0.0),
        error_on=None,
    ):
        self._transform = transform
        self._velocity = velocity
        self._angular = angular
        self._acceleration = acceleration
        self._error_on = error_on

    def _maybe(self, name, value):
        if self._error_on == name:
            raise RuntimeError(f"{name} failed")
        return value

    def get_transform(self):
        return self._maybe("get_transform", self._transform)

    def get_velocity(self):
        return self._maybe("get_velocity", self._velocity)

    def get_angular_velocity(self):
        return self._maybe("get_angular_velocity", self._angular)

    def get_acceleration(self):
        return self._maybe("get_acceleration", self._acceleration)


class _Snapshot:
    def __init__(self, frame, elapsed, actors=None):
        self.frame = frame
        self.timestamp = SimpleNamespace(elapsed_seconds=elapsed)
        self._actors = actors or {}
        self.find_calls = []

    def find(self, actor_id):
        self.find_calls.append(actor_id)
        return self._actors.get(actor_id)


class _World:
    def __init__(self, snapshot=None, *, snapshot_error=None):
        self._snapshot = snapshot
        self._snapshot_error = snapshot_error
        self.snapshot_calls = 0
        self.map = SimpleNamespace(name="Carla/Maps/TestMap")
        self.settings = SimpleNamespace(
            synchronous_mode=True,
            no_rendering_mode=False,
            fixed_delta_seconds=0.05,
            substepping=False,
            max_substeps=0,
        )

    def get_snapshot(self):
        self.snapshot_calls += 1
        if self._snapshot_error:
            raise RuntimeError(self._snapshot_error)
        return self._snapshot

    def get_map(self):
        return self.map

    def get_settings(self):
        return self.settings


class _Ego:
    def __init__(
        self,
        *,
        ego_id=7,
        transform=None,
        velocity=None,
        control=None,
        get_control_error=None,
        wheel_error=None,
        physics_error=None,
        with_physics=True,
        with_attributes=True,
        with_get_control=True,
    ):
        self.id = ego_id
        self.type_id = "vehicle.dodge.charger"
        if with_attributes:
            self.attributes = {"role_name": "test_ego", "color": "black"}
        self._transform = transform or _Transform(0.0, 0.0, 5.8, 0.0)
        self._velocity = velocity or _Vector(0.0, 0.0, 0.0)
        self._control = control or _VehicleControl()
        self._get_control_error = get_control_error
        self._wheel_error = wheel_error
        self._physics_error = physics_error
        self._with_physics = with_physics
        self._with_get_control = with_get_control
        self.wheel_calls = []

    def get_transform(self):
        return self._transform

    def get_velocity(self):
        return self._velocity

    def get_control(self):
        if self._get_control_error:
            raise RuntimeError(self._get_control_error)
        return self._control

    def get_wheel_steer_angle(self, location):
        if self._wheel_error:
            raise RuntimeError(self._wheel_error)
        self.wheel_calls.append(int(location))
        return 0.11 if int(location) == 0 else -0.22

    def get_physics_control(self):
        if self._physics_error:
            raise RuntimeError(self._physics_error)
        if not self._with_physics:
            raise AttributeError("physics control unavailable")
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
            wheels=[wheel, wheel, wheel, wheel],
            steering_curve=[SimpleNamespace(x=0.0, y=1.0), SimpleNamespace(x=10.0, y=1.0)],
            use_sweep_wheel_collision=False,
            mass=1000.0,
            drag_coefficient=0.3,
        )


def _response_fixture():
    ego = _Ego(
        transform=_Transform(1.0, 2.0, 5.8, 90.0),
        velocity=_Vector(3.0, 4.0, 12.0),
    )
    actor = _ActorSnapshot(
        transform=_Transform(1.0, 2.0, 5.8, 90.0),
        velocity=_Vector(3.0, 4.0, 12.0),
        angular=_Vector(0.1, 0.2, 0.3),
        acceleration=_Vector(0.4, 0.5, 0.6),
    )
    snapshot = _Snapshot(123, 6.15, {ego.id: actor})
    return ego, snapshot


def _pre_state(frame=100, sim_time=5.0, x=-4.0, y=-20.0, yaw_deg=180.0, speed=0.3):
    return {
        "x": x,
        "y": y,
        "z": 5.8,
        "yaw_deg": yaw_deg,
        "yaw_rad": math.radians(yaw_deg),
        "pitch": 0.0,
        "roll": 0.0,
        "speed": speed,
        "frame": frame,
        "sim_time": sim_time,
    }


# ---------------------------------------------------------------------------
# Response state: one snapshot, one actor snapshot
# ---------------------------------------------------------------------------


def test_response_state_is_anchored_to_one_snapshot_and_actor_frame():
    ego, snapshot = _response_fixture()
    world = _World(snapshot)

    response = telemetry.capture_response_state(world, ego)

    assert world.snapshot_calls == 1
    assert snapshot.find_calls == [ego.id]
    assert response["status"] == telemetry.STATUS_COMPLETE
    assert response["frame"] == 123
    assert response["sim_time_s"] == pytest.approx(6.15)
    assert response["transform"]["yaw_deg"] == pytest.approx(90.0)
    assert response["velocity_world_mps"] == {"x": 3.0, "y": 4.0, "z": 12.0}
    assert response["speed_3d_mps"] == pytest.approx(13.0)
    assert response["speed_horizontal_mps"] == pytest.approx(5.0)
    assert response["angular_velocity_world_deg_s"] == {
        "x": 0.1,
        "y": 0.2,
        "z": 0.3,
    }
    assert response["angular_velocity_unit"] == telemetry.ANGULAR_VELOCITY_RAW_UNIT
    assert response["angular_velocity_world_rad_s"]["x"] == pytest.approx(
        math.radians(0.1), abs=1e-6
    )
    assert response["angular_velocity_world_rad_s"]["y"] == pytest.approx(
        math.radians(0.2), abs=1e-6
    )
    assert response["angular_velocity_world_rad_s"]["z"] == pytest.approx(
        math.radians(0.3), abs=1e-6
    )
    assert (
        response["angular_velocity_rad_s_unit"]
        == telemetry.ANGULAR_VELOCITY_RAD_S_UNIT
    )
    assert response["acceleration_world_mps2"] == {
        "x": 0.4,
        "y": 0.5,
        "z": 0.6,
    }
    assert response["errors"] == []


def test_response_state_records_unknown_when_snapshot_unavailable():
    ego, _ = _response_fixture()
    world = _World(snapshot_error="server unavailable")

    response = telemetry.capture_response_state(world, ego)

    assert response["status"] == telemetry.STATUS_UNAVAILABLE
    assert response["frame"] is None
    assert response["sim_time_s"] is None
    assert response["transform"] is None
    assert response["velocity_world_mps"] is None
    assert response["speed_3d_mps"] is None
    assert any("get_snapshot" in item for item in response["errors"])


def test_response_state_records_unknown_when_actor_missing():
    ego, _ = _response_fixture()
    world = _World(_Snapshot(500, 7.0, {}))

    response = telemetry.capture_response_state(world, ego)

    assert response["status"] == telemetry.STATUS_PARTIAL
    assert response["frame"] == 500
    assert response["transform"] is None
    assert "actor_not_present_in_snapshot" in response["errors"]


def test_response_state_does_not_fabricate_failed_actor_reads():
    ego, _ = _response_fixture()
    actor = _ActorSnapshot(
        transform=_Transform(0.0, 0.0, 0.0, 0.0),
        velocity=_Vector(0.0, 0.0, 0.0),
        error_on="get_velocity",
    )
    response = telemetry.capture_response_state(
        _World(_Snapshot(42, 1.0, {ego.id: actor})), ego
    )

    assert response["velocity_world_mps"] is None
    assert response["speed_3d_mps"] is None
    assert any("get_velocity" in item for item in response["errors"])
    assert response["status"] == telemetry.STATUS_PARTIAL


# ---------------------------------------------------------------------------
# Command context and interval
# ---------------------------------------------------------------------------


def test_command_context_and_interval_keep_the_two_moments_separate():
    ego, snapshot = _response_fixture()
    response = telemetry.capture_response_state(_World(snapshot), ego)
    pre = _pre_state()

    context = telemetry.build_command_context(
        pre, route_s=1.25, cross_track_m=0.03
    )
    interval = telemetry.build_command_interval(
        pre, response, command_submission_monotonic_ns=123456789
    )

    assert context["pre_frame"] == 100
    assert context["pre_sim_time_s"] == pytest.approx(5.0)
    assert context["pre_x_m"] == -4.0
    assert context["pre_speed_mps"] == pytest.approx(0.3)
    assert context["pre_speed_definition"] == "horizontal_xy_mps"
    assert context["route_s_m"] == pytest.approx(1.25)
    assert context["cross_track_m"] == pytest.approx(0.03)
    assert interval["interval_start_frame"] == 100
    assert interval["interval_end_frame"] == 123
    assert interval["interval_end_sim_time_s"] == pytest.approx(6.15)
    assert interval["command_submitted_before_tick"] is True
    assert interval["command_submission_monotonic_ns"] == 123456789
    # The response frame is not re-used as the pre-tick frame.
    assert interval["interval_start_frame"] != response["frame"]


def test_step_telemetry_builds_all_blocks_without_changing_legacy_fields():
    ego, snapshot = _response_fixture()
    record = {
        "t": 5.05,
        "x": 1.0,
        "y": 2.0,
        "yaw_deg": 90.0,
        "speed": 0.25,
        "route_s": 0.5,
        "cross_track_m": 0.0,
        "command": {"steer": 0.1},
    }
    legacy_before = dict(record)

    record.update(
        telemetry.build_step_telemetry(
            carla_module=_fake_carla_module(),
            world=_World(snapshot),
            ego=ego,
            pre_state=_pre_state(),
            route_s=0.5,
            cross_track_m=0.0,
            command_submission_monotonic_ns=99,
        )
    )

    for key, value in legacy_before.items():
        assert record[key] == value
    assert record["record_kind"] == "command_step"
    assert record["telemetry_schema_version"] == telemetry.SCHEMA_VERSION
    assert record["command_context"]["pre_frame"] == 100
    assert record["response_state"]["frame"] == 123
    assert record["control_state_readback"]["evidence_level"] == (
        telemetry.EVIDENCE_CONTROL_READBACK
    )
    assert record["wheel_steer_raw"]["evidence_level"] == telemetry.EVIDENCE_UNKNOWN


def test_step_telemetry_never_raises_on_broken_objects():
    class _Broken:
        def __getattr__(self, name):
            raise RuntimeError("broken")

    result = telemetry.build_step_telemetry(
        carla_module=_Broken(),
        world=_Broken(),
        ego=_Broken(),
        pre_state={},
    )

    assert result["telemetry_schema_version"] == telemetry.SCHEMA_VERSION
    assert result["response_state"]["status"] == telemetry.STATUS_UNAVAILABLE
    assert result["control_state_readback"]["available"] is False


# ---------------------------------------------------------------------------
# Control readback
# ---------------------------------------------------------------------------


def test_control_readback_is_explicit_and_not_a_wheel_angle():
    control = _VehicleControl(
        steer=0.42,
        throttle=0.3,
        brake=0.0,
        reverse=True,
        hand_brake=False,
        gear=2,
    )
    payload = telemetry.read_control_state(_Ego(control=control))

    assert payload["available"] is True
    assert payload["evidence_level"] == telemetry.EVIDENCE_CONTROL_READBACK
    assert payload["steer"] == pytest.approx(0.42)
    assert payload["throttle"] == pytest.approx(0.3)
    assert payload["reverse"] is True
    assert payload["gear"] == 2
    assert "not the physical" in payload["note"]


def test_control_readback_failure_does_not_fabricate_values():
    payload = telemetry.read_control_state(
        _Ego(get_control_error="rpc timeout")
    )

    assert payload["available"] is False
    assert payload["steer"] is None
    assert payload["throttle"] is None
    assert "rpc timeout" in payload["error"]


def test_control_readback_unavailable_when_getter_missing():
    payload = telemetry.read_control_state(
        SimpleNamespace(id=7, attributes={})
    )
    assert payload["available"] is False
    assert payload["error"] == "get_control_unavailable"


# ---------------------------------------------------------------------------
# Raw wheel angle
# ---------------------------------------------------------------------------


def test_wheel_probe_records_int_enum_and_stays_unknown():
    ego = _Ego()
    payload = telemetry.read_wheel_steer_raw(ego, _fake_carla_module())

    assert payload["evidence_level"] == telemetry.EVIDENCE_UNKNOWN
    assert payload["unit"] == "UNKNOWN"
    assert payload["position_binding_verified"] is False
    assert payload["enum_ints"] == {"FL_Wheel": 0, "FR_Wheel": 1}
    assert payload["int_collisions"] == {
        "FL_Wheel": ["Front_Wheel"],
        "FR_Wheel": ["Back_Wheel"],
    }
    probes = {probe["requested_name"]: probe for probe in payload["probes"]}
    assert probes["FL_Wheel"]["requested_int"] == 0
    assert probes["FL_Wheel"]["enum_name_by_value"] == "Front_Wheel"
    assert probes["FL_Wheel"]["value"] == pytest.approx(0.11)
    assert probes["FL_Wheel"]["status"] == "READ"
    assert probes["FR_Wheel"]["requested_int"] == 1
    assert probes["FR_Wheel"]["enum_name_by_value"] == "Back_Wheel"
    assert probes["FR_Wheel"]["value"] == pytest.approx(-0.22)
    assert ego.wheel_calls == [0, 1]


def test_wheel_probe_failure_keeps_unknown_without_raising():
    payload = telemetry.read_wheel_steer_raw(
        _Ego(wheel_error="not supported"), _fake_carla_module()
    )

    assert payload["unit"] == "UNKNOWN"
    for probe in payload["probes"]:
        assert probe["value"] is None
        assert probe["status"] == telemetry.STATUS_UNAVAILABLE
        assert "not supported" in probe["error"]


def test_wheel_probe_without_enum_reports_unavailable():
    payload = telemetry.read_wheel_steer_raw(_Ego(), None)
    assert payload["probes"] == []
    assert payload["error"] == "VehicleWheelLocation_unavailable"


# ---------------------------------------------------------------------------
# Configuration snapshot
# ---------------------------------------------------------------------------


def _configuration(ego=None, world=None):
    session = SimpleNamespace(world=world or _World(_Snapshot(1, 0.0)))
    return telemetry.capture_vehicle_configuration(
        session=session,
        ego=ego or _Ego(),
        carla_module=_fake_carla_module(),
        fixed_dt=0.05,
        controller_parameters={"law": "test", "gain": 1.5},
        run_id="run-test",
    )


def test_configuration_hash_is_deterministic():
    first = _configuration()
    second = _configuration()
    assert first["configuration_hash"] == second["configuration_hash"]
    assert len(first["configuration_hash"]) == 64
    assert first["evidence_level"] == telemetry.EVIDENCE_CONFIGURATION_ONLY
    assert first["configuration"]["map_name"] == "Carla/Maps/TestMap"
    assert first["configuration"]["world_settings"]["fixed_delta_seconds_s"] == (
        pytest.approx(0.05)
    )
    assert first["configuration"]["recorder_configured_fixed_dt_s"] == pytest.approx(
        0.05
    )
    assert first["configuration"]["controller_parameters"] == {
        "law": "test",
        "gain": 1.5,
    }
    physics = first["configuration"]["physics_control"]
    assert len(physics["wheels"]) == 4
    assert physics["wheels"][0]["max_steer_angle_deg"] == pytest.approx(70.0)
    assert physics["wheels"][0]["affected_by_steering"] is True
    assert physics["steering_curve"][0] == {"x": 0.0, "y": 1.0, "unit": "UNKNOWN"}


def test_configuration_hash_changes_with_vehicle_configuration():
    class _DifferentEgo(_Ego):
        def get_physics_control(self):
            physics = super().get_physics_control()
            physics.wheels[0].max_steer_angle = 60.0
            return physics

    baseline = _configuration()
    changed = _configuration(ego=_DifferentEgo())
    assert baseline["configuration_hash"] != changed["configuration_hash"]


def test_configuration_missing_fields_are_reported_not_defaulted():
    ego = _Ego(with_physics=False, with_attributes=False)
    payload = _configuration(ego=ego)

    configuration = payload["configuration"]
    assert configuration["blueprint_attributes"] is None
    assert "blueprint_attributes" in payload["missing_fields"]
    assert any(item.startswith("physics_control") for item in payload["missing_fields"])
    assert "carla_version" in payload["missing_fields"]
    assert configuration["carla_version"] is None


def test_record_configuration_attaches_without_altering_result_fields():
    result = {
        "status": "completed",
        "records": [{"step": 0}],
        "stop_reason": "segment_end",
    }
    session = SimpleNamespace(world=_World(_Snapshot(1, 0.0)))

    returned = telemetry.record_configuration(
        result,
        session=session,
        ego=_Ego(),
        carla_module=_fake_carla_module(),
        fixed_dt=0.05,
        controller_parameters={"law": "test"},
        run_id="run-test",
    )

    assert returned is result
    assert result["status"] == "completed"
    assert result["records"] == [{"step": 0}]
    assert result["steering_telemetry"]["run_id"] == "run-test"
    assert result["steering_telemetry"]["configuration_hash"]


# ---------------------------------------------------------------------------
# Script loading helpers (no CARLA server)
# ---------------------------------------------------------------------------


@contextmanager
def _load_script(name: str, path: Path, nav_constants: bool = False):
    fake_carla = _fake_carla_module()
    saved = {
        key: sys.modules.get(key)
        for key in ("carla", "carla_parking_nav", "carla_vln_navigate", name)
    }
    sys.modules["carla"] = fake_carla
    nav = types.ModuleType("carla_parking_nav")
    nav.safety_check = lambda *args, **kwargs: (False, None, None)
    nav.cumulative_lengths = lambda points: [0.0]
    nav.Session = object
    sys.modules["carla_parking_nav"] = nav
    navigate = types.ModuleType("carla_vln_navigate")
    if nav_constants:
        navigate.FLOOR_PROBE_Z = 5.8
        navigate.SAFETY_RAY_Z_OFFSET = 1.35
        navigate.PARKING_STOP_DISTANCE_M = 0.25
    sys.modules["carla_vln_navigate"] = navigate
    try:
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
        module.carla = fake_carla
        yield module
    finally:
        for key, original in saved.items():
            if original is None:
                sys.modules.pop(key, None)
            else:
                sys.modules[key] = original


class _TickWorld:
    def __init__(self, ego):
        self.ego = ego
        self.frame = 1000
        self.elapsed = 10.0
        self.snapshot_calls = 0
        self.map = SimpleNamespace(name="Carla/Maps/TestMap")
        self.settings = SimpleNamespace(
            synchronous_mode=True,
            no_rendering_mode=False,
            fixed_delta_seconds=0.05,
            substepping=False,
            max_substeps=0,
        )

    def get_snapshot(self):
        self.snapshot_calls += 1
        actor = _ActorSnapshot(
            transform=self.ego.get_transform(),
            velocity=self.ego.get_velocity(),
            angular=_Vector(0.0, 0.0, 0.01),
            acceleration=_Vector(0.0, 0.0, 0.0),
        )
        return _Snapshot(self.frame, self.elapsed, {self.ego.id: actor})

    def get_map(self):
        return self.map

    def get_settings(self):
        return self.settings


class _TickEgo:
    id = 7
    type_id = "vehicle.dodge.charger"
    attributes = {"role_name": "test_ego"}

    def __init__(self, world, *, x, y, yaw_deg, dx=0.0, dy=0.0):
        self.world = world
        self.x, self.y, self.yaw_deg = x, y, yaw_deg
        self.dx, self.dy = dx, dy
        self.control = _VehicleControl()
        self.controls = []
        self.events = []
        self.bounding_box = SimpleNamespace(
            location=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            rotation=SimpleNamespace(pitch=0.0, yaw=0.0, roll=0.0),
            extent=SimpleNamespace(x=2.503, y=0.9405, z=0.7702),
        )

    def get_transform(self):
        return _Transform(self.x, self.y, 5.8, self.yaw_deg)

    def get_velocity(self):
        return _Vector(self.dx / 0.05, self.dy / 0.05, 0.0)

    def get_control(self):
        self.events.append(("control", self.world.frame))
        return self.control

    def get_wheel_steer_angle(self, location):
        self.events.append(("wheel", self.world.frame))
        return 0.05 if int(location) == 0 else -0.05

    def get_physics_control(self):
        return _Ego().get_physics_control()

    def apply_control(self, control):
        self.control = control
        self.controls.append(control)
        self.events.append(("apply", self.world.frame))


class _TickSession:
    def __init__(self, ego):
        self.ego = ego
        self.world = ego.world
        self.ticks = 0

    def tick(self, n=1):
        for _ in range(n):
            self.world.frame += 1
            self.world.elapsed += 0.05
            self.ego.x += self.ego.dx
            self.ego.y += self.ego.dy
            self.ticks += 1

    def sim_time(self):
        return self.world.elapsed

    def ray_hit(self, start, end):
        return None

    def ray(self, start, end):
        return None

    def floor_at(self, x, y, z=7.0):
        return 5.8


def _entry_route():
    from vln.carla.entry_route import build_segments
    from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
    from vln.carla.route_control import cumulative_lengths
    from vln.parking.entry import (
        EntryRoute,
        EntryTolerances,
        entry_route_hash,
    )

    points = ((-4.0, -20.0), (-6.0, -20.0))
    cumulative = tuple(cumulative_lengths(points))
    target = (-6.0, -20.0)
    heading = math.pi
    segments = build_segments(
        points,
        cumulative,
        max_segment_distance_m=4.2,
        target_heading_rad=heading,
    )
    route_hash = entry_route_hash(
        points=points,
        segments=segments,
        target_pose=target,
        target_heading_rad=heading,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return EntryRoute(
        task_id="cap16-02-03-02a02",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=(points[0][0], points[0][1], segments[0].target_heading_rad),
        points=points,
        cumulative=cumulative,
        segments=segments,
        target_pose=target,
        target_heading_rad=heading,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id="test-route",
        source="cap16-02-03-02a02 test route",
    )


# ---------------------------------------------------------------------------
# Real Entry loop wiring
# ---------------------------------------------------------------------------


def _run_entry_loop(entry04):
    from vln.parking.entry import EntryBudget

    route = _entry_route()
    ego = _TickEgo(None, x=-4.0, y=-20.0, yaw_deg=180.0, dx=-0.05, dy=0.0)
    world = _TickWorld(ego)
    ego.world = world
    session = _TickSession(ego)
    result = entry04._drive_entry_segment(
        session,
        ego,
        route,
        route.segments[0],
        start_s=0.0,
        budget=EntryBudget(),
        baseline_collisions=0,
        collision_events=[],
    )
    return result, ego


def test_entry_loop_records_context_interval_and_post_tick_readbacks():
    with _load_script(
        "cap16_entry_under_test", REPO_ROOT / "scripts" / "carla_cap07b04_entry.py"
    ) as entry04:
        result, ego = _run_entry_loop(entry04)

    assert result["records"], "the loop must produce at least one command record"
    command_records = [
        record for record in result["records"] if "command_interval" in record
    ]
    assert command_records, "at least one record must carry the telemetry envelope"
    for record in command_records:
        interval = record["command_interval"]
        response = record["response_state"]
        context = record["command_context"]
        assert context["pre_frame"] == interval["interval_start_frame"]
        assert interval["interval_end_frame"] == response["frame"]
        assert interval["interval_end_frame"] > interval["interval_start_frame"]
        assert response["status"] == telemetry.STATUS_COMPLETE
        assert response["sim_time_s"] == pytest.approx(record["t"])
        assert response["speed_horizontal_mps"] == pytest.approx(record["speed"])
        assert response["angular_velocity_world_deg_s"]["z"] == pytest.approx(0.01)
        assert response["angular_velocity_world_rad_s"]["z"] == pytest.approx(
            math.radians(0.01), abs=1e-6
        )
        assert record["control_state_readback"]["available"] is True
        assert record["wheel_steer_raw"]["probes"][0]["status"] == "READ"

    first = result["records"][0]
    # get_control is called after the tick and before the next apply_control.
    ordered = [
        event for event in ego.events if event[0] in ("apply", "control", "wheel")
    ]
    assert ordered[0][0] == "apply"
    assert ordered[1][0] == "control"
    assert ordered[1][1] == first["response_state"]["frame"]

    # Break records that stop before applying a command carry no command
    # interval and are labelled instead of being mistaken for response pairs.
    for record in result["records"]:
        if record is not first and "command_interval" not in record:
            assert record["record_kind"] == "safety_stop_no_command"


def test_telemetry_failure_does_not_change_commands_or_stop_reason():
    with _load_script(
        "cap16_entry_failure_under_test",
        REPO_ROOT / "scripts" / "carla_cap07b04_entry.py",
    ) as entry04:
        original = entry04.steering_telemetry.build_step_telemetry

        def exploding(**kwargs):
            raise RuntimeError("telemetry boom")

        entry04.steering_telemetry.build_step_telemetry = exploding
        try:
            result, ego = _run_entry_loop(entry04)
        finally:
            entry04.steering_telemetry.build_step_telemetry = original

    assert result["status"] == "completed"
    assert result["stop_reason"] != "controller_exception"
    command_records = [
        record for record in result["records"] if "command_interval" in record
    ]
    assert command_records
    assert command_records[0]["response_state"]["status"] == (
        telemetry.STATUS_UNAVAILABLE
    )
    assert "telemetry boo" in " ".join(
        command_records[0]["response_state"]["errors"]
    )
    assert ego.controls, "the production command must still be applied"


# ---------------------------------------------------------------------------
# Real Alignment loop wiring (command and measurement isolated with fakes)
# ---------------------------------------------------------------------------


def _fake_measurement(lateral=0.05, heading=0.1, longitudinal=0.2):
    return SimpleNamespace(
        inside_allowed_region=True,
        reference_inside_bay=False,
        boundary_clearance_m=1.0,
        obstacle_clearance_m=1.0,
        lateral_error_m=lateral,
        heading_error_deg=heading,
        longitudinal_error_m=longitudinal,
    )


def _fake_command(done):
    return SimpleNamespace(
        steer=0.1,
        throttle=0.4,
        brake=0.0,
        reverse=False,
        done=done,
        done_reason="staging_reached" if done else "driving",
        heading_error_deg=0.1,
        longitudinal_error_m=0.1,
        to_metadata=lambda: {
            "steer": 0.1,
            "throttle": 0.4,
            "brake": 0.0,
            "reverse": False,
            "done": done,
            "done_reason": "staging_reached" if done else "driving",
            "heading_error_deg": 0.1,
            "longitudinal_error_m": 0.1,
        },
    )


def test_alignment_loop_records_the_same_telemetry_envelope():
    with _load_script(
        "cap16_align_under_test",
        REPO_ROOT / "scripts" / "carla_cap07b03_align.py",
        nav_constants=True,
    ) as align03:
        target = SimpleNamespace(
            tolerances=SimpleNamespace(
                stop_speed_mps=0.05,
                boundary_clearance_m=0.05,
                obstacle_clearance_m=0.20,
            ),
            footprint=PARKING_FOOTPRINT,
            bay_id="bay03",
        )
        plan = SimpleNamespace(
            phase="FORWARD_RETURN",
            round_index=1,
            max_sim_seconds=1.0,
            max_distance_m=1.0,
        )

        ego = _TickEgo(
            None, x=-3.0, y=-17.0, yaw_deg=-90.0, dx=0.0, dy=-0.05
        )
        world = _TickWorld(ego)
        ego.world = world
        session = _TickSession(ego)

        calls = {"command": 0}

        def fake_measure(*args, **kwargs):
            return _fake_measurement()

        def fake_command(*args, **kwargs):
            calls["command"] += 1
            return _fake_command(done=calls["command"] >= 2)

        align03.measure_alignment = fake_measure
        align03.alignment_phase_command = fake_command
        result = align03._drive_alignment_phase(
            session,
            ego,
            target,
            plan,
            baseline_collisions=0,
            collision_events=[],
        )

    assert result["records"], "the alignment loop must record the first step"
    record = result["records"][0]
    assert record["transaction"]["round_index"] == 1
    assert record["command_context"]["pre_frame"] < record["response_state"]["frame"]
    assert record["command_interval"]["interval_end_frame"] == (
        record["response_state"]["frame"]
    )
    assert record["control_state_readback"]["available"] is True
    assert record["wheel_steer_raw"]["evidence_level"] == telemetry.EVIDENCE_UNKNOWN
    assert align03.ALIGNMENT_CONTROLLER_PARAMETERS["law"] == "alignment_phase_command"


# ---------------------------------------------------------------------------
# Bridge / transaction / host response contract
# ---------------------------------------------------------------------------


def _bridge_handler_result():
    return {
        "status": "completed",
        "pre_state": {"x": 0.0, "y": 0.0, "speed": 0.0},
        "post_state": {"x": 0.1, "y": 0.0, "speed": 0.0},
        "stopped": True,
        "stop_reason": "segment_end",
        "moved_m": 0.1,
        "records": [{"step": 0, "x": 0.1, "command_context": {"pre_frame": 1}}],
        "steering_telemetry": {
            "schema_version": telemetry.SCHEMA_VERSION,
            "configuration_hash": "abc",
        },
    }


def test_transaction_keeps_records_and_configuration_but_host_response_does_not():
    bridge = CarlaExecutionBridge(lambda permit: _bridge_handler_result())
    request_id = "req-1"
    intent_id = "intent-1"
    target = {"x": 0.1, "y": 0.0, "heading": 0.0}
    intent = {
        "contract_version": "1",
        "intent_id": intent_id,
        "action": "parking.move",
        "target": target,
    }
    bridge.register_permit(
        request_id=request_id,
        intent_id=intent_id,
        target=target,
        payload=json.dumps(intent),
    )
    raw = json.dumps(
        {
            "protocol_version": "1",
            "capability_id": "parking.move",
            "request_id": request_id,
            "intent_id": intent_id,
            "token": bridge.token,
            "payload": intent,
        }
    ).encode("utf-8")

    response = bridge._handle_line(raw)

    assert response["status"] == "completed"
    host_vehicle = response["vehicle"]
    assert "records" not in host_vehicle
    assert "steering_telemetry" not in host_vehicle

    transaction = bridge.transactions[0]
    tx_vehicle = transaction["vehicle"]
    assert tx_vehicle["records"][0]["command_context"] == {"pre_frame": 1}
    assert tx_vehicle["steering_telemetry"]["configuration_hash"] == "abc"


# ---------------------------------------------------------------------------
# Ingest compatibility
# ---------------------------------------------------------------------------


def test_ingest_reads_old_records_without_telemetry():
    record = {
        "t": 1.0,
        "x": 1.0,
        "y": 2.0,
        "yaw_deg": 90.0,
        "speed": 0.2,
        "route_s": 0.5,
        "cross_track_m": 0.01,
        "command": {"steer": 0.1},
    }
    sample = ingest._normalize_sample(record)
    assert "telemetry" not in sample
    assert sample["x"] == 1.0
    assert sample["route_s"] == 0.5


def test_ingest_reads_new_records_and_preserves_telemetry():
    record = {
        "t": 1.05,
        "x": 1.1,
        "y": 2.0,
        "yaw_deg": 90.0,
        "speed": 0.2,
        "route_s": 0.5,
        "cross_track_m": 0.01,
        "command": {"steer": 0.1},
        "telemetry_schema_version": telemetry.SCHEMA_VERSION,
        "command_context": {"pre_frame": 10, "pre_x_m": 1.0},
        "command_interval": {"interval_start_frame": 10, "interval_end_frame": 11},
        "response_state": {"frame": 11, "sim_time_s": 1.05},
        "control_state_readback": {"available": True, "steer": 0.1},
        "wheel_steer_raw": {"evidence_level": "UNKNOWN", "probes": []},
    }
    sample = ingest._normalize_sample(record)
    assert sample["telemetry"]["schema_version"] == telemetry.SCHEMA_VERSION
    assert sample["telemetry"]["command_context"]["pre_frame"] == 10
    assert sample["telemetry"]["response_state"]["frame"] == 11
    assert sample["telemetry"]["wheel_steer_raw"]["evidence_level"] == "UNKNOWN"
    assert ingest._tx_records({"vehicle": {"records": [record]}})[0]["x"] == 1.1


def test_recorder_creates_no_second_authoritative_telemetry_file(
    tmp_path, monkeypatch
):
    monkeypatch.chdir(tmp_path)
    ego, snapshot = _response_fixture()
    record = {"t": 1.0, "x": 0.0, "y": 0.0, "yaw_deg": 0.0, "speed": 0.0}
    record.update(
        telemetry.build_step_telemetry(
            carla_module=_fake_carla_module(),
            world=_World(snapshot),
            ego=ego,
            pre_state=_pre_state(),
        )
    )
    telemetry.record_configuration(
        record,
        session=SimpleNamespace(world=_World(_Snapshot(1, 0.0))),
        ego=ego,
        carla_module=_fake_carla_module(),
        fixed_dt=0.05,
        controller_parameters={"law": "test"},
        run_id="run-test",
    )
    assert list(tmp_path.iterdir()) == []
