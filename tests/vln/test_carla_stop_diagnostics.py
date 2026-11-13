"""Offline tests for the stop-step diagnostic snapshot."""

from __future__ import annotations

import importlib.util
import json
import sys
import types
from contextlib import contextmanager
from pathlib import Path

import pytest

from vln.carla import (
    STOP_OFF_ROUTE,
    STOP_OBSTACLE,
    STOP_STUCK,
    STOP_SUCCESS,
    STOP_TIMEOUT,
    SafetyVerdict,
    build_stop_diagnostics,
    forward_safety_verdict,
    safety_stop_detail,
)

REPO_ROOT = Path(__file__).resolve().parents[2]


class _Location:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)


class _Vector:
    def __init__(self, x=1.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z


class _Vector3D(_Vector):
    pass


class _Rotation:
    yaw = 0.0


class _Transform:
    def __init__(self):
        self.location = _Location(0.0, 0.0, 5.8)
        self.rotation = _Rotation()

    def get_forward_vector(self):
        return _Vector(1.0, 0.0, 0.0)


class _Extent:
    x = 2.503
    y = 0.94
    z = 0.75


class _BoundingBox:
    extent = _Extent()


class _Vehicle:
    bounding_box = _BoundingBox()

    def get_transform(self):
        return _Transform()

    def get_velocity(self):
        return _Vector(0.0, 0.0, 0.0)


class _WideExtent:
    x = 3.5
    y = 0.94
    z = 0.75


class _WideBoundingBox:
    extent = _WideExtent()


class _WideVehicle(_Vehicle):
    bounding_box = _WideBoundingBox()


class _Hit:
    def __init__(self, location, label="fake", actor=None):
        self.location = location
        self.label = label
        self.actor = actor


class _Session:
    """A fake session with a wall at x=5.0 and a flat floor."""

    def __init__(self, wall_x=5.0):
        self.wall_x = wall_x

    def ray_hit(self, start, end):
        if start.x >= self.wall_x:
            return None
        return _Hit(_Location(self.wall_x, start.y, start.z), "fake_wall")

    def ray(self, start, end):
        hit = self.ray_hit(start, end)
        return None if hit is None else hit.location

    def floor_at(self, x, y, z=7.0):
        return 5.8


class _HighFloorSession(_Session):
    def floor_at(self, x, y, z=7.0):
        return 6.2


@contextmanager
def _fake_carla_nav():
    fake_carla = types.ModuleType("carla")
    fake_carla.Location = _Location
    fake_carla.VehicleControl = lambda **kwargs: kwargs
    fake_carla.Vector3D = _Vector3D
    fake_carla.Transform = _Transform
    fake_carla.Rotation = _Rotation
    original = sys.modules.get("carla")
    sys.modules["carla"] = fake_carla
    try:
        spec = importlib.util.spec_from_file_location(
            "carla_parking_nav_under_test",
            REPO_ROOT / "scripts" / "carla_parking_nav.py",
        )
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
        module.carla = fake_carla
        yield module
    finally:
        sys.modules.pop("carla_parking_nav_under_test", None)
        if original is None:
            sys.modules.pop("carla", None)
        else:
            sys.modules["carla"] = original


def _verdict(obstacle: bool, ground: bool, min_hit=2.0) -> SafetyVerdict:
    return forward_safety_verdict(
        min_hit_m=min_hit if obstacle else None,
        speed_mps=0.0,
        ground_z=[5.8, 5.8, 5.8] if not ground else [5.8, 6.2, 5.8],
    )


def test_stop_detail_distinguishes_ray_and_ground() -> None:
    assert safety_stop_detail(_verdict(True, False), STOP_OBSTACLE) == "obstacle_ray"
    assert safety_stop_detail(_verdict(False, True), STOP_OBSTACLE) == "ground_bad"
    assert (
        safety_stop_detail(_verdict(True, True), STOP_OBSTACLE)
        == "obstacle_and_ground"
    )


def test_stop_detail_flags_ground_probe_inside_ego() -> None:
    detail = safety_stop_detail(
        _verdict(False, True), STOP_OBSTACLE, ground_inside_ego=True
    )
    assert detail == "ground_bad_inside_ego"
    assert (
        safety_stop_detail(
            _verdict(False, True), "safety_precheck", ground_inside_ego=True
        )
        == "precheck_ground_bad_inside_ego"
    )


def test_stop_detail_covers_precheck_and_monitor_reasons() -> None:
    verdict = _verdict(True, False)
    assert (
        safety_stop_detail(verdict, "safety_precheck")
        == "precheck_obstacle_ray"
    )
    assert safety_stop_detail(verdict, STOP_SUCCESS) == "arrival"
    assert safety_stop_detail(verdict, STOP_OFF_ROUTE) == "off_route"
    assert safety_stop_detail(verdict, STOP_STUCK) == "stuck"
    assert safety_stop_detail(verdict, STOP_TIMEOUT) == "timeout"
    assert safety_stop_detail(verdict, None) == "not_stopped"
    assert safety_stop_detail(verdict, STOP_TIMEOUT, max_steps=True) == "max_steps"


def test_build_stop_diagnostics_is_serialisable_and_complete() -> None:
    verdict = _verdict(True, False)
    result = build_stop_diagnostics(
        step=7,
        state={"x": -4.0, "y": -18.0, "yaw": -100.0, "speed": 1.0},
        target={"node_id": "goal", "x": -4.0, "y": -20.0},
        projection={"s": 4.0, "cross_track_m": 0.2},
        safety={"rays": [{"source": "front"}], "ground_probes": []},
        monitor={"stop_reason": STOP_OBSTACLE},
        verdict=verdict,
        monitor_reason=STOP_OBSTACLE,
        footprint={"length_m": 5.006},
        route={"node_ids": ["w8", "w9", "goal"]},
        last_command={"throttle": 0.0},
    )
    assert result["schema_version"] == "1"
    assert result["stop_detail"] == "obstacle_ray"
    assert result["safety"]["rays"] == [{"source": "front"}]
    assert result["safety"]["obstacle_hit"] is True
    assert result["safety"]["blocked"] is True
    assert result["footprint"] == {"length_m": 5.006}
    assert result["last_command"] == {"throttle": 0.0}
    json.dumps(result)


def test_build_stop_diagnostics_rejects_bad_step() -> None:
    with pytest.raises(ValueError):
        build_stop_diagnostics(
            step=-1,
            state={},
            target={},
            projection={},
            safety={},
            monitor={},
            verdict=_verdict(False, False),
            monitor_reason=None,
        )


def test_build_stop_diagnostics_records_self_body_ground_flag() -> None:
    result = build_stop_diagnostics(
        step=1,
        state={"speed": 0.0},
        target={},
        projection={},
        safety={"ground_probes": [{"inside_ego_footprint": True}]},
        monitor={"stop_reason": STOP_OBSTACLE},
        verdict=_verdict(False, True),
        monitor_reason=STOP_OBSTACLE,
        ground_inside_ego=True,
    )
    assert result["stop_detail"] == "ground_bad_inside_ego"
    assert result["ground_inside_ego"] is True


def test_safety_check_details_record_every_ray_and_ground_probe() -> None:
    with _fake_carla_nav() as nav:
        session = _Session()
        vehicle = _Vehicle()
        points = [(0.0, 0.0), (10.0, 0.0)]
        cumulative = [0.0, 10.0]
        details = {}
        blocked, min_hit, ground = nav.safety_check(
            session,
            vehicle,
            points,
            cumulative,
            0.0,
            details_out=details,
        )
    front_x = 2.503 + nav.FRONT_MARGIN
    assert blocked is True
    assert min_hit == pytest.approx(5.0 - front_x)
    assert ground == [5.8, 5.8, 5.8]
    assert len(details["rays"]) == 3
    assert len(details["ground_probes"]) == 3
    assert details["rays"][0]["source"] == "front"
    assert details["rays"][0]["hit"]["label"] == "fake_wall"
    assert details["rays"][0]["hit"]["distance_from_origin_m"] == pytest.approx(
        5.0 - front_x
    )
    assert details["ground_probes"][0]["s"] == pytest.approx(3.0)
    assert details["verdict"]["obstacle_hit"] is True
    assert details["verdict"]["ground_bad"] is False
    assert details["stop_distance_m"] == pytest.approx(3.0)
    verdict = forward_safety_verdict(
        min_hit_m=min_hit, speed_mps=0.0, ground_z=ground
    )
    diagnostics = build_stop_diagnostics(
        step=0,
        state={"x": 0.0, "y": 0.0, "speed": 0.0},
        target={"x": 5.0, "y": 0.0},
        projection={"s": 0.0},
        safety=details,
        monitor={"stop_reason": STOP_OBSTACLE},
        verdict=verdict,
        monitor_reason=STOP_OBSTACLE,
    )
    assert diagnostics["stop_detail"] == "obstacle_ray"
    json.dumps(diagnostics)


def test_safety_check_without_details_keeps_the_existing_triple() -> None:
    with _fake_carla_nav() as nav:
        blocked, min_hit, ground = nav.safety_check(
            _Session(),
            _Vehicle(),
            [(0.0, 0.0), (10.0, 0.0)],
            [0.0, 10.0],
            0.0,
        )
    assert blocked is True
    assert min_hit == pytest.approx(2.197, abs=0.002)
    assert ground == [5.8, 5.8, 5.8]


def test_safety_check_records_path_origin_rays_for_precheck() -> None:
    with _fake_carla_nav() as nav:
        details = {}
        nav.safety_check(
            _Session(),
            _Vehicle(),
            [(0.0, 0.0), (10.0, 0.0)],
            [0.0, 10.0],
            0.0,
            ray_z_offsets=(0.35,),
            lateral_offsets=(-0.6, 0.0, 0.6),
            path_origin_s=(0.0,),
            details_out=details,
        )
    assert len(details["rays"]) == 6
    assert [ray["source"] for ray in details["rays"]] == [
        "front",
        "front",
        "front",
        "path_origin",
        "path_origin",
        "path_origin",
    ]
    assert details["rays"][3]["origin_s"] == 0.0


def test_safety_check_flags_a_ground_probe_inside_the_ego_body() -> None:
    with _fake_carla_nav() as nav:
        details = {}
        nav.safety_check(
            _Session(),
            _WideVehicle(),
            [(0.0, 0.0), (10.0, 0.0)],
            [0.0, 10.0],
            0.0,
            details_out=details,
        )
    assert details["ground_probes"][0]["inside_ego_footprint"] is True
    assert details["ground_probe_inside_ego"] is True


def test_self_body_probe_does_not_disable_the_ground_safety_verdict() -> None:
    with _fake_carla_nav() as nav:
        details = {}
        blocked, _, ground = nav.safety_check(
            _HighFloorSession(),
            _WideVehicle(),
            [(0.0, 0.0), (10.0, 0.0)],
            [0.0, 10.0],
            0.0,
            details_out=details,
        )
    assert blocked is True
    assert ground == [6.2, 6.2, 6.2]
    assert details["verdict"]["ground_bad"] is True
    assert details["ground_probe_inside_ego"] is True


def test_safety_check_reverse_uses_the_rear_probe_origin() -> None:
    with _fake_carla_nav() as nav:
        details = {}
        nav.safety_check(
            _Session(),
            _Vehicle(),
            [(0.0, 0.0), (-10.0, 0.0)],
            [0.0, 10.0],
            0.0,
            reverse=True,
            details_out=details,
        )
    assert details["reverse"] is True
    assert details["probe_origin"] == "rear"
    assert details["rays"][0]["source"] == "rear"
    assert details["rays"][0]["start"]["x"] < 0.0
