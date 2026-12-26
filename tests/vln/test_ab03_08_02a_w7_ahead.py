"""AB-03-08-02A: explicit parked-obstacle placement for the W7 scene."""

from __future__ import annotations

import ast
import importlib.util
import json
import math
import sys
import types
from contextlib import contextmanager
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.parking_scenarios import (  # noqa: E402
    ParkingScenario,
    load_scenario_manifest,
    parked_obstacle_footprint_corners,
)

MANIFEST = REPO_ROOT / "configs" / "cap10a01_scenarios.json"
LEGACY = REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"
SCENARIO = REPO_ROOT / "configs" / "ab03_08_02a_w7_ahead.json"
EXPERIMENT = REPO_ROOT / "configs" / "ab03_08_02a_w7_ahead_r1.json"
RUNNER = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"


def _payload(path: Path = LEGACY) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


# --------------------------------------------------------------------------- #
# 1/2/7. Parsing, defaults and legacy compatibility
# --------------------------------------------------------------------------- #


def test_legacy_scenarios_keep_their_payload_and_zero_offset() -> None:
    for raw in _payload(MANIFEST)["scenarios"]:
        scenario = ParkingScenario.from_dict(raw)
        assert scenario.parked_obstacle_offset_m == (0.0, 0.0)
        assert scenario.to_dict() == raw

    legacy = ParkingScenario.from_path(LEGACY)
    assert legacy.parked_obstacle_offset_m == (0.0, 0.0)
    assert "parked_obstacle_offset_m" not in legacy.to_dict()


def test_valid_explicit_offset_parses_and_round_trips() -> None:
    scenario = ParkingScenario.from_path(SCENARIO)
    assert scenario.parked_obstacle_bay == "bay11"
    assert scenario.parked_obstacle_offset_m == (-1.5, 0.0)
    assert scenario.to_dict()["parked_obstacle_offset_m"] == [-1.5, 0.0]
    assert ParkingScenario.from_dict(scenario.to_dict()).parked_obstacle_offset_m == (
        -1.5,
        0.0,
    )


def test_experiment_config_points_to_the_new_scenario() -> None:
    from vln.experiment.config import ExperimentConfig

    config = ExperimentConfig.from_path(EXPERIMENT)
    assert config.scenario.scenario_id == "ab03_08_02a_w7_ahead"
    assert config.scenario.parked_obstacle_offset_m == (-1.5, 0.0)
    assert config.instruction == "请将车辆停入前方靠近出口的空闲车位"
    assert config.memory_enabled is False


# --------------------------------------------------------------------------- #
# 3/4. Validation
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize(
    "offset",
    [
        ["x", 0.0],
        [0.0, "y"],
        [True, 0.0],
        [float("nan"), 0.0],
        [float("inf"), 0.0],
        [1.0],
        [1.0, 2.0, 3.0],
        "1,2",
        {"x": 1.0, "y": 2.0},
    ],
)
def test_invalid_offsets_are_rejected(offset) -> None:
    payload = _payload()
    payload["parked_obstacle_offset_m"] = offset
    with pytest.raises(ValueError):
        ParkingScenario.from_dict(payload)


def test_nonzero_offset_requires_an_obstacle_bay() -> None:
    payload = _payload()
    payload["parked_obstacle_bay"] = None
    payload["parked_obstacle_offset_m"] = [-1.5, 0.0]
    with pytest.raises(ValueError):
        ParkingScenario.from_dict(payload)


def test_footprint_outside_the_obstacle_bay_is_rejected() -> None:
    for offset in ([-4.0, 0.0], [0.0, 2.0]):
        payload = _payload()
        payload["parked_obstacle_offset_m"] = offset
        with pytest.raises(ValueError):
            ParkingScenario.from_dict(payload)


def test_offered_offset_keeps_the_full_charger_footprint_inside_bay11() -> None:
    corners = parked_obstacle_footprint_corners("bay11", (-1.5, 0.0))
    xs = [point[0] for point in corners]
    ys = [point[1] for point in corners]
    assert min(xs) == pytest.approx(-13.496784, abs=1e-6)
    assert max(xs) == pytest.approx(-8.49074, abs=1e-6)
    assert min(ys) == pytest.approx(-17.080476, abs=1e-6)
    assert max(ys) == pytest.approx(-15.199524, abs=1e-6)


# --------------------------------------------------------------------------- #
# 5. Explicit-offset spawning never falls back
# --------------------------------------------------------------------------- #


class _Location:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _Rotation:
    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
        self.pitch, self.yaw, self.roll = pitch, yaw, roll


class _Transform:
    def __init__(self, location=None, rotation=None):
        self.location = location or _Location()
        self.rotation = rotation or _Rotation()


class _Vector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _BoundingBox:
    def __init__(self, location=None, extent=None):
        self.location = location or _Vector(-0.006238, 0.0, 0.762784)
        self.extent = extent or _Vector(2.503022, 0.940476, 0.770157)


class _Vehicle:
    def __init__(self, transform=None, bbox=None):
        self._transform = transform or _Transform()
        self.bounding_box = bbox or _BoundingBox()
        self.is_alive = True
        self.id = 1

    def get_transform(self):
        return self._transform

    def destroy(self):
        self.is_alive = False


class _Blueprint:
    def __init__(self):
        self.attributes = {}

    def set_attribute(self, name, value):
        self.attributes[name] = value

    def has_attribute(self, name):
        return name == "color"


class _World:
    def __init__(self, results):
        self.results = list(results)
        self.calls = []

    def get_blueprint_library(self):
        return self

    def find(self, name):
        return _Blueprint()

    def try_spawn_actor(self, blueprint, transform):
        self.calls.append(transform)
        if not self.results:
            return None
        result = self.results.pop(0)
        if result is not None:
            result._transform = transform
        return result


class _Session:
    def __init__(self, world):
        self.world = world
        self.actors = []
        self.ticks = []

    def tick(self, steps):
        self.ticks.append(steps)


@contextmanager
def _fake_carla():
    fake = types.ModuleType("carla")
    fake.Location = _Location
    fake.Rotation = _Rotation
    fake.Transform = _Transform
    original = sys.modules.get("carla")
    sys.modules["carla"] = fake
    try:
        yield fake
    finally:
        if original is None:
            sys.modules.pop("carla", None)
        else:
            sys.modules["carla"] = original


@contextmanager
def _binder_module():
    with _fake_carla():
        spec = importlib.util.spec_from_file_location(
            "carla_vln_bind_target_under_test",
            REPO_ROOT / "scripts" / "carla_vln_bind_target.py",
        )
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        yield module


def test_explicit_offset_spawn_failure_does_not_fall_back() -> None:
    with _binder_module() as binder:
        world = _World([None, None, None])
        session = _Session(world)
        with pytest.raises(binder.BindingRoundError):
            binder.spawn_parked_vehicle(session, "bay11", offset_m=(-1.5, 0.0))
        center_x, center_y = binder.BAY_CENTERS["bay11"]
        assert len(world.calls) == 3
        assert {round(call.location.x, 6) for call in world.calls} == {
            round(center_x - 1.5, 6)
        }
        assert {round(call.location.y, 6) for call in world.calls} == {
            round(center_y, 6)
        }
        assert session.actors == []


def test_explicit_offset_uses_the_exact_requested_placement() -> None:
    with _binder_module() as binder:
        vehicle = _Vehicle()
        world = _World([vehicle])
        session = _Session(world)
        spawned = binder.spawn_parked_vehicle(
            session, "bay11", offset_m=(-1.5, 0.0)
        )
        assert spawned is vehicle
        center_x, center_y = binder.BAY_CENTERS["bay11"]
        assert world.calls[0].location.x == pytest.approx(center_x - 1.5, abs=1e-9)
        assert world.calls[0].location.y == pytest.approx(center_y, abs=1e-9)
        assert session.actors == [vehicle]


def test_unsafe_explicit_offset_is_refused_before_spawning() -> None:
    with _binder_module() as binder:
        world = _World([_Vehicle()])
        session = _Session(world)
        with pytest.raises(binder.BindingRoundError):
            binder.spawn_parked_vehicle(session, "bay11", offset_m=(-4.0, 0.0))
        assert world.calls == []


@pytest.mark.parametrize(
    "offset",
    [["1.5", 0.0], (0.0, float("nan")), ("1,2",), (1.0,)],
)
def test_spawn_rejects_malformed_explicit_offsets(offset) -> None:
    with _binder_module() as binder:
        world = _World([_Vehicle()])
        session = _Session(world)
        with pytest.raises(ValueError):
            binder.spawn_parked_vehicle(session, "bay11", offset_m=offset)
        assert world.calls == []


def test_explicit_offset_spawn_with_unsafe_actor_is_destroyed() -> None:
    with _binder_module() as binder:
        oversized = _Vehicle(
            bbox=_BoundingBox(extent=_Vector(6.0, 0.94, 0.77))
        )
        world = _World([oversized])
        session = _Session(world)
        with pytest.raises(binder.BindingRoundError):
            binder.spawn_parked_vehicle(session, "bay11", offset_m=(-1.5, 0.0))
        assert oversized.is_alive is False
        assert session.actors == []


def test_default_spawn_keeps_the_existing_fallback_sequence() -> None:
    with _binder_module() as binder:
        vehicle = _Vehicle()
        world = _World([None, None, None, vehicle])
        session = _Session(world)
        spawned = binder.spawn_parked_vehicle(session, "bay11")
        assert spawned is vehicle
        center_x, _ = binder.BAY_CENTERS["bay11"]
        assert len(world.calls) == 4
        for call in world.calls[:3]:
            assert call.location.x == pytest.approx(center_x, abs=1e-9)
        assert world.calls[3].location.x == pytest.approx(
            center_x + 2.0, abs=1e-9
        )


# --------------------------------------------------------------------------- #
# 6. Production entrypoint wiring
# --------------------------------------------------------------------------- #


def test_production_entrypoint_passes_the_configured_offset() -> None:
    source = RUNNER.read_text(encoding="utf-8")
    tree = ast.parse(source)
    calls = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "spawn_parked_vehicle"
    ]
    assert len(calls) == 1
    keywords = {keyword.arg for keyword in calls[0].keywords}
    assert "offset_m" in keywords
    enclosing = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.If)
        and any(child is calls[0] for child in ast.walk(node))
    ]
    assert enclosing
    segment = ast.get_source_segment(
        source, max(enclosing, key=lambda node: node.lineno)
    )
    assert segment is not None
    assert "parked_obstacle_offset_m" in segment