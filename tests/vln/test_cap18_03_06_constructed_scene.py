from __future__ import annotations

import sys
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.constructed_scene import (  # noqa: E402
    LAYOUT_ID,
    ROLE_PREFIX,
    assert_no_target_keys,
    destroy_scene,
    layout_digest,
    layout_metadata,
    layout_placements,
    scene_actor_ids,
    spawn_scene,
)


@dataclass
class _Location:
    x: float
    y: float
    z: float


@dataclass
class _Rotation:
    pitch: float = 0.0
    yaw: float = 0.0
    roll: float = 0.0


@dataclass
class _Transform:
    location: _Location
    rotation: _Rotation


class _Carla:
    Location = _Location
    Rotation = _Rotation
    Transform = _Transform


class _Blueprint:
    def __init__(self) -> None:
        self.attributes: dict[str, str] = {}

    def set_attribute(self, name: str, value: str) -> None:
        self.attributes[name] = value


class _Library:
    def find(self, blueprint_id: str) -> _Blueprint:
        return _Blueprint()


class _Snapshot:
    frame = 42


class _Actor:
    def __init__(self, actor_id: int, type_id: str, attributes: dict) -> None:
        self.id = actor_id
        self.type_id = type_id
        self.attributes = dict(attributes)
        self.destroyed = False

    def destroy(self) -> None:
        self.destroyed = True


class _World:
    def __init__(self) -> None:
        self.actors: list[_Actor] = []
        self._next_id = 100

    def get_blueprint_library(self) -> _Library:
        return _Library()

    def try_spawn_actor(self, blueprint, transform):
        actor = _Actor(
            self._next_id,
            "static.prop.fake",
            dict(blueprint.attributes),
        )
        self._next_id += 1
        self.actors.append(actor)
        return actor

    def get_actors(self):
        return [actor for actor in self.actors if not actor.destroyed]

    def wait_for_tick(self, timeout_s):
        return None

    def get_snapshot(self):
        return _Snapshot()


def test_layout_is_deterministic_and_has_no_target_keys() -> None:
    first = layout_placements()
    second = layout_placements()
    assert len(first) == 33
    assert len({item.tag for item in first}) == 33
    assert all(item.yaw_deg == 0.0 for item in first)
    assert layout_digest(first) == layout_digest(second)
    assert assert_no_target_keys(layout_metadata()) == ()


def test_spawn_reuses_exact_scene_and_cleanup_destroys_it() -> None:
    world = _World()
    scene = spawn_scene(world, _Carla, floor_z_m=5.785, map_name="m")
    assert scene.complete
    assert len(scene.actor_ids) == 33
    assert scene.reused_existing is False
    assert all(
        actor.attributes["role_name"].startswith(ROLE_PREFIX)
        for actor in world.actors
    )

    again = spawn_scene(world, _Carla, floor_z_m=5.785, map_name="m")
    assert again.reused_existing is True
    assert again.actor_ids == scene.actor_ids

    destroyed = destroy_scene(world)
    assert destroyed == scene.actor_ids
    assert scene_actor_ids(world) == ()


def test_partial_scene_fails_closed() -> None:
    world = _World()
    scene = spawn_scene(world, _Carla, floor_z_m=5.785, map_name="m")
    world.actors.pop()
    try:
        spawn_scene(world, _Carla, floor_z_m=5.785, map_name="m")
    except RuntimeError as error:
        assert "partial" in str(error)
    else:  # pragma: no cover - must fail closed
        raise AssertionError("partial scene was silently accepted")
    assert scene.complete


def test_layout_id_is_cap_scoped() -> None:
    assert LAYOUT_ID == "cap18-03-06-east-row-08-09-10-v1"
    assert ROLE_PREFIX.startswith("vln_scene_")