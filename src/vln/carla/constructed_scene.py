"""CAP-18.03-06: deterministic construction of a real, collidable parking row.

The east module of ``Carla/Maps/UndergroundCarPark`` already contains a real
painted parking row (the visible ``08``/``09``/``10`` bays), low wheel stops and
structural columns, but its non-entry edges are paint-only.  This module adds
real CARLA collision props (``static.prop.streetbarrier`` and
``static.prop.vendingmachine``) so the production boundary gate can measure
body-height physical support.

The layout is *scene authoring*: it lists barrier poses only.  It accepts no
target id, no slot polygon, no staging pose and no route; the parking target
must still be discovered and verified by the production chain from a real
scene snapshot.  ``assert_no_target_keys`` enforces that at runtime.

The module is stdlib-only; ``world`` and ``carla`` are injected.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "LAYOUT_ID",
    "ROLE_PREFIX",
    "SCENE_SCHEMA",
    "TARGET_FORBIDDEN_KEYS",
    "BarrierPlacement",
    "ConstructedScene",
    "layout_placements",
    "layout_digest",
    "layout_metadata",
    "assert_no_target_keys",
    "scene_actor_ids",
    "spawn_scene",
    "destroy_scene",
]

LAYOUT_ID = "cap18-03-06-east-row-08-09-10-v1"
ROLE_PREFIX = "vln_scene_cap18_03_06_"
SCENE_SCHEMA = "vln.carla.constructed_scene.v1"

_STREET_BARRIER = "static.prop.streetbarrier"
_VENDING = "static.prop.vendingmachine"
_PLANT_POT = "static.prop.plantpot01"

#: Keys that would turn this layout into a target registration.
TARGET_FORBIDDEN_KEYS = (
    "target_id",
    "target_bay",
    "target_bay_id",
    "target_slot",
    "slot_polygon",
    "target_polygon",
    "parking_slot",
    "staging_pose",
    "staging_xy",
    "entry_pose",
    "route",
    "waypoints",
)

#: Authoring geometry, in metres.  The three painted bays are centred at
#: y=-17.0, -20.925 and -24.95; each side wall is 0.85 m outside a 2.7 m bay
#: envelope so the measured paint line remains the effective soft support while
#: the physical barrier stays inside the production 1.5 m boundary probe.  The
#: rear wall is 0.78 m behind the discovered rear edge: still physical support
#: (< 0.8 m) and still inside the 1.5 m probe, but outside the occupancy
#: resolution band that otherwise turns edge cells UNKNOWN.
_SIDE_ROWS = (
    ("A_north", -14.624),
    ("B_north", -18.874),
    ("B_south", -23.866),
    ("C_south", -27.326),
)
_SIDE_ROW_COUNT = 6
_SIDE_ROW_X0 = -1.3725
_SIDE_ROW_STEP_M = 1.1
_REAR_X_M = 4.985
_REAR_BAYS = (
    ("A", -17.0),
    ("B", -20.925),
    ("C", -24.95),
)
_REAR_OFFSETS_M = (-1.0, 0.0, 1.0)
_Z_OFFSET_M = 0.02


@dataclass(frozen=True)
class BarrierPlacement:
    tag: str
    blueprint: str
    x_m: float
    y_m: float
    yaw_deg: float = 0.0
    z_offset_m: float = _Z_OFFSET_M

    def __post_init__(self) -> None:
        if type(self.tag) is not str or not self.tag.strip():
            raise ValueError("tag must be a non-blank string")
        if type(self.blueprint) is not str or not self.blueprint.startswith(
            "static.prop."
        ):
            raise ValueError("blueprint must be a static.prop asset")
        for name in ("x_m", "y_m", "yaw_deg", "z_offset_m"):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(float(value)):
                raise ValueError(f"{name} must be a finite number")

    @property
    def role_name(self) -> str:
        return f"{ROLE_PREFIX}{self.tag}"

    def to_metadata(self) -> dict:
        return {
            "tag": self.tag,
            "blueprint": self.blueprint,
            "x_m": round(self.x_m, 6),
            "y_m": round(self.y_m, 6),
            "yaw_deg": round(self.yaw_deg, 6),
            "z_offset_m": round(self.z_offset_m, 6),
        }


@dataclass(frozen=True)
class ConstructedScene:
    layout_id: str
    map_name: str
    floor_z_m: float
    placements: tuple[BarrierPlacement, ...]
    actor_ids: tuple[int, ...]
    failures: tuple[str, ...]
    frame: Optional[int]
    reused_existing: bool = False

    @property
    def complete(self) -> bool:
        return not self.failures and len(self.actor_ids) == len(self.placements)

    def to_metadata(self) -> dict:
        return {
            "schema": SCENE_SCHEMA,
            "layout_id": self.layout_id,
            "map_name": self.map_name,
            "floor_z_m": round(self.floor_z_m, 6),
            "layout_digest": layout_digest(self.placements),
            "placement_count": len(self.placements),
            "actor_count": len(self.actor_ids),
            "actor_ids": list(self.actor_ids),
            "failures": list(self.failures),
            "frame": self.frame,
            "reused_existing": self.reused_existing,
            "complete": self.complete,
            "placements": [item.to_metadata() for item in self.placements],
        }


def layout_placements() -> tuple[BarrierPlacement, ...]:
    placements: list[BarrierPlacement] = []
    for tag, y in _SIDE_ROWS:
        for index in range(_SIDE_ROW_COUNT):
            placements.append(
                BarrierPlacement(
                    tag=f"{tag}_{index}",
                    blueprint=_STREET_BARRIER,
                    x_m=_SIDE_ROW_X0 + index * _SIDE_ROW_STEP_M,
                    y_m=y,
                    yaw_deg=0.0,
                )
            )
    for bay, center_y in _REAR_BAYS:
        for index, offset in enumerate(_REAR_OFFSETS_M):
            placements.append(
                BarrierPlacement(
                    tag=f"rear_{bay}_{index}",
                    blueprint=_VENDING,
                    x_m=_REAR_X_M,
                    y_m=center_y + offset,
                    yaw_deg=0.0,
                )
            )
    return tuple(placements)


def layout_digest(placements: Sequence[BarrierPlacement]) -> str:
    payload = json.dumps(
        [item.to_metadata() for item in placements],
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def layout_metadata() -> dict:
    placements = layout_placements()
    return {
        "schema": SCENE_SCHEMA,
        "layout_id": LAYOUT_ID,
        "role_prefix": ROLE_PREFIX,
        "layout_digest": layout_digest(placements),
        "placement_count": len(placements),
        "placements": [item.to_metadata() for item in placements],
        "authoring_note": (
            "Scene authoring only: barrier poses enclose the existing painted "
            "row. No target id, slot polygon, staging pose or route is stored; "
            "the target must be re-discovered from a real scene snapshot."
        ),
    }


def assert_no_target_keys(mapping: Mapping[str, Any]) -> tuple[str, ...]:
    return tuple(key for key in TARGET_FORBIDDEN_KEYS if key in mapping)


def scene_actor_ids(world: object) -> tuple[int, ...]:
    ids: list[int] = []
    for actor in world.get_actors():
        role = str(getattr(actor, "attributes", {}).get("role_name", ""))
        if role.startswith(ROLE_PREFIX):
            ids.append(int(actor.id))
    return tuple(sorted(ids))


def spawn_scene(
    world: object,
    carla_module: object,
    *,
    floor_z_m: float,
    map_name: str,
    reuse_existing: bool = True,
) -> ConstructedScene:
    """Spawn the authored layout, or reuse an exact existing instance."""

    if not math.isfinite(float(floor_z_m)):
        raise ValueError("floor_z_m must be finite")
    placements = layout_placements()
    existing = scene_actor_ids(world)
    if existing:
        if not reuse_existing:
            raise RuntimeError(f"scene actors already present: {list(existing)}")
        if len(existing) != len(placements):
            raise RuntimeError(
                f"scene is partial: {len(existing)} of {len(placements)} actors"
            )
        return ConstructedScene(
            layout_id=LAYOUT_ID,
            map_name=map_name,
            floor_z_m=float(floor_z_m),
            placements=placements,
            actor_ids=existing,
            failures=(),
            frame=_frame(world),
            reused_existing=True,
        )

    library = world.get_blueprint_library()
    actor_ids: list[int] = []
    failures: list[str] = []
    for placement in placements:
        blueprint = library.find(placement.blueprint)
        blueprint.set_attribute("role_name", placement.role_name)
        transform = carla_module.Transform(
            carla_module.Location(
                x=placement.x_m,
                y=placement.y_m,
                z=float(floor_z_m) + placement.z_offset_m,
            ),
            carla_module.Rotation(0.0, placement.yaw_deg, 0.0),
        )
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is None:
            failures.append(placement.tag)
        else:
            actor_ids.append(int(actor.id))
    _wait_for_tick(world, 3.0)
    return ConstructedScene(
        layout_id=LAYOUT_ID,
        map_name=map_name,
        floor_z_m=float(floor_z_m),
        placements=placements,
        actor_ids=tuple(actor_ids),
        failures=tuple(failures),
        frame=_frame(world),
        reused_existing=False,
    )


def destroy_scene(world: object) -> tuple[int, ...]:
    destroyed: list[int] = []
    for actor in list(world.get_actors()):
        role = str(getattr(actor, "attributes", {}).get("role_name", ""))
        if role.startswith(ROLE_PREFIX):
            destroyed.append(int(actor.id))
            actor.destroy()
    _wait_for_tick(world, 2.0)
    return tuple(sorted(destroyed))


def _wait_for_tick(world: object, timeout_s: float) -> None:
    wait = getattr(world, "wait_for_tick", None)
    if wait is None:
        return
    try:
        wait(timeout_s)
    except Exception:
        pass


def _frame(world: object) -> Optional[int]:
    try:
        return int(world.get_snapshot().frame)
    except Exception:
        return None