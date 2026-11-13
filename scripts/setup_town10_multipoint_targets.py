#!/usr/bin/env python3
"""Place the two visual targets for the M1-VLN-CARLA-04C multi-point run.

The red guide is parked off the driving lane near the J719 branch-B mouth so
the fork decision sees a real target on the right without blocking the route.
The blue final car is parked 6 m beyond ``c_goal`` on road 255.

Run against an already-loaded Town10HD_Opt session:
    python scripts/setup_town10_multipoint_targets.py [--cleanup]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402

MAP_NAME = "Town10HD_Opt"
CLEAN_PREFIXES = ("town10_target", "town10_04c")
TARGETS = (
    {
        "name": "guide",
        "role": "town10_04c_guide",
        "blueprint": "vehicle.mini.cooper",
        "color": "104,4,8",
        "x": -100.0,
        "y": 38.0,
        "yaw": 0.159,
        "label": "红色引导车",
    },
    {
        "name": "final",
        "role": "town10_04c_final",
        "blueprint": "vehicle.ue4.audi.tt",
        "color": "27,54,118",
        "road_id": 255,
        "lane_id": -1,
        "s": 21.0,
        "label": "蓝色目标车",
    },
)


def cleanup(world):
    removed = []
    for actor in world.get_actors():
        role = actor.attributes.get("role_name", "")
        if role.startswith(CLEAN_PREFIXES):
            removed.append({"id": actor.id, "role": role})
            actor.destroy()
    return removed


def target_pose(world, item):
    if "road_id" in item:
        waypoint = world.get_map().get_waypoint_xodr(
            item["road_id"], item["lane_id"], item["s"]
        )
        if waypoint is None:
            raise RuntimeError(
                f"no waypoint road={item['road_id']} lane={item['lane_id']} s={item['s']}"
            )
        return carla.Transform(
            carla.Location(
                x=waypoint.transform.location.x,
                y=waypoint.transform.location.y,
                z=0.5,
            ),
            carla.Rotation(yaw=waypoint.transform.rotation.yaw),
        )
    return carla.Transform(
        carla.Location(x=item["x"], y=item["y"], z=0.5),
        carla.Rotation(yaw=item["yaw"]),
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--cleanup", action="store_true")
    parser.add_argument(
        "--final-only",
        action="store_true",
        help="spawn only the blue final target (used for J2 negatives)",
    )
    parser.add_argument(
        "--conflict",
        action="store_true",
        help="place the red guide west of j2 for the J2 conflict negative",
    )
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    if not world.get_map().name.endswith(MAP_NAME):
        raise RuntimeError(
            f"loaded map is {world.get_map().name!r}, expected {MAP_NAME!r}"
        )

    settings = world.get_settings()
    previous = (settings.synchronous_mode, settings.fixed_delta_seconds)
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)
    result = {"map": world.get_map().name, "removed": [], "targets": []}
    try:
        result["removed"] = cleanup(world)
        if not args.cleanup:
            library = world.get_blueprint_library()
            selected = (
                tuple(item for item in TARGETS if item["name"] == "final")
                if args.final_only
                else TARGETS
            )
            if args.conflict:
                selected = (
                    {
                        "name": "guide",
                        "role": "town10_04c_guide",
                        "blueprint": "vehicle.mini.cooper",
                        "color": "104,4,8",
                        "x": -75.0,
                        "y": 24.5,
                        "yaw": 0.159,
                        "label": "红色冲突目标",
                    },
                ) + tuple(item for item in selected if item["name"] == "final")
            for item in selected:
                blueprint = library.find(item["blueprint"])
                blueprint.set_attribute("role_name", item["role"])
                if blueprint.has_attribute("color"):
                    blueprint.set_attribute("color", item["color"])
                actor = world.try_spawn_actor(blueprint, target_pose(world, item))
                if actor is None:
                    raise RuntimeError(f"could not spawn target {item['name']}")
                for _ in range(20):
                    world.tick()
                actor.apply_control(
                    carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
                )
                transform = actor.get_transform()
                result["targets"].append(
                    {
                        "name": item["name"],
                        "label": item["label"],
                        "id": actor.id,
                        "role": item["role"],
                        "blueprint": actor.type_id,
                        "color": item["color"],
                        "x": round(transform.location.x, 3),
                        "y": round(transform.location.y, 3),
                        "z": round(transform.location.z, 3),
                        "yaw_deg": round(transform.rotation.yaw, 3),
                    }
                )
    finally:
        restored = world.get_settings()
        restored.synchronous_mode = previous[0]
        restored.fixed_delta_seconds = previous[1]
        world.apply_settings(restored)
    print(json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
