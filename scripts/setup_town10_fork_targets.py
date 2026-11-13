#!/usr/bin/env python3
"""Place the two visual targets for the M1-VLN-CARLA-04A-02 fork experiment.

The targets are parked in lane -1 a few metres beyond each terminal goal, so
they are visible on the branch but do not occupy the goal pose.  Run this
against the already-loaded Town10HD_Opt session; it never starts/stops CARLA.

    python scripts/setup_town10_fork_targets.py --cleanup
    python scripts/setup_town10_fork_targets.py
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
ROLE_PREFIX = "town10_target"
TARGETS = (
    {
        "name": "A",
        "role": "town10_target_A",
        "blueprint": "vehicle.ue4.audi.tt",
        "color": "27,54,118",
        "road_id": 736,
        "lane_id": -1,
        "s": 24.0,
        "label": "蓝色轿车",
    },
    {
        "name": "B",
        "role": "town10_target_B",
        "blueprint": "vehicle.mini.cooper",
        "color": "104,4,8",
        "road_id": 18,
        "lane_id": -1,
        "s": 9.0,
        "label": "红色轿车",
    },
)


def _target_pose(world, item):
    waypoint = world.get_map().get_waypoint_xodr(
        item["road_id"], item["lane_id"], item["s"]
    )
    if waypoint is None:
        raise RuntimeError(
            f"no waypoint road={item['road_id']} lane={item['lane_id']} s={item['s']}"
        )
    transform = waypoint.transform
    return carla.Transform(
        carla.Location(
            x=transform.location.x,
            y=transform.location.y,
            z=0.5,
        ),
        carla.Rotation(yaw=transform.rotation.yaw),
    )


def cleanup(world):
    removed = []
    for actor in world.get_actors():
        if actor.attributes.get("role_name", "").startswith(ROLE_PREFIX):
            removed.append({"id": actor.id, "role": actor.attributes.get("role_name")})
            actor.destroy()
    return removed


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--cleanup", action="store_true")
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
            for item in TARGETS:
                blueprint = library.find(item["blueprint"])
                blueprint.set_attribute("role_name", item["role"])
                if blueprint.has_attribute("color"):
                    blueprint.set_attribute("color", item["color"])
                actor = world.try_spawn_actor(blueprint, _target_pose(world, item))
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
                        "road_id": item["road_id"],
                        "lane_id": item["lane_id"],
                        "s": item["s"],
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
