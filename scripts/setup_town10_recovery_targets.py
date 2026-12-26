#!/usr/bin/env python3
"""Place the real obstacle and targets for the 04D/05A j2c recovery layouts.

``north`` is the 04D layout: the sprinter blocks the northbound road-296 route
while the eastbound road-255 route stays clear.  ``east`` is the 05A mirror:
the sprinter blocks the eastbound route and the northbound route to ``n1``
stays clear.  ``north_east`` keeps the north blocker and moves the red guide
west so the east-to-north junction connector stays clear.  The red guide is
visible on the blocked choice; the blue final car is visible on the recovery
route.  Run against a loaded Town10HD_Opt world.

    python scripts/setup_town10_recovery_targets.py --layout north
    python scripts/setup_town10_recovery_targets.py --layout east
    python scripts/setup_town10_recovery_targets.py --layout north_east
    python scripts/setup_town10_recovery_targets.py --layout continuation
    python scripts/setup_town10_recovery_targets.py --cleanup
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
CLEAN_PREFIXES = ("town10_target", "town10_04c", "04d_", "05a_", "05b_", "06_")

NORTH_TARGETS = (
    {
        "name": "blocker",
        "role": "04d_blocker",
        "blueprint": "vehicle.sprinter.mercedes",
        "color": "200,200,200",
        "fixed": {"x": -55.2, "y": 22.8},
        "yaw": 0.0,
        "label": "真实北向阻挡车辆",
    },
    {
        "name": "guide",
        "role": "town10_04c_guide",
        "blueprint": "vehicle.mini.cooper",
        "color": "104,4,8",
        "fixed": {"x": -48.1, "y": 13.5},
        "yaw": 0.159,
        "label": "红色左侧引导车",
    },
    {
        "name": "final",
        "role": "town10_04c_final",
        "blueprint": "vehicle.ue4.audi.tt",
        "color": "27,54,118",
        "road_id": 255,
        "lane_id": -1,
        "s": 26.0,
        "label": "蓝色最终目标车",
    },
)

EAST_TARGETS = (
    {
        "name": "blocker",
        "role": "05a_east_blocker",
        "blueprint": "vehicle.sprinter.mercedes",
        "color": "200,200,200",
        "fixed": {"x": -55.2, "y": 25.6},
        "yaw": 0.0,
        "label": "真实东向阻挡车辆（车道北侧）",
    },
    {
        "name": "guide",
        "role": "05a_east_guide",
        "blueprint": "vehicle.ue4.audi.tt",
        "color": "104,4,8",
        "fixed": {"x": -42.0, "y": 23.2},
        "yaw": 0.16,
        "label": "红色东向引导车（障碍南侧可见）",
    },
    {
        "name": "final",
        "role": "05a_east_final",
        "blueprint": "vehicle.ue4.audi.tt",
        "color": "27,54,118",
        "fixed": {"x": -53.0, "y": 18.0},
        "yaw": 180.0,
        "label": "蓝色北向目标车（北支路线左侧约 4 m 外）",
    },
)

NORTH_EAST_TARGETS = (
    {
        "name": "blocker",
        "role": "05a_ne_blocker",
        "blueprint": "vehicle.sprinter.mercedes",
        "color": "200,200,200",
        "fixed": {"x": -55.2, "y": 22.8},
        "yaw": 0.0,
        "label": "真实北向阻挡车辆",
    },
    {
        "name": "guide",
        "role": "05a_ne_guide",
        "blueprint": "vehicle.ue4.audi.tt",
        "color": "104,4,8",
        "fixed": {"x": -50.5, "y": 13.5},
        "yaw": 0.159,
        "label": "红色北向引导车（东支连接线西侧 5 m 外）",
    },
    {
        "name": "final",
        "role": "05a_ne_final",
        "blueprint": "vehicle.ue4.audi.tt",
        "color": "27,54,118",
        "fixed": {"x": -40.8, "y": 24.57},
        "yaw": 0.16,
        "label": "蓝色东向目标车",
    },
)


CONTINUATION_TARGETS = (
    {
        "name": "blocker",
        "role": "06_blocker",
        "blueprint": "vehicle.sprinter.mercedes",
        "color": "200,200,200",
        "fixed": {"x": -55.2, "y": 22.8},
        "yaw": 0.0,
        "label": "真实北向阻挡车辆",
    },
    {
        "name": "guide",
        "role": "06_guide",
        "blueprint": "vehicle.mini.cooper",
        "color": "104,4,8",
        "fixed": {"x": -48.1, "y": 13.5},
        "yaw": 0.159,
        "label": "红色北向引导车",
    },
    {
        "name": "final",
        "role": "06_final",
        "blueprint": "vehicle.ue4.audi.tt",
        "color": "27,54,118",
        "fixed": {"x": -26.0, "y": 24.6},
        "yaw": 0.16,
        "label": "蓝色东向目标车（e_goal 之后 10 m）",
    },
)

LAYOUTS = {"north": NORTH_TARGETS, "east": EAST_TARGETS, "north_east": NORTH_EAST_TARGETS, "continuation": CONTINUATION_TARGETS}


def cleanup(world):
    removed = []
    for actor in world.get_actors():
        role = actor.attributes.get("role_name", "")
        if role.startswith(CLEAN_PREFIXES):
            removed.append({"id": actor.id, "role": role})
            actor.destroy()
    return removed


def pose_for(world, item):
    if "fixed" in item:
        return carla.Transform(
            carla.Location(x=item["fixed"]["x"], y=item["fixed"]["y"], z=0.5),
            carla.Rotation(yaw=item.get("yaw", 0.0)),
        )
    if "yaw_from" in item:
        road, lane, s = item["yaw_from"]
        waypoint = world.get_map().get_waypoint_xodr(road, lane, s)
        return carla.Transform(
            carla.Location(x=item["fixed"]["x"], y=item["fixed"]["y"], z=0.5),
            carla.Rotation(yaw=waypoint.transform.rotation.yaw),
        )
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


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--layout",
        choices=tuple(LAYOUTS),
        default="north",
        help="north blocks the 04D north route; east blocks the 05A east route",
    )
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
    result = {"map": world.get_map().name, "layout": args.layout, "removed": [], "targets": []}
    try:
        result["removed"] = cleanup(world)
        if not args.cleanup:
            library = world.get_blueprint_library()
            for item in LAYOUTS[args.layout]:
                blueprint = library.find(item["blueprint"])
                blueprint.set_attribute("role_name", item["role"])
                if blueprint.has_attribute("color"):
                    blueprint.set_attribute("color", item["color"])
                actor = world.try_spawn_actor(blueprint, pose_for(world, item))
                if actor is None:
                    raise RuntimeError(f"could not spawn target {item['name']}")
                for _ in range(20):
                    world.tick()
                actor.apply_control(
                    carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
                )
                transform = actor.get_transform()
                extent = actor.bounding_box.extent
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
                        "bbox_extent": {
                            "x": round(extent.x, 3),
                            "y": round(extent.y, 3),
                            "z": round(extent.z, 3),
                        },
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
