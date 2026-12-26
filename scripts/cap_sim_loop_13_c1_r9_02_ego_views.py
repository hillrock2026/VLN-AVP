#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R9-02: fresh camera evidence from the existing ego.

Attaches temporary RGB / depth / semantic cameras to the existing stationary
observation ego (found by role prefix), captures one frame per sensor, saves
the images with frame/transform/sha256 metadata, then destroys only the
sensors it created.  It never spawns a vehicle, never applies control and
never moves the ego.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

VIEWS = (
    ("front", (0.0, 0.0, 1.65), (-8.0, 0.0, 0.0), "sensor.camera.rgb", "rgb"),
    ("depth", (0.0, 0.0, 1.65), (-25.0, 0.0, 0.0), "sensor.camera.depth", "depth"),
    ("semantic", (0.0, 0.0, 1.65), (-25.0, 0.0, 0.0), "sensor.camera.semantic_segmentation", "semantic"),
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--role-prefix", default="vln_")
    parser.add_argument("--out-dir", required=True)
    args = parser.parse_args()

    import carla  # noqa: PLC0415

    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    ego = None
    for actor in world.get_actors():
        if "vehicle" not in actor.type_id:
            continue
        if actor.attributes.get("role_name", "").startswith(args.role_prefix):
            ego = actor
            break
    if ego is None:
        raise SystemExit("no stationary observation ego found")

    blueprint_library = world.get_blueprint_library()
    records = []
    sensors = []
    try:
        for name, offset, rotation, blueprint_id, kind in VIEWS:
            blueprint = blueprint_library.find(blueprint_id)
            blueprint.set_attribute("image_size_x", "960")
            blueprint.set_attribute("image_size_y", "540")
            if kind == "semantic":
                blueprint.set_attribute("sensor_tick", "0.0")
            transform = carla.Transform(
                carla.Location(x=offset[0], y=offset[1], z=offset[2]),
                carla.Rotation(rotation[0], rotation[1], rotation[2]),
            )
            sensor = world.spawn_actor(blueprint, transform, attach_to=ego)
            sensors.append(sensor)

        # Keep only the latest frame from each sensor.
        latest: dict[int, object] = {}

        def on_image(image, sensor_id):
            latest[sensor_id] = image

        for sensor in sensors:
            sensor.listen(lambda image, sid=sensor.id: on_image(image, sid))

        deadline = time.time() + 30.0
        while time.time() < deadline and len(latest) < len(sensors):
            world.wait_for_tick(0.5)
        time.sleep(0.5)

        for (name, offset, rotation, blueprint_id, kind), sensor in zip(VIEWS, sensors):
            image = latest.get(sensor.id)
            if image is None:
                records.append({"view_id": name, "kind": kind, "status": "NO_FRAME"})
                continue
            extension = {"rgb": "png", "depth": "png", "semantic": "png"}[kind]
            path = out_dir / f"{name}.{extension}"
            image.save_to_disk(str(path))
            transform = sensor.get_transform()
            records.append(
                {
                    "view_id": name,
                    "kind": kind,
                    "sensor": blueprint_id,
                    "file": str(path),
                    "sha256": sha256_file(path),
                    "frame": int(image.frame),
                    "width": int(image.width),
                    "height": int(image.height),
                    "camera_transform": {
                        "location_m": [
                            round(transform.location.x, 6),
                            round(transform.location.y, 6),
                            round(transform.location.z, 6),
                        ],
                        "rotation_deg": [
                            round(transform.rotation.pitch, 6),
                            round(transform.rotation.yaw, 6),
                            round(transform.rotation.roll, 6),
                        ],
                    },
                }
            )
    finally:
        for sensor in sensors:
            try:
                sensor.stop()
                sensor.destroy()
            except Exception:
                pass

    pose = ego.get_transform()
    payload = {
        "schema": "vln.cap_sim_loop_13_c1_r9_02.ego_views.v1",
        "captured_at_utc": utc_now(),
        "ego": {
            "actor_id": int(ego.id),
            "type_id": ego.type_id,
            "role_name": ego.attributes.get("role_name"),
            "pose": [
                round(pose.location.x, 6),
                round(pose.location.y, 6),
                round(pose.location.z, 6),
                round(pose.rotation.yaw, 6),
            ],
            "speed_mps": round(
                (
                    ego.get_velocity().x ** 2
                    + ego.get_velocity().y ** 2
                    + ego.get_velocity().z ** 2
                ) ** 0.5,
                6,
            ),
        },
        "views": records,
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "vehicle_spawned": False,
            "temporary_sensors_destroyed": True,
        },
    }
    (out_dir / "views.json").write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(json.dumps({k: v for k, v in payload.items() if k != "views"}, indent=1))
    print(json.dumps(records, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
