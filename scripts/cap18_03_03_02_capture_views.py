#!/usr/bin/env python3
"""CAP-18.03-03-02: capture real stationary camera views of the three targets.

Adds only temporary RGB camera sensors at fixed world poses; no vehicle is
spawned, moved or controlled.  Saves one PNG per view plus frame/transform
metadata for the scene-understanding evidence bundle.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import threading
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402

TARGETS = {
    "target:e43d223f7b0c4883f05e8edb": {
        "short": "e43d",
        "center": (-5.979829, -25.0),
        "heading_deg": 0.0,
    },
    "target:1de381dfa4b83c9a74f1d105": {
        "short": "1de3",
        "center": (-6.479829, -17.0),
        "heading_deg": 0.0,
    },
    "target:dd0cd6f4a7b676c5b6a2d783": {
        "short": "dd0c",
        "center": (-6.479829, -21.0),
        "heading_deg": 0.0,
    },
    "target:cee87e8c7a1ba6b5bb4374a8": {
        "short": "cee8",
        "center": (1.020171, -16.5),
        "heading_deg": 0.0,
    },
}

#: Fixed, collision-free camera poses west/above each bay mouth, looking at the
#: bay centre.  z is between the measured floor 5.8 and ceiling 9.0.
VIEWS = (
    {
        "view_id": "high",
        "role": "target_high_oblique",
        "x_offset": -3.4,
        "y_offset": 0.0,
        "z": 7.30,
        "fov": 95.0,
    },
    {
        "view_id": "front",
        "role": "target_front",
        "x_offset": -2.4,
        "y_offset": 0.0,
        "z": 6.35,
        "fov": 95.0,
    },
    {
        "view_id": "left",
        "role": "target_left_oblique",
        "x_offset": -2.9,
        "y_offset": -2.8,
        "z": 6.95,
        "fov": 95.0,
    },
)


def _utc_now() -> str:
    import datetime

    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _look_at(camera_xyz, target_xyz):
    dx = target_xyz[0] - camera_xyz[0]
    dy = target_xyz[1] - camera_xyz[1]
    dz = target_xyz[2] - camera_xyz[2]
    yaw = math.degrees(math.atan2(dy, dx))
    pitch = math.degrees(math.atan2(dz, math.hypot(dx, dy)))
    return yaw, pitch


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--out-dir", default=str(REPO_ROOT / "artifacts/cap-18-03-03-02/views")
    )
    parser.add_argument("--target-id", default="")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()
    map_name = world.get_map().name
    blueprints = world.get_blueprint_library()
    if not blueprints.filter("sensor.camera.rgb"):
        raise RuntimeError("sensor.camera.rgb blueprint is unavailable")
    blueprint = blueprints.find("sensor.camera.rgb")

    summary = {
        "task_id": "CAP-18.03-03-02",
        "map_name": map_name,
        "captured_at_utc": _utc_now(),
        "world_frame": int(world.get_snapshot().frame),
        "safety": {
            "vehicle_spawn": "NONE",
            "vehicle_motion": "NONE",
            "vehicle_control": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "targets": {},
    }
    selected = (
        {args.target_id: TARGETS[args.target_id]}
        if args.target_id
        else TARGETS
    )
    for target_id, target in selected.items():
        target_dir = out_dir / target["short"]
        target_dir.mkdir(parents=True, exist_ok=True)
        target_xyz = (target["center"][0], target["center"][1], 5.95)
        records = []
        for view in VIEWS:
            cam_xyz = (
                target["center"][0] + view["x_offset"],
                target["center"][1] + view["y_offset"],
                view["z"],
            )
            yaw, pitch = _look_at(cam_xyz, target_xyz)
            transform = carla.Transform(
                carla.Location(x=cam_xyz[0], y=cam_xyz[1], z=cam_xyz[2]),
                carla.Rotation(pitch=pitch, yaw=yaw, roll=0.0),
            )
            bp = blueprint
            bp.set_attribute("image_size_x", "960")
            bp.set_attribute("image_size_y", "540")
            bp.set_attribute("fov", str(view["fov"]))
            bp.set_attribute("sensor_tick", "0.0")
            camera = None
            frame_holder: dict = {}
            event = threading.Event()

            def on_image(image, holder=frame_holder, flag=event):
                if holder:
                    return
                holder["image"] = image
                flag.set()

            try:
                camera = world.spawn_actor(bp, transform)
                frame_before = int(world.get_snapshot().frame)
                camera.listen(on_image)
                if not event.wait(timeout=10.0):
                    raise RuntimeError(
                        f"no camera frame for {target['short']}/{view['view_id']}"
                    )
                image = frame_holder["image"]
                path = target_dir / f"{view['view_id']}.png"
                image.save_to_disk(str(path))
                frame_after = int(world.get_snapshot().frame)
                records.append(
                    {
                        "image_id": f"{target['short']}:{view['view_id']}",
                        "role": view["role"],
                        "path": str(path.relative_to(REPO_ROOT)),
                        "sha256": _sha256(path),
                        "width": int(image.width),
                        "height": int(image.height),
                        "frame_id": int(image.frame),
                        "sim_frame": int(image.frame),
                        "frame_before": frame_before,
                        "frame_after": frame_after,
                        "timestamp_s": round(time.time(), 6),
                        "camera_transform": {
                            "location_m": [round(v, 6) for v in cam_xyz],
                            "rotation_deg": [
                                round(pitch, 6),
                                round(yaw, 6),
                                0.0,
                            ],
                            "fov": view["fov"],
                            "look_at_xyz_m": [round(v, 6) for v in target_xyz],
                        },
                        "source": "carla.sensor.camera.rgb",
                    }
                )
            finally:
                if camera is not None:
                    try:
                        camera.stop()
                    except Exception:
                        pass
                    try:
                        camera.destroy()
                    except Exception:
                        pass
        summary["targets"][target_id] = {
            "center_xy_m": list(target["center"]),
            "heading_deg": target["heading_deg"],
            "views": records,
        }
    (out_dir / "views.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(summary, indent=1, ensure_ascii=False)[:4000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())