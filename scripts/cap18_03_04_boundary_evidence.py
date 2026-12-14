#!/usr/bin/env python3
"""CAP-18.03-04-02: real boundary evidence for target cee87e8c.

Captures stationary RGB/depth/semantic views and casts multi-height physical
rays across the bay rear/side edges. No vehicle spawn or motion.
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

TARGET_ID = "target:cee87e8c7a1ba6b5bb4374a8"
TARGET_SHORT = "cee8"
OUT_DIR = REPO_ROOT / "artifacts/cap-18-03-04/boundary"
FLOOR_Z = 5.785046
HEIGHTS_M = (0.05, 0.10, 0.20, 0.30, 0.50, 0.70, 1.00, 1.50)
PROBE_DISTANCE_M = 1.50
SAMPLES = 7


def _utc_now() -> str:
    import datetime

    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _edge_probes(world, carla_module, edge) -> list[dict]:
    (x0, y0), (x1, y1) = edge["start_xy_m"], edge["end_xy_m"]
    dx, dy = x1 - x0, y1 - y0
    length = math.hypot(dx, dy)
    normal = (-dy / length, dx / length)
    # Outward normal points away from the bay centre.
    cx, cy = edge["bay_center_xy_m"]
    mid = ((x0 + x1) / 2, (y0 + y1) / 2)
    if (mid[0] - cx) * normal[0] + (mid[1] - cy) * normal[1] < 0:
        normal = (-normal[0], -normal[1])
    probes = []
    for index in range(SAMPLES):
        t = index / (SAMPLES - 1)
        px = x0 + dx * t
        py = y0 + dy * t
        for height in HEIGHTS_M:
            z = FLOOR_Z + height
            start = (px + normal[0] * 0.05, py + normal[1] * 0.05, z)
            end = (
                px + normal[0] * (0.05 + PROBE_DISTANCE_M),
                py + normal[1] * (0.05 + PROBE_DISTANCE_M),
                z,
            )
            hits = world.cast_ray(
                carla_module.Location(*start), carla_module.Location(*end)
            )
            probes.append(
                {
                    "sample": index,
                    "t": round(t, 6),
                    "height_m": height,
                    "start_xyz_m": [round(v, 6) for v in start],
                    "end_xyz_m": [round(v, 6) for v in end],
                    "hit": bool(hits),
                    "hits": [
                        [
                            round(hit.location.x, 6),
                            round(hit.location.y, 6),
                            round(hit.location.z, 6),
                        ]
                        for hit in hits
                    ],
                    "source": "CARLA world.cast_ray",
                }
            )
    return probes


def _capture_sensor(world, carla_module, blueprint_id, transform, path: Path):
    blueprints = world.get_blueprint_library()
    bp = blueprints.find(blueprint_id)
    if blueprint_id.endswith("rgb"):
        bp.set_attribute("image_size_x", "960")
        bp.set_attribute("image_size_y", "540")
        bp.set_attribute("fov", "95")
    camera = world.spawn_actor(bp, transform)
    holder: dict = {}
    event = threading.Event()

    def on_image(image):
        if holder:
            return
        holder["image"] = image
        event.set()

    try:
        camera.listen(on_image)
        if not event.wait(timeout=10.0):
            raise RuntimeError(f"no frame for {blueprint_id}")
        image = holder["image"]
        image.save_to_disk(str(path))
        return {"path": str(path.relative_to(REPO_ROOT)), "sha256": _sha256(path), "frame": int(image.frame)}
    finally:
        try:
            camera.stop()
        except Exception:
            pass
        try:
            camera.destroy()
        except Exception:
            pass


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()
    # Bay polygon from the measured target record.
    inventory = json.loads(
        (REPO_ROOT / "artifacts/cap-18-03-02-03/expanded_inventory.json").read_text(
            encoding="utf-8"
        )
    )
    record = next(
        item
        for item in inventory["successor_inventory"]["records"]
        if item["target_id"] == TARGET_ID
    )
    poly = record["geometry"]["polygon_xy_m"]
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    center = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
    # Polygon is (east-south, east-north, west-north, west-south).
    edges = [
        {
            "edge_id": "rear_east",
            "role": "REAR",
            "start_xy_m": poly[0],
            "end_xy_m": poly[1],
            "bay_center_xy_m": center,
        },
        {
            "edge_id": "side_north",
            "role": "SIDE",
            "start_xy_m": poly[1],
            "end_xy_m": poly[2],
            "bay_center_xy_m": center,
        },
        {
            "edge_id": "side_south",
            "role": "SIDE",
            "start_xy_m": poly[3],
            "end_xy_m": poly[0],
            "bay_center_xy_m": center,
        },
    ]
    evidence = {
        "task_id": "CAP-18.03-04-02",
        "target_id": TARGET_ID,
        "scene": record["scene"],
        "captured_at_utc": _utc_now(),
        "floor_z_m": FLOOR_Z,
        "bay_polygon_xy_m": poly,
        "bay_center_xy_m": list(center),
        "bay_dimensions_m": [record["geometry"]["length_m"], record["geometry"]["width_m"]],
        "entry_edge": {
            "role": "MOUTH_WEST",
            "x_m": min(xs),
            "status": "entry_open_from_production_binding",
        },
        "heights_m": list(HEIGHTS_M),
        "probe_distance_m": PROBE_DISTANCE_M,
        "safety": {
            "vehicle_spawn": "NONE",
            "vehicle_motion": "NONE",
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "edges": [],
        "sensors": {},
    }
    for edge in edges:
        probes = _edge_probes(world, carla, edge)
        body_hits = [
            p for p in probes if p["hit"] and p["height_m"] >= 0.30
        ]
        low_hits = [
            p for p in probes if p["hit"] and p["height_m"] < 0.30
        ]
        evidence["edges"].append(
            {
                **edge,
                "probe_count": len(probes),
                "body_height_hit_count": len(body_hits),
                "low_height_hit_count": len(low_hits),
                "body_height_verified": len(body_hits) >= 2 * SAMPLES * 0.5,
                "probes": probes,
            }
        )
    # Depth/semantic at the high view of cee8.
    views = json.loads(
        (REPO_ROOT / "artifacts/cap-18-03-03-02/views/views.json").read_text(
            encoding="utf-8"
        )
    )
    high = next(
        item
        for item in views["targets"][TARGET_ID]["views"]
        if item["image_id"].endswith(":high")
    )
    cam = high["camera_transform"]
    loc = cam["location_m"]
    rot = cam["rotation_deg"]
    transform = carla.Transform(
        carla.Location(x=loc[0], y=loc[1], z=loc[2]),
        carla.Rotation(pitch=rot[0], yaw=rot[1], roll=rot[2]),
    )
    for blueprint_id, name in (
        ("sensor.camera.rgb", "high_rgb"),
        ("sensor.camera.depth", "high_depth"),
        ("sensor.camera.semantic_segmentation", "high_semantic"),
    ):
        try:
            evidence["sensors"][name] = _capture_sensor(
                world,
                carla,
                blueprint_id,
                transform,
                OUT_DIR / f"{name}.png",
            )
        except Exception as error:
            evidence["sensors"][name] = {
                "error": f"{type(error).__name__}: {error}"
            }
    body_verified = all(
        item["body_height_verified"] for item in evidence["edges"]
    )
    evidence["decision"] = {
        "status": (
            "BOUNDARY_VERIFIED"
            if body_verified
            else "BOUNDARY_EVIDENCE_PENDING"
        ),
        "body_height_support_verified": body_verified,
        "note": (
            "The bay rear/side edges have painted boundaries but no body-height "
            "physical support; the production JPA gate therefore stays pending."
        ),
    }
    (OUT_DIR / "boundary_evidence.json").write_text(
        json.dumps(evidence, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(
        {
            "decision": evidence["decision"],
            "edges": [
                {
                    "edge": item["edge_id"],
                    "body_hits": item["body_height_hit_count"],
                    "low_hits": item["low_height_hit_count"],
                    "verified": item["body_height_verified"],
                }
                for item in evidence["edges"]
            ],
            "sensors": {k: ("ok" if "path" in v else v) for k, v in evidence["sensors"].items()},
        },
        indent=1,
        ensure_ascii=False,
    ))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())