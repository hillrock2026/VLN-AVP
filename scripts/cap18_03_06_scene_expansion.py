#!/usr/bin/env python3
"""CAP-18.03-06: construct a real enclosed parking row and verify a discovered target.

This runner composes existing production components only:

``constructed_scene`` layout -> real collision props
    -> real ego + RGB/depth/semantic observation + ``SceneSnapshot``
    -> production ray-cast occupancy
    -> ``reconstruct_scene_geometry`` + ``discover_parking_targets``
    -> production ``verify_boundary_support``

It never selects a target by id, never registers a slot polygon, never creates
a Kernel session and never moves a vehicle.  The ego is spawned stationary for
observation only and destroyed before the runner exits.  The constructed scene
props are kept (``--destroy`` removes them explicitly).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.boundary_verification import verify_boundary_support  # noqa: E402
from vln.carla.constructed_scene import (  # noqa: E402
    LAYOUT_ID,
    ROLE_PREFIX,
    assert_no_target_keys,
    destroy_scene,
    layout_metadata,
    scene_actor_ids,
    spawn_scene,
)
from vln.carla.parking_target_discovery import (  # noqa: E402
    TARGET_VALID,
    discover_parking_targets,
    scene_identity_for_model,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.runtime_occupancy import snapshot_from_capture_result  # noqa: E402
from vln.carla.scene_geometry import (  # noqa: E402
    DiscoveryConfig,
    reconstruct_scene_geometry,
)
from vln.carla.scene_snapshot import collect_scene_snapshot  # noqa: E402
from vln.carla.target_region_capture import (  # noqa: E402
    build_target_region_spec,
    capture_target_region,
)

TASK_ID = "CAP-18.03-06"
DEFAULT_OUT = REPO_ROOT / "artifacts/cap-18-03-06/phase1-final"
EGO_ROLE = "vln_cap180306_ego"
EGO_VEHICLE = "vehicle.dodge.charger"
#: Stationary observation / planning start pose in the aisle west of the row.
#: The front bumper stays >= 4 m from the bay mouth so the ego itself is not
#: the approach-corridor blockage seen by the production candidate rules.
EGO_POSE = (-9.0, -17.0, 0.35, 0.0)
#: The constructed row plus its west approach.  Only targets inside this
#: window are boundary-audited here; the rest of the inventory keeps its own
#: measured status and is reported as out of this construction region.
CONSTRUCTED_ROI = (-4.0, 7.0, -30.0, -10.0)
#: Target + approach region captured by the production occupancy probes.
OCCUPANCY_ROI = ((-6.5, -24.5), (4.5, -24.5), (4.5, -13.5), (-6.5, -13.5))
OCC_RESOLUTION_M = 0.2
OCC_MARGIN_M = 0.2
OCC_SAMPLE_STEP_M = 0.10
MAX_CAPTURE_CELLS = 12000
GROUND_OFFSET_M = 0.035
BODY_BOTTOM_OFFSET_M = 0.115
BODY_TOP_OFFSET_M = 1.615
DISCOVERY_CONFIG = {
    "center_step_cells": 1,
    "max_center_samples": 12000,
    "max_candidates": 600,
    "max_floor_levels": 2,
}
VIEW_SPECS = (
    ("front", (0.0, 0.0, -8.0), 0.0, "rgb"),
    ("front_left", (0.0, 0.0, -8.0), -32.0, "rgb"),
    ("high", (0.0, 0.0, -25.0), 0.0, "rgb"),
    ("depth", (0.0, 0.0, -25.0), 0.0, "depth"),
    ("semantic", (0.0, 0.0, -25.0), 0.0, "semantic"),
)
_SIDE_ORDER = {"front": 0, "right": 1, "back": 2, "left": 3}


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def sha256_file(path: Path) -> str:
    import hashlib

    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def spawn_ego(world, carla_module, floor_z_m: float):
    blueprint = world.get_blueprint_library().find(EGO_VEHICLE)
    blueprint.set_attribute("role_name", EGO_ROLE)
    x, y, dz, yaw = EGO_POSE
    for z_extra in (dz, dz + 0.25, dz + 0.5):
        transform = carla_module.Transform(
            carla_module.Location(x=x, y=y, z=floor_z_m + z_extra),
            carla_module.Rotation(0.0, yaw, 0.0),
        )
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is not None:
            return actor
    raise RuntimeError("stationary ego spawn failed")


def settle(ego, timeout_s: float = 15.0) -> dict:
    deadline = time.time() + timeout_s
    speed = float("inf")
    while time.time() < deadline:
        velocity = ego.get_velocity()
        speed = math.sqrt(
            float(velocity.x) ** 2
            + float(velocity.y) ** 2
            + float(velocity.z) ** 2
        )
        if speed <= 0.05:
            break
        time.sleep(0.2)
    transform = ego.get_transform()
    return {
        "actor_id": int(ego.id),
        "type_id": str(ego.type_id),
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
        "speed_mps": round(speed, 6),
    }


def capture_sensor(world, carla_module, blueprint_id: str, transform, path: Path, tag: str):
    bp = world.get_blueprint_library().find(blueprint_id)
    if tag == "rgb":
        bp.set_attribute("image_size_x", "960")
        bp.set_attribute("image_size_y", "540")
        bp.set_attribute("fov", "95")
    else:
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
        if not event.wait(timeout=15.0):
            raise RuntimeError(f"no frame for {blueprint_id}")
        image = holder["image"]
        image.save_to_disk(str(path))
        return {
            "kind": tag,
            "sensor": blueprint_id,
            "file": str(path.relative_to(REPO_ROOT)),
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
    finally:
        try:
            camera.stop()
        except Exception:
            pass
        try:
            camera.destroy()
        except Exception:
            pass


def observe(world, carla_module, *, out_dir: Path, floor_z_m: float, map_name: str):
    views_dir = out_dir / "views"
    views_dir.mkdir(parents=True, exist_ok=True)
    ego = spawn_ego(world, carla_module, floor_z_m)
    records = []
    try:
        try:
            world.wait_for_tick(2.0)
        except Exception:
            pass
        time.sleep(0.3)
        ego_state = settle(ego)
        if ego_state["location_m"] == [0.0, 0.0, 0.0]:
            try:
                world.wait_for_tick(2.0)
            except Exception:
                pass
            time.sleep(0.5)
            ego_state = settle(ego)
        ego_location = ego.get_transform().location
        base_z = float(floor_z_m) + 1.45
        for name, (dx, dy, pitch), yaw, kind in VIEW_SPECS:
            transform = carla_module.Transform(
                carla_module.Location(
                    x=ego_location.x + dx,
                    y=ego_location.y + dy,
                    z=base_z + 0.2,
                ),
                carla_module.Rotation(pitch, yaw, 0.0),
            )
            suffix = "png"
            path = views_dir / f"{name}.{suffix}"
            blueprint = {
                "rgb": "sensor.camera.rgb",
                "depth": "sensor.camera.depth",
                "semantic": "sensor.camera.semantic_segmentation",
            }[kind]
            record = capture_sensor(
                world, carla_module, blueprint, transform, path, kind
            )
            record["view_id"] = name
            records.append(record)
        snapshot = collect_scene_snapshot(
            world,
            carla_module,
            ego_actor_id=int(ego.id),
            static_region_radius_m=40.0,
            server_version=None,
            endpoint=None,
        )
    finally:
        ego.destroy()
        try:
            world.wait_for_tick(2.0)
        except Exception:
            pass
    observation = {
        "task_id": TASK_ID,
        "layout_id": LAYOUT_ID,
        "map_name": map_name,
        "captured_at_utc": utc_now(),
        "ego": ego_state,
        "views": records,
        "snapshot_id": snapshot.snapshot_id,
        "snapshot_collection_status": snapshot.collection_status.to_metadata(),
    }
    write_json(out_dir / "observation.json", observation)
    write_json(out_dir / "scene_snapshot.json", snapshot.to_metadata())
    return observation, snapshot


def capture_occupancy(
    world,
    carla_module,
    *,
    out_dir: Path,
    scene_id: str,
    floor_z_m: float,
    resolution_m: float,
):
    spec = build_target_region_spec(
        OCCUPANCY_ROI,
        scene_id=scene_id,
        ground_top_m=floor_z_m + GROUND_OFFSET_M,
        body_bottom_m=floor_z_m + BODY_BOTTOM_OFFSET_M,
        body_top_m=floor_z_m + BODY_TOP_OFFSET_M,
        footprint=PARKING_FOOTPRINT,
        resolution_m=float(resolution_m),
        margin_m=OCC_MARGIN_M,
        sample_step_m=OCC_SAMPLE_STEP_M,
    )
    run_id = f"{TASK_ID}-occupancy-{int(time.time())}"
    timestamp = utc_now()
    result = capture_target_region(
        spec,
        world,
        carla_module,
        run_id=run_id,
        timestamp_utc=timestamp,
        max_cells=MAX_CAPTURE_CELLS,
    )
    occupancy = snapshot_from_capture_result(
        result,
        scene_id=scene_id,
        template=spec.grid_template(),
        source="vln.carla.target_region_capture:cap18_03_06",
    )
    payload = {
        "schema": "vln.carla.constructed_scene.occupancy.v1",
        "scene_id": occupancy.scene_id,
        "run_id": run_id,
        "captured_at_utc": timestamp,
        "status_counts": occupancy.counts(),
        "coverage_bounds_m": [round(v, 6) for v in occupancy.coverage_bounds],
        "grid": {
            **occupancy.cells.to_metadata(),
            "statuses": list(occupancy.cells.statuses),
        },
        "views": [view.to_metadata() for view in occupancy.views],
        "merge_notes": list(occupancy.merge_notes),
        "cell_evidence": [
            evidence.to_metadata() for evidence in occupancy.cell_evidence
        ],
        "runtime": dict(result.runtime),
        "no_ego_exclusion": True,
    }
    write_json(out_dir / "occupancy_capture.json", payload)
    return occupancy


def entry_xy_for_record(record: dict) -> tuple[float, float]:
    geometry = record["geometry"]
    polygon = geometry["polygon_xy_m"]
    open_side = geometry.get("open_side")
    if open_side not in _SIDE_ORDER:
        raise ValueError(f"unknown open side: {open_side!r}")
    index = _SIDE_ORDER[open_side]
    start = polygon[index]
    end = polygon[(index + 1) % len(polygon)]
    return (
        0.5 * (float(start[0]) + float(end[0])),
        0.5 * (float(start[1]) + float(end[1])),
    )


def _in_constructed_roi(record: dict) -> bool:
    x, y = record["geometry"]["center_xy_m"]
    x_min, x_max, y_min, y_max = CONSTRUCTED_ROI
    return x_min <= float(x) <= x_max and y_min <= float(y) <= y_max


def verify_targets(
    world,
    carla_module,
    *,
    out_dir: Path,
    model,
    inventory,
    floor_z_m: float,
):
    levels = {level.level_id: level.z_m for level in model.floor_levels}
    results = []
    boundary_dir = out_dir / "boundary"
    boundary_dir.mkdir(parents=True, exist_ok=True)
    for record in inventory.records:
        payload = record.to_metadata()
        if payload["target_status"] != TARGET_VALID:
            results.append(
                {
                    "target_id": payload["target_id"],
                    "target_status": payload["target_status"],
                    "boundary_status": "NOT_REQUIRED_TARGET_NOT_VALID",
                    "rejection_reasons": payload["rejection_reasons"],
                }
            )
            continue
        if not _in_constructed_roi(payload):
            results.append(
                {
                    "target_id": payload["target_id"],
                    "target_status": payload["target_status"],
                    "boundary_status": "OUT_OF_CONSTRUCTED_REGION",
                    "center_xy_m": payload["geometry"]["center_xy_m"],
                }
            )
            continue
        geometry = payload["geometry"]
        entry = entry_xy_for_record(payload)
        verification = verify_boundary_support(
            world,
            carla_module,
            bay_id=payload["target_id"],
            slot_node_id="scene_discovered",
            polygon=geometry["polygon_xy_m"],
            entry_xy=entry,
            floor_z_m=float(levels.get(record.level_id, floor_z_m)),
            timestamp_utc=utc_now(),
            frame=int(world.get_snapshot().frame),
        )
        record_payload = verification.to_metadata()
        write_json(
            boundary_dir / f"{payload['target_id'].replace(':', '_')}.json",
            record_payload,
        )
        results.append(
            {
                "target_id": payload["target_id"],
                "target_status": payload["target_status"],
                "boundary_status": verification.status,
                "boundary_verified": verification.boundary_verified,
                "entry_status": verification.entry_status,
            }
        )
    write_json(out_dir / "boundary_verification.json", {"targets": results})
    return results


def run_all(args) -> int:
    import carla  # noqa: PLC0415

    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    map_name = world.get_map().name
    floor_z_m = float(args.floor_z)
    meta = layout_metadata()
    forbidden = assert_no_target_keys(meta)
    if forbidden:
        raise RuntimeError(f"layout contains forbidden target keys: {forbidden}")

    if args.rebuild:
        destroy_scene(world)
    scene = spawn_scene(
        world,
        carla,
        floor_z_m=floor_z_m,
        map_name=map_name,
        reuse_existing=not args.rebuild,
    )
    write_json(out_dir / "constructed_scene.json", scene.to_metadata())
    if not scene.complete:
        write_json(
            out_dir / "final_state.txt.json",
            {"status": "SCENE_INCOMPLETE", "failures": list(scene.failures)},
        )
        print(json.dumps(scene.to_metadata(), indent=1))
        return 5

    observation, snapshot = observe(
        world,
        carla,
        out_dir=out_dir,
        floor_z_m=floor_z_m,
        map_name=map_name,
    )
    model = reconstruct_scene_geometry(
        snapshot, config=DiscoveryConfig(**DISCOVERY_CONFIG)
    )
    identity = scene_identity_for_model(model)
    write_json(out_dir / "scene_geometry_model.json", model.to_metadata())
    occupancy = None
    if not args.skip_occupancy:
        occupancy = capture_occupancy(
            world,
            carla,
            out_dir=out_dir,
            scene_id=identity.scene_id,
            floor_z_m=floor_z_m,
            resolution_m=args.occupancy_resolution,
        )
    inventory = discover_parking_targets(
        model,
        occupancy=occupancy,
        footprint=PARKING_FOOTPRINT,
    )
    write_json(out_dir / "target_inventory.json", inventory.to_metadata())
    boundary = verify_targets(
        world,
        carla,
        out_dir=out_dir,
        model=model,
        inventory=inventory,
        floor_z_m=floor_z_m,
    )
    valid = [item for item in inventory.records if item.target_status == TARGET_VALID]
    local_valid = [item for item in valid if _in_constructed_roi(item.to_metadata())]
    verified = [item for item in boundary if item.get("boundary_verified")]
    report = {
        "task_id": TASK_ID,
        "layout_id": LAYOUT_ID,
        "map_name": map_name,
        "scene_digest": scene.to_metadata()["layout_digest"],
        "snapshot_id": snapshot.snapshot_id,
        "scene_id": identity.scene_id,
        "ego": observation["ego"],
        "inventory_counts": inventory.to_metadata()["summary"],
        "valid_targets": [item.target_id for item in valid],
        "local_valid_targets": [item.target_id for item in local_valid],
        "boundary_verified_targets": [item["target_id"] for item in verified],
        "status": {
            "SCENE_AVAILABLE": scene.complete,
            "TARGET_DISCOVERED": bool(valid),
            "BOUNDARY_VERIFIED": bool(verified),
            "ROUTE_FEASIBLE": "NOT_EVALUATED",
            "TAICHU_PRODUCTION_INTEGRATED": "NO",
            "SKILLGRAPH_VALIDATED": "NO",
            "EXECUTION_READY": "NO",
            "REAL_CARLA_EXECUTED": "NO",
            "PARKING_COMPLETED": "NO",
        },
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "set_transform": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
            "model_calls": "NONE",
        },
        "finished_utc": utc_now(),
    }
    write_json(out_dir / "report.json", report)
    _write_report(out_dir, report)
    print(json.dumps(report["status"], indent=1))
    return 0 if verified else 3


def _write_report(out_dir: Path, report: dict) -> None:
    lines = [
        f"# {TASK_ID} — Constructed scene and verified target",
        "",
        f"- map: `{report['map_name']}`",
        f"- layout: `{report['layout_id']}` (`{report['scene_digest']}`)",
        f"- scene: `{report['scene_id']}`",
        f"- ego: `{report['ego']['actor_id']}` at {report['ego']['location_m']} "
        f"yaw {report['ego']['rotation_deg'][1]}",
        "",
        "## Status",
        "",
    ]
    for key, value in report["status"].items():
        lines.append(f"- `{key}`: `{value}`")
    lines += [
        "",
        "## Targets",
        "",
        f"- valid: `{report['valid_targets']}`",
        f"- boundary verified: `{report['boundary_verified_targets']}`",
        "",
        "## Safety",
        "",
        "- no vehicle motion, no Kernel session, no permit, no `parking.move`;",
        "- the ego was spawned stationary for observation and destroyed;",
        "- the constructed scene props are kept; `--destroy` removes them.",
        "",
    ]
    (out_dir / "REPORT.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--floor-z", type=float, default=5.785)
    parser.add_argument("--rebuild", action="store_true")
    parser.add_argument("--skip-occupancy", action="store_true")
    parser.add_argument("--occupancy-resolution", type=float, default=OCC_RESOLUTION_M)
    parser.add_argument("--destroy", action="store_true")
    args = parser.parse_args()
    if args.destroy:
        import carla  # noqa: PLC0415

        client = carla.Client(args.host, args.port)
        client.set_timeout(30.0)
        destroyed = destroy_scene(client.get_world())
        print(json.dumps({"destroyed": list(destroyed)}, indent=1))
        return 0
    return run_all(args)


if __name__ == "__main__":
    raise SystemExit(main())