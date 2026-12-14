#!/usr/bin/env python3
"""CAP-18.03-01: stationary multi-view evidence + geometry reconciliation.

For each scene the runner:

1. spawns one stationary Ego at the recorded CAP-18.02-07 pose (no control,
   no ``set_transform`` after spawn, no autopilot);
2. reads the real RGB/depth blueprint intrinsics (image size, horizontal FOV);
3. captures a fixed multi-direction RGB+depth sweep by attaching temporary
   sensors to the same Ego (Ego does not move);
4. collects real environment/actor/level bounding boxes and raycasts;
5. reconciles occupancy cells with those geometry sources;
6. plans greedy observation viewpoints for the connector coverage gaps and
   evaluates actual per-view coverage from the real depth frame + line of sight;
7. updates the canonical evidence bundle (occupancy status never promoted).

No Kernel session/permit, no parking.move, no mock/replay data.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import carla  # noqa: E402

import cap18_02_04_east11_evidence as live04  # noqa: E402
from vln.carla.canonical_evidence import update_canonical_evidence  # noqa: E402
from vln.carla.geometry_reconciliation import (  # noqa: E402
    reconcile_geometry_evidence,
)
from vln.carla.scene_adaptive_planning import EgoObservation  # noqa: E402
from vln.carla.viewpoint_planning import (  # noqa: E402
    CameraMount,
    TargetPoint,
    camera_model_from_blueprint,
    compose_camera_transform,
    evaluate_actual_view,
    greedy_select_viewpoints,
)

TASK_ID = "CAP-18.03-01"
SOURCE_EVIDENCE = REPO_ROOT / "artifacts/cap-18-02-07/evidence"
OUT_ROOT = REPO_ROOT / "artifacts/cap-18-03-01/evidence"
REGION_XY = {
    "east11": ((-14.0, -40.0), (8.0, -40.0), (8.0, -24.0), (-14.0, -24.0)),
    "bay03": ((-15.0, -28.0), (5.0, -28.0), (5.0, -15.0), (-15.0, -15.0)),
    "bay11": ((-15.0, -23.0), (5.0, -23.0), (5.0, -6.0), (-15.0, -6.0)),
}
BODY_BOTTOM_M = 5.90
BODY_TOP_M = 7.40
CAM_W, CAM_H = 960, 540
CAM_FOV = 100.0


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: object) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _transform_metadata(transform) -> dict:
    return {
        "location_m": {
            "x": round(float(transform.location.x), 6),
            "y": round(float(transform.location.y), 6),
            "z": round(float(transform.location.z), 6),
        },
        "rotation_deg": {
            "pitch": round(float(transform.rotation.pitch), 6),
            "yaw": round(float(transform.rotation.yaw), 6),
            "roll": round(float(transform.rotation.roll), 6),
        },
    }


def _camera_pose(transform) -> dict:
    return {
        "x": float(transform.location.x),
        "y": float(transform.location.y),
        "z": float(transform.location.z),
        "pitch_deg": float(transform.rotation.pitch),
        "yaw_deg": float(transform.rotation.yaw),
        "roll_deg": float(transform.rotation.roll),
    }


class _LatestImage:
    def __init__(self) -> None:
        self.image = None

    def __call__(self, image) -> None:
        self.image = image


def _capture_view(
    world,
    ego,
    out_dir: Path,
    *,
    view_id: str,
    relative,
    camera_model,
) -> dict:
    library = world.get_blueprint_library()
    rgb_bp = library.find("sensor.camera.rgb")
    depth_bp = library.find("sensor.camera.depth")
    for blueprint in (rgb_bp, depth_bp):
        blueprint.set_attribute("image_size_x", str(CAM_W))
        blueprint.set_attribute("image_size_y", str(CAM_H))
        blueprint.set_attribute("fov", str(CAM_FOV))
        blueprint.set_attribute("sensor_tick", "0.0")
    rgb_bp.set_attribute("role_name", f"vln_cap180301_rgb_{view_id}")
    depth_bp.set_attribute("role_name", f"vln_cap180301_depth_{view_id}")
    rgb = depth = None
    rgb_latest = _LatestImage()
    depth_latest = _LatestImage()
    try:
        rgb = world.spawn_actor(rgb_bp, relative, attach_to=ego)
        depth = world.spawn_actor(depth_bp, relative, attach_to=ego)
        rgb.listen(rgb_latest)
        depth.listen(depth_latest)
        deadline = time.time() + 30.0
        while time.time() < deadline and (
            rgb_latest.image is None or depth_latest.image is None
        ):
            time.sleep(0.05)
        if rgb_latest.image is None or depth_latest.image is None:
            raise RuntimeError(f"{view_id}: RGB/depth produced no frame")
        image = rgb_latest.image
        depth_image = depth_latest.image
        snapshot = world.get_snapshot()
        if int(snapshot.frame) - int(image.frame) > 60:
            raise RuntimeError(f"{view_id}: stale RGB frame")
        if int(snapshot.frame) - int(depth_image.frame) > 60:
            raise RuntimeError(f"{view_id}: stale depth frame")
        rgb_path = out_dir / f"{view_id}.png"
        depth_path = out_dir / f"{view_id}.depth.bin"
        rgb_bp_path = out_dir / f"{view_id}.depth.png"
        image.save_to_disk(str(rgb_path), carla.ColorConverter.Raw)
        depth_image.save_to_disk(
            str(rgb_bp_path), carla.ColorConverter.LogarithmicDepth
        )
        raw_depth = bytes(depth_image.raw_data)
        depth_path.write_bytes(raw_depth)
        actual_transform = rgb.get_transform()
        return {
            "view_id": view_id,
            "captured_at_utc": _utc_now(),
            "sensor_type": "sensor.camera.rgb+sensor.camera.depth",
            "camera_model": camera_model.to_metadata(),
            "relative_to_ego": _transform_metadata(relative),
            "camera_transform": _transform_metadata(actual_transform),
            "camera_pose": _camera_pose(actual_transform),
            "rgb": {
                "path": str(rgb_path),
                "sha256": _sha256(rgb_path),
                "frame_id": int(image.frame),
                "sim_frame": int(snapshot.frame),
                "timestamp_s": float(image.timestamp),
                "width": int(image.width),
                "height": int(image.height),
            },
            "depth": {
                "path": str(depth_path),
                "sha256": _sha256(depth_path),
                "png_path": str(rgb_bp_path),
                "frame_id": int(depth_image.frame),
                "sim_frame": int(snapshot.frame),
                "timestamp_s": float(depth_image.timestamp),
                "width": int(depth_image.width),
                "height": int(depth_image.height),
                "encoding": "CARLA normalized depth (metric not exposed)",
            },
            "raw_depth": raw_depth,
        }
    finally:
        for sensor in (rgb, depth):
            if sensor is not None:
                try:
                    sensor.stop()
                except Exception:
                    pass
                try:
                    sensor.destroy()
                except Exception:
                    pass


def _static_geometry(world, region, *, exclude_actor_ids=()) -> dict:
    xs = [p[0] for p in region]
    ys = [p[1] for p in region]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    environment = []
    for item in world.get_environment_objects(carla.CityObjectLabel.Any):
        box = item.bounding_box
        if not (
            x_min - 2.0 <= box.location.x <= x_max + 2.0
            and y_min - 2.0 <= box.location.y <= y_max + 2.0
        ):
            continue
        environment.append(
            {
                "object_id": str(item.id),
                "name": str(item.name),
                "source_api": "world.get_environment_objects(CityObjectLabel.Any)",
                "world_bounding_box": {
                    "center_m": [
                        float(box.location.x),
                        float(box.location.y),
                        float(box.location.z),
                    ],
                    "x_span_m": [
                        float(box.location.x - box.extent.x),
                        float(box.location.x + box.extent.x),
                    ],
                    "y_span_m": [
                        float(box.location.y - box.extent.y),
                        float(box.location.y + box.extent.y),
                    ],
                    "z_span_m": [
                        float(box.location.z - box.extent.z),
                        float(box.location.z + box.extent.z),
                    ],
                    "rotation_deg": [
                        float(box.rotation.pitch),
                        float(box.rotation.yaw),
                        float(box.rotation.roll),
                    ],
                },
            }
        )
    actors = []
    for actor in world.get_actors():
        if int(actor.id) in {int(v) for v in exclude_actor_ids}:
            continue
        if str(actor.type_id).startswith("spectator"):
            continue
        transform = actor.get_transform()
        if not (
            x_min - 2.0 <= transform.location.x <= x_max + 2.0
            and y_min - 2.0 <= transform.location.y <= y_max + 2.0
        ):
            continue
        bbox = actor.bounding_box
        actors.append(
            {
                "actor_id": int(actor.id),
                "type_id": str(actor.type_id),
                "source_api": "world.get_actors()",
                "transform": _transform_metadata(transform),
                "bounding_box_local": {
                    "location_m": [
                        float(bbox.location.x),
                        float(bbox.location.y),
                        float(bbox.location.z),
                    ],
                    "extent_m": [
                        float(bbox.extent.x),
                        float(bbox.extent.y),
                        float(bbox.extent.z),
                    ],
                },
            }
        )
    level = []
    for index, box in enumerate(world.get_level_bbs(carla.CityObjectLabel.Any)):
        if not (
            x_min - 2.0 <= box.location.x <= x_max + 2.0
            and y_min - 2.0 <= box.location.y <= y_max + 2.0
        ):
            continue
        level.append(
            {
                "object_id": f"level_bb:{index}",
                "name": "level bounding box",
                "source_api": "world.get_level_bbs",
                "frame": int(world.get_snapshot().frame),
                "world_bounding_box": {
                    "center_m": [
                        float(box.location.x),
                        float(box.location.y),
                        float(box.location.z),
                    ],
                    "x_span_m": [
                        float(box.location.x - box.extent.x),
                        float(box.location.x + box.extent.x),
                    ],
                    "y_span_m": [
                        float(box.location.y - box.extent.y),
                        float(box.location.y + box.extent.y),
                    ],
                    "z_span_m": [
                        float(box.location.z - box.extent.z),
                        float(box.location.z + box.extent.z),
                    ],
                    "rotation_deg": [
                        float(box.rotation.pitch),
                        float(box.rotation.yaw),
                        float(box.rotation.roll),
                    ],
                },
            }
        )
    return {
        "frame": int(world.get_snapshot().frame),
        "captured_at_utc": _utc_now(),
        "region_xy_m": [list(point) for point in region],
        "environment_objects": environment,
        "live_actors": actors,
        "level_bbs": level,
        "limitations": (
            "environment/actor/level bounding boxes are envelopes, not "
            "collision meshes; CARLA 0.10 exposes no collision mesh API"
        ),
    }


def _cell_targets(occupancy_capture: dict) -> tuple[TargetPoint, ...]:
    coverage = occupancy_capture.get("coverage_xy_m") or (0.0, 0.0, 0.0, 0.0)
    step = float(
        occupancy_capture.get("step_m")
        or (occupancy_capture.get("spec") or {}).get("resolution_m")
        or 0.4
    )
    floor_z = 5.82
    targets: list[TargetPoint] = []
    for record in occupancy_capture.get("cell_evidence", ()):
        ix, iy = int(record["ix"]), int(record["iy"])
        status = str(record.get("status") or "UNKNOWN")
        if status not in ("UNKNOWN", "KNOWN_OBSTACLE"):
            continue
        x = float(coverage[0]) + 0.5 * step + ix * step
        y = float(coverage[2]) + 0.5 * step + iy * step
        targets.append(
            TargetPoint(
                cell_id=f"x{ix}_y{iy}",
                x=x,
                y=y,
                z=floor_z,
                source=f"occupancy:{status}",
            )
        )
    return tuple(targets)


def _los_callback(world, ego_z):
    def callback(camera_transform, target):
        start = carla.Location(
            x=float(camera_transform["x"]),
            y=float(camera_transform["y"]),
            z=float(camera_transform["z"]),
        )
        end = carla.Location(x=target.x, y=target.y, z=target.z)
        hits = world.cast_ray(start, end)
        if not hits:
            return {"occluded": False, "hit_count": 0}
        target_range = math.sqrt(
            (target.x - start.x) ** 2
            + (target.y - start.y) ** 2
            + (target.z - start.z) ** 2
        )
        nearest = min(
            (
                math.sqrt(
                    (hit.location.x - start.x) ** 2
                    + (hit.location.y - start.y) ** 2
                    + (hit.location.z - start.z) ** 2
                )
                for hit in hits
            ),
            default=target_range,
        )
        return {
            "occluded": nearest < target_range - 0.15,
            "hit_count": len(hits),
            "nearest_hit_distance_m": round(nearest, 6),
            "target_range_m": round(target_range, 6),
        }

    return callback


def _fixed_mounts() -> tuple[CameraMount, ...]:
    mounts = []
    for yaw in (0.0, 45.0, -45.0, 90.0, -90.0, 180.0):
        mounts.append(
            CameraMount(
                mount_id=f"front_y{yaw:+.0f}",
                x=1.0,
                y=0.0,
                z=1.5,
                pitch_deg=-5.0,
                yaw_deg=yaw,
                description="front-mounted camera, fixed yaw sweep",
            )
        )
    for yaw in (0.0, 90.0, 180.0, 270.0):
        mounts.append(
            CameraMount(
                mount_id=f"high_y{yaw:+.0f}",
                x=0.0,
                y=0.0,
                z=2.5,
                pitch_deg=-30.0,
                yaw_deg=yaw,
                description="high oblique camera, fixed yaw sweep",
            )
        )
    return tuple(mounts)


def run_scene(world, scene_key: str, out_dir: Path) -> dict:
    source_dir = SOURCE_EVIDENCE / scene_key
    occupancy_capture = json.loads(
        (source_dir / "occupancy_capture.json").read_text(encoding="utf-8")
    )
    occupancy_payload = json.loads(
        (source_dir / "occupancy.json").read_text(encoding="utf-8")
    )
    ego_state_payload = json.loads(
        (source_dir / "ego_state.json").read_text(encoding="utf-8")
    )
    pose = ego_state_payload["pose"]
    region = REGION_XY[scene_key]
    out_dir.mkdir(parents=True, exist_ok=True)
    actors_before = {int(actor.id) for actor in world.get_actors()}
    result = {
        "task_id": TASK_ID,
        "scene_key": scene_key,
        "started_utc": _utc_now(),
        "map_name": str(world.get_map().name),
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "set_transform": False,
            "autopilot": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
        },
        "status": None,
        "error": None,
    }
    ego = None
    try:
        ego, _, trial = live04._spawn_stationary_ego(
            world, (pose["x"], pose["y"], pose["yaw_deg"]), f"{TASK_ID}-{scene_key}"
        )
        deadline = time.time() + 20.0
        ego_observation = None
        while time.time() < deadline:
            snapshot = world.get_snapshot()
            ego_observation = EgoObservation.from_actor(
                ego,
                map_name=str(world.get_map().name),
                frame=int(snapshot.frame),
                role_name=f"vln_cap180301_{scene_key}_static_ego",
            )
            if ego_observation.stopped:
                break
            time.sleep(0.1)
        if ego_observation is None or not ego_observation.stopped:
            raise RuntimeError("stationary Ego did not settle")
        _write_json(out_dir / "ego_state.json", ego_observation.to_metadata())

        rgb_bp = world.get_blueprint_library().find("sensor.camera.rgb")
        rgb_bp.set_attribute("image_size_x", str(CAM_W))
        rgb_bp.set_attribute("image_size_y", str(CAM_H))
        rgb_bp.set_attribute("fov", str(CAM_FOV))
        camera_model = camera_model_from_blueprint(
            rgb_bp,
            sensor_type="sensor.camera.rgb",
            depth_available=True,
        )
        _write_json(out_dir / "camera_model.json", camera_model.to_metadata())

        mounts = _fixed_mounts()
        targets = _cell_targets(occupancy_capture)
        los = _los_callback(world, pose["z"])
        plan = greedy_select_viewpoints(
            scene_id=str(occupancy_capture.get("spec", {}).get("scene_id", scene_key)),
            ego_id=int(ego.id),
            ego_pose=pose,
            camera_model=camera_model,
            targets=targets,
            mounts=mounts,
            yaw_offsets_deg=(0.0,),
            pitch_offsets_deg=(0.0,),
            max_views=4,
            los_callback=los,
        )
        _write_json(
            out_dir / "viewpoint_plan.json",
            {
                "schema": "vln.carla.viewpoint_plan.v1",
                "scene_key": scene_key,
                "camera_model": camera_model.to_metadata(),
                "target_count": len(targets),
                "mount_count": len(mounts),
                "selected": [item.to_metadata() for item in plan],
                "selection": "greedy set cover over measured camera FOV",
            },
        )

        views = []
        depth_raw = {}
        camera_by_mount = {}
        for mount in mounts:
            relative = carla.Transform(
                carla.Location(x=mount.x, y=mount.y, z=mount.z),
                carla.Rotation(
                    pitch=mount.pitch_deg,
                    yaw=mount.yaw_deg,
                    roll=mount.roll_deg,
                ),
            )
            view = _capture_view(
                world,
                ego,
                out_dir,
                view_id=mount.mount_id.replace("+", "p").replace("-", "n"),
                relative=relative,
                camera_model=camera_model,
            )
            depth_raw[view["view_id"]] = view.pop("raw_depth")
            views.append(view)
            camera_by_mount[mount.mount_id] = view["camera_pose"]

        coverage_records = []
        observed_all: dict[str, list[str]] = {}
        occluded_all: dict[str, list[str]] = {}
        for view in views:
            view_id = view["view_id"]
            coverage = evaluate_actual_view(
                viewpoint_id=view_id,
                scene_id=str(
                    occupancy_capture.get("spec", {}).get("scene_id", scene_key)
                ),
                camera_model=camera_model,
                camera_transform=view["camera_pose"],
                frame=int(view["depth"]["frame_id"]),
                timestamp_utc=str(view.get("captured_at_utc") or view["depth"]["timestamp_s"]),
                sensor_type="sensor.camera.depth",
                depth_raw_bgra=depth_raw[view_id],
                targets=targets,
                los_callback=los,
            )
            coverage_records.append(coverage.to_metadata())
            for cell in coverage.observed_cell_ids:
                observed_all.setdefault(cell, []).append(view_id)
            for cell in coverage.occluded_cell_ids:
                occluded_all.setdefault(cell, []).append(view_id)
        _write_json(
            out_dir / "view_coverage.json",
            {
                "schema": "vln.carla.view_coverage.v1",
                "scene_key": scene_key,
                "views": coverage_records,
                "observed_cell_count": len(observed_all),
                "occluded_cell_count": len(occluded_all),
            },
        )

        static_geometry = _static_geometry(
            world, region, exclude_actor_ids=(ego.id,)
        )
        _write_json(out_dir / "static_geometry.json", static_geometry)
        # Level BBs are part of the geometry evidence; remove them from the
        # static payload after reconciliation input is built to keep one file
        # shape for the downstream reconciliation.
        level_bbs = static_geometry.get("level_bbs", [])
        report = reconcile_geometry_evidence(
            occupancy_capture,
            static_geometry,
            scene_id=str(
                occupancy_capture.get("spec", {}).get("scene_id", scene_key)
            ),
            level_bbs=level_bbs,
            body_bottom_m=BODY_BOTTOM_M,
            body_top_m=BODY_TOP_M,
        )
        _write_json(out_dir / "reconciliation.json", report.to_metadata())
        views_for_canonical = [
            {
                "viewpoint_id": item["viewpoint_id"],
                "observed_cell_ids": item["observed_cell_ids"],
                "occluded_cell_ids": item["occluded_cell_ids"],
            }
            for item in coverage_records
        ]
        canonical = update_canonical_evidence(
            occupancy_payload,
            report,
            views_for_canonical,
            scene_id=report.scene_id,
            source_run_id=f"{TASK_ID}-{scene_key}-{int(time.time())}",
            max_age_s=7200.0,
        )
        canonical.save(out_dir / "canonical_evidence.json")
        result.update(
            {
                "status": "MULTIVIEW_EVIDENCE_ACQUIRED",
                "ego": {
                    "actor_id": int(ego.id),
                    "pose": ego_observation.to_metadata()["pose"],
                    "speed_mps": ego_observation.speed_mps,
                },
                "camera_model": camera_model.to_metadata(),
                "view_count": len(views),
                "views": [
                    {
                        "view_id": item["view_id"],
                        "frame": item["rgb"]["frame_id"],
                        "timestamp_s": item["rgb"]["timestamp_s"],
                        "camera_transform": item["camera_transform"],
                    }
                    for item in views
                ],
                "viewpoint_plan": {
                    "target_count": len(targets),
                    "selected_count": len(plan),
                    "selected_viewpoint_ids": [
                        item.viewpoint_id for item in plan
                    ],
                    "predicted_covered_cell_count": sum(
                        len(item.predicted_covered_cell_ids) for item in plan
                    ),
                },
                "actual_coverage": {
                    "observed_cell_count": len(observed_all),
                    "occluded_cell_count": len(occluded_all),
                },
                "reconciliation": {
                    "state_counts": dict(report.state_counts),
                    "conflict_count": report.conflict_count,
                    "source_counts": dict(report.source_counts),
                },
                "canonical": {
                    "status_counts": dict(canonical.status_counts),
                    "sensor_observed_cell_count": canonical.sensor_observed_cell_count,
                    "freshness": canonical.freshness,
                    "conflict_count": len(canonical.conflicts),
                },
            }
        )
        manifest = {
            "schema": "vln.carla.multiview_evidence_manifest.v1",
            "task_id": TASK_ID,
            "scene_key": scene_key,
            "scene_id": report.scene_id,
            "occupancy_source_run_id": occupancy_capture.get("source_run_id"),
            "occupancy_frame_before": occupancy_capture.get("frame_before"),
            "occupancy_frame_after": occupancy_capture.get("frame_after"),
            "ego_frame": int(ego_observation.frame),
            "view_frames": [item["rgb"]["frame_id"] for item in views],
            "captured_at_utc": _utc_now(),
            "files": {
                name: _sha256(out_dir / name)
                for name in (
                    "ego_state.json",
                    "camera_model.json",
                    "viewpoint_plan.json",
                    "view_coverage.json",
                    "static_geometry.json",
                    "reconciliation.json",
                    "canonical_evidence.json",
                )
                if (out_dir / name).is_file()
            },
            "safety": dict(result["safety"]),
        }
        _write_json(out_dir / "manifest.json", manifest)
        return result
    except Exception as error:  # noqa: BLE001 - one scene failure is evidence
        result["status"] = "FAILED"
        result["error"] = f"{type(error).__name__}: {error}"
        return result
    finally:
        if ego is not None:
            try:
                ego.destroy()
            except Exception as error:  # noqa: BLE001
                result["ego_destroy_error"] = f"{type(error).__name__}: {error}"
        time.sleep(0.3)
        actors_after = {int(actor.id) for actor in world.get_actors()}
        result["cleanup"] = {
            "actors_before": len(actors_before),
            "actors_after": len(actors_after),
            "residual_new_actor_ids": sorted(actors_after - actors_before),
        }
        _write_json(out_dir / "result.json", result)


def run(*, host: str, port: int, scenes: list[str], out_dir: Path) -> dict:
    client = carla.Client(host, port)
    client.set_timeout(60.0)
    world = client.get_world()
    summary = {
        "task_id": TASK_ID,
        "started_utc": _utc_now(),
        "carla_endpoint": f"{host}:{port}",
        "map_name": str(world.get_map().name),
        "vehicles_moved": False,
        "kernel_session": "ABSENT_BY_DESIGN",
        "permit": "ABSENT_BY_DESIGN",
        "scenes": {},
    }
    for scene_key in scenes:
        result = run_scene(world, scene_key, out_dir / scene_key)
        summary["scenes"][scene_key] = {
            "status": result.get("status"),
            "view_count": result.get("view_count"),
            "actual_coverage": result.get("actual_coverage"),
            "reconciliation": result.get("reconciliation"),
            "canonical": result.get("canonical"),
            "cleanup": result.get("cleanup"),
            "error": result.get("error"),
        }
    summary["finished_utc"] = _utc_now()
    _write_json(out_dir / "summary.json", summary)
    return summary


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--scene",
        action="append",
        choices=("east11", "bay03", "bay11"),
    )
    parser.add_argument("--out-dir", default=str(OUT_ROOT))
    args = parser.parse_args(argv)
    scenes = args.scene or ["east11", "bay03", "bay11"]
    summary = run(
        host=args.host,
        port=args.port,
        scenes=list(scenes),
        out_dir=Path(args.out_dir),
    )
    print(json.dumps(summary, indent=1, ensure_ascii=False, default=str))
    return 0 if all(
        item.get("status") == "MULTIVIEW_EVIDENCE_ACQUIRED"
        for item in summary["scenes"].values()
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())