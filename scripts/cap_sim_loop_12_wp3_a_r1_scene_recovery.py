#!/usr/bin/env python3
"""CAP-SIM-LOOP-12-WP3-A-R1: authorized one-shot scene recovery to W7.

Strictly authorization-gated (``--execute`` and
``--explicit-user-authorization`` are both required). Reuses the existing
production entry points:

* ``scripts/carla_parking_nav.py::Session`` + ``spawn_vehicle`` for the
  validated W7 ``vehicle.dodge.charger`` spawn at ``(-4.2, -11.7, 6.7, -90)``;
* ``vln.carla.reverse_calibration_execution.analyze_static_test_area`` for the
  pre-spawn collision-free check;
* production ``sensor.camera.rgb`` view specs and ``CameraFrame`` /
  ``write_rgb_png`` helpers from the scene observation stack;
* existing read-only collectors ``scripts/carla_ab03_01_01_scene_snapshot.py``,
  ``scripts/probe_carpark_geometry.py`` and
  ``scripts/cap_sim_loop_12_wp3_a_scene_geometry_capture.py``.

Cleanup mode A (authorized): destroy every spawned actor, restore the exact
original WorldSettings, and leave the world empty. No Agent-Kernel change, no
production Session/Permit/HMAC, no ``parking.move``, no Taichu call, no
commanded vehicle motion (brake-only hold during settle).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

TASK_ID = "CAP-SIM-LOOP-12-WP3-A-R1"
SCHEMA = "vln.cap_sim_loop_12_wp3_a.scene_recovery.v1"
MAP_NAME = "UndergroundCarPark"
EGO_BLUEPRINT = "vehicle.dodge.charger"
EGO_ROLE = "vln_loop12_wp3a_ego"
COLLISION_ROLE = "vln_loop12_wp3a_collision"
SPAWN = {"x": -4.2, "y": -11.7, "z": 6.7, "yaw_deg": -90.0}
SPAWN_SOURCE = (
    "configs/cap12_w7_yaw90_scenario.json + "
    "configs/cap15_05_06_01a_w7_bay03_intent_consistent.json + "
    "scripts/cap_sim_loop_11_wp1_reverse_calibration.py DEFAULT_SPAWN"
)
SETTLE_FREE_TICKS = 40
BRAKE_HOLD_TICKS = 10
FIXED_DT = 0.05
SETTINGS_FIELDS = (
    "synchronous_mode",
    "no_rendering_mode",
    "fixed_delta_seconds",
    "substepping",
    "max_substeps",
    "max_substep_delta_time",
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def write_json(path: Path, payload: Any) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    return path


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def vec3(value: Any) -> dict:
    return {
        "x": round(float(value.x), 6),
        "y": round(float(value.y), 6),
        "z": round(float(value.z), 6),
    }


def transform_to_dict(transform: Any) -> dict:
    return {
        "location_m": vec3(transform.location),
        "rotation_deg": {
            "pitch_deg": round(float(transform.rotation.pitch), 6),
            "yaw_deg": round(float(transform.rotation.yaw), 6),
            "roll_deg": round(float(transform.rotation.roll), 6),
        },
    }


def settings_to_dict(settings: Any) -> dict:
    return {name: getattr(settings, name) for name in SETTINGS_FIELDS}


def wrap_deg(value: float) -> float:
    return (float(value) + 180.0) % 360.0 - 180.0


def pose_delta(first: dict, second: dict) -> dict:
    a = first["location_m"]
    b = second["location_m"]
    return {
        "dx_m": round(b["x"] - a["x"], 6),
        "dy_m": round(b["y"] - a["y"], 6),
        "dz_m": round(b["z"] - a["z"], 6),
        "dyaw_deg": round(
            wrap_deg(
                second["rotation_deg"]["yaw_deg"]
                - first["rotation_deg"]["yaw_deg"]
            ),
            6,
        ),
        "horizontal_m": round(math.hypot(b["x"] - a["x"], b["y"] - a["y"]), 6),
    }


def is_carla_builtin_actor(row: dict) -> bool:
    type_id = str(row.get("type_id", ""))
    return type_id == "spectator" or type_id.startswith("traffic.")


def non_builtin_actor_rows(rows: list[dict]) -> list[dict]:
    return [row for row in rows if not is_carla_builtin_actor(row)]


def actor_rows(world: Any) -> list[dict]:
    rows = []
    for actor in world.get_actors():
        rows.append(
            {
                "id": int(actor.id),
                "type_id": str(actor.type_id),
                "role_name": str(
                    getattr(actor, "attributes", {}).get("role_name", "")
                ),
            }
        )
    return rows


def capture_sensor_views(world: Any, carla_module: Any, ego: Any, run_dir: Path) -> tuple[list[dict], list[dict], list[str]]:
    from cap15_auto_skill_demo01a_scene_bootstrap import (  # noqa: E402
        CAM_H,
        CAM_W,
        CAPTURE_TICKS,
        VIEW_SPECS,
        LatestImage,
    )
    from vln.carla.observation import CameraFrame, write_rgb_png  # noqa: E402
    from vln.carla.viewpoint_planning import camera_model_from_blueprint  # noqa: E402

    views_dir = run_dir / "observation_views"
    views_dir.mkdir(parents=True, exist_ok=True)
    library = world.get_blueprint_library()
    sensor_actors: list[dict] = []
    measurements: list[dict] = []
    errors: list[str] = []
    for spec in VIEW_SPECS:
        view_id = str(spec["view_id"])
        translation = spec["translation"]
        rotation = spec["rotation"]
        relative = carla_module.Transform(
            carla_module.Location(
                x=float(translation["x"]),
                y=float(translation["y"]),
                z=float(translation["z"]),
            ),
            carla_module.Rotation(
                pitch=float(rotation["pitch"]),
                yaw=float(rotation["yaw"]),
                roll=float(rotation["roll"]),
            ),
        )
        camera_bp = library.find("sensor.camera.rgb")
        camera_bp.set_attribute("image_size_x", str(CAM_W))
        camera_bp.set_attribute("image_size_y", str(CAM_H))
        camera_bp.set_attribute("fov", str(spec["fov"]))
        camera_bp.set_attribute("sensor_tick", "0.0")
        role_name = f"vln_loop12_wp3a_{view_id}"
        camera_bp.set_attribute("role_name", role_name)
        model = camera_model_from_blueprint(
            camera_bp,
            sensor_type="sensor.camera.rgb",
            depth_available=False,
        )
        camera = None
        try:
            camera = world.spawn_actor(camera_bp, relative, attach_to=ego)
            sensor_record = {
                "actor_id": int(camera.id),
                "type_id": str(camera.type_id),
                "role_name": role_name,
                "parent_id": int(ego.id),
                "relative_transform": transform_to_dict(relative),
                "camera_world_transform_at_spawn": transform_to_dict(
                    camera.get_transform()
                ),
                "width": CAM_W,
                "height": CAM_H,
                "fov_deg": float(spec["fov"]),
                "blueprint_camera_model": model.to_metadata(),
                "sensor_tick": "0.0",
                "modality": "rgb",
                "depth_used_for_metric_clearance": False,
            }
            sensor_actors.append(sensor_record)
            latest = LatestImage()
            camera.listen(latest)
            ticks = 0
            for _ in range(int(CAPTURE_TICKS)):
                world.tick()
                ticks += 1
                if latest.image is not None:
                    break
            image = latest.image
            if image is None:
                raise RuntimeError(f"{view_id}: camera produced no frame")
            if image.width != CAM_W or image.height != CAM_H:
                raise RuntimeError(
                    f"{view_id}: frame is {image.width}x{image.height}"
                )
            if len(image.raw_data) != CAM_W * CAM_H * 4:
                raise RuntimeError(
                    f"{view_id}: unexpected BGRA buffer size"
                )
            world_frame = int(world.get_snapshot().frame)
            skew = world_frame - int(image.frame)
            if skew > 2:
                raise RuntimeError(
                    f"{view_id}: stale frame image={image.frame} "
                    f"world={world_frame}"
                )
            frame = CameraFrame.from_bgra(
                frame_id=int(image.frame),
                timestamp=float(image.timestamp),
                width=int(image.width),
                height=int(image.height),
                raw_bgra=bytes(image.raw_data),
                sim_frame=world_frame,
            )
            file_rel = f"observation_views/{view_id}.png"
            path = run_dir / file_rel
            write_rgb_png(str(path), frame.rgb, frame.width, frame.height)
            camera_world = transform_to_dict(camera.get_transform())
            ego_pose_after = transform_to_dict(ego.get_transform())
            velocity = ego.get_velocity()
            measurements.append(
                {
                    "view_id": view_id,
                    "file": file_rel,
                    "file_sha256": sha256_file(path),
                    "bytes": path.stat().st_size,
                    "rgb_sha256": frame.rgb_sha256(),
                    "width": frame.width,
                    "height": frame.height,
                    "fov_deg": float(spec["fov"]),
                    "frame_id": frame.frame_id,
                    "sim_frame": world_frame,
                    "frame_skew_frames": int(skew),
                    "timestamp_s": round(float(frame.timestamp), 6),
                    "sensor_id": int(camera.id),
                    "sensor_type_id": str(camera.type_id),
                    "sensor_role_name": role_name,
                    "ego_actor_id": int(ego.id),
                    "relative_transform": transform_to_dict(relative),
                    "camera_world_transform": camera_world,
                    "ego_transform_after_capture_ticks": ego_pose_after,
                    "ego_speed_mps_after_capture_ticks": round(
                        math.sqrt(
                            float(velocity.x) ** 2
                            + float(velocity.y) ** 2
                            + float(velocity.z) ** 2
                        ),
                        6,
                    ),
                    "capture_ticks": ticks,
                    "source": "live CARLA sensor.camera.rgb attached to live ego",
                    "depth_used_for_metric_clearance": False,
                }
            )
        except Exception as error:  # noqa: BLE001 - recorded evidence
            errors.append(f"{view_id}: {type(error).__name__}: {error}")
        finally:
            if camera is not None:
                try:
                    camera.stop()
                except Exception:
                    pass
                try:
                    if camera.is_alive:
                        camera.destroy()
                except Exception as error:  # noqa: BLE001
                    errors.append(
                        f"{view_id}: destroy {type(error).__name__}: {error}"
                    )
                # Flush the destroy before the next actor read (sync mode).
                try:
                    world.tick()
                    world.tick()
                except Exception:
                    pass
    return sensor_actors, measurements, errors


def _settings_read_only(world: Any) -> dict:
    settings = world.get_settings()
    return {
        "synchronous_mode": bool(settings.synchronous_mode),
        "fixed_delta_seconds": settings.fixed_delta_seconds,
        "no_rendering_mode": bool(settings.no_rendering_mode),
        "substepping": settings.substepping,
        "max_substeps": settings.max_substeps,
        "max_substep_delta_time": settings.max_substep_delta_time,
        "note": "read only; this script never calls world.apply_settings",
    }


def collect_snapshot_inprocess(
    client: Any,
    world: Any,
    carla_module: Any,
    run_dir: Path,
    *,
    ego_actor_id: int,
    endpoint: str,
) -> dict:
    from vln.carla.scene_snapshot import (  # noqa: E402
        SNAPSHOT_SCHEMA_VERSION,
        collect_scene_snapshot,
        to_planning_payload,
    )

    started_utc = utc_now()
    out_dir = run_dir / "snapshot"
    out_dir.mkdir(parents=True, exist_ok=True)
    settings_read_only = _settings_read_only(world)
    snapshot = collect_scene_snapshot(
        world,
        carla_module,
        ego_actor_id=ego_actor_id,
        static_region_radius_m=None,
        server_version=client.get_server_version(),
        client_version=client.get_client_version(),
        endpoint=endpoint,
        settings_read_only=settings_read_only,
    )
    snapshot_path = snapshot.save(out_dir / "scene_snapshot.json")
    planning_path = out_dir / "planning_handoff.json"
    write_json(planning_path, to_planning_payload(snapshot))
    summary = {
        "task_id": "AB-03-01-01",
        "schema_version": SNAPSHOT_SCHEMA_VERSION,
        "snapshot_id": snapshot.snapshot_id,
        "timestamp_utc": snapshot.timestamp_utc,
        "finished_utc": utc_now(),
        "carla_endpoint": endpoint,
        "map_name": snapshot.world_identity.get("map_name"),
        "server_version": snapshot.world_identity.get("server_version"),
        "client_version": snapshot.world_identity.get("client_version"),
        "coordinate_frame": snapshot.coordinate_frame,
        "collection_status": snapshot.collection_status.to_metadata(),
        "counts": {
            "actors": len(snapshot.actors),
            "dynamic_obstacles": len(snapshot.dynamic_obstacles),
            "static_obstacles": len(snapshot.static_obstacles),
            "ego_lane_samples": len(snapshot.ego_state.lane_samples),
            "adjacent_lanes": len(snapshot.road_topology.adjacent_lanes),
        },
        "ego": {
            "available": snapshot.ego_state.available,
            "actor_id": snapshot.ego_state.actor_id,
            "role_name": snapshot.ego_state.role_name,
            "type_id": snapshot.ego_state.type_id,
            "world_location_m": (
                None
                if snapshot.ego_state.world_location is None
                else snapshot.ego_state.world_location.as_list()
            ),
            "world_rotation_deg": (
                None
                if snapshot.ego_state.world_rotation is None
                else snapshot.ego_state.world_rotation.as_list()
            ),
            "speed_mps": snapshot.ego_state.speed_mps,
            "dimensions_m": {
                "length": snapshot.ego_state.length_m,
                "width": snapshot.ego_state.width_m,
                "height": snapshot.ego_state.height_m,
            },
        },
        "road_topology": {
            "map_available": snapshot.road_topology.map_available,
            "topology_segment_count": snapshot.road_topology.topology_segment_count,
            "ego_waypoint": (
                None
                if snapshot.road_topology.ego_waypoint is None
                else snapshot.road_topology.ego_waypoint.to_metadata()
            ),
            "drivable_area_status": snapshot.road_topology.drivable_area_status,
        },
        "occupancy": snapshot.occupancy_evidence.to_metadata(),
        "read_only": {
            "spawned_actors": 0,
            "tick_calls": 0,
            "world_settings_changed": False,
            "vehicle_motion_executed": False,
            "parking_session_created": False,
            "taichu_invoked": False,
            "kernel_motion_authorized": False,
        },
        "files": {
            "scene_snapshot.json": {
                "sha256": sha256_file(snapshot_path),
                "bytes": snapshot_path.stat().st_size,
            },
            "planning_handoff.json": {
                "sha256": sha256_file(planning_path),
                "bytes": planning_path.stat().st_size,
            },
        },
    }
    write_json(out_dir / "collection_summary.json", summary)
    run_manifest = {
        "task_id": "AB-03-01-01",
        "started_utc": started_utc,
        "carla_endpoint": endpoint,
        "command": (
            "in-process vln.carla.scene_snapshot.collect_scene_snapshot called "
            "by cap_sim_loop_12_wp3_a_r1_scene_recovery.py on the live world "
            "that owns the live ego (multi-client subprocess saw a separate "
            "frame-0 world)"
        ),
        "status": "snapshot_written",
        "error": None,
        "snapshot_id": snapshot.snapshot_id,
        "collection_status": snapshot.collection_status.overall,
        "finished_utc": utc_now(),
        "exit_code": 0,
    }
    write_json(out_dir / "run_manifest.json", run_manifest)
    return {
        "snapshot_id": snapshot.snapshot_id,
        "collection_status": snapshot.collection_status.to_metadata(),
        "counts": summary["counts"],
        "snapshot_sha256": summary["files"]["scene_snapshot.json"]["sha256"],
        "source": "in-process collect_scene_snapshot on live world with ego",
    }


def collect_probe_inprocess(
    client: Any,
    world: Any,
    carla_module: Any,
    out_path: Path,
) -> dict:
    import probe_carpark_geometry as probe_mod  # noqa: E402

    world_map = world.get_map()
    if not str(world_map.name).endswith(probe_mod.MAP_NAME):
        raise RuntimeError(
            f"expected map {probe_mod.MAP_NAME!r}, got {world_map.name!r}"
        )
    settings = None
    settings_error = None
    try:
        current = world.get_settings()
        settings = {
            "synchronous_mode": current.synchronous_mode,
            "fixed_delta_seconds": current.fixed_delta_seconds,
            "no_rendering_mode": current.no_rendering_mode,
        }
    except Exception as exc:  # noqa: BLE001
        settings_error = f"{type(exc).__name__}: {exc}"
    obstacles = probe_mod._horizontal_obstacles(world)
    candidates = probe_mod._candidate_paths()
    evaluations = {
        name: probe_mod.evaluate_path(
            path, probe_mod.FOOTPRINT, obstacles, required_clearance_m=0.2
        )
        for name, path in candidates.items()
    }
    run5_overlap = probe_mod._run5_ground_probe_overlap()
    result = {
        "schema_version": "1",
        "task": "M1-VLN-CARLA-07A-EXEC",
        "generated_utc": utc_now(),
        "read_only": True,
        "method": (
            "CARLA world/map reads and world.cast_ray only; no actor spawn, "
            "no world settings change, no tick, no service start/stop; "
            "executed in-process on the live world that owns the live ego"
        ),
        "carla": {
            "server_version": client.get_server_version(),
            "map": world_map.name,
            "map_topology_edges": len(world_map.get_topology()),
            "map_landmarks": len(world_map.get_all_landmarks()),
            "spawn_points": len(world_map.get_spawn_points()),
            "actors": probe_mod._actor_counts(world),
            "settings": settings,
            "settings_error": settings_error,
        },
        "footprint": probe_mod.FOOTPRINT.to_metadata(),
        "bay03": {
            "slot_center": list(probe_mod.BAY03),
            "floor_z": probe_mod.FLOOR_Z,
            "scans": {
                "bay03_center": probe_mod._scan(world, *probe_mod.BAY03),
                "goal": probe_mod._scan(world, -4.0, -20.0),
                "bay_entry": probe_mod._scan(world, -5.0, -20.5),
            },
        },
        "floor_grid": probe_mod._floor_grid(world),
        "obstacle_points": obstacles,
        "obstacle_point_count": len(obstacles),
        "run5_ground_probe_overlap": run5_overlap,
        "candidate_paths": {
            name: {
                "points": [[round(x, 3), round(y, 3)] for x, y in points],
                "evaluation": evaluations[name],
            }
            for name, points in candidates.items()
        },
        "limits": [
            "Painted bay width/depth are not exposed by CARLA collision meshes or the Python API.",
            "Obstacle points are sampled collision-mesh hits, not a complete occupancy grid.",
            "The candidate wide paths start before the hand-defined goal node; they are geometry candidates, not an approved route.",
            "A feasible geometry check is not a parking success and does not certify safety.",
        ],
    }
    write_json(out_path, result)
    return {
        "obstacle_point_count": len(obstacles),
        "carla_actors": result["carla"]["actors"],
        "file": out_path.name,
        "sha256": sha256_file(out_path),
        "source": "in-process probe_carpark_geometry functions on live world",
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--out-root",
        default=str(REPO_ROOT / "artifacts" / "cap-sim-loop-12-wp3-a"),
    )
    parser.add_argument("--run-id", default=None)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--explicit-user-authorization", action="store_true")
    parser.add_argument(
        "--authorization-note",
        default="用户明确授权执行场景恢复，清理方式A",
    )
    args = parser.parse_args(argv)

    if not (args.execute and args.explicit_user_authorization):
        print(
            json.dumps(
                {
                    "status": "REFUSED_NO_EXPLICIT_AUTHORIZATION",
                    "message": (
                        "both --execute and --explicit-user-authorization are "
                        "required; no CARLA connection or actor spawn performed"
                    ),
                },
                ensure_ascii=False,
                indent=1,
            )
        )
        return 2

    import carla  # noqa: E402  (CARLA venv only)
    import carla_parking_nav as nav01b  # noqa: E402
    from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
    from vln.carla.reverse_calibration_execution import (  # noqa: E402
        analyze_static_test_area,
    )
    from vln.carla.scene_snapshot import collect_scene_snapshot  # noqa: E402
    from vln.carla.steering_telemetry import (  # noqa: E402
        capture_response_state,
        capture_vehicle_configuration,
    )

    run_id = args.run_id or (
        datetime.now(timezone.utc).strftime("run-%Y%m%dT%H%M%SZ") + "-live-ego"
    )
    run_dir = Path(args.out_root).resolve() / run_id
    if run_dir.exists():
        print(f"refusing to reuse existing run dir: {run_dir}")
        return 2

    started_utc = utc_now()
    endpoint = f"{args.host}:{args.port}"
    recovery: dict[str, Any] = {
        "schema": SCHEMA,
        "task_id": TASK_ID,
        "run_id": run_id,
        "started_utc": started_utc,
        "carla_endpoint": endpoint,
        "authorization": {
            "explicit_user_authorization": True,
            "authorization_note": args.authorization_note,
            "scope": (
                "one-shot scene recovery: spawn one stationary vehicle.dodge.charger "
                "ego, attach sensors for real measurements, run existing read-only "
                "WP3-A capture, destroy actors and restore settings (mode A)"
            ),
            "user_message": "授权执行场景恢复，清理方式A",
        },
        "cleanup_mode": "A_DESTROY_ACTORS_RESTORE_SETTINGS",
        "planned_operations": {
            "actor_spawn": "1 stationary vehicle.dodge.charger ego",
            "sensor_spawn": "4 sensor.camera.rgb views + 1 sensor.other.collision",
            "world_ticks": "40 free settle + 10 brake-only hold + sensor capture ticks",
            "vehicle_control": "brake=1.0 only during 10 hold ticks; throttle/steer/reverse always 0/false",
            "cleanup": "destroy all spawned actors, tick flush, restore exact WorldSettings",
        },
        "commanded_vehicle_motion": False,
        "vehicle_motion_executed": False,
        "production_session_created": False,
        "permit_created": False,
        "hmac_created": False,
        "parking_move_called": False,
        "taichu_invoked": False,
        "agent_kernel_modified": False,
    }
    cleanup_result: dict[str, Any] = {
        "schema": SCHEMA + ".cleanup",
        "task_id": TASK_ID,
        "run_id": run_id,
        "cleanup_mode": "A_DESTROY_ACTORS_RESTORE_SETTINGS",
    }
    session = None
    ego = None
    collision_sensor = None
    collision_events: list[dict] = []
    errors: list[str] = []
    exit_code = 1

    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(60.0)
        world = client.get_world()
        map_name = str(world.get_map().name)
        if not map_name.endswith(MAP_NAME):
            raise RuntimeError(
                f"map mismatch: expected *{MAP_NAME}, got {map_name!r}"
            )
        initial_actors = actor_rows(world)
        initial_non_builtin = non_builtin_actor_rows(initial_actors)
        if initial_non_builtin:
            raise RuntimeError(
                f"refusing recovery with existing non-builtin actors: "
                f"{initial_non_builtin}"
            )
        initial_settings = settings_to_dict(world.get_settings())
        initial_snapshot = world.get_snapshot()
        initial_timestamp = getattr(initial_snapshot, "timestamp", None)
        initial_sim_time = (
            float(initial_timestamp.elapsed_seconds)
            if initial_timestamp is not None
            else None
        )
        recovery["initial_state"] = {
            "map_name": map_name,
            "frame": int(getattr(initial_snapshot, "frame", 0)),
            "sim_time_s": initial_sim_time,
            "settings": initial_settings,
            "actors": initial_actors,
            "server_version": client.get_server_version(),
            "client_version": client.get_client_version(),
        }

        # Read-only pre-spawn collision-free verification on live geometry.
        pre_snapshot = collect_scene_snapshot(
            world,
            carla,
            captured_at_utc=utc_now(),
            static_region_radius_m=None,
            server_version=client.get_server_version(),
            client_version=client.get_client_version(),
            endpoint=endpoint,
        )
        area = analyze_static_test_area(
            pre_snapshot,
            spawn_x_m=SPAWN["x"],
            spawn_y_m=SPAWN["y"],
            spawn_z_m=SPAWN["z"],
            spawn_yaw_deg=SPAWN["yaw_deg"],
            total_distance_m=0.0,
            half_length_m=PARKING_FOOTPRINT.half_length,
            half_width_m=PARKING_FOOTPRINT.half_width,
            front_margin_m=PARKING_FOOTPRINT.front_margin,
            observed_at_utc=utc_now(),
        )
        precheck_ok = bool(
            area.get("checked")
            and area.get("swept_area_clear")
            and area.get("obstacle_clear")
            and area.get("boundary_clear")
            and area.get("dynamic_clear")
            and area.get("floor_supported")
        )
        recovery["pre_spawn_check"] = {
            "spawn_pose": dict(SPAWN),
            "spawn_source": SPAWN_SOURCE,
            "snapshot_id": pre_snapshot.snapshot_id,
            "snapshot_collection_status": pre_snapshot.collection_status.overall,
            "static_objects": len(pre_snapshot.static_obstacles),
            "dynamic_objects": len(pre_snapshot.dynamic_obstacles),
            "checked": bool(area.get("checked")),
            "swept_area_clear": bool(area.get("swept_area_clear")),
            "obstacle_clear": bool(area.get("obstacle_clear")),
            "boundary_clear": bool(area.get("boundary_clear")),
            "dynamic_clear": bool(area.get("dynamic_clear")),
            "floor_supported": bool(area.get("floor_supported")),
            "min_body_band_clearance_m": area.get("min_body_band_clearance_m"),
            "floor_z_m": area.get("floor_z_m"),
            "floor_hits": area.get("floor_hits"),
            "floor_samples": area.get("floor_samples"),
            "checked_at_utc": utc_now(),
            "source": "live read-only collect_scene_snapshot + production analyze_static_test_area",
        }
        if not precheck_ok:
            raise RuntimeError(
                "pre-spawn static clearance check failed; refusing to spawn"
            )

        run_dir.mkdir(parents=True, exist_ok=False)
        session = nav01b.Session(
            args.host, args.port, str(run_dir), map_name=MAP_NAME
        )
        world = session.world
        recovery["session_setup"] = {
            "map_name": str(world.get_map().name),
            "settings_after_session_setup": settings_to_dict(
                world.get_settings()
            ),
            "original_settings_restored_on_close": dict(session.original),
        }
        ego = session.spawn_vehicle(
            EGO_ROLE, SPAWN["x"], SPAWN["y"], SPAWN["z"], SPAWN["yaw_deg"]
        )
        ego_id = int(ego.id)
        collision_bp = world.get_blueprint_library().find(
            "sensor.other.collision"
        )
        collision_bp.set_attribute("role_name", COLLISION_ROLE)
        collision_sensor = world.spawn_actor(
            collision_bp, carla.Transform(), attach_to=ego
        )
        session.actors.append(collision_sensor)
        collision_id = int(collision_sensor.id)

        def _on_collision(event):
            try:
                collision_events.append(
                    {
                        "frame": int(world.get_snapshot().frame),
                        "other_actor_id": int(event.other_actor.id),
                        "other_actor_type": str(event.other_actor.type_id),
                        "normal_impulse": {
                            "x": round(float(event.normal_impulse.x), 6),
                            "y": round(float(event.normal_impulse.y), 6),
                            "z": round(float(event.normal_impulse.z), 6),
                        },
                    }
                )
            except Exception as error:  # noqa: BLE001
                collision_events.append(
                    {"error": f"{type(error).__name__}: {error}"}
                )

        collision_sensor.listen(_on_collision)
        # CARLA can return before a freshly spawned actor's transform is
        # readable; take the spawn pose after the first physics tick.
        session.tick()
        spawned_pose = transform_to_dict(ego.get_transform())
        recovery["ego_spawn"] = {
            "actor_id": ego_id,
            "blueprint": EGO_BLUEPRINT,
            "role_name": EGO_ROLE,
            "type_id": str(ego.type_id),
            "requested_pose": dict(SPAWN),
            "spawn_source": SPAWN_SOURCE,
            "spawned_pose": spawned_pose,
            "collision_sensor": {
                "actor_id": collision_id,
                "type_id": str(collision_sensor.type_id),
                "role_name": COLLISION_ROLE,
                "parent_id": ego_id,
                "relative_transform": transform_to_dict(carla.Transform()),
            },
        }

        # Settle: existing LOOP-11 pattern (free ticks + brake-only hold).
        # One free tick above read the spawn pose; complete the 40 free ticks.
        if SETTLE_FREE_TICKS > 1:
            session.tick(SETTLE_FREE_TICKS - 1)
        for _ in range(BRAKE_HOLD_TICKS):
            ego.apply_control(
                carla.VehicleControl(
                    throttle=0.0, brake=1.0, steer=0.0, reverse=False
                )
            )
            session.tick()
        settled_pose = transform_to_dict(ego.get_transform())
        settled_response = capture_response_state(world, ego)
        settle_delta_requested = pose_delta(
            {"location_m": {"x": SPAWN["x"], "y": SPAWN["y"], "z": SPAWN["z"]}, "rotation_deg": {"pitch_deg": 0.0, "yaw_deg": SPAWN["yaw_deg"], "roll_deg": 0.0}},
            settled_pose,
        )
        settle_delta_spawn = pose_delta(spawned_pose, settled_pose)
        recovery["settle"] = {
            "free_ticks": SETTLE_FREE_TICKS,
            "free_ticks_note": (
                "1 free tick reads the spawn pose after try_spawn_actor; "
                f"{SETTLE_FREE_TICKS - 1} further free settle ticks"
            ),
            "brake_hold_ticks": BRAKE_HOLD_TICKS,
            "brake_control_command": {
                "throttle": 0.0,
                "brake": 1.0,
                "steer": 0.0,
                "reverse": False,
            },
            "vehicle_control_calls": BRAKE_HOLD_TICKS,
            "commanded_motion": False,
            "settled_pose": settled_pose,
            "delta_from_requested": settle_delta_requested,
            "delta_from_spawn": settle_delta_spawn,
            "note": "gravity settle from spawn z=6.7 to measured floor; no throttle/steer/reverse",
            "post_settle_response_state": settled_response,
        }
        if (
            abs(settle_delta_requested["dx_m"]) > 0.25
            or abs(settle_delta_requested["dy_m"]) > 0.25
            or abs(settle_delta_requested["dyaw_deg"]) > 2.0
        ):
            raise RuntimeError(
                "ego settled far from requested W7 pose: "
                + json.dumps(settle_delta_requested)
            )
        settled_speed = float(settled_response.get("speed_3d_mps") or 0.0)
        if settled_speed > 0.05:
            raise RuntimeError(
                f"ego not stationary after settle: speed={settled_speed}"
            )

        # Vehicle configuration (configuration only, not steering calibration).
        vehicle_configuration = capture_vehicle_configuration(
            session=session,
            ego=ego,
            carla_module=carla,
            fixed_dt=FIXED_DT,
            controller_parameters={
                "name": "cap_sim_loop_12_wp3_a_r1_scene_recovery",
                "scope": "stationary_scene_recovery_no_commanded_motion",
            },
            run_id=run_id,
        )
        write_json(run_dir / "vehicle_configuration.json", vehicle_configuration)
        recovery["vehicle_configuration"] = {
            "file": "vehicle_configuration.json",
            "sha256": sha256_file(run_dir / "vehicle_configuration.json"),
            "vehicle_actor_id": vehicle_configuration.get("vehicle_actor_id"),
            "configuration_hash": vehicle_configuration.get(
                "configuration_hash"
            ),
            "missing_fields": vehicle_configuration.get("missing_fields"),
        }

        # Real sensor measurements while the ego is live.
        sensor_t0 = utc_now()
        sensor_actors, measurements, sensor_errors = capture_sensor_views(
            world, carla, ego, run_dir
        )
        sensor_t1 = utc_now()
        post_sensor_pose = transform_to_dict(ego.get_transform())
        post_sensor_response = capture_response_state(world, ego)
        recovery["sensor_capture"] = {
            "started_utc": sensor_t0,
            "finished_utc": sensor_t1,
            "measurement_count": len(measurements),
            "errors": sensor_errors,
            "post_capture_pose": post_sensor_pose,
            "post_capture_speed_mps": post_sensor_response.get("speed_3d_mps"),
            "drift_from_settled_m": pose_delta(settled_pose, post_sensor_pose)["horizontal_m"],
        }
        if sensor_errors:
            raise RuntimeError(
                "sensor capture errors: " + "; ".join(sensor_errors)
            )
        if len(measurements) != 4:
            raise RuntimeError(
                f"expected 4 RGB measurements, got {len(measurements)}"
            )
        # Destroy collision sensor and flush before snapshot/probe/compose.
        if collision_sensor is not None:
            collision_sensor.stop()
            if collision_sensor.is_alive:
                collision_sensor.destroy()
            world.tick()
            world.tick()
            session.actors = [
                actor for actor in session.actors if actor is not collision_sensor
            ]
            collision_sensor = None
        recovery["collision_evidence"] = {
            "sensor_role": COLLISION_ROLE,
            "events": collision_events,
            "event_count": len(collision_events),
        }
        actors_before_snapshot = actor_rows(world)
        recovery["actors_before_snapshot"] = actors_before_snapshot
        recovery["actors_before_snapshot_non_builtin"] = non_builtin_actor_rows(
            actors_before_snapshot
        )
        recovery["actors_before_snapshot_carla_builtin_count"] = len(
            actors_before_snapshot
        ) - len(recovery["actors_before_snapshot_non_builtin"])
        non_builtin = recovery["actors_before_snapshot_non_builtin"]
        if len(non_builtin) != 1 or non_builtin[0]["id"] != ego_id:
            raise RuntimeError(
                "unexpected non-builtin actor set before snapshot "
                "(expected only ego; CARLA built-in traffic lights/spectator "
                "fully listed): "
                + json.dumps(actors_before_snapshot)
            )

        # Existing WP3-A read-only collectors, run in-process on the same live
        # world object that owns the ego (a second CARLA client connection in
        # this server saw a separate frame-0 world).
        snapshot_result = collect_snapshot_inprocess(
            client,
            world,
            carla,
            run_dir,
            ego_actor_id=ego_id,
            endpoint=endpoint,
        )
        recovery["snapshot_capture"] = {
            "mode": "IN_PROCESS_COLLECTOR_ON_LIVE_WORLD",
            "source": (
                "vln.carla.scene_snapshot.collect_scene_snapshot(world, ...) "
                "from the live world owning the ego"
            ),
            **snapshot_result,
        }
        snapshot_payload = json.loads(
            (run_dir / "snapshot" / "scene_snapshot.json").read_text(
                encoding="utf-8"
            )
        )
        ego_state = snapshot_payload.get("ego_state") or {}
        if (
            not ego_state.get("available")
            or ego_state.get("actor_id") != ego_id
        ):
            raise RuntimeError("snapshot did not capture the live ego state")

        probe_result = collect_probe_inprocess(
            client,
            world,
            carla,
            run_dir / "geometry_probe.json",
        )
        recovery["probe_capture"] = {
            "mode": "IN_PROCESS_PROBE_ON_LIVE_WORLD",
            **probe_result,
        }

        # Archive sensor evidence with verified hashes.
        sensor_evidence = {
            "schema": "vln.cap_sim_loop_12_wp3_a.sensor_evidence.v1",
            "task_id": TASK_ID,
            "captured_at_utc": sensor_t1,
            "started_utc": sensor_t0,
            "carla_endpoint": endpoint,
            "map_name": map_name,
            "ego_actor_id": ego_id,
            "ego_blueprint": EGO_BLUEPRINT,
            "ego_role_name": EGO_ROLE,
            "capture_scope": (
                "live sensor.camera.rgb mounted on the live ego; frames saved "
                "from real CARLA BGRA camera buffers; sensors destroyed after "
                "capture before the scene snapshot"
            ),
            "sensor_type": "sensor.camera.rgb",
            "sensor_mount_spec_source": (
                "scripts/cap15_auto_skill_demo01a_scene_bootstrap.py VIEW_SPECS"
            ),
            "sensor_actors": sensor_actors,
            "measurements": measurements,
            "errors": sensor_errors,
            "pose_after_capture": post_sensor_pose,
            "speed_mps_after_capture": post_sensor_response.get("speed_3d_mps"),
            "depth_used_for_metric_clearance": False,
            "depth_note": "Depth was not spawned or used for metric clearance.",
            "note": (
                "Real RGB measurements from live sensor.camera.rgb actors "
                "attached to the live ego; no image was fabricated or copied."
            ),
        }
        write_json(run_dir / "sensor_evidence.json", sensor_evidence)

        # Scene recovery evidence written before compose so compose hashes it.
        recovery["finished_setup_utc"] = utc_now()
        recovery["status"] = "PRE_COMPOSE_CAPTURE_COMPLETE"
        recovery["note"] = (
            "cleanup mode A executes after compose; see cleanup_result.json"
        )
        write_json(run_dir / "scene_recovery.json", recovery)

        import cap_sim_loop_12_wp3_a_scene_geometry_capture as compose_mod  # noqa: E402

        compose_argv = [
            "--run-dir", str(run_dir),
            "--host", args.host,
            "--port", str(args.port),
        ]
        compose_rc = compose_mod.main(
            compose_argv,
            injected_client=client,
            injected_world=world,
        )
        cleanup_result["compose_argv"] = compose_argv
        cleanup_result["compose_returncode"] = compose_rc
        if compose_rc != 0:
            raise RuntimeError(f"WP3-A compose failed rc={compose_rc}")
        exit_code = 0

    except Exception as error:  # noqa: BLE001
        errors.append(f"{type(error).__name__}: {error}")
        exit_code = 1
        traceback.print_exc()
    finally:
        # Authorized cleanup mode A: destroy actors, flush, restore settings.
        cleanup_info: dict[str, Any] = {
            "mode": "A_DESTROY_ACTORS_RESTORE_SETTINGS",
            "destroy_errors": [],
            "spawned_actor_ids": [],
        }
        try:
            if session is not None:
                if collision_sensor is not None:
                    try:
                        collision_sensor.stop()
                    except Exception:
                        pass
                    try:
                        if collision_sensor.is_alive:
                            collision_sensor.destroy()
                    except Exception as error:  # noqa: BLE001
                        cleanup_info["destroy_errors"].append(
                            f"collision {type(error).__name__}: {error}"
                        )
                    collision_sensor = None
                cleanup_info["spawned_actor_ids"] = sorted(
                    int(actor.id)
                    for actor in session.actors
                    if getattr(actor, "id", None) is not None
                )
                try:
                    session.destroy_actors()
                except Exception as error:  # noqa: BLE001
                    cleanup_info["destroy_errors"].append(
                        f"destroy_actors {type(error).__name__}: {error}"
                    )
                try:
                    session.world.tick()
                    session.world.tick()
                except Exception:
                    pass
                leftovers = [
                    actor
                    for actor in session.world.get_actors()
                    if str(
                        getattr(actor, "attributes", {}).get("role_name", "")
                    ).startswith("vln_loop12_wp3a_")
                ]
                for actor in leftovers:
                    try:
                        if actor.is_alive:
                            actor.destroy()
                        cleanup_info["spawned_actor_ids"].append(int(actor.id))
                    except Exception as error:  # noqa: BLE001
                        cleanup_info["destroy_errors"].append(
                            f"sweep {getattr(actor, 'id', '?')} "
                            f"{type(error).__name__}: {error}"
                        )
                try:
                    session.world.tick()
                except Exception:
                    pass
                try:
                    session.close()
                except Exception as error:  # noqa: BLE001
                    cleanup_info["destroy_errors"].append(
                        f"session.close {type(error).__name__}: {error}"
                    )
                try:
                    final_actors = actor_rows(session.world)
                    final_non_builtin = non_builtin_actor_rows(final_actors)
                    final_settings = settings_to_dict(
                        session.world.get_settings()
                    )
                    leftover_vln = [
                        actor.id
                        for actor in session.world.get_actors()
                        if str(
                            getattr(actor, "attributes", {}).get(
                                "role_name", ""
                            )
                        ).startswith("vln_")
                    ]
                    initial_non_builtin = non_builtin_actor_rows(
                        recovery.get("initial_state", {}).get("actors", [])
                    )
                    cleanup_info.update(
                        {
                            "final_actors": final_actors,
                            "final_actor_count": len(final_actors),
                            "final_non_builtin_actors": final_non_builtin,
                            "final_carla_builtin_actor_count": (
                                len(final_actors) - len(final_non_builtin)
                            ),
                            "leftover_vln_actor_ids": leftover_vln,
                            "leftover_vln_actor_count": len(leftover_vln),
                            "final_settings": final_settings,
                            "settings_match_initial": (
                                final_settings
                                == recovery.get("initial_state", {}).get(
                                    "settings"
                                )
                            ),
                            "non_builtin_actors_match_initial": (
                                len(final_non_builtin)
                                == len(initial_non_builtin)
                            ),
                            "builtin_actor_note": (
                                "CARLA exposes internal spectator and traffic "
                                "light actors after the world has ticked; they "
                                "are not spawned by this task"
                            ),
                        }
                    )
                except Exception as error:  # noqa: BLE001
                    cleanup_info["verification_error"] = (
                        f"{type(error).__name__}: {error}"
                    )
        except Exception as error:  # noqa: BLE001
            cleanup_info["cleanup_exception"] = (
                f"{type(error).__name__}: {error}"
            )

        cleanup_result.update(
            {
                "finished_utc": utc_now(),
                "errors": errors,
                "cleanup": cleanup_info,
                "success": bool(exit_code == 0 and not errors),
            }
        )
        try:
            run_dir.mkdir(parents=True, exist_ok=True)
            write_json(run_dir / "cleanup_result.json", cleanup_result)
            manifest_files = {}
            for path in sorted(run_dir.rglob("*")):
                if not path.is_file():
                    continue
                if path.name == "recovery_manifest.json":
                    continue
                rel = str(path.relative_to(run_dir))
                manifest_files[rel] = {
                    "sha256": sha256_file(path),
                    "bytes": path.stat().st_size,
                }
            write_json(
                run_dir / "recovery_manifest.json",
                {
                    "schema": SCHEMA + ".manifest",
                    "task_id": TASK_ID,
                    "run_id": run_id,
                    "finished_utc": utc_now(),
                    "files": manifest_files,
                },
            )
        except Exception as error:  # noqa: BLE001
            print(f"failed to write cleanup/manifest: {type(error).__name__}: {error}")

    print(
        json.dumps(
            {
                "run_dir": str(run_dir),
                "exit_code": exit_code,
                "errors": errors,
                "cleanup": cleanup_result.get("cleanup"),
                "compose_returncode": cleanup_result.get("compose_returncode"),
            },
            ensure_ascii=False,
            indent=1,
        )
    )
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
