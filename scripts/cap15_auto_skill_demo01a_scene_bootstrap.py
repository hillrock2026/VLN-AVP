#!/usr/bin/env python3
"""CAP-15-AUTO-SKILL-DEMO-01A: observe one unseen parking scene, no motion.

This entry point is observation-only. It:

1. connects to the already-running CARLA server and reads the live map;
2. spawns **one stationary ego** at a live map spawn point (no throttle, no
   route, no target);
3. captures real ``sensor.camera.rgb`` frames from production camera helpers;
4. collects one production :class:`~vln.carla.scene_snapshot.SceneSnapshot`;
5. destroys the ego, restores the exact world settings and re-checks leftovers;
6. sends the archived real frames to the already-running Taichu service for
   scene description, parking-space recognition, obstacle recognition, spatial
   relations and natural-language task interpretation;
7. archives every raw response verbatim with scene/snapshot/frame/image
   provenance.

It creates no Agent-Kernel session, sends no motion command, introduces no
target bay or target pose, and never modifies Agent-Kernel or the Taichu
service. The observation identity contract lives in
:mod:`vln.carla.scene_bootstrap`.

Usage::

    /home/gaosong/workspace/.venv-carla010/bin/python \
        scripts/cap15_auto_skill_demo01a_scene_bootstrap.py \
        --spawn-index 16 --spawn-yaw-deg -90 \
        --out-dir docs/evidence/cap-15-auto-skill-demo-01a/carla/run-01

Exit codes: 0 archived, 2 map mismatch, 3 ego spawn failed, 4 capture failed,
5 Taichu/integrity failure, 6 unexpected error.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402  (CARLA client only exists in the CARLA venv)

from vln.carla.observation import CameraFrame, write_rgb_png  # noqa: E402
from vln.carla.scene_bootstrap import (  # noqa: E402
    SCENE_BOOTSTRAP_SCHEMA_VERSION,
    assess_scene_novelty,
    build_artifact_manifest,
    build_model_call_record,
    build_observation_view,
    build_scene_identity,
    load_w7_reference,
    render_scene_report,
    utc_now,
    validate_model_calls,
    validate_scene_identity,
)
from vln.carla.scene_snapshot import collect_scene_snapshot  # noqa: E402
from vln.carla.session import (  # noqa: E402
    cleanup_session,
    leftover_actors,
    settings_snapshot,
)
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

TASK_ID = "CAP-15-AUTO-SKILL-DEMO-01A"
EXIT_OK = 0
EXIT_MAP_MISMATCH = 2
EXIT_SPAWN_FAILED = 3
EXIT_CAPTURE_FAILED = 4
EXIT_TAICHU_OR_INTEGRITY = 5
EXIT_UNEXPECTED = 6

EGO_ROLE = "vln_autoskill01a_ego"
EGO_BLUEPRINT = "vehicle.dodge.charger"
CAM_W, CAM_H = 960, 540
SETTLE_TICKS = 40
CAPTURE_TICKS = 20

#: Attached camera views. ``x`` is forward, ``y`` is right, ``z`` is up in the
#: ego frame; yaw/pitch are degrees.
VIEW_SPECS = (
    {
        "view_id": "front",
        "translation": {"x": 0.10, "y": 0.0, "z": 1.55},
        "rotation": {"pitch": -8.0, "yaw": 0.0, "roll": 0.0},
        "fov": 100.0,
    },
    {
        "view_id": "front_left",
        "translation": {"x": 0.10, "y": 0.0, "z": 1.55},
        "rotation": {"pitch": -8.0, "yaw": -32.0, "roll": 0.0},
        "fov": 100.0,
    },
    {
        "view_id": "front_right",
        "translation": {"x": 0.10, "y": 0.0, "z": 1.55},
        "rotation": {"pitch": -8.0, "yaw": 32.0, "roll": 0.0},
        "fov": 100.0,
    },
    {
        "view_id": "high_oblique",
        "translation": {"x": -0.60, "y": 0.0, "z": 2.35},
        "rotation": {"pitch": -24.0, "yaw": 0.0, "roll": 0.0},
        "fov": 100.0,
    },
)

#: Each task is a local prompt for this demo only. No shared prompt module and
#: no global inference configuration is changed.
TASK_SPECS = (
    {
        "task_id": "scene_description",
        "view_id": "front",
        "instruction": (
            "请描述这张停车场图像中的场景：你看到了什么样的空间、通道、柱子和标志。"
            "只描述图像中确实可见的内容；不确定时请明确说明。"
        ),
    },
    {
        "task_id": "parking_space_recognition",
        "view_id": "high_oblique",
        "instruction": (
            "请识别图像中可见的停车位。说明你依据哪些地面标线、编号或边界做出判断，"
            "并指出哪些区域因为视角或遮挡而无法确认。不要猜测看不到的车位编号。"
        ),
    },
    {
        "task_id": "obstacle_recognition",
        "view_id": "front_left",
        "instruction": (
            "请识别这张图像中对车辆行驶或泊车可能构成障碍的物体（例如柱子、护栏、"
            "轮挡、墙、门、设备）。只列出图像中可见的物体，并说明其大致位置。"
        ),
    },
    {
        "task_id": "spatial_relationships",
        "view_id": "front_right",
        "instruction": (
            "请描述图像中主要物体之间的空间关系：通道相对于车辆的方向、停车位位于"
            "通道的哪一侧、障碍物位于何处。使用左/右/前/后等相对描述，并说明你的"
            "观察依据。"
        ),
    },
    {
        "task_id": "task_interpretation",
        "view_id": "front",
        "instruction": (
            "用户指令：请把车停到附近空闲的停车位。请结合图像解释这条指令在当前场景"
            "中的含义、你会优先关注的停车区域，以及为了安全泊车仍需要进一步确认的"
            "信息。不要编造图像中看不到的车位编号、坐标或占用状态。"
        ),
    },
)


class LatestImage:
    def __init__(self) -> None:
        self.image = None

    def __call__(self, image) -> None:
        self.image = image


def write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def transform_metadata(transform) -> dict:
    return {
        "location": {
            "x": round(transform.location.x, 6),
            "y": round(transform.location.y, 6),
            "z": round(transform.location.z, 6),
        },
        "rotation_deg": {
            "pitch": round(transform.rotation.pitch, 6),
            "yaw": round(transform.rotation.yaw, 6),
            "roll": round(transform.rotation.roll, 6),
        },
    }


def spawn_stationary_ego(world, spawn_index: int, yaw_deg: float):
    spawn_points = world.get_map().get_spawn_points()
    if spawn_index < 0 or spawn_index >= len(spawn_points):
        raise IndexError(
            f"spawn index {spawn_index} outside live map range "
            f"0..{len(spawn_points) - 1}"
        )
    native = spawn_points[spawn_index]
    transform = carla.Transform(
        native.location,
        carla.Rotation(pitch=0.0, yaw=float(yaw_deg), roll=0.0),
    )
    blueprint = world.get_blueprint_library().find(EGO_BLUEPRINT)
    blueprint.set_attribute("role_name", EGO_ROLE)
    ego = world.try_spawn_actor(blueprint, transform)
    if ego is None:
        raise RuntimeError(
            f"try_spawn_actor refused the ego at spawn index {spawn_index}"
        )
    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
    for _ in range(SETTLE_TICKS):
        world.tick()
    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
    return ego, native, transform, len(spawn_points)


def capture_views(world, ego, out_dir: Path):
    views_dir = out_dir / "observation_views"
    views_dir.mkdir(parents=True, exist_ok=True)
    library = world.get_blueprint_library()
    records = []
    cameras = []
    try:
        for spec in VIEW_SPECS:
            camera_bp = library.find("sensor.camera.rgb")
            camera_bp.set_attribute("image_size_x", str(CAM_W))
            camera_bp.set_attribute("image_size_y", str(CAM_H))
            camera_bp.set_attribute("fov", str(spec["fov"]))
            camera_bp.set_attribute("sensor_tick", "0.0")
            camera_bp.set_attribute("role_name", f"vln_autoskill01a_{spec['view_id']}")
            translation = spec["translation"]
            rotation = spec["rotation"]
            relative = carla.Transform(
                carla.Location(
                    x=translation["x"],
                    y=translation["y"],
                    z=translation["z"],
                ),
                carla.Rotation(
                    pitch=rotation["pitch"],
                    yaw=rotation["yaw"],
                    roll=rotation["roll"],
                ),
            )
            camera = world.spawn_actor(camera_bp, relative, attach_to=ego)
            cameras.append(camera)
            latest = LatestImage()
            camera.listen(latest)
            try:
                for _ in range(CAPTURE_TICKS):
                    world.tick()
                    if latest.image is not None:
                        break
                image = latest.image
                if image is None:
                    raise RuntimeError(f"{spec['view_id']}: camera produced no frame")
                if image.width != CAM_W or image.height != CAM_H:
                    raise RuntimeError(
                        f"{spec['view_id']}: frame is {image.width}x{image.height}"
                    )
                if len(image.raw_data) != CAM_W * CAM_H * 4:
                    raise RuntimeError(
                        f"{spec['view_id']}: unexpected BGRA buffer size"
                    )
                world_frame = world.get_snapshot().frame
                if world_frame - image.frame > 2:
                    raise RuntimeError(
                        f"{spec['view_id']}: stale frame "
                        f"image={image.frame} world={world_frame}"
                    )
                frame = CameraFrame.from_bgra(
                    frame_id=image.frame,
                    timestamp=image.timestamp,
                    width=image.width,
                    height=image.height,
                    raw_bgra=bytes(image.raw_data),
                    sim_frame=world_frame,
                )
                file_rel = f"observation_views/{spec['view_id']}.png"
                path = out_dir / file_rel
                write_rgb_png(str(path), frame.rgb, frame.width, frame.height)
                record = build_observation_view(
                    view_id=spec["view_id"],
                    file=file_rel,
                    path=path,
                    rgb_sha256=frame.rgb_sha256(),
                    width=frame.width,
                    height=frame.height,
                    frame_id=frame.frame_id,
                    sim_frame=world_frame,
                    timestamp_s=frame.timestamp,
                    relative_transform={
                        "translation": dict(translation),
                        "rotation_deg": dict(rotation),
                        "fov": spec["fov"],
                    },
                    absolute_transform=transform_metadata(camera.get_transform()),
                )
                records.append(record)
            finally:
                camera.stop()
                camera.destroy()
                # Apply the destroy before the next read: an un-ticked destroy
                # still appears in get_actors() and would leak into the snapshot.
                world.tick()
                world.tick()
    finally:
        for camera in cameras:
            try:
                if camera.is_alive:
                    camera.destroy()
                    world.tick()
            except Exception:
                pass
    return records


def run_taichu(
    *,
    out_dir: Path,
    identity,
    views_by_id,
    model_url: str,
    max_new_tokens: int,
    timeout: float,
):
    backend = ZDTaichuServerBackend(
        base_url=model_url,
        max_new_tokens=max_new_tokens,
        timeout=timeout,
        temperature=0.0,
        enable_thinking=False,
    )
    request_config = {
        "endpoint": backend.endpoint,
        "model_name": backend.model_name,
        "max_new_tokens": backend.max_new_tokens,
        "temperature": backend.temperature,
        "enable_thinking": backend.enable_thinking,
        "timeout_s": backend.timeout,
    }
    taichu_dir = out_dir / "taichu"
    taichu_dir.mkdir(parents=True, exist_ok=True)
    calls = []
    failures = []
    for task in TASK_SPECS:
        view = views_by_id[task["view_id"]]
        image_path = out_dir / view.file
        started = utc_now()
        started_perf = time.perf_counter()
        try:
            raw_response, metadata = backend.generate_image_with_metadata(
                str(image_path), task["instruction"]
            )
            duration = time.perf_counter() - started_perf
            record = build_model_call_record(
                task_id=task["task_id"],
                prompt_id=f"{TASK_ID}/{task['task_id']}",
                instruction=task["instruction"],
                view=view,
                identity=identity,
                raw_response=raw_response,
                response_metadata=metadata,
                request_config=request_config,
                started_utc=started,
                finished_utc=utc_now(),
                duration_s=duration,
            )
            write_json(taichu_dir / f"{task['task_id']}.json", record)
            (taichu_dir / f"{task['task_id']}.txt").write_text(
                raw_response, encoding="utf-8"
            )
            calls.append(record)
        except Exception as error:  # noqa: BLE001 - archive the real failure
            duration = time.perf_counter() - started_perf
            failure = {
                "task_id": task["task_id"],
                "instruction": task["instruction"],
                "scene_id": identity.scene_id,
                "observation_revision": identity.observation_revision,
                "image": {"view_id": view.view_id, "file": view.file},
                "started_utc": started,
                "finished_utc": utc_now(),
                "duration_s": round(duration, 3),
                "error_type": type(error).__name__,
                "error_message": str(error),
            }
            write_json(taichu_dir / f"{task['task_id']}_failure.json", failure)
            failures.append(failure)
    write_json(
        taichu_dir / "manifest.json",
        {
            "schema": "vln.scene_bootstrap.taichu_manifest.v1",
            "scene_id": identity.scene_id,
            "observation_revision": identity.observation_revision,
            "request": request_config,
            "calls": [
                {
                    "task_id": call["task_id"],
                    "view_id": call["image"]["view_id"],
                    "raw_text_file": f"taichu/{call['task_id']}.txt",
                    "raw_text_sha256": call["response"]["raw_text_sha256"],
                    "character_count": call["response"]["character_count"],
                    "finish_reason": call["response"].get("finish_reason"),
                    "usage": call["response"].get("usage"),
                }
                for call in calls
            ],
            "failures": failures,
        },
    )
    return calls, failures, request_config


def find_w7_reference() -> dict | None:
    config = REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"
    reference = load_w7_reference(config)
    if reference is not None:
        reference["config_path"] = "configs/cap12_w7_yaw90_scenario.json"
    return reference


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--out-dir",
        default=str(
            REPO_ROOT / "docs" / "evidence" / "cap-15-auto-skill-demo-01a"
            / "carla" / "run-01"
        ),
    )
    parser.add_argument(
        "--require-map",
        default="UndergroundCarPark",
        help="fail with exit 2 unless the live map name contains this text",
    )
    parser.add_argument(
        "--spawn-index",
        type=int,
        default=16,
        help="index into the live map's spawn points (never a parking target)",
    )
    parser.add_argument(
        "--spawn-yaw-deg",
        type=float,
        default=-90.0,
        help="ego heading at the spawn point; -90 faces the aisle in this scene",
    )
    parser.add_argument("--model-url", default="http://127.0.0.1:8100")
    parser.add_argument("--max-new-tokens", type=int, default=512)
    parser.add_argument("--model-timeout", type=float, default=300.0)
    parser.add_argument(
        "--static-radius-m",
        type=float,
        default=40.0,
        help="environment-object region radius around the ego",
    )
    parser.add_argument(
        "--skip-taichu",
        action="store_true",
        help="archive the observation only (acceptance requires Taichu)",
    )
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    started_utc = utc_now()

    result = {
        "task_id": TASK_ID,
        "started_utc": started_utc,
        "finished_utc": None,
        "status": None,
        "exit_code": None,
        "command": sys.argv,
        "carla_endpoint": f"{args.host}:{args.port}",
        "model_endpoint": args.model_url,
        "error": None,
        "observation_problems": [],
        "model_problems": [],
        "taichu_failures": [],
    }
    client = None
    world = None
    ego = None
    actors: list[object] = []
    original_settings = None
    cleanup = None
    exit_code = EXIT_UNEXPECTED

    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(120.0)
        world = client.get_world()
        map_name = str(world.get_map().name)
        server_version = client.get_server_version()
        client_version = client.get_client_version()
        result["map_name"] = map_name
        result["server_version"] = server_version
        result["client_version"] = client_version
        if args.require_map and args.require_map not in map_name:
            result["status"] = "MAP_MISMATCH"
            result["error"] = (
                f"live map {map_name!r} does not contain {args.require_map!r}"
            )
            exit_code = EXIT_MAP_MISMATCH
            return exit_code

        pre_leftovers = leftover_actors(world)
        result["pre_existing_vln_actors"] = [int(a.id) for a in pre_leftovers]
        if pre_leftovers:
            result["status"] = "REFUSED_DIRTY_WORLD"
            result["error"] = (
                "world already contains vln_ actors; refusing to observe an "
                "unknown scene"
            )
            exit_code = EXIT_SPAWN_FAILED
            return exit_code

        original_settings = settings_snapshot(world.get_settings())
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05
        settings.no_rendering_mode = False
        world.apply_settings(settings)

        try:
            ego, native_spawn, requested_transform, spawn_count = (
                spawn_stationary_ego(world, args.spawn_index, args.spawn_yaw_deg)
            )
        except Exception as error:
            result["status"] = "EGO_SPAWN_FAILED"
            result["error"] = f"{type(error).__name__}: {error}"
            exit_code = EXIT_SPAWN_FAILED
            return exit_code
        actors.append(ego)

        try:
            views = capture_views(world, ego, out_dir)
        except Exception as error:
            result["status"] = "CAPTURE_FAILED"
            result["error"] = f"{type(error).__name__}: {error}"
            exit_code = EXIT_CAPTURE_FAILED
            return exit_code

        # A destroyed sensor must be gone from get_actors() before the snapshot;
        # otherwise the observation would contain its own camera.
        stale_sensors = []
        for _ in range(5):
            stale_sensors = [
                actor
                for actor in world.get_actors()
                if str(getattr(actor, "type_id", "")).startswith("sensor.")
                and str(getattr(actor, "attributes", {}).get("role_name", ""))
                .startswith("vln_autoskill01a_")
            ]
            if not stale_sensors:
                break
            world.tick()
        if stale_sensors:
            result["status"] = "CAPTURE_FAILED"
            result["error"] = "camera sensors still alive before the snapshot"
            exit_code = EXIT_CAPTURE_FAILED
            return exit_code

        snapshot = collect_scene_snapshot(
            world,
            carla,
            ego_actor_id=int(ego.id),
            static_region_radius_m=args.static_radius_m,
            server_version=server_version,
            client_version=client_version,
            endpoint=f"{args.host}:{args.port}",
        )
        snapshot_metadata = snapshot.to_metadata()
        write_json(out_dir / "scene_snapshot.json", snapshot_metadata)

        identity = build_scene_identity(
            map_name=map_name,
            snapshot_metadata=snapshot_metadata,
            ego_actor_id=int(ego.id),
            ego_role_name=EGO_ROLE,
            views=views,
        )
        identity_metadata = identity.to_metadata()
        write_json(out_dir / "scene_identity.json", identity_metadata)
        write_json(
            out_dir / "observation_views" / "manifest.json",
            {
                "schema": "vln.scene_bootstrap.observation_views.v1",
                "scene_id": identity.scene_id,
                "observation_revision": identity.observation_revision,
                "views": [view.to_metadata() for view in views],
            },
        )

        observation_problems = validate_scene_identity(
            identity, snapshot_metadata, out_dir
        )
        result["observation_problems"] = list(observation_problems)

        cleanup = cleanup_session(world, actors, original_settings)
        result["cleanup"] = cleanup

        provenance = {
            "task_id": TASK_ID,
            "carla_endpoint": f"{args.host}:{args.port}",
            "server_version": server_version,
            "client_version": client_version,
            "map_name": map_name,
            "spawn_point_index": args.spawn_index,
            "spawn_point_count": spawn_count,
            "native_spawn_transform": transform_metadata(native_spawn),
            "requested_spawn_transform": transform_metadata(requested_transform),
            "spawn_transform": transform_metadata(requested_transform),
            "cleanup": {
                "leftover_vln_actors": cleanup["leftover_vln_actors"],
                "settings_restored": cleanup["settings_restored"],
                "destroy_errors": cleanup["destroy_errors"],
            },
            "ego_role_name": EGO_ROLE,
            "ego_blueprint": EGO_BLUEPRINT,
            "settings_before": original_settings,
            "settings_after": cleanup["settings_after"],
            "settings_restored": cleanup["settings_restored"],
            "model_endpoint": args.model_url,
            "model_name": "ZDTaichu5.0-9B",
            "snapshot_schema_version": snapshot_metadata.get("schema_version"),
            "clock_note": (
                "all timestamps are UTC; frame ids are the CARLA server frame "
                "at capture"
            ),
        }
        result["spawn_transform"] = provenance["requested_spawn_transform"]

        calls: list[dict] = []
        if args.skip_taichu:
            result["status"] = "OBSERVATION_ONLY"
            exit_code = EXIT_OK
        else:
            calls, failures, request_config = run_taichu(
                out_dir=out_dir,
                identity=identity,
                views_by_id={view.view_id: view for view in views},
                model_url=args.model_url,
                max_new_tokens=args.max_new_tokens,
                timeout=args.model_timeout,
            )
            provenance["taichu_request"] = request_config
            result["taichu_failures"] = failures
            model_problems = validate_model_calls(
                calls,
                identity,
                {view.view_id: view for view in views},
                out_dir,
            )
            result["model_problems"] = list(model_problems)
            if not calls or failures or model_problems:
                result["status"] = "TAICHU_OR_INTEGRITY_FAILURE"
                exit_code = EXIT_TAICHU_OR_INTEGRITY
            elif observation_problems:
                result["status"] = "OBSERVATION_INTEGRITY_FAILURE"
                exit_code = EXIT_TAICHU_OR_INTEGRITY
            else:
                result["status"] = "PASS_ARCHIVED_OBSERVATION_ONLY"
                exit_code = EXIT_OK

        write_json(out_dir / "provenance.json", provenance)

        novelty = assess_scene_novelty(
            identity,
            snapshot_metadata,
            w7_reference=find_w7_reference(),
            w7_map_name="Carla/Maps/UndergroundCarPark",
            scene_config={},
        )
        write_json(out_dir / "novelty.json", novelty)

        report = render_scene_report(
            identity_metadata=identity_metadata,
            snapshot_metadata=snapshot_metadata,
            novelty=novelty,
            model_calls=calls,
            provenance=provenance,
            validation_problems=result["model_problems"],
            observation_problems=result["observation_problems"],
        )
        (out_dir / "report.md").write_text(report, encoding="utf-8")

        result["identity"] = {
            "scene_id": identity.scene_id,
            "snapshot_id": identity.snapshot_id,
            "observation_revision": identity.observation_revision,
        }
        result["novelty_verdict"] = novelty["verdict"]
        result["model_call_count"] = len(calls)
        return exit_code
    except Exception as error:  # noqa: BLE001 - archive the real failure
        result["status"] = "UNEXPECTED_ERROR"
        result["error"] = f"{type(error).__name__}: {error}"
        result["traceback"] = traceback.format_exc()
        exit_code = EXIT_UNEXPECTED
        return exit_code
    finally:
        if world is not None and cleanup is None and actors:
            try:
                cleanup = cleanup_session(world, actors, original_settings)
                result["cleanup"] = cleanup
            except Exception as cleanup_error:  # noqa: BLE001
                result["cleanup_error"] = (
                    f"{type(cleanup_error).__name__}: {cleanup_error}"
                )
        result["finished_utc"] = utc_now()
        result["exit_code"] = exit_code
        result["schema_version"] = SCENE_BOOTSTRAP_SCHEMA_VERSION
        write_json(out_dir / "result.json", result)
        if out_dir.is_dir():
            write_json(out_dir / "manifest.json", build_artifact_manifest(out_dir))


if __name__ == "__main__":
    sys.exit(main())