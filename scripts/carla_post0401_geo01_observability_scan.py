#!/usr/bin/env python3
"""POST-04-01-GEO-01: bounded static observability scan for bay03 at W6.

The script reconstructs the POST-04-01-REAL-01 scene (ego at W6, one real Dodge
Charger parked in bay11), replays the eight recorded camera poses against the
measured geometry, then scans a pre-declared finite camera-position space
around bay03.

It never calls the language model, never sends a prompt, never requests a
Kernel motion authorization and never commands vehicle motion. The only vehicle
control call is the parking brake used while the stationary scene settles.
Temporary cameras are destroyed after each render, and the world settings and
actor set are restored on exit.

The scan space, sampling steps, static-geometry sampling and classification
rules are fixed in ``ScanConfig`` and printed to ``scan_config.json`` before any
result is inspected. Results are evidence, not a Target Binding verdict.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional, Sequence

REPO_ROOT = Path(__file__).resolve().parents[1]
for path in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import carla  # noqa: E402

from vln.carla import CameraFrame, write_rgb_png  # noqa: E402
from vln.carla.occlusion_geometry import (  # noqa: E402
    OccluderBox,
    assess_local_occlusion,
)
from vln.carla.observability_scan import (  # noqa: E402
    CLASS_CAMERA_COLLISION,
    CLASS_GEOMETRICALLY_FEASIBLE,
    CLASS_GEOMETRICALLY_OCCLUDED,
    CLASS_INSUFFICIENT_PROJECTION,
    CLASS_INVALID_CAMERA_POSE,
    CLASS_OUT_OF_FOV,
    CLASS_UNKNOWN,
    CLASSIFICATIONS,
    COMBINED_OCCLUSION_METHOD,
    SCAN_METHOD,
    SCAN_SCHEMA,
    STATIC_FULL,
    STATIC_NONE,
    STATIC_SCREEN,
    ScanConfig,
    aim_pose,
    choose_scan_pose,
    classify_pose,
    compose_camera_pose,
    critical_region_samples,
    group_related_poses,
    measure_pose,
    ring_positions,
    results_to_csv,
    stratified_indices,
)
from vln.carla.parking_entities import CameraPose, polygon_area, polygon_intersection_area  # noqa: E402
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_CENTER,
    BAY03_ID,
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_ID,
    BAY11_POLYGON,
)
from vln.carla.session import (  # noqa: E402
    cleanup_session,
    leftover_actors,
    settings_snapshot,
)
from vln.nav.binding_recovery import CRITICAL_OCCLUSION_EXCLUDE_RATIO  # noqa: E402

MAP_NAME = "UndergroundCarPark"
FLOOR_Z = 5.78
CAM_W, CAM_H = 1280, 720
SCAN_FOV = 110.0
FIXED_DT = 0.05
VEHICLE_BP = "vehicle.dodge.charger"
EGO_ROLE = "vln_ego_01e"
PARKED_ROLE = "vln_cap07a_parked_bay11"
SCAN_CAM_ROLE = "vln_geo01_scan_cam"

SPAWN = (-5.1, -9.9, 6.7, -75.0)
RECORDED_EGO = {
    "x": -5.0997,
    "y": -9.9013,
    "z": 5.7848,
    "yaw": -75.0001,
    "pitch": 0.2054,
    "roll": 0.0036,
}
RECORDED_CAR = {
    "actor_id": 18,
    "type_id": "vehicle.dodge.charger",
    "role_name": PARKED_ROLE,
    "center": (-9.4923, -16.14, 6.5476),
    "half_extents": (2.503, 0.9405, 0.7702),
    "z_min": 5.7684,
    "z_max": 7.3268,
}
REAL01_DIR = REPO_ROOT / "docs/evidence/vln-avp-post-04-01-real-01/run_01/target_binding"
HISTORICAL_VIEW_FILES = (
    "round_00_v_high.json",
    "round_01_v_high_oblique.json",
    "round_02_v1.json",
    "round_03_v_left.json",
    "round_04_v_left2.json",
    "recovery_00_v1_volume.json",
    "recovery_01_v_high_recovery.json",
    "recovery_02_left_volume.json",
)
HISTORICAL_LOCAL_MOUNTS = (
    ("v_high", (2.4, 0.0, 2.8), -25.0, -55.0, 100.0),
    ("v_high_oblique", (2.4, 2.0, 2.8), -25.0, -55.0, 100.0),
    ("v1", (2.4, 0.0, 1.6), -20.0, -55.0, 110.0),
    ("v_left", (1.0, 2.0, 2.0), -20.0, -60.0, 110.0),
    ("v_left2", (0.0, 3.0, 2.0), -15.0, -55.0, 100.0),
    ("v1_volume", (2.4, 0.0, 1.6), -20.0, -55.0, 110.0),
    ("v_high_recovery", (2.4, 1.0, 2.8), -22.0, -50.0, 110.0),
    ("left_volume", (1.0, 2.0, 2.0), -20.0, -60.0, 110.0),
)
EGO_ENVELOPE_X = (0.0, 0.6, 1.2, 1.8, 2.4)
EGO_ENVELOPE_Y = (0.0, 0.75, 1.5, 2.25, 3.0)
EGO_ENVELOPE_Z = (1.6, 2.0, 2.4, 2.8)

SCAN_CONFIG = ScanConfig(
    radii_m=(1.5, 3.0, 4.5, 6.0, 7.5, 9.0, 10.5, 12.0),
    azimuth_step_deg=15.0,
    heights_m=(1.0, 1.5, 2.0, 2.5, 3.0, 3.5),
    fov_deg=SCAN_FOV,
    width=CAM_W,
    height=CAM_H,
    static_screen_samples=96,
    static_full_samples=960,
    ray_clearance_m=0.30,
    static_hit_endpoint_tolerance_m=0.12,
)
REFINE_RADIUS_M = 0.5
REFINE_AZIMUTH_DEG = 5.0
REFINE_HEIGHT_M = 0.25
REFINE_SEED_COUNT = 10
REFINE_SEED_SEPARATION_M = 2.0
REFINE_MAX_POSITIONS = 300
FULL_STATIC_NEAR_BAND = 0.15
FULL_STATIC_MAX_POSITIONS = 40
FULL_STATIC_MAX_FEASIBLE = 400
RENDER_MAX_FEASIBLE = 3


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


class Trace:
    def __init__(self) -> None:
        self.started = time.time()
        self.events: list[dict] = []

    def add(self, event: str, **metadata: Any) -> dict:
        item = {
            "elapsed_s": round(time.time() - self.started, 4),
            "utc": _utc_now(),
            "event": event,
            "metadata": metadata,
        }
        self.events.append(item)
        return item


def log(message: str) -> None:
    print(f"[geo01 {datetime.now().strftime('%H:%M:%S')}] {message}", flush=True)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _git(*args: str) -> str:
    try:
        return subprocess.run(
            ["git", *args],
            cwd=REPO_ROOT,
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        ).stdout.strip()
    except Exception:
        return ""


def _actor_snapshot(world) -> list[dict]:
    result = []
    for actor in world.get_actors():
        result.append(
            {
                "id": int(actor.id),
                "type_id": str(actor.type_id),
                "role_name": str(actor.attributes.get("role_name", "")),
            }
        )
    return sorted(result, key=lambda item: item["id"])


def _transform_metadata(actor) -> dict:
    transform = actor.get_transform()
    return {
        "x": round(transform.location.x, 4),
        "y": round(transform.location.y, 4),
        "z": round(transform.location.z, 4),
        "yaw": round(transform.rotation.yaw, 4),
        "pitch": round(transform.rotation.pitch, 4),
        "roll": round(transform.rotation.roll, 4),
    }


def _poses_close(first: dict, second: dict, position_m: float = 0.02, angle_deg: float = 0.2) -> bool:
    for key in ("x", "y", "z"):
        if abs(first[key] - second[key]) > position_m:
            return False
    for key in ("yaw", "pitch", "roll"):
        if abs((first[key] - second[key] + 180.0) % 360.0 - 180.0) > angle_deg:
            return False
    return True


def _occluder_box(actor, bay_center: tuple[float, float]) -> OccluderBox:
    transform = actor.get_transform()
    bounding = actor.bounding_box
    center = transform.transform(bounding.location)
    return OccluderBox.from_pose(
        actor_id=int(actor.id),
        role_name=str(actor.attributes.get("role_name", "")),
        type_id=str(actor.type_id),
        center=(center.x, center.y, center.z),
        yaw_deg=float(transform.rotation.yaw),
        pitch_deg=float(transform.rotation.pitch),
        roll_deg=float(transform.rotation.roll),
        half_extents=(
            float(bounding.extent.x),
            float(bounding.extent.y),
            float(bounding.extent.z),
        ),
        distance_m=math.hypot(center.x - bay_center[0], center.y - bay_center[1]),
    )


def _point_inside_box(point: tuple[float, float, float], box: OccluderBox) -> bool:
    for axis, half in zip(box.axes, box.half_extents):
        offset = (
            (point[0] - box.center[0]) * axis[0]
            + (point[1] - box.center[1]) * axis[1]
            + (point[2] - box.center[2]) * axis[2]
        )
        if abs(offset) > half + 1e-6:
            return False
    return True


def _cast(world, start: tuple[float, float, float], end: tuple[float, float, float]):
    hits = world.cast_ray(carla.Location(*start), carla.Location(*end))
    return None if not hits else hits[0].location


def _as_tuple(location) -> tuple[float, float, float]:
    return (float(location.x), float(location.y), float(location.z))


class Scene:
    """Synchronous CARLA scene with this run's actors and exact cleanup."""

    def __init__(self, host: str, port: int, trace: Trace) -> None:
        self.client = carla.Client(host, port)
        self.client.set_timeout(120.0)
        self.world = self.client.get_world()
        if not self.world.get_map().name.endswith(MAP_NAME):
            raise RuntimeError(
                f"expected map ending with {MAP_NAME!r}; got "
                f"{self.world.get_map().name!r}"
            )
        self.trace = trace
        self.actors: list = []
        self.control_commands: list[dict] = []
        self.ego = None
        self.parked = None
        self.settings_before = settings_snapshot(self.world.get_settings())
        self.actors_before = _actor_snapshot(self.world)
        self.frame_before = int(self.world.get_snapshot().frame)
        self.server_version = self.client.get_server_version()

    def start(self) -> None:
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = FIXED_DT
        settings.no_rendering_mode = False
        self.world.apply_settings(settings)
        self.trace.add("settings_applied", **settings_snapshot(self.world.get_settings()))
        self.ego = self._spawn_ego()
        self.parked = self._spawn_parked()
        self.tick(40)
        self.ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
        self.trace.add("ego_control", control="brake=1.0", purpose="hold stationary")
        self.control_commands.append(
            {
                "frame": int(self.world.get_snapshot().frame),
                "control": {"throttle": 0.0, "brake": 1.0, "steer": 0.0},
                "purpose": "hold stationary; no vehicle motion requested",
            }
        )
        self.tick(10)

    def _spawn_ego(self):
        blueprint = self.world.get_blueprint_library().find(VEHICLE_BP)
        blueprint.set_attribute("role_name", EGO_ROLE)
        actor = self.world.try_spawn_actor(
            blueprint,
            carla.Transform(
                carla.Location(SPAWN[0], SPAWN[1], SPAWN[2]),
                carla.Rotation(yaw=SPAWN[3]),
            ),
        )
        if actor is None:
            raise RuntimeError(f"ego spawn failed at W6 {SPAWN}")
        self.actors.append(actor)
        self.trace.add("ego_spawned", actor_id=int(actor.id), spawn=list(SPAWN))
        return actor

    def _spawn_parked(self):
        blueprint = self.world.get_blueprint_library().find(VEHICLE_BP)
        blueprint.set_attribute("role_name", PARKED_ROLE)
        if blueprint.has_attribute("color"):
            blueprint.set_attribute("color", "235,235,235")
        errors = []
        for offset_x in (0.0, 2.0, -2.0, 1.0, -1.0):
            for z in (6.7, 6.3, 6.0):
                actor = self.world.try_spawn_actor(
                    blueprint,
                    carla.Transform(
                        carla.Location(
                            x=BAY11_CENTER[0] + offset_x, y=BAY11_CENTER[1], z=z
                        ),
                        carla.Rotation(yaw=180.0),
                    ),
                )
                if actor is not None:
                    self.actors.append(actor)
                    self.tick(10)
                    self.trace.add(
                        "parked_vehicle_spawned",
                        actor_id=int(actor.id),
                        offset_x=offset_x,
                        spawn_z=z,
                    )
                    return actor
                errors.append((offset_x, z))
        raise RuntimeError(f"could not spawn the bay11 charger; tried {errors}")

    def tick(self, count: int = 1) -> None:
        for _ in range(count):
            self.world.tick()
        self.trace.add("tick", count=count, frame=int(self.world.get_snapshot().frame))

    def close(self) -> dict:
        try:
            result = cleanup_session(self.world, self.actors, self.settings_before)
        except Exception as error:  # cleanup must still report
            result = {
                "destroy_errors": [f"{type(error).__name__}: {error}"],
                "leftover_vln_actors": len(leftover_actors(self.world)),
                "settings_after": settings_snapshot(self.world.get_settings()),
                "settings_restored": False,
            }
        result["actors_after"] = _actor_snapshot(self.world)
        result["actors_before_count"] = len(self.actors_before)
        result["actors_after_count"] = len(result["actors_after"])
        self.trace.add("cleanup", **{k: v for k, v in result.items() if k != "actors_after"})
        return result


def _verify_scene(scene: Scene, car_box: OccluderBox) -> dict:
    ego_transform = _transform_metadata(scene.ego)
    errors = []
    for key in ("x", "y", "z"):
        if abs(ego_transform[key] - RECORDED_EGO[key]) > 0.05:
            errors.append(f"ego {key} {ego_transform[key]} vs {RECORDED_EGO[key]}")
    if abs((ego_transform["yaw"] - RECORDED_EGO["yaw"] + 180.0) % 360.0 - 180.0) > 0.5:
        errors.append("ego yaw differs")
    for key in ("pitch", "roll"):
        if abs(ego_transform[key] - RECORDED_EGO[key]) > 0.5:
            errors.append(f"ego {key} differs")
    car_distance = math.dist(car_box.center, RECORDED_CAR["center"])
    if car_distance > 0.05:
        errors.append(
            f"parked car center {tuple(round(v, 4) for v in car_box.center)} differs "
            f"by {car_distance:.4f} m"
        )
    for measured, recorded in zip(car_box.half_extents, RECORDED_CAR["half_extents"]):
        if abs(measured - recorded) > 0.02:
            errors.append("parked car half extents differ")
            break
    if abs(car_box.z_min - RECORDED_CAR["z_min"]) > 0.05:
        errors.append("parked car z_min differs")
    if abs(car_box.z_max - RECORDED_CAR["z_max"]) > 0.05:
        errors.append("parked car z_max differs")
    return {
        "ego_measured": ego_transform,
        "ego_recorded": RECORDED_EGO,
        "ego_matches_recorded": not any(error.startswith("ego") for error in errors),
        "parked_measured": car_box.to_metadata(),
        "parked_recorded": RECORDED_CAR,
        "parked_center_distance_m": round(car_distance, 5),
        "parked_matches_recorded": not any(
            error.startswith("parked") for error in errors
        ),
        "errors": errors,
        "reproduced": not errors,
    }


def _historical_records() -> list[dict]:
    records = []
    for filename in HISTORICAL_VIEW_FILES:
        path = REAL01_DIR / filename
        payload = json.loads(path.read_text(encoding="utf-8"))
        camera = payload.get("camera") or {}
        world = camera.get("world_transform") or {}
        occlusion = payload.get("occlusion") or (
            (payload.get("candidate_quality") or {}).get("bay03", {}).get("occlusion")
            or {}
        )
        records.append(
            {
                "name": filename.replace(".json", ""),
                "file": str(path.relative_to(REPO_ROOT)),
                "pose": {
                    "x": float(world["x"]),
                    "y": float(world["y"]),
                    "z": float(world["z"]),
                    "yaw_deg": float(world["yaw"]),
                    "pitch_deg": float(world["pitch"]),
                    "roll_deg": float(world["roll"]),
                },
                "fov_deg": float(camera.get("fov", 0.0)),
                "width": int(camera.get("width", CAM_W)),
                "height": int(camera.get("height", CAM_H)),
                "recorded_critical_occluded_ratio": occlusion.get(
                    "critical_occluded_ratio"
                ),
                "recorded_surface_occluded_ratio": occlusion.get(
                    "surface_occluded_ratio"
                ),
                "recorded_boundary_occluded_ratio": occlusion.get(
                    "boundary_occluded_ratio"
                ),
                "raw_png": camera.get("raw_png"),
                "image_frame": camera.get("image_frame"),
            }
        )
    return records


def _replay_historical(records: list[dict], car_box: OccluderBox) -> list[dict]:
    results = []
    for record in records:
        pose = CameraPose(
            record["pose"]["x"],
            record["pose"]["y"],
            record["pose"]["z"],
            record["pose"]["yaw_deg"],
            record["pose"]["pitch_deg"],
            record["pose"]["roll_deg"],
        )
        local = assess_local_occlusion(
            camera_pose=pose,
            polygon=BAY03_POLYGON,
            floor_z=FLOOR_Z,
            fov_deg=record["fov_deg"],
            width=record["width"],
            height=record["height"],
            occluders=(car_box,),
        )
        recomputed = local.critical_occluded_ratio
        recorded = record["recorded_critical_occluded_ratio"]
        results.append(
            {
                **record,
                "recomputed_critical_occluded_ratio": round(recomputed, 6),
                "critical_delta": (
                    None if recorded is None else round(recomputed - recorded, 6)
                ),
                "recomputed_surface_occluded_ratio": round(
                    local.surface_occluded_ratio, 6
                ),
                "recomputed_boundary_occluded_ratio": round(
                    local.boundary_occluded_ratio, 6
                ),
                "recomputed_upper_occluded_ratio": round(
                    local.upper_occluded_ratio, 6
                ),
                "critical_in_frame": local.regions["critical"].in_frame_count,
                "critical_samples": local.regions["critical"].sample_count,
                "occluder_hits": dict(local.regions["critical"].occluder_hits),
            }
        )
    deltas = [
        abs(item["critical_delta"])
        for item in results
        if item["critical_delta"] is not None
    ]
    for item in results:
        if item["critical_delta"] is not None and abs(item["critical_delta"]) > 0.01:
            item["note"] = "replay differs from recorded ratio by more than 0.01"
    return results


def _floor_ceiling(
    world, x: float, y: float, cache: dict[tuple[float, float], dict]
) -> dict:
    key = (round(x, 2), round(y, 2))
    if key in cache:
        return cache[key]
    down = _cast(world, (x, y, 6.6), (x, y, 5.3))
    up = _cast(world, (x, y, 6.05), (x, y, 10.2))
    result = {
        "floor_z": None if down is None else round(float(down.z), 4),
        "ceiling_z": None if up is None else round(float(up.z), 4),
    }
    cache[key] = result
    return result


def _clearance(world, position: tuple[float, float, float], distance: float) -> dict:
    hits = []
    inside = False
    for angle in range(0, 360, 45):
        radians = math.radians(angle)
        end = (
            position[0] + distance * math.cos(radians),
            position[1] + distance * math.sin(radians),
            position[2],
        )
        hit = _cast(world, position, end)
        if hit is not None:
            location = _as_tuple(hit)
            if math.dist(location, position) < 0.02:
                inside = True
            hits.append(
                {
                    "angle_deg": angle,
                    "hit": [round(value, 3) for value in location],
                }
            )
    return {
        "inside_static_collision_proxy": inside,
        "collision": bool(hits),
        "hits": hits,
    }


def _ray_static_measure(
    *,
    world,
    position: tuple[float, float, float],
    pose: CameraPose,
    critical_samples: tuple[tuple[float, float, float], ...],
    in_frame_indices: Sequence[int],
    sample_indices: Sequence[int],
    car_box: OccluderBox,
    ego_box: Optional[OccluderBox],
    ego_distance_m: float,
    config: ScanConfig,
) -> dict:
    static: dict[int, bool] = {}
    points: list[tuple[float, float, float]] = []
    inside_proxy = False
    dynamic_points = 0
    self_ignored = 0
    for index in sample_indices:
        sample = critical_samples[index]
        hit = _cast(world, position, sample)
        if hit is None:
            static[index] = False
            continue
        location = _as_tuple(hit)
        if math.dist(location, position) < 0.02:
            inside_proxy = True
            break
        if math.dist(location, sample) <= config.static_hit_endpoint_tolerance_m:
            static[index] = False
            continue
        if _point_inside_box(location, car_box):
            static[index] = False
            dynamic_points += 1
            continue
        if (
            ego_box is not None
            and ego_distance_m <= 3.5
            and _point_inside_box(location, ego_box)
        ) or math.dist(location, position) <= 0.5:
            static[index] = False
            self_ignored += 1
            continue
        static[index] = True
        if len(points) < 12:
            points.append(location)
    if inside_proxy:
        return {
            "available": False,
            "reason": "camera inside static collision proxy",
            "hits": {},
            "points": [],
        }
    return {
        "available": True,
        "hits": static,
        "points": points,
        "ray_dynamic_hits": dynamic_points,
        "ray_self_ignored": self_ignored,
    }


def _in_frame_indices(
    pose: CameraPose,
    samples: tuple[tuple[float, float, float], ...],
    config: ScanConfig,
) -> list[int]:
    from vln.carla.observability_scan import project_points

    projected = project_points(
        pose, samples, fov_deg=config.fov_deg, width=config.width, height=config.height
    )
    return [
        index
        for index, point in enumerate(projected)
        if point is not None
        and 0.0 <= point[0] < config.width
        and 0.0 <= point[1] < config.height
    ]


def _measure_position(
    *,
    world,
    record: dict,
    ego_pose: CameraPose,
    critical_samples: tuple[tuple[float, float, float], ...],
    car_box: OccluderBox,
    ego_box: Optional[OccluderBox],
    config: ScanConfig,
    floor_cache: dict,
    apply_collision: bool,
    static_mode: str,
) -> dict:
    """Measure one candidate position with one camera orientation."""

    position = record["position"]
    floor_key = _floor_ceiling(world, position[0], position[1], floor_cache)
    record["floor_z"] = floor_key["floor_z"]
    record["ceiling_z"] = floor_key["ceiling_z"]
    record["static_geometry"] = {"floor_z": floor_key["floor_z"], "ceiling_z": floor_key["ceiling_z"]}

    if floor_key["floor_z"] is None:
        record["classification"] = CLASS_INVALID_CAMERA_POSE
        record["reasons"] = ["no_garage_floor_below_candidate"]
        record["pose"] = dict(zip(("x", "y", "z", "yaw_deg", "pitch_deg", "roll_deg"), position + (0.0, 0.0, 0.0)))
        return record

    measured_floor = float(floor_key["floor_z"])
    height = position[2] - measured_floor
    ceiling = floor_key["ceiling_z"]
    ceiling_clearance = None if ceiling is None else float(ceiling) - position[2]
    record["height_above_measured_floor_m"] = round(height, 4)
    record["ceiling_clearance_m"] = (
        None if ceiling_clearance is None else round(ceiling_clearance, 4)
    )
    if height < 1.0 - 1e-6 or height > 3.5 + 1e-6:
        record["classification"] = CLASS_INVALID_CAMERA_POSE
        record["reasons"] = ["height_outside_declared_scan_range"]
        record["pose"] = dict(zip(("x", "y", "z", "yaw_deg", "pitch_deg", "roll_deg"), position + (0.0, 0.0, 0.0)))
        return record
    if ceiling is not None and position[2] > float(ceiling) + 0.10:
        record["classification"] = CLASS_INVALID_CAMERA_POSE
        record["reasons"] = ["camera_above_measured_ceiling"]
        record["pose"] = dict(zip(("x", "y", "z", "yaw_deg", "pitch_deg", "roll_deg"), position + (0.0, 0.0, 0.0)))
        return record

    aim = (BAY03_CENTER[0], BAY03_CENTER[1], measured_floor + config.aim_height_m)
    pose, selection = choose_scan_pose(
        position=position,
        aim_point=aim,
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        critical_samples=critical_samples,
        occluders=(car_box,),
        config=config,
    )
    record["orientation_selection"] = selection
    if pose is None:
        record["classification"] = CLASS_OUT_OF_FOV
        record["reasons"] = ["no_orientation_frames_all_bay_corners"]
        record["pose"] = dict(zip(("x", "y", "z", "yaw_deg", "pitch_deg", "roll_deg"), position + (0.0, 0.0, 0.0)))
        return record
    record["pose"] = {
        "x": round(pose.x, 4),
        "y": round(pose.y, 4),
        "z": round(pose.z, 4),
        "yaw_deg": round(pose.yaw_deg, 4),
        "pitch_deg": round(pose.pitch_deg, 4),
        "roll_deg": round(pose.roll_deg, 4),
    }
    in_frame = _in_frame_indices(pose, critical_samples, config)
    base = measure_pose(
        pose=pose,
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        critical_samples=critical_samples,
        occluders=(car_box,),
        config=config,
    )
    if not base.all_corners_in_frame or base.critical_in_frame == 0:
        record["metrics"] = base.to_metadata()
        record["classification"] = CLASS_OUT_OF_FOV
        record["reasons"] = ["bay_corners_or_critical_region_out_of_frame"]
        return record

    if base.dynamic_occluded_ratio >= CRITICAL_OCCLUSION_EXCLUDE_RATIO:
        # Static geometry can only add occlusion; the dynamic result is final.
        record["static_geometry"].update(
            {
                "camera_collision": None,
                "static_measurement": "skipped_dynamic_already_excluded",
            }
        )
        metrics = base.to_metadata()
        metrics["notes"] = list(metrics.get("notes") or ()) + [
            "dynamic occlusion alone exceeds the production exclusion ratio; "
            "static geometry was not measured for this pose"
        ]
        record["metrics"] = metrics
        record["classification"] = CLASS_GEOMETRICALLY_OCCLUDED
        record["reasons"] = ["dynamic_car_occlusion_above_production_gate"]
        return record

    if apply_collision:
        clearance = _clearance(world, position, config.ray_clearance_m)
        record["static_geometry"]["camera_collision"] = clearance["collision"]
        record["static_geometry"]["clearance"] = clearance
        if clearance["collision"] or clearance["inside_static_collision_proxy"]:
            record["classification"] = CLASS_CAMERA_COLLISION
            record["reasons"] = [
                "camera_inside_static_collision_proxy"
                if clearance["inside_static_collision_proxy"]
                else "horizontal_collision_within_clearance"
            ]
            record["metrics"] = base.to_metadata()
            return record
    else:
        record["static_geometry"]["camera_collision"] = None

    if static_mode == "none":
        record["metrics"] = base.to_metadata()
        record["classification"] = CLASS_UNKNOWN
        record["reasons"] = ["static_geometry_not_measured"]
        return record

    screen_indices = stratified_indices(in_frame, config.static_screen_samples)
    if static_mode == STATIC_FULL:
        sample_indices = tuple(in_frame)
        measurement = STATIC_FULL
    else:
        sample_indices = tuple(screen_indices)
        measurement = STATIC_SCREEN
    rays = _ray_static_measure(
        world=world,
        position=position,
        pose=pose,
        critical_samples=critical_samples,
        in_frame_indices=in_frame,
        sample_indices=sample_indices,
        car_box=car_box,
        ego_box=ego_box,
        ego_distance_m=math.hypot(position[0] - ego_pose.x, position[1] - ego_pose.y),
        config=config,
    )
    record["static_geometry"].update(
        {
            "static_measurement": measurement,
            "static_rays": len(sample_indices),
            "static_ray_dynamic_hits": rays.get("ray_dynamic_hits", 0),
            "static_ray_self_ignored": rays.get("ray_self_ignored", 0),
            "static_hit_points": [
                [round(value, 3) for value in point] for point in rays.get("points", [])
            ],
        }
    )
    if not rays["available"]:
        record["metrics"] = base.to_metadata()
        record["classification"] = CLASS_UNKNOWN
        record["reasons"] = [rays["reason"]]
        return record
    metrics = measure_pose(
        pose=pose,
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        critical_samples=critical_samples,
        occluders=(car_box,),
        config=config,
        static_hits=rays["hits"],
        static_measurement=measurement,
    )
    intrusion = polygon_intersection_area(BAY03_POLYGON, car_box.footprint) / max(
        polygon_area(BAY03_POLYGON), 1e-9
    )
    classification, reasons = classify_pose(
        metrics, intrusion_3d_ratio=intrusion
    )
    record["intrusion_3d_ratio"] = round(intrusion, 6)
    record["metrics"] = metrics.to_metadata()
    record["classification"] = classification
    record["reasons"] = list(reasons)
    return record


def _position_record(
    *,
    index: int,
    stratum: str,
    position: tuple[float, float, float],
    ego_pose: CameraPose,
    radius: Optional[float] = None,
    azimuth: Optional[float] = None,
    height_above_floor: Optional[float] = None,
    local_offset: Optional[tuple[float, float, float]] = None,
) -> dict:
    distance = math.hypot(position[0] - BAY03_CENTER[0], position[1] - BAY03_CENTER[1])
    dx = position[0] - ego_pose.x
    dy = position[1] - ego_pose.y
    yaw = math.radians(ego_pose.yaw_deg)
    forward = (math.cos(yaw), math.sin(yaw))
    right = (-math.sin(yaw), math.cos(yaw))
    local_forward = dx * forward[0] + dy * forward[1]
    local_right = dx * right[0] + dy * right[1]
    within = (
        0.0 <= local_forward <= 2.4 + 1e-6
        and 0.0 <= local_right <= 3.0 + 1e-6
        and 1.6 <= (position[2] - ego_pose.z) <= 2.8 + 1e-6
    )
    return {
        "index": index,
        "stratum": stratum,
        "position": tuple(round(value, 4) for value in position),
        "radius_m": None if radius is None else round(radius, 4),
        "azimuth_deg": None if azimuth is None else round(azimuth, 4),
        "height_above_floor_m": (
            None if height_above_floor is None else round(height_above_floor, 4)
        ),
        "local_offset": local_offset,
        "distance_to_bay_center_m": round(distance, 4),
        "horizontal_distance_to_ego_m": round(math.hypot(dx, dy), 4),
        "local_forward_m": round(local_forward, 4),
        "local_right_m": round(local_right, 4),
        "within_historical_mount_envelope": bool(within),
        "inside_bay03": _point_in_polygon(BAY03_POLYGON, position[0], position[1]),
        "inside_bay11": _point_in_polygon(BAY11_POLYGON, position[0], position[1]),
    }


def _point_in_polygon(
    polygon: Sequence[tuple[float, float]], x: float, y: float
) -> bool:
    inside = False
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        if (y0 > y) != (y1 > y):
            cross_x = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
            if x < cross_x:
                inside = not inside
    return inside


def _measure_positions(
    *,
    scene: Scene,
    records: list[dict],
    ego_pose: CameraPose,
    critical_samples,
    car_box: OccluderBox,
    ego_box: OccluderBox,
    config: ScanConfig,
    floor_cache: dict,
    apply_collision: bool,
    static_mode: str,
    phase: str,
) -> list[dict]:
    measured = []
    for index, record in enumerate(records):
        position = record["position"]
        if record["inside_bay03"] or record["inside_bay11"]:
            record["classification"] = CLASS_INVALID_CAMERA_POSE
            record["reasons"] = [
                "camera_inside_bay03_polygon"
                if record["inside_bay03"]
                else "camera_inside_bay11_polygon"
            ]
            record["pose"] = dict(
                zip(("x", "y", "z", "yaw_deg", "pitch_deg", "roll_deg"), position + (0.0, 0.0, 0.0))
            )
            measured.append(record)
            continue
        _measure_position(
            world=scene.world,
            record=record,
            ego_pose=ego_pose,
            critical_samples=critical_samples,
            car_box=car_box,
            ego_box=ego_box,
            config=config,
            floor_cache=floor_cache,
            apply_collision=apply_collision,
            static_mode=static_mode,
        )
        measured.append(record)
        if index % 25 == 0:
            log(
                f"{phase}: {index + 1}/{len(records)} positions; "
                f"last={record.get('classification')}"
            )
    return measured


def _provisional_feasible(record: dict) -> bool:
    if record.get("classification") != CLASS_GEOMETRICALLY_FEASIBLE:
        return False
    metrics = record.get("metrics") or {}
    ratio = metrics.get("combined_occluded_ratio")
    return ratio is not None and ratio < CRITICAL_OCCLUSION_EXCLUDE_RATIO


def _refine_records(
    *,
    seeds: list[dict],
    existing_positions: set[tuple[float, float, float]],
    config: ScanConfig,
) -> list[dict]:
    records = []
    index = 0
    for seed in seeds:
        radius = seed.get("radius_m")
        azimuth = seed.get("azimuth_deg")
        height = seed.get("height_above_floor_m")
        if radius is None or azimuth is None or height is None:
            continue
        for d_radius in (-REFINE_RADIUS_M, 0.0, REFINE_RADIUS_M):
            for d_azimuth in (-REFINE_AZIMUTH_DEG, 0.0, REFINE_AZIMUTH_DEG):
                for d_height in (-REFINE_HEIGHT_M, 0.0, REFINE_HEIGHT_M):
                    new_radius = radius + d_radius
                    new_azimuth = (azimuth + d_azimuth) % 360.0
                    new_height = height + d_height
                    if new_radius < 1.5 - 1e-9 or new_radius > 12.0 + 1e-9:
                        continue
                    if new_height < 1.0 - 1e-9 or new_height > 3.5 + 1e-9:
                        continue
                    radians = math.radians(new_azimuth)
                    position = (
                        BAY03_CENTER[0] + new_radius * math.cos(radians),
                        BAY03_CENTER[1] + new_radius * math.sin(radians),
                        FLOOR_Z + new_height,
                    )
                    key = tuple(round(value, 4) for value in position)
                    if key in existing_positions:
                        continue
                    existing_positions.add(key)
                    records.append(
                        {
                            "index": index,
                            "stratum": "ring_refined",
                            "position": key,
                            "radius_m": round(new_radius, 4),
                            "azimuth_deg": round(new_azimuth, 4),
                            "height_above_floor_m": round(new_height, 4),
                            "local_offset": None,
                            "distance_to_bay_center_m": round(new_radius, 4),
                        }
                    )
                    index += 1
                    if len(records) >= REFINE_MAX_POSITIONS:
                        return records
    return records


def _camera_azimuth_sector(record: dict) -> int:
    position = record["position"]
    azimuth = math.degrees(
        math.atan2(position[1] - BAY03_CENTER[1], position[0] - BAY03_CENTER[0])
    ) % 360.0
    return int(azimuth // 45.0) * 45


def _best_by_sector(records: list[dict]) -> dict:
    best: dict[int, dict] = {}
    for record in records:
        sector = _camera_azimuth_sector(record)
        current = best.get(sector)
        key = (
            (record.get("metrics") or {}).get("combined_occluded_ratio", 1.0),
            -(record.get("metrics") or {}).get("projected_critical_area_px2", 0.0),
        )
        if current is None or key < current["key"]:
            best[sector] = {
                "key": key,
                "sector": sector,
                "record": {
                    "index": record["index"],
                    "stratum": record["stratum"],
                    "pose": record.get("pose"),
                    "radius_m": record.get("radius_m"),
                    "azimuth_deg": record.get("azimuth_deg"),
                    "height_above_floor_m": record.get("height_above_floor_m"),
                    "distance_to_bay_center_m": record.get("distance_to_bay_center_m"),
                    "horizontal_distance_to_ego_m": record.get(
                        "horizontal_distance_to_ego_m"
                    ),
                    "metrics": record.get("metrics"),
                },
            }
    return {str(sector): item["record"] for sector, item in sorted(best.items())}


def _reason_counts(records: list[dict], classification: Optional[str] = None) -> dict:
    counts: dict[str, int] = {}
    for record in records:
        if classification is not None and record.get("classification") != classification:
            continue
        for reason in record.get("reasons") or ():
            counts[reason] = counts.get(reason, 0) + 1
    return dict(sorted(counts.items(), key=lambda item: (-item[1], item[0])))


def _spatial_families(records: list[dict]) -> list[dict]:
    """Coarse camera-azimuth/distance families for the confirmed feasible set."""

    families: dict[tuple[int, int], dict] = {}
    for record in records:
        position = record["position"]
        azimuth = math.degrees(
            math.atan2(position[1] - BAY03_CENTER[1], position[0] - BAY03_CENTER[0])
        ) % 360.0
        sector = int(azimuth // 45.0) * 45
        distance = math.hypot(
            position[0] - BAY03_CENTER[0], position[1] - BAY03_CENTER[1]
        )
        distance_bin = int(distance // 2.0) * 2
        key = (sector, distance_bin)
        item = families.setdefault(
            key,
            {
                "camera_azimuth_sector_deg": sector,
                "distance_bin_m": [distance_bin, distance_bin + 2],
                "count": 0,
                "height_min_m": None,
                "height_max_m": None,
                "x_range": [None, None],
                "y_range": [None, None],
            },
        )
        item["count"] += 1
        height = position[2] - FLOOR_Z
        zmin = item["height_min_m"]
        zmax = item["height_max_m"]
        item["height_min_m"] = height if zmin is None else min(zmin, height)
        item["height_max_m"] = height if zmax is None else max(zmax, height)
        for axis, index in (("x_range", 0), ("y_range", 1)):
            low, high = item[axis]
            value = position[index]
            item[axis] = [
                value if low is None else min(low, value),
                value if high is None else max(high, value),
            ]
    result = list(families.values())
    for item in result:
        item["height_min_m"] = round(item["height_min_m"], 3)
        item["height_max_m"] = round(item["height_max_m"], 3)
        item["x_range"] = [round(value, 3) for value in item["x_range"]]
        item["y_range"] = [round(value, 3) for value in item["y_range"]]
    return sorted(result, key=lambda item: (item["camera_azimuth_sector_deg"], item["distance_bin_m"]))


def _confirmed_stats(records: list[dict]) -> dict:
    if not records:
        return {"count": 0}
    metrics = [record.get("metrics") or {} for record in records]
    sectors: dict[int, int] = {}
    for record in records:
        sector = _camera_azimuth_sector(record)
        sectors[sector] = sectors.get(sector, 0) + 1
    combined = sorted(item.get("combined_occluded_ratio", 0.0) for item in metrics)
    static = sorted(item.get("static_occluded_ratio", 0.0) for item in metrics)
    def _median(values):
        return values[len(values) // 2] if values else None
    return {
        "count": len(records),
        "by_stratum": {
            stratum: sum(1 for record in records if record.get("stratum") == stratum)
            for stratum in sorted({record.get("stratum") for record in records})
        },
        "within_historical_mount_envelope": sum(
            1 for record in records if record.get("within_historical_mount_envelope")
        ),
        "horizontal_distance_to_ego_min_m": round(
            min(record["horizontal_distance_to_ego_m"] for record in records), 4
        ),
        "horizontal_distance_to_ego_max_m": round(
            max(record["horizontal_distance_to_ego_m"] for record in records), 4
        ),
        "distance_to_bay_center_min_m": round(
            min(record["distance_to_bay_center_m"] for record in records), 4
        ),
        "distance_to_bay_center_max_m": round(
            max(record["distance_to_bay_center_m"] for record in records), 4
        ),
        "height_above_floor_min_m": round(
            min(record["height_above_floor_m"] for record in records), 4
        ),
        "height_above_floor_max_m": round(
            max(record["height_above_floor_m"] for record in records), 4
        ),
        "camera_azimuth_sector_counts": {
            str(key): value for key, value in sorted(sectors.items())
        },
        "combined_occluded_ratio_min": combined[0],
        "combined_occluded_ratio_median": _median(combined),
        "combined_occluded_ratio_max": combined[-1],
        "static_occluded_ratio_max": static[-1],
        "note": (
            "All confirmed records use the full 960-sample static ray measurement; "
            "dynamic occlusion uses all 960 in-frame critical samples."
        ),
    }


def _candidate_summary(records: list[dict], name: str) -> dict:
    counts = {item: 0 for item in CLASSIFICATIONS}
    for record in records:
        classification = record.get("classification") or CLASS_UNKNOWN
        counts[classification] = counts.get(classification, 0) + 1
    feasible = [record for record in records if record.get("classification") == CLASS_GEOMETRICALLY_FEASIBLE]
    feasible.sort(
        key=lambda item: (
            (item.get("metrics") or {}).get("combined_occluded_ratio", 1.0),
            -(item.get("metrics") or {}).get("projected_critical_area_px2", 0.0),
        )
    )
    return {
        "name": name,
        "candidate_count": len(records),
        "classification_counts": counts,
        "reason_counts": _reason_counts(records),
        "feasible_count": len(feasible),
        "feasible": [
            {
                "index": item["index"],
                "stratum": item["stratum"],
                "pose": item.get("pose"),
                "radius_m": item.get("radius_m"),
                "azimuth_deg": item.get("azimuth_deg"),
                "height_above_floor_m": item.get("height_above_floor_m"),
                "distance_to_bay_center_m": item.get("distance_to_bay_center_m"),
                "horizontal_distance_to_ego_m": item.get("horizontal_distance_to_ego_m"),
                "within_historical_mount_envelope": item.get(
                    "within_historical_mount_envelope"
                ),
                "metrics": item.get("metrics"),
            }
            for item in feasible[:30]
        ],
    }


def _render_pose(
    scene: Scene,
    *,
    pose: CameraPose,
    name: str,
    output_dir: Path,
    trace: Trace,
) -> dict:
    blueprint = scene.world.get_blueprint_library().find("sensor.camera.rgb")
    blueprint.set_attribute("image_size_x", str(CAM_W))
    blueprint.set_attribute("image_size_y", str(CAM_H))
    blueprint.set_attribute("fov", str(SCAN_FOV))
    blueprint.set_attribute("sensor_tick", "0.0")
    blueprint.set_attribute("role_name", SCAN_CAM_ROLE)
    transform = carla.Transform(
        carla.Location(pose.x, pose.y, pose.z),
        carla.Rotation(pitch=pose.pitch_deg, yaw=pose.yaw_deg, roll=pose.roll_deg),
    )
    camera = scene.world.spawn_actor(blueprint, transform)
    latest: dict[str, Any] = {"image": None, "error": None}

    def on_image(image):
        latest["image"] = image

    camera.listen(on_image)
    try:
        scene.tick(5)
        image = None
        for _ in range(60):
            snapshot = scene.world.get_snapshot()
            candidate = latest["image"]
            if candidate is not None and 0 <= snapshot.frame - candidate.frame <= 2:
                image = candidate
                break
            scene.tick()
        if image is None:
            raise RuntimeError("render produced no fresh frame")
        frame = CameraFrame.from_bgra(
            frame_id=int(image.frame),
            timestamp=float(image.timestamp),
            width=int(image.width),
            height=int(image.height),
            raw_bgra=bytes(image.raw_data),
        )
        path = output_dir / f"{name}_f{image.frame}.png"
        write_rgb_png(str(path), frame.rgb, frame.width, frame.height)
        actual = camera.get_transform()
        trace.add(
            "render",
            name=name,
            frame=int(image.frame),
            camera_actor_id=int(camera.id),
            path=str(path.relative_to(REPO_ROOT)),
            requested_pose={
                "x": pose.x,
                "y": pose.y,
                "z": pose.z,
                "yaw_deg": pose.yaw_deg,
                "pitch_deg": pose.pitch_deg,
                "roll_deg": pose.roll_deg,
            },
            actual_pose=_transform_metadata(camera),
            png_sha256=_sha256(path),
        )
        return {
            "name": name,
            "path": str(path.relative_to(REPO_ROOT)),
            "frame": int(image.frame),
            "camera_actor_id": int(camera.id),
            "requested_pose": {
                "x": round(pose.x, 4),
                "y": round(pose.y, 4),
                "z": round(pose.z, 4),
                "yaw_deg": round(pose.yaw_deg, 4),
                "pitch_deg": round(pose.pitch_deg, 4),
                "roll_deg": round(pose.roll_deg, 4),
            },
            "actual_pose": _transform_metadata(camera),
            "png_sha256": _sha256(path),
            "width": frame.width,
            "height": frame.height,
            "fov_deg": SCAN_FOV,
        }
    finally:
        try:
            camera.stop()
        except Exception:
            pass
        try:
            if camera.is_alive:
                camera.destroy()
        except Exception:
            pass
        scene.tick(3)


def _safety_self_check() -> dict:
    """AST check that this script imports no model or Kernel client path."""

    import ast

    source = Path(__file__).resolve().read_text(encoding="utf-8")
    tree = ast.parse(source)
    imports: list[str] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imports.extend(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imports.append(node.module)
    forbidden_import_prefixes = (
        "vln.client",
        "vln.vlm",
        "requests",
        "urllib",
        "http",
        "aiohttp",
        "socket",
        "vln.carla.kernel_bridge",
        "vln.ipc",
    )
    forbidden_imports = sorted(
        {
            name
            for name in imports
            if any(name == prefix or name.startswith(prefix + ".") for prefix in forbidden_import_prefixes)
        }
    )
    calls = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            function = node.func
            if isinstance(function, ast.Name):
                calls.append(function.id)
            elif isinstance(function, ast.Attribute):
                calls.append(function.attr)
    forbidden_calls = sorted(
        {name for name in calls if name in ("HostClient", "ZDTaichuServerBackend", "parking_move")}
    )
    return {
        "imports": sorted(set(imports)),
        "forbidden_imports": forbidden_imports,
        "forbidden_calls": forbidden_calls,
        "model_or_kernel_code_path_present": bool(forbidden_imports or forbidden_calls),
        "note": (
            "AST inspection of this script: only CARLA and pure geometry modules "
            "are imported; no model endpoint, HTTP client or Kernel host is "
            "constructed."
        ),
    }


def _process_snapshot() -> list[dict]:
    try:
        output = subprocess.run(
            ["ps", "-eo", "pid,lstart,cmd"],
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        ).stdout
    except Exception as error:
        return [{"error": f"{type(error).__name__}: {error}"}]
    result = []
    for line in output.splitlines():
        if "server.py" in line and "python" in line:
            result.append({"line": line.strip()})
        elif "CarlaUnreal" in line:
            result.append({"line": line.strip()})
    return result


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False, sort_keys=False) + "\n",
        encoding="utf-8",
    )


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--output",
        default=str(REPO_ROOT / "docs/evidence/post-04-01-geo-01"),
    )
    parser.add_argument("--skip-render", action="store_true")
    args = parser.parse_args(argv)

    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    images_dir = output / "camera_images"
    images_dir.mkdir(exist_ok=True)
    trace = Trace()
    result: dict[str, Any] = {
        "task": "M1-VLN-AVP-POST-04-01-GEO-01",
        "schema": SCAN_SCHEMA,
        "method": SCAN_METHOD,
        "combined_occlusion_method": COMBINED_OCCLUSION_METHOD,
        "started_utc": _utc_now(),
        "model_calls": 0,
        "prompts_sent": 0,
        "kernel_motion_authorizations": 0,
        "parking_move_requests": 0,
        "vehicle_control_commands": [],
        "status": "RUNNING",
    }
    scene: Optional[Scene] = None
    exit_code = 0
    try:
        environment = {
            "started_utc": result["started_utc"],
            "git_branch": _git("branch", "--show-current"),
            "git_head": _git("rev-parse", "HEAD"),
            "git_status_short": _git("status", "--short").splitlines(),
            "python": sys.version,
            "script": str(Path(__file__).resolve().relative_to(REPO_ROOT)),
            "script_sha256": _sha256(Path(__file__).resolve()),
            "output_dir": str(output),
            "scan_config": SCAN_CONFIG.to_metadata(),
            "safety_self_check": _safety_self_check(),
            "process_snapshot_before": _process_snapshot(),
        }
        _write_json(output / "environment.json", environment)

        log("connecting to CARLA")
        result["process_before_scan"] = _process_snapshot()
        scene = Scene(args.host, args.port, trace)
        log(f"connected: map={scene.world.get_map().name} version={scene.server_version}")
        result["carla"] = {
            "host": args.host,
            "port": args.port,
            "map": scene.world.get_map().name,
            "server_version": scene.server_version,
            "client_version": getattr(carla, "__version__", "unknown"),
            "frame_before": scene.frame_before,
            "settings_before": scene.settings_before,
            "actors_before": scene.actors_before,
        }
        leftover_before = leftover_actors(scene.world)
        if leftover_before:
            raise RuntimeError(
                "world already contains vln_ actors; refusing to reuse an unknown "
                f"scene: {[(a.id, a.type_id) for a in leftover_before]}"
            )
        log("spawning W6 ego and bay11 charger")
        scene.start()
        ego_pose = CameraPose(
            _transform_metadata(scene.ego)["x"],
            _transform_metadata(scene.ego)["y"],
            _transform_metadata(scene.ego)["z"],
            _transform_metadata(scene.ego)["yaw"],
            _transform_metadata(scene.ego)["pitch"],
            _transform_metadata(scene.ego)["roll"],
        )
        car_box = _occluder_box(scene.parked, BAY03_CENTER)
        ego_box = _occluder_box(scene.ego, BAY03_CENTER)
        scene_check = _verify_scene(scene, car_box)
        _write_json(output / "scene_check.json", scene_check)
        result["scene_check"] = scene_check
        if not scene_check["reproduced"]:
            raise RuntimeError(
                "reconstructed scene does not match POST-04-01-REAL-01: "
                + "; ".join(scene_check["errors"])
            )
        log("scene reproduced (ego and bay11 charger match recorded geometry)")

        critical_samples = critical_region_samples(
            BAY03_POLYGON, floor_z=FLOOR_Z, config=SCAN_CONFIG
        )
        bay_floor = _floor_ceiling(scene.world, BAY03_CENTER[0], BAY03_CENTER[1], {})
        scene_geometry = {
            "map": scene.world.get_map().name,
            "server_version": scene.server_version,
            "floor_z_production": FLOOR_Z,
            "bay03": {
                "bay_id": BAY03_ID,
                "center": list(BAY03_CENTER),
                "polygon": [list(point) for point in BAY03_POLYGON],
                "area_m2": round(polygon_area(BAY03_POLYGON), 4),
                "critical_sample_count": len(critical_samples),
                "critical_samples_sha256": hashlib.sha256(
                    json.dumps([list(sample) for sample in critical_samples]).encode()
                ).hexdigest(),
                "measured_floor_ceiling": bay_floor,
            },
            "bay11": {
                "bay_id": BAY11_ID,
                "center": list(BAY11_CENTER),
                "polygon": [list(point) for point in BAY11_POLYGON],
                "area_m2": round(polygon_area(BAY11_POLYGON), 4),
            },
            "ego_measured": _transform_metadata(scene.ego),
            "ego_occluder_box": ego_box.to_metadata(),
            "parked_vehicle": car_box.to_metadata(),
            "parked_vehicle_transform": _transform_metadata(scene.parked),
            "parked_vehicle_corners": [
                [round(value, 4) for value in corner] for corner in car_box.corners
            ],
            "parked_vehicle_footprint": [
                [round(value, 4) for value in point] for point in car_box.footprint
            ],
            "occlusion_method_source": "vln.carla.occlusion_geometry.OccluderBox",
        }
        _write_json(output / "scene_geometry.json", scene_geometry)

        log("replaying the eight recorded POST-04-01 views")
        historical = _historical_records()
        replay = _replay_historical(historical, car_box)
        historical_payload = {
            "source": "docs/evidence/vln-avp-post-04-01-real-01/run_01/target_binding",
            "views": replay,
            "max_abs_critical_delta": max(
                (
                    abs(item["critical_delta"])
                    for item in replay
                    if item["critical_delta"] is not None
                ),
                default=None,
            ),
            "replay_consistent": all(
                item["critical_delta"] is None or abs(item["critical_delta"]) <= 0.01
                for item in replay
            ),
            "note": (
                "Ratios are recomputed with the live measured bay11 cuboid and the "
                "recorded world camera transforms; the production LOS ignores static "
                "geometry, so this is the dynamic-occlusion replay only."
            ),
        }
        _write_json(output / "historical_views.json", historical_payload)
        log(
            "historical replay max |delta| = "
            f"{historical_payload['max_abs_critical_delta']}"
        )

        _write_json(output / "scan_config.json", SCAN_CONFIG.to_metadata())

        log("building round-1 candidate space")
        ring = ring_positions(
            center=BAY03_CENTER, floor_z=FLOOR_Z, config=SCAN_CONFIG
        )
        round1 = [
            _position_record(
                index=item["index"],
                stratum="ring",
                position=item["position"],
                ego_pose=ego_pose,
                radius=item["radius_m"],
                azimuth=item["azimuth_deg"],
                height_above_floor=item["height_above_floor_m"],
            )
            for item in ring
        ]
        envelope_offsets = [
            (x, y, z) for x in EGO_ENVELOPE_X for y in EGO_ENVELOPE_Y for z in EGO_ENVELOPE_Z
        ]
        for name, offset, _pitch, _yaw, _fov in HISTORICAL_LOCAL_MOUNTS:
            if offset not in envelope_offsets:
                envelope_offsets.append(offset)
        ego_records = []
        for index, offset in enumerate(envelope_offsets):
            world_pose = compose_camera_pose(
                ego_pose,
                offset,
                local_pitch_deg=0.0,
                local_yaw_deg=0.0,
                local_roll_deg=0.0,
            )
            ego_records.append(
                _position_record(
                    index=100000 + index,
                    stratum="ego_mount",
                    position=(world_pose.x, world_pose.y, world_pose.z),
                    ego_pose=ego_pose,
                    local_offset=offset,
                )
            )
        log(
            f"round-1 candidates: ring={len(round1)} ego_mount={len(ego_records)}"
        )
        floor_cache: dict = {}
        measured_ring = _measure_positions(
            scene=scene,
            records=round1,
            ego_pose=ego_pose,
            critical_samples=critical_samples,
            car_box=car_box,
            ego_box=ego_box,
            config=SCAN_CONFIG,
            floor_cache=floor_cache,
            apply_collision=True,
            static_mode=STATIC_SCREEN,
            phase="round1-ring",
        )
        measured_ego = _measure_positions(
            scene=scene,
            records=ego_records,
            ego_pose=ego_pose,
            critical_samples=critical_samples,
            car_box=car_box,
            ego_box=ego_box,
            config=SCAN_CONFIG,
            floor_cache=floor_cache,
            apply_collision=False,
            static_mode=STATIC_SCREEN,
            phase="round1-ego",
        )
        round1 = measured_ring + measured_ego

        log("selecting refinement seeds")
        feasible_round1 = [record for record in measured_ring if _provisional_feasible(record)]
        feasible_round1.sort(
            key=lambda item: (item.get("metrics") or {}).get(
                "combined_occluded_ratio", 1.0
            )
        )
        seeds: list[dict] = []
        for record in feasible_round1:
            if all(
                math.dist(record["position"], seed["position"])
                >= REFINE_SEED_SEPARATION_M
                for seed in seeds
            ):
                seeds.append(record)
            if len(seeds) >= REFINE_SEED_COUNT:
                break
        log(f"refinement seeds: {len(seeds)} (from {len(feasible_round1)} provisional)")
        existing_positions = {
            tuple(round(value, 4) for value in record["position"]) for record in round1
        }
        round2 = _refine_records(
            seeds=seeds, existing_positions=existing_positions, config=SCAN_CONFIG
        )
        round2_records = [
            _position_record(
                index=200000 + index,
                stratum="ring_refined",
                position=record["position"],
                ego_pose=ego_pose,
                radius=record["radius_m"],
                azimuth=record["azimuth_deg"],
                height_above_floor=record["height_above_floor_m"],
            )
            for index, record in enumerate(round2)
        ]
        log(f"round-2 refined candidates: {len(round2_records)}")
        measured_round2 = _measure_positions(
            scene=scene,
            records=round2_records,
            ego_pose=ego_pose,
            critical_samples=critical_samples,
            car_box=car_box,
            ego_box=ego_box,
            config=SCAN_CONFIG,
            floor_cache=floor_cache,
            apply_collision=True,
            static_mode=STATIC_SCREEN,
            phase="round2-refined",
        )
        all_records = round1 + measured_round2

        log("running full-static measurements on near-threshold and representatives")
        near_band = [
            record
            for record in all_records
            if record.get("classification") == CLASS_GEOMETRICALLY_OCCLUDED
            and (record.get("metrics") or {}).get("combined_occluded_ratio", 1.0)
            < FULL_STATIC_NEAR_BAND
            and (record.get("metrics") or {}).get("static_measurement") == STATIC_SCREEN
        ]
        near_band.sort(
            key=lambda item: (item.get("metrics") or {}).get(
                "combined_occluded_ratio", 1.0
            )
        )
        near_band = near_band[:FULL_STATIC_MAX_POSITIONS]
        feasible_screened = [
            record for record in all_records if _provisional_feasible(record)
        ]
        feasible_screened.sort(
            key=lambda item: (item.get("metrics") or {}).get(
                "combined_occluded_ratio", 1.0
            )
        )
        feasible_to_confirm = feasible_screened[:FULL_STATIC_MAX_FEASIBLE]
        if len(feasible_screened) > FULL_STATIC_MAX_FEASIBLE:
            result["full_static_feasible_cap_applied"] = {
                "available": len(feasible_screened),
                "measured": FULL_STATIC_MAX_FEASIBLE,
            }
        to_confirm = {
            id(record): record for record in near_band + feasible_to_confirm
        }
        confirmed = 0
        for record in to_confirm.values():
            pose = CameraPose(
                record["pose"]["x"],
                record["pose"]["y"],
                record["pose"]["z"],
                record["pose"]["yaw_deg"],
                record["pose"]["pitch_deg"],
                record["pose"]["roll_deg"],
            )
            in_frame = _in_frame_indices(pose, critical_samples, SCAN_CONFIG)
            full = _ray_static_measure(
                world=scene.world,
                position=record["position"],
                pose=pose,
                critical_samples=critical_samples,
                in_frame_indices=in_frame,
                sample_indices=tuple(in_frame),
                car_box=car_box,
                ego_box=ego_box,
                ego_distance_m=record["horizontal_distance_to_ego_m"],
                config=SCAN_CONFIG,
            )
            if not full["available"]:
                record["classification"] = CLASS_UNKNOWN
                record["reasons"] = [full["reason"]]
                continue
            metrics = measure_pose(
                pose=pose,
                polygon=BAY03_POLYGON,
                floor_z=FLOOR_Z,
                critical_samples=critical_samples,
                occluders=(car_box,),
                config=SCAN_CONFIG,
                static_hits=full["hits"],
                static_measurement=STATIC_FULL,
            )
            intrusion = polygon_intersection_area(
                BAY03_POLYGON, car_box.footprint
            ) / max(polygon_area(BAY03_POLYGON), 1e-9)
            classification, reasons = classify_pose(
                metrics, intrusion_3d_ratio=intrusion
            )
            record["metrics"] = metrics.to_metadata()
            record["classification"] = classification
            record["reasons"] = list(reasons)
            record["static_geometry"]["static_measurement"] = STATIC_FULL
            record["static_geometry"]["static_rays"] = metrics.static_samples_measured
            record["static_geometry"]["static_hit_points"] = [
                [round(value, 3) for value in point]
                for point in full["points"]
            ]
            record["confirmed_full_static"] = True
            confirmed += 1
            log(
                f"full static {record['index']}: {classification} "
                f"combined={metrics.combined_occluded_ratio:.4f}"
            )
        result["full_static_measurements"] = confirmed

        feasible_final = [
            record
            for record in all_records
            if record.get("classification") == CLASS_GEOMETRICALLY_FEASIBLE
        ]
        feasible_final.sort(
            key=lambda item: (
                (item.get("metrics") or {}).get("combined_occluded_ratio", 1.0),
                -(item.get("metrics") or {}).get("projected_critical_area_px2", 0.0),
            )
        )
        confirmed_feasible = [
            record for record in feasible_final if record.get("confirmed_full_static")
        ]
        screened_feasible_unconfirmed = [
            record for record in feasible_final if not record.get("confirmed_full_static")
        ]
        confirmed_payload = [
            {
                "index": record["index"],
                "stratum": record["stratum"],
                "pose": record.get("pose"),
                "radius_m": record.get("radius_m"),
                "azimuth_deg": record.get("azimuth_deg"),
                "height_above_floor_m": record.get("height_above_floor_m"),
                "distance_to_bay_center_m": record.get("distance_to_bay_center_m"),
                "horizontal_distance_to_ego_m": record.get(
                    "horizontal_distance_to_ego_m"
                ),
                "within_historical_mount_envelope": record.get(
                    "within_historical_mount_envelope"
                ),
                "metrics": record.get("metrics"),
                "reasons": record.get("reasons"),
            }
            for record in confirmed_feasible[:30]
        ]
        poses = [
            CameraPose(
                record["pose"]["x"],
                record["pose"]["y"],
                record["pose"]["z"],
                record["pose"]["yaw_deg"],
                record["pose"]["pitch_deg"],
                record["pose"]["roll_deg"],
            )
            for record in confirmed_feasible
        ]
        groups = group_related_poses(poses) if poses else tuple()
        image_records: list[dict] = []

        def _render_and_record(pose: CameraPose, name: str, extra: dict) -> None:
            before_ego = _transform_metadata(scene.ego)
            before_car = _transform_metadata(scene.parked)
            image = _render_pose(
                scene, pose=pose, name=name, output_dir=images_dir, trace=trace
            )
            after_ego = _transform_metadata(scene.ego)
            after_car = _transform_metadata(scene.parked)
            image.update(extra)
            image["ego_pose_before"] = before_ego
            image["ego_pose_after"] = after_ego
            image["parked_pose_before"] = before_car
            image["parked_pose_after"] = after_car
            image["ego_unchanged"] = _poses_close(before_ego, after_ego)
            image["parked_unchanged"] = _poses_close(before_car, after_car)
            image_records.append(image)

        try:
            if not args.skip_render:
                # Scene-reproduction check: render the recorded v_high pose from the
                # reconstructed scene and compare it with the original real frame.
                historical_pose = CameraPose(
                    replay[0]["pose"]["x"],
                    replay[0]["pose"]["y"],
                    replay[0]["pose"]["z"],
                    replay[0]["pose"]["yaw_deg"],
                    replay[0]["pose"]["pitch_deg"],
                    replay[0]["pose"]["roll_deg"],
                )
                _render_and_record(
                    historical_pose,
                    "historical_v_high_scene_check",
                    {
                        "kind": "scene_reproduction_check",
                        "original_raw_png": replay[0].get("raw_png"),
                        "original_image_frame": replay[0].get("image_frame"),
                    },
                )
                representatives_render = []
                if confirmed_feasible:
                    representatives_render.append(confirmed_feasible[0])
                for wanted_sector in (0, 270, 225):
                    candidates = [
                        record
                        for record in confirmed_feasible
                        if _camera_azimuth_sector(record) == wanted_sector
                    ]
                    if not candidates:
                        continue
                    candidate = min(
                        candidates,
                        key=lambda record: (
                            (record.get("metrics") or {}).get(
                                "combined_occluded_ratio", 1.0
                            ),
                            -(record.get("metrics") or {}).get(
                                "projected_critical_area_px2", 0.0
                            ),
                        ),
                    )
                    if candidate not in representatives_render:
                        representatives_render.append(candidate)
                representatives_render = representatives_render[:RENDER_MAX_FEASIBLE]
                for number, record in enumerate(representatives_render):
                    pose = CameraPose(
                        record["pose"]["x"],
                        record["pose"]["y"],
                        record["pose"]["z"],
                        record["pose"]["yaw_deg"],
                        record["pose"]["pitch_deg"],
                        record["pose"]["roll_deg"],
                    )
                    _render_and_record(
                        pose,
                        f"feasible_{number}_{record['index']}",
                        {
                            "kind": "geometrically_feasible_candidate",
                            "candidate_index": record["index"],
                            "classification": record.get("classification"),
                            "metrics": record.get("metrics"),
                        },
                    )
            _write_json(
                images_dir / "images.json",
                {
                    "images": image_records,
                    "note": (
                        "Static RGB frames rendered from temporary cameras. No model "
                        "received these images."
                    ),
                },
            )
        except Exception as render_error:
            result["render_error"] = f"{type(render_error).__name__}: {render_error}"
            result["render_traceback"] = traceback.format_exc()
            _write_json(
                images_dir / "images.json",
                {
                    "images": image_records,
                    "error": result["render_error"],
                    "note": "Rendering failed; the geometric evidence is unaffected.",
                },
            )

        # Candidate evidence, including every measured record.
        _write_json(
            output / "candidate_results.json",
            {
                "schema": SCAN_SCHEMA,
                "method": SCAN_METHOD,
                "records": all_records,
            },
        )
        (output / "candidate_results.csv").write_text(
            results_to_csv(all_records), encoding="utf-8"
        )

        ring_summary = _candidate_summary(measured_ring, "round1_ring")
        ego_summary = _candidate_summary(measured_ego, "round1_ego_mount")
        refined_summary = _candidate_summary(measured_round2, "round2_refined")
        feasible_final_summary = _candidate_summary(all_records, "all")
        best_ego = min(
            (
                record
                for record in measured_ego
                if (record.get("metrics") or {}).get("dynamic_occluded_ratio") is not None
            ),
            key=lambda item: (item.get("metrics") or {}).get(
                "dynamic_occluded_ratio", 1.0
            ),
            default=None,
        )
        best_ego_payload = None
        if best_ego is not None:
            best_ego_payload = {
                "index": best_ego["index"],
                "local_offset": best_ego.get("local_offset"),
                "pose": best_ego.get("pose"),
                "metrics": best_ego.get("metrics"),
                "classification": best_ego.get("classification"),
                "reasons": best_ego.get("reasons"),
            }
        scan_summary = {
            "schema": SCAN_SCHEMA,
            "method": SCAN_METHOD,
            "combined_occlusion_method": COMBINED_OCCLUSION_METHOD,
            "scan_space": {
                "ring": {
                    "radii_m": list(SCAN_CONFIG.radii_m),
                    "azimuth_step_deg": SCAN_CONFIG.azimuth_step_deg,
                    "heights_m": list(SCAN_CONFIG.heights_m),
                    "positions": len(ring),
                },
                "ego_mount_envelope": {
                    "definition": (
                        "bounding box of the historical local camera offsets "
                        "(x 0.0-2.4, y 0.0-3.0, z 1.6-2.8 m) with 0.6 m horizontal / "
                        "0.4 m vertical sampling, plus the 8 exact historical mounts"
                    ),
                    "positions": len(ego_records),
                },
                "refinement": {
                    "seed_count": len(seeds),
                    "seed_separation_m": REFINE_SEED_SEPARATION_M,
                    "radius_step_m": REFINE_RADIUS_M,
                    "azimuth_step_deg": REFINE_AZIMUTH_DEG,
                    "height_step_m": REFINE_HEIGHT_M,
                    "positions": len(round2_records),
                    "cap": REFINE_MAX_POSITIONS,
                },
            },
            "orientation": {
                "fov_deg": SCAN_CONFIG.fov_deg,
                "width": SCAN_CONFIG.width,
                "height": SCAN_CONFIG.height,
                "aim": "critical-region centroid at floor+0.45 m",
                "yaw_offsets_deg": list(SCAN_CONFIG.yaw_offsets_deg),
                "pitch_offsets_deg": list(SCAN_CONFIG.pitch_offsets_deg),
                "selection": "lowest coarse occlusion, then most in-frame samples",
            },
            "static_measurement": {
                "method": "CARLA world.cast_ray to stratified critical samples",
                "screen_sample_count": SCAN_CONFIG.static_screen_samples,
                "full_sample_count": SCAN_CONFIG.static_full_samples,
                "endpoint_tolerance_m": SCAN_CONFIG.static_hit_endpoint_tolerance_m,
                "near_threshold_band": FULL_STATIC_NEAR_BAND,
                "full_static_measurements": result.get("full_static_measurements", 0),
                "start_inside_proxy_policy": (
                    "static rays unavailable when a short ray returns its start "
                    "point; the record is UNKNOWN or decided by dynamic occlusion"
                ),
            },
            "round1_ring": ring_summary,
            "round1_ego_mount": ego_summary,
            "round2_refined": refined_summary,
            "all_candidates": {
                "candidate_count": len(all_records),
                "classification_counts": feasible_final_summary[
                    "classification_counts"
                ],
                "screened_feasible_count": len(feasible_screened),
                "screened_feasible_unconfirmed_count": len(
                    screened_feasible_unconfirmed
                ),
                "confirmed_full_static_feasible_count": len(confirmed_feasible),
                "valid_pose_count": sum(
                    1
                    for record in all_records
                    if record.get("pose") is not None
                    and record.get("classification")
                    not in (CLASS_INVALID_CAMERA_POSE,)
                ),
                "reason_counts": _reason_counts(all_records),
                "invalid_camera_pose_reasons": _reason_counts(
                    all_records, CLASS_INVALID_CAMERA_POSE
                ),
                "camera_collision_reasons": _reason_counts(
                    all_records, CLASS_CAMERA_COLLISION
                ),
                "out_of_fov_reasons": _reason_counts(all_records, CLASS_OUT_OF_FOV),
                "occluded_reasons": _reason_counts(
                    all_records, CLASS_GEOMETRICALLY_OCCLUDED
                ),
                "ego_mount_positions_with_dynamic_below_gate": sum(
                    1
                    for record in measured_ego
                    if (record.get("metrics") or {}).get("dynamic_occluded_ratio")
                    is not None
                    and (record.get("metrics") or {}).get("dynamic_occluded_ratio")
                    < CRITICAL_OCCLUSION_EXCLUDE_RATIO
                ),
            },
            "spatial_families_confirmed_feasible": _spatial_families(
                confirmed_feasible
            ),
            "best_by_camera_azimuth_sector": _best_by_sector(confirmed_feasible),
            "best_confirmed_candidate": (
                confirmed_payload[0] if confirmed_payload else None
            ),
            "confirmed_static_ratio_max": max(
                (
                    (record.get("metrics") or {}).get("static_occluded_ratio", 0.0)
                    for record in confirmed_feasible
                ),
                default=None,
            ),
            "best_ego_mount": best_ego_payload,
            "confirmed_feasible": confirmed_payload,
            "confirmed_feasible_list_note": (
                f"first {len(confirmed_payload)} of {len(confirmed_feasible)}; "
                "the full list is in candidate_results.json"
            ),
            "confirmed_feasible_stats": _confirmed_stats(confirmed_feasible),
            "confirmed_feasible_count": len(confirmed_feasible),
            "independence_groups": [
                [confirmed_feasible[index]["index"] for index in group]
                for group in groups
            ],
            "independence_group_count": len(groups),
            "historical_views_replay": {
                "consistent": historical_payload["replay_consistent"],
                "max_abs_critical_delta": historical_payload[
                    "max_abs_critical_delta"
                ],
            },
            "result_classification": (
                "PASS_GEOMETRIC_FEASIBLE"
                if confirmed_feasible
                else "PASS_BOUNDED_NO_FEASIBLE_VIEW"
            ),
            "scope": (
                "The classification covers only the declared finite scan space, "
                "sampling steps and static-measurement resolution. "
                "GEOMETRICALLY_FEASIBLE does not certify image quality, model "
                "recognition, Target Binding, or safe camera deployment."
            ),
        }
        _write_json(output / "scan_summary.json", scan_summary)

        result["scene_check"] = scene_check
        result["historical_views"] = historical_payload
        result["scan_summary"] = scan_summary
        result["images"] = image_records
        result["status"] = scan_summary["result_classification"]
        log(
            "scan complete: "
            f"{scan_summary['result_classification']} "
            f"(confirmed feasible={len(confirmed_feasible)}, "
            f"screened={len(feasible_screened)})"
        )
    except Exception as error:
        result["status"] = "BLOCKED"
        result["error"] = f"{type(error).__name__}: {error}"
        result["traceback"] = traceback.format_exc()
        exit_code = 4
        log(f"BLOCKED: {result['error']}")
    finally:
        if scene is not None:
            log("cleaning up temporary actors and restoring world settings")
            cleanup = scene.close()
            result["cleanup"] = cleanup
            result["actors_before_count"] = cleanup.get("actors_before_count")
            result["actors_after_count"] = cleanup.get("actors_after_count")
        result["vehicle_control_commands"] = (
            list(scene.control_commands) if scene is not None else []
        )
        result["safety"] = {
            "model_calls": 0,
            "prompts_sent": 0,
            "kernel_motion_authorizations": 0,
            "parking_move_requests": 0,
            "carla_execution_requests": 0,
            "vehicle_motion_commands": 0,
            "vehicle_control_commands": result["vehicle_control_commands"],
            "self_check": _safety_self_check(),
            "process_snapshot_after": _process_snapshot(),
            "note": (
                "No model/Kernel client is imported or constructed. The only "
                "VehicleControl call holds the parking brake. Camera-only ticks "
                "render static evidence; ego and parked transforms are compared "
                "before/after each render."
            ),
        }
        result["finished_utc"] = _utc_now()
        result["runtime_trace"] = trace.events
        _write_json(output / "runtime_trace.json", trace.events)
        _write_json(output / "run_result.json", result)
        log(f"wrote evidence to {output}")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
