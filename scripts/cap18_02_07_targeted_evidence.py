#!/usr/bin/env python3
"""CAP-18.02-07: stationary targeted evidence acquisition.

For each scene the runner:

1. spawns exactly one stationary Ego at a measured aisle pose (no control, no
   ``set_transform`` after spawn, no autopilot);
2. records real RGB + depth views, a real occupancy capture and the true CARLA
   frame/timestamp of every observation;
3. records real physical geometry: static environment objects and live actor
   bounding boxes with object ids, source API and frame;
4. verifies the measured bay boundary against real horizontal ``cast_ray``
   support (a ray miss is recorded, never turned into CLEAR);
5. resolves the cells that the previous connector assessment called
   OUTSIDE/UNKNOWN and records their *new* measured status, preserving UNKNOWN;
6. writes a provenance manifest and removes only the actors it created.

The runner never creates a Kernel session/permit, never calls ``parking.move``
and never moves a vehicle.  It does not use mock, preview or replay data.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import carla  # noqa: E402

import cap18_02_04_east11_evidence as live04  # noqa: E402
import cap17_02_01_scene_adaptive as cap17  # noqa: E402
from vln.carla.alignment_scene import (  # noqa: E402
    bay03_alignment_target,
    bay11_alignment_target,
)
from vln.carla.boundary_verification import verify_boundary_support  # noqa: E402
from vln.carla.live_planning import capture_live_occupancy  # noqa: E402
from vln.carla.parking_geometry import Footprint  # noqa: E402
from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.runtime_occupancy import ObservationView  # noqa: E402
from vln.carla.scene_adaptive_planning import (  # noqa: E402
    OccupancyEvidence,
    load_measured_target_from_evidence,
)
from vln.carla.scene_identity import build_canonical_scene_identity  # noqa: E402
from vln.carla.target_descriptor_config import (  # noqa: E402
    DEFAULT_TARGET_DESCRIPTOR_CONFIG,
    load_target_descriptor_config,
)

TASK_ID = "CAP-18.02-07"
DEFAULT_OUT = REPO_ROOT / "artifacts/cap-18-02-07/evidence"
FLOOR_Z_M = 5.79
OCC_GROUND_TOP_M = 5.82
OCC_BODY_BOTTOM_M = 5.90
OCC_BODY_TOP_M = 7.40
OCC_RESOLUTION_M = 0.40
OCC_SAMPLE_STEP_M = 0.10
OCC_MAX_CELLS = 9000


def _utc_now() -> str:
    from datetime import datetime, timezone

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


def _east11_scene() -> dict:
    config = load_target_descriptor_config(DEFAULT_TARGET_DESCRIPTOR_CONFIG)
    target = load_measured_target_from_evidence(
        config.bay_geometry_path,
        config.entry_plan_path,
        registration_id=config.registration_id,
        measured_at_utc="2026-11-29T00:00:00+00:00",
        instruction_terms=config.instruction_terms,
        candidate_id=config.candidate_id,
    )
    return {
        "scene_key": "east11",
        "bay_id": target.bay_id,
        "slot_node_id": target.slot_node_id,
        "pose": (-9.5016508102417, -30.500017166137695, 0.0),
        "region": ((-14.0, -40.0), (8.0, -40.0), (8.0, -24.0), (-14.0, -24.0)),
        "polygon": tuple(target.bay.slot_polygon),
        "entry_xy": tuple(target.alignment_target.entry_xy),
        "footprint": target.bay.footprint,
        "target_metadata": {
            "bay_id": target.bay_id,
            "slot_node_id": target.slot_node_id,
            "center_xy_m": [round(float(v), 6) for v in target.bay.center_xy],
            "entry_xy_m": [round(float(v), 6) for v in target.alignment_target.entry_xy],
            "registration_id": target.registration_id,
        },
        "obstacle_context": "east-row neighbours / east module obstacles",
        "gap_source": REPO_ROOT
        / "artifacts/cap-18-02-05/east11-live/unknown_analysis.json",
        "fallback_pose": None,
    }


def _bay_scene(scene_key: str) -> dict:
    if scene_key == "bay03":
        target = bay03_alignment_target(task_id=f"{TASK_ID}-bay03")
        pose = (-2.5, -21.1, 180.0)
        region = ((-15.0, -28.0), (5.0, -28.0), (5.0, -15.0), (-15.0, -15.0))
        obstacle_context = "west-row bay03; bay11 parked vehicle is the neighbour obstacle"
        fallback_pose = (-4.2, -11.7, -90.0)
    elif scene_key == "bay11":
        target = bay11_alignment_target(task_id=f"{TASK_ID}-bay11")
        pose = (-2.5, -16.1, 180.0)
        region = ((-15.0, -23.0), (5.0, -23.0), (5.0, -6.0), (-15.0, -6.0))
        obstacle_context = "west-row bay11; bay03 parked vehicle and tangent arc geometry"
        fallback_pose = (-7.6, -7.6, -35.0)
    else:
        raise ValueError(f"unknown scene {scene_key!r}")
    return {
        "scene_key": scene_key,
        "bay_id": target.bay_id,
        "slot_node_id": target.slot_node_id,
        "pose": pose,
        "region": region,
        "polygon": tuple(target.bay_polygon),
        "entry_xy": tuple(target.entry_xy),
        "footprint": PARKING_FOOTPRINT,
        "target_metadata": {
            "bay_id": target.bay_id,
            "slot_node_id": target.slot_node_id,
            "center_xy_m": [round(float(v), 6) for v in target.bay_center],
            "entry_xy_m": [round(float(v), 6) for v in target.entry_xy],
        },
        "obstacle_context": obstacle_context,
        "gap_source": None,
        "fallback_pose": fallback_pose,
    }


def _box_overlaps_region(box, region) -> bool:
    xs = [point[0] for point in region]
    ys = [point[1] for point in region]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    center = box.location
    extent = box.extent
    return not (
        center.x + extent.x < x_min - 2.0
        or center.x - extent.x > x_max + 2.0
        or center.y + extent.y < y_min - 2.0
        or center.y - extent.y > y_max + 2.0
    )


def _static_objects(world, region, *, exclude_actor_ids=()) -> list[dict]:
    xs = [point[0] for point in region]
    ys = [point[1] for point in region]
    center_x = 0.5 * (min(xs) + max(xs))
    center_y = 0.5 * (min(ys) + max(ys))
    records: list[dict] = []
    for item in world.get_environment_objects(carla.CityObjectLabel.Any):
        box = item.bounding_box
        if not _box_overlaps_region(box, region):
            continue
        records.append(
            {
                "object_id": str(item.id),
                "name": str(item.name),
                "object_type": str(getattr(item, "type", "NONE")),
                "source_api": "world.get_environment_objects(CityObjectLabel.Any)",
                "world_bounding_box": {
                    "center_m": [
                        round(float(box.location.x), 6),
                        round(float(box.location.y), 6),
                        round(float(box.location.z), 6),
                    ],
                    "half_extent_m": [
                        round(float(box.extent.x), 6),
                        round(float(box.extent.y), 6),
                        round(float(box.extent.z), 6),
                    ],
                    "rotation_deg": [
                        round(float(box.rotation.pitch), 6),
                        round(float(box.rotation.yaw), 6),
                        round(float(box.rotation.roll), 6),
                    ],
                    "x_span_m": [
                        round(float(box.location.x - box.extent.x), 6),
                        round(float(box.location.x + box.extent.x), 6),
                    ],
                    "y_span_m": [
                        round(float(box.location.y - box.extent.y), 6),
                        round(float(box.location.y + box.extent.y), 6),
                    ],
                    "z_span_m": [
                        round(float(box.location.z - box.extent.z), 6),
                        round(float(box.location.z + box.extent.z), 6),
                    ],
                },
                "distance_to_region_center_m": round(
                    math.hypot(
                        float(box.location.x) - center_x,
                        float(box.location.y) - center_y,
                    ),
                    4,
                ),
                "uncertainty": (
                    "world-space bounding-box envelope; CARLA exposes no "
                    "collision flag or mesh asset path"
                ),
            }
        )
    return records


def _dynamic_objects(world, region, *, exclude_actor_ids=()) -> list[dict]:
    xs = [point[0] for point in region]
    ys = [point[1] for point in region]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    records: list[dict] = []
    for actor in world.get_actors():
        if int(actor.id) in {int(item) for item in exclude_actor_ids}:
            continue
        type_id = str(actor.type_id)
        if type_id.startswith("spectator"):
            continue
        transform = actor.get_transform()
        x, y = float(transform.location.x), float(transform.location.y)
        if not (x_min - 2.0 <= x <= x_max + 2.0):
            continue
        if not (y_min - 2.0 <= y <= y_max + 2.0):
            continue
        bbox = actor.bounding_box
        velocity = actor.get_velocity()
        records.append(
            {
                "actor_id": int(actor.id),
                "type_id": type_id,
                "role_name": str(actor.attributes.get("role_name", "")),
                "transform": {
                    "location_m": [
                        round(float(transform.location.x), 6),
                        round(float(transform.location.y), 6),
                        round(float(transform.location.z), 6),
                    ],
                    "rotation_deg": [
                        round(float(transform.rotation.pitch), 6),
                        round(float(transform.rotation.yaw), 6),
                        round(float(transform.rotation.roll), 6),
                    ],
                },
                "bounding_box_local": {
                    "location_m": [
                        round(float(bbox.location.x), 6),
                        round(float(bbox.location.y), 6),
                        round(float(bbox.location.z), 6),
                    ],
                    "extent_m": [
                        round(float(bbox.extent.x), 6),
                        round(float(bbox.extent.y), 6),
                        round(float(bbox.extent.z), 6),
                    ],
                },
                "speed_mps": round(float(velocity.length()), 6),
                "source_api": "world.get_actors()",
                "uncertainty": "actor bounding-box envelope, not the collision mesh",
            }
        )
    records.sort(key=lambda item: item["actor_id"])
    return records


def _lookup_cell(grid, x: float, y: float) -> Optional[tuple[int, int]]:
    ix = int(round((x - grid.origin_x) / grid.step_m))
    iy = int(round((y - grid.origin_y) / grid.step_m))
    if 0 <= ix < grid.nx and 0 <= iy < grid.ny:
        return ix, iy
    return None


def _targeted_gap_resolution(gap_source: Optional[Path], capture) -> list[dict]:
    if gap_source is None or not gap_source.is_file():
        return []
    payload = json.loads(gap_source.read_text(encoding="utf-8"))
    records: list[dict] = []
    for cell in payload.get("cells", ()):
        x, y = float(cell["x_m"]), float(cell["y_m"])
        lookup = _lookup_cell(capture.grid, x, y)
        if lookup is None:
            records.append(
                {
                    "source_cell": {"ix": cell.get("ix"), "iy": cell.get("iy"), "x_m": x, "y_m": y},
                    "old_scope": cell.get("scope"),
                    "old_cause": cell.get("cause"),
                    "new_status": "OUTSIDE_CAPTURE",
                    "promoted_to_clear": False,
                }
            )
            continue
        ix, iy = lookup
        status = capture.grid.status(ix, iy)
        records.append(
            {
                "source_cell": {"ix": cell.get("ix"), "iy": cell.get("iy"), "x_m": x, "y_m": y},
                "new_cell": {"ix": ix, "iy": iy},
                "old_scope": cell.get("scope"),
                "old_cause": cell.get("cause"),
                "new_status": status,
                "promoted_to_clear": bool(
                    str(cell.get("status") or "").upper() != "KNOWN_CLEAR_AT_TESTED_QUERY"
                    and status == "KNOWN_CLEAR_AT_TESTED_QUERY"
                ),
            }
        )
    return records


def _resolve_pose(world, spec: dict) -> tuple[object, object, dict, str]:
    try:
        ego, transform, trial = live04._spawn_stationary_ego(
            world, spec["pose"], f"{TASK_ID}-{spec['scene_key']}"
        )
        return ego, transform, trial, "REQUESTED_POSE"
    except RuntimeError:
        if spec["fallback_pose"] is None:
            raise
        ego, transform, trial = live04._spawn_stationary_ego(
            world, spec["fallback_pose"], f"{TASK_ID}-{spec['scene_key']}-fallback"
        )
        return ego, transform, trial, "FALLBACK_MEASURED_SCENARIO_POSE"


def _run_scene(world, spec: dict, out_dir: Path) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    map_name = str(world.get_map().name)
    result = {
        "task_id": TASK_ID,
        "scene_key": spec["scene_key"],
        "started_utc": _utc_now(),
        "map_name": map_name,
        "target": dict(spec["target_metadata"]),
        "obstacle_context": spec["obstacle_context"],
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
    actors_before = {int(actor.id) for actor in world.get_actors()}
    ego = None
    try:
        ego, transform, trial, spawn_mode = _resolve_pose(world, spec)
        result["spawn_mode"] = spawn_mode
        deadline = time.time() + 20.0
        ego_state = None
        while time.time() < deadline:
            snapshot = world.get_snapshot()
            ego_state = live04.EgoObservation.from_actor(
                ego,
                map_name=map_name,
                frame=int(snapshot.frame),
                role_name=f"vln_cap180207_{spec['scene_key']}_static_ego",
            )
            if ego_state.stopped:
                break
            time.sleep(0.10)
        if ego_state is None or not ego_state.stopped:
            raise RuntimeError("stationary Ego did not settle below the stopped threshold")
        _write_json(out_dir / "ego_state.json", ego_state.to_metadata())
        result["ego"] = {
            "actor_id": int(ego.id),
            "pose": ego_state.to_metadata()["pose"],
            "speed_mps": ego_state.speed_mps,
        }

        images = cap17._capture_ego_views(world, ego, out_dir, trial["views"])
        depth = live04._capture_depth_views(world, ego, out_dir, trial["views"])
        result["rgb"] = [image.to_metadata() for image in images]
        result["depth"] = list(depth)

        identity = build_canonical_scene_identity(
            map_name=map_name,
            ego_actor_id=int(ego.id),
            run_token=f"{int(time.time())}",
        )
        scene_id = identity.scene_id
        capture = capture_live_occupancy(
            world,
            carla,
            target=SimpleNamespace(footprint=spec["footprint"]),
            scene_id=scene_id,
            run_id=f"{TASK_ID}-{spec['scene_key']}-{int(time.time())}",
            timestamp_utc=_utc_now(),
            ego_x=ego_state.x,
            ego_y=ego_state.y,
            ego_yaw_rad=ego_state.yaw_rad,
            polygon=spec["region"],
            ground_top_m=OCC_GROUND_TOP_M,
            body_bottom_m=OCC_BODY_BOTTOM_M,
            body_top_m=OCC_BODY_TOP_M,
            resolution_m=OCC_RESOLUTION_M,
            margin_m=0.2,
            sample_step_m=OCC_SAMPLE_STEP_M,
            max_cells=OCC_MAX_CELLS,
            ego_actor_id=int(ego.id),
        )
        live04._write_json(out_dir / "occupancy_capture.json", capture.to_dict())
        view = ObservationView(
            observation_id=f"{scene_id}:occupancy:{capture.frame_after}",
            source="vln.carla.live_planning:capture_live_occupancy",
            timestamp_utc=capture.captured_at_utc,
            coverage_bounds_m=tuple(capture.grid.coverage_bounds),
            cell_count=len(capture.grid.statuses),
            viewpoint_xy_m=(ego_state.x, ego_state.y),
            viewpoint_yaw_deg=ego_state.yaw_deg,
        )
        occupancy = OccupancyEvidence.from_cell_grid(
            capture.grid,
            scene_id=scene_id,
            captured_at_utc=capture.captured_at_utc,
            source_run_id=f"{scene_id}:{capture.frame_after}",
            frame_before=capture.frame_before,
            frame_after=capture.frame_after,
            source="vln.carla.live_planning:capture_live_occupancy",
            views=(view,),
            evidence_refs=(
                f"occupancy_capture:{capture.frame_before}-{capture.frame_after}",
            ),
        )
        occupancy.save(out_dir / "occupancy.json")
        occupancy_payload = json.loads(
            (out_dir / "occupancy.json").read_text(encoding="utf-8")
        )
        result["occupancy"] = {
            "scene_id": scene_id,
            "frame_before": capture.frame_before,
            "frame_after": capture.frame_after,
            "captured_at_utc": capture.captured_at_utc,
            "status_counts": {
                "clear": sum(
                    1 for status in capture.grid.statuses
                    if status == "KNOWN_CLEAR_AT_TESTED_QUERY"
                ),
                "occupied": sum(
                    1 for status in capture.grid.statuses
                    if status == "KNOWN_OBSTACLE"
                ),
                "unknown": sum(
                    1 for status in capture.grid.statuses if status == "UNKNOWN"
                ),
            },
            "coverage_xy_m": [round(v, 6) for v in capture.grid.coverage_bounds],
            "view": view.to_metadata(),
        }

        static_objects = _static_objects(
            world, spec["region"], exclude_actor_ids=(ego.id,)
        )
        dynamic_objects = _dynamic_objects(
            world, spec["region"], exclude_actor_ids=(ego.id,)
        )
        _write_json(
            out_dir / "static_geometry.json",
            {
                "source": "live CARLA environment snapshot + live actors",
                "frame": int(world.get_snapshot().frame),
                "captured_at_utc": _utc_now(),
                "region_xy_m": [list(point) for point in spec["region"]],
                "environment_object_count": len(static_objects),
                "live_actor_count": len(dynamic_objects),
                "environment_objects": static_objects,
                "live_actors": dynamic_objects,
                "limitations": (
                    "environment/actor bounding boxes are world-space envelopes, "
                    "not collision meshes; no raycast miss is treated as CLEAR"
                ),
            },
        )
        result["physical_geometry"] = {
            "environment_object_count": len(static_objects),
            "live_actor_count": len(dynamic_objects),
            "frame": int(world.get_snapshot().frame),
        }

        snapshot = world.get_snapshot()
        boundary = verify_boundary_support(
            world,
            carla,
            bay_id=spec["bay_id"],
            slot_node_id=spec["slot_node_id"],
            polygon=spec["polygon"],
            entry_xy=spec["entry_xy"],
            floor_z_m=FLOOR_Z_M,
            timestamp_utc=_utc_now(),
            frame=int(snapshot.frame),
        )
        _write_json(out_dir / "boundary_verification.json", boundary.to_metadata())
        result["boundary"] = {
            "status": boundary.status,
            "boundary_verified": boundary.boundary_verified,
            "entry_status": boundary.entry_status,
            "frame": boundary.to_metadata().get("frame"),
        }

        targeted = _targeted_gap_resolution(spec["gap_source"], capture)
        _write_json(
            out_dir / "targeted_gap_resolution.json",
            {
                "schema": "vln.carla.connector_targeted_evidence.v1",
                "scene_id": scene_id,
                "observation_id": view.observation_id,
                "frame": capture.frame_after,
                "captured_at_utc": capture.captured_at_utc,
                "source_gap_file": (
                    None if spec["gap_source"] is None else str(spec["gap_source"])
                ),
                "resolved_cell_count": len(targeted),
                "promoted_to_clear_count": sum(
                    1 for item in targeted if item["promoted_to_clear"]
                ),
                "cells": targeted,
                "rule": (
                    "a cell only changes to CLEAR when this capture's own "
                    "real occupancy pipeline reports it CLEAR; capture misses "
                    "and static-geometry absence never promote a cell"
                ),
            },
        )
        result["targeted_gap_resolution"] = {
            "cell_count": len(targeted),
            "promoted_to_clear_count": sum(
                1 for item in targeted if item["promoted_to_clear"]
            ),
        }

        manifest = {
            "schema": "vln.carla.targeted_evidence_manifest.v1",
            "task_id": TASK_ID,
            "scene_key": spec["scene_key"],
            "scene_id": scene_id,
            "observation_id": view.observation_id,
            "frame_before": capture.frame_before,
            "frame_after": capture.frame_after,
            "captured_at_utc": capture.captured_at_utc,
            "target": dict(spec["target_metadata"]),
            "files": {
                name: _sha256(out_dir / name)
                for name in sorted(
                    {
                        "ego_state.json",
                        "occupancy_capture.json",
                        "occupancy.json",
                        "static_geometry.json",
                        "boundary_verification.json",
                        "targeted_gap_resolution.json",
                    }
                )
                if (out_dir / name).is_file()
            },
            "safety": dict(result["safety"]),
        }
        _write_json(out_dir / "manifest.json", manifest)
        result["status"] = "STATIC_EVIDENCE_ACQUIRED"
        return result
    except Exception as error:  # noqa: BLE001 - one scene failure is evidence
        result["status"] = "FAILED"
        result["error"] = f"{type(error).__name__}: {error}"
        return result
    finally:
        if ego is not None:
            try:
                ego.destroy()
            except Exception as error:  # noqa: BLE001 - cleanup evidence
                result["ego_destroy_error"] = f"{type(error).__name__}: {error}"
        time.sleep(0.3)
        actors_after = {int(actor.id) for actor in world.get_actors()}
        residual = sorted(actors_after - actors_before)
        result["cleanup"] = {
            "actors_before": len(actors_before),
            "actors_after": len(actors_after),
            "residual_new_actor_ids": residual,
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
        spec = _east11_scene() if scene_key == "east11" else _bay_scene(scene_key)
        try:
            result = _run_scene(world, spec, out_dir / scene_key)
            summary["scenes"][scene_key] = {
                "status": result.get("status"),
                "scene_id": result.get("occupancy", {}).get("scene_id"),
                "frame_after": result.get("occupancy", {}).get("frame_after"),
                "boundary_status": result.get("boundary", {}).get("status"),
                "occupancy_counts": result.get("occupancy", {}).get("status_counts"),
                "cleanup": result.get("cleanup"),
                "error": result.get("error"),
            }
        except Exception as error:  # noqa: BLE001 - one scene failure is evidence
            summary["scenes"][scene_key] = {
                "status": "FAILED",
                "error": f"{type(error).__name__}: {error}",
            }
            _write_json(
                out_dir / scene_key / "scene_failure.json",
                summary["scenes"][scene_key],
            )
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
        help="scene to acquire; repeatable (default: all three)",
    )
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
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
        item.get("status") == "STATIC_EVIDENCE_ACQUIRED"
        for item in summary["scenes"].values()
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())