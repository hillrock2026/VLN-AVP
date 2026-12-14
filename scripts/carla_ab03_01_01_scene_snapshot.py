#!/usr/bin/env python3
"""AB-03-01-01: capture one read-only CARLA scene snapshot.

The script is a pure observer of an already-running CARLA server. It does
**not** spawn or destroy actors, tick the world, change WorldSettings, move a
vehicle, create a parking session, call Taichu or authorize Kernel motion. It
only reads the live world and writes the structured snapshot.

Connection follows the repository's existing scripts: ``--host``/``--port``
with a 120 s timeout, and ``python`` from the CARLA venv.

Exit codes: 0 snapshot written, 2 ``--require-ego`` and no live ego,
3 ``--require-map`` mismatch, 5 unexpected error.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402  (available only in the CARLA venv)

from vln.carla.scene_snapshot import (  # noqa: E402
    SNAPSHOT_SCHEMA_VERSION,
    collect_scene_snapshot,
    to_planning_payload,
)

TASK_ID = "AB-03-01-01"
EXIT_OK = 0
EXIT_EGO_MISSING = 2
EXIT_MAP_MISMATCH = 3
EXIT_UNEXPECTED = 5


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def read_settings(world) -> dict:
    """Read the current WorldSettings without applying anything."""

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


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--out-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "ab-03-01-01" / "run-01"),
    )
    parser.add_argument(
        "--ego-actor-id",
        type=int,
        default=None,
        help="select this live actor id as ego; still a real world read",
    )
    parser.add_argument(
        "--static-radius-m",
        type=float,
        default=40.0,
        help="region radius around the ego for environment objects; "
        "<= 0 includes every environment object",
    )
    parser.add_argument(
        "--require-map",
        default=None,
        help="fail with exit 3 unless the loaded map name contains this text",
    )
    parser.add_argument(
        "--require-ego",
        action="store_true",
        help="fail with exit 2 when no live ego actor is found",
    )
    parser.add_argument("--timeout", type=float, default=120.0)
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    result = {
        "task_id": TASK_ID,
        "started_utc": utc_now(),
        "carla_endpoint": f"{args.host}:{args.port}",
        "command": sys.argv,
        "status": None,
        "error": None,
    }

    client = None
    world = None
    exit_code = EXIT_UNEXPECTED
    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(args.timeout)
        world = client.get_world()
        carla_map = world.get_map()
        map_name = str(carla_map.name)
        if args.require_map and args.require_map not in map_name:
            result["status"] = "map_mismatch"
            result["error"] = {
                "type": "map_mismatch",
                "message": f"map {map_name!r} does not contain {args.require_map!r}",
            }
            exit_code = EXIT_MAP_MISMATCH
            return exit_code

        settings_read_only = read_settings(world)
        snapshot = collect_scene_snapshot(
            world,
            carla,
            ego_actor_id=args.ego_actor_id,
            static_region_radius_m=(
                args.static_radius_m if args.static_radius_m > 0 else None
            ),
            server_version=client.get_server_version(),
            client_version=client.get_client_version(),
            endpoint=f"{args.host}:{args.port}",
            settings_read_only=settings_read_only,
        )

        snapshot_path = snapshot.save(out_dir / "scene_snapshot.json")
        planning_path = out_dir / "planning_handoff.json"
        write_json(planning_path, to_planning_payload(snapshot))

        summary = {
            "task_id": TASK_ID,
            "schema_version": SNAPSHOT_SCHEMA_VERSION,
            "snapshot_id": snapshot.snapshot_id,
            "timestamp_utc": snapshot.timestamp_utc,
            "finished_utc": utc_now(),
            "carla_endpoint": f"{args.host}:{args.port}",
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
        result["status"] = "snapshot_written"
        result["snapshot_id"] = snapshot.snapshot_id
        result["collection_status"] = snapshot.collection_status.overall
        exit_code = EXIT_OK

        print("wrote", snapshot_path)
        print(
            "status=%s overall=%s ego=%s actors=%d dynamic=%d static=%d"
            % (
                result["status"],
                snapshot.collection_status.overall,
                snapshot.ego_state.actor_id,
                len(snapshot.actors),
                len(snapshot.dynamic_obstacles),
                len(snapshot.static_obstacles),
            )
        )
        if not snapshot.ego_state.available:
            print("note: no live ego actor found; ego recorded as unavailable")
            if args.require_ego:
                result["status"] = "ego_missing"
                result["error"] = {
                    "type": "ego_missing",
                    "message": "no live ego actor and --require-ego was set",
                }
                exit_code = EXIT_EGO_MISSING
        return exit_code
    except Exception as exc:  # noqa: BLE001 - recorded, never hidden
        result["status"] = "error"
        result["error"] = {"type": type(exc).__name__, "message": str(exc)}
        exit_code = EXIT_UNEXPECTED
        return exit_code
    finally:
        result["finished_utc"] = utc_now()
        result["exit_code"] = exit_code
        write_json(out_dir / "run_manifest.json", result)


if __name__ == "__main__":
    sys.exit(main())
