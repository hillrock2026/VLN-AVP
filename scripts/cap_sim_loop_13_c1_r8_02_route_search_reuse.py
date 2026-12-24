#!/usr/bin/env python3
"""CAP-SIM-LOOP-13-C1-R8-02: search-only route run on the saved fresh capture.

The full route-discovery runner was terminated by an external 60-minute wall
clock limit while it was still inside ``discover_and_search`` (all capture
artifacts for the same snapshot were already written).  This runner does not
recapture anything: it loads the *same* fresh run's snapshot-derived model,
inventory, ego observation and merged occupancy and calls the production
``discover_and_search`` against the live (read-only) CARLA world.

Provenance is explicit: ``occupancy_source_run_id`` points at the real capture
run; no sensor data is synthesized and no AABB replay is used as hit evidence.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.scene_adaptive_planning import EgoObservation  # noqa: E402
from vln.carla.scene_geometry import load_scene_geometry  # noqa: E402
from vln.carla.scene_route_discovery import (  # noqa: E402
    discover_and_search,
    load_target_inventory,
)

TASK_ID = "CAP-18.03-02-02-R8-02"


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _load_route_module():
    import importlib.util

    path = REPO_ROOT / "scripts/cap18_03_02_02_route_discovery.py"
    spec = importlib.util.spec_from_file_location(
        "cap18_03_02_02_route_discovery", path
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _ego_from_payload(payload: dict) -> EgoObservation:
    pose = payload["pose"]
    return EgoObservation(
        actor_id=int(payload["actor_id"]),
        type_id=str(payload["type_id"]),
        role_name=str(payload["role_name"]),
        map_name=str(payload["map_name"]),
        x=float(pose["x"]),
        y=float(pose["y"]),
        z=float(pose["z"]),
        yaw_deg=float(pose["yaw_deg"]),
        pitch_deg=float(pose["pitch_deg"]),
        roll_deg=float(pose["roll_deg"]),
        linear_velocity_mps=dict(payload["linear_velocity_mps"]),
        angular_velocity_deg_s=dict(payload["angular_velocity_deg_s"]),
        acceleration_mps2=dict(payload["acceleration_mps2"]),
        speed_mps=float(payload["speed_mps"]),
        bounding_box=dict(payload["bounding_box"]),
        frame=int(payload["frame"]),
        captured_at_utc=str(payload["captured_at_utc"]),
        source=str(payload["source"]),
        coordinate_frame=str(payload["coordinate_frame"]),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--max-candidates", type=int, default=24)
    parser.add_argument("--max-endpoints", type=int, default=3)
    parser.add_argument("--max-rounds", type=int, default=2)
    args = parser.parse_args()

    capture_dir = Path(args.capture_dir).resolve()
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    route_module = _load_route_module()
    model = load_scene_geometry(capture_dir / "scene_geometry_model.json")
    occupancy = route_module._load_occupancy(capture_dir / "occupancy.json")
    ego = _ego_from_payload(
        json.loads((capture_dir / "ego_observation.json").read_text("utf-8"))
    )
    records = load_target_inventory(
        [capture_dir / "discovered_target_inventory.json"]
    )

    import carla  # noqa: PLC0415

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    if world.get_map().name != ego.map_name:
        raise SystemExit(
            f"map mismatch: live {world.get_map().name} != capture {ego.map_name}"
        )
    floor_z_m = (
        float(model.floor_levels[0].z_m) if model.floor_levels else 0.0
    )

    started = utc_now()
    result = discover_and_search(
        records=records,
        model=model,
        ego=ego,
        occupancy=occupancy,
        scene_id=occupancy.scene_id,
        world=world,
        carla_module=carla,
        observation_id=occupancy.source_run_id,
        frame=occupancy.frame_after,
        timestamp_utc=occupancy.captured_at_utc,
        floor_z_m=floor_z_m,
        task_id=TASK_ID,
        max_rounds=args.max_rounds,
        max_candidates=args.max_candidates,
        max_endpoints=args.max_endpoints,
    )
    result.save(out_dir / "route_discovery.json")
    summary = {
        "task_id": TASK_ID,
        "started_utc": started,
        "finished_utc": utc_now(),
        "mode": "SEARCH_ONLY_SAME_SNAPSHOT_REUSE",
        "capture_dir": str(capture_dir),
        "snapshot_id": model.snapshot_id,
        "scene_id": occupancy.scene_id,
        "occupancy_source_run_id": occupancy.source_run_id,
        "occupancy_captured_at_utc": occupancy.captured_at_utc,
        "occupancy_frames": [occupancy.frame_before, occupancy.frame_after],
        "ego": ego.to_metadata() if hasattr(ego, "to_metadata") else {
            "actor_id": ego.actor_id,
            "frame": ego.frame,
            "speed_mps": ego.speed_mps,
        },
        "record_count": len(records),
        "result_summary": dict(result.summary),
        "safety": {
            "vehicle_motion": "NONE",
            "apply_control": False,
            "set_transform": False,
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "parking_move": "NOT_CALLED",
            "fresh_capture_reused_not_synthesized": True,
            "aabb_replay_used_as_hit_evidence": False,
        },
    }
    (out_dir / "summary.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(summary["result_summary"], indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
