#!/usr/bin/env python3
"""CAP-18.03-02-02: route search over the archived real observation.

This runner does not capture or move anything. It reuses the archived scene
snapshot, measured scene model and real ray-cast occupancy produced by
``cap18_03_02_02_route_discovery.py``, merges the CAP-18.03-02-01 cluster
occupancy with the production ``merge_cell_status`` rule, and re-runs the
production route search. The live CARLA connection is used only by the
read-only boundary verification ray casts.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import cap18_03_02_02_route_discovery as runner  # noqa: E402
from vln.carla.scene_route_discovery import discover_and_search  # noqa: E402
from vln.carla.scene_snapshot import scene_snapshot_from_metadata  # noqa: E402

TASK_ID = "CAP-18.03-02-02"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(REPO_ROOT / "artifacts/cap-18-03-02-02"))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--max-candidates", type=int, default=12)
    parser.add_argument("--max-endpoints", type=int, default=3)
    parser.add_argument("--max-rounds", type=int, default=2)
    parser.add_argument("--ego-pose", default="")
    parser.add_argument("--target-id", default="")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    summary = json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))
    snapshot = scene_snapshot_from_metadata(
        json.loads((out_dir / "scene_snapshot.json").read_text(encoding="utf-8"))
    )
    model = runner.load_scene_geometry(out_dir / "scene_geometry_model.json")
    ego = runner._ego_observation(snapshot, snapshot.timestamp_utc)
    if ego.speed_mps > 0.05:
        raise RuntimeError(f"archived ego is not stationary: {ego.speed_mps}")
    occupancy = runner._load_occupancy(out_dir / "occupancy.json")
    occupancy, merge_stats = runner._merge_inventory_occupancy(
        occupancy, runner.load_target_inventory(runner.INVENTORY)
    )
    occupancy.save(out_dir / "occupancy_merged.json", include_cells=True)
    summary["inventory_occupancy_merge"] = merge_stats
    summary["occupancy_merged"] = occupancy.to_metadata(include_cells=False)

    import carla
    import math

    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()
    spawned = None
    if args.ego_pose:
        x, y, yaw = (float(value) for value in args.ego_pose.split(","))
        blueprint = world.get_blueprint_library().find(runner.VEHICLE_BP)
        blueprint.set_attribute("role_name", "vln_cap18030202_alt_ego")
        actor = world.try_spawn_actor(
            blueprint,
            carla.Transform(
                carla.Location(x=x, y=y, z=5.90),
                carla.Rotation(yaw=yaw),
            ),
        )
        if actor is None:
            raise RuntimeError(f"alternative ego spawn failed at {x},{y},{yaw}")
        spawned = actor
        runner._settle(actor, timeout_s=15.0)
        loc = actor.get_transform().location
        rot = actor.get_transform().rotation
        vel = actor.get_velocity()
        box = actor.bounding_box
        speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
        from vln.carla.scene_adaptive_planning import EgoObservation

        ego = EgoObservation(
            actor_id=int(actor.id),
            type_id=actor.type_id,
            role_name=actor.attributes.get("role_name", ""),
            map_name=world.get_map().name,
            x=float(loc.x),
            y=float(loc.y),
            z=float(loc.z),
            yaw_deg=float(rot.yaw),
            pitch_deg=float(rot.pitch),
            roll_deg=float(rot.roll),
            linear_velocity_mps={"x": float(vel.x), "y": float(vel.y), "z": float(vel.z)},
            angular_velocity_deg_s={"x": 0.0, "y": 0.0, "z": 0.0},
            acceleration_mps2={"x": 0.0, "y": 0.0, "z": 0.0},
            speed_mps=float(speed),
            bounding_box={
                "center_m": [
                    float(box.location.x),
                    float(box.location.y),
                    float(box.location.z),
                ],
                "half_extent_m": [
                    float(box.extent.x),
                    float(box.extent.y),
                    float(box.extent.z),
                ],
            },
            frame=int(world.get_snapshot().frame),
            captured_at_utc=runner.utc_now(),
        )
        summary["alternative_ego"] = {
            "pose": [x, y, yaw],
            "actor_id": int(actor.id),
            "speed_mps": round(speed, 6),
            "control_applied": False,
        }
        if ego.speed_mps > 0.05:
            raise RuntimeError(f"alternative ego is moving: {ego.speed_mps}")
    records = runner.load_target_inventory(runner.INVENTORY)
    if args.target_id:
        records = tuple(item for item in records if item.target_id == args.target_id)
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
        floor_z_m=float(model.floor_levels[0].z_m) if model.floor_levels else 0.0,
        task_id=TASK_ID,
        max_rounds=args.max_rounds,
        max_candidates=args.max_candidates,
        max_endpoints=args.max_endpoints,
    )
    result.save(out_dir / "route_discovery.json")
    summary["result_summary"] = dict(result.summary)
    summary["status"] = "COMPLETE"
    (out_dir / "summary.json").write_text(
        json.dumps(summary, indent=1, ensure_ascii=False, default=str) + "\n",
        encoding="utf-8",
    )
    runner._write_report(out_dir, summary, result.to_metadata())
    if spawned is not None:
        try:
            spawned.destroy()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())