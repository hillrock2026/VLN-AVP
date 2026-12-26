#!/usr/bin/env python3
"""Read-only bay-03 geometry probe for the B1 car park.

The probe connects to an already-running CARLA server. It does not spawn an
actor, change world settings, tick the simulation, or start/stop a service.
It records collision-mesh rays, floor probes and candidate-path checks so a
later parking task can use measured geometry instead of assumed dimensions.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402

from vln.carla.parking_geometry import Footprint, evaluate_path  # noqa: E402
from vln.carla.route_control import cumulative_lengths, point_at_s  # noqa: E402

MAP_NAME = "UndergroundCarPark"
BAY03 = (-9.5, -21.1)
FLOOR_Z = 5.80
# half-length is the measured CARLA Dodge Charger extent.x=2.503
# (scripts/carla_parking_nav.py); half-width 0.94 is the prior 05B measurement.
# The runtime stop diagnostic records the actual ego bounding box per run.
FOOTPRINT = Footprint(2.503, 0.94, front_margin=0.30)
REGION = {"x_min": -14.5, "x_max": -3.0, "y_min": -24.0, "y_max": -17.5}
STEP = 0.5
PROBE_HEIGHTS = (5.95, 6.14)


def _actor_counts(world) -> dict:
    counts = {}
    for actor in world.get_actors():
        counts[actor.type_id] = counts.get(actor.type_id, 0) + 1
    return dict(sorted(counts.items()))


def _floor_grid(world) -> dict:
    raised = []
    holes = []
    for xi in range(int(REGION["x_min"] / STEP), int(REGION["x_max"] / STEP) + 1):
        x = xi * STEP
        for yi in range(int(REGION["y_min"] / STEP), int(REGION["y_max"] / STEP) + 1):
            y = yi * STEP
            hits = world.cast_ray(
                carla.Location(x=x, y=y, z=7.0),
                carla.Location(x=x, y=y, z=5.6),
            )
            if not hits:
                holes.append([round(x, 3), round(y, 3)])
                continue
            z = hits[0].location.z
            if z > 5.9:
                raised.append(
                    {
                        "x": round(x, 3),
                        "y": round(y, 3),
                        "floor_z": round(float(z), 3),
                    }
                )
    return {
        "step_m": STEP,
        "region": REGION,
        "raised": raised,
        "holes": holes,
        "raised_count": len(raised),
        "hole_count": len(holes),
    }


def _horizontal_obstacles(world) -> list[list[float]]:
    points = set()
    for xi in range(int(REGION["x_min"] / STEP), int(REGION["x_max"] / STEP) + 1):
        x = xi * STEP
        for yi in range(int(REGION["y_min"] / STEP), int(REGION["y_max"] / STEP) + 1):
            y = yi * STEP
            for z in PROBE_HEIGHTS:
                for yaw in (0, 90, 180, 270):
                    angle = math.radians(yaw)
                    distance = 6.0
                    hits = world.cast_ray(
                        carla.Location(x=x, y=y, z=z),
                        carla.Location(
                            x=x + distance * math.cos(angle),
                            y=y + distance * math.sin(angle),
                            z=z,
                        ),
                    )
                    if hits:
                        hit = hits[0].location
                        points.add((round(hit.x, 2), round(hit.y, 2)))
    return sorted([list(point) for point in points])


def _scan(world, x: float, y: float, z: float = 6.14, distance: float = 8.0) -> dict:
    result = {}
    for degrees in range(0, 360, 22):
        angle = math.radians(degrees)
        hits = world.cast_ray(
            carla.Location(x=x, y=y, z=z),
            carla.Location(
                x=x + distance * math.cos(angle),
                y=y + distance * math.sin(angle),
                z=z,
            ),
        )
        if not hits:
            continue
        hit = hits[0].location
        result[str(degrees)] = {
            "distance_m": round(math.hypot(hit.x - x, hit.y - y), 3),
            "x": round(hit.x, 3),
            "y": round(hit.y, 3),
            "z": round(hit.z, 3),
        }
    return result


def _arc_path(
    start_x: float,
    start_y: float,
    radius: float,
    *,
    end_straight_x: float,
    step_deg: float = 5.0,
) -> list[tuple[float, float]]:
    """A right-turn arc from southbound to westbound, then a short straight.

    The start pose is at the top of the arc, heading south. The arc centre is
    ``radius`` to the west, so the end pose is ``(start_x - radius,
    start_y - radius)`` heading west.
    """

    center_x = start_x - radius
    center_y = start_y
    points: list[tuple[float, float]] = []
    degrees = 0.0
    while degrees >= -90.0 - 1e-9:
        angle = math.radians(degrees)
        points.append(
            (center_x + radius * math.cos(angle), center_y + radius * math.sin(angle))
        )
        degrees -= step_deg
    points.append((end_straight_x, start_y - radius))
    return points


def _candidate_paths() -> dict:
    current_full = [
        (-3.9, -14.0),
        (-4.0, -18.0),
        (-4.0, -20.0),
        (-5.0, -20.5),
        (-6.2, -20.9),
        (-7.6, -21.1),
        (-8.5, -21.1),
        (-9.5, -21.1),
    ]
    wide35 = [(-3.9, -14.0)] + _arc_path(
        -4.0, -17.6, 3.5, end_straight_x=-9.5
    )
    wide40 = [(-3.9, -14.0)] + _arc_path(
        -4.0, -17.1, 4.0, end_straight_x=-9.5
    )
    return {
        "current_full": current_full,
        "wide_forward_r3_5": wide35,
        "wide_forward_r4_0": wide40,
    }


def _run5_ground_probe_overlap() -> dict:
    """Check saved run5 ground probes against the saved ego footprint.

    This is an offline geometry check of the last saved step and the final
    pose. It does not assert that the CARLA mesh filled the whole bounding
    box; it shows whether the vertical probe point was inside the ego
    footprint when the step was evaluated.
    """

    route = [
        (-3.9, -14.0),
        (-4.0, -18.0),
        (-4.0, -20.0),
        (-5.0, -20.5),
        (-6.2, -20.9),
        (-7.6, -21.1),
        (-8.5, -21.1),
        (-9.5, -21.1),
    ]
    cumulative = cumulative_lengths(route)
    s = 4.528
    poses = {
        "last_saved_step": {"x": -4.266, "y": -18.527, "yaw_deg": -99.623},
        "final_pose": {"x": -4.337, "y": -18.746, "yaw_deg": -100.752},
    }
    result = {"s": s, "path_length_m": round(cumulative[-1], 3), "poses": {}}
    for name, pose in poses.items():
        probes = []
        for offset in (3.0, 4.0, 5.0):
            sample_s = s + offset
            point = point_at_s(route, cumulative, sample_s)
            local = FOOTPRINT.local_point(
                pose["x"],
                pose["y"],
                math.radians(pose["yaw_deg"]),
                point[0],
                point[1],
            )
            probes.append(
                {
                    "offset_m": offset,
                    "s": round(sample_s, 3),
                    "point": [round(point[0], 3), round(point[1], 3)],
                    "ego_local": [round(local[0], 3), round(local[1], 3)],
                    "inside_ego_footprint": FOOTPRINT.contains(
                        pose["x"],
                        pose["y"],
                        math.radians(pose["yaw_deg"]),
                        point[0],
                        point[1],
                    ),
                }
            )
        result["poses"][name] = probes
    result["hypothesis"] = (
        "At both saved poses the s+3.0 m ground probe is inside the ego "
        "footprint (local x <= half-length, |local y| <= half-width); a "
        "downward ray there can hit the ego body. The saved last-step floor "
        "was still clear, so the exact stop-cycle floor reading is missing. "
        "The new stop diagnostics records inside_ego_footprint and floor_z "
        "at the stop step."
    )
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--out",
        default=str(REPO_ROOT / "docs" / "evidence" / "carla-07a" / "geometry_probe.json"),
    )
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()
    carla_map = world.get_map()
    if not carla_map.name.endswith(MAP_NAME):
        raise SystemExit(
            f"expected map {MAP_NAME!r}, got {carla_map.name!r}; refusing to probe"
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
    except Exception as exc:  # 0.10 can raise a non-fatal optional access error
        settings_error = f"{type(exc).__name__}: {exc}"

    obstacles = _horizontal_obstacles(world)
    candidates = _candidate_paths()
    evaluations = {
        name: evaluate_path(path, FOOTPRINT, obstacles, required_clearance_m=0.2)
        for name, path in candidates.items()
    }
    run5_overlap = _run5_ground_probe_overlap()

    result = {
        "schema_version": "1",
        "task": "M1-VLN-CARLA-07A-EXEC",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "read_only": True,
        "method": (
            "CARLA world/map reads and world.cast_ray only; no actor spawn, "
            "no world settings change, no tick, no service start/stop"
        ),
        "carla": {
            "server_version": client.get_server_version(),
            "map": carla_map.name,
            "map_topology_edges": len(carla_map.get_topology()),
            "map_landmarks": len(carla_map.get_all_landmarks()),
            "spawn_points": len(carla_map.get_spawn_points()),
            "actors": _actor_counts(world),
            "settings": settings,
            "settings_error": settings_error,
        },
        "footprint": FOOTPRINT.to_metadata(),
        "bay03": {
            "slot_center": list(BAY03),
            "floor_z": FLOOR_Z,
            "scans": {
                "bay03_center": _scan(world, *BAY03),
                "goal": _scan(world, -4.0, -20.0),
                "bay_entry": _scan(world, -5.0, -20.5),
            },
        },
        "floor_grid": _floor_grid(world),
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

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(result, indent=1, ensure_ascii=False), encoding="utf-8")
    print(out_path)
    for name, item in result["candidate_paths"].items():
        evaluation = item["evaluation"]
        print(
            name,
            "feasible=", evaluation["feasible"],
            "reasons=", evaluation["reasons"],
            "min_clearance=", evaluation["clearance"]["min_clearance_m"],
            "max_steer=", evaluation["turn"]["max_required_steer_deg"],
        )
    for pose, probes in result["run5_ground_probe_overlap"]["poses"].items():
        print(
            "run5", pose,
            [(item["offset_m"], item["inside_ego_footprint"]) for item in probes],
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
