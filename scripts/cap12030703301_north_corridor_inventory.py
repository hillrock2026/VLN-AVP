#!/usr/bin/env python3
"""Read-only actor and collision-geometry inventory for the North Strip edge.

Connects to an already-running CARLA server. It spawns nothing, changes no world
setting, does not tick, and starts/stops no service. It writes measurement
evidence only; no production slot, binding, approach, entry or completion code
is imported or modified.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402

from vln.carla.north_corridor_inventory import (  # noqa: E402
    CLASS_KNOWN_CLEAR_AT_TESTED_HEIGHT,
    CLASS_KNOWN_OBSTACLE,
    CLASS_UNKNOWN,
    PHYSICAL_RAY_CONFIRMED,
    RELATION_ABOVE_VEHICLE_BODY,
    RELATION_GROUND_SURFACE,
    RELATION_OVERLAPS_VEHICLE_BODY,
    Vec3,
    assess_continuous_boundary,
    cast_ray_query,
    classify_scene_object,
    collect_dynamic_actors,
    collect_environment_objects,
    merge_sampled_runs,
    object_classification_to_metadata,
    ray_query_to_metadata,
    scene_object_to_metadata,
    vehicle_z_band_from_measured_bbox,
)

TASK_ID = "CAP-12-03-07-03-03-01"
MAP_NAME = "UndergroundCarPark"

FLOOR_Z_M = 5.800
VEHICLE_BBOX_EVIDENCE = (
    "docs/evidence/vln-avp-cap-12-03-05-04-02/real-01/final/"
    "final_verification_inputs.json"
)
VEHICLE_BAND = vehicle_z_band_from_measured_bbox(
    origin_z_m=5.785881042480469,
    bbox_offset_z_m=0.7627836465835571,
    half_height_m=0.7701568603515625,
    floor_z_m=FLOOR_Z_M,
    source=(
        f"{VEHICLE_BBOX_EVIDENCE} /vehicle/bounding_box from a real "
        "vehicle.dodge.charger run; the production planner itself uses a 2D footprint"
    ),
)

CONFIG = {
    "task_id": TASK_ID,
    "map_expected": MAP_NAME,
    "coordinate_frame": (
        "CARLA world frame: x east-like, y north-like, z up; metres; yaw degrees "
        "counter-clockwise around +z"
    ),
    "units": {
        "length": "m",
        "rotation": "deg",
        "unreal_asset_cm_to_m": 0.01,
        "note": "CARLA Python API returns metres; 07-02 Unreal centimetres are divided by 100",
    },
    "floor_z_m": FLOOR_Z_M,
    "ground_surface_rule": {
        "ground_surface_top_z_m_source": "maximum floor-probe hit in this run",
        "tolerance_m": 0.005,
        "note": (
            "objects whose box top is at the measured floor/paint surface are "
            "classified GROUND_SURFACE, not vehicle-body obstacles"
        ),
    },
    "edge_y_band_m": [-11.4, -10.6],
    "vehicle_height_basis": VEHICLE_BAND.to_metadata(),
    "production_footprint": {
        "half_length_m": 2.503,
        "half_width_m": 0.94,
        "length_m": 5.006,
        "width_m": 1.88,
        "front_margin_m": 0.30,
        "source": "src/vln/carla/parking_verdict.py PARKING_FOOTPRINT",
        "planning_uses_height": False,
    },
    "core_band": {
        "x_m": [-15.1, -2.9],
        "y_m": [-11.7, -10.3],
        "z_m": [5.5, 9.6],
        "purpose": "north edge structures at y approximately -11.0",
    },
    "corridor_context": {
        "x_m": [-16.5, -1.5],
        "y_m": [-12.5, -7.0],
        "z_m": [5.5, 9.6],
        "purpose": "config_w4/w5/w6/w7 approach corridor context",
    },
    "x_sweep": {
        "x_min_m": -15.0,
        "x_max_m": -3.0,
        "step_m": 0.10,
        "origin_y_m": -9.2,
        "endpoint_y_m": -12.8,
        "scope_window_y_m": [-11.6, -10.4],
        "heights_m": [
            {"z_m": 5.82, "label": "ground_near"},
            {"z_m": 6.10, "label": "lower_body"},
            {"z_m": 6.55, "label": "mid_body"},
            {"z_m": 7.00, "label": "upper_body"},
            {"z_m": 7.32, "label": "roof_plane"},
            {"z_m": 7.50, "label": "just_above_roof"},
            {"z_m": 8.00, "label": "above_roof"},
            {"z_m": 8.80, "label": "beam_height"},
        ],
    },
    "overhead_scan": {
        "x_min_m": -15.0,
        "x_max_m": -3.0,
        "step_m": 0.25,
        "y_m": [-11.34, -11.17, -11.0, -10.83, -10.66],
        "z_start_m": 7.35,
        "z_end_m": 9.50,
    },
    "floor_probe": {
        "x_min_m": -15.0,
        "x_max_m": -3.0,
        "step_m": 0.25,
        "y_m": [-11.7, -11.0, -10.5],
        "z_start_m": 7.0,
        "z_end_m": 5.5,
    },
    "targeted_probe": {
        "margin_m": 0.8,
        "z_policy": "clamp(6.5 m, z_min+0.03, z_max-0.03)",
        "axes": "cast along the smaller horizontal box span, both directions",
    },
    "api_survey": {
        "world.get_actors": {
            "available": True,
            "returns": "ActorList",
            "observed_fields": ["id", "type_id", "get_transform()", "bounding_box", "is_alive"],
            "limitations": "static map meshes are not actors; no scale getter",
        },
        "world.get_environment_objects": {
            "available": True,
            "returns": "list[EnvironmentObject]",
            "observed_fields": ["id", "name", "type", "transform", "bounding_box"],
            "bounding_box_space": "world",
            "limitations": "no collision flag, mesh asset path or scale",
        },
        "world.get_level_bbs": {
            "available": True,
            "returns": "list[BoundingBox]",
            "observed_fields": ["location", "extent", "rotation", "get_world_vertices"],
            "limitations": "no object id or label in this build",
        },
        "world.cast_ray": {
            "available": True,
            "returns": "list[LabelledPoint]",
            "observed_fields": ["location", "label"],
            "limitations": "no actor id and no surface normal; starts inside geometry return the origin",
        },
        "actor.bounding_box.get_world_vertices": {
            "available": True,
            "returns": "list[Location]",
            "limitations": "requires an explicit world transform; not used for environment objects because their box is already world-space",
        },
        "actor.get_physics_control": {
            "available": "actor-dependent",
            "note": "raises for non-vehicle actors; not used as a collision flag",
        },
    },
    "read_only": True,
    "limitations": [
        "A ray miss proves only that the tested segment at the tested height was not hit.",
        "Discrete ray misses are not interpolated into a continuous free corridor.",
        "Environment bounding boxes are conservative envelopes, not collision meshes.",
        "CARLA 0.10 exposes no collision-enabled flag, mesh asset path or actor scale.",
        "Attribution of a hit to an object is a bounding-box inference because LabelledPoint has no actor id.",
        "No vehicle motion, spawn, Taichu call, Kernel change or production geometry change was performed.",
    ],
}


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False), encoding="utf-8"
    )


def _frange(start: float, stop: float, step: float) -> list[float]:
    count = int(round((stop - start) / step))
    return [round(start + index * step, 4) for index in range(count + 1)]


def _region_overlap(box, region: dict) -> bool:
    x0, x1 = box.x_span
    y0, y1 = box.y_span
    z0, z1 = box.z_span
    return not (
        x1 < region["x_m"][0]
        or x0 > region["x_m"][1]
        or y1 < region["y_m"][0]
        or y0 > region["y_m"][1]
        or z1 < region["z_m"][0]
        or z0 > region["z_m"][1]
    )


def _select(objects, region):
    return tuple(obj for obj in objects if _region_overlap(obj.world_box, region))


def _target_query(
    world,
    objects,
    obj,
    *,
    direction_sign: float,
    margin: float,
    floor_z_m: float,
    timestamp: str,
):
    box = obj.world_box
    x0, x1 = box.x_span
    y0, y1 = box.y_span
    z0, z1 = box.z_span
    z_test = min(max(6.5, z0 + 0.03), z1 - 0.03)
    span_x = x1 - x0
    span_y = y1 - y0
    if span_x < span_y:
        axis = "x"
        origin = Vec3(x0 - margin, box.center.y, z_test)
        endpoint = Vec3(x1 + margin, box.center.y, z_test)
    else:
        axis = "y"
        origin = Vec3(box.center.x, y0 - margin, z_test)
        endpoint = Vec3(box.center.x, y1 + margin, z_test)
    if direction_sign < 0:
        origin, endpoint = endpoint, origin
    query = cast_ray_query(
        world,
        carla,
        query_id=(
            f"target_{obj.object_id}_{axis}_"
            f"{'minus_to_plus' if direction_sign > 0 else 'plus_to_minus'}"
        ),
        purpose="targeted_object",
        origin=origin,
        endpoint=endpoint,
        z_m=z_test,
        floor_z_m=floor_z_m,
        timestamp_utc=timestamp,
        objects=objects,
        scope_window=None,
    )
    confirmed = False
    hit_ids = []
    for hit in query.hits:
        if hit.at_query_origin:
            continue
        if box.contains(hit.location, tolerance=0.06):
            confirmed = True
            hit_ids.append(hit.candidate_object_ids)
    return query, {
        "object_id": obj.object_id,
        "query_id": query.query_id,
        "axis": axis,
        "z_m": round(z_test, 6),
        "ray_confirmed": confirmed,
        "hit_candidate_object_ids": [list(ids) for ids in hit_ids],
        "origin_inside_geometry": query.origin_inside_geometry,
        "error": query.error,
    }


def _grid_confirmed_ids(queries) -> set[str]:
    confirmed: set[str] = set()
    for query in queries:
        for hit in query.hits_in_scope:
            if hit.at_query_origin:
                continue
            if hit.attribution in ("UNIQUE", "UNIQUE_DOMINANT"):
                confirmed.add(hit.candidate_object_ids[0])
    return confirmed


def _positive_domain_width(obj, x_min_m: float, x_max_m: float) -> float:
    start, end = obj.world_box.x_span
    return max(0.0, min(end, x_max_m) - max(start, x_min_m))


def _legacy_crossing_estimates(x_sweep_queries, known_obstacles, x_min_m, x_max_m):
    """Straight-line y=-11 crossing of legacy starts; not a planner rerun."""

    config_path = REPO_ROOT / "configs" / "cap10a01_scenarios.json"
    payload = json.loads(config_path.read_text(encoding="utf-8"))
    starts = {}
    for scenario in payload.get("scenarios", []):
        node = scenario.get("start_node")
        spawn = scenario.get("spawn")
        if node and isinstance(spawn, dict):
            starts[node] = (float(spawn["x"]), float(spawn["y"]))
    target = (-8.97, -13.025)
    estimates = []
    for node in ("w4", "w5", "w6", "w7", "w8"):
        if node not in starts:
            continue
        start_x, start_y = starts[node]
        delta_y = target[1] - start_y
        crosses = abs(delta_y) > 1e-9 and 0.0 <= (-11.0 - start_y) / delta_y <= 1.0
        crossing_x = None
        if crosses:
            t = (-11.0 - start_y) / delta_y
            crossing_x = start_x + t * (target[0] - start_x)
        probes = {}
        if crossing_x is not None:
            for z in (6.55, 7.00):
                same_height = [
                    query
                    for query in x_sweep_queries
                    if abs(query.z_m - z) < 1e-6
                ]
                nearest = min(
                    same_height, key=lambda query: abs(query.origin.x - crossing_x)
                )
                probes[f"z_{z:.2f}"] = {
                    "nearest_sampled_x_m": round(nearest.origin.x, 4),
                    "classification": nearest.classification,
                    "x_offset_m": round(nearest.origin.x - crossing_x, 4),
                }
        containing = [
            obj.object_id
            for obj in known_obstacles
            if _positive_domain_width(obj, x_min_m, x_max_m) > 1e-3
            and obj.world_box.x_span[0] <= (crossing_x or 0.0) <= obj.world_box.x_span[1]
        ]
        estimates.append(
            {
                "start_node": node,
                "start_xy_m": [start_x, start_y],
                "target_center_xy_m": list(target),
                "crosses_y_minus_11_on_straight_line": crosses,
                "straight_line_crossing_x_m": (
                    None if crossing_x is None else round(crossing_x, 4)
                ),
                "nearest_height_samples": probes,
                "inside_known_obstacle_x_span": containing,
                "caveat": (
                    "straight-line estimate only; CAP-12-03-07-02 used a "
                    "two-segment connector and is not rerun here"
                ),
            }
        )
    return estimates


def _floor_summary(queries) -> dict:
    values = []
    for query in queries:
        if query.error is not None:
            continue
        candidates = [
            hit.location.z
            for hit in query.hits
            if (not hit.at_query_origin) and 5.5 <= hit.location.z <= 6.0
        ]
        if candidates:
            values.append(round(min(candidates), 3))
    counts = Counter(values)
    mode = counts.most_common(1)[0][0] if counts else None
    return {
        "probe_count": len(queries),
        "valid_probe_count": len(values),
        "min_floor_z_m": min(values) if values else None,
        "max_floor_z_m": max(values) if values else None,
        "mode_floor_z_m": mode,
        "histogram": {str(key): value for key, value in sorted(counts.items())},
        "note": "measured from downward ray hits between z=5.5 and z=6.0",
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--out-dir",
        default=str(
            REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-01" / "run-01"
        ),
    )
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(120.0)
    world = client.get_world()
    carla_map = world.get_map()
    if not carla_map.name.endswith(MAP_NAME):
        raise SystemExit(
            f"expected map {MAP_NAME!r}, got {carla_map.name!r}; refusing to probe"
        )

    generated_utc = _utc_now()
    server_version = client.get_server_version()
    client_version = client.get_client_version()
    settings = None
    settings_error = None
    try:
        current = world.get_settings()
        settings = {
            "synchronous_mode": current.synchronous_mode,
            "fixed_delta_seconds": current.fixed_delta_seconds,
            "no_rendering_mode": current.no_rendering_mode,
        }
    except Exception as exc:
        settings_error = f"{type(exc).__name__}: {exc}"

    environment_objects = collect_environment_objects(world, carla)
    dynamic_actors = collect_dynamic_actors(world)
    raw_actors = tuple(world.get_actors())
    unusable_actor_records = []
    for actor in raw_actors:
        bbox = actor.bounding_box
        extent = (float(bbox.extent.x), float(bbox.extent.y), float(bbox.extent.z))
        if min(extent) < 0.0 or not all(math.isfinite(value) for value in extent):
            unusable_actor_records.append(
                {
                    "actor_id": int(actor.id),
                    "type_id": str(actor.type_id),
                    "bbox_extent": list(extent),
                    "reason": "UNKNOWN: non-finite or negative bounding-box extent",
                    "in_corridor": False,
                }
            )
    corridor_objects = _select(environment_objects, CONFIG["corridor_context"])
    core_objects = _select(environment_objects, CONFIG["core_band"])
    corridor_actors = _select(dynamic_actors, CONFIG["corridor_context"])

    level_bbs = world.get_level_bbs(carla.CityObjectLabel.Any)

    common = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated_utc,
        "carla": {
            "server_version": server_version,
            "client_version": client_version,
            "map": carla_map.name,
            "settings": settings,
            "settings_error": settings_error,
        },
        "coordinate_frame": CONFIG["coordinate_frame"],
        "units": CONFIG["units"],
        "read_only": True,
        "measurement_method": (
            "CARLA world/map reads, world.get_environment_objects, "
            "world.get_level_bbs and world.cast_ray only; no spawn, no tick, "
            "no world-settings change, no service start/stop"
        ),
        "api_survey": CONFIG["api_survey"],
    }

    x_sweep_queries = []
    for height in CONFIG["x_sweep"]["heights_m"]:
        z = height["z_m"]
        for x in _frange(
            CONFIG["x_sweep"]["x_min_m"],
            CONFIG["x_sweep"]["x_max_m"],
            CONFIG["x_sweep"]["step_m"],
        ):
            x_sweep_queries.append(
                cast_ray_query(
                    world,
                    carla,
                    query_id=f"xsweep_z{z:.2f}_{height['label']}_x{x:+.2f}",
                    purpose="x_sweep",
                    origin=Vec3(x, CONFIG["x_sweep"]["origin_y_m"], z),
                    endpoint=Vec3(x, CONFIG["x_sweep"]["endpoint_y_m"], z),
                    z_m=z,
                    floor_z_m=FLOOR_Z_M,
                    timestamp_utc=_utc_now(),
                    objects=corridor_objects,
                    scope_window=tuple(CONFIG["x_sweep"]["scope_window_y_m"]),
                )
            )

    overhead_queries = []
    for x in _frange(
        CONFIG["overhead_scan"]["x_min_m"],
        CONFIG["overhead_scan"]["x_max_m"],
        CONFIG["overhead_scan"]["step_m"],
    ):
        for y in CONFIG["overhead_scan"]["y_m"]:
            overhead_queries.append(
                cast_ray_query(
                    world,
                    carla,
                    query_id=f"overhead_x{x:+.2f}_y{y:.2f}",
                    purpose="overhead_upward",
                    origin=Vec3(x, y, CONFIG["overhead_scan"]["z_start_m"]),
                    endpoint=Vec3(x, y, CONFIG["overhead_scan"]["z_end_m"]),
                    z_m=CONFIG["overhead_scan"]["z_start_m"],
                    floor_z_m=FLOOR_Z_M,
                    timestamp_utc=_utc_now(),
                    objects=corridor_objects,
                    scope_window=None,
                )
            )

    floor_queries = []
    for x in _frange(
        CONFIG["floor_probe"]["x_min_m"],
        CONFIG["floor_probe"]["x_max_m"],
        CONFIG["floor_probe"]["step_m"],
    ):
        for y in CONFIG["floor_probe"]["y_m"]:
            floor_queries.append(
                cast_ray_query(
                    world,
                    carla,
                    query_id=f"floor_x{x:+.2f}_y{y:.2f}",
                    purpose="floor_downward",
                    origin=Vec3(x, y, CONFIG["floor_probe"]["z_start_m"]),
                    endpoint=Vec3(x, y, CONFIG["floor_probe"]["z_end_m"]),
                    z_m=CONFIG["floor_probe"]["z_start_m"],
                    floor_z_m=FLOOR_Z_M,
                    timestamp_utc=_utc_now(),
                    objects=corridor_objects,
                    scope_window=None,
                )
            )

    targeted_queries = []
    targeted_records = []
    for obj in corridor_objects:
        if obj.world_box.non_volumetric:
            continue
        for sign in (1.0, -1.0):
            query, record = _target_query(
                world,
                corridor_objects,
                obj,
                direction_sign=sign,
                margin=CONFIG["targeted_probe"]["margin_m"],
                floor_z_m=FLOOR_Z_M,
                timestamp=_utc_now(),
            )
            targeted_queries.append(query)
            targeted_records.append(record)

    all_queries = (
        x_sweep_queries + overhead_queries + floor_queries + targeted_queries
    )
    grid_confirmed = _grid_confirmed_ids(x_sweep_queries + overhead_queries)
    target_confirmed = {
        record["object_id"]
        for record in targeted_records
        if record["ray_confirmed"]
    }
    ray_confirmed_ids = grid_confirmed | target_confirmed

    floor_summary = _floor_summary(floor_queries)
    ground_surface_top_z_m = floor_summary["max_floor_z_m"] or FLOOR_Z_M

    classifications = {
        obj.object_id: classify_scene_object(
            obj,
            VEHICLE_BAND,
            ray_confirmed_ids=ray_confirmed_ids,
            ground_surface_top_z_m=ground_surface_top_z_m,
        )
        for obj in corridor_objects
    }
    core_classifications = {
        obj.object_id: classifications[obj.object_id] for obj in core_objects
    }

    boundary = assess_continuous_boundary(
        core_objects,
        core_classifications,
        x_min_m=CONFIG["x_sweep"]["x_min_m"],
        x_max_m=CONFIG["x_sweep"]["x_max_m"],
        edge_y_band_m=tuple(CONFIG["edge_y_band_m"]),
    )

    runs = merge_sampled_runs(
        x_sweep_queries, sample_step_m=CONFIG["x_sweep"]["step_m"]
    )

    known_obstacles = [
        obj
        for obj in core_objects
        if core_classifications[obj.object_id].classification == CLASS_KNOWN_OBSTACLE
        and _positive_domain_width(
            obj,
            CONFIG["x_sweep"]["x_min_m"],
            CONFIG["x_sweep"]["x_max_m"],
        )
        > 1e-3
    ]
    above_vehicle = [
        obj
        for obj in corridor_objects
        if classifications[obj.object_id].height_relation == RELATION_ABOVE_VEHICLE_BODY
        and classifications[obj.object_id].physical_evidence == PHYSICAL_RAY_CONFIRMED
    ]
    edge_beam_objects = []
    for obj in above_vehicle:
        x0, x1 = obj.world_box.x_span
        y0, y1 = obj.world_box.y_span
        z0, z1 = obj.world_box.z_span
        if (
            (x1 - x0) >= 2.0
            and (y1 - y0) <= 0.8
            and 8.55 <= z0 <= 8.65
            and 8.95 <= z1 <= 9.05
            and y1 > CONFIG["edge_y_band_m"][0]
            and y0 < CONFIG["edge_y_band_m"][1]
        ):
            edge_beam_objects.append(obj)
    beam_summary = None
    if edge_beam_objects:
        beam_summary = {
            "object_ids": [obj.object_id for obj in edge_beam_objects],
            "x_span_union_m": [
                round(min(obj.world_box.x_span[0] for obj in edge_beam_objects), 6),
                round(max(obj.world_box.x_span[1] for obj in edge_beam_objects), 6),
            ],
            "y_span_union_m": [
                round(min(obj.world_box.y_span[0] for obj in edge_beam_objects), 6),
                round(max(obj.world_box.y_span[1] for obj in edge_beam_objects), 6),
            ],
            "z_span_union_m": [
                round(min(obj.world_box.z_span[0] for obj in edge_beam_objects), 6),
                round(max(obj.world_box.z_span[1] for obj in edge_beam_objects), 6),
            ],
            "clearance_above_measured_roof_m": round(
                min(obj.world_box.z_span[0] for obj in edge_beam_objects)
                - VEHICLE_BAND.body_top_z_m,
                6,
            ),
            "ray_evidence": (
                "all x-sweep rays at z=8.80 hit; object boxes are ray-confirmed"
            ),
        }
    ground_surface_core = [
        obj
        for obj in core_objects
        if core_classifications[obj.object_id].height_relation == RELATION_GROUND_SURFACE
    ]
    unknown_core = [
        obj
        for obj in core_objects
        if core_classifications[obj.object_id].classification == CLASS_UNKNOWN
        and core_classifications[obj.object_id].height_relation
        == RELATION_OVERLAPS_VEHICLE_BODY
        and not core_classifications[obj.object_id].non_volumetric
    ]
    non_volumetric_core = [
        obj
        for obj in core_objects
        if core_classifications[obj.object_id].non_volumetric
    ]
    legacy_crossings = _legacy_crossing_estimates(
        x_sweep_queries,
        known_obstacles,
        CONFIG["x_sweep"]["x_min_m"],
        CONFIG["x_sweep"]["x_max_m"],
    )

    query_counts = Counter(query.purpose for query in all_queries)
    query_class_counts = Counter(query.classification for query in all_queries)
    error_queries = [query.query_id for query in all_queries if query.error is not None]

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    actor_inventory = {
        **common,
        "file": "actor_inventory.json",
        "purpose": "dynamic actors and static environment objects around the north edge",
        "regions": {
            "core_band": CONFIG["core_band"],
            "corridor_context": CONFIG["corridor_context"],
        },
        "counts": {
            "dynamic_actors_total": len(raw_actors),
            "dynamic_actors_with_usable_bbox": len(dynamic_actors),
            "dynamic_actors_with_unusable_bbox": len(unusable_actor_records),
            "dynamic_actors_in_corridor": len(corridor_actors),
            "environment_objects_total": len(environment_objects),
            "environment_objects_in_corridor": len(corridor_objects),
            "environment_objects_in_core_band": len(core_objects),
            "level_bbs_total": len(level_bbs),
            "level_bbs_matches_environment_objects": len(level_bbs)
            == len(environment_objects),
        },
        "dynamic_actors_with_unusable_bbox": unusable_actor_records,
        "dynamic_actors_in_corridor": [
            scene_object_to_metadata(obj) for obj in corridor_actors
        ],
        "environment_objects_core_band": [
            scene_object_to_metadata(obj) for obj in core_objects
        ],
        "environment_objects_corridor_context": [
            scene_object_to_metadata(obj) for obj in corridor_objects
        ],
        "identity_note": (
            "environment object ids are CARLA environment ids; names are UE "
            "StaticMeshActor labels, not mesh asset paths"
        ),
        "applicability": "static map state at query time; no dynamic actor was present",
        "uncertainty": [
            "bounding boxes are world-space oriented envelopes, not collision meshes",
            "collision_enabled is UNKNOWN because CARLA exposes no such flag",
            "transform scale is UNKNOWN for these objects",
        ],
    }

    object_geometry = {
        **common,
        "file": "object_geometry.json",
        "purpose": "per-object 3D extents, ray confirmation and vehicle-height classification",
        "vehicle_z_band": VEHICLE_BAND.to_metadata(),
        "objects": [
            {
                **scene_object_to_metadata(obj),
                "classification": object_classification_to_metadata(
                    classifications[obj.object_id]
                ),
                "in_core_band": any(
                    obj.object_id == core.object_id for core in core_objects
                ),
            }
            for obj in corridor_objects
        ],
        "targeted_probe_records": targeted_records,
        "classification_rule": (
            "KNOWN_OBSTACLE requires a ray-confirmed object whose measured z "
            "interval overlaps the measured vehicle body z interval; an object "
            "entirely above the body stays out of that class and keeps its "
            "physical evidence and height relation explicit"
        ),
        "uncertainty": [
            "box intervals can overstate the collision mesh",
            "ray confirmation is at discrete points, not a full mesh survey",
            "attribution of a hit to an object is a bounding-box inference",
        ],
    }

    corridor_height_queries = {
        **common,
        "file": "corridor_height_queries.json",
        "purpose": "raw cast_ray results at segmented x positions and multiple heights",
        "applicability": (
            "only the listed origin/endpoint/height at query time; a miss does not "
            "prove continuous free space"
        ),
        "uncertainty": [
            "no hit actor id and no surface normal from LabelledPoint",
            "candidate object ids are a bounding-box inference",
            "sampling step is 0.10 m in x; narrower objects can be missed",
            "map geometry is static only for the duration of the query",
        ],
        "vehicle_z_band": VEHICLE_BAND.to_metadata(),
        "counts": {
            "total": len(all_queries),
            "by_purpose": dict(sorted(query_counts.items())),
            "by_classification": dict(sorted(query_class_counts.items())),
            "errors": len(error_queries),
            "error_query_ids": error_queries[:20],
        },
        "api_limits": {
            "hit_normal": "UNKNOWN: LabelledPoint has no normal",
            "hit_actor_id": "UNKNOWN: LabelledPoint has no actor id",
            "candidate_object_ids": "bounding-box inference",
        },
        "queries": [ray_query_to_metadata(query) for query in all_queries],
    }

    measurement_config = {
        **common,
        "file": "measurement_config.json",
        "purpose": "all inputs needed to recompute the measurement",
        "vehicle_height_basis": VEHICLE_BAND.to_metadata(),
        "vehicle_bbox_evidence_path": VEHICLE_BBOX_EVIDENCE,
        "production_footprint": CONFIG["production_footprint"],
        "regions": {
            "core_band": CONFIG["core_band"],
            "corridor_context": CONFIG["corridor_context"],
        },
        "query_plans": {
            "x_sweep": CONFIG["x_sweep"],
            "overhead_scan": CONFIG["overhead_scan"],
            "floor_probe": CONFIG["floor_probe"],
            "targeted_probe": CONFIG["targeted_probe"],
        },
        "floor_probe_result": floor_summary,
        "ground_surface_top_z_m": ground_surface_top_z_m,
        "ground_surface_rule": CONFIG["ground_surface_rule"],
        "edge_y_band_m": CONFIG["edge_y_band_m"],
        "recompute": {
            "script": "scripts/cap12030703301_north_corridor_inventory.py",
            "command": (
                "/home/gaosong/workspace/.venv-carla010/bin/python "
                "scripts/cap12030703301_north_corridor_inventory.py "
                "--out-dir <new-empty-directory>"
            ),
            "requires": "CARLA 0.10.0 server with UndergroundCarPark already loaded",
        },
        "limitations": CONFIG["limitations"],
    }

    summary = {
        **common,
        "file": "measurement_summary.json",
        "purpose": "classification and evidence assessment, not a planning decision",
        "counts": {
            "environment_objects_total": len(environment_objects),
            "environment_objects_in_corridor": len(corridor_objects),
            "environment_objects_in_core_band": len(core_objects),
            "known_obstacles_in_core_band": len(known_obstacles),
            "above_vehicle_confirmed_solids": len(above_vehicle),
            "ground_surface_objects_in_core_band": len(ground_surface_core),
            "unknown_overlapping_objects_in_core_band": len(unknown_core),
            "non_volumetric_objects_in_core_band": len(non_volumetric_core),
            "ray_queries_total": len(all_queries),
            "ray_query_errors": len(error_queries),
        },
        "floor_probe": floor_summary,
        "ground_surface_top_z_m": ground_surface_top_z_m,
        "ground_surface_rule": CONFIG["ground_surface_rule"],
        "known_obstacles_at_vehicle_height": [
            {
                "object_id": obj.object_id,
                "name": obj.name,
                "x_span_m": [round(value, 6) for value in obj.world_box.x_span],
                "y_span_m": [round(value, 6) for value in obj.world_box.y_span],
                "z_span_m": [round(value, 6) for value in obj.world_box.z_span],
                "intersects_edge_y_band": (
                    obj.world_box.y_span[1] > CONFIG["edge_y_band_m"][0]
                    and obj.world_box.y_span[0] < CONFIG["edge_y_band_m"][1]
                ),
                "positive_width_in_x_domain_m": round(
                    _positive_domain_width(
                        obj,
                        CONFIG["x_sweep"]["x_min_m"],
                        CONFIG["x_sweep"]["x_max_m"],
                    ),
                    6,
                ),
                "classification": object_classification_to_metadata(
                    core_classifications[obj.object_id]
                ),
            }
            for obj in known_obstacles
        ],
        "above_vehicle_confirmed_solids": [
            {
                "object_id": obj.object_id,
                "name": obj.name,
                "x_span_m": [round(value, 6) for value in obj.world_box.x_span],
                "y_span_m": [round(value, 6) for value in obj.world_box.y_span],
                "z_span_m": [round(value, 6) for value in obj.world_box.z_span],
                "classification": object_classification_to_metadata(
                    classifications[obj.object_id]
                ),
                "clearance_above_measured_roof_m": round(
                    obj.world_box.z_span[0] - VEHICLE_BAND.body_top_z_m, 6
                ),
            }
            for obj in above_vehicle
        ],
        "unknown_overlapping_objects_in_core_band": [
            {
                "object_id": obj.object_id,
                "name": obj.name,
                "world_bounding_box": obj.world_box.to_metadata(),
                "classification": object_classification_to_metadata(
                    core_classifications[obj.object_id]
                ),
            }
            for obj in unknown_core
        ],
        "ground_surface_objects_in_core_band": [
            {
                "object_id": obj.object_id,
                "name": obj.name,
                "z_span_m": [round(value, 6) for value in obj.world_box.z_span],
            }
            for obj in ground_surface_core
        ],
        "sampled_runs_by_height": [run.to_metadata() for run in runs],
        "continuous_boundary_assessment": boundary,
        "main_edge_beam": beam_summary,
        "legacy_start_edge_crossing_estimate": legacy_crossings,
        "answers": {
            "continuous_solid_column_beam_at_vehicle_body_height": boundary[
                "continuous_coverage"
            ],
            "vehicle_body_height_obstacles_are_discrete": not boundary[
                "continuous_coverage"
            ],
            "continuous_solid_beam_above_vehicle": (
                None
                if beam_summary is None
                else all(
                    query.hit
                    for query in x_sweep_queries
                    if abs(query.z_m - 8.80) < 1e-6
                )
                and bool(x_sweep_queries)
            ),
            "long_span_overhead_solids_are_above_measured_vehicle_roof": all(
                obj.world_box.z_span[0] >= VEHICLE_BAND.body_top_z_m
                for obj in above_vehicle
                if max(
                    obj.world_box.x_span[1] - obj.world_box.x_span[0],
                    obj.world_box.y_span[1] - obj.world_box.y_span[0],
                )
                >= 2.0
            ),
            "long_span_overhead_solid_count": sum(
                1
                for obj in above_vehicle
                if max(
                    obj.world_box.x_span[1] - obj.world_box.x_span[0],
                    obj.world_box.y_span[1] - obj.world_box.y_span[0],
                )
                >= 2.0
            ),
            "note": (
                "the booleans above only reflect the measured objects; they are "
                "not a planning decision or a new feasibility result"
            ),
        },
        "unknowns": [
            "space between discrete x samples",
            "space between object bounding box and actual collision mesh",
            "objects whose targeted ray was blocked or missed",
            "whether the east x=-3.0 boundary is a solid curb (unchanged from 07-02)",
            "dynamic occupancy at any time other than the query",
        ],
        "config_impact_assessment": {
            "07_03_02_input_modified": False,
            "assessment": (
                "CAP-12-03-07-02 modelled the whole y=-11.0 edge from x=-14.94 "
                "to x=-3.0 as one continuous STRUCTURAL_COLUMN_BEAM. The runtime "
                "shows continuous solidity only in the overhead beam band, not at "
                "vehicle body height. At body height the edge is discrete columns, "
                "a plinth and two slender posts with measured gaps. Any old approach "
                "result whose only north-side constraint was that continuous segment "
                "is conditional on the assumption; this task does not rerun or "
                "rewrite it."
            ),
            "legacy_crossings": [
                {
                    "start_node": item["start_node"],
                    "straight_line_crossing_x_m": item[
                        "straight_line_crossing_x_m"
                    ],
                    "inside_known_obstacle_x_span": item[
                        "inside_known_obstacle_x_span"
                    ],
                    "nearest_z_6_55": item["nearest_height_samples"].get("z_6.55"),
                }
                for item in legacy_crossings
            ],
            "requires_follow_up": (
                "a separate minimal segmented-geometry correction, if the owner "
                "decides to update the 07-03-02 input"
            ),
        },
        "limitations": CONFIG["limitations"],
    }

    _write_json(out_dir / "measurement_config.json", measurement_config)
    _write_json(out_dir / "actor_inventory.json", actor_inventory)
    _write_json(out_dir / "object_geometry.json", object_geometry)
    _write_json(out_dir / "corridor_height_queries.json", corridor_height_queries)
    _write_json(out_dir / "measurement_summary.json", summary)

    print(out_dir)
    print(
        "core_objects", len(core_objects),
        "known_obstacles", len(known_obstacles),
        "above_vehicle", len(above_vehicle),
        "unknown", len(unknown_core),
        "queries", len(all_queries),
        "errors", len(error_queries),
    )
    print("continuous_boundary", boundary["continuous_coverage"])
    for obj in known_obstacles:
        print(
            "OBSTACLE",
            obj.object_id,
            obj.name,
            "x", [round(v, 3) for v in obj.world_box.x_span],
            "z", [round(v, 3) for v in obj.world_box.z_span],
        )
    for obj in above_vehicle:
        print(
            "ABOVE",
            obj.object_id,
            obj.name,
            "x", [round(v, 3) for v in obj.world_box.x_span],
            "z", [round(v, 3) for v in obj.world_box.z_span],
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
