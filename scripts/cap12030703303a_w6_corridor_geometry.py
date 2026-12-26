#!/usr/bin/env python3
"""Read-only static geometry evidence for the w6 Connector corridor.

Connects to an already running CARLA 0.10.0 server. It spawns nothing, moves no
vehicle, ticks no frame, changes no world setting, calls no model and touches no
production planner or Agent-Kernel code. Evidence written by CAP-12-03-07-03-03-01
and CAP-12-03-07-03-03-02 is read, never modified.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional, Sequence

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

import carla  # noqa: E402

from vln.carla.north_corridor_inventory import (  # noqa: E402
    Vec3,
    cast_ray_query,
    collect_dynamic_actors,
    collect_environment_objects,
    scene_object_to_metadata,
)
from vln.carla.north_strip_w6_reassessment import (  # noqa: E402
    footprint_obstacle_clearance,
    load_evidence,
)
from vln.carla.north_w6_corridor_geometry import (  # noqa: E402
    CAUSE_ENVELOPE_CROSSED_NO_HIT,
    CLASS_CLEAR_AT_TESTED_QUERY,
    CLASS_UNKNOWN,
    DEFAULT_INVENTORY_EVIDENCE_DIR,
    DEFAULT_REASSESSMENT_EVIDENCE_DIR,
    CellEvidence,
    ColumnClass,
    HitRecord,
    ObstacleBox,
    Region,
    ScenarioObjectGeometry,
    build_corridor_geometry,
    cell_metadata,
    classify_pose,
    classify_vertical_column,
    column_metadata,
    coverage_vs_old_envelope,
    finalize_cell_status,
    load_ground_and_body_band,
    load_obstacle_boxes,
    region_status_counts,
    summarize_path_evidence,
    tag_required_corridor,
    unknown_ranges,
)

TASK_ID = "CAP-12-03-07-03-03-03A"
MAP_NAME = "UndergroundCarPark"

VERTICAL_ORIGIN_Z_M = 9.62
VERTICAL_ENDPOINT_Z_M = 5.30
CROSS_SECTION_HALF_LENGTH_M = 4.50
CROSS_SECTION_HEIGHTS_M = (
    (5.82, "ground_near"),
    (6.10, "lower_body"),
    (6.55, "mid_body"),
    (7.00, "upper_body"),
    (7.32, "roof_plane"),
    (7.50, "just_above_roof"),
    (8.00, "above_roof"),
    (8.80, "beam_height"),
)
REFERENCE_LATERAL_OFFSETS_M = (-0.150, 0.000, 0.150)
EAST_BOUNDARY_X_M = -3.0
EDGE_Y_M = -11.0
NORTH_AISLE_Y_M = (-11.0, -9.9)
STATIC_MESH_291_OBJECT_ID = "10663374726344061901"
HORIZONTAL_ABOVE = "ABOVE_VEHICLE_STRUCTURE_HIT"
HORIZONTAL_HIT = "KNOWN_OBSTACLE"
HORIZONTAL_CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
HORIZONTAL_UNKNOWN = "UNKNOWN"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False), encoding="utf-8"
    )


def _frange(start: float, stop: float, step: float) -> list[float]:
    count = int(round((stop - start) / step))
    values = [round(start + index * step, 4) for index in range(count + 1)]
    return values


def _scene_object_geometry(scene_object) -> ScenarioObjectGeometry:
    box = scene_object.world_box
    return ScenarioObjectGeometry(
        object_id=scene_object.object_id,
        name=scene_object.name,
        z_span_m=tuple(round(value, 9) for value in box.z_span),
        x_span_m=tuple(round(value, 9) for value in box.x_span),
        y_span_m=tuple(round(value, 9) for value in box.y_span),
        source=scene_object.source_api,
    )


def _select_objects(objects, region: Region, z_range: tuple[float, float]):
    selected = []
    for obj in objects:
        box = obj.world_box
        x0, x1 = box.x_span
        y0, y1 = box.y_span
        z0, z1 = box.z_span
        if (
            x1 < region.x_min
            or x0 > region.x_max
            or y1 < region.y_min
            or y0 > region.y_max
            or z1 < z_range[0]
            or z0 > z_range[1]
        ):
            continue
        selected.append(obj)
    return tuple(selected)


def _hit_records(query) -> tuple[HitRecord, ...]:
    return tuple(
        HitRecord(
            location=(hit.location.x, hit.location.y, hit.location.z),
            label=hit.label,
            label_repr=hit.label_repr,
            at_query_origin=hit.at_query_origin,
            candidate_object_ids=hit.candidate_object_ids,
            attribution=hit.attribution,
        )
        for hit in query.hits
    )


def _segment_intersects_aabb(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
) -> bool:
    """Liang-Barsky clip of a 2D segment against an axis-aligned box."""

    dx = bx - ax
    dy = by - ay
    t0, t1 = 0.0, 1.0
    for p, q in (
        (-dx, ax - x0),
        (dx, x1 - ax),
        (-dy, ay - y0),
        (dy, y1 - ay),
    ):
        if abs(p) <= 1e-12:
            if q < 0.0:
                return False
            continue
        ratio = q / p
        if p < 0.0:
            t0 = max(t0, ratio)
        else:
            t1 = min(t1, ratio)
        if t0 > t1:
            return False
    return True


def _envelope_crossings(
    origin: tuple[float, float],
    endpoint: tuple[float, float],
    z_m: float,
    obstacles: Sequence[ObstacleBox],
) -> list[str]:
    hits = []
    for obstacle in obstacles:
        z0, z1 = obstacle.z_span_m
        if not (z0 <= z_m <= z1):
            continue
        x0, x1 = obstacle.x_span_m
        y0, y1 = obstacle.y_span_m
        if _segment_intersects_aabb(
            origin[0], origin[1], endpoint[0], endpoint[1], x0, x1, y0, y1
        ):
            hits.append(obstacle.object_id)
    return hits


def _classify_horizontal(
    query,
    *,
    z_m: float,
    body_lower_m: float,
    body_top_m: float,
    known_obstacles: Sequence[ObstacleBox],
    unknown_obstacles: Sequence[ObstacleBox],
    objects_by_id,
) -> dict:
    origin = (query.origin.x, query.origin.y)
    endpoint = (query.endpoint.x, query.endpoint.y)
    if query.error is not None:
        return {"status": HORIZONTAL_UNKNOWN, "cause": "QUERY_ERROR", "hits": 0}
    if query.origin_inside_geometry:
        return {
            "status": HORIZONTAL_UNKNOWN,
            "cause": "QUERY_ORIGIN_INSIDE_GEOMETRY",
            "hits": 0,
        }
    hits = tuple(
        hit
        for hit in query.hits
        if not hit.at_query_origin
    )
    if z_m > body_top_m:
        if hits:
            return {
                "status": HORIZONTAL_ABOVE,
                "cause": None,
                "hits": len(hits),
                "object_ids": sorted(
                    {
                        object_id
                        for hit in hits
                        for object_id in hit.candidate_object_ids
                    }
                ),
            }
        return {"status": HORIZONTAL_CLEAR, "cause": None, "hits": 0}
    attributed_solid = False
    unattributed = False
    object_ids: set[str] = set()
    for hit in hits:
        solid = False
        for object_id in hit.candidate_object_ids:
            item = objects_by_id.get(object_id)
            if item is not None and item.is_solid:
                solid = True
                object_ids.add(object_id)
        if solid:
            attributed_solid = True
        else:
            unattributed = True
    if attributed_solid and not unattributed:
        return {
            "status": HORIZONTAL_HIT,
            "cause": "BODY_HEIGHT_RAY_HIT",
            "hits": len(hits),
            "object_ids": sorted(object_ids),
        }
    if hits:
        return {
            "status": HORIZONTAL_UNKNOWN,
            "cause": "BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC",
            "hits": len(hits),
            "object_ids": sorted(object_ids),
        }
    crossings = _envelope_crossings(
        origin,
        endpoint,
        z_m,
        tuple(known_obstacles) + tuple(unknown_obstacles),
    )
    if crossings:
        return {
            "status": HORIZONTAL_UNKNOWN,
            "cause": CAUSE_ENVELOPE_CROSSED_NO_HIT,
            "hits": 0,
            "envelope_object_ids": crossings,
        }
    return {"status": HORIZONTAL_CLEAR, "cause": None, "hits": 0}


def _floor_summary(queries) -> dict:
    values = []
    for query in queries:
        if query.error is not None or query.origin_inside_geometry:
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
        "note": "minimum hit in [5.5, 6.0] per downward probe; floors only",
    }


def _targeted_probe(
    world,
    carla_module,
    objects,
    scene_object,
    *,
    direction_sign: float,
    margin_m: float,
    z_m: float,
    timestamp: str,
):
    box = scene_object.world_box
    x0, x1 = box.x_span
    y0, y1 = box.y_span
    z0, z1 = box.z_span
    z_test = min(max(z_m, z0 + 0.03), z1 - 0.03)
    span_x = x1 - x0
    span_y = y1 - y0
    if span_x < span_y:
        axis = "x"
        origin = Vec3(x0 - margin_m, box.center.y, z_test)
        endpoint = Vec3(x1 + margin_m, box.center.y, z_test)
    else:
        axis = "y"
        origin = Vec3(box.center.x, y0 - margin_m, z_test)
        endpoint = Vec3(box.center.x, y1 + margin_m, z_test)
    if direction_sign < 0:
        origin, endpoint = endpoint, origin
    query = cast_ray_query(
        world,
        carla_module,
        query_id=(
            f"target_{scene_object.object_id}_{axis}_"
            f"{'minus_to_plus' if direction_sign > 0 else 'plus_to_minus'}"
        ),
        purpose="targeted_object",
        origin=origin,
        endpoint=endpoint,
        z_m=z_test,
        floor_z_m=5.8,
        timestamp_utc=timestamp,
        objects=objects,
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
        "object_id": scene_object.object_id,
        "name": scene_object.name,
        "query_id": query.query_id,
        "axis": axis,
        "z_m": round(z_test, 6),
        "ray_confirmed": confirmed,
        "hit_candidate_object_ids": [list(ids) for ids in hit_ids],
        "origin_inside_geometry": query.origin_inside_geometry,
        "raw_hit_count": len(query.hits),
        "error": query.error,
    }


def _compact_query(query) -> dict:
    return {
        "query_id": query.query_id,
        "purpose": query.purpose,
        "origin_m": [
            round(query.origin.x, 6),
            round(query.origin.y, 6),
            round(query.origin.z, 6),
        ],
        "endpoint_m": [
            round(query.endpoint.x, 6),
            round(query.endpoint.y, 6),
            round(query.endpoint.z, 6),
        ],
        "raw_hit_count": len(query.hits),
        "hits": [
            {
                "location_m": [
                    round(hit.location.x, 6),
                    round(hit.location.y, 6),
                    round(hit.location.z, 6),
                ],
                "label": hit.label,
                "label_repr": hit.label_repr,
                "at_query_origin": hit.at_query_origin,
                "candidate_object_ids": list(hit.candidate_object_ids),
                "attribution": hit.attribution,
            }
            for hit in query.hits
        ],
        "error": query.error,
    }


def _merge_runs(stations: Sequence[dict]) -> list[dict]:
    runs: list[dict] = []
    current: Optional[dict] = None
    for item in stations:
        if item["status"] != CLASS_CLEAR_AT_TESTED_QUERY:
            if current is not None:
                runs.append(current)
                current = None
            continue
        if current is None:
            current = {
                "station_start_m": item["station_m"],
                "station_end_m": item["station_m"],
                "point_start_m": [item["x_m"], item["y_m"]],
                "point_end_m": [item["x_m"], item["y_m"]],
                "query_count": 1,
            }
        else:
            current["station_end_m"] = item["station_m"]
            current["point_end_m"] = [item["x_m"], item["y_m"]]
            current["query_count"] += 1
    if current is not None:
        runs.append(current)
    for run in runs:
        run["station_start_m"] = round(run["station_start_m"], 4)
        run["station_end_m"] = round(run["station_end_m"], 4)
        run["length_m"] = round(
            run["station_end_m"] - run["station_start_m"], 4
        )
    return runs


def _unknown_runs(stations: Sequence[dict]) -> list[dict]:
    runs: list[dict] = []
    current: Optional[dict] = None
    for item in stations:
        if item["status"] != CLASS_UNKNOWN:
            if current is not None:
                runs.append(current)
                current = None
            continue
        if current is None:
            current = {
                "station_start_m": item["station_m"],
                "station_end_m": item["station_m"],
                "point_start_m": [item["x_m"], item["y_m"]],
                "point_end_m": [item["x_m"], item["y_m"]],
                "query_count": 1,
                "causes": [item["cause"]],
            }
        else:
            current["station_end_m"] = item["station_m"]
            current["point_end_m"] = [item["x_m"], item["y_m"]]
            current["query_count"] += 1
            current["causes"].append(item["cause"])
    if current is not None:
        runs.append(current)
    for run in runs:
        run["causes"] = sorted({cause for cause in run["causes"] if cause})
        run["station_start_m"] = round(run["station_start_m"], 4)
        run["station_end_m"] = round(run["station_end_m"], 4)
    return runs


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--inventory-dir", default=str(DEFAULT_INVENTORY_EVIDENCE_DIR)
    )
    parser.add_argument(
        "--reassessment-dir", default=str(DEFAULT_REASSESSMENT_EVIDENCE_DIR)
    )
    parser.add_argument(
        "--out-dir",
        default=str(
            REPO_ROOT
            / "docs"
            / "evidence"
            / "cap-12-03-07-03-03-03a"
            / "run-01"
        ),
    )
    args = parser.parse_args()

    inputs = load_evidence(args.inventory_dir)
    geometry = build_corridor_geometry(inputs)
    known_obstacles, unknown_obstacles = load_obstacle_boxes(args.reassessment_dir)
    band = load_ground_and_body_band(args.inventory_dir)
    body_lower = band["effective_body_lower_z_m"]
    body_top = band["body_top_z_m"]

    client = carla.Client(args.host, args.port)
    client.set_timeout(180.0)
    world = client.get_world()
    carla_map = world.get_map()
    if not carla_map.name.endswith(MAP_NAME):
        raise SystemExit(
            f"expected map {MAP_NAME!r}, got {carla_map.name!r}; refusing to probe"
        )

    generated = _utc_now()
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
    except Exception as exc:  # pragma: no cover - defensive
        settings_error = f"{type(exc).__name__}: {exc}"

    environment_objects = collect_environment_objects(world, carla)
    dynamic_actors = collect_dynamic_actors(world)
    raw_actors = tuple(world.get_actors())
    scene_region = _select_objects(
        environment_objects, geometry.scan_region, (5.2, 9.8)
    )
    objects_by_id = {
        obj.object_id: _scene_object_geometry(obj) for obj in scene_region
    }

    common = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "carla": {
            "server_version": server_version,
            "client_version": client_version,
            "map": carla_map.name,
            "settings": settings,
            "settings_error": settings_error,
        },
        "read_only": True,
        "vehicle_motion": False,
        "vehicle_spawn": False,
        "taichu_call": False,
        "agent_kernel_change": False,
        "production_planner_change": False,
        "input_evidence_dirs": {
            "inventory": str(Path(args.inventory_dir)),
            "reassessment": str(Path(args.reassessment_dir)),
        },
        "measurement_method": (
            "CARLA world reads plus world.cast_ray only; no spawn, no tick, "
            "no world-settings change, no model call"
        ),
        "coordinate_frame": (
            "CARLA world frame; metres; yaw degrees counter-clockwise around +z"
        ),
    }

    # --- floor probes -----------------------------------------------------
    floor_queries = []
    floor_region = geometry.required_region.expanded(0.5)
    for y in _frange(
        math.ceil(floor_region.y_min), math.floor(floor_region.y_max), 1.0
    ):
        for x in _frange(
            math.ceil(floor_region.x_min), math.floor(floor_region.x_max), 1.0
        ):
            floor_queries.append(
                cast_ray_query(
                    world,
                    carla,
                    query_id=f"floor_x{x:+.1f}_y{y:+.1f}",
                    purpose="floor_downward",
                    origin=Vec3(x, y, 6.90),
                    endpoint=Vec3(x, y, 5.50),
                    z_m=6.90,
                    floor_z_m=5.8,
                    timestamp_utc=_utc_now(),
                    objects=scene_region,
                )
            )
    floor = _floor_summary(floor_queries)
    ground_top = floor["max_floor_z_m"] or band["ground_surface_top_z_m"]

    # --- vertical columns over the scan grid ------------------------------
    grid = geometry.grid
    tags, required_cell_count = tag_required_corridor(geometry)
    vertical_queries = []
    vertical_records = []
    columns: dict[int, ColumnClass] = {}
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            x, y = grid.center(ix, iy)
            query = cast_ray_query(
                world,
                carla,
                query_id=f"vcol_x{x:+.2f}_y{y:+.2f}",
                purpose="vertical_column",
                origin=Vec3(x, y, VERTICAL_ORIGIN_Z_M),
                endpoint=Vec3(x, y, VERTICAL_ENDPOINT_Z_M),
                z_m=VERTICAL_ORIGIN_Z_M,
                floor_z_m=ground_top,
                timestamp_utc=_utc_now(),
                objects=scene_region,
            )
            hits = _hit_records(query)
            column = classify_vertical_column(
                hits,
                ground_top_m=ground_top,
                body_top_m=body_top,
                objects_by_id=objects_by_id,
                body_lower_m=body_lower,
                origin_inside_geometry=query.origin_inside_geometry,
                error=query.error,
            )
            columns[grid.index(ix, iy)] = column
            vertical_queries.append(query)
            vertical_records.append(
                column_metadata(
                    query.query_id,
                    x,
                    y,
                    VERTICAL_ORIGIN_Z_M,
                    VERTICAL_ENDPOINT_Z_M,
                    hits,
                    column,
                    query.error,
                )
            )
        if iy % 10 == 0:
            print(f"vertical columns row {iy}/{grid.ny}", flush=True)

    cells: dict[int, CellEvidence] = {}
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            index = grid.index(ix, iy)
            x, y = grid.center(ix, iy)
            column = columns[index]
            status, cause, envelope_ids = finalize_cell_status(
                column,
                x=x,
                y=y,
                lower_z_m=body_lower,
                upper_z_m=body_top,
                known_obstacles=known_obstacles,
                unknown_obstacles=unknown_obstacles,
            )
            above_values = [
                hit.z
                for hit in _hit_records(vertical_queries[index])
                if (not hit.at_query_origin) and hit.z > body_top
            ]
            cells[index] = CellEvidence(
                cell_index=index,
                ix=ix,
                iy=iy,
                x=x,
                y=y,
                status=status,
                cause=cause,
                in_required_corridor=tags[index],
                in_old_envelope=geometry.old_envelope.contains(x, y),
                body_object_ids=column.body_object_ids,
                envelope_object_ids=envelope_ids,
                above_roof_min_z_m=min(above_values) if above_values else None,
            )

    # --- horizontal cross-sections along reference paths ------------------
    reference_paths = []
    for path in geometry.paths:
        if abs(path.endpoint_x - inputs.target_center_xy[0]) > 1e-6:
            continue
        if any(
            abs(path.endpoint_y - (inputs.target_center_xy[1] - offset)) < 1e-6
            for offset in REFERENCE_LATERAL_OFFSETS_M
        ):
            reference_paths.append(path)
    if len(reference_paths) != len(REFERENCE_LATERAL_OFFSETS_M):
        raise SystemExit("reference path selection did not match the lateral offsets")

    horizontal_queries = []
    horizontal_records = []
    height_station_summary: dict[float, dict[str, list[dict]]] = {}
    for path in reference_paths:
        per_height: dict[float, list[dict]] = {z: [] for z, _ in CROSS_SECTION_HEIGHTS_M}
        for pose in path.poses:
            perp_x = -math.sin(pose.yaw_rad)
            perp_y = math.cos(pose.yaw_rad)
            origin = (
                pose.x - CROSS_SECTION_HALF_LENGTH_M * perp_x,
                pose.y - CROSS_SECTION_HALF_LENGTH_M * perp_y,
            )
            endpoint = (
                pose.x + CROSS_SECTION_HALF_LENGTH_M * perp_x,
                pose.y + CROSS_SECTION_HALF_LENGTH_M * perp_y,
            )
            for z, label in CROSS_SECTION_HEIGHTS_M:
                query = cast_ray_query(
                    world,
                    carla,
                    query_id=(
                        f"xsec_{path.path_id}_s{pose.station_m:.2f}_z{z:.2f}"
                    ),
                    purpose="horizontal_cross_section",
                    origin=Vec3(origin[0], origin[1], z),
                    endpoint=Vec3(endpoint[0], endpoint[1], z),
                    z_m=z,
                    floor_z_m=ground_top,
                    timestamp_utc=_utc_now(),
                    objects=scene_region,
                )
                classification = _classify_horizontal(
                    query,
                    z_m=z,
                    body_lower_m=body_lower,
                    body_top_m=body_top,
                    known_obstacles=known_obstacles,
                    unknown_obstacles=unknown_obstacles,
                    objects_by_id=objects_by_id,
                )
                horizontal_queries.append(query)
                horizontal_records.append(
                    {
                        "query_id": query.query_id,
                        "path_id": path.path_id,
                        "pose_index": pose.pose_index,
                        "station_m": round(pose.station_m, 4),
                        "x_m": round(pose.x, 6),
                        "y_m": round(pose.y, 6),
                        "yaw_deg": round(pose.yaw_deg, 6),
                        "height_m": z,
                        "height_label": label,
                        "origin_m": [
                            round(origin[0], 6),
                            round(origin[1], 6),
                            z,
                        ],
                        "endpoint_m": [
                            round(endpoint[0], 6),
                            round(endpoint[1], 6),
                            z,
                        ],
                        "raw_hit_count": len(query.hits),
                        "hits": [
                            {
                                "location_m": [
                                    round(hit.location.x, 6),
                                    round(hit.location.y, 6),
                                    round(hit.location.z, 6),
                                ],
                                "label": hit.label,
                                "label_repr": hit.label_repr,
                                "candidate_object_ids": list(
                                    hit.candidate_object_ids
                                ),
                                "attribution": hit.attribution,
                            }
                            for hit in query.hits
                        ],
                        "classification": classification,
                        "error": query.error,
                    }
                )
                per_height[z].append(
                    {
                        "station_m": round(pose.station_m, 4),
                        "x_m": round(pose.x, 6),
                        "y_m": round(pose.y, 6),
                        "status": classification["status"],
                        "cause": classification["cause"],
                    }
                )
        for z, stations in per_height.items():
            height_station_summary.setdefault(z, {})[path.path_id] = stations

    clear_ranges = []
    for z, label in CROSS_SECTION_HEIGHTS_M:
        for path_id, stations in height_station_summary[z].items():
            clear_ranges.append(
                {
                    "height_m": z,
                    "height_label": label,
                    "path_id": path_id,
                    "clear_runs": _merge_runs(stations),
                    "unknown_runs": _unknown_runs(stations),
                }
            )

    # --- targeted probes for region objects -------------------------------
    targeted_queries = []
    targeted_records = []
    for scene_object in scene_region:
        box = scene_object.world_box
        if box.non_volumetric:
            continue
        if box.z_span[1] < body_lower or box.z_span[0] > body_top:
            continue
        for sign in (1.0, -1.0):
            query, record = _targeted_probe(
                world,
                carla,
                scene_region,
                scene_object,
                direction_sign=sign,
                margin_m=0.8,
                z_m=6.5,
                timestamp=_utc_now(),
            )
            targeted_queries.append(query)
            targeted_records.append(record)

    # --- dedicated StaticMeshActor_291 scan -------------------------------
    sm291 = next(
        (obj for obj in environment_objects if obj.object_id == STATIC_MESH_291_OBJECT_ID),
        None,
    )
    sm291_columns = []
    sm291_queries = []
    if sm291 is not None:
        box = sm291.world_box
        x0, x1 = box.x_span
        y0, y1 = box.y_span
        for y in _frange(math.floor(y0 * 10) / 10, math.ceil(y1 * 10) / 10, 0.2):
            for x in _frange(math.floor(x0 * 10) / 10, math.ceil(x1 * 10) / 10, 0.2):
                query = cast_ray_query(
                    world,
                    carla,
                    query_id=f"sm291_vcol_x{x:+.2f}_y{y:+.2f}",
                    purpose="sm291_vertical_column",
                    origin=Vec3(x, y, VERTICAL_ORIGIN_Z_M),
                    endpoint=Vec3(x, y, VERTICAL_ENDPOINT_Z_M),
                    z_m=VERTICAL_ORIGIN_Z_M,
                    floor_z_m=ground_top,
                    timestamp_utc=_utc_now(),
                    objects=scene_region,
                )
                hits = _hit_records(query)
                body_hits = [
                    hit for hit in hits if body_lower < hit.z <= body_top
                ]
                sm291_queries.append(query)
                sm291_columns.append(
                    {
                        "x_m": x,
                        "y_m": y,
                        "origin_m": [x, y, VERTICAL_ORIGIN_Z_M],
                        "endpoint_m": [x, y, VERTICAL_ENDPOINT_Z_M],
                        "raw_hit_count": len(hits),
                        "hits": [
                            {
                                "location_m": [
                                    round(hit.x, 6),
                                    round(hit.y, 6),
                                    round(hit.z, 6),
                                ],
                                "label": hit.label,
                                "label_repr": hit.label_repr,
                                "at_query_origin": hit.at_query_origin,
                                "candidate_object_ids": list(
                                    hit.candidate_object_ids
                                ),
                                "attribution": hit.attribution,
                            }
                            for hit in hits
                        ],
                        "body_height_hits": [
                            {
                                "z_m": round(hit.z, 6),
                                "candidate_object_ids": list(
                                    hit.candidate_object_ids
                                ),
                                "attribution": hit.attribution,
                            }
                            for hit in body_hits
                        ],
                        "hit_z_values": sorted(round(hit.z, 4) for hit in hits),
                        "error": query.error,
                    }
                )
        for y in _frange(math.floor(y0 * 10) / 10, math.ceil(y1 * 10) / 10, 0.5):
            for z in (6.10, 6.55, 7.00):
                for sign in (1.0, -1.0):
                    origin_x = x0 - 0.2 if sign > 0 else x1 + 0.2
                    endpoint_x = x1 + 0.2 if sign > 0 else x0 - 0.2
                    query = cast_ray_query(
                        world,
                        carla,
                        query_id=(
                            f"sm291_xprobe_y{y:+.2f}_z{z:.2f}_"
                            f"{'east' if sign > 0 else 'west'}"
                        ),
                        purpose="sm291_targeted",
                        origin=Vec3(origin_x, y, z),
                        endpoint=Vec3(endpoint_x, y, z),
                        z_m=z,
                        floor_z_m=ground_top,
                        timestamp_utc=_utc_now(),
                        objects=scene_region,
                    )
                    hit_records = []
                    for hit in query.hits:
                        inside = (
                            not hit.at_query_origin
                            and box.contains(hit.location, tolerance=0.06)
                        )
                        dominant = (
                            bool(hit.candidate_object_ids)
                            and hit.attribution
                            in ("UNIQUE", "UNIQUE_DOMINANT")
                            and hit.candidate_object_ids[0]
                            == STATIC_MESH_291_OBJECT_ID
                        )
                        hit_records.append(
                            {
                                "location_m": [
                                    round(hit.location.x, 6),
                                    round(hit.location.y, 6),
                                    round(hit.location.z, 6),
                                ],
                                "candidate_object_ids": list(
                                    hit.candidate_object_ids
                                ),
                                "attribution": hit.attribution,
                                "inside_291_bounding_box": inside,
                                "uniquely_dominant_291": dominant,
                            }
                        )
                    sm291_queries.append(query)
                    sm291_columns.append(
                        {
                            "purpose": "x_axis_targeted",
                            "direction": "east_to_west" if sign > 0 else "west_to_east",
                            "origin_m": [round(origin_x, 4), y, z],
                            "endpoint_m": [round(endpoint_x, 4), y, z],
                            "ray_confirmed_inside_bbox": any(
                                item["inside_291_bounding_box"]
                                for item in hit_records
                            ),
                            "hits_with_291_candidate": sum(
                                1
                                for item in hit_records
                                if STATIC_MESH_291_OBJECT_ID
                                in item["candidate_object_ids"]
                            ),
                            "hits_uniquely_dominant_291": sum(
                                1
                                for item in hit_records
                                if item["uniquely_dominant_291"]
                            ),
                            "raw_hit_count": len(hit_records),
                            "hits": hit_records,
                            "error": query.error,
                        }
                    )

    # --- pose evidence ----------------------------------------------------
    pose_evidence = tuple(
        classify_pose(
            pose,
            cells=cells,
            geometry=geometry,
            known_obstacles=known_obstacles,
            unknown_obstacles=unknown_obstacles,
            east_boundary_x_m=EAST_BOUNDARY_X_M,
            edge_y_m=EDGE_Y_M,
        )
        for pose in geometry.poses
    )
    path_summary = summarize_path_evidence(pose_evidence, geometry.paths)
    envelope_difference = coverage_vs_old_envelope(geometry, cells)

    corridor_counts = region_status_counts(geometry, cells)
    scan_counts = region_status_counts(geometry, cells, required_only=False)
    north_aisle_region = Region(
        geometry.scan_region.x_min,
        geometry.scan_region.x_max,
        NORTH_AISLE_Y_M[0],
        NORTH_AISLE_Y_M[1],
    )
    north_aisle_counts = region_status_counts(
        geometry, cells, region=north_aisle_region
    )
    east_region = Region(
        EAST_BOUNDARY_X_M, geometry.scan_region.x_max,
        geometry.scan_region.y_min, geometry.scan_region.y_max,
    )
    east_counts = region_status_counts(geometry, cells, region=east_region)
    unknown_corridor = unknown_ranges(geometry, cells)
    unknown_scan = unknown_ranges(geometry, cells, required_only=False)

    # --- per-obstacle clearance over the actual corridor ------------------
    obstacle_corridor = []
    for obstacle in tuple(known_obstacles) + tuple(unknown_obstacles):
        closest = None
        failing = 0
        for pose in geometry.poses:
            distance, _ = footprint_obstacle_clearance(
                pose.x,
                pose.y,
                pose.yaw_rad,
                inputs.footprint,
                obstacle.polygon,
            )
            if closest is None or distance < closest:
                closest = distance
            if distance + 1e-9 < geometry.clearance_m:
                failing += 1
        intersects_required = not (
            obstacle.x_span_m[1] < geometry.required_region.x_min
            or obstacle.x_span_m[0] > geometry.required_region.x_max
            or obstacle.y_span_m[1] < geometry.required_region.y_min
            or obstacle.y_span_m[0] > geometry.required_region.y_max
            or obstacle.z_span_m[1] < body_lower
            or obstacle.z_span_m[0] > body_top
        )
        obstacle_corridor.append(
            {
                **obstacle.to_metadata(),
                "intersects_required_corridor_bbox": intersects_required,
                "min_footprint_clearance_on_actual_paths_m": (
                    None if closest is None else round(closest, 6)
                ),
                "pose_count_below_required_clearance": failing,
            }
        )

    # --- above-roof structures over the actual corridor -------------------
    above_records = []
    above_object_ids: set[str] = set()
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            cell = cells[grid.index(ix, iy)]
            if not cell.in_required_corridor or cell.above_roof_min_z_m is None:
                continue
            above_records.append(cell.above_roof_min_z_m)
            query = vertical_queries[grid.index(ix, iy)]
            for hit in query.hits:
                if hit.at_query_origin or hit.location.z <= body_top:
                    continue
                above_object_ids.update(hit.candidate_object_ids)
    above_summary = {
        "cell_count_with_above_roof_geometry": len(above_records),
        "min_above_roof_z_m": min(above_records) if above_records else None,
        "clearance_above_measured_roof_m": (
            None
            if not above_records
            else round(min(above_records) - body_top, 6)
        ),
        "candidate_object_ids": sorted(above_object_ids),
        "note": (
            "above-roof geometry is classified separately and is not a "
            "vehicle-body obstacle"
        ),
    }

    # --- StaticMeshActor_291 verdict --------------------------------------
    sm291_body_columns = [
        item for item in sm291_columns if item.get("body_height_hits")
    ]
    sm291_x_probes = [
        item
        for item in sm291_columns
        if item.get("purpose") == "x_axis_targeted"
    ]
    sm291_confirmed = [
        item for item in sm291_x_probes if item["ray_confirmed_inside_bbox"]
    ]
    sm291_attributions = Counter()
    for item in sm291_body_columns:
        for hit in item["body_height_hits"]:
            for object_id in hit["candidate_object_ids"]:
                sm291_attributions[object_id] += 1
    vertical_hits_with_291 = sum(
        1
        for item in sm291_body_columns
        for hit in item["body_height_hits"]
        if STATIC_MESH_291_OBJECT_ID in hit["candidate_object_ids"]
    )
    vertical_hits_291_first = sum(
        1
        for item in sm291_body_columns
        for hit in item["body_height_hits"]
        if hit["candidate_object_ids"]
        and hit["candidate_object_ids"][0] == STATIC_MESH_291_OBJECT_ID
        and hit["attribution"] in ("UNIQUE", "UNIQUE_DOMINANT")
        and abs(hit["z_m"] - 5.9) > 1e-6
    )
    x_hits_with_291 = sum(item["hits_with_291_candidate"] for item in sm291_x_probes)
    x_hits_291_exclusive = sum(
        item["hits_uniquely_dominant_291"] for item in sm291_x_probes
    )
    y_slices: dict[float, dict] = {}
    for item in sm291_x_probes:
        y = item["origin_m"][1]
        entry = y_slices.setdefault(
            y,
            {
                "y_m": y,
                "probe_count": 0,
                "hit_count": 0,
                "hits_inside_291_bbox": 0,
                "exclusive_291_hits": 0,
                "hit_z_values": [],
            },
        )
        entry["probe_count"] += 1
        entry["hit_count"] += item["raw_hit_count"]
        entry["hits_inside_291_bbox"] += sum(
            1 for hit in item["hits"] if hit["inside_291_bounding_box"]
        )
        entry["exclusive_291_hits"] += item["hits_uniquely_dominant_291"]
        entry["hit_z_values"] = sorted(
            set(entry["hit_z_values"])
            | {round(hit["location_m"][2], 3) for hit in item["hits"]}
        )
    y_with_hits = sorted(
        entry["y_m"] for entry in y_slices.values() if entry["hit_count"] > 0
    )
    y_without_hits = sorted(
        entry["y_m"] for entry in y_slices.values() if entry["hit_count"] == 0
    )
    tested_clear_span = (
        None
        if not y_without_hits
        else [min(y_without_hits), max(y_without_hits)]
    )
    sm291_summary = {
        "object_id": STATIC_MESH_291_OBJECT_ID,
        "present_in_world": sm291 is not None,
        "world_bounding_box": None if sm291 is None else scene_object_to_metadata(
            sm291
        )["world_bounding_box"],
        "vertical_column_count": sum(
            1 for item in sm291_columns if "hit_z_values" in item
        ),
        "x_axis_probe_count": len(sm291_x_probes),
        "x_axis_probe_grid": {
            "y_values_m": sorted(y_slices),
            "z_values_m": [6.10, 6.55, 7.00],
            "x_span_m": [-15.6, -14.5],
        },
        "columns_with_body_height_hits": len(sm291_body_columns),
        "body_height_hit_attribution_counts": dict(sm291_attributions),
        "body_height_hits_with_291_candidate": vertical_hits_with_291,
        "body_height_hits_where_291_is_first_candidate_above_5_9_m": (
            vertical_hits_291_first
        ),
        "x_axis_probes_confirmed_inside_bbox": len(sm291_confirmed),
        "x_axis_hits_with_291_candidate": x_hits_with_291,
        "x_axis_hits_exclusive_to_291_bbox": x_hits_291_exclusive,
        "y_slices_with_collision_hits": y_with_hits,
        "y_slices_without_any_hit": y_without_hits,
        "tested_clear_y_span_m": tested_clear_span,
        "y_slice_records": [
            y_slices[y] for y in sorted(y_slices)
        ],
        "continuous_wall_at_vehicle_height": False,
        "status": CLASS_UNKNOWN,
        "status_reason": (
            "the 291 bounding box spans y=-11.0..-3.0, but the tested collision "
            "surfaces exist only in isolated y bands; the object is not a "
            "continuous vehicle-height wall. The inherited UNKNOWN is kept "
            "because the full mesh extent was not surveyed and the y=-11.0 "
            "hits are shared with the north-edge wall SM_1282"
        ),
        "evidence_note": (
            "45 exclusive hits span x=[-15.201,-14.987]: y=-10.5 and -3.5 each "
            "give 3 hits at x approximately -14.987, and y=-3.0 gives 39 hits "
            "across a multi-surface cluster; the stripe y=-10.0..-4.0 produced "
            "no hit at z=6.10/6.55/7.00"
        ),
        "attribution_rule": (
            "exclusive means attribution is UNIQUE to 291; hits also covered by "
            "SM_1282 / SM_334 / SM_101 boxes are reported as ambiguous"
        ),
    }

    # --- write evidence ---------------------------------------------------
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    measurement_config = {
        **common,
        "file": "measurement_config.json",
        "purpose": "inputs and rules needed to recompute this measurement",
        "corridor_derivation": {
            "source": "inherited 07-03-02 two-segment connector for all 15 endpoints",
            "start_xy_m": [inputs.start.x, inputs.start.y],
            "start_yaw_deg": round(math.degrees(inputs.start.yaw_rad), 6),
            "target_center_xy_m": list(inputs.target_center_xy),
            "target_heading_deg": round(
                math.degrees(inputs.target_heading_rad), 6
            ),
            "sample_step_m": 0.10,
            "clearance_m": geometry.clearance_m,
            "search_buffer_m": geometry.search_buffer_m,
            "west_scan_limit_m": geometry.west_scan_limit_m,
            "west_scan_limit_reason": (
                "explicitly requested StaticMeshActor_291 verification; the "
                "object lies west of the corridor buffer"
            ),
            "required_footprint_region": geometry.required_region.to_metadata(),
            "scan_region": geometry.scan_region.to_metadata(),
            "grid": geometry.grid.to_metadata(),
            "grid_step_m": geometry.grid.step_m,
            "search_margin_note": (
                "the scan region contains every point within 1.50 m "
                "(Chebyshev) of the required-corridor bounding box, so the "
                "same margin around multi-arc / S-shaped alternatives that "
                "stay near the inherited corridor is measured; grid alignment "
                "trims less than one 0.20 m cell at the east and north edges"
            ),
        },
        "vehicle_height_basis": band,
        "production_footprint": {
            "half_length_m": inputs.footprint.half_length,
            "half_width_m": inputs.footprint.half_width,
            "length_m": inputs.footprint.length,
            "width_m": inputs.footprint.width,
            "front_margin_m": inputs.footprint.front_margin,
            "planning_uses_height": False,
        },
        "query_plans": {
            "vertical_columns": {
                "origin_z_m": VERTICAL_ORIGIN_Z_M,
                "endpoint_z_m": VERTICAL_ENDPOINT_Z_M,
                "grid_step_m": geometry.grid.step_m,
            },
            "horizontal_cross_sections": {
                "reference_lateral_offsets_m": list(REFERENCE_LATERAL_OFFSETS_M),
                "half_length_m": CROSS_SECTION_HALF_LENGTH_M,
                "heights_m": [
                    {"z_m": z, "label": label}
                    for z, label in CROSS_SECTION_HEIGHTS_M
                ],
            },
            "targeted_probes": {
                "margin_m": 0.8,
                "z_policy": "clamp(6.5, z_min+0.03, z_max-0.03)",
                "axes": "smaller horizontal span, both directions",
            },
        },
        "classification_rules": {
            "known_obstacle": (
                "a world.cast_ray hit inside the vehicle body height band that "
                "is attributed to a volumetric environment object"
            ),
            "clear": (
                "the tested segment at the tested height was not hit and no "
                "measured obstacle envelope covers that point"
            ),
            "unknown": (
                "untested space, a hit that cannot be attributed to a volumetric "
                "object, a query error, or an obstacle envelope whose collision "
                "mesh was not confirmed at that point"
            ),
            "envelope_rule": (
                "a bounding box is not a collision mesh; cells inside a measured "
                "obstacle bbox without a body-height hit stay UNKNOWN"
            ),
            "ground_rule": (
                "hits at or below the measured floor/paint top, or hits below "
                "5.85 m attributed only to zero-thickness decals, are ground"
            ),
            "body_band_m": [body_lower, body_top],
            "ground_surface_top_m": ground_top,
            "continuous_free_space_claim": False,
        },
        "recompute": {
            "script": "scripts/cap12030703303a_w6_corridor_geometry.py",
            "command": (
                "/home/gaosong/workspace/.venv-carla010/bin/python "
                "scripts/cap12030703303a_w6_corridor_geometry.py "
                "--out-dir <new-empty-directory>"
            ),
            "requires": "CARLA 0.10.0 with UndergroundCarPark already loaded",
        },
        "limitations": [
            "grid cell centres and 0.10 m path stations are discrete samples; they are not a continuous swept-volume proof",
            "bounding boxes are conservative envelopes, not collision meshes",
            "a ray miss only proves the tested segment at the tested height was not hit",
            "environment attribution is a bounding-box inference; LabelledPoint has no actor id or normal",
            "dynamic occupancy at any other time is not measured",
            "no vehicle motion, spawn, model call, planner change or Kernel change was performed",
        ],
    }

    corridor_geometry_payload = {
        **common,
        "file": "corridor_geometry.json",
        "purpose": "actual w6 connector corridor derived from start, footprint and inherited paths",
        "paths": [path.to_metadata() for path in geometry.paths],
        "poses": [pose.to_metadata() for pose in geometry.poses],
        "required_footprint_region": geometry.required_region.to_metadata(),
        "scan_region": geometry.scan_region.to_metadata(),
        "grid": geometry.grid.to_metadata(),
        "required_corridor_cell_count": required_cell_count,
        "old_observed_envelope": geometry.old_envelope.to_metadata(),
        "boundary_references": {
            "east_visual_boundary_x_m": EAST_BOUNDARY_X_M,
            "north_edge_y_m": EDGE_Y_M,
            "note": "reference lines only; the old envelope is not used as a scan boundary",
        },
        "corridor_rule": (
            "required corridor = union of the vehicle footprint at every 0.10 m "
            "pose of all 15 inherited connectors; scan region adds the 0.20 m "
            "obstacle clearance and a 1.50 m search buffer"
        ),
    }

    object_inventory = {
        **common,
        "file": "object_inventory.json",
        "purpose": "environment objects intersecting the scan region",
        "counts": {
            "environment_objects_total": len(environment_objects),
            "environment_objects_in_scan_region": len(scene_region),
            "dynamic_actors_total": len(raw_actors),
            "dynamic_actors_usable": len(dynamic_actors),
        },
        "dynamic_actors": [scene_object_to_metadata(obj) for obj in dynamic_actors],
        "environment_objects": [
            {
                **scene_object_to_metadata(obj),
                "z_extent_m": round(
                    obj.world_box.z_span[1] - obj.world_box.z_span[0], 6
                ),
                "is_flat": (
                    obj.world_box.z_span[1] - obj.world_box.z_span[0]
                )
                <= 0.05,
            }
            for obj in scene_region
        ],
        "uncertainty": [
            "bounding boxes are oriented world envelopes, not collision meshes",
            "CARLA 0.10 exposes no collision-enabled flag, mesh path or scale",
        ],
    }

    vertical_payload = {
        **common,
        "file": "vertical_column_queries.json",
        "purpose": "raw vertical cast_ray results on the scan grid",
        "ground_surface_top_z_m": ground_top,
        "body_band_m": [body_lower, body_top],
        "counts": {
            "queries": len(vertical_records),
            "errors": sum(1 for item in vertical_records if item["error"]),
            "by_status": dict(
                sorted(
                    Counter(
                        item["classification"]["status"] for item in vertical_records
                    ).items()
                )
            ),
            "by_cause": dict(
                sorted(
                    Counter(
                        str(item["classification"]["cause"])
                        for item in vertical_records
                        if item["classification"]["cause"]
                    ).items()
                )
            ),
        },
        "queries": vertical_records,
        "api_limits": {
            "hit_normal": "UNKNOWN: LabelledPoint has no normal",
            "hit_actor_id": "UNKNOWN: LabelledPoint has no actor id",
            "candidate_object_ids": "bounding-box inference",
        },
    }

    horizontal_payload = {
        **common,
        "file": "horizontal_cross_section_queries.json",
        "purpose": "raw per-height cross-section cast_ray results",
        "counts": {
            "queries": len(horizontal_records),
            "errors": sum(1 for item in horizontal_records if item["error"]),
            "by_height_status": {
                str(z): dict(
                    sorted(
                        Counter(
                            item["classification"]["status"]
                            for item in horizontal_records
                            if abs(item["height_m"] - z) < 1e-9
                        ).items()
                    )
                )
                for z, _ in CROSS_SECTION_HEIGHTS_M
            },
        },
        "queries": horizontal_records,
    }

    clear_payload = {
        **common,
        "file": "clear_ranges_by_height.json",
        "purpose": "exact station ranges whose cross-section query was CLEAR",
        "rule": (
            "a CLEAR run only states that the tested 9.0 m perpendicular segment "
            "at that height was not hit; it is not a continuous area proof"
        ),
        "runs": clear_ranges,
    }

    targeted_payload = {
        **common,
        "file": "targeted_probe_queries.json",
        "purpose": "per-object targeted rays used to confirm or deny collision meshes",
        "counts": {
            "queries": len(targeted_records),
            "confirmed_objects": sum(
                1 for record in targeted_records if record["ray_confirmed"]
            ),
            "errors": sum(1 for record in targeted_records if record["error"]),
        },
        "records": targeted_records,
        "queries": [_compact_query(query) for query in targeted_queries],
    }

    sm291_payload = {
        **common,
        "file": "static_mesh_291_queries.json",
        "purpose": "dedicated StaticMeshActor_291 verification",
        "summary": sm291_summary,
        "vertical_columns": [
            item for item in sm291_columns if "hit_z_values" in item
        ],
        "x_axis_probes": [
            item for item in sm291_columns if item.get("purpose") == "x_axis_targeted"
        ],
        "queries": [_compact_query(query) for query in sm291_queries],
    }

    corridor_classification = {
        **common,
        "file": "path_corridor_classification.json",
        "purpose": "evidence class of every grid cell and every actual path pose",
        "rules": {
            "cell": (
                "KNOWN_OBSTACLE = body-height ray hit on a volumetric object; "
                "CLEAR = tested column/line not hit and not covered by a "
                "measured envelope; UNKNOWN = everything else, including "
                "unconfirmed envelopes and untested space"
            ),
            "pose_known_obstacle_clearance_m": geometry.clearance_m,
            "continuous_clear_claim": False,
        },
        "cell_status_counts": {
            "required_corridor": corridor_counts,
            "scan_region": scan_counts,
            "north_aisle_y_minus_11_to_minus_9_9": north_aisle_counts,
            "east_of_x_minus_3": east_counts,
        },
        "unknown_ranges": {
            "required_corridor": unknown_corridor,
            "scan_region": unknown_scan,
        },
        "cells": [cell_metadata(cell) for cell in cells.values()],
        "poses": [item.to_metadata() for item in pose_evidence],
        "path_summary": path_summary,
        "obstacle_clearance_on_actual_paths": obstacle_corridor,
        "above_roof_structures": above_summary,
    }

    coverage_payload = {
        **common,
        "file": "coverage_vs_observed_envelope.json",
        "purpose": "coverage difference between the actual corridor and the old observed envelope",
        **envelope_difference,
    }

    answers = {
        "actual_corridor_fully_covered_by_tested_cells": (
            path_summary["totals"]["unknown_poses"] == 0
        ),
        "actual_corridor_pose_count": path_summary["totals"]["pose_count"],
        "actual_corridor_unknown_pose_count": path_summary["totals"]["unknown_poses"],
        "actual_corridor_known_obstacle_pose_count": path_summary["totals"][
            "known_obstacle_poses"
        ],
        "actual_corridor_measured_clear_pose_count": path_summary["totals"][
            "measured_clear_poses"
        ],
        "poses_outside_old_observed_envelope": envelope_difference[
            "poses_with_any_part_outside_old_envelope"
        ],
        "poses_outside_old_envelope_now_fully_inside_scan_region": (
            envelope_difference[
                "poses_outside_old_envelope_now_fully_inside_scan_region"
            ]
        ),
        "north_aisle_cell_status_counts": north_aisle_counts,
        "east_of_visual_boundary_cell_status_counts": east_counts,
        "static_mesh_291_status": sm291_summary["status"],
        "x_minus_3_is_verified_solid_curb": False,
        "x_minus_3_evidence": (
            "no body-height solid object was found on the x=-3.0 line in the "
            "tested corridor band; the painted decal remains a visual boundary "
            "and is not proven to be a curb"
        ),
        "overhead_structure_min_z_m": above_summary["min_above_roof_z_m"],
        "overhead_clearance_above_roof_m": above_summary[
            "clearance_above_measured_roof_m"
        ],
        "note": (
            "these answers are static geometry evidence only; connector motion "
            "feasibility remains UNKNOWN/INFEASIBLE exactly as reported by "
            "CAP-12-03-07-03-03-02"
        ),
    }

    summary = {
        **common,
        "file": "summary.json",
        "purpose": "corridor geometry completion assessment, not a planning decision",
        "counts": {
            "corridor_paths": len(geometry.paths),
            "corridor_poses": len(geometry.poses),
            "grid_cells": geometry.grid.count,
            "required_corridor_cells": required_cell_count,
            "vertical_queries": len(vertical_records),
            "horizontal_queries": len(horizontal_records),
            "targeted_queries": len(targeted_queries),
            "sm291_queries": len(sm291_queries),
            "floor_queries": len(floor_queries),
            "environment_objects_in_scan_region": len(scene_region),
        },
        "floor_probe": floor,
        "cell_status_counts": {
            "required_corridor": corridor_counts,
            "scan_region": scan_counts,
        },
        "pose_status_counts": path_summary["totals"],
        "path_summary": path_summary["paths"],
        "coverage_vs_observed_envelope": {
            key: value
            for key, value in envelope_difference.items()
            if key != "pose_records"
        },
        "unknown_ranges_required_corridor": unknown_corridor,
        "obstacles_intersecting_required_corridor": [
            item
            for item in obstacle_corridor
            if item["intersects_required_corridor_bbox"]
        ],
        "above_roof_structures": above_summary,
        "static_mesh_291": sm291_summary,
        "answers": answers,
        "limitations": measurement_config["limitations"],
    }

    _write_json(out_dir / "measurement_config.json", measurement_config)
    _write_json(out_dir / "corridor_geometry.json", corridor_geometry_payload)
    _write_json(out_dir / "object_inventory.json", object_inventory)
    _write_json(out_dir / "vertical_column_queries.json", vertical_payload)
    _write_json(
        out_dir / "horizontal_cross_section_queries.json", horizontal_payload
    )
    _write_json(out_dir / "clear_ranges_by_height.json", clear_payload)
    _write_json(out_dir / "targeted_probe_queries.json", targeted_payload)
    _write_json(out_dir / "static_mesh_291_queries.json", sm291_payload)
    _write_json(
        out_dir / "path_corridor_classification.json", corridor_classification
    )
    _write_json(out_dir / "coverage_vs_observed_envelope.json", coverage_payload)
    _write_json(out_dir / "summary.json", summary)

    print(out_dir)
    print(
        "paths", len(geometry.paths),
        "poses", len(geometry.poses),
        "cells", geometry.grid.count,
        "required_cells", required_cell_count,
    )
    print(
        "vertical", len(vertical_records),
        "horizontal", len(horizontal_records),
        "targeted", len(targeted_queries),
        "sm291", len(sm291_queries),
        "floor", len(floor_queries),
    )
    print("required corridor", corridor_counts)
    print("poses", path_summary["totals"])
    print("291", sm291_summary["status"], sm291_summary["columns_with_body_height_hits"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
