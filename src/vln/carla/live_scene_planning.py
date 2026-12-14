"""CAP-15-02-04-01: CARLA-free helpers for the live scene planning run.

The runnable script owns the CARLA client and the ego lifecycle; this module
holds only the deterministic, CARLA-free conversion/audit pieces so they can
be tested without a simulator:

* :func:`body_obstacles` - live body-height measured objects -> the existing
  ``Obstacle`` plan-view contract (UNKNOWN/NON-BODY objects are not promoted);
* :func:`boundary_traceability` - measured bay boundaries/wheel stops matched
  to the live scene objects they came from;
* :func:`corridor_collision_audit` - whether measured collision segments and
  live body objects are represented in the captured occupancy grid;
* :func:`path_constraint_audit` - whether a planned path comes within the
  required clearance of a measured collision surface that the occupancy grid
  did not capture (a mid-path miss).

Nothing here changes a production threshold, expands a measured line into a
continuous wall, or upgrades an evidence state.
"""

from __future__ import annotations

import math
from types import SimpleNamespace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_strip_w6_reassessment import (
    Obstacle,
    footprint_boundary_clearance,
)
from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import STATUS_KNOWN, SearchInputs
from vln.carla.parking_geometry import point_to_segment_distance
from vln.carla.scene_geometry import (
    CLASS_COLUMN,
    CLASS_LOW_FIXTURE,
    CLASS_LOW_OBSTACLE,
    CLASS_STRUCTURE,
    CLASS_SURFACE_MARKING,
    CLASS_WALL,
    SceneGeometryModel,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_UNKNOWN,
    BOUNDARY_VISUAL_UNVERIFIED,
    BayGeometry,
)
from vln.parking.alignment import AlignmentTolerances

__all__ = [
    "body_obstacles",
    "boundary_traceability",
    "cell_status",
    "corridor_collision_audit",
    "path_constraint_audit",
    "sample_segment",
]

_EPS = 1e-9
_BODY_Z_BAND_M = (5.90, 7.40)
_EXPECTED_CLASSES = {
    BOUNDARY_PAINTED: {CLASS_SURFACE_MARKING},
    BOUNDARY_COLLISION: {
        CLASS_WALL,
        CLASS_COLUMN,
        CLASS_STRUCTURE,
        CLASS_LOW_OBSTACLE,
    },
    BOUNDARY_VISUAL_UNVERIFIED: {
        CLASS_SURFACE_MARKING,
        CLASS_WALL,
        CLASS_COLUMN,
        CLASS_STRUCTURE,
    },
    BOUNDARY_UNKNOWN: None,
}


def sample_segment(
    start: tuple[float, float],
    end: tuple[float, float],
    step_m: float = 0.2,
) -> tuple[tuple[float, float], ...]:
    length = math.dist(start, end)
    count = max(1, int(math.ceil(length / step_m)))
    return tuple(
        (
            start[0] + (end[0] - start[0]) * index / count,
            start[1] + (end[1] - start[1]) * index / count,
        )
        for index in range(count + 1)
    )


def cell_status(grid, x: float, y: float) -> str:
    """Grid status at one world point; outside coverage is explicit."""

    ix = int(round((x - grid.origin_x) / grid.step_m))
    iy = int(round((y - grid.origin_y) / grid.step_m))
    if not (0 <= ix < grid.nx and 0 <= iy < grid.ny):
        return "OUTSIDE"
    return grid.statuses[iy * grid.nx + ix]


def _excluded(obj, exclude_source_kinds: Sequence[str]) -> bool:
    return str(getattr(obj, "source_kind", "")).upper() in {
        item.upper() for item in exclude_source_kinds
    }


def body_obstacles(
    model: SceneGeometryModel,
    *,
    bounds: tuple[float, float, float, float],
    source_path: str,
    body_z_band_m: tuple[float, float] = _BODY_Z_BAND_M,
    exclude_source_kinds: Sequence[str] = ("EGO",),
) -> tuple[Obstacle, ...]:
    """Live measured body-height objects inside ``bounds`` as plan-view boxes.

    Only objects classified ``blocks_vehicle_body`` at the dominant floor level
    and overlapping the vehicle body z-band are used. Floor markings and
    overhead structures are not promoted to obstacles.
    """

    level_id = model.dominant_level_id or ""
    x_min, x_max, y_min, y_max = bounds
    z_low, z_high = body_z_band_m
    obstacles: list[Obstacle] = []
    for index, obj in enumerate(model.objects):
        if _excluded(obj, exclude_source_kinds):
            continue
        classification = obj.classification_for_level(level_id)
        if classification is None or classification.blocks_vehicle_body is not True:
            continue
        box = obj.world_box
        if box is None:
            continue
        center_x = float(box.center.x)
        center_y = float(box.center.y)
        if not (x_min <= center_x <= x_max and y_min <= center_y <= y_max):
            continue
        z_span = obj.z_span_m or tuple(box.z_span)
        if not (float(z_span[1]) > z_low and float(z_span[0]) < z_high):
            continue
        x_span = (
            center_x - float(box.half_extent.x),
            center_x + float(box.half_extent.x),
        )
        y_span = (
            center_y - float(box.half_extent.y),
            center_y + float(box.half_extent.y),
        )
        if x_span[1] - x_span[0] <= _EPS or y_span[1] - y_span[0] <= _EPS:
            continue
        obstacles.append(
            Obstacle(
                object_id=obj.geometry_id,
                name=obj.name,
                status="KNOWN_OBSTACLE",
                x_span_m=x_span,
                y_span_m=y_span,
                z_span_m=(float(z_span[0]), float(z_span[1])),
                source_path=source_path,
                source_pointer=f"/objects/{index}",
                ray_confirmed=False,
                note=(
                    "live SceneGeometryModel body-height object box; conservative "
                    "world AABB, not the collision mesh"
                ),
            )
        )
    return tuple(obstacles)


def _object_min_distance_to_segment(
    obj, start: tuple[float, float], end: tuple[float, float], step_m: float
) -> float:
    footprint = obj.footprint_xy_m
    if len(footprint) < 2:
        return math.inf
    points = footprint
    distances = []
    for sample in sample_segment(start, end, step_m=step_m):
        for index in range(len(points)):
            a = points[index]
            b = points[(index + 1) % len(points)] if len(points) > 2 else points[-1]
            distances.append(
                point_to_segment_distance(
                    sample[0], sample[1], a[0], a[1], b[0], b[1]
                )
            )
    return min(distances, default=math.inf)


def boundary_traceability(
    bay: BayGeometry,
    model: SceneGeometryModel,
    *,
    max_distance_m: float = 0.35,
    max_matches: int = 6,
) -> dict:
    """Match measured bay boundaries/wheel stops to live scene objects."""

    level_id = model.dominant_level_id or ""
    samples = {
        boundary.edge_id: sample_segment(boundary.start, boundary.end, step_m=0.4)
        for boundary in bay.boundary_segments
    }
    boundary_records = []
    for boundary in bay.boundary_segments:
        expected = _EXPECTED_CLASSES.get(boundary.kind)
        boundary_samples = samples[boundary.edge_id]
        candidates = []
        for obj in model.objects:
            if obj.world_box is None or len(obj.footprint_xy_m) < 2:
                continue
            classification = obj.classification_for_level(level_id)
            if classification is None or not classification.boundary_support:
                continue
            if expected is not None and classification.geometry_class not in expected:
                continue
            candidates.append((obj, classification))
        coverage: dict[str, dict] = {}
        for obj, classification in candidates:
            nearest = [
                _object_min_distance_to_segment(
                    obj, (x, y), (x, y), step_m=0.05
                )
                for x, y in boundary_samples
            ]
            covered = sum(1 for value in nearest if value <= max_distance_m)
            if covered == 0:
                continue
            key = obj.geometry_id
            record = coverage.get(key)
            if record is None:
                record = {
                    "geometry_id": obj.geometry_id,
                    "name": obj.name,
                    "geometry_class": classification.geometry_class,
                    "boundary_support": classification.boundary_support,
                    "z_span_m": list(obj.z_span_m) if obj.z_span_m else None,
                    "covered_samples": 0,
                    "min_distance_m": max_distance_m,
                }
                coverage[key] = record
            record["covered_samples"] = max(record["covered_samples"], covered)
            record["min_distance_m"] = min(
                record["min_distance_m"], min(nearest)
            )
        matches = sorted(
            (
                {
                    **item,
                    "min_distance_m": round(item["min_distance_m"], 4),
                    "coverage_fraction": round(
                        item["covered_samples"] / len(boundary_samples), 4
                    ),
                }
                for item in coverage.values()
            ),
            key=lambda item: (-item["covered_samples"], item["min_distance_m"]),
        )[:max_matches]
        best_fraction = 0.0 if not matches else matches[0]["coverage_fraction"]
        boundary_records.append(
            {
                "edge_id": boundary.edge_id,
                "kind": boundary.kind,
                "source": boundary.source,
                "expected_live_classes": (
                    None if expected is None else sorted(expected)
                ),
                "sample_count": len(boundary_samples),
                "start_m": [round(boundary.start[0], 6), round(boundary.start[1], 6)],
                "end_m": [round(boundary.end[0], 6), round(boundary.end[1], 6)],
                "match_status": (
                    "MATCHED"
                    if best_fraction >= 0.5
                    else ("PARTIAL" if best_fraction > 0.0 else "NO_MATCH")
                ),
                "live_object_matches": matches,
            }
        )
    stop_records = []
    for index, stop in enumerate(bay.wheel_stops):
        matches = []
        for obj in model.objects:
            box = obj.world_box
            if box is None:
                continue
            distance = math.hypot(
                float(box.center.x) - stop.center[0],
                float(box.center.y) - stop.center[1],
            )
            if distance > 1.0:
                continue
            classification = obj.classification_for_level(level_id)
            matches.append(
                {
                    "geometry_id": obj.geometry_id,
                    "name": obj.name,
                    "center_distance_m": round(distance, 4),
                    "geometry_class": (
                        None if classification is None else classification.geometry_class
                    ),
                    "boundary_support": (
                        None if classification is None else classification.boundary_support
                    ),
                    "blocks_vehicle_body": (
                        None if classification is None else classification.blocks_vehicle_body
                    ),
                    "z_span_m": list(obj.z_span_m) if obj.z_span_m else None,
                }
            )
        nearest = sorted(matches, key=lambda item: item["center_distance_m"])[:max_matches]
        expected = nearest and nearest[0]["geometry_class"] == CLASS_LOW_FIXTURE
        stop_records.append(
            {
                "wheel_stop_index": index,
                "expected_live_class": CLASS_LOW_FIXTURE,
                "center_m": [round(stop.center[0], 6), round(stop.center[1], 6)],
                "match_status": (
                    "MATCHED" if expected else ("CLASS_MISMATCH" if nearest else "NO_MATCH")
                ),
                "live_object_matches": nearest,
            }
        )
    return {
        "bay_id": bay.bay_id,
        "dominant_level_id": level_id,
        "boundaries": boundary_records,
        "wheel_stops": stop_records,
    }


def corridor_collision_audit(
    bay: BayGeometry,
    inputs: SearchInputs,
    model: SceneGeometryModel,
    *,
    ego_xy: tuple[float, float],
    staging_xy: Optional[tuple[float, float]],
    tolerance: AlignmentTolerances,
    corridor_margin_m: float = 2.0,
    exclude_source_kinds: Sequence[str] = ("EGO",),
) -> dict:
    """Check measured segments and live body objects against the live grid."""

    del tolerance  # the clearance threshold is used by the path audit
    grid = inputs.cells
    staging = bay.center_xy if staging_xy is None else staging_xy
    corridor = (
        min(ego_xy[0], staging[0]) - corridor_margin_m,
        max(ego_xy[0], staging[0]) + corridor_margin_m,
        min(ego_xy[1], staging[1]) - corridor_margin_m,
        max(ego_xy[1], staging[1]) + corridor_margin_m,
    )
    segment_records = []
    for boundary in bay.boundary_segments:
        samples = sample_segment(boundary.start, boundary.end)
        counts = {
            "KNOWN_OBSTACLE": 0,
            "KNOWN_CLEAR_AT_TESTED_QUERY": 0,
            "UNKNOWN": 0,
            "OUTSIDE": 0,
        }
        for x, y in samples:
            status = cell_status(grid, x, y)
            counts[status] = counts.get(status, 0) + 1
        segment_records.append(
            {
                "edge_id": boundary.edge_id,
                "kind": boundary.kind,
                "source": boundary.source,
                "sample_count": len(samples),
                "cell_status_counts": counts,
            }
        )
    level_id = model.dominant_level_id or ""
    covered_objects = []
    uncovered_objects = []
    for obj in model.objects:
        if _excluded(obj, exclude_source_kinds):
            continue
        classification = obj.classification_for_level(level_id)
        if classification is None or classification.blocks_vehicle_body is not True:
            continue
        box = obj.world_box
        if box is None:
            continue
        center_x = float(box.center.x)
        center_y = float(box.center.y)
        if not (
            corridor[0] <= center_x <= corridor[1]
            and corridor[2] <= center_y <= corridor[3]
        ):
            continue
        known = 0
        total = 0
        for ix in range(grid.nx):
            for iy in range(grid.ny):
                x, y = grid.center(ix, iy)
                if not (
                    abs(x - center_x) <= float(box.half_extent.x) + 1e-6
                    and abs(y - center_y) <= float(box.half_extent.y) + 1e-6
                ):
                    continue
                total += 1
                if grid.status(ix, iy) == STATUS_KNOWN:
                    known += 1
        record = {
            "geometry_id": obj.geometry_id,
            "name": obj.name,
            "extent_cells": total,
            "known_cells": known,
        }
        if total >= 1 and known == 0:
            uncovered_objects.append(record)
        else:
            covered_objects.append(record)
    return {
        "corridor_bounds_xy_m": [round(value, 6) for value in corridor],
        "measured_boundary_cell_coverage": segment_records,
        "live_body_objects_in_corridor": {
            "covered_by_occupancy": covered_objects,
            "not_covered_by_occupancy": uncovered_objects,
        },
        "semantic_note": (
            "a measured line is not expanded into a continuous wall; only the "
            "measured back wall and wheel stop are hard connector constraints, "
            "and live body-height objects are passed as discrete known obstacles"
        ),
    }


def path_constraint_audit(
    bay: BayGeometry,
    inputs: SearchInputs,
    plan: Any,
    *,
    tolerance: AlignmentTolerances,
) -> dict:
    """Check evaluated paths against measured collision surfaces."""

    joint = getattr(plan, "joint_plan", None)
    if joint is None:
        return {"checked": False, "reason": "no joint plan"}
    footprint = inputs.w6.footprint
    segments = [
        boundary
        for boundary in bay.boundary_segments
        if boundary.kind == BOUNDARY_COLLISION
    ]
    for index, stop in enumerate(bay.wheel_stops):
        segments.append(
            SimpleNamespace(
                edge_id=f"wheel_stop:{index}",
                start=stop.start,
                end=stop.end,
                kind="wheel_stop",
                source="measured wheel stop",
            )
        )
    records = []
    for candidate in joint.candidates:
        poses = candidate.connector.get("path") or ()
        close_poses = 0
        missed_poses = 0
        worst = None
        for pose in poses:
            x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
            for segment in segments:
                distance = footprint_boundary_clearance(
                    x, y, yaw, footprint, segment.start, segment.end
                )
                if distance >= tolerance.obstacle_clearance_m - _EPS:
                    continue
                close_poses += 1
                cells = intersected_cells(inputs, x, y, yaw)
                captured = bool(cells) and any(
                    status == STATUS_KNOWN for _ix, _iy, status in cells
                )
                if captured:
                    continue
                missed_poses += 1
                if worst is None or distance < worst["clearance_m"]:
                    worst = {
                        "pose_m": [round(x, 4), round(y, 4), round(yaw, 6)],
                        "segment_id": segment.edge_id,
                        "segment_kind": segment.kind,
                        "clearance_m": round(distance, 6),
                        "cell_statuses": (
                            sorted({status for _ix, _iy, status in cells})
                            if cells
                            else ["OUTSIDE"]
                        ),
                    }
        records.append(
            {
                "candidate_id": candidate.candidate_id,
                "pose_count": len(poses),
                "poses_within_required_clearance": close_poses,
                "poses_not_captured_by_occupancy": missed_poses,
                "worst_uncovered": worst,
            }
        )
    return {
        "checked": True,
        "required_clearance_m": tolerance.obstacle_clearance_m,
        "segments_checked": [segment.edge_id for segment in segments],
        "candidates": records,
        "miss_count": sum(item["poses_not_captured_by_occupancy"] for item in records),
    }