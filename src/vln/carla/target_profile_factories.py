"""Production Alignment/Entry factories bound to a target descriptor.

The descriptor owns the measured identity and geometry; these adapters only
turn it into the existing ``AlignmentTarget`` and ``EntryRoute`` contracts.
No threshold, footprint or validator is reimplemented here.
"""

from __future__ import annotations

import math
from datetime import datetime
from typing import Any, Callable, Optional, Sequence

from vln.carla.entry_route import build_segments, route_geometry_audit
from vln.carla.parking_target_descriptor import ParkingTargetDescriptor
from vln.carla.route_control import cumulative_lengths
from vln.parking.alignment import AlignmentTarget, AlignmentTolerances
from vln.parking.entry import (
    EntryBudget,
    EntryGeometryError,
    EntryRoute,
    EntryTolerances,
    entry_route_hash,
)

__all__ = [
    "make_descriptor_alignment_target",
    "make_descriptor_entry_route",
    "build_descriptor_alignment_target",
    "build_descriptor_entry_route",
]


def _reference_for_standoff(
    descriptor: ParkingTargetDescriptor, standoff_m: float
) -> tuple[float, float]:
    reference = descriptor.entry_reference
    forward = (math.cos(reference.entry_heading_rad), math.sin(reference.entry_heading_rad))
    point = (
        reference.entry_xy[0] - standoff_m * forward[0],
        reference.entry_xy[1] - standoff_m * forward[1],
    )
    x_min, x_max, y_min, y_max = reference.alignment_region
    if not (x_min <= point[0] <= x_max and y_min <= point[1] <= y_max):
        raise ValueError(
            "requested standoff moves the staging reference outside the "
            "measured alignment region"
        )
    return point


def build_descriptor_alignment_target(
    descriptor: ParkingTargetDescriptor,
    *,
    task_id: str,
    target_id: Optional[str] = None,
    obstacle_points: Sequence[Sequence[float]] = (),
    standoff_m: Optional[float] = None,
    tolerances: Optional[AlignmentTolerances] = None,
) -> AlignmentTarget:
    if type(task_id) is not str or not task_id.strip():
        raise ValueError("task_id must be a non-blank str")
    if target_id is not None and target_id != descriptor.bay_id:
        raise ValueError(
            f"descriptor {descriptor.target_id!r} cannot build target {target_id!r}"
        )
    reference = descriptor.entry_reference
    standoff = (
        float(reference.standoff_m) if standoff_m is None else float(standoff_m)
    )
    if not math.isfinite(standoff) or standoff <= 0.0:
        raise ValueError("standoff_m must be a positive finite number")
    reference_xy = (
        reference.reference_xy
        if math.isclose(standoff, reference.standoff_m, abs_tol=1e-9)
        else _reference_for_standoff(descriptor, standoff)
    )
    x_min, x_max, y_min, y_max = reference.alignment_region
    return AlignmentTarget(
        task_id=task_id,
        target_id=descriptor.bay_id,
        bay_id=descriptor.bay_id,
        slot_node_id=descriptor.slot_node_id,
        approach_node_id=reference.approach_node_id,
        approach_node_xy=reference.approach_node_xy,
        entry_node_id=reference.entry_node_id,
        entry_xy=reference.entry_xy,
        reference_xy=reference_xy,
        reference_heading_rad=reference.entry_heading_rad,
        standoff_m=standoff,
        approach_terminal_xy=reference_xy,
        bay_polygon=descriptor.bay_geometry.slot_polygon,
        bay_center=descriptor.bay_geometry.center_xy,
        footprint=descriptor.bay_geometry.footprint,
        region_x_min=x_min,
        region_x_max=x_max,
        region_y_min=y_min,
        region_y_max=y_max,
        tolerances=tolerances or AlignmentTolerances(),
        obstacle_points=tuple(
            (float(point[0]), float(point[1])) for point in obstacle_points
        ),
        source=(
            f"descriptor-driven: {reference.source}; "
            f"status={descriptor.status}; boundary_verified="
            f"{descriptor.boundary_verified}"
        ),
        geometry_status="valid",
    )


def build_descriptor_entry_route(
    descriptor: ParkingTargetDescriptor,
    *,
    task_id: str,
    actual_pose: Sequence[float],
    obstacle_points: Sequence[Sequence[float]] = (),
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    include_mouth_waypoint: bool = True,
) -> tuple[EntryRoute, dict]:
    if type(task_id) is not str or not task_id.strip():
        raise ValueError("task_id must be a non-blank str")
    if len(actual_pose) != 3:
        raise EntryGeometryError("actual_pose must be (x, y, yaw)")
    for value in actual_pose:
        if not math.isfinite(float(value)):
            raise EntryGeometryError("actual_pose values must be finite")
    if descriptor.entry_candidate is None:
        raise EntryGeometryError(
            f"target {descriptor.target_id!r} has no measured Entry candidate"
        )
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    reference = descriptor.entry_reference
    target_x, target_y, target_heading = reference.target_pose
    points: list[tuple[float, float]] = [
        (float(actual_pose[0]), float(actual_pose[1]))
    ]
    waypoints = (
        (reference.entry_xy, (target_x, target_y))
        if include_mouth_waypoint
        else ((target_x, target_y),)
    )
    for point in waypoints:
        if math.hypot(point[0] - points[-1][0], point[1] - points[-1][1]) > 1e-6:
            points.append((float(point[0]), float(point[1])))
    if len(points) < 2:
        raise EntryGeometryError("descriptor Entry route has no length")
    if not include_mouth_waypoint and len(points) == 2:
        # The straight variant carries the mouth as an interior crossing, not
        # as a waypoint: keep the route collinear (zero steering demand) while
        # giving downstream consumers that index the production route by the
        # entry_xy - the Entry staging search takes the route suffix from the
        # mouth and needs points there - a sampled spine instead of two bare
        # endpoints.
        (x0, y0), (x1, y1) = points
        span = math.hypot(x1 - x0, y1 - y0)
        steps = max(
            4,
            math.ceil(span / min(float(budget.max_segment_distance_m), 1.0)),
        )
        points = [
            (
                x0 + (x1 - x0) * index / steps,
                y0 + (y1 - y0) * index / steps,
            )
            for index in range(steps + 1)
        ]
    route_points = tuple(points)
    cumulative = tuple(cumulative_lengths(route_points))
    segments = build_segments(
        route_points,
        cumulative,
        max_segment_distance_m=budget.max_segment_distance_m,
        target_heading_rad=target_heading,
    )
    route_hash = entry_route_hash(
        points=route_points,
        segments=segments,
        target_pose=(target_x, target_y),
        target_heading_rad=target_heading,
        bay_id=descriptor.bay_id,
        slot_node_id=descriptor.slot_node_id,
        approach_node_id=reference.approach_node_id,
    )
    route = EntryRoute(
        task_id=task_id,
        bay_id=descriptor.bay_id,
        slot_node_id=descriptor.slot_node_id,
        approach_node_id=reference.approach_node_id,
        start_pose=(
            float(actual_pose[0]),
            float(actual_pose[1]),
            float(actual_pose[2]),
        ),
        points=route_points,
        cumulative=cumulative,
        segments=segments,
        target_pose=(target_x, target_y),
        target_heading_rad=target_heading,
        bay_polygon=descriptor.bay_geometry.slot_polygon,
        footprint=descriptor.bay_geometry.footprint,
        obstacle_points=tuple(
            (float(point[0]), float(point[1])) for point in obstacle_points
        ),
        tolerances=tolerances,
        route_hash=route_hash,
        route_id=f"{descriptor.bay_id}-entry-{route_hash[:12]}",
        source=(
            "descriptor-driven straight Entry from measured entry_plan "
            f"{descriptor.entry_candidate.candidate_id}"
        ),
        geometry_status=(
            "straight"
            if descriptor.entry_reference.entry_kind == "straight"
            else "valid"
        ),
    )
    return route, route_geometry_audit(route)


def make_descriptor_alignment_target(
    descriptor: ParkingTargetDescriptor,
) -> Callable[..., AlignmentTarget]:
    def alignment_target(
        *,
        task_id: str,
        target_id: Optional[str] = None,
        obstacle_points: Sequence[Sequence[float]] = (),
        standoff_m: Optional[float] = None,
        tolerances: Optional[AlignmentTolerances] = None,
    ) -> AlignmentTarget:
        return build_descriptor_alignment_target(
            descriptor,
            task_id=task_id,
            target_id=target_id,
            obstacle_points=obstacle_points,
            standoff_m=standoff_m,
            tolerances=tolerances,
        )

    alignment_target.__name__ = f"{descriptor.target_id}_alignment_target"
    return alignment_target


def make_descriptor_entry_route(
    descriptor: ParkingTargetDescriptor,
) -> Callable[..., tuple[EntryRoute, dict]]:
    def entry_route(
        *,
        task_id: str,
        actual_pose: Sequence[float],
        obstacle_points: Sequence[Sequence[float]] = (),
        tolerances: Optional[EntryTolerances] = None,
        budget: Optional[EntryBudget] = None,
    ) -> tuple[EntryRoute, dict]:
        return build_descriptor_entry_route(
            descriptor,
            task_id=task_id,
            actual_pose=actual_pose,
            obstacle_points=obstacle_points,
            tolerances=tolerances,
            budget=budget,
        )

    entry_route.__name__ = f"{descriptor.target_id}_entry_route"
    return entry_route