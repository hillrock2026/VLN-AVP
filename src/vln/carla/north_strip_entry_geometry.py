"""Measured north-strip scene adapter for the generic Entry geometry planner.

The north strip is one *caller* of
:mod:`vln.carla.target_entry_geometry`. This module only converts the measured
scene records into a :class:`~vln.carla.target_entry_geometry.BayGeometry` and
nothing else:

* bay identity / centre / axis / envelope / wheel stops / boundary segments:
  :data:`vln.carla.target_slot_geometry.NORTH_STRIP_CANDIDATE`;
* conservative usable region and slot-centre region:
  :func:`vln.carla.target_slot_usability.assess_north_strip_usability`;
* the F merged occupancy grid for measured staging clearance and the Entry route
  sweep (supplied by the caller through ``SearchInputs``).

The strip has no surveyed painted per-stall polygon and only a row-level
heading, so the adapter marks the boundary unverified and carries the unresolved
items into every derived candidate. No coordinate is invented here.
"""

from __future__ import annotations

import math

from vln.carla.north_w6_connector_search import SearchInputs
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_UNKNOWN,
    BOUNDARY_VISUAL_UNVERIFIED,
    BayGeometry,
    BoundarySpec,
    EntryCandidate,
    EntryPlan,
    WheelStopSpec,
    build_alignment_target,
    build_entry_route,
    derive_entry_plan,
    entry_handoff,
    evaluate_entry_pose,
)
from vln.carla.target_slot_geometry import (
    BOUNDARY_PAINTED_LINE,
    BOUNDARY_STRUCTURAL_COLUMN_BEAM,
    BOUNDARY_STRUCTURAL_WALL,
    BOUNDARY_VISUAL_UNVERIFIED as SLOT_VISUAL_UNVERIFIED,
    NORTH_STRIP_CANDIDATE,
)
from vln.carla.target_slot_usability import assess_north_strip_usability

__all__ = [
    "build_north_strip_alignment_target",
    "build_north_strip_entry_route",
    "derive_north_strip_entry_plan",
    "entry_geometry_handoff",
    "evaluate_north_strip_staging_pose",
    "load_north_strip_bay_geometry",
]

_BOUNDARY_KIND = {
    BOUNDARY_PAINTED_LINE: BOUNDARY_PAINTED,
    BOUNDARY_STRUCTURAL_WALL: BOUNDARY_COLLISION,
    BOUNDARY_STRUCTURAL_COLUMN_BEAM: BOUNDARY_COLLISION,
    SLOT_VISUAL_UNVERIFIED: BOUNDARY_VISUAL_UNVERIFIED,
}


def load_north_strip_bay_geometry(
    inputs: SearchInputs, *, task_id: str
) -> BayGeometry:
    """Convert the measured north-strip records into the generic bay contract."""

    if not task_id.strip():
        raise ValueError("task_id must be non-blank")
    candidate = NORTH_STRIP_CANDIDATE
    if (
        candidate.estimated_center is None
        or candidate.estimated_heading_rad is None
        or candidate.observed_envelope is None
    ):
        raise ValueError("the north-strip candidate geometry is incomplete")
    envelope = candidate.observed_envelope
    usability = assess_north_strip_usability(candidate)
    region = usability.usable_region_candidate
    boundaries = tuple(
        BoundarySpec(
            edge_id=str(segment.edge_id),
            start=(float(segment.start[0]), float(segment.start[1])),
            end=(float(segment.end[0]), float(segment.end[1])),
            kind=_BOUNDARY_KIND.get(
                str(segment.source), BOUNDARY_UNKNOWN
            ),
            source=str(segment.source),
        )
        for segment in candidate.boundary_segments
    )
    wheel_stops = tuple(
        WheelStopSpec(
            center=(float(stop.center[0]), float(stop.center[1])),
            start=(float(stop.segment_start[0]), float(stop.segment_start[1])),
            end=(float(stop.segment_end[0]), float(stop.segment_end[1])),
        )
        for stop in candidate.wheel_stops
    )
    center = (float(candidate.estimated_center[0]), float(candidate.estimated_center[1]))
    heading = float(candidate.estimated_heading_rad.value)
    unresolved = [
        "the east mouth lies on a VISUAL_BOUNDARY_UNVERIFIED line; no surveyed "
        "curb or painted per-stall boundary confirms it",
        "terminal containment uses the conservative vehicle-usable region "
        "candidate, not a surveyed painted bay polygon",
    ]
    if candidate.estimated_heading_rad.accuracy is None:
        unresolved.append(
            "bay heading is row-level only (no per-stall heading was measured)"
        )
    return BayGeometry(
        bay_id=str(candidate.slot_id),
        slot_node_id=f"{candidate.slot_id}_slot",
        center_xy=center,
        heading_rad=heading,
        envelope=(
            float(envelope.min_x),
            float(envelope.max_x),
            float(envelope.min_y),
            float(envelope.max_y),
        ),
        boundary_segments=boundaries,
        wheel_stops=wheel_stops,
        usable_region=(
            float(region.min_x),
            float(region.max_x),
            float(region.min_y),
            float(region.max_y),
        ),
        slot_polygon=tuple((float(x), float(y)) for x, y in region.polygon),
        footprint=inputs.w6.footprint,
        tolerances=inputs.w6.tolerances,
        sources=(
            "vln.carla.target_slot_geometry.NORTH_STRIP_CANDIDATE",
            "vln.carla.target_slot_usability.assess_north_strip_usability",
            "03F merged occupancy grid (staging clearance and Entry sweep)",
            "vln.carla.parking_verdict.PARKING_FOOTPRINT",
            "vln.parking.alignment.AlignmentTolerances",
        ),
        unresolved=tuple(unresolved),
        verified_boundary=False,
        target_pose=(
            center[0],
            center[1],
            heading,
        ),
    )


def derive_north_strip_entry_plan(
    inputs: SearchInputs, *, task_id: str
) -> EntryPlan:
    bay = load_north_strip_bay_geometry(inputs, task_id=task_id)
    return derive_entry_plan(bay, inputs)


def build_north_strip_alignment_target(
    bay: BayGeometry, candidate: EntryCandidate
):
    return build_alignment_target(bay, candidate)


def build_north_strip_entry_route(
    bay: BayGeometry,
    candidate: EntryCandidate,
    staging_pose: tuple[float, float, float],
    inputs: SearchInputs,
):
    return build_entry_route(bay, candidate, staging_pose, inputs)


def evaluate_north_strip_staging_pose(
    bay: BayGeometry,
    candidate: EntryCandidate,
    inputs: SearchInputs,
    endpoint,
) -> dict:
    return evaluate_entry_pose(bay, candidate, inputs, endpoint)


def entry_geometry_handoff(
    bay: BayGeometry, candidate: EntryCandidate, inputs: SearchInputs
):
    return entry_handoff(bay, candidate, inputs)
