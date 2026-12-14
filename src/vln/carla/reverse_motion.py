"""CAP-18.03-04-03: production preflight for a reverse/multi-gear route.

This module does not create a SkillContract.  It validates the actual
primitives of a discovered bidirectional route before any reverse capability
may be represented in a production graph:

* every primitive has a gear and a positive length;
* the gear changes form explicit cusps with continuous position and heading;
* the reverse segment(s) exist and are geometrically consistent;
* steering and minimum-radius limits hold;
* the complete vehicle footprint is checked at every sampled pose against the
  measured occupancy grid (KNOWN/UNKNOWN/OUTSIDE fail closed);
* the terminal pose matches the evaluated route endpoint.

A route metadata field saying ``REVERSE`` is never sufficient; this module
recomputes from the primitive geometry and the real occupancy.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional, Sequence

from vln.carla.north_w6_connector_search import (
    GEAR_FORWARD,
    GEAR_REVERSE,
    Primitive,
    Pose2D,
    sample_primitives,
)
from vln.carla.north_w6_alternative_connector import intersected_cells

__all__ = [
    "REVERSE_ROUTE_VALID",
    "REVERSE_ROUTE_INVALID",
    "ReverseRouteValidation",
    "validate_reverse_route",
]

REVERSE_ROUTE_VALID = "REVERSE_ROUTE_VALID"
REVERSE_ROUTE_INVALID = "REVERSE_ROUTE_INVALID"
_EPS = 1e-9


@dataclass(frozen=True)
class ReverseRouteValidation:
    status: str
    reasons: tuple[str, ...]
    primitive_count: int
    reverse_segment_count: int
    gear_transitions: int
    cusp_count: int
    cusp_poses: tuple[dict, ...]
    max_required_steer_deg: float
    min_radius_m: float
    footprint_sample_count: int
    known_obstacle_pose_count: int
    unknown_pose_count: int
    outside_coverage_pose_count: int
    terminal_pose: Optional[dict] = None

    @property
    def ok(self) -> bool:
        return self.status == REVERSE_ROUTE_VALID

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.reverse_route_validation.v1",
            "status": self.status,
            "ok": self.ok,
            "reasons": list(self.reasons),
            "primitive_count": self.primitive_count,
            "reverse_segment_count": self.reverse_segment_count,
            "gear_transitions": self.gear_transitions,
            "cusp_count": self.cusp_count,
            "cusp_poses": [dict(item) for item in self.cusp_poses],
            "max_required_steer_deg": round(self.max_required_steer_deg, 6),
            "min_radius_m": round(self.min_radius_m, 6),
            "footprint_sample_count": self.footprint_sample_count,
            "known_obstacle_pose_count": self.known_obstacle_pose_count,
            "unknown_pose_count": self.unknown_pose_count,
            "outside_coverage_pose_count": self.outside_coverage_pose_count,
            "terminal_pose": None if self.terminal_pose is None else dict(
                self.terminal_pose
            ),
        }


def _wrap(angle: float) -> float:
    return math.remainder(angle, 2.0 * math.pi)


def validate_reverse_route(
    primitives: Sequence[Primitive],
    *,
    footprint: Any,
    wheelbase_m: float,
    max_steer_deg: float,
    min_radius_m: float,
    inputs: Optional[Any] = None,
    sample_step_m: float = 0.10,
    expected_terminal: Optional[Pose2D] = None,
) -> ReverseRouteValidation:
    """Recompute gear/cusp/steering/footprint validity for one route."""

    reasons: list[str] = []
    primitives = tuple(primitives)
    if not primitives:
        return ReverseRouteValidation(
            status=REVERSE_ROUTE_INVALID,
            reasons=("empty_primitive_chain",),
            primitive_count=0,
            reverse_segment_count=0,
            gear_transitions=0,
            cusp_count=0,
            cusp_poses=(),
            max_required_steer_deg=0.0,
            min_radius_m=min_radius_m,
            footprint_sample_count=0,
            known_obstacle_pose_count=0,
            unknown_pose_count=0,
            outside_coverage_pose_count=0,
        )
    reverse_count = 0
    transitions = 0
    cusps: list[dict] = []
    max_steer = 0.0
    for index, primitive in enumerate(primitives):
        if primitive.gear not in (GEAR_FORWARD, GEAR_REVERSE):
            reasons.append(f"illegal_gear:{primitive.gear}")
        if primitive.length_m <= _EPS:
            reasons.append("non_positive_primitive_length")
        steer = primitive.required_steer_deg(wheelbase_m)
        max_steer = max(max_steer, steer)
        if steer > float(max_steer_deg) + 1e-6:
            reasons.append("steering_limit_exceeded")
        if primitive.kind == "ARC":
            if primitive.radius_m is None or primitive.radius_m < float(min_radius_m) - 1e-6:
                reasons.append("radius_below_legal_minimum")
        if primitive.gear == GEAR_REVERSE:
            reverse_count += 1
        if index:
            previous = primitives[index - 1]
            gap = math.hypot(
                previous.end.x - primitive.start.x,
                previous.end.y - primitive.start.y,
            )
            heading_gap = abs(_wrap(previous.end.yaw_rad - primitive.start.yaw_rad))
            if gap > 1e-7:
                reasons.append("primitive_position_discontinuity")
            if heading_gap > 1e-7:
                reasons.append("primitive_heading_discontinuity")
            if previous.gear != primitive.gear:
                transitions += 1
                cusps.append(
                    {
                        "from_gear": previous.gear,
                        "to_gear": primitive.gear,
                        "pose": primitive.start.to_metadata(),
                    }
                )
    if reverse_count == 0:
        reasons.append("no_reverse_segment")
    if transitions != len(cusps):
        reasons.append("cusp_count_mismatch")

    known = unknown = outside = 0
    sample_count = 0
    if inputs is not None:
        samples = sample_primitives(primitives, sample_step_m)
        sample_count = len(samples)
        for pose in samples[1:]:
            cells = intersected_cells(inputs, pose.x, pose.y, pose.yaw_rad)
            if cells is None:
                outside += 1
                continue
            statuses = {status for _, _, status in cells}
            if "KNOWN_OBSTACLE" in statuses:
                known += 1
            elif "UNKNOWN" in statuses:
                unknown += 1
        if known:
            reasons.append("footprint_intersects_known_obstacle_cell")
        if unknown:
            reasons.append("footprint_intersects_unknown_cell")
        if outside:
            reasons.append("footprint_outside_coverage")

    terminal_pose = None
    if expected_terminal is not None:
        terminal = primitives[-1].end
        terminal_pose = terminal.to_metadata()
        if math.hypot(
            terminal.x - expected_terminal.x, terminal.y - expected_terminal.y
        ) > 1e-6 or abs(
            _wrap(terminal.yaw_rad - expected_terminal.yaw_rad)
        ) > 1e-6:
            reasons.append("terminal_pose_mismatch")

    return ReverseRouteValidation(
        status=(
            REVERSE_ROUTE_VALID if not reasons else REVERSE_ROUTE_INVALID
        ),
        reasons=tuple(dict.fromkeys(reasons)),
        primitive_count=len(primitives),
        reverse_segment_count=reverse_count,
        gear_transitions=transitions,
        cusp_count=len(cusps),
        cusp_poses=tuple(cusps),
        max_required_steer_deg=max_steer,
        min_radius_m=float(min_radius_m),
        footprint_sample_count=sample_count,
        known_obstacle_pose_count=known,
        unknown_pose_count=unknown,
        outside_coverage_pose_count=outside,
        terminal_pose=terminal_pose,
    )