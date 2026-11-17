"""Conservative vehicle-usable region assessment for static slot candidates.

This module answers one narrow question with existing geometry helpers: given a
measured :class:`~vln.carla.target_slot_geometry.TargetSlotGeometryCandidate`,
the production vehicle footprint and the existing safety margins, which static
region is geometrically compatible with the vehicle?

It is an analysis layer, not production slot geometry:

* the observed envelope is never promoted to a conservative polygon;
* painted lines use the calibrated 0.05 m parking-boundary margin;
* walls, column/beam boundaries, wheel stops and unverified physical
  boundaries use the 0.20 m driving obstacle guard;
* the north strip keeps ``conservative_polygon=None`` because the east
  boundary is not a verified physical boundary and the strip has no per-stall
  identity or Entry/Alignment geometry.

No binding table, parking stage or Agent-Kernel code imports this module.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from vln.carla.parking_geometry import (
    Footprint,
    footprint_polygon_clearance,
    point_in_polygon,
    segment_to_segment_distance,
)
from vln.carla.parking_verdict import (
    PARKING_BOUNDARY_CLEARANCE_M,
    PARKING_FOOTPRINT,
)
from vln.carla.target_slot_geometry import (
    BOUNDARY_PAINTED_LINE,
    BOUNDARY_UNKNOWN_PHYSICAL,
    BOUNDARY_VISUAL_UNVERIFIED,
    NORTH_STRIP_CANDIDATE,
    VERIFICATION_VERIFIED,
    TargetSlotGeometryCandidate,
)
from vln.parking.completion import FinalParkingTolerances

__all__ = [
    "PAINTED_BOUNDARY_CLEARANCE_M",
    "PHYSICAL_OBSTACLE_CLEARANCE_M",
    "REGION_FEASIBLE_CANDIDATE",
    "REGION_INFEASIBLE",
    "ClearanceCheck",
    "AxisAlignedRegion",
    "ConservativeUsabilityAssessment",
    "assess_vehicle_usable_region",
    "assess_north_strip_usability",
]

PAINTED_BOUNDARY_CLEARANCE_M = PARKING_BOUNDARY_CLEARANCE_M
#: Reuses the final-parking obstacle guard rather than introducing a new one.
PHYSICAL_OBSTACLE_CLEARANCE_M = FinalParkingTolerances().obstacle_clearance_m

REGION_FEASIBLE_CANDIDATE = "FEASIBLE_CANDIDATE"
REGION_INFEASIBLE = "INFEASIBLE"
_REGION_STATUSES = frozenset({REGION_FEASIBLE_CANDIDATE, REGION_INFEASIBLE})

_UNVERIFIED_SOURCES = frozenset(
    {BOUNDARY_VISUAL_UNVERIFIED, BOUNDARY_UNKNOWN_PHYSICAL}
)
_SIDES = ("south", "north", "west", "east")
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


@dataclass(frozen=True)
class ClearanceCheck:
    """Footprint-to-constraint clearance at the nominal candidate pose."""

    constraint_id: str
    source: str
    measured_m: float
    required_m: float
    note: str = ""

    def __post_init__(self) -> None:
        _nonblank(self.constraint_id, "constraint_id")
        _nonblank(self.source, "source")
        object.__setattr__(self, "measured_m", _finite(self.measured_m, "measured_m"))
        object.__setattr__(self, "required_m", _finite(self.required_m, "required_m"))
        if self.measured_m < 0.0 or self.required_m < 0.0:
            raise ValueError("clearance values must be non-negative")

    @property
    def satisfied(self) -> bool:
        return self.measured_m + _EPS >= self.required_m


@dataclass(frozen=True)
class AxisAlignedRegion:
    """Axis-aligned region used for both the footprint box and centre region."""

    min_x: float
    max_x: float
    min_y: float
    max_y: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "min_x", _finite(self.min_x, "min_x"))
        object.__setattr__(self, "max_x", _finite(self.max_x, "max_x"))
        object.__setattr__(self, "min_y", _finite(self.min_y, "min_y"))
        object.__setattr__(self, "max_y", _finite(self.max_y, "max_y"))
        if self.min_x >= self.max_x or self.min_y >= self.max_y:
            raise ValueError("region must have positive extent")

    @property
    def polygon(self) -> tuple[tuple[float, float], ...]:
        return (
            (self.min_x, self.min_y),
            (self.max_x, self.min_y),
            (self.max_x, self.max_y),
            (self.min_x, self.max_y),
        )

    @property
    def center(self) -> tuple[float, float]:
        return (
            (self.min_x + self.max_x) / 2.0,
            (self.min_y + self.max_y) / 2.0,
        )

    @property
    def x_span_m(self) -> float:
        return self.max_x - self.min_x

    @property
    def y_span_m(self) -> float:
        return self.max_y - self.min_y

    def contains_point(self, x: float, y: float) -> bool:
        x = _finite(x, "x")
        y = _finite(y, "y")
        return (
            self.min_x - _EPS <= x <= self.max_x + _EPS
            and self.min_y - _EPS <= y <= self.max_y + _EPS
        )


@dataclass(frozen=True)
class ConservativeUsabilityAssessment:
    """Static usability result; production readiness is evidence-gated."""

    slot_id: str
    region_status: str
    verification_status: str
    production_ready: bool
    nominal_pose: Optional[tuple[float, float, float]]
    footprint_half_length_m: float
    footprint_half_width_m: float
    footprint_front_margin_m: float
    clearances: tuple[ClearanceCheck, ...]
    center_region: Optional[AxisAlignedRegion]
    usable_region_candidate: Optional[AxisAlignedRegion]
    footprint_inside_envelope: Optional[bool]
    unverified_boundary_ids: tuple[str, ...]
    blockers: tuple[str, ...]
    assumptions: tuple[str, ...]
    missing_evidence: tuple[str, ...]
    conservative_polygon: Optional[tuple[tuple[float, float], ...]]

    def __post_init__(self) -> None:
        _nonblank(self.slot_id, "slot_id")
        if self.region_status not in _REGION_STATUSES:
            raise ValueError(f"unknown region status {self.region_status!r}")
        if type(self.production_ready) is not bool:
            raise ValueError("production_ready must be a bool")
        if self.production_ready != (self.conservative_polygon is not None):
            raise ValueError(
                "conservative_polygon must be present exactly when the "
                "assessment is production ready"
            )

    def require_production_ready(self) -> None:
        if not self.production_ready:
            raise ValueError(
                f"slot {self.slot_id!r} has no evidence-backed production "
                f"geometry ({self.region_status})"
            )


def _round6(value: float) -> float:
    return round(value, 6)


def _half_extents(
    footprint: Footprint, heading_rad: float
) -> tuple[float, float]:
    cos_heading = abs(math.cos(heading_rad))
    sin_heading = abs(math.sin(heading_rad))
    return (
        footprint.half_length * cos_heading + footprint.half_width * sin_heading,
        footprint.half_length * sin_heading + footprint.half_width * cos_heading,
    )


def _require_cardinal_heading(heading_rad: float) -> None:
    cos_heading = abs(math.cos(heading_rad))
    sin_heading = abs(math.sin(heading_rad))
    if min(cos_heading, sin_heading) > 1e-9:
        raise ValueError(
            "axis-aligned usability assessment requires a cardinal heading "
            f"(0, +-pi/2 or pi); got {heading_rad!r}"
        )


def _validate_boundary_in_envelope(
    candidate: TargetSlotGeometryCandidate,
) -> None:
    envelope = candidate.observed_envelope
    assert envelope is not None
    for segment in candidate.boundary_segments:
        (ax, ay), (bx, by) = segment.start, segment.end
        vertical = abs(ax - bx) <= _EPS
        horizontal = abs(ay - by) <= _EPS
        if not vertical and not horizontal:
            raise ValueError(
                f"boundary {segment.edge_id!r} is not axis aligned"
            )
        for x, y in (segment.start, segment.end):
            if not (
                envelope.min_x - _EPS <= x <= envelope.max_x + _EPS
                and envelope.min_y - _EPS <= y <= envelope.max_y + _EPS
            ):
                raise ValueError(
                    f"boundary {segment.edge_id!r} lies outside the observed envelope"
                )
    for stop in candidate.wheel_stops:
        for x, y in stop.rectangle:
            if not (
                envelope.min_x - _EPS <= x <= envelope.max_x + _EPS
                and envelope.min_y - _EPS <= y <= envelope.max_y + _EPS
            ):
                raise ValueError(
                    f"wheel stop {stop.actor_id!r} lies outside the observed envelope"
                )


def _side_for_segment(
    segment,
    center_x: float,
    center_y: float,
) -> str:
    (ax, ay), (bx, by) = segment.start, segment.end
    if abs(ax - bx) <= _EPS:
        if abs(ax - center_x) <= _EPS:
            raise ValueError(
                f"boundary {segment.edge_id!r} passes through the nominal centre"
            )
        return "west" if ax < center_x else "east"
    if abs(ay - by) <= _EPS:
        if abs(ay - center_y) <= _EPS:
            raise ValueError(
                f"boundary {segment.edge_id!r} passes through the nominal centre"
            )
        return "south" if ay < center_y else "north"
    raise ValueError(f"boundary {segment.edge_id!r} is not axis aligned")


def _footprint_segment_clearance(
    x: float,
    y: float,
    heading_rad: float,
    footprint: Footprint,
    start: tuple[float, float],
    end: tuple[float, float],
) -> float:
    corners = footprint.corners(x, y, heading_rad)
    best = float("inf")
    for index in range(4):
        a = corners[index]
        b = corners[(index + 1) % 4]
        best = min(
            best,
            segment_to_segment_distance(
                a[0], a[1], b[0], b[1], start[0], start[1], end[0], end[1]
            ),
        )
    return best


def assess_vehicle_usable_region(
    candidate: TargetSlotGeometryCandidate,
    footprint: Footprint = PARKING_FOOTPRINT,
    *,
    physical_clearance_m: float = PHYSICAL_OBSTACLE_CLEARANCE_M,
    painted_clearance_m: float = PAINTED_BOUNDARY_CLEARANCE_M,
) -> ConservativeUsabilityAssessment:
    """Compute a static centre region and its boundary clearances.

    The function fails closed on missing provenance, a non-cardinal heading,
    diagonal or contradictory boundaries, and geometry outside the observed
    envelope. It never returns production geometry for a PARTIAL/UNVERIFIED
    candidate or for a region containing an unverified boundary.
    """

    if not isinstance(candidate, TargetSlotGeometryCandidate):
        raise TypeError("candidate must be a TargetSlotGeometryCandidate")
    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    physical_clearance_m = _finite(physical_clearance_m, "physical_clearance_m")
    painted_clearance_m = _finite(painted_clearance_m, "painted_clearance_m")
    if physical_clearance_m < 0.0 or painted_clearance_m < 0.0:
        raise ValueError("clearance margins must be non-negative")
    if not candidate.geometry_provenance:
        raise ValueError("candidate has no geometry provenance")
    if candidate.observed_envelope is None:
        raise ValueError("candidate has no observed envelope")
    if candidate.estimated_center is None:
        raise ValueError("candidate has no estimated centre")
    if candidate.estimated_heading_rad is None:
        raise ValueError("candidate has no estimated heading")
    if not candidate.boundary_segments:
        raise ValueError("candidate has no boundary segments")

    envelope = candidate.observed_envelope
    center_x, center_y = candidate.estimated_center
    heading_rad = candidate.estimated_heading_rad.value
    _require_cardinal_heading(heading_rad)
    _validate_boundary_in_envelope(candidate)
    half_x, half_y = _half_extents(footprint, heading_rad)

    lower_x = envelope.min_x + half_x
    upper_x = envelope.max_x - half_x
    lower_y = envelope.min_y + half_y
    upper_y = envelope.max_y - half_y

    side_bounds: dict[str, list[float]] = {side: [] for side in _SIDES}
    side_segments: dict[str, object] = {}
    for segment in candidate.boundary_segments:
        side = _side_for_segment(segment, center_x, center_y)
        if segment.edge_id in _SIDES and segment.edge_id != side:
            raise ValueError(
                f"boundary {segment.edge_id!r} contradicts its geometry "
                f"({side} of the nominal centre)"
            )
        required = (
            painted_clearance_m
            if segment.source == BOUNDARY_PAINTED_LINE
            else physical_clearance_m
        )
        if side == "west":
            side_bounds[side].append(segment.start[0] + required + half_x)
        elif side == "east":
            side_bounds[side].append(segment.start[0] - required - half_x)
        elif side == "south":
            side_bounds[side].append(segment.start[1] + required + half_y)
        else:
            side_bounds[side].append(segment.start[1] - required - half_y)
        side_segments[side] = segment

    if side_bounds["west"]:
        lower_x = max(lower_x, max(side_bounds["west"]))
    if side_bounds["east"]:
        upper_x = min(upper_x, min(side_bounds["east"]))
    if side_bounds["south"]:
        lower_y = max(lower_y, max(side_bounds["south"]))
    if side_bounds["north"]:
        upper_y = min(upper_y, min(side_bounds["north"]))

    nominal_corners = footprint.corners(center_x, center_y, heading_rad)
    nominal_min_y = min(point[1] for point in nominal_corners)
    nominal_max_y = max(point[1] for point in nominal_corners)

    wheel_stop_limits: list[float] = []
    for stop in candidate.wheel_stops:
        rectangle = stop.rectangle
        stop_min_x = min(point[0] for point in rectangle)
        stop_max_x = max(point[0] for point in rectangle)
        stop_min_y = min(point[1] for point in rectangle)
        stop_max_y = max(point[1] for point in rectangle)
        if stop_max_y < nominal_min_y - _EPS or stop_min_y > nominal_max_y + _EPS:
            continue
        if stop_max_x <= center_x:
            wheel_stop_limits.append(stop_max_x + physical_clearance_m + half_x)
            lower_x = max(lower_x, wheel_stop_limits[-1])
        elif stop_min_x >= center_x:
            wheel_stop_limits.append(stop_min_x - physical_clearance_m - half_x)
            upper_x = min(upper_x, wheel_stop_limits[-1])
        else:
            raise ValueError(
                f"wheel stop {stop.actor_id!r} overlaps the nominal footprint"
            )

    clearances: list[ClearanceCheck] = []
    for segment in candidate.boundary_segments:
        required = (
            painted_clearance_m
            if segment.source == BOUNDARY_PAINTED_LINE
            else physical_clearance_m
        )
        measured = _footprint_segment_clearance(
            center_x,
            center_y,
            heading_rad,
            footprint,
            segment.start,
            segment.end,
        )
        clearances.append(
            ClearanceCheck(
                constraint_id=segment.edge_id,
                source=segment.source,
                measured_m=_round6(measured),
                required_m=required,
                note=segment.note,
            )
        )
    for stop in candidate.wheel_stops:
        measured = footprint_polygon_clearance(
            center_x, center_y, heading_rad, footprint, stop.rectangle
        )["min_clearance_m"]
        clearances.append(
            ClearanceCheck(
                constraint_id=stop.actor_id,
                source="WHEEL_STOP_SOLID",
                measured_m=float(measured),
                required_m=physical_clearance_m,
                note=stop.note,
            )
        )

    footprint_inside_envelope = all(
        point_in_polygon(x, y, envelope.polygon) for x, y in nominal_corners
    )

    unverified_boundary_ids = tuple(
        segment.edge_id
        for segment in candidate.boundary_segments
        if segment.source in _UNVERIFIED_SOURCES
    ) + tuple(
        f"{side}:MISSING" for side in _SIDES if side not in side_segments
    )

    feasible = lower_x < upper_x and lower_y < upper_y
    center_region = (
        AxisAlignedRegion(lower_x, upper_x, lower_y, upper_y) if feasible else None
    )
    usable_region = (
        AxisAlignedRegion(
            lower_x - half_x,
            upper_x + half_x,
            lower_y - half_y,
            upper_y + half_y,
        )
        if feasible
        else None
    )
    nominal_inside = (
        center_region.contains_point(center_x, center_y)
        if center_region is not None
        else False
    )

    blockers = list(candidate.blockers)
    if center_region is None:
        blockers.append(
            "no footprint-sized region satisfies the measured boundaries and clearances"
        )
    if center_region is not None and not nominal_inside:
        blockers.append("nominal centre lies outside the feasible centre region")
    if unverified_boundary_ids:
        blockers.append(
            "unverified or missing boundaries prevent a VERIFIED usable region: "
            + ", ".join(unverified_boundary_ids)
        )
    if not footprint_inside_envelope:
        blockers.append("nominal footprint is not fully inside the observed envelope")
    for check in clearances:
        if not check.satisfied:
            blockers.append(
                f"{check.constraint_id} clearance {check.measured_m:.3f} m is "
                f"below the required {check.required_m:.3f} m"
            )
    blockers.append(
        "static geometry only: the strip interior was not swept for unmeasured obstacles"
    )

    assumptions = (
        "cardinal heading with axis-aligned boundary constraints",
        "painted lines use the 0.05 m parking-boundary margin",
        "walls, column/beam, wheel stops and unverified boundaries use the 0.20 m guard",
        "space beyond x=-3.0 is not treated as free; the painted line is a conservative east limit",
        "the observed envelope interior is assumed clear only for this static candidate",
        "wheel stops are treated as full-height solids, not single obstacle points",
    )

    missing_evidence = (
        "per-stall identity and approach/Entry/Alignment geometry",
        "actor-level wall and column/beam extents with confirmed physical classification",
        "confirmation of what lies east of the x=-3.0 painted line",
        "measured floor flatness and slope across the strip",
        "an independent obstacle sweep of the strip interior",
        "a real-run validation of the wheel-stop longitudinal stop relation",
    )

    production_ready = (
        candidate.verification_status == VERIFICATION_VERIFIED
        and candidate.production_ready
        and candidate.conservative_polygon is not None
        and center_region is not None
        and nominal_inside
        and footprint_inside_envelope
        and not unverified_boundary_ids
        and all(check.satisfied for check in clearances)
    )

    return ConservativeUsabilityAssessment(
        slot_id=candidate.slot_id,
        region_status=(
            REGION_FEASIBLE_CANDIDATE if feasible else REGION_INFEASIBLE
        ),
        verification_status=candidate.verification_status,
        production_ready=production_ready,
        nominal_pose=(center_x, center_y, heading_rad),
        footprint_half_length_m=footprint.half_length,
        footprint_half_width_m=footprint.half_width,
        footprint_front_margin_m=footprint.front_margin,
        clearances=tuple(clearances),
        center_region=center_region,
        usable_region_candidate=usable_region,
        footprint_inside_envelope=footprint_inside_envelope,
        unverified_boundary_ids=unverified_boundary_ids,
        blockers=tuple(blockers),
        assumptions=assumptions,
        missing_evidence=missing_evidence,
        conservative_polygon=(
            candidate.conservative_polygon if production_ready else None
        ),
    )


def assess_north_strip_usability(
    candidate: TargetSlotGeometryCandidate = NORTH_STRIP_CANDIDATE,
    footprint: Footprint = PARKING_FOOTPRINT,
) -> ConservativeUsabilityAssessment:
    return assess_vehicle_usable_region(candidate, footprint)
