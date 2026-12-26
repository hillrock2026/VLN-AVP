"""CAP-15-06-03-03: scene candidate <-> production bay geometry consistency.

A discovered scene candidate and the registered production bay are two
*different measured representations* of the same physical bay:

* the production bay polygon is the **complete declared bay boundary** used by
  the parking verdict, from the back wall to the aisle opening; its
  ``bay_center`` is the **calibrated parking-pose anchor** (the point the
  validated run parks the vehicle at), not the polygon area centroid;
* the scene candidate is the **measured parking region** discovered in the
  current snapshot (a painted row span / stall), which can be inset from the
  aisle opening and shorter than the declared boundary.

Their raw centroids therefore need not coincide even when they describe the
same bay. Comparing the candidate centroid to the production pose anchor with
a fixed tolerance is an invalid, representation-dependent test: the real
bay03 candidate covers 88 % of itself inside the declared bay but its centroid
is 1.57 m from the parking-pose anchor.

This module compares the two polygons against the **shared measured region**
-- their intersection -- using the unchanged 0.5 m tolerance on the distance
between the candidate centroid and the shared-region centroid, plus explicit
containment and coverage checks. A candidate that only partially overlaps an
adjacent bay, or that is displaced out of the declared bay, fails closed even
when a raw centre distance might look acceptable.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

from vln.carla.parking_entities import (
    polygon_area,
    polygon_centroid,
    polygon_intersection,
)

__all__ = [
    "CONSISTENCY_CENTER_TOLERANCE_M",
    "CONSISTENCY_MIN_CANDIDATE_COVERAGE",
    "REASON_CANDIDATE_CENTROID_OUTSIDE",
    "REASON_CENTER_OFFSET",
    "REASON_INSUFFICIENT_COVERAGE",
    "REASON_INVALID_GEOMETRY",
    "REASON_NO_SHARED_REGION",
    "CandidateBayConsistency",
    "assess_candidate_bay_consistency",
    "point_on_or_inside_polygon",
]

#: The tolerance value is unchanged from the previous raw-centre gate; it is
#: now applied to a comparable pair (candidate centroid vs. shared-region
#: centroid) instead of to the incompatible parking-pose anchor.
CONSISTENCY_CENTER_TOLERANCE_M = 0.5
CONSISTENCY_MIN_CANDIDATE_COVERAGE = 0.5

REASON_INVALID_GEOMETRY = "INVALID_GEOMETRY"
REASON_NO_SHARED_REGION = "NO_SHARED_REGION"
REASON_INSUFFICIENT_COVERAGE = "INSUFFICIENT_CANDIDATE_COVERAGE"
REASON_CENTER_OFFSET = "CENTER_OFFSET"
REASON_CANDIDATE_CENTROID_OUTSIDE = "CANDIDATE_CENTROID_OUTSIDE_BAY"

_AREA_EPS = 1e-9
_BOUNDARY_EPS_M = 1e-6


@dataclass(frozen=True)
class CandidateBayConsistency:
    """Measured-region consistency of one scene candidate with one bay."""

    consistent: bool
    center_consistent: bool
    centroid_inside_bay: bool
    coverage_sufficient: bool
    candidate_centroid_xy: Optional[tuple[float, float]]
    shared_region_centroid_xy: Optional[tuple[float, float]]
    centroid_offset_m: Optional[float]
    shared_area_m2: float
    candidate_coverage_ratio: float
    bay_coverage_ratio: float
    reasons: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        def _round(value: Optional[float]) -> Optional[float]:
            return None if value is None else round(float(value), 6)

        return {
            "consistent": self.consistent,
            "center_consistent": self.center_consistent,
            "centroid_inside_bay": self.centroid_inside_bay,
            "coverage_sufficient": self.coverage_sufficient,
            "candidate_centroid_xy_m": (
                None
                if self.candidate_centroid_xy is None
                else [_round(self.candidate_centroid_xy[0]), _round(self.candidate_centroid_xy[1])]
            ),
            "shared_region_centroid_xy_m": (
                None
                if self.shared_region_centroid_xy is None
                else [
                    _round(self.shared_region_centroid_xy[0]),
                    _round(self.shared_region_centroid_xy[1]),
                ]
            ),
            "centroid_offset_m": _round(self.centroid_offset_m),
            "shared_area_m2": _round(self.shared_area_m2),
            "candidate_coverage_ratio": _round(self.candidate_coverage_ratio),
            "bay_coverage_ratio": _round(self.bay_coverage_ratio),
            "reasons": list(self.reasons),
        }


def _clean(
    polygon: Sequence[Sequence[float]],
) -> Optional[tuple[tuple[float, float], ...]]:
    if not isinstance(polygon, (tuple, list)) or len(polygon) < 3:
        return None
    points: list[tuple[float, float]] = []
    for point in polygon:
        if not isinstance(point, (tuple, list)) or len(point) != 2:
            return None
        x = float(point[0])
        y = float(point[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        points.append((x, y))
    return tuple(points)


def point_on_or_inside_polygon(
    x: float,
    y: float,
    polygon: Sequence[Sequence[float]],
    *,
    boundary_tolerance_m: float = _BOUNDARY_EPS_M,
) -> bool:
    """Point-in-polygon test that also accepts points on the boundary."""

    points = _clean(polygon)
    if points is None:
        return False
    inside = False
    count = len(points)
    for index in range(count):
        x0, y0 = points[index]
        x1, y1 = points[(index + 1) % count]
        if (y0 > y) != (y1 > y):
            x_cross = (x1 - x0) * (y - y0) / (y1 - y0) + x0
            if x < x_cross:
                inside = not inside
    if inside:
        return True
    for index in range(count):
        ax, ay = points[index]
        bx, by = points[(index + 1) % count]
        dx = bx - ax
        dy = by - ay
        length_sq = dx * dx + dy * dy
        if length_sq <= 0.0:
            t = 0.0
        else:
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / length_sq))
        px = ax + t * dx
        py = ay + t * dy
        if math.hypot(x - px, y - py) <= boundary_tolerance_m:
            return True
    return False


def assess_candidate_bay_consistency(
    candidate_polygon: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    *,
    center_tolerance_m: float = CONSISTENCY_CENTER_TOLERANCE_M,
    min_candidate_coverage: float = CONSISTENCY_MIN_CANDIDATE_COVERAGE,
) -> CandidateBayConsistency:
    """Assess one scene candidate against one production bay polygon.

    ``bay_polygon`` must be convex (the registered bay rectangles are). The
    assessment uses only polygon geometry; it never reads ``bay_center`` and
    never invents a target.
    """

    candidate = _clean(candidate_polygon)
    bay = _clean(bay_polygon)
    if candidate is None or bay is None:
        return CandidateBayConsistency(
            consistent=False,
            center_consistent=False,
            centroid_inside_bay=False,
            coverage_sufficient=False,
            candidate_centroid_xy=None,
            shared_region_centroid_xy=None,
            centroid_offset_m=None,
            shared_area_m2=0.0,
            candidate_coverage_ratio=0.0,
            bay_coverage_ratio=0.0,
            reasons=(REASON_INVALID_GEOMETRY,),
        )

    candidate_area = polygon_area(candidate)
    bay_area = polygon_area(bay)
    candidate_centroid = polygon_centroid(candidate)
    if candidate_area <= _AREA_EPS or bay_area <= _AREA_EPS or candidate_centroid is None:
        return CandidateBayConsistency(
            consistent=False,
            center_consistent=False,
            centroid_inside_bay=False,
            coverage_sufficient=False,
            candidate_centroid_xy=candidate_centroid,
            shared_region_centroid_xy=None,
            centroid_offset_m=None,
            shared_area_m2=0.0,
            candidate_coverage_ratio=0.0,
            bay_coverage_ratio=0.0,
            reasons=(REASON_INVALID_GEOMETRY,),
        )

    shared = polygon_intersection(candidate, bay)
    shared_area = polygon_area(shared)
    shared_centroid = polygon_centroid(shared) if shared else None
    candidate_coverage = shared_area / candidate_area
    bay_coverage = shared_area / bay_area
    centroid_inside = point_on_or_inside_polygon(
        candidate_centroid[0], candidate_centroid[1], bay
    )

    reasons: list[str] = []
    centroid_offset: Optional[float] = None
    if shared_area <= _AREA_EPS or shared_centroid is None:
        reasons.append(REASON_NO_SHARED_REGION)
    else:
        centroid_offset = math.dist(candidate_centroid, shared_centroid)

    coverage_sufficient = (
        candidate_coverage + _AREA_EPS >= float(min_candidate_coverage)
    )
    if not coverage_sufficient:
        reasons.append(REASON_INSUFFICIENT_COVERAGE)
    if not centroid_inside:
        reasons.append(REASON_CANDIDATE_CENTROID_OUTSIDE)
    center_consistent = (
        centroid_offset is not None
        and centroid_offset <= float(center_tolerance_m) + _AREA_EPS
    )
    if not center_consistent:
        reasons.append(REASON_CENTER_OFFSET)

    return CandidateBayConsistency(
        consistent=not reasons,
        center_consistent=center_consistent,
        centroid_inside_bay=centroid_inside,
        coverage_sufficient=coverage_sufficient,
        candidate_centroid_xy=candidate_centroid,
        shared_region_centroid_xy=shared_centroid,
        centroid_offset_m=centroid_offset,
        shared_area_m2=shared_area,
        candidate_coverage_ratio=candidate_coverage,
        bay_coverage_ratio=bay_coverage,
        reasons=tuple(reasons),
    )