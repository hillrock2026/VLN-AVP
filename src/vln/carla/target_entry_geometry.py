"""Generic target-bay Entry geometry derivation and production handoff.

This module turns a *measured bay description* into the geometry the parking
pipeline needs, and then runs the **production** Alignment and Entry code on it:

``BayGeometry`` (measured facts + explicit unresolved items)
    -> bay axes and the two end faces of the slot axis
    -> Entry direction candidates (each end classified from its measured
       boundary kind, measured wheel stops, the parked heading and the
       forward-only policy)
    -> pre-entry / staging poses derived from the vehicle footprint, the
       production ``AlignmentTolerances`` and the measured occupancy clearance
    -> ``AlignmentTarget`` + :func:`vln.parking.alignment.measure_alignment`
    -> ``EntryRoute`` built with :func:`vln.carla.entry_route.build_segments` and
       audited by :func:`vln.carla.entry_route.route_geometry_audit`
    -> the same grid cell audit (KNOWN / UNKNOWN / OUTSIDE) used by the connector
       evaluator.

The module contains no scene coordinates, bay ids, obstacle positions or route
presets. A caller supplies a :class:`BayGeometry`; a per-scene adapter module is
one such caller.

Nothing here imports CARLA, starts a session, moves a vehicle or lowers a
production threshold.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Sequence

from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.entry_route import build_segments, route_geometry_audit
from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import SearchInputs
from vln.carla.parking_geometry import Footprint
from vln.parking.alignment import (
    AlignmentTarget,
    AlignmentTolerances,
    measure_alignment,
)
from vln.parking.entry import (
    EntryBudget,
    EntryRoute,
    EntryTolerances,
    entry_route_hash,
)

__all__ = [
    "BOUNDARY_COLLISION",
    "BOUNDARY_PAINTED",
    "BOUNDARY_UNKNOWN",
    "BOUNDARY_VISUAL_UNVERIFIED",
    "BOUNDARY_OPEN",
    "BayGeometry",
    "BoundarySpec",
    "EntryCandidate",
    "EntryDirection",
    "EntryPlan",
    "WheelStopSpec",
    "build_alignment_target",
    "build_entry_route",
    "derive_entry_plan",
    "entry_handoff",
    "evaluate_entry_pose",
]

BOUNDARY_COLLISION = "collision"
BOUNDARY_PAINTED = "painted"
BOUNDARY_VISUAL_UNVERIFIED = "visual_unverified"
BOUNDARY_UNKNOWN = "unknown"
BOUNDARY_OPEN = "open"

GEOMETRY_STATUS_PRODUCTION = "production_route"
GEOMETRY_STATUS_DERIVED_ESTIMATED_BOUNDARY = (
    "derived_from_measured_geometry_estimated_boundary"
)
GEOMETRY_STATUS_UNRESOLVED = "UNRESOLVED"

ENTRY_OK = "ENTRY_ROUTE_OK"
ENTRY_REJECTED = "ENTRY_ROUTE_REJECTED"
ENTRY_UNKNOWN = "ENTRY_ROUTE_UNKNOWN"
ALIGNMENT_REJECTED = "ALIGNMENT_REJECTED"
ALIGNMENT_BOUNDARY_UNRESOLVED = "ALIGNMENT_BOUNDARY_UNRESOLVED"

_SEARCH_STEP_M = 0.05
_REGION_STEP_M = 0.10
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _wrap(value: float) -> float:
    return math.remainder(value, 2.0 * math.pi)


def _require_cardinal(heading_rad: float) -> None:
    quarter = heading_rad / (0.5 * math.pi)
    if abs(quarter - round(quarter)) > 1e-9:
        raise ValueError(
            "the axis-aligned region model supports cardinal bay headings only"
        )


def _ray_aabb_exit(
    origin: tuple[float, float],
    direction: tuple[float, float],
    bounds: tuple[float, float, float, float],
) -> tuple[float, float, float]:
    x_min, x_max, y_min, y_max = bounds
    best_t = math.inf
    for axis in (0, 1):
        o, d = origin[axis], direction[axis]
        lo, hi = (x_min, y_min)[axis], (x_max, y_max)[axis]
        if abs(d) <= 1e-12:
            continue
        for t in ((lo - o) / d, (hi - o) / d):
            if t <= 1e-9:
                continue
            px, py = origin[0] + direction[0] * t, origin[1] + direction[1] * t
            if (
                x_min - 1e-6 <= px <= x_max + 1e-6
                and y_min - 1e-6 <= py <= y_max + 1e-6
            ):
                best_t = min(best_t, t)
    if not math.isfinite(best_t):
        raise ValueError("the bay axis does not exit the measured envelope")
    return (
        origin[0] + direction[0] * best_t,
        origin[1] + direction[1] * best_t,
        best_t,
    )


@dataclass(frozen=True)
class BoundarySpec:
    """One measured bay boundary segment and what kind of boundary it is."""

    edge_id: str
    start: tuple[float, float]
    end: tuple[float, float]
    kind: str
    source: str

    def __post_init__(self) -> None:
        if self.kind not in (
            BOUNDARY_COLLISION,
            BOUNDARY_PAINTED,
            BOUNDARY_VISUAL_UNVERIFIED,
            BOUNDARY_UNKNOWN,
            BOUNDARY_OPEN,
        ):
            raise ValueError(f"unknown boundary kind {self.kind!r}")
        for value in (*self.start, *self.end):
            _finite(value, "boundary coordinate")

    @property
    def is_collision(self) -> bool:
        return self.kind == BOUNDARY_COLLISION

    @property
    def is_verified(self) -> bool:
        return self.kind in (BOUNDARY_COLLISION, BOUNDARY_PAINTED)

    def to_metadata(self) -> dict:
        return {
            "edge_id": self.edge_id,
            "start_m": [round(v, 6) for v in self.start],
            "end_m": [round(v, 6) for v in self.end],
            "kind": self.kind,
            "source": self.source,
        }


@dataclass(frozen=True)
class WheelStopSpec:
    center: tuple[float, float]
    start: tuple[float, float]
    end: tuple[float, float]

    def to_metadata(self) -> dict:
        return {
            "center_m": [round(v, 6) for v in self.center],
            "start_m": [round(v, 6) for v in self.start],
            "end_m": [round(v, 6) for v in self.end],
        }


@dataclass(frozen=True)
class BayGeometry:
    """Measured target-bay facts. No scene rule is encoded here."""

    bay_id: str
    slot_node_id: str
    center_xy: tuple[float, float]
    heading_rad: float
    envelope: tuple[float, float, float, float]
    boundary_segments: tuple[BoundarySpec, ...]
    wheel_stops: tuple[WheelStopSpec, ...]
    usable_region: tuple[float, float, float, float]
    slot_polygon: tuple[tuple[float, float], ...]
    footprint: Footprint
    tolerances: AlignmentTolerances
    sources: tuple[str, ...]
    unresolved: tuple[str, ...]
    verified_boundary: bool
    target_pose: tuple[float, float, float]

    def __post_init__(self) -> None:
        if not self.bay_id.strip() or not self.slot_node_id.strip():
            raise ValueError("bay_id and slot_node_id must be non-blank")
        _finite(self.center_xy[0], "center_x")
        _finite(self.center_xy[1], "center_y")
        _finite(self.heading_rad, "heading_rad")
        _require_cardinal(self.heading_rad)
        if len(self.envelope) != 4:
            raise ValueError("envelope must be (x_min, x_max, y_min, y_max)")
        if len(self.slot_polygon) < 3:
            raise ValueError("slot_polygon needs at least three points")
        if not self.sources:
            raise ValueError("geometry sources must not be empty")

    @property
    def forward(self) -> tuple[float, float]:
        return (math.cos(self.heading_rad), math.sin(self.heading_rad))

    @property
    def lateral(self) -> tuple[float, float]:
        return (-math.sin(self.heading_rad), math.cos(self.heading_rad))

    def to_metadata(self) -> dict:
        return {
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "center_xy_m": [round(v, 6) for v in self.center_xy],
            "heading_deg": round(math.degrees(_wrap(self.heading_rad)), 6),
            "longitudinal_axis": [
                round(self.forward[0], 6),
                round(self.forward[1], 6),
            ],
            "lateral_axis": [
                round(self.lateral[0], 6),
                round(self.lateral[1], 6),
            ],
            "envelope_m": {
                "x_m": [round(self.envelope[0], 6), round(self.envelope[1], 6)],
                "y_m": [round(self.envelope[2], 6), round(self.envelope[3], 6)],
            },
            "usable_region_m": {
                "x_m": [round(self.usable_region[0], 6), round(self.usable_region[1], 6)],
                "y_m": [round(self.usable_region[2], 6), round(self.usable_region[3], 6)],
            },
            "slot_polygon": [
                [round(x, 6), round(y, 6)] for x, y in self.slot_polygon
            ],
            "target_pose": {
                "x_m": round(self.target_pose[0], 6),
                "y_m": round(self.target_pose[1], 6),
                "yaw_deg": round(math.degrees(_wrap(self.target_pose[2])), 6),
            },
            "footprint": self.footprint.to_metadata(),
            "tolerances": self.tolerances.to_metadata(),
            "boundary_segments": [
                item.to_metadata() for item in self.boundary_segments
            ],
            "wheel_stops": [item.to_metadata() for item in self.wheel_stops],
            "verified_boundary": self.verified_boundary,
            "sources": list(self.sources),
            "unresolved": list(self.unresolved),
        }


@dataclass(frozen=True)
class EntryDirection:
    """One end of the slot axis, classified as an Entry direction candidate."""

    direction_id: str
    mouth_xy: tuple[float, float]
    entry_heading_rad: float
    boundary: Optional[BoundarySpec]
    legal: bool
    reasons: tuple[str, ...]
    unverified: bool
    #: The measured entry-face segment. ``None`` when the face was derived from
    #: the legacy envelope ray and no measured segment was associated.
    mouth_segment: Optional[
        tuple[tuple[float, float], tuple[float, float]]
    ] = None
    source_object_ids: tuple[str, ...] = ()
    face_status: str = "LEGACY_ENVELOPE_FACE"

    def to_metadata(self) -> dict:
        return {
            "direction_id": self.direction_id,
            "mouth_xy_m": [round(v, 6) for v in self.mouth_xy],
            "entry_heading_deg": round(
                math.degrees(_wrap(self.entry_heading_rad)), 6
            ),
            "boundary": None if self.boundary is None else self.boundary.to_metadata(),
            "mouth_segment_m": (
                None
                if self.mouth_segment is None
                else [
                    [round(v, 6) for v in self.mouth_segment[0]],
                    [round(v, 6) for v in self.mouth_segment[1]],
                ]
            ),
            "source_object_ids": list(self.source_object_ids),
            "face_status": self.face_status,
            "legal": self.legal,
            "reasons": list(self.reasons),
            "unverified": self.unverified,
        }


@dataclass(frozen=True)
class EntryCandidate:
    """A legal Entry direction with its derived pre-entry envelope."""

    candidate_id: str
    direction: EntryDirection
    bay_id: str
    target_pose: tuple[float, float, float]
    reference_xy: tuple[float, float]
    standoff_m: float
    standoffs_m: tuple[float, ...]
    lateral_offsets_m: tuple[float, ...]
    staging_endpoints: tuple[ApproachEndpoint, ...]
    alignment_region: tuple[float, float, float, float]
    slot_polygon: tuple[tuple[float, float], ...]
    fully_outside_standoff_m: float
    fully_outside_pose_clear: bool
    fully_outside_pose_detail: dict
    standoff_search: tuple[dict, ...]
    geometry_status: str
    unresolved: tuple[str, ...]
    sources: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "bay_id": self.bay_id,
            "direction": self.direction.to_metadata(),
            "target_pose": {
                "x_m": round(self.target_pose[0], 6),
                "y_m": round(self.target_pose[1], 6),
                "yaw_deg": round(math.degrees(_wrap(self.target_pose[2])), 6),
            },
            "reference_xy_m": [round(v, 6) for v in self.reference_xy],
            "standoff_m": round(self.standoff_m, 6),
            "standoffs_m": [round(v, 6) for v in self.standoffs_m],
            "lateral_offsets_m": [round(v, 6) for v in self.lateral_offsets_m],
            "alignment_region_m": {
                "x_m": [round(self.alignment_region[0], 6), round(self.alignment_region[1], 6)],
                "y_m": [round(self.alignment_region[2], 6), round(self.alignment_region[3], 6)],
            },
            "slot_polygon": [
                [round(x, 6), round(y, 6)] for x, y in self.slot_polygon
            ],
            "fully_outside_standoff_m": round(self.fully_outside_standoff_m, 6),
            "fully_outside_pose_clear": self.fully_outside_pose_clear,
            "fully_outside_pose_detail": dict(self.fully_outside_pose_detail),
            "staging_endpoint_count": len(self.staging_endpoints),
            "staging_endpoints": [
                item.to_metadata() for item in self.staging_endpoints
            ],
            "standoff_search": [dict(item) for item in self.standoff_search],
            "rejected_standoff_count": sum(
                1 for item in self.standoff_search if not item["grid_valid"]
            ),
            "geometry_status": self.geometry_status,
            "unresolved": list(self.unresolved),
            "sources": list(self.sources),
        }


@dataclass(frozen=True)
class EntryPlan:
    """All direction candidates and the legal Entry candidates for one bay."""

    bay: BayGeometry
    status: str
    directions: tuple[EntryDirection, ...]
    candidates: tuple[EntryCandidate, ...]
    reasons: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "bay_id": self.bay.bay_id,
            "status": self.status,
            "reasons": list(self.reasons),
            "directions": [item.to_metadata() for item in self.directions],
            "legal_direction_count": sum(
                1 for item in self.directions if item.legal
            ),
            "entry_candidate_count": len(self.candidates),
            "entry_candidates": [item.to_metadata() for item in self.candidates],
        }


def _boundary_at(
    point: tuple[float, float], boundaries: Sequence[BoundarySpec]
) -> Optional[BoundarySpec]:
    best: Optional[BoundarySpec] = None
    best_distance = 0.05
    for boundary in boundaries:
        ax, ay = boundary.start
        bx, by = boundary.end
        length_sq = (bx - ax) ** 2 + (by - ay) ** 2
        if length_sq <= _EPS:
            continue
        t = ((point[0] - ax) * (bx - ax) + (point[1] - ay) * (by - ay)) / length_sq
        t = max(0.0, min(1.0, t))
        px, py = ax + t * (bx - ax), ay + t * (by - ay)
        distance = math.hypot(point[0] - px, point[1] - py)
        if distance < best_distance:
            best_distance = distance
            best = boundary
    return best


def _derive_entry_directions(bay: BayGeometry) -> tuple[EntryDirection, ...]:
    """Classify both axis ends using only measured boundary facts.

    Forward-only policy: the travel direction at the mouth must be the parked
    heading, so only the end on the ``-heading`` side can be entered nose-first.
    The other end is reported with its reasons instead of being silently
    dropped.
    """

    forward = bay.forward
    directions: list[EntryDirection] = []
    for label, direction in (
        ("approach", (-forward[0], -forward[1])),
        ("far", (forward[0], forward[1])),
    ):
        mouth_x, mouth_y, distance = _ray_aabb_exit(
            bay.center_xy, direction, bay.envelope
        )
        boundary = _boundary_at((mouth_x, mouth_y), bay.boundary_segments)
        entry_heading = math.atan2(-direction[1], -direction[0])
        reasons: list[str] = []
        if boundary is None:
            reasons.append("no_measured_boundary_segment")
        elif boundary.kind == BOUNDARY_COLLISION:
            reasons.append("collision_boundary_closes_this_end")
        elif boundary.kind == BOUNDARY_UNKNOWN:
            reasons.append("boundary_kind_unknown")
        heading_error = abs(
            math.degrees(_wrap(entry_heading - bay.heading_rad))
        )
        if heading_error > 1e-6:
            reasons.append("entry_heading_incompatible_with_target_heading")
        blocking_stop = None
        for stop in bay.wheel_stops:
            distance_to_stop = math.hypot(
                mouth_x - stop.center[0], mouth_y - stop.center[1]
            )
            if distance_to_stop <= bay.footprint.half_length:
                blocking_stop = stop
                break
        if blocking_stop is not None:
            reasons.append("measured_wheel_stop_closes_this_end")
        directions.append(
            EntryDirection(
                direction_id=f"{bay.bay_id}_{label}_end",
                mouth_xy=(mouth_x, mouth_y),
                entry_heading_rad=entry_heading,
                boundary=boundary,
                legal=not reasons,
                reasons=tuple(reasons),
                unverified=(
                    boundary is None
                    or boundary.kind in (BOUNDARY_VISUAL_UNVERIFIED, BOUNDARY_UNKNOWN)
                    or geometry_requires_verification(boundary)
                ),
            )
        )
    return tuple(directions)


def geometry_requires_verification(boundary: BoundarySpec) -> bool:
    return not boundary.is_verified


def _pose_clear(
    inputs: SearchInputs, footprint: Footprint, x: float, y: float, yaw: float
) -> tuple[bool, dict]:
    cells = intersected_cells(inputs, x, y, yaw)
    if cells is None:
        return False, {
            "reason": "footprint_outside_cell_coverage",
            "known_cells": [],
            "unknown_cells": [],
        }
    known = [
        f"x{ix}_y{iy}" for ix, iy, status in cells if status == "KNOWN_OBSTACLE"
    ]
    unknown = [
        f"x{ix}_y{iy}" for ix, iy, status in cells if status == "UNKNOWN"
    ]
    if known or unknown:
        return False, {
            "reason": "footprint_not_measured_clear",
            "known_cells": known,
            "unknown_cells": unknown,
        }
    return True, {"reason": "clear", "known_cells": [], "unknown_cells": []}


def _grow_clear_region(
    inputs: SearchInputs,
    footprint: Footprint,
    reference: tuple[float, float],
    heading: float,
    *,
    max_along_m: float = 1.20,
    max_lateral_m: float = 0.60,
) -> tuple[float, float, float, float]:
    forward = (math.cos(heading), math.sin(heading))
    lateral = (-math.sin(heading), math.cos(heading))
    n_along = max(1, int(round(max_along_m / _REGION_STEP_M)))
    n_lat = max(1, int(round(max_lateral_m / _REGION_STEP_M)))

    def world(i: int, j: int) -> tuple[float, float]:
        return (
            reference[0]
            + forward[0] * (i * _REGION_STEP_M)
            + lateral[0] * (j * _REGION_STEP_M),
            reference[1]
            + forward[1] * (i * _REGION_STEP_M)
            + lateral[1] * (j * _REGION_STEP_M),
        )

    cache: dict[tuple[int, int], bool] = {}

    def clear(i: int, j: int) -> bool:
        if not (-n_along <= i <= n_along and -n_lat <= j <= n_lat):
            return False
        if (i, j) not in cache:
            x, y = world(i, j)
            cache[(i, j)] = _pose_clear(inputs, footprint, x, y, heading)[0]
        return cache[(i, j)]

    if not clear(0, 0):
        return (reference[0], reference[0], reference[1], reference[1])
    i_min = i_max = j_min = j_max = 0
    grown = True
    while grown:
        grown = False
        if i_min > -n_along and all(
            clear(i_min - 1, j) for j in range(j_min, j_max + 1)
        ):
            i_min -= 1
            grown = True
        if i_max < n_along and all(
            clear(i_max + 1, j) for j in range(j_min, j_max + 1)
        ):
            i_max += 1
            grown = True
        if j_min > -n_lat and all(
            clear(i, j_min - 1) for i in range(i_min, i_max + 1)
        ):
            j_min -= 1
            grown = True
        if j_max < n_lat and all(
            clear(i, j_max + 1) for i in range(i_min, i_max + 1)
        ):
            j_max += 1
            grown = True
    corners = [
        world(i_min, j_min),
        world(i_max, j_min),
        world(i_max, j_max),
        world(i_min, j_max),
    ]
    xs = [point[0] for point in corners]
    ys = [point[1] for point in corners]
    return (min(xs), max(xs), min(ys), max(ys))


def _derive_entry_candidate(
    bay: BayGeometry,
    direction: EntryDirection,
    inputs: SearchInputs,
    *,
    directional_region: Any = None,
) -> EntryCandidate:
    tolerance = bay.tolerances
    footprint = bay.footprint
    north = (-bay.forward[0], -bay.forward[1])
    lateral_axis = bay.lateral
    if directional_region is not None and getattr(
        directional_region, "status", None
    ) == "INFEASIBLE":
        raise ValueError(
            "directional usable region is infeasible: "
            + "; ".join(getattr(directional_region, "blockers", ()))
        )
    region_checker = getattr(directional_region, "staging_contains", None)
    laterals = (
        -tolerance.lateral_m,
        -0.5 * tolerance.lateral_m,
        0.0,
        0.5 * tolerance.lateral_m,
        tolerance.lateral_m,
    )
    standoff_offsets = (
        -tolerance.longitudinal_m,
        0.0,
        tolerance.longitudinal_m,
    )

    def staging_pose(standoff: float, lateral: float) -> tuple[float, float]:
        return (
            direction.mouth_xy[0]
            + north[0] * standoff
            + lateral_axis[0] * lateral,
            direction.mouth_xy[1]
            + north[1] * standoff
            + lateral_axis[1] * lateral,
        )

    # The nominal standoff is the farthest standoff for which every pose of the
    # production (longitudinal x lateral) acceptance grid is measured clear.
    search: list[dict] = []
    nominal: Optional[float] = None
    standoff = 0.10
    while standoff <= 2.90 + _EPS:
        failure = None
        for offset in standoff_offsets:
            candidate_standoff = standoff + offset
            if candidate_standoff <= 0.0:
                failure = {
                    "reason": "non_positive_standoff",
                    "standoff_m": round(candidate_standoff, 6),
                }
                break
            for lateral in laterals:
                x, y = staging_pose(candidate_standoff, lateral)
                ok, detail = _pose_clear(inputs, footprint, x, y, bay.heading_rad)
                if ok and callable(region_checker):
                    ok = bool(
                        region_checker(x, y, bay.heading_rad)
                    )
                    detail = {
                        "reason": (
                            "directional_staging_region_rejected"
                            if not ok
                            else "clear"
                        ),
                        "known_cells": [],
                        "unknown_cells": [],
                    }
                if not ok:
                    failure = {
                        "standoff_m": round(candidate_standoff, 6),
                        "lateral_m": round(lateral, 6),
                        "x_m": round(x, 6),
                        "y_m": round(y, 6),
                        "reason": detail["reason"],
                        "known_cells": detail["known_cells"][:6],
                        "unknown_cells": detail["unknown_cells"][:6],
                    }
                    break
            if failure is not None:
                break
        search.append(
            {
                "standoff_m": round(standoff, 6),
                "grid_valid": failure is None,
                "first_failure": failure,
            }
        )
        if failure is None:
            nominal = standoff
        standoff += _SEARCH_STEP_M
    if nominal is None:
        raise ValueError(
            "no staging acceptance envelope with a fully measured-clear "
            "footprint exists on the approach axis"
        )

    staging: list[ApproachEndpoint] = []
    for offset in standoff_offsets:
        for lateral in laterals:
            value = nominal + offset
            x, y = staging_pose(value, lateral)
            ok, detail = _pose_clear(inputs, footprint, x, y, bay.heading_rad)
            if ok and callable(region_checker):
                ok = bool(region_checker(x, y, bay.heading_rad))
                detail = {
                    "reason": (
                        "directional_staging_region_rejected"
                        if not ok
                        else "clear"
                    ),
                    "known_cells": [],
                    "unknown_cells": [],
                }
            if not ok:
                raise ValueError(
                    "derived staging acceptance pose is not measured clear: "
                    f"standoff={value:.3f} lateral={lateral:.3f}"
                )
            staging.append(
                ApproachEndpoint(
                    endpoint_id=f"staging_s{value:.3f}_l{lateral:+.3f}",
                    x=x,
                    y=y,
                    yaw_rad=bay.heading_rad,
                    standoff_m=value,
                    lateral_m=lateral,
                    source="measured_clear_staging_envelope",
                )
            )
    staging = sorted(staging, key=lambda item: item.endpoint_id)
    reference_xy = staging_pose(nominal, 0.0)

    # The allowed region must at least contain the whole acceptance envelope the
    # connector may deliver to. It is accepted only if every point of that box
    # is measured clear; otherwise the conservative grown box is used.
    along_low = nominal - tolerance.longitudinal_m
    along_high = nominal + tolerance.longitudinal_m
    envelope_corners = [
        staging_pose(along_high, tolerance.lateral_m),
        staging_pose(along_high, -tolerance.lateral_m),
        staging_pose(along_low, tolerance.lateral_m),
        staging_pose(along_low, -tolerance.lateral_m),
    ]
    envelope_box = (
        min(point[0] for point in envelope_corners),
        max(point[0] for point in envelope_corners),
        min(point[1] for point in envelope_corners),
        max(point[1] for point in envelope_corners),
    )
    envelope_clear = True
    step = 0.05
    x = envelope_box[0]
    while x <= envelope_box[1] + _EPS and envelope_clear:
        y = envelope_box[2]
        while y <= envelope_box[3] + _EPS:
            if not _pose_clear(inputs, footprint, x, y, bay.heading_rad)[0]:
                envelope_clear = False
                break
            y += step
        x += step
    if envelope_clear:
        region = envelope_box
    else:
        region = _grow_clear_region(
            inputs, footprint, reference_xy, bay.heading_rad
        )
    directional_aabb = (
        None
        if directional_region is None
        else getattr(directional_region, "staging_aabb", None)
    )
    if directional_aabb is not None:
        x_min = max(region[0], directional_aabb[0])
        x_max = min(region[1], directional_aabb[1])
        y_min = max(region[2], directional_aabb[2])
        y_max = min(region[3], directional_aabb[3])
        if x_min >= x_max or y_min >= y_max:
            raise ValueError(
                "directional staging region does not intersect the alignment "
                "acceptance envelope"
            )
        region = (x_min, x_max, y_min, y_max)
    usable_exit = _ray_aabb_exit(
        bay.center_xy,
        north,
        bay.usable_region,
    )
    fully_outside_standoff = footprint.half_length - (
        (direction.mouth_xy[0] - usable_exit[0]) * north[0]
        + (direction.mouth_xy[1] - usable_exit[1]) * north[1]
    )
    fully_outside_standoff = max(0.0, fully_outside_standoff)
    outside_x, outside_y = staging_pose(fully_outside_standoff, 0.0)
    outside_clear, outside_detail = _pose_clear(
        inputs, footprint, outside_x, outside_y, bay.heading_rad
    )

    unresolved = list(bay.unresolved)
    if not envelope_clear:
        unresolved.append(
            "the staging acceptance envelope box is not entirely measured "
            "clear; the alignment region is the conservative grown clear box"
        )
    if not outside_clear:
        unresolved.append(
            "the smallest standoff whose footprint is fully on the approach "
            f"side of the slot region ({fully_outside_standoff:.3f} m) is not "
            "measured clear"
        )
    region_production = True
    if directional_region is not None:
        region_status = str(
            getattr(directional_region, "status", "UNKNOWN")
        )
        if region_status != "FEASIBLE_CANDIDATE":
            unresolved.append(f"directional_usable_region:{region_status}")
            unresolved.extend(
                f"directional:{item}"
                for item in getattr(directional_region, "blockers", ())
            )
        if not bool(
            getattr(directional_region, "production_ready", False)
        ):
            region_production = False
            unresolved.append("directional_region_not_production_ready")
    standoffs = tuple(sorted({round(item.standoff_m, 6) for item in staging}))
    candidate_id = (
        f"{bay.bay_id}_{direction.direction_id.split('_')[-2]}_entry"
        if direction.face_status == "LEGACY_ENVELOPE_FACE"
        else f"{bay.bay_id}:{direction.direction_id}:entry"
    )
    return EntryCandidate(
        candidate_id=candidate_id,
        direction=direction,
        bay_id=bay.bay_id,
        target_pose=bay.target_pose,
        reference_xy=reference_xy,
        standoff_m=nominal,
        standoffs_m=standoffs,
        lateral_offsets_m=tuple(sorted(laterals)),
        staging_endpoints=tuple(staging),
        alignment_region=region,
        slot_polygon=bay.slot_polygon,
        fully_outside_standoff_m=fully_outside_standoff,
        fully_outside_pose_clear=outside_clear,
        fully_outside_pose_detail=dict(outside_detail),
        standoff_search=tuple(search),
        geometry_status=(
            GEOMETRY_STATUS_PRODUCTION
            if bay.verified_boundary and direction.legal and region_production
            else GEOMETRY_STATUS_DERIVED_ESTIMATED_BOUNDARY
        ),
        unresolved=tuple(unresolved),
        sources=(
            *bay.sources,
            *(
                ()
                if directional_region is None
                else (
                    "directional_usable_region:"
                    + str(getattr(directional_region, "status", "UNKNOWN")),
                )
            ),
        ),
    )


def derive_entry_plan(
    bay: BayGeometry,
    inputs: SearchInputs,
    *,
    entry_directions: Optional[Sequence[EntryDirection]] = None,
    directional_regions: Optional[Mapping[str, Any]] = None,
) -> EntryPlan:
    """Derive Entry directions and pre-entry envelopes for one measured bay.

    ``entry_directions`` accepts measured faces from
    :mod:`vln.carla.measured_entry_geometry`; when absent the validated legacy
    envelope-face derivation is used unchanged. ``directional_regions`` maps a
    direction id to a :class:`DirectionalUsableRegion` and only adds
    constraints; it never promotes a candidate to production.
    """

    directions = (
        _derive_entry_directions(bay)
        if entry_directions is None
        else tuple(entry_directions)
    )
    legal = [item for item in directions if item.legal]
    if not legal:
        return EntryPlan(
            bay=bay,
            status=GEOMETRY_STATUS_UNRESOLVED,
            directions=directions,
            candidates=(),
            reasons=tuple(
                f"{item.direction_id}: {','.join(item.reasons)}"
                for item in directions
            ),
        )
    candidates: list[EntryCandidate] = []
    reasons: list[str] = []
    region_index = dict(directional_regions or {})
    for direction in legal:
        try:
            candidates.append(
                _derive_entry_candidate(
                    bay,
                    direction,
                    inputs,
                    directional_region=region_index.get(direction.direction_id),
                )
            )
        except ValueError as error:
            reasons.append(f"{direction.direction_id}: {error}")
    return EntryPlan(
        bay=bay,
        status="OK" if candidates else GEOMETRY_STATUS_UNRESOLVED,
        directions=directions,
        candidates=tuple(candidates),
        reasons=tuple(reasons),
    )


def build_alignment_target(bay: BayGeometry, candidate: EntryCandidate) -> AlignmentTarget:
    """Production AlignmentTarget for one derived Entry candidate."""

    region = candidate.alignment_region
    if region[0] >= region[1] or region[2] >= region[3]:
        raise ValueError("the measured alignment region is empty")
    return AlignmentTarget(
        task_id=f"{bay.bay_id}:alignment",
        target_id=bay.bay_id,
        bay_id=bay.bay_id,
        slot_node_id=bay.slot_node_id,
        approach_node_id=f"{bay.slot_node_id}_mouth",
        approach_node_xy=(
            float(candidate.direction.mouth_xy[0]),
            float(candidate.direction.mouth_xy[1]),
        ),
        entry_node_id=f"{bay.slot_node_id}_entry",
        entry_xy=candidate.direction.mouth_xy,
        reference_xy=candidate.reference_xy,
        reference_heading_rad=candidate.direction.entry_heading_rad,
        standoff_m=candidate.standoff_m,
        bay_polygon=candidate.slot_polygon,
        bay_center=bay.center_xy,
        footprint=bay.footprint,
        region_x_min=region[0],
        region_x_max=region[1],
        region_y_min=region[2],
        region_y_max=region[3],
        tolerances=bay.tolerances,
        obstacle_points=(),
        source="derived from measured bay geometry",
        geometry_status=candidate.geometry_status,
    )


def _densified_obstacle_points(
    inputs: SearchInputs, route_points
) -> tuple[tuple[float, float], ...]:
    xs = [point[0] for point in route_points]
    ys = [point[1] for point in route_points]
    x_min, x_max = min(xs) - 4.0, max(xs) + 4.0
    y_min, y_max = min(ys) - 4.0, max(ys) + 4.0
    points: list[tuple[float, float]] = []
    for obstacle in inputs.w6.known_obstacles:
        corners = obstacle.polygon
        cx = sum(point[0] for point in corners) / len(corners)
        cy = sum(point[1] for point in corners) / len(corners)
        if not (x_min <= cx <= x_max and y_min <= cy <= y_max):
            continue
        for index, start in enumerate(corners):
            end = corners[(index + 1) % len(corners)]
            length = math.hypot(end[0] - start[0], end[1] - start[1])
            count = max(1, int(math.ceil(length / 0.20)))
            for step in range(count):
                t = step / count
                points.append(
                    (
                        float(start[0] + (end[0] - start[0]) * t),
                        float(start[1] + (end[1] - start[1]) * t),
                    )
                )
    return tuple(points)


def build_entry_route(
    bay: BayGeometry,
    candidate: EntryCandidate,
    staging_pose: tuple[float, float, float],
    inputs: SearchInputs,
    *,
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
) -> tuple[EntryRoute, dict]:
    """Production EntryRoute from a staging pose to the derived target pose."""

    if len(staging_pose) != 3:
        raise ValueError("staging_pose must be (x, y, yaw)")
    for value in staging_pose:
        _finite(value, "staging_pose")
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    final_x, final_y, final_heading = candidate.target_pose
    points: list[tuple[float, float]] = [
        (float(staging_pose[0]), float(staging_pose[1]))
    ]
    mouth = candidate.direction.mouth_xy
    if math.hypot(mouth[0] - points[0][0], mouth[1] - points[0][1]) > 0.02:
        points.append((float(mouth[0]), float(mouth[1])))
    if math.hypot(final_x - points[-1][0], final_y - points[-1][1]) > 0.02:
        points.append((float(final_x), float(final_y)))
    deduped: list[tuple[float, float]] = []
    for point in points:
        if deduped and math.hypot(
            point[0] - deduped[-1][0], point[1] - deduped[-1][1]
        ) <= 1e-6:
            continue
        deduped.append(point)
    if len(deduped) < 2:
        raise ValueError("entry route has no length")
    route_points = tuple(deduped)
    cumulative = [0.0]
    for index in range(1, len(route_points)):
        cumulative.append(
            cumulative[-1]
            + math.hypot(
                route_points[index][0] - route_points[index - 1][0],
                route_points[index][1] - route_points[index - 1][1],
            )
        )
    cumulative_tuple = tuple(cumulative)
    segments = build_segments(
        route_points,
        cumulative_tuple,
        max_segment_distance_m=budget.max_segment_distance_m,
        target_heading_rad=final_heading,
    )
    route_hash = entry_route_hash(
        points=route_points,
        segments=segments,
        target_pose=(final_x, final_y),
        target_heading_rad=final_heading,
        bay_id=bay.bay_id,
        slot_node_id=bay.slot_node_id,
        approach_node_id=f"{bay.slot_node_id}_mouth",
    )
    route = EntryRoute(
        task_id=f"{bay.bay_id}:entry",
        bay_id=bay.bay_id,
        slot_node_id=bay.slot_node_id,
        approach_node_id=f"{bay.slot_node_id}_mouth",
        start_pose=(float(staging_pose[0]), float(staging_pose[1]), float(staging_pose[2])),
        points=route_points,
        cumulative=cumulative_tuple,
        segments=segments,
        target_pose=(final_x, final_y),
        target_heading_rad=final_heading,
        bay_polygon=candidate.slot_polygon,
        footprint=bay.footprint,
        obstacle_points=_densified_obstacle_points(inputs, route_points),
        tolerances=tolerances,
        route_hash=route_hash,
        route_id=f"{bay.bay_id}-entry-{route_hash[:12]}",
        source="derived from measured bay geometry",
        geometry_status=candidate.geometry_status,
    )
    return route, route_geometry_audit(route)


def _route_cell_audit(inputs: SearchInputs, route: EntryRoute) -> dict:
    known_cells: set[tuple[int, int]] = set()
    unknown_cells: set[tuple[int, int]] = set()
    known_poses = 0
    unknown_poses = 0
    outside = 0
    first_known = None
    first_unknown = None
    step = 0.10
    samples = int(math.floor(route.length_m / step)) + 1
    for index in range(samples + 1):
        s = min(route.length_m, index * step)
        x, y = route.point_at_s(s)
        yaw = route.tangent_at_s(s)
        cells = intersected_cells(inputs, x, y, yaw)
        if cells is None:
            outside += 1
            continue
        known = [
            f"x{ix}_y{iy}" for ix, iy, status in cells if status == "KNOWN_OBSTACLE"
        ]
        unknown = [
            f"x{ix}_y{iy}" for ix, iy, status in cells if status == "UNKNOWN"
        ]
        for ix, iy, status in cells:
            if status == "KNOWN_OBSTACLE":
                known_cells.add((ix, iy))
            elif status == "UNKNOWN":
                unknown_cells.add((ix, iy))
        if known:
            known_poses += 1
            if first_known is None:
                first_known = {"s_m": round(s, 6), "x_m": round(x, 6), "y_m": round(y, 6), "cells": known}
        if unknown:
            unknown_poses += 1
            if first_unknown is None:
                first_unknown = {"s_m": round(s, 6), "x_m": round(x, 6), "y_m": round(y, 6), "cells": unknown}
        if s >= route.length_m - 1e-9:
            break
    return {
        "sample_step_m": step,
        "sample_count": samples + 1,
        "known_obstacle_cell_count": len(known_cells),
        "unknown_cell_count": len(unknown_cells),
        "known_obstacle_pose_count": known_poses,
        "unknown_pose_count": unknown_poses,
        "outside_coverage_pose_count": outside,
        "known_obstacle_cells": [f"x{ix}_y{iy}" for ix, iy in sorted(known_cells)],
        "first_known_pose": first_known,
        "first_unknown_pose": first_unknown,
    }


def evaluate_entry_pose(
    bay: BayGeometry,
    candidate: EntryCandidate,
    inputs: SearchInputs,
    endpoint: ApproachEndpoint,
) -> dict:
    """Run production Alignment + Entry for one derived staging pose."""

    target = build_alignment_target(bay, candidate)
    measurement = measure_alignment(
        target,
        x=endpoint.x,
        y=endpoint.y,
        yaw_rad=endpoint.yaw_rad,
        speed_mps=0.0,
        stopped=True,
    )
    tolerance = bay.tolerances
    reasons: list[str] = []
    boundary_unresolved = False
    if not measurement.inside_allowed_region:
        reasons.append("alignment_pose_outside_region")
    if measurement.reference_inside_bay:
        reasons.append("alignment_pose_inside_bay")
    if abs(measurement.lateral_error_m) > tolerance.lateral_m + _EPS:
        reasons.append(f"alignment_lateral:{measurement.lateral_error_m}")
    if abs(measurement.longitudinal_error_m) > tolerance.longitudinal_m + _EPS:
        reasons.append(f"alignment_longitudinal:{measurement.longitudinal_error_m}")
    if abs(measurement.heading_error_deg) > tolerance.heading_deg + _EPS:
        reasons.append(f"alignment_heading:{measurement.heading_error_deg}")
    boundary_ok = (
        measurement.boundary_clearance_m is not None
        and measurement.boundary_clearance_m >= tolerance.boundary_clearance_m
    )
    if not boundary_ok:
        # The derived slot polygon is the conservative usable-region candidate
        # whose edge is the mouth, so a staging pose that straddles the mouth
        # reports zero clearance. That is an unverified-boundary artefact, kept
        # UNRESOLVED (never a pass) rather than silently dropped.
        if candidate.geometry_status != GEOMETRY_STATUS_PRODUCTION:
            boundary_unresolved = True
        else:
            reasons.append(f"alignment_boundary:{measurement.boundary_clearance_m}")

    route, audit = build_entry_route(
        bay, candidate, (endpoint.x, endpoint.y, endpoint.yaw_rad), inputs
    )
    cell_audit = _route_cell_audit(inputs, route)
    entry_reasons = list(audit["reasons"])
    if cell_audit["known_obstacle_cell_count"]:
        entry_reasons.append("entry_footprint_intersects_known_obstacle_cell")
    if cell_audit["outside_coverage_pose_count"]:
        entry_reasons.append("entry_footprint_outside_cell_coverage")
    entry_unknown = bool(cell_audit["unknown_cell_count"])

    if entry_reasons:
        entry_status = ENTRY_REJECTED
    elif entry_unknown:
        entry_status = ENTRY_UNKNOWN
    else:
        entry_status = ENTRY_OK
    if reasons:
        status, ok = ALIGNMENT_REJECTED, False
    elif boundary_unresolved:
        status, ok = ALIGNMENT_BOUNDARY_UNRESOLVED, None
    elif entry_status == ENTRY_REJECTED:
        status, ok = ENTRY_REJECTED, False
    elif entry_status == ENTRY_UNKNOWN:
        status, ok = ENTRY_UNKNOWN, None
    else:
        status, ok = ENTRY_OK, True
    return {
        "status": status,
        "ok": ok,
        "reasons": list(dict.fromkeys(reasons + entry_reasons)),
        "geometry_status": candidate.geometry_status,
        "unresolved": list(candidate.unresolved),
        "endpoint_id": endpoint.endpoint_id,
        "alignment": {
            "status": (
                "REJECTED"
                if reasons
                else ("BOUNDARY_UNRESOLVED" if boundary_unresolved else "OK")
            ),
            "reasons": reasons,
            "boundary_check": {
                "clearance_m": measurement.boundary_clearance_m,
                "required_m": tolerance.boundary_clearance_m,
                "status": (
                    "OK"
                    if boundary_ok
                    else (
                        "UNRESOLVED_ESTIMATED_BOUNDARY"
                        if boundary_unresolved
                        else "FAILED"
                    )
                ),
            },
            "measurement": measurement.to_metadata(),
        },
        "entry_route": {
            "status": entry_status,
            "route_hash": route.route_hash,
            "route_id": route.route_id,
            "route_length_m": round(route.length_m, 6),
            "route_points": [[round(x, 6), round(y, 6)] for x, y in route.points],
            "target_pose": [round(v, 6) for v in candidate.target_pose[:2]],
            "target_heading_deg": round(
                math.degrees(_wrap(candidate.target_pose[2])), 6
            ),
            "audit": audit,
            "cell_audit": cell_audit,
            "bay_polygon": [
                [round(x, 6), round(y, 6)] for x, y in candidate.slot_polygon
            ],
        },
    }


def entry_handoff(bay: BayGeometry, candidate: EntryCandidate, inputs: SearchInputs):
    """Build the planner ``EntryHandoff`` wired to this production audit."""

    from vln.carla.scene_approach_planning import EntryHandoff

    cache: dict[str, dict] = {}

    def evaluate(endpoint: ApproachEndpoint) -> dict:
        if endpoint.endpoint_id not in cache:
            cache[endpoint.endpoint_id] = evaluate_entry_pose(
                bay, candidate, inputs, endpoint
            )
        return cache[endpoint.endpoint_id]

    return EntryHandoff(
        entry_xy=candidate.direction.mouth_xy,
        approach_heading_rad=candidate.direction.entry_heading_rad,
        standoffs_m=candidate.standoffs_m,
        lateral_offsets_m=candidate.lateral_offsets_m,
        source="derived Entry candidate (measured bay geometry)",
        production_route_defined=False,
        alignment_target=None,
        reference_xy=candidate.reference_xy,
        geometry_status=candidate.geometry_status,
        entry_evaluator=evaluate,
    )
