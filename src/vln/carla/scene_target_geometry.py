"""Scene-derived parking-slot geometry from measured boundaries.

The production Entry model (:mod:`vln.carla.target_entry_geometry`) starts from
a hand-built :class:`~vln.carla.target_entry_geometry.BayGeometry`. This module
derives those bay records from evidence instead of a per-scene table:

* **dividers** - measured segments whose length matches a stall depth; adjacent
  parallel dividers bound one stall;
* **row lines** - longer measured segments; the line on one side of the stall
  is the aisle mouth, the line on the other side is the back boundary;
* **wheel stops** - independently measured stops; a stop (or a collision
  boundary) identifies the back side and is never used to invent one;
* **occupancy grid** - the measured cell grid; it decides which side is open
  space when no stop/back boundary is present, and it classifies the slot
  itself as CLEAR, OCCUPIED, UNKNOWN or OUTSIDE.

The result is a :class:`SceneTargetInventory` of :class:`DerivedSlot` records.
A slot is only converted into the production ``BayGeometry`` / ``EntryPlan``
when its nine-geometry is measured well enough; otherwise the uncertainty is
kept as an explicit ``UNKNOWN`` state with the measured quad still reported.
No default width, depth, centre, heading or entry direction is filled in.

:func:`build_slot_approach_scene` then produces an ``ApproachScene`` that the
existing ``plan_scene_approach`` / ``plan_connector_topology`` planners accept:
the connector target is the derived alignment reference, the acceptance region
is the derived alignment region, and the Entry audit is the production
``evaluate_entry_pose``.

Nothing here imports CARLA, starts a session, moves a vehicle or changes a
production threshold.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    SearchInputs,
)
from vln.carla.parking_geometry import point_in_polygon
from vln.carla.scene_approach_planning import (
    HANDOFF_STAGING_ENTRY,
    ApproachScene,
    EntryHandoff,
)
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
    derive_entry_plan,
    evaluate_entry_pose,
)
from vln.carla.target_slot_usability import AxisAlignedRegion
from vln.parking.alignment import AlignmentTarget

__all__ = [
    "BOUNDARY_KINDS",
    "SCHEMA",
    "SLOT_ENTRY_CARDINAL_UNSUPPORTED",
    "SLOT_ENTRY_NOT_EVALUATED",
    "SLOT_ENTRY_DERIVED",
    "SLOT_ENTRY_UNRESOLVED",
    "SLOT_GEOMETRY_MEASURED",
    "SLOT_GEOMETRY_OUTSIDE",
    "SLOT_GEOMETRY_UNKNOWN",
    "SLOT_GEOMETRY_UNVERIFIED",
    "SLOT_OCCUPANCY_CLEAR",
    "SLOT_OCCUPANCY_OCCUPIED",
    "SLOT_OCCUPANCY_OUTSIDE",
    "SLOT_OCCUPANCY_UNKNOWN",
    "DerivedSlot",
    "SceneBoundary",
    "SceneTargetInventory",
    "SceneWheelStop",
    "SlotDetectionConfig",
    "build_slot_approach_scene",
    "build_slot_entry_handoff",
    "derive_scene_targets",
    "derive_slot_from_bay_geometry",
    "slot_wheel_stop_polygon",
]

SCHEMA = "vln.carla.scene_target_geometry.v1"

SLOT_GEOMETRY_MEASURED = "MEASURED_GEOMETRY"
SLOT_GEOMETRY_UNVERIFIED = "MEASURED_UNVERIFIED_BOUNDARY"
SLOT_GEOMETRY_UNKNOWN = "UNKNOWN_GEOMETRY"
SLOT_GEOMETRY_OUTSIDE = "OUTSIDE_COVERAGE"

SLOT_OCCUPANCY_CLEAR = "CLEAR"
SLOT_OCCUPANCY_OCCUPIED = "OCCUPIED"
SLOT_OCCUPANCY_UNKNOWN = "UNKNOWN"
SLOT_OCCUPANCY_OUTSIDE = "OUTSIDE"

SLOT_ENTRY_DERIVED = "ENTRY_PLAN_DERIVED"
SLOT_ENTRY_UNRESOLVED = "ENTRY_UNRESOLVED"
SLOT_ENTRY_CARDINAL_UNSUPPORTED = "CARDINAL_ROTATION_UNSUPPORTED"
SLOT_ENTRY_NOT_EVALUATED = "NOT_EVALUATED"

BOUNDARY_KINDS = (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_VISUAL_UNVERIFIED,
    BOUNDARY_UNKNOWN,
)
_VERIFIED_BOUNDARY_KINDS = (BOUNDARY_COLLISION, BOUNDARY_PAINTED)
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _point(value: object, name: str) -> tuple[float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 2:
        raise ValueError(f"{name} must be an (x, y) pair")
    return (_finite(value[0], f"{name}.x"), _finite(value[1], f"{name}.y"))


def _unit(dx: float, dy: float, name: str) -> tuple[float, float]:
    length = math.hypot(dx, dy)
    if length <= _EPS:
        raise ValueError(f"{name} has zero length")
    return (dx / length, dy / length)


def _wrap(value: float) -> float:
    return math.remainder(value, 2.0 * math.pi)


def _cross(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _dot(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _mid(
    a: tuple[float, float], b: tuple[float, float]
) -> tuple[float, float]:
    return (0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]))


def _is_cardinal(heading_rad: float) -> bool:
    quarter = heading_rad / (0.5 * math.pi)
    return abs(quarter - round(quarter)) <= 1e-9


def _sanitize(text: str) -> str:
    return "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in text)


@dataclass(frozen=True)
class SceneBoundary:
    """One measured boundary segment with its evidence kind kept explicit."""

    edge_id: str
    start: tuple[float, float]
    end: tuple[float, float]
    kind: str
    source: str

    def __post_init__(self) -> None:
        if type(self.edge_id) is not str or not self.edge_id.strip():
            raise ValueError("edge_id must be non-blank")
        if self.kind not in BOUNDARY_KINDS:
            raise ValueError(f"unknown boundary kind {self.kind!r}")
        if type(self.source) is not str or not self.source.strip():
            raise ValueError("boundary source must be non-blank")
        object.__setattr__(self, "start", _point(self.start, "start"))
        object.__setattr__(self, "end", _point(self.end, "end"))
        if math.dist(self.start, self.end) <= _EPS:
            raise ValueError("boundary segment must have non-zero length")

    @property
    def length_m(self) -> float:
        return math.dist(self.start, self.end)

    @property
    def direction(self) -> tuple[float, float]:
        return _unit(
            self.end[0] - self.start[0],
            self.end[1] - self.start[1],
            self.edge_id,
        )

    @property
    def verified(self) -> bool:
        return self.kind in _VERIFIED_BOUNDARY_KINDS

    def to_spec(self) -> BoundarySpec:
        return BoundarySpec(
            edge_id=self.edge_id,
            start=self.start,
            end=self.end,
            kind=self.kind,
            source=self.source,
        )

    def to_metadata(self) -> dict:
        return {
            "edge_id": self.edge_id,
            "start_m": [round(v, 6) for v in self.start],
            "end_m": [round(v, 6) for v in self.end],
            "length_m": round(self.length_m, 6),
            "kind": self.kind,
            "source": self.source,
        }


@dataclass(frozen=True)
class SceneWheelStop:
    """One independently measured wheel stop."""

    stop_id: str
    center: tuple[float, float]
    start: tuple[float, float]
    end: tuple[float, float]

    def __post_init__(self) -> None:
        if type(self.stop_id) is not str or not self.stop_id.strip():
            raise ValueError("stop_id must be non-blank")
        object.__setattr__(self, "center", _point(self.center, "stop center"))
        object.__setattr__(self, "start", _point(self.start, "stop start"))
        object.__setattr__(self, "end", _point(self.end, "stop end"))

    def to_spec(self) -> WheelStopSpec:
        return WheelStopSpec(
            center=self.center, start=self.start, end=self.end
        )

    def to_metadata(self) -> dict:
        return {
            "stop_id": self.stop_id,
            "center_m": [round(v, 6) for v in self.center],
            "start_m": [round(v, 6) for v in self.start],
            "end_m": [round(v, 6) for v in self.end],
        }


@dataclass(frozen=True)
class SlotDetectionConfig:
    """Bounded detection parameters. They gate detection, never fill geometry."""

    min_slot_width_m: float = 2.0
    max_slot_width_m: float = 3.6
    min_slot_depth_m: float = 4.0
    max_slot_depth_m: float = 8.0
    angle_tolerance_deg: float = 6.0
    width_tolerance_m: float = 0.30
    depth_tolerance_m: float = 0.35
    boundary_match_m: float = 0.25
    wheel_stop_match_m: float = 0.75
    occupancy_offsets_m: tuple[float, ...] = (0.5, 1.0, 1.5)
    max_candidates: int = 32

    def __post_init__(self) -> None:
        for name in (
            "min_slot_width_m",
            "max_slot_width_m",
            "min_slot_depth_m",
            "max_slot_depth_m",
            "angle_tolerance_deg",
            "width_tolerance_m",
            "depth_tolerance_m",
            "boundary_match_m",
            "wheel_stop_match_m",
        ):
            if _finite(getattr(self, name), name) <= 0.0:
                raise ValueError(f"{name} must be positive")
        if self.min_slot_width_m >= self.max_slot_width_m:
            raise ValueError("min_slot_width_m must be below max_slot_width_m")
        if self.min_slot_depth_m >= self.max_slot_depth_m:
            raise ValueError("min_slot_depth_m must be below max_slot_depth_m")
        if not self.occupancy_offsets_m:
            raise ValueError("occupancy_offsets_m must not be empty")
        for offset in self.occupancy_offsets_m:
            if _finite(offset, "occupancy offset") <= 0.0:
                raise ValueError("occupancy offsets must be positive")
        if type(self.max_candidates) is not int or self.max_candidates < 1:
            raise ValueError("max_candidates must be a positive int")

    def to_metadata(self) -> dict:
        return {
            "min_slot_width_m": self.min_slot_width_m,
            "max_slot_width_m": self.max_slot_width_m,
            "min_slot_depth_m": self.min_slot_depth_m,
            "max_slot_depth_m": self.max_slot_depth_m,
            "angle_tolerance_deg": self.angle_tolerance_deg,
            "width_tolerance_m": self.width_tolerance_m,
            "depth_tolerance_m": self.depth_tolerance_m,
            "boundary_match_m": self.boundary_match_m,
            "wheel_stop_match_m": self.wheel_stop_match_m,
            "occupancy_offsets_m": list(self.occupancy_offsets_m),
            "max_candidates": self.max_candidates,
        }


@dataclass(frozen=True)
class DerivedSlot:
    """One detected slot with geometry, occupancy and Entry evidence.

    ``entry_status`` records whether the production Entry planner derived a
    legal direction and its staging envelope; the per-pose production audit is
    still run by ``evaluate_entry_pose`` at execution time.
    """

    slot_id: str
    geometry_status: str
    occupancy_status: str
    entry_status: str
    center_xy: tuple[float, float]
    heading_rad: float
    width_m: float
    depth_m: float
    slot_polygon: tuple[tuple[float, float], ...]
    mouth_segment: tuple[tuple[float, float], tuple[float, float]]
    back_segment: tuple[tuple[float, float], tuple[float, float]]
    boundary_segments: tuple[BoundarySpec, ...]
    wheel_stops: tuple[WheelStopSpec, ...]
    bay: Optional[BayGeometry]
    entry_plan: Optional[EntryPlan]
    entry_candidate: Optional[EntryCandidate]
    alignment_target: Optional[AlignmentTarget]
    approach_endpoints: tuple[Any, ...]
    unresolved: tuple[str, ...]
    evidence: Mapping[str, Any] = field(default_factory=dict)

    @property
    def clear(self) -> bool:
        return self.occupancy_status == SLOT_OCCUPANCY_CLEAR

    @property
    def production_geometry(self) -> bool:
        return self.geometry_status == SLOT_GEOMETRY_MEASURED

    def to_metadata(self, include_geometry: bool = True) -> dict:
        record = {
            "slot_id": self.slot_id,
            "geometry_status": self.geometry_status,
            "occupancy_status": self.occupancy_status,
            "entry_status": self.entry_status,
            "center_xy_m": [round(v, 6) for v in self.center_xy],
            "heading_deg": round(math.degrees(_wrap(self.heading_rad)), 6),
            "width_m": round(self.width_m, 6),
            "depth_m": round(self.depth_m, 6),
            "mouth_segment_m": [
                [round(v, 6) for v in self.mouth_segment[0]],
                [round(v, 6) for v in self.mouth_segment[1]],
            ],
            "back_segment_m": [
                [round(v, 6) for v in self.back_segment[0]],
                [round(v, 6) for v in self.back_segment[1]],
            ],
            "slot_polygon": [
                [round(x, 6), round(y, 6)] for x, y in self.slot_polygon
            ],
            "boundary_segments": [
                item.to_metadata() for item in self.boundary_segments
            ],
            "wheel_stops": [item.to_metadata() for item in self.wheel_stops],
            "entry_candidate_count": (
                0 if self.entry_plan is None else len(self.entry_plan.candidates)
            ),
            "staging_endpoint_count": len(self.approach_endpoints),
            "alignment_target_available": self.alignment_target is not None,
            "unresolved": list(self.unresolved),
            "evidence": dict(self.evidence),
        }
        if include_geometry:
            record["bay_geometry"] = (
                None if self.bay is None else self.bay.to_metadata()
            )
            record["entry_plan"] = (
                None if self.entry_plan is None else self.entry_plan.to_metadata()
            )
            record["alignment_target"] = (
                None
                if self.alignment_target is None
                else {
                    "entry_xy_m": [
                        round(v, 6) for v in self.alignment_target.entry_xy
                    ],
                    "reference_xy_m": [
                        round(v, 6) for v in self.alignment_target.reference_xy
                    ],
                    "standoff_m": round(self.alignment_target.standoff_m, 6),
                    "geometry_status": self.alignment_target.geometry_status,
                }
            )
        return record


@dataclass(frozen=True)
class SceneTargetInventory:
    """All slots detected in one measured scene."""

    scene_id: str
    inputs: Optional[SearchInputs]
    config: SlotDetectionConfig
    slots: tuple[DerivedSlot, ...]
    detection: Mapping[str, Any]

    def __post_init__(self) -> None:
        if type(self.scene_id) is not str or not self.scene_id.strip():
            raise ValueError("scene_id must be non-blank")

    def slot(self, slot_id: str) -> DerivedSlot:
        for item in self.slots:
            if item.slot_id == slot_id:
                return item
        raise KeyError(slot_id)

    @property
    def measured_slots(self) -> tuple[DerivedSlot, ...]:
        return tuple(
            item
            for item in self.slots
            if item.geometry_status
            in (SLOT_GEOMETRY_MEASURED, SLOT_GEOMETRY_UNVERIFIED)
        )

    @property
    def clear_slots(self) -> tuple[DerivedSlot, ...]:
        return tuple(item for item in self.slots if item.clear)

    @property
    def unknown_slots(self) -> tuple[DerivedSlot, ...]:
        return tuple(
            item
            for item in self.slots
            if item.geometry_status
            in (SLOT_GEOMETRY_UNKNOWN, SLOT_GEOMETRY_OUTSIDE)
            or item.occupancy_status == SLOT_OCCUPANCY_UNKNOWN
        )

    def to_metadata(self, include_slots: bool = True) -> dict:
        record = {
            "schema": SCHEMA,
            "scene_id": self.scene_id,
            "config": self.config.to_metadata(),
            "slot_count": len(self.slots),
            "clear_slot_ids": [item.slot_id for item in self.clear_slots],
            "unknown_slot_ids": [item.slot_id for item in self.unknown_slots],
            "detection": dict(self.detection),
        }
        if include_slots:
            record["slots"] = [item.to_metadata() for item in self.slots]
        return record


def _coverage_bounds(inputs: SearchInputs) -> tuple[float, float, float, float]:
    return inputs.cells.coverage_bounds


def _inside_bounds(
    point: tuple[float, float], bounds: tuple[float, float, float, float]
) -> bool:
    x_min, x_max, y_min, y_max = bounds
    return (
        x_min - _EPS <= point[0] <= x_max + _EPS
        and y_min - _EPS <= point[1] <= y_max + _EPS
    )


def _occupancy_at(
    inputs: SearchInputs,
    x: float,
    y: float,
    yaw_rad: float,
) -> tuple[str, dict]:
    cells = intersected_cells(inputs, x, y, yaw_rad)
    if cells is None:
        return SLOT_OCCUPANCY_OUTSIDE, {
            "known_cells": [],
            "unknown_cells": [],
            "outside_coverage": True,
        }
    known = [f"x{ix}_y{iy}" for ix, iy, status in cells if status == STATUS_KNOWN]
    unknown = [
        f"x{ix}_y{iy}" for ix, iy, status in cells if status == STATUS_UNKNOWN
    ]
    if known:
        status = SLOT_OCCUPANCY_OCCUPIED
    elif unknown:
        status = SLOT_OCCUPANCY_UNKNOWN
    else:
        status = SLOT_OCCUPANCY_CLEAR
    return status, {
        "known_cells": known[:12],
        "unknown_cells": unknown[:12],
        "outside_coverage": False,
    }


def _convex(quad: Sequence[tuple[float, float]]) -> bool:
    signs = []
    count = len(quad)
    for index in range(count):
        a = quad[index - 1]
        b = quad[index]
        c = quad[(index + 1) % count]
        signs.append(
            (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        )
    return all(value > 1e-9 for value in signs) or all(
        value < -1e-9 for value in signs
    )


def _row_line_near(
    first: tuple[float, float],
    second: tuple[float, float],
    boundaries: Sequence[SceneBoundary],
    config: SlotDetectionConfig,
) -> Optional[SceneBoundary]:
    axis = _unit(second[0] - first[0], second[1] - first[1], "row query")
    limit = math.sin(math.radians(config.angle_tolerance_deg))
    best: Optional[SceneBoundary] = None
    best_distance = config.boundary_match_m + _EPS
    for boundary in boundaries:
        if abs(_cross(axis, boundary.direction)) > limit:
            continue
        midpoint = _mid(boundary.start, boundary.end)
        offset = (midpoint[0] - first[0], midpoint[1] - first[1])
        distance = abs(_cross(axis, offset))
        if distance < best_distance:
            best, best_distance = boundary, distance
    return best


def _wheel_stop_near(
    point: tuple[float, float],
    stops: Sequence[SceneWheelStop],
    radius_m: float,
) -> Optional[SceneWheelStop]:
    for stop in stops:
        if math.dist(point, stop.center) <= radius_m + _EPS:
            return stop
    return None


def _cell_status_at(
    inputs: SearchInputs, x: float, y: float
) -> str:
    """Measured status of the cell containing one point (no footprint)."""

    cells = inputs.cells
    ix = int(round((x - cells.origin_x) / cells.step_m))
    iy = int(round((y - cells.origin_y) / cells.step_m))
    if ix < 0 or iy < 0 or ix >= cells.nx or iy >= cells.ny:
        return SLOT_OCCUPANCY_OUTSIDE
    status = cells.status(ix, iy)
    if status == STATUS_KNOWN:
        return SLOT_OCCUPANCY_OCCUPIED
    if status == STATUS_UNKNOWN:
        return SLOT_OCCUPANCY_UNKNOWN
    return SLOT_OCCUPANCY_CLEAR


def _side_evidence(
    inputs: SearchInputs,
    side: tuple[tuple[float, float], tuple[float, float]],
    beyond: tuple[float, float],
    boundaries: Sequence[SceneBoundary],
    stops: Sequence[SceneWheelStop],
    config: SlotDetectionConfig,
) -> dict:
    """Evidence for one candidate back side; ``beyond`` points out of the slot."""

    midpoint = _mid(side[0], side[1])
    stop = _wheel_stop_near(midpoint, stops, config.wheel_stop_match_m)
    row = _row_line_near(side[0], side[1], boundaries, config)
    along = _unit(side[1][0] - side[0][0], side[1][1] - side[0][1], "side")
    known = unknown = clear = outside = 0
    for offset in config.occupancy_offsets_m:
        for lateral in (-0.5, 0.0, 0.5):
            status = _cell_status_at(
                inputs,
                midpoint[0] + beyond[0] * offset + along[0] * lateral,
                midpoint[1] + beyond[1] * offset + along[1] * lateral,
            )
            if status == SLOT_OCCUPANCY_OCCUPIED:
                known += 1
            elif status == SLOT_OCCUPANCY_UNKNOWN:
                unknown += 1
            elif status == SLOT_OCCUPANCY_OUTSIDE:
                outside += 1
            else:
                clear += 1
    return {
        "side_midpoint_m": [round(v, 6) for v in midpoint],
        "wheel_stop_id": None if stop is None else stop.stop_id,
        "row_line_id": None if row is None else row.edge_id,
        "collision_boundary": row is not None and row.kind == BOUNDARY_COLLISION,
        "known_pose_count": known,
        "unknown_pose_count": unknown,
        "clear_pose_count": clear,
        "outside_pose_count": outside,
    }


def _choose_back_side(
    first: Mapping[str, Any], second: Mapping[str, Any]
) -> Optional[int]:
    """Back side from measured evidence only; ``None`` means ambiguous."""

    hard_first = bool(first["wheel_stop_id"]) or bool(first["collision_boundary"])
    hard_second = bool(second["wheel_stop_id"]) or bool(second["collision_boundary"])
    if hard_first != hard_second:
        return 0 if hard_first else 1
    blocked_first = first["known_pose_count"] > 0
    blocked_second = second["known_pose_count"] > 0
    if blocked_first != blocked_second:
        return 0 if blocked_first else 1
    return None


def _pair_slot(
    first: SceneBoundary,
    second: SceneBoundary,
    inputs: SearchInputs,
    boundaries: Sequence[SceneBoundary],
    stops: Sequence[SceneWheelStop],
    config: SlotDetectionConfig,
) -> tuple[Optional[dict], Optional[str]]:
    """Build one measured stall quad from two dividers, or explain the refusal."""

    limit = math.sin(math.radians(config.angle_tolerance_deg))
    direction_first = first.direction
    second_start, second_end = second.start, second.end
    direction_second = second.direction
    if _dot(direction_first, direction_second) < 0.0:
        second_start, second_end = second_end, second_start
        direction_second = (-direction_second[0], -direction_second[1])
    if abs(_cross(direction_first, direction_second)) > limit:
        return None, "dividers_not_parallel"

    first_points = (first.start, first.end)
    second_points = (second_start, second_end)

    # Two possible end pairings. The correct one has parallel cross lines.
    options = []
    for offset in (0, 1):
        pair_a = (first_points[0], second_points[offset])
        pair_b = (first_points[1], second_points[1 - offset])
        vector_a = (pair_a[1][0] - pair_a[0][0], pair_a[1][1] - pair_a[0][1])
        vector_b = (pair_b[1][0] - pair_b[0][0], pair_b[1][1] - pair_b[0][1])
        length_a = math.hypot(*vector_a)
        length_b = math.hypot(*vector_b)
        if length_a <= _EPS or length_b <= _EPS:
            continue
        parallel_error = abs(_cross(vector_a, vector_b)) / (length_a * length_b)
        options.append((parallel_error, offset, pair_a, pair_b, vector_a, vector_b))
    if not options:
        return None, "degenerate_divider_pair"
    options.sort(key=lambda item: (item[0], item[1]))
    parallel_error, offset, pair_a, pair_b, vector_a, vector_b = options[0]
    if parallel_error > limit:
        return None, "cross_lines_not_parallel"

    width_a = math.hypot(*vector_a)
    width_b = math.hypot(*vector_b)
    if not (
        config.min_slot_width_m - _EPS
        <= width_a
        <= config.max_slot_width_m + _EPS
        and config.min_slot_width_m - _EPS
        <= width_b
        <= config.max_slot_width_m + _EPS
    ):
        return None, "width_out_of_bounds"
    if abs(width_a - width_b) > config.width_tolerance_m + _EPS:
        return None, "width_mismatch"

    depth = math.dist(_mid(*pair_a), _mid(*pair_b))
    if not (
        config.min_slot_depth_m - _EPS
        <= depth
        <= config.max_slot_depth_m + _EPS
    ):
        return None, "depth_out_of_bounds"
    if abs(depth - first.length_m) > config.depth_tolerance_m + _EPS or abs(
        depth - second.length_m
    ) > config.depth_tolerance_m + _EPS:
        return None, "depth_mismatch"

    axis = _unit(
        _mid(*pair_b)[0] - _mid(*pair_a)[0],
        _mid(*pair_b)[1] - _mid(*pair_a)[1],
        "slot axis",
    )
    if abs(_cross(direction_first, axis)) > limit:
        return None, "dividers_not_perpendicular_to_axis"

    beyond_a = (-axis[0], -axis[1])
    evidence_a = _side_evidence(
        inputs, pair_a, beyond_a, boundaries, stops, config
    )
    evidence_b = _side_evidence(
        inputs, pair_b, axis, boundaries, stops, config
    )
    back_index = _choose_back_side(evidence_a, evidence_b)
    if back_index is None:
        return None, "entry_side_ambiguous"

    if back_index == 0:
        mouth_side, back_side = pair_b, pair_a
        mouth_evidence, back_evidence = evidence_b, evidence_a
    else:
        mouth_side, back_side = pair_a, pair_b
        mouth_evidence, back_evidence = evidence_a, evidence_b
    heading = _unit(
        _mid(*back_side)[0] - _mid(*mouth_side)[0],
        _mid(*back_side)[1] - _mid(*mouth_side)[1],
        "slot heading",
    )
    quad = (mouth_side[0], mouth_side[1], back_side[1], back_side[0])
    if not _convex(quad):
        return None, "non_convex_quad"

    back_row = _row_line_near(back_side[0], back_side[1], boundaries, config)
    mouth_row = _row_line_near(mouth_side[0], mouth_side[1], boundaries, config)
    return {
        "quad": quad,
        "mouth_side": mouth_side,
        "back_side": back_side,
        "heading": heading,
        "width": 0.5 * (width_a + width_b),
        "depth": depth,
        "mouth_evidence": mouth_evidence,
        "back_evidence": back_evidence,
        "back_row": back_row,
        "mouth_row": mouth_row,
        "dividers": (first, second),
    }, None


def _slot_boundaries(
    pair: Mapping[str, Any],
) -> tuple[BoundarySpec, ...]:
    specs: list[BoundarySpec] = []
    seen = set()
    for item in (*pair["dividers"], pair["back_row"], pair["mouth_row"]):
        if item is None or item.edge_id in seen:
            continue
        seen.add(item.edge_id)
        specs.append(item.to_spec())
    return tuple(specs)


def _point_segment_distance(
    point: tuple[float, float],
    start: tuple[float, float],
    end: tuple[float, float],
) -> float:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length_sq = dx * dx + dy * dy
    if length_sq <= _EPS:
        return math.dist(point, start)
    t = (
        (point[0] - start[0]) * dx + (point[1] - start[1]) * dy
    ) / length_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(
        point[0] - (start[0] + dx * t), point[1] - (start[1] + dy * t)
    )


def _slot_wheels(
    quad: Sequence[tuple[float, float]],
    stops: Sequence[SceneWheelStop],
    config: SlotDetectionConfig,
) -> tuple[WheelStopSpec, ...]:
    selected = []
    for stop in stops:
        inside = point_in_polygon(stop.center[0], stop.center[1], quad)
        near = min(
            _point_segment_distance(
                stop.center, quad[index], quad[(index + 1) % len(quad)]
            )
            for index in range(len(quad))
        )
        if inside or near <= config.wheel_stop_match_m + _EPS:
            selected.append(stop.to_spec())
    return tuple(selected)


def _envelope_for_quad(
    quad: Sequence[tuple[float, float]],
    heading: tuple[float, float],
    mouth_row: Optional[SceneBoundary],
    config: SlotDetectionConfig,
) -> tuple[float, float, float, float]:
    xs = [point[0] for point in quad]
    ys = [point[1] for point in quad]
    envelope = [min(xs), max(xs), min(ys), max(ys)]
    # The production direction classifier ray-casts to the envelope face and
    # looks for a boundary within 5 cm. Extend the mouth face to a measured
    # row line that sits within the association tolerance.
    if mouth_row is not None and _is_cardinal(math.atan2(heading[1], heading[0])):
        mouth_mid = _mid(mouth_row.start, mouth_row.end)
        if abs(heading[0]) > abs(heading[1]):
            index = 0 if heading[0] > 0.0 else 1
        else:
            index = 2 if heading[1] > 0.0 else 3
        measured = mouth_mid[0] if index < 2 else mouth_mid[1]
        current = envelope[index]
        if abs(measured - current) <= config.boundary_match_m + _EPS:
            envelope[index] = measured
    return (envelope[0], envelope[1], envelope[2], envelope[3])


def _best_entry_candidate(plan: EntryPlan) -> Optional[EntryCandidate]:
    if not plan.candidates:
        return None
    production = {
        item.candidate_id
        for item in plan.candidates
        if item.geometry_status == "production_route"
    }

    def key(item: EntryCandidate):
        return (
            0 if item.candidate_id in production else 1,
            -item.standoff_m,
            item.candidate_id,
        )

    return min(plan.candidates, key=key)


def _derive_slot(
    pair: Mapping[str, Any],
    slot_id: str,
    inputs: SearchInputs,
    stops: Sequence[SceneWheelStop],
    config: SlotDetectionConfig,
) -> DerivedSlot:
    footprint = inputs.w6.footprint
    quad = tuple(pair["quad"])
    heading = pair["heading"]
    center = (
        sum(point[0] for point in quad) / len(quad),
        sum(point[1] for point in quad) / len(quad),
    )
    heading_rad = math.atan2(heading[1], heading[0])
    bounds = _coverage_bounds(inputs)
    unresolved: list[str] = []

    back_row = pair["back_row"]
    mouth_row = pair["mouth_row"]
    dividers = pair["dividers"]
    if back_row is None:
        unresolved.append("no_measured_back_boundary")
    if mouth_row is None:
        unresolved.append("no_measured_mouth_boundary")
    for boundary in (*dividers, back_row, mouth_row):
        if boundary is not None and not boundary.verified:
            unresolved.append(f"unverified_boundary:{boundary.edge_id}")
    if not _is_cardinal(heading_rad):
        unresolved.append("non_cardinal_heading_entry_model_unsupported")

    if not all(_inside_bounds(point, bounds) for point in quad):
        geometry_status = SLOT_GEOMETRY_OUTSIDE
    elif back_row is None:
        # The back side was inferred from occupancy only; no measured back
        # boundary confirms it, so the stall depth/orientation stays UNKNOWN.
        geometry_status = SLOT_GEOMETRY_UNKNOWN
    elif mouth_row is None:
        geometry_status = SLOT_GEOMETRY_UNVERIFIED
    elif all(
        boundary.verified for boundary in (*dividers, back_row, mouth_row)
    ):
        geometry_status = SLOT_GEOMETRY_MEASURED
    else:
        geometry_status = SLOT_GEOMETRY_UNVERIFIED

    occupancy_status, occupancy_detail = _occupancy_at(
        inputs, center[0], center[1], heading_rad
    )

    boundary_specs = _slot_boundaries(pair)
    wheel_specs = _slot_wheels(quad, stops, config)
    bay: Optional[BayGeometry] = None
    entry_plan: Optional[EntryPlan] = None
    entry_candidate: Optional[EntryCandidate] = None
    alignment_target: Optional[AlignmentTarget] = None
    entry_status = SLOT_ENTRY_NOT_EVALUATED

    if geometry_status in (SLOT_GEOMETRY_MEASURED, SLOT_GEOMETRY_UNVERIFIED):
        if not _is_cardinal(heading_rad):
            entry_status = SLOT_ENTRY_CARDINAL_UNSUPPORTED
        else:
            try:
                bay = BayGeometry(
                    bay_id=slot_id,
                    slot_node_id=f"{slot_id}_slot",
                    center_xy=center,
                    heading_rad=heading_rad,
                    envelope=_envelope_for_quad(
                        quad, heading, mouth_row, config
                    ),
                    boundary_segments=boundary_specs,
                    wheel_stops=wheel_specs,
                    usable_region=(
                        min(point[0] for point in quad),
                        max(point[0] for point in quad),
                        min(point[1] for point in quad),
                        max(point[1] for point in quad),
                    ),
                    slot_polygon=quad,
                    footprint=footprint,
                    tolerances=inputs.w6.tolerances,
                    sources=(
                        "scene-derived dividers",
                        "scene-derived row lines",
                        "measured occupancy grid",
                        "vln.carla.target_entry_geometry.derive_entry_plan",
                    ),
                    unresolved=tuple(unresolved),
                    verified_boundary=geometry_status == SLOT_GEOMETRY_MEASURED,
                    target_pose=(center[0], center[1], heading_rad),
                )
                entry_plan = derive_entry_plan(bay, inputs)
                entry_candidate = _best_entry_candidate(entry_plan)
                if entry_candidate is not None:
                    # The production acceptance region is built from unrounded
                    # offsets while the handoff exposes standoffs rounded to
                    # 1e-6 m. Re-basing the region on the exact validated
                    # staging poses keeps every derived endpoint inside it;
                    # the lateral/longitudinal/heading tolerances are unchanged.
                    if entry_candidate.staging_endpoints:
                        xs = [item.x for item in entry_candidate.staging_endpoints]
                        ys = [item.y for item in entry_candidate.staging_endpoints]
                        entry_candidate = replace(
                            entry_candidate,
                            alignment_region=(
                                min(xs),
                                max(xs),
                                min(ys),
                                max(ys),
                            ),
                        )
                    alignment_target = build_alignment_target(bay, entry_candidate)
                    entry_status = SLOT_ENTRY_DERIVED
                else:
                    entry_status = SLOT_ENTRY_UNRESOLVED
                    unresolved.extend(entry_plan.reasons)
            except ValueError as error:
                entry_status = SLOT_ENTRY_UNRESOLVED
                unresolved.append(f"entry_derivation_failed:{error}")

    evidence = {
        "mouth_side": dict(pair["mouth_evidence"]),
        "back_side": dict(pair["back_evidence"]),
        "divider_ids": [item.edge_id for item in dividers],
        "back_boundary_id": None if back_row is None else back_row.edge_id,
        "mouth_boundary_id": None if mouth_row is None else mouth_row.edge_id,
        "occupancy": dict(occupancy_detail),
    }
    return DerivedSlot(
        slot_id=slot_id,
        geometry_status=geometry_status,
        occupancy_status=occupancy_status,
        entry_status=entry_status,
        center_xy=center,
        heading_rad=heading_rad,
        width_m=pair["width"],
        depth_m=pair["depth"],
        slot_polygon=quad,
        mouth_segment=tuple(pair["mouth_side"]),
        back_segment=tuple(pair["back_side"]),
        boundary_segments=boundary_specs,
        wheel_stops=wheel_specs,
        bay=bay,
        entry_plan=entry_plan,
        entry_candidate=entry_candidate,
        alignment_target=alignment_target,
        approach_endpoints=(
            () if entry_candidate is None else entry_candidate.staging_endpoints
        ),
        unresolved=tuple(dict.fromkeys(unresolved)),
        evidence=evidence,
    )


def derive_slot_from_bay_geometry(
    bay: BayGeometry,
    inputs: SearchInputs,
    *,
    slot_id: Optional[str] = None,
    config: Optional[SlotDetectionConfig] = None,
    evidence: Optional[Mapping[str, Any]] = None,
    entry_directions: Optional[Sequence[Any]] = None,
    directional_regions: Optional[Mapping[str, Any]] = None,
) -> DerivedSlot:
    """Assemble one ``DerivedSlot`` from an explicitly measured ``BayGeometry``.

    The Entry plan, staging grid, AlignmentTarget and occupancy classification
    are produced by the existing functions; this wrapper only selects the
    mouth/back edges of the supplied polygon and records provenance. It is the
    explicit hand-off for a caller that already measured the bay (for example a
    live scene adapter) and must not re-detect dividers.
    """

    if not isinstance(bay, BayGeometry):
        raise TypeError("bay must be a BayGeometry")
    if not isinstance(inputs, SearchInputs) or inputs.cells is None:
        raise ValueError("a measured occupancy grid is required")
    config = config or SlotDetectionConfig()
    quad = tuple((float(x), float(y)) for x, y in bay.slot_polygon)
    if len(quad) != 4 or not _convex(quad):
        raise ValueError("the slot polygon must be a convex quad")
    forward = bay.forward
    edges = tuple(
        (quad[index], quad[(index + 1) % 4]) for index in range(4)
    )
    projections = tuple(
        0.5
        * (
            (start[0] + end[0]) * forward[0]
            + (start[1] + end[1]) * forward[1]
        )
        for start, end in edges
    )
    back_index = max(range(4), key=lambda index: projections[index])
    mouth_index = min(range(4), key=lambda index: projections[index])
    depth = projections[back_index] - projections[mouth_index]
    if depth <= _EPS:
        raise ValueError("the slot polygon has no depth along its heading")
    mouth = edges[mouth_index]
    back = edges[back_index]
    width = math.dist(mouth[0], mouth[1])

    occupancy_status, occupancy_detail = _occupancy_at(
        inputs, bay.center_xy[0], bay.center_xy[1], bay.heading_rad
    )
    kinds = {segment.kind for segment in bay.boundary_segments}
    verified_boundary = bool(
        bay.verified_boundary
        and bay.boundary_segments
        and kinds <= set(_VERIFIED_BOUNDARY_KINDS)
    )
    if occupancy_status == SLOT_OCCUPANCY_OUTSIDE:
        geometry_status = SLOT_GEOMETRY_OUTSIDE
    elif verified_boundary:
        geometry_status = SLOT_GEOMETRY_MEASURED
    else:
        geometry_status = SLOT_GEOMETRY_UNVERIFIED

    unresolved = list(bay.unresolved)
    entry_plan: Optional[EntryPlan] = None
    entry_candidate: Optional[EntryCandidate] = None
    alignment_target: Optional[AlignmentTarget] = None
    try:
        entry_plan = derive_entry_plan(
            bay,
            inputs,
            entry_directions=entry_directions,
            directional_regions=directional_regions,
        )
        entry_candidate = _best_entry_candidate(entry_plan)
        if entry_candidate is not None:
            alignment_target = build_alignment_target(bay, entry_candidate)
        else:
            unresolved.extend(entry_plan.reasons)
    except ValueError as error:
        unresolved.append(f"entry_derivation_failed:{error}")
    entry_status = (
        SLOT_ENTRY_DERIVED
        if entry_candidate is not None
        else SLOT_ENTRY_UNRESOLVED
    )
    record = {
        **dict(evidence or {}),
        "source": (
            "vln.carla.scene_target_geometry.derive_slot_from_bay_geometry"
        ),
        "bay_id": bay.bay_id,
        "slot_node_id": bay.slot_node_id,
        "slot_polygon": [[x, y] for x, y in quad],
        "mouth_edge_index": mouth_index,
        "back_edge_index": back_index,
        "boundary_kinds": sorted(kinds),
        "boundary_sources": [
            segment.source for segment in bay.boundary_segments
        ],
        "wheel_stop_count": len(bay.wheel_stops),
        "occupancy_status": occupancy_status,
        "occupancy": occupancy_detail,
        "geometry_status": geometry_status,
        "entry_status": entry_status,
        "entry_direction_source": (
            "measured_faces" if entry_directions is not None else "legacy_envelope"
        ),
        "directional_region_statuses": {
            str(key): getattr(value, "status", None)
            for key, value in dict(directional_regions or {}).items()
        },
        "entry_candidate_ids": (
            []
            if entry_plan is None
            else [item.candidate_id for item in entry_plan.candidates]
        ),
        "verified_boundary": verified_boundary,
    }
    return DerivedSlot(
        slot_id=slot_id or f"{bay.bay_id}:{bay.slot_node_id}",
        geometry_status=geometry_status,
        occupancy_status=occupancy_status,
        entry_status=entry_status,
        center_xy=bay.center_xy,
        heading_rad=bay.heading_rad,
        width_m=width,
        depth_m=depth,
        slot_polygon=quad,
        mouth_segment=mouth,
        back_segment=back,
        boundary_segments=bay.boundary_segments,
        wheel_stops=bay.wheel_stops,
        bay=bay,
        entry_plan=entry_plan,
        entry_candidate=entry_candidate,
        alignment_target=alignment_target,
        approach_endpoints=(
            () if entry_candidate is None else entry_candidate.staging_endpoints
        ),
        unresolved=tuple(dict.fromkeys(unresolved)),
        evidence=record,
    )


def derive_scene_targets(
    scene_id: str,
    boundaries: Sequence[SceneBoundary],
    wheel_stops: Sequence[SceneWheelStop],
    inputs: SearchInputs,
    *,
    config: Optional[SlotDetectionConfig] = None,
) -> SceneTargetInventory:
    """Detect parking slots from measured boundaries and occupancy evidence."""

    config = config or SlotDetectionConfig()
    if not boundaries:
        raise ValueError("at least one measured boundary segment is required")
    if inputs.cells is None:
        raise ValueError("slot derivation requires the measured occupancy grid")
    dividers = [
        item
        for item in boundaries
        if config.min_slot_depth_m - _EPS
        <= item.length_m
        <= config.max_slot_depth_m + _EPS
    ]
    rejected: dict[str, int] = {}
    rejected_records: list[dict] = []
    slots: list[DerivedSlot] = []
    ids: set[str] = set()
    attempts = 0
    for index, first in enumerate(dividers):
        if len(slots) >= config.max_candidates:
            break
        for second in dividers[index + 1 :]:
            if len(slots) >= config.max_candidates:
                break
            attempts += 1
            pair, reason = _pair_slot(
                first, second, inputs, boundaries, wheel_stops, config
            )
            if pair is None:
                key = reason or "unknown"
                rejected[key] = rejected.get(key, 0) + 1
                if len(rejected_records) < config.max_candidates:
                    rejected_records.append(
                        {
                            "divider_ids": [first.edge_id, second.edge_id],
                            "reason": key,
                            "midpoint_distance_m": round(
                                math.dist(
                                    _mid(first.start, first.end),
                                    _mid(second.start, second.end),
                                ),
                                6,
                            ),
                            "mean_depth_m": round(
                                0.5 * (first.length_m + second.length_m), 6
                            ),
                        }
                    )
                continue
            base = f"slot_{_sanitize(first.edge_id)}__{_sanitize(second.edge_id)}"
            slot_id = base
            suffix = 2
            while slot_id in ids:
                slot_id = f"{base}_{suffix}"
                suffix += 1
            ids.add(slot_id)
            slots.append(
                _derive_slot(pair, slot_id, inputs, wheel_stops, config)
            )
    slots.sort(key=lambda item: item.slot_id)
    counts: dict[str, int] = {}
    for item in slots:
        counts[item.geometry_status] = counts.get(item.geometry_status, 0) + 1
    detection = {
        "boundary_count": len(boundaries),
        "divider_count": len(dividers),
        "wheel_stop_count": len(wheel_stops),
        "pair_attempts": attempts,
        "rejected_pair_counts": dict(sorted(rejected.items())),
        "rejected_pairs": rejected_records,
        "geometry_counts": dict(sorted(counts.items())),
        "occupancy_counts": {
            status: sum(1 for item in slots if item.occupancy_status == status)
            for status in (
                SLOT_OCCUPANCY_CLEAR,
                SLOT_OCCUPANCY_OCCUPIED,
                SLOT_OCCUPANCY_UNKNOWN,
                SLOT_OCCUPANCY_OUTSIDE,
            )
        },
    }
    return SceneTargetInventory(
        scene_id=scene_id,
        inputs=inputs,
        config=config,
        slots=tuple(slots),
        detection=detection,
    )


def _slot_wheel_stop_polygon(
    bay: BayGeometry,
) -> tuple[tuple[float, float], ...]:
    if bay.wheel_stops:
        stop = bay.wheel_stops[0]
        start, end = stop.start, stop.end
    else:
        forward = bay.forward
        edges = [
            (bay.slot_polygon[index], bay.slot_polygon[(index + 1) % len(bay.slot_polygon)])
            for index in range(len(bay.slot_polygon))
        ]
        start, end = max(
            edges,
            key=lambda edge: _dot(_mid(*edge), forward),
        )
    axis = _unit(end[0] - start[0], end[1] - start[1], "back edge")
    normal = (-axis[1], axis[0])
    half = 0.025
    return (
        (start[0] + normal[0] * half, start[1] + normal[1] * half),
        (end[0] + normal[0] * half, end[1] + normal[1] * half),
        (end[0] - normal[0] * half, end[1] - normal[1] * half),
        (start[0] - normal[0] * half, start[1] - normal[1] * half),
    )


def _slot_handoff(
    bay: BayGeometry,
    candidate: EntryCandidate,
    inputs: SearchInputs,
) -> EntryHandoff:
    """Entry handoff with the exact derived staging standoffs.

    ``EntryCandidate.standoffs_m`` are rounded to 1e-6 m for reporting; feeding
    them back into the endpoint derivation can put a corner pose a few
    femtometres outside the derived acceptance region. The handoff therefore
    uses the unrounded standoffs of the validated staging poses themselves.
    """

    standoffs = tuple(
        sorted({item.standoff_m for item in candidate.staging_endpoints})
    )
    laterals = tuple(
        sorted({item.lateral_m for item in candidate.staging_endpoints})
    )
    cache: dict[str, dict] = {}

    def evaluate(endpoint) -> dict:
        if endpoint.endpoint_id not in cache:
            cache[endpoint.endpoint_id] = evaluate_entry_pose(
                bay, candidate, inputs, endpoint
            )
        return cache[endpoint.endpoint_id]

    return EntryHandoff(
        entry_xy=candidate.direction.mouth_xy,
        approach_heading_rad=candidate.direction.entry_heading_rad,
        standoffs_m=standoffs,
        lateral_offsets_m=laterals,
        source="scene-derived Entry candidate (measured bay geometry)",
        production_route_defined=False,
        alignment_target=None,
        reference_xy=candidate.reference_xy,
        geometry_status=candidate.geometry_status,
        entry_evaluator=evaluate,
    )


def build_slot_approach_scene(
    inventory: SceneTargetInventory,
    slot_id: str,
    *,
    wheelbase_m: Optional[float] = None,
    max_steer_rad: Optional[float] = None,
) -> ApproachScene:
    """Build an ``ApproachScene`` the existing planners can consume.

    The connector target is the derived alignment reference (not the bay
    centre), so the production target-tolerance check applies to the staging
    pose exactly as it does for an in-bay scene. The acceptance region is the
    derived alignment region and the usable region is the measured coverage.
    """

    slot = inventory.slot(slot_id)
    if slot.bay is None or slot.entry_candidate is None:
        raise ValueError(
            f"slot {slot_id!r} has no measured Entry geometry "
            f"(geometry={slot.geometry_status}, entry={slot.entry_status})"
        )
    source = inventory.inputs
    bay = slot.bay
    candidate = slot.entry_candidate
    wheelbase = (
        source.w6.wheelbase_m if wheelbase_m is None else _finite(wheelbase_m, "wheelbase_m")
    )
    steer = (
        source.w6.max_steer_rad
        if max_steer_rad is None
        else _finite(max_steer_rad, "max_steer_rad")
    )
    slot_w6 = replace(
        source.w6,
        target_center_xy=candidate.reference_xy,
        target_heading_rad=candidate.direction.entry_heading_rad,
        wheel_stop_polygon=_slot_wheel_stop_polygon(bay),
    )
    bounds = _coverage_bounds(source)
    slot_inputs = SearchInputs(
        w6=slot_w6,
        cells=source.cells,
        corridor_geometry=source.corridor_geometry,
        source_hashes=source.source_hashes,
        center_region=AxisAlignedRegion(*candidate.alignment_region),
        usable_region=AxisAlignedRegion(*bounds),
    )
    handoff = _slot_handoff(bay, candidate, source)
    return ApproachScene(
        scene_id=f"{inventory.scene_id}:{slot_id}",
        inputs=slot_inputs,
        bay_center_xy=bay.center_xy,
        bay_heading_rad=bay.heading_rad,
        footprint=bay.footprint,
        tolerances=bay.tolerances,
        wheelbase_m=wheelbase,
        max_steer_rad=steer,
        mode=HANDOFF_STAGING_ENTRY,
        source="scene-derived target geometry",
        handoff=handoff,
    )

# Public names for the two measured-geometry wiring helpers. They are the same
# objects used by ``build_slot_approach_scene``; exposing them lets the
# scene-derived joint-planning entry reuse the exact handoff (unrounded staging
# standoffs) and the measured wheel-stop polygon instead of re-deriving them.
build_slot_entry_handoff = _slot_handoff
slot_wheel_stop_polygon = _slot_wheel_stop_polygon
