"""Static parking-slot geometry candidates that are not production geometry.

CAP-12-03-07-02 measured map assets for the unregistered strip immediately
north of bay11. This module turns those measurements into a minimal typed
candidate record. It deliberately stays outside the production chain:

* ``slot_id`` is a measurement label, not a slot node id;
* every boundary keeps its evidence type (painted line, wall, column/beam or
  an unverified visual boundary);
* the observed envelope is not a legal polygon, so
  ``conservative_polygon`` stays ``None``;
* ``production_ready`` may be true only for a ``VERIFIED`` candidate with a
  conservative polygon.

No binding table, Entry/Alignment/Refinement/FinalVerification stage, Session
Context or Agent-Kernel code imports this module.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

__all__ = [
    "NORTH_STRIP_SLOT_ID",
    "NORTH_STRIP_CANDIDATE",
    "VERIFICATION_UNVERIFIED",
    "VERIFICATION_PARTIAL",
    "VERIFICATION_VERIFIED",
    "VERIFICATION_STATUSES",
    "BOUNDARY_PAINTED_LINE",
    "BOUNDARY_STRUCTURAL_WALL",
    "BOUNDARY_STRUCTURAL_COLUMN_BEAM",
    "BOUNDARY_VISUAL_UNVERIFIED",
    "BOUNDARY_UNKNOWN_PHYSICAL",
    "BOUNDARY_SOURCES",
    "GeometryProvenance",
    "GeometryEstimate",
    "BoundarySegment",
    "WheelStopGeometry",
    "ObservedEnvelope",
    "MeasuredDimensions",
    "TargetSlotGeometryCandidate",
    "SlotGeometryNotProductionReady",
]

NORTH_STRIP_SLOT_ID = "bay_w7_north_strip"

VERIFICATION_UNVERIFIED = "UNVERIFIED"
VERIFICATION_PARTIAL = "PARTIAL"
VERIFICATION_VERIFIED = "VERIFIED"
VERIFICATION_STATUSES = frozenset(
    {VERIFICATION_UNVERIFIED, VERIFICATION_PARTIAL, VERIFICATION_VERIFIED}
)

BOUNDARY_PAINTED_LINE = "PAINTED_LINE"
BOUNDARY_STRUCTURAL_WALL = "STRUCTURAL_WALL"
BOUNDARY_STRUCTURAL_COLUMN_BEAM = "STRUCTURAL_COLUMN_BEAM"
BOUNDARY_VISUAL_UNVERIFIED = "VISUAL_BOUNDARY_UNVERIFIED"
BOUNDARY_UNKNOWN_PHYSICAL = "UNKNOWN_PHYSICAL_BOUNDARY"
BOUNDARY_SOURCES = frozenset(
    {
        BOUNDARY_PAINTED_LINE,
        BOUNDARY_STRUCTURAL_WALL,
        BOUNDARY_STRUCTURAL_COLUMN_BEAM,
        BOUNDARY_VISUAL_UNVERIFIED,
        BOUNDARY_UNKNOWN_PHYSICAL,
    }
)


class SlotGeometryNotProductionReady(RuntimeError):
    """Raised when a candidate is consumed as production slot geometry."""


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


def _point2(value: object, name: str) -> tuple[float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 2:
        raise ValueError(f"{name} must be an (x, y) pair")
    return (_finite(value[0], f"{name}.x"), _finite(value[1], f"{name}.y"))


def _point3(value: object, name: str) -> tuple[float, float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(f"{name} must be an (x, y, z) triple")
    return (
        _finite(value[0], f"{name}.x"),
        _finite(value[1], f"{name}.y"),
        _finite(value[2], f"{name}.z"),
    )


def _polygon(value: object, name: str) -> tuple[tuple[float, float], ...]:
    if not isinstance(value, (tuple, list)) or len(value) < 3:
        raise ValueError(f"{name} must contain at least three points")
    points = tuple(_point2(point, f"{name}[{index}]") for index, point in enumerate(value))
    area = 0.0
    for index, (x0, y0) in enumerate(points):
        x1, y1 = points[(index + 1) % len(points)]
        area += x0 * y1 - x1 * y0
    if abs(area) <= 1e-9:
        raise ValueError(f"{name} must have non-zero area")
    return points


@dataclass(frozen=True)
class GeometryProvenance:
    """Where one measured value came from in the extraction evidence."""

    evidence_path: str
    pointer: str
    note: str = ""

    def __post_init__(self) -> None:
        _nonblank(self.evidence_path, "evidence_path")
        _nonblank(self.pointer, "pointer")


@dataclass(frozen=True)
class GeometryEstimate:
    """A numeric value that is still an estimate, never verified geometry.

    ``unit`` is explicit (``"rad"`` for headings, ``"m"`` for lengths) so the
    candidate cannot silently mix units. ``accuracy`` is the measured or
    inferred uncertainty in the same unit, or ``None`` when no uncertainty was
    established.
    """

    value: float
    unit: str
    source: str
    accuracy: Optional[float] = None
    estimated: bool = True
    note: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "value", _finite(self.value, "value"))
        _nonblank(self.unit, "unit")
        _nonblank(self.source, "source")
        if self.accuracy is not None:
            accuracy = _finite(self.accuracy, "accuracy")
            if accuracy < 0.0:
                raise ValueError("accuracy must be non-negative")
            object.__setattr__(self, "accuracy", accuracy)
        if type(self.estimated) is not bool:
            raise ValueError("estimated must be a bool")


@dataclass(frozen=True)
class BoundarySegment:
    """One measured edge with its evidence type kept explicit."""

    edge_id: str
    source: str
    start: tuple[float, float]
    end: tuple[float, float]
    note: str = ""

    def __post_init__(self) -> None:
        _nonblank(self.edge_id, "edge_id")
        if self.source not in BOUNDARY_SOURCES:
            raise ValueError(
                f"unknown boundary source {self.source!r}; "
                f"expected one of {sorted(BOUNDARY_SOURCES)}"
            )
        object.__setattr__(self, "start", _point2(self.start, "start"))
        object.__setattr__(self, "end", _point2(self.end, "end"))
        if math.dist(self.start, self.end) <= 1e-9:
            raise ValueError("boundary segment must have non-zero length")

    @property
    def length_m(self) -> float:
        return math.dist(self.start, self.end)


@dataclass(frozen=True)
class WheelStopGeometry:
    """An independently measured wheel stop; not folded into the slot polygon."""

    actor_id: str
    center: tuple[float, float]
    floor_z: float
    segment_start: tuple[float, float, float]
    segment_end: tuple[float, float, float]
    height_m: float
    width_m: float
    note: str = ""

    def __post_init__(self) -> None:
        _nonblank(self.actor_id, "actor_id")
        object.__setattr__(self, "center", _point2(self.center, "center"))
        object.__setattr__(self, "floor_z", _finite(self.floor_z, "floor_z"))
        object.__setattr__(
            self, "segment_start", _point3(self.segment_start, "segment_start")
        )
        object.__setattr__(self, "segment_end", _point3(self.segment_end, "segment_end"))
        object.__setattr__(self, "height_m", _finite(self.height_m, "height_m"))
        object.__setattr__(self, "width_m", _finite(self.width_m, "width_m"))
        if self.height_m <= 0.0 or self.width_m <= 0.0:
            raise ValueError("wheel stop height and width must be positive")
        if self.length_m <= 1e-9:
            raise ValueError("wheel stop segment must have non-zero length")

    @property
    def length_m(self) -> float:
        return math.dist(self.segment_start[:2], self.segment_end[:2])

    @property
    def rectangle(self) -> tuple[tuple[float, float], ...]:
        """Footprint of the stop in the ground plane, derived from its segment."""

        ax, ay = self.segment_start[:2]
        bx, by = self.segment_end[:2]
        length = math.hypot(bx - ax, by - ay)
        nx, ny = -(by - ay) / length, (bx - ax) / length
        half_width = self.width_m / 2.0
        return (
            (ax + nx * half_width, ay + ny * half_width),
            (bx + nx * half_width, by + ny * half_width),
            (bx - nx * half_width, by - ny * half_width),
            (ax - nx * half_width, ay - ny * half_width),
        )


@dataclass(frozen=True)
class ObservedEnvelope:
    """Measured axis-aligned extent. A measurement box, not a legal polygon."""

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
            raise ValueError("observed envelope must have positive extent")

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
    def x_extent_m(self) -> float:
        return self.max_x - self.min_x

    @property
    def y_extent_m(self) -> float:
        return self.max_y - self.min_y


@dataclass(frozen=True)
class MeasuredDimensions:
    """The dimensions recorded in the extraction evidence."""

    x_extent_m: float
    y_extent_m: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "x_extent_m", _finite(self.x_extent_m, "x_extent_m"))
        object.__setattr__(self, "y_extent_m", _finite(self.y_extent_m, "y_extent_m"))
        if self.x_extent_m <= 0.0 or self.y_extent_m <= 0.0:
            raise ValueError("measured dimensions must be positive")


@dataclass(frozen=True)
class TargetSlotGeometryCandidate:
    """Minimal static candidate record; never a substitution for production geometry."""

    slot_id: str
    observed_envelope: Optional[ObservedEnvelope]
    estimated_center: Optional[tuple[float, float]]
    estimated_heading_rad: Optional[GeometryEstimate]
    estimated_floor_z: Optional[GeometryEstimate]
    measured_dimensions: Optional[MeasuredDimensions]
    wheel_stops: tuple[WheelStopGeometry, ...]
    boundary_segments: tuple[BoundarySegment, ...]
    geometry_provenance: tuple[GeometryProvenance, ...]
    verification_status: str
    conservative_polygon: Optional[tuple[tuple[float, float], ...]]
    production_ready: bool
    blockers: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.slot_id, "slot_id")
        if self.verification_status not in VERIFICATION_STATUSES:
            raise ValueError(
                f"unknown verification status {self.verification_status!r}; "
                f"expected one of {sorted(VERIFICATION_STATUSES)}"
            )
        if type(self.production_ready) is not bool:
            raise ValueError("production_ready must be a bool")
        if self.estimated_center is not None:
            object.__setattr__(
                self, "estimated_center", _point2(self.estimated_center, "estimated_center")
            )
        if self.conservative_polygon is not None:
            object.__setattr__(
                self,
                "conservative_polygon",
                _polygon(self.conservative_polygon, "conservative_polygon"),
            )
        if self.measured_dimensions is not None and self.observed_envelope is not None:
            if not math.isclose(
                self.measured_dimensions.x_extent_m,
                self.observed_envelope.x_extent_m,
                abs_tol=1e-6,
            ) or not math.isclose(
                self.measured_dimensions.y_extent_m,
                self.observed_envelope.y_extent_m,
                abs_tol=1e-6,
            ):
                raise ValueError(
                    "measured dimensions contradict the observed envelope"
                )
        if self.verification_status != VERIFICATION_VERIFIED:
            for name in ("estimated_heading_rad", "estimated_floor_z"):
                estimate = getattr(self, name)
                if estimate is not None and not estimate.estimated:
                    raise ValueError(
                        f"{name} cannot claim a verified value while the candidate "
                        f"is {self.verification_status}"
                    )
        if self.production_ready:
            if self.verification_status != VERIFICATION_VERIFIED:
                raise ValueError(
                    "production_ready requires verification_status VERIFIED"
                )
            if self.conservative_polygon is None:
                raise ValueError(
                    "production_ready requires a conservative_polygon; "
                    "the observed envelope is not a legal slot polygon"
                )
            if self.observed_envelope is None:
                raise ValueError("production_ready requires an observed envelope")

    @property
    def boundary_sources(self) -> tuple[tuple[str, str], ...]:
        return tuple(
            (segment.edge_id, segment.source) for segment in self.boundary_segments
        )

    def require_production_ready(self) -> None:
        if not self.production_ready:
            raise SlotGeometryNotProductionReady(
                f"slot {self.slot_id!r} is {self.verification_status} with "
                f"conservative_polygon={'present' if self.conservative_polygon else 'None'}"
            )


_CANDIDATE_PROVENANCE = GeometryProvenance(
    evidence_path="docs/evidence/cap-12-03-07-02/run-01/slot_geometry_candidates.json",
    pointer="/candidates/0",
    note="PARTIAL north-strip envelope, center, heading, floor z and boundary keys",
)

_WHEEL_STOP_PROVENANCE = GeometryProvenance(
    evidence_path="docs/evidence/cap-12-03-07-02/run-01/wheel_stop_row_evidence.json",
    pointer="/strips/0/nearest_wheel_stop",
    note="SM_Wheel_Stop9 center, measured segment and height; 0.125 m strip offset",
)

_CALIBRATION_PROVENANCE = GeometryProvenance(
    evidence_path="docs/evidence/cap-12-03-07-02/run-01/bay03_bay11_calibration.json",
    pointer="/physical_painted_strips/bay11",
    note="same row x bounds (-14.94, -3.0) used by the north strip",
)

_TRANSFORM_PROVENANCE = GeometryProvenance(
    evidence_path="docs/evidence/cap-12-03-07-02/run-01/coordinate_transform.json",
    pointer="/unreal_to_carla",
    note="Unreal centimetres divided by 100; yaw unchanged; decal z 5.805 m",
)

_MARKING_PROVENANCE = GeometryProvenance(
    evidence_path="docs/evidence/cap-12-03-07-02/run-01/parking_marking_candidates.json",
    pointer="/segments",
    note="SM_Road_Line_Decal rows at y=-15.05 and x=-3.0",
)

_WHEEL_STOP_MESH_PROVENANCE = GeometryProvenance(
    evidence_path="docs/evidence/cap-12-03-07-02/run-01/parking_marking_candidates.json",
    pointer="/segments",
    note="SM_Wheel_Stop9 bounds_cm x +-10.781 cm, giving width 0.21562 m",
)

NORTH_STRIP_CANDIDATE = TargetSlotGeometryCandidate(
    slot_id=NORTH_STRIP_SLOT_ID,
    observed_envelope=ObservedEnvelope(
        min_x=-14.94,
        max_x=-3.0,
        min_y=-15.05,
        max_y=-11.0,
    ),
    estimated_center=(-8.97, -13.025),
    estimated_heading_rad=GeometryEstimate(
        value=math.pi,
        unit="rad",
        source="slot_geometry_candidates.json heading_deg=180; row strip runs east-west",
        accuracy=None,
        note="row-level orientation only; no per-stall heading was measured",
    ),
    estimated_floor_z=GeometryEstimate(
        value=5.8,
        unit="m",
        source="decal actor z=5.8004 m and CARLA environment-object z=5.805 m",
        accuracy=0.005,
        note="floor plane estimate, not a surveyed slot floor",
    ),
    measured_dimensions=MeasuredDimensions(x_extent_m=11.94, y_extent_m=4.05),
    wheel_stops=(
        WheelStopGeometry(
            actor_id="SM_Wheel_Stop9",
            center=(-13.13, -12.9),
            floor_z=5.8,
            segment_start=(-13.13, -13.803956298828124, 5.800000000000001),
            segment_end=(-13.13, -11.996043701171875, 5.800000000000001),
            height_m=0.1054808044433587,
            width_m=0.2156201171875,
            note="one wheel stop beyond the strip centre by 0.125 m in -y",
        ),
    ),
    boundary_segments=(
        BoundarySegment(
            edge_id="south",
            source=BOUNDARY_PAINTED_LINE,
            start=(-14.94, -15.05),
            end=(-3.0, -15.05),
            note="SM_Road_Line_Decal row at y=-15.05; also bay11 north painted line",
        ),
        BoundarySegment(
            edge_id="north",
            source=BOUNDARY_STRUCTURAL_COLUMN_BEAM,
            start=(-14.94, -11.0),
            end=(-3.0, -11.0),
            note="structural column/beam recorded by CAP-12-03-07-02; not a stall line",
        ),
        BoundarySegment(
            edge_id="west",
            source=BOUNDARY_STRUCTURAL_WALL,
            start=(-14.94, -15.05),
            end=(-14.94, -11.0),
            note="west wall x=-14.94 recorded by calibration/candidate evidence",
        ),
        BoundarySegment(
            edge_id="east",
            source=BOUNDARY_VISUAL_UNVERIFIED,
            start=(-3.0, -15.05),
            end=(-3.0, -11.0),
            note=(
                "x=-3.0 is a SM_Road_Line_Decal row; the legacy key east_curb_x "
                "does not establish a solid curb"
            ),
        ),
    ),
    geometry_provenance=(
        _CANDIDATE_PROVENANCE,
        _WHEEL_STOP_PROVENANCE,
        _CALIBRATION_PROVENANCE,
        _TRANSFORM_PROVENANCE,
        _MARKING_PROVENANCE,
        _WHEEL_STOP_MESH_PROVENANCE,
    ),
    verification_status=VERIFICATION_PARTIAL,
    conservative_polygon=None,
    production_ready=False,
    blockers=(
        "observed envelope mixes painted and structural boundaries",
        "north boundary is a structural column/beam, not a painted stall line",
        "east x=-3.0 is a painted/visual boundary, not a verified solid curb",
        "map asset has no per-stall divider or parking slot identity",
        "the strip could be aisle clearance rather than a legal stall",
        "heading and floor z are estimates, not surveyed values",
    ),
)
