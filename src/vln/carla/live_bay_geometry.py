"""CAP-15-02-01: measured live scene geometry -> ``BayGeometry`` -> ``DerivedSlot``.

The live scene model already reconstructs world-space objects and classifies
each one per floor level (surface marking, low fixture, wall, column, low
obstacle, ...). This module converts *measured* geometry objects that support a
parking candidate into the generic boundary vocabulary
(:class:`~vln.carla.scene_target_geometry.SceneBoundary` /
:class:`~vln.carla.scene_target_geometry.SceneWheelStop`), builds a
:class:`~vln.carla.target_entry_geometry.BayGeometry`, and hands it to the
existing derivation code:

``GeometryObject`` / ``ParkingCandidate``
    -> ``SceneBoundary`` / ``SceneWheelStop``
    -> ``BayGeometry``
    -> ``derive_scene_targets`` (scene inventory)
    -> ``derive_slot_from_bay_geometry`` (target slot, EntryPlan, AlignmentTarget)

It contains no scene coordinates, bay ids or route presets, never imports
CARLA, never moves a vehicle and never promotes a partial boundary to a
physical collision boundary. A surface marking is reported as ``painted``; only
measured wall/column/structure objects become ``collision``; low fixtures
become wheel stops only when their measured box carries the required height,
width and floor relation.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_w6_connector_search import SearchInputs
from vln.carla.directional_usability import (
    DirectionalUsableRegion,
    assess_directional_usable_region,
)
from vln.carla.measured_entry_geometry import (
    derive_measured_entry_faces,
)
from vln.carla.parking_geometry import (
    Footprint,
    point_in_polygon,
    point_to_segment_distance,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.scene_geometry import (
    CANDIDATE_DISCOVERED,
    CandidateOrientation,
    CandidateSupportValidation,
    normalize_candidate_orientation,
    validate_candidate_supports,
    CLASS_COLUMN,
    CLASS_LOW_FIXTURE,
    CLASS_LOW_OBSTACLE,
    CLASS_STRUCTURE,
    CLASS_SURFACE_MARKING,
    CLASS_UNKNOWN,
    CLASS_WALL,
    GeometryObject,
    ParkingCandidate,
    SceneGeometryModel,
)
from vln.carla.scene_target_geometry import (
    SLOT_GEOMETRY_MEASURED,
    DerivedSlot,
    SceneBoundary,
    SceneTargetInventory,
    SceneWheelStop,
    SlotDetectionConfig,
    derive_scene_targets,
    derive_slot_from_bay_geometry,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_UNKNOWN,
    BOUNDARY_VISUAL_UNVERIFIED,
    GEOMETRY_STATUS_PRODUCTION,
    BayGeometry,
    BoundarySpec,
    WheelStopSpec,
)
from vln.carla.target_slot_geometry import (
    BOUNDARY_PAINTED_LINE,
    BOUNDARY_STRUCTURAL_COLUMN_BEAM,
    BOUNDARY_STRUCTURAL_WALL,
    BOUNDARY_UNKNOWN_PHYSICAL,
    BOUNDARY_VISUAL_UNVERIFIED as SLOT_VISUAL_UNVERIFIED,
    BoundarySegment,
    GeometryEstimate,
    GeometryProvenance,
    MeasuredDimensions,
    ObservedEnvelope,
    TargetSlotGeometryCandidate,
    VERIFICATION_PARTIAL,
    VERIFICATION_UNVERIFIED,
    VERIFICATION_VERIFIED,
    WheelStopGeometry,
)
from vln.carla.target_slot_usability import assess_vehicle_usable_region
from vln.parking.alignment import AlignmentTolerances

__all__ = [
    "LiveBayGeometryResult",
    "LiveBoundaryEvidence",
    "build_live_bay_geometry",
    "convert_live_boundaries",
    "derive_live_bay_geometry",
    "find_live_candidate",
]

_EPS = 1e-9
_CARDINAL_TOLERANCE_RAD = 1e-9


def _is_cardinal(heading_rad: float) -> bool:
    quarter = heading_rad / (0.5 * math.pi)
    return abs(quarter - round(quarter)) <= _CARDINAL_TOLERANCE_RAD


def _convex_quad(quad: Sequence[tuple[float, float]]) -> bool:
    signs = []
    for index in range(len(quad)):
        a = quad[index - 1]
        b = quad[index]
        c = quad[(index + 1) % len(quad)]
        signs.append(
            (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        )
    return all(value > _EPS for value in signs) or all(
        value < -_EPS for value in signs
    )


def _centroid(quad: Sequence[tuple[float, float]]) -> tuple[float, float]:
    return (
        sum(point[0] for point in quad) / len(quad),
        sum(point[1] for point in quad) / len(quad),
    )


def _edges(
    quad: Sequence[tuple[float, float]],
) -> tuple[tuple[tuple[float, float], tuple[float, float]], ...]:
    return tuple(
        (quad[index], quad[(index + 1) % len(quad)])
        for index in range(len(quad))
    )


def _edge_midpoint(
    edge: tuple[tuple[float, float], tuple[float, float]],
) -> tuple[float, float]:
    return (
        0.5 * (edge[0][0] + edge[1][0]),
        0.5 * (edge[0][1] + edge[1][1]),
    )


def _classification(
    obj: GeometryObject, level_id: str
):
    for item in obj.level_classifications:
        if item.level_id == level_id:
            return item
    return None


def _boundary_kind(geometry_class: str) -> Optional[str]:
    """Map one measured geometry class to a boundary kind or ``None``."""

    if geometry_class == CLASS_SURFACE_MARKING:
        return BOUNDARY_PAINTED
    if geometry_class in (CLASS_WALL, CLASS_COLUMN, CLASS_STRUCTURE):
        return BOUNDARY_COLLISION
    if geometry_class == CLASS_LOW_OBSTACLE:
        return BOUNDARY_COLLISION
    if geometry_class in (CLASS_LOW_FIXTURE, CLASS_UNKNOWN):
        return None
    return None


def _footprint_edges(
    footprint: Sequence[tuple[float, float]],
) -> tuple[tuple[tuple[float, float], tuple[float, float]], ...]:
    if len(footprint) == 2:
        return ((footprint[0], footprint[1]),)
    return _edges(footprint)


def _segment_from_footprint(
    footprint: Sequence[tuple[float, float]],
    *,
    toward: Optional[tuple[float, float]] = None,
    prefer_nearest: bool = False,
) -> Optional[tuple[tuple[float, float], tuple[float, float]]]:
    """Pick the measured face that best represents one boundary object.

    A thin rectangular marking has two long edges; the one nearest the bay is
    used. A wall/column uses its face nearest the candidate centre, so the
    segment is the measured face the vehicle would actually meet.
    """

    if len(footprint) < 2:
        return None
    edges = _footprint_edges(footprint)
    if not edges:
        return None
    if prefer_nearest and toward is not None:
        return min(
            edges,
            key=lambda edge: math.dist(_edge_midpoint(edge), toward),
        )
    return max(
        edges,
        key=lambda edge: math.dist(edge[0], edge[1]),
    )


def _usability_source(boundary: SceneBoundary) -> str:
    text = boundary.source.upper()
    if boundary.kind == BOUNDARY_PAINTED:
        return BOUNDARY_PAINTED_LINE
    if boundary.kind == BOUNDARY_COLLISION:
        if CLASS_COLUMN in text or CLASS_STRUCTURE in text:
            return BOUNDARY_STRUCTURAL_COLUMN_BEAM
        return BOUNDARY_STRUCTURAL_WALL
    if boundary.kind == BOUNDARY_VISUAL_UNVERIFIED:
        return SLOT_VISUAL_UNVERIFIED
    return BOUNDARY_UNKNOWN_PHYSICAL


def _entry_envelope(
    quad: Sequence[tuple[float, float]],
    boundaries: Sequence[SceneBoundary],
    config: SlotDetectionConfig,
) -> tuple[float, float, float, float]:
    """Axis-aligned envelope, extended to a measured face within tolerance."""

    xs = [point[0] for point in quad]
    ys = [point[1] for point in quad]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    for segment in boundaries:
        dx = abs(segment.end[0] - segment.start[0])
        dy = abs(segment.end[1] - segment.start[1])
        if dy <= _EPS and dx > _EPS:
            mid_y = 0.5 * (segment.start[1] + segment.end[1])
            if abs(mid_y - y_min) <= config.boundary_match_m:
                y_min = min(y_min, mid_y)
            elif abs(mid_y - y_max) <= config.boundary_match_m:
                y_max = max(y_max, mid_y)
        elif dx <= _EPS and dy > _EPS:
            mid_x = 0.5 * (segment.start[0] + segment.end[0])
            if abs(mid_x - x_min) <= config.boundary_match_m:
                x_min = min(x_min, mid_x)
            elif abs(mid_x - x_max) <= config.boundary_match_m:
                x_max = max(x_max, mid_x)
    return (x_min, x_max, y_min, y_max)


def _missing_edge_ids(
    quad: Sequence[tuple[float, float]],
    boundaries: Sequence[SceneBoundary],
    config: SlotDetectionConfig,
) -> tuple[str, ...]:
    missing = []
    for index, edge in enumerate(_edges(quad)):
        midpoint = _edge_midpoint(edge)
        nearest = min(
            (
                point_to_segment_distance(
                    midpoint[0],
                    midpoint[1],
                    segment.start[0],
                    segment.start[1],
                    segment.end[0],
                    segment.end[1],
                )
                for segment in boundaries
            ),
            default=math.inf,
        )
        if nearest > config.boundary_match_m + _EPS:
            missing.append(f"no_measured_boundary_segment:edge{index}")
    return tuple(missing)


def _missing_supported_sides(
    candidate: ParkingCandidate,
    converted_ids: Sequence[str],
) -> tuple[str, ...]:
    """Open or unconverted sides reported by the measured candidate record.

    The classifier already records which side each measured object supports and
    marks an unmeasured side ``OPEN``. That evidence is used before falling
    back to a distance test, so an object lying a few centimetres beyond the
    sampled polygon still counts as the measured support it is.
    """

    if not candidate.supported_sides:
        return ()
    converted = set(converted_ids)
    missing = []
    for item in candidate.supported_sides:
        if item.support_kind == "OPEN":
            missing.append(f"no_measured_boundary_support:{item.side}")
        elif item.support_kind not in (
            "SURFACE_MARKING",
            "PHYSICAL_STRUCTURE",
            "DYNAMIC_VEHICLE",
        ):
            missing.append(f"unknown_boundary_support:{item.side}:{item.support_kind}")
        elif item.object_ids and not (set(item.object_ids) & converted):
            missing.append(
                f"boundary_support_object_not_converted:{item.side}:"
                + ",".join(item.object_ids)
            )
    return tuple(missing)


@dataclass(frozen=True)
class LiveBoundaryEvidence:
    """Converted live boundary/wheel-stop evidence and its provenance."""

    boundaries: tuple[SceneBoundary, ...]
    wheel_stops: tuple[SceneWheelStop, ...]
    source_object_ids: tuple[str, ...]
    provenance: Mapping[str, Any] = field(default_factory=dict)
    unresolved: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.live_boundary_evidence.v1",
            "boundaries": [item.to_metadata() for item in self.boundaries],
            "wheel_stops": [item.to_metadata() for item in self.wheel_stops],
            "source_object_ids": list(self.source_object_ids),
            "provenance": dict(self.provenance),
            "unresolved": list(self.unresolved),
        }


@dataclass(frozen=True)
class LiveBayGeometryResult:
    """One live bay derivation; every state is kept explicit."""

    bay: Optional[BayGeometry]
    slot: Optional[DerivedSlot]
    inventory: Optional[SceneTargetInventory]
    boundaries: tuple[SceneBoundary, ...]
    wheel_stops: tuple[SceneWheelStop, ...]
    entry_faces: tuple[Any, ...] = ()
    directional_regions: tuple[DirectionalUsableRegion, ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)
    unresolved: tuple[str, ...] = ()
    production_eligible: bool = False

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.live_bay_geometry.v1",
            "bay": None if self.bay is None else self.bay.to_metadata(),
            "slot": (
                None
                if self.slot is None
                else self.slot.to_metadata(include_geometry=True)
            ),
            "inventory": (
                None
                if self.inventory is None
                else self.inventory.to_metadata(include_slots=False)
            ),
            "boundaries": [item.to_metadata() for item in self.boundaries],
            "wheel_stops": [item.to_metadata() for item in self.wheel_stops],
            "entry_faces": [item.to_metadata() for item in self.entry_faces],
            "directional_regions": [
                item.to_metadata() for item in self.directional_regions
            ],
            "provenance": dict(self.provenance),
            "unresolved": list(self.unresolved),
            "production_eligible": self.production_eligible,
        }


def find_live_candidate(
    model: SceneGeometryModel, candidate_id: str
) -> ParkingCandidate:
    for candidate in model.candidates:
        if candidate.candidate_id == candidate_id:
            return candidate
    raise KeyError(candidate_id)


def convert_live_boundaries(
    model: SceneGeometryModel,
    candidate: ParkingCandidate,
    *,
    level_id: Optional[str] = None,
    config: Optional[SlotDetectionConfig] = None,
) -> LiveBoundaryEvidence:
    """Convert one candidate's measured boundary objects into generic records."""

    if not isinstance(model, SceneGeometryModel):
        raise TypeError("model must be a SceneGeometryModel")
    if not isinstance(candidate, ParkingCandidate):
        raise TypeError("candidate must be a ParkingCandidate")
    config = config or SlotDetectionConfig()
    level = level_id or candidate.level_id
    objects = {item.geometry_id: item for item in model.objects}
    center = (candidate.center_world_m[0], candidate.center_world_m[1])
    boundaries: list[SceneBoundary] = []
    wheel_stops: list[SceneWheelStop] = []
    source_ids: list[str] = []
    unresolved: list[str] = []
    seen_segments: set[tuple[Any, ...]] = set()

    for object_id in candidate.boundary_object_ids:
        obj = objects.get(object_id)
        if obj is None:
            unresolved.append(f"boundary_object_missing:{object_id}")
            continue
        classification = _classification(obj, level)
        if classification is None or not classification.boundary_support:
            unresolved.append(f"boundary_object_without_support:{object_id}")
            continue
        kind = _boundary_kind(classification.geometry_class)
        if kind is None:
            unresolved.append(
                "boundary_object_unsupported_class:"
                f"{object_id}:{classification.geometry_class}"
            )
            continue
        segment = _segment_from_footprint(
            obj.footprint_xy_m,
            toward=center,
            prefer_nearest=kind == BOUNDARY_COLLISION,
        )
        if segment is None:
            unresolved.append(f"boundary_object_without_segment:{object_id}")
            continue
        key = (
            object_id,
            round(segment[0][0], 6),
            round(segment[0][1], 6),
            round(segment[1][0], 6),
            round(segment[1][1], 6),
        )
        if key in seen_segments:
            continue
        seen_segments.add(key)
        boundaries.append(
            SceneBoundary(
                edge_id=f"live:{object_id}",
                start=segment[0],
                end=segment[1],
                kind=kind,
                source=f"live:{classification.geometry_class}",
            )
        )
        source_ids.append(object_id)
        if kind in (BOUNDARY_VISUAL_UNVERIFIED, BOUNDARY_UNKNOWN):
            unresolved.append(f"boundary_unverified:{object_id}")

    # A low fixture is never a painted/collision boundary. It becomes a wheel
    # stop only when the measured box has a floor relation and non-zero extent.
    for obj in model.objects:
        classification = _classification(obj, level)
        if (
            classification is None
            or classification.geometry_class != CLASS_LOW_FIXTURE
            or not classification.boundary_support
            or classification.blocks_vehicle_body is True
        ):
            continue
        if len(candidate.polygon_xy_m) < 3:
            continue
        box = obj.world_box
        if box is None or len(obj.footprint_xy_m) < 2:
            continue
        stop_center = (box.center.x, box.center.y)
        if not (
            point_in_polygon(stop_center[0], stop_center[1], candidate.polygon_xy_m)
            or min(
                point_to_segment_distance(
                    stop_center[0],
                    stop_center[1],
                    edge[0][0],
                    edge[0][1],
                    edge[1][0],
                    edge[1][1],
                )
                for edge in _edges(candidate.polygon_xy_m)
            )
            <= config.wheel_stop_match_m
        ):
            continue
        segment = _segment_from_footprint(obj.footprint_xy_m)
        z0, z1 = box.z_span
        height = z1 - z0
        short_extent = 2.0 * min(box.half_extent.x, box.half_extent.y)
        if (
            segment is None
            or height <= 0.0
            or short_extent <= 0.0
            or z0 > candidate.level_z_m + 0.20
        ):
            unresolved.append(f"low_fixture_geometry_insufficient:{obj.geometry_id}")
            continue
        wheel_stops.append(
            SceneWheelStop(
                stop_id=obj.geometry_id,
                center=stop_center,
                start=segment[0],
                end=segment[1],
            )
        )
        source_ids.append(obj.geometry_id)

    provenance = {
        "converter": "vln.carla.live_bay_geometry.convert_live_boundaries",
        "model_id": model.model_id,
        "snapshot_id": model.snapshot_id,
        "candidate_id": candidate.candidate_id,
        "level_id": level,
        "candidate_status": candidate.status,
        "boundary_object_ids": list(candidate.boundary_object_ids),
        "source_object_ids": list(dict.fromkeys(source_ids)),
        "geometry_classes": [
            _classification(objects[item], level).geometry_class
            for item in candidate.boundary_object_ids
            if item in objects
            and _classification(objects[item], level) is not None
        ],
    }
    return LiveBoundaryEvidence(
        boundaries=tuple(boundaries),
        wheel_stops=tuple(wheel_stops),
        source_object_ids=tuple(dict.fromkeys(source_ids)),
        provenance=provenance,
        unresolved=tuple(dict.fromkeys(unresolved)),
    )


def _usability_candidate(
    model: SceneGeometryModel,
    candidate: ParkingCandidate,
    *,
    bay_id: str,
    slot_node_id: str,
    evidence: LiveBoundaryEvidence,
    envelope: tuple[float, float, float, float],
    verified_boundary: bool,
    unresolved: Sequence[str],
) -> TargetSlotGeometryCandidate:
    provenance = tuple(
        [
            GeometryProvenance(
                evidence_path=f"scene-model:{model.model_id}",
                pointer=f"/candidates/{candidate.candidate_id}",
                note="live measured candidate polygon and heading",
            ),
            *[
                GeometryProvenance(
                    evidence_path=f"scene-model:{model.model_id}",
                    pointer=f"/objects/{object_id}",
                    note="live measured boundary/wheel-stop object",
                )
                for object_id in evidence.source_object_ids
            ],
        ]
    )
    boundary_records = tuple(
        BoundarySegment(
            edge_id=segment.edge_id,
            source=_usability_source(segment),
            start=segment.start,
            end=segment.end,
            note=f"live {segment.kind} from {segment.source}",
        )
        for segment in evidence.boundaries
    )
    stop_records = tuple(
        WheelStopGeometry(
            actor_id=stop.stop_id,
            center=stop.center,
            floor_z=min(
                [
                    item.world_box.z_span[0]
                    for item in model.objects
                    if item.geometry_id == stop.stop_id
                    and item.world_box is not None
                ]
                or [candidate.level_z_m]
            ),
            segment_start=(stop.start[0], stop.start[1], candidate.level_z_m),
            segment_end=(stop.end[0], stop.end[1], candidate.level_z_m),
            height_m=max(
                0.01,
                (
                    [
                        item.world_box.z_span[1] - item.world_box.z_span[0]
                        for item in model.objects
                        if item.geometry_id == stop.stop_id
                        and item.world_box is not None
                    ]
                    or [0.01]
                )[0],
            ),
            width_m=max(
                0.01,
                min(
                    [
                        2.0 * min(item.world_box.half_extent.x, item.world_box.half_extent.y)
                        for item in model.objects
                        if item.geometry_id == stop.stop_id
                        and item.world_box is not None
                    ]
                    or [0.01]
                ),
            ),
            note="live measured low fixture",
        )
        for stop in evidence.wheel_stops
    )
    return TargetSlotGeometryCandidate(
        slot_id=f"{bay_id}:{slot_node_id}",
        observed_envelope=ObservedEnvelope(*envelope),
        estimated_center=(candidate.center_world_m[0], candidate.center_world_m[1]),
        estimated_heading_rad=GeometryEstimate(
            value=math.radians(candidate.heading_deg),
            unit="rad",
            source="live scene candidate heading",
            accuracy=None,
            note="candidate heading, not a surveyed per-stall heading",
        ),
        estimated_floor_z=GeometryEstimate(
            value=candidate.level_z_m,
            unit="m",
            source="live detected floor level",
            accuracy=0.35,
            note="floor-level estimate; not an independent floor measurement",
        ),
        measured_dimensions=MeasuredDimensions(
            x_extent_m=envelope[1] - envelope[0],
            y_extent_m=envelope[3] - envelope[2],
        ),
        wheel_stops=stop_records,
        boundary_segments=boundary_records,
        geometry_provenance=provenance,
        verification_status=(
            VERIFICATION_VERIFIED
            if verified_boundary
            else (VERIFICATION_PARTIAL if boundary_records else VERIFICATION_UNVERIFIED)
        ),
        conservative_polygon=None,
        production_ready=False,
        blockers=tuple(unresolved),
    )


def build_live_bay_geometry(
    model: SceneGeometryModel,
    candidate: ParkingCandidate,
    *,
    bay_id: str,
    slot_node_id: str,
    footprint: Footprint = PARKING_FOOTPRINT,
    tolerances: Optional[AlignmentTolerances] = None,
    level_id: Optional[str] = None,
    config: Optional[SlotDetectionConfig] = None,
    evidence: Optional[LiveBoundaryEvidence] = None,
) -> tuple[Optional[BayGeometry], LiveBoundaryEvidence, tuple[str, ...]]:
    """Build ``BayGeometry`` from one live candidate or fail closed."""

    if type(bay_id) is not str or not bay_id.strip():
        raise ValueError("bay_id must be a non-blank string")
    if type(slot_node_id) is not str or not slot_node_id.strip():
        raise ValueError("slot_node_id must be a non-blank string")
    config = config or SlotDetectionConfig()
    orientation = normalize_candidate_orientation(candidate)
    support_validation = validate_candidate_supports(model, orientation.candidate)
    candidate = (
        replace(
            orientation.candidate,
            supported_sides=support_validation.supports,
        )
        if support_validation.validated
        else orientation.candidate
    )
    converted = evidence or convert_live_boundaries(
        model, candidate, level_id=level_id, config=config
    )
    converted = replace(
        converted,
        provenance={
            **dict(converted.provenance),
            "orientation": orientation.to_metadata(),
            "support_validation": support_validation.to_metadata(),
        },
    )
    unresolved = list(converted.unresolved)
    if not orientation.supported:
        unresolved.append(orientation.reason)
    if support_validation.validated:
        for item in support_validation.supports:
            if item.validation == "REJECTED":
                unresolved.append(
                    f"side_support_rejected:{item.side}:{item.note}"
                )
    else:
        unresolved.extend(support_validation.reasons)
    quad = tuple(
        (float(point[0]), float(point[1])) for point in candidate.polygon_xy_m
    )
    if len(quad) != 4 or not _convex_quad(quad):
        unresolved.append("candidate_polygon_incomplete_or_non_convex")
        return None, converted, tuple(dict.fromkeys(unresolved))
    heading_rad = math.radians(float(candidate.heading_deg))
    if not _is_cardinal(heading_rad):
        unresolved.append(
            f"cardinal_heading_required:{candidate.heading_deg}"
        )
        return None, converted, tuple(dict.fromkeys(unresolved))
    center = _centroid(quad)
    if candidate.supported_sides:
        missing = _missing_supported_sides(
            candidate, converted.source_object_ids
        )
    else:
        missing = _missing_edge_ids(quad, converted.boundaries, config)
    unresolved.extend(missing)
    unverified = tuple(
        segment.edge_id
        for segment in converted.boundaries
        if segment.kind not in (BOUNDARY_PAINTED, BOUNDARY_COLLISION)
    )
    unresolved.extend(f"boundary_unverified:{item}" for item in unverified)
    if not support_validation.validated:
        unresolved.append("support_validation_unavailable")
    verified_boundary = bool(
        support_validation.validated
        and candidate.status == CANDIDATE_DISCOVERED
        and converted.boundaries
        and not missing
        and not unverified
    )
    if candidate.status != CANDIDATE_DISCOVERED:
        unresolved.append(f"candidate_status:{candidate.status}")

    envelope = _entry_envelope(quad, converted.boundaries, config)
    usability_envelope = envelope
    for segment in converted.boundaries:
        usability_envelope = (
            min(usability_envelope[0], segment.start[0], segment.end[0]),
            max(usability_envelope[1], segment.start[0], segment.end[0]),
            min(usability_envelope[2], segment.start[1], segment.end[1]),
            max(usability_envelope[3], segment.start[1], segment.end[1]),
        )
    for stop in converted.wheel_stops:
        for point in (stop.start, stop.end):
            usability_envelope = (
                min(usability_envelope[0], point[0]),
                max(usability_envelope[1], point[0]),
                min(usability_envelope[2], point[1]),
                max(usability_envelope[3], point[1]),
            )
    usability_candidate = _usability_candidate(
        model,
        candidate,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        evidence=converted,
        envelope=usability_envelope,
        verified_boundary=verified_boundary,
        unresolved=unresolved,
    )
    usable_region = (min(p[0] for p in quad), max(p[0] for p in quad),
                     min(p[1] for p in quad), max(p[1] for p in quad))
    try:
        assessment = assess_vehicle_usable_region(usability_candidate, footprint)
        if assessment.usable_region_candidate is not None:
            region = assessment.usable_region_candidate
            usable_region = (
                region.min_x,
                region.max_x,
                region.min_y,
                region.max_y,
            )
        else:
            unresolved.append("usable_region_assessment_infeasible")
    except ValueError as error:
        unresolved.append(f"usable_region_assessment_failed:{error}")

    try:
        bay = BayGeometry(
            bay_id=bay_id,
            slot_node_id=slot_node_id,
            center_xy=center,
            heading_rad=heading_rad,
            envelope=envelope,
            boundary_segments=tuple(
                BoundarySpec(
                    edge_id=segment.edge_id,
                    start=segment.start,
                    end=segment.end,
                    kind=segment.kind,
                    source=segment.source,
                )
                for segment in converted.boundaries
            ),
            wheel_stops=tuple(stop.to_spec() for stop in converted.wheel_stops),
            usable_region=usable_region,
            slot_polygon=quad,
            footprint=footprint,
            tolerances=tolerances or AlignmentTolerances(),
            sources=tuple(
                [
                    "vln.carla.scene_geometry.SceneGeometryModel",
                    f"orientation:{orientation.reason}",
                    (
                        "support_validation:VALIDATED"
                        if support_validation.validated
                        else "support_validation:UNAVAILABLE"
                    ),
                    *[
                        f"live object {object_id}"
                        for object_id in converted.source_object_ids
                    ],
                ]
            ),
            unresolved=tuple(dict.fromkeys(unresolved)),
            verified_boundary=verified_boundary,
            target_pose=(center[0], center[1], heading_rad),
        )
    except ValueError as error:
        unresolved.append(f"bay_geometry_rejected:{error}")
        return None, converted, tuple(dict.fromkeys(unresolved))
    return bay, converted, tuple(dict.fromkeys(unresolved))


def promote_directional_region(region: DirectionalUsableRegion) -> DirectionalUsableRegion:
    """Caller-side production promotion from the region's own measured evidence.

    The directional-usability module deliberately never promotes; it reports a
    computable region with ``production_ready=False``. The caller may promote
    only when every measured gate already passed: a feasible candidate status,
    no blockers, no unverified constraint, no unknown/outside selected region
    and a measured occupancy check. No tolerance is changed here.
    """

    ready = bool(
        region.status == "FEASIBLE_CANDIDATE"
        and not region.blockers
        and not region.unverified_constraint_ids
        and not region.selected_region_unknown
        and not region.selected_region_outside
        and region.occupancy_checked
        and region.center_region
        and region.staging_poses
    )
    return replace(region, production_ready=ready)


def derive_live_bay_geometry(
    model: SceneGeometryModel,
    candidate: ParkingCandidate,
    *,
    bay_id: str,
    slot_node_id: str,
    inputs: SearchInputs,
    footprint: Optional[Footprint] = None,
    tolerances: Optional[AlignmentTolerances] = None,
    level_id: Optional[str] = None,
    config: Optional[SlotDetectionConfig] = None,
) -> LiveBayGeometryResult:
    """Live geometry -> BayGeometry -> inventory + DerivedSlot (fail closed)."""

    if not isinstance(inputs, SearchInputs) or inputs.cells is None:
        raise ValueError("a measured occupancy grid is required")
    config = config or SlotDetectionConfig()
    footprint = footprint or inputs.w6.footprint
    tolerances = tolerances or inputs.w6.tolerances
    orientation = normalize_candidate_orientation(candidate)
    support_validation = validate_candidate_supports(model, orientation.candidate)
    effective_candidate = (
        replace(
            orientation.candidate,
            supported_sides=support_validation.supports,
        )
        if support_validation.validated
        else orientation.candidate
    )
    converted = convert_live_boundaries(
        model, effective_candidate, level_id=level_id, config=config
    )
    bay, converted, unresolved = build_live_bay_geometry(
        model,
        effective_candidate,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        footprint=footprint,
        tolerances=tolerances,
        level_id=level_id,
        config=config,
        evidence=converted,
    )
    inventory: Optional[SceneTargetInventory] = None
    if converted.boundaries:
        try:
            inventory = derive_scene_targets(
                model.snapshot_id or model.model_id,
                converted.boundaries,
                converted.wheel_stops,
                inputs,
                config=config,
            )
        except ValueError as error:
            unresolved = tuple(unresolved) + (
                f"scene_inventory_failed:{error}",
            )
    face_plan = None
    directions: tuple[Any, ...] = ()
    regions: dict[str, DirectionalUsableRegion] = {}
    if bay is not None:
        face_plan = derive_measured_entry_faces(
            bay, supported_sides=effective_candidate.supported_sides
        )
        directions = face_plan.to_directions()
        unresolved = tuple(unresolved) + tuple(face_plan.unresolved)
        if not orientation.supported:
            directions = tuple(
                replace(
                    direction,
                    legal=False,
                    unverified=True,
                    reasons=tuple(direction.reasons)
                    + (orientation.reason,),
                )
                for direction in directions
            )
            unresolved = tuple(unresolved) + (orientation.reason,)
        for direction in directions:
            regions[direction.direction_id] = promote_directional_region(
                assess_directional_usable_region(
                    bay,
                    direction,
                    inputs=inputs,
                    footprint=footprint,
                )
            )
    slot: Optional[DerivedSlot] = None
    if bay is not None:
        try:
            slot = derive_slot_from_bay_geometry(
                bay,
                inputs,
                slot_id=f"{bay_id}:{slot_node_id}",
                config=config,
                evidence={
                    "source_model_id": model.model_id,
                    "source_snapshot_id": model.snapshot_id,
                    "candidate_id": candidate.candidate_id,
                    "source_candidate_id": candidate.candidate_id,
                    "normalized_heading_deg": effective_candidate.heading_deg,
                    "orientation": orientation.to_metadata(),
                    "boundary_source_object_ids": list(
                        converted.source_object_ids
                    ),
                },
                entry_directions=directions if directions else None,
                directional_regions=regions,
            )
        except ValueError as error:
            unresolved = tuple(unresolved) + (
                f"derived_slot_failed:{error}",
            )
    production_eligible = bool(
        bay is not None
        and slot is not None
        and slot.geometry_status == SLOT_GEOMETRY_MEASURED
        and slot.entry_candidate is not None
        and slot.alignment_target is not None
        and getattr(slot.alignment_target, "geometry_status", None)
        == GEOMETRY_STATUS_PRODUCTION
    )
    provenance = {
        "schema": "vln.carla.live_bay_geometry.v1",
        "model_id": model.model_id,
        "snapshot_id": model.snapshot_id,
        "candidate_id": candidate.candidate_id,
        "candidate_status": candidate.status,
        "orientation": orientation.to_metadata(),
        "support_validation": support_validation.to_metadata(),
        "level_id": level_id or candidate.level_id,
        "boundary_count": len(converted.boundaries),
        "wheel_stop_count": len(converted.wheel_stops),
        "source_object_ids": list(converted.source_object_ids),
        "entry_converter": (
            "vln.carla.scene_target_geometry.derive_slot_from_bay_geometry"
        ),
        "inventory_converter": (
            "vln.carla.scene_target_geometry.derive_scene_targets"
        ),
        "slot_source": (
            "none"
            if slot is None
            else (
                "derive_slot_from_bay_geometry_measured"
                if directions
                else "derive_slot_from_bay_geometry"
            )
        ),
        "entry_face_count": len(directions),
        "entry_face_statuses": {
            direction.direction_id: {
                "legal": direction.legal,
                "unverified": direction.unverified,
                "face_status": direction.face_status,
            }
            for direction in directions
        },
        "directional_region_statuses": {
            key: region.status for key, region in regions.items()
        },
        "no_carla_access": True,
        "no_vehicle_motion": True,
    }
    return LiveBayGeometryResult(
        bay=bay,
        slot=slot,
        inventory=inventory,
        boundaries=converted.boundaries,
        wheel_stops=converted.wheel_stops,
        entry_faces=tuple(directions),
        directional_regions=tuple(regions.values()),
        provenance=provenance,
        unresolved=tuple(dict.fromkeys(unresolved)),
        production_eligible=production_eligible,
    )