"""CAP-15-02-02: measured bay-mouth / entry-face derivation.

The legacy Entry direction classifier casts a ray from the bay centre to the
axis-aligned envelope face and only accepts a boundary segment within 5 cm of
that face. That conflates "the envelope face" with "the measured mouth" and
drops a real measured mouth line that sits a few centimetres outside the
sampled polygon.

This module derives an entry face from the measured boundary segments
themselves:

* the segment must be roughly perpendicular to the entry axis;
* its infinite line must cross the bay axis inside the measured segment;
* the crossing must be on the entry side and within the existing 0.25 m
  boundary-association tolerance of the measured polygon face;
* the segment must be long enough to identify an entrance (at least half the
  vehicle width), not a tiny marking;
* ``supported_sides`` is used to reject a face on an OPEN side or a face that
  is not the object that supports that side.

It never moves the mouth to the envelope face, never relaxes the 0.25 m
association tolerance and never turns a painted/visual line into a physical
collision boundary.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_UNKNOWN,
    BOUNDARY_VISUAL_UNVERIFIED,
    BayGeometry,
    BoundarySpec,
    EntryDirection,
)

__all__ = [
    "MeasuredEntryFace",
    "MeasuredEntryPlan",
    "derive_measured_entry_faces",
]

_EPS = 1e-9
#: The existing boundary association tolerance; this module never widens it.
DEFAULT_MAX_MOUTH_OFFSET_M = 0.25


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _dot(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _segment_direction(
    start: tuple[float, float], end: tuple[float, float]
) -> tuple[float, float]:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length = math.hypot(dx, dy)
    if length <= _EPS:
        raise ValueError("boundary segment has zero length")
    return (dx / length, dy / length)


def _axis_intersection(
    center: tuple[float, float],
    direction: tuple[float, float],
    start: tuple[float, float],
    end: tuple[float, float],
) -> Optional[tuple[tuple[float, float], float, float]]:
    """Intersect the axis with the segment; return (point, axis_t, segment_u)."""

    ex = end[0] - start[0]
    ey = end[1] - start[1]
    denominator = direction[0] * ey - direction[1] * ex
    if abs(denominator) <= _EPS:
        return None
    px = start[0] - center[0]
    py = start[1] - center[1]
    t = (px * ey - py * ex) / denominator
    u = (px * direction[1] - py * direction[0]) / denominator
    if t < -_EPS or u < -_EPS or u > 1.0 + _EPS:
        return None
    return (
        (center[0] + direction[0] * t, center[1] + direction[1] * t),
        t,
        u,
    )


def _envelope_face_projection(
    bay: BayGeometry, direction: tuple[float, float]
) -> float:
    """Distance from the bay centre to the measured envelope face on one side."""

    x_min, x_max, y_min, y_max = bay.envelope
    center_x, center_y = bay.center_xy
    if direction[0] > 0.5:
        return x_max - center_x
    if direction[0] < -0.5:
        return center_x - x_min
    if direction[1] > 0.5:
        return y_max - center_y
    return center_y - y_min


def _envelope_axis_face(
    bay: BayGeometry, direction: tuple[float, float]
) -> tuple[tuple[float, float], tuple[float, float]]:
    """The measured envelope face segment crossing the bay axis on this side."""

    x_min, x_max, y_min, y_max = bay.envelope
    if abs(direction[0]) > 0.5:
        x = x_max if direction[0] > 0.0 else x_min
        return ((x, y_min), (x, y_max))
    y = y_max if direction[1] > 0.0 else y_min
    return ((x_min, y), (x_max, y))


def _side_for_end(label: str) -> str:
    return "back" if label == "approach" else "front"


def _supported_side(supported_sides: Sequence[Any], side: str):
    for item in supported_sides or ():
        if getattr(item, "side", None) == side:
            return item
    return None


def _supported_object_ids(supported_sides: Sequence[Any], side: str) -> tuple[str, ...]:
    item = _supported_side(supported_sides, side)
    if item is None:
        return ()
    return tuple(str(value) for value in getattr(item, "object_ids", ()) or ())


def _face_matches_supported_object(
    boundary: BoundarySpec, object_ids: Sequence[str]
) -> bool:
    if not object_ids:
        return True
    text = f"{boundary.edge_id} {boundary.source}"
    return any(item in text for item in object_ids)


def _identity_supported_face(support: Any, boundary: BoundarySpec) -> bool:
    """True only for a uniquely validated support object's measured segment.

    Object identity is an association aid, not a substitute for the geometric
    checks below: the segment must still be the measured boundary of the one
    class-aware-validated support object.
    """

    if support is None:
        return False
    if str(getattr(support, "validation", "")) != "VALID":
        return False
    object_ids = tuple(getattr(support, "object_ids", ()) or ())
    if len(object_ids) != 1:
        return False
    text = f"{boundary.edge_id} {boundary.source}"
    return object_ids[0] in text


@dataclass(frozen=True)
class MeasuredEntryFace:
    """One measured entry face, legal or explicitly unresolved."""

    face_id: str
    end_label: str
    approach_direction: tuple[float, float]
    mouth_xy: tuple[float, float]
    mouth_segment: Optional[tuple[tuple[float, float], tuple[float, float]]]
    entry_heading_rad: float
    boundary: Optional[BoundarySpec]
    boundary_kind: str
    legal: bool
    unverified: bool
    reasons: tuple[str, ...]
    source_object_ids: tuple[str, ...]
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_direction(self, bay_id: str) -> EntryDirection:
        return EntryDirection(
            direction_id=self.face_id,
            mouth_xy=self.mouth_xy,
            entry_heading_rad=self.entry_heading_rad,
            boundary=self.boundary,
            legal=self.legal,
            reasons=tuple(self.reasons),
            unverified=self.unverified,
            mouth_segment=self.mouth_segment,
            source_object_ids=tuple(self.source_object_ids),
            face_status=(
                "MEASURED_PAINTED_FACE"
                if self.boundary_kind == BOUNDARY_PAINTED
                else (
                    "MEASURED_COLLISION_FACE"
                    if self.boundary_kind == BOUNDARY_COLLISION
                    else (
                        "MEASURED_VISUAL_FACE"
                        if self.boundary_kind == BOUNDARY_VISUAL_UNVERIFIED
                        else (
                            "UNRESOLVED_POLYGON_FACE"
                            if self.boundary is None
                            else "MEASURED_UNKNOWN_FACE"
                        )
                    )
                )
            ),
        )

    def to_metadata(self) -> dict:
        return {
            "face_id": self.face_id,
            "end_label": self.end_label,
            "approach_direction": [
                round(self.approach_direction[0], 6),
                round(self.approach_direction[1], 6),
            ],
            "mouth_xy_m": [round(v, 6) for v in self.mouth_xy],
            "mouth_segment_m": (
                None
                if self.mouth_segment is None
                else [
                    [round(v, 6) for v in self.mouth_segment[0]],
                    [round(v, 6) for v in self.mouth_segment[1]],
                ]
            ),
            "entry_heading_deg": round(
                math.degrees(self.entry_heading_rad), 6
            ),
            "boundary": (
                None if self.boundary is None else self.boundary.to_metadata()
            ),
            "boundary_kind": self.boundary_kind,
            "legal": self.legal,
            "unverified": self.unverified,
            "reasons": list(self.reasons),
            "source_object_ids": list(self.source_object_ids),
            "provenance": dict(self.provenance),
        }


@dataclass(frozen=True)
class MeasuredEntryPlan:
    """Both entry ends and every measured face found on them."""

    bay_id: str
    faces: tuple[MeasuredEntryFace, ...]
    unresolved: tuple[str, ...]
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_directions(self) -> tuple[EntryDirection, ...]:
        return tuple(face.to_direction(self.bay_id) for face in self.faces)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.measured_entry_plan.v1",
            "bay_id": self.bay_id,
            "faces": [face.to_metadata() for face in self.faces],
            "legal_face_ids": [face.face_id for face in self.faces if face.legal],
            "unresolved": list(self.unresolved),
            "provenance": dict(self.provenance),
        }


def derive_measured_entry_faces(
    bay: BayGeometry,
    *,
    supported_sides: Sequence[Any] = (),
    angle_tolerance_deg: float = 6.0,
    max_offset_m: float = DEFAULT_MAX_MOUTH_OFFSET_M,
) -> MeasuredEntryPlan:
    """Derive entry faces from measured segments, not from the envelope face."""

    if not isinstance(bay, BayGeometry):
        raise TypeError("bay must be a BayGeometry")
    angle_tolerance_deg = _finite(angle_tolerance_deg, "angle_tolerance_deg")
    max_offset_m = _finite(max_offset_m, "max_offset_m")
    if angle_tolerance_deg <= 0.0 or angle_tolerance_deg >= 90.0:
        raise ValueError("angle_tolerance_deg must be within (0, 90)")
    if max_offset_m < 0.0:
        raise ValueError("max_offset_m must be non-negative")
    angle_limit = math.sin(math.radians(angle_tolerance_deg))
    lateral_extent = max(
        abs(
            _dot(
                (point[0] - bay.center_xy[0], point[1] - bay.center_xy[1]),
                bay.lateral,
            )
        )
        for point in bay.slot_polygon
    )
    min_segment_length = bay.footprint.half_width
    forward = bay.forward
    faces: list[MeasuredEntryFace] = []
    unresolved: list[str] = []
    face_index = 0

    for label, direction in (
        ("approach", (-forward[0], -forward[1])),
        ("far", (forward[0], forward[1])),
    ):
        end_heading = math.atan2(-direction[1], -direction[0])
        face_projection = _envelope_face_projection(bay, direction)
        supported_side = _side_for_end(label)
        support = _supported_side(supported_sides, supported_side)
        support_kind = (
            None if support is None else str(getattr(support, "support_kind", ""))
        )
        support_ids = _supported_object_ids(supported_sides, supported_side)
        end_faces: list[MeasuredEntryFace] = []
        rejected: list[str] = []

        for boundary in bay.boundary_segments:
            try:
                segment_direction = _segment_direction(
                    boundary.start, boundary.end
                )
            except ValueError:
                continue
            if abs(_dot(segment_direction, direction)) > angle_limit:
                continue
            hit = _axis_intersection(
                bay.center_xy, direction, boundary.start, boundary.end
            )
            if hit is None:
                continue
            mouth_xy, t, u = hit
            lateral_offset = abs(
                _dot(
                    (
                        mouth_xy[0] - bay.center_xy[0],
                        mouth_xy[1] - bay.center_xy[1],
                    ),
                    bay.lateral,
                )
            )
            if lateral_offset > lateral_extent + max_offset_m:
                continue
            offset_from_face = abs(t - face_projection)
            segment_length = math.dist(boundary.start, boundary.end)
            identity_supported = _identity_supported_face(support, boundary)
            reasons: list[str] = []
            if offset_from_face > max_offset_m + _EPS and not identity_supported:
                reasons.append(
                    f"mouth_offset_exceeds_match:{offset_from_face:.6f}"
                )
            if segment_length < min_segment_length - _EPS:
                reasons.append(
                    "mouth_segment_too_short:"
                    f"{segment_length:.6f}<{min_segment_length:.6f}"
                )
            if support_kind == "OPEN":
                reasons.append("open_side_conflicts_with_measured_face")
            elif (
                support_kind in ("SURFACE_MARKING", "PHYSICAL_STRUCTURE")
                and support_ids
                and not _face_matches_supported_object(boundary, support_ids)
            ):
                reasons.append("measured_face_not_the_supported_side_object")
            if boundary.kind == BOUNDARY_COLLISION:
                reasons.append("collision_boundary_closes_this_end")
            elif boundary.kind == BOUNDARY_UNKNOWN:
                reasons.append("boundary_kind_unknown")
            heading_error = abs(
                math.degrees(_wrap_angle(end_heading - bay.heading_rad))
            )
            if heading_error > 1e-6:
                reasons.append("entry_heading_incompatible_with_target_heading")
            for stop in bay.wheel_stops:
                if (
                    math.hypot(
                        mouth_xy[0] - stop.center[0],
                        mouth_xy[1] - stop.center[1],
                    )
                    <= bay.footprint.half_length
                ):
                    reasons.append("measured_wheel_stop_closes_this_end")
                    break
            unverified = boundary.kind in (
                BOUNDARY_VISUAL_UNVERIFIED,
                BOUNDARY_UNKNOWN,
            )
            face_index += 1
            face = MeasuredEntryFace(
                face_id=f"{bay.bay_id}_{label}_face_{face_index}",
                end_label=label,
                approach_direction=direction,
                mouth_xy=mouth_xy,
                mouth_segment=(boundary.start, boundary.end),
                entry_heading_rad=end_heading,
                boundary=boundary,
                boundary_kind=boundary.kind,
                legal=not reasons,
                unverified=unverified,
                reasons=tuple(reasons),
                source_object_ids=(
                    ()
                    if not boundary.edge_id.startswith("live:")
                    else (boundary.edge_id.split("live:", 1)[1],)
                ),
                provenance={
                    "boundary_edge_id": boundary.edge_id,
                    "boundary_source": boundary.source,
                    "axis_t_m": round(t, 6),
                    "segment_u": round(u, 6),
                    "offset_from_polygon_face_m": round(offset_from_face, 6),
                    "max_offset_m": max_offset_m,
                    "angle_tolerance_deg": angle_tolerance_deg,
                    "supported_side": supported_side,
                    "supported_support_kind": support_kind,
                    "supported_object_ids": list(support_ids),
                    "support_validation": str(
                        getattr(support, "validation", "")
                    ),
                    "mouth_association": (
                        "supported_object_identity"
                        if identity_supported
                        else "measured_face_offset_rule"
                    ),
                    "identity_mouth_offset_m": (
                        round(offset_from_face, 6)
                        if identity_supported
                        else None
                    ),
                },
            )
            end_faces.append(face)
            if reasons:
                rejected.extend(reasons)

        if not end_faces:
            face = _polygon_face(
                bay,
                label,
                direction,
                end_heading,
                supported_side,
                support_kind,
                support_ids,
                (
                    "no_measured_mouth_boundary",
                    *dict.fromkeys(rejected),
                ),
                face_projection,
            )
            if face is not None:
                end_faces.append(face)
                unresolved.append(
                    f"{face.face_id}:no_measured_mouth_boundary"
                )
        faces.extend(end_faces)

    if not faces:
        unresolved.append("no_measured_entry_faces")
    return MeasuredEntryPlan(
        bay_id=bay.bay_id,
        faces=tuple(faces),
        unresolved=tuple(dict.fromkeys(unresolved)),
        provenance={
            "derivation": "vln.carla.measured_entry_geometry",
            "angle_tolerance_deg": angle_tolerance_deg,
            "max_offset_m": max_offset_m,
            "min_segment_length_m": min_segment_length,
            "boundary_count": len(bay.boundary_segments),
            "wheel_stop_count": len(bay.wheel_stops),
        },
    )


def _polygon_face(
    bay: BayGeometry,
    label: str,
    direction: tuple[float, float],
    end_heading: float,
    supported_side: str,
    support_kind: Optional[str],
    support_ids: tuple[str, ...],
    reasons: Sequence[str],
    face_projection: float,
) -> Optional[MeasuredEntryFace]:
    edge = _envelope_axis_face(bay, direction)
    if edge is None:
        return None
    start, end = edge
    hit = _axis_intersection(bay.center_xy, direction, start, end)
    if hit is None:
        return None
    mouth_xy, t, u = hit
    reason_list = list(dict.fromkeys(reasons))
    if support_kind == "OPEN":
        reason_list.append("open_side_has_no_measured_boundary")
    return MeasuredEntryFace(
        face_id=f"{bay.bay_id}_{label}_polygon_face",
        end_label=label,
        approach_direction=direction,
        mouth_xy=mouth_xy,
        mouth_segment=(start, end),
        entry_heading_rad=end_heading,
        boundary=None,
        boundary_kind=BOUNDARY_UNKNOWN,
        legal=False,
        unverified=True,
        reasons=tuple(reason_list),
        source_object_ids=(),
        provenance={
            "face_source": "measured polygon axis edge",
            "axis_t_m": round(t, 6),
            "segment_u": round(u, 6),
            "offset_from_polygon_face_m": round(abs(t - face_projection), 6),
            "supported_side": supported_side,
            "supported_support_kind": support_kind,
            "supported_object_ids": list(support_ids),
        },
    )


def _wrap_angle(value: float) -> float:
    return math.remainder(value, 2.0 * math.pi)