"""CAP-18.02-07: connector-level, evidence-traceable route assessment.

The production planner reports a candidate-level verdict (``FEASIBLE``,
``UNKNOWN``, ``OUTSIDE_GRID``, ``INFEASIBLE_KNOWN_OBSTACLE`` ...).  That verdict
is enough to refuse a route, but it does not say *which part* of the connector
lacks evidence or which real object blocks it.

This module turns the same production evidence into a per-candidate and
per-segment assessment without inventing a second planner:

* the swept path comes from the candidate's evaluated execution poses;
* cell status comes from the production occupancy grid and the unchanged
  ``intersected_cells`` footprint test;
* physical obstacles keep their measured object identity, bbox, source pointer
  and capture frame;
* UNKNOWN and OUTSIDE_GRID stay UNKNOWN / OUTSIDE_GRID.  They are reported as
  ``INSUFFICIENT_COVERAGE`` and are never promoted to CLEAR;
* a raycast miss or a missing map object is never treated as CLEAR.

The five assessment states are:
``CONFIRMED_PHYSICAL_OBSTACLE``, ``OBSERVED_CLEAR``, ``INSUFFICIENT_COVERAGE``,
``BOUNDARY_EVIDENCE_PENDING`` and ``GEOMETRY_INFEASIBLE``.  A candidate can
carry several applicable classes; ``classification`` is the most restrictive
one a downstream planner must respect.

Nothing here imports CARLA, creates a session or moves a vehicle.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from dataclasses import dataclass, field
from datetime import datetime, timezone
from types import SimpleNamespace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_strip_w6_reassessment import footprint_obstacle_clearance
from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)

__all__ = [
    "ASSESSMENT_SCHEMA",
    "CLASS_BOUNDARY_EVIDENCE_PENDING",
    "CLASS_CONFIRMED_PHYSICAL_OBSTACLE",
    "CLASS_GEOMETRY_INFEASIBLE",
    "CLASS_INSUFFICIENT_COVERAGE",
    "CLASS_OBSERVED_CLEAR",
    "COVERAGE_FULL",
    "COVERAGE_NONE",
    "COVERAGE_OUTSIDE",
    "COVERAGE_PARTIAL",
    "EVIDENCE_FRESH",
    "EVIDENCE_SCENE_MISMATCH",
    "EVIDENCE_STALE",
    "EVIDENCE_STATIC_MEASURED",
    "EVIDENCE_UNKNOWN",
    "ROUTE_BOUNDARY_EVIDENCE_PENDING",
    "ROUTE_CONFIRMED_PHYSICAL_OBSTACLE",
    "ROUTE_GEOMETRY_INFEASIBLE",
    "ROUTE_INSUFFICIENT_COVERAGE",
    "ROUTE_NO_CANDIDATES",
    "ROUTE_OBSERVED_CLEAR",
    "ConnectorAssessment",
    "ConnectorBoundaryEvidence",
    "ConnectorEvidenceContext",
    "ConnectorObstacleEvidence",
    "ConnectorSegmentAssessment",
    "JointPlanConnectorAssessment",
    "assess_connector",
    "assess_joint_plan",
    "cell_grid_from_occupancy",
    "occupancy_assessment_inputs",
]

ASSESSMENT_SCHEMA = "vln.carla.connector_assessment.v1"

CLASS_CONFIRMED_PHYSICAL_OBSTACLE = "CONFIRMED_PHYSICAL_OBSTACLE"
CLASS_OBSERVED_CLEAR = "OBSERVED_CLEAR"
CLASS_INSUFFICIENT_COVERAGE = "INSUFFICIENT_COVERAGE"
CLASS_BOUNDARY_EVIDENCE_PENDING = "BOUNDARY_EVIDENCE_PENDING"
CLASS_GEOMETRY_INFEASIBLE = "GEOMETRY_INFEASIBLE"

ROUTE_CONFIRMED_PHYSICAL_OBSTACLE = CLASS_CONFIRMED_PHYSICAL_OBSTACLE
ROUTE_OBSERVED_CLEAR = CLASS_OBSERVED_CLEAR
ROUTE_INSUFFICIENT_COVERAGE = CLASS_INSUFFICIENT_COVERAGE
ROUTE_BOUNDARY_EVIDENCE_PENDING = CLASS_BOUNDARY_EVIDENCE_PENDING
ROUTE_GEOMETRY_INFEASIBLE = CLASS_GEOMETRY_INFEASIBLE
ROUTE_NO_CANDIDATES = "NO_CANDIDATES"

COVERAGE_FULL = "FULLY_COVERED"
COVERAGE_PARTIAL = "PARTIAL_COVERAGE"
COVERAGE_OUTSIDE = "OUTSIDE_COVERAGE"
COVERAGE_NONE = "NO_PATH"

EVIDENCE_FRESH = "FRESH"
EVIDENCE_STALE = "STALE"
EVIDENCE_STATIC_MEASURED = "STATIC_MEASURED"
EVIDENCE_UNKNOWN = "UNKNOWN"
EVIDENCE_SCENE_MISMATCH = "SCENE_MISMATCH"

_EPS = 1e-9
_ACCEPTABLE_EVIDENCE = frozenset(
    {EVIDENCE_FRESH, EVIDENCE_STATIC_MEASURED}
)
_GEOMETRY_TOKENS = (
    "steering_limit",
    "required_steer",
    "turn_radius",
    "required_radius",
    "primitive_position_discontinuity",
    "primitive_heading_discontinuity",
    "candidate_endpoint_residual",
    "start_position_error",
    "start_heading_error",
    "target_longitudinal",
    "target_lateral",
    "target_heading",
    "target_outside_center_region",
    "target_footprint_outside",
    "route_deviation",
    "corridor_violation",
    "geometry",
    "kinematics",
    "invalid_entry_direction",
    "invalid_target_geometry",
)
_PHYSICAL_TOKENS = (
    "known_obstacle",
    "footprint_intersects_known_obstacle_cell",
    "obstacle_clearance_below_required",
)
_BOUNDARY_TOKENS = (
    "pending_boundary",
    "boundary_unverified",
    "bay_boundary",
    "boundary_prediction",
    "entry_boundary_unresolved",
)
_COVERAGE_TOKENS = (
    "unknown",
    "outside_grid",
    "outside_coverage",
    "no_cell_intersection",
    "entry_evidence_unknown",
)
_GEOMETRY_PRODUCTION_STATUSES = frozenset(
    {"production_route", "valid", "production", "verified"}
)
_PENDING_BOUNDARY_TYPES = frozenset(
    {"UNKNOWN_BOUNDARY", "UNVERIFIED_BOUNDARY"}
)

_TARGET_OBJECT_RE = re.compile(r"target_(\d+)_")


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _parse_utc(value: str) -> datetime:
    text = str(value).strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    parsed = datetime.fromisoformat(text)
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def _sha256_json(payload: Any) -> str:
    return hashlib.sha256(
        json.dumps(
            payload,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            default=str,
        ).encode("utf-8")
    ).hexdigest()


def _round(value: Optional[float], digits: int = 6) -> Optional[float]:
    if value is None:
        return None
    return round(float(value), digits)


def _jsonable(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, Mapping):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    to_metadata = getattr(value, "to_metadata", None)
    if callable(to_metadata):
        return _jsonable(to_metadata())
    return str(value)


def _object_ids_from_query_ids(query_ids: Sequence[Any]) -> tuple[str, ...]:
    found: list[str] = []
    for item in query_ids:
        for match in _TARGET_OBJECT_RE.findall(str(item)):
            if match not in found:
                found.append(match)
    return tuple(found)


def _point_segment_distance(
    x: float, y: float, a: Sequence[float], b: Sequence[float]
) -> float:
    ax, ay = float(a[0]), float(a[1])
    bx, by = float(b[0]), float(b[1])
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= _EPS:
        return math.hypot(x - ax, y - ay)
    t = ((x - ax) * dx + (y - ay) * dy) / length_sq
    t = min(1.0, max(0.0, t))
    return math.hypot(x - (ax + t * dx), y - (ay + t * dy))


# --------------------------------------------------------------------------- #
# Evidence context
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class ConnectorEvidenceContext:
    """Provenance of the observation the connector assessment consumes.

    ``scene_id`` is the identity of the evidence, not of the plan.  A plan may
    only be assessed as ``OBSERVED_CLEAR`` when the two identities match and
    the evidence is fresh (or explicitly measured static geometry).
    """

    scene_id: str
    observation_id: str = "unrecorded"
    frame: Optional[int] = None
    captured_at_utc: Optional[str] = None
    source: str = "unrecorded"
    freshness: Optional[str] = None
    max_age_s: Optional[float] = None
    now_utc: Optional[datetime] = None
    target_identity: Mapping[str, Any] = field(default_factory=dict)
    boundary_records: tuple[Mapping[str, Any], ...] = ()
    boundary_verified: Optional[bool] = None
    target_verified_boundary: bool = False
    cell_evidence: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    #: Real static/dynamic object identity -> measured geometry.  Used to add
    #: an object id's bbox/name to the occupancy-cell evidence; a missing
    #: entry never invents geometry.
    physical_objects: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    #: CAP-18.03-01 reconciliation: cell_id -> reconciled state/conflicts.
    reconciled_cells: Mapping[str, Mapping[str, Any]] = field(default_factory=dict)
    #: CAP-18.03-01 real sensor view coverage: cell_id -> viewpoint ids.
    sensor_observed_cells: Mapping[str, Sequence[str]] = field(default_factory=dict)
    sensor_occluded_cells: Mapping[str, Sequence[str]] = field(default_factory=dict)
    notes: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.scene_id, "scene_id")
        _nonblank(self.source, "source")
        _nonblank(self.observation_id, "observation_id")
        if self.frame is not None and (
            type(self.frame) is not int or self.frame < 0
        ):
            raise ValueError("frame must be a non-negative int or None")
        if self.max_age_s is not None and float(self.max_age_s) < 0.0:
            raise ValueError("max_age_s must be non-negative")
        if self.freshness is not None:
            _nonblank(self.freshness, "freshness")
        if self.captured_at_utc is not None:
            _parse_utc(self.captured_at_utc)

    def resolved_freshness(self) -> str:
        if self.freshness is not None:
            return str(self.freshness).strip().upper()
        if self.captured_at_utc is None:
            return EVIDENCE_UNKNOWN
        if self.max_age_s is None:
            return EVIDENCE_UNKNOWN
        now = (
            datetime.now(timezone.utc)
            if self.now_utc is None
            else self.now_utc.astimezone(timezone.utc)
        )
        age = (now - _parse_utc(self.captured_at_utc)).total_seconds()
        return EVIDENCE_FRESH if age <= float(self.max_age_s) else EVIDENCE_STALE

    def to_metadata(self) -> dict:
        return {
            "scene_id": self.scene_id,
            "observation_id": self.observation_id,
            "frame": self.frame,
            "captured_at_utc": self.captured_at_utc,
            "source": self.source,
            "freshness": self.resolved_freshness(),
            "max_age_s": self.max_age_s,
            "target_identity": _jsonable(self.target_identity),
            "boundary_verified": self.boundary_verified,
            "target_verified_boundary": bool(self.target_verified_boundary),
            "boundary_record_count": len(self.boundary_records),
            "cell_evidence_record_count": len(self.cell_evidence),
            "physical_object_count": len(self.physical_objects),
            "reconciled_cell_count": len(self.reconciled_cells),
            "sensor_observed_cell_count": len(self.sensor_observed_cells),
            "sensor_occluded_cell_count": len(self.sensor_occluded_cells),
            "notes": list(self.notes),
        }


# --------------------------------------------------------------------------- #
# Evidence records
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class ConnectorObstacleEvidence:
    """A real obstacle identity associated with the connector footprint."""

    object_id: str
    name: str
    evidence_kind: str
    source: str
    x_span_m: Optional[tuple[float, float]] = None
    y_span_m: Optional[tuple[float, float]] = None
    z_span_m: Optional[tuple[float, float]] = None
    ray_confirmed: Optional[bool] = None
    known_cells: tuple[str, ...] = ()
    pose_indices: tuple[int, ...] = ()
    min_clearance_m: Optional[float] = None
    first_contact: Mapping[str, Any] = field(default_factory=dict)
    evidence_refs: tuple[str, ...] = ()
    frame: Optional[int] = None
    captured_at_utc: Optional[str] = None
    scene_id: str = ""

    def __post_init__(self) -> None:
        _nonblank(self.object_id, "object_id")
        _nonblank(self.evidence_kind, "evidence_kind")
        _nonblank(self.source, "source")

    def to_metadata(self) -> dict:
        return {
            "object_id": self.object_id,
            "name": self.name,
            "evidence_kind": self.evidence_kind,
            "source": self.source,
            "x_span_m": None if self.x_span_m is None else list(self.x_span_m),
            "y_span_m": None if self.y_span_m is None else list(self.y_span_m),
            "z_span_m": None if self.z_span_m is None else list(self.z_span_m),
            "ray_confirmed": self.ray_confirmed,
            "known_cells": list(self.known_cells),
            "pose_indices": list(self.pose_indices),
            "min_clearance_m": _round(self.min_clearance_m),
            "first_contact": _jsonable(self.first_contact),
            "evidence_refs": list(self.evidence_refs),
            "frame": self.frame,
            "captured_at_utc": self.captured_at_utc,
            "scene_id": self.scene_id,
        }


@dataclass(frozen=True)
class ConnectorBoundaryEvidence:
    """Boundary evidence relevant to the connector footprint or Entry."""

    boundary_id: str
    boundary_type: str
    pending: bool
    verification_status: str = ""
    segment_start_xy_m: Optional[tuple[float, float]] = None
    segment_end_xy_m: Optional[tuple[float, float]] = None
    evidence_source: str = ""
    frame: Optional[int] = None
    captured_at_utc: Optional[str] = None
    observation_id: str = ""
    distance_to_path_m: Optional[float] = None
    reasons: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "boundary_id": self.boundary_id,
            "boundary_type": self.boundary_type,
            "pending": bool(self.pending),
            "verification_status": self.verification_status,
            "segment_start_xy_m": (
                None
                if self.segment_start_xy_m is None
                else list(self.segment_start_xy_m)
            ),
            "segment_end_xy_m": (
                None
                if self.segment_end_xy_m is None
                else list(self.segment_end_xy_m)
            ),
            "evidence_source": self.evidence_source,
            "frame": self.frame,
            "captured_at_utc": self.captured_at_utc,
            "observation_id": self.observation_id,
            "distance_to_path_m": _round(self.distance_to_path_m),
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class ConnectorSegmentAssessment:
    """One station-bounded piece of the swept connector path."""

    segment_id: str
    start_index: int
    end_index: int
    station_start_m: float
    station_end_m: float
    start_pose: tuple[float, float, float]
    end_pose: tuple[float, float, float]
    pose_count: int
    known_pose_count: int
    unknown_pose_count: int
    outside_pose_count: int
    known_cells: tuple[str, ...]
    unknown_cells: tuple[str, ...]
    obstacle_ids: tuple[str, ...]
    boundary_ids: tuple[str, ...]
    coverage_status: str
    classification: str
    reasons: tuple[str, ...]
    sensor_observed_cells: tuple[str, ...] = ()
    sensor_occluded_cells: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "segment_id": self.segment_id,
            "start_index": self.start_index,
            "end_index": self.end_index,
            "station_start_m": round(self.station_start_m, 6),
            "station_end_m": round(self.station_end_m, 6),
            "start_pose": [round(value, 6) for value in self.start_pose],
            "end_pose": [round(value, 6) for value in self.end_pose],
            "pose_count": self.pose_count,
            "known_pose_count": self.known_pose_count,
            "unknown_pose_count": self.unknown_pose_count,
            "outside_pose_count": self.outside_pose_count,
            "known_cells": list(self.known_cells),
            "unknown_cells": list(self.unknown_cells),
            "obstacle_ids": list(self.obstacle_ids),
            "boundary_ids": list(self.boundary_ids),
            "coverage_status": self.coverage_status,
            "classification": self.classification,
            "reasons": list(self.reasons),
            "sensor_observed_cells": list(self.sensor_observed_cells),
            "sensor_occluded_cells": list(self.sensor_occluded_cells),
        }


@dataclass(frozen=True)
class ConnectorAssessment:
    """Traceable connector-level evidence for one production candidate."""

    candidate_id: str
    connector_id: str
    scene_id: str
    target_identity: Mapping[str, Any]
    classification: str
    classes: tuple[str, ...]
    reasons: tuple[str, ...]
    coverage_status: str
    pose_count: int
    known_pose_count: int
    unknown_pose_count: int
    outside_pose_count: int
    known_cell_count: int
    unknown_cell_count: int
    physical_obstacles: tuple[ConnectorObstacleEvidence, ...]
    boundary_evidence: tuple[ConnectorBoundaryEvidence, ...]
    pending_boundary_ids: tuple[str, ...]
    geometry_status: str
    hard_failures: tuple[str, ...]
    max_required_steer_deg: Optional[float]
    steering_limit_deg: Optional[float]
    min_radius_m: Optional[float]
    evidence_state: str
    evidence: Mapping[str, Any]
    segments: tuple[ConnectorSegmentAssessment, ...]
    path_sha256: str
    raw_classification: str
    raw_rejection_reasons: tuple[str, ...]
    generation_round: Optional[int] = None
    reconciliation: Mapping[str, Any] = field(default_factory=dict)
    sensor_coverage: Mapping[str, Any] = field(default_factory=dict)

    @property
    def observed_clear(self) -> bool:
        return self.classification == CLASS_OBSERVED_CLEAR

    def to_metadata(self) -> dict:
        return {
            "schema": ASSESSMENT_SCHEMA,
            "assessment_id": (
                f"{self.scene_id}:{self.candidate_id}:{self.path_sha256[:12]}"
            ),
            "candidate_id": self.candidate_id,
            "connector_id": self.connector_id,
            "scene_id": self.scene_id,
            "target_identity": _jsonable(self.target_identity),
            "generation_round": self.generation_round,
            "classification": self.classification,
            "classes": list(self.classes),
            "reasons": list(self.reasons),
            "coverage_status": self.coverage_status,
            "pose_count": self.pose_count,
            "known_pose_count": self.known_pose_count,
            "unknown_pose_count": self.unknown_pose_count,
            "outside_pose_count": self.outside_pose_count,
            "known_cell_count": self.known_cell_count,
            "unknown_cell_count": self.unknown_cell_count,
            "physical_obstacles": [
                item.to_metadata() for item in self.physical_obstacles
            ],
            "boundary_evidence": [
                item.to_metadata() for item in self.boundary_evidence
            ],
            "pending_boundary_ids": list(self.pending_boundary_ids),
            "geometry_status": self.geometry_status,
            "hard_failures": list(self.hard_failures),
            "max_required_steer_deg": _round(self.max_required_steer_deg),
            "steering_limit_deg": _round(self.steering_limit_deg),
            "min_radius_m": _round(self.min_radius_m),
            "evidence_state": self.evidence_state,
            "evidence": _jsonable(self.evidence),
            "segments": [item.to_metadata() for item in self.segments],
            "path_sha256": self.path_sha256,
            "raw_classification": self.raw_classification,
            "raw_rejection_reasons": list(self.raw_rejection_reasons),
            "reconciliation": _jsonable(self.reconciliation),
            "sensor_coverage": _jsonable(self.sensor_coverage),
        }


@dataclass(frozen=True)
class JointPlanConnectorAssessment:
    """The connector assessment set for one joint plan."""

    scene_id: str
    target_identity: Mapping[str, Any]
    route_state: str
    route_classes: tuple[str, ...]
    classification_counts: Mapping[str, int]
    all_class_counts: Mapping[str, int]
    candidates: tuple[ConnectorAssessment, ...]
    selected_candidate_id: Optional[str]
    selected_observed_clear: bool
    required_evidence: tuple[str, ...]
    evidence_state: str

    def to_metadata(self, *, include_candidates: bool = True) -> dict:
        payload = {
            "schema": ASSESSMENT_SCHEMA + ".joint",
            "scene_id": self.scene_id,
            "target_identity": _jsonable(self.target_identity),
            "route_state": self.route_state,
            "route_classes": list(self.route_classes),
            "classification_counts": dict(self.classification_counts),
            "all_class_counts": dict(self.all_class_counts),
            "candidate_count": len(self.candidates),
            "selected_candidate_id": self.selected_candidate_id,
            "selected_observed_clear": self.selected_observed_clear,
            "required_evidence": list(self.required_evidence),
            "evidence_state": self.evidence_state,
        }
        if include_candidates:
            payload["candidates"] = [
                item.to_metadata() for item in self.candidates
            ]
        return payload

    def summary(self) -> dict:
        return self.to_metadata(include_candidates=False)


# --------------------------------------------------------------------------- #
# Occupancy helpers
# --------------------------------------------------------------------------- #

_OCCUPANCY_CLEAR = frozenset(
    {"KNOWN_CLEAR_AT_TESTED_QUERY", "CLEAR", "VACANT", STATUS_CLEAR}
)
_OCCUPANCY_KNOWN = frozenset(
    {"KNOWN_OBSTACLE", "OCCUPIED", STATUS_KNOWN}
)


def cell_grid_from_occupancy(occupancy: Any) -> CellGrid:
    """Convert a production OccupancyEvidence into the planner CellGrid.

    The conversion is one-way: OCCUPIED -> KNOWN, measured CLEAR -> CLEAR and
    everything else -> UNKNOWN.  It never invents a CLEAR cell.
    """

    statuses = []
    for status in tuple(getattr(occupancy, "statuses", ()) or ()):
        text = str(status)
        if text in _OCCUPANCY_KNOWN:
            statuses.append(STATUS_KNOWN)
        elif text in _OCCUPANCY_CLEAR:
            statuses.append(STATUS_CLEAR)
        else:
            statuses.append(STATUS_UNKNOWN)
    return CellGrid(
        origin_x=float(occupancy.origin_xy[0]),
        origin_y=float(occupancy.origin_xy[1]),
        step_m=float(occupancy.step_m),
        nx=int(occupancy.nx),
        ny=int(occupancy.ny),
        statuses=tuple(statuses),
    )


def occupancy_assessment_inputs(occupancy: Any, footprint: Any) -> Any:
    """A minimal duck-typed ``SearchInputs`` for ``intersected_cells``."""

    return SimpleNamespace(
        cells=cell_grid_from_occupancy(occupancy),
        w6=SimpleNamespace(footprint=footprint),
    )


# --------------------------------------------------------------------------- #
# Assessment
# --------------------------------------------------------------------------- #


def _output_path(connector: Mapping[str, Any]) -> tuple[tuple[float, float, float], ...]:
    path = connector.get("path") or ()
    poses: list[tuple[float, float, float]] = []
    for item in path:
        try:
            poses.append(
                (float(item[0]), float(item[1]), float(item[2]))
            )
        except (TypeError, ValueError, IndexError):
            continue
    return tuple(poses)


def _segments_for_path(
    poses: Sequence[tuple[float, float, float]],
    *,
    segment_length_m: float,
) -> tuple[tuple[int, int], ...]:
    if not poses:
        return ()
    if segment_length_m <= 0.0:
        raise ValueError("segment_length_m must be positive")
    bounds: list[tuple[int, int]] = []
    start = 0
    travelled = 0.0
    for index in range(1, len(poses)):
        travelled += math.dist(poses[index - 1][:2], poses[index][:2])
        if travelled >= segment_length_m:
            bounds.append((start, index))
            start = index
            travelled = 0.0
    bounds.append((start, len(poses) - 1))
    # A one-pose path still gets one segment.
    if len(bounds) == 1 and bounds[0][0] == bounds[0][1] and len(poses) > 1:
        bounds = [(0, len(poses) - 1)]
    return tuple(bounds)


def _matches_token(text: str, tokens: Sequence[str]) -> bool:
    return any(token in text for token in tokens)


def _boundary_pending(record: Mapping[str, Any]) -> bool:
    boundary_type = str(record.get("boundary_type") or "").upper()
    status = str(record.get("verification_status") or "").upper()
    if boundary_type in _PENDING_BOUNDARY_TYPES:
        return True
    return "UNVERIFIED" in status or "UNKNOWN" in status


def _boundary_records(
    context: ConnectorEvidenceContext,
    poses: Sequence[tuple[float, float, float]],
    *,
    footprint_half_width_m: float,
) -> tuple[ConnectorBoundaryEvidence, ...]:
    records: list[ConnectorBoundaryEvidence] = []
    for raw in context.boundary_records:
        if not isinstance(raw, Mapping):
            continue
        segment = raw.get("segment") or {}
        start = segment.get("start_m")
        end = segment.get("end_m")
        distance: Optional[float] = None
        if (
            isinstance(start, (list, tuple))
            and isinstance(end, (list, tuple))
            and len(start) >= 2
            and len(end) >= 2
            and poses
        ):
            distance = min(
                _point_segment_distance(pose[0], pose[1], start, end)
                for pose in poses
            )
        relevant = (
            distance is not None
            and distance <= float(footprint_half_width_m) + 1.0
        )
        pending = _boundary_pending(raw)
        record = ConnectorBoundaryEvidence(
            boundary_id=str(raw.get("boundary_id") or "unidentified_boundary"),
            boundary_type=str(raw.get("boundary_type") or "UNKNOWN_BOUNDARY"),
            pending=pending,
            verification_status=str(raw.get("verification_status") or ""),
            segment_start_xy_m=(
                None
                if not isinstance(start, (list, tuple)) or len(start) < 2
                else (float(start[0]), float(start[1]))
            ),
            segment_end_xy_m=(
                None
                if not isinstance(end, (list, tuple)) or len(end) < 2
                else (float(end[0]), float(end[1]))
            ),
            evidence_source=str(raw.get("evidence_source") or ""),
            frame=(
                None
                if raw.get("frame") is None
                else int(raw.get("frame"))
            ),
            captured_at_utc=(
                None
                if raw.get("timestamp_utc") is None
                else str(raw.get("timestamp_utc"))
            ),
            observation_id=str(raw.get("observation_id") or ""),
            distance_to_path_m=distance,
            reasons=(
                ()
                if relevant or pending
                else ("boundary_not_adjacent_to_connector",)
            ),
        )
        if relevant or (pending and distance is None):
            records.append(record)
    return tuple(records)


def _known_cell_obstacles(
    known_cells: Sequence[str],
    context: ConnectorEvidenceContext,
    *,
    poses: Sequence[tuple[float, float, float]],
    pose_cells: Sequence[Optional[Sequence[tuple[int, int, str]]]],
) -> tuple[ConnectorObstacleEvidence, ...]:
    """Group measured KNOWN cells by their real CARLA object identity.

    The runtime occupancy capture records the targeted object ids in the query
    ids.  Cells without object identity stay traceable to the occupancy capture
    and frame; they are not silently dropped and they are not renamed.
    """

    groups: dict[str, list[str]] = {}
    for cell in known_cells:
        evidence = context.cell_evidence.get(cell)
        object_ids = _object_ids_from_query_ids(
            tuple((evidence or {}).get("query_ids") or ())
        )
        if not object_ids:
            groups.setdefault("unidentified:" + cell, []).append(cell)
            continue
        for object_id in object_ids:
            groups.setdefault(object_id, []).append(cell)
    records: list[ConnectorObstacleEvidence] = []
    for object_id, cells in sorted(groups.items()):
        indices: list[int] = []
        for index, cells_at_pose in enumerate(pose_cells):
            if not cells_at_pose:
                continue
            names = {f"x{ix}_y{iy}" for ix, iy, _ in cells_at_pose}
            if names & set(cells):
                indices.append(index)
        refs: list[str] = []
        for cell in cells:
            evidence = context.cell_evidence.get(cell) or {}
            refs.extend(str(item) for item in evidence.get("query_ids") or ())
        first_pose = (
            None
            if not indices
            else {
                "pose_index": indices[0],
                "x_m": round(poses[indices[0]][0], 6),
                "y_m": round(poses[indices[0]][1], 6),
                "yaw_deg": round(math.degrees(poses[indices[0]][2]), 6),
            }
        )
        measured = context.physical_objects.get(object_id)
        spans = (measured or {}).get("world_bounding_box") or {}
        x_span = spans.get("x_span_m")
        y_span = spans.get("y_span_m")
        z_span = spans.get("z_span_m")
        object_source = (
            None if measured is None else str(measured.get("source_api") or "")
        )
        evidence_refs = list(dict.fromkeys(refs))
        if object_source:
            evidence_refs.append(
                f"{object_source}#object_id={object_id}"
            )
        records.append(
            ConnectorObstacleEvidence(
                object_id=(
                    object_id.split(":", 1)[1]
                    if object_id.startswith("unidentified:")
                    else object_id
                ),
                name=(
                    "measured KNOWN cell (object identity not recorded)"
                    if object_id.startswith("unidentified:")
                    else str(
                        (measured or {}).get("name")
                        or "measured CARLA object"
                    )
                ),
                evidence_kind=(
                    "KNOWN_OBSTACLE_CELL"
                    if object_id.startswith("unidentified:")
                    else (
                        "MEASURED_OBJECT_CELL"
                        if measured is not None
                        else "TARGETED_OBJECT_CELL"
                    )
                ),
                source=(
                    context.source
                    if object_source is None
                    else object_source
                ),
                x_span_m=(
                    None
                    if not x_span
                    else (float(x_span[0]), float(x_span[1]))
                ),
                y_span_m=(
                    None
                    if not y_span
                    else (float(y_span[0]), float(y_span[1]))
                ),
                z_span_m=(
                    None
                    if not z_span
                    else (float(z_span[0]), float(z_span[1]))
                ),
                known_cells=tuple(sorted(cells)),
                pose_indices=tuple(indices),
                first_contact=first_pose or {},
                evidence_refs=tuple(evidence_refs),
                frame=context.frame,
                captured_at_utc=context.captured_at_utc,
                scene_id=context.scene_id,
            )
        )
    return tuple(records)


def _bbox_obstacles(
    inputs: Any,
    profiles: Sequence[Any],
    *,
    poses: Sequence[tuple[float, float, float]],
    context: ConnectorEvidenceContext,
    required_clearance_m: float,
) -> tuple[ConnectorObstacleEvidence, ...]:
    footprint = inputs.w6.footprint
    records: list[ConnectorObstacleEvidence] = []
    for obstacle in profiles:
        polygon = getattr(obstacle, "polygon", None)
        if not polygon:
            continue
        min_clearance: Optional[float] = None
        indices: list[int] = []
        first: Optional[dict] = None
        for index, pose in enumerate(poses):
            distance, _ = footprint_obstacle_clearance(
                pose[0], pose[1], pose[2], footprint, polygon
            )
            if distance + _EPS < float(required_clearance_m):
                indices.append(index)
                if first is None:
                    first = {
                        "pose_index": index,
                        "x_m": round(pose[0], 6),
                        "y_m": round(pose[1], 6),
                        "yaw_deg": round(math.degrees(pose[2]), 6),
                        "clearance_m": round(distance, 6),
                    }
            if min_clearance is None or distance < min_clearance:
                min_clearance = distance
        if not indices:
            continue
        x_span = getattr(obstacle, "x_span_m", None)
        y_span = getattr(obstacle, "y_span_m", None)
        z_span = getattr(obstacle, "z_span_m", None)
        records.append(
            ConnectorObstacleEvidence(
                object_id=str(getattr(obstacle, "object_id", "")),
                name=str(getattr(obstacle, "name", "")),
                evidence_kind="PHYSICAL_OBSTACLE_BBOX",
                source=(
                    f"{getattr(obstacle, 'source_path', context.source)}"
                    f"#{getattr(obstacle, 'source_pointer', '')}"
                ),
                x_span_m=(
                    None
                    if not x_span
                    else (float(x_span[0]), float(x_span[1]))
                ),
                y_span_m=(
                    None
                    if not y_span
                    else (float(y_span[0]), float(y_span[1]))
                ),
                z_span_m=(
                    None
                    if not z_span
                    else (float(z_span[0]), float(z_span[1]))
                ),
                ray_confirmed=bool(getattr(obstacle, "ray_confirmed", False)),
                pose_indices=tuple(indices),
                min_clearance_m=min_clearance,
                first_contact=first or {},
                evidence_refs=(
                    f"{getattr(obstacle, 'source_path', context.source)}"
                    f"#{getattr(obstacle, 'source_pointer', '')}",
                ),
                frame=context.frame,
                captured_at_utc=context.captured_at_utc,
                scene_id=context.scene_id,
            )
        )
    return tuple(records)


def _segment_classification(
    *,
    known_pose_count: int,
    unknown_pose_count: int,
    outside_pose_count: int,
    boundary_pending: bool,
) -> tuple[str, str, tuple[str, ...]]:
    reasons: list[str] = []
    if known_pose_count:
        reasons.append("SEGMENT_CONFIRMED_PHYSICAL_OBSTACLE")
    if outside_pose_count:
        reasons.append("SEGMENT_OUTSIDE_COVERAGE")
    if unknown_pose_count:
        reasons.append("SEGMENT_UNKNOWN_CELLS")
    if boundary_pending:
        reasons.append("SEGMENT_BOUNDARY_EVIDENCE_PENDING")
    if known_pose_count:
        coverage = (
            COVERAGE_OUTSIDE if outside_pose_count else COVERAGE_PARTIAL
        )
        return CLASS_CONFIRMED_PHYSICAL_OBSTACLE, coverage, tuple(reasons)
    if outside_pose_count:
        return CLASS_INSUFFICIENT_COVERAGE, COVERAGE_OUTSIDE, tuple(reasons)
    if unknown_pose_count:
        return CLASS_INSUFFICIENT_COVERAGE, COVERAGE_PARTIAL, tuple(reasons)
    if boundary_pending:
        return CLASS_BOUNDARY_EVIDENCE_PENDING, COVERAGE_FULL, tuple(reasons)
    return CLASS_OBSERVED_CLEAR, COVERAGE_FULL, tuple(reasons)


def assess_connector(
    candidate: Any,
    *,
    scene_id: str,
    target_identity: Optional[Mapping[str, Any]] = None,
    inputs: Optional[Any] = None,
    evidence: Optional[ConnectorEvidenceContext] = None,
    generation_round: Optional[int] = None,
    segment_length_m: float = 1.5,
    required_clearance_m: Optional[float] = None,
) -> ConnectorAssessment:
    """Assess one candidate's connector without changing its verdict.

    ``inputs`` is the production ``SearchInputs`` (or a duck-typed object with
    ``cells`` and ``w6.footprint``).  When it is absent the assessment can only
    use the candidate's own evidence counts and is reported as insufficient
    coverage instead of guessing a cell status.
    """

    _nonblank(scene_id, "scene_id")
    if generation_round is not None and (
        type(generation_round) is not int or generation_round < 1
    ):
        raise ValueError("generation_round must be a positive int or None")
    connector = dict(getattr(candidate, "connector", {}) or {})
    candidate_id = str(getattr(candidate, "candidate_id", ""))
    _nonblank(candidate_id, "candidate_id")
    identity = dict(target_identity or {})
    raw_classification = str(getattr(candidate, "classification", ""))
    raw_reasons = tuple(
        str(item) for item in getattr(candidate, "rejection_reasons", ()) or ()
    )
    poses = _output_path(connector)
    path_hash = _sha256_json(
        [[round(v, 6) for v in pose] for pose in poses]
    )
    if not poses:
        return ConnectorAssessment(
            candidate_id=candidate_id,
            connector_id=str(
                connector.get("family_id") or connector.get("connector_id") or ""
            )
            or f"{candidate_id}:connector",
            scene_id=scene_id,
            target_identity=identity,
            classification=CLASS_INSUFFICIENT_COVERAGE,
            classes=(CLASS_INSUFFICIENT_COVERAGE,),
            reasons=("CONNECTOR_PATH_UNAVAILABLE",),
            coverage_status=COVERAGE_NONE,
            pose_count=0,
            known_pose_count=int(
                connector.get("known_obstacle_pose_count") or 0
            ),
            unknown_pose_count=int(connector.get("unknown_pose_count") or 0),
            outside_pose_count=int(
                connector.get("outside_coverage_pose_count") or 0
            ),
            known_cell_count=int(connector.get("known_obstacle_cell_count") or 0),
            unknown_cell_count=int(connector.get("unknown_cell_count") or 0),
            physical_obstacles=(),
            boundary_evidence=(),
            pending_boundary_ids=(),
            geometry_status="UNKNOWN",
            hard_failures=tuple(
                str(item) for item in connector.get("hard_failures") or ()
            ),
            max_required_steer_deg=None,
            steering_limit_deg=None,
            min_radius_m=None,
            evidence_state=EVIDENCE_UNKNOWN,
            evidence={} if evidence is None else evidence.to_metadata(),
            segments=(),
            path_sha256=path_hash,
            raw_classification=raw_classification,
            raw_rejection_reasons=raw_reasons,
            generation_round=generation_round,
        )

    pose_cells: list[Optional[list[tuple[int, int, str]]]] = []
    if inputs is not None:
        pose_cells = [
            intersected_cells(inputs, pose[0], pose[1], pose[2])
            for pose in poses
        ]
    footprint = None if inputs is None else inputs.w6.footprint
    half_width = 0.0 if footprint is None else float(footprint.half_width)
    tolerances = getattr(getattr(inputs, "w6", None), "tolerances", None)
    clearance = (
        float(required_clearance_m)
        if required_clearance_m is not None
        else (
            float(tolerances.obstacle_clearance_m)
            if tolerances is not None
            else 0.2
        )
    )
    context = evidence or ConnectorEvidenceContext(
        scene_id=scene_id,
        source="candidate connector evidence",
        observation_id=f"{scene_id}:candidate",
    )
    evidence_state = context.resolved_freshness()
    if str(context.scene_id) != str(scene_id):
        evidence_state = EVIDENCE_SCENE_MISMATCH

    known_poses = 0
    unknown_poses = 0
    outside_poses = 0
    all_known_cells: set[str] = set()
    all_unknown_cells: set[str] = set()
    per_pose_status: list[str] = []
    pose_known_ids: list[set[str]] = []
    pose_unknown_ids: list[set[str]] = []
    pose_all_ids: list[set[str]] = []
    for cells in pose_cells:
        if cells is None:
            outside_poses += 1
            per_pose_status.append("OUTSIDE")
            pose_known_ids.append(set())
            pose_unknown_ids.append(set())
            pose_all_ids.append(set())
            continue
        all_ids = {f"x{ix}_y{iy}" for ix, iy, _ in cells}
        known = {f"x{ix}_y{iy}" for ix, iy, status in cells if status == STATUS_KNOWN}
        unknown = {
            f"x{ix}_y{iy}" for ix, iy, status in cells if status == STATUS_UNKNOWN
        }
        all_known_cells |= known
        all_unknown_cells |= unknown
        pose_known_ids.append(known)
        pose_unknown_ids.append(unknown)
        pose_all_ids.append(all_ids)
        if known:
            known_poses += 1
            per_pose_status.append("KNOWN")
        elif unknown:
            unknown_poses += 1
            per_pose_status.append("UNKNOWN")
        else:
            per_pose_status.append("CLEAR")

    if inputs is None:
        # No grid means the swept path cannot be re-measured.  The aggregate
        # candidate counters are preserved but never upgraded to CLEAR.
        known_poses = int(connector.get("known_obstacle_pose_count") or 0)
        unknown_poses = int(connector.get("unknown_pose_count") or 0)
        outside_poses = int(connector.get("outside_coverage_pose_count") or 0)
        per_pose_status = ["UNKNOWN"] * len(poses)
        pose_known_ids = [set() for _ in poses]
        pose_unknown_ids = [set() for _ in poses]
        pose_all_ids = [set() for _ in poses]

    # CAP-18.03-01: reconciliation can downgrade a KNOWN cell that rests only
    # on a bbox envelope, and can flag an identity conflict.  A downgrade is
    # fail-closed: the cell is not physical proof and the pose is not CLEAR.
    reconciled = dict(context.reconciled_cells)
    physical_known_cells: set[str] = set()
    ambiguous_known_cells: set[str] = set()
    conflict_known_cells: set[str] = set()
    for cell in all_known_cells:
        record = reconciled.get(cell) or {}
        state = str(record.get("state") or "")
        if state == "BBOX_ONLY_AMBIGUOUS":
            ambiguous_known_cells.add(cell)
        elif state == "EVIDENCE_CONFLICT":
            conflict_known_cells.add(cell)
        else:
            # No reconciliation record, or a positive ray-confirmed record.
            physical_known_cells.add(cell)
    if reconciled:
        known_poses = 0
        for index, known in enumerate(pose_known_ids):
            if known & physical_known_cells:
                known_poses += 1
                per_pose_status[index] = "KNOWN"
            elif known & (ambiguous_known_cells | conflict_known_cells):
                per_pose_status[index] = "UNKNOWN"
            elif known:
                # A KNOWN cell whose reconciliation state is unknown to this
                # consumer is not silently promoted.
                per_pose_status[index] = "UNKNOWN"
            elif per_pose_status[index] == "KNOWN":
                per_pose_status[index] = "UNKNOWN"

    unknown_on_path: set[str] = set()
    for item in pose_unknown_ids:
        unknown_on_path |= item
    unobserved_unknown = tuple(
        sorted(
            cell
            for cell in unknown_on_path
            if cell not in context.sensor_observed_cells
            and cell not in context.sensor_occluded_cells
        )
    )

    physical_obstacles: list[ConnectorObstacleEvidence] = []
    if inputs is not None:
        physical_obstacles.extend(
            _bbox_obstacles(
                inputs,
                tuple(getattr(inputs.w6, "known_obstacles", ()) or ()),
                poses=poses,
                context=context,
                required_clearance_m=clearance,
            )
        )
        physical_obstacles.extend(
            _known_cell_obstacles(
                sorted(physical_known_cells),
                context,
                poses=poses,
                pose_cells=pose_cells,
            )
        )
        # A bbox obstacle and its named occupied cells describe the same real
        # object; keep one record and prefer the measured bbox identity.
        deduped: dict[str, ConnectorObstacleEvidence] = {}
        for item in physical_obstacles:
            existing = deduped.get(item.object_id)
            if existing is None or (
                item.evidence_kind == "PHYSICAL_OBSTACLE_BBOX"
                and existing.evidence_kind != "PHYSICAL_OBSTACLE_BBOX"
            ):
                deduped[item.object_id] = item
        physical_obstacles = list(deduped.values())
    elif known_poses:
        for object_id in tuple(
            str(item)
            for item in connector.get("known_obstacle_ids") or ()
        ):
            if not object_id:
                continue
            physical_obstacles.append(
                ConnectorObstacleEvidence(
                    object_id=object_id,
                    name="candidate-reported obstacle",
                    evidence_kind="CANDIDATE_REPORTED_OBSTACLE",
                    source="candidate connector metadata",
                    frame=context.frame,
                    captured_at_utc=context.captured_at_utc,
                    scene_id=context.scene_id,
                )
            )

    boundary_records = _boundary_records(
        context, poses, footprint_half_width_m=half_width
    )
    pending_boundary_ids = tuple(
        sorted({item.boundary_id for item in boundary_records if item.pending})
    )
    raw_text = " ".join(
        (raw_classification, *raw_reasons)
    ).lower()
    boundary_pending = bool(pending_boundary_ids)
    if (
        not boundary_records
        and (
            raw_classification == "PENDING_BOUNDARY_VERIFICATION"
            or _matches_token(raw_text, _BOUNDARY_TOKENS)
        )
    ):
        boundary_pending = True

    hard_failures = tuple(
        str(item) for item in connector.get("hard_failures") or ()
    )
    failure_text = " ".join(hard_failures)
    geometry_infeasible = bool(
        _matches_token(failure_text, _GEOMETRY_TOKENS)
        or raw_classification
        in (
            "INFEASIBLE_GEOMETRY",
            "INFEASIBLE_KINEMATICS",
            "ENTRY_INCOMPATIBLE",
            "ALIGNMENT_INCOMPATIBLE",
            "INVALID_ENTRY_DIRECTION",
            "INVALID_TARGET_GEOMETRY",
        )
    )
    raw_known_obstacle = bool(
        raw_classification == "INFEASIBLE_KNOWN_OBSTACLE"
        or _matches_token(raw_text, _PHYSICAL_TOKENS)
    )
    physical_evidence = bool(
        known_poses
        or physical_obstacles
        or _matches_token(failure_text, _PHYSICAL_TOKENS)
    )
    physical = physical_evidence
    untraceable_known_obstacle = bool(
        (raw_known_obstacle and not physical_evidence)
        or ambiguous_known_cells
        or conflict_known_cells
    )
    coverage_incomplete = bool(
        unknown_poses
        or outside_poses
        or untraceable_known_obstacle
        or ambiguous_known_cells
        or conflict_known_cells
    )
    if inputs is None:
        coverage_incomplete = True
    evidence_untrusted = evidence_state not in _ACCEPTABLE_EVIDENCE
    # A positive physical-obstacle observation stays a physical obstacle even
    # when it is stale; staleness can never turn it into free space.  Evidence
    # from a different scene is not accepted as evidence for this route.
    physical_trusted = bool(
        physical and evidence_state != EVIDENCE_SCENE_MISMATCH
    )

    classes: list[str] = []
    reasons: list[str] = []
    if geometry_infeasible:
        classes.append(CLASS_GEOMETRY_INFEASIBLE)
        reasons.append("CONNECTOR_GEOMETRY_OR_KINEMATICS_INFEASIBLE")
    if physical_trusted:
        classes.append(CLASS_CONFIRMED_PHYSICAL_OBSTACLE)
        reasons.append("CONNECTOR_CONFIRMED_PHYSICAL_OBSTACLE")
        if evidence_untrusted:
            reasons.append(
                f"CONNECTOR_PHYSICAL_EVIDENCE_{evidence_state}"
            )
    if coverage_incomplete:
        classes.append(CLASS_INSUFFICIENT_COVERAGE)
        reasons.append("CONNECTOR_INSUFFICIENT_COVERAGE")
        if outside_poses:
            reasons.append(f"CONNECTOR_OUTSIDE_COVERAGE_POSES:{outside_poses}")
        if unknown_poses:
            reasons.append(f"CONNECTOR_UNKNOWN_POSES:{unknown_poses}")
        if inputs is None:
            reasons.append("CONNECTOR_GRID_EVIDENCE_UNAVAILABLE")
    if boundary_pending:
        classes.append(CLASS_BOUNDARY_EVIDENCE_PENDING)
        reasons.append("CONNECTOR_BOUNDARY_EVIDENCE_PENDING")
    if untraceable_known_obstacle:
        classes.append(CLASS_INSUFFICIENT_COVERAGE)
        reasons.append("KNOWN_OBSTACLE_EVIDENCE_UNTRACEABLE")
    if ambiguous_known_cells:
        classes.append(CLASS_INSUFFICIENT_COVERAGE)
        reasons.append(
            f"BBOX_ONLY_AMBIGUOUS_KNOWN_CELLS:{len(ambiguous_known_cells)}"
        )
    if conflict_known_cells:
        classes.append(CLASS_INSUFFICIENT_COVERAGE)
        reasons.append(
            f"RECONCILED_EVIDENCE_CONFLICT_CELLS:{len(conflict_known_cells)}"
        )
    if unobserved_unknown:
        classes.append(CLASS_INSUFFICIENT_COVERAGE)
        reasons.append(
            f"SENSOR_OBSERVATION_GAP:{len(unobserved_unknown)}"
        )
    if evidence_untrusted:
        classes.append(CLASS_INSUFFICIENT_COVERAGE)
        reasons.append(f"CONNECTOR_EVIDENCE_{evidence_state}")
    if raw_classification == "INFEASIBLE_KNOWN_OBSTACLE" and evidence_untrusted:
        reasons.append("CONNECTOR_PHYSICAL_EVIDENCE_UNTRUSTED")

    if geometry_infeasible:
        classification = CLASS_GEOMETRY_INFEASIBLE
    elif physical_trusted:
        classification = CLASS_CONFIRMED_PHYSICAL_OBSTACLE
    elif evidence_untrusted:
        classification = CLASS_INSUFFICIENT_COVERAGE
    elif coverage_incomplete:
        classification = CLASS_INSUFFICIENT_COVERAGE
    elif boundary_pending:
        classification = CLASS_BOUNDARY_EVIDENCE_PENDING
    else:
        classification = CLASS_OBSERVED_CLEAR

    ordered_classes = tuple(dict.fromkeys(classes)) or (classification,)
    if outside_poses:
        coverage_status = COVERAGE_OUTSIDE
    elif unknown_poses or inputs is None:
        coverage_status = COVERAGE_PARTIAL
    else:
        coverage_status = COVERAGE_FULL

    segments: list[ConnectorSegmentAssessment] = []
    bounds = _segments_for_path(poses, segment_length_m=segment_length_m)
    station = 0.0
    station_at: list[float] = [0.0]
    for index in range(1, len(poses)):
        station += math.dist(poses[index - 1][:2], poses[index][:2])
        station_at.append(station)
    for segment_number, (start_index, end_index) in enumerate(bounds):
        segment_known = set()
        segment_unknown = set()
        segment_all_cells: set[str] = set()
        seg_known_poses = seg_unknown_poses = seg_outside_poses = 0
        for index in range(start_index, end_index + 1):
            segment_all_cells |= pose_all_ids[index]
            status = per_pose_status[index] if index < len(per_pose_status) else "UNKNOWN"
            if status == "KNOWN":
                seg_known_poses += 1
                segment_known |= pose_known_ids[index]
            elif status == "UNKNOWN":
                seg_unknown_poses += 1
                segment_unknown |= pose_unknown_ids[index]
            elif status == "OUTSIDE":
                seg_outside_poses += 1
        obstacle_ids = tuple(
            sorted(
                {
                    item.object_id
                    for item in physical_obstacles
                    if any(
                        start_index <= pose_index <= end_index
                        for pose_index in item.pose_indices
                    )
                }
            )
        )
        segment_boundaries = tuple(
            sorted(
                {
                    item.boundary_id
                    for item in boundary_records
                    if item.pending
                    and item.distance_to_path_m is not None
                    and item.distance_to_path_m <= half_width + 1.0
                }
            )
        )
        segment_class, segment_coverage, segment_reasons = _segment_classification(
            known_pose_count=seg_known_poses,
            unknown_pose_count=seg_unknown_poses,
            outside_pose_count=seg_outside_poses,
            boundary_pending=bool(segment_boundaries),
        )
        segments.append(
            ConnectorSegmentAssessment(
                segment_id=f"{candidate_id}:seg{segment_number:02d}",
                start_index=start_index,
                end_index=end_index,
                station_start_m=station_at[start_index],
                station_end_m=station_at[end_index],
                start_pose=poses[start_index],
                end_pose=poses[end_index],
                pose_count=max(0, end_index - start_index + 1),
                known_pose_count=seg_known_poses,
                unknown_pose_count=seg_unknown_poses,
                outside_pose_count=seg_outside_poses,
                known_cells=tuple(sorted(segment_known)),
                unknown_cells=tuple(sorted(segment_unknown)),
                obstacle_ids=obstacle_ids,
                boundary_ids=segment_boundaries,
                coverage_status=segment_coverage,
                classification=segment_class,
                reasons=segment_reasons,
                sensor_observed_cells=tuple(
                    sorted(
                        cell
                        for cell in segment_all_cells
                        if cell in context.sensor_observed_cells
                    )
                ),
                sensor_occluded_cells=tuple(
                    sorted(
                        cell
                        for cell in segment_all_cells
                        if cell in context.sensor_occluded_cells
                    )
                ),
            )
        )

    geometry_status = str(
        connector.get("endpoint_footprint_status")
        or ("INFEASIBLE" if geometry_infeasible else "NOT_EVALUATED")
    )
    all_pose_cells: set[str] = set()
    for item in pose_all_ids:
        all_pose_cells |= item
    sensor_observed = tuple(
        sorted(
            cell
            for cell in all_pose_cells
            if cell in context.sensor_observed_cells
        )
    )
    sensor_occluded = tuple(
        sorted(
            cell
            for cell in all_pose_cells
            if cell in context.sensor_occluded_cells
        )
    )
    unknown_on_path: set[str] = set()
    for item in pose_unknown_ids:
        unknown_on_path |= item
    unobserved_unknown = tuple(
        sorted(
            cell
            for cell in unknown_on_path
            if cell not in context.sensor_observed_cells
            and cell not in context.sensor_occluded_cells
        )
    )
    reconciliation_summary = {
        "reconciled_cell_count": len(reconciled),
        "physical_known_cell_count": len(physical_known_cells),
        "ambiguous_known_cells": sorted(ambiguous_known_cells),
        "conflict_known_cells": sorted(conflict_known_cells),
        "state_counts": {
            state: sum(
                1
                for record in reconciled.values()
                if str(record.get("state") or "") == state
            )
            for state in (
                "RAY_CONFIRMED_OBSTACLE",
                "BBOX_ONLY_AMBIGUOUS",
                "MEASURED_CLEAR",
                "UNKNOWN_PRESERVED",
                "EVIDENCE_CONFLICT",
            )
        },
    }
    sensor_coverage_summary = {
        "observed_cell_ids": list(sensor_observed),
        "occluded_cell_ids": list(sensor_occluded),
        "observed_cell_count": len(sensor_observed),
        "occluded_cell_count": len(sensor_occluded),
        "unobserved_unknown_cell_count": len(unobserved_unknown),
        "unobserved_unknown_cell_ids": list(unobserved_unknown),
        "viewpoint_ids": sorted(
            {
                str(view)
                for cell in sensor_observed
                for view in context.sensor_observed_cells.get(cell, ())
            }
        ),
        "rule": "real view projection + valid depth pixel + line-of-sight; no occupancy promotion",
    }
    return ConnectorAssessment(
        candidate_id=candidate_id,
        connector_id=str(
            connector.get("family_id") or connector.get("connector_id") or ""
        )
        or f"{candidate_id}:connector",
        scene_id=scene_id,
        target_identity=identity,
        classification=classification,
        classes=ordered_classes,
        reasons=tuple(dict.fromkeys(reasons)),
        coverage_status=coverage_status,
        pose_count=len(poses),
        known_pose_count=known_poses,
        unknown_pose_count=unknown_poses,
        outside_pose_count=outside_poses,
        known_cell_count=len(all_known_cells),
        unknown_cell_count=len(all_unknown_cells),
        physical_obstacles=tuple(physical_obstacles),
        boundary_evidence=boundary_records,
        pending_boundary_ids=pending_boundary_ids,
        geometry_status=geometry_status,
        hard_failures=hard_failures,
        max_required_steer_deg=(
            None
            if connector.get("max_required_steer_deg") is None
            else float(connector.get("max_required_steer_deg") )
        ),
        steering_limit_deg=(
            None
            if connector.get("steering_limit_deg") is None
            else float(connector.get("steering_limit_deg"))
        ),
        min_radius_m=(
            None
            if connector.get("min_radius_m") is None
            else float(connector.get("min_radius_m"))
        ),
        evidence_state=evidence_state,
        evidence=context.to_metadata(),
        segments=tuple(segments),
        path_sha256=path_hash,
        raw_classification=raw_classification,
        raw_rejection_reasons=raw_reasons,
        generation_round=generation_round,
        reconciliation=reconciliation_summary,
        sensor_coverage=sensor_coverage_summary,
    )


def _route_state(
    assessments: Sequence[ConnectorAssessment],
    *,
    selected_candidate_id: Optional[str],
) -> tuple[str, tuple[str, ...]]:
    if not assessments:
        return ROUTE_NO_CANDIDATES, ()
    counts: dict[str, int] = {}
    for item in assessments:
        counts[item.classification] = counts.get(item.classification, 0) + 1
    if selected_candidate_id is not None:
        selected = next(
            (
                item
                for item in assessments
                if item.candidate_id == selected_candidate_id
            ),
            None,
        )
        if selected is not None and selected.observed_clear:
            return ROUTE_OBSERVED_CLEAR, tuple(sorted(counts))
    # No selected candidate: a route whose connector evidence is observed
    # clear is still described as OBSERVED_CLEAR at the evidence layer; the
    # plan's own selection/execution gates are reported separately.
    if counts.get(ROUTE_OBSERVED_CLEAR) and selected_candidate_id is None:
        return ROUTE_OBSERVED_CLEAR, tuple(sorted(counts))
    for state in (
        ROUTE_CONFIRMED_PHYSICAL_OBSTACLE,
        ROUTE_INSUFFICIENT_COVERAGE,
        ROUTE_BOUNDARY_EVIDENCE_PENDING,
        ROUTE_GEOMETRY_INFEASIBLE,
    ):
        if counts.get(state):
            return state, tuple(sorted(counts))
    return ROUTE_GEOMETRY_INFEASIBLE, tuple(sorted(counts))


def _required_evidence(assessments: Sequence[ConnectorAssessment]) -> tuple[str, ...]:
    required: list[str] = []
    for item in assessments:
        classes = set(item.classes) | {item.classification}
        if CLASS_CONFIRMED_PHYSICAL_OBSTACLE in classes:
            required.append("alternative_connector_geometry")
        if CLASS_INSUFFICIENT_COVERAGE in classes:
            if item.outside_pose_count:
                required.append("extended_scene_coverage")
            if item.unknown_pose_count:
                required.append("new_occupancy_observation")
            if int(
                (item.sensor_coverage or {}).get(
                    "unobserved_unknown_cell_count", 0
                )
            ):
                required.append("new_sensor_observation")
            if item.evidence_state == EVIDENCE_SCENE_MISMATCH:
                required.append("scene_identity_matched_observation")
            elif item.evidence_state == EVIDENCE_STALE:
                required.append("fresh_observation")
        if CLASS_BOUNDARY_EVIDENCE_PENDING in classes:
            required.append("target_boundary_verification")
        if CLASS_GEOMETRY_INFEASIBLE in classes:
            required.append("connector_geometry_regeneration")
    return tuple(dict.fromkeys(required))


def assess_joint_plan(
    plan: Any,
    *,
    inputs: Optional[Any] = None,
    evidence: Optional[ConnectorEvidenceContext] = None,
    target_identity: Optional[Mapping[str, Any]] = None,
    generation_round: Optional[int] = None,
    segment_length_m: float = 1.5,
) -> JointPlanConnectorAssessment:
    """Assess every candidate in a joint plan with the same evidence."""

    scene_id = str(getattr(plan, "scene_id", "") or "")
    _nonblank(scene_id, "plan.scene_id")
    target = getattr(plan, "target_id", None)
    identity = dict(target_identity or {})
    if not identity and target is not None:
        identity = {"target_id": str(target)}
    candidates = tuple(getattr(plan, "candidates", ()) or ())
    if evidence is None:
        evidence = ConnectorEvidenceContext(
            scene_id=scene_id,
            source="joint plan (no external observation context)",
            observation_id=f"{scene_id}:plan",
        )
    assessments = tuple(
        assess_connector(
            candidate,
            scene_id=scene_id,
            target_identity=identity,
            inputs=inputs,
            evidence=evidence,
            generation_round=generation_round,
            segment_length_m=segment_length_m,
        )
        for candidate in candidates
    )
    selected = getattr(plan, "selected", None)
    selected_id = None if selected is None else str(selected.candidate_id)
    route_state, _ = _route_state(
        assessments, selected_candidate_id=selected_id
    )
    counts: dict[str, int] = {}
    all_class_counts: dict[str, int] = {}
    for item in assessments:
        counts[item.classification] = counts.get(item.classification, 0) + 1
        for cls in item.classes:
            all_class_counts[cls] = all_class_counts.get(cls, 0) + 1
    selected_assessment = next(
        (
            item
            for item in assessments
            if item.candidate_id == selected_id
        ),
        None,
    )
    return JointPlanConnectorAssessment(
        scene_id=scene_id,
        target_identity=identity,
        route_state=route_state,
        route_classes=tuple(sorted(all_class_counts)),
        classification_counts=dict(sorted(counts.items())),
        all_class_counts=dict(sorted(all_class_counts.items())),
        candidates=assessments,
        selected_candidate_id=selected_id,
        selected_observed_clear=bool(
            selected_assessment is not None
            and selected_assessment.observed_clear
        ),
        required_evidence=_required_evidence(assessments),
        evidence_state=(
            assessments[0].evidence_state if assessments else EVIDENCE_UNKNOWN
        ),
    )