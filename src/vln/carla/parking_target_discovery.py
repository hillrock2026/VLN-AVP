"""Scene-derived parking target discovery with separated validity dimensions.

This module composes existing production evidence producers instead of
introducing a second scene interpretation:

* :class:`~vln.carla.scene_geometry.SceneGeometryModel` generates geometric
  parking candidates from the real scene snapshot;
* :func:`~vln.carla.scene_geometry.validate_candidate_supports` and
  :func:`~vln.carla.live_bay_geometry.convert_live_boundaries` revalidate the
  measured boundary objects;
* :class:`~vln.carla.runtime_occupancy.RuntimeOccupancySnapshot` supplies
  ray-cast occupancy and :func:`~vln.carla.runtime_occupancy.occupancy_for_footprint`
  classifies one target footprint.

The added value is the separated decision record. Semantic, geometric,
occupancy and evidence validity are independent, and route feasibility is
explicitly ``NOT_EVALUATED`` so that an unreachable target is never deleted:

* ``UNKNOWN`` occupancy is never ``CLEAR`` and ``OUTSIDE`` coverage is never
  free space;
* stale or scene-mismatched evidence never supports a clear claim;
* a physically large rectangle is not a parking target without measured
  parking-marking / low-fixture semantics;
* a valid target stays in the inventory even when its route is unknown.

Nothing here imports CARLA, moves a vehicle, or creates a Kernel session.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.live_bay_geometry import convert_live_boundaries
from vln.carla.parking_geometry import Footprint
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.runtime_occupancy import (
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_OUTSIDE,
    RuntimeOccupancySnapshot,
    occupancy_for_footprint,
)
from vln.carla.scene_geometry import (
    CANDIDATE_DISCOVERED,
    CANDIDATE_PARTIAL,
    CANDIDATE_REJECTED,
    CLASS_LOW_FIXTURE,
    CLASS_SURFACE_MARKING,
    ParkingCandidate,
    SceneGeometryModel,
    normalize_candidate_orientation,
    validate_candidate_supports,
)
from vln.carla.scene_identity import map_identity_token
from vln.carla.target_entry_geometry import BOUNDARY_COLLISION, BOUNDARY_PAINTED

__all__ = [
    "PARKING_TARGET_DISCOVERY_SCHEMA",
    "TARGET_IDENTITY_PREFIX",
    "SEMANTIC_VALID",
    "SEMANTIC_INSUFFICIENT",
    "SEMANTIC_UNKNOWN",
    "GEOMETRY_VALID",
    "GEOMETRY_INVALID",
    "GEOMETRY_UNKNOWN",
    "OCCUPANCY_CLEAR_AT_TESTED_QUERY",
    "OCCUPANCY_OCCUPIED",
    "OCCUPANCY_UNKNOWN",
    "OCCUPANCY_OUTSIDE_COVERAGE",
    "EVIDENCE_VALID",
    "EVIDENCE_INVALID",
    "EVIDENCE_UNKNOWN",
    "ROUTE_NOT_EVALUATED",
    "TARGET_VALID",
    "TARGET_UNKNOWN",
    "TARGET_INVALID",
    "TargetSceneIdentity",
    "ParkingTargetRecord",
    "ParkingTargetInventory",
    "discover_parking_targets",
    "scene_identity_for_model",
    "target_identity_key",
]

PARKING_TARGET_DISCOVERY_SCHEMA = "vln.carla.parking_target_discovery.v1"
TARGET_RECORD_SCHEMA = "vln.carla.parking_target_record.v1"
TARGET_IDENTITY_PREFIX = "target"
DISCOVERY_SCENE_PREFIX = "discovery"

SEMANTIC_VALID = "VALID"
SEMANTIC_INSUFFICIENT = "INSUFFICIENT_PARKING_SEMANTICS"
SEMANTIC_UNKNOWN = "UNKNOWN"

GEOMETRY_VALID = "VALID"
GEOMETRY_INVALID = "INVALID"
GEOMETRY_UNKNOWN = "UNKNOWN"

OCCUPANCY_CLEAR_AT_TESTED_QUERY = "CLEAR_AT_TESTED_QUERY"
OCCUPANCY_OCCUPIED = "OCCUPIED"
OCCUPANCY_UNKNOWN = "UNKNOWN"
OCCUPANCY_OUTSIDE_COVERAGE = "OUTSIDE_COVERAGE"

EVIDENCE_VALID = "VALID"
EVIDENCE_INVALID = "INVALID"
EVIDENCE_UNKNOWN = "UNKNOWN"

ROUTE_NOT_EVALUATED = "NOT_EVALUATED"

TARGET_VALID = "VALID"
TARGET_UNKNOWN = "UNKNOWN"
TARGET_INVALID = "INVALID"

_SEMANTIC_STATUSES = frozenset(
    {SEMANTIC_VALID, SEMANTIC_INSUFFICIENT, SEMANTIC_UNKNOWN}
)
_GEOMETRY_STATUSES = frozenset({GEOMETRY_VALID, GEOMETRY_INVALID, GEOMETRY_UNKNOWN})
_OCCUPANCY_STATUSES = frozenset(
    {
        OCCUPANCY_CLEAR_AT_TESTED_QUERY,
        OCCUPANCY_OCCUPIED,
        OCCUPANCY_UNKNOWN,
        OCCUPANCY_OUTSIDE_COVERAGE,
    }
)
_EVIDENCE_STATUSES = frozenset({EVIDENCE_VALID, EVIDENCE_INVALID, EVIDENCE_UNKNOWN})
_TARGET_STATUSES = frozenset({TARGET_VALID, TARGET_UNKNOWN, TARGET_INVALID})

_PARKING_SEMANTIC_KINDS = frozenset({"SURFACE_MARKING", "LOW_FIXTURE"})
_PHYSICAL_KINDS = frozenset({"PHYSICAL_STRUCTURE"})
_ROUND = 6


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _parse_timestamp(value: object, name: str) -> Optional[datetime]:
    if value is None:
        return None
    text = str(value).strip()
    if not text:
        return None
    try:
        parsed = datetime.fromisoformat(text.replace("Z", "+00:00"))
    except ValueError:
        raise ValueError(f"{name} is not an ISO-8601 timestamp: {text!r}")
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed


def _wrap_deg(value: float) -> float:
    return math.remainder(value, 360.0)


def _polygon_aabb(polygon: Sequence[Sequence[float]]) -> tuple[float, float, float, float]:
    xs = [float(point[0]) for point in polygon]
    ys = [float(point[1]) for point in polygon]
    return (min(xs), max(xs), min(ys), max(ys))


def _aabb_iou(
    first: Sequence[Sequence[float]], second: Sequence[Sequence[float]]
) -> float:
    ax0, ax1, ay0, ay1 = _polygon_aabb(first)
    bx0, bx1, by0, by1 = _polygon_aabb(second)
    ix0, ix1 = max(ax0, bx0), min(ax1, bx1)
    iy0, iy1 = max(ay0, by0), min(ay1, by1)
    if ix1 <= ix0 or iy1 <= iy0:
        return 0.0
    intersection = (ix1 - ix0) * (iy1 - iy0)
    union = (
        (ax1 - ax0) * (ay1 - ay0)
        + (bx1 - bx0) * (by1 - by0)
        - intersection
    )
    return intersection / union if union > 0.0 else 0.0


@dataclass(frozen=True)
class TargetSceneIdentity:
    """Stable identity of the scene evidence being interpreted."""

    map_name: str
    map_token: str
    snapshot_id: str
    scene_id: str
    frame: Optional[int]
    timestamp_utc: str

    def __post_init__(self) -> None:
        _nonblank(self.map_name, "map_name")
        _nonblank(self.map_token, "map_token")
        _nonblank(self.snapshot_id, "snapshot_id")
        _nonblank(self.scene_id, "scene_id")
        if self.frame is not None and (type(self.frame) is not int or self.frame < 0):
            raise ValueError("frame must be a non-negative int or None")
        if _parse_timestamp(self.timestamp_utc, "timestamp_utc") is None:
            raise ValueError("timestamp_utc must be a timestamp")

    def to_metadata(self) -> dict:
        return {
            "map_name": self.map_name,
            "map_token": self.map_token,
            "snapshot_id": self.snapshot_id,
            "scene_id": self.scene_id,
            "frame": self.frame,
            "timestamp_utc": self.timestamp_utc,
        }


def scene_identity_for_model(model: SceneGeometryModel) -> TargetSceneIdentity:
    """Derive the discovery scene identity from the measured scene model."""

    if not isinstance(model, SceneGeometryModel):
        raise TypeError("model must be a SceneGeometryModel")
    map_name = model.world_identity.get("map_name")
    if type(map_name) is not str or not map_name.strip():
        raise ValueError("the scene model has no map_name; identity fails closed")
    token = map_identity_token(map_name)
    frame = model.world_identity.get("frame_end")
    frame_value = int(frame) if type(frame) is int and frame >= 0 else None
    scene_id = f"{DISCOVERY_SCENE_PREFIX}:{token}:{model.snapshot_id}"
    return TargetSceneIdentity(
        map_name=map_name,
        map_token=token,
        snapshot_id=model.snapshot_id,
        scene_id=scene_id,
        frame=frame_value,
        timestamp_utc=model.timestamp_utc,
    )


def target_identity_key(model: SceneGeometryModel, candidate: ParkingCandidate) -> str:
    """Stable identity from the map and the deterministic geometric candidate.

    The measured object ids are deliberately excluded: they may be
    re-instantiated between captures while the target occupies the same
    measured space. The candidate id already encodes level, quantized centre,
    heading and envelope.
    """

    if not isinstance(model, SceneGeometryModel):
        raise TypeError("model must be a SceneGeometryModel")
    if not isinstance(candidate, ParkingCandidate):
        raise TypeError("candidate must be a ParkingCandidate")
    map_name = str(model.world_identity.get("map_name") or "")
    if not map_name:
        raise ValueError("identity requires a measured map name")
    payload = json.dumps(
        {"map": map_name, "candidate_id": candidate.candidate_id},
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return f"{TARGET_IDENTITY_PREFIX}:" + hashlib.sha256(payload).hexdigest()[:24]


@dataclass(frozen=True)
class ParkingTargetRecord:
    """One discovered target with every validity dimension kept separate."""

    target_id: str
    source_candidate_id: str
    level_id: str
    scene: Mapping[str, Any]
    geometry: Mapping[str, Any]
    semantic: Mapping[str, Any]
    occupancy: Mapping[str, Any]
    boundary: Mapping[str, Any]
    observation_coverage: Mapping[str, Any]
    evidence: Mapping[str, Any]
    semantic_status: str
    geometric_status: str
    evidence_status: str
    route_feasibility: str
    target_status: str
    rejection_reasons: tuple[str, ...]
    duplicate_of: Optional[str] = None
    score: float = 0.0

    def __post_init__(self) -> None:
        _nonblank(self.target_id, "target_id")
        _nonblank(self.source_candidate_id, "source_candidate_id")
        _nonblank(self.level_id, "level_id")
        if self.semantic_status not in _SEMANTIC_STATUSES:
            raise ValueError("unknown semantic status")
        if self.geometric_status not in _GEOMETRY_STATUSES:
            raise ValueError("unknown geometric status")
        if self.evidence_status not in _EVIDENCE_STATUSES:
            raise ValueError("unknown evidence status")
        if self.route_feasibility != ROUTE_NOT_EVALUATED:
            raise ValueError("route feasibility is not evaluated in discovery")
        if self.target_status not in _TARGET_STATUSES:
            raise ValueError("unknown target status")
        _finite(self.score, "score")
        if self.duplicate_of is not None:
            _nonblank(self.duplicate_of, "duplicate_of")

    @property
    def occupancy_status(self) -> str:
        return str(self.occupancy.get("status"))

    def to_metadata(self) -> dict:
        return {
            "schema": TARGET_RECORD_SCHEMA,
            "target_id": self.target_id,
            "source_candidate_id": self.source_candidate_id,
            "level_id": self.level_id,
            "scene": dict(self.scene),
            "geometry": dict(self.geometry),
            "semantic": dict(self.semantic),
            "occupancy": dict(self.occupancy),
            "boundary": dict(self.boundary),
            "observation_coverage": dict(self.observation_coverage),
            "evidence": dict(self.evidence),
            "semantic_status": self.semantic_status,
            "geometric_status": self.geometric_status,
            "occupancy_status": self.occupancy_status,
            "evidence_status": self.evidence_status,
            "route_feasibility": self.route_feasibility,
            "target_status": self.target_status,
            "rejection_reasons": list(self.rejection_reasons),
            "duplicate_of": self.duplicate_of,
            "score": round(self.score, _ROUND),
            "semantic_note": (
                "target validity is independent of occupancy and route "
                "feasibility; UNKNOWN is never promoted to CLEAR"
            ),
        }


@dataclass(frozen=True)
class ParkingTargetInventory:
    """All discovered targets for one scene interpretation."""

    schema_version: str
    scene: TargetSceneIdentity
    footprint: Mapping[str, Any]
    records: tuple[ParkingTargetRecord, ...]
    summary: Mapping[str, Any]
    provenance: Mapping[str, Any]
    limitations: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.schema_version != PARKING_TARGET_DISCOVERY_SCHEMA:
            raise ValueError("unexpected target discovery schema")
        if not isinstance(self.scene, TargetSceneIdentity):
            raise TypeError("scene must be a TargetSceneIdentity")
        ids = [item.target_id for item in self.records]
        if len(ids) != len(set(ids)):
            raise ValueError("target ids must be unique in one inventory")

    @property
    def valid_targets(self) -> tuple[ParkingTargetRecord, ...]:
        return tuple(item for item in self.records if item.target_status == TARGET_VALID)

    def by_id(self, target_id: str) -> ParkingTargetRecord:
        for item in self.records:
            if item.target_id == target_id:
                return item
        raise KeyError(target_id)

    def save(self, path: str | Path) -> Path:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return target

    def to_metadata(self) -> dict:
        return {
            "schema": self.schema_version,
            "scene": self.scene.to_metadata(),
            "footprint": dict(self.footprint),
            "target_count": len(self.records),
            "valid_target_ids": [item.target_id for item in self.valid_targets],
            "summary": dict(self.summary),
            "records": [item.to_metadata() for item in self.records],
            "provenance": dict(self.provenance),
            "limitations": list(self.limitations),
        }


def _support_semantics(
    candidate: ParkingCandidate,
    validation: Any,
) -> dict:
    supports = tuple(validation.supports)
    validated = [
        item
        for item in supports
        if item.validation == "VALID" and item.support_kind != "OPEN"
    ]
    marking_sides = [
        item for item in validated if item.support_kind in _PARKING_SEMANTIC_KINDS
    ]
    physical_sides = [
        item for item in validated if item.support_kind in _PHYSICAL_KINDS
    ]
    open_side = candidate.open_side
    parking_sides_outside_opening = [
        item for item in marking_sides if item.side != open_side
    ]
    rejected_sides = [
        item for item in supports if item.validation in ("REJECTED", "OPEN")
    ]
    if not validation.validated:
        status = SEMANTIC_UNKNOWN
        reasons = tuple(validation.reasons) or ("support_validation_unavailable",)
    elif not parking_sides_outside_opening:
        status = SEMANTIC_INSUFFICIENT
        reasons = ("no_measured_parking_marking_or_low_fixture_support",)
    else:
        status = SEMANTIC_VALID
        reasons = ()
    return {
        "status": status,
        "parking_marking_sides": [item.side for item in marking_sides],
        "parking_semantic_kinds": sorted(
            {item.support_kind for item in marking_sides}
        ),
        "physical_boundary_sides": [item.side for item in physical_sides],
        "open_side": open_side,
        "validated_side_count": len(validated),
        "rejected_sides": [item.side for item in rejected_sides],
        "supports": [item.to_metadata() for item in supports],
        "reasons": list(reasons),
    }


def _geometric_assessment(
    candidate: ParkingCandidate, validation: Any
) -> tuple[str, tuple[str, ...], dict]:
    reasons: list[str] = []
    details = {
        "candidate_status": candidate.status,
        "length_m": round(candidate.length_m, _ROUND),
        "width_m": round(candidate.width_m, _ROUND),
        "polygon_point_count": len(candidate.polygon_xy_m),
        "support_validation": validation.validated,
    }
    if candidate.status == CANDIDATE_REJECTED:
        return (
            GEOMETRY_INVALID,
            tuple(f"GEOMETRIC_REJECTED:{item}" for item in candidate.rejection_reasons)
            or ("GEOMETRIC_REJECTED",),
            details,
        )
    if candidate.status not in (CANDIDATE_DISCOVERED, CANDIDATE_PARTIAL):
        return (
            GEOMETRY_UNKNOWN,
            tuple(candidate.rejection_reasons) or ("CANDIDATE_STATUS_UNKNOWN",),
            details,
        )
    if len(candidate.polygon_xy_m) != 4:
        return GEOMETRY_INVALID, ("CANDIDATE_POLYGON_NOT_A_QUAD",), details
    if candidate.length_m <= 0.0 or candidate.width_m <= 0.0:
        return GEOMETRY_INVALID, ("CANDIDATE_ENVELOPE_DEGENERATE",), details
    if not validation.validated:
        return (
            GEOMETRY_UNKNOWN,
            tuple(f"SUPPORT_VALIDATION_UNAVAILABLE:{item}" for item in validation.reasons)
            or ("SUPPORT_VALIDATION_UNAVAILABLE",),
            details,
        )
    validated_sides = [
        item
        for item in validation.supports
        if item.validation == "VALID" and item.support_kind != "OPEN"
    ]
    if candidate.open_side is None:
        reasons.append("NO_OPEN_APPROACH_SIDE")
    if len(validated_sides) < 2:
        reasons.append(f"INSUFFICIENT_VALIDATED_BOUNDARY_SIDES:{len(validated_sides)}")
    if candidate.status == CANDIDATE_PARTIAL:
        reasons.extend(f"PARTIAL_GEOMETRY:{item}" for item in candidate.uncertainty)
        return GEOMETRY_UNKNOWN, tuple(dict.fromkeys(reasons)), details
    if reasons:
        return GEOMETRY_INVALID, tuple(dict.fromkeys(reasons)), details
    details["validated_side_count"] = len(validated_sides)
    return GEOMETRY_VALID, (), details


def _evidence_assessment(
    *,
    model: SceneGeometryModel,
    candidate: ParkingCandidate,
    identity: TargetSceneIdentity,
    occupancy: Optional[RuntimeOccupancySnapshot],
    now_utc: Optional[str],
    max_evidence_age_s: Optional[float],
    max_capture_skew_s: float,
) -> tuple[str, tuple[str, ...], dict]:
    reasons: list[str] = []
    details: dict[str, Any] = {
        "source_snapshot_id": candidate.source_snapshot_id,
        "scene_snapshot_id": identity.snapshot_id,
        "scene_id": identity.scene_id,
        "map_name": identity.map_name,
    }
    if candidate.source_snapshot_id != identity.snapshot_id:
        reasons.append("CANDIDATE_SNAPSHOT_IDENTITY_MISMATCH")
    objects = {item.geometry_id for item in model.objects}
    boundary_ids = tuple(candidate.boundary_object_ids)
    details["boundary_object_count"] = len(boundary_ids)
    missing = [item for item in boundary_ids if item not in objects]
    if not boundary_ids:
        reasons.append("NO_MEASURED_BOUNDARY_OBJECTS")
    if missing:
        reasons.append("BOUNDARY_OBJECT_MISSING:" + ",".join(sorted(missing)))

    snapshot_time = _parse_timestamp(identity.timestamp_utc, "scene timestamp")
    occupancy_age_s: Optional[float] = None
    if occupancy is not None:
        details["occupancy_scene_id"] = occupancy.scene_id
        details["occupancy_captured_at_utc"] = occupancy.captured_at_utc
        if occupancy.scene_id != identity.scene_id:
            reasons.append("SCENE_IDENTITY_MISMATCH")
        occupancy_time = _parse_timestamp(
            occupancy.captured_at_utc, "occupancy timestamp"
        )
        if snapshot_time is not None and occupancy_time is not None:
            skew = abs((occupancy_time - snapshot_time).total_seconds())
            occupancy_age_s = skew
            details["capture_skew_s"] = round(skew, 3)
            if skew > max_capture_skew_s:
                reasons.append(
                    f"STALE_EVIDENCE:capture_skew_s={skew:.3f}>{max_capture_skew_s:.3f}"
                )
    else:
        details["occupancy_scene_id"] = None
        details["occupancy_captured_at_utc"] = None
        details["capture_skew_s"] = None
        details["occupancy_note"] = "no runtime occupancy capture supplied"

    age_s: Optional[float] = None
    if now_utc is not None and snapshot_time is not None:
        now = _parse_timestamp(now_utc, "now_utc")
        if now is None:
            raise ValueError("now_utc must be a timestamp")
        age_s = max(0.0, (now - snapshot_time).total_seconds())
        details["age_s"] = round(age_s, 3)
        if max_evidence_age_s is not None and age_s > max_evidence_age_s:
            reasons.append(
                f"STALE_EVIDENCE:age_s={age_s:.3f}>{max_evidence_age_s:.3f}"
            )
    details["scene_age_s"] = None if age_s is None else round(age_s, 3)

    if reasons:
        status = EVIDENCE_INVALID
    else:
        status = EVIDENCE_VALID
    return status, tuple(dict.fromkeys(reasons)), details


def _boundary_assessment(
    model: SceneGeometryModel, candidate: ParkingCandidate
) -> dict:
    try:
        converted = convert_live_boundaries(model, candidate)
    except (TypeError, ValueError) as error:
        # A single degenerate measured segment must not abort discovery; the
        # candidate keeps its record and fails closed on boundary evidence.
        return {
            "kinds": [],
            "kind_counts": {},
            "source_object_ids": [],
            "boundary_count": 0,
            "wheel_stop_count": 0,
            "unresolved": [],
            "painted_or_collision_count": 0,
            "conversion_error": f"{type(error).__name__}:{error}",
        }
    kinds = sorted({segment.kind for segment in converted.boundaries})
    return {
        "kinds": kinds,
        "kind_counts": {
            kind: sum(1 for item in converted.boundaries if item.kind == kind)
            for kind in kinds
        },
        "source_object_ids": list(converted.source_object_ids),
        "boundary_count": len(converted.boundaries),
        "wheel_stop_count": len(converted.wheel_stops),
        "unresolved": list(converted.unresolved),
        "painted_or_collision_count": sum(
            1
            for item in converted.boundaries
            if item.kind in (BOUNDARY_PAINTED, BOUNDARY_COLLISION)
        ),
    }


def _occupancy_assessment(
    *,
    candidate: ParkingCandidate,
    occupancy: Optional[RuntimeOccupancySnapshot],
    footprint: Footprint,
    evidence_status: str,
    evidence_reasons: Sequence[str],
) -> tuple[str, dict]:
    details: dict[str, Any] = {
        "capture_scene_id": (
            None if occupancy is None else occupancy.scene_id
        ),
        "coverage_bounds_m": (
            None
            if occupancy is None
            else [round(value, _ROUND) for value in occupancy.coverage_bounds]
        ),
        "view_ids": (
            [] if occupancy is None else [view.observation_id for view in occupancy.views]
        ),
        "known_cells": [],
        "unknown_cells": [],
        "outside_coverage": None,
        "tested_cell_count": 0,
        "unknown_cell_count": 0,
        "tested_fraction": None,
    }
    if occupancy is None:
        details["reason"] = "NO_OCCUPANCY_EVIDENCE"
        return OCCUPANCY_UNKNOWN, details
    if evidence_status == EVIDENCE_INVALID:
        details["reason"] = "UNSUPPORTED_EVIDENCE:" + ",".join(evidence_reasons)
        return OCCUPANCY_UNKNOWN, details
    raw_status, raw = occupancy_for_footprint(
        occupancy,
        footprint,
        candidate.center_world_m[0],
        candidate.center_world_m[1],
        math.radians(candidate.heading_deg),
    )
    known = list(raw.get("known_cells") or ())
    unknown = list(raw.get("unknown_cells") or ())
    tested_count = int(raw.get("tested_cell_count", len(known) + len(unknown)))
    unknown_count = int(raw.get("unknown_cell_count", len(unknown)))
    details["known_cells"] = known
    details["unknown_cells"] = unknown
    details["outside_coverage"] = bool(raw.get("outside_coverage"))
    details["no_tested_cells"] = bool(raw.get("no_tested_cells"))
    details["tested_cell_count"] = tested_count
    details["clear_cell_count"] = int(raw.get("clear_cell_count", 0))
    details["obstacle_cell_count"] = int(raw.get("obstacle_cell_count", 0))
    details["unknown_cell_count"] = unknown_count
    details["tested_fraction"] = (
        None
        if tested_count == 0
        else round((tested_count - unknown_count) / tested_count, _ROUND)
    )
    if raw_status == SLOT_OCCUPANCY_CLEAR:
        return OCCUPANCY_CLEAR_AT_TESTED_QUERY, details
    if raw_status == "OCCUPIED":
        return OCCUPANCY_OCCUPIED, details
    if raw_status == SLOT_OCCUPANCY_OUTSIDE:
        return OCCUPANCY_OUTSIDE_COVERAGE, details
    return OCCUPANCY_UNKNOWN, details


def _target_status(
    semantic: str, geometric: str, evidence: str
) -> tuple[str, tuple[str, ...]]:
    reasons: list[str] = []
    if semantic == SEMANTIC_INSUFFICIENT:
        reasons.append("INSUFFICIENT_PARKING_SEMANTICS")
    if geometric == GEOMETRY_INVALID:
        reasons.append("GEOMETRIC_INVALID")
    if evidence == EVIDENCE_INVALID:
        reasons.append("EVIDENCE_INVALID")
    if reasons:
        return TARGET_INVALID, tuple(reasons)
    unknown = (
        semantic == SEMANTIC_UNKNOWN
        or geometric == GEOMETRY_UNKNOWN
        or evidence == EVIDENCE_UNKNOWN
    )
    if unknown:
        return TARGET_UNKNOWN, ("VALIDITY_UNKNOWN",)
    return TARGET_VALID, ()


def _rank(record: ParkingTargetRecord) -> tuple:
    target_rank = {TARGET_VALID: 0, TARGET_UNKNOWN: 1, TARGET_INVALID: 2}[
        record.target_status
    ]
    occupancy_rank = {
        OCCUPANCY_CLEAR_AT_TESTED_QUERY: 0,
        OCCUPANCY_UNKNOWN: 1,
        OCCUPANCY_OCCUPIED: 2,
        OCCUPANCY_OUTSIDE_COVERAGE: 3,
    }[record.occupancy_status]
    marking_count = len(record.semantic.get("parking_marking_sides") or ())
    return (target_rank, occupancy_rank, -marking_count, -record.score, record.target_id)


def _suppress_duplicates(
    records: Sequence[ParkingTargetRecord],
    *,
    iou_threshold: float,
    heading_threshold_deg: float,
) -> tuple[ParkingTargetRecord, ...]:
    ordered = sorted(records, key=_rank)
    kept: list[ParkingTargetRecord] = []
    result: list[ParkingTargetRecord] = []
    for record in ordered:
        duplicate_of = None
        polygon = record.geometry.get("polygon_xy_m") or ()
        heading = float(record.geometry.get("heading_deg") or 0.0)
        for other in kept:
            if other.level_id != record.level_id:
                continue
            if other.target_id == record.target_id:
                duplicate_of = other.target_id
                break
            other_polygon = other.geometry.get("polygon_xy_m") or ()
            if len(polygon) < 3 or len(other_polygon) < 3:
                continue
            heading_delta = abs(
                _wrap_deg(heading - float(other.geometry.get("heading_deg") or 0.0))
            )
            if (
                heading_delta <= heading_threshold_deg
                and _aabb_iou(polygon, other_polygon) > iou_threshold
            ):
                duplicate_of = other.target_id
                break
        if duplicate_of is not None:
            record = replace(
                record,
                duplicate_of=duplicate_of,
                rejection_reasons=record.rejection_reasons
                + (f"DUPLICATE_SUPPRESSED:{duplicate_of}",),
            )
            result.append(record)
            continue
        kept.append(record)
        result.append(record)
    return tuple(result)


def _summary(records: Sequence[ParkingTargetRecord]) -> dict:
    def counts(attribute: str) -> dict:
        values: dict[str, int] = {}
        for record in records:
            value = getattr(record, attribute)
            values[value] = values.get(value, 0) + 1
        return dict(sorted(values.items()))

    rejection_counts: dict[str, int] = {}
    for record in records:
        for reason in record.rejection_reasons:
            key = reason.split(":", 1)[0]
            rejection_counts[key] = rejection_counts.get(key, 0) + 1
    return {
        "target_count": len(records),
        "kept_target_count": sum(1 for item in records if item.duplicate_of is None),
        "duplicate_count": sum(1 for item in records if item.duplicate_of is not None),
        "target_status_counts": counts("target_status"),
        "semantic_status_counts": counts("semantic_status"),
        "geometric_status_counts": counts("geometric_status"),
        "occupancy_status_counts": counts("occupancy_status"),
        "evidence_status_counts": counts("evidence_status"),
        "route_feasibility_counts": counts("route_feasibility"),
        "rejection_reason_counts": dict(sorted(rejection_counts.items())),
        "valid_target_ids": [
            item.target_id for item in records if item.target_status == TARGET_VALID
        ],
        "clear_target_ids": [
            item.target_id
            for item in records
            if item.occupancy_status == OCCUPANCY_CLEAR_AT_TESTED_QUERY
        ],
    }


def discover_parking_targets(
    model: SceneGeometryModel,
    *,
    occupancy: Optional[RuntimeOccupancySnapshot] = None,
    footprint: Footprint = PARKING_FOOTPRINT,
    now_utc: Optional[str] = None,
    max_evidence_age_s: Optional[float] = None,
    max_capture_skew_s: float = 300.0,
    max_records: int = 512,
    dedupe_iou: float = 0.6,
    dedupe_heading_deg: float = 20.0,
) -> ParkingTargetInventory:
    """Discover parking targets from one measured scene model.

    Every geometric candidate is retained as a record, including rejected and
    duplicate candidates. ``route_feasibility`` is always ``NOT_EVALUATED``;
    nothing here removes a valid target because it is unreachable.
    """

    if not isinstance(model, SceneGeometryModel):
        raise TypeError("model must be a SceneGeometryModel")
    if occupancy is not None and not isinstance(occupancy, RuntimeOccupancySnapshot):
        raise TypeError("occupancy must be a RuntimeOccupancySnapshot or None")
    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    if type(max_records) is not int or max_records < 1:
        raise ValueError("max_records must be a positive int")
    if not (0.0 <= dedupe_iou <= 1.0):
        raise ValueError("dedupe_iou must be within [0, 1]")
    if dedupe_heading_deg < 0.0:
        raise ValueError("dedupe_heading_deg must be non-negative")
    if max_capture_skew_s < 0.0:
        raise ValueError("max_capture_skew_s must be non-negative")
    if max_evidence_age_s is not None and max_evidence_age_s < 0.0:
        raise ValueError("max_evidence_age_s must be non-negative")

    identity = scene_identity_for_model(model)
    records: list[ParkingTargetRecord] = []
    for candidate in model.candidates[:max_records]:
        validation = validate_candidate_supports(model, candidate)
        semantic = _support_semantics(candidate, validation)
        geometric_status, geometric_reasons, geometric_details = (
            _geometric_assessment(candidate, validation)
        )
        evidence_status, evidence_reasons, evidence_details = _evidence_assessment(
            model=model,
            candidate=candidate,
            identity=identity,
            occupancy=occupancy,
            now_utc=now_utc,
            max_evidence_age_s=max_evidence_age_s,
            max_capture_skew_s=max_capture_skew_s,
        )
        bounding = _boundary_assessment(model, candidate)
        occupancy_status, occupancy_details = _occupancy_assessment(
            candidate=candidate,
            occupancy=occupancy,
            footprint=footprint,
            evidence_status=evidence_status,
            evidence_reasons=evidence_reasons,
        )
        target_status, target_reasons = _target_status(
            semantic["status"], geometric_status, evidence_status
        )
        if (
            bounding["painted_or_collision_count"] < 2
            and target_status == TARGET_VALID
        ):
            target_status = TARGET_UNKNOWN
            target_reasons = target_reasons + (
                "INSUFFICIENT_PAINTED_OR_COLLISION_BOUNDARIES",
            )
        if bounding.get("conversion_error"):
            if target_status == TARGET_VALID:
                target_status = TARGET_UNKNOWN
            target_reasons = target_reasons + (
                f"BOUNDARY_CONVERSION_FAILED:{bounding['conversion_error']}",
            )
        orientation = normalize_candidate_orientation(candidate)
        reasons = tuple(
            dict.fromkeys(
                (
                    *semantic["reasons"],
                    *geometric_reasons,
                    *evidence_reasons,
                    *target_reasons,
                    *(f"BOUNDARY_UNRESOLVED:{item}" for item in bounding["unresolved"]),
                )
            )
        )
        records.append(
            ParkingTargetRecord(
                target_id=target_identity_key(model, candidate),
                source_candidate_id=candidate.candidate_id,
                level_id=candidate.level_id,
                scene=identity.to_metadata(),
                geometry={
                    "center_world_m": [
                        round(value, _ROUND) for value in candidate.center_world_m
                    ],
                    "center_xy_m": [
                        round(candidate.center_world_m[0], _ROUND),
                        round(candidate.center_world_m[1], _ROUND),
                    ],
                    "heading_deg": round(candidate.heading_deg, _ROUND),
                    "length_m": round(candidate.length_m, _ROUND),
                    "width_m": round(candidate.width_m, _ROUND),
                    "polygon_xy_m": [
                        [round(point[0], _ROUND), round(point[1], _ROUND)]
                        for point in candidate.polygon_xy_m
                    ],
                    "open_side": candidate.open_side,
                    "approach_depth_m": round(candidate.approach_depth_m, _ROUND),
                    "approach_status": (
                        None if candidate.approach is None else candidate.approach.status
                    ),
                    "entry_axis_supported": orientation.supported,
                    "entry_axis_note": orientation.reason,
                    **geometric_details,
                },
                semantic=semantic,
                occupancy={
                    "status": occupancy_status,
                    **occupancy_details,
                },
                boundary=bounding,
                observation_coverage={
                    "coverage_bounds_m": occupancy_details.get("coverage_bounds_m"),
                    "tested_cell_count": occupancy_details.get("tested_cell_count"),
                    "unknown_cell_count": occupancy_details.get("unknown_cell_count"),
                    "tested_fraction": occupancy_details.get("tested_fraction"),
                    "outside_coverage": occupancy_details.get("outside_coverage"),
                    "view_ids": occupancy_details.get("view_ids"),
                    "target_footprint_cells": (
                        int(occupancy_details.get("tested_cell_count") or 0)
                        + int(occupancy_details.get("unknown_cell_count") or 0)
                    ),
                },
                evidence={
                    **evidence_details,
                    "model_id": model.model_id,
                    "candidate_score": round(candidate.score, _ROUND),
                    "candidate_uncertainty": list(candidate.uncertainty),
                    "candidate_rejection_reasons": list(candidate.rejection_reasons),
                },
                semantic_status=semantic["status"],
                geometric_status=geometric_status,
                evidence_status=evidence_status,
                route_feasibility=ROUTE_NOT_EVALUATED,
                target_status=target_status,
                rejection_reasons=reasons,
                score=candidate.score,
            )
        )

    deduped = _suppress_duplicates(
        records,
        iou_threshold=dedupe_iou,
        heading_threshold_deg=dedupe_heading_deg,
    )
    summary = _summary(deduped)
    provenance = {
        "source": "vln.carla.parking_target_discovery",
        "scene_identity": identity.to_metadata(),
        "occupancy_scene_id": None if occupancy is None else occupancy.scene_id,
        "occupancy_captured_at_utc": (
            None if occupancy is None else occupancy.captured_at_utc
        ),
        "occupancy_status_counts": None if occupancy is None else occupancy.counts(),
        "model_status": model.model_status,
        "candidate_count": len(model.candidates),
        "records_considered": len(records),
        "max_capture_skew_s": max_capture_skew_s,
        "max_evidence_age_s": max_evidence_age_s,
        "dedupe_iou": dedupe_iou,
        "dedupe_heading_deg": dedupe_heading_deg,
        "no_carla_access": True,
        "no_vehicle_motion": True,
        "no_kernel_session": True,
    }
    limitations = (
        "bounding boxes are conservative envelopes, not collision meshes",
        "UNKNOWN occupancy is not CLEAR and OUTSIDE_COVERAGE is not free space",
        "route feasibility is NOT_EVALUATED; a valid target may be unreachable",
        "entry_axis_supported only reports the existing cardinal Entry adapter; "
        "a non-cardinal target is kept, not deleted",
        "a candidate without measured parking marking/low-fixture support is "
        "not promoted to a valid target from geometry alone",
    )
    return ParkingTargetInventory(
        schema_version=PARKING_TARGET_DISCOVERY_SCHEMA,
        scene=identity,
        footprint=footprint.to_metadata(),
        records=deduped,
        summary=summary,
        provenance=provenance,
        limitations=limitations,
    )