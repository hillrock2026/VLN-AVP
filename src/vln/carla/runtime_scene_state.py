"""AB-03-02-02: minimal runtime association of static scene constraints.

This module joins three existing evidence objects without rewriting any of
them:

* a :class:`~vln.carla.scene_constraints.SceneConstraintSet` (static geometry),
* a :class:`~vln.carla.scene_snapshot.SceneSnapshot` (real CARLA ego pose),
* a :class:`~vln.carla.runtime_occupancy.RuntimeOccupancySnapshot`
  (measured occupancy from the production capture path).

The result, :class:`RuntimeSceneState`, is a fail-closed association record.
It never turns untested cells into clear space and never claims vacancy:

* only ``CLEAR_AT_TESTED_QUERY``, ``OCCUPIED``, ``UNKNOWN`` and ``OUTSIDE``
  are produced -- ``VACANT`` does not exist in this vocabulary;
* cell coverage comes from ``snapshot.cells.coverage_bounds`` and the actual
  intersected cells, never from ``ObservationView.coverage_bounds_m`` or
  ``cell_count``;
* a world-frame advance during capture, an ego/occupancy frame mismatch, a
  world/coordinate mismatch, an unresolved floor association or a sticky cell
  conflict downgrades ``CLEAR_AT_TESTED_QUERY`` to ``UNKNOWN``;
* a footprint that leaves the captured grid is ``OUTSIDE``;
* without a live ego pose the state is ``EGO_UNAVAILABLE`` and no runtime
  planner start is created.

The candidate-pose query is discovery/entry evidence. When the caller
supplies the production final parking pose, the same vehicle footprint is
additionally queried there (``parking_envelope_*``); obstacles that only
intersect the candidate-pose region are recorded as
``outside_envelope_known_cell_ids`` and do not make the parking envelope
occupied. Entry clearance is not inferred from the envelope: it stays
``NOT_EVALUATED`` until a :class:`~vln.carla.entry_clearance.EntrySweptTrajectory`
is supplied, and then it is assessed independently over the swept footprint
of the candidate's Approach/Alignment/Entry pose sequence.

Candidate geometry is referenced by ``constraint_candidate_key`` and
``original_candidate_id``; it is never copied or modified. The module is
stdlib-only and does not import CARLA.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from dataclasses import dataclass
from dataclasses import replace as _dataclass_replace
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from types import SimpleNamespace

from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
)
from vln.carla.entry_clearance import (
    ENTRY_CLEARANCE_STATUSES,
    EntryClearanceAssessment,
    EntrySweptTrajectory,
    assess_entry_clearance,
)
from vln.carla.runtime_floor_evidence import (
    ENVELOPE_FLOOR_BLOCKED,
    ENVELOPE_FLOOR_CLEAR,
    ENVELOPE_FLOOR_UNKNOWN,
    EnvelopeFloorAssessment,
    RuntimeFloorMeasurement,
    assess_envelope_floor,
)
from vln.carla.runtime_occupancy import (
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_OCCUPIED,
    SLOT_OCCUPANCY_OUTSIDE,
    SLOT_OCCUPANCY_UNKNOWN,
    RuntimeOccupancySnapshot,
    occupancy_for_footprint,
)
from vln.carla.scene_constraints import (
    CandidateConstraint,
    SceneConstraintSet,
)
from vln.carla.scene_snapshot import EgoState, SceneSnapshot

__all__ = [
    "RUNTIME_SCENE_STATE_SCHEMA_VERSION",
    "STATE_CLEAR_AT_TESTED_QUERY",
    "STATE_OCCUPIED",
    "STATE_UNKNOWN",
    "STATE_OUTSIDE",
    "FORBIDDEN_RUNTIME_OCCUPANCY_STATUSES",
    "ASSOCIATION_ASSOCIATED",
    "ASSOCIATION_PARTIAL",
    "ASSOCIATION_UNKNOWN",
    "ASSOCIATION_EGO_UNAVAILABLE",
    "ASSOCIATION_IDENTITY_MISMATCH",
    "ASSOCIATION_SCENE_SOURCE_MISMATCH",
    "ASSOCIATION_TEMPORAL_MISMATCH",
    "COVERAGE_FULL",
    "COVERAGE_PARTIAL",
    "COVERAGE_OUTSIDE",
    "FLOOR_ASSOCIATED",
    "FLOOR_STATIC_ONLY",
    "FLOOR_MISMATCH",
    "FLOOR_UNKNOWN",
    "FLOOR_EVIDENCE_AVAILABLE",
    "FLOOR_EVIDENCE_MEASURED",
    "FLOOR_EVIDENCE_UNKNOWN",
    "ENTRY_CLEARANCE_NOT_ASSESSED",
    "ENTRY_CLEARANCE_NOT_EVALUATED",
    "slot_status_to_runtime_status",
    "OccupancyCaptureClock",
    "RuntimeFloorEvidence",
    "ConstraintSetReference",
    "RuntimeSnapshotReference",
    "OccupancyReference",
    "EgoAssociation",
    "IdentityAssociation",
    "TemporalAssociation",
    "CandidateOccupancyAssociation",
    "RuntimeSceneState",
    "associate_runtime_scene_state",
    "runtime_scene_state_from_metadata",
    "load_runtime_scene_state",
    "world_frame",
]

RUNTIME_SCENE_STATE_SCHEMA_VERSION = "1"

STATE_CLEAR_AT_TESTED_QUERY = "CLEAR_AT_TESTED_QUERY"
STATE_OCCUPIED = "OCCUPIED"
STATE_UNKNOWN = "UNKNOWN"
STATE_OUTSIDE = "OUTSIDE"
_ALLOWED_RUNTIME_OCCUPANCY_STATUSES = frozenset(
    {
        STATE_CLEAR_AT_TESTED_QUERY,
        STATE_OCCUPIED,
        STATE_UNKNOWN,
        STATE_OUTSIDE,
    }
)
#: Vocabulary this task must never produce.
FORBIDDEN_RUNTIME_OCCUPANCY_STATUSES = frozenset(
    {"VACANT", "FREE", "EMPTY", "VACANT_CONFIRMED", "CLEAR"}
)

ASSOCIATION_ASSOCIATED = "ASSOCIATED"
ASSOCIATION_PARTIAL = "PARTIAL"
ASSOCIATION_UNKNOWN = "UNKNOWN"
ASSOCIATION_EGO_UNAVAILABLE = "EGO_UNAVAILABLE"
ASSOCIATION_IDENTITY_MISMATCH = "IDENTITY_MISMATCH"
ASSOCIATION_SCENE_SOURCE_MISMATCH = "SCENE_SOURCE_MISMATCH"
ASSOCIATION_TEMPORAL_MISMATCH = "TEMPORAL_MISMATCH"

COVERAGE_FULL = "FULL"
COVERAGE_PARTIAL = "PARTIAL"
COVERAGE_OUTSIDE = "OUTSIDE"

FLOOR_ASSOCIATED = "ASSOCIATED"
FLOOR_STATIC_ONLY = "STATIC_ONLY"
FLOOR_MISMATCH = "MISMATCH"
FLOOR_UNKNOWN = "UNKNOWN"

FLOOR_EVIDENCE_AVAILABLE = "AVAILABLE"
#: Real runtime ground ray measurements (no level id is asserted; the
#: measured height is compared with the candidate static level).
FLOOR_EVIDENCE_MEASURED = "MEASURED"
FLOOR_EVIDENCE_UNKNOWN = "UNKNOWN"

#: Ground-height agreement tolerance. Reuses the capture's own measured
#: ground tolerance instead of inventing a new threshold.
_FLOOR_MEASUREMENT_TOLERANCE_M = 0.05

#: Entry/approach clearance is not established by this association. The
#: candidate-pose obstacle cells are retained as the entry-relevant record,
#: but no swept-volume clearance is claimed here.
ENTRY_CLEARANCE_NOT_ASSESSED = "NOT_ASSESSED"
ENTRY_CLEARANCE_NOT_EVALUATED = "NOT_EVALUATED"

_EPS = 1e-9
_FLOOR_PLANE_TOLERANCE_M = 1.0

# Production capture vocabulary aliases (imported names differ).
_CAPTURE_STATUS_TO_RUNTIME = {
    SLOT_OCCUPANCY_CLEAR: STATE_CLEAR_AT_TESTED_QUERY,
    SLOT_OCCUPANCY_OCCUPIED: STATE_OCCUPIED,
    SLOT_OCCUPANCY_UNKNOWN: STATE_UNKNOWN,
    SLOT_OCCUPANCY_OUTSIDE: STATE_OUTSIDE,
}


def slot_status_to_runtime_status(status: str) -> str:
    """Map the slot-footprint vocabulary onto the runtime cell vocabulary."""

    try:
        return _CAPTURE_STATUS_TO_RUNTIME[status]
    except KeyError:
        raise ValueError(
            f"unsupported parking-envelope status {status!r}"
        ) from None

_CONFLICT_DUPLICATE_RE = re.compile(
    r"conflicting_duplicate:x(?P<ix>-?\d+)_y(?P<iy>-?\d+)"
)
_CONFLICT_INDEX_RE = re.compile(
    r"cell_index=(?P<index>\d+):(?P<reason>.*)"
)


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


def _optional_int(value: object, name: str) -> Optional[int]:
    if value is None:
        return None
    if type(value) is bool or not isinstance(value, int):
        raise ValueError(f"{name} must be an int or None")
    return value


def _point3(value: object, name: str) -> tuple[float, float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(f"{name} must be an (x, y, z) triple")
    return (
        _finite(value[0], f"{name}.x"),
        _finite(value[1], f"{name}.y"),
        _finite(value[2], f"{name}.z"),
    )


def _round6(value: float) -> float:
    return round(float(value), 6)


def _assert_runtime_occupancy(value: str, name: str = "occupancy_status") -> None:
    if value in FORBIDDEN_RUNTIME_OCCUPANCY_STATUSES:
        raise ValueError(
            f"{name} must not claim vacancy or unrestricted clear space ({value!r})"
        )
    if value not in _ALLOWED_RUNTIME_OCCUPANCY_STATUSES:
        raise ValueError(f"unknown {name} {value!r}")


def _digest(value: Mapping[str, Any]) -> str:
    payload = json.dumps(value, sort_keys=True, ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def world_frame(world: object) -> Optional[int]:
    """Read the CARLA world frame without ticking or mutating the world."""

    try:
        return int(world.get_snapshot().frame)
    except Exception:  # noqa: BLE001 - frame evidence is optional
        return None


# --------------------------------------------------------------------------- #
# Source and gate records
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class OccupancyCaptureClock:
    """World-frame evidence around one occupancy capture.

    Both frames are read from the live world immediately before and after the
    read-only capture. ``None`` means the frame could not be proven and the
    association must fail closed.
    """

    frame_before: Optional[int]
    frame_after: Optional[int]
    captured_at_utc: str
    source: str

    def __post_init__(self) -> None:
        _optional_int(self.frame_before, "frame_before")
        _optional_int(self.frame_after, "frame_after")
        _nonblank(self.captured_at_utc, "captured_at_utc")
        _nonblank(self.source, "source")

    @property
    def frames_advanced(self) -> Optional[int]:
        if self.frame_before is None or self.frame_after is None:
            return None
        return self.frame_after - self.frame_before

    def to_metadata(self) -> dict:
        return {
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "frames_advanced": self.frames_advanced,
            "captured_at_utc": self.captured_at_utc,
            "source": self.source,
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "OccupancyCaptureClock":
        return cls(
            frame_before=_optional_int(value.get("frame_before"), "frame_before"),
            frame_after=_optional_int(value.get("frame_after"), "frame_after"),
            captured_at_utc=str(value["captured_at_utc"]),
            source=str(value["source"]),
        )


@dataclass(frozen=True)
class RuntimeFloorEvidence:
    """Floor evidence that is independent of candidate geometry.

    ``AVAILABLE`` requires an explicit level id, a measured z and a source.
    ``MEASURED`` carries real runtime ground ray measurements: it asserts a
    measured height (no level id) and is associated with a candidate level
    only when that height agrees with the candidate's static level.
    Evidence derived from ``candidate.level_z_m`` is rejected, because using
    it to prove the candidate floor would be circular.
    """

    status: str
    level_id: Optional[str]
    z_m: Optional[float]
    source: str
    independent_of_candidate_geometry: bool

    def __post_init__(self) -> None:
        if self.status not in (
            FLOOR_EVIDENCE_AVAILABLE,
            FLOOR_EVIDENCE_MEASURED,
            FLOOR_EVIDENCE_UNKNOWN,
        ):
            raise ValueError(f"unknown runtime floor evidence status {self.status!r}")
        if type(self.independent_of_candidate_geometry) is not bool:
            raise ValueError("independent_of_candidate_geometry must be a bool")
        if self.status == FLOOR_EVIDENCE_AVAILABLE:
            _nonblank(self.level_id, "level_id")
            if self.z_m is None:
                raise ValueError("AVAILABLE floor evidence needs z_m")
            _finite(self.z_m, "z_m")
            _nonblank(self.source, "source")
            if not self.independent_of_candidate_geometry:
                raise ValueError(
                    "AVAILABLE floor evidence must be independent of candidate "
                    "geometry"
                )
        elif self.status == FLOOR_EVIDENCE_MEASURED:
            if self.level_id is not None:
                _nonblank(self.level_id, "level_id")
            if self.z_m is None:
                raise ValueError("MEASURED floor evidence needs z_m")
            _finite(self.z_m, "z_m")
            _nonblank(self.source, "source")
            if not self.independent_of_candidate_geometry:
                raise ValueError(
                    "MEASURED floor evidence must be independent of candidate "
                    "geometry"
                )
        else:
            if self.level_id is not None:
                raise ValueError("UNKNOWN floor evidence cannot name a level")
            if self.z_m is not None:
                raise ValueError("UNKNOWN floor evidence cannot carry z_m")
            _nonblank(self.source, "source")

    @property
    def available(self) -> bool:
        return self.status == FLOOR_EVIDENCE_AVAILABLE

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "level_id": self.level_id,
            "z_m": None if self.z_m is None else _round6(self.z_m),
            "source": self.source,
            "independent_of_candidate_geometry": (
                self.independent_of_candidate_geometry
            ),
            "semantic_note": (
                "runtime floor evidence must be independent of candidate "
                "level_z_m; UNKNOWN is not an inferred floor"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "RuntimeFloorEvidence":
        return cls(
            status=str(value["status"]),
            level_id=value.get("level_id"),
            z_m=None if value.get("z_m") is None else float(value["z_m"]),
            source=str(value["source"]),
            independent_of_candidate_geometry=bool(
                value.get("independent_of_candidate_geometry", False)
            ),
        )


def _unknown_floor_evidence(source: str) -> RuntimeFloorEvidence:
    return RuntimeFloorEvidence(
        status=FLOOR_EVIDENCE_UNKNOWN,
        level_id=None,
        z_m=None,
        source=source,
        independent_of_candidate_geometry=False,
    )


@dataclass(frozen=True)
class ConstraintSetReference:
    scene_id: str
    snapshot_id: str
    model_id: str
    timestamp_utc: str
    coordinate_frame: str
    source_path: Optional[str] = None

    def __post_init__(self) -> None:
        for name in (
            "scene_id",
            "snapshot_id",
            "model_id",
            "timestamp_utc",
            "coordinate_frame",
        ):
            _nonblank(getattr(self, name), name)

    def to_metadata(self) -> dict:
        return {
            "scene_id": self.scene_id,
            "snapshot_id": self.snapshot_id,
            "model_id": self.model_id,
            "timestamp_utc": self.timestamp_utc,
            "coordinate_frame": self.coordinate_frame,
            "source_path": self.source_path,
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "ConstraintSetReference":
        return cls(
            scene_id=str(value["scene_id"]),
            snapshot_id=str(value["snapshot_id"]),
            model_id=str(value["model_id"]),
            timestamp_utc=str(value["timestamp_utc"]),
            coordinate_frame=str(value["coordinate_frame"]),
            source_path=value.get("source_path"),
        )


@dataclass(frozen=True)
class RuntimeSnapshotReference:
    snapshot_id: str
    timestamp_utc: str
    coordinate_frame: str
    map_name: str
    frame_start: Optional[int]
    frame_end: Optional[int]
    collection_overall: str
    ego_available: bool
    source_path: Optional[str] = None

    def __post_init__(self) -> None:
        for name in (
            "snapshot_id",
            "timestamp_utc",
            "coordinate_frame",
            "map_name",
            "collection_overall",
        ):
            _nonblank(getattr(self, name), name)
        _optional_int(self.frame_start, "frame_start")
        _optional_int(self.frame_end, "frame_end")
        if type(self.ego_available) is not bool:
            raise ValueError("ego_available must be a bool")

    def to_metadata(self) -> dict:
        return {
            "snapshot_id": self.snapshot_id,
            "timestamp_utc": self.timestamp_utc,
            "coordinate_frame": self.coordinate_frame,
            "map_name": self.map_name,
            "frame_start": self.frame_start,
            "frame_end": self.frame_end,
            "collection_overall": self.collection_overall,
            "ego_available": self.ego_available,
            "source_path": self.source_path,
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "RuntimeSnapshotReference":
        return cls(
            snapshot_id=str(value["snapshot_id"]),
            timestamp_utc=str(value["timestamp_utc"]),
            coordinate_frame=str(value["coordinate_frame"]),
            map_name=str(value["map_name"]),
            frame_start=_optional_int(value.get("frame_start"), "frame_start"),
            frame_end=_optional_int(value.get("frame_end"), "frame_end"),
            collection_overall=str(value["collection_overall"]),
            ego_available=bool(value["ego_available"]),
            source_path=value.get("source_path"),
        )


@dataclass(frozen=True)
class OccupancyReference:
    scene_id: str
    run_id: str
    captured_at_utc: str
    coverage_bounds_m: tuple[float, float, float, float]
    status_counts: dict
    observation_ids: tuple[str, ...]
    declared_view_coverage_bounds_m: tuple[tuple[float, float, float, float], ...]
    merge_notes: tuple[str, ...]
    source_path: Optional[str] = None

    def __post_init__(self) -> None:
        for name in ("scene_id", "run_id", "captured_at_utc"):
            _nonblank(getattr(self, name), name)
        if len(self.coverage_bounds_m) != 4:
            raise ValueError("coverage_bounds_m must have four values")
        for value in self.coverage_bounds_m:
            _finite(value, "coverage_bounds_m")
        if not self.observation_ids:
            raise ValueError("occupancy source needs at least one observation id")

    def to_metadata(self) -> dict:
        return {
            "scene_id": self.scene_id,
            "run_id": self.run_id,
            "captured_at_utc": self.captured_at_utc,
            "coverage_bounds_m": [
                _round6(value) for value in self.coverage_bounds_m
            ],
            "coverage_evidence": (
                "snapshot.cells.coverage_bounds; ObservationView coverage is "
                "recorded but not used as coverage proof"
            ),
            "status_counts": dict(self.status_counts),
            "observation_ids": list(self.observation_ids),
            "declared_view_coverage_bounds_m": [
                [_round6(value) for value in bounds]
                for bounds in self.declared_view_coverage_bounds_m
            ],
            "merge_notes": list(self.merge_notes),
            "source_path": self.source_path,
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "OccupancyReference":
        return cls(
            scene_id=str(value["scene_id"]),
            run_id=str(value["run_id"]),
            captured_at_utc=str(value["captured_at_utc"]),
            coverage_bounds_m=tuple(
                float(item) for item in value["coverage_bounds_m"]
            ),
            status_counts=dict(value.get("status_counts", {})),
            observation_ids=tuple(
                str(item) for item in value.get("observation_ids", ())
            ),
            declared_view_coverage_bounds_m=tuple(
                tuple(float(item) for item in bounds)
                for bounds in value.get("declared_view_coverage_bounds_m", ())
            ),
            merge_notes=tuple(
                str(item) for item in value.get("merge_notes", ())
            ),
            source_path=value.get("source_path"),
        )


@dataclass(frozen=True)
class EgoAssociation:
    available: bool
    actor_id: Optional[int]
    frame: Optional[int]
    location_xyz_m: Optional[tuple[float, float, float]]
    yaw_deg: Optional[float]
    captured_at_utc: str
    source: str
    planner_start_created: bool = False

    def __post_init__(self) -> None:
        if type(self.available) is not bool:
            raise ValueError("available must be a bool")
        _optional_int(self.actor_id, "actor_id")
        _optional_int(self.frame, "frame")
        _nonblank(self.captured_at_utc, "captured_at_utc")
        _nonblank(self.source, "source")
        if self.available and self.location_xyz_m is None:
            raise ValueError("an available ego needs a world location")
        if self.location_xyz_m is not None:
            _point3(self.location_xyz_m, "location_xyz_m")
        if self.yaw_deg is not None:
            _finite(self.yaw_deg, "yaw_deg")
        if self.planner_start_created is not False:
            raise ValueError(
                "AB-03-02-02 does not create a runtime planner start"
            )

    def to_metadata(self) -> dict:
        return {
            "available": self.available,
            "actor_id": self.actor_id,
            "frame": self.frame,
            "location_xyz_m": (
                None
                if self.location_xyz_m is None
                else [_round6(value) for value in self.location_xyz_m]
            ),
            "yaw_deg": None if self.yaw_deg is None else _round6(self.yaw_deg),
            "captured_at_utc": self.captured_at_utc,
            "source": self.source,
            "planner_start_created": self.planner_start_created,
            "identity_note": (
                "the pose is read from the live ego actor; a configured pose "
                "is never substituted"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "EgoAssociation":
        location = value.get("location_xyz_m")
        return cls(
            available=bool(value["available"]),
            actor_id=_optional_int(value.get("actor_id"), "actor_id"),
            frame=_optional_int(value.get("frame"), "frame"),
            location_xyz_m=(
                None
                if location is None
                else (float(location[0]), float(location[1]), float(location[2]))
            ),
            yaw_deg=None if value.get("yaw_deg") is None else float(value["yaw_deg"]),
            captured_at_utc=str(value["captured_at_utc"]),
            source=str(value["source"]),
            planner_start_created=bool(value.get("planner_start_created", False)),
        )


@dataclass(frozen=True)
class IdentityAssociation:
    status: str
    coordinate_frame_match: bool
    map_name_match: Optional[bool]
    endpoint_match: Optional[bool]
    runtime_scene_id_match: bool
    static_snapshot_id: str
    runtime_snapshot_id: str
    snapshot_relationship: str
    static_coordinate_frame: str
    runtime_coordinate_frame: str
    static_map_name: Optional[str]
    runtime_map_name: Optional[str]
    reasons: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.status not in (
            ASSOCIATION_ASSOCIATED,
            ASSOCIATION_UNKNOWN,
            ASSOCIATION_IDENTITY_MISMATCH,
            ASSOCIATION_SCENE_SOURCE_MISMATCH,
        ):
            raise ValueError(f"unknown identity association status {self.status!r}")
        for name in (
            "coordinate_frame_match",
            "runtime_scene_id_match",
        ):
            if type(getattr(self, name)) is not bool:
                raise ValueError(f"{name} must be a bool")
        if self.snapshot_relationship not in (
            "SAME_SNAPSHOT",
            "DISTINCT_RUNTIME_SNAPSHOT",
        ):
            raise ValueError(
                f"unknown snapshot relationship {self.snapshot_relationship!r}"
            )

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "coordinate_frame_match": self.coordinate_frame_match,
            "map_name_match": self.map_name_match,
            "endpoint_match": self.endpoint_match,
            "runtime_scene_id_match": self.runtime_scene_id_match,
            "static_snapshot_id": self.static_snapshot_id,
            "runtime_snapshot_id": self.runtime_snapshot_id,
            "snapshot_relationship": self.snapshot_relationship,
            "static_coordinate_frame": self.static_coordinate_frame,
            "runtime_coordinate_frame": self.runtime_coordinate_frame,
            "static_map_name": self.static_map_name,
            "runtime_map_name": self.runtime_map_name,
            "reasons": list(self.reasons),
            "identity_rule": (
                "map, coordinate frame, endpoint and runtime scene source must "
                "agree; static and runtime snapshot ids are allowed to differ"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "IdentityAssociation":
        return cls(
            status=str(value["status"]),
            coordinate_frame_match=bool(value["coordinate_frame_match"]),
            map_name_match=value.get("map_name_match"),
            endpoint_match=value.get("endpoint_match"),
            runtime_scene_id_match=bool(value["runtime_scene_id_match"]),
            static_snapshot_id=str(value["static_snapshot_id"]),
            runtime_snapshot_id=str(value["runtime_snapshot_id"]),
            snapshot_relationship=str(value["snapshot_relationship"]),
            static_coordinate_frame=str(value["static_coordinate_frame"]),
            runtime_coordinate_frame=str(value["runtime_coordinate_frame"]),
            static_map_name=value.get("static_map_name"),
            runtime_map_name=value.get("runtime_map_name"),
            reasons=tuple(str(item) for item in value.get("reasons", ())),
        )


@dataclass(frozen=True)
class TemporalAssociation:
    status: str
    ego_frame: Optional[int]
    occupancy_frame_before: Optional[int]
    occupancy_frame_after: Optional[int]
    frames_advanced: Optional[int]
    occupancy_captured_at_utc: str
    observation_timestamps: tuple[str, ...]
    reasons: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.status not in (
            ASSOCIATION_ASSOCIATED,
            ASSOCIATION_UNKNOWN,
            ASSOCIATION_TEMPORAL_MISMATCH,
            ASSOCIATION_EGO_UNAVAILABLE,
        ):
            raise ValueError(f"unknown temporal association status {self.status!r}")
        _nonblank(self.occupancy_captured_at_utc, "occupancy_captured_at_utc")

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "ego_frame": self.ego_frame,
            "occupancy_frame_before": self.occupancy_frame_before,
            "occupancy_frame_after": self.occupancy_frame_after,
            "frames_advanced": self.frames_advanced,
            "occupancy_captured_at_utc": self.occupancy_captured_at_utc,
            "observation_timestamps": list(self.observation_timestamps),
            "reasons": list(self.reasons),
            "rule": (
                "timestamps do not prove frame consistency; ego and occupancy "
                "must be provably in the same world frame"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "TemporalAssociation":
        return cls(
            status=str(value["status"]),
            ego_frame=_optional_int(value.get("ego_frame"), "ego_frame"),
            occupancy_frame_before=_optional_int(
                value.get("occupancy_frame_before"), "occupancy_frame_before"
            ),
            occupancy_frame_after=_optional_int(
                value.get("occupancy_frame_after"), "occupancy_frame_after"
            ),
            frames_advanced=_optional_int(
                value.get("frames_advanced"), "frames_advanced"
            ),
            occupancy_captured_at_utc=str(value["occupancy_captured_at_utc"]),
            observation_timestamps=tuple(
                str(item) for item in value.get("observation_timestamps", ())
            ),
            reasons=tuple(str(item) for item in value.get("reasons", ())),
        )


@dataclass(frozen=True)
class CandidateOccupancyAssociation:
    """Occupancy evidence for one existing candidate constraint."""

    constraint_candidate_key: str
    original_candidate_id: str
    candidate_status: str
    level_id: str
    query_center_world_m: tuple[float, float, float]
    query_yaw_deg: float
    capture_plane_z_m: Optional[float]
    capture_plane_source: str
    coverage_status: str
    coverage_bounds_used_m: tuple[float, float, float, float]
    intersected_cell_count: int
    clear_cell_count: int
    known_obstacle_cell_count: int
    unknown_cell_count: int
    known_cell_ids: tuple[str, ...]
    unknown_cell_ids: tuple[str, ...]
    conflict_cell_ids: tuple[str, ...]
    tested_query_status: str
    occupancy_status: str
    trusted_clear: bool
    static_floor_level_id: Optional[str]
    static_floor_z_m: Optional[float]
    runtime_floor_status: str
    candidate_floor_association: str
    association_status: str
    association_issues: tuple[str, ...]
    # Vehicle-envelope assessment at the production final parking pose. The
    # fields above describe the discovery query at the candidate pose; these
    # describe the actual parked vehicle. ``None`` means not assessed.
    parking_envelope_status: Optional[str] = None
    parking_envelope_pose: Optional[tuple[float, float, float]] = None
    parking_envelope_source: Optional[str] = None
    parking_envelope_intersected_cell_count: int = 0
    parking_envelope_known_cell_ids: tuple[str, ...] = ()
    parking_envelope_unknown_cell_ids: tuple[str, ...] = ()
    parking_envelope_outside_coverage: bool = False
    parking_envelope_trusted_clear: bool = False
    outside_envelope_known_cell_ids: tuple[str, ...] = ()
    entry_clearance_status: str = ENTRY_CLEARANCE_NOT_ASSESSED
    #: CAP-15-05-04 swept-region Entry Clearance for this candidate's
    #: Approach/Alignment/Entry pose sequence. ``None`` means no trajectory was
    #: supplied; the assessment is independent of the final parking envelope.
    entry_clearance: Optional[EntryClearanceAssessment] = None
    #: Cell-resolved runtime ground measurement at the final parking envelope.
    #: ``None`` means no measurement was supplied; a supplied measurement is
    #: summarised here and never silently promoted to a clear floor.
    parking_envelope_floor_status: Optional[str] = None
    parking_envelope_floor_measured_cell_count: int = 0
    parking_envelope_floor_measured_cell_ids: tuple[str, ...] = ()
    parking_envelope_floor_unknown_cell_ids: tuple[str, ...] = ()
    parking_envelope_floor_non_ground_cell_ids: tuple[str, ...] = ()
    parking_envelope_floor_measured_z_range_m: Optional[
        tuple[float, float]
    ] = None
    parking_envelope_floor_source: Optional[str] = None
    parking_envelope_floor_reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _nonblank(self.constraint_candidate_key, "constraint_candidate_key")
        _nonblank(self.original_candidate_id, "original_candidate_id")
        _nonblank(self.candidate_status, "candidate_status")
        _nonblank(self.level_id, "level_id")
        _point3(self.query_center_world_m, "query_center_world_m")
        _finite(self.query_yaw_deg, "query_yaw_deg")
        _nonblank(self.capture_plane_source, "capture_plane_source")
        if self.coverage_status not in (
            COVERAGE_FULL,
            COVERAGE_PARTIAL,
            COVERAGE_OUTSIDE,
        ):
            raise ValueError(f"unknown coverage status {self.coverage_status!r}")
        if len(self.coverage_bounds_used_m) != 4:
            raise ValueError("coverage_bounds_used_m must have four values")
        for name in (
            "intersected_cell_count",
            "clear_cell_count",
            "known_obstacle_cell_count",
            "unknown_cell_count",
        ):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a non-negative int")
        if (
            self.clear_cell_count
            + self.known_obstacle_cell_count
            + self.unknown_cell_count
            != self.intersected_cell_count
        ):
            raise ValueError("cell status counts do not match intersected cells")
        if (
            self.coverage_status == COVERAGE_OUTSIDE
            and self.intersected_cell_count != 0
        ):
            raise ValueError("an OUTSIDE footprint has no intersected cells")
        _assert_runtime_occupancy(self.tested_query_status, "tested_query_status")
        _assert_runtime_occupancy(self.occupancy_status, "occupancy_status")
        if self.trusted_clear != (
            self.occupancy_status == STATE_CLEAR_AT_TESTED_QUERY
        ):
            raise ValueError(
                "trusted_clear is true exactly for CLEAR_AT_TESTED_QUERY"
            )
        if self.trusted_clear and self.association_issues:
            raise ValueError("a trusted clear cannot carry association issues")
        if self.candidate_floor_association not in (
            FLOOR_ASSOCIATED,
            FLOOR_STATIC_ONLY,
            FLOOR_MISMATCH,
            FLOOR_UNKNOWN,
        ):
            raise ValueError(
                f"unknown floor association {self.candidate_floor_association!r}"
            )
        if self.association_status not in (
            ASSOCIATION_ASSOCIATED,
            ASSOCIATION_PARTIAL,
            ASSOCIATION_UNKNOWN,
        ):
            raise ValueError(
                f"unknown candidate association status {self.association_status!r}"
            )
        if self.entry_clearance_status not in (
            ENTRY_CLEARANCE_NOT_ASSESSED,
            ENTRY_CLEARANCE_NOT_EVALUATED,
        ) and self.entry_clearance_status not in ENTRY_CLEARANCE_STATUSES:
            raise ValueError(
                f"unknown entry clearance status {self.entry_clearance_status!r}"
            )
        if self.entry_clearance is not None:
            if not isinstance(self.entry_clearance, EntryClearanceAssessment):
                raise TypeError(
                    "entry_clearance must be an EntryClearanceAssessment"
                )
            if self.entry_clearance_status != self.entry_clearance.status:
                raise ValueError(
                    "entry_clearance_status must match its assessment"
                )
            if (
                self.entry_clearance.constraint_candidate_key is not None
                and self.entry_clearance.constraint_candidate_key
                != self.constraint_candidate_key
            ):
                raise ValueError(
                    "entry clearance was computed for another candidate"
                )
        elif self.entry_clearance_status in ENTRY_CLEARANCE_STATUSES:
            raise ValueError(
                "an entry clearance status requires its assessment"
            )
        if self.parking_envelope_status is None:
            if self.parking_envelope_pose is not None:
                raise ValueError("an envelope pose requires an assessed status")
            if self.parking_envelope_source is not None:
                raise ValueError("an envelope source requires an assessed status")
            if (
                self.parking_envelope_intersected_cell_count
                or self.parking_envelope_known_cell_ids
                or self.parking_envelope_unknown_cell_ids
                or self.parking_envelope_outside_coverage
                or self.parking_envelope_trusted_clear
                or self.outside_envelope_known_cell_ids
            ):
                raise ValueError("envelope evidence requires an assessed status")
            if (
                self.entry_clearance is None
                and self.entry_clearance_status
                != ENTRY_CLEARANCE_NOT_ASSESSED
            ):
                raise ValueError(
                    "an unassessed entry clearance must be NOT_ASSESSED"
                )
        else:
            if self.parking_envelope_status not in (
                SLOT_OCCUPANCY_CLEAR,
                SLOT_OCCUPANCY_OCCUPIED,
                SLOT_OCCUPANCY_UNKNOWN,
                SLOT_OCCUPANCY_OUTSIDE,
            ):
                raise ValueError(
                    "unknown parking envelope status "
                    f"{self.parking_envelope_status!r}"
                )
            if self.parking_envelope_pose is None:
                raise ValueError("an assessed parking envelope requires a pose")
            _point3(self.parking_envelope_pose, "parking_envelope_pose")
            if (
                self.parking_envelope_source is None
                or not self.parking_envelope_source.strip()
            ):
                raise ValueError("an assessed parking envelope requires a source")
            if self.parking_envelope_intersected_cell_count < 0:
                raise ValueError(
                    "parking_envelope_intersected_cell_count must be non-negative"
                )
            if self.parking_envelope_outside_coverage != (
                self.parking_envelope_status == SLOT_OCCUPANCY_OUTSIDE
            ):
                raise ValueError(
                    "parking envelope outside_coverage does not match its status"
                )
            if self.parking_envelope_trusted_clear and (
                self.parking_envelope_status != SLOT_OCCUPANCY_CLEAR
            ):
                raise ValueError(
                    "trusted envelope clear requires a CLEAR envelope"
                )
            if (
                self.entry_clearance is None
                and self.entry_clearance_status != ENTRY_CLEARANCE_NOT_EVALUATED
            ):
                raise ValueError(
                    "an assessed envelope requires an entry-clearance status"
                )
        if self.parking_envelope_floor_status is None:
            if (
                self.parking_envelope_floor_measured_cell_count
                or self.parking_envelope_floor_measured_cell_ids
                or self.parking_envelope_floor_unknown_cell_ids
                or self.parking_envelope_floor_non_ground_cell_ids
                or self.parking_envelope_floor_measured_z_range_m is not None
                or self.parking_envelope_floor_source is not None
                or self.parking_envelope_floor_reasons
            ):
                raise ValueError(
                    "envelope floor evidence requires an envelope floor status"
                )
        else:
            if self.parking_envelope_status is None:
                raise ValueError(
                    "envelope floor evidence requires an assessed envelope"
                )
            if self.parking_envelope_floor_status not in (
                ENVELOPE_FLOOR_CLEAR,
                ENVELOPE_FLOOR_BLOCKED,
                ENVELOPE_FLOOR_UNKNOWN,
            ):
                raise ValueError(
                    "unknown parking envelope floor status "
                    f"{self.parking_envelope_floor_status!r}"
                )
            if self.parking_envelope_floor_measured_cell_count != len(
                self.parking_envelope_floor_measured_cell_ids
            ):
                raise ValueError(
                    "envelope floor measured count does not match its cell ids"
                )
            if (
                self.parking_envelope_floor_source is None
                or not self.parking_envelope_floor_source.strip()
            ):
                raise ValueError("envelope floor evidence requires a source")
            if self.parking_envelope_floor_status == ENVELOPE_FLOOR_CLEAR:
                if self.parking_envelope_floor_non_ground_cell_ids:
                    raise ValueError(
                        "a clear envelope floor cannot carry non-ground cells"
                    )
                if (
                    self.parking_envelope_floor_measured_cell_count
                    != self.parking_envelope_intersected_cell_count
                    or self.parking_envelope_floor_unknown_cell_ids
                ):
                    raise ValueError(
                        "a clear envelope floor needs every envelope cell "
                        "measured"
                    )
            if (
                self.parking_envelope_floor_status == ENVELOPE_FLOOR_BLOCKED
                and not self.parking_envelope_floor_non_ground_cell_ids
            ):
                raise ValueError(
                    "a blocked envelope floor needs non-ground cells"
                )
            if (
                self.parking_envelope_trusted_clear
                and self.parking_envelope_floor_status != ENVELOPE_FLOOR_CLEAR
            ):
                raise ValueError(
                    "trusted envelope clear requires a clear measured floor"
                )

    def to_metadata(self) -> dict:
        return {
            "constraint_candidate_key": self.constraint_candidate_key,
            "original_candidate_id": self.original_candidate_id,
            "candidate_status": self.candidate_status,
            "level_id": self.level_id,
            "candidate_geometry_copied": False,
            "query_center_world_m": [
                _round6(value) for value in self.query_center_world_m
            ],
            "query_yaw_deg": _round6(self.query_yaw_deg),
            "capture_plane_z_m": (
                None
                if self.capture_plane_z_m is None
                else _round6(self.capture_plane_z_m)
            ),
            "capture_plane_source": self.capture_plane_source,
            "coverage_status": self.coverage_status,
            "coverage_bounds_used_m": [
                _round6(value) for value in self.coverage_bounds_used_m
            ],
            "intersected_cell_count": self.intersected_cell_count,
            "clear_cell_count": self.clear_cell_count,
            "known_obstacle_cell_count": self.known_obstacle_cell_count,
            "unknown_cell_count": self.unknown_cell_count,
            "known_cell_ids": list(self.known_cell_ids),
            "unknown_cell_ids": list(self.unknown_cell_ids),
            "conflict_cell_ids": list(self.conflict_cell_ids),
            "tested_query_status": self.tested_query_status,
            "occupancy_status": self.occupancy_status,
            "trusted_clear": self.trusted_clear,
            "static_floor_level_id": self.static_floor_level_id,
            "static_floor_z_m": (
                None
                if self.static_floor_z_m is None
                else _round6(self.static_floor_z_m)
            ),
            "runtime_floor_status": self.runtime_floor_status,
            "candidate_floor_association": self.candidate_floor_association,
            "association_status": self.association_status,
            "association_issues": list(self.association_issues),
            "parking_envelope_status": self.parking_envelope_status,
            "parking_envelope_pose": (
                None
                if self.parking_envelope_pose is None
                else [_round6(value) for value in self.parking_envelope_pose]
            ),
            "parking_envelope_source": self.parking_envelope_source,
            "parking_envelope_intersected_cell_count": (
                self.parking_envelope_intersected_cell_count
            ),
            "parking_envelope_known_cell_ids": list(
                self.parking_envelope_known_cell_ids
            ),
            "parking_envelope_unknown_cell_ids": list(
                self.parking_envelope_unknown_cell_ids
            ),
            "parking_envelope_outside_coverage": (
                self.parking_envelope_outside_coverage
            ),
            "parking_envelope_trusted_clear": (
                self.parking_envelope_trusted_clear
            ),
            "outside_envelope_known_cell_ids": list(
                self.outside_envelope_known_cell_ids
            ),
            "entry_clearance_status": self.entry_clearance_status,
            "entry_clearance": (
                None
                if self.entry_clearance is None
                else self.entry_clearance.to_metadata()
            ),
            "parking_envelope_floor_status": (
                self.parking_envelope_floor_status
            ),
            "parking_envelope_floor_measured_cell_count": (
                self.parking_envelope_floor_measured_cell_count
            ),
            "parking_envelope_floor_measured_cell_ids": list(
                self.parking_envelope_floor_measured_cell_ids
            ),
            "parking_envelope_floor_unknown_cell_ids": list(
                self.parking_envelope_floor_unknown_cell_ids
            ),
            "parking_envelope_floor_non_ground_cell_ids": list(
                self.parking_envelope_floor_non_ground_cell_ids
            ),
            "parking_envelope_floor_measured_z_range_m": (
                None
                if self.parking_envelope_floor_measured_z_range_m is None
                else [
                    _round6(value)
                    for value in self.parking_envelope_floor_measured_z_range_m
                ]
            ),
            "parking_envelope_floor_source": (
                self.parking_envelope_floor_source
            ),
            "parking_envelope_floor_reasons": list(
                self.parking_envelope_floor_reasons
            ),
            "parking_envelope_note": (
                "the parking-envelope query places the same vehicle footprint "
                "at the production final parking pose; the candidate-pose "
                "query above is retained as discovery/entry context and its "
                "obstacles outside the envelope are not a final-parking block"
            ),
            "semantic_note": (
                "CLEAR_AT_TESTED_QUERY means only the tested query cells were "
                "reported clear; it is not a vacancy proof for the candidate"
            ),
        }

    @classmethod
    def from_metadata(
        cls, value: Mapping[str, Any]
    ) -> "CandidateOccupancyAssociation":
        center = value["query_center_world_m"]
        bounds = value["coverage_bounds_used_m"]
        return cls(
            constraint_candidate_key=str(value["constraint_candidate_key"]),
            original_candidate_id=str(value["original_candidate_id"]),
            candidate_status=str(value["candidate_status"]),
            level_id=str(value["level_id"]),
            query_center_world_m=(
                float(center[0]),
                float(center[1]),
                float(center[2]),
            ),
            query_yaw_deg=float(value["query_yaw_deg"]),
            capture_plane_z_m=(
                None
                if value.get("capture_plane_z_m") is None
                else float(value["capture_plane_z_m"])
            ),
            capture_plane_source=str(value["capture_plane_source"]),
            coverage_status=str(value["coverage_status"]),
            coverage_bounds_used_m=tuple(float(item) for item in bounds),
            intersected_cell_count=int(value["intersected_cell_count"]),
            clear_cell_count=int(value["clear_cell_count"]),
            known_obstacle_cell_count=int(value["known_obstacle_cell_count"]),
            unknown_cell_count=int(value["unknown_cell_count"]),
            known_cell_ids=tuple(
                str(item) for item in value.get("known_cell_ids", ())
            ),
            unknown_cell_ids=tuple(
                str(item) for item in value.get("unknown_cell_ids", ())
            ),
            conflict_cell_ids=tuple(
                str(item) for item in value.get("conflict_cell_ids", ())
            ),
            tested_query_status=str(value["tested_query_status"]),
            occupancy_status=str(value["occupancy_status"]),
            trusted_clear=bool(value["trusted_clear"]),
            static_floor_level_id=value.get("static_floor_level_id"),
            static_floor_z_m=(
                None
                if value.get("static_floor_z_m") is None
                else float(value["static_floor_z_m"])
            ),
            runtime_floor_status=str(value["runtime_floor_status"]),
            candidate_floor_association=str(value["candidate_floor_association"]),
            association_status=str(value["association_status"]),
            association_issues=tuple(
                str(item) for item in value.get("association_issues", ())
            ),
            parking_envelope_status=value.get("parking_envelope_status"),
            parking_envelope_pose=(
                None
                if value.get("parking_envelope_pose") is None
                else tuple(
                    float(item) for item in value["parking_envelope_pose"]
                )
            ),
            parking_envelope_source=value.get("parking_envelope_source"),
            parking_envelope_intersected_cell_count=int(
                value.get("parking_envelope_intersected_cell_count", 0)
            ),
            parking_envelope_known_cell_ids=tuple(
                str(item)
                for item in value.get("parking_envelope_known_cell_ids", ())
            ),
            parking_envelope_unknown_cell_ids=tuple(
                str(item)
                for item in value.get("parking_envelope_unknown_cell_ids", ())
            ),
            parking_envelope_outside_coverage=bool(
                value.get("parking_envelope_outside_coverage", False)
            ),
            parking_envelope_trusted_clear=bool(
                value.get("parking_envelope_trusted_clear", False)
            ),
            outside_envelope_known_cell_ids=tuple(
                str(item)
                for item in value.get("outside_envelope_known_cell_ids", ())
            ),
            entry_clearance_status=str(
                value.get(
                    "entry_clearance_status", ENTRY_CLEARANCE_NOT_ASSESSED
                )
            ),
            entry_clearance=(
                None
                if value.get("entry_clearance") is None
                else EntryClearanceAssessment.from_metadata(
                    value["entry_clearance"]
                )
            ),
            parking_envelope_floor_status=value.get(
                "parking_envelope_floor_status"
            ),
            parking_envelope_floor_measured_cell_count=int(
                value.get("parking_envelope_floor_measured_cell_count", 0)
            ),
            parking_envelope_floor_measured_cell_ids=tuple(
                str(item)
                for item in value.get(
                    "parking_envelope_floor_measured_cell_ids", ()
                )
            ),
            parking_envelope_floor_unknown_cell_ids=tuple(
                str(item)
                for item in value.get(
                    "parking_envelope_floor_unknown_cell_ids", ()
                )
            ),
            parking_envelope_floor_non_ground_cell_ids=tuple(
                str(item)
                for item in value.get(
                    "parking_envelope_floor_non_ground_cell_ids", ()
                )
            ),
            parking_envelope_floor_measured_z_range_m=(
                None
                if value.get("parking_envelope_floor_measured_z_range_m")
                is None
                else tuple(
                    float(item)
                    for item in value[
                        "parking_envelope_floor_measured_z_range_m"
                    ]
                )
            ),
            parking_envelope_floor_source=value.get(
                "parking_envelope_floor_source"
            ),
            parking_envelope_floor_reasons=tuple(
                str(item)
                for item in value.get(
                    "parking_envelope_floor_reasons", ()
                )
            ),
        )


@dataclass(frozen=True)
class RuntimeSceneState:
    """Fail-closed association of static constraints, ego and occupancy."""

    schema_version: str
    runtime_scene_id: str
    constraints: ConstraintSetReference
    runtime_snapshot: RuntimeSnapshotReference
    occupancy: OccupancyReference
    ego: EgoAssociation
    identity_association: IdentityAssociation
    temporal_association: TemporalAssociation
    runtime_floor_evidence: RuntimeFloorEvidence
    candidate_associations: tuple[CandidateOccupancyAssociation, ...]
    association_status: str
    is_valid_runtime_state: bool
    provenance: dict
    limitations: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.schema_version != RUNTIME_SCENE_STATE_SCHEMA_VERSION:
            raise ValueError("unexpected runtime scene-state schema version")
        _nonblank(self.runtime_scene_id, "runtime_scene_id")
        if self.association_status not in (
            ASSOCIATION_ASSOCIATED,
            ASSOCIATION_PARTIAL,
            ASSOCIATION_UNKNOWN,
            ASSOCIATION_EGO_UNAVAILABLE,
            ASSOCIATION_IDENTITY_MISMATCH,
            ASSOCIATION_SCENE_SOURCE_MISMATCH,
            ASSOCIATION_TEMPORAL_MISMATCH,
        ):
            raise ValueError(
                f"unknown association status {self.association_status!r}"
            )
        keys = [
            item.constraint_candidate_key for item in self.candidate_associations
        ]
        if len(keys) != len(set(keys)):
            raise ValueError("candidate association keys must be unique")
        if type(self.is_valid_runtime_state) is not bool:
            raise ValueError("is_valid_runtime_state must be a bool")
        if self.is_valid_runtime_state and not self.ego.available:
            raise ValueError("a valid runtime state requires an available ego")
        if self.is_valid_runtime_state and (
            self.identity_association.status != ASSOCIATION_ASSOCIATED
            or self.temporal_association.status != ASSOCIATION_ASSOCIATED
        ):
            raise ValueError(
                "a valid runtime state requires identity and temporal association"
            )
        if self.is_valid_runtime_state != (
            self.ego.available
            and self.identity_association.status == ASSOCIATION_ASSOCIATED
            and self.temporal_association.status == ASSOCIATION_ASSOCIATED
        ):
            raise ValueError("is_valid_runtime_state does not match the gate records")

    def candidate_by_key(self, key: str) -> CandidateOccupancyAssociation:
        for item in self.candidate_associations:
            if item.constraint_candidate_key == key:
                return item
        raise KeyError(key)

    def to_metadata(self) -> dict:
        return {
            "schema_version": self.schema_version,
            "task_id": "AB-03-02-02",
            "runtime_scene_id": self.runtime_scene_id,
            "constraints": self.constraints.to_metadata(),
            "runtime_snapshot": self.runtime_snapshot.to_metadata(),
            "occupancy": self.occupancy.to_metadata(),
            "ego": self.ego.to_metadata(),
            "identity_association": self.identity_association.to_metadata(),
            "temporal_association": self.temporal_association.to_metadata(),
            "runtime_floor_evidence": self.runtime_floor_evidence.to_metadata(),
            "candidate_associations": [
                item.to_metadata() for item in self.candidate_associations
            ],
            "association_status": self.association_status,
            "is_valid_runtime_state": self.is_valid_runtime_state,
            "provenance": dict(self.provenance),
            "provenance_digest": _digest(self.provenance),
            "limitations": list(self.limitations),
            "semantic_note": (
                "runtime association only; no target binding, task "
                "understanding, planner plan or vacancy claim is produced"
            ),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "RuntimeSceneState":
        schema = str(value.get("schema_version"))
        if schema != RUNTIME_SCENE_STATE_SCHEMA_VERSION:
            raise ValueError(
                f"unsupported runtime scene-state schema {schema!r}; expected "
                f"{RUNTIME_SCENE_STATE_SCHEMA_VERSION!r}"
            )
        return cls(
            schema_version=schema,
            runtime_scene_id=str(value["runtime_scene_id"]),
            constraints=ConstraintSetReference.from_metadata(value["constraints"]),
            runtime_snapshot=RuntimeSnapshotReference.from_metadata(
                value["runtime_snapshot"]
            ),
            occupancy=OccupancyReference.from_metadata(value["occupancy"]),
            ego=EgoAssociation.from_metadata(value["ego"]),
            identity_association=IdentityAssociation.from_metadata(
                value["identity_association"]
            ),
            temporal_association=TemporalAssociation.from_metadata(
                value["temporal_association"]
            ),
            runtime_floor_evidence=RuntimeFloorEvidence.from_metadata(
                value["runtime_floor_evidence"]
            ),
            candidate_associations=tuple(
                CandidateOccupancyAssociation.from_metadata(item)
                for item in value.get("candidate_associations", ())
            ),
            association_status=str(value["association_status"]),
            is_valid_runtime_state=bool(value["is_valid_runtime_state"]),
            provenance=dict(value.get("provenance", {})),
            limitations=tuple(str(item) for item in value.get("limitations", ())),
        )


def runtime_scene_state_from_metadata(value: Mapping[str, Any]) -> RuntimeSceneState:
    return RuntimeSceneState.from_metadata(value)


def load_runtime_scene_state(path: str | Path) -> RuntimeSceneState:
    source = Path(path)
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot read runtime scene state {source}: {exc}") from exc
    if not isinstance(payload, Mapping):
        raise ValueError("runtime scene-state root must be an object")
    return RuntimeSceneState.from_metadata(payload)


# --------------------------------------------------------------------------- #
# Association
# --------------------------------------------------------------------------- #


def _identity_association(
    constraints: SceneConstraintSet,
    snapshot: SceneSnapshot,
    occupancy: RuntimeOccupancySnapshot,
    runtime_scene_id: str,
) -> IdentityAssociation:
    static_map = constraints.world_identity.get("map_name")
    runtime_map = snapshot.world_identity.get("map_name") or (
        snapshot.road_topology.map_name or None
    )
    static_map_text = str(static_map) if static_map else None
    runtime_map_text = str(runtime_map) if runtime_map else None
    map_match: Optional[bool]
    if static_map_text is None or runtime_map_text is None:
        map_match = None
    else:
        map_match = static_map_text == runtime_map_text

    coordinate_match = constraints.coordinate_frame == snapshot.coordinate_frame

    static_endpoint = constraints.world_identity.get("carla_endpoint")
    runtime_endpoint = snapshot.world_identity.get("carla_endpoint")
    endpoint_match: Optional[bool]
    if not static_endpoint or not runtime_endpoint:
        endpoint_match = None
    else:
        endpoint_match = str(static_endpoint) == str(runtime_endpoint)

    scene_source_match = occupancy.scene_id == runtime_scene_id
    relationship = (
        "SAME_SNAPSHOT"
        if constraints.snapshot_id == snapshot.snapshot_id
        else "DISTINCT_RUNTIME_SNAPSHOT"
    )

    reasons: list[str] = []
    status = ASSOCIATION_ASSOCIATED
    if not coordinate_match:
        status = ASSOCIATION_IDENTITY_MISMATCH
        reasons.append("coordinate frame differs between constraints and snapshot")
    if map_match is False:
        status = ASSOCIATION_IDENTITY_MISMATCH
        reasons.append("map identity differs between constraints and snapshot")
    if endpoint_match is False:
        status = ASSOCIATION_IDENTITY_MISMATCH
        reasons.append("CARLA endpoint differs between constraints and snapshot")
    if not scene_source_match:
        status = (
            ASSOCIATION_SCENE_SOURCE_MISMATCH
            if status == ASSOCIATION_ASSOCIATED
            else status
        )
        reasons.append(
            "occupancy scene id does not match the runtime scene id"
        )
    if status == ASSOCIATION_ASSOCIATED and map_match is None:
        status = ASSOCIATION_UNKNOWN
        reasons.append("map identity is unavailable; scene identity is unproven")
    if status == ASSOCIATION_ASSOCIATED:
        reasons.append("coordinate frame, map and scene source agree")
    return IdentityAssociation(
        status=status,
        coordinate_frame_match=coordinate_match,
        map_name_match=map_match,
        endpoint_match=endpoint_match,
        runtime_scene_id_match=scene_source_match,
        static_snapshot_id=constraints.snapshot_id,
        runtime_snapshot_id=snapshot.snapshot_id,
        snapshot_relationship=relationship,
        static_coordinate_frame=constraints.coordinate_frame,
        runtime_coordinate_frame=snapshot.coordinate_frame,
        static_map_name=static_map_text,
        runtime_map_name=runtime_map_text,
        reasons=tuple(reasons),
    )


def _temporal_association(
    ego: EgoState,
    clock: OccupancyCaptureClock,
    occupancy: RuntimeOccupancySnapshot,
) -> TemporalAssociation:
    timestamps = tuple(
        dict.fromkeys(view.timestamp_utc for view in occupancy.views)
    )
    reasons: list[str] = []
    if not ego.available:
        status = ASSOCIATION_EGO_UNAVAILABLE
        reasons.append("no live ego pose; frame identity cannot be established")
    elif clock.frame_before is None or clock.frame_after is None:
        status = ASSOCIATION_UNKNOWN
        reasons.append("occupancy capture frame is unavailable")
    elif clock.frame_before != clock.frame_after:
        status = ASSOCIATION_TEMPORAL_MISMATCH
        reasons.append(
            "world frame advanced during occupancy capture "
            f"({clock.frame_before} -> {clock.frame_after})"
        )
    elif ego.frame is None:
        status = ASSOCIATION_UNKNOWN
        reasons.append("ego snapshot frame is unavailable")
    elif ego.frame != clock.frame_before:
        status = ASSOCIATION_TEMPORAL_MISMATCH
        reasons.append(
            f"ego frame {ego.frame} differs from occupancy frame "
            f"{clock.frame_before}"
        )
    else:
        status = ASSOCIATION_ASSOCIATED
        reasons.append("ego and occupancy capture share one world frame")
    reasons.append("observation timestamps are recorded but not used as proof")
    return TemporalAssociation(
        status=status,
        ego_frame=ego.frame,
        occupancy_frame_before=clock.frame_before,
        occupancy_frame_after=clock.frame_after,
        frames_advanced=clock.frames_advanced,
        occupancy_captured_at_utc=clock.captured_at_utc,
        observation_timestamps=timestamps,
        reasons=tuple(reasons),
    )


def _conflict_cells(
    occupancy: RuntimeOccupancySnapshot,
) -> frozenset[tuple[int, int]]:
    grid = occupancy.cells
    conflicts: set[tuple[int, int]] = set()
    for note in occupancy.merge_notes:
        duplicate = _CONFLICT_DUPLICATE_RE.search(note)
        if duplicate is not None:
            conflicts.add((int(duplicate.group("ix")), int(duplicate.group("iy"))))
            continue
        indexed = _CONFLICT_INDEX_RE.search(note)
        if indexed is not None and "conflict" in indexed.group("reason").lower():
            index = int(indexed.group("index"))
            conflicts.add((index % grid.nx, index // grid.nx))
    return frozenset(conflicts)


def _floor_association(
    candidate: CandidateConstraint,
    constraints: SceneConstraintSet,
    runtime_floor: RuntimeFloorEvidence,
    capture_plane_z_m: Optional[float],
) -> tuple[str, Optional[float], tuple[str, ...]]:
    static_z = next(
        (
            level.z_m
            for level in constraints.floor_levels
            if level.level_id == candidate.level_id
        ),
        None,
    )
    reasons: list[str] = []
    if static_z is None:
        reasons.append("candidate level is absent from the static floor model")
    if runtime_floor.status == FLOOR_EVIDENCE_MEASURED:
        if static_z is None:
            return FLOOR_UNKNOWN, None, tuple(reasons)
        if abs(runtime_floor.z_m - static_z) > _FLOOR_MEASUREMENT_TOLERANCE_M:
            reasons.append(
                "measured runtime ground height disagrees with the "
                "candidate static level"
            )
            return FLOOR_MISMATCH, static_z, tuple(reasons)
        reasons.append(
            "measured runtime ground height agrees with the candidate level"
        )
        return FLOOR_ASSOCIATED, static_z, tuple(reasons)
    if not runtime_floor.available:
        status = FLOOR_STATIC_ONLY if static_z is not None else FLOOR_UNKNOWN
        reasons.append("no independent runtime floor evidence")
        return status, static_z, tuple(reasons)
    if runtime_floor.level_id != candidate.level_id:
        reasons.append(
            "runtime floor level differs from the candidate static level"
        )
        return FLOOR_MISMATCH, static_z, tuple(reasons)
    if (
        capture_plane_z_m is not None
        and runtime_floor.z_m is not None
        and abs(capture_plane_z_m - runtime_floor.z_m) > _FLOOR_PLANE_TOLERANCE_M
    ):
        reasons.append(
            "capture plane is not on the runtime-proven candidate floor"
        )
        return FLOOR_MISMATCH, static_z, tuple(reasons)
    reasons.append("runtime floor evidence matches the candidate level")
    return FLOOR_ASSOCIATED, static_z, tuple(reasons)


def _candidate_association(
    candidate: CandidateConstraint,
    constraints: SceneConstraintSet,
    occupancy: RuntimeOccupancySnapshot,
    footprint: Any,
    capture_plane_z_m: Optional[float],
    capture_plane_source: str,
    runtime_floor: RuntimeFloorEvidence,
    identity: IdentityAssociation,
    temporal: TemporalAssociation,
    ego: EgoAssociation,
    conflicts: frozenset[tuple[int, int]],
    ego_in_dynamic_actors: bool,
    parking_envelope_pose: Optional[tuple[float, float, float]] = None,
    parking_envelope_source: Optional[str] = None,
    runtime_scene_id: Optional[str] = None,
    floor_measurement: Optional[RuntimeFloorMeasurement] = None,
    entry_trajectory: Optional[EntrySweptTrajectory] = None,
) -> CandidateOccupancyAssociation:
    x, y, z = candidate.center_world_m
    yaw_rad = math.radians(candidate.heading_deg)
    tested_status, _detail = occupancy_for_footprint(occupancy, footprint, x, y, yaw_rad)
    tested_status = _CAPTURE_STATUS_TO_RUNTIME[tested_status]

    proxy = SimpleNamespace(
        cells=occupancy.cells,
        w6=SimpleNamespace(footprint=footprint),
    )
    cells = intersected_cells(proxy, x, y, yaw_rad)
    coverage_bounds = occupancy.cells.coverage_bounds
    no_intersected_cells = False
    if cells is None:
        coverage_status = COVERAGE_OUTSIDE
        counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
        cell_tuples: list[tuple[int, int, str]] = []
        tested_status = STATE_OUTSIDE
    else:
        cell_tuples = list(cells)
        counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
        for _ix, _iy, status in cell_tuples:
            counts[status] += 1
        corners = footprint.corners(x, y, yaw_rad)
        inside = all(
            coverage_bounds[0] - _EPS <= px <= coverage_bounds[1] + _EPS
            and coverage_bounds[2] - _EPS <= py <= coverage_bounds[3] + _EPS
            for px, py in corners
        )
        coverage_status = COVERAGE_FULL if inside else COVERAGE_PARTIAL
        if not cell_tuples:
            no_intersected_cells = True
            tested_status = STATE_UNKNOWN
        elif counts[STATUS_KNOWN] > 0:
            tested_status = STATE_OCCUPIED
        elif counts[STATUS_UNKNOWN] > 0:
            tested_status = STATE_UNKNOWN
        else:
            tested_status = STATE_CLEAR_AT_TESTED_QUERY

    conflict_ids = tuple(
        f"x{ix}_y{iy}"
        for ix, iy, _status in cell_tuples
        if (ix, iy) in conflicts
    )
    known_ids = tuple(
        f"x{ix}_y{iy}" for ix, iy, status in cell_tuples if status == STATUS_KNOWN
    )
    unknown_ids = tuple(
        f"x{ix}_y{iy}"
        for ix, iy, status in cell_tuples
        if status == STATUS_UNKNOWN
    )

    floor_status, static_floor_z, floor_reasons = _floor_association(
        candidate, constraints, runtime_floor, capture_plane_z_m
    )

    issues: list[str] = list(floor_reasons) if floor_status != FLOOR_ASSOCIATED else []
    if not ego.available:
        issues.append("EGO_UNAVAILABLE")
    if identity.status != ASSOCIATION_ASSOCIATED:
        issues.append(f"IDENTITY_{identity.status}")
    if temporal.status != ASSOCIATION_ASSOCIATED:
        issues.append(f"TEMPORAL_{temporal.status}")
    if conflict_ids:
        issues.append("CONFLICT_CELL_INTERSECTED")
    if ego_in_dynamic_actors:
        issues.append("EGO_IN_OCCUPANCY_DYNAMIC_ACTORS")
    if coverage_status == COVERAGE_PARTIAL:
        issues.append("FOOTPRINT_PARTIALLY_OUTSIDE_COVERAGE")
    if no_intersected_cells:
        issues.append("NO_INTERSECTED_CELLS")
    if tested_status == STATE_UNKNOWN and coverage_status != COVERAGE_OUTSIDE:
        issues.append("UNOBSERVED_CELL_IN_FOOTPRINT")

    occupancy_status = tested_status
    if tested_status == STATE_CLEAR_AT_TESTED_QUERY:
        blockers = (
            not ego.available
            or identity.status != ASSOCIATION_ASSOCIATED
            or temporal.status != ASSOCIATION_ASSOCIATED
            or floor_status != FLOOR_ASSOCIATED
            or bool(conflict_ids)
            or ego_in_dynamic_actors
            or coverage_status != COVERAGE_FULL
        )
        if blockers:
            occupancy_status = STATE_UNKNOWN

    trusted_clear = occupancy_status == STATE_CLEAR_AT_TESTED_QUERY
    if trusted_clear:
        association_status = ASSOCIATION_ASSOCIATED
        issues = []
    elif occupancy_status == STATE_OCCUPIED and not issues:
        association_status = ASSOCIATION_ASSOCIATED
    else:
        association_status = ASSOCIATION_UNKNOWN

    envelope_status: Optional[str] = None
    envelope_known: tuple[str, ...] = ()
    envelope_unknown: tuple[str, ...] = ()
    envelope_intersected = 0
    envelope_outside = False
    envelope_trusted_clear = False
    outside_known: tuple[str, ...] = ()
    entry_clearance = ENTRY_CLEARANCE_NOT_ASSESSED
    envelope_floor: Optional[EnvelopeFloorAssessment] = None
    if parking_envelope_pose is not None:
        px, py, pyaw = parking_envelope_pose
        envelope_status, envelope_detail = occupancy_for_footprint(
            occupancy, footprint, px, py, pyaw
        )
        envelope_outside = bool(envelope_detail["outside_coverage"])
        envelope_cells = intersected_cells(proxy, px, py, pyaw)
        envelope_known: tuple[str, ...] = ()
        envelope_unknown: tuple[str, ...] = ()
        if envelope_cells is None:
            derived = SLOT_OCCUPANCY_OUTSIDE
        else:
            envelope_intersected = len(envelope_cells)
            envelope_known = tuple(
                f"x{ix}_y{iy}"
                for ix, iy, status in envelope_cells
                if status == STATUS_KNOWN
            )
            envelope_unknown = tuple(
                f"x{ix}_y{iy}"
                for ix, iy, status in envelope_cells
                if status == STATUS_UNKNOWN
            )
            if envelope_known:
                derived = SLOT_OCCUPANCY_OCCUPIED
            elif envelope_unknown:
                derived = SLOT_OCCUPANCY_UNKNOWN
            else:
                derived = SLOT_OCCUPANCY_CLEAR
        if derived != envelope_status:
            raise RuntimeError(
                "parking-envelope status disagrees with its intersected cells"
            )
        envelope_known_set = set(envelope_known)
        outside_known = tuple(
            cell for cell in known_ids if cell not in envelope_known_set
        )
        entry_clearance = ENTRY_CLEARANCE_NOT_EVALUATED
        envelope_floor = assess_envelope_floor(
            floor_measurement,
            () if envelope_cells is None else envelope_cells,
            runtime_scene_id=runtime_scene_id or occupancy.scene_id,
            occupancy_captured_at_utc=occupancy.captured_at_utc,
            expected_level_z_m=static_floor_z,
        )
        if envelope_status == SLOT_OCCUPANCY_CLEAR:
            # The same conservative association gate as the candidate query:
            # a clear envelope is trusted only when the ego/identity/temporal/
            # floor/coverage context is fully associated AND the envelope
            # floor is measured cell by cell from this capture.
            envelope_trusted_clear = (
                envelope_floor.status == ENVELOPE_FLOOR_CLEAR
                and not (
                    not ego.available
                    or identity.status != ASSOCIATION_ASSOCIATED
                    or temporal.status != ASSOCIATION_ASSOCIATED
                    or floor_status != FLOOR_ASSOCIATED
                    or bool(conflict_ids)
                    or ego_in_dynamic_actors
                    or coverage_status != COVERAGE_FULL
                )
            )

    entry_clearance_assessment: Optional[EntryClearanceAssessment] = None
    if entry_trajectory is not None:
        frame_range: Optional[tuple[int, int]] = None
        if (
            temporal.occupancy_frame_before is not None
            and temporal.occupancy_frame_after is not None
        ):
            frame_range = (
                int(temporal.occupancy_frame_before),
                int(temporal.occupancy_frame_after),
            )
        context_issues: list[str] = []
        if not ego.available:
            context_issues.append("EGO_UNAVAILABLE")
        if identity.status != ASSOCIATION_ASSOCIATED:
            context_issues.append(f"IDENTITY_{identity.status}")
        if temporal.status != ASSOCIATION_ASSOCIATED:
            context_issues.append(f"TEMPORAL_{temporal.status}")
        if floor_status != FLOOR_ASSOCIATED:
            context_issues.append(f"FLOOR_{floor_status}")
        if conflict_ids:
            context_issues.append("CONFLICT_CELL_INTERSECTED")
        if ego_in_dynamic_actors:
            context_issues.append("EGO_IN_OCCUPANCY_DYNAMIC_ACTORS")
        entry_clearance_assessment = assess_entry_clearance(
            entry_trajectory,
            occupancy,
            footprint=footprint,
            expected_constraint_candidate_key=(
                candidate.constraint_candidate_key
            ),
            expected_captured_at_utc=occupancy.captured_at_utc,
            expected_frame_range=frame_range,
            evidence_context_issues=tuple(
                dict.fromkeys(context_issues)
            ),
            ego_actor_id=(
                ego.actor_id if ego.available else None
            ),
        )
        entry_clearance = entry_clearance_assessment.status

    return CandidateOccupancyAssociation(
        constraint_candidate_key=candidate.constraint_candidate_key,
        original_candidate_id=candidate.original_candidate_id,
        candidate_status=candidate.candidate_status,
        level_id=candidate.level_id,
        query_center_world_m=(x, y, z),
        query_yaw_deg=candidate.heading_deg,
        capture_plane_z_m=capture_plane_z_m,
        capture_plane_source=capture_plane_source,
        coverage_status=coverage_status,
        coverage_bounds_used_m=tuple(coverage_bounds),
        intersected_cell_count=len(cell_tuples),
        clear_cell_count=counts[STATUS_CLEAR],
        known_obstacle_cell_count=counts[STATUS_KNOWN],
        unknown_cell_count=counts[STATUS_UNKNOWN],
        known_cell_ids=known_ids,
        unknown_cell_ids=unknown_ids,
        conflict_cell_ids=conflict_ids,
        tested_query_status=tested_status,
        occupancy_status=occupancy_status,
        trusted_clear=trusted_clear,
        static_floor_level_id=candidate.level_id if static_floor_z is not None else None,
        static_floor_z_m=static_floor_z,
        runtime_floor_status=runtime_floor.status,
        candidate_floor_association=floor_status,
        association_status=association_status,
        association_issues=tuple(dict.fromkeys(issues)),
        parking_envelope_status=envelope_status,
        parking_envelope_pose=parking_envelope_pose,
        parking_envelope_source=parking_envelope_source,
        parking_envelope_intersected_cell_count=envelope_intersected,
        parking_envelope_known_cell_ids=envelope_known,
        parking_envelope_unknown_cell_ids=envelope_unknown,
        parking_envelope_outside_coverage=envelope_outside,
        parking_envelope_trusted_clear=envelope_trusted_clear,
        outside_envelope_known_cell_ids=outside_known,
        entry_clearance_status=entry_clearance,
        entry_clearance=entry_clearance_assessment,
        parking_envelope_floor_status=(
            None if envelope_floor is None else envelope_floor.status
        ),
        parking_envelope_floor_measured_cell_count=(
            0 if envelope_floor is None else envelope_floor.measured_cell_count
        ),
        parking_envelope_floor_measured_cell_ids=(
            () if envelope_floor is None else envelope_floor.measured_cell_ids
        ),
        parking_envelope_floor_unknown_cell_ids=(
            ()
            if envelope_floor is None
            else (
                envelope_floor.unmeasured_cell_ids
                + envelope_floor.no_echo_cell_ids
                + envelope_floor.unattributed_cell_ids
                + envelope_floor.anomaly_cell_ids
                + envelope_floor.invalid_cell_ids
            )
        ),
        parking_envelope_floor_non_ground_cell_ids=(
            ()
            if envelope_floor is None
            else envelope_floor.non_ground_cell_ids
        ),
        parking_envelope_floor_measured_z_range_m=(
            None
            if envelope_floor is None
            or envelope_floor.measured_z_min_m is None
            or envelope_floor.measured_z_max_m is None
            else (
                envelope_floor.measured_z_min_m,
                envelope_floor.measured_z_max_m,
            )
        ),
        parking_envelope_floor_source=(
            None
            if envelope_floor is None
            else (
                "no runtime floor measurement supplied"
                if floor_measurement is None
                else (
                    f"{floor_measurement.method}; "
                    f"{len(floor_measurement.valid_samples)}/"
                    f"{len(floor_measurement.samples)} valid cells; "
                    f"frame {floor_measurement.frame_before}"
                )
            )
        ),
        parking_envelope_floor_reasons=(
            () if envelope_floor is None else envelope_floor.reasons
        ),
    )


def associate_runtime_scene_state(
    constraints: SceneConstraintSet,
    snapshot: SceneSnapshot,
    occupancy: RuntimeOccupancySnapshot,
    *,
    footprint: Any,
    capture_clock: OccupancyCaptureClock,
    runtime_scene_id: Optional[str] = None,
    candidate_keys: Optional[Sequence[str]] = None,
    runtime_floor_evidence: Optional[RuntimeFloorEvidence] = None,
    capture_plane_z_m: Optional[float] = None,
    capture_plane_source: str = "caller-supplied capture plane",
    dynamic_actor_ids: Sequence[object] = (),
    source_paths: Optional[Mapping[str, Optional[str]]] = None,
    parking_envelope_pose: Optional[tuple[float, float, float]] = None,
    parking_envelope_source: Optional[str] = None,
    floor_measurement: Optional[RuntimeFloorMeasurement] = None,
    entry_trajectory: Optional[EntrySweptTrajectory] = None,
    ego_state: Optional[EgoState] = None,
) -> RuntimeSceneState:
    """Associate static constraints, a live ego snapshot and occupancy.

    ``footprint`` is the query footprint; it is not copied from or into the
    candidate geometry. ``candidate_keys`` selects existing keys without
    re-deriving them.

    ``parking_envelope_pose`` places the same ``footprint`` at the production
    final parking pose (``(x, y, yaw_rad)``). The candidate-pose query is
    still recorded as discovery/entry evidence; the envelope query is the
    final-parking one. The pose applies to exactly one selected candidate.

    ``entry_trajectory`` is the selected candidate's own Approach/Alignment/
    Entry pose sequence. When supplied, the swept footprint is assessed
    against this same occupancy snapshot and recorded as an independent
    ``entry_clearance``; its status is never inferred from the envelope.

    ``ego_state`` replaces ``snapshot.ego_state`` as the ego of record when
    supplied. It exists for a frame-anchored ego recheck taken inside the
    occupancy capture's stable world frame: the temporal gate then proves the
    *supplied* ego against the capture clock with the same rules as before.
    A supplied ego is never silently swapped for the snapshot ego -- an
    unavailable recheck therefore fails closed as EGO_UNAVAILABLE instead of
    reverting to the older scene-snapshot pose.
    """

    if not isinstance(constraints, SceneConstraintSet):
        raise TypeError("constraints must be a SceneConstraintSet")
    if not isinstance(snapshot, SceneSnapshot):
        raise TypeError("snapshot must be a SceneSnapshot")
    if not isinstance(occupancy, RuntimeOccupancySnapshot):
        raise TypeError("occupancy must be a RuntimeOccupancySnapshot")
    if not isinstance(capture_clock, OccupancyCaptureClock):
        raise TypeError("capture_clock must be an OccupancyCaptureClock")
    if ego_state is not None and not isinstance(ego_state, EgoState):
        raise TypeError("ego_state must be an EgoState or None")
    if (
        ego_state is not None
        and ego_state.available
        and snapshot.ego_state.available
        and snapshot.ego_state.actor_id is not None
        and ego_state.actor_id is not None
        and int(snapshot.ego_state.actor_id) != int(ego_state.actor_id)
    ):
        # The re-anchored ego must be the same vehicle the scene snapshot
        # observed. A different live actor id means the ego identity itself
        # changed between captures; associating the new pose with the old
        # scene would fabricate a continuous ego identity.
        ego_state = _dataclass_replace(
            ego_state,
            available=False,
            errors=tuple(ego_state.errors)
            + (
                "vehicle identity changed between the scene snapshot ego "
                f"actor {snapshot.ego_state.actor_id} and the re-anchored "
                f"ego actor {ego_state.actor_id}",
            ),
        )
    if not hasattr(footprint, "corners"):
        raise TypeError("footprint must expose corners(x, y, yaw_rad)")
    _nonblank(capture_plane_source, "capture_plane_source")
    if capture_plane_z_m is not None:
        _finite(capture_plane_z_m, "capture_plane_z_m")

    map_name = str(
        snapshot.world_identity.get("map_name")
        or snapshot.road_topology.map_name
        or "unknown"
    )
    resolved_runtime_scene_id = runtime_scene_id or f"{map_name}:{snapshot.snapshot_id}"
    _nonblank(resolved_runtime_scene_id, "runtime_scene_id")

    floor_evidence = runtime_floor_evidence or _unknown_floor_evidence(
        "no independent runtime floor evidence was supplied"
    )
    if not isinstance(floor_evidence, RuntimeFloorEvidence):
        raise TypeError("runtime_floor_evidence must be RuntimeFloorEvidence")

    if candidate_keys is None:
        selected = constraints.candidates
    else:
        keys = tuple(str(key) for key in candidate_keys)
        if len(keys) != len(set(keys)):
            raise ValueError("candidate_keys must be unique")
        selected = tuple(constraints.candidate_by_key(key) for key in keys)

    if parking_envelope_pose is not None:
        if len(selected) != 1:
            raise ValueError(
                "parking_envelope_pose requires exactly one selected candidate"
            )
        pose = tuple(float(value) for value in parking_envelope_pose)
        if len(pose) != 3:
            raise ValueError("parking_envelope_pose must be (x, y, yaw_rad)")
        for value in pose:
            _finite(value, "parking_envelope_pose")
        if (
            parking_envelope_source is None
            or not str(parking_envelope_source).strip()
        ):
            raise ValueError(
                "parking_envelope_pose requires a non-blank source"
            )
        parking_envelope_pose = pose  # type: ignore[assignment]
        parking_envelope_source = str(parking_envelope_source).strip()
    elif parking_envelope_source is not None:
        raise ValueError("parking_envelope_source requires an envelope pose")

    if entry_trajectory is not None:
        if not isinstance(entry_trajectory, EntrySweptTrajectory):
            raise TypeError(
                "entry_trajectory must be an EntrySweptTrajectory"
            )
        if len(selected) != 1:
            raise ValueError(
                "entry_trajectory requires exactly one selected candidate"
            )

    identity = _identity_association(
        constraints, snapshot, occupancy, resolved_runtime_scene_id
    )
    effective_ego_state = (
        snapshot.ego_state if ego_state is None else ego_state
    )
    temporal = _temporal_association(
        effective_ego_state, capture_clock, occupancy
    )
    ego = EgoAssociation(
        available=effective_ego_state.available,
        actor_id=effective_ego_state.actor_id,
        frame=effective_ego_state.frame,
        location_xyz_m=(
            None
            if effective_ego_state.world_location is None
            else (
                effective_ego_state.world_location.x,
                effective_ego_state.world_location.y,
                effective_ego_state.world_location.z,
            )
        ),
        yaw_deg=(
            None
            if effective_ego_state.world_rotation is None
            else effective_ego_state.world_rotation.yaw_deg
        ),
        captured_at_utc=effective_ego_state.captured_at_utc,
        source=effective_ego_state.source,
        planner_start_created=False,
    )

    ego_in_dynamic_actors = False
    if effective_ego_state.available and effective_ego_state.actor_id is not None:
        ego_in_dynamic_actors = any(
            str(actor_id) == str(effective_ego_state.actor_id)
            for actor_id in dynamic_actor_ids
        )

    conflicts = _conflict_cells(occupancy)
    candidates = tuple(
        _candidate_association(
            candidate,
            constraints,
            occupancy,
            footprint,
            capture_plane_z_m,
            capture_plane_source,
            floor_evidence,
            identity,
            temporal,
            ego,
            conflicts,
            ego_in_dynamic_actors,
            parking_envelope_pose=parking_envelope_pose,
            parking_envelope_source=parking_envelope_source,
            runtime_scene_id=resolved_runtime_scene_id,
            floor_measurement=floor_measurement,
            entry_trajectory=entry_trajectory,
        )
        for candidate in selected
    )

    if not ego.available:
        association_status = ASSOCIATION_EGO_UNAVAILABLE
    elif identity.status != ASSOCIATION_ASSOCIATED:
        association_status = identity.status
    elif temporal.status != ASSOCIATION_ASSOCIATED:
        association_status = temporal.status
    elif any(
        item.association_status != ASSOCIATION_ASSOCIATED for item in candidates
    ):
        association_status = ASSOCIATION_PARTIAL
    else:
        association_status = ASSOCIATION_ASSOCIATED

    is_valid = (
        ego.available
        and identity.status == ASSOCIATION_ASSOCIATED
        and temporal.status == ASSOCIATION_ASSOCIATED
    )

    paths = dict(source_paths or {})
    occupancy_status_counts = occupancy.counts()
    occupancy_reference = OccupancyReference(
        scene_id=occupancy.scene_id,
        run_id=occupancy.source_run_id,
        captured_at_utc=occupancy.captured_at_utc,
        coverage_bounds_m=tuple(occupancy.cells.coverage_bounds),
        status_counts=occupancy_status_counts,
        observation_ids=tuple(view.observation_id for view in occupancy.views),
        declared_view_coverage_bounds_m=tuple(
            tuple(view.coverage_bounds_m) for view in occupancy.views
        ),
        merge_notes=tuple(occupancy.merge_notes),
        source_path=paths.get("occupancy"),
    )
    runtime_snapshot_reference = RuntimeSnapshotReference(
        snapshot_id=snapshot.snapshot_id,
        timestamp_utc=snapshot.timestamp_utc,
        coordinate_frame=snapshot.coordinate_frame,
        map_name=map_name,
        frame_start=snapshot.collection_status.frame_start,
        frame_end=snapshot.collection_status.frame_end,
        collection_overall=snapshot.collection_status.overall,
        ego_available=snapshot.ego_state.available,
        source_path=paths.get("runtime_snapshot"),
    )
    constraint_reference = ConstraintSetReference(
        scene_id=constraints.scene_id,
        snapshot_id=constraints.snapshot_id,
        model_id=constraints.model_id,
        timestamp_utc=constraints.timestamp_utc,
        coordinate_frame=constraints.coordinate_frame,
        source_path=paths.get("constraints"),
    )

    provenance = {
        "associator": "vln.carla.runtime_scene_state.associate_runtime_scene_state",
        "associator_version": RUNTIME_SCENE_STATE_SCHEMA_VERSION,
        "read_only": True,
        "occupancy_recomputed": False,
        "scene_constraints_rewritten": False,
        "candidate_geometry_copied": False,
        "vacancy_claimed": False,
        "coverage_evidence": (
            "snapshot.cells.coverage_bounds and intersected_cells(); "
            "ObservationView.coverage_bounds_m is recorded but not used as proof"
        ),
        "temporal_evidence": (
            "world frame before/after capture and the associated ego frame "
            "(scene-snapshot ego or frame-anchored recheck); timestamps are "
            "not used for frame consistency"
        ),
        "identity_evidence": (
            "coordinate frame, map name, endpoint and runtime scene id; "
            "static and runtime snapshot ids are not required to match"
        ),
        "floor_evidence_policy": (
            "candidate floor association never proves itself from "
            "candidate.level_z_m; runtime floor evidence must be independent"
        ),
        "ego_level_used_for_candidate_floor_association": False,
        "ego_source": (
            "scene_snapshot.ego_state"
            if ego_state is None
            else "caller-supplied frame-anchored ego recheck"
        ),
        "ego_in_dynamic_actors": ego_in_dynamic_actors,
        "dynamic_actor_count": len(tuple(dynamic_actor_ids)),
        "conflict_cell_count": len(conflicts),
        "candidate_keys": [item.constraint_candidate_key for item in candidates],
        "source_paths": {key: value for key, value in paths.items()},
        "notes": [
            "runtime association only; no target binding, task understanding "
            "or planner plan is produced"
        ],
    }

    limitations = [
        "CLEAR_AT_TESTED_QUERY describes only the intersected, tested cells; "
        "it is not a vacancy proof for the candidate or bay",
        "UNKNOWN and OUTSIDE cells are never treated as clear",
        "a distinct runtime SceneSnapshot id is allowed; identity is checked "
        "through world, coordinate and scene-source fields instead",
        "an unavailable ego pose makes the runtime state invalid; no "
        "configured or zero-velocity pose is substituted",
        "runtime floor evidence must be independent of candidate.level_z_m; "
        "STATIC_ONLY / UNKNOWN floor association blocks a trusted clear",
        "sticky cell conflicts are preserved and block CLEAR_AT_TESTED_QUERY",
        "no occupancy inference, model call, actor spawn, world tick, vehicle "
        "motion or parking session is performed by this module",
    ]
    if not effective_ego_state.available:
        limitations.append(
            "EGO_UNAVAILABLE: the live world has no ego actor, so no runtime "
            "start pose exists"
        )
    if ego_state is not None and not ego_state.available:
        limitations.append(
            "the frame-anchored ego recheck failed; the association refuses "
            "instead of reverting to the older scene-snapshot ego "
            f"({'; '.join(ego_state.errors) or 'unavailable recheck'})"
        )
    if floor_evidence.status == FLOOR_EVIDENCE_UNKNOWN:
        limitations.append(
            "runtime floor evidence is UNKNOWN; candidate floors are only "
            "associated to the static geometry model"
        )

    return RuntimeSceneState(
        schema_version=RUNTIME_SCENE_STATE_SCHEMA_VERSION,
        runtime_scene_id=resolved_runtime_scene_id,
        constraints=constraint_reference,
        runtime_snapshot=runtime_snapshot_reference,
        occupancy=occupancy_reference,
        ego=ego,
        identity_association=identity,
        temporal_association=temporal,
        runtime_floor_evidence=floor_evidence,
        candidate_associations=candidates,
        association_status=association_status,
        is_valid_runtime_state=is_valid,
        provenance=provenance,
        limitations=tuple(limitations),
    )
