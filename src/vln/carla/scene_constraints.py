"""Scene constraint extraction from an AB-03-01-02 SceneGeometryModel.

AB-03-02-01 turns the geometric scene model into a stable, serializable set of
constraints that later Task Grounding, Occupancy Association and Joint Planning
can consume. It is deliberately narrow:

* geometry constraints only -- no occupancy decision, no target binding, no
  Entry feasibility, no planner plan;
* every candidate keeps its original geometric status (``DISCOVERED`` /
  ``PARTIAL`` / ``UNKNOWN`` / ``REJECTED``); nothing is promoted;
* occupancy is never inferred: every candidate and obstacle has
  ``occupancy_status = UNKNOWN`` because no runtime occupancy snapshot is
  attached in this task;
* approach regions stay geometric evidence; ``is_executable_corridor`` is
  always false;
* candidate identities are scene-local constraint keys, never bay/slot/
  approach/entry identities.

The module is stdlib-only and reuses :mod:`vln.carla.scene_geometry` and
:mod:`vln.carla.scene_snapshot`; it does not re-implement geometry, obstacles,
occupancy or planning.
"""

from __future__ import annotations

import json
import math
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.scene_geometry import (
    APPROACH_CLEAR,
    APPROACH_LIMITED,
    APPROACH_UNKNOWN,
    CANDIDATE_DISCOVERED,
    CANDIDATE_PARTIAL,
    CANDIDATE_REJECTED,
    CANDIDATE_UNKNOWN,
    MODEL_COMPLETE,
    MODEL_INCOMPLETE,
    MODEL_PARTIAL,
    ApproachRegion,
    FloorLevelCandidate,
    GeometryObject,
    ParkingCandidate,
    SceneGeometryModel,
    SideSupport,
    SpatialRegion,
    to_scene_bounds,
    to_scene_objects,
    to_unknown_obstacles,
)

__all__ = [
    "SCENE_CONSTRAINT_SCHEMA_VERSION",
    "EXTRACTION_COMPLETE",
    "EXTRACTION_PARTIAL",
    "EXTRACTION_INCOMPLETE",
    "OCCUPANCY_UNKNOWN",
    "OCCUPANCY_NOT_EVALUATED",
    "TARGET_BINDING_NOT_BOUND",
    "ENTRY_FEASIBILITY_NOT_EVALUATED",
    "FORBIDDEN_OCCUPANCY_STATUSES",
    "ApproachConstraint",
    "CandidateConstraint",
    "SceneObstacleConstraint",
    "SceneConstraintSet",
    "extract_scene_constraints",
    "scene_constraints_from_metadata",
    "load_scene_constraints",
]

SCENE_CONSTRAINT_SCHEMA_VERSION = "1"

EXTRACTION_COMPLETE = "COMPLETE"
EXTRACTION_PARTIAL = "PARTIAL"
EXTRACTION_INCOMPLETE = "INCOMPLETE"
_EXTRACTION_STATUSES = frozenset(
    {EXTRACTION_COMPLETE, EXTRACTION_PARTIAL, EXTRACTION_INCOMPLETE}
)

OCCUPANCY_UNKNOWN = "UNKNOWN"
OCCUPANCY_NOT_EVALUATED = "NOT_EVALUATED"
_ALLOWED_OCCUPANCY_STATUSES = frozenset({OCCUPANCY_UNKNOWN, OCCUPANCY_NOT_EVALUATED})
#: Values that would be an occupancy conclusion this task must not make.
FORBIDDEN_OCCUPANCY_STATUSES = frozenset(
    {"FREE", "EMPTY", "VACANT", "OCCUPIED", "CLEAR"}
)

TARGET_BINDING_NOT_BOUND = "NOT_BOUND"
ENTRY_FEASIBILITY_NOT_EVALUATED = "NOT_EVALUATED"

_CANDIDATE_STATUSES = frozenset(
    {CANDIDATE_DISCOVERED, CANDIDATE_PARTIAL, CANDIDATE_UNKNOWN, CANDIDATE_REJECTED}
)
_APPROACH_STATUSES = frozenset(
    {APPROACH_CLEAR, APPROACH_LIMITED, APPROACH_UNKNOWN}
)
_MODEL_STATUSES = frozenset({MODEL_COMPLETE, MODEL_PARTIAL, MODEL_INCOMPLETE})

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


def _round6(value: float) -> float:
    return round(float(value), 6)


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
    if not isinstance(value, (tuple, list)):
        raise ValueError(f"{name} must be a sequence of points")
    points = tuple(
        _point2(point, f"{name}[{index}]") for index, point in enumerate(value)
    )
    if points and len(points) != 4:
        raise ValueError(f"{name} must be empty or a four-corner rectangle")
    return points


def _json_safe(value: Any) -> Any:
    if isinstance(value, Mapping):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return value


def _dedupe(values: Sequence[str]) -> tuple[str, ...]:
    seen: set[str] = set()
    ordered: list[str] = []
    for value in values:
        text = str(value)
        if text and text not in seen:
            seen.add(text)
            ordered.append(text)
    return tuple(ordered)


def _candidate_status_counts(
    candidates: Sequence["CandidateConstraint"],
) -> dict[str, int]:
    return {
        status: sum(1 for item in candidates if item.candidate_status == status)
        for status in (
            CANDIDATE_DISCOVERED,
            CANDIDATE_PARTIAL,
            CANDIDATE_UNKNOWN,
            CANDIDATE_REJECTED,
        )
    }


def _obstacle_status_counts(
    obstacles: Sequence["SceneObstacleConstraint"],
) -> dict[str, int]:
    return {
        "KNOWN_OBSTACLE": sum(
            1 for item in obstacles if item.obstacle_status == "KNOWN_OBSTACLE"
        ),
        "UNKNOWN_OBSTACLE": sum(
            1 for item in obstacles if item.obstacle_status == "UNKNOWN_OBSTACLE"
        ),
    }


def _assert_safe_occupancy(value: str, name: str) -> None:
    if value in FORBIDDEN_OCCUPANCY_STATUSES:
        raise ValueError(
            f"{name} must not claim an occupancy conclusion ({value!r}); "
            "AB-03-02-01 keeps occupancy UNKNOWN"
        )
    if value not in _ALLOWED_OCCUPANCY_STATUSES:
        raise ValueError(f"unknown {name} {value!r}")


@dataclass(frozen=True)
class ApproachConstraint:
    """Geometric approach evidence; never an executable corridor."""

    side: str
    approach_status: str
    polygon_xy_m: tuple[tuple[float, float], ...]
    depth_m: float
    width_m: float
    clear_depth_m: float
    source_candidate_id: str
    source_object_ids: tuple[str, ...]
    evidence: tuple[str, ...]
    uncertainty: tuple[str, ...]
    is_executable_corridor: bool = False
    semantic_note: str = (
        "geometric approach evidence only; not a verified executable corridor"
    )

    def __post_init__(self) -> None:
        _nonblank(self.side, "side")
        if self.approach_status not in _APPROACH_STATUSES:
            raise ValueError(f"unknown approach status {self.approach_status!r}")
        object.__setattr__(
            self, "polygon_xy_m", _polygon(self.polygon_xy_m, "polygon_xy_m")
        )
        for name in ("depth_m", "width_m", "clear_depth_m"):
            if _finite(getattr(self, name), name) < 0.0:
                raise ValueError(f"{name} must be non-negative")
        _nonblank(self.source_candidate_id, "source_candidate_id")
        if self.is_executable_corridor is not False:
            raise ValueError(
                "AB-03-02-01 must not mark an approach as an executable corridor"
            )

    def to_metadata(self) -> dict:
        return {
            "side": self.side,
            "approach_status": self.approach_status,
            "polygon_xy_m": [[_round6(x), _round6(y)] for x, y in self.polygon_xy_m],
            "depth_m": _round6(self.depth_m),
            "width_m": _round6(self.width_m),
            "clear_depth_m": _round6(self.clear_depth_m),
            "source_candidate_id": self.source_candidate_id,
            "source_object_ids": list(self.source_object_ids),
            "evidence": list(self.evidence),
            "uncertainty": list(self.uncertainty),
            "is_executable_corridor": self.is_executable_corridor,
            "semantic_note": self.semantic_note,
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "ApproachConstraint":
        return cls(
            side=str(value["side"]),
            approach_status=str(value["approach_status"]),
            polygon_xy_m=tuple(
                (float(point[0]), float(point[1]))
                for point in value.get("polygon_xy_m", ())
            ),
            depth_m=float(value["depth_m"]),
            width_m=float(value["width_m"]),
            clear_depth_m=float(value["clear_depth_m"]),
            source_candidate_id=str(value["source_candidate_id"]),
            source_object_ids=tuple(
                str(item) for item in value.get("source_object_ids", ())
            ),
            evidence=tuple(str(item) for item in value.get("evidence", ())),
            uncertainty=tuple(str(item) for item in value.get("uncertainty", ())),
            is_executable_corridor=bool(value.get("is_executable_corridor", False)),
            semantic_note=str(value.get("semantic_note", "")),
        )


def _approach_constraint(
    approach: ApproachRegion, candidate: ParkingCandidate
) -> ApproachConstraint:
    uncertainty = _dedupe(
        tuple(approach.limitations) + tuple(candidate.uncertainty)
    )
    return ApproachConstraint(
        side=approach.side,
        approach_status=approach.status,
        polygon_xy_m=approach.polygon_xy_m,
        depth_m=approach.depth_m,
        width_m=approach.width_m,
        clear_depth_m=approach.clear_depth_m,
        source_candidate_id=candidate.candidate_id,
        source_object_ids=tuple(candidate.boundary_object_ids),
        evidence=tuple(approach.evidence),
        uncertainty=uncertainty,
    )


@dataclass(frozen=True)
class CandidateConstraint:
    """One geometric candidate constraint with explicit non-claims."""

    constraint_candidate_key: str
    original_candidate_id: str
    level_id: str
    candidate_status: str
    center_world_m: tuple[float, float, float]
    heading_deg: float
    length_m: float
    width_m: float
    polygon_xy_m: tuple[tuple[float, float], ...]
    supported_sides: tuple[SideSupport, ...]
    supported_side_count: int
    physical_support_count: int
    open_side: Optional[str]
    boundary_object_ids: tuple[str, ...]
    source_object_ids: tuple[str, ...]
    source_snapshot_id: str
    source_model_id: str
    approach: Optional[ApproachConstraint]
    geometry_evidence: tuple[str, ...]
    uncertainty: tuple[str, ...]
    not_occupancy_note: str
    occupancy_status: str = OCCUPANCY_UNKNOWN
    target_binding_status: str = TARGET_BINDING_NOT_BOUND
    entry_feasibility_status: str = ENTRY_FEASIBILITY_NOT_EVALUATED
    is_effective_constraint_candidate: bool = False
    is_executable_maneuver: bool = False

    def __post_init__(self) -> None:
        _nonblank(self.constraint_candidate_key, "constraint_candidate_key")
        _nonblank(self.original_candidate_id, "original_candidate_id")
        _nonblank(self.level_id, "level_id")
        if self.candidate_status not in _CANDIDATE_STATUSES:
            raise ValueError(f"unknown candidate status {self.candidate_status!r}")
        object.__setattr__(
            self, "center_world_m", _point3(self.center_world_m, "center_world_m")
        )
        _finite(self.heading_deg, "heading_deg")
        for name in ("length_m", "width_m"):
            if _finite(getattr(self, name), name) < 0.0:
                raise ValueError(f"{name} must be non-negative")
        object.__setattr__(
            self, "polygon_xy_m", _polygon(self.polygon_xy_m, "polygon_xy_m")
        )
        supported = [
            item for item in self.supported_sides if item.support_kind != "OPEN"
        ]
        physical = [
            item
            for item in supported
            if item.support_kind in ("PHYSICAL_STRUCTURE", "DYNAMIC_VEHICLE")
        ]
        if self.supported_side_count != len(supported):
            raise ValueError(
                "supported_side_count does not match the non-OPEN supported sides"
            )
        if self.physical_support_count != len(physical):
            raise ValueError(
                "physical_support_count does not match the physical supported sides"
            )
        if not set(self.boundary_object_ids) <= set(self.source_object_ids):
            raise ValueError(
                "source_object_ids must include all boundary_object_ids"
            )
        _nonblank(self.source_snapshot_id, "source_snapshot_id")
        _nonblank(self.source_model_id, "source_model_id")
        if self.approach is not None:
            if self.approach.source_candidate_id != self.original_candidate_id:
                raise ValueError(
                    "approach source candidate does not match the candidate"
                )
        _assert_safe_occupancy(self.occupancy_status, "occupancy_status")
        if self.target_binding_status != TARGET_BINDING_NOT_BOUND:
            raise ValueError(
                "AB-03-02-01 must not bind a target; "
                f"target_binding_status must be {TARGET_BINDING_NOT_BOUND!r}"
            )
        if self.entry_feasibility_status != ENTRY_FEASIBILITY_NOT_EVALUATED:
            raise ValueError(
                "AB-03-02-01 must not evaluate Entry feasibility; "
                f"entry_feasibility_status must be "
                f"{ENTRY_FEASIBILITY_NOT_EVALUATED!r}"
            )
        expected_effective = self.candidate_status == CANDIDATE_DISCOVERED
        if bool(self.is_effective_constraint_candidate) != expected_effective:
            raise ValueError(
                "is_effective_constraint_candidate is true only for DISCOVERED"
            )
        if self.is_executable_maneuver is not False:
            raise ValueError(
                "AB-03-02-01 must not claim an executable maneuver"
            )

    @property
    def is_geometric_only(self) -> bool:
        return True

    def to_metadata(self) -> dict:
        return {
            "constraint_candidate_key": self.constraint_candidate_key,
            "original_candidate_id": self.original_candidate_id,
            "level_id": self.level_id,
            "candidate_status": self.candidate_status,
            "center_world_m": [_round6(v) for v in self.center_world_m],
            "heading_deg": _round6(self.heading_deg),
            "length_m": _round6(self.length_m),
            "width_m": _round6(self.width_m),
            "polygon_xy_m": [[_round6(x), _round6(y)] for x, y in self.polygon_xy_m],
            "supported_sides": [item.to_metadata() for item in self.supported_sides],
            "supported_side_count": self.supported_side_count,
            "physical_support_count": self.physical_support_count,
            "open_side": self.open_side,
            "boundary_object_ids": list(self.boundary_object_ids),
            "source_object_ids": list(self.source_object_ids),
            "source_snapshot_id": self.source_snapshot_id,
            "source_model_id": self.source_model_id,
            "approach": None if self.approach is None else self.approach.to_metadata(),
            "geometry_evidence": list(self.geometry_evidence),
            "uncertainty": list(self.uncertainty),
            "not_occupancy_note": self.not_occupancy_note,
            "occupancy_status": self.occupancy_status,
            "target_binding_status": self.target_binding_status,
            "entry_feasibility_status": self.entry_feasibility_status,
            "is_effective_constraint_candidate": self.is_effective_constraint_candidate,
            "is_executable_maneuver": self.is_executable_maneuver,
            "semantic_note": (
                "geometric constraint only; not an occupancy decision, bound "
                "target, Entry-feasible target or planner plan"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "CandidateConstraint":
        center = value["center_world_m"]
        return cls(
            constraint_candidate_key=str(value["constraint_candidate_key"]),
            original_candidate_id=str(value["original_candidate_id"]),
            level_id=str(value["level_id"]),
            candidate_status=str(value["candidate_status"]),
            center_world_m=(float(center[0]), float(center[1]), float(center[2])),
            heading_deg=float(value["heading_deg"]),
            length_m=float(value["length_m"]),
            width_m=float(value["width_m"]),
            polygon_xy_m=tuple(
                (float(point[0]), float(point[1]))
                for point in value.get("polygon_xy_m", ())
            ),
            supported_sides=tuple(
                SideSupport.from_metadata(item)
                for item in value.get("supported_sides", ())
            ),
            supported_side_count=int(value["supported_side_count"]),
            physical_support_count=int(value["physical_support_count"]),
            open_side=value.get("open_side"),
            boundary_object_ids=tuple(
                str(item) for item in value.get("boundary_object_ids", ())
            ),
            source_object_ids=tuple(
                str(item) for item in value.get("source_object_ids", ())
            ),
            source_snapshot_id=str(value["source_snapshot_id"]),
            source_model_id=str(value["source_model_id"]),
            approach=(
                None
                if value.get("approach") is None
                else ApproachConstraint.from_metadata(value["approach"])
            ),
            geometry_evidence=tuple(
                str(item) for item in value.get("geometry_evidence", ())
            ),
            uncertainty=tuple(str(item) for item in value.get("uncertainty", ())),
            not_occupancy_note=str(value.get("not_occupancy_note", "")),
            occupancy_status=str(value.get("occupancy_status", OCCUPANCY_UNKNOWN)),
            target_binding_status=str(
                value.get("target_binding_status", TARGET_BINDING_NOT_BOUND)
            ),
            entry_feasibility_status=str(
                value.get("entry_feasibility_status", ENTRY_FEASIBILITY_NOT_EVALUATED)
            ),
            is_effective_constraint_candidate=bool(
                value.get("is_effective_constraint_candidate", False)
            ),
            is_executable_maneuver=bool(value.get("is_executable_maneuver", False)),
        )


@dataclass(frozen=True)
class SceneObstacleConstraint:
    """Obstacle geometry reused from ``to_unknown_obstacles``.

    Geometry may be known (``geometry_status=COMPLETE``) while occupancy stays
    ``UNKNOWN_OBSTACLE``; the two are never conflated.
    """

    obstacle_id: str
    source_geometry_id: str
    source_kind: str
    source_object_id: str
    name: str
    kind: str
    geometry_status: str
    obstacle_status: str
    x_span_m: tuple[float, float]
    y_span_m: tuple[float, float]
    z_span_m: tuple[float, float]
    bbox_rotation_deg: tuple[float, float, float]
    ray_confirmed: bool
    source_path: str
    source_pointer: str
    level_ids: tuple[str, ...]
    note: str
    occupancy_status: str = OCCUPANCY_UNKNOWN

    def __post_init__(self) -> None:
        _nonblank(self.obstacle_id, "obstacle_id")
        _nonblank(self.source_geometry_id, "source_geometry_id")
        _nonblank(self.source_kind, "source_kind")
        _nonblank(self.source_object_id, "source_object_id")
        if self.obstacle_status not in ("KNOWN_OBSTACLE", "UNKNOWN_OBSTACLE"):
            raise ValueError(f"unknown obstacle status {self.obstacle_status!r}")
        for name in ("x_span_m", "y_span_m", "z_span_m"):
            values = getattr(self, name)
            if len(values) != 2:
                raise ValueError(f"{name} must have two values")
            _finite(values[0], f"{name}[0]")
            _finite(values[1], f"{name}[1]")
        if self.x_span_m[0] >= self.x_span_m[1]:
            raise ValueError("x_span_m must be ordered")
        if self.y_span_m[0] >= self.y_span_m[1]:
            raise ValueError("y_span_m must be ordered")
        if self.z_span_m[0] > self.z_span_m[1]:
            raise ValueError("z_span_m must be ordered")
        if len(self.bbox_rotation_deg) != 3:
            raise ValueError("bbox_rotation_deg must have three values")
        if type(self.ray_confirmed) is not bool:
            raise ValueError("ray_confirmed must be a bool")
        if self.obstacle_status == "UNKNOWN_OBSTACLE" and self.ray_confirmed:
            raise ValueError("UNKNOWN_OBSTACLE cannot be ray-confirmed")
        _assert_safe_occupancy(self.occupancy_status, "occupancy_status")

    def to_metadata(self) -> dict:
        return {
            "obstacle_id": self.obstacle_id,
            "source_geometry_id": self.source_geometry_id,
            "source_kind": self.source_kind,
            "source_object_id": self.source_object_id,
            "name": self.name,
            "kind": self.kind,
            "geometry_status": self.geometry_status,
            "obstacle_status": self.obstacle_status,
            "x_span_m": [_round6(v) for v in self.x_span_m],
            "y_span_m": [_round6(v) for v in self.y_span_m],
            "z_span_m": [_round6(v) for v in self.z_span_m],
            "bbox_rotation_deg": [_round6(v) for v in self.bbox_rotation_deg],
            "bbox_rotation_order": "yaw,pitch,roll (degrees)",
            "ray_confirmed": self.ray_confirmed,
            "source_path": self.source_path,
            "source_pointer": self.source_pointer,
            "level_ids": list(self.level_ids),
            "note": self.note,
            "occupancy_status": self.occupancy_status,
            "semantic_note": (
                "geometry constraint only; obstacle occupancy is not assessed"
            ),
        }

    @classmethod
    def from_metadata(cls, value: Mapping) -> "SceneObstacleConstraint":
        return cls(
            obstacle_id=str(value["obstacle_id"]),
            source_geometry_id=str(value["source_geometry_id"]),
            source_kind=str(value["source_kind"]),
            source_object_id=str(value["source_object_id"]),
            name=str(value.get("name", "")),
            kind=str(value.get("kind", "")),
            geometry_status=str(value.get("geometry_status", "UNKNOWN")),
            obstacle_status=str(value["obstacle_status"]),
            x_span_m=(float(value["x_span_m"][0]), float(value["x_span_m"][1])),
            y_span_m=(float(value["y_span_m"][0]), float(value["y_span_m"][1])),
            z_span_m=(float(value["z_span_m"][0]), float(value["z_span_m"][1])),
            bbox_rotation_deg=tuple(
                float(item) for item in value.get("bbox_rotation_deg", (0.0, 0.0, 0.0))
            ),
            ray_confirmed=bool(value.get("ray_confirmed", False)),
            source_path=str(value.get("source_path", "")),
            source_pointer=str(value.get("source_pointer", "")),
            level_ids=tuple(str(item) for item in value.get("level_ids", ())),
            note=str(value.get("note", "")),
            occupancy_status=str(value.get("occupancy_status", OCCUPANCY_UNKNOWN)),
        )


@dataclass(frozen=True)
class SceneConstraintSet:
    """Stable, serializable geometry constraint set for one scene model."""

    schema_version: str
    scene_id: str
    snapshot_id: str
    model_id: str
    model_status: str
    timestamp_utc: str
    coordinate_frame: str
    units: dict
    world_identity: dict
    floor_levels: tuple[FloorLevelCandidate, ...]
    dominant_level_id: Optional[str]
    ego_level_association: str
    ego_level_id: Optional[str]
    candidates: tuple[CandidateConstraint, ...]
    candidate_status_counts: dict
    static_obstacles: tuple[SceneObstacleConstraint, ...]
    dynamic_obstacles: tuple[SceneObstacleConstraint, ...]
    obstacle_status_counts: dict
    geometry_complete_obstacle_count: int
    open_regions: tuple[SpatialRegion, ...]
    relation_summary: dict
    scene_bounds_summary: dict
    extraction_status: str
    extraction_reasons: tuple[str, ...]
    source_provenance: dict
    limitations: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.schema_version != SCENE_CONSTRAINT_SCHEMA_VERSION:
            raise ValueError("unexpected scene-constraint schema version")
        _nonblank(self.scene_id, "scene_id")
        _nonblank(self.snapshot_id, "snapshot_id")
        _nonblank(self.model_id, "model_id")
        _nonblank(self.timestamp_utc, "timestamp_utc")
        _nonblank(self.coordinate_frame, "coordinate_frame")
        if self.model_status not in _MODEL_STATUSES:
            raise ValueError(f"unknown model status {self.model_status!r}")
        if self.extraction_status not in _EXTRACTION_STATUSES:
            raise ValueError(
                f"unknown extraction status {self.extraction_status!r}"
            )
        keys = [item.constraint_candidate_key for item in self.candidates]
        if len(keys) != len(set(keys)):
            raise ValueError("constraint candidate keys must be unique")
        for item in self.candidates:
            if item.source_snapshot_id != self.snapshot_id:
                raise ValueError("candidate source snapshot does not match the set")
            if item.source_model_id != self.model_id:
                raise ValueError("candidate source model does not match the set")
        expected_candidate_counts = _candidate_status_counts(self.candidates)
        if dict(self.candidate_status_counts) != expected_candidate_counts:
            raise ValueError("candidate_status_counts do not match the candidates")
        obstacles = tuple(self.static_obstacles) + tuple(self.dynamic_obstacles)
        expected_obstacle_counts = _obstacle_status_counts(obstacles)
        if dict(self.obstacle_status_counts) != expected_obstacle_counts:
            raise ValueError("obstacle_status_counts do not match the obstacles")
        complete_obstacles = sum(
            1 for item in obstacles if item.geometry_status == "COMPLETE"
        )
        if self.geometry_complete_obstacle_count != complete_obstacles:
            raise ValueError(
                "geometry_complete_obstacle_count does not match the obstacles"
            )
        if (
            self.extraction_status == EXTRACTION_COMPLETE
            and self.model_status != MODEL_COMPLETE
        ):
            raise ValueError(
                "extraction cannot be COMPLETE when the source model is not COMPLETE"
            )
        if self.extraction_status == EXTRACTION_COMPLETE and (
            not self.floor_levels or not self.candidates
        ):
            raise ValueError(
                "extraction COMPLETE requires floor levels and candidate constraints"
            )
        if (
            self.extraction_status == EXTRACTION_INCOMPLETE
            and self.model_status == MODEL_COMPLETE
        ):
            raise ValueError(
                "a COMPLETE model cannot produce an INCOMPLETE extraction"
            )
        if self.dominant_level_id is not None:
            level_ids = {item.level_id for item in self.floor_levels}
            if self.dominant_level_id not in level_ids:
                raise ValueError("dominant_level_id is not a detected floor level")

    @property
    def candidate_count(self) -> int:
        return len(self.candidates)

    @property
    def effective_candidate_count(self) -> int:
        return sum(
            1 for item in self.candidates if item.is_effective_constraint_candidate
        )

    @property
    def obstacle_count(self) -> int:
        return len(self.static_obstacles) + len(self.dynamic_obstacles)

    @property
    def open_region_count(self) -> int:
        return len(self.open_regions)

    def candidate_by_key(self, key: str) -> CandidateConstraint:
        for item in self.candidates:
            if item.constraint_candidate_key == key:
                return item
        raise KeyError(key)

    def effective_candidates(self) -> tuple[CandidateConstraint, ...]:
        return tuple(
            item
            for item in self.candidates
            if item.is_effective_constraint_candidate
        )

    def to_metadata(self) -> dict:
        return {
            "schema_version": self.schema_version,
            "scene_id": self.scene_id,
            "snapshot_id": self.snapshot_id,
            "model_id": self.model_id,
            "model_status": self.model_status,
            "timestamp_utc": self.timestamp_utc,
            "coordinate_frame": self.coordinate_frame,
            "units": _json_safe(self.units),
            "world_identity": _json_safe(self.world_identity),
            "floor_levels": [item.to_metadata() for item in self.floor_levels],
            "dominant_level_id": self.dominant_level_id,
            "ego_level_association": self.ego_level_association,
            "ego_level_id": self.ego_level_id,
            "candidates": [item.to_metadata() for item in self.candidates],
            "candidate_status_counts": _json_safe(self.candidate_status_counts),
            "candidate_count": self.candidate_count,
            "effective_candidate_count": self.effective_candidate_count,
            "static_obstacles": [
                item.to_metadata() for item in self.static_obstacles
            ],
            "dynamic_obstacles": [
                item.to_metadata() for item in self.dynamic_obstacles
            ],
            "obstacle_status_counts": _json_safe(self.obstacle_status_counts),
            "obstacle_count": self.obstacle_count,
            "geometry_complete_obstacle_count": self.geometry_complete_obstacle_count,
            "open_regions": [item.to_metadata() for item in self.open_regions],
            "open_region_count": self.open_region_count,
            "relation_summary": _json_safe(self.relation_summary),
            "scene_bounds_summary": _json_safe(self.scene_bounds_summary),
            "extraction_status": self.extraction_status,
            "extraction_reasons": list(self.extraction_reasons),
            "source_provenance": _json_safe(self.source_provenance),
            "limitations": list(self.limitations),
            "semantic_note": (
                "geometry constraints only; occupancy, target binding, Entry "
                "feasibility and planner plans are not produced"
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
    def from_metadata(cls, value: Mapping) -> "SceneConstraintSet":
        schema = str(value.get("schema_version"))
        if schema != SCENE_CONSTRAINT_SCHEMA_VERSION:
            raise ValueError(
                f"unsupported scene-constraint schema {schema!r}; expected "
                f"{SCENE_CONSTRAINT_SCHEMA_VERSION!r}"
            )
        return cls(
            schema_version=schema,
            scene_id=str(value["scene_id"]),
            snapshot_id=str(value["snapshot_id"]),
            model_id=str(value["model_id"]),
            model_status=str(value["model_status"]),
            timestamp_utc=str(value["timestamp_utc"]),
            coordinate_frame=str(value["coordinate_frame"]),
            units=dict(value.get("units", {})),
            world_identity=dict(value.get("world_identity", {})),
            floor_levels=tuple(
                FloorLevelCandidate.from_metadata(item)
                for item in value.get("floor_levels", ())
            ),
            dominant_level_id=value.get("dominant_level_id"),
            ego_level_association=str(
                value.get("ego_level_association", "UNKNOWN")
            ),
            ego_level_id=value.get("ego_level_id"),
            candidates=tuple(
                CandidateConstraint.from_metadata(item)
                for item in value.get("candidates", ())
            ),
            candidate_status_counts=dict(value.get("candidate_status_counts", {})),
            static_obstacles=tuple(
                SceneObstacleConstraint.from_metadata(item)
                for item in value.get("static_obstacles", ())
            ),
            dynamic_obstacles=tuple(
                SceneObstacleConstraint.from_metadata(item)
                for item in value.get("dynamic_obstacles", ())
            ),
            obstacle_status_counts=dict(value.get("obstacle_status_counts", {})),
            geometry_complete_obstacle_count=int(
                value.get("geometry_complete_obstacle_count", 0)
            ),
            open_regions=tuple(
                SpatialRegion.from_metadata(item)
                for item in value.get("open_regions", ())
            ),
            relation_summary=dict(value.get("relation_summary", {})),
            scene_bounds_summary=dict(value.get("scene_bounds_summary", {})),
            extraction_status=str(value.get("extraction_status", EXTRACTION_INCOMPLETE)),
            extraction_reasons=tuple(
                str(item) for item in value.get("extraction_reasons", ())
            ),
            source_provenance=dict(value.get("source_provenance", {})),
            limitations=tuple(str(item) for item in value.get("limitations", ())),
        )


def scene_constraints_from_metadata(value: Mapping) -> SceneConstraintSet:
    return SceneConstraintSet.from_metadata(value)


def load_scene_constraints(path: str | Path) -> SceneConstraintSet:
    source = Path(path)
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot read scene constraints {source}: {exc}") from exc
    return SceneConstraintSet.from_metadata(payload)


# --------------------------------------------------------------------------- #
# Extraction
# --------------------------------------------------------------------------- #


def _candidate_identity_key(
    model: SceneGeometryModel, candidate: ParkingCandidate
) -> str:
    config_hash = str(model.source_provenance.get("config_hash", "") or "").strip()
    config_component = config_hash[:12] if config_hash else model.model_id
    return (
        f"scene-candidate:{model.snapshot_id}:{config_component}:"
        f"{candidate.candidate_id}"
    )


def _candidate_constraint(
    model: SceneGeometryModel,
    candidate: ParkingCandidate,
) -> CandidateConstraint:
    approach = (
        None
        if candidate.approach is None
        else _approach_constraint(candidate.approach, candidate)
    )
    source_ids = _dedupe(
        tuple(candidate.boundary_object_ids)
        + tuple(
            object_id
            for support in candidate.supported_sides
            for object_id in support.object_ids
        )
    )
    return CandidateConstraint(
        constraint_candidate_key=_candidate_identity_key(model, candidate),
        original_candidate_id=candidate.candidate_id,
        level_id=candidate.level_id,
        candidate_status=candidate.status,
        center_world_m=tuple(candidate.center_world_m),
        heading_deg=candidate.heading_deg,
        length_m=candidate.length_m,
        width_m=candidate.width_m,
        polygon_xy_m=candidate.polygon_xy_m,
        supported_sides=candidate.supported_sides,
        supported_side_count=candidate.supported_side_count,
        physical_support_count=candidate.physical_support_count,
        open_side=candidate.open_side,
        boundary_object_ids=candidate.boundary_object_ids,
        source_object_ids=source_ids,
        source_snapshot_id=candidate.source_snapshot_id,
        source_model_id=model.model_id,
        approach=approach,
        geometry_evidence=candidate.evidence,
        uncertainty=candidate.uncertainty,
        not_occupancy_note=candidate.not_occupancy_note,
        occupancy_status=OCCUPANCY_UNKNOWN,
        target_binding_status=TARGET_BINDING_NOT_BOUND,
        entry_feasibility_status=ENTRY_FEASIBILITY_NOT_EVALUATED,
        is_effective_constraint_candidate=(
            candidate.status == CANDIDATE_DISCOVERED
        ),
        is_executable_maneuver=False,
    )


def _obstacle_constraint(
    obstacle: Any,
    objects_by_id: Mapping[str, GeometryObject],
) -> SceneObstacleConstraint:
    source = objects_by_id.get(str(obstacle.object_id))
    if source is None:
        source_kind = "UNKNOWN"
        source_object_id = str(obstacle.object_id)
        geometry_status = "UNKNOWN"
        kind = ""
        level_ids: tuple[str, ...] = ()
    else:
        source_kind = source.source_kind
        source_object_id = source.source_object_id
        geometry_status = source.status
        kind = source.kind
        level_ids = tuple(
            sorted(
                {
                    classification.level_id
                    for classification in source.level_classifications
                    if classification.blocks_vehicle_body is True
                }
            )
        )
    return SceneObstacleConstraint(
        obstacle_id=str(obstacle.object_id),
        source_geometry_id=str(obstacle.object_id),
        source_kind=source_kind,
        source_object_id=source_object_id,
        name=str(obstacle.name),
        kind=kind,
        geometry_status=geometry_status,
        obstacle_status=str(obstacle.status),
        x_span_m=tuple(float(v) for v in obstacle.x_span_m),
        y_span_m=tuple(float(v) for v in obstacle.y_span_m),
        z_span_m=tuple(float(v) for v in obstacle.z_span_m),
        bbox_rotation_deg=tuple(float(v) for v in obstacle.bbox_rotation_deg),
        ray_confirmed=bool(obstacle.ray_confirmed),
        source_path=str(obstacle.source_path),
        source_pointer=str(obstacle.source_pointer),
        level_ids=level_ids,
        note=str(obstacle.note),
        occupancy_status=OCCUPANCY_UNKNOWN,
    )


def _relation_summary(model: SceneGeometryModel) -> dict:
    by_relation = Counter(item.relation for item in model.relations)
    by_vertical = Counter(item.vertical_relation for item in model.relations)
    return {
        "total": len(model.relations),
        "by_relation": dict(sorted(by_relation.items())),
        "by_vertical_relation": dict(sorted(by_vertical.items())),
        "source": "SceneGeometryModel.relations (referenced, not copied)",
    }


def _scene_bounds_summary(model: SceneGeometryModel) -> dict:
    bounds = to_scene_bounds(model)
    dominant_count = (
        0
        if model.dominant_level_id is None
        else len(to_scene_objects(model, level_id=model.dominant_level_id))
    )
    return {
        "snapshot_id": bounds.get("snapshot_id"),
        "dominant_level_id": bounds.get("dominant_level_id"),
        "ego_level_association": bounds.get("ego_level_association"),
        "ego_level_id": bounds.get("ego_level_id"),
        "floor_level_ids": [
            item.get("level_id") for item in bounds.get("floor_levels", ())
        ],
        "structural_object_count": len(bounds.get("structural_objects", ())),
        "region_count": len(bounds.get("regions", ())),
        "scene_object_count": len(to_scene_objects(model)),
        "dominant_level_scene_object_count": dominant_count,
        "source": "to_scene_bounds()/to_scene_objects() from scene_geometry",
    }


def _extraction_status(
    model: SceneGeometryModel,
    candidates: Sequence[CandidateConstraint],
    obstacles: Sequence[SceneObstacleConstraint],
) -> tuple[str, tuple[str, ...]]:
    reasons: list[str] = []
    if model.model_status == MODEL_INCOMPLETE or not model.floor_levels:
        if model.model_status == MODEL_INCOMPLETE:
            reasons.append("source model status is INCOMPLETE")
        if not model.floor_levels:
            reasons.append("no floor level candidate detected")
        return EXTRACTION_INCOMPLETE, tuple(reasons)

    status = EXTRACTION_COMPLETE
    if model.model_status == MODEL_PARTIAL:
        status = EXTRACTION_PARTIAL
        reasons.append("source model status is PARTIAL")
    if not candidates:
        status = EXTRACTION_PARTIAL
        reasons.append("no geometric parking candidate found")
    if not obstacles:
        status = EXTRACTION_PARTIAL
        reasons.append("no obstacle constraint extracted")
    incomplete_obstacles = [
        item for item in obstacles if item.geometry_status != "COMPLETE"
    ]
    if incomplete_obstacles:
        status = EXTRACTION_PARTIAL
        reasons.append(
            f"{len(incomplete_obstacles)} obstacle(s) have UNKNOWN/PARTIAL "
            "source geometry"
        )
    non_discovered = [
        item for item in candidates if item.candidate_status != CANDIDATE_DISCOVERED
    ]
    if non_discovered:
        reasons.append(
            f"{len(non_discovered)} candidate(s) are PARTIAL/UNKNOWN/REJECTED; "
            "their status is preserved and they are not effective constraints"
        )
    if model.ego_level_association != "ASSOCIATED":
        reasons.append(
            "ego level association is UNKNOWN in the source model"
        )
    if not reasons:
        reasons.append("all geometry constraints extracted from a COMPLETE model")
    return status, tuple(dict.fromkeys(reasons))


def _limitations(
    model: SceneGeometryModel, candidates: Sequence[CandidateConstraint]
) -> tuple[str, ...]:
    items: list[str] = list(model.limitations)
    items.extend(
        (
            "AB-03-02-01 extracts geometry constraints only; it does not assess "
            "occupancy, bind a target, evaluate Entry feasibility or produce a "
            "planner plan",
            "every candidate occupancy_status is UNKNOWN; no "
            "RuntimeOccupancySnapshot was attached",
            "approach constraints are geometric evidence, not verified executable "
            "corridors",
            "a DISCOVERED candidate is a geometric candidate, not a confirmed "
            "parking target or a bound target",
            "constraint candidate keys are scene-local identities, not "
            "bay/slot/approach/entry identities",
            "static obstacle geometry does not represent live dynamic obstacle "
            "state",
        )
    )
    if not candidates:
        items.append(
            "no geometric parking candidate was found; the constraint set has no "
            "candidate constraints"
        )
    if model.ego_level_association != "ASSOCIATED":
        items.append(
            "the source snapshot has no associated ego level; ego-level "
            "association is UNKNOWN"
        )
    if len(model.floor_levels) > 1:
        items.append(
            "multiple floor levels are present; the dominant level is a candidate, "
            "not a confirmed floor"
        )
    return _dedupe(items)


def extract_scene_constraints(
    model: SceneGeometryModel,
    *,
    scene_id: Optional[str] = None,
    source_model_path: Optional[str] = None,
) -> SceneConstraintSet:
    """Convert one SceneGeometryModel into a stable geometry constraint set."""

    if not isinstance(model, SceneGeometryModel):
        raise TypeError("model must be a SceneGeometryModel")
    map_name = str(model.world_identity.get("map_name", "") or "").strip()
    resolved_scene_id = scene_id or f"{map_name or 'unknown'}:{model.snapshot_id}"
    _nonblank(resolved_scene_id, "scene_id")
    candidates = tuple(
        _candidate_constraint(model, item) for item in model.candidates
    )
    objects_by_id = {item.geometry_id: item for item in model.objects}
    obstacle_source = tuple(
        _obstacle_constraint(item, objects_by_id)
        for item in to_unknown_obstacles(model)
    )
    # The ego is the subject of the task, not an obstacle constraint.
    obstacle_source = tuple(
        item for item in obstacle_source if item.source_kind != "EGO"
    )
    static_obstacles = tuple(
        item for item in obstacle_source if item.source_kind != "ACTOR"
    )
    dynamic_obstacles = tuple(
        item for item in obstacle_source if item.source_kind == "ACTOR"
    )
    obstacles = static_obstacles + dynamic_obstacles

    extraction_status, extraction_reasons = _extraction_status(
        model, candidates, obstacles
    )
    config_hash = str(model.source_provenance.get("config_hash", "") or "").strip()
    provenance = {
        "extractor": "vln.carla.scene_constraints.extract_scene_constraints",
        "extractor_version": SCENE_CONSTRAINT_SCHEMA_VERSION,
        "source_model_id": model.model_id,
        "source_model_schema_version": model.schema_version,
        "source_snapshot_id": model.snapshot_id,
        "source_model_path": source_model_path,
        "source_model_status": model.model_status,
        "config_hash": config_hash or None,
        "identity_rule": (
            "constraint candidate key = scene-candidate:<snapshot_id>:"
            "<model config or model_id>:<original candidate_id>"
        ),
        "read_only": True,
        "carla_connected": False,
        "occupancy_assessed": False,
        "target_binding_performed": False,
        "entry_feasibility_evaluated": False,
        "planner_plan_generated": False,
        "production_bay_slot_identity_created": False,
        "notes": (
            "geometry constraints derived from SceneGeometryModel; no occupancy, "
            "binding, Entry feasibility or planner plan is produced",
        ),
    }
    return SceneConstraintSet(
        schema_version=SCENE_CONSTRAINT_SCHEMA_VERSION,
        scene_id=resolved_scene_id,
        snapshot_id=model.snapshot_id,
        model_id=model.model_id,
        model_status=model.model_status,
        timestamp_utc=model.timestamp_utc,
        coordinate_frame=model.coordinate_frame,
        units=dict(model.units),
        world_identity=dict(model.world_identity),
        floor_levels=tuple(model.floor_levels),
        dominant_level_id=model.dominant_level_id,
        ego_level_association=model.ego_level_association,
        ego_level_id=model.ego_level_id,
        candidates=candidates,
        candidate_status_counts=_candidate_status_counts(candidates),
        static_obstacles=static_obstacles,
        dynamic_obstacles=dynamic_obstacles,
        obstacle_status_counts=_obstacle_status_counts(obstacles),
        geometry_complete_obstacle_count=sum(
            1 for item in obstacles if item.geometry_status == "COMPLETE"
        ),
        open_regions=tuple(model.regions),
        relation_summary=_relation_summary(model),
        scene_bounds_summary=_scene_bounds_summary(model),
        extraction_status=extraction_status,
        extraction_reasons=extraction_reasons,
        source_provenance=provenance,
        limitations=_limitations(model, candidates),
    )
