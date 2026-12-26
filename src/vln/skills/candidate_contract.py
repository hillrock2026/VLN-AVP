"""CAP-17.02-03-01: final candidate -> SkillContract consistency record.

The final planning candidate is the authority for the APPROACH / ALIGNMENT /
ENTRY parameters and for the EntryRoute geometry. This module defines the
canonical, immutable record that the composer attaches to the production graph
and that :class:`~vln.skills.validator.SkillGraphValidator` independently
re-checks.

Two identities are kept separate on purpose:

* ``EntryRouteGeometry.canonical_sha256`` - geometry only (ordered waypoints,
  headings, staging/entry poses, connector family, turn radius, direction);
* ``CandidateProvenance`` - candidate identity, generation round, parent
  candidates, regeneration strategy, scene/ego/occupancy/target evidence.

No planner, runtime, CARLA or Kernel call is made here.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.parking.entry import EntryRouteSegment, entry_route_hash

__all__ = [
    "CANDIDATE_CONTRACT_SCHEMA",
    "EntryRouteGeometry",
    "ApproachParameters",
    "AlignmentParameters",
    "EntryParameters",
    "CandidateProvenance",
    "CandidateContract",
    "NODE_PARAMETER_SETS",
    "node_parameter_names",
]

CANDIDATE_CONTRACT_SCHEMA = "vln.skills.candidate_contract.v1"

#: Which candidate parameter groups a graph node must carry. The planning
#: node carries the full triple so a planning-only graph still proves all
#: three contracts; motion/verification nodes carry their own group.
NODE_PARAMETER_SETS: Mapping[str, tuple[str, ...]] = {
    "plan_approach": ("approach", "alignment", "entry"),
    "plan_connector": ("approach",),
    "execute_approach": ("approach",),
    "align_vehicle": ("alignment",),
    "verify_alignment": ("alignment",),
    "enter_bay": ("entry",),
    "verify_entry": ("entry",),
    "refine_pose": ("entry",),
}

_SKILL_PARAMETER_SETS: tuple[tuple[str, tuple[str, ...]], ...] = (
    ("vln.approach.", ("approach", "alignment", "entry")),
    ("vln.connector.", ("approach",)),
    ("vln.motion.alignment", ("alignment",)),
    ("vln.verification.alignment", ("alignment",)),
    ("vln.motion.entry", ("entry",)),
    ("vln.verification.entry", ("entry",)),
    ("vln.motion.refinement", ("entry",)),
)


def node_parameter_names(
    node_id: str, skill_id: Optional[str] = None
) -> tuple[str, ...]:
    """Return the candidate parameter groups one node must carry."""

    names = NODE_PARAMETER_SETS.get(node_id)
    if names is not None:
        return names
    if skill_id is not None:
        for prefix, candidate_names in _SKILL_PARAMETER_SETS:
            if skill_id == prefix or skill_id.startswith(prefix):
                return candidate_names
    return ()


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


def _point(value: Sequence[float], name: str) -> tuple[float, float]:
    if len(value) != 2:
        raise ValueError(f"{name} must be (x, y)")
    return (_finite(value[0], f"{name}.x"), _finite(value[1], f"{name}.y"))


def _pose(value: Sequence[float], name: str) -> tuple[float, float, float]:
    if len(value) != 3:
        raise ValueError(f"{name} must be (x, y, yaw)")
    return (
        _finite(value[0], f"{name}.x"),
        _finite(value[1], f"{name}.y"),
        _finite(value[2], f"{name}.yaw"),
    )


def _round(value: Optional[float], digits: int = 6) -> Optional[float]:
    return None if value is None else round(float(value), digits)


def _point_close(a: Sequence[float], b: Sequence[float], tol: float = 1e-6) -> bool:
    return len(a) == len(b) and all(
        abs(float(x) - float(y)) <= tol for x, y in zip(a, b)
    )


def _pose_close(a: Sequence[float], b: Sequence[float], tol: float = 1e-6) -> bool:
    return _point_close(a, b, tol)


@dataclass(frozen=True)
class EntryRouteGeometry:
    """Canonical, ordered EntryRoute geometry used by the contract."""

    bay_id: str
    slot_node_id: str
    approach_node_id: str
    route_id: str
    route_source: str
    geometry_status: str
    points: tuple[tuple[float, float], ...]
    cumulative: tuple[float, ...]
    segments: tuple[EntryRouteSegment, ...]
    start_pose: tuple[float, float, float]
    target_pose: tuple[float, float]
    target_heading_rad: float
    waypoints: tuple[tuple[float, float, float], ...]
    production_route_hash: str
    connector_family: str
    turn_radius_m: Optional[float]
    entry_direction_deg: float
    entry_xy: tuple[float, float]
    turn_radius_source: str = "route_audit_minimum_radius"

    def __post_init__(self) -> None:
        for name in (
            "bay_id",
            "slot_node_id",
            "approach_node_id",
            "route_id",
            "route_source",
            "geometry_status",
            "production_route_hash",
            "connector_family",
        ):
            _nonblank(getattr(self, name), name)
        if len(self.points) < 2:
            raise ValueError("EntryRoute needs at least two points")
        if len(self.cumulative) != len(self.points):
            raise ValueError("EntryRoute points/cumulative are inconsistent")
        if len(self.waypoints) != len(self.points):
            raise ValueError("EntryRoute waypoints/points are inconsistent")
        if not self.segments:
            raise ValueError("EntryRoute needs at least one segment")
        _pose(self.start_pose, "start_pose")
        _point(self.target_pose, "target_pose")
        _finite(self.target_heading_rad, "target_heading_rad")
        _point(self.entry_xy, "entry_xy")
        _finite(self.entry_direction_deg, "entry_direction_deg")
        if self.turn_radius_m is not None and self.turn_radius_m <= 0.0:
            raise ValueError("turn_radius_m must be positive when present")
        for point in self.points:
            _point(point, "point")
        for waypoint in self.waypoints:
            _pose(waypoint, "waypoint")

    @classmethod
    def from_entry_route(
        cls,
        route: Any,
        *,
        connector_family: str,
        turn_radius_m: Optional[float],
        entry_direction_deg: float,
        entry_xy: Sequence[float],
        turn_radius_source: str = "route_audit_minimum_radius",
    ) -> "EntryRouteGeometry":
        """Read one production ``EntryRoute``; never re-plan or smooth it."""

        for name in (
            "bay_id",
            "slot_node_id",
            "approach_node_id",
            "route_id",
            "route_hash",
            "points",
            "cumulative",
            "segments",
            "start_pose",
            "target_pose",
            "target_heading_rad",
            "source",
            "geometry_status",
            "tangent_at_s",
        ):
            if not hasattr(route, name):
                raise ValueError(f"EntryRoute is missing {name!r}")
        points = tuple(
            (float(point[0]), float(point[1])) for point in route.points
        )
        cumulative = tuple(float(value) for value in route.cumulative)
        waypoints: list[tuple[float, float, float]] = []
        for index, (x, y) in enumerate(points):
            if index == 0:
                heading = float(route.start_pose[2])
            else:
                heading = float(route.tangent_at_s(cumulative[index]))
            if index == len(points) - 1:
                heading = float(route.target_heading_rad)
            waypoints.append((float(x), float(y), heading))
        return cls(
            bay_id=str(route.bay_id),
            slot_node_id=str(route.slot_node_id),
            approach_node_id=str(route.approach_node_id),
            route_id=str(route.route_id),
            route_source=str(route.source),
            geometry_status=str(route.geometry_status),
            points=points,
            cumulative=cumulative,
            segments=tuple(route.segments),
            start_pose=_pose(route.start_pose, "start_pose"),
            target_pose=_point(route.target_pose, "target_pose"),
            target_heading_rad=float(route.target_heading_rad),
            waypoints=tuple(waypoints),
            production_route_hash=str(route.route_hash),
            connector_family=str(connector_family),
            turn_radius_m=None if turn_radius_m is None else float(turn_radius_m),
            entry_direction_deg=float(entry_direction_deg),
            entry_xy=_point(entry_xy, "entry_xy"),
            turn_radius_source=str(turn_radius_source),
        )

    @property
    def canonical_payload(self) -> dict:
        return {
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.approach_node_id,
            "waypoints": [
                [round(x, 6), round(y, 6), round(heading, 9)]
                for x, y, heading in self.waypoints
            ],
            "start_pose": [round(v, 6) for v in self.start_pose],
            "target_pose": [round(v, 6) for v in self.target_pose],
            "target_heading_rad": round(self.target_heading_rad, 9),
            "entry_xy": [round(v, 6) for v in self.entry_xy],
            "entry_direction_deg": round(self.entry_direction_deg, 6),
            "connector_family": self.connector_family,
            "turn_radius_m": _round(self.turn_radius_m, 6),
        }

    @property
    def canonical_sha256(self) -> str:
        return _sha256_json(self.canonical_payload)

    @property
    def recomputed_production_route_hash(self) -> str:
        return entry_route_hash(
            points=self.points,
            segments=self.segments,
            target_pose=self.target_pose,
            target_heading_rad=self.target_heading_rad,
            bay_id=self.bay_id,
            slot_node_id=self.slot_node_id,
            approach_node_id=self.approach_node_id,
        )

    def geometry_issues(self) -> tuple[str, ...]:
        issues: list[str] = []
        if self.recomputed_production_route_hash != self.production_route_hash:
            issues.append("PRODUCTION_ROUTE_HASH_MISMATCH")
        if len(self.waypoints) != len(self.points):
            issues.append("WAYPOINT_COUNT_MISMATCH")
        if any(not math.isfinite(value) for value in self.cumulative):
            issues.append("CUMULATIVE_NOT_FINITE")
        if self.connector_family.strip() == "":
            issues.append("CONNECTOR_FAMILY_MISSING")
        if self.turn_radius_m is None:
            issues.append("TURN_RADIUS_MISSING")
        return tuple(dict.fromkeys(issues))

    def differences(self, other: "EntryRouteGeometry") -> tuple[str, ...]:
        fields: list[str] = []
        if len(self.waypoints) != len(other.waypoints):
            fields.append("waypoint_count")
        if len(self.points) != len(other.points):
            fields.append("point_count")
        if len(self.segments) != len(other.segments):
            fields.append("segment_count")
        limit = min(len(self.waypoints), len(other.waypoints))
        for index in range(limit):
            a = self.waypoints[index]
            b = other.waypoints[index]
            if abs(a[0] - b[0]) > 1e-6 or abs(a[1] - b[1]) > 1e-6:
                fields.append(f"waypoint_{index}_xy")
            if abs(((a[2] - b[2] + math.pi) % (2.0 * math.pi)) - math.pi) > 1e-6:
                fields.append(f"waypoint_{index}_heading")
        if not _pose_close(self.start_pose, other.start_pose):
            fields.append("staging_pose")
        if not _point_close(self.target_pose, other.target_pose):
            fields.append("target_pose")
        if abs(self.target_heading_rad - other.target_heading_rad) > 1e-9:
            fields.append("target_heading")
        if not _point_close(self.entry_xy, other.entry_xy):
            fields.append("entry_xy")
        if abs(self.entry_direction_deg - other.entry_direction_deg) > 1e-6:
            fields.append("entry_direction")
        if self.connector_family != other.connector_family:
            fields.append("connector_family")
        if _round(self.turn_radius_m) != _round(other.turn_radius_m):
            fields.append("turn_radius")
        return tuple(dict.fromkeys(fields))

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skills.entry_route_geometry.v1",
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.approach_node_id,
            "route_id": self.route_id,
            "route_source": self.route_source,
            "geometry_status": self.geometry_status,
            "points": [[round(x, 6), round(y, 6)] for x, y in self.points],
            "cumulative": [round(value, 6) for value in self.cumulative],
            "segments": [segment.to_metadata() for segment in self.segments],
            "start_pose": [round(v, 6) for v in self.start_pose],
            "target_pose": [round(v, 6) for v in self.target_pose],
            "target_heading_rad": round(self.target_heading_rad, 9),
            "waypoints": [
                [round(x, 6), round(y, 6), round(heading, 9)]
                for x, y, heading in self.waypoints
            ],
            "production_route_hash": self.production_route_hash,
            "connector_family": self.connector_family,
            "turn_radius_m": _round(self.turn_radius_m),
            "turn_radius_source": self.turn_radius_source,
            "entry_direction_deg": round(self.entry_direction_deg, 6),
            "entry_xy": [round(v, 6) for v in self.entry_xy],
            "canonical_sha256": self.canonical_sha256,
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "EntryRouteGeometry":
        segments = []
        for item in payload["segments"]:
            target = item["target_pose"]
            segments.append(
                EntryRouteSegment(
                    index=int(item["index"]),
                    start_s=float(item["start_s"]),
                    end_s=float(item["end_s"]),
                    length_m=float(item["length_m"]),
                    target_x=float(target["x"]),
                    target_y=float(target["y"]),
                    target_heading_rad=math.radians(
                        float(target["heading_deg"])
                    ),
                    phase=str(item["phase"]),
                )
            )
        return cls(
            bay_id=str(payload["bay_id"]),
            slot_node_id=str(payload["slot_node_id"]),
            approach_node_id=str(payload["approach_node_id"]),
            route_id=str(payload["route_id"]),
            route_source=str(payload["route_source"]),
            geometry_status=str(payload["geometry_status"]),
            points=tuple(
                (float(point[0]), float(point[1]))
                for point in payload["points"]
            ),
            cumulative=tuple(float(v) for v in payload["cumulative"]),
            segments=tuple(segments),
            start_pose=_pose(payload["start_pose"], "start_pose"),
            target_pose=_point(payload["target_pose"], "target_pose"),
            target_heading_rad=float(payload["target_heading_rad"]),
            waypoints=tuple(
                _pose(item, "waypoint") for item in payload["waypoints"]
            ),
            production_route_hash=str(payload["production_route_hash"]),
            connector_family=str(payload["connector_family"]),
            turn_radius_m=(
                None
                if payload.get("turn_radius_m") is None
                else float(payload["turn_radius_m"])
            ),
            entry_direction_deg=float(payload["entry_direction_deg"]),
            entry_xy=_point(payload["entry_xy"], "entry_xy"),
            turn_radius_source=str(
                payload.get(
                    "turn_radius_source", "route_audit_minimum_radius"
                )
            ),
        )


@dataclass(frozen=True)
class ApproachParameters:
    staging_pose: tuple[float, float, float]
    staging_endpoint_id: str
    connector_family: str
    connector_planner: str
    connector_path_length_m: Optional[float]
    reference_xy: tuple[float, float]
    reference_heading_deg: float
    position_tolerance_m: float
    heading_tolerance_deg: float
    longitudinal_tolerance_m: float
    boundary_clearance_m: float
    terminal_position_tolerance_m: float
    terminal_heading_tolerance_deg: float
    source: str
    evidence: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "staging_pose": [round(v, 6) for v in self.staging_pose],
            "staging_endpoint_id": self.staging_endpoint_id,
            "connector_family": self.connector_family,
            "connector_planner": self.connector_planner,
            "connector_path_length_m": _round(self.connector_path_length_m),
            "reference_xy": [round(v, 6) for v in self.reference_xy],
            "reference_heading_deg": round(self.reference_heading_deg, 6),
            "position_tolerance_m": round(self.position_tolerance_m, 6),
            "heading_tolerance_deg": round(self.heading_tolerance_deg, 6),
            "longitudinal_tolerance_m": round(self.longitudinal_tolerance_m, 6),
            "boundary_clearance_m": round(self.boundary_clearance_m, 6),
            "terminal_position_tolerance_m": round(
                self.terminal_position_tolerance_m, 6
            ),
            "terminal_heading_tolerance_deg": round(
                self.terminal_heading_tolerance_deg, 6
            ),
            "source": self.source,
            "evidence": dict(self.evidence),
        }

    def differences(self, other: "ApproachParameters") -> tuple[str, ...]:
        fields = []
        if self.staging_pose != other.staging_pose:
            fields.append("staging_pose")
        if self.staging_endpoint_id != other.staging_endpoint_id:
            fields.append("staging_endpoint_id")
        if self.connector_family != other.connector_family:
            fields.append("connector_family")
        if self.connector_planner != other.connector_planner:
            fields.append("connector_planner")
        if _round(self.connector_path_length_m) != _round(
            other.connector_path_length_m
        ):
            fields.append("connector_path_length_m")
        if self.reference_xy != other.reference_xy:
            fields.append("reference_xy")
        if abs(self.reference_heading_deg - other.reference_heading_deg) > 1e-6:
            fields.append("reference_heading")
        for name in (
            "position_tolerance_m",
            "heading_tolerance_deg",
            "longitudinal_tolerance_m",
            "boundary_clearance_m",
            "terminal_position_tolerance_m",
            "terminal_heading_tolerance_deg",
        ):
            if abs(getattr(self, name) - getattr(other, name)) > 1e-9:
                fields.append(name)
        return tuple(fields)


@dataclass(frozen=True)
class AlignmentParameters:
    entry_xy: tuple[float, float]
    reference_xy: tuple[float, float]
    reference_heading_deg: float
    standoff_m: float
    staging_pose: tuple[float, float, float]
    orientation_deg: float
    lateral_tolerance_m: float
    heading_tolerance_deg: float
    longitudinal_tolerance_m: float
    route_status: str
    route_reason: str
    source: str

    def to_metadata(self) -> dict:
        return {
            "entry_xy": [round(v, 6) for v in self.entry_xy],
            "reference_xy": [round(v, 6) for v in self.reference_xy],
            "reference_heading_deg": round(self.reference_heading_deg, 6),
            "standoff_m": round(self.standoff_m, 6),
            "staging_pose": [round(v, 6) for v in self.staging_pose],
            "orientation_deg": round(self.orientation_deg, 6),
            "lateral_tolerance_m": round(self.lateral_tolerance_m, 6),
            "heading_tolerance_deg": round(self.heading_tolerance_deg, 6),
            "longitudinal_tolerance_m": round(self.longitudinal_tolerance_m, 6),
            "route_status": self.route_status,
            "route_reason": self.route_reason,
            "source": self.source,
        }

    def differences(self, other: "AlignmentParameters") -> tuple[str, ...]:
        fields = []
        if self.entry_xy != other.entry_xy:
            fields.append("entry_xy")
        if self.reference_xy != other.reference_xy:
            fields.append("reference_xy")
        if abs(self.reference_heading_deg - other.reference_heading_deg) > 1e-6:
            fields.append("reference_heading")
        if abs(self.standoff_m - other.standoff_m) > 1e-9:
            fields.append("standoff_m")
        if self.staging_pose != other.staging_pose:
            fields.append("staging_pose")
        if abs(self.orientation_deg - other.orientation_deg) > 1e-6:
            fields.append("orientation")
        for name in (
            "lateral_tolerance_m",
            "heading_tolerance_deg",
            "longitudinal_tolerance_m",
        ):
            if abs(getattr(self, name) - getattr(other, name)) > 1e-9:
                fields.append(name)
        if self.route_status != other.route_status:
            fields.append("route_status")
        return tuple(fields)


@dataclass(frozen=True)
class EntryParameters:
    geometry: Optional[EntryRouteGeometry]
    connector_family: str
    turn_radius_m: Optional[float]
    staging_endpoint_id: str
    staging_pose: tuple[float, float, float]
    entry_xy: tuple[float, float]
    target_pose: tuple[float, float]
    target_heading_deg: float
    entry_direction_deg: float
    clearance_status: str
    reachability_status: str
    route_source: str
    turn_radius_source: str = ""

    def to_metadata(self) -> dict:
        return {
            "geometry": None if self.geometry is None else self.geometry.to_metadata(),
            "geometry_sha256": (
                None if self.geometry is None else self.geometry.canonical_sha256
            ),
            "connector_family": self.connector_family,
            "turn_radius_m": _round(self.turn_radius_m),
            "turn_radius_source": self.turn_radius_source,
            "staging_endpoint_id": self.staging_endpoint_id,
            "staging_pose": [round(v, 6) for v in self.staging_pose],
            "entry_xy": [round(v, 6) for v in self.entry_xy],
            "target_pose": [round(v, 6) for v in self.target_pose],
            "target_heading_deg": round(self.target_heading_deg, 6),
            "entry_direction_deg": round(self.entry_direction_deg, 6),
            "clearance_status": self.clearance_status,
            "reachability_status": self.reachability_status,
            "route_source": self.route_source,
        }

    def differences(self, other: "EntryParameters") -> tuple[str, ...]:
        fields = []
        if self.connector_family != other.connector_family:
            fields.append("connector_family")
        if _round(self.turn_radius_m) != _round(other.turn_radius_m):
            fields.append("turn_radius")
        if self.staging_endpoint_id != other.staging_endpoint_id:
            fields.append("staging_endpoint_id")
        if self.staging_pose != other.staging_pose:
            fields.append("staging_pose")
        if self.entry_xy != other.entry_xy:
            fields.append("entry_xy")
        if self.target_pose != other.target_pose:
            fields.append("target_pose")
        if abs(self.target_heading_deg - other.target_heading_deg) > 1e-6:
            fields.append("target_heading")
        if abs(self.entry_direction_deg - other.entry_direction_deg) > 1e-6:
            fields.append("entry_direction")
        if self.geometry is None or other.geometry is None:
            if self.geometry is not other.geometry:
                fields.append("geometry")
        else:
            fields.extend(
                f"geometry:{item}"
                for item in self.geometry.differences(other.geometry)
            )
        return tuple(fields)


@dataclass(frozen=True)
class CandidateProvenance:
    scene_id: str
    task_id: str
    ego_actor_id: int
    ego_type_id: str
    ego_frame: int
    ego_captured_at_utc: str
    ego_pose: Mapping[str, Any]
    occupancy_source_run_id: str
    occupancy_frame_before: int
    occupancy_frame_after: int
    occupancy_status_digest: str
    occupancy_status_counts: Mapping[str, int]
    target_registration_id: str
    target_geometry_status: str
    target_verified_boundary: bool
    generation_round: int
    parent_candidate_ids: tuple[str, ...]
    source_rejection_ids: tuple[str, ...]
    regeneration_strategy: Optional[str]
    candidate_start_source: str

    def __post_init__(self) -> None:
        for name in (
            "scene_id",
            "task_id",
            "ego_type_id",
            "ego_captured_at_utc",
            "occupancy_source_run_id",
            "occupancy_status_digest",
            "target_registration_id",
            "target_geometry_status",
            "candidate_start_source",
        ):
            _nonblank(getattr(self, name), name)
        if type(self.ego_actor_id) is not int or self.ego_actor_id <= 0:
            raise ValueError("ego_actor_id must be a positive int")
        for name in ("ego_frame", "occupancy_frame_before", "occupancy_frame_after"):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a non-negative int")
        if self.occupancy_frame_after < self.occupancy_frame_before:
            raise ValueError("occupancy frame window is reversed")
        if type(self.generation_round) is not int or not 1 <= self.generation_round <= 2:
            raise ValueError("generation_round must be 1 or 2")

    def to_metadata(self) -> dict:
        return {
            "scene_id": self.scene_id,
            "task_id": self.task_id,
            "ego_actor_id": self.ego_actor_id,
            "ego_type_id": self.ego_type_id,
            "ego_frame": self.ego_frame,
            "ego_captured_at_utc": self.ego_captured_at_utc,
            "ego_pose": dict(self.ego_pose),
            "occupancy_source_run_id": self.occupancy_source_run_id,
            "occupancy_frame_before": self.occupancy_frame_before,
            "occupancy_frame_after": self.occupancy_frame_after,
            "occupancy_status_digest": self.occupancy_status_digest,
            "occupancy_status_counts": dict(self.occupancy_status_counts),
            "target_registration_id": self.target_registration_id,
            "target_geometry_status": self.target_geometry_status,
            "target_verified_boundary": self.target_verified_boundary,
            "generation_round": self.generation_round,
            "parent_candidate_ids": list(self.parent_candidate_ids),
            "source_rejection_ids": list(self.source_rejection_ids),
            "regeneration_strategy": self.regeneration_strategy,
            "candidate_start_source": self.candidate_start_source,
        }

    @property
    def sha256(self) -> str:
        return _sha256_json(self.to_metadata())

    def differences(self, other: "CandidateProvenance") -> tuple[str, ...]:
        fields = []
        a = self.to_metadata()
        b = other.to_metadata()
        for key in (
            "scene_id",
            "task_id",
            "ego_actor_id",
            "ego_frame",
            "ego_captured_at_utc",
            "occupancy_source_run_id",
            "occupancy_frame_before",
            "occupancy_frame_after",
            "occupancy_status_digest",
            "target_registration_id",
            "target_geometry_status",
            "target_verified_boundary",
            "generation_round",
            "parent_candidate_ids",
            "source_rejection_ids",
            "regeneration_strategy",
        ):
            if a.get(key) != b.get(key):
                fields.append(key)
        return tuple(fields)


@dataclass(frozen=True)
class CandidateContract:
    """The final candidate's authoritative parameters, geometry and origin."""

    candidate_id: str
    generation_round: int
    feasible: bool
    parameter_complete: bool
    approach: ApproachParameters
    alignment: AlignmentParameters
    entry: EntryParameters
    provenance: CandidateProvenance
    geometry_sha256: Optional[str]
    missing_required: tuple[str, ...] = ()
    notes: tuple[str, ...] = ()
    schema: str = CANDIDATE_CONTRACT_SCHEMA

    def __post_init__(self) -> None:
        _nonblank(self.candidate_id, "candidate_id")
        if type(self.generation_round) is not int or not 1 <= self.generation_round <= 2:
            raise ValueError("generation_round must be 1 or 2")
        if self.generation_round != self.provenance.generation_round:
            raise ValueError("contract/provenance generation rounds disagree")
        if self.geometry_sha256 is not None:
            _nonblank(self.geometry_sha256, "geometry_sha256")

    @property
    def contract_id(self) -> str:
        return "cc-" + _sha256_json(
            {
                "candidate_id": self.candidate_id,
                "generation_round": self.generation_round,
                "geometry_sha256": self.geometry_sha256,
                "provenance_sha256": self.provenance.sha256,
            }
        )[:20]

    def validate(self) -> tuple[str, ...]:
        issues: list[str] = []
        for field_name in self.missing_required:
            issues.append(f"MISSING_REQUIRED:{field_name}")
        if self.entry.geometry is None:
            issues.append("MISSING_REQUIRED:entry_route")
        else:
            issues.extend(
                f"ENTRY_GEOMETRY:{item}"
                for item in self.entry.geometry.geometry_issues()
            )
            if self.geometry_sha256 != self.entry.geometry.canonical_sha256:
                issues.append("GEOMETRY_HASH_MISMATCH")
        if self.approach.staging_pose != self.alignment.staging_pose:
            issues.append("STAGING_POSE_APPROACH_ALIGNMENT_MISMATCH")
        if self.alignment.staging_pose != self.entry.staging_pose:
            issues.append("STAGING_POSE_ALIGNMENT_ENTRY_MISMATCH")
        if self.approach.staging_endpoint_id != self.entry.staging_endpoint_id:
            issues.append("STAGING_ENDPOINT_MISMATCH")
        if self.approach.connector_family != self.entry.connector_family:
            issues.append("CONNECTOR_FAMILY_MISMATCH")
        if self.alignment.entry_xy != self.entry.entry_xy:
            issues.append("ENTRY_XY_MISMATCH")
        if abs(
            self.alignment.reference_heading_deg - self.entry.entry_direction_deg
        ) > 1e-6:
            issues.append("ENTRY_DIRECTION_MISMATCH")
        if self.entry.geometry is not None:
            if self.entry.geometry.connector_family != self.entry.connector_family:
                issues.append("GEOMETRY_CONNECTOR_FAMILY_MISMATCH")
            if _round(self.entry.geometry.turn_radius_m) != _round(
                self.entry.turn_radius_m
            ):
                issues.append("GEOMETRY_TURN_RADIUS_MISMATCH")
            if not _pose_close(
                self.entry.geometry.start_pose, self.entry.staging_pose
            ):
                issues.append("GEOMETRY_STAGING_POSE_MISMATCH")
            if not _point_close(
                self.entry.geometry.entry_xy, self.entry.entry_xy
            ):
                issues.append("GEOMETRY_ENTRY_XY_MISMATCH")
        if self.feasible and self.missing_required:
            issues.append("FEASIBLE_WITH_MISSING_REQUIRED")
        return tuple(dict.fromkeys(issues))

    def node_parameter_metadata(
        self, node_id: str, skill_id: Optional[str] = None
    ) -> dict:
        names = node_parameter_names(node_id, skill_id)
        if not names:
            return {}
        payload: dict[str, Any] = {
            "candidate_parameters": {
                name: getattr(self, name).to_metadata() for name in names
            }
        }
        if (
            self.entry.geometry is not None
            and ("entry" in names or node_id in ("plan_approach", "plan_connector"))
        ):
            payload["candidate_entry_geometry"] = (
                self.entry.geometry.to_metadata()
            )
        return payload

    def identity_metadata(self) -> dict:
        return {
            "candidate_contract_id": self.contract_id,
            "candidate_id": self.candidate_id,
            "candidate_generation_round": self.generation_round,
            "candidate_geometry_sha256": self.geometry_sha256,
            "candidate_provenance_sha256": self.provenance.sha256,
            "candidate_feasible": bool(self.feasible),
            "candidate_parameter_complete": bool(self.parameter_complete),
        }

    def to_metadata(self, *, include_geometry: bool = True) -> dict:
        payload = {
            "schema": self.schema,
            "contract_id": self.contract_id,
            "candidate_id": self.candidate_id,
            "generation_round": self.generation_round,
            "feasible": bool(self.feasible),
            "parameter_complete": bool(self.parameter_complete),
            "approach": self.approach.to_metadata(),
            "alignment": self.alignment.to_metadata(),
            "entry": (
                self.entry.to_metadata()
                if include_geometry
                else {
                    **self.entry.to_metadata(),
                    "geometry": None,
                }
            ),
            "provenance": self.provenance.to_metadata(),
            "provenance_sha256": self.provenance.sha256,
            "geometry_sha256": self.geometry_sha256,
            "missing_required": list(self.missing_required),
            "notes": list(self.notes),
            "validation_issues": list(self.validate()),
        }
        if include_geometry and self.entry.geometry is not None:
            payload["geometry"] = self.entry.geometry.to_metadata()
        return payload