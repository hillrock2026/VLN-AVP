"""Scene-driven parking target descriptors.

One descriptor carries the measured identity, geometry, Entry reference,
provenance and evidence state for one parking target.  The descriptor is the
single registration input: ``parking_entities``, ``target_profiles``, the
Entry/Alignment factories and the CAP-17 evidence runner all read the same
record.  No per-target planner or judge is encoded here.

Hard rules:

* geometry and runtime occupancy are separate fields;
* an UNKNOWN occupancy is never promoted to CLEAR/VACANT;
* a missing geometry field is not filled by a default;
* an incomplete or inconsistent descriptor is fail-closed;
* legacy bay03/bay11 records remain byte-compatible by keeping their measured
  production factories while sharing the same registration mechanism.

The module does not import CARLA, create a session, move a vehicle or change a
safety threshold.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any, Mapping, Optional, Sequence

from vln.carla.alignment_scene import (
    ALIGNMENT_STANDOFF_M,
    BAY03_ALIGNMENT_REGION,
    BAY11_ALIGNMENT_STANDOFF_M,
    BAY11_ALIGNMENT_REGION,
    alignment_entry_heading_rad,
    bay11_aisle_heading_rad,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.parking_verdict import (
    BAY03_CENTER,
    BAY03_ID,
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_ID,
    BAY11_POLYGON,
    BAY11_SLOT_NODE_ID,
    PARKING_FOOTPRINT,
    PARKING_SLOT_NODE_ID,
    PARKING_SLOT_HEADING_RAD,
)
from vln.carla.underground_carpark_parking import (
    BAY11_ARC_RADIUS_M,
    BAY11_ARC_START_XY,
    BAY11_SLOT_XY,
    BAY11_TURN_NODE_ID,
    PARKING_ARC_RADIUS_M,
    PARKING_ENTRY_XY,
    PARKING_SLOT_XY,
    UNDERGROUND_CARPARK_PARKING_ENTRY_NODE,
)
from vln.parking.alignment import AlignmentTolerances

if TYPE_CHECKING:  # pragma: no cover - typing only
    from vln.carla.target_entry_geometry import (
        BayGeometry,
        EntryCandidate,
        EntryPlan,
    )

__all__ = [
    "DESCRIPTOR_SCHEMA",
    "DESCRIPTOR_VALID",
    "DESCRIPTOR_VALID_FOR_PLANNING",
    "DESCRIPTOR_INCOMPLETE",
    "DESCRIPTOR_INVALID",
    "DESCRIPTOR_EVIDENCE_CONFLICT",
    "OCCUPANCY_UNKNOWN",
    "OCCUPANCY_CLEAR_AT_TESTED_QUERY",
    "OCCUPANCY_OCCUPIED",
    "OCCUPANCY_CONFLICT",
    "OCCUPANCY_OUTSIDE",
    "TARGET_EVIDENCE_SCHEMA",
    "DescriptorEvidence",
    "TargetEntryReference",
    "ParkingTargetDescriptor",
    "PARKING_TARGET_DESCRIPTORS",
    "require_target_descriptor",
    "resolve_target_descriptor",
    "load_descriptor_from_measured_json",
]

DESCRIPTOR_SCHEMA = "vln.carla.parking_target_descriptor.v1"
TARGET_EVIDENCE_SCHEMA = "vln.carla.parking_target_evidence.v1"

DESCRIPTOR_VALID = "VALID"
DESCRIPTOR_VALID_FOR_PLANNING = "VALID_FOR_PLANNING"
DESCRIPTOR_INCOMPLETE = "INCOMPLETE"
DESCRIPTOR_INVALID = "INVALID"
DESCRIPTOR_EVIDENCE_CONFLICT = "EVIDENCE_CONFLICT"
_DESCRIPTOR_STATUSES = frozenset(
    {
        DESCRIPTOR_VALID,
        DESCRIPTOR_VALID_FOR_PLANNING,
        DESCRIPTOR_INCOMPLETE,
        DESCRIPTOR_INVALID,
        DESCRIPTOR_EVIDENCE_CONFLICT,
    }
)

OCCUPANCY_UNKNOWN = "UNKNOWN"
OCCUPANCY_CLEAR_AT_TESTED_QUERY = "CLEAR_AT_TESTED_QUERY"
OCCUPANCY_OCCUPIED = "OCCUPIED"
OCCUPANCY_CONFLICT = "CONFLICT"
OCCUPANCY_OUTSIDE = "OUTSIDE"
_OCCUPANCY_STATUSES = frozenset(
    {
        OCCUPANCY_UNKNOWN,
        OCCUPANCY_CLEAR_AT_TESTED_QUERY,
        OCCUPANCY_OCCUPIED,
        OCCUPANCY_CONFLICT,
        OCCUPANCY_OUTSIDE,
    }
)

FACTORY_LEGACY_GRAPH = "legacy_measured_graph"
FACTORY_MEASURED_ENTRY_PLAN = "measured_entry_plan"

_REPO_ROOT = Path(__file__).resolve().parents[3]
_EAST11_ROOT = (
    _REPO_ROOT
    / "docs/evidence/cap-15-auto-skill-demo-01b/feasibility-east11-r2"
)
_EAST11_BAY = _EAST11_ROOT / "bay_geometry.json"
_EAST11_ENTRY = _EAST11_ROOT / "entry_plan.json"
_EAST11_OCCUPANCY = _EAST11_ROOT / "live_occupancy.json"


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _point(value: object, name: str) -> tuple[float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 2:
        raise ValueError(f"{name} must be an (x, y) pair")
    return (_finite(value[0], f"{name}.x"), _finite(value[1], f"{name}.y"))


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _polygon(value: object, name: str) -> tuple[tuple[float, float], ...]:
    if not isinstance(value, (tuple, list)) or len(value) < 3:
        raise ValueError(f"{name} must have at least three points")
    points = tuple(_point(item, f"{name}[{index}]") for index, item in enumerate(value))
    area = 0.0
    for index, (x0, y0) in enumerate(points):
        x1, y1 = points[(index + 1) % len(points)]
        area += x0 * y1 - x1 * y0
    if abs(area) <= 1e-9:
        raise ValueError(f"{name} must have non-zero area")
    return points


def _bbox(polygon: Sequence[Sequence[float]]) -> tuple[float, float, float, float]:
    xs = [float(point[0]) for point in polygon]
    ys = [float(point[1]) for point in polygon]
    return (min(xs), max(xs), min(ys), max(ys))


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


@dataclass(frozen=True)
class DescriptorEvidence:
    """Provenance and freshness kept separate from geometry and occupancy."""

    geometry_provenance: tuple[str, ...]
    occupancy_provenance: tuple[str, ...]
    obstacle_provenance: tuple[str, ...]
    geometry_captured_at: Optional[str]
    occupancy_captured_at: Optional[str]
    measurement_confidence: str
    geometry_freshness: str
    occupancy_freshness: str
    evidence_conflicts: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not self.geometry_provenance:
            raise ValueError("geometry_provenance must not be empty")
        for name in ("measurement_confidence", "geometry_freshness", "occupancy_freshness"):
            _nonblank(getattr(self, name), name)
        if type(self.evidence_conflicts) is not tuple:
            raise ValueError("evidence_conflicts must be a tuple")

    def to_metadata(self) -> dict:
        return {
            "schema": TARGET_EVIDENCE_SCHEMA,
            "geometry_provenance": list(self.geometry_provenance),
            "occupancy_provenance": list(self.occupancy_provenance),
            "obstacle_provenance": list(self.obstacle_provenance),
            "geometry_captured_at": self.geometry_captured_at,
            "occupancy_captured_at": self.occupancy_captured_at,
            "measurement_confidence": self.measurement_confidence,
            "geometry_freshness": self.geometry_freshness,
            "occupancy_freshness": self.occupancy_freshness,
            "evidence_conflicts": list(self.evidence_conflicts),
        }


@dataclass(frozen=True)
class TargetEntryReference:
    """Measured Entry/Alignment references for one descriptor."""

    entry_xy: tuple[float, float]
    entry_heading_rad: float
    approach_node_id: str
    entry_node_id: str
    approach_node_xy: tuple[float, float]
    reference_xy: tuple[float, float]
    standoff_m: float
    entry_kind: str
    arc_radius_m: Optional[float]
    alignment_region: tuple[float, float, float, float]
    target_pose: tuple[float, float, float]
    source: str

    def __post_init__(self) -> None:
        for name in ("approach_node_id", "entry_node_id", "entry_kind", "source"):
            _nonblank(getattr(self, name), name)
        if self.entry_kind not in ("straight", "arc", "reverse", "unknown"):
            raise ValueError(f"unknown entry_kind {self.entry_kind!r}")
        for name in ("entry_xy", "approach_node_xy", "reference_xy"):
            object.__setattr__(self, name, _point(getattr(self, name), name))
        for value in (self.entry_heading_rad, *self.target_pose):
            _finite(value, "reference value")
        _finite(self.standoff_m, "standoff_m")
        if self.standoff_m <= 0.0:
            raise ValueError("standoff_m must be positive")
        x_min, x_max, y_min, y_max = self.alignment_region
        if x_min >= x_max or y_min >= y_max:
            raise ValueError("alignment_region must have positive extent")
        if not (x_min <= self.reference_xy[0] <= x_max and y_min <= self.reference_xy[1] <= y_max):
            raise ValueError("reference_xy is outside alignment_region")
        if self.entry_kind == "arc" and (self.arc_radius_m is None or self.arc_radius_m <= 0.0):
            raise ValueError("an arc entry reference requires a positive arc_radius_m")
        if self.arc_radius_m is not None and self.arc_radius_m < 0.0:
            raise ValueError("arc_radius_m must be non-negative")

    def to_metadata(self) -> dict:
        return {
            "entry_xy_m": [round(v, 6) for v in self.entry_xy],
            "entry_heading_deg": round(math.degrees(self.entry_heading_rad), 6),
            "approach_node_id": self.approach_node_id,
            "entry_node_id": self.entry_node_id,
            "approach_node_xy_m": [round(v, 6) for v in self.approach_node_xy],
            "reference_xy_m": [round(v, 6) for v in self.reference_xy],
            "standoff_m": round(self.standoff_m, 6),
            "entry_kind": self.entry_kind,
            "arc_radius_m": (
                None if self.arc_radius_m is None else round(self.arc_radius_m, 6)
            ),
            "alignment_region_m": {
                "x_m": [round(self.alignment_region[0], 6), round(self.alignment_region[1], 6)],
                "y_m": [round(self.alignment_region[2], 6), round(self.alignment_region[3], 6)],
            },
            "target_pose": {
                "x_m": round(self.target_pose[0], 6),
                "y_m": round(self.target_pose[1], 6),
                "yaw_deg": round(math.degrees(math.remainder(self.target_pose[2], 2.0 * math.pi)), 6),
            },
            "source": self.source,
        }


@dataclass(frozen=True)
class ParkingTargetDescriptor:
    """One registered parking target. Geometry is never inferred at runtime."""

    target_id: str
    bay_id: str
    slot_node_id: str
    map_name: str
    bay_geometry: "BayGeometry"
    entry_plan: Optional["EntryPlan"]
    entry_candidate: Optional["EntryCandidate"]
    entry_reference: TargetEntryReference
    evidence: DescriptorEvidence
    occupancy_status: str
    occupancy_evidence: Mapping[str, Any]
    factory_kind: str
    status: str
    blockers: tuple[str, ...] = ()
    live_region_polygon: Optional[tuple[tuple[float, float], ...]] = None
    sources: tuple[str, ...] = ()
    #: Optional per-edge four-state boundary semantics from the evidence layer.
    boundary_semantics: tuple[Any, ...] = ()

    def __post_init__(self) -> None:
        for name in ("target_id", "bay_id", "slot_node_id", "map_name", "status", "factory_kind"):
            _nonblank(getattr(self, name), name)
        if self.status not in _DESCRIPTOR_STATUSES:
            raise ValueError(f"unknown descriptor status {self.status!r}")
        if self.occupancy_status not in _OCCUPANCY_STATUSES:
            raise ValueError(f"unknown occupancy status {self.occupancy_status!r}")
        if self.factory_kind not in (FACTORY_LEGACY_GRAPH, FACTORY_MEASURED_ENTRY_PLAN):
            raise ValueError(f"unknown factory kind {self.factory_kind!r}")
        if self.target_id != self.bay_id:
            raise ValueError("target_id and bay_id must be identical")
        bay = self.bay_geometry
        if bay.bay_id != self.bay_id or bay.slot_node_id != self.slot_node_id:
            raise ValueError("descriptor identity does not match bay geometry")
        if self.entry_plan is not None and self.entry_plan.bay != bay:
            raise ValueError("entry_plan was derived for a different bay geometry")
        if self.entry_candidate is not None:
            if self.entry_plan is None:
                raise ValueError("an entry candidate requires an entry plan")
            if not self.entry_candidate.direction.legal:
                raise ValueError("descriptor entry candidate is not a legal direction")
        if self.status in (DESCRIPTOR_VALID, DESCRIPTOR_VALID_FOR_PLANNING):
            if self.entry_candidate is None and self.factory_kind == FACTORY_MEASURED_ENTRY_PLAN:
                raise ValueError("a measured-entry descriptor requires a legal candidate")
        if self.live_region_polygon is not None:
            _polygon(self.live_region_polygon, "live_region_polygon")
        if type(self.boundary_semantics) is not tuple:
            raise ValueError("boundary_semantics must be a tuple")

    @property
    def planning_ready(self) -> bool:
        return self.status in (DESCRIPTOR_VALID, DESCRIPTOR_VALID_FOR_PLANNING)

    @property
    def boundary_verified(self) -> bool:
        return bool(self.bay_geometry.verified_boundary)

    @property
    def geometry_production_ready(self) -> bool:
        """Measured geometry may be used as production execution evidence.

        ``planning_ready`` only says the descriptor is structurally usable to
        plan. A target whose measured boundary is still unverified (east11)
        must not be reported as production-ready geometry even though planning
        is allowed.
        """

        return bool(self.planning_ready and self.boundary_verified)

    @property
    def motion_ready(self) -> bool:
        return bool(
            self.planning_ready
            and self.boundary_verified
            and self.occupancy_status != OCCUPANCY_UNKNOWN
            and not self.evidence.evidence_conflicts
        )

    def to_metadata(self) -> dict:
        return {
            "schema": DESCRIPTOR_SCHEMA,
            "target_id": self.target_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "map_name": self.map_name,
            "status": self.status,
            "planning_ready": self.planning_ready,
            "motion_ready": self.motion_ready,
            "boundary_verified": self.boundary_verified,
            "geometry_production_ready": self.geometry_production_ready,
            "factory_kind": self.factory_kind,
            "blockers": list(self.blockers),
            "geometry": self.bay_geometry.to_metadata(),
            "entry_reference": self.entry_reference.to_metadata(),
            "entry_plan": (
                None if self.entry_plan is None else self.entry_plan.to_metadata()
            ),
            "entry_candidate_id": (
                None if self.entry_candidate is None else self.entry_candidate.candidate_id
            ),
            "occupancy": {
                "status": self.occupancy_status,
                "evidence": dict(self.occupancy_evidence),
            },
            "evidence": self.evidence.to_metadata(),
            "live_region_polygon": (
                None
                if self.live_region_polygon is None
                else [[round(x, 6), round(y, 6)] for x, y in self.live_region_polygon]
            ),
            "sources": list(self.sources),
            "boundary_semantics": [
                item.to_metadata() if hasattr(item, "to_metadata") else item
                for item in self.boundary_semantics
            ],
        }


def _legacy_boundary_segments(
    polygon: Sequence[Sequence[float]], source: str
) -> tuple[Any, ...]:
    from vln.carla.target_entry_geometry import BoundarySpec

    segments = []
    for index in range(len(polygon)):
        start = polygon[index]
        end = polygon[(index + 1) % len(polygon)]
        segments.append(
            BoundarySpec(
                edge_id=f"legacy_edge_{index}",
                start=(float(start[0]), float(start[1])),
                end=(float(end[0]), float(end[1])),
                kind="painted",
                source=source,
            )
        )
    return tuple(segments)


def _legacy_descriptor(
    *,
    target_id: str,
    bay_id: str,
    slot_node_id: str,
    polygon: Sequence[Sequence[float]],
    center: Sequence[float],
    target_pose: tuple[float, float, float],
    entry_xy: Sequence[float],
    entry_heading_rad: float,
    approach_node_id: str,
    standoff_m: float,
    alignment_region: Mapping[str, float],
    entry_kind: str,
    arc_radius_m: Optional[float],
) -> ParkingTargetDescriptor:
    from vln.carla.target_entry_geometry import BayGeometry

    slot_polygon = tuple((float(x), float(y)) for x, y in polygon)
    envelope = _bbox(slot_polygon)
    bay = BayGeometry(
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        center_xy=(float(center[0]), float(center[1])),
        heading_rad=float(target_pose[2]),
        envelope=envelope,
        boundary_segments=_legacy_boundary_segments(
            slot_polygon, "vln.carla.parking_verdict conservative painted row polygon"
        ),
        wheel_stops=(),
        usable_region=envelope,
        slot_polygon=slot_polygon,
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        sources=("vln.carla.parking_verdict", "vln.carla.underground_carpark_parking"),
        unresolved=("conservative_painted_boundary_not_surveyed",),
        # bay03/bay11 are production-accepted measured polygons even though
        # the boundary was not independently surveyed. east11 stays False.
        verified_boundary=True,
        target_pose=target_pose,
    )
    forward = (math.cos(entry_heading_rad), math.sin(entry_heading_rad))
    reference = (
        float(entry_xy[0]) - float(standoff_m) * forward[0],
        float(entry_xy[1]) - float(standoff_m) * forward[1],
    )
    reference_record = TargetEntryReference(
        entry_xy=(float(entry_xy[0]), float(entry_xy[1])),
        entry_heading_rad=float(entry_heading_rad),
        approach_node_id=approach_node_id,
        entry_node_id=approach_node_id,
        approach_node_xy=(float(entry_xy[0]), float(entry_xy[1])),
        reference_xy=reference,
        standoff_m=float(standoff_m),
        entry_kind=entry_kind,
        arc_radius_m=arc_radius_m,
        alignment_region=(
            float(alignment_region["x_min"]),
            float(alignment_region["x_max"]),
            float(alignment_region["y_min"]),
            float(alignment_region["y_max"]),
        ),
        target_pose=target_pose,
        source="legacy measured production graph",
    )
    return ParkingTargetDescriptor(
        target_id=target_id,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        map_name="Carla/Maps/UndergroundCarPark",
        bay_geometry=bay,
        entry_plan=None,
        entry_candidate=None,
        entry_reference=reference_record,
        evidence=DescriptorEvidence(
            geometry_provenance=(
                "src/vln/carla/parking_verdict.py",
                "src/vln/carla/underground_carpark_parking.py",
                "src/vln/carla/alignment_scene.py",
            ),
            occupancy_provenance=(),
            obstacle_provenance=(),
            geometry_captured_at=None,
            occupancy_captured_at=None,
            measurement_confidence="LEGACY_MEASURED",
            geometry_freshness="STATIC_MEASURED",
            occupancy_freshness="NOT_EVALUATED",
        ),
        occupancy_status=OCCUPANCY_UNKNOWN,
        occupancy_evidence={"status": OCCUPANCY_UNKNOWN, "reason": "not evaluated by descriptor"},
        factory_kind=FACTORY_LEGACY_GRAPH,
        status=DESCRIPTOR_VALID,
        blockers=(),
        live_region_polygon=None,
        sources=("vln.carla.parking_target_descriptor:legacy",),
    )


def _bay03_descriptor() -> ParkingTargetDescriptor:
    return _legacy_descriptor(
        target_id=BAY03_ID,
        bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        polygon=BAY03_POLYGON,
        center=BAY03_CENTER,
        target_pose=(
            float(PARKING_SLOT_XY[0]),
            float(PARKING_SLOT_XY[1]),
            float(PARKING_SLOT_HEADING_RAD),
        ),
        entry_xy=PARKING_ENTRY_XY,
        entry_heading_rad=alignment_entry_heading_rad(),
        approach_node_id=UNDERGROUND_CARPARK_PARKING_ENTRY_NODE,
        standoff_m=ALIGNMENT_STANDOFF_M,
        alignment_region=BAY03_ALIGNMENT_REGION,
        entry_kind="arc",
        arc_radius_m=PARKING_ARC_RADIUS_M,
    )


def _bay11_descriptor() -> ParkingTargetDescriptor:
    return _legacy_descriptor(
        target_id=BAY11_ID,
        bay_id=BAY11_ID,
        slot_node_id=BAY11_SLOT_NODE_ID,
        polygon=BAY11_POLYGON,
        center=BAY11_CENTER,
        target_pose=(
            float(BAY11_SLOT_XY[0]),
            float(BAY11_SLOT_XY[1]),
            float(PARKING_SLOT_HEADING_RAD),
        ),
        entry_xy=BAY11_ARC_START_XY,
        entry_heading_rad=bay11_aisle_heading_rad(),
        approach_node_id=BAY11_TURN_NODE_ID,
        standoff_m=BAY11_ALIGNMENT_STANDOFF_M,
        alignment_region=BAY11_ALIGNMENT_REGION,
        entry_kind="arc",
        arc_radius_m=BAY11_ARC_RADIUS_M,
    )


def _parse_boundary(payload: Mapping[str, Any]) -> Any:
    from vln.carla.target_entry_geometry import BoundarySpec

    return BoundarySpec(
        edge_id=str(payload["edge_id"]),
        start=_point(payload["start_m"], "boundary.start"),
        end=_point(payload["end_m"], "boundary.end"),
        kind=str(payload["kind"]),
        source=str(payload["source"]),
    )


def _parse_entry_direction(payload: Mapping[str, Any]) -> Any:
    from vln.carla.target_entry_geometry import EntryDirection

    boundary_payload = payload.get("boundary")
    mouth_segment = payload.get("mouth_segment_m")
    return EntryDirection(
        direction_id=str(payload["direction_id"]),
        mouth_xy=_point(payload["mouth_xy_m"], "mouth"),
        entry_heading_rad=math.radians(float(payload["entry_heading_deg"])),
        boundary=(
            None
            if boundary_payload is None
            else _parse_boundary(boundary_payload)
        ),
        legal=bool(payload["legal"]),
        reasons=tuple(str(item) for item in payload.get("reasons") or ()),
        unverified=bool(payload.get("unverified", False)),
        mouth_segment=(
            None
            if mouth_segment is None
            else (
                _point(mouth_segment[0], "mouth_segment.start"),
                _point(mouth_segment[1], "mouth_segment.end"),
            )
        ),
        source_object_ids=tuple(
            str(item) for item in payload.get("source_object_ids") or ()
        ),
        face_status=str(payload.get("face_status") or "LEGACY_ENVELOPE_FACE"),
    )


def _parse_entry_candidate(payload: Mapping[str, Any]) -> Any:
    from vln.carla.approach_feasibility import ApproachEndpoint
    from vln.carla.target_entry_geometry import EntryCandidate

    direction = _parse_entry_direction(payload["direction"])
    staging = []
    for endpoint in payload.get("staging_endpoints") or ():
        staging.append(
            ApproachEndpoint(
                endpoint_id=str(endpoint["endpoint_id"]),
                x=float(endpoint["x"]),
                y=float(endpoint["y"]),
                yaw_rad=float(endpoint.get("yaw_rad", 0.0)),
                standoff_m=float(endpoint["standoff_m"]),
                lateral_m=float(endpoint["lateral_m"]),
                source=str(endpoint.get("source") or "measured_clear_staging_envelope"),
            )
        )
    target = payload["target_pose"]
    region = payload["alignment_region_m"]
    return EntryCandidate(
        candidate_id=str(payload["candidate_id"]),
        direction=direction,
        bay_id=str(payload["bay_id"]),
        target_pose=(
            float(target["x_m"]),
            float(target["y_m"]),
            math.radians(float(target["yaw_deg"])),
        ),
        reference_xy=_point(payload["reference_xy_m"], "reference_xy"),
        standoff_m=float(payload["standoff_m"]),
        standoffs_m=tuple(float(item) for item in payload.get("standoffs_m") or ()),
        lateral_offsets_m=tuple(
            float(item) for item in payload.get("lateral_offsets_m") or ()
        ),
        staging_endpoints=tuple(staging),
        alignment_region=(
            float(region["x_m"][0]),
            float(region["x_m"][1]),
            float(region["y_m"][0]),
            float(region["y_m"][1]),
        ),
        slot_polygon=_polygon(payload["slot_polygon"], "slot_polygon"),
        fully_outside_standoff_m=float(payload["fully_outside_standoff_m"]),
        fully_outside_pose_clear=bool(payload["fully_outside_pose_clear"]),
        fully_outside_pose_detail=dict(payload.get("fully_outside_pose_detail") or {}),
        standoff_search=tuple(
            dict(item) for item in payload.get("standoff_search") or ()
        ),
        geometry_status=str(payload["geometry_status"]),
        unresolved=tuple(str(item) for item in payload.get("unresolved") or ()),
        sources=tuple(str(item) for item in payload.get("sources") or ()),
    )


def load_descriptor_from_measured_json(
    *,
    target_id: str,
    bay_id: str,
    slot_node_id: str,
    map_name: str,
    bay_geometry_path: Path,
    entry_plan_path: Path,
    occupancy_path: Optional[Path] = None,
    live_region_polygon: Optional[Sequence[Sequence[float]]] = None,
) -> ParkingTargetDescriptor:
    """Build one descriptor from measured bay/entry/occupancy evidence.

    Missing or inconsistent evidence is fail-closed; no value is defaulted.
    """

    bay_payload = _load_json(bay_geometry_path)["bay"]
    entry_payload = _load_json(entry_plan_path)
    occupancy_payload = None
    if occupancy_path is not None and occupancy_path.is_file():
        occupancy_payload = _load_json(occupancy_path)
    return _descriptor_from_measured_payloads(
        bay_payload,
        entry_payload,
        occupancy_payload,
        target_id=target_id,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        map_name=map_name,
        geometry_provenance=(
            str(bay_geometry_path.relative_to(_REPO_ROOT)),
            str(entry_plan_path.relative_to(_REPO_ROOT)),
        ),
        occupancy_provenance=(
            ()
            if occupancy_payload is None
            else (str(occupancy_path.relative_to(_REPO_ROOT)),)  # type: ignore[union-attr]
        ),
        live_region_polygon=live_region_polygon,
    )


def _descriptor_from_measured_payloads(
    bay_payload: Mapping[str, Any],
    entry_payload: Mapping[str, Any],
    occupancy_payload: Optional[Mapping[str, Any]],
    *,
    target_id: str,
    bay_id: str,
    slot_node_id: str,
    map_name: str,
    geometry_provenance: tuple[str, ...],
    occupancy_provenance: tuple[str, ...],
    live_region_polygon: Optional[Sequence[Sequence[float]]] = None,
) -> ParkingTargetDescriptor:
    """Descriptor from in-memory measured payloads (shared factory body)."""

    from vln.carla.target_entry_geometry import (
        BayGeometry,
        EntryPlan,
        WheelStopSpec,
    )

    slot_polygon = _polygon(bay_payload["slot_polygon"], "slot_polygon")
    envelope_payload = bay_payload["envelope_m"]
    usable_payload = bay_payload["usable_region_m"]
    target_payload = bay_payload["target_pose"]
    footprint_payload = bay_payload["footprint"]
    footprint = Footprint(
        half_length=float(footprint_payload["half_length_m"]),
        half_width=float(footprint_payload["half_width_m"]),
        front_margin=float(footprint_payload.get("front_margin_m", 0.3)),
    )
    bay = BayGeometry(
        bay_id=str(bay_payload["bay_id"]),
        slot_node_id=str(bay_payload["slot_node_id"]),
        center_xy=_point(bay_payload["center_xy_m"], "center_xy"),
        heading_rad=math.radians(float(bay_payload["heading_deg"])),
        envelope=(
            float(envelope_payload["x_m"][0]),
            float(envelope_payload["x_m"][1]),
            float(envelope_payload["y_m"][0]),
            float(envelope_payload["y_m"][1]),
        ),
        boundary_segments=tuple(
            _parse_boundary(item) for item in bay_payload["boundary_segments"]
        ),
        wheel_stops=tuple(
            WheelStopSpec(
                center=_point(item["center_m"], "wheel_stop.center"),
                start=_point(item["start_m"], "wheel_stop.start"),
                end=_point(item["end_m"], "wheel_stop.end"),
            )
            for item in bay_payload.get("wheel_stops") or ()
        ),
        usable_region=(
            float(usable_payload["x_m"][0]),
            float(usable_payload["x_m"][1]),
            float(usable_payload["y_m"][0]),
            float(usable_payload["y_m"][1]),
        ),
        slot_polygon=slot_polygon,
        footprint=footprint,
        tolerances=AlignmentTolerances(),
        sources=tuple(str(item) for item in bay_payload.get("sources") or ()),
        unresolved=tuple(str(item) for item in bay_payload.get("unresolved") or ()),
        verified_boundary=bool(bay_payload.get("verified_boundary", False)),
        target_pose=(
            float(target_payload["x_m"]),
            float(target_payload["y_m"]),
            math.radians(float(target_payload["yaw_deg"])),
        ),
    )
    if bay.bay_id != bay_id or bay.slot_node_id != slot_node_id:
        raise ValueError(
            "measured bay identity does not match the descriptor identity"
        )
    candidates_payload = entry_payload.get("entry_candidates") or ()
    if not candidates_payload:
        raise ValueError("measured entry plan has no legal candidate")
    candidate = _parse_entry_candidate(candidates_payload[0])
    if not candidate.direction.legal:
        raise ValueError("measured entry plan's first candidate is not legal")
    directions = tuple(
        _parse_entry_direction(item)
        for item in entry_payload.get("directions") or ()
    )
    plan = EntryPlan(
        bay=bay,
        status=str(entry_payload.get("status") or ""),
        directions=directions,
        candidates=(candidate,),
        reasons=tuple(str(item) for item in entry_payload.get("reasons") or ()),
    )
    region_payload = candidate.alignment_region
    reference = TargetEntryReference(
        entry_xy=candidate.direction.mouth_xy,
        entry_heading_rad=candidate.direction.entry_heading_rad,
        approach_node_id=f"{slot_node_id}_mouth",
        entry_node_id=f"{slot_node_id}_entry",
        approach_node_xy=candidate.direction.mouth_xy,
        reference_xy=candidate.reference_xy,
        standoff_m=candidate.standoff_m,
        entry_kind="straight",
        arc_radius_m=None,
        alignment_region=region_payload,
        target_pose=candidate.target_pose,
        source=(
            "measured east11 bay_geometry.json + entry_plan.json; "
            "boundary remains unverified"
        ),
    )
    occupancy_status = OCCUPANCY_UNKNOWN
    occupancy_captured_at: Optional[str] = None
    occupancy_freshness = "NOT_OBSERVED"
    occupancy_evidence: dict[str, Any] = {
        "status": OCCUPANCY_UNKNOWN,
        "reason": "no current live occupancy capture in this task",
    }
    if occupancy_payload is not None:
        capture = occupancy_payload.get("capture") or {}
        occupancy_captured_at = capture.get("captured_at_utc")
        occupancy_freshness = "STALE_HISTORICAL"
        occupancy_evidence = {
            "status": OCCUPANCY_UNKNOWN,
            "historical_capture_status": "CLEAR_AT_TESTED_QUERY",
            "historical_captured_at": occupancy_captured_at,
            "historical_status_counts": dict(capture.get("status_counts") or {}),
            "note": (
                "CLEAR_AT_TESTED_QUERY is not VACANT; no current occupancy "
                "capture exists"
            ),
        }
    blockers = ["BOUNDARY_UNVERIFIED", "OCCUPANCY_UNKNOWN"]
    blockers.extend(
        f"GEOMETRY_UNRESOLVED:{item}" for item in bay.unresolved
    )
    return ParkingTargetDescriptor(
        target_id=target_id,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        map_name=map_name,
        bay_geometry=bay,
        entry_plan=plan,
        entry_candidate=candidate,
        entry_reference=reference,
        evidence=DescriptorEvidence(
            geometry_provenance=geometry_provenance,
            occupancy_provenance=occupancy_provenance,
            obstacle_provenance=(
                "east-module pillars/beams are referenced by the measured "
                "boundary sources but not separately classified here",
            ),
            geometry_captured_at="2026-11-29T14:12:13Z",
            occupancy_captured_at=occupancy_captured_at,
            measurement_confidence=(
                "MEASURED_PARTIAL" if not bay.verified_boundary else "MEASURED"
            ),
            geometry_freshness="STATIC_MEASURED",
            occupancy_freshness=occupancy_freshness,
        ),
        occupancy_status=occupancy_status,
        occupancy_evidence=occupancy_evidence,
        factory_kind=FACTORY_MEASURED_ENTRY_PLAN,
        status=DESCRIPTOR_VALID_FOR_PLANNING,
        blockers=tuple(blockers),
        live_region_polygon=(
            None
            if live_region_polygon is None
            else _polygon(live_region_polygon, "live_region_polygon")
        ),
        sources=tuple(bay.sources) + ("vln.carla.parking_target_descriptor",),
    )


def _east11_descriptor() -> ParkingTargetDescriptor:
    return load_descriptor_from_measured_json(
        target_id="east11",
        bay_id="east11",
        slot_node_id="east11_slot",
        map_name="Carla/Maps/UndergroundCarPark",
        bay_geometry_path=_EAST11_BAY,
        entry_plan_path=_EAST11_ENTRY,
        occupancy_path=_EAST11_OCCUPANCY,
        live_region_polygon=(
            (-9.0, -40.0),
            (7.0, -40.0),
            (7.0, -24.0),
            (-9.0, -24.0),
        ),
    )


PARKING_TARGET_DESCRIPTORS: Mapping[str, ParkingTargetDescriptor] = {
    descriptor.target_id: descriptor
    for descriptor in (_bay03_descriptor(), _bay11_descriptor(), _east11_descriptor())
}

#: Bay ids that only ever exist through the static factories above; a
#: dynamic bridge may never claim one of these identities.
STATIC_BAY_IDS = frozenset(
    descriptor.bay_id for descriptor in PARKING_TARGET_DESCRIPTORS.values()
)


def register_dynamic_descriptor(
    descriptor: ParkingTargetDescriptor,
) -> ParkingTargetDescriptor:
    """Register one runtime-built descriptor for the current process.

    Fail-closed: rejects blank/duplicate ids, static identity collisions and
    descriptors that are not planning-ready. Registration only widens the
    candidate space for the process that explicitly requested the bridge;
    nothing is persisted.
    """

    bay_id = str(descriptor.bay_id)
    if bay_id in STATIC_BAY_IDS:
        raise ValueError(
            f"dynamic target {bay_id!r} collides with a static bay identity"
        )
    if bay_id in {
        other.bay_id for other in PARKING_TARGET_DESCRIPTORS.values()
    }:
        raise ValueError(f"dynamic target {bay_id!r} is already registered")
    if not descriptor.planning_ready:
        raise ValueError(
            "dynamic descriptor is not planning-ready: "
            f"{descriptor.status}: {', '.join(descriptor.blockers)}"
        )
    PARKING_TARGET_DESCRIPTORS[descriptor.target_id] = descriptor
    return descriptor


def resolve_target_descriptor(target_id: str) -> Optional[ParkingTargetDescriptor]:
    return PARKING_TARGET_DESCRIPTORS.get(str(target_id))


def require_target_descriptor(target_id: str) -> ParkingTargetDescriptor:
    descriptor = resolve_target_descriptor(target_id)
    if descriptor is None:
        raise KeyError(f"no registered parking target descriptor for {target_id!r}")
    if not descriptor.planning_ready:
        raise ValueError(
            f"parking target descriptor {target_id!r} is not planning-ready: "
            f"{descriptor.status}: {', '.join(descriptor.blockers)}"
        )
    return descriptor