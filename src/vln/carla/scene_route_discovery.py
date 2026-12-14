"""CAP-18.03-02-02: consume discovered targets and search/validate routes.

This module is an orchestration layer over existing production stages, not a
second planner:

* the CAP-18.03-02-01 inventory supplies target identity, geometry and
  occupancy provenance;
* the current ``SceneGeometryModel`` re-associates that identity to the live
  measured scene;
* ``build_live_bay_geometry``, ``verify_boundary_support``,
  ``classify_boundary_semantics``, ``derive_measured_entry_faces`` and
  ``derive_slot_from_bay_geometry`` produce the measured bay/Entry geometry;
* ``plan_joint_scene`` / ``plan_scene_derived_parking`` and
  ``plan_rejection_driven_regeneration`` perform the route search;
* ``assess_joint_plan`` and the Skill Composer/Validator gate the result.

Nothing here moves a vehicle or creates a Kernel session. A route is feasible
only when the production joint plan selects a feasible candidate, the connector
assessment is ``OBSERVED_CLEAR``, and the SkillGraph Validator passes. An
inventory target is never deleted because its route is infeasible.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.boundary_semantics import (
    UNKNOWN_BOUNDARY,
    classify_boundary_semantics,
)
from vln.carla.boundary_verification import verify_boundary_support
from vln.carla.connector_assessment import (
    ROUTE_OBSERVED_CLEAR,
    ConnectorEvidenceContext,
    assess_joint_plan,
)
from vln.carla.directional_usability import (
    assess_directional_usable_region,
)
from vln.carla.joint_parking import (
    JointParkingPlan,
    JointPlanningStatus,
    VehicleStartPose,
)
from vln.carla.live_bay_geometry import (
    LiveBayGeometryResult,
    build_live_bay_geometry,
)
from vln.carla.measured_entry_geometry import derive_measured_entry_faces
from vln.carla.parking_target_discovery import (
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    OCCUPANCY_OUTSIDE_COVERAGE,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_UNKNOWN,
    TARGET_INVALID,
    TARGET_UNKNOWN,
    TARGET_VALID,
    ParkingTargetRecord,
)
from vln.carla.runtime_occupancy import (
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_OUTSIDE,
    occupancy_for_footprint,
)
from vln.carla.scene_adaptive_planning import (
    EgoObservation,
    MeasuredParkingTarget,
    OccupancyEvidence,
)
from vln.carla.scene_derived_planning import (
    SceneDerivedPlanningInput,
    build_scene_derived_planning_input,
    plan_scene_derived_parking,
)
from vln.carla.scene_geometry import (
    CANDIDATE_DISCOVERED,
    ParkingCandidate,
    SceneGeometryModel,
    normalize_candidate_orientation,
)
from vln.skills.scene_pipeline import scene_facts_from_inventory
from vln.carla.scene_target_geometry import (
    SLOT_ENTRY_DERIVED,
    SLOT_GEOMETRY_MEASURED,
    SceneTargetInventory,
    SlotDetectionConfig,
    derive_slot_from_bay_geometry,
)
from vln.carla.target_entry_geometry import BOUNDARY_OPEN, BoundarySpec
from vln.carla.rejection_regeneration import (
    TERMINATION_FEASIBLE_FOUND,
    TERMINATION_PENDING_EVIDENCE,
    plan_rejection_driven_regeneration,
)
from vln.carla.north_w6_connector_search import CellGrid, SearchInputs
from vln.carla.north_strip_w6_reassessment import W6Inputs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances
from vln.skills import (
    CompositionRequest,
    JointCandidateEvidence,
    ParkingTaskSpec,
    PlanVerdict,
    PlanningEvidence,
    SceneFacts,
    SkillComposer,
    SkillGraphValidator,
    build_default_registry,
)

__all__ = [
    "ROUTE_DISCOVERY_SCHEMA",
    "ELIGIBLE",
    "DEFERRED_OCCUPIED",
    "DEFERRED_UNKNOWN_OCCUPANCY",
    "DEFERRED_OUTSIDE_COVERAGE",
    "NOT_ELIGIBLE",
    "TargetEligibility",
    "TargetBinding",
    "TargetRouteResult",
    "RouteDiscoveryResult",
    "load_target_inventory",
    "preflight_targets",
    "merge_observed_grid",
    "bind_discovered_target",
    "search_and_validate_route",
    "discover_and_search",
]

ROUTE_DISCOVERY_SCHEMA = "vln.carla.scene_route_discovery.v1"

ELIGIBLE = "ELIGIBLE_FOR_ROUTE_SEARCH"
DEFERRED_OCCUPIED = "DEFERRED_TARGET_OCCUPIED"
DEFERRED_UNKNOWN_OCCUPANCY = "DEFERRED_UNKNOWN_OCCUPANCY"
DEFERRED_OUTSIDE_COVERAGE = "DEFERRED_OUTSIDE_COVERAGE"
NOT_ELIGIBLE = "NOT_ELIGIBLE"

_ROUND = 6
_EPS = 1e-6


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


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


@dataclass(frozen=True)
class TargetEligibility:
    target_id: str
    status: str
    reasons: tuple[str, ...]
    target_status: str
    occupancy_status: str
    candidate_id: Optional[str] = None
    current_candidate_present: bool = False

    def to_metadata(self) -> dict:
        return {
            "target_id": self.target_id,
            "status": self.status,
            "reasons": list(self.reasons),
            "target_status": self.target_status,
            "occupancy_status": self.occupancy_status,
            "candidate_id": self.candidate_id,
            "current_candidate_present": self.current_candidate_present,
        }


@dataclass(frozen=True)
class TargetBinding:
    target_id: str
    candidate_id: str
    status: str
    reasons: tuple[str, ...]
    bay: Any = None
    slot: Any = None
    entry_candidate: Any = None
    alignment_target: Any = None
    planning_input: Optional[SceneDerivedPlanningInput] = None
    geometry_result: Optional[LiveBayGeometryResult] = None
    boundary_verification: Any = None
    boundary_semantics: tuple[Any, ...] = ()
    mouth_segment: Optional[tuple[tuple[float, float], tuple[float, float]]] = None
    verified_open_mouth: bool = False
    verified_boundary: bool = False
    production_ready: bool = False
    production_blockers: tuple[str, ...] = ()
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "target_id": self.target_id,
            "candidate_id": self.candidate_id,
            "status": self.status,
            "reasons": list(self.reasons),
            "bay_present": self.bay is not None,
            "slot_geometry_status": (
                None if self.slot is None else self.slot.geometry_status
            ),
            "entry_status": (
                None if self.slot is None else self.slot.entry_status
            ),
            "entry_geometry_status": (
                None
                if self.entry_candidate is None
                else self.entry_candidate.geometry_status
            ),
            "alignment_target_present": self.alignment_target is not None,
            "mouth_segment_m": (
                None
                if self.mouth_segment is None
                else [
                    [round(self.mouth_segment[0][0], 6), round(self.mouth_segment[0][1], 6)],
                    [round(self.mouth_segment[1][0], 6), round(self.mouth_segment[1][1], 6)],
                ]
            ),
            "verified_open_mouth": self.verified_open_mouth,
            "verified_boundary": self.verified_boundary,
            "production_ready": self.production_ready,
            "production_blockers": list(self.production_blockers),
            "boundary_verification": (
                None
                if self.boundary_verification is None
                else self.boundary_verification.to_metadata()
            ),
            "boundary_semantics": [
                item.to_metadata() for item in self.boundary_semantics
            ],
            "planning_input": (
                None
                if self.planning_input is None
                else self.planning_input.to_metadata()
            ),
            "provenance": _jsonable(self.provenance),
        }


@dataclass(frozen=True)
class TargetRouteResult:
    target_id: str
    candidate_id: str
    binding_status: str
    route_feasible: bool
    termination: Optional[str]
    selected_candidate_id: Optional[str]
    round_summaries: tuple[Mapping[str, Any], ...]
    assessment: Mapping[str, Any]
    planning_evidence_present: bool
    composition_status: Optional[str]
    validation_ok: Optional[bool]
    validation_issues: tuple[str, ...]
    rejection_reasons: tuple[str, ...]
    provenance: Mapping[str, Any]
    assessment_candidate_id: Optional[str] = None

    def to_metadata(self) -> dict:
        return {
            "target_id": self.target_id,
            "candidate_id": self.candidate_id,
            "binding_status": self.binding_status,
            "route_feasible": self.route_feasible,
            "termination": self.termination,
            "selected_candidate_id": self.selected_candidate_id,
            "assessment_candidate_id": self.assessment_candidate_id,
            "rounds": [dict(item) for item in self.round_summaries],
            "assessment": dict(self.assessment),
            "planning_evidence_present": self.planning_evidence_present,
            "composition_status": self.composition_status,
            "validation_ok": self.validation_ok,
            "validation_issues": list(self.validation_issues),
            "rejection_reasons": list(self.rejection_reasons),
            "provenance": _jsonable(self.provenance),
        }


@dataclass(frozen=True)
class RouteDiscoveryResult:
    schema_version: str
    scene_id: str
    ego: Mapping[str, Any]
    occupancy: Mapping[str, Any]
    eligibility: tuple[TargetEligibility, ...]
    results: tuple[TargetRouteResult, ...]
    summary: Mapping[str, Any]
    provenance: Mapping[str, Any]
    #: CAP-18.03-02-05: scene-semantic occupancy reconciliation audit.
    occupancy_reconciliation: Optional[Mapping[str, Any]] = None

    def to_metadata(self) -> dict:
        payload = {
            "schema": self.schema_version,
            "scene_id": self.scene_id,
            "ego": dict(self.ego),
            "occupancy": dict(self.occupancy),
            "eligibility": [item.to_metadata() for item in self.eligibility],
            "results": [item.to_metadata() for item in self.results],
            "summary": _jsonable(self.summary),
            "provenance": _jsonable(self.provenance),
        }
        if self.occupancy_reconciliation is not None:
            payload["occupancy_reconciliation"] = _jsonable(
                self.occupancy_reconciliation
            )
        return payload

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination


# --------------------------------------------------------------------------- #
# Inventory consumption
# --------------------------------------------------------------------------- #


def _record_from_metadata(value: Mapping[str, Any]) -> ParkingTargetRecord:
    geometry = dict(value.get("geometry") or {})
    record = ParkingTargetRecord(
        target_id=str(value["target_id"]),
        source_candidate_id=str(value["source_candidate_id"]),
        level_id=str(value["level_id"]),
        scene=dict(value.get("scene") or {}),
        geometry=geometry,
        semantic=dict(value.get("semantic") or {}),
        occupancy=dict(value.get("occupancy") or {}),
        boundary=dict(value.get("boundary") or {}),
        observation_coverage=dict(value.get("observation_coverage") or {}),
        evidence=dict(value.get("evidence") or {}),
        semantic_status=str(value["semantic_status"]),
        geometric_status=str(value["geometric_status"]),
        evidence_status=str(value["evidence_status"]),
        route_feasibility=str(value.get("route_feasibility") or "NOT_EVALUATED"),
        target_status=str(value["target_status"]),
        rejection_reasons=tuple(value.get("rejection_reasons") or ()),
        duplicate_of=value.get("duplicate_of"),
        score=float(value.get("score") or 0.0),
    )
    return record


def load_target_inventory(
    paths: Sequence[str | Path],
) -> tuple[ParkingTargetRecord, ...]:
    """Read CAP-18.03-02-01 target inventories and dedupe by target identity.

    The best record per identity is kept: a VALID record outranks UNKNOWN, and
    a measured-clear occupancy outranks the other states. No target is dropped.
    """

    best: dict[str, tuple[tuple[int, int], ParkingTargetRecord]] = {}
    for path in paths:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
        for value in payload.get("records") or ():
            record = _record_from_metadata(value)
            rank = (
                0 if record.target_status == TARGET_VALID else 1,
                0
                if record.occupancy.get("status") == OCCUPANCY_CLEAR_AT_TESTED_QUERY
                else 1,
            )
            existing = best.get(record.target_id)
            if existing is None or rank < existing[0]:
                best[record.target_id] = (rank, record)
    return tuple(item[1] for item in best.values())


# --------------------------------------------------------------------------- #
# Eligibility preflight
# --------------------------------------------------------------------------- #


def _target_footprint_status(
    record: ParkingTargetRecord,
    occupancy: Any,
) -> tuple[str, dict]:
    center = record.geometry.get("center_xy_m") or ()
    heading = float(record.geometry.get("heading_deg") or 0.0)
    if len(center) != 2:
        return OCCUPANCY_UNKNOWN, {"reason": "TARGET_CENTER_UNAVAILABLE"}
    status, detail = occupancy_for_footprint(
        occupancy,
        PARKING_FOOTPRINT,
        float(center[0]),
        float(center[1]),
        math.radians(heading),
    )
    if status == SLOT_OCCUPANCY_CLEAR:
        return OCCUPANCY_CLEAR_AT_TESTED_QUERY, detail
    if status == SLOT_OCCUPANCY_OUTSIDE:
        return OCCUPANCY_OUTSIDE_COVERAGE, detail
    if status == "OCCUPIED":
        return OCCUPANCY_OCCUPIED, detail
    return OCCUPANCY_UNKNOWN, detail


def preflight_targets(
    records: Sequence[ParkingTargetRecord],
    *,
    model: SceneGeometryModel,
    occupancy: Any,
) -> tuple[TargetEligibility, ...]:
    """Classify every inventory target before any route search.

    Target validity and route eligibility are separate: an ineligible target
    keeps its identity and its recorded reasons.
    """

    by_id = {item.candidate_id: item for item in model.candidates}
    result: list[TargetEligibility] = []
    for record in records:
        candidate = by_id.get(record.source_candidate_id)
        present = candidate is not None
        reasons: list[str] = []
        if record.target_status == TARGET_INVALID:
            status = NOT_ELIGIBLE
            reasons.extend(record.rejection_reasons or ("TARGET_INVALID",))
        elif record.target_status == TARGET_UNKNOWN:
            status = NOT_ELIGIBLE
            reasons.append("TARGET_VALIDITY_UNKNOWN")
        elif not present:
            status = NOT_ELIGIBLE
            reasons.append("TARGET_NOT_IN_CURRENT_SCENE")
        else:
            occupancy_status, detail = _target_footprint_status(record, occupancy)
            if occupancy_status == OCCUPANCY_CLEAR_AT_TESTED_QUERY:
                status = ELIGIBLE
            elif occupancy_status == OCCUPANCY_OCCUPIED:
                status = DEFERRED_OCCUPIED
                reasons.append("TARGET_OCCUPIED_IN_CURRENT_OBSERVATION")
            elif occupancy_status == OCCUPANCY_OUTSIDE_COVERAGE:
                status = DEFERRED_OUTSIDE_COVERAGE
                reasons.append("TARGET_OUTSIDE_CURRENT_COVERAGE")
            else:
                status = DEFERRED_UNKNOWN_OCCUPANCY
                reasons.append("TARGET_OCCUPANCY_UNKNOWN")
            if detail.get("outside_coverage"):
                reasons.append("TARGET_FOOTPRINT_OUTSIDE_GRID")
        result.append(
            TargetEligibility(
                target_id=record.target_id,
                status=status,
                reasons=tuple(dict.fromkeys(reasons)),
                target_status=record.target_status,
                occupancy_status=record.occupancy.get("status") or "UNKNOWN",
                candidate_id=record.source_candidate_id,
                current_candidate_present=present,
            )
        )
    return tuple(result)


# --------------------------------------------------------------------------- #
# Measured target binding
# --------------------------------------------------------------------------- #


def _match_candidate(
    model: SceneGeometryModel, record: ParkingTargetRecord
) -> tuple[Optional[ParkingCandidate], tuple[str, ...]]:
    exact = next(
        (
            item
            for item in model.candidates
            if item.candidate_id == record.source_candidate_id
        ),
        None,
    )
    if exact is None:
        return None, ("CANDIDATE_NOT_IN_CURRENT_MODEL",)
    center = record.geometry.get("center_xy_m") or (None, None)
    if center[0] is not None:
        distance = math.hypot(
            exact.center_world_m[0] - float(center[0]),
            exact.center_world_m[1] - float(center[1]),
        )
        if distance > 0.10:
            return exact, (f"CANDIDATE_CENTER_MISMATCH:{distance:.3f}m",)
    if abs(exact.heading_deg - float(record.geometry.get("heading_deg") or 0.0)) > 0.5:
        return exact, ("CANDIDATE_HEADING_MISMATCH",)
    return exact, ()


def _generic_search_inputs(
    cells: CellGrid,
    *,
    center_xy: tuple[float, float],
    heading_rad: float,
) -> SearchInputs:
    w6 = W6Inputs(
        evidence_dir=Path("."),
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(*cells.coverage_bounds),
        target_center_xy=(float(center_xy[0]), float(center_xy[1])),
        target_heading_rad=float(heading_rad),
        edge_y_m=float(center_xy[1]),
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=None,
        south_line=None,
        east_visual_boundary=None,
        wheel_stop_polygon=(),
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="scene route discovery",
    )
    return SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})


def _promote_region(region: Any) -> Any:
    """Promote one measured region only when every production input is met."""

    ready = bool(
        region.status == "FEASIBLE_CANDIDATE"
        and not region.selected_region_unknown
        and not region.selected_region_outside
        and not region.unverified_constraint_ids
        and not region.blockers
    )
    return replace(region, production_ready=ready)


def bind_discovered_target(
    *,
    record: ParkingTargetRecord,
    model: SceneGeometryModel,
    occupancy: Any,
    world: Any,
    carla_module: Any,
    scene_id: str,
    observation_id: str,
    frame: int,
    timestamp_utc: str,
    floor_z_m: float,
) -> TargetBinding:
    """Associate an inventory target to measured bay/Entry geometry."""

    reasons: list[str] = []
    candidate, match_reasons = _match_candidate(model, record)
    reasons.extend(match_reasons)
    if candidate is None:
        return TargetBinding(
            target_id=record.target_id,
            candidate_id=record.source_candidate_id,
            status="CANDIDATE_NOT_IN_CURRENT_SCENE",
            reasons=tuple(reasons),
        )
    if candidate.status != CANDIDATE_DISCOVERED:
        reasons.append(f"CURRENT_CANDIDATE_STATUS:{candidate.status}")

    orientation = normalize_candidate_orientation(candidate)
    if not orientation.supported:
        return TargetBinding(
            target_id=record.target_id,
            candidate_id=candidate.candidate_id,
            status="ENTRY_AXIS_UNSUPPORTED",
            reasons=tuple(reasons) + (orientation.reason,),
            provenance={"orientation": orientation.to_metadata()},
        )
    oriented = orientation.candidate
    bay, converted, unresolved = build_live_bay_geometry(
        model,
        oriented,
        bay_id=record.target_id,
        slot_node_id=f"{record.target_id}:slot",
    )
    if bay is None:
        return TargetBinding(
            target_id=record.target_id,
            candidate_id=candidate.candidate_id,
            status="BAY_GEOMETRY_UNAVAILABLE",
            reasons=tuple(reasons) + tuple(unresolved),
        )

    polygon = tuple(
        (float(point[0]), float(point[1])) for point in bay.slot_polygon
    )
    mouth = (polygon[2], polygon[3])
    mouth_mid = (
        0.5 * (mouth[0][0] + mouth[1][0]),
        0.5 * (mouth[0][1] + mouth[1][1]),
    )
    verification = verify_boundary_support(
        world,
        carla_module,
        bay_id=record.target_id,
        slot_node_id=f"{record.target_id}:slot",
        polygon=polygon,
        entry_xy=mouth_mid,
        floor_z_m=float(floor_z_m),
        timestamp_utc=timestamp_utc,
        frame=frame,
    )
    mouth_spec = BoundarySpec(
        edge_id="verified_open_mouth",
        start=mouth[0],
        end=mouth[1],
        kind=BOUNDARY_OPEN,
        source="CARLA world.cast_ray verified open entry edge",
    )
    bay_with_mouth = replace(
        bay, boundary_segments=bay.boundary_segments + (mouth_spec,)
    )
    semantics = classify_boundary_semantics(
        bay_with_mouth,
        target_identity={
            "target_id": record.target_id,
            "candidate_id": candidate.candidate_id,
        },
        scene_id=scene_id,
        entry_xy=mouth_mid,
        boundary_verification=verification,
        observation={
            "scene_id": scene_id,
            "observation_id": observation_id,
            "frame": frame,
            "captured_at_utc": timestamp_utc,
        },
        entry_evidence={"legal": True, "evidence_refs": ("open_mouth",)},
        now_utc=datetime.now(timezone.utc),
        max_age_s=None,
    )
    unresolved_types = {
        item.boundary_type for item in semantics if item.boundary_type == UNKNOWN_BOUNDARY
    }
    open_entry = any(
        item.boundary_type != UNKNOWN_BOUNDARY
        and item.verification_status == "ENTRY_OPEN_WITH_MEASURED_ENTRY"
        for item in semantics
    )
    open_mouth_verified = bool(
        verification.entry_status == "ENTRY_OPEN"
        and any(
            edge.role == "ENTRY" and edge.verified for edge in verification.edges
        )
        and open_entry
        and not unresolved_types
    )
    supports = tuple(
        side
        for side in oriented.supported_sides
        if side.side != oriented.open_side
    )
    faces = derive_measured_entry_faces(
        bay_with_mouth, supported_sides=supports
    )
    directions = faces.to_directions()
    if not directions:
        return TargetBinding(
            target_id=record.target_id,
            candidate_id=candidate.candidate_id,
            status="ENTRY_FACE_UNAVAILABLE",
            reasons=tuple(reasons) + tuple(faces.unresolved or ()),
            bay=bay,
            boundary_verification=verification,
            boundary_semantics=semantics,
            mouth_segment=mouth,
            verified_open_mouth=open_mouth_verified,
            verified_boundary=False,
        )

    # The open mouth is verified by real ray support. Remove the generic
    # "open side has no support" findings, which the verification just
    # replaced; every other unresolved finding is retained.
    kept_unresolved = tuple(
        item
        for item in unresolved
        if not (
            item.startswith("no_measured_boundary_support:")
            or item.startswith(
                f"side_support_rejected:{oriented.open_side}:"
            )
        )
    )
    verified_boundary = bool(open_mouth_verified and not unresolved_types)
    bay_verified = replace(
        bay,
        verified_boundary=verified_boundary,
        unresolved=kept_unresolved,
    )
    inputs = _generic_search_inputs(
        occupancy.cells,
        center_xy=(
            float(candidate.center_world_m[0]),
            float(candidate.center_world_m[1]),
        ),
        heading_rad=float(bay.heading_rad),
    )
    regions = {}
    for direction in directions:
        region = assess_directional_usable_region(
            bay_verified,
            direction,
            inputs=inputs,
            footprint=PARKING_FOOTPRINT,
        )
        regions[direction.direction_id] = _promote_region(region)
    slot = derive_slot_from_bay_geometry(
        bay_verified,
        inputs,
        slot_id=f"{record.target_id}:slot",
        entry_directions=directions,
        directional_regions=regions,
    )
    entry_candidate = slot.entry_candidate
    alignment_target = slot.alignment_target
    production_ready = bool(
        verified_boundary
        and slot.geometry_status == SLOT_GEOMETRY_MEASURED
        and entry_candidate is not None
        and entry_candidate.geometry_status == "production_route"
        and alignment_target is not None
        and any(region.production_ready for region in regions.values())
    )
    geometry_result = LiveBayGeometryResult(
        bay=bay_verified,
        slot=slot,
        inventory=None,
        boundaries=converted.boundaries,
        wheel_stops=converted.wheel_stops,
        entry_faces=directions,
        directional_regions=tuple(regions.values()),
        provenance={
            "source": "vln.carla.scene_route_discovery",
            "candidate_id": candidate.candidate_id,
            "orientation": orientation.to_metadata(),
        },
        unresolved=kept_unresolved,
        production_eligible=production_ready,
    )
    return TargetBinding(
        target_id=record.target_id,
        candidate_id=candidate.candidate_id,
        status="BOUND" if entry_candidate is not None else "ENTRY_UNRESOLVED",
        reasons=tuple(dict.fromkeys(reasons + list(kept_unresolved))),
        bay=bay_verified,
        slot=slot,
        entry_candidate=entry_candidate,
        alignment_target=alignment_target,
        geometry_result=geometry_result,
        boundary_verification=verification,
        boundary_semantics=semantics,
        mouth_segment=mouth,
        verified_open_mouth=open_mouth_verified,
        verified_boundary=verified_boundary,
        production_ready=production_ready,
        production_blockers=(
            () if production_ready else tuple(
                item for item in geometry_result.unresolved
            )
        ),
        provenance={
            "orientation": orientation.to_metadata(),
            "support_validation": "build_live_bay_geometry",
            "mouth_verification": verification.to_metadata(),
            "boundary_semantics": [item.to_metadata() for item in semantics],
            "region_production": {
                key: region.production_ready for key, region in regions.items()
            },
        },
    )


def _boundary_records(binding: TargetBinding) -> tuple[Mapping[str, Any], ...]:
    records: list[Mapping[str, Any]] = []
    for item in binding.boundary_semantics:
        if item.boundary_type == UNKNOWN_BOUNDARY:
            continue
        records.append(
            {
                "boundary_id": item.boundary_id,
                "boundary_type": item.boundary_type,
                "segment": {
                    "start_m": list(item.start_m),
                    "end_m": list(item.end_m),
                },
                "verification_status": item.verification_status,
                "evidence_source": item.evidence_source,
                "frame": item.frame,
                "timestamp_utc": item.timestamp_utc,
                "observation_id": item.observation_id,
            }
        )
    return tuple(records)


_ASSESSMENT_CANDIDATE_CLASSES = frozenset(
    {
        "PENDING_BOUNDARY_VERIFICATION",
        "PENDING_BOUNDARY",
        "PENDING_REQUIRED_EVIDENCE",
        "PENDING_DOWNSTREAM",
        "UNKNOWN",
    }
)


def _is_assessment_candidate(candidate: Any) -> bool:
    """A production candidate that may enter JPA/skill assessment but is not executable."""

    if candidate is None or bool(getattr(candidate, "feasible", False)):
        return False
    if str(getattr(candidate, "classification", "")) not in _ASSESSMENT_CANDIDATE_CLASSES:
        return False
    connector = dict(getattr(candidate, "connector", {}) or {})
    for key in (
        "hard_failures",
        "blocking_reasons",
    ):
        values = tuple(connector.get(key) or ())
        if any(
            str(value)
            not in _ASSESSMENT_CANDIDATE_CLASSES
            and not str(value).startswith("PENDING")
            for value in values
        ):
            return False
    if int(connector.get("known_obstacle_pose_count") or 0):
        return False
    if int(connector.get("unknown_pose_count") or 0):
        return False
    if int(connector.get("outside_coverage_pose_count") or 0):
        return False
    return True


def _assessment_candidate(plan: Any) -> Optional[Any]:
    """Choose the search-found non-executable candidate for formal assessment.

    Prefer a bidirectional (gear transition) candidate, then a K_ candidate,
    then the first pending candidate. The candidate is never marked feasible.
    """

    if plan is None:
        return None
    candidates = [
        candidate
        for candidate in getattr(plan, "candidates", ()) or ()
        if _is_assessment_candidate(candidate)
    ]
    if not candidates:
        return None

    def rank(candidate: Any) -> tuple[int, int]:
        connector = dict(getattr(candidate, "connector", {}) or {})
        gears = int(connector.get("gear_transitions") or 0)
        is_search = 1 if str(getattr(candidate, "candidate_id", "")).startswith("K_") else 0
        return (-gears, -is_search)

    return sorted(candidates, key=rank)[0]


def _assessment_plan(
    plan: Any,
    candidate: Any,
    *,
    scene_id: str,
    target_id: str,
) -> JointParkingPlan:
    return JointParkingPlan(
        status=JointPlanningStatus.INFEASIBLE,
        scene_id=scene_id,
        target_id=target_id,
        start_pose=plan.start_pose,
        selected=None,
        candidates=(candidate,),
        reasons=(
            f"ASSESSMENT_CANDIDATE_NOT_EXECUTABLE:{candidate.classification}",
        ),
        inputs_metadata=dict(getattr(plan, "inputs_metadata", {}) or {}),
        config=dict(getattr(plan, "config", {}) or {}),
        search_telemetry=dict(getattr(plan, "search_telemetry", {}) or {}),
    )


def _planning_evidence(plan: Any) -> PlanningEvidence:
    if plan is None:
        return PlanningEvidence()
    selected = plan.selected
    if selected is None:
        source = _assessment_candidate(plan)
        if source is None:
            return PlanningEvidence()
        joint = JointCandidateEvidence(
            candidate_id=source.candidate_id,
            feasible=False,
            start_pose=dict(source.start_pose),
            connector=dict(source.connector),
            staging_pose=dict(source.staging_pose),
            approach=dict(source.approach),
            alignment=dict(source.alignment),
            entry=dict(source.entry),
            rejection_reasons=tuple(source.rejection_reasons),
            soft_costs=dict(source.soft_costs),
            connector_planner=source.connector_planner,
            source="vln.carla.scene_route_discovery:assessment_candidate",
        )
        return PlanningEvidence(candidate_source=joint)
    feasible = tuple(item for item in plan.candidates if item.feasible)
    joint = JointCandidateEvidence(
        candidate_id=selected.candidate_id,
        feasible=bool(selected.feasible),
        start_pose=dict(selected.start_pose),
        connector=dict(selected.connector),
        staging_pose=dict(selected.staging_pose),
        approach=dict(selected.approach),
        alignment=dict(selected.alignment),
        entry=dict(selected.entry),
        rejection_reasons=tuple(selected.rejection_reasons),
        soft_costs=dict(selected.soft_costs),
        connector_planner=selected.connector_planner,
        source="vln.carla.scene_route_discovery",
    )
    verdict = PlanVerdict(
        planner=selected.connector_planner,
        status="FEASIBLE",
        candidate_count=len(plan.candidates),
        feasible_count=len(feasible),
        feasible_ids=tuple(item.candidate_id for item in feasible)[:12],
        selected_id=selected.candidate_id,
        blocking_reasons=(),
        joint_entry_ok=bool(selected.feasible),
        metrics={
            "connector": {
                key: selected.connector.get(key)
                for key in (
                    "family_id",
                    "path_length_m",
                    "min_obstacle_clearance_m",
                    "min_boundary_clearance_m",
                    "unknown_pose_count",
                    "outside_coverage_pose_count",
                )
            },
            "staging_pose": dict(selected.staging_pose),
            "alignment": dict(selected.alignment),
            "entry": dict(selected.entry),
        },
        source="vln.carla.scene_route_discovery",
    )
    return PlanningEvidence(
        connectors={selected.connector_planner: verdict},
        joint=joint,
    )


def _compose_and_validate(
    *,
    scene_id: str,
    task_id: str,
    binding: TargetBinding,
    occupancy: Any,
    plan: Any,
) -> tuple[Optional[str], Optional[bool], tuple[str, ...]]:
    if binding.slot is None:
        return None, None, ("NO_MEASURED_SLOT",)
    planning = _planning_evidence(plan)
    inventory = SceneTargetInventory(
        scene_id=scene_id,
        inputs=None,
        config=SlotDetectionConfig(),
        slots=(binding.slot,),
        detection={"source": "scene_route_discovery", "slot_count": 1},
    )
    facts = scene_facts_from_inventory(
        inventory,
        binding.slot,
        target_identity_verified=True,
    )
    task = ParkingTaskSpec(
        task_id=task_id,
        target_id=binding.target_id,
        slot_node_id=f"{binding.target_id}:slot",
    )
    registry = build_default_registry()
    try:
        composition = SkillComposer().compose(
            CompositionRequest(task=task, scene=facts, planning=planning),
            registry,
        )
    except Exception as error:
        return None, None, (f"COMPOSITION_ERROR:{type(error).__name__}:{error}",)
    if composition.graph is None:
        return composition.status, None, tuple(composition.unmet_preconditions)
    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning,
    ).validate(composition.graph)
    issues = tuple(sorted({item.code for item in validation.issues}))
    return composition.status, bool(validation.ok), issues


def search_and_validate_route(
    *,
    record: ParkingTargetRecord,
    binding: TargetBinding,
    ego: EgoObservation,
    occupancy: OccupancyEvidence,
    scene_id: str,
    task_id: str,
    max_rounds: int = 2,
    max_candidates: int = 24,
    max_endpoints: int = 3,
    topology_search: bool = True,
    bidirectional: bool = False,
) -> TargetRouteResult:
    """Run production round1/round2 planning, assessment and validation."""

    if binding.status != "BOUND" or binding.slot is None or binding.entry_candidate is None:
        return TargetRouteResult(
            target_id=record.target_id,
            candidate_id=record.source_candidate_id,
            binding_status=binding.status,
            route_feasible=False,
            termination=None,
            selected_candidate_id=None,
            round_summaries=(),
            assessment={},
            planning_evidence_present=False,
            composition_status=None,
            validation_ok=None,
            validation_issues=("TARGET_BINDING_NOT_PLANNABLE",),
            rejection_reasons=binding.reasons,
            provenance={"source": "vln.carla.scene_route_discovery"},
        )
    evidence = ConnectorEvidenceContext(
        scene_id=scene_id,
        observation_id=f"{scene_id}:occupancy",
        frame=occupancy.frame_after,
        captured_at_utc=occupancy.captured_at_utc,
        source=occupancy.source,
        freshness="FRESH",
        max_age_s=None,
        target_identity={
            "target_id": record.target_id,
            "candidate_id": record.source_candidate_id,
        },
        boundary_records=_boundary_records(binding),
        target_verified_boundary=binding.verified_boundary,
    )
    measured = MeasuredParkingTarget(
        bay=binding.bay,
        entry_candidate=binding.entry_candidate,
        alignment_target=binding.alignment_target,
        registration_id=f"scene-route:{record.target_id}",
        source_evidence=(
            "CAP-18.03-02-01 target inventory",
            "live measured scene geometry",
            "boundary verification",
        ),
        measured_at_utc=occupancy.captured_at_utc,
        instruction_terms=(),
    )
    rounds: list[Mapping[str, Any]] = []
    termination = None
    final_plan = None
    final_round = 0
    pending_assessment_candidate = None
    if binding.planning_input is not None and binding.planning_input.inputs is not None:
        try:
            direct = plan_scene_derived_parking(
                binding.planning_input,
                max_endpoints=max_endpoints,
                max_candidates=max_candidates,
                topology_search=topology_search,
                bidirectional=bidirectional,
            )
            rounds.append(
                {
                    "round": 0,
                    "source": "plan_scene_derived_parking",
                    "plan_status": direct.status,
                    "candidate_count": len(direct.joint_plan.candidates)
                    if direct.joint_plan
                    else 0,
                    "feasible_count": sum(
                        1
                        for candidate in (direct.joint_plan.candidates if direct.joint_plan else ())
                        if candidate.feasible
                    ),
                    "selected_candidate_id": (
                        None
                        if direct.joint_plan is None
                        or direct.joint_plan.selected is None
                        else direct.joint_plan.selected.candidate_id
                    ),
                    "selected_candidate": (
                        None
                        if direct.joint_plan is None
                        or direct.joint_plan.selected is None
                        else direct.joint_plan.selected.to_metadata()
                    ),
                    "stage_status": dict(direct.stage_status),
                    "reasons": list(direct.reasons),
                    "search_telemetry": dict(
                        getattr(direct.joint_plan, "search_telemetry", {}) or {}
                    ),
                    "joint_plan": (
                        None
                        if direct.joint_plan is None
                        else direct.joint_plan.to_metadata()
                    ),
                }
            )
            if direct.joint_plan is not None and direct.joint_plan.selected is not None:
                final_plan = direct.joint_plan
                final_round = 0
            elif direct.joint_plan is not None:
                pending_assessment_candidate = _assessment_candidate(
                    direct.joint_plan
                )
                if pending_assessment_candidate is not None:
                    final_plan = _assessment_plan(
                        direct.joint_plan,
                        pending_assessment_candidate,
                        scene_id=scene_id,
                        target_id=record.target_id,
                    )
                    final_round = 1
                    termination = TERMINATION_PENDING_EVIDENCE
                    rounds[-1]["assessment_candidate_id"] = (
                        pending_assessment_candidate.candidate_id
                    )
                    rounds[-1]["assessment_candidate"] = (
                        pending_assessment_candidate.to_metadata()
                    )
        except Exception as error:
            rounds.append(
                {
                    "round": 0,
                    "source": "plan_scene_derived_parking",
                    "error": f"{type(error).__name__}: {error}",
                }
            )
    if pending_assessment_candidate is None:
        try:
            regeneration = plan_rejection_driven_regeneration(
                measured,
                ego,
                occupancy,
                scene_id=scene_id,
                task_id=task_id,
                max_rounds=max_rounds,
                round1_max_endpoints=max_endpoints,
                max_candidates=max_candidates,
                connector_evidence=evidence,
                bidirectional=bidirectional,
            )
            termination = regeneration.termination
            for item in regeneration.rounds:
                rounds.append(
                    {
                        "round": item.round_index,
                        "plan_status": item.joint_plan.status,
                        "candidate_count": len(item.joint_plan.candidates),
                        "feasible_count": sum(
                            1 for candidate in item.joint_plan.candidates if candidate.feasible
                        ),
                        "selected_candidate_id": (
                            None
                            if item.joint_plan.selected is None
                            else item.joint_plan.selected.candidate_id
                        ),
                        "selected_candidate": (
                            None
                            if item.joint_plan.selected is None
                            else item.joint_plan.selected.to_metadata()
                        ),
                        "strategy": (
                            None
                            if item.strategy is None
                            else item.strategy.to_metadata()
                        ),
                        "evidence_rejected": item.evidence_rejected,
                        "rejections": [
                            rejection.to_metadata() for rejection in item.rejections
                        ],
                        "assessment": item.assessment.to_metadata(),
                        "geometry_changes": _jsonable(regeneration.geometry_changes),
                        "search_telemetry": dict(
                            getattr(item.joint_plan, "search_telemetry", {}) or {}
                        ),
                    }
                )
                if item.joint_plan.selected is not None and final_plan is None:
                    final_plan = item.joint_plan
                    final_round = item.round_index
            if final_plan is None and regeneration.rounds:
                final_plan = regeneration.rounds[0].joint_plan
                final_round = 1
        except Exception as error:
            rounds.append(
                {
                    "round": 1,
                    "error": f"{type(error).__name__}: {error}",
                }
            )
    if final_plan is None:
        return TargetRouteResult(
            target_id=record.target_id,
            candidate_id=record.source_candidate_id,
            binding_status=binding.status,
            route_feasible=False,
            termination=termination,
            selected_candidate_id=None,
            round_summaries=tuple(rounds),
            assessment={},
            planning_evidence_present=False,
            composition_status=None,
            validation_ok=None,
            validation_issues=("NO_JOINT_PLAN",),
            rejection_reasons=tuple(binding.reasons),
            provenance={
                "source": "vln.carla.scene_route_discovery",
                "measured_target": measured.to_metadata(),
            },
        )

    assessment = assess_joint_plan(
        final_plan,
        inputs=binding.planning_input.inputs if binding.planning_input else None,
        evidence=evidence,
        target_identity={
            "target_id": record.target_id,
            "candidate_id": record.source_candidate_id,
        },
        generation_round=final_round,
    )
    selected_id = (
        None if final_plan.selected is None else final_plan.selected.candidate_id
    )
    selected_assessment = next(
        (
            item
            for item in assessment.candidates
            if item.candidate_id == selected_id
        ),
        None,
    )
    composition_status, validation_ok, validation_issues = _compose_and_validate(
        scene_id=scene_id,
        task_id=task_id,
        binding=binding,
        occupancy=occupancy,
        plan=final_plan,
    )
    route_feasible = bool(
        final_plan.selected is not None
        and final_plan.selected.feasible
        and assessment.route_state == ROUTE_OBSERVED_CLEAR
        and selected_assessment is not None
        and selected_assessment.observed_clear
        and validation_ok is True
        and termination == TERMINATION_FEASIBLE_FOUND
    )
    rejection_reasons: list[str] = []
    if final_plan.selected is None:
        rejection_reasons.append("NO_FEASIBLE_JOINT_CANDIDATE")
        for candidate in final_plan.candidates:
            if candidate.rejection_reasons:
                rejection_reasons.extend(candidate.rejection_reasons[:2])
    if assessment.route_state != ROUTE_OBSERVED_CLEAR:
        rejection_reasons.append(f"ROUTE_STATE:{assessment.route_state}")
    if pending_assessment_candidate is not None:
        rejection_reasons.append(
            "ASSESSMENT_CANDIDATE_NOT_EXECUTABLE:"
            f"{pending_assessment_candidate.candidate_id}:"
            f"{pending_assessment_candidate.classification}"
        )
    if validation_ok is False:
        rejection_reasons.extend(validation_issues)
    return TargetRouteResult(
        target_id=record.target_id,
        candidate_id=record.source_candidate_id,
        binding_status=binding.status,
        route_feasible=route_feasible,
        termination=termination,
        selected_candidate_id=selected_id,
        round_summaries=tuple(rounds),
        assessment=assessment.to_metadata(),
        planning_evidence_present=bool(
            final_plan.selected is not None
            or _assessment_candidate(final_plan) is not None
        ),
        composition_status=composition_status,
        validation_ok=validation_ok,
        validation_issues=validation_issues,
        rejection_reasons=tuple(dict.fromkeys(rejection_reasons)),
        provenance={
            "source": "vln.carla.scene_route_discovery",
            "measured_target": measured.to_metadata(),
            "binding": binding.to_metadata(),
            "assessment_candidate_id": (
                None
                if pending_assessment_candidate is None
                else pending_assessment_candidate.candidate_id
            ),
            "assessment_candidate_classification": (
                None
                if pending_assessment_candidate is None
                else pending_assessment_candidate.classification
            ),
            # Traceability: keep the complete candidate set (feasible flags,
            # entry/alignment evidence, rejection reasons) for offline review.
            "final_joint_plan": final_plan.to_metadata(),
        },
        assessment_candidate_id=(
            None
            if pending_assessment_candidate is None
            else pending_assessment_candidate.candidate_id
        ),
    )


def discover_and_search(
    *,
    records: Sequence[ParkingTargetRecord],
    model: SceneGeometryModel,
    ego: EgoObservation,
    occupancy: OccupancyEvidence,
    scene_id: str,
    world: Any,
    carla_module: Any,
    observation_id: str,
    frame: int,
    timestamp_utc: str,
    floor_z_m: float,
    task_id: str,
    max_rounds: int = 2,
    max_candidates: int = 24,
    max_endpoints: int = 3,
    topology_search: bool = True,
    occupancy_cell_evidence: Sequence[Mapping[str, Any]] = (),
    body_vertical_model: Any = None,
    occupancy_evidence_frame: Optional[int] = None,
    bidirectional: bool = False,
) -> RouteDiscoveryResult:
    from vln.carla.scene_derived_planning import build_scene_derived_planning_input

    reconciliation_metadata: Optional[Mapping[str, Any]] = None
    if body_vertical_model is not None:
        from vln.carla.occupancy_geometry_reconciliation import (
            BodyVerticalModel,
            reconcile_scene_occupancy,
        )

        if isinstance(body_vertical_model, BodyVerticalModel):
            body_model = body_vertical_model
        else:
            body_model = BodyVerticalModel(
                ground_top_m=float(body_vertical_model["ground_top_m"]),
                body_bottom_m=float(body_vertical_model["body_bottom_m"]),
                body_top_m=float(body_vertical_model["body_top_m"]),
            )
        report = reconcile_scene_occupancy(
            occupancy,
            model,
            body=body_model,
            cell_evidence=occupancy_cell_evidence,
            expected_scene_id=scene_id,
            expected_frame=frame,
            evidence_frame=occupancy_evidence_frame,
        )
        reconciliation_metadata = report.to_metadata(include_audited=True)
        if report.changed_cells:
            occupancy = replace(occupancy, statuses=report.corrected_statuses)
        reconciliation_metadata["applied_cell_count"] = len(report.changed_cells)

    runtime = occupancy.to_runtime_snapshot()
    eligibility = preflight_targets(records, model=model, occupancy=runtime)
    by_id = {item.target_id: item for item in eligibility}
    results: list[TargetRouteResult] = []
    for record in records:
        entry = by_id[record.target_id]
        if entry.status != ELIGIBLE:
            results.append(
                TargetRouteResult(
                    target_id=record.target_id,
                    candidate_id=record.source_candidate_id,
                    binding_status=entry.status,
                    route_feasible=False,
                    termination=None,
                    selected_candidate_id=None,
                    round_summaries=(),
                    assessment={},
                    planning_evidence_present=False,
                    composition_status=None,
                    validation_ok=None,
                    validation_issues=entry.reasons,
                    rejection_reasons=entry.reasons,
                    provenance={"eligibility": entry.to_metadata()},
                )
            )
            continue
        binding = bind_discovered_target(
            record=record,
            model=model,
            occupancy=runtime,
            world=world,
            carla_module=carla_module,
            scene_id=scene_id,
            observation_id=observation_id,
            frame=frame,
            timestamp_utc=timestamp_utc,
            floor_z_m=floor_z_m,
        )
        if binding.status == "BOUND" and binding.geometry_result is not None:
            planning_input = build_scene_derived_planning_input(
                binding.geometry_result,
                ego.to_vehicle_start(),
                occupancy.to_cell_grid(),
                evidence_dir="live",
                scene_id=scene_id,
            )
            binding = replace(binding, planning_input=planning_input)
        result = search_and_validate_route(
            record=record,
            binding=binding,
            ego=ego,
            occupancy=occupancy,
            scene_id=scene_id,
            task_id=task_id,
            max_rounds=max_rounds,
            max_candidates=max_candidates,
            max_endpoints=max_endpoints,
            topology_search=topology_search,
            bidirectional=bidirectional,
        )
        results.append(result)
    feasible = tuple(item for item in results if item.route_feasible)
    summary = {
        "target_count": len(records),
        "eligible_count": sum(1 for item in eligibility if item.status == ELIGIBLE),
        "searched_count": sum(1 for item in results if item.binding_status == "BOUND"),
        "route_feasible_count": len(feasible),
        "route_feasible_target_ids": [item.target_id for item in feasible],
        "binding_status_counts": _counts(item.binding_status for item in results),
        "termination_counts": _counts(
            item.termination for item in results if item.termination is not None
        ),
        "validation_ok_count": sum(1 for item in results if item.validation_ok),
        "occupancy": occupancy.to_metadata(include_cells=False),
        "no_vehicle_motion": True,
        "no_kernel_session": True,
    }
    if reconciliation_metadata is not None:
        summary["occupancy_reconciliation"] = {
            "status_digest_before": reconciliation_metadata["status_digest_before"],
            "status_digest_after": reconciliation_metadata["status_digest_after"],
            "status_counts_before": reconciliation_metadata["status_counts_before"],
            "status_counts_after": reconciliation_metadata["status_counts_after"],
            "changed_cell_count": reconciliation_metadata["changed_cell_count"],
            "conflicts": reconciliation_metadata["conflicts"],
        }
    return RouteDiscoveryResult(
        schema_version=ROUTE_DISCOVERY_SCHEMA,
        scene_id=scene_id,
        ego=ego.to_metadata(),
        occupancy=occupancy.to_metadata(include_cells=False),
        eligibility=eligibility,
        results=tuple(results),
        summary=summary,
        provenance={
            "source": "vln.carla.scene_route_discovery",
            "inventory_targets": len(records),
            "planner": "vln.carla.scene_derived_planning.plan_scene_derived_parking",
            "regeneration": "vln.carla.rejection_regeneration.plan_rejection_driven_regeneration",
            "assessment": "vln.carla.connector_assessment.assess_joint_plan",
            "validator": "vln.skills.validator.SkillGraphValidator",
            "occupancy_reconciliation": (
                "vln.carla.occupancy_geometry_reconciliation"
                if reconciliation_metadata is not None
                else "NOT_EVALUATED"
            ),
        },
        occupancy_reconciliation=reconciliation_metadata,
    )


def merge_observed_grid(
    baseline: CellGrid, observed: CellGrid
) -> tuple[CellGrid, dict]:
    """Fuse a focused real observation into the planning grid.

    The production ``merge_cell_status`` rule is used unchanged: an UNKNOWN
    cell becomes CLEAR only when the focused observation actually tested it as
    clear; a known obstacle is never downgraded. Cells outside the focused
    observation are left untouched.
    """

    from vln.carla.north_w6_f_merge import merge_cell_status

    if not isinstance(baseline, CellGrid) or not isinstance(observed, CellGrid):
        raise TypeError("merge_observed_grid requires CellGrid inputs")
    statuses = list(baseline.statuses)
    notes: list[str] = []
    upgraded = 0
    newly_known = 0
    conflicted = 0
    for iy in range(baseline.ny):
        y = baseline.origin_y + iy * baseline.step_m
        for ix in range(baseline.nx):
            x = baseline.origin_x + ix * baseline.step_m
            obs_ix = int(round((x - observed.origin_x) / observed.step_m))
            obs_iy = int(round((y - observed.origin_y) / observed.step_m))
            if not (0 <= obs_ix < observed.nx and 0 <= obs_iy < observed.ny):
                continue
            index = iy * baseline.nx + ix
            new_status, note = merge_cell_status(
                statuses[index], observed.status(obs_ix, obs_iy)
            )
            if statuses[index] == "UNKNOWN" and new_status == "KNOWN_CLEAR_AT_TESTED_QUERY":
                upgraded += 1
            if statuses[index] == "UNKNOWN" and new_status == "KNOWN_OBSTACLE":
                newly_known += 1
            if note and "CONFLICT" in note:
                conflicted += 1
            if note is not None:
                notes.append(f"x{ix}_y{iy}:{note}")
            statuses[index] = new_status
    merged = CellGrid(
        origin_x=baseline.origin_x,
        origin_y=baseline.origin_y,
        step_m=baseline.step_m,
        nx=baseline.nx,
        ny=baseline.ny,
        statuses=tuple(statuses),
    )
    return merged, {
        "upgraded_unknown_to_clear": upgraded,
        "upgraded_unknown_to_obstacle": newly_known,
        "conflicts": conflicted,
        "note_count": len(notes),
        "notes": notes[:40],
    }


def _counts(values: Any) -> dict[str, int]:
    counts: dict[str, int] = {}
    for value in values:
        key = str(value)
        counts[key] = counts.get(key, 0) + 1
    return dict(sorted(counts.items()))