"""CAP-17.02-02: rejection-driven candidate regeneration (bounded, production).

The engine consumes the *real* production joint-plan verdicts and performs at
most one bounded regeneration round:

    Round 1 production candidates
      -> production rejection evidence (classification + reasons + metrics)
      -> deterministic rejection classification
      -> bounded regeneration strategy
      -> Round 2 production candidates (genuinely different geometry)
      -> independent production re-evaluation
      -> selection / precise no-solution / required-evidence result

It never creates a planner, evaluator, validator or execution runtime of its
own. Round 2 is a fresh :func:`vln.carla.joint_parking.plan_joint_scene` call
with the unchanged production connector / Alignment / Entry audit. A rejected
candidate is never promoted, and UNKNOWN / PENDING_BOUNDARY keep their meaning.

The module does not import CARLA, create a Kernel session/permit, or move a
vehicle.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.approach_feasibility import (
    ApproachEndpoint,
    generate_approach_endpoints,
)
from vln.carla.connector_assessment import (
    CLASS_CONFIRMED_PHYSICAL_OBSTACLE as ASSESS_CONFIRMED_PHYSICAL_OBSTACLE,
    CLASS_GEOMETRY_INFEASIBLE as ASSESS_GEOMETRY_INFEASIBLE,
    CLASS_INSUFFICIENT_COVERAGE as ASSESS_INSUFFICIENT_COVERAGE,
    CLASS_BOUNDARY_EVIDENCE_PENDING as ASSESS_BOUNDARY_EVIDENCE_PENDING,
    EVIDENCE_FRESH,
    ConnectorEvidenceContext,
    assess_joint_plan,
)
from vln.carla.entry_scene import ENTRY_ROUTE_BUILDERS
from vln.carla.joint_parking import (
    JointParkingCandidate,
    JointParkingPlan,
    plan_joint_scene,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import WHEELBASE
from vln.carla.scene_adaptive_planning import (
    EgoObservation,
    MeasuredParkingTarget,
    OccupancyEvidence,
    PoseConditionedPlan,
    build_pose_conditioned_plan,
    build_pose_conditioned_scene,
)
from vln.carla.scene_approach_planning import ApproachScene
from vln.carla.target_entry_geometry import (
    BOUNDARY_PAINTED,
    BOUNDARY_VISUAL_UNVERIFIED,
    BayGeometry,
    EntryCandidate,
    build_entry_route,
)
from vln.parking.alignment import AlignmentTarget
from vln.parking.entry import EntryBudget, EntryTolerances

__all__ = [
    "REGENERATION_SCHEMA",
    "MAX_GENERATION_ROUNDS",
    "CLASS_KNOWN_OBSTACLE",
    "CLASS_OUTSIDE_SCENE",
    "CLASS_PENDING_BOUNDARY",
    "CLASS_UNKNOWN_CLEARANCE",
    "CLASS_STEERING_LIMIT",
    "CLASS_TURN_RADIUS_LIMIT",
    "CLASS_ROUTE_DEVIATION",
    "CLASS_BAY_BOUNDARY_PREDICTION",
    "CLASS_INFEASIBLE",
    "CLASS_EVIDENCE_CONFLICT",
    "CLASS_UNCLASSIFIED",
    "CLASS_BLOCKED_EVIDENCE",
    "CLASS_EVIDENCE_REJECTED",
    "CLASS_SWEPT_PATH_REQUIRED",
    "CLASS_SCENE_REVISION_INCOMPATIBLE",
    "CLASS_OCCUPANCY_GEOMETRY_INCOMPATIBLE",
    "CLASS_EVIDENCE_REVALIDATION_FAILED",
    "CLASS_CANDIDATE_NOT_READY",
    "TERMINATION_FEASIBLE_FOUND",
    "TERMINATION_EVIDENCE_INCOMPATIBLE",
    "TERMINATION_ALL_REJECTED",
    "TERMINATION_PENDING_EVIDENCE",
    "TERMINATION_EVIDENCE_CONFLICT",
    "TERMINATION_EVIDENCE_INCOMPATIBLE",
    "TERMINATION_NO_STRATEGY",
    "TERMINATION_LIMIT_REACHED",
    "TERMINATION_INVALID_INPUT",
    "CandidateRejection",
    "RegenerationStrategy",
    "RegenerationRound",
    "RegenerationResult",
    "RegenerationTarget",
    "classify_candidate_rejection",
    "select_regeneration_strategy",
    "plan_rejection_driven_regeneration",
]

REGENERATION_SCHEMA = "vln.carla.rejection_regeneration.v1"
MAX_GENERATION_ROUNDS = 2

CLASS_KNOWN_OBSTACLE = "KNOWN_OBSTACLE"
CLASS_OUTSIDE_SCENE = "OUTSIDE_SCENE"
CLASS_PENDING_BOUNDARY = "PENDING_BOUNDARY"
CLASS_UNKNOWN_CLEARANCE = "UNKNOWN_CLEARANCE"
CLASS_STEERING_LIMIT = "STEERING_LIMIT"
CLASS_TURN_RADIUS_LIMIT = "TURN_RADIUS_LIMIT"
CLASS_ROUTE_DEVIATION = "ROUTE_DEVIATION"
CLASS_BAY_BOUNDARY_PREDICTION = "BAY_BOUNDARY_PREDICTION"
CLASS_INFEASIBLE = "INFEASIBLE"
CLASS_EVIDENCE_CONFLICT = "EVIDENCE_CONFLICT"
CLASS_UNCLASSIFIED = "UNCLASSIFIED"
# CAP-17.02-03-02E: real revalidation rejection classes. They require new,
# correctly scoped evidence; no geometry change can clear them.
CLASS_BLOCKED_EVIDENCE = "BLOCKED_EVIDENCE"
CLASS_EVIDENCE_REJECTED = "EVIDENCE_REJECTED"
CLASS_SWEPT_PATH_REQUIRED = "SWEPT_PATH_REQUIRED"
CLASS_SCENE_REVISION_INCOMPATIBLE = "SCENE_REVISION_INCOMPATIBLE"
CLASS_OCCUPANCY_GEOMETRY_INCOMPATIBLE = "OCCUPANCY_GEOMETRY_INCOMPATIBLE"
CLASS_EVIDENCE_REVALIDATION_FAILED = "EVIDENCE_REVALIDATION_FAILED"
CLASS_CANDIDATE_NOT_READY = "CANDIDATE_NOT_READY"

_ACTIONABLE = frozenset(
    {
        CLASS_KNOWN_OBSTACLE,
        CLASS_OUTSIDE_SCENE,
        CLASS_STEERING_LIMIT,
        CLASS_TURN_RADIUS_LIMIT,
        CLASS_ROUTE_DEVIATION,
        CLASS_BAY_BOUNDARY_PREDICTION,
        CLASS_INFEASIBLE,
    }
)
_PENDING = frozenset(
    {
        CLASS_PENDING_BOUNDARY,
        CLASS_UNKNOWN_CLEARANCE,
        CLASS_BLOCKED_EVIDENCE,
        CLASS_EVIDENCE_REJECTED,
        CLASS_SWEPT_PATH_REQUIRED,
        CLASS_SCENE_REVISION_INCOMPATIBLE,
        CLASS_OCCUPANCY_GEOMETRY_INCOMPATIBLE,
        CLASS_EVIDENCE_REVALIDATION_FAILED,
        CLASS_CANDIDATE_NOT_READY,
    }
)

TERMINATION_FEASIBLE_FOUND = "FEASIBLE_CANDIDATE_FOUND"
TERMINATION_ALL_REJECTED = "ALL_CANDIDATES_REJECTED"
TERMINATION_PENDING_EVIDENCE = "PENDING_REQUIRED_EVIDENCE"
TERMINATION_EVIDENCE_CONFLICT = "EVIDENCE_CONFLICT"
TERMINATION_EVIDENCE_INCOMPATIBLE = "EVIDENCE_INCOMPATIBLE"
TERMINATION_NO_STRATEGY = "NO_VALID_REGENERATION_STRATEGY"
TERMINATION_LIMIT_REACHED = "REGENERATION_LIMIT_REACHED"
TERMINATION_INVALID_INPUT = "INVALID_INPUT_EVIDENCE"

_EPS = 1e-9
_MIN_TURN_RADIUS_M = float(WHEELBASE)  # 3.0 m, unchanged safety minimum

#: An occupancy capture older than this is reported as stale by the connector
#: assessment.  Stale physical evidence still blocks; stale free space never
#: becomes OBSERVED_CLEAR.
ASSESSMENT_MAX_EVIDENCE_AGE_S = 300.0


def _assessment_evidence(
    occupancy: OccupancyEvidence,
    target: RegenerationTarget,
    *,
    now_utc: Optional[datetime] = None,
) -> ConnectorEvidenceContext:
    return ConnectorEvidenceContext(
        scene_id=str(occupancy.scene_id),
        observation_id=str(occupancy.source_run_id),
        frame=int(occupancy.frame_after),
        captured_at_utc=str(occupancy.captured_at_utc),
        source=str(occupancy.source),
        max_age_s=ASSESSMENT_MAX_EVIDENCE_AGE_S,
        now_utc=now_utc or datetime.now(timezone.utc),
        target_identity=dict(target.identity),
        target_verified_boundary=bool(target.verified_boundary),
        notes=(
            "connector assessment consumes the same live occupancy the "
            "production planner used; freshness is evaluated, not assumed",
        ),
    )

_REQUIRED_EVIDENCE = {
    CLASS_PENDING_BOUNDARY: "target_boundary_verification",
    CLASS_UNKNOWN_CLEARANCE: "new_occupancy_observation",
    CLASS_OUTSIDE_SCENE: "extended_scene_coverage",
    CLASS_BAY_BOUNDARY_PREDICTION: "bay_boundary_verification",
    CLASS_BLOCKED_EVIDENCE: "unresolved_evidence_requirements",
    CLASS_EVIDENCE_REJECTED: "corrected_evidence_provenance",
    CLASS_SWEPT_PATH_REQUIRED: "entry_swept_path_verification",
    CLASS_SCENE_REVISION_INCOMPATIBLE: "scene_revision_compatible_observation",
    CLASS_OCCUPANCY_GEOMETRY_INCOMPATIBLE: (
        "occupancy_grid_geometry_reconciliation"
    ),
    CLASS_EVIDENCE_REVALIDATION_FAILED: "valid_evidence_revalidation",
    CLASS_CANDIDATE_NOT_READY: "complete_production_validation",
}

_STATUS_RANK = {
    CLASS_PENDING_BOUNDARY: 0,
    CLASS_UNKNOWN_CLEARANCE: 1,
    CLASS_OUTSIDE_SCENE: 2,
    CLASS_KNOWN_OBSTACLE: 3,
    CLASS_STEERING_LIMIT: 4,
    CLASS_TURN_RADIUS_LIMIT: 5,
    CLASS_ROUTE_DEVIATION: 6,
    CLASS_BAY_BOUNDARY_PREDICTION: 7,
    CLASS_INFEASIBLE: 8,
    CLASS_EVIDENCE_CONFLICT: 9,
    CLASS_BLOCKED_EVIDENCE: 10,
    CLASS_EVIDENCE_REJECTED: 11,
    CLASS_SWEPT_PATH_REQUIRED: 12,
    CLASS_SCENE_REVISION_INCOMPATIBLE: 13,
    CLASS_OCCUPANCY_GEOMETRY_INCOMPATIBLE: 14,
    CLASS_EVIDENCE_REVALIDATION_FAILED: 15,
    CLASS_CANDIDATE_NOT_READY: 16,
    CLASS_UNCLASSIFIED: 17,
}
_POST_CLASSIFICATION_RANK = {
    "FEASIBLE": -1,
    "PENDING_BOUNDARY_VERIFICATION": 0,
    "PENDING_DOWNSTREAM": 1,
    "UNKNOWN": 2,
    "INFEASIBLE_KNOWN_OBSTACLE": 3,
    "ENTRY_INCOMPATIBLE": 4,
    "INFEASIBLE_GEOMETRY": 5,
    "INFEASIBLE_KINEMATICS": 6,
    "OUTSIDE_GRID": 7,
}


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


def _iter_mappings(value: Any):
    if isinstance(value, Mapping):
        yield value
        for item in value.values():
            yield from _iter_mappings(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            yield from _iter_mappings(item)


def _find_number(value: Any, keys: Sequence[str]) -> Optional[float]:
    for mapping in _iter_mappings(value):
        for key in keys:
            item = mapping.get(key)
            if type(item) in (int, float) and math.isfinite(float(item)):
                return float(item)
    return None


def _find_text(value: Any, keys: Sequence[str]) -> Optional[str]:
    for mapping in _iter_mappings(value):
        for key in keys:
            item = mapping.get(key)
            if isinstance(item, str) and item.strip():
                return item
    return None


def _geometry(candidate: JointParkingCandidate) -> dict:
    path = candidate.connector.get("path") or ()
    samples = []
    if path:
        indices = sorted({0, len(path) // 2, len(path) - 1})
        for index in indices:
            pose = path[index]
            try:
                samples.append([round(float(pose[0]), 4), round(float(pose[1]), 4)])
            except (IndexError, TypeError, ValueError):
                samples.append(str(pose))
    return {
        "candidate_id": candidate.candidate_id,
        "family_id": candidate.connector.get("family_id"),
        "path_length_m": candidate.connector.get("path_length_m"),
        "staging_endpoint_id": candidate.staging_pose.get("endpoint_id"),
        "staging_x": candidate.staging_pose.get("x"),
        "staging_y": candidate.staging_pose.get("y"),
        "staging_yaw_rad": candidate.staging_pose.get("yaw_rad"),
        "path_samples": samples,
        "entry_status": candidate.entry.get("status"),
        "entry_geometry_status": candidate.entry.get("geometry_status"),
        "terminal": dict(candidate.connector.get("terminal") or {}),
    }


@dataclass(frozen=True)
class RegenerationTarget:
    """A measured or registered target with the production identity surface."""

    identity: Mapping[str, str]
    bay_id: str
    slot_node_id: str
    registration_id: str
    alignment_target: AlignmentTarget
    mode: str
    all_endpoints: tuple[ApproachEndpoint, ...]
    bay: Optional[BayGeometry] = None
    entry_candidate: Optional[EntryCandidate] = None
    source_evidence: tuple[str, ...] = ()
    evidence_sha256: Mapping[str, str] = field(default_factory=dict)
    measured_at_utc: str = ""
    instruction_terms: tuple[str, ...] = ()
    verified_boundary: bool = False
    boundary_kind: str = BOUNDARY_VISUAL_UNVERIFIED
    target_metadata: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.mode not in ("measured", "registered"):
            raise ValueError(f"unknown target mode {self.mode!r}")
        if not self.bay_id or not self.slot_node_id:
            raise ValueError("target ids must be non-blank")
        if not isinstance(self.alignment_target, AlignmentTarget):
            raise TypeError("alignment_target must be an AlignmentTarget")
        if not self.all_endpoints:
            raise ValueError("the target needs at least one staging endpoint")
        if self.mode == "measured" and (
            self.bay is None or self.entry_candidate is None
        ):
            raise ValueError("a measured target needs bay + Entry candidate")
        if self.mode == "registered" and (
            self.bay is not None or self.entry_candidate is not None
        ):
            raise ValueError("a registered target must not carry measured Entry geometry")

    @classmethod
    def from_measured(cls, target: MeasuredParkingTarget) -> "RegenerationTarget":
        if not isinstance(target, MeasuredParkingTarget):
            raise TypeError("target must be a MeasuredParkingTarget")
        return cls(
            identity=dict(target.identity),
            bay_id=target.bay_id,
            slot_node_id=target.slot_node_id,
            registration_id=target.registration_id,
            alignment_target=target.alignment_target,
            mode="measured",
            all_endpoints=tuple(target.all_endpoints),
            bay=target.bay,
            entry_candidate=target.entry_candidate,
            source_evidence=tuple(target.source_evidence),
            evidence_sha256=dict(target.evidence_sha256),
            measured_at_utc=target.measured_at_utc,
            instruction_terms=tuple(target.instruction_terms),
            verified_boundary=bool(target.verified_boundary),
            boundary_kind=str(target.boundary_kind),
            target_metadata=target.to_metadata(),
        )

    @classmethod
    def from_alignment_target(
        cls,
        target: AlignmentTarget,
        *,
        all_endpoints: Optional[Sequence[ApproachEndpoint]] = None,
    ) -> "RegenerationTarget":
        if not isinstance(target, AlignmentTarget):
            raise TypeError("target must be an AlignmentTarget")
        endpoints = (
            tuple(all_endpoints)
            if all_endpoints is not None
            else generate_approach_endpoints(target)
        )
        registration_id = f"registered:{target.bay_id}:{target.slot_node_id}"
        return cls(
            identity={
                "bay_id": target.bay_id,
                "slot_node_id": target.slot_node_id,
                "approach_node_id": target.approach_node_id,
                "identity_source": "registered_production_alignment_target",
                "registration_id": registration_id,
            },
            bay_id=target.bay_id,
            slot_node_id=target.slot_node_id,
            registration_id=registration_id,
            alignment_target=target,
            mode="registered",
            all_endpoints=endpoints,
            verified_boundary=(
                str(target.geometry_status).strip().lower()
                in ("valid", "production", "production_route")
            ),
            boundary_kind=(
                BOUNDARY_PAINTED
                if str(target.geometry_status).strip().lower()
                in ("valid", "production", "production_route")
                else BOUNDARY_VISUAL_UNVERIFIED
            ),
            target_metadata={
                "schema": "vln.carla.registered_regeneration_target.v1",
                "identity": {
                    "bay_id": target.bay_id,
                    "slot_node_id": target.slot_node_id,
                    "approach_node_id": target.approach_node_id,
                },
                "geometry_status": target.geometry_status,
                "entry_xy_m": [round(v, 6) for v in target.entry_xy],
                "reference_xy_m": [round(v, 6) for v in target.reference_xy],
                "standoff_m": round(float(target.standoff_m), 6),
            },
        )

    def entry_route_for_staging(self, staging_pose, inputs, task_id: str):
        if self.mode == "measured":
            return build_entry_route(
                self.bay,
                self.entry_candidate,
                staging_pose,
                inputs,
            )
        builder = ENTRY_ROUTE_BUILDERS.get((self.bay_id, self.slot_node_id))
        if builder is None:
            raise ValueError(
                "no registered production Entry route for "
                f"{self.bay_id!r}/{self.slot_node_id!r}"
            )
        return builder(
            task_id=task_id,
            actual_pose=staging_pose,
            obstacle_points=self.alignment_target.obstacle_points,
            tolerances=EntryTolerances(),
            budget=EntryBudget(),
        )

    def to_metadata(self) -> dict:
        return {
            "mode": self.mode,
            "identity": dict(self.identity),
            "registration_id": self.registration_id,
            "verified_boundary": bool(self.verified_boundary),
            "boundary_kind": self.boundary_kind,
            "alignment_target": {
                "bay_id": self.alignment_target.bay_id,
                "slot_node_id": self.alignment_target.slot_node_id,
                "entry_xy_m": [
                    round(float(v), 6) for v in self.alignment_target.entry_xy
                ],
                "reference_xy_m": [
                    round(float(v), 6)
                    for v in self.alignment_target.reference_xy
                ],
                "reference_heading_deg": round(
                    math.degrees(
                        self.alignment_target.reference_heading_rad
                    ),
                    6,
                ),
                "standoff_m": round(float(self.alignment_target.standoff_m), 6),
                "geometry_status": self.alignment_target.geometry_status,
            },
            "all_endpoints": [
                endpoint.to_metadata() for endpoint in self.all_endpoints
            ],
            "source_evidence": list(self.source_evidence),
            "evidence_sha256": dict(self.evidence_sha256),
            "measured_at_utc": self.measured_at_utc,
            "instruction_terms": list(self.instruction_terms),
            "target_metadata": _jsonable(self.target_metadata),
        }


@dataclass(frozen=True)
class CandidateRejection:
    """One real production candidate rejection with its classification."""

    rejection_id: str
    candidate_id: str
    generation_round: int
    production_classification: str
    classes: tuple[str, ...]
    rejection_reasons: tuple[str, ...]
    evidence: Mapping[str, Any]
    candidate_geometry: Mapping[str, Any]
    source: str = "GEOMETRY"

    def __post_init__(self) -> None:
        if not self.candidate_id:
            raise ValueError("candidate_id must be non-blank")
        if not self.classes:
            raise ValueError("a rejection needs at least one classification")
        if self.classes != tuple(dict.fromkeys(self.classes)):
            raise ValueError("rejection classes must be unique")

    @property
    def actionable(self) -> bool:
        return bool(set(self.classes) & _ACTIONABLE)

    @property
    def pending(self) -> bool:
        return bool(set(self.classes) & _PENDING)

    def to_metadata(self) -> dict:
        return {
            "rejection_id": self.rejection_id,
            "candidate_id": self.candidate_id,
            "generation_round": self.generation_round,
            "production_classification": self.production_classification,
            "classes": list(self.classes),
            "rejection_reasons": list(self.rejection_reasons),
            "actionable": self.actionable,
            "pending": self.pending,
            "evidence": _jsonable(self.evidence),
            "candidate_geometry": _jsonable(self.candidate_geometry),
            "source": self.source,
        }


def classify_candidate_rejection(
    candidate: JointParkingCandidate,
    *,
    generation_round: int,
    target: RegenerationTarget,
    scene_id: str,
) -> CandidateRejection:
    """Classify one production rejection; every raw value is preserved."""

    if not isinstance(candidate, JointParkingCandidate):
        raise TypeError("candidate must be a JointParkingCandidate")
    if candidate.feasible:
        raise ValueError("a feasible candidate is not a rejection")
    connector = dict(candidate.connector)
    entry = dict(candidate.entry or {})
    stage = dict(candidate.stage_evidence or {})
    text_parts = [
        str(candidate.classification),
        *[str(item) for item in candidate.rejection_reasons],
        *[str(item) for item in connector.get("hard_failures") or ()],
        *[str(item) for item in connector.get("blocking_reasons") or ()],
        str(entry.get("status") or ""),
        *[str(item) for item in entry.get("reasons") or ()],
        str(stage.get("entry_status") or ""),
        str(stage.get("classification") or ""),
        *[str(item) for item in stage.get("connector_hard_failures") or ()],
    ]
    text = " ".join(text_parts).lower()

    steer = _find_number(
        entry, ("entry_required_steer_deg", "endpoint_entry_required_steer_deg")
    )
    max_steer = _find_number(entry, ("max_steer_deg",))
    if max_steer is None:
        max_steer = _find_number(connector, ("steering_limit_deg",))
    if steer is None:
        steer = _find_number(connector, ("max_required_steer_deg",))
    min_radius = _find_number(entry, ("min_radius_m",))
    if min_radius is None:
        min_radius = _find_number(connector, ("min_radius_m",))
    known_count = int(connector.get("known_obstacle_pose_count") or 0)
    unknown_count = int(connector.get("unknown_pose_count") or 0) or int(
        connector.get("unknown_cell_count") or 0
    )
    outside_count = int(connector.get("outside_coverage_pose_count") or 0)
    hard_failures = tuple(str(item) for item in connector.get("hard_failures") or ())
    entry_geometry = str(entry.get("geometry_status") or "")
    if not entry_geometry:
        entry_geometry = str(
            (entry.get("details") or {}).get("geometry_status") or ""
        )

    classes: set[str] = set()
    production = str(candidate.classification)
    if (
        production == "INFEASIBLE_KNOWN_OBSTACLE"
        or known_count > 0
        or "footprint_intersects_known_obstacle_cell" in hard_failures
        or "known_obstacle" in text
    ):
        classes.add(CLASS_KNOWN_OBSTACLE)
    if (
        production == "OUTSIDE_GRID"
        or outside_count > 0
        or "outside_coverage" in text
        or "outside_grid" in text
    ):
        classes.add(CLASS_OUTSIDE_SCENE)
    if (
        production == "PENDING_BOUNDARY_VERIFICATION"
        or "pending_boundary" in text
        or "boundary_unverified" in text
        or (
            entry_geometry
            and entry_geometry.lower()
            not in ("production_route", "valid", "production")
        )
    ):
        classes.add(CLASS_PENDING_BOUNDARY)
    if (
        production in ("UNKNOWN", "PENDING_DOWNSTREAM")
        or unknown_count > 0
        or "unknown" in text
    ):
        classes.add(CLASS_UNKNOWN_CLEARANCE)
    if (
        (steer is not None and max_steer is not None and steer > max_steer + _EPS)
        or "required_steer_exceeds_limit" in text
    ):
        classes.add(CLASS_STEERING_LIMIT)
    if (
        (min_radius is not None and min_radius < _MIN_TURN_RADIUS_M - _EPS)
        or "required_radius" in text
        or "turn_radius" in text
    ):
        classes.add(CLASS_TURN_RADIUS_LIMIT)
    if (
        "route_deviation" in text
        or "corridor_violation" in text
        or "deviation_exceeds" in text
    ):
        classes.add(CLASS_ROUTE_DEVIATION)
    if (
        "bay_boundary_prediction" in text
        or "bay_boundary" in text
        or "boundary_prediction" in text
    ):
        classes.add(CLASS_BAY_BOUNDARY_PREDICTION)
    if "conflict" in text:
        classes.add(CLASS_EVIDENCE_CONFLICT)
    if production in (
        "INFEASIBLE_GEOMETRY",
        "INFEASIBLE_KINEMATICS",
        "ENTRY_INCOMPATIBLE",
        "DOWNSTREAM_INCOMPATIBLE",
        "ALIGNMENT_INCOMPATIBLE",
        "INVALID_TARGET_GEOMETRY",
        "INVALID_ENTRY_DIRECTION",
    ) or "infeasible" in text:
        classes.add(CLASS_INFEASIBLE)
    if not classes:
        classes.add(CLASS_UNCLASSIFIED)

    ordered = tuple(
        sorted(classes, key=lambda item: (_STATUS_RANK.get(item, 99), item))
    )
    rejection_id = (
        f"R{generation_round}:{candidate.candidate_id}:"
        + "+".join(ordered)
    )
    return CandidateRejection(
        rejection_id=rejection_id,
        candidate_id=candidate.candidate_id,
        generation_round=generation_round,
        production_classification=production,
        classes=ordered,
        rejection_reasons=tuple(
            str(item) for item in candidate.rejection_reasons
        ),
        evidence={
            "scene_id": scene_id,
            "target_registration_id": target.registration_id,
            "target_verified_boundary": target.verified_boundary,
            "target_geometry_status": target.alignment_target.geometry_status,
            "entry_status": entry.get("status"),
            "entry_geometry_status": entry_geometry,
            "entry_required_steer_deg": steer,
            "steering_limit_deg": max_steer,
            "min_radius_m": min_radius,
            "known_obstacle_pose_count": known_count,
            "unknown_pose_count": unknown_count,
            "outside_coverage_pose_count": outside_count,
            "hard_failures": list(hard_failures),
            "raw_reasons": list(candidate.rejection_reasons),
        },
        candidate_geometry=_geometry(candidate),
    )


@dataclass(frozen=True)
class RegenerationStrategy:
    """One bounded, deterministic regeneration strategy."""

    strategy_id: str
    endpoints: tuple[ApproachEndpoint, ...]
    include_short_dubins: bool
    topology_search: bool
    entry_maneuver_search: bool
    actionable_classes: tuple[str, ...]
    pending_classes: tuple[str, ...]
    required_evidence: tuple[str, ...]
    reasons: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "strategy_id": self.strategy_id,
            "endpoint_count": len(self.endpoints),
            "endpoint_ids": [item.endpoint_id for item in self.endpoints],
            "endpoints": [item.to_metadata() for item in self.endpoints],
            "include_short_dubins": self.include_short_dubins,
            "topology_search": self.topology_search,
            "entry_maneuver_search": self.entry_maneuver_search,
            "actionable_classes": list(self.actionable_classes),
            "pending_classes": list(self.pending_classes),
            "required_evidence": list(self.required_evidence),
            "reasons": list(self.reasons),
        }


def _required_evidence(classes: set[str]) -> tuple[str, ...]:
    return tuple(
        dict.fromkeys(
            _REQUIRED_EVIDENCE[item]
            for item in sorted(classes, key=lambda x: _STATUS_RANK.get(x, 99))
            if item in _REQUIRED_EVIDENCE
        )
    )


def select_regeneration_strategy(
    round1_plan: JointParkingPlan,
    rejections: Sequence[CandidateRejection],
    *,
    all_endpoints: Sequence[ApproachEndpoint],
    max_candidates: int = 24,
    assessment: Optional[Any] = None,
) -> tuple[Optional[RegenerationStrategy], Optional[str], tuple[str, ...]]:
    """Select a strategy from real rejection evidence; no model authority.

    CAP-18.02-07 adds the connector assessment: coverage/boundary gaps produce
    an evidence request instead of a blind geometry rerun, while a confirmed
    physical obstacle selects the obstacle-aware topology escape hatch.  The
    production evaluator/validator still re-evaluate every generated candidate.
    """

    if not isinstance(round1_plan, JointParkingPlan):
        raise TypeError("round1_plan must be a JointParkingPlan")
    all_classes = {
        item for rejection in rejections for item in rejection.classes
    }
    required = _required_evidence(all_classes)
    if assessment is not None:
        required = tuple(
            dict.fromkeys((*required, *tuple(assessment.required_evidence)))
        )
        assessment_classes = set(assessment.classification_counts)
        if assessment.evidence_state == "SCENE_MISMATCH":
            return (
                None,
                TERMINATION_PENDING_EVIDENCE,
                tuple(
                    dict.fromkeys(
                        (
                            *required,
                            "scene_identity_matched_observation",
                        )
                    )
                ),
            )
        # Coverage and boundary gaps are closed by new evidence, not by
        # generating more candidates over the same unknown cells.
        if (
            assessment.route_state
            in (
                ASSESS_INSUFFICIENT_COVERAGE,
                ASSESS_BOUNDARY_EVIDENCE_PENDING,
            )
            and not assessment_classes
            & {
                ASSESS_CONFIRMED_PHYSICAL_OBSTACLE,
                ASSESS_GEOMETRY_INFEASIBLE,
            }
        ):
            return None, TERMINATION_PENDING_EVIDENCE, required
    if CLASS_EVIDENCE_CONFLICT in all_classes:
        return None, TERMINATION_EVIDENCE_CONFLICT, required
    actionable = all_classes & _ACTIONABLE
    pending = all_classes & _PENDING
    if not actionable:
        if pending or required:
            return None, TERMINATION_PENDING_EVIDENCE, required
        return None, TERMINATION_NO_STRATEGY, required

    searched = {
        str(candidate.staging_pose.get("endpoint_id"))
        for candidate in round1_plan.candidates
    }
    rest = [
        endpoint
        for endpoint in all_endpoints
        if endpoint.endpoint_id not in searched
    ]
    if not rest:
        rest = list(all_endpoints)
    # For a pure steering/radius rejection, prefer the unsearched endpoints
    # with the smallest lateral error; this is a geometric choice from the
    # production acceptance envelope, not a loosened constraint.
    if (
        actionable & {CLASS_STEERING_LIMIT, CLASS_TURN_RADIUS_LIMIT}
        and not (actionable & {CLASS_KNOWN_OBSTACLE, CLASS_OUTSIDE_SCENE})
    ):
        preferred = [
            endpoint for endpoint in rest if abs(endpoint.lateral_m) <= 0.08
        ]
        if preferred:
            rest = preferred
    if not rest:
        return None, TERMINATION_NO_STRATEGY, required

    reasons = [
        f"actionable:{item}" for item in sorted(actionable, key=lambda x: _STATUS_RANK.get(x, 99))
    ] + [
        f"required:{item}"
        for item in sorted(pending, key=lambda x: _STATUS_RANK.get(x, 99))
    ]
    physical_obstacle = bool(
        CLASS_KNOWN_OBSTACLE in actionable
        or (
            assessment is not None
            and ASSESS_CONFIRMED_PHYSICAL_OBSTACLE
            in set(assessment.classification_counts)
        )
    )
    if physical_obstacle:
        # A confirmed physical obstacle needs genuinely different geometry;
        # the bounded obstacle-aware lattice is the production escape hatch.
        # The unchanged production evaluator still rejects every new path that
        # intersects the same or another known obstacle.
        strategy_id = "OBSTACLE_AWARE_TOPOLOGY_AND_ALTERNATIVE_STAGING"
        include_short_dubins = False
        topology_search = True
        reasons.append("evidence:confirmed_physical_obstacle")
    else:
        strategy_id = "ALTERNATIVE_STAGING_ENDPOINTS_AND_CONNECTOR_FAMILIES"
        include_short_dubins = False
        topology_search = False
    strategy = RegenerationStrategy(
        strategy_id=strategy_id,
        endpoints=tuple(rest),
        include_short_dubins=include_short_dubins,
        topology_search=topology_search,
        # The nominal production Entry route is the one the plan builder
        # re-audits for reachability/clearance; a separate maneuver family is
        # not mixed into this bounded round.
        entry_maneuver_search=False,
        actionable_classes=tuple(
            sorted(actionable, key=lambda x: _STATUS_RANK.get(x, 99))
        ),
        pending_classes=tuple(
            sorted(pending, key=lambda x: _STATUS_RANK.get(x, 99))
        ),
        required_evidence=required,
        reasons=tuple(dict.fromkeys(reasons)),
    )
    return strategy, None, required


@dataclass(frozen=True)
class RegenerationRound:
    """One generation round with its real plan and rejection classification."""

    round_index: int
    joint_plan: JointParkingPlan
    plan: PoseConditionedPlan
    rejections: tuple[CandidateRejection, ...]
    strategy: Optional[RegenerationStrategy] = None
    evidence_rejected: bool = False
    #: CAP-18.02-07 connector-level evidence for this round's real candidates.
    assessment: Optional[Any] = None

    def classification_counts(self) -> dict[str, int]:
        counts: dict[str, int] = {}
        for candidate in self.joint_plan.candidates:
            counts[candidate.classification] = (
                counts.get(candidate.classification, 0) + 1
            )
        return dict(sorted(counts.items()))

    def to_metadata(self, *, include_candidates: bool = True) -> dict:
        payload = {
            "round_index": self.round_index,
            "joint_plan_status": self.joint_plan.status,
            "candidate_count": len(self.joint_plan.candidates),
            "feasible_count": sum(
                1 for item in self.joint_plan.candidates if item.feasible
            ),
            "classification_counts": self.classification_counts(),
            "searched_endpoint_ids": sorted(
                {
                    str(item.staging_pose.get("endpoint_id"))
                    for item in self.joint_plan.candidates
                }
            ),
            "rejections": [
                rejection.to_metadata() for rejection in self.rejections
            ],
            "strategy": (
                None if self.strategy is None else self.strategy.to_metadata()
            ),
            "evidence_rejected": self.evidence_rejected,
            "connector_assessment": (
                None
                if self.assessment is None
                else self.assessment.to_metadata(
                    include_candidates=include_candidates
                )
            ),
            "plan": self.plan.to_metadata(),
        }
        if include_candidates:
            payload["joint_plan"] = self.joint_plan.to_metadata()
        return payload


@dataclass(frozen=True)
class RegenerationResult:
    """The bounded two-round result; no execution authority is implied."""

    termination: str
    rounds: tuple[RegenerationRound, ...]
    final_plan: PoseConditionedPlan
    final_round: int
    selected: Optional[JointParkingCandidate]
    strategy: Optional[RegenerationStrategy]
    required_evidence: tuple[str, ...]
    geometry_changes: tuple[Mapping[str, Any], ...]
    actionable_classes: tuple[str, ...]
    pending_classes: tuple[str, ...]
    regeneration_limit_reached: bool
    metadata: Mapping[str, Any] = field(default_factory=dict)

    @property
    def feasible(self) -> bool:
        return self.selected is not None

    def to_metadata(self, *, include_candidates: bool = True) -> dict:
        payload = dict(self.metadata)
        payload["rounds"] = [
            round_.to_metadata(include_candidates=include_candidates)
            for round_ in self.rounds
        ]
        payload["geometry_changes"] = [
            _jsonable(item) for item in self.geometry_changes
        ]
        return payload

    def summary(self) -> dict:
        return {
            "termination": self.termination,
            "round_count": len(self.rounds),
            "final_round": self.final_round,
            "final_candidate_id": (
                None
                if self.final_plan.focus is None
                else self.final_plan.focus.candidate_id
            ),
            "final_is_feasible": self.feasible,
            "strategy": (
                None if self.strategy is None else self.strategy.strategy_id
            ),
            "required_evidence": list(self.required_evidence),
            "actionable_classes": list(self.actionable_classes),
            "pending_classes": list(self.pending_classes),
            "regeneration_limit_reached": self.regeneration_limit_reached,
            "geometry_change_count": len(self.geometry_changes),
            "changed_candidate_count": sum(
                1 for item in self.geometry_changes if item.get("changed_fields")
            ),
            "connector_route_state": (
                None
                if self.metadata.get("connector_assessment") is None
                else self.metadata["connector_assessment"].get("route_state")
            ),
            "connector_classification_counts": (
                None
                if self.metadata.get("connector_assessment") is None
                else self.metadata["connector_assessment"].get(
                    "classification_counts"
                )
            ),
        }

    def save(self, path: str | Path, *, include_candidates: bool = True):
        from pathlib import Path as _Path

        destination = _Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(
                self.to_metadata(include_candidates=include_candidates),
                indent=1,
                ensure_ascii=False,
                default=str,
            )
            + "\n",
            encoding="utf-8",
        )
        return destination


def _focus_rank(plan: PoseConditionedPlan) -> tuple:
    focus = plan.focus
    if focus is None:
        return (99, 99, math.inf, "")
    return (
        _POST_CLASSIFICATION_RANK.get(focus.classification, 50),
        len(focus.rejection_reasons),
        float(focus.connector.get("path_length_m") or math.inf),
        focus.candidate_id,
    )


def _geometry_diff(
    before: Mapping[str, Any],
    after: Mapping[str, Any],
) -> list[str]:
    keys = (
        "family_id",
        "path_length_m",
        "staging_endpoint_id",
        "staging_x",
        "staging_y",
        "staging_yaw_rad",
        "path_samples",
        "entry_status",
        "entry_geometry_status",
    )
    changed = []
    for key in keys:
        value_a = before.get(key)
        value_b = after.get(key)
        if isinstance(value_a, float) and isinstance(value_b, float):
            if abs(value_a - value_b) > 1e-4:
                changed.append(key)
        elif value_a != value_b:
            changed.append(key)
    return changed


def plan_rejection_driven_regeneration(
    target: Any,
    ego: EgoObservation,
    occupancy: OccupancyEvidence,
    *,
    scene_id: str,
    task_id: str,
    max_rounds: int = MAX_GENERATION_ROUNDS,
    round1_max_endpoints: int = 3,
    max_candidates: int = 24,
    round1_endpoints: Optional[Sequence[ApproachEndpoint]] = None,
    round1_include_short_dubins: bool = True,
    known_obstacles: Sequence[Any] = (),
    unknown_obstacles: Sequence[Any] = (),
    image_association: Optional[Mapping[str, Any]] = None,
    round_gate: Optional[
        Callable[[PoseConditionedPlan, int], Optional[CandidateRejection]]
    ] = None,
    assessment_now_utc: Optional[datetime] = None,
    connector_evidence: Optional[ConnectorEvidenceContext] = None,
    bidirectional: bool = False,
) -> RegenerationResult:
    """Run the bounded production regeneration experiment.

    ``target`` is a :class:`MeasuredParkingTarget` (scene-adaptive measured
    target) or a production :class:`AlignmentTarget` (registered profile).
    Round 1 uses the same production planner as CAP-17.02-01. Round 2 is a
    fresh production plan with a strategy chosen only from real rejections.

    ``assessment_now_utc`` is the reference time for evidence freshness.  A
    live caller leaves it at ``None`` (wall clock); an offline replay passes
    the capture time so replay age is not mistaken for live staleness.
    """

    if type(max_rounds) is not int or not 1 <= max_rounds <= MAX_GENERATION_ROUNDS:
        raise ValueError(
            f"max_rounds must be within [1, {MAX_GENERATION_ROUNDS}]"
        )
    if isinstance(target, RegenerationTarget):
        regeneration_target = target
    elif isinstance(target, MeasuredParkingTarget):
        regeneration_target = RegenerationTarget.from_measured(target)
    elif isinstance(target, AlignmentTarget):
        regeneration_target = RegenerationTarget.from_alignment_target(target)
    else:
        raise TypeError(
            "target must be a RegenerationTarget, MeasuredParkingTarget or "
            "AlignmentTarget"
        )
    context = build_pose_conditioned_scene(
        regeneration_target,
        ego,
        occupancy,
        scene_id=scene_id,
        known_obstacles=known_obstacles,
        unknown_obstacles=unknown_obstacles,
    )

    def _run_round(
        round_index: int,
        *,
        endpoints: Optional[Sequence[ApproachEndpoint]],
        include_short_dubins: bool,
        strategy: Optional[RegenerationStrategy] = None,
    ) -> RegenerationRound:
        # The scene identity is the same canonical identity for every round;
        # the round is carried by ``generation_round`` and the round record, not
        # by mutating the scene id, so plan/clearance/occupancy stay aligned.
        joint_plan = plan_joint_scene(
            context.scene,
            regeneration_target.alignment_target,
            context.start,
            scene_id=scene_id,
            endpoints=endpoints,
            max_endpoints=(
                round1_max_endpoints if endpoints is None else len(endpoints)
            ),
            max_candidates=max_candidates,
            include_short_dubins=include_short_dubins,
            topology_search=(
                bool(strategy.topology_search) if strategy is not None else False
            ),
            entry_maneuver_search=(
                bool(strategy.entry_maneuver_search)
                if strategy is not None
                else False
            ),
            bidirectional=bidirectional,
        )
        plan = build_pose_conditioned_plan(
            regeneration_target,
            ego,
            occupancy,
            joint_plan,
            scene_id=scene_id,
            task_id=task_id,
            inputs=context.inputs,
            scene=context.scene,
            image_association=image_association,
            generation_round=round_index,
        )
        assessment = assess_joint_plan(
            joint_plan,
            inputs=context.inputs,
            evidence=(
                connector_evidence
                if connector_evidence is not None
                else _assessment_evidence(
                    occupancy,
                    regeneration_target,
                    now_utc=assessment_now_utc,
                )
            ),
            target_identity=dict(regeneration_target.identity),
            generation_round=round_index,
        )
        rejections = tuple(
            classify_candidate_rejection(
                candidate,
                generation_round=round_index,
                target=regeneration_target,
                scene_id=scene_id,
            )
            for candidate in joint_plan.candidates
            if not candidate.feasible
        )
        evidence_rejection = (
            None if round_gate is None else round_gate(plan, round_index)
        )
        if evidence_rejection is not None:
            rejections = (*rejections, evidence_rejection)
        return RegenerationRound(
            round_index=round_index,
            joint_plan=joint_plan,
            plan=plan,
            rejections=rejections,
            strategy=strategy,
            evidence_rejected=evidence_rejection is not None,
            assessment=assessment,
        )

    round1 = _run_round(
        1,
        endpoints=round1_endpoints,
        include_short_dubins=round1_include_short_dubins,
    )
    rounds: list[RegenerationRound] = [round1]
    geometry_changes: list[dict] = []
    required_evidence: tuple[str, ...] = ()
    strategy: Optional[RegenerationStrategy] = None
    selected = (
        None if round1.evidence_rejected else round1.joint_plan.selected
    )
    actionable_classes: tuple[str, ...] = ()
    pending_classes: tuple[str, ...] = ()
    limit_reached = False

    if selected is not None:
        termination = TERMINATION_FEASIBLE_FOUND
        final_plan = round1.plan
        final_round = 1
    elif not round1.joint_plan.candidates:
        termination = TERMINATION_INVALID_INPUT
        final_plan = round1.plan
        final_round = 1
    else:
        strategy, termination, required_evidence = select_regeneration_strategy(
            round1.joint_plan,
            round1.rejections,
            all_endpoints=regeneration_target.all_endpoints,
            max_candidates=max_candidates,
            assessment=round1.assessment,
        )
        evidence_classes = {
            item
            for rejection in round1.rejections
            if rejection.source == "EVIDENCE_REVALIDATION"
            for item in rejection.classes
        }
        if evidence_classes:
            required_evidence = tuple(
                dict.fromkeys(
                    (*required_evidence, *_required_evidence(evidence_classes))
                )
            )
            if CLASS_EVIDENCE_CONFLICT in evidence_classes:
                strategy = None
                termination = TERMINATION_EVIDENCE_CONFLICT
            elif evidence_classes & {
                CLASS_SCENE_REVISION_INCOMPATIBLE,
                CLASS_OCCUPANCY_GEOMETRY_INCOMPATIBLE,
            }:
                strategy = None
                termination = TERMINATION_EVIDENCE_INCOMPATIBLE
        actionable_classes = tuple(
            sorted(
                {
                    item
                    for rejection in round1.rejections
                    for item in rejection.classes
                    if item in _ACTIONABLE
                },
                key=lambda x: _STATUS_RANK.get(x, 99),
            )
        )
        pending_classes = tuple(
            sorted(
                {
                    item
                    for rejection in round1.rejections
                    for item in rejection.classes
                    if item in _PENDING
                },
                key=lambda x: _STATUS_RANK.get(x, 99),
            )
        )
        if strategy is None or max_rounds < 2:
            final_plan = round1.plan
            final_round = 1
            if strategy is not None and max_rounds < 2:
                termination = TERMINATION_LIMIT_REACHED
                limit_reached = True
        else:
            round2 = _run_round(
                2,
                endpoints=strategy.endpoints,
                include_short_dubins=strategy.include_short_dubins,
                strategy=strategy,
            )
            rounds.append(round2)
            parents = [
                rejection
                for rejection in round1.rejections
                if rejection.actionable
            ] or list(round1.rejections)
            parent_by_endpoint: dict[str, CandidateRejection] = {}
            for rejection in parents:
                endpoint_id = str(
                    rejection.candidate_geometry.get("staging_endpoint_id")
                )
                parent_by_endpoint.setdefault(endpoint_id, rejection)
            for candidate in round2.joint_plan.candidates:
                geometry_after = _geometry(candidate)
                endpoint_id = str(
                    geometry_after.get("staging_endpoint_id") or ""
                )
                parent = parent_by_endpoint.get(endpoint_id) or parents[0]
                geometry_before = dict(parent.candidate_geometry)
                changed = _geometry_diff(geometry_before, geometry_after)
                geometry_changes.append(
                    {
                        "candidate_id": candidate.candidate_id,
                        "generation_round": 2,
                        "parent_candidate_ids": sorted(
                            {item.candidate_id for item in parents}
                        ),
                        "source_rejection_ids": sorted(
                            {item.rejection_id for item in parents}
                        ),
                        "regeneration_strategy": strategy.strategy_id,
                        "geometry_before": geometry_before,
                        "geometry_after": geometry_after,
                        "changed_fields": changed,
                        "real_geometry_change": bool(changed),
                        "evaluation_result": {
                            "feasible": bool(candidate.feasible),
                            "classification": candidate.classification,
                            "rejection_reasons": list(
                                candidate.rejection_reasons
                            ),
                            "entry_status": candidate.entry.get("status"),
                            "connector_hard_failures": list(
                                candidate.connector.get("hard_failures") or ()
                            ),
                            "independent_round": 2,
                            "reused_round1_verdict": False,
                        },
                    }
                )
            parent_ids = sorted({item.candidate_id for item in parents})
            source_rejection_ids = sorted(
                {item.rejection_id for item in parents}
            )
            round2_plan = replace(
                round2.plan,
                regeneration={
                    "final_round": 2,
                    "final_candidate_id": (
                        None
                        if round2.plan.focus is None
                        else round2.plan.focus.candidate_id
                    ),
                    "final_strategy": strategy.strategy_id,
                    "final_parent_candidate_ids": parent_ids,
                    "final_source_rejection_ids": source_rejection_ids,
                },
            )
            round2 = replace(round2, plan=round2_plan)
            rounds[-1] = round2
            changed_any = any(
                item["real_geometry_change"] for item in geometry_changes
            )
            classes2 = {
                item
                for rejection in round2.rejections
                for item in rejection.classes
            }
            actionable2 = classes2 & _ACTIONABLE
            pending2 = classes2 & _PENDING
            evidence_classes2 = {
                item
                for rejection in round2.rejections
                if rejection.source == "EVIDENCE_REVALIDATION"
                for item in rejection.classes
            }
            required_evidence = tuple(
                dict.fromkeys(
                    (*required_evidence, *_required_evidence(classes2))
                )
            )
            actionable_classes = tuple(
                sorted(
                    set(actionable_classes) | actionable2,
                    key=lambda x: _STATUS_RANK.get(x, 99),
                )
            )
            pending_classes = tuple(
                sorted(
                    set(pending_classes) | pending2,
                    key=lambda x: _STATUS_RANK.get(x, 99),
                )
            )
            selected2 = (
                None
                if round2.evidence_rejected
                else round2.joint_plan.selected
            )
            if selected2 is not None:
                termination = TERMINATION_FEASIBLE_FOUND
                final_plan = round2.plan
                final_round = 2
                selected = selected2
            elif CLASS_EVIDENCE_CONFLICT in evidence_classes2:
                termination = TERMINATION_EVIDENCE_CONFLICT
                final_plan = round1.plan
                final_round = 1
            elif evidence_classes2 & {
                CLASS_SCENE_REVISION_INCOMPATIBLE,
                CLASS_OCCUPANCY_GEOMETRY_INCOMPATIBLE,
            }:
                termination = TERMINATION_EVIDENCE_INCOMPATIBLE
                final_plan = round1.plan
                final_round = 1
            elif pending2:
                termination = TERMINATION_PENDING_EVIDENCE
                if actionable2:
                    limit_reached = True
                final_plan = (
                    round2.plan
                    if _focus_rank(round2.plan) < _focus_rank(round1.plan)
                    else round1.plan
                )
                final_round = 2 if final_plan is round2.plan else 1
            elif not changed_any:
                termination = TERMINATION_NO_STRATEGY
                final_plan = round1.plan
                final_round = 1
            elif actionable2:
                termination = TERMINATION_LIMIT_REACHED
                limit_reached = True
                final_plan = (
                    round2.plan
                    if _focus_rank(round2.plan) < _focus_rank(round1.plan)
                    else round1.plan
                )
                final_round = 2 if final_plan is round2.plan else 1
            else:
                termination = TERMINATION_ALL_REJECTED
                final_plan = (
                    round2.plan
                    if _focus_rank(round2.plan) < _focus_rank(round1.plan)
                    else round1.plan
                )
                final_round = 2 if final_plan is round2.plan else 1

    final_candidate = final_plan.selected or final_plan.focus
    final_candidate_id = (
        None if final_candidate is None else final_candidate.candidate_id
    )
    final_change = next(
        (
            item
            for item in geometry_changes
            if item["candidate_id"] == final_candidate_id
        ),
        None,
    )
    final_parent_candidate_ids = (
        tuple(final_change["parent_candidate_ids"]) if final_change else ()
    )
    final_source_rejection_ids = (
        tuple(final_change["source_rejection_ids"]) if final_change else ()
    )
    final_strategy = (
        strategy.strategy_id
        if strategy is not None and final_round == 2
        else None
    )
    occupancy_meta = occupancy.to_metadata(include_cells=False)
    metadata = {
        "schema": REGENERATION_SCHEMA,
        "termination": termination,
        "max_rounds": max_rounds,
        "target_identity": dict(regeneration_target.identity),
        "target_registration_id": regeneration_target.registration_id,
        "target_mode": regeneration_target.mode,
        "target_boundary_status": {
            "verified_boundary": bool(regeneration_target.verified_boundary),
            "boundary_kind": regeneration_target.boundary_kind,
            "geometry_status": regeneration_target.alignment_target.geometry_status,
        },
        "ego_evidence_reference": {
            "actor_id": ego.actor_id,
            "type_id": ego.type_id,
            "frame": ego.frame,
            "captured_at_utc": ego.captured_at_utc,
            "pose": {
                "x": round(ego.x, 6),
                "y": round(ego.y, 6),
                "z": round(ego.z, 6),
                "yaw_deg": round(ego.yaw_deg, 6),
            },
        },
        "occupancy_evidence_reference": {
            "scene_id": occupancy.scene_id,
            "source_run_id": occupancy.source_run_id,
            "captured_at_utc": occupancy.captured_at_utc,
            "frame_before": occupancy.frame_before,
            "frame_after": occupancy.frame_after,
            "status_counts": occupancy.counts(),
            "status_digest_sha256": occupancy_meta["status_digest_sha256"],
        },
        "scene_evidence_reference": {
            "scene_id": scene_id,
            "task_id": task_id,
        },
        "strategy": (
            None if strategy is None else strategy.to_metadata()
        ),
        "required_evidence": list(required_evidence),
        "actionable_classes": list(actionable_classes),
        "pending_classes": list(pending_classes),
        "regeneration_limit_reached": limit_reached,
        "final_round": final_round,
        "final_candidate_id": final_candidate_id,
        "final_strategy": final_strategy,
        "final_parent_candidate_ids": list(final_parent_candidate_ids),
        "final_source_rejection_ids": list(final_source_rejection_ids),
        "final_is_feasible": selected is not None,
        "round_count": len(rounds),
        "geometry_change_count": len(geometry_changes),
        "changed_candidate_count": sum(
            1 for item in geometry_changes if item["real_geometry_change"]
        ),
        "runtime_safety": {
            "kernel_session": "ABSENT_BY_DESIGN",
            "permit": "ABSENT_BY_DESIGN",
            "hmac": "ABSENT_BY_DESIGN",
            "vehicle_motion": "NONE",
            "parking_move": "NOT_CALLED",
        },
        "connector_assessment": (
            None
            if rounds[final_round - 1].assessment is None
            else rounds[final_round - 1].assessment.summary()
        ),
        "connector_assessment_rounds": [
            None if item.assessment is None else item.assessment.summary()
            for item in rounds
        ],
    }
    final_plan = replace(final_plan, regeneration=metadata)
    return RegenerationResult(
        termination=termination,
        rounds=tuple(rounds),
        final_plan=final_plan,
        final_round=final_round,
        selected=selected,
        strategy=strategy,
        required_evidence=required_evidence,
        geometry_changes=tuple(geometry_changes),
        actionable_classes=actionable_classes,
        pending_classes=pending_classes,
        regeneration_limit_reached=limit_reached,
        metadata=metadata,
    )